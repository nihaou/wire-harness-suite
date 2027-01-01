//! SolidCraft 와이어 하네스 설계 규칙 검사 (DRC: 간섭 · 이격 · 굽힘반경 · 번들 디레이팅 전류 · 전압강하 ΔV% · EMI 분리, v1.0.0)
//! - SolidCraft `inspect.clearance`로 3D 간섭(충돌 체적) 및 주변 부품과의 최소 이격 거리를 정밀 검사합니다.
//! - 3D 중심선(`auto_spline_3d`/`control_spline_3d`/`polyline_fillet`) Menger 곡률로 최소 굽힘 반경(`R_min`) 위반 지점을 추출합니다.
//! - IEC 60364 다심 묶음 발열 디레이팅 + 주위 온도 보정 허용전류, 실측 선장 기반 전압강하(ΔV / %) + 권장 굵기 제안,
//!   및 전원선↔신호/통신선 3D EMI 최소 이격 검사를 수행합니다.

use std::collections::{HashMap, HashSet};
use serde::Deserialize;
use serde_json::{json, Value};

use crate::harness_mod::{
    dist3, min_polyline_corner_radius, invalid_input, is_preview_mode, load_harness_records, log_msg, parse_vec3,
    resolve_harness_selection, run_cmd, sanitize_dialog_text, save_harness_record_inner,
};
use crate::host::{Level, PluginError};
use crate::specs::{estimate_area_sq, find_wire_resolved, WIRE_TABLE};
use crate::strip_engine::{compute_min_curvature_radius, sample_centerline_for_kind};

/// 요청한 검사 중 하나라도 수행하지 못했고 다른 위반은 없을 때의 판정. PASS와 구분해야 합니다.
pub(crate) const STATUS_INCOMPLETE: &str = "INCOMPLETE";

enum BendCheck {
    /// 꺾임·곡률이 없는 직선 경로
    Straight,
    Radius(f64, [f64; 3]),
    Unknown(&'static str),
}

/// 실제 케이블 곡선(`cable_points` 우선)에서 최소 굽힘 반경을 구합니다.
fn measure_min_bend(rec: &Value, default_fillet_r_mm: f64) -> BendCheck {
    let route_kind = rec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d");
    let has_cable_pts = rec
        .get("cable_points")
        .and_then(|v| v.as_array())
        .map(|a| a.len() >= 2)
        .unwrap_or(false);
    let (pts, kind) = if has_cable_pts || route_kind != "polyline_fillet" {
        crate::branch_sleeve_mod::resolve_actual_cable_curve(rec)
    } else {
        let pts = rec
            .get("spline_points")
            .or_else(|| rec.get("base_waypoints"))
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(parse_vec3).collect())
            .unwrap_or_default();
        (pts, route_kind.to_string())
    };
    if pts.len() < 2 {
        return BendCheck::Unknown("저장된 경로 좌표가 없음");
    }
    if kind != "polyline_fillet" {
        let (samples, _) = sample_centerline_for_kind(&pts, &kind);
        return match compute_min_curvature_radius(&samples) {
            Some((r, pt)) => BendCheck::Radius(r, pt),
            None => BendCheck::Straight,
        };
    }
    let info = rec.get("corner_fillet").filter(|v| v.is_object());
    // 필렛 정보가 없는 이전 버전 레코드는 바디 이름(`*_Edge`)으로 모서리 추종 경로를 구분합니다.
    let legacy_edge = info.is_none()
        && rec.get("body").and_then(|v| v.as_str()).map(|b| b.ends_with("_Edge")).unwrap_or(false);
    let mode = info.and_then(|i| i.get("mode")).and_then(|v| v.as_str()).unwrap_or("auto");
    let target = info
        .and_then(|i| i.get("target_r_mm"))
        .or_else(|| rec.get("req_r_mm"))
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite() && *v > 0.0)
        .unwrap_or(default_fillet_r_mm);
    let clamp = info.and_then(|i| i.get("auto_clamp")).and_then(|v| v.as_bool()).unwrap_or(true);
    match min_polyline_corner_radius(&pts, target, mode != "none", clamp) {
        None => BendCheck::Straight,
        Some(_) if mode == "body_edges" || legacy_edge => {
            BendCheck::Unknown("바디 모서리를 따라간 경로라 코너 곡률을 알 수 없음")
        }
        Some((r, pt)) => BendCheck::Radius(r, pt),
    }
}

#[derive(Debug, Deserialize)]
struct DrcParams {
    #[serde(default)]
    target_harness: Vec<Value>,
    #[serde(default)]
    harness_id: String,
    #[serde(default)]
    check_all_harnesses: bool,
    #[serde(default = "default_min_clearance")]
    min_clearance_mm: f64,
    #[serde(default = "default_true")]
    check_interference: bool,
    #[serde(default = "default_true")]
    check_bend_radius: bool,
    #[serde(default)]
    load_current_a: f64,
    #[serde(default)]
    harness_currents: String,
    #[serde(default = "default_sys_v")]
    system_voltage_v: f64,
    #[serde(default = "default_max_vdrop")]
    max_vdrop_pct: f64,
    #[serde(default = "default_ambient_c")]
    ambient_temp_c: f64,
    #[serde(default = "default_true")]
    check_emi_separation: bool,
    #[serde(default = "default_emi_clr")]
    emi_min_clearance_mm: f64,
    #[serde(default = "default_true")]
    show_violation_markers: bool,
    #[serde(default = "default_true")]
    update_harness_status: bool,
}

fn default_min_clearance() -> f64 { 2.0 }
fn default_true() -> bool { true }
fn default_sys_v() -> f64 { 24.0 }
fn default_max_vdrop() -> f64 { 3.0 }
fn default_ambient_c() -> f64 { 30.0 }
fn default_emi_clr() -> f64 { 25.0 }

/// IEC 60364 / NEC 다심 묶음 발열 저감 계수 (묶음 내 통전 심수 기준)
pub(crate) fn bundle_derating_factor(wire_count: u32) -> f64 {
    match wire_count {
        0 | 1 => 1.00,
        2 => 0.80,
        3 => 0.70,
        4..=6 => 0.65,
        7..=9 => 0.55,
        10..=15 => 0.45,
        _ => 0.38,
    }
}

/// 주위 온도 보정 계수 (기준 30°C, `max_temp_c`는 전선의 도체 최고 허용 온도).
/// 주위 온도가 허용 온도에 이르면 흘릴 수 있는 전류가 없으므로 0입니다.
pub(crate) fn temp_derating_factor(ambient_c: f64, max_temp_c: f64) -> f64 {
    let (t, max) = (ambient_c.max(-20.0), max_temp_c.max(40.0));
    ((max - t).max(0.0) / (max - 30.0)).sqrt().min(1.22)
}

/// `H_R1=40, H_R2=0.5` 형식의 하네스별 부하 전류를 읽습니다. 표시 이름도 쓸 수 있습니다.
fn parse_harness_currents(raw: &str, map: &serde_json::Map<String, Value>) -> Result<HashMap<String, f64>, PluginError> {
    let mut out = HashMap::new();
    for item in raw.split([',', ';', '\n']).map(str::trim).filter(|s| !s.is_empty()) {
        let bad = |why: &str| invalid_input("harness_currents", format!("'{item}': {why} (예: H_R1=40, H_R2=0.5)"));
        let (name, amps) = item.rsplit_once('=').ok_or_else(|| bad("'하네스=전류' 형식이 아닙니다"))?;
        let name = name.trim();
        let amps = amps.trim().trim_end_matches(['A', 'a']).trim_end();
        let amps = amps.parse::<f64>().ok().filter(|a| a.is_finite() && (0.0..=1000.0).contains(a));
        let amps = amps.ok_or_else(|| bad("전류는 0~1000 사이 숫자여야 합니다"))?;
        let mut ids: Vec<&String> = map.keys().filter(|id| id.eq_ignore_ascii_case(name)).collect();
        if ids.is_empty() {
            ids = map
                .iter()
                .filter(|(id, rec)| crate::harness_mod::harness_display_label(id, rec) == name)
                .map(|(id, _)| id)
                .collect();
        }
        match ids.as_slice() {
            [id] => out.insert((*id).clone(), amps),
            [] => return Err(bad("저장된 하네스가 아닙니다")),
            _ => return Err(bad("같은 표시 이름이 여러 개라 하네스 ID로 적어 주세요")),
        };
    }
    Ok(out)
}

fn stored_load_current(rec: &Value) -> Option<f64> {
    rec.get("load_current_a").and_then(|v| v.as_f64()).filter(|a| a.is_finite() && *a > 0.0)
}

/// 구리 도체 왕복(DC/단상 2선) 전압 강하(ΔV, ΔV%) 계산 및 허용치 충족 권장 전선 규격 제안
pub(crate) fn compute_voltage_drop(
    load_a: f64,
    length_mm: f64,
    area_sq: f64,
    system_v: f64,
    ambient_c: f64,
    max_vdrop_pct: f64,
) -> (f64, f64, Option<&'static str>) {
    let rho = 0.01724 * (1.0 + 0.00393 * (ambient_c - 20.0)); // Ω·mm²/m
    let len_m = (length_mm / 1000.0).max(0.0);
    let dv = 2.0 * load_a * len_m * rho / area_sq.max(0.1);
    let pct = if system_v > 0.5 { (dv / system_v) * 100.0 } else { 0.0 };
    let rec_spec = if pct > max_vdrop_pct && system_v > 0.5 {
        let req_area = 2.0 * load_a * len_m * rho / (system_v * max_vdrop_pct / 100.0).max(1e-4);
        WIRE_TABLE
            .iter()
            .filter(|w| w.cable_family == "KIV" && w.area_sq >= req_area)
            .min_by(|a, b| a.area_sq.partial_cmp(&b.area_sq).unwrap_or(std::cmp::Ordering::Equal))
            .map(|w| w.label)
    } else {
        None
    };
    (dv, pct, rec_spec)
}

fn classify_emi_role(rec: &Value, load_a: f64, area_sq: f64, shielded: bool) -> &'static str {
    let sig = rec
        .get("signal_name")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_ascii_uppercase();
    let fp = rec.get("from_port").and_then(|v| v.as_str()).unwrap_or("").to_ascii_uppercase();
    let tp = rec.get("to_port").and_then(|v| v.as_str()).unwrap_or("").to_ascii_uppercase();
    let combined = format!("{sig} {fp} {tp}");
    if combined.contains("CAN")
        || combined.contains("RS485")
        || combined.contains("ETH")
        || combined.contains("SENSOR")
        || combined.contains("ENC")
        || combined.contains("SIG")
        || shielded
    {
        return "signal";
    }
    if area_sq >= 4.0
        || load_a >= 15.0
        || combined.contains("PWR")
        || combined.contains("POWER")
        || combined.contains("MOTOR")
        || combined.contains("220V")
        || combined.contains("380V")
        || combined.contains("BAT")
    {
        return "power";
    }
    if area_sq <= 1.5 {
        "signal"
    } else {
        "neutral"
    }
}

/// EMI 이격 계산용 중심선. 실제 케이블 곡선(`cable_points`)이 저장돼 있으면 우선합니다.
fn emi_centerline(rec: &Value) -> Vec<[f64; 3]> {
    let points = |key: &str| -> Option<Vec<[f64; 3]>> {
        let pts: Vec<[f64; 3]> = rec.get(key)?.as_array()?.iter().filter_map(parse_vec3).collect();
        (pts.len() >= 2).then_some(pts)
    };
    let route_kind = rec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d");
    let (pts, kind) = if let Some(pts) = points("cable_points") {
        (pts, rec.get("cable_route_kind").and_then(|v| v.as_str()).unwrap_or(route_kind))
    } else if let Some(pts) = points("spline_points").or_else(|| points("base_waypoints")) {
        (pts, route_kind)
    } else {
        return Vec::new();
    };
    if kind == "polyline_fillet" {
        return pts;
    }
    sample_centerline_for_kind(&pts, kind).0
}

/// 두 선분 사이의 최근접점 쌍 (Ericson, Real-Time Collision Detection 5.1.9)
fn closest_points_on_segments(
    p1: [f64; 3],
    q1: [f64; 3],
    p2: [f64; 3],
    q2: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let at = |p: [f64; 3], d: [f64; 3], t: f64| [p[0] + d[0] * t, p[1] + d[1] * t, p[2] + d[2] * t];
    let (d1, d2, r) = (sub(q1, p1), sub(q2, p2), sub(p1, p2));
    let (a, e, f) = (dot(d1, d1), dot(d2, d2), dot(d2, r));
    const EPS: f64 = 1e-12;
    let (s, t) = if a <= EPS && e <= EPS {
        (0.0, 0.0)
    } else if a <= EPS {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = dot(d1, r);
        if e <= EPS {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = dot(d1, d2);
            let denom = a * e - b * b;
            let s = if denom > EPS * a * e { ((b * f - c * e) / denom).clamp(0.0, 1.0) } else { 0.0 };
            let t = (b * s + f) / e;
            if t < 0.0 {
                ((-c / a).clamp(0.0, 1.0), 0.0)
            } else if t > 1.0 {
                (((b - c) / a).clamp(0.0, 1.0), 1.0)
            } else {
                (s, t)
            }
        }
    };
    (at(p1, d1, s), at(p2, d2, t))
}

fn bounds(pts: &[[f64; 3]]) -> ([f64; 3], [f64; 3]) {
    pts.iter().fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(mut lo, mut hi), p| {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
        (lo, hi)
    })
}

fn bounds_gap(a: &([f64; 3], [f64; 3]), b: &([f64; 3], [f64; 3])) -> f64 {
    (0..3).map(|k| (a.0[k] - b.1[k]).max(b.0[k] - a.1[k]).max(0.0).powi(2)).sum::<f64>().sqrt()
}

/// 두 중심선의 최단 거리와 그 중간점. 선분끼리 계산하며 `cutoff` 이상 떨어져 있으면 None입니다.
fn min_dist_between_polylines(a: &[[f64; 3]], b: &[[f64; 3]], cutoff: f64) -> Option<(f64, [f64; 3])> {
    const CHUNK: usize = 12;
    if a.len() < 2 || b.len() < 2 || bounds_gap(&bounds(a), &bounds(b)) >= cutoff {
        return None;
    }
    // 선분을 묶음으로 나눠 경계 상자가 먼 쌍은 건너뜁니다.
    let chunks = |pts: &[[f64; 3]]| -> Vec<(usize, usize, ([f64; 3], [f64; 3]))> {
        (0..pts.len() - 1)
            .step_by(CHUNK)
            .map(|i| {
                let end = (i + CHUNK).min(pts.len() - 1);
                (i, end, bounds(&pts[i..=end]))
            })
            .collect()
    };
    let (ca, cb) = (chunks(a), chunks(b));
    let mut best: Option<(f64, [f64; 3])> = None;
    let mut limit = cutoff;
    for (a0, a1, abox) in &ca {
        for (b0, b1, bbox) in &cb {
            if bounds_gap(abox, bbox) >= limit {
                continue;
            }
            for sa in a[*a0..=*a1].windows(2) {
                for sb in b[*b0..=*b1].windows(2) {
                    let (pa, pb) = closest_points_on_segments(sa[0], sa[1], sb[0], sb[1]);
                    let d = dist3(pa, pb);
                    if d < limit {
                        limit = d;
                        best = Some((d, [0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]), 0.5 * (pa[2] + pb[2])]));
                    }
                }
            }
        }
    }
    best
}

pub(crate) fn update_drc_dialog_fields(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let target_harness: Vec<Value> = vals
        .get("target_harness")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let manual_id = vals.get("harness_id").and_then(|v| v.as_str()).unwrap_or("");
    let check_all = vals.get("check_all_harnesses").and_then(|v| v.as_bool()).unwrap_or(false);

    let map = load_harness_records();
    let mut patch = serde_json::Map::new();

    if check_all {
        let with_current = map.values().filter(|r| stored_load_current(r).is_some()).count();
        let msg = format!(
            "전체 DRC 검사 대상: 총 {}개 하네스 (간섭·이격·굽힘반경 일괄 검사, 부하 전류 저장 {with_current}개)",
            map.len()
        );
        patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 260) }));
    } else if let Some((hid, rec)) = resolve_harness_selection(&target_harness, manual_id, &map) {
        if hid.chars().count() <= 80 {
            patch.insert("harness_id".to_string(), json!({ "value": hid }));
        }
        let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let prev = rec.get("overall_status").and_then(|v| v.as_str()).unwrap_or("PASS");
        let amps = stored_load_current(&rec).map(|a| format!(", 저장 전류 {a}A")).unwrap_or_default();
        let msg = format!("검사 대상: {hid} (외피 Ø{od:.1}mm, 현재 판정: {prev}{amps})");
        patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 260) }));
    } else {
        let mut ids: Vec<String> = map.keys().cloned().collect();
        ids.sort();
        let msg = if ids.is_empty() {
            "검사할 저장된 하네스가 없습니다.".to_string()
        } else {
            format!("뷰포트에서 하네스를 클릭하거나 '전체 검사'를 켜세요 ({}개: {})", ids.len(), ids.join(", "))
        };
        patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 260) }));
    }

    Ok(Value::Object(patch).to_string())
}

/// 현재 본체가 이전 DRC에서 경고색으로 칠해진 상태인지 판단합니다.
fn was_tinted_by_drc(rec: &Value, body: Option<&str>) -> bool {
    let Some(body) = body else { return false };
    if let Some(saved) = rec.get("drc_tinted_body") {
        return saved.as_str() == Some(body);
    }
    // v1.32.2 이하 기록에는 칠한 바디가 없으므로 이전 판정으로 추정합니다.
    matches!(rec.pointer("/drc_report/status").and_then(|v| v.as_str()), Some("NG" | "WARN"))
}

/// SolidCraft 0.78.0+ 발광(Glow / emissive, #40816) 외관 적용 헬퍼.
/// 구버전 호스트가 `emissive` 파라미터를 거부하면 기본 단색 `color`로 자동 폴백합니다.
fn assign_drc_glow_appearance(bodies: &[&str], color_hex: &str, glow_strength: f64) -> bool {
    if bodies.is_empty() {
        return false;
    }
    if glow_strength > 0.0 {
        if run_cmd(
            "appearance.assign",
            json!({
                "bodies": bodies,
                "color": color_hex,
                "emissive": {
                    "color": color_hex,
                    "strength": glow_strength
                }
            }),
        )
        .is_ok()
        {
            return true;
        }
    }
    let _ = run_cmd("appearance.assign", json!({ "bodies": bodies, "color": color_hex }));
    false
}

fn spawn_drc_marker(
    pt: [f64; 3],
    radius: f64,
    name: &str,
    color_hex: &str,
    glow_strength: f64,
) -> Option<(String, Option<u64>, bool)> {
    let res = run_cmd(
        "solid.sphere",
        json!({
            "radius": radius.clamp(1.0, 25.0),
            "center": pt,
            "operation": "new",
            "body_name": name,
            "name": name
        }),
    )
    .ok()?;
    let actual = res
        .get("created_bodies")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|v| v.as_str())
        .unwrap_or(name)
        .to_string();
    let fid = res.get("feature").and_then(|v| v.as_u64());
    let glow_ok = assign_drc_glow_appearance(&[&actual], color_hex, glow_strength);
    Some((actual, fid, glow_ok))
}

pub(crate) fn execute_drc_entry(params: &str) -> Result<String, PluginError> {
    let p: DrcParams = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;

    let in_preview = is_preview_mode();
    let map = load_harness_records();

    let targets: Vec<(String, Value)> = if p.check_all_harnesses {
        let mut pairs: Vec<(String, Value)> = map.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
        pairs.sort_by(|a, b| a.0.cmp(&b.0));
        pairs
    } else if let Some(found) = resolve_harness_selection(&p.target_harness, &p.harness_id, &map) {
        vec![found]
    } else {
        return Err(invalid_input(
            "target_harness",
            "DRC 검사할 하네스를 뷰포트에서 클릭하거나 '전체 검사' 옵션을 선택해 주세요.",
        ));
    };

    if targets.is_empty() {
        return Err(invalid_input("target_harness", "검사할 저장된 하네스가 없습니다."));
    }

    let harness_currents = parse_harness_currents(&p.harness_currents, &map)?;

    // 현재 디자인의 모든 바디 목록 조회 (간섭·이격 검사 대상 분리)
    let mut doc_bodies_error: Option<String> = None;
    let all_doc_bodies: Vec<String> = if p.check_interference {
        run_cmd("document.inspect", json!({ "timeline": false, "bodies": "names" }))
            .map_err(|e| doc_bodies_error = Some(format!("{e:?}")))
            .ok()
            .and_then(|d| {
                d.get("bodies").and_then(|v| v.as_array()).map(|arr| {
                    arr.iter()
                        .filter_map(|b| b.as_str().or_else(|| b.get("name").and_then(|n| n.as_str())).map(String::from))
                        .collect()
                })
            })
            .unwrap_or_default()
    } else {
        Vec::new()
    };
    let doc_body_set: HashSet<&str> = all_doc_bodies.iter().map(String::as_str).collect();

    let mut reports: Vec<Value> = Vec::new();
    let mut marker_bodies: Vec<String> = Vec::new();
    let mut total_ng = 0usize;
    let mut total_warn = 0usize;
    let mut total_unchecked = 0usize;
    let doc_snap_markers = if !in_preview {
        run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok()
    } else {
        None
    };

    // 다른 하네스의 중심선은 검사 대상마다 다시 계산하지 않고 재사용합니다.
    // 입력한 전류 하나는 검사 대상이 하나일 때만 씁니다. 여러 하네스에 같은 전류를 적용하지 않습니다.
    let single_target = targets.len() == 1;
    let mut no_current: Vec<String> = Vec::new();
    let mut emi_lines: HashMap<String, Vec<[f64; 3]>> = HashMap::new();
    for (hid, mut rec) in targets {
        // 부하 전류는 하네스마다 따로 저장합니다. 이번에 입력한 값이 저장값보다 우선합니다.
        let entered_a = harness_currents
            .get(&hid)
            .copied()
            .or_else(|| (single_target && p.load_current_a > 0.0).then_some(p.load_current_a));
        let load_a = entered_a.or_else(|| stored_load_current(&rec)).unwrap_or(0.0);
        if let Some(a) = entered_a {
            rec["load_current_a"] = json!(a);
        }
        if load_a <= 0.0 {
            no_current.push(hid.clone());
        }
        // v1.3.7: 재검사 시 기존 DRC 마커 구체가 누적되지 않도록 이전 DRC_{hid}_* 구체를 먼저 정리
        if !in_preview {
            let saved_b: Vec<String> = rec
                .get("drc_marker_bodies")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
                .unwrap_or_default();
            let saved_f: Vec<u64> = rec
                .get("drc_marker_features")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|x| x.as_u64()).collect())
                .unwrap_or_default();
            crate::harness_mod::cleanup_drc_markers_for_harness(
                &hid,
                &saved_b,
                &saved_f,
                doc_snap_markers.as_ref(),
            );
        }
        let mut h_marker_bodies: Vec<String> = Vec::new();
        let mut h_marker_feats: Vec<u64> = Vec::new();
        let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(6.0);
        // 생성·수정과 동일하게 커스텀 규격 ID가 있으면 `wire_spec`보다 우선합니다.
        let wire_spec = rec
            .get("custom_wire_spec_id")
            .and_then(|v| v.as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .or_else(|| rec.get("wire_spec").and_then(|v| v.as_str()))
            .unwrap_or("kiv_1.5sq");
        let duty = rec.get("routing_duty").and_then(|v| v.as_str()).unwrap_or("fixed");
        let override_m = rec.get("bend_mult_override").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let bend_r_mm = rec.get("bend_radius_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let bend_factor = rec.get("bend_factor").and_then(|v| v.as_f64()).unwrap_or(4.0);

        let sizing_mode = rec.get("sizing_mode").and_then(|v| v.as_str()).unwrap_or("wire");
        // 외경 직접 입력(custom)은 전선 규격을 모르므로 남아 있는 `wire_spec` 기본값으로 판정하지 않습니다.
        let spec_resolved = if sizing_mode == "custom" { None } else { find_wire_resolved(wire_spec) };
        let (base_req_r_mm, _) = crate::harness_mod::resolve_effective_bend_radius_ex(
            sizing_mode,
            wire_spec,
            od,
            duty,
            override_m,
            bend_r_mm,
            bend_factor,
        );
        // v1.7.4: 주름관/두꺼운 피복에 `apply_sleeve_bend_radius`가 켜져 있으면 피복 기준 최소 굽힘반경을 DRC에 반영
        let max_sleeve_req_r = rec
            .get("sleeves")
            .and_then(|v| v.as_array())
            .map(|arr| {
                arr.iter()
                    .filter(|s| {
                        s.get("apply_sleeve_bend_radius")
                            .and_then(|v| v.as_bool())
                            .unwrap_or(false)
                    })
                    .filter_map(|s| s.get("sleeve_req_r_mm").and_then(|v| v.as_f64()))
                    .filter(|v| v.is_finite() && *v > 0.0)
                    .fold(0.0_f64, f64::max)
            })
            .unwrap_or(0.0);
        let req_r_mm = base_req_r_mm.max(max_sleeve_req_r);

        let mut h_status = "PASS";
        let mut issues: Vec<String> = Vec::new();
        // 요청했지만 수행하지 못한 검사 목록 (조용히 PASS로 넘어가지 않도록 별도 보고)
        let mut unchecked: Vec<String> = Vec::new();
        let mut min_bend_r_mm: Option<f64> = None;
        let mut worst_bend_pt: Option<[f64; 3]> = None;

        // 1) 최소 굽힘 반경 검사
        if p.check_bend_radius {
            match measure_min_bend(&rec, od * bend_factor.max(1.0)) {
                BendCheck::Straight => {}
                BendCheck::Unknown(why) => unchecked.push(format!("굽힘 반경 검사 불가: {why}")),
                BendCheck::Radius(min_r, wpt) => {
                    min_bend_r_mm = Some((min_r * 100.0).round() / 100.0);
                    worst_bend_pt = Some(wpt);
                    if min_r < od * 0.5 {
                        h_status = "NG";
                        issues.push(format!("자가교차 위험 곡률: R={min_r:.1}mm < 최소허용 {:.1}mm", od * 0.5));
                        if p.show_violation_markers && marker_bodies.len() < 16 {
                            if let Some((m, mf, _)) = spawn_drc_marker(wpt, (od * 0.6).max(2.0), &format!("DRC_{hid}_BendNG"), "#d93025", 1200.0) {
                                marker_bodies.push(m.clone());
                                h_marker_bodies.push(m);
                                if let Some(fid) = mf { h_marker_feats.push(fid); }
                            }
                        }
                    } else if min_r < req_r_mm {
                        if h_status == "PASS" {
                            h_status = "WARN";
                        }
                        issues.push(format!("최소 굽힘반경 미달: R={min_r:.1}mm < 기준 R_min={req_r_mm:.1}mm"));
                        if p.show_violation_markers && marker_bodies.len() < 16 {
                            if let Some((m, mf, _)) = spawn_drc_marker(wpt, (od * 0.55).max(1.8), &format!("DRC_{hid}_BendWarn"), "#f4b400", 600.0) {
                                marker_bodies.push(m.clone());
                                h_marker_bodies.push(m);
                                if let Some(fid) = mf { h_marker_feats.push(fid); }
                            }
                        }
                    }
                }
            }
        }

        // 1-B) v1.18.0: 커넥터 ↔ 전선 단면적 / 심수(2극 극성) 호환성 검사
        {
            let s_fin_drc = rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
            let e_fin_raw = rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
            let wc_drc = rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1) as u32;
            let core_od_drc = rec.get("single_core_od_mm").and_then(|v| v.as_f64()).unwrap_or(od);
            let area_drc = crate::specs::estimate_area_sq(wire_spec, core_od_drc);
            if let Some((lo, hi, conflict, fixed_c, _)) =
                crate::specs::effective_connector_wire_range(s_fin_drc, e_fin_raw)
            {
                if conflict {
                    if h_status == "PASS" { h_status = "WARN"; }
                    issues.push(format!("양단 커넥터 허용 선 굵기 범위 충돌 ({lo:.2}~{hi:.2}SQ 합집합)"));
                } else if area_drc < lo - 1e-4 || area_drc > hi + 1e-4 {
                    if h_status == "PASS" { h_status = "WARN"; }
                    issues.push(format!("커넥터 선 굵기 부적합: {area_drc:.2}SQ (허용 {lo:.2}~{hi:.2}SQ)"));
                }
                if let Some(fc) = fixed_c {
                    if wc_drc != fc {
                        if h_status == "PASS" { h_status = "WARN"; }
                        issues.push(format!("극성 전원 커넥터 심수 불일치: 현재 {wc_drc}C (권장 {fc}C)"));
                    }
                }
            }
            // v1.23.0: VG95234 쉘 사이즈 최대 허용 외피 외경 초과 검사
            let vg_sh_drc = rec
                .get("vg_shell_size")
                .or_else(|| rec.get("vg95234_start_shell"))
                .or_else(|| rec.get("vg95234_end_shell"))
                .and_then(|v| v.as_str())
                .unwrap_or("auto");
            if let Some((_, Some(max_sh_od))) =
                crate::specs::effective_military_shell_od_bounds(s_fin_drc, e_fin_raw, vg_sh_drc)
            {
                if od > max_sh_od + 0.1 {
                    if h_status == "PASS" { h_status = "WARN"; }
                    issues.push(format!(
                        "VG95234 쉘({vg_sh_drc}) 최대 허용 외경 초과: 외피 Ø{od:.1}mm > 최대 Ø{max_sh_od:.1}mm"
                    ));
                }
            }
        }

        // 2) 3D 간섭 & 최소 이격 거리 검사 (`inspect.clearance`)
        let mut overlap_count = 0usize;
        let mut near_count = 0usize;
        let mut min_clearance_found: Option<f64> = None;

        if p.check_interference && all_doc_bodies.is_empty() {
            unchecked.push(match &doc_bodies_error {
                Some(e) => format!("간섭·이격 검사 불가: 바디 목록 조회 실패 ({e})"),
                None => "간섭·이격 검사 불가: 디자인의 바디 목록이 비어 있음".to_string(),
            });
        }
        if p.check_interference && !all_doc_bodies.is_empty() {
            let mut own_bodies: Vec<String> = rec
                .get("all_bodies")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|v| v.as_str().map(String::from)).collect())
                .unwrap_or_default();
            if own_bodies.is_empty() {
                if let Some(b) = rec.get("body").and_then(|v| v.as_str()) {
                    own_bodies.push(b.to_string());
                }
            }
            let live_own: Vec<String> = own_bodies
                .into_iter()
                .filter(|b| doc_body_set.contains(b.as_str()))
                .collect();
            let own_set: HashSet<&str> = live_own.iter().map(String::as_str).collect();
            let against: Vec<String> = all_doc_bodies
                .iter()
                .filter(|b| !own_set.contains(b.as_str()) && !b.starts_with("DRC_") && !b.starts_with("WH_Preview"))
                .cloned()
                .collect();

            if live_own.is_empty() {
                unchecked.push("간섭·이격 검사 불가: 디자인에서 이 하네스의 바디를 찾을 수 없음".to_string());
            }
            if !live_own.is_empty() && !against.is_empty() {
                let clr_req = p.min_clearance_mm.clamp(0.0, 100.0);
                match run_cmd(
                    "inspect.clearance",
                    json!({
                        "bodies": live_own,
                        "against": against,
                        "clearance": clr_req,
                        "min_volume": 0.01
                    }),
                ) {
                    Err(e) => unchecked.push(format!("간섭·이격 검사 불가: inspect.clearance 실패 ({e:?})")),
                    Ok(clr_res) => {
                    if let Some(overlaps) = clr_res.get("overlaps").and_then(|v| v.as_array()) {
                        overlap_count = overlaps.len();
                        for (idx, ov) in overlaps.iter().enumerate() {
                            h_status = "NG";
                            let a = ov.get("a").and_then(|v| v.as_str()).unwrap_or("?");
                            let b = ov.get("b").and_then(|v| v.as_str()).unwrap_or("?");
                            let vol = ov.get("volume_mm3").and_then(|v| v.as_f64()).unwrap_or(0.0);
                            issues.push(format!("3D 간섭 충돌: {a} ↔ {b} ({vol:.2} mm³)"));
                            if idx < 4 && p.show_violation_markers && marker_bodies.len() < 16 {
                                if let Some(cpt) = ov.get("center").and_then(parse_vec3) {
                                    if let Some((m, mf, _)) = spawn_drc_marker(cpt, (od * 0.65).max(2.2), &format!("DRC_{hid}_Clash{}", idx + 1), "#d93025", 1200.0) {
                                        marker_bodies.push(m.clone());
                                        h_marker_bodies.push(m);
                                        if let Some(fid) = mf { h_marker_feats.push(fid); }
                                    }
                                }
                            }
                        }
                    }
                    if let Some(near) = clr_res.get("near").and_then(|v| v.as_array()) {
                        near_count = near.len();
                        for (idx, nr) in near.iter().enumerate() {
                            let d = nr.get("distance_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                            if min_clearance_found.map(|m| d < m).unwrap_or(true) {
                                min_clearance_found = Some((d * 1000.0).round() / 1000.0);
                            }
                            if d < clr_req {
                                if h_status == "PASS" {
                                    h_status = "WARN";
                                }
                                let a = nr.get("a").and_then(|v| v.as_str()).unwrap_or("?");
                                let b = nr.get("b").and_then(|v| v.as_str()).unwrap_or("?");
                                issues.push(format!("이격 부족: {a} ↔ {b} ({d:.2}mm < 기준 {clr_req:.1}mm)"));
                                if idx < 3 && p.show_violation_markers && marker_bodies.len() < 16 {
                                    if let (Some(fa), Some(fb)) = (nr.get("from").and_then(parse_vec3), nr.get("to").and_then(parse_vec3)) {
                                        let mid = [0.5 * (fa[0] + fb[0]), 0.5 * (fa[1] + fb[1]), 0.5 * (fa[2] + fb[2])];
                                        if let Some((m, mf, _)) = spawn_drc_marker(mid, (od * 0.5).max(1.8), &format!("DRC_{hid}_Clr{}", idx + 1), "#f4b400", 600.0) {
                                            marker_bodies.push(m.clone());
                                            h_marker_bodies.push(m);
                                            if let Some(fid) = mf { h_marker_feats.push(fid); }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    }
                }
            }
        }

        // 3) 허용 전류 용량(다심 번들 발열 디레이팅 + 주위 온도 보정) 및 전압 강하(ΔV%) 검토
        let wire_count = rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1).max(1) as u32;
        let single_od = rec
            .get("single_core_od_mm")
            .and_then(|v| v.as_f64())
            .or_else(|| spec_resolved.as_ref().map(|w| w.od_mm))
            .unwrap_or(od);
        let area_sq = spec_resolved
            .as_ref()
            .map(|w| w.area_sq)
            .unwrap_or_else(|| estimate_area_sq(wire_spec, single_od));
        let measured_len = rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let derate_bundle = bundle_derating_factor(wire_count);
        let max_temp_c = spec_resolved.as_ref().map(|w| w.max_temp_c).unwrap_or(70.0);
        let derate_temp = temp_derating_factor(p.ambient_temp_c, max_temp_c);
        let derated_ampacity = spec_resolved
            .as_ref()
            .map(|w| w.ampacity_a * derate_bundle * derate_temp);

        if let Some(ws) = spec_resolved.as_ref().filter(|w| p.ambient_temp_c >= w.max_temp_c) {
            h_status = "NG";
            issues.push(format!(
                "주위 온도 초과: {:.0}°C ≥ {} 허용 온도 {:.0}°C",
                p.ambient_temp_c, ws.label, ws.max_temp_c
            ));
        }

        let mut ampacity_status = "SKIPPED";
        let mut vdrop_v: Option<f64> = None;
        let mut vdrop_pct: Option<f64> = None;
        let mut vdrop_status = "SKIPPED";
        let mut recommended_wire: Option<String> = None;

        let s_fin_for_amp = rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
        let e_fin_for_amp = rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
        let s_gen_drc = rec.get("start_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
        let e_gen_drc = rec.get("end_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
        let mil_s_drc = rec
            .get("mil_start_part")
            .and_then(|v| v.as_str())
            .map(String::from)
            .or_else(|| crate::specs::format_military_part_code(s_fin_for_amp, s_gen_drc, od, wire_count));
        let mil_e_drc = rec
            .get("mil_end_part")
            .and_then(|v| v.as_str())
            .map(String::from)
            .or_else(|| {
                let eff_e = crate::specs::resolve_effective_end_finish(s_fin_for_amp, e_fin_for_amp);
                crate::specs::format_military_part_code(eff_e, e_gen_drc, od, wire_count)
            });

        if load_a > 0.0 {
            if let (Some(ref ws), Some(eff_amp)) = (&spec_resolved, derated_ampacity) {
                if load_a > eff_amp {
                    h_status = "NG";
                    ampacity_status = "OVERLOAD";
                    issues.push(format!(
                        "전류 용량 초과(디레이팅 반영): 부하 {:.1}A > {} 유효허용전류 {:.1}A (단선 {:.1}A × {}심 {:.2} × {:.0}°C {:.2})",
                        load_a, ws.label, eff_amp, ws.ampacity_a, wire_count, derate_bundle, p.ambient_temp_c, derate_temp
                    ));
                } else if load_a > eff_amp * 0.8 {
                    if h_status == "PASS" {
                        h_status = "WARN";
                    }
                    ampacity_status = "HIGH_LOAD";
                    issues.push(format!(
                        "전류 부하율 80% 초과(디레이팅 반영): {:.1}A / 유효 {:.1}A",
                        load_a, eff_amp
                    ));
                } else {
                    ampacity_status = "OK";
                }
            }
            if let Some((_, _, _, _, Some(conn_amp))) =
                crate::specs::effective_connector_wire_range(s_fin_for_amp, e_fin_for_amp)
            {
                if load_a > conn_amp {
                    h_status = "NG";
                    ampacity_status = "OVERLOAD";
                    issues.push(format!(
                        "커넥터 정격 전류 초과: 부하 {:.1}A > 커넥터 정격 {:.1}A",
                        load_a, conn_amp
                    ));
                } else if load_a > conn_amp * 0.8 && ampacity_status != "OVERLOAD" {
                    if h_status == "PASS" {
                        h_status = "WARN";
                    }
                    if ampacity_status == "SKIPPED" || ampacity_status == "OK" {
                        ampacity_status = "HIGH_LOAD";
                    }
                    issues.push(format!(
                        "커넥터 전류 부하율 80% 초과: {:.1}A / 정격 {:.1}A",
                        load_a, conn_amp
                    ));
                }
            }
            if spec_resolved.is_none() {
                unchecked.push(if sizing_mode == "custom" {
                    "허용 전류·전압 강하 검사 불가: 외경 직접 입력 전선이라 규격을 알 수 없음".to_string()
                } else {
                    format!("허용 전류·전압 강하 검사 불가: 등록되지 않은 전선 규격 '{wire_spec}'")
                });
            }
            // 단면적을 모르면 전압 강하도 추정값으로 판정하지 않습니다.
            let can_check_vdrop = spec_resolved.is_some() && p.system_voltage_v > 0.5;
            if measured_len <= 1.0 && can_check_vdrop {
                unchecked.push("전압 강하 검사 불가: 저장된 배선 길이가 없음".to_string());
            }
            if measured_len > 1.0 && can_check_vdrop {
                let (dv, pct, rec_sp) = compute_voltage_drop(
                    load_a,
                    measured_len,
                    area_sq,
                    p.system_voltage_v,
                    p.ambient_temp_c,
                    p.max_vdrop_pct.clamp(0.5, 20.0),
                );
                vdrop_v = Some((dv * 1000.0).round() / 1000.0);
                vdrop_pct = Some((pct * 100.0).round() / 100.0);
                if pct > p.max_vdrop_pct.clamp(0.5, 20.0) {
                    if pct > p.max_vdrop_pct * 1.5 {
                        h_status = "NG";
                    } else if h_status == "PASS" {
                        h_status = "WARN";
                    }
                    vdrop_status = "EXCEEDED";
                    recommended_wire = rec_sp.map(String::from);
                    issues.push(format!(
                        "전압 강하 초과: ΔV={dv:.2}V ({pct:.2}% > 기준 {:.1}%, {:.0}V/{:.1}A/{:.0}mm){}",
                        p.max_vdrop_pct,
                        p.system_voltage_v,
                        load_a,
                        measured_len,
                        rec_sp.map(|s| format!(" → 권장 규격: {s}")).unwrap_or_default()
                    ));
                } else {
                    vdrop_status = "OK";
                }
            }
        }

        // 4) 전원선 ↔ 신호/통신선 3D EMI 최소 이격 검사
        let mut emi_violations: Vec<Value> = Vec::new();
        if p.check_emi_separation && map.len() >= 2 {
            let my_shielded = spec_resolved.as_ref().map(|w| w.shielded).unwrap_or(false);
            let my_role = classify_emi_role(&rec, load_a, area_sq, my_shielded);
            if my_role == "power" || my_role == "signal" {
                let my_line = emi_centerline(&rec);
                if my_line.len() >= 2 {
                    let my_parent = rec.get("parent_harness_id").and_then(|v| v.as_str());
                    for (oid, orec) in &map {
                        if oid == &hid
                            || my_parent == Some(oid.as_str())
                            || orec.get("parent_harness_id").and_then(|v| v.as_str()) == Some(hid.as_str())
                        {
                            continue;
                        }
                        let ospec = orec.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("kiv_1.5sq");
                        let o_res = find_wire_resolved(ospec);
                        let o_area = o_res.as_ref().map(|w| w.area_sq).unwrap_or(1.5);
                        let o_shield = o_res.as_ref().map(|w| w.shielded).unwrap_or(false);
                        let o_role = classify_emi_role(
                            orec,
                            harness_currents.get(oid).copied().or_else(|| stored_load_current(orec)).unwrap_or(0.0),
                            o_area,
                            o_shield,
                        );
                        if !((my_role == "power" && o_role == "signal") || (my_role == "signal" && o_role == "power")) {
                            continue;
                        }
                        let o_od = orec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(4.0);
                        let req_emi = if my_shielded || o_shield {
                            (p.emi_min_clearance_mm * 0.4).max(5.0)
                        } else {
                            p.emi_min_clearance_mm.max(5.0)
                        };
                        let o_line = emi_lines.entry(oid.clone()).or_insert_with(|| emi_centerline(orec));
                        let cutoff = req_emi + 0.5 * (od + o_od);
                        if let Some((center_d, mid_pt)) = min_dist_between_polylines(&my_line, o_line, cutoff) {
                            let surface_d = (center_d - 0.5 * (od + o_od)).max(0.0);
                            if surface_d < req_emi {
                                if h_status == "PASS" {
                                    h_status = "WARN";
                                }
                                issues.push(format!(
                                    "EMI 전원↔신호 이격 부족: {hid}({my_role}) ↔ {oid}({o_role}) 표면거리 {surface_d:.1}mm < 기준 {req_emi:.1}mm"
                                ));
                                emi_violations.push(json!({
                                    "other_harness_id": oid,
                                    "surface_distance_mm": (surface_d * 10.0).round() / 10.0,
                                    "required_mm": req_emi,
                                    "midpoint": mid_pt
                                }));
                                if p.show_violation_markers && marker_bodies.len() < 16 {
                                    if let Some((m, mf, _)) = spawn_drc_marker(mid_pt, (od * 0.55).max(2.0), &format!("DRC_{hid}_EMI_{oid}"), "#8e24aa", 800.0) {
                                        marker_bodies.push(m.clone());
                                        h_marker_bodies.push(m);
                                        if let Some(fid) = mf { h_marker_feats.push(fid); }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        if h_status == "PASS" && !unchecked.is_empty() {
            h_status = STATUS_INCOMPLETE;
        }
        let mut glow_wire_applied = false;
        let mut tinted_body: Option<String> = None;
        if p.show_violation_markers && matches!(h_status, "NG" | "WARN") {
            let wire_body_opt = rec
                .get("jacket_body")
                .or_else(|| rec.get("body"))
                .and_then(|v| v.as_str());
            if let Some(wb) = wire_body_opt.filter(|s| !s.is_empty()) {
                let (glow_col, glow_str) = if h_status == "NG" {
                    ("#d93025", 900.0)
                } else {
                    ("#f4b400", 400.0)
                };
                glow_wire_applied = assign_drc_glow_appearance(&[wb], glow_col, glow_str);
                tinted_body = Some(wb.to_string());
            }
        }
        let cur_body = rec
            .get("jacket_body")
            .or_else(|| rec.get("body"))
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(String::from);
        if !in_preview && tinted_body.is_none() && was_tinted_by_drc(&rec, cur_body.as_deref()) {
            // 이전 검사에서 빨강/노랑으로 칠한 배선을 원래 색으로 되돌립니다.
            let jacket_color = rec.get("jacket_color").and_then(|v| v.as_str()).unwrap_or("auto");
            let hex = crate::harness_mod::base_cable_color_hex(&rec, jacket_color);
            let _ = run_cmd("appearance.assign", json!({ "bodies": [cur_body], "color": hex }));
        }

        if h_status == "NG" {
            total_ng += 1;
        } else if h_status == "WARN" {
            total_warn += 1;
        }
        if !unchecked.is_empty() {
            total_unchecked += 1;
        }

        let drc_summary = json!({
            "harness_id": hid,
            "display_name": crate::harness_mod::harness_display_label(&hid, &rec),
            "mil_start_part": mil_s_drc,
            "mil_end_part": mil_e_drc,
            "status": h_status,
            "drc_glow_applied": glow_wire_applied,
            "req_r_mm": (req_r_mm * 100.0).round() / 100.0,
            "min_bend_r_mm": min_bend_r_mm,
            "worst_bend_point": worst_bend_pt,
            "overlap_count": overlap_count,
            "near_count": near_count,
            "min_clearance_mm": min_clearance_found,
            "load_current_a": load_a,
            "max_temp_c": spec_resolved.as_ref().map(|w| w.max_temp_c),
            "ampacity_status": ampacity_status,
            "derated_ampacity_a": derated_ampacity.map(|v| (v * 10.0).round() / 10.0),
            "bundle_derating": derate_bundle,
            "vdrop_v": vdrop_v,
            "vdrop_pct": vdrop_pct,
            "vdrop_status": vdrop_status,
            "recommended_wire": recommended_wire,
            "emi_violations": emi_violations,
            "issues": issues,
            "unchecked": unchecked
        });

        if !in_preview {
            rec["drc_marker_bodies"] = json!(h_marker_bodies);
            rec["drc_marker_features"] = json!(h_marker_feats);
            rec["drc_tinted_body"] = json!(tinted_body.unwrap_or_default());
            if p.update_harness_status {
                rec["overall_status"] = json!(h_status);
                rec["drc_report"] = drc_summary.clone();
            }
            save_harness_record_inner(&hid, rec, in_preview);
        }

        log_msg(
            if h_status == "NG" || !unchecked.is_empty() {
                Level::Warn
            } else {
                Level::Info
            },
            &format!(
                "[Harness-DRC] {hid} => {h_status} | 간섭={overlap_count}건, 이격미달={near_count}건, 최소R={:?}mm(기준 {req_r_mm:.1}mm) | {}{}",
                min_bend_r_mm,
                if !issues.is_empty() {
                    issues.join(" ; ")
                } else if unchecked.is_empty() {
                    "이상 없음".to_string()
                } else {
                    "발견된 위반 없음".to_string()
                },
                if unchecked.is_empty() { String::new() } else { format!(" | ⚠ {}", unchecked.join(" ; ")) }
            ),
        );
        reports.push(drc_summary);
    }

    let overall = if total_ng > 0 {
        "NG"
    } else if total_warn > 0 {
        "WARN"
    } else if total_unchecked > 0 {
        STATUS_INCOMPLETE
    } else {
        "PASS"
    };

    let any_current = no_current.len() < reports.len();
    if !single_target && p.load_current_a > 0.0 {
        log_msg(
            Level::Warn,
            "[Harness-DRC] 전체 검사에서는 한 전류를 모든 하네스에 적용하지 않습니다. '하네스별 전류'에 H_R1=40 형식으로 입력해 주세요.",
        );
    }
    if any_current && !no_current.is_empty() {
        log_msg(
            Level::Info,
            &format!("[Harness-DRC] 부하 전류가 없어 전류·전압 강하를 검사하지 않은 하네스: {}", no_current.join(", ")),
        );
    }

    Ok(json!({
        "status": "ok",
        "mode": "check_harness_drc",
        "no_current_harnesses": no_current,
        "preview": in_preview,
        "overall_status": overall,
        "checked_count": reports.len(),
        "ng_count": total_ng,
        "warn_count": total_warn,
        "unchecked_count": total_unchecked,
        "marker_bodies": marker_bodies,
        "reports": reports
    })
    .to_string())
}
