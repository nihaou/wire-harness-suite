//! SolidCraft 와이어 하네스 설계 규칙 검사 (DRC: 간섭 · 이격 · 굽힘반경 · 번들 디레이팅 전류 · 전압강하 ΔV% · EMI 분리, v1.0.0)
//! - SolidCraft `inspect.clearance`로 3D 간섭(충돌 체적) 및 주변 부품과의 최소 이격 거리를 정밀 검사합니다.
//! - 3D 중심선(`auto_spline_3d`/`control_spline_3d`/`polyline_fillet`) Menger 곡률로 최소 굽힘 반경(`R_min`) 위반 지점을 추출합니다.
//! - IEC 60364 다심 묶음 발열 디레이팅 + 주위 온도 보정 허용전류, 실측 선장 기반 전압강하(ΔV / %) + 권장 굵기 제안,
//!   및 전원선↔신호/통신선 3D EMI 최소 이격 검사를 수행합니다.

use std::collections::HashSet;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::harness_mod::{
    dist3, invalid_input, is_preview_mode, load_harness_records, log_msg, parse_vec3,
    resolve_harness_selection, run_cmd, sanitize_dialog_text, save_harness_record_inner,
};
use crate::host::{Level, PluginError};
use crate::specs::{estimate_area_sq, find_wire_resolved, WIRE_TABLE};
use crate::strip_engine::{compute_min_curvature_radius, sample_centerline_for_kind};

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

/// 주위 온도 보정 계수 (기준 30°C, PVC 도체 최고 허용 70°C)
pub(crate) fn temp_derating_factor(ambient_c: f64) -> f64 {
    let t = ambient_c.clamp(-20.0, 65.0);
    (((70.0 - t) / 40.0).max(0.1)).sqrt().clamp(0.35, 1.22)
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

fn min_dist_between_polylines(a: &[[f64; 3]], b: &[[f64; 3]]) -> Option<(f64, [f64; 3])> {
    if a.is_empty() || b.is_empty() {
        return None;
    }
    let step_a = (a.len() / 24).max(1);
    let step_b = (b.len() / 24).max(1);
    let mut best_d = f64::INFINITY;
    let mut best_mid = a[0];
    for pa in a.iter().step_by(step_a) {
        for pb in b.iter().step_by(step_b) {
            let d = dist3(*pa, *pb);
            if d < best_d {
                best_d = d;
                best_mid = [0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]), 0.5 * (pa[2] + pb[2])];
            }
        }
    }
    if best_d.is_finite() { Some((best_d, best_mid)) } else { None }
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
        let msg = format!("전체 DRC 검사 대상: 총 {}개 하네스 (간섭·이격·굽힘반경 일괄 검사)", map.len());
        patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 260) }));
    } else if let Some((hid, rec)) = resolve_harness_selection(&target_harness, manual_id, &map) {
        if hid.chars().count() <= 80 {
            patch.insert("harness_id".to_string(), json!({ "value": hid }));
        }
        let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let prev = rec.get("overall_status").and_then(|v| v.as_str()).unwrap_or("PASS");
        let msg = format!("검사 대상: {hid} (외피 Ø{od:.1}mm, 현재 판정: {prev})");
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

    // 현재 디자인의 모든 바디 목록 조회 (간섭·이격 검사 대상 분리)
    let all_doc_bodies: Vec<String> = if p.check_interference {
        run_cmd("document.inspect", json!({ "timeline": false, "bodies": "names" }))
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
    let doc_snap_markers = if !in_preview {
        run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok()
    } else {
        None
    };

    for (hid, mut rec) in targets {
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
        let wire_spec = rec.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("kiv_1.5sq");
        let duty = rec.get("routing_duty").and_then(|v| v.as_str()).unwrap_or("fixed");
        let override_m = rec.get("bend_mult_override").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let bend_r_mm = rec.get("bend_radius_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let bend_factor = rec.get("bend_factor").and_then(|v| v.as_f64()).unwrap_or(4.0);
        let route_kind = rec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d");

        let sizing_mode = rec.get("sizing_mode").and_then(|v| v.as_str()).unwrap_or("wire");
        let spec_resolved = find_wire_resolved(wire_spec);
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
        let mut min_bend_r_mm: Option<f64> = None;
        let mut worst_bend_pt: Option<[f64; 3]> = None;

        // 1) 최소 굽힘 반경 검사
        if p.check_bend_radius {
            let pts: Vec<[f64; 3]> = rec
                .get("spline_points")
                .or_else(|| rec.get("base_waypoints"))
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(parse_vec3).collect())
                .unwrap_or_default();
            if pts.len() >= 3 {
                let (samples, _) = sample_centerline_for_kind(&pts, route_kind);
                if let Some((min_r, wpt)) = compute_min_curvature_radius(&samples) {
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

            if !live_own.is_empty() && !against.is_empty() {
                let clr_req = p.min_clearance_mm.clamp(0.0, 100.0);
                if let Ok(clr_res) = run_cmd(
                    "inspect.clearance",
                    json!({
                        "bodies": live_own,
                        "against": against,
                        "clearance": clr_req,
                        "min_volume": 0.01
                    }),
                ) {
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
        let derate_temp = temp_derating_factor(p.ambient_temp_c);
        let derated_ampacity = spec_resolved
            .as_ref()
            .map(|w| w.ampacity_a * derate_bundle * derate_temp);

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

        if p.load_current_a > 0.0 {
            if let (Some(ref ws), Some(eff_amp)) = (&spec_resolved, derated_ampacity) {
                if p.load_current_a > eff_amp {
                    h_status = "NG";
                    ampacity_status = "OVERLOAD";
                    issues.push(format!(
                        "전류 용량 초과(디레이팅 반영): 부하 {:.1}A > {} 유효허용전류 {:.1}A (단선 {:.1}A × {}심 {:.2} × {:.0}°C {:.2})",
                        p.load_current_a, ws.label, eff_amp, ws.ampacity_a, wire_count, derate_bundle, p.ambient_temp_c, derate_temp
                    ));
                } else if p.load_current_a > eff_amp * 0.8 {
                    if h_status == "PASS" {
                        h_status = "WARN";
                    }
                    ampacity_status = "HIGH_LOAD";
                    issues.push(format!(
                        "전류 부하율 80% 초과(디레이팅 반영): {:.1}A / 유효 {:.1}A",
                        p.load_current_a, eff_amp
                    ));
                } else {
                    ampacity_status = "OK";
                }
            }
            if let Some((_, _, _, _, Some(conn_amp))) =
                crate::specs::effective_connector_wire_range(s_fin_for_amp, e_fin_for_amp)
            {
                if p.load_current_a > conn_amp {
                    h_status = "NG";
                    ampacity_status = "OVERLOAD";
                    issues.push(format!(
                        "커넥터 정격 전류 초과: 부하 {:.1}A > 커넥터 정격 {:.1}A",
                        p.load_current_a, conn_amp
                    ));
                } else if p.load_current_a > conn_amp * 0.8 && ampacity_status != "OVERLOAD" {
                    if h_status == "PASS" {
                        h_status = "WARN";
                    }
                    if ampacity_status == "SKIPPED" || ampacity_status == "OK" {
                        ampacity_status = "HIGH_LOAD";
                    }
                    issues.push(format!(
                        "커넥터 전류 부하율 80% 초과: {:.1}A / 정격 {:.1}A",
                        p.load_current_a, conn_amp
                    ));
                }
            }
            if measured_len > 1.0 && p.system_voltage_v > 0.5 {
                let (dv, pct, rec_sp) = compute_voltage_drop(
                    p.load_current_a,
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
                        p.load_current_a,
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
            let my_role = classify_emi_role(&rec, p.load_current_a, area_sq, my_shielded);
            if my_role == "power" || my_role == "signal" {
                let my_pts: Vec<[f64; 3]> = rec
                    .get("spline_points")
                    .or_else(|| rec.get("base_waypoints"))
                    .and_then(|v| v.as_array())
                    .map(|a| a.iter().filter_map(parse_vec3).collect())
                    .unwrap_or_default();
                if my_pts.len() >= 2 {
                    let (my_samp, _) = sample_centerline_for_kind(&my_pts, route_kind);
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
                        let o_role = classify_emi_role(orec, 0.0, o_area, o_shield);
                        if !((my_role == "power" && o_role == "signal") || (my_role == "signal" && o_role == "power")) {
                            continue;
                        }
                        let opts: Vec<[f64; 3]> = orec
                            .get("spline_points")
                            .or_else(|| orec.get("base_waypoints"))
                            .and_then(|v| v.as_array())
                            .map(|a| a.iter().filter_map(parse_vec3).collect())
                            .unwrap_or_default();
                        if opts.len() < 2 {
                            continue;
                        }
                        let okind = orec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d");
                        let (osamp, _) = sample_centerline_for_kind(&opts, okind);
                        let o_od = orec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(4.0);
                        let req_emi = if my_shielded || o_shield {
                            (p.emi_min_clearance_mm * 0.4).max(5.0)
                        } else {
                            p.emi_min_clearance_mm.max(5.0)
                        };
                        if let Some((center_d, mid_pt)) = min_dist_between_polylines(&my_samp, &osamp) {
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

        let mut glow_wire_applied = false;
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
            }
        }

        if h_status == "NG" {
            total_ng += 1;
        } else if h_status == "WARN" {
            total_warn += 1;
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
            "ampacity_status": ampacity_status,
            "derated_ampacity_a": derated_ampacity.map(|v| (v * 10.0).round() / 10.0),
            "bundle_derating": derate_bundle,
            "vdrop_v": vdrop_v,
            "vdrop_pct": vdrop_pct,
            "vdrop_status": vdrop_status,
            "recommended_wire": recommended_wire,
            "emi_violations": emi_violations,
            "issues": issues
        });

        if !in_preview {
            rec["drc_marker_bodies"] = json!(h_marker_bodies);
            rec["drc_marker_features"] = json!(h_marker_feats);
            if p.update_harness_status {
                rec["overall_status"] = json!(h_status);
                rec["drc_report"] = drc_summary.clone();
            }
            save_harness_record_inner(&hid, rec, in_preview);
        }

        log_msg(
            if h_status == "NG" {
                Level::Warn
            } else {
                Level::Info
            },
            &format!(
                "[Harness-DRC] {hid} => {h_status} | 간섭={overlap_count}건, 이격미달={near_count}건, 최소R={:?}mm(기준 {req_r_mm:.1}mm) | {}",
                min_bend_r_mm,
                if issues.is_empty() { "이상 없음".to_string() } else { issues.join(" ; ") }
            ),
        );
        reports.push(drc_summary);
    }

    let overall = if total_ng > 0 {
        "NG"
    } else if total_warn > 0 {
        "WARN"
    } else {
        "PASS"
    };

    Ok(json!({
        "status": "ok",
        "mode": "check_harness_drc",
        "preview": in_preview,
        "overall_status": overall,
        "checked_count": reports.len(),
        "ng_count": total_ng,
        "warn_count": total_warn,
        "marker_bodies": marker_bodies,
        "reports": reports
    })
    .to_string())
}
