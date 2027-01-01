//! SolidCraft 와이어 극성·분리 배선 플러그인 (wire-polarity v0.3.4)
//! - + / - 극성 및 추가 가닥 자동 색상 지정(`appearance.assign`), 자동 ID 채번,
//!   보조 스케치 숨김·바디 폴더 그룹화, `delete-harness`/`export-harness-bom` 완전 연동을 지원합니다.

use serde::Deserialize;
use serde_json::{json, Value};
use crate::harness_mod::{
    group_harness_bodies, group_harness_timeline, hide_sketches_in_browser, load_harness_records,
    load_polarity_records, resolve_harness_selection, resolve_waypoint, ResolveContext,
};
use crate::host::{self, CommandFailure, FieldFailure, Level, PluginError};
use crate::strip_engine::JACKET_COLOR_HEX;

#[derive(Debug, Deserialize)]
struct RouteSplitCoresParams {
    #[serde(default)]
    harness_id: String,
    #[serde(default = "default_strip")]
    strip_start_mm: f64,
    #[serde(default = "default_strip")]
    strip_end_mm: f64,
    #[serde(default = "default_true")]
    create_jacket_trunk: bool,
    #[serde(default = "default_jacket_od")]
    jacket_od_mm: f64,
    #[serde(default = "default_core_od")]
    core_od_mm: f64,
    #[serde(default = "default_plus_tag")]
    plus_color_tag: String,
    core_plus_points: Vec<Value>,
    #[serde(default = "default_minus_tag")]
    minus_color_tag: String,
    core_minus_points: Vec<Value>,
    #[serde(default = "default_spline")]
    curve_mode: String,
    #[serde(default = "default_true")]
    assign_colors: bool,
    #[serde(default)]
    hide_helper_sketches: bool,
    #[serde(default)]
    group_bodies: bool,
    #[serde(default)]
    group_timeline: bool,
    #[serde(default = "default_true")]
    preview_markers: bool,
}

#[derive(Debug, Deserialize)]
struct AddBranchCoreParams {
    #[serde(default)]
    target_harness: Vec<Value>,
    #[serde(default)]
    harness_id: String,
    #[serde(default = "default_gnd")]
    polarity_role: String,
    #[serde(default = "default_core_od")]
    core_od_mm: f64,
    #[serde(default = "default_strip")]
    strip_start_mm: f64,
    #[serde(default = "default_strip")]
    strip_end_mm: f64,
    #[serde(default = "default_true")]
    assign_colors: bool,
    #[serde(default)]
    hide_helper_sketches: bool,
    branch_points: Vec<Value>,
}

fn default_true() -> bool { true }
fn default_strip() -> f64 { 12.0 }
fn default_jacket_od() -> f64 { 9.0 }
fn default_core_od() -> f64 { 2.4 }
fn default_plus_tag() -> String { "RED".to_string() }
fn default_minus_tag() -> String { "BLK".to_string() }
fn default_spline() -> String { "spline".to_string() }
fn default_gnd() -> String { "GND".to_string() }

fn color_hex_for_tag(tag: &str) -> &'static str {
    match tag.to_ascii_uppercase().as_str() {
        "RED" | "AUX_PLUS" => "#d93025",
        "BRN" => "#6d4c41",
        "ORN" | "SIG_B" => "#ef6c00",
        "BLK" => "#1c2026",
        "BLU" | "SIG_A" => "#1a73e8",
        "GRY" | "SHIELD" => "#80868b",
        "GND" => "#43a047",
        _ => "#5f6368",
    }
}

fn invalid_input(field: &str, reason: impl Into<String>) -> PluginError {
    PluginError::InvalidInput(FieldFailure {
        field: field.to_string(),
        reason: reason.into(),
    })
}

fn log_msg(level: Level, msg: &str) {
    host::log(level, msg);
}

fn run_cmd(cmd: &str, args: Value) -> Result<Value, PluginError> {
    let raw = host::run_command(cmd, &args.to_string())?;
    if raw.trim().is_empty() {
        return Ok(json!({}));
    }
    serde_json::from_str::<Value>(&raw).map_err(|e| {
        PluginError::CommandFailed(CommandFailure {
            command: cmd.to_string(),
            reason: format!("JSON 파싱 실패: {e}"),
        })
    })
}

fn is_preview_mode() -> bool {
    run_cmd("plugin.preview", json!({}))
        .ok()
        .and_then(|v| v.get("preview").and_then(|b| b.as_bool()))
        .unwrap_or(false)
}

fn parse_point_xyz(v: &Value) -> Option<[f64; 3]> {
    let pt = v.get("point").or_else(|| v.get("position"))?;
    let arr = pt.as_array()?;
    if arr.len() < 3 { return None; }
    let x = arr[0].as_f64()?;
    let y = arr[1].as_f64()?;
    let z = arr[2].as_f64()?;
    if x.is_finite() && y.is_finite() && z.is_finite() { Some([x, y, z]) } else { None }
}

fn resolve_points_3d(items: &[Value]) -> Vec<[f64; 3]> {
    let mut ctx = ResolveContext::default();
    let mut pts = Vec::with_capacity(items.len());
    for (i, item) in items.iter().enumerate() {
        if let Some(p) = parse_point_xyz(item) {
            pts.push(p);
        } else if let Some(wp) = resolve_waypoint(item, i, "center", "nearest_end", &mut ctx) {
            pts.push(wp.point);
        }
    }
    pts
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn polyline_length(pts: &[[f64; 3]]) -> f64 {
    pts.windows(2).map(|w| dist3(w[0], w[1])).sum()
}

/// 양 끝단 탈피 길이(strip_start_mm, strip_end_mm)만큼 안쪽으로 당긴 외피 구간 좌표 계산
fn trim_jacket_span(pts: &[[f64; 3]], strip_start: f64, strip_end: f64) -> Option<Vec<[f64; 3]>> {
    if pts.len() < 2 { return None; }
    let total = polyline_length(pts);
    let s0 = strip_start.max(0.0);
    let s1 = strip_end.max(0.0);
    if s0 + s1 >= total - 1.0 { return None; }
    let end_dist = total - s1;
    let mut out: Vec<[f64; 3]> = Vec::new();
    let mut acc = 0.0_f64;
    for w in pts.windows(2) {
        let seg_len = dist3(w[0], w[1]);
        if seg_len < 1e-6 { continue; }
        let next = acc + seg_len;
        let interp = |s: f64| {
            let t = ((s - acc) / seg_len).clamp(0.0, 1.0);
            [
                w[0][0] + (w[1][0] - w[0][0]) * t,
                w[0][1] + (w[1][1] - w[0][1]) * t,
                w[0][2] + (w[1][2] - w[0][2]) * t,
            ]
        };
        if out.is_empty() && s0 >= acc - 1e-6 && s0 <= next + 1e-6 {
            out.push(interp(s0));
        }
        if next > s0 + 0.3 && next < end_dist - 0.3 {
            out.push(w[1]);
        }
        if end_dist >= acc - 1e-6 && end_dist <= next + 1e-6 {
            out.push(interp(end_dist));
            break;
        }
        acc = next;
    }
    if out.len() >= 2 { Some(out) } else { None }
}

fn next_polarity_id() -> String {
    let pmap = load_polarity_records();
    let mut max_n = 0u64;
    for k in pmap.keys() {
        if let Some(rest) = k.strip_prefix("POL_R") {
            if let Ok(n) = rest.parse::<u64>() {
                if n > max_n {
                    max_n = n;
                }
            }
        }
    }
    format!("POL_R{}", max_n + 1)
}

fn draw_core_pipe(
    name: &str,
    pts: &[[f64; 3]],
    od_mm: f64,
    curve_mode: &str,
) -> Result<(Value, Vec<u64>, String, f64), PluginError> {
    let sk_name = format!("{name}_Sk");
    let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
    let mut sk_ref = sk_res.get("sketch").cloned().unwrap_or_else(|| json!(sk_name));
    let pts_json: Vec<Value> = pts.iter().map(|p| json!([p[0], p[1], p[2]])).collect();
    let cmd = if curve_mode == "polyline" || pts.len() == 2 {
        "sketch.line3d"
    } else {
        "sketch.spline3d"
    };
    let crv_res = run_cmd(cmd, json!({ "points": pts_json }));
    let fin_res = run_cmd("sketch.finish", json!({}));
    let crv_val = crv_res?;
    let fin_val = fin_res?;
    let curves: Vec<String> = crv_val
        .get("curves")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
        .unwrap_or_default();
    if sk_ref.is_string() {
        if let Some(fin_id) = fin_val.get("sketch").filter(|v| v.is_number()) {
            sk_ref = fin_id.clone();
        }
    }

    let mut feats: Vec<u64> = Vec::new();
    if let Some(sid) = sk_ref.as_u64() {
        feats.push(sid);
    }

    let rounded_od = (od_mm * 10000.0).round() / 10000.0;
    let pipe_res = run_cmd(
        "solid.pipe",
        json!({
            "path_sketch": sk_ref,
            "path": curves,
            "diameter": format!("{rounded_od} mm"),
            "operation": "new",
            "body_name": name,
            "name": name
        }),
    )?;
    if let Some(fid) = pipe_res.get("feature").and_then(|v| v.as_u64()) {
        if !feats.contains(&fid) {
            feats.push(fid);
        }
    }
    let actual_body = pipe_res
        .get("created_bodies")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|v| v.as_str())
        .unwrap_or(name)
        .to_string();
    Ok((sk_ref, feats, actual_body, polyline_length(pts)))
}

fn route_split_cores(p: &RouteSplitCoresParams) -> Result<String, PluginError> {
    let plus_pts = resolve_points_3d(&p.core_plus_points);
    let minus_pts = resolve_points_3d(&p.core_minus_points);
    if plus_pts.len() < 2 {
        return Err(invalid_input("core_plus_points", "+ 극성 경로 점을 2개 이상 선택해 주세요."));
    }
    if minus_pts.len() < 2 {
        return Err(invalid_input("core_minus_points", "- 극성 경로 점을 2개 이상 선택해 주세요."));
    }

    let in_preview = is_preview_mode();
    let hid = if p.harness_id.trim().is_empty() {
        next_polarity_id()
    } else {
        p.harness_id.trim().to_string()
    };

    if in_preview && p.preview_markers {
        for (tag, pts) in [("PLUS", &plus_pts), ("MINUS", &minus_pts)] {
            for (i, pt) in [pts[0], *pts.last().unwrap()].iter().enumerate() {
                let _ = run_cmd(
                    "solid.sphere",
                    json!({
                        "radius": (p.core_od_mm * 0.6).max(0.5),
                        "center": pt,
                        "operation": "new",
                        "body_name": format!("{hid}_{tag}_Tip{}", i + 1)
                    }),
                );
            }
        }
    }

    let mut owned_sketches: Vec<Value> = Vec::new();
    let mut owned_features: Vec<u64> = Vec::new();
    let mut all_bodies: Vec<String> = Vec::new();

    let (plus_sk, plus_feats, plus_body, plus_len) = draw_core_pipe(
        &format!("{hid}_PLUS_{}", p.plus_color_tag),
        &plus_pts,
        p.core_od_mm,
        &p.curve_mode,
    )?;
    owned_sketches.push(plus_sk);
    owned_features.extend(plus_feats);
    all_bodies.push(plus_body.clone());

    let (minus_sk, minus_feats, minus_body, minus_len) = draw_core_pipe(
        &format!("{hid}_MINUS_{}", p.minus_color_tag),
        &minus_pts,
        p.core_od_mm,
        &p.curve_mode,
    )?;
    owned_sketches.push(minus_sk);
    owned_features.extend(minus_feats);
    all_bodies.push(minus_body.clone());

    let mut jacket_body: Option<String> = None;
    let mut jacket_sketch: Option<Value> = None;
    if p.create_jacket_trunk {
        if let Some(trimmed) = trim_jacket_span(&plus_pts, p.strip_start_mm, p.strip_end_mm) {
            let (jsk, jfeats, jbody, _) = draw_core_pipe(
                &format!("{hid}_JACKET"),
                &trimmed,
                p.jacket_od_mm,
                &p.curve_mode,
            )?;
            jacket_sketch = Some(jsk.clone());
            owned_sketches.push(jsk);
            owned_features.extend(jfeats);
            all_bodies.push(jbody.clone());
            jacket_body = Some(jbody);
        } else {
            log_msg(
                Level::Warn,
                "[Polarity] 탈피 길이가 총 경로 길이 이상이어서 외피 트렁크를 생략했습니다.",
            );
        }
    }

    if p.assign_colors {
        let _ = run_cmd(
            "appearance.assign",
            json!({ "bodies": [&plus_body], "color": color_hex_for_tag(&p.plus_color_tag) }),
        );
        let _ = run_cmd(
            "appearance.assign",
            json!({ "bodies": [&minus_body], "color": color_hex_for_tag(&p.minus_color_tag) }),
        );
        if let Some(ref jb) = jacket_body {
            let _ = run_cmd(
                "appearance.assign",
                json!({ "bodies": [jb], "color": JACKET_COLOR_HEX }),
            );
        }
    }

    if p.hide_helper_sketches {
        hide_sketches_in_browser(&owned_sketches);
    }

    let body_group = if p.group_bodies {
        group_harness_bodies(&format!("{hid} · Polarity"), &all_bodies, in_preview)
    } else {
        None
    };
    let timeline_group = if p.group_timeline {
        group_harness_timeline(&format!("{hid} · Polarity"), &owned_features, in_preview)
    } else {
        None
    };

    if !in_preview {
        let patch = json!({
            "polarity_harnesses": {
                (hid.as_str()): {
                    "harness_id": hid,
                    "owns_primary_sketch": true,
                    "strip_start_mm": p.strip_start_mm,
                    "strip_end_mm": p.strip_end_mm,
                    "jacket_od_mm": p.jacket_od_mm,
                    "core_od_mm": p.core_od_mm,
                    "plus": { "color": p.plus_color_tag, "body": plus_body, "length_mm": plus_len, "points": plus_pts },
                    "minus": { "color": p.minus_color_tag, "body": minus_body, "length_mm": minus_len, "points": minus_pts },
                    "jacket_body": jacket_body,
                    "jacket_sketch": jacket_sketch,
                    "owned_sketches": owned_sketches,
                    "owned_features": owned_features,
                    "all_bodies": all_bodies,
                    "body_group": body_group,
                    "timeline_group": timeline_group,
                    "branches": []
                }
            }
        });
        let _ = run_cmd("storage.patch", json!({ "patch": patch }));
    }

    log_msg(
        Level::Info,
        &format!(
            "[Polarity] {hid} 생성 완료: +({plus_body}, {plus_len:.1}mm), -({minus_body}, {minus_len:.1}mm), 외피={}, 탈피={:.1}/{:.1}mm",
            jacket_body.as_deref().unwrap_or("없음"),
            p.strip_start_mm,
            p.strip_end_mm
        ),
    );

    Ok(json!({
        "status": "ok",
        "harness_id": hid,
        "plus_body": plus_body,
        "plus_length_mm": plus_len,
        "minus_body": minus_body,
        "minus_length_mm": minus_len,
        "jacket_body": jacket_body,
        "all_bodies": all_bodies,
        "body_group": body_group,
        "strip_start_mm": p.strip_start_mm,
        "strip_end_mm": p.strip_end_mm
    })
    .to_string())
}

fn resolve_branch_harness_id(target_harness: &[Value], manual_id: &str) -> Option<String> {
    if let Some(item) = target_harness.first() {
        let sel_body = item
            .get("body")
            .or_else(|| item.get("name"))
            .and_then(|v| v.as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty());

        if let Some(bname) = sel_body {
            let pol_map = load_polarity_records();
            for (hid, rec) in &pol_map {
                let plus_b = rec.get("plus").and_then(|p| p.get("body")).and_then(|v| v.as_str());
                let minus_b = rec.get("minus").and_then(|p| p.get("body")).and_then(|v| v.as_str());
                let jacket_b = rec.get("jacket_body").and_then(|v| v.as_str());
                let in_all = rec
                    .get("all_bodies")
                    .and_then(|v| v.as_array())
                    .map(|arr| arr.iter().any(|x| x.as_str() == Some(bname)))
                    .unwrap_or(false);
                if plus_b == Some(bname) || minus_b == Some(bname) || jacket_b == Some(bname) || in_all {
                    return Some(hid.clone());
                }
            }
        }
        let hmap = load_harness_records();
        if let Some((hid, _)) = resolve_harness_selection(target_harness, "", &hmap) {
            return Some(hid);
        }
        if let Some(bname) = sel_body {
            return Some(bname.split('_').take(2).collect::<Vec<_>>().join("_"));
        }
    }
    let trimmed = manual_id.trim();
    if !trimmed.is_empty() {
        Some(trimmed.to_string())
    } else {
        None
    }
}

pub(crate) fn update_polarity_dialog_fields(
    entry: &str,
    values_str: &str,
) -> Result<String, PluginError> {
    if entry != "add-branch-core" {
        return Ok("{}".to_string());
    }
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let target_harness: Vec<Value> = vals
        .get("target_harness")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let manual_id = vals.get("harness_id").and_then(|v| v.as_str()).unwrap_or("");
    let mut patch = serde_json::Map::new();
    if let Some(hid) = resolve_branch_harness_id(&target_harness, manual_id) {
        if hid.chars().count() <= 120 {
            patch.insert("harness_id".to_string(), json!({ "value": hid }));
        }
    }
    Ok(Value::Object(patch).to_string())
}

fn add_branch_core(p: &AddBranchCoreParams) -> Result<String, PluginError> {
    let pts = resolve_points_3d(&p.branch_points);
    if pts.len() < 2 {
        return Err(invalid_input("branch_points", "추가 가닥 경로 점을 2개 이상 선택해 주세요."));
    }
    let hid = resolve_branch_harness_id(&p.target_harness, &p.harness_id).ok_or_else(|| {
        invalid_input(
            "target_harness",
            "대상 하네스를 뷰포트에서 클릭하거나 하네스 그룹 ID를 입력해 주세요.",
        )
    })?;
    let hid = hid.as_str();
    if !load_harness_records().contains_key(hid) && !load_polarity_records().contains_key(hid) {
        return Err(invalid_input(
            "target_harness",
            format!("'{hid}'(으)로 저장된 하네스가 없습니다. 가닥을 추가할 하네스를 뷰포트에서 클릭해 주세요."),
        ));
    }

    let in_preview = is_preview_mode();
    let tag = format!("{hid}_BR_{}", p.polarity_role);
    let (sk_ref, feats, body_name, length_mm) = draw_core_pipe(&tag, &pts, p.core_od_mm, "spline")?;

    if p.assign_colors {
        let _ = run_cmd(
            "appearance.assign",
            json!({ "bodies": [&body_name], "color": color_hex_for_tag(&p.polarity_role) }),
        );
    }
    if p.hide_helper_sketches {
        hide_sketches_in_browser(&[sk_ref.clone()]);
    }

    if !in_preview {
        let existing = run_cmd("storage.get", json!({}))
            .ok()
            .and_then(|v| v.get("document").and_then(|d| d.get("polarity_harnesses")).and_then(|m| m.get(hid)).cloned())
            .unwrap_or_else(|| json!({ "harness_id": hid, "branches": [] }));
        let mut branches = existing.get("branches").and_then(|v| v.as_array()).cloned().unwrap_or_default();
        branches.push(json!({
            "role": p.polarity_role,
            "body": body_name,
            "sketch": sk_ref,
            "core_od_mm": p.core_od_mm,
            "length_mm": length_mm,
            "strip_start_mm": p.strip_start_mm,
            "strip_end_mm": p.strip_end_mm,
            "points": pts
        }));
        let mut owned_sks = existing.get("owned_sketches").and_then(|v| v.as_array()).cloned().unwrap_or_default();
        owned_sks.push(sk_ref);
        let mut owned_feats: Vec<u64> = existing
            .get("owned_features")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_u64()).collect())
            .unwrap_or_default();
        for f in feats {
            if !owned_feats.contains(&f) {
                owned_feats.push(f);
            }
        }
        let mut all_bodies: Vec<String> = existing
            .get("all_bodies")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
            .unwrap_or_default();
        if !all_bodies.iter().any(|b| b == &body_name) {
            all_bodies.push(body_name.clone());
        }
        let patch = json!({
            "polarity_harnesses": {
                (hid): {
                    "branches": branches,
                    "owned_sketches": owned_sks,
                    "owned_features": owned_feats,
                    "all_bodies": all_bodies
                }
            }
        });
        let _ = run_cmd("storage.patch", json!({ "patch": patch }));
    }

    Ok(json!({
        "status": "ok",
        "harness_id": hid,
        "role": p.polarity_role,
        "body": body_name,
        "length_mm": length_mm
    })
    .to_string())
}

pub(crate) fn execute_polarity_entry(entry: &str, params: &str) -> Result<String, PluginError> {
    match entry {
        "route-split-cores" => {
            let p: RouteSplitCoresParams = serde_json::from_str(params)
                .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
            route_split_cores(&p)
        }
        "add-branch-core" => {
            let p: AddBranchCoreParams = serde_json::from_str(params)
                .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
            add_branch_core(&p)
        }
        other => Err(invalid_input("entry", format!("알 수 없는 엔트리: {other}"))),
    }
}
