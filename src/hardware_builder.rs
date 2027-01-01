//! 산업·전장 다빈도 3D 하네스 하드웨어 모델링 엔진 (v1.0.0)
//! - **Deutsch DT / DTM 방수 커넥터** (`deutsch_dt`, 2/3/4/6/8/12핀 · 플러그/리셉터클/결합 세트)
//! - **방수 케이블 글랜드** (`cable_gland`, M12~M40 · PG7~PG29 · 육각 바디/로크너트/돔 캡/실링 고무 + 클립 가이드 자동 등록)
//! - **DIN 레일 다극 단자대 블록** (`din_terminal_block`, 2~24극 · 5.2~12.2mm 피치 · 극별 좌표 및 포트 자동 등록)
//!
//! 모든 부품은 VG95234와 동일하게 **원 중심/점 클릭 + 기준면 방향 + 면 오프셋 + 회전각**으로 배치되며,
//! 생성 직후 `storage@0.1`의 `connectors` (및 글랜드는 `clip_guides`)에 자동 등록됩니다.

use std::f64::consts::PI;
use serde_json::{json, Value};

use crate::harness_mod::{
    extract_scalar_sketch_ref, group_harness_bodies, group_harness_timeline,
    hide_sketches_in_browser, log_msg, mm_expr, push_unique_u64, push_unique_val, run_cmd,
    vec_add, vec_dot, vec_scale, vec_sub,
};
use crate::host::{Level, PluginError};
use crate::vg95234_mod::{save_clip_guide_pub, save_port_pub};

#[derive(Debug, Clone, Copy)]
pub(crate) struct DeutschDtSpec {
    pub pins: u32,
    pub cols: u32,
    pub rows: u32,
    pub width: f64,
    pub height: f64,
    pub plug_len: f64,
    pub recp_len: f64,
}

pub(crate) fn find_deutsch_dt_spec(pins: u32) -> DeutschDtSpec {
    match pins {
        0..=2 => DeutschDtSpec { pins: 2, cols: 1, rows: 2, width: 15.0, height: 16.9, plug_len: 28.4, recp_len: 43.2 },
        3 => DeutschDtSpec { pins: 3, cols: 3, rows: 1, width: 23.8, height: 18.2, plug_len: 28.4, recp_len: 43.2 },
        4 => DeutschDtSpec { pins: 4, cols: 2, rows: 2, width: 20.8, height: 19.7, plug_len: 28.4, recp_len: 43.2 },
        5..=6 => DeutschDtSpec { pins: 6, cols: 3, rows: 2, width: 24.4, height: 22.7, plug_len: 28.4, recp_len: 43.2 },
        7..=8 => DeutschDtSpec { pins: 8, cols: 4, rows: 2, width: 36.4, height: 19.7, plug_len: 30.8, recp_len: 45.9 },
        _ => DeutschDtSpec { pins: 12, cols: 6, rows: 2, width: 40.5, height: 18.2, plug_len: 30.8, recp_len: 45.9 },
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct CableGlandSpec {
    pub size: &'static str,
    pub thread_od: f64,
    pub hex_af: f64,
    pub bore_id: f64,
    pub collar_len: f64,
    pub body_len: f64,
    pub cap_len: f64,
    pub cable_range: &'static str,
}

pub(crate) const CABLE_GLAND_TABLE: &[CableGlandSpec] = &[
    CableGlandSpec { size: "M12",  thread_od: 12.0, hex_af: 15.0, bore_id: 6.5,  collar_len: 8.0,  body_len: 10.0, cap_len: 10.0, cable_range: "3-6.5mm" },
    CableGlandSpec { size: "M16",  thread_od: 16.0, hex_af: 19.0, bore_id: 10.0, collar_len: 8.0,  body_len: 12.0, cap_len: 12.0, cable_range: "5-10mm" },
    CableGlandSpec { size: "M20",  thread_od: 20.0, hex_af: 24.0, bore_id: 13.0, collar_len: 9.0,  body_len: 14.0, cap_len: 13.0, cable_range: "6-12mm" },
    CableGlandSpec { size: "M25",  thread_od: 25.0, hex_af: 30.0, bore_id: 18.0, collar_len: 10.0, body_len: 16.0, cap_len: 15.0, cable_range: "13-18mm" },
    CableGlandSpec { size: "M32",  thread_od: 32.0, hex_af: 36.0, bore_id: 25.0, collar_len: 12.0, body_len: 18.0, cap_len: 16.0, cable_range: "18-25mm" },
    CableGlandSpec { size: "M40",  thread_od: 40.0, hex_af: 46.0, bore_id: 32.0, collar_len: 14.0, body_len: 20.0, cap_len: 18.0, cable_range: "22-32mm" },
    CableGlandSpec { size: "PG7",  thread_od: 12.5, hex_af: 15.0, bore_id: 6.5,  collar_len: 8.0,  body_len: 10.0, cap_len: 10.0, cable_range: "3-6.5mm" },
    CableGlandSpec { size: "PG9",  thread_od: 15.2, hex_af: 19.0, bore_id: 8.0,  collar_len: 8.0,  body_len: 11.0, cap_len: 11.0, cable_range: "4-8mm" },
    CableGlandSpec { size: "PG11", thread_od: 18.6, hex_af: 22.0, bore_id: 10.0, collar_len: 8.0,  body_len: 12.0, cap_len: 12.0, cable_range: "5-10mm" },
    CableGlandSpec { size: "PG13.5", thread_od: 20.4, hex_af: 24.0, bore_id: 12.0, collar_len: 9.0, body_len: 13.0, cap_len: 12.0, cable_range: "6-12mm" },
    CableGlandSpec { size: "PG16", thread_od: 22.5, hex_af: 27.0, bore_id: 14.0, collar_len: 10.0, body_len: 15.0, cap_len: 13.0, cable_range: "10-14mm" },
    CableGlandSpec { size: "PG21", thread_od: 28.3, hex_af: 33.0, bore_id: 18.0, collar_len: 11.0, body_len: 17.0, cap_len: 15.0, cable_range: "13-18mm" },
    CableGlandSpec { size: "PG29", thread_od: 37.0, hex_af: 42.0, bore_id: 25.0, collar_len: 12.0, body_len: 19.0, cap_len: 17.0, cable_range: "18-25mm" },
];

pub(crate) fn find_cable_gland_spec(size: &str) -> CableGlandSpec {
    let key = size.trim().to_ascii_uppercase();
    CABLE_GLAND_TABLE
        .iter()
        .copied()
        .find(|s| s.size.eq_ignore_ascii_case(&key))
        .unwrap_or(CABLE_GLAND_TABLE[2]) // default M20
}

fn plane_obj(origin: [f64; 3], u: [f64; 3], v: [f64; 3]) -> Value {
    json!({
        "origin": [origin[0], origin[1], origin[2]],
        "x_dir": [u[0], u[1], u[2]],
        "y_dir": [v[0], v[1], v[2]]
    })
}

fn extrude_rect_block(
    sk_name: &str,
    body_name: &str,
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    w_mm: f64,
    h_mm: f64,
    depth_mm: f64,
    color: &str,
    bodies: &mut Vec<String>,
    sketches: &mut Vec<Value>,
    feats: &mut Vec<u64>,
) -> Result<String, PluginError> {
    let sk_res = run_cmd("sketch.create", json!({ "plane": plane_obj(origin, u, v), "name": sk_name }))?;
    let mut sk = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
    let hw = w_mm * 0.5;
    let hh = h_mm * 0.5;
    let draw = run_cmd(
        "sketch.line",
        json!({ "points": [[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]], "closed": true }),
    );
    let fin = run_cmd("sketch.finish", json!({}));
    let _ = draw?;
    let fin_v = fin?;
    if sk.is_string() {
        if let Some(id) = extract_scalar_sketch_ref(&fin_v).filter(|x| x.is_number()) {
            sk = id;
        }
    }
    if let Some(sid) = sk.as_u64() {
        push_unique_u64(feats, sid);
    }
    push_unique_val(sketches, &sk);

    let ex = run_cmd(
        "solid.extrude",
        json!({
            "sketch": sk,
            "profiles": [{ "point": [0.0, 0.0] }],
            "exact_regions": true,
            "distance": mm_expr(depth_mm.abs().max(0.5)),
            "direction": if depth_mm >= 0.0 { "positive" } else { "negative" },
            "operation": "new",
            "name": format!("{body_name} Extrude"),
            "body_name": body_name
        }),
    )?;
    let actual = ex
        .get("created_bodies")
        .and_then(|x| x.as_array())
        .and_then(|a| a.first())
        .and_then(|x| x.as_str())
        .unwrap_or(body_name)
        .to_string();
    if let Some(fid) = ex.get("feature").and_then(|x| x.as_u64()) {
        push_unique_u64(feats, fid);
    }
    let _ = run_cmd("appearance.assign", json!({ "bodies": [&actual], "color": color }));
    bodies.push(actual.clone());
    Ok(actual)
}

fn extrude_hex_prism(
    sk_name: &str,
    body_name: &str,
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    af_mm: f64,
    bore_d: f64,
    depth_mm: f64,
    color: &str,
    bodies: &mut Vec<String>,
    sketches: &mut Vec<Value>,
    feats: &mut Vec<u64>,
) -> Result<String, PluginError> {
    let sk_res = run_cmd("sketch.create", json!({ "plane": plane_obj(origin, u, v), "name": sk_name }))?;
    let mut sk = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
    let r = af_mm / 3.0_f64.sqrt();
    let mut pts: Vec<Value> = Vec::with_capacity(6);
    for i in 0..6 {
        let a = (i as f64) * PI / 3.0;
        pts.push(json!([r * a.cos(), r * a.sin()]));
    }
    let has_bore = bore_d > 1.0 && bore_d < af_mm * 0.85;
    let d1 = run_cmd("sketch.line", json!({ "points": pts, "closed": true }));
    let d2 = if has_bore {
        run_cmd("sketch.circle.center", json!({ "center": [0.0, 0.0], "radius": bore_d * 0.5 }))
    } else {
        Ok(json!({}))
    };
    let fin = run_cmd("sketch.finish", json!({}));
    let _ = d1?;
    let _ = d2?;
    let fin_v = fin?;
    if sk.is_string() {
        if let Some(id) = extract_scalar_sketch_ref(&fin_v).filter(|x| x.is_number()) {
            sk = id;
        }
    }
    if let Some(sid) = sk.as_u64() {
        push_unique_u64(feats, sid);
    }
    push_unique_val(sketches, &sk);

    let seed_pt = if has_bore {
        [0.5 * (bore_d * 0.5 + af_mm * 0.5), 0.0]
    } else {
        [0.0, 0.0]
    };
    let ex = run_cmd(
        "solid.extrude",
        json!({
            "sketch": sk,
            "profiles": [{ "point": seed_pt }],
            "exact_regions": true,
            "distance": mm_expr(depth_mm.abs().max(0.5)),
            "direction": if depth_mm >= 0.0 { "positive" } else { "negative" },
            "operation": "new",
            "name": format!("{body_name} Extrude"),
            "body_name": body_name
        }),
    )?;
    let actual = ex
        .get("created_bodies")
        .and_then(|x| x.as_array())
        .and_then(|a| a.first())
        .and_then(|x| x.as_str())
        .unwrap_or(body_name)
        .to_string();
    if let Some(fid) = ex.get("feature").and_then(|x| x.as_u64()) {
        push_unique_u64(feats, fid);
    }
    let _ = run_cmd("appearance.assign", json!({ "bodies": [&actual], "color": color }));
    bodies.push(actual.clone());
    Ok(actual)
}

fn extrude_cylinder(
    sk_name: &str,
    body_name: &str,
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    od_mm: f64,
    id_mm: f64,
    depth_mm: f64,
    color: &str,
    bodies: &mut Vec<String>,
    sketches: &mut Vec<Value>,
    feats: &mut Vec<u64>,
) -> Result<String, PluginError> {
    let sk_res = run_cmd("sketch.create", json!({ "plane": plane_obj(origin, u, v), "name": sk_name }))?;
    let mut sk = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
    let outer_r = (od_mm * 0.5).max(0.5);
    let has_bore = id_mm > 0.6 && id_mm < od_mm - 0.8;
    let d1 = run_cmd("sketch.circle.center", json!({ "center": [0.0, 0.0], "radius": outer_r }));
    let d2 = if has_bore {
        run_cmd("sketch.circle.center", json!({ "center": [0.0, 0.0], "radius": id_mm * 0.5 }))
    } else {
        Ok(json!({}))
    };
    let fin = run_cmd("sketch.finish", json!({}));
    let _ = d1?;
    let _ = d2?;
    let fin_v = fin?;
    if sk.is_string() {
        if let Some(id) = extract_scalar_sketch_ref(&fin_v).filter(|x| x.is_number()) {
            sk = id;
        }
    }
    if let Some(sid) = sk.as_u64() {
        push_unique_u64(feats, sid);
    }
    push_unique_val(sketches, &sk);

    let seed_pt = if has_bore {
        [0.5 * (id_mm * 0.5 + outer_r), 0.0]
    } else {
        [0.0, 0.0]
    };
    let ex = run_cmd(
        "solid.extrude",
        json!({
            "sketch": sk,
            "profiles": [{ "point": seed_pt }],
            "exact_regions": true,
            "distance": mm_expr(depth_mm.abs().max(0.5)),
            "direction": if depth_mm >= 0.0 { "positive" } else { "negative" },
            "operation": "new",
            "name": format!("{body_name} Extrude"),
            "body_name": body_name
        }),
    )?;
    let actual = ex
        .get("created_bodies")
        .and_then(|x| x.as_array())
        .and_then(|a| a.first())
        .and_then(|x| x.as_str())
        .unwrap_or(body_name)
        .to_string();
    if let Some(fid) = ex.get("feature").and_then(|x| x.as_u64()) {
        push_unique_u64(feats, fid);
    }
    let _ = run_cmd("appearance.assign", json!({ "bodies": [&actual], "color": color }));
    bodies.push(actual.clone());
    Ok(actual)
}

/// 1) Deutsch DT / DTM 방수 커넥터 3D 모델링 (플러그 / 리셉터클 / 결합 세트)
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_deutsch_dt_hardware(
    base_id: &str,
    next_idx: usize,
    connector_type: &str,
    pin_count: u32,
    finish: &str,
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    w: [f64; 3],
    default_stub_mm: f64,
    auto_register_port: bool,
    hide_helper_sketches: bool,
    group_bodies: bool,
    group_timeline: bool,
    in_preview: bool,
) -> Result<String, PluginError> {
    let spec = find_deutsch_dt_spec(pin_count);
    let body_col = if finish == "black_anodized" { "#262a30" } else { "#6b7280" };
    let is_pair = matches!(connector_type, "mated_pair" | "mated_pair_90");
    let is_recp = matches!(connector_type, "receptacle_box" | "receptacle_wall" | "style_a_receptacle" | "style_b_receptacle");

    let mut out_conns: Vec<Value> = Vec::new();
    let build_one = |cid: &str, as_recp: bool, org: [f64; 3], dir_w: [f64; 3], mated_to: Option<&str>| -> Result<Value, PluginError> {
        let mut bodies = Vec::new();
        let mut sketches = Vec::new();
        let mut feats = Vec::new();
        let total_len = if as_recp { spec.recp_len } else { spec.plug_len };
        let seal_len = 5.5;
        let main_len = total_len - seal_len;

        let sign = if vec_dot(dir_w, w) < 0.0 { -1.0 } else { 1.0 };

        // 1) 열가소성 하우징 본체 (dir_w 방향 — 리셉터클 페어 시 -w로 일치 돌출)
        let b_main = extrude_rect_block(
            &format!("DT_{cid}_BodySk"),
            &format!("DeutschDT_{cid}_Body"),
            org,
            u,
            v,
            spec.width,
            spec.height,
            sign * main_len,
            body_col,
            &mut bodies,
            &mut sketches,
            &mut feats,
        )?;
        // 2) 전면 오렌지 실리콘 웨지락 / 방수 씰
        let seal_col = if as_recp { "#16a34a" } else { "#ea580c" };
        let _ = extrude_rect_block(
            &format!("DT_{cid}_SealSk"),
            &format!("DeutschDT_{cid}_Wedgelock"),
            vec_add(org, vec_scale(dir_w, 1.5)),
            u,
            v,
            spec.width * 0.72,
            spec.height * 0.72,
            sign * 3.5,
            seal_col,
            &mut bodies,
            &mut sketches,
            &mut feats,
        );
        // 3) 후면 오렌지 전선 방수 그로밋 (케이블 진출부)
        let rear_org = vec_add(org, vec_scale(dir_w, main_len));
        let _ = extrude_rect_block(
            &format!("DT_{cid}_GromSk"),
            &format!("DeutschDT_{cid}_WireSeal"),
            rear_org,
            u,
            v,
            spec.width * 0.86,
            spec.height * 0.84,
            sign * seal_len,
            "#ea580c",
            &mut bodies,
            &mut sketches,
            &mut feats,
        );
        // 4) 상단 로킹 래치 탭
        let latch_org = vec_add(
            vec_add(org, vec_scale(v, spec.height * 0.5 + 1.4)),
            vec_scale(dir_w, 4.0),
        );
        let _ = extrude_rect_block(
            &format!("DT_{cid}_LatchSk"),
            &format!("DeutschDT_{cid}_Latch"),
            latch_org,
            u,
            v,
            (spec.width * 0.42).clamp(6.0, 14.0),
            2.8,
            sign * 12.0,
            body_col,
            &mut bodies,
            &mut sketches,
            &mut feats,
        );

        if hide_helper_sketches {
            hide_sketches_in_browser(&sketches);
        }
        let bg = if group_bodies {
            group_harness_bodies(&format!("DeutschDT_{cid} ({}P)", spec.pins), &bodies, in_preview)
        } else {
            None
        };
        let tg = if group_timeline {
            group_harness_timeline(&format!("DeutschDT_{cid} ({}P)", spec.pins), &feats, in_preview)
        } else {
            None
        };

        let port_pt = vec_add(org, vec_scale(dir_w, total_len));
        let mate_dir = vec_scale(dir_w, -1.0);
        let rec = json!({
            "connector_id": cid,
            "hardware_family": "deutsch_dt",
            "connector_type": connector_type,
            "finish": finish,
            "origin_mm": org,
            "mount_dir_xyz": dir_w,
            "body_name": b_main,
            "all_bodies": bodies,
            "owned_sketches": sketches,
            "owned_features": feats,
            "body_group": bg,
            "timeline_group": tg,
            "shell_size": format!("DT0{}-{}P", if as_recp { 4 } else { 6 }, spec.pins),
            "pin_count": spec.pins,
            "style": "straight",
            "gender": if as_recp { "receptacle" } else { "plug" },
            "mate_anchor": { "xyz_mm": org, "dir_xyz": mate_dir },
            "cable_port": { "xyz_mm": port_pt, "dir_xyz": dir_w },
            "default_stub_mm": default_stub_mm,
            "insert_depth_mm": 14.0,
            "mated_to": mated_to
        });
        if auto_register_port && !in_preview {
            save_port_pub(cid, rec.clone());
        }
        Ok(json!({
            "connector_id": cid,
            "hardware_family": "deutsch_dt",
            "part_code": format!("DT0{}-{}P", if as_recp { 4 } else { 6 }, spec.pins),
            "pin_count": spec.pins,
            "body": b_main,
            "all_bodies": bodies,
            "mate_anchor": { "xyz_mm": org, "dir_xyz": mate_dir },
            "cable_port": { "xyz_mm": port_pt, "dir_xyz": dir_w },
            "body_group": bg,
            "timeline_group": tg
        }))
    };

    if is_pair {
        let j_id = if base_id.is_empty() { format!("DTJ{next_idx}") } else { format!("{base_id}_J") };
        let p_id = if base_id.is_empty() { format!("DTP{next_idx}") } else { format!("{base_id}_P") };
        let recp = build_one(&j_id, true, origin, vec_scale(w, -1.0), Some(&p_id))?;
        let plug = build_one(&p_id, false, vec_sub(origin, vec_scale(w, 8.0)), w, Some(&j_id))?;
        out_conns.push(recp);
        out_conns.push(plug);
    } else if is_recp {
        let cid = if base_id.is_empty() { format!("DTJ{next_idx}") } else { base_id.to_string() };
        out_conns.push(build_one(&cid, true, origin, w, None)?);
    } else {
        let cid = if base_id.is_empty() { format!("DTP{next_idx}") } else { base_id.to_string() };
        out_conns.push(build_one(&cid, false, origin, w, None)?);
    }

    log_msg(
        Level::Info,
        &format!(
            "[Hardware-3D] Deutsch DT {}핀 ({}×{}배열) 모델링 완료 | {}개 생성 | 포트 자동등록={}",
            spec.pins, spec.cols, spec.rows, out_conns.len(), auto_register_port
        ),
    );
    Ok(json!({
        "status": "ok",
        "mode": "create_hardware",
        "hardware_family": "deutsch_dt",
        "pin_count": spec.pins,
        "auto_registered": auto_register_port,
        "connectors": out_conns
    })
    .to_string())
}

/// 2) 방수 케이블 글랜드 (M12~M40 / PG7~PG29) 3D 모델링 + 포트 및 클립 가이드 자동 등록
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_cable_gland_hardware(
    base_id: &str,
    next_idx: usize,
    gland_size: &str,
    finish: &str,
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    w: [f64; 3],
    default_stub_mm: f64,
    auto_register_port: bool,
    hide_helper_sketches: bool,
    group_bodies: bool,
    group_timeline: bool,
    in_preview: bool,
) -> Result<String, PluginError> {
    let spec = find_cable_gland_spec(gland_size);
    let cid = if base_id.is_empty() { format!("GL{next_idx}") } else { base_id.to_string() };
    let body_col = match finish {
        "nickel_silver" => "#b8c1ca",
        "black_anodized" => "#1f2328",
        _ => "#4b5563", // 산업용 그레이 폴리아미드(IP68)
    };

    let mut bodies = Vec::new();
    let mut sketches = Vec::new();
    let mut feats = Vec::new();

    // 1) 패널 안쪽 나사부 + 로크너트 (-w 방향)
    let _ = extrude_cylinder(
        &format!("GL_{cid}_ThreadSk"),
        &format!("CableGland_{cid}_Thread"),
        origin,
        u,
        v,
        spec.thread_od,
        spec.bore_id,
        -spec.collar_len,
        body_col,
        &mut bodies,
        &mut sketches,
        &mut feats,
    )?;
    let _ = extrude_hex_prism(
        &format!("GL_{cid}_NutSk"),
        &format!("CableGland_{cid}_Locknut"),
        vec_sub(origin, vec_scale(w, spec.collar_len * 0.45)),
        u,
        v,
        spec.hex_af * 1.04,
        spec.thread_od * 0.88,
        -4.5,
        body_col,
        &mut bodies,
        &mut sketches,
        &mut feats,
    );

    // 2) 패널 밀착 O-링 씰 + 육각 본체 (+w 방향)
    let _ = extrude_cylinder(
        &format!("GL_{cid}_ORingSk"),
        &format!("CableGland_{cid}_ORing"),
        origin,
        u,
        v,
        spec.hex_af * 0.96,
        spec.bore_id,
        1.8,
        "#111827",
        &mut bodies,
        &mut sketches,
        &mut feats,
    );
    let b_main = extrude_hex_prism(
        &format!("GL_{cid}_BodySk"),
        &format!("CableGland_{cid}_HexBody"),
        vec_add(origin, vec_scale(w, 1.8)),
        u,
        v,
        spec.hex_af,
        spec.bore_id,
        spec.body_len,
        body_col,
        &mut bodies,
        &mut sketches,
        &mut feats,
    )?;

    // 3) 돔 압축 너트 캡 + 고무 방수 씰 (+w 방향 끝단)
    let cap_org = vec_add(origin, vec_scale(w, 1.8 + spec.body_len));
    let _ = extrude_hex_prism(
        &format!("GL_{cid}_CapSk"),
        &format!("CableGland_{cid}_DomeCap"),
        cap_org,
        u,
        v,
        spec.hex_af * 0.94,
        spec.bore_id,
        spec.cap_len,
        body_col,
        &mut bodies,
        &mut sketches,
        &mut feats,
    );
    let seal_org = vec_add(cap_org, vec_scale(w, spec.cap_len));
    let _ = extrude_cylinder(
        &format!("GL_{cid}_SealSk"),
        &format!("CableGland_{cid}_Seal"),
        seal_org,
        u,
        v,
        spec.bore_id + 3.2,
        (spec.bore_id - 2.0).max(2.0),
        3.5,
        "#181b20",
        &mut bodies,
        &mut sketches,
        &mut feats,
    );

    if hide_helper_sketches {
        hide_sketches_in_browser(&sketches);
    }
    let bg = if group_bodies {
        group_harness_bodies(&format!("CableGland_{cid} ({})", spec.size), &bodies, in_preview)
    } else {
        None
    };
    let tg = if group_timeline {
        group_harness_timeline(&format!("CableGland_{cid} ({})", spec.size), &feats, in_preview)
    } else {
        None
    };

    let port_pt = vec_add(seal_org, vec_scale(w, 3.5));
    let inner_pt = vec_sub(origin, vec_scale(w, spec.collar_len));
    let rec = json!({
        "connector_id": cid,
        "hardware_family": "cable_gland",
        "gland_size": spec.size,
        "finish": finish,
        "origin_mm": origin,
        "mount_dir_xyz": w,
        "body_name": b_main,
        "all_bodies": bodies,
        "owned_sketches": sketches,
        "owned_features": feats,
        "body_group": bg,
        "timeline_group": tg,
        "shell_size": format!("{} ({})", spec.size, spec.cable_range),
        "pin_count": 1,
        "style": "straight",
        "gender": "gland",
        "mate_anchor": { "xyz_mm": inner_pt, "dir_xyz": vec_scale(w, -1.0) },
        "cable_port": { "xyz_mm": port_pt, "dir_xyz": w },
        "default_stub_mm": default_stub_mm,
        "insert_depth_mm": 0.0,
        "mated_to": null
    });
    if auto_register_port && !in_preview {
        save_port_pub(&cid, rec.clone());
        // 글랜드 중심을 배선 클립 가이드로도 자동 등록 -> auto_route_clips 시 패널 글랜드 통과!
        let mid_pt = vec_add(origin, vec_scale(w, spec.body_len * 0.5));
        save_clip_guide_pub(
            &format!("CLIP_{cid}"),
            json!({
                "guide_id": format!("CLIP_{cid}"),
                "kind": "cable_gland",
                "body_name": b_main,
                "xyz_mm": mid_pt,
                "dir_xyz": w,
                "bore_mm": spec.bore_id
            }),
        );
    }

    log_msg(
        Level::Info,
        &format!(
            "[Hardware-3D] 방수 케이블 글랜드 {cid} ({}, 적용경 {}) 생성 완료 | 포트+클립가이드 자동등록={}",
            spec.size, spec.cable_range, auto_register_port
        ),
    );
    Ok(json!({
        "status": "ok",
        "mode": "create_hardware",
        "hardware_family": "cable_gland",
        "gland_size": spec.size,
        "cable_range": spec.cable_range,
        "auto_registered": auto_register_port,
        "connectors": [{
            "connector_id": cid,
            "hardware_family": "cable_gland",
            "body": b_main,
            "all_bodies": bodies,
            "mate_anchor": { "xyz_mm": inner_pt, "dir_xyz": vec_scale(w, -1.0) },
            "cable_port": { "xyz_mm": port_pt, "dir_xyz": w },
            "body_group": bg,
            "timeline_group": tg
        }]
    })
    .to_string())
}

/// 3) DIN 레일 다극 단자대 블록 (2~24극, 5.2~12.2mm 피치) 3D 모델링 + 극별 포트 좌표 자동 등록
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_din_terminal_block_hardware(
    base_id: &str,
    next_idx: usize,
    poles: u32,
    pitch_mm: f64,
    finish: &str,
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    w: [f64; 3],
    default_stub_mm: f64,
    auto_register_port: bool,
    hide_helper_sketches: bool,
    group_bodies: bool,
    group_timeline: bool,
    in_preview: bool,
) -> Result<String, PluginError> {
    let n_poles = poles.clamp(2, 24);
    let pitch = pitch_mm.clamp(4.0, 16.0);
    let cid = if base_id.is_empty() { format!("TB{next_idx}") } else { base_id.to_string() };
    let block_w = (n_poles as f64) * pitch + 2.4; // 엔드 커버 포함 폭 (U 방향)
    let block_l = 48.0; // 단자대 길이 (V 방향)
    let block_h = 42.0; // 높이 (+W 방향)
    let body_col = match finish {
        "black_anodized" => "#2563eb", // N(중성선) 블루
        "nickel_silver" => "#eab308",  // PE(접지) 옐로우-그린
        _ => "#9ca3af",                // 표준 그레이 폴리아미드
    };

    let mut bodies = Vec::new();
    let mut sketches = Vec::new();
    let mut feats = Vec::new();

    // 1) 35mm DIN 레일 마운트 베이스
    let _ = extrude_rect_block(
        &format!("TB_{cid}_DinSk"),
        &format!("DIN_TB_{cid}_RailBase"),
        origin,
        u,
        v,
        block_w + 10.0,
        35.0,
        7.5,
        "#cbd5e1",
        &mut bodies,
        &mut sketches,
        &mut feats,
    )?;
    // 2) 다극 폴리아미드 단자대 블록 본체
    let b_main = extrude_rect_block(
        &format!("TB_{cid}_BodySk"),
        &format!("DIN_TB_{cid}_Block_{n_poles}P"),
        vec_add(origin, vec_scale(w, 7.5)),
        u,
        v,
        block_w,
        block_l,
        block_h - 7.5,
        body_col,
        &mut bodies,
        &mut sketches,
        &mut feats,
    )?;
    // 3) 중앙 황동 스크류 클램프 바 (시각적 기준선)
    let _ = extrude_rect_block(
        &format!("TB_{cid}_ClampSk"),
        &format!("DIN_TB_{cid}_BusStrip"),
        vec_add(origin, vec_scale(w, block_h - 4.0)),
        u,
        v,
        block_w - 4.0,
        10.0,
        4.5,
        "#d4a24c",
        &mut bodies,
        &mut sketches,
        &mut feats,
    );

    if hide_helper_sketches {
        hide_sketches_in_browser(&sketches);
    }
    let bg = if group_bodies {
        group_harness_bodies(&format!("DIN_TB_{cid} ({n_poles}P)"), &bodies, in_preview)
    } else {
        None
    };
    let tg = if group_timeline {
        group_harness_timeline(&format!("DIN_TB_{cid} ({n_poles}P)"), &feats, in_preview)
    } else {
        None
    };

    // 극별 전선 인입 좌표 목록 생성 (+V 측면 중앙 높이)
    let mut pole_positions: Vec<Value> = Vec::with_capacity(n_poles as usize);
    let start_u = -0.5 * ((n_poles - 1) as f64) * pitch;
    for i in 0..n_poles {
        let u_off = start_u + (i as f64) * pitch;
        let pt = vec_add(
            vec_add(origin, vec_scale(u, u_off)),
            vec_add(vec_scale(v, block_l * 0.5), vec_scale(w, block_h * 0.62)),
        );
        pole_positions.push(json!({ "pole": i + 1, "xyz_mm": pt }));
    }

    let port_pt = vec_add(origin, vec_add(vec_scale(v, block_l * 0.5), vec_scale(w, block_h * 0.62)));
    let rec = json!({
        "connector_id": cid,
        "hardware_family": "din_terminal_block",
        "tb_pitch_mm": pitch,
        "finish": finish,
        "origin_mm": origin,
        "mount_dir_xyz": w,
        "body_name": b_main,
        "all_bodies": bodies,
        "owned_sketches": sketches,
        "owned_features": feats,
        "body_group": bg,
        "timeline_group": tg,
        "shell_size": format!("TB-{n_poles}P (P{pitch:.1})"),
        "pin_count": n_poles,
        "pitch_mm": pitch,
        "pole_positions": pole_positions,
        "style": "straight",
        "gender": "terminal_block",
        "mate_anchor": { "xyz_mm": origin, "dir_xyz": vec_scale(w, -1.0) },
        "cable_port": { "xyz_mm": port_pt, "dir_xyz": v },
        "default_stub_mm": default_stub_mm,
        "insert_depth_mm": 0.0,
        "mated_to": null
    });
    if auto_register_port && !in_preview {
        save_port_pub(&cid, rec.clone());
    }

    log_msg(
        Level::Info,
        &format!(
            "[Hardware-3D] DIN 레일 단자대 {cid} ({n_poles}극, 피치 {pitch:.1}mm, 폭 {block_w:.1}mm) 생성 완료 | 포트 자동등록={}",
            auto_register_port
        ),
    );
    Ok(json!({
        "status": "ok",
        "mode": "create_hardware",
        "hardware_family": "din_terminal_block",
        "poles": n_poles,
        "pitch_mm": pitch,
        "auto_registered": auto_register_port,
        "connectors": [{
            "connector_id": cid,
            "hardware_family": "din_terminal_block",
            "body": b_main,
            "all_bodies": bodies,
            "pole_positions": pole_positions,
            "mate_anchor": { "xyz_mm": origin, "dir_xyz": vec_scale(w, -1.0) },
            "cable_port": { "xyz_mm": port_pt, "dir_xyz": v },
            "body_group": bg,
            "timeline_group": tg
        }]
    })
    .to_string())
}
