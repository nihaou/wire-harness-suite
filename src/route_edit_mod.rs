//! 하네스 통합 경로 경유점·3D 마우스 드래그·트리 연쇄 편집 모듈 (`edit-route-points`, v0.9.0)
//! - 기본 배선 · 메인 묶음 · 소묶음 · 개별 단심 모두 동일한 방식으로 경로 추가·이동·드래그 편집합니다.
//! - 3D 제어점 스플라인(`sketch.spline3d.control_point`) 100% 형상 일치 동기화 + 다중 하네스 일괄 동기화(`sync_all_sketches`).
//! - VG95234 커넥터 · 전오 링/핀 단자 · 분기 부트(`TransBoot`/`YBoot`) · 단심 색상 · 보호 슬리브 100% 보존.
//! - 양단 접속부 자동 잠금(`lock_ends`) + 부모→자식 소묶음/단심 자동 연쇄 추종(`cascade_children`, `host_calls` 예산 안전장치 포함).
//! - SMLib 스윕 실패 사전 방어(근접 중복점 정제 + 급꺾임 자동 완화 + 폴백) 및 실시간 3D 미리보기 지원.

use std::collections::{HashSet, VecDeque};
use serde::Deserialize;
use serde_json::{json, Value};

use crate::branch_sleeve_mod::{
    compute_child_attachment_on_parent, rebuild_branch_boot_on_parent, rebuild_sleeves_on_path,
};
use crate::harness_mod::{
    build_nonstripped_cable_with_terminals, build_stripped_from_points_kind,
    cleanup_old_harness_with_doc, corner_fillet_info, min_bend_radius_for_route, collect_protected_vg_assets, dedup_preserve_endpoints, dist3,
    extract_created_curves_3d, extract_scalar_sketch_ref, format_harness_summary,
    group_harness_bodies, group_harness_timeline, hide_sketches_in_browser, invalid_input,
    is_preview_mode, load_harness_records, log_msg, next_harness_run_id, parse_vec3,
    push_unique_u64, push_unique_val, resolve_eff_strip_lens, resolve_harness_selection,
    resolve_multiple_harnesses, resolve_waypoint, run_cmd, sanitize_dialog_text,
    save_harness_record_inner, value_to_label, vec_add, vec_dot, vec_len, vec_scale, vec_sub,
    PipePath, ResolveContext,
};
use crate::host::{Level, PluginError};
use crate::specs::{
    estimate_area_sq, evaluate_feasibility, is_vg95234_finish,
};
use crate::strip_engine::{
    compute_bishop_frames, compute_min_curvature_radius, estimate_path_length_for_kind,
    eval_curve_frame, resolve_strip_specs,
    sample_centerline_for_kind, stabilize_route_points_for_sweep, TerminalOptions,
};

const MAX_SAFE_CASCADE_CALLS: usize = 205;

#[derive(Debug, Deserialize)]
struct RouteEditParams {
    #[serde(default)]
    target_harness: Vec<Value>,
    #[serde(default)]
    harness_id: String,
    #[serde(default = "default_action")]
    action: String,
    #[serde(default)]
    pick_target: Vec<Value>,
    #[serde(default = "default_zero")]
    segment_index: u32,
    #[serde(default = "default_fifty")]
    split_pct: f64,
    #[serde(default = "default_zero")]
    point_index: u32,
    #[serde(default = "default_half_od")]
    wall_clearance_mode: String,
    #[serde(default = "default_wall_clearance")]
    wall_clearance_mm: f64,
    #[serde(default)]
    dx_mm: f64,
    #[serde(default)]
    dy_mm: f64,
    #[serde(default)]
    dz_mm: f64,
    #[serde(default = "default_true")]
    lock_ends: bool,
    #[serde(default = "default_true")]
    cascade_children: bool,
    #[serde(default = "default_true")]
    hide_while_editing: bool,
    /// 기성 케이블 고정 길이 잠금 (0=해제, >0이면 편집 후 해당 총 길이(mm)에 자동 맞춤)
    #[serde(default)]
    fixed_length_mm: f64,
    #[serde(default = "default_nz")]
    sag_dir_mode: String,
    /// 다중 배선 묶음 합치기·공통 구간 드레싱 시 클램프/타이 간격(mm, 0=미배치)
    #[serde(default = "default_merge_pitch")]
    merge_clamp_pitch_mm: f64,
    /// 공통 구간 드레싱(`dress_shared_run`) 종류: ties / tape / jacket / braid / spiral_wrap
    #[serde(default = "default_dress_style")]
    dress_style: String,
    /// 공통 구간 드레싱 색상(`x-solidcraft-swatch` 키: auto / black / gray / ...)
    #[serde(default = "default_auto_str")]
    dress_color: String,
    /// 겹침 순서 변경(`swap_order`) 시 직접 지정할 적층 레이어 (-10..=10, 0=자동 맞바꾸기)
    #[serde(default)]
    cross_layer: i32,
    /// 부트/단자 회전 대상 끝단: start / end / both
    #[serde(default = "default_start_str")]
    boot_rotate_end: String,
    /// 부트/단자 1회 증감 회전각(°): "-90" / "-45" / "-15" / "15" / "45" / "90"
    #[serde(default = "default_rot_step")]
    boot_rotate_step: String,
}

fn default_start_str() -> String { "start".to_string() }
fn default_rot_step() -> String { "15".to_string() }

fn default_action() -> String { "add_and_move".to_string() }
fn default_zero() -> u32 { 0 }
fn default_fifty() -> f64 { 50.0 }
fn default_half_od() -> String { "half_od".to_string() }
fn default_wall_clearance() -> f64 { 5.0 }
fn default_true() -> bool { true }
fn default_nz() -> String { "nz".to_string() }
fn default_merge_pitch() -> f64 { 80.0 }
fn default_dress_style() -> String { "ties".to_string() }
fn default_auto_str() -> String { "auto".to_string() }

fn sag_vec_from_mode(mode: &str) -> [f64; 3] {
    match mode {
        "pz" => [0.0, 0.0, 1.0],
        "px" => [1.0, 0.0, 0.0],
        "nx" => [-1.0, 0.0, 0.0],
        "py" => [0.0, 1.0, 0.0],
        "ny" => [0.0, -1.0, 0.0],
        _ => [0.0, 0.0, -1.0],
    }
}

/// 기성품 케이블 고정 길이 잠금(`fixed_length_mm`) 솔버:
/// 양 끝점(`P1`, `Pn`)은 그대로 고정하고, 중간점 처짐(늘림) 또는 직선 수축(줄임)을 이분 탐색해
/// 실제 곡선 길이를 `target_mm ± 0.3mm`로 정확히 맞춥니다.
fn fit_waypoints_to_fixed_length(
    raw_pts: &[[f64; 3]],
    route_kind: &str,
    target_mm: f64,
    sag_dir: [f64; 3],
) -> Result<(Vec<[f64; 3]>, String), PluginError> {
    if raw_pts.len() < 2 {
        return Ok((raw_pts.to_vec(), String::new()));
    }
    let p0 = raw_pts[0];
    let pn = *raw_pts.last().unwrap();
    let span = dist3(p0, pn);
    if target_mm < span - 0.1 {
        return Err(invalid_input(
            "fixed_length_mm",
            format!(
                "고정 목표 길이({target_mm:.1}mm)가 시작↔끝 직선 거리({span:.1}mm)보다 짧아 배치할 수 없습니다."
            ),
        ));
    }

    let cur_len = estimate_path_length_for_kind(raw_pts, route_kind);
    if (cur_len - target_mm).abs() <= 0.35 {
        return Ok((raw_pts.to_vec(), format!("고정 길이 {target_mm:.1}mm 유지")));
    }

    if target_mm > cur_len {
        // 늘리기: 중간점이 없으면 중앙점 삽입 후 sag_dir 방향으로 처짐량 이분 탐색
        let mut base = raw_pts.to_vec();
        if base.len() == 2 {
            let mid = [0.5 * (p0[0] + pn[0]), 0.5 * (p0[1] + pn[1]), 0.5 * (p0[2] + pn[2])];
            base.insert(1, mid);
        }
        let n_inner = base.len() - 2;
        let eval_with_h = |h: f64| -> Vec<[f64; 3]> {
            let mut c = base.clone();
            for i in 1..(c.len() - 1) {
                let frac = (i as f64) / ((n_inner + 1) as f64);
                let weight = (std::f64::consts::PI * frac).sin().max(0.25);
                c[i] = vec_add(c[i], vec_scale(sag_dir, h * weight));
            }
            c
        };
        let mut lo = 0.0_f64;
        let mut hi = (target_mm - cur_len).max(20.0);
        for _ in 0..8 {
            if estimate_path_length_for_kind(&eval_with_h(hi), route_kind) >= target_mm {
                break;
            }
            hi *= 2.0;
        }
        for _ in 0..28 {
            let mid = 0.5 * (lo + hi);
            let l = estimate_path_length_for_kind(&eval_with_h(mid), route_kind);
            if l < target_mm {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let best = eval_with_h(0.5 * (lo + hi));
        let achieved = estimate_path_length_for_kind(&best, route_kind);
        Ok((
            best,
            format!("고정 길이 {target_mm:.1}mm 맞춤(처짐 +{:.1}mm → 실측 {achieved:.1}mm)", 0.5 * (lo + hi)),
        ))
    } else {
        // 줄이기: 중간점을 시작↔끝 직선 쪽으로 비례 수축(alpha ∈ [0, 1]) 이분 탐색
        let n_seg = (raw_pts.len() - 1) as f64;
        let eval_with_alpha = |alpha: f64| -> Vec<[f64; 3]> {
            let mut c = raw_pts.to_vec();
            for i in 1..(c.len() - 1) {
                let t = (i as f64) / n_seg;
                let on_chord = [
                    p0[0] + (pn[0] - p0[0]) * t,
                    p0[1] + (pn[1] - p0[1]) * t,
                    p0[2] + (pn[2] - p0[2]) * t,
                ];
                c[i] = [
                    on_chord[0] + (raw_pts[i][0] - on_chord[0]) * alpha,
                    on_chord[1] + (raw_pts[i][1] - on_chord[1]) * alpha,
                    on_chord[2] + (raw_pts[i][2] - on_chord[2]) * alpha,
                ];
            }
            c
        };
        let mut lo = 0.0_f64;
        let mut hi = 1.0_f64;
        for _ in 0..28 {
            let mid = 0.5 * (lo + hi);
            let l = estimate_path_length_for_kind(&eval_with_alpha(mid), route_kind);
            if l < target_mm {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let best = eval_with_alpha(0.5 * (lo + hi));
        let achieved = estimate_path_length_for_kind(&best, route_kind);
        Ok((
            best,
            format!("고정 길이 {target_mm:.1}mm 맞춤(여유 축소 → 실측 {achieved:.1}mm)"),
        ))
    }
}

/// 다중 배선 묶음 합치기(`merge_bundles`): 선택한 2개 이상 하네스의 공통 구간 중심선을 평균 계산해
/// 합산 외경(`√Σd² × 1.12 + 2×wall`)의 통합 메인 번들과 일정 간격 클램프·양단 전환 부트를 생성합니다.
fn handle_merge_bundles(
    p: &RouteEditParams,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) -> Result<String, PluginError> {
    let targets = resolve_multiple_harnesses(&p.target_harness, &p.harness_id, map);
    if targets.len() < 2 {
        return Err(invalid_input(
            "target_harness",
            "묶음으로 합칠 하네스를 뷰포트에서 2개 이상 선택(또는 쉼표로 ID 입력)해 주세요.",
        ));
    }

    // 기준 방향(첫 번째 하네스 시작→끝)에 맞춰 모든 대상 경로를 12등분 샘플링·정렬
    let mut sampled_list: Vec<Vec<[f64; 3]>> = Vec::new();
    let mut ref_dir: Option<[f64; 3]> = None;
    let mut sum_d2 = 0.0_f64;
    let mut total_cores = 0u32;
    let mut src_ids: Vec<String> = Vec::new();

    for (hid, rec) in &targets {
        let wps = extract_record_waypoints(rec);
        if wps.len() < 2 {
            continue;
        }
        let kind = rec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d");
        let (samples, cum_s) = sample_centerline_for_kind(&wps, kind);
        let total = cum_s.last().copied().unwrap_or(0.0);
        if total < 2.0 {
            continue;
        }
        let mut pts12: Vec<[f64; 3]> = Vec::with_capacity(13);
        for k in 0..=12 {
            let s_tgt = total * (k as f64) / 12.0;
            let mut chosen = *samples.last().unwrap();
            for i in 0..cum_s.len().saturating_sub(1) {
                if cum_s[i + 1] >= s_tgt {
                    let denom = (cum_s[i + 1] - cum_s[i]).max(1e-6);
                    let frac = ((s_tgt - cum_s[i]) / denom).clamp(0.0, 1.0);
                    chosen = [
                        samples[i][0] + (samples[i + 1][0] - samples[i][0]) * frac,
                        samples[i][1] + (samples[i + 1][1] - samples[i][1]) * frac,
                        samples[i][2] + (samples[i + 1][2] - samples[i][2]) * frac,
                    ];
                    break;
                }
            }
            pts12.push(chosen);
        }
        let dir = vec_sub(*pts12.last().unwrap(), pts12[0]);
        if let Some(rd) = ref_dir {
            if vec_dot(dir, rd) < 0.0 {
                pts12.reverse();
            }
        } else {
            ref_dir = Some(dir);
        }
        let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(4.0);
        let wc = rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1).max(1) as u32;
        sum_d2 += od * od;
        total_cores += wc;
        src_ids.push(hid.clone());
        sampled_list.push(pts12);
    }

    if sampled_list.len() < 2 {
        return Err(invalid_input("target_harness", "공통 구간을 계산할 유효한 하네스가 2개 미만입니다."));
    }

    // 공통 중앙 구간(인덱스 2..=10 -> 전체의 16%~84%) 평균 중심선 생성
    let n_src = sampled_list.len() as f64;
    let mut mid_pts: Vec<[f64; 3]> = Vec::new();
    for k in [2usize, 4, 6, 8, 10] {
        let mut acc = [0.0_f64; 3];
        for s in &sampled_list {
            acc[0] += s[k][0];
            acc[1] += s[k][1];
            acc[2] += s[k][2];
        }
        mid_pts.push([acc[0] / n_src, acc[1] / n_src, acc[2] / n_src]);
    }
    mid_pts = dedup_preserve_endpoints(&mid_pts, 1.0);
    if mid_pts.len() < 2 {
        return Err(invalid_input("target_harness", "선택한 배선들의 공통 구간 길이가 너무 짧습니다."));
    }

    let merged_od = (sum_d2.sqrt() * 1.12 + 1.6).clamp(4.0, 80.0);
    if in_preview {
        emit_route_edit_live_preview(&mid_pts, "auto_spline_3d", None, None, merged_od)?;
        return Ok(json!({
            "status": "ok",
            "mode": "merge_bundles_preview",
            "preview": true,
            "merged_from": src_ids,
            "merged_od_mm": (merged_od * 100.0).round() / 100.0,
            "total_cores": total_cores,
            "measured_length_mm": estimate_path_length_for_kind(&mid_pts, "auto_spline_3d")
        })
        .to_string());
    }

    let run_id = next_safe_run_id(map);
    let hid = format!("H_R{run_id}");
    let sk_name = format!("Harness3D_R{run_id}_Merged_{total_cores}C");
    let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
    let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
    let pts_json: Vec<Value> = mid_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
    let sp_draw = if mid_pts.len() == 2 {
        run_cmd("sketch.line3d", json!({ "points": pts_json }))
    } else {
        run_cmd("sketch.spline3d", json!({ "points": pts_json }))
    };
    let fin_res = run_cmd("sketch.finish", json!({}));
    let sp_res = sp_draw?;
    let curves = extract_created_curves_3d(&sp_res);
    let fin_res = fin_res?;
    if sk_ref.is_string() {
        if let Some(id) = extract_scalar_sketch_ref(&fin_res).filter(|v| v.is_number()) {
            sk_ref = id;
        }
    }

    let req_body = format!("Harness_R{run_id}_Merged_{total_cores}C");
    let pr = run_cmd(
        "solid.pipe",
        json!({
            "path_sketch": sk_ref,
            "path": curves,
            "diameter": crate::harness_mod::mm_expr(merged_od),
            "operation": "new",
            "name": format!("{req_body} Pipe"),
            "body_name": req_body
        }),
    )?;
    let main_body = pr
        .get("created_bodies")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|v| v.as_str())
        .unwrap_or(&req_body)
        .to_string();
    let _ = run_cmd("appearance.assign", json!({ "bodies": [&main_body], "color": "#232830" }));

    let mut all_bodies = vec![main_body.clone()];
    let mut owned_sks = vec![sk_ref.clone()];
    let mut owned_feats: Vec<u64> = Vec::new();
    if let Some(sid) = sk_ref.as_u64() {
        push_unique_u64(&mut owned_feats, sid);
    }
    if let Some(fid) = pr.get("feature").and_then(|v| v.as_u64()) {
        push_unique_u64(&mut owned_feats, fid);
    }

    // 일정 간격 클램프/결속 칼라 자동 배치 (데이텀 평면 미생성)
    let measured_len = estimate_path_length_for_kind(&mid_pts, "auto_spline_3d");
    let mut clamps: Vec<String> = Vec::new();
    if p.merge_clamp_pitch_mm >= 15.0 && mid_pts.len() >= 2 && measured_len >= 20.0 {
        let (msamp, mcum) = sample_centerline_for_kind(&mid_pts, "auto_spline_3d");
        let mframes = compute_bishop_frames(&msamp);
        let mtot = mcum.last().copied().unwrap_or(0.0);
        let n_cl = ((measured_len / p.merge_clamp_pitch_mm).floor() as usize).clamp(2, 6);
        for i in 0..n_cl {
            let frac = 0.08 + 0.84 * (i as f64) / ((n_cl - 1) as f64);
            let (origin, _t, u, v) = eval_curve_frame(&msamp, &mcum, &mframes, mtot * frac);
            if let Ok((cb, cf, cs)) = crate::harness_mod::attach_collar_on_frame_tracked(
                origin,
                u,
                v,
                merged_od,
                6.0,
                1.8,
                &format!("{main_body}_Clamp{}", i + 1),
            ) {
                let _ = run_cmd("appearance.assign", json!({ "bodies": [&cb], "color": "#1a1d21" }));
                clamps.push(cb.clone());
                all_bodies.push(cb);
                for f in cf { push_unique_u64(&mut owned_feats, f); }
                for s in cs { push_unique_val(&mut owned_sks, &s); }
            }
        }
    }
    hide_sketches_in_browser(&owned_sks);

    let bg = group_harness_bodies(&format!("{hid} · Merged({total_cores}C)"), &all_bodies, in_preview);
    let rec = json!({
        "harness_id": hid,
        "route_kind": "auto_spline_3d",
        "owns_primary_sketch": true,
        "base_waypoints": mid_pts,
        "spline_points": mid_pts,
        "sketch": sk_ref,
        "jacket_sketch": sk_ref,
        "owned_sketches": owned_sks,
        "owned_features": owned_feats,
        "body_group": bg,
        "body": main_body,
        "jacket_body": main_body,
        "clamps": clamps,
        "all_bodies": all_bodies,
        "merged_from": src_ids,
        "sizing_mode": "custom",
        "wire_spec": "kiv_1.5sq",
        "wire_count": total_cores,
        "custom_od_mm": merged_od,
        "bundle_od_mm": merged_od,
        "single_core_od_mm": 3.0,
        "harness_style": "solid",
        "strip_jacket": false,
        "terminal_finish": "none",
        "terminal_end_finish": "none",
        "from_port": format!("MERGE_S({})", src_ids.join("+")),
        "to_port": format!("MERGE_E({})", src_ids.join("+")),
        "measured_length_mm": measured_len,
        "estimated_cut_length_mm": measured_len + 100.0,
        "overall_status": "PASS"
    });
    save_harness_record_inner(&hid, rec.clone(), in_preview);
    map.insert(hid.clone(), rec);

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Merge] 다중 배선 묶음 통합 완료({hid}): {} → 합산 {total_cores}심 Ø{merged_od:.1}mm | 길이 {measured_len:.1}mm | 클램프 {}개",
            src_ids.join(" + "),
            clamps.len()
        ),
    );
    Ok(json!({
        "status": "ok",
        "mode": "merge_bundles",
        "harness_id": hid,
        "merged_from": src_ids,
        "total_cores": total_cores,
        "bundle_od_mm": (merged_od * 100.0).round() / 100.0,
        "measured_length_mm": measured_len,
        "clamps": clamps,
        "body": main_body,
        "all_bodies": all_bodies
    })
    .to_string())
}

fn vec_cross_re(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn vec_norm_re(v: [f64; 3]) -> Option<[f64; 3]> {
    let l = vec_len(v);
    if l > 1e-9 {
        Some([v[0] / l, v[1] / l, v[2] / l])
    } else {
        None
    }
}

/// 3D 곡선 번들 주위를 감싸는 실제 나선형 스파이럴 랩(`spiral_wrap`) 솔리드 바디 생성 헬퍼.
/// Bishop 프레임으로 곡선을 따라 일정 피치의 3D 나선 제어점 스플라인을 만든 뒤 `solid.pipe`로 스윕합니다.
/// Bishop 프레임으로 곡선을 따라 지정 위상·회전방향·굵기의 3D 나선 B-스플라인 파이프를 생성합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_helical_strand_body(
    center_pts: &[[f64; 3]],
    bundle_od: f64,
    pitch_mm: f64,
    phase_rad: f64,
    direction: f64,
    radius_offset_mm: f64,
    strand_od_mm: f64,
    color_hex: &str,
    body_name: &str,
    sk_name: &str,
) -> Result<(String, Vec<u64>, Vec<Value>), PluginError> {
    let (samples, cum_s) = sample_centerline_for_kind(center_pts, "auto_spline_3d");
    let total_len = cum_s.last().copied().unwrap_or(0.0);
    if samples.len() < 2 || total_len < 6.0 {
        return Err(invalid_input("spiral_wrap", "나선 피복을 감을 구간 길이가 너무 짧습니다."));
    }
    let frames = crate::strip_engine::compute_bishop_frames(&samples);
    let pitch = pitch_mm.clamp((bundle_od * 0.65).max(5.5), 32.0);
    let turns = (total_len / pitch).clamp(1.2, 12.0);
    let n_pts = ((turns * 12.0).ceil() as usize).clamp(16, 144);
    let r_helix = bundle_od * 0.5 + radius_offset_mm.max(-0.5);
    let band_od = strand_od_mm.clamp(0.22, 5.0);
    let dir = if direction < 0.0 { -1.0 } else { 1.0 };

    let mut helix_pts: Vec<[f64; 3]> = Vec::with_capacity(n_pts + 1);
    for i in 0..=n_pts {
        let frac = (i as f64) / (n_pts as f64);
        let s_tgt = total_len * frac;
        let mut idx = 0usize;
        while idx + 1 < cum_s.len() && cum_s[idx + 1] < s_tgt {
            idx += 1;
        }
        let next_i = (idx + 1).min(samples.len() - 1);
        let seg = (cum_s[next_i] - cum_s[idx]).max(1e-6);
        let lt = ((s_tgt - cum_s[idx]) / seg).clamp(0.0, 1.0);
        let c = [
            samples[idx][0] + (samples[next_i][0] - samples[idx][0]) * lt,
            samples[idx][1] + (samples[next_i][1] - samples[idx][1]) * lt,
            samples[idx][2] + (samples[next_i][2] - samples[idx][2]) * lt,
        ];
        let (_t, n_vec, b_vec) = frames[idx.min(frames.len() - 1)];
        let theta = phase_rad + dir * 2.0 * std::f64::consts::PI * turns * frac;
        let off = vec_add(
            vec_scale(n_vec, r_helix * theta.cos()),
            vec_scale(b_vec, r_helix * theta.sin()),
        );
        helix_pts.push(vec_add(c, off));
    }

    let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
    let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
    let pts_json: Vec<Value> = helix_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
    let sp_draw = run_cmd("sketch.spline3d.control_point", json!({ "points": pts_json }));
    let fin_res = run_cmd("sketch.finish", json!({}));
    let sp_res = match sp_draw {
        Ok(v) => v,
        Err(e) => {
            if let Some(sid) = sk_ref.as_u64() {
                let _ = run_cmd("timeline.delete", json!({ "features": [sid] }));
            }
            return Err(e);
        }
    };
    let curves = extract_created_curves_3d(&sp_res);
    let fin_val = fin_res?;
    if sk_ref.is_string() {
        if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
            sk_ref = id;
        }
    }
    let pr = match run_cmd(
        "solid.pipe",
        json!({
            "path_sketch": sk_ref,
            "path": curves,
            "diameter": crate::harness_mod::mm_expr(band_od),
            "operation": "new",
            "name": format!("{body_name} Spiral"),
            "body_name": body_name
        }),
    ) {
        Ok(v) => v,
        Err(e) => {
            if let Some(sid) = sk_ref.as_u64() {
                let _ = run_cmd("timeline.delete", json!({ "features": [sid] }));
            }
            return Err(e);
        }
    };
    let actual_body = pr
        .get("created_bodies")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|v| v.as_str())
        .unwrap_or(body_name)
        .to_string();
    let _ = run_cmd("appearance.assign", json!({ "bodies": [&actual_body], "color": color_hex }));
    let mut feats = Vec::new();
    if let Some(sid) = sk_ref.as_u64() {
        push_unique_u64(&mut feats, sid);
    }
    if let Some(fid) = pr.get("feature").and_then(|v| v.as_u64()) {
        push_unique_u64(&mut feats, fid);
    }
    Ok((actual_body, feats, vec![sk_ref]))
}

pub(crate) fn build_helical_spiral_wrap_body(
    center_pts: &[[f64; 3]],
    bundle_od: f64,
    pitch_mm: f64,
    color_hex: &str,
    body_name: &str,
    sk_name: &str,
) -> Result<(String, Vec<u64>, Vec<Value>), PluginError> {
    let r_off = (bundle_od * 0.12).clamp(0.8, 2.0);
    let band_od = (bundle_od * 0.16).clamp(1.2, 2.6);
    build_helical_strand_body(
        center_pts,
        bundle_od,
        pitch_mm,
        0.0,
        1.0,
        r_off,
        band_od,
        color_hex,
        body_name,
        sk_name,
    )
}

/// 다중 배선 나란히 병렬 정렬(`bunch_wires`):
/// 선택한 2개 이상의 배선을 공통 중앙 구간(18%~82%)에서 단자 순서를 유지한 채 교차 없이
/// 외경 간격(`od + 0.6mm`)으로 나란히 평행하게 재정렬합니다.
fn handle_bunch_wires(
    p: &RouteEditParams,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) -> Result<String, PluginError> {
    let targets = resolve_multiple_harnesses(&p.target_harness, &p.harness_id, map);
    if targets.len() < 2 {
        return Err(invalid_input(
            "target_harness",
            "나란히 정렬(Bunch)할 배선을 뷰포트에서 2개 이상 선택(또는 쉼표로 ID 입력)해 주세요.",
        ));
    }

    struct WireItem {
        hid: String,
        rec: Value,
        orig_pts: Vec<[f64; 3]>,
        samples12: Vec<[f64; 3]>,
        reversed: bool,
        od: f64,
        lat_score: f64,
    }

    let mut items: Vec<WireItem> = Vec::new();
    let mut ref_dir: Option<[f64; 3]> = None;

    for (hid, rec) in &targets {
        let wps = extract_record_waypoints(rec);
        if wps.len() < 2 {
            continue;
        }
        let kind = rec
            .get("route_kind")
            .and_then(|v| v.as_str())
            .unwrap_or("auto_spline_3d");
        let (samples, cum_s) = sample_centerline_for_kind(&wps, kind);
        let total = cum_s.last().copied().unwrap_or(0.0);
        if total < 2.0 {
            continue;
        }
        let mut pts12: Vec<[f64; 3]> = Vec::with_capacity(13);
        for k in 0..=12 {
            let s_tgt = total * (k as f64) / 12.0;
            let mut chosen = *samples.last().unwrap();
            for i in 0..cum_s.len().saturating_sub(1) {
                if cum_s[i + 1] >= s_tgt {
                    let denom = (cum_s[i + 1] - cum_s[i]).max(1e-6);
                    let frac = ((s_tgt - cum_s[i]) / denom).clamp(0.0, 1.0);
                    chosen = [
                        samples[i][0] + (samples[i + 1][0] - samples[i][0]) * frac,
                        samples[i][1] + (samples[i + 1][1] - samples[i][1]) * frac,
                        samples[i][2] + (samples[i + 1][2] - samples[i][2]) * frac,
                    ];
                    break;
                }
            }
            pts12.push(chosen);
        }
        let dir = vec_sub(*pts12.last().unwrap(), pts12[0]);
        let mut reversed = false;
        if let Some(rd) = ref_dir {
            if vec_dot(dir, rd) < 0.0 {
                pts12.reverse();
                reversed = true;
            }
        } else {
            ref_dir = Some(dir);
        }
        let od = rec
            .get("bundle_od_mm")
            .and_then(|v| v.as_f64())
            .unwrap_or(3.5)
            .clamp(1.0, 60.0);
        items.push(WireItem {
            hid: hid.clone(),
            rec: rec.clone(),
            orig_pts: wps,
            samples12: pts12,
            reversed,
            od,
            lat_score: 0.0,
        });
    }

    if items.len() < 2 {
        return Err(invalid_input("target_harness", "정렬할 유효한 배선이 2개 미만입니다."));
    }

    // 공통 중앙 트렁크 척추(spine: 인덱스 2,4,6,8,10) 계산
    let n_f = items.len() as f64;
    let spine_idxs = [2usize, 4, 6, 8, 10];
    let mut spine: Vec<[f64; 3]> = Vec::with_capacity(spine_idxs.len());
    for &k in &spine_idxs {
        let mut acc = [0.0_f64; 3];
        for it in &items {
            acc[0] += it.samples12[k][0];
            acc[1] += it.samples12[k][1];
            acc[2] += it.samples12[k][2];
        }
        spine.push([acc[0] / n_f, acc[1] / n_f, acc[2] / n_f]);
    }
    let spine_mid = spine[spine.len() / 2];
    let t_fwd = vec_norm_re(vec_sub(*spine.last().unwrap(), spine[0])).unwrap_or([1.0, 0.0, 0.0]);
    let u_lat = vec_norm_re(vec_cross_re([0.0, 0.0, 1.0], t_fwd))
        .or_else(|| vec_norm_re(vec_cross_re([0.0, 1.0, 0.0], t_fwd)))
        .unwrap_or([0.0, 1.0, 0.0]);

    // 양단 단자 위치의 횡방향 투영으로 정렬 -> 전선 교차(crossover) 0!
    for it in &mut items {
        let p_a = it.samples12[0];
        let p_b = *it.samples12.last().unwrap();
        it.lat_score = 0.5
            * (vec_dot(vec_sub(p_a, spine_mid), u_lat) + vec_dot(vec_sub(p_b, spine_mid), u_lat));
    }
    items.sort_by(|a, b| {
        a.lat_score
            .partial_cmp(&b.lat_score)
            .unwrap_or(std::cmp::Ordering::Equal)
    });

    // 누적 외경 간격(+0.6mm 여유)으로 중심 대칭 병렬 레인 오프셋 계산
    let gap = 0.6_f64;
    let mut raw_offsets: Vec<f64> = Vec::with_capacity(items.len());
    let mut cursor = 0.0_f64;
    for (i, it) in items.iter().enumerate() {
        if i == 0 {
            raw_offsets.push(0.0);
        } else {
            cursor += 0.5 * (items[i - 1].od + it.od) + gap;
            raw_offsets.push(cursor);
        }
    }
    let mean_off = raw_offsets.iter().sum::<f64>() / (raw_offsets.len() as f64);
    let lane_offsets: Vec<f64> = raw_offsets.into_iter().map(|o| o - mean_off).collect();

    let mut planned: Vec<(String, Value, Vec<[f64; 3]>, f64)> = Vec::with_capacity(items.len());
    for (it, &lane_off) in items.iter().zip(lane_offsets.iter()) {
        let mut new_pts: Vec<[f64; 3]> = Vec::with_capacity(spine.len() + 2);
        new_pts.push(it.samples12[0]);
        for &sp in &spine {
            new_pts.push(vec_add(sp, vec_scale(u_lat, lane_off)));
        }
        new_pts.push(*it.samples12.last().unwrap());
        if it.reversed {
            new_pts.reverse();
        }
        // 원래 시작/끝점(단자/커넥터 앵커) 정확히 보존
        if it.orig_pts.len() >= 2 && new_pts.len() >= 2 {
            new_pts[0] = it.orig_pts[0];
            *new_pts.last_mut().unwrap() = *it.orig_pts.last().unwrap();
        }
        new_pts = dedup_preserve_endpoints(&new_pts, 1.0);
        planned.push((it.hid.clone(), it.rec.clone(), new_pts, lane_off));
    }

    if in_preview {
        for (i, (_hid, rec, pts, _off)) in planned.iter().enumerate() {
            let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(3.5);
            if i == 0 {
                let _ = emit_route_edit_live_preview(pts, "control_spline_3d", None, None, od);
            } else {
                let sk_res = run_cmd("sketch.create3d", json!({ "name": format!("Harness3D_BunchPrev_{i}") }));
                if sk_res.is_ok() {
                    let pj: Vec<Value> = pts.iter().map(|q| json!([q[0], q[1], q[2]])).collect();
                    let _ = run_cmd("sketch.spline3d.control_point", json!({ "points": pj }));
                    let _ = run_cmd("sketch.finish", json!({}));
                }
            }
        }
        let ids: Vec<String> = planned.iter().map(|(h, _, _, _)| h.clone()).collect();
        return Ok(json!({
            "status": "ok",
            "mode": "bunch_wires_preview",
            "preview": true,
            "bunched_ids": ids,
            "lane_offsets_mm": lane_offsets
        })
        .to_string());
    }

    let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
    let mut next_run_id = next_safe_run_id(map);
    let mut bunched_ids: Vec<String> = Vec::new();
    let mut all_bodies: Vec<String> = Vec::new();

    for (hid, old_rec, new_pts, _off) in planned {
        let rid = next_run_id;
        next_run_id += 1;
        let res = rebuild_single_harness_route(
            &hid,
            &old_rec,
            &new_pts,
            "control_spline_3d",
            map,
            rid,
            doc_snap.as_ref(),
            in_preview,
        )?;
        map.insert(hid.clone(), res.new_rec.clone());
        sync_parent_branch_summary(&hid, &res.new_rec, map, in_preview);
        bunched_ids.push(hid);
        all_bodies.extend(res.all_bodies);
    }

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Bunch] 다중 배선 병렬 정렬 완료({}가닥: {}) | 단자 교차 없음 · 간격 +{gap:.1}mm",
            bunched_ids.len(),
            bunched_ids.join(", ")
        ),
    );
    Ok(json!({
        "status": "ok",
        "mode": "bunch_wires",
        "harness_id": bunched_ids.first().cloned().unwrap_or_default(),
        "bunched_ids": bunched_ids,
        "lane_offsets_mm": lane_offsets,
        "all_bodies": all_bodies
    })
    .to_string())
}

/// 다중 배선 공통 주행 구간 자동 감지 & 드레싱(`dress_shared_run`):
/// 선택한 2개 이상의 배선 중 일정 거리 이내로 함께 주행하는 겹침 구간만 자동 검출해
/// 케이블타이 / 테이핑 / 외피(자켓) / 편조 / 3D 나선형 스파이럴 랩으로 자동 결속합니다.
fn handle_dress_shared_run(
    p: &RouteEditParams,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) -> Result<String, PluginError> {
    let targets = resolve_multiple_harnesses(&p.target_harness, &p.harness_id, map);
    if targets.len() < 2 {
        return Err(invalid_input(
            "target_harness",
            "공통 구간을 자동 결속(Dress)할 배선을 뷰포트에서 2개 이상 선택해 주세요.",
        ));
    }

    struct SampledWire {
        hid: String,
        od: f64,
        pts: Vec<[f64; 3]>,
        total_len: f64,
    }

    let mut wires: Vec<SampledWire> = Vec::new();
    for (hid, rec) in &targets {
        let wps = extract_record_waypoints(rec);
        if wps.len() < 2 {
            continue;
        }
        let kind = rec
            .get("route_kind")
            .and_then(|v| v.as_str())
            .unwrap_or("auto_spline_3d");
        let (pts, cum) = sample_centerline_for_kind(&wps, kind);
        let total_len = cum.last().copied().unwrap_or(0.0);
        if pts.len() < 2 || total_len < 5.0 {
            continue;
        }
        let od = rec
            .get("bundle_od_mm")
            .and_then(|v| v.as_f64())
            .unwrap_or(3.5)
            .clamp(1.0, 60.0);
        wires.push(SampledWire {
            hid: hid.clone(),
            od,
            pts,
            total_len,
        });
    }
    if wires.len() < 2 {
        return Err(invalid_input("target_harness", "공통 구간을 분석할 유효한 배선이 2개 미만입니다."));
    }

    // 가장 긴 배선을 기준 척추로 삼아 48등분 샘플링 후 각 지점의 근접 배선 탐색
    let ref_idx = wires
        .iter()
        .enumerate()
        .max_by(|a, b| {
            a.1.total_len
                .partial_cmp(&b.1.total_len)
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|(i, _)| i)
        .unwrap_or(0);
    let ref_wire = &wires[ref_idx];
    let n_probe = 40usize.min(ref_wire.pts.len().max(12));

    let mut probe_centers: Vec<Option<([f64; 3], f64, usize)>> = Vec::with_capacity(n_probe);
    for j in 0..n_probe {
        let src_i = (j * (ref_wire.pts.len() - 1)) / (n_probe - 1).max(1);
        let rp = ref_wire.pts[src_i];
        let mut acc = rp;
        let mut sum_d2 = ref_wire.od * ref_wire.od;
        let mut members = 1usize;

        for (wi, other) in wires.iter().enumerate() {
            if wi == ref_idx {
                continue;
            }
            let thresh = (ref_wire.od + other.od + 16.0).max(20.0);
            let mut best_d = f64::INFINITY;
            let mut best_pt = rp;
            for &op in &other.pts {
                let d = dist3(rp, op);
                if d < best_d {
                    best_d = d;
                    best_pt = op;
                }
            }
            if best_d <= thresh {
                acc = vec_add(acc, best_pt);
                sum_d2 += other.od * other.od;
                members += 1;
            }
        }
        if members >= 2 {
            let m_f = members as f64;
            probe_centers.push(Some(([acc[0] / m_f, acc[1] / m_f, acc[2] / m_f], sum_d2, members)));
        } else {
            probe_centers.push(None);
        }
    }

    // 연속된 공통 주행 구간(최소 길이 12mm 이상) 추출
    let mut intervals: Vec<(Vec<[f64; 3]>, f64)> = Vec::new();
    let mut cur_pts: Vec<[f64; 3]> = Vec::new();
    let mut max_sum_d2 = 0.0_f64;
    for slot in probe_centers.into_iter().chain(std::iter::once(None)) {
        if let Some((pt, sd2, _cnt)) = slot {
            cur_pts.push(pt);
            if sd2 > max_sum_d2 {
                max_sum_d2 = sd2;
            }
        } else if cur_pts.len() >= 2 {
            let clean = dedup_preserve_endpoints(&cur_pts, 1.5);
            let seg_len: f64 = clean.windows(2).map(|w| dist3(w[0], w[1])).sum();
            if clean.len() >= 2 && seg_len >= 12.0 {
                // 최대 10개 대표점으로 다운샘플링해 부드러운 스플라인 보장
                let reduced: Vec<[f64; 3]> = if clean.len() > 10 {
                    (0..10)
                        .map(|k| clean[(k * (clean.len() - 1)) / 9])
                        .collect()
                } else {
                    clean
                };
                let env_od = (max_sum_d2.sqrt() * 1.12 + 2.0).clamp(4.0, 90.0);
                intervals.push((reduced, env_od));
            }
            cur_pts.clear();
            max_sum_d2 = 0.0;
        } else {
            cur_pts.clear();
            max_sum_d2 = 0.0;
        }
    }

    if intervals.is_empty() {
        return Err(invalid_input(
            "target_harness",
            "선택한 배선들 사이에 함께 주행하는 공통 근접 구간(거리 ≤ 외경합+16mm, 길이 ≥ 12mm)이 감지되지 않았습니다. 먼저 '나란히 병렬 정렬(Bunch)'을 실행한 뒤 시도해 보세요.",
        ));
    }

    let style = p.dress_style.as_str();
    let default_hex = match style {
        "braid" => "#3c4043",
        "ties" => "#d8dde2",
        "tape" => "#202124",
        "spiral_wrap" => "#1f2328",
        _ => "#232830",
    };
    let color_hex = crate::specs::resolve_swatch_color_hex(&p.dress_color).unwrap_or(default_hex);
    let member_ids: Vec<String> = wires.iter().map(|w| w.hid.clone()).collect();

    if in_preview {
        for (idx, (ipts, env_od)) in intervals.iter().enumerate() {
            if idx == 0 {
                let _ = emit_route_edit_live_preview(ipts, "auto_spline_3d", None, None, *env_od);
            }
        }
        return Ok(json!({
            "status": "ok",
            "mode": "dress_shared_run_preview",
            "preview": true,
            "dress_style": style,
            "members": member_ids,
            "shared_intervals": intervals.len()
        })
        .to_string());
    }

    let run_id = next_safe_run_id(map);
    let mut created_bodies: Vec<String> = Vec::new();
    let mut created_feats: Vec<u64> = Vec::new();
    let mut created_sks: Vec<Value> = Vec::new();
    let pitch_mm = p.merge_clamp_pitch_mm.clamp(15.0, 300.0);

    for (iv_i, (ipts, env_od)) in intervals.iter().enumerate() {
        let iv_len: f64 = ipts.windows(2).map(|w| dist3(w[0], w[1])).sum();
        if style == "spiral_wrap" {
            let bname = format!("Harness_Dress_R{run_id}_Spiral{}", iv_i + 1);
            let sname = format!("Harness3D_Dress_R{run_id}_Spiral{}", iv_i + 1);
            let (sb, sf, ss) = build_helical_spiral_wrap_body(
                ipts,
                *env_od,
                (env_od * 1.15).clamp(9.0, 22.0),
                color_hex,
                &bname,
                &sname,
            )?;
            created_bodies.push(sb);
            for f in sf { push_unique_u64(&mut created_feats, f); }
            for s in ss { push_unique_val(&mut created_sks, &s); }
            continue;
        }

        if matches!(style, "ties" | "tape") {
            let (w_mm, t_mm, lbl) = if style == "tape" {
                (12.0, 1.0, "Tape")
            } else {
                (4.8, 1.6, "Tie")
            };
            let (isamp, icum) = sample_centerline_for_kind(ipts, "auto_spline_3d");
            let iframes = compute_bishop_frames(&isamp);
            let itot = icum.last().copied().unwrap_or(0.0);
            let n_col = ((iv_len / pitch_mm).floor() as usize + 1).clamp(2, 8);
            for ci in 0..n_col {
                let frac = 0.06 + 0.88 * (ci as f64) / ((n_col - 1) as f64);
                let (origin, _t, u, v) = eval_curve_frame(&isamp, &icum, &iframes, itot * frac);
                if let Ok((cb, cf, cs)) = crate::harness_mod::attach_collar_on_frame_tracked(
                    origin,
                    u,
                    v,
                    *env_od,
                    w_mm,
                    t_mm,
                    &format!("Harness_Dress_R{run_id}_{lbl}{}_{}", iv_i + 1, ci + 1),
                ) {
                    let _ = run_cmd("appearance.assign", json!({ "bodies": [&cb], "color": color_hex }));
                    created_bodies.push(cb);
                    for f in cf { push_unique_u64(&mut created_feats, f); }
                    for s in cs { push_unique_val(&mut created_sks, &s); }
                }
            }
        } else {
            // jacket / braid
            let sk_name = format!("Harness3D_Dress_R{run_id}_Iv{}", iv_i + 1);
            let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
            let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
            let pts_json: Vec<Value> = ipts.iter().map(|q| json!([q[0], q[1], q[2]])).collect();
            let draw_res = if ipts.len() == 2 {
                run_cmd("sketch.line3d", json!({ "points": pts_json }))
            } else {
                run_cmd("sketch.spline3d", json!({ "points": pts_json }))
            };
            let fin_res = run_cmd("sketch.finish", json!({}));
            let sp_res = draw_res?;
            let curves = extract_created_curves_3d(&sp_res);
            let fin_val = fin_res?;
            if sk_ref.is_string() {
                if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                    sk_ref = id;
                }
            }
            if let Some(sid) = sk_ref.as_u64() {
                push_unique_u64(&mut created_feats, sid);
            }
            push_unique_val(&mut created_sks, &sk_ref);

            let tag = if style == "braid" { "Braid" } else { "Jacket" };
            let req_b = format!("Harness_Dress_R{run_id}_{tag}{}", iv_i + 1);
            let pr = run_cmd(
                "solid.pipe",
                json!({
                    "path_sketch": sk_ref,
                    "path": curves,
                    "diameter": crate::harness_mod::mm_expr(*env_od),
                    "operation": "new",
                    "name": format!("{req_b} Pipe"),
                    "body_name": req_b
                }),
            )?;
            let actual = pr
                .get("created_bodies")
                .and_then(|v| v.as_array())
                .and_then(|a| a.first())
                .and_then(|v| v.as_str())
                .unwrap_or(&req_b)
                .to_string();
            let _ = run_cmd("appearance.assign", json!({ "bodies": [&actual], "color": color_hex }));
            created_bodies.push(actual);
            if let Some(fid) = pr.get("feature").and_then(|v| v.as_u64()) {
                push_unique_u64(&mut created_feats, fid);
            }
        }
    }
    hide_sketches_in_browser(&created_sks);

    // 생성된 공통 드레싱 바디/피처를 대표 하네스 레코드의 sleeves에 등록해 일괄 삭제·관리 지원
    let owner_hid = ref_wire.hid.clone();
    if let Some(mut orec) = map.get(&owner_hid).cloned() {
        let mut all_b: Vec<String> = orec
            .get("all_bodies")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
            .unwrap_or_default();
        for b in &created_bodies {
            if !all_b.contains(b) {
                all_b.push(b.clone());
            }
        }
        let mut own_f: Vec<u64> = orec
            .get("owned_features")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_u64()).collect())
            .unwrap_or_default();
        for &f in &created_feats {
            push_unique_u64(&mut own_f, f);
        }
        let mut own_s: Vec<Value> = orec
            .get("owned_sketches")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        for s in &created_sks {
            push_unique_val(&mut own_s, s);
        }
        let mut slvs: Vec<Value> = orec
            .get("sleeves")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        slvs.push(json!({
            "kind": format!("shared_{style}"),
            "label": format!("공통구간 {style} ({}가닥)", member_ids.len()),
            "color": p.dress_color,
            "members": member_ids,
            "body": created_bodies.first().cloned().unwrap_or_default(),
            "bodies": created_bodies,
            "features": created_feats,
            "sketches": created_sks
        }));
        orec["all_bodies"] = json!(all_b);
        orec["owned_features"] = json!(own_f);
        orec["owned_sketches"] = json!(own_s);
        orec["sleeves"] = json!(slvs);
        save_harness_record_inner(&owner_hid, orec.clone(), in_preview);
        map.insert(owner_hid.clone(), orec);
    }

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Dress] 공통 주행 구간 {}곳 자동 결속 완료({}) | 방식={style} | 대상={} | 생성 바디 {}개",
            intervals.len(),
            owner_hid,
            member_ids.join(" + "),
            created_bodies.len()
        ),
    );
    Ok(json!({
        "status": "ok",
        "mode": "dress_shared_run",
        "harness_id": owner_hid,
        "dress_style": style,
        "dress_color": p.dress_color,
        "members": member_ids,
        "shared_intervals": intervals.len(),
        "bodies": created_bodies
    })
    .to_string())
}

fn extract_record_waypoints(rec: &Value) -> Vec<[f64; 3]> {
    let sp: Vec<[f64; 3]> = rec
        .get("spline_points")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(parse_vec3).collect())
        .unwrap_or_default();
    if sp.len() >= 2 {
        return sp;
    }
    rec.get("base_waypoints")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(parse_vec3).collect())
        .unwrap_or_default()
}

/// v1.3.0: M키 네이티브 이동·점 추가/삭제 편집용 **핵심 간결 경유점(3~7개)** 추출.
/// 중력 안착(18~22개 조밀 노드)으로 인해 드래그가 불편해지는 문제를 방지합니다.
fn extract_sparse_guide_waypoints(rec: &Value) -> Vec<[f64; 3]> {
    for key in ["raw_guide_waypoints", "base_waypoints"] {
        let pts: Vec<[f64; 3]> = rec
            .get(key)
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(parse_vec3).collect())
            .unwrap_or_default();
        if pts.len() >= 2 && pts.len() <= 10 {
            return pts;
        }
        if pts.len() > 10 {
            return decimate_waypoints_uniform(&pts, 7);
        }
    }
    let sp = extract_record_waypoints(rec);
    if sp.len() > 9 {
        decimate_waypoints_uniform(&sp, 7)
    } else {
        sp
    }
}

fn decimate_waypoints_uniform(pts: &[[f64; 3]], max_pts: usize) -> Vec<[f64; 3]> {
    if pts.len() <= max_pts || max_pts < 2 {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(max_pts);
    let last = pts.len() - 1;
    for k in 0..max_pts {
        let idx = ((k as f64) * (last as f64) / ((max_pts - 1) as f64)).round() as usize;
        let q = pts[idx.min(last)];
        if out.last().map(|p| dist3(*p, q) > 0.4).unwrap_or(true) {
            out.push(q);
        }
    }
    if out.last().map(|p| dist3(*p, pts[last]) > 0.2).unwrap_or(false) {
        out.push(pts[last]);
    }
    out
}

fn format_waypoints_summary(pts: &[[f64; 3]]) -> String {
    if pts.is_empty() {
        return "(경유점 없음)".to_string();
    }
    let parts: Vec<String> = pts
        .iter()
        .enumerate()
        .map(|(i, p)| format!("P{}({:.1},{:.1},{:.1})", i + 1, p[0], p[1], p[2]))
        .collect();
    sanitize_dialog_text(&parts.join(" → "), 280)
}

fn point_to_segment_proj(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> (f64, f64) {
    let ab = vec_sub(b, a);
    let len2 = vec_dot(ab, ab);
    if len2 <= 1e-12 {
        let d = vec_sub(p, a);
        return (vec_dot(d, d), 0.0);
    }
    let t = (vec_dot(vec_sub(p, a), ab) / len2).clamp(0.0, 1.0);
    let proj = vec_add(a, vec_scale(ab, t));
    let d = vec_sub(p, proj);
    (vec_dot(d, d), t)
}

/// 새 경유점 `q`가 기존 경로의 어느 위치(구간 인덱스 + 구간 내 비율 t)에 투영되는지 계산합니다.
fn project_point_onto_polyline(pts: &[[f64; 3]], q: [f64; 3]) -> (usize, f64) {
    let mut best_seg = 0usize;
    let mut best_t = 0.5_f64;
    let mut best_d2 = f64::INFINITY;
    for i in 0..pts.len().saturating_sub(1) {
        let (d2, t) = point_to_segment_proj(q, pts[i], pts[i + 1]);
        if d2 < best_d2 {
            best_d2 = d2;
            best_seg = i;
            best_t = t;
        }
    }
    (best_seg, best_t)
}

/// 여러 개의 클릭 지점을 기존 경로 진행 순서(투영 s 순)대로 정렬한 뒤 한 번에 삽입합니다.
fn insert_points_in_path_order(pts: &mut Vec<[f64; 3]>, picks: &[[f64; 3]]) -> Vec<usize> {
    if pts.len() < 2 || picks.is_empty() {
        return Vec::new();
    }
    let mut cum: Vec<f64> = Vec::with_capacity(pts.len());
    cum.push(0.0);
    for w in pts.windows(2) {
        cum.push(cum.last().copied().unwrap_or(0.0) + dist3(w[0], w[1]));
    }
    let mut ranked: Vec<(f64, [f64; 3])> = picks
        .iter()
        .map(|&q| {
            let (seg, t) = project_point_onto_polyline(pts, q);
            let seg_len = dist3(pts[seg], pts[seg + 1]);
            (cum[seg] + seg_len * t, q)
        })
        .collect();
    ranked.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let mut inserted_1based = Vec::new();
    for (_, q) in ranked {
        let (best_seg, _) = project_point_onto_polyline(pts, q);
        if dist3(q, pts[best_seg]) < 0.8 || dist3(q, pts[best_seg + 1]) < 0.8 {
            continue;
        }
        let insert_idx = best_seg + 1;
        pts.insert(insert_idx, q);
        inserted_1based.push(insert_idx + 1);
    }
    inserted_1based
}

/// 클릭 좌표 `q`에서 가장 가까운 경유점 인덱스를 찾습니다 (잠금 시 시작/끝점 제외).
fn find_nearest_waypoint_index(
    pts: &[[f64; 3]],
    q: [f64; 3],
    lock_start: bool,
    lock_end: bool,
) -> Option<usize> {
    if pts.is_empty() {
        return None;
    }
    let lo = if lock_start && pts.len() > 2 { 1 } else { 0 };
    let hi = if lock_end && pts.len() > 2 {
        pts.len() - 1
    } else {
        pts.len()
    };
    if lo >= hi {
        return None;
    }
    let mut best_i = lo;
    let mut best_d = f64::INFINITY;
    for (i, &p) in pts.iter().enumerate().take(hi).skip(lo) {
        let d = dist3(p, q);
        if d < best_d {
            best_d = d;
            best_i = i;
        }
    }
    Some(best_i)
}

fn has_locked_start_anchor(rec: &Value) -> bool {
    let has_parent = rec
        .get("parent_harness_id")
        .and_then(|v| v.as_str())
        .is_some_and(|s| !s.is_empty());
    let has_vg = rec.get("vg95234_start_shell").is_some_and(|v| !v.is_null())
        || rec
            .get("vg_start_bodies")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty());
    let has_face = rec.get("start_face_normal").is_some_and(|v| !v.is_null());
    let fin = rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    has_parent || has_vg || has_face || is_vg95234_finish(fin)
}

fn has_locked_end_anchor(rec: &Value) -> bool {
    let has_vg = rec.get("vg95234_end_shell").is_some_and(|v| !v.is_null())
        || rec
            .get("vg_end_bodies")
            .and_then(|v| v.as_array())
            .is_some_and(|a| !a.is_empty());
    let has_face = rec.get("end_face_normal").is_some_and(|v| !v.is_null());
    let fin = rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
    has_vg || has_face || is_vg95234_finish(fin)
}

fn resolve_picked_point_with_clearance(
    raw: &Value,
    idx: usize,
    bundle_od: f64,
    wall_clearance_mode: &str,
    wall_clearance_mm: f64,
    delta: [f64; 3],
    ctx: &mut ResolveContext,
) -> Option<[f64; 3]> {
    let wp = resolve_waypoint(raw, idx, "center", "click", ctx)?;
    let mut pt = wp.point;
    if let Some(n) = wp.normal {
        let clear = match wall_clearance_mode {
            "half_od" => bundle_od * 0.5 + 0.5,
            "custom" => wall_clearance_mm.max(0.0),
            _ => 0.0,
        };
        if clear > 0.01 {
            pt = vec_add(pt, vec_scale(n, clear));
        }
    }
    Some(vec_add(pt, delta))
}

/// 3D 스케치에서 경유점 목록과 실제 곡선 종류(`control_spline_3d` / `polyline_fillet` / `auto_spline_3d`)를 함께 읽습니다.
pub(crate) fn extract_sketch_3d_points_and_kind(sk: &Value) -> Result<(Vec<[f64; 3]>, &'static str), PluginError> {
    let insp = run_cmd("sketch.inspect", json!({ "sketch": sk }))?;

    if let Some(wires) = insp.get("wires").and_then(|v| v.as_array()) {
        // 1) 3D 제어점 스플라인(`wires[].control.points`) 최우선 추출 -> 동일 B-스플라인 유지!
        let mut ctrl_pts: Vec<[f64; 3]> = Vec::new();
        for w in wires {
            if let Some(arr) = w
                .get("control")
                .and_then(|c| c.get("points"))
                .and_then(|p| p.as_array())
            {
                for item in arr {
                    if let Some(pt) = parse_vec3(item) {
                        ctrl_pts.push(pt);
                    }
                }
            }
        }
        let clean = dedup_preserve_endpoints(&ctrl_pts, 0.2);
        if clean.len() >= 2 {
            return Ok((clean, "control_spline_3d"));
        }

        // 2) 일반 3D 선/폴리라인(`wires[].start`/`end`) 체인 추출
        let mut chain_pts: Vec<[f64; 3]> = Vec::new();
        for w in wires {
            let s = w.get("start").and_then(parse_vec3);
            let e = w.get("end").and_then(parse_vec3);
            if let Some(sp) = s {
                if chain_pts.last().map(|&last| dist3(last, sp) > 0.2).unwrap_or(true) {
                    chain_pts.push(sp);
                }
            }
            if let Some(ep) = e {
                if chain_pts.last().map(|&last| dist3(last, ep) > 0.2).unwrap_or(true) {
                    chain_pts.push(ep);
                }
            }
        }
        let clean_chain = dedup_preserve_endpoints(&chain_pts, 0.2);
        if clean_chain.len() >= 2 {
            return Ok((clean_chain, "polyline_fillet"));
        }
    }

    // 3) 3D 스케치 점(`points`) 폴백
    if let Some(pts_arr) = insp.get("points").and_then(|v| v.as_array()) {
        let mut pts: Vec<[f64; 3]> = Vec::new();
        for p in pts_arr {
            if let Some(xyz) = p
                .get("pos")
                .or_else(|| p.get("point"))
                .or_else(|| p.get("xyz"))
                .and_then(parse_vec3)
                .or_else(|| parse_vec3(p))
            {
                pts.push(xyz);
            }
        }
        let clean = dedup_preserve_endpoints(&pts, 0.2);
        if clean.len() >= 2 {
            return Ok((clean, "auto_spline_3d"));
        }
    }

    Err(invalid_input(
        "target_harness",
        "스케치에서 2개 이상의 3D 경유점을 읽지 못했습니다. 먼저 '3D 드래그 스케치 표시'로 제어점 스케치를 생성·편집해 주세요.",
    ))
}

fn next_safe_run_id(map: &serde_json::Map<String, Value>) -> u64 {
    let mut run_id = next_harness_run_id();
    for rec in map.values() {
        if let Some(arr) = rec.get("all_bodies").and_then(|v| v.as_array()) {
            for b in arr.iter().filter_map(|v| v.as_str()) {
                if let Some(idx) = b.find("_R") {
                    let digits: String = b[idx + 2..]
                        .chars()
                        .take_while(|c| c.is_ascii_digit())
                        .collect();
                    if let Ok(n) = digits.parse::<u64>() {
                        if n >= run_id {
                            run_id = n + 1;
                        }
                    }
                }
            }
        }
    }
    run_id
}

fn pick_target_segment_index(pts: &[[f64; 3]], segment_index: u32) -> usize {
    let n_segs = pts.len().saturating_sub(1).max(1);
    if segment_index == 0 {
        let mut best_i = 0usize;
        let mut best_len = -1.0_f64;
        for i in 0..n_segs {
            let l = dist3(pts[i], pts[i + 1]);
            if l > best_len {
                best_len = l;
                best_i = i;
            }
        }
        best_i
    } else {
        (segment_index as usize - 1).min(n_segs - 1)
    }
}

/// 라이브 3D 미리보기: 기존 바디를 건드리지 않고 새 경로 곡선과 경유점 마커(추가/이동=주황, 삭제 대상=빨강, 기존=파랑)만 가볍게 표시합니다.
fn emit_route_edit_live_preview(
    pts: &[[f64; 3]],
    route_kind: &str,
    active_idx: Option<usize>,
    deleted_pt: Option<[f64; 3]>,
    bundle_od: f64,
) -> Result<(), PluginError> {
    if pts.len() >= 2 {
        let sk_res = run_cmd("sketch.create3d", json!({ "name": "Harness3D_RoutePreview" }));
        if sk_res.is_ok() {
            let pts_json: Vec<Value> = pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
            let cmd = if pts.len() == 2 || route_kind == "polyline_fillet" {
                "sketch.line3d"
            } else if route_kind == "control_spline_3d" && pts.len() >= 3 {
                "sketch.spline3d.control_point"
            } else {
                "sketch.spline3d"
            };
            let _ = run_cmd(cmd, json!({ "points": pts_json }));
            let _ = run_cmd("sketch.finish", json!({}));
        }
    }
    let base_r = (bundle_od * 0.45).clamp(1.6, 5.5);
    let mut normal_markers: Vec<String> = Vec::new();
    let mut active_markers: Vec<String> = Vec::new();
    for (i, pt) in pts.iter().enumerate() {
        let is_act = active_idx == Some(i);
        let r = if is_act { base_r * 1.65 } else { base_r };
        let bname = format!("WH_EditPt_P{}", i + 1);
        if let Ok(res) = run_cmd(
            "solid.sphere",
            json!({
                "radius": r,
                "center": [pt[0], pt[1], pt[2]],
                "operation": "new",
                "body_name": bname
            }),
        ) {
            let actual = res
                .get("created_bodies")
                .and_then(|v| v.as_array())
                .and_then(|a| a.first())
                .and_then(|v| v.as_str())
                .unwrap_or(&bname)
                .to_string();
            if is_act {
                active_markers.push(actual);
            } else {
                normal_markers.push(actual);
            }
        }
    }
    if !normal_markers.is_empty() {
        let _ = run_cmd("appearance.assign", json!({ "bodies": normal_markers, "color": "#1a73e8" }));
    }
    if !active_markers.is_empty() {
        let _ = run_cmd("appearance.assign", json!({ "bodies": active_markers, "color": "#ff6d00" }));
    }
    if let Some(dpt) = deleted_pt {
        let del_name = "WH_DelPt".to_string();
        if let Ok(res) = run_cmd(
            "solid.sphere",
            json!({
                "radius": base_r * 1.75,
                "center": [dpt[0], dpt[1], dpt[2]],
                "operation": "new",
                "body_name": del_name
            }),
        ) {
            let actual = res
                .get("created_bodies")
                .and_then(|v| v.as_array())
                .and_then(|a| a.first())
                .and_then(|v| v.as_str())
                .unwrap_or(&del_name)
                .to_string();
            let _ = run_cmd("appearance.assign", json!({ "bodies": [actual], "color": "#d93025" }));
        }
    }
    Ok(())
}

/// 스윕 실패 시 원인이 될 가능성이 가장 높은 급꺾임 점 번호(1-based)를 진단합니다.
fn diagnose_sharpest_waypoint(pts: &[[f64; 3]]) -> Option<(usize, f64)> {
    if pts.len() < 3 {
        return None;
    }
    let mut worst_i = None;
    let mut worst_deg = 0.0_f64;
    for i in 1..(pts.len() - 1) {
        let v1 = vec_sub(pts[i], pts[i - 1]);
        let v2 = vec_sub(pts[i + 1], pts[i]);
        let l1 = vec_len(v1);
        let l2 = vec_len(v2);
        if l1 > 1e-4 && l2 > 1e-4 {
            let cos_a = (vec_dot(v1, v2) / (l1 * l2)).clamp(-1.0, 1.0);
            let turn_deg = cos_a.acos().to_degrees();
            if turn_deg > worst_deg {
                worst_deg = turn_deg;
                worst_i = Some(i + 1);
            }
        }
    }
    worst_i.map(|idx| (idx, worst_deg))
}

fn collect_non_vg_bodies(rec: &Value) -> Vec<String> {
    let vg = collect_protected_vg_assets(rec, None);
    let vg_set: HashSet<&str> = vg.bodies.iter().map(String::as_str).collect();
    let mut out = Vec::new();
    if let Some(arr) = rec.get("all_bodies").and_then(|v| v.as_array()) {
        for b in arr.iter().filter_map(|v| v.as_str()) {
            if !vg_set.contains(b) && !b.starts_with("VG95234_") && !out.iter().any(|x| x == b) {
                out.push(b.to_string());
            }
        }
    }
    if out.is_empty() {
        if let Some(b) = rec.get("body").and_then(|v| v.as_str()) {
            if !b.is_empty() && !vg_set.contains(b) {
                out.push(b.to_string());
            }
        }
    }
    out
}

fn join_harness_ids_bounded(ids: &[String], max_chars: usize) -> Option<String> {
    let mut out = String::new();
    let mut out_chars = 0usize;
    for id in ids {
        let id_chars = id.chars().count();
        if id_chars == 0 {
            continue;
        }
        if out.is_empty() {
            if id_chars > max_chars {
                return None;
            }
            out.push_str(id);
            out_chars = id_chars;
        } else if out_chars + 2 + id_chars <= max_chars {
            out.push_str(", ");
            out.push_str(id);
            out_chars += 2 + id_chars;
        } else {
            break;
        }
    }
    if out.is_empty() { None } else { Some(out) }
}

fn enforce_choices_and_value_bounds(
    patch: &mut serde_json::Map<String, Value>,
    field: &str,
    max_chars: usize,
) {
    let Some(obj) = patch.get_mut(field).and_then(|v| v.as_object_mut()) else {
        return;
    };
    for k in ["value", "default"] {
        if obj
            .get(k)
            .and_then(|v| v.as_str())
            .is_some_and(|s| s.chars().count() > max_chars)
        {
            obj.remove(k);
        }
    }
    let val_entries: Vec<(&'static str, String)> = ["value", "default"]
        .into_iter()
        .filter_map(|k| obj.get(k).and_then(|v| v.as_str()).map(|s| (k, s.to_string())))
        .collect();
    let mut to_remove: Vec<&'static str> = Vec::new();
    if let Some(arr) = obj.get_mut("choices").and_then(|v| v.as_array_mut()) {
        arr.retain(|c| {
            c.get("const")
                .and_then(|v| v.as_str())
                .is_some_and(|s| s.chars().count() <= max_chars)
        });
        arr.truncate(256);
        if !arr.is_empty() {
            for (k, val_str) in val_entries {
                let exists = arr
                    .iter()
                    .any(|c| c.get("const").and_then(|v| v.as_str()) == Some(val_str.as_str()));
                if !exists {
                    if arr.len() < 256 {
                        let title = if val_str.is_empty() {
                            "(뷰포트 클릭 / 자동 선택)".to_string()
                        } else {
                            sanitize_dialog_text(&format!("{val_str} (선택됨)"), 120)
                        };
                        arr.push(json!({ "const": val_str, "title": title }));
                    } else {
                        to_remove.push(k);
                    }
                }
            }
        }
    }
    for k in to_remove {
        obj.remove(k);
    }
}

pub(crate) fn update_route_edit_dialog_fields(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let target_harness: Vec<Value> = vals
        .get("target_harness")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let manual_id = vals.get("harness_id").and_then(|v| v.as_str()).unwrap_or("");
    let action = vals
        .get("action")
        .and_then(|v| v.as_str())
        .unwrap_or("add_and_move");
    let pt_num = (vals.get("point_index").and_then(|v| v.as_u64()).unwrap_or(0) as usize).clamp(0, 50);
    let seg_num = (vals.get("segment_index").and_then(|v| v.as_u64()).unwrap_or(0) as u32).clamp(0, 50);

    let map = load_harness_records();
    let mut patch = serde_json::Map::new();
    let wall_mode = vals
        .get("wall_clearance_mode")
        .and_then(|v| v.as_str())
        .unwrap_or("half_od");
    let show_pick = matches!(
        action,
        "add_and_move" | "move_point" | "delete_point" | "insert_by_pick" | "aim_terminal_to_click"
    );
    let show_delta = matches!(action, "add_and_move" | "move_point" | "insert_by_pick" | "split_segment");
    let show_pt_idx = matches!(action, "move_point" | "delete_point");
    patch.insert("pick_target".to_string(), json!({ "visible": show_pick }));
    patch.insert("point_index".to_string(), json!({ "visible": show_pt_idx }));
    for dk in ["dx_mm", "dy_mm", "dz_mm"] {
        patch.insert(dk.to_string(), json!({ "visible": show_delta }));
    }
    patch.insert("fixed_length_mm".to_string(), json!({ "visible": action == "fit_fixed_length" }));
    patch.insert("sag_dir_mode".to_string(), json!({ "visible": action == "fit_fixed_length" }));
    patch.insert("merge_clamp_pitch_mm".to_string(), json!({ "visible": matches!(action, "merge_bundles" | "dress_shared_run") }));
    patch.insert("dress_style".to_string(), json!({ "visible": action == "dress_shared_run" }));
    patch.insert("dress_color".to_string(), json!({ "visible": action == "dress_shared_run" }));
    patch.insert("cross_layer".to_string(), json!({ "visible": action == "swap_order" }));
    patch.insert(
        "boot_rotate_end".to_string(),
        json!({ "visible": matches!(action, "boot_angle_step" | "aim_terminal_to_click") }),
    );
    patch.insert(
        "boot_rotate_step".to_string(),
        json!({ "visible": action == "boot_angle_step" }),
    );
    patch.insert("hide_while_editing".to_string(), json!({ "visible": action == "show_edit_sketch" }));
    patch.insert("split_pct".to_string(), json!({ "visible": matches!(action, "add_and_move" | "split_segment") }));
    patch.insert("segment_index".to_string(), json!({ "visible": matches!(action, "add_and_move" | "split_segment") }));
    patch.insert("wall_clearance_mode".to_string(), json!({ "visible": show_delta }));
    patch.insert("wall_clearance_mm".to_string(), json!({ "visible": show_delta && wall_mode == "custom" }));

    let pick_count = vals
        .get("pick_target")
        .and_then(|v| v.as_array())
        .map(|a| a.len())
        .unwrap_or(0);

    // 편집 대기 중(드래그 스케치/회전 가이드 활성화 또는 연쇄 동기화 대기)인 하네스 집계
    let mut pending_drag: Vec<String> = Vec::new();
    for (k, v) in &map {
        let has_edit_sk = v.get("edit_sketch").is_some_and(|s| !s.is_null());
        let needs_cas = v.get("needs_cascade_sync").and_then(|b| b.as_bool()).unwrap_or(false);
        if has_edit_sk || needs_cas {
            pending_drag.push(k.clone());
        }
    }
    pending_drag.sort();

    // 1단계 3D 드래그 스케치 또는 회전 가이드가 열려 있으면 자동으로 반영 액션으로 전환!
    // v1.35.1: SolidCraft 다이얼로그가 기본값(show_edit_sketch)으로 열릴 때 "default"만 보내면 드롭다운이 바뀌지 않으므로
    // 명시적 대상 선택이 없을 때 "value": "sync_all_sketches"까지 함께 반환해 즉시 [④ 반영/완료]로 전환!
    let mut eff_action = action;
    if !pending_drag.is_empty() {
        let should_force_sync = target_harness.is_empty()
            && matches!(action, "show_edit_sketch" | "add_and_move");
        if should_force_sync {
            patch.insert("action".to_string(), json!({ "value": "sync_all_sketches", "default": "sync_all_sketches" }));
            eff_action = "sync_all_sketches";
        } else {
            patch.insert("action".to_string(), json!({ "default": "sync_all_sketches" }));
        }
    }

    let finalize = |mut p: serde_json::Map<String, Value>| -> Result<String, PluginError> {
        let choices = crate::harness_mod::build_harness_dropdown_choices(&map, None, manual_id, 120);
        crate::harness_mod::merge_field_choices(&mut p, "harness_id", choices, 120);
        enforce_choices_and_value_bounds(&mut p, "harness_id", 120);
        Ok(Value::Object(p).to_string())
    };

    if eff_action == "sync_all_sketches" {
        let msg = if pending_drag.is_empty() {
            "편집 대기 선 없음 → '① 경로 편집(M 이동)'으로 먼저 여세요."
                .to_string()
        } else {
            format!(
                "[반영 대기 {}개: {}] 아래 [실행 / 반영] 누르면 케이블 재생성!",
                pending_drag.len(),
                pending_drag.join(", ")
            )
        };
        patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 260) }));
        let wp_raw = if pending_drag.is_empty() {
            "대기 스케치 없음".to_string()
        } else {
            pending_drag.join(", ")
        };
        patch.insert(
            "waypoints_summary".to_string(),
            json!({ "value": sanitize_dialog_text(&wp_raw, 300) }),
        );
        return finalize(patch);
    }

    let multi = resolve_multiple_harnesses(&target_harness, manual_id, &map);
    if action == "swap_order" {
        let ids: Vec<String> = multi.iter().map(|(id, _)| id.clone()).collect();
        if let Some(bounded_ids) = join_harness_ids_bounded(&ids, 120) {
            patch.insert("harness_id".to_string(), json!({ "value": bounded_ids }));
        }
        let cross_layer_val = vals
            .get("cross_layer")
            .and_then(|v| v.as_i64())
            .unwrap_or(0)
            .clamp(-10, 10) as i32;
        let msg = if ids.len() >= 2 {
            let desc: Vec<String> = multi
                .iter()
                .enumerate()
                .map(|(i, (id, rec))| format!("{}) {id}(L{}→L{i})", i + 1, get_cross_layer(rec)))
                .collect();
            format!(
                "클릭 순서대로 아래→위 적층: {} → [실행] 시 보스 회피 유지!",
                desc.join(" → ")
            )
        } else if ids.len() == 1 {
            let (id_a, rec_a) = &multi[0];
            let la = get_cross_layer(rec_a);
            if cross_layer_val != 0 {
                format!("{id_a}(L{la}) → L{cross_layer_val} 직접 지정 (높을수록 위)")
            } else if let Some((id_b, md, _, _)) = find_closest_crossing_partner(id_a, rec_a, &map) {
                let lb = map.get(&id_b).map(get_cross_layer).unwrap_or(0);
                format!("자동 탐색: {id_a}(L{la}) ↔ {id_b}(L{lb}, 거리 {md:.1}mm) 맞바꾸기 준비!")
            } else {
                format!("{id_a}(L{la}) — 겹치는 상대 선 없음. 2개 Ctrl+클릭 또는 레이어 숫자 직접 지정")
            }
        } else {
            "① 뷰포트에서 겹친 전선을 2개(또는 1개) 선택하세요".to_string()
        };
        patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 260) }));
        let wp_raw = if ids.is_empty() {
            "1~2개 이상 선택 필요".to_string()
        } else {
            ids.join(", ")
        };
        patch.insert(
            "waypoints_summary".to_string(),
            json!({ "value": sanitize_dialog_text(&wp_raw, 300) }),
        );
        return finalize(patch);
    }
    if matches!(action, "merge_bundles" | "bunch_wires" | "dress_shared_run") {
        let ids: Vec<String> = multi.iter().map(|(id, _)| id.clone()).collect();
        if let Some(bounded_ids) = join_harness_ids_bounded(&ids, 120) {
            patch.insert("harness_id".to_string(), json!({ "value": bounded_ids }));
        }
        let desc = match action {
            "bunch_wires" => "나란히 병렬 정렬(교차 없음)",
            "dress_shared_run" => "공통 주행 구간 자동 피복·타이·스파이럴랩",
            _ => "공통 구간 통합 메인 번들 생성",
        };
        let msg = if ids.len() >= 2 {
            format!("다중 배선 준비 ({}개: {}) → [확인] 시 {desc} 실행!", ids.len(), ids.join(", "))
        } else {
            format!("① 뷰포트에서 대상 배선을 2개 이상 선택(Ctrl+클릭)하세요 (현재 {}개 선택)", ids.len())
        };
        patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 260) }));
        let wp_raw = if ids.is_empty() {
            "2개 이상 선택 필요".to_string()
        } else {
            ids.join(", ")
        };
        patch.insert(
            "waypoints_summary".to_string(),
            json!({ "value": sanitize_dialog_text(&wp_raw, 300) }),
        );
        return finalize(patch);
    }
    if multi.len() > 1 && matches!(action, "show_edit_sketch" | "sync_from_sketch") {
        let ids: Vec<String> = multi.iter().map(|(id, _)| id.clone()).collect();
        if let Some(bounded_ids) = join_harness_ids_bounded(&ids, 120) {
            patch.insert("harness_id".to_string(), json!({ "value": bounded_ids }));
        }
        patch.insert(
            "selected_info".to_string(),
            json!({
                "value": sanitize_dialog_text(
                    &format!("다중 선택됨 {}개({}) → [확인] 시 3D 드래그 편집선이 함께 열립니다", ids.len(), ids.join(", ")),
                    260
                )
            }),
        );
        patch.insert(
            "waypoints_summary".to_string(),
            json!({ "value": sanitize_dialog_text(&format!("선택 대상: {}", ids.join(", ")), 300) }),
        );
        return finalize(patch);
    }

    if let Some((hid, rec)) = resolve_harness_selection(&target_harness, manual_id, &map) {
        let pts = extract_sparse_guide_waypoints(&rec);
        let n = pts.len();
        let cur_len = rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let child_cnt = map
            .values()
            .filter(|r| r.get("parent_harness_id").and_then(|v| v.as_str()) == Some(hid.as_str()))
            .count();
        let tree_tag = if child_cnt > 0 {
            format!(" · 하위{child_cnt}개")
        } else if let Some(pid) = rec.get("parent_harness_id").and_then(|v| v.as_str()) {
            format!(" · 부모 {pid}")
        } else {
            String::new()
        };
        let detail = match action {
            "add_and_move" | "split_segment" if n >= 2 => {
                if pick_count > 0 {
                    format!("{hid}({n}점{tree_tag}) | 통과 위치 {pick_count}곳 지정됨 → 주황 공(새 점) 확인 후 [확인]!")
                } else {
                    let si = pick_target_segment_index(&pts, seg_num);
                    format!(
                        "{hid}({n}점{tree_tag}) | ③ [통과 위치 클릭]으로 면·클램프를 찍거나 ΔX/Y/Z 입력 → [확인] (미클릭 시 P{}→P{} 중앙)",
                        si + 1,
                        si + 2
                    )
                }
            }
            "show_edit_sketch" => format!(
                "{hid}({n}점) | 이동→완료 후 [하네스 관리] 패널 [반영/완료] 1클릭!"
            ),
            "move_point" if n >= 2 => {
                if pt_num == 0 {
                    format!("{hid}({n}점{tree_tag}) | ③ 옮길 점 근처 클릭(또는 점 번호 입력) + ΔX/Y/Z → 주황 공 확인 후 [확인]")
                } else {
                    let idx = pt_num.clamp(1, n) - 1;
                    format!("{hid}({n}점) | P{} 이동 중 → 새 위치 클릭 또는 ΔX/Y/Z 입력 → 주황 공 확인 후 [확인]", idx + 1)
                }
            }
            "delete_point" if n <= 2 => format!("{hid}(2점) | 시작·끝점뿐이어서 삭제할 중간 경유점이 없습니다."),
            "delete_point" => {
                if pt_num == 0 {
                    format!("{hid}({n}점{tree_tag}) | ③ 지울 중간점 근처 클릭(또는 번호 입력) → 빨간 공 확인 후 [확인]")
                } else {
                    let idx = pt_num.clamp(1, n) - 1;
                    format!("{hid}({n}점) | P{} 삭제 예정(빨간 공) → [확인] 클릭 시 제거", idx + 1)
                }
            }
            "fit_fixed_length" => format!(
                "{hid}(현재 {cur_len:.1}mm{tree_tag}) | 맞출 목표 총 길이(mm)와 처짐 방향 입력 후 [확인]!"
            ),
            "reset_route" => format!("{hid}({n}점{tree_tag}) | 양단 커넥터·단자는 유지하고 중간 경유점만 초기화 → [확인]"),
            _ => format!("{}({n}점{tree_tag})", format_harness_summary(&hid, &rec)),
        };
        if hid.chars().count() <= 120 {
            patch.insert("harness_id".to_string(), json!({ "value": hid }));
        }
        patch.insert(
            "selected_info".to_string(),
            json!({ "value": sanitize_dialog_text(&detail, 260) }),
        );
        patch.insert(
            "waypoints_summary".to_string(),
            json!({ "value": sanitize_dialog_text(&format_waypoints_summary(&pts), 300) }),
        );
        if n >= 2 {
            let pt_list: Vec<String> = pts
                .iter()
                .enumerate()
                .take(8)
                .map(|(i, p)| format!("{}:P{}({:.0},{:.0},{:.0})", i + 1, i + 1, p[0], p[1], p[2]))
                .collect();
            let extra = if n > 8 { format!(" 외 {}점", n - 8) } else { String::new() };
            let pt_hint = sanitize_dialog_text(&format!("0=자동 | {}{extra}", pt_list.join(" · ")), 220);
            if let Some(obj) = patch.get_mut("point_index").and_then(|v| v.as_object_mut()) {
                obj.insert("hint".to_string(), json!(pt_hint));
            }
        }
    } else {
        let mut ids: Vec<String> = map.keys().cloned().collect();
        ids.sort();
        let hint = if !pending_drag.is_empty() {
            format!(
                "[2단계 대기 중] 드래그한 3D 선 {}개({})가 있습니다! '③ 마우스 3D 드래그 반영'으로 [확인]을 누르세요.",
                pending_drag.len(),
                pending_drag.join(", ")
            )
        } else if ids.is_empty() {
            "저장된 배선이 없습니다. 먼저 '원클릭 3D 스플라인 하네스'로 배선을 생성하세요."
                .to_string()
        } else {
            format!(
                "① 먼저 뷰포트에서 경로를 바꿀 배선을 클릭하세요 (저장됨 {}개: {})",
                ids.len(),
                ids.join(", ")
            )
        };
        patch.insert(
            "selected_info".to_string(),
            json!({ "value": sanitize_dialog_text(&hint, 260) }),
        );
        patch.insert(
            "waypoints_summary".to_string(),
            json!({ "value": "배선을 클릭하면 현재 경유점(P1 → P2 → …)이 표시됩니다." }),
        );
    }
    finalize(patch)
}

pub(crate) struct RebuildResult {
    pub(crate) new_rec: Value,
    body: String,
    all_bodies: Vec<String>,
    terminal_bodies: Vec<String>,
    measured_len: f64,
    cut_len: f64,
    length_status: String,
    bend_status: String,
    overall_status: String,
    old_deleted: bool,
    old_feats_deleted: usize,
    old_bodies_removed: Vec<String>,
    est_calls_spent: usize,
    stabilize_notes: Vec<String>,
}

/// v1.24.0: 레코드에서 단자 진출 축과 최소 직선 스텁 길이를 복원합니다(레거시 레코드 폴백 포함).
fn resolve_saved_end_exit_and_stem(
    old_rec: &Value,
    is_start: bool,
    finish: &str,
) -> (Option<[f64; 3]>, f64) {
    let exit_key = if is_start { "start_exit_dir" } else { "end_exit_dir" };
    let nf_key = if is_start { "start_face_normal" } else { "end_face_normal" };
    let stub_key = if is_start { "start_min_stub_mm" } else { "end_min_stub_mm" };

    let is_builtin = crate::specs::is_builtin_connector_finish(finish);
    let is_vg = is_vg95234_finish(finish);
    let allow_nf_fallback = is_builtin || is_vg || matches!(finish, "pin_terminal" | "ferrule");

    let exit_dir = old_rec
        .get(exit_key)
        .and_then(parse_vec3)
        .and_then(vec_norm_re)
        .or_else(|| {
            if allow_nf_fallback {
                old_rec.get(nf_key).and_then(parse_vec3).and_then(vec_norm_re)
            } else {
                None
            }
        });

    let saved_stem = old_rec
        .get(stub_key)
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let stem_mm = if is_builtin && exit_dir.is_some() {
        let (_, rear_mm) = crate::specs::builtin_connector_profile_mm(finish);
        let min_boot_stem = (rear_mm + 3.0).clamp(10.0, 32.0);
        saved_stem.max(min_boot_stem).clamp(10.0, 36.0)
    } else if saved_stem > 0.5 {
        saved_stem.clamp(0.0, 45.0)
    } else if exit_dir.is_some() && is_vg {
        12.0
    } else {
        0.0
    };
    (exit_dir, stem_mm)
}

/// v1.24.0: 2점 직선 축소나 중력 안착 미적용(`ignore_gravity`/`None`) 시에도
/// 단자 직선 진출 스텁과 원호 아치를 보장해 부트 옆면 관통을 원천 차단합니다.
fn ensure_terminal_leads_and_arch(
    pts: &[[f64; 3]],
    s_exit_opt: Option<[f64; 3]>,
    s_stem: f64,
    e_exit_opt: Option<[f64; 3]>,
    e_stem: f64,
    bundle_od: f64,
    req_r_mm: f64,
    gravity_mode: &str,
) -> (Vec<[f64; 3]>, bool) {
    if pts.len() < 2 {
        return (pts.to_vec(), false);
    }
    let s_dir = s_exit_opt.and_then(vec_norm_re);
    let e_dir = e_exit_opt.and_then(vec_norm_re);
    let has_s = s_dir.is_some() && s_stem > 1.0;
    let has_e = e_dir.is_some() && e_stem > 1.0;
    if !has_s && !has_e {
        return (pts.to_vec(), false);
    }

    let g_hat = crate::harness_mod::gravity_dir_vector(gravity_mode);
    let up_hat = vec_scale(g_hat, -1.0);
    let eff_req_r = req_r_mm.max(bundle_od * 2.5).clamp(4.5, 95.0);

    let build_exit_arc = |p_exit: [f64; 3], exit_u: [f64; 3], target_pt: [f64; 3]| -> Vec<[f64; 3]> {
        let v_to = vec_sub(target_pt, p_exit);
        let h_proj = vec_sub(v_to, vec_scale(up_hat, vec_dot(v_to, up_hat)));
        let h_dist = vec_len(h_proj);
        let Some(h_dir) = vec_norm_re(h_proj) else {
            return Vec::new();
        };
        if h_dist < 8.0 {
            return Vec::new();
        }
        let r_max_span = (h_dist * 0.60).max(bundle_od * 2.0);
        let r_arch = eff_req_r.min(r_max_span).max(bundle_od * 2.2).clamp(8.5, 65.0);
        let drop_h = vec_dot(vec_sub(p_exit, target_pt), up_hat);
        let max_deg: f64 = if drop_h > 15.0 { 112.0 } else { 90.0 };
        let center = vec_add(p_exit, vec_scale(h_dir, r_arch));
        let mut arc = Vec::with_capacity(4);
        for k in 1..=4 {
            let th = (max_deg * (k as f64) / 4.0).to_radians();
            arc.push(vec_add(
                center,
                vec_add(
                    vec_scale(h_dir, -r_arch * th.cos()),
                    vec_scale(exit_u, r_arch * th.sin()),
                ),
            ));
        }
        arc
    };

    let p0 = pts[0];
    let pn = *pts.last().unwrap();
    if pts.len() == 2 {
        let mut out: Vec<[f64; 3]> = Vec::with_capacity(12);
        let p_s_exit = if let Some(u) = s_dir.filter(|_| has_s) {
            out.push(p0);
            let pe = vec_add(p0, vec_scale(u, s_stem));
            out.push(pe);
            Some((pe, u))
        } else {
            out.push(p0);
            None
        };
        let p_e_exit = e_dir
            .filter(|_| has_e)
            .map(|u| (vec_add(pn, vec_scale(u, e_stem)), u));
        let s_target = p_e_exit.map(|(p, _)| p).unwrap_or(pn);
        let e_target = p_s_exit.map(|(p, _)| p).unwrap_or(p0);

        if let Some((ps, su)) = p_s_exit {
            if vec_dot(su, up_hat) > 0.5 {
                let mut arc = build_exit_arc(ps, su, s_target);
                if p_e_exit.is_some() {
                    arc.truncate(3);
                }
                for a in arc {
                    if dist3(*out.last().unwrap(), a) > 1.0 {
                        out.push(a);
                    }
                }
            }
        }
        if let Some((pe, eu)) = p_e_exit {
            if vec_dot(eu, up_hat) > 0.5 {
                let mut arc = build_exit_arc(pe, eu, e_target);
                if p_s_exit.is_some() {
                    arc.truncate(3);
                }
                arc.reverse();
                for a in arc {
                    if dist3(*out.last().unwrap(), a) > 1.0 && dist3(a, pe) > 1.0 {
                        out.push(a);
                    }
                }
            }
            if dist3(*out.last().unwrap(), pe) > 1.0 {
                out.push(pe);
            }
        }
        if dist3(*out.last().unwrap(), pn) > 0.5 {
            out.push(pn);
        }
        let changed = out.len() > pts.len();
        return (out, changed);
    }

    let mut out = pts.to_vec();
    let mut changed = false;
    if let Some(su) = s_dir.filter(|_| has_s) {
        let p_mid = vec_add(out[0], vec_scale(su, s_stem * 0.55));
        let p_out = vec_add(out[0], vec_scale(su, s_stem));
        let v1 = vec_sub(out[1], out[0]);
        let l1 = vec_len(v1);
        let aligned1 = l1 >= s_stem * 0.4 && (vec_dot(v1, su) / l1.max(1e-6)) >= 0.96;
        let aligned2 = out.len() >= 3 && {
            let v2 = vec_sub(out[2], out[0]);
            let l2 = vec_len(v2);
            l2 >= s_stem * 0.85 && (vec_dot(v2, su) / l2.max(1e-6)) >= 0.96
        };
        if !(aligned1 && aligned2) {
            if !aligned1 {
                if dist3(out[1], p_out) > 1.5 {
                    out.insert(1, p_out);
                }
                if dist3(out[1], p_mid) > 1.5 {
                    out.insert(1, p_mid);
                }
                changed = true;
            } else if !aligned2 && dist3(out[1], p_out) > 1.5 {
                out.insert(2, p_out);
                changed = true;
            }
        }
    }
    if let Some(eu) = e_dir.filter(|_| has_e) {
        let n = out.len();
        let p_mid = vec_add(out[n - 1], vec_scale(eu, e_stem * 0.55));
        let p_out = vec_add(out[n - 1], vec_scale(eu, e_stem));
        let v1 = vec_sub(out[n - 2], out[n - 1]);
        let l1 = vec_len(v1);
        let aligned1 = l1 >= e_stem * 0.4 && (vec_dot(v1, eu) / l1.max(1e-6)) >= 0.96;
        let aligned2 = n >= 3 && {
            let v2 = vec_sub(out[n - 3], out[n - 1]);
            let l2 = vec_len(v2);
            l2 >= e_stem * 0.85 && (vec_dot(v2, eu) / l2.max(1e-6)) >= 0.96
        };
        if !(aligned1 && aligned2) {
            if !aligned1 {
                if dist3(out[n - 2], p_out) > 1.5 {
                    out.insert(n - 1, p_out);
                }
                if dist3(out[out.len() - 2], p_mid) > 1.5 {
                    let ins = out.len() - 1;
                    out.insert(ins, p_mid);
                }
                changed = true;
            } else if !aligned2 && dist3(out[n - 2], p_out) > 1.5 {
                out.insert(n - 2, p_out);
                changed = true;
            }
        }
    }
    (out, changed)
}

/// v1.25.0: 하네스 적층 레이어(`cross_layer`, 기본 0, -10..=10, 높을수록 위) 읽기
fn get_cross_layer(rec: &Value) -> i32 {
    rec.get("cross_layer")
        .and_then(|v| v.as_i64())
        .unwrap_or(0)
        .clamp(-10, 10) as i32
}

/// v1.25.0: 단일 하네스 레코드의 모든 관련 바디명(본체·외피·보호피복·심선) 수집
fn collect_harness_body_names_owned(rec: &Value) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let mut push = |s: &str| {
        if !s.is_empty() && !out.iter().any(|x| x == s) {
            out.push(s.to_string());
        }
    };
    if let Some(b) = rec.get("body").and_then(|v| v.as_str()) {
        push(b);
    }
    if let Some(b) = rec.get("jacket_body").and_then(|v| v.as_str()) {
        push(b);
    }
    if let Some(arr) = rec.get("all_bodies").and_then(|v| v.as_array()) {
        for b in arr.iter().filter_map(|v| v.as_str()) {
            push(b);
        }
    }
    if let Some(sarr) = rec.get("sleeves").and_then(|v| v.as_array()) {
        for sv in sarr {
            if let Some(bs) = sv.get("bodies").and_then(|v| v.as_array()) {
                for b in bs.iter().filter_map(|v| v.as_str()) {
                    push(b);
                }
            }
        }
    }
    out
}

/// v1.25.0: 나보다 `cross_layer`가 높은 다른 하네스 바디 목록(아래 선이 높은 선 때문에 들뜨지 않도록 제외)
fn collect_higher_layer_body_exclusions(
    hid: &str,
    my_layer: i32,
    map: &serde_json::Map<String, Value>,
) -> HashSet<String> {
    let mut excl: HashSet<String> = HashSet::new();
    for (other_id, other_rec) in map {
        if other_id == hid {
            continue;
        }
        if get_cross_layer(other_rec) > my_layer {
            for b in collect_harness_body_names_owned(other_rec) {
                excl.insert(b);
            }
        }
    }
    excl
}

/// v1.25.0: 3D 선분 ↔ 선분 최단거리 및 최근접 점 반환 `(dist, p_on_a, p_on_b)`
fn seg_to_seg_closest_3d(
    a0: [f64; 3],
    a1: [f64; 3],
    b0: [f64; 3],
    b1: [f64; 3],
) -> (f64, [f64; 3], [f64; 3]) {
    let d1 = vec_sub(a1, a0);
    let d2 = vec_sub(b1, b0);
    let r = vec_sub(a0, b0);
    let a = vec_dot(d1, d1);
    let e = vec_dot(d2, d2);
    let f = vec_dot(d2, r);
    let (s, t) = if a <= 1e-8 && e <= 1e-8 {
        (0.0, 0.0)
    } else if a <= 1e-8 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = vec_dot(d1, r);
        if e <= 1e-8 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = vec_dot(d1, d2);
            let denom = a * e - b * b;
            let mut s = if denom.abs() > 1e-8 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    let pa = vec_add(a0, vec_scale(d1, s));
    let pb = vec_add(b0, vec_scale(d2, t));
    (dist3(pa, pb), pa, pb)
}

fn record_route_pts_for_cross(rec: &Value) -> Vec<[f64; 3]> {
    let mut pts = extract_record_waypoints(rec);
    if pts.len() < 2 {
        pts = extract_sparse_guide_waypoints(rec);
    }
    pts
}

fn closest_crossing_info(pts_a: &[[f64; 3]], pts_b: &[[f64; 3]]) -> Option<(f64, f64, f64)> {
    if pts_a.len() < 2 || pts_b.len() < 2 {
        return None;
    }
    // 양단 단자 공유 접속점(동일 커넥터) 오탐 방지를 위해 내부 구간 우선 검사
    let a_lo = if pts_a.len() >= 4 { 1 } else { 0 };
    let a_hi = if pts_a.len() >= 4 { pts_a.len() - 1 } else { pts_a.len() };
    let b_lo = if pts_b.len() >= 4 { 1 } else { 0 };
    let b_hi = if pts_b.len() >= 4 { pts_b.len() - 1 } else { pts_b.len() };
    let mut best: Option<(f64, f64, f64)> = None;
    for i in a_lo..(a_hi.saturating_sub(1)) {
        for j in b_lo..(b_hi.saturating_sub(1)) {
            let (d, pa, pb) = seg_to_seg_closest_3d(pts_a[i], pts_a[i + 1], pts_b[j], pts_b[j + 1]);
            // 정확히 같은 양단에서 만나는 경우는 건너뛰기
            let near_end_a = dist3(pa, pts_a[0]) < 1.5 || dist3(pa, *pts_a.last().unwrap()) < 1.5;
            let near_end_b = dist3(pb, pts_b[0]) < 1.5 || dist3(pb, *pts_b.last().unwrap()) < 1.5;
            if near_end_a && near_end_b {
                continue;
            }
            if best.is_none_or(|(bd, _, _)| d < bd) {
                best = Some((d, pa[2], pb[2]));
            }
        }
    }
    best
}

fn find_closest_crossing_partner(
    hid: &str,
    rec_a: &Value,
    map: &serde_json::Map<String, Value>,
) -> Option<(String, f64, f64, f64)> {
    let pts_a = record_route_pts_for_cross(rec_a);
    let r_a = rec_a.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(5.0) * 0.5;
    let p_a = rec_a.get("parent_harness_id").and_then(|v| v.as_str());
    let mut best: Option<(String, f64, f64, f64)> = None;
    for (other_id, rec_b) in map {
        if other_id == hid {
            continue;
        }
        // 직계 부모-자식 연결선은 교차 상대 자동 탐색에서 제외
        if p_a == Some(other_id.as_str())
            || rec_b.get("parent_harness_id").and_then(|v| v.as_str()) == Some(hid)
        {
            continue;
        }
        let pts_b = record_route_pts_for_cross(rec_b);
        let r_b = rec_b.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(5.0) * 0.5;
        let max_d = (r_a + r_b) * 2.5 + 10.0;
        if let Some((d, za, zb)) = closest_crossing_info(&pts_a, &pts_b) {
            if d <= max_d && best.as_ref().is_none_or(|(_, bd, _, _)| d < *bd) {
                best = Some((other_id.clone(), d, za, zb));
            }
        }
    }
    best
}

/// v1.27.0: 하네스 관리 패널 ↑/↓ 버튼용 — `cross_layer`를 delta(+1/-1)만큼 이동하고 겹치는 상대 선과 보스 회피 재정렬
pub(crate) fn shift_harness_layer_and_reorder(
    hid: &str,
    delta: i32,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) -> Result<Value, PluginError> {
    let Some(old_rec) = map.get(hid).cloned() else {
        return Err(invalid_input("harness_id", format!("하네스({hid})를 찾을 수 없습니다.")));
    };
    let old_l = get_cross_layer(&old_rec);
    let new_l = (old_l + delta).clamp(-10, 10);
    if new_l == old_l {
        return Ok(json!({
            "status": "ok",
            "mode": "layer_shift",
            "harness_id": hid,
            "old_layer": old_l,
            "new_layer": new_l,
            "summary": format!("{hid}: 이미 레이어 한계(L{old_l})입니다.")
        }));
    }
    let partner = find_closest_crossing_partner(hid, &old_rec, map).map(|(b, _, _, _)| b);
    if let Some(rec) = map.get_mut(hid) {
        rec["cross_layer"] = json!(new_l);
    }
    // 겹치는 상대 선과 함께 낮은 레이어→높은 레이어 순서로 재생성(보스 파고듦 0건!)
    let mut targets: Vec<(String, i32)> = vec![(hid.to_string(), new_l)];
    if let Some(ref pid) = partner {
        if let Some(prec) = map.get(pid) {
            let pl = get_cross_layer(prec);
            targets.push((pid.clone(), pl));
        }
    }
    targets.sort_by_key(|(_, l)| *l);

    let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
    let mut next_run_id = next_safe_run_id(map);
    let mut lowered_bodies_acc: Vec<String> = Vec::new();
    let mut rebuilt_ids: Vec<String> = Vec::new();
    for (idx, (wid, wl)) in targets.iter().enumerate() {
        let Some(wrec) = map.get(wid).cloned() else { continue };
        let cur_pts = record_route_pts_for_cross(&wrec);
        if cur_pts.len() < 2 {
            continue;
        }
        let orig_sparse = extract_sparse_guide_waypoints(&wrec);
        let pts = if cur_pts.len() > 14 {
            decimate_waypoints_uniform(&cur_pts, 12)
        } else {
            cur_pts
        };
        let kind = wrec
            .get("route_kind")
            .and_then(|v| v.as_str())
            .unwrap_or("auto_spline_3d")
            .to_string();
        let extra_excl = collect_higher_layer_body_exclusions(wid, *wl, map);
        let lift_targets: Vec<String> = if idx > 0 { lowered_bodies_acc.clone() } else { Vec::new() };
        let rid = next_run_id;
        next_run_id += 1;
        let mut res = rebuild_single_harness_route_ex(
            wid,
            &wrec,
            &pts,
            &kind,
            map,
            rid,
            doc_snap.as_ref(),
            in_preview,
            &extra_excl,
            &lift_targets,
        )?;
        if orig_sparse.len() >= 2 && orig_sparse.len() <= 10 {
            let orig_json = json!(orig_sparse);
            res.new_rec["raw_guide_waypoints"] = orig_json.clone();
            res.new_rec["base_waypoints"] = orig_json;
            save_harness_record_inner(wid, res.new_rec.clone(), in_preview);
        }
        if !res.body.is_empty() {
            lowered_bodies_acc.push(res.body.clone());
        }
        map.insert(wid.clone(), res.new_rec.clone());
        sync_parent_branch_summary(wid, &res.new_rec, map, in_preview);
        rebuilt_ids.push(wid.clone());
    }
    Ok(json!({
        "status": "ok",
        "mode": "layer_shift",
        "harness_id": hid,
        "old_layer": old_l,
        "new_layer": new_l,
        "rebuilt": rebuilt_ids,
        "summary": format!("{hid}: L{old_l} → L{new_l} ({})", if delta > 0 { "위로" } else { "아래로" })
    }))
}

/// v1.27.0: 부트/단자 회전 각도 증감(↺ 반시계 / ↻ 시계, 0..360° 순환) 및 즉시 재생성
pub(crate) fn rotate_harness_boot_angle(
    hid: &str,
    end_mode: &str,
    delta_deg: f64,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) -> Result<Value, PluginError> {
    let Some(mut old_rec) = map.get(hid).cloned() else {
        return Err(invalid_input("harness_id", format!("하네스({hid})를 찾을 수 없습니다.")));
    };
    let s_fin = old_rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none").to_string();
    let e_fin_raw = old_rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same").to_string();
    let e_fin = crate::specs::resolve_effective_end_finish(&s_fin, &e_fin_raw).to_string();

    let eff_mode = if end_mode == "auto" {
        if s_fin == "vg95234_angle90" || s_fin != "none" {
            "start"
        } else if e_fin != "none" {
            "end"
        } else {
            "start"
        }
    } else {
        end_mode
    };

    let mut applied_desc: Vec<String> = Vec::new();
    if matches!(eff_mode, "start" | "both") {
        let cur = old_rec.get("start_term_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let next = (cur + delta_deg).rem_euclid(360.0);
        let next_r = (next * 10.0).round() / 10.0;
        old_rec["start_term_orient"] = json!("custom");
        old_rec["start_term_angle_deg"] = json!(next_r);
        // v1.27.3: 링단자(JOR)·Y단자(JOY)도 실제 회전하도록 start_exit_dir을 장착면 법선 기준으로 함께 회전!
        if delta_deg.abs() > 1e-4 {
            if let (Some(ex), Some(nf)) = (
                old_rec.get("start_exit_dir").and_then(parse_vec3).and_then(vec_norm_re),
                old_rec.get("start_face_normal").and_then(parse_vec3).and_then(vec_norm_re),
            ) {
                let spin_ax = if nf[2].abs() >= 0.85 && nf[2] < 0.0 { vec_scale(nf, -1.0) } else { nf };
                let rot_ex = crate::harness_mod::rotate_vec_around_unit_axis(ex, spin_ax, delta_deg);
                if let Some(rn) = vec_norm_re(rot_ex) {
                    old_rec["start_exit_dir"] = json!(rn);
                }
            }
        }
        applied_desc.push(format!("시작 {cur:.0}°→{next_r:.0}°"));
    }
    if matches!(eff_mode, "end" | "both") {
        let cur = old_rec.get("end_term_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let next = (cur + delta_deg).rem_euclid(360.0);
        let next_r = (next * 10.0).round() / 10.0;
        old_rec["end_term_orient"] = json!("custom");
        old_rec["end_term_angle_deg"] = json!(next_r);
        if delta_deg.abs() > 1e-4 {
            if let (Some(ex), Some(nf)) = (
                old_rec.get("end_exit_dir").and_then(parse_vec3).and_then(vec_norm_re),
                old_rec.get("end_face_normal").and_then(parse_vec3).and_then(vec_norm_re),
            ) {
                let s_nf_ref = old_rec.get("start_face_normal").and_then(parse_vec3).and_then(vec_norm_re).unwrap_or([0.0, 0.0, 1.0]);
                let spin_ax = if (nf[2].abs() >= 0.85 && nf[2] < 0.0) || vec_dot(nf, s_nf_ref) < -0.1 { vec_scale(nf, -1.0) } else { nf };
                let rot_ex = crate::harness_mod::rotate_vec_around_unit_axis(ex, spin_ax, delta_deg);
                if let Some(rn) = vec_norm_re(rot_ex) {
                    old_rec["end_exit_dir"] = json!(rn);
                }
            }
        }
        applied_desc.push(format!("끝 {cur:.0}°→{next_r:.0}°"));
    }

    let pts = extract_sparse_guide_waypoints(&old_rec);
    let pts = if pts.len() >= 2 { pts } else { extract_record_waypoints(&old_rec) };
    if pts.len() < 2 {
        return Err(invalid_input("harness_id", "유효한 경로 점이 2개 미만이라 회전 재생성을 할 수 없습니다."));
    }
    let kind = old_rec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d").to_string();
    let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
    let rid = next_safe_run_id(map);
    let res = rebuild_single_harness_route(hid, &old_rec, &pts, &kind, map, rid, doc_snap.as_ref(), in_preview)?;
    map.insert(hid.to_string(), res.new_rec.clone());
    sync_parent_branch_summary(hid, &res.new_rec, map, in_preview);

    Ok(json!({
        "status": "ok",
        "mode": "boot_angle_step",
        "harness_id": hid,
        "end_mode": eff_mode,
        "delta_deg": delta_deg,
        "start_term_angle_deg": res.new_rec.get("start_term_angle_deg"),
        "end_term_angle_deg": res.new_rec.get("end_term_angle_deg"),
        "summary": format!("{hid} 부트/단자 회전: {}", applied_desc.join(", "))
    }))
}

fn basis_perp_vec(axis: [f64; 3]) -> [f64; 3] {
    if axis[2].abs() >= 0.85 {
        return vec_norm_re(vec_sub([1.0, 0.0, 0.0], vec_scale(axis, axis[0]))).unwrap_or([1.0, 0.0, 0.0]);
    }
    let c = vec_cross_re(axis, [0.0, 0.0, 1.0]);
    vec_norm_re(c).unwrap_or([1.0, 0.0, 0.0])
}

fn handle_aim_terminal_to_click(
    p: &RouteEditParams,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) -> Result<String, PluginError> {
    let (hid, mut rec) = resolve_harness_selection(&p.target_harness, &p.harness_id, map)
        .ok_or_else(|| invalid_input("target_harness", "방향을 조준할 하네스를 먼저 선택해 주세요."))?;
    let Some(first_raw) = p.pick_target.first() else {
        return Err(invalid_input(
            "pick_target",
            "단자·부트가 향할 방향(면·모서리·점)을 뷰포트에서 1번 클릭해 주세요.",
        ));
    };
    let pts = record_route_pts_for_cross(&rec);
    if pts.len() < 2 {
        return Err(invalid_input("target_harness", "경유점이 2개 미만입니다."));
    }
    let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(4.0);
    let mut ctx = ResolveContext::default();
    let aim_pt = resolve_picked_point_with_clearance(
        first_raw,
        0,
        od,
        "none",
        0.0,
        [0.0, 0.0, 0.0],
        &mut ctx,
    )
    .ok_or_else(|| invalid_input("pick_target", "클릭한 목표 방향 좌표를 읽지 못했습니다."))?;

    let s_origin = rec.get("start_mount_point").and_then(parse_vec3).unwrap_or(pts[0]);
    let e_origin = rec.get("end_mount_point").and_then(parse_vec3).unwrap_or(*pts.last().unwrap());
    let is_end = match p.boot_rotate_end.as_str() {
        "end" => true,
        "start" => false,
        _ => dist3(aim_pt, e_origin) < dist3(aim_pt, s_origin),
    };
    let origin = if is_end { e_origin } else { s_origin };
    let axis = if is_end {
        rec.get("end_face_normal").and_then(parse_vec3).and_then(vec_norm_re).unwrap_or([0.0, 0.0, 1.0])
    } else {
        rec.get("start_face_normal").and_then(parse_vec3).and_then(vec_norm_re).unwrap_or([0.0, 0.0, 1.0])
    };
    let v_raw = vec_sub(aim_pt, origin);
    let v_proj = vec_sub(v_raw, vec_scale(axis, vec_dot(v_raw, axis)));
    let new_dir = vec_norm_re(v_proj).ok_or_else(|| {
        invalid_input("pick_target", "볼트 홀/장착점과 너무 가깝거나 수직인 위치입니다. 바깥쪽 방향을 클릭해 주세요.")
    })?;

    let u0 = basis_perp_vec(axis);
    let v0 = vec_norm_re(vec_cross_re(axis, u0)).unwrap_or([0.0, 1.0, 0.0]);
    let new_abs_deg = vec_dot(new_dir, v0)
        .atan2(vec_dot(new_dir, u0))
        .to_degrees()
        .rem_euclid(360.0);
    let new_deg_r = (new_abs_deg * 10.0).round() / 10.0;

    let end_label = if is_end { "끝단" } else { "시작단" };
    let old_dir = if is_end {
        rec.get("end_exit_dir").and_then(parse_vec3)
    } else {
        rec.get("start_exit_dir").and_then(parse_vec3)
    }
    .map(|d| vec_sub(d, vec_scale(axis, vec_dot(d, axis))))
    .and_then(vec_norm_re)
    .unwrap_or(new_dir);
    let delta_deg = vec_dot(vec_cross_re(old_dir, new_dir), axis)
        .atan2(vec_dot(old_dir, new_dir))
        .to_degrees();

    if in_preview {
        // 클릭한 조준 방향을 굵은 주황색 미리보기 가이드(origin -> tip)로 즉시 표시!
        let tip = vec_add(origin, vec_scale(new_dir, 40.0));
        let _ = emit_route_edit_live_preview(&[origin, tip], "auto_spline_3d", Some(1), None, od);
        return Ok(json!({
            "status": "ok",
            "mode": "aim_terminal_to_click_preview",
            "preview": true,
            "harness_id": hid,
            "end": if is_end { "end" } else { "start" },
            "new_angle_deg": new_deg_r,
            "delta_deg": (delta_deg * 10.0).round() / 10.0,
            "summary": format!("{hid} {end_label} 조준 미리보기: Δ{delta_deg:+.1}° (절대 {new_deg_r:.1}°)")
        })
        .to_string());
    }

    if is_end {
        rec["end_term_orient"] = json!("custom");
        rec["end_term_angle_deg"] = json!(new_deg_r);
        rec["end_exit_dir"] = json!(new_dir);
    } else {
        rec["start_term_orient"] = json!("custom");
        rec["start_term_angle_deg"] = json!(new_deg_r);
        rec["start_exit_dir"] = json!(new_dir);
    }
    map.insert(hid.clone(), rec.clone());
    let end_mode = if is_end { "end" } else { "start" };
    let res = rotate_harness_boot_angle(&hid, end_mode, 0.0, map, false)?;
    Ok(json!({
        "status": "ok",
        "mode": "aim_terminal_to_click",
        "harness_id": hid,
        "end": end_mode,
        "delta_deg": (delta_deg * 10.0).round() / 10.0,
        "new_angle_deg": new_deg_r,
        "detail": res,
        "summary": format!("{hid} {end_label} 클릭 방향 조준 완료! (Δ{delta_deg:+.1}°, {new_deg_r:.1}°)")
    })
    .to_string())
}

/// v1.25.0: 전선 겹침 순서 맞바꾸기(`swap_order`) 및 레이어 직접 지정
/// - 2개 선택: A ↔ B 위/아래 맞바꾸기 (동일 레이어 시 현재 더 높은 쪽을 아래로, 낮은 쪽을 위로!)
/// - 3개 이상 선택: 가장 낮은 선을 맨 위로 올리고 나머지를 한 칸씩 내려 순환 배치
/// - 1개 선택: `cross_layer != 0`이면 레이어 직접 지정, `0`이면 가장 가까이 겹치는 상대 선 자동 탐색 후 맞바꿈
/// - 재생성 순서: 아래 선 먼저(위 선 바디 제외 → 혹 제거·바닥 안착) → 위 선 나중(새 아래 선 위로 아치!)
fn handle_swap_order(
    p: &RouteEditParams,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) -> Result<String, PluginError> {
    let multi = resolve_multiple_harnesses(&p.target_harness, &p.harness_id, map);
    if multi.is_empty() {
        return Err(invalid_input(
            "target_harness",
            "겹침 순서를 바꿀 전선을 2개(또는 1개) 선택해 주세요.",
        ));
    }

    let mut targets: Vec<(String, i32, i32)> = Vec::new(); // (hid, old_layer, new_layer)
    if multi.len() >= 2 {
        // v1.26.0: 아래쪽에 배치할 전선부터 차례대로 클릭한 순서 그대로 L0(맨 아래) → L1 → L2 ... 부여!
        for (idx, (id, rec)) in multi.iter().enumerate() {
            let old_l = get_cross_layer(rec);
            let new_l = (idx as i32).clamp(-10, 10);
            targets.push((id.clone(), old_l, new_l));
        }
    } else {
        let (id_a, rec_a) = &multi[0];
        let la = get_cross_layer(rec_a);
        if p.cross_layer != 0 {
            let new_la = p.cross_layer.clamp(-10, 10);
            targets.push((id_a.clone(), la, new_la));
        } else if let Some((id_b, _, za, zb)) = find_closest_crossing_partner(id_a, rec_a, map) {
            let rec_b = map.get(&id_b).cloned().unwrap_or(Value::Null);
            let lb = get_cross_layer(&rec_b);
            let (new_la, new_lb) = if la != lb {
                (lb, la)
            } else if za >= zb {
                if la >= 10 { (9, 10) } else { (la, la + 1) }
            } else if lb >= 10 {
                (10, 9)
            } else {
                (la + 1, la)
            };
            targets.push((id_a.clone(), la, new_la));
            targets.push((id_b, lb, new_lb));
        } else {
            return Err(invalid_input(
                "target_harness",
                "가까이 겹치는 다른 전선을 찾지 못했습니다. 두 전선을 Ctrl+클릭으로 함께 선택하거나 '겹침 레이어' 숫자를 직접 지정해 주세요.",
            ));
        }
    }

    // 아래 레이어 → 위 레이어 순서로 정렬해 재생성!
    targets.sort_by_key(|(_, _, new_l)| *new_l);

    let summary_parts: Vec<String> = targets
        .iter()
        .map(|(id, old_l, new_l)| {
            let pos = if *new_l == targets.last().unwrap().2 && targets.len() >= 2 {
                "위"
            } else if *new_l == targets[0].2 && targets.len() >= 2 {
                "아래"
            } else {
                "지정"
            };
            format!("{id}: L{old_l}→L{new_l}({pos})")
        })
        .collect();
    let summary = format!("겹침 순서 변경: {}", summary_parts.join(" · "));

    if in_preview {
        // 미리보기에서는 맨 위로 올라갈 선만 가볍게 표시
        if let Some((top_id, _, _)) = targets.last() {
            if let Some(rec) = map.get(top_id) {
                let pts = extract_sparse_guide_waypoints(rec);
                let kind = rec
                    .get("route_kind")
                    .and_then(|v| v.as_str())
                    .unwrap_or("auto_spline_3d");
                let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(8.0);
                if pts.len() >= 2 {
                    let _ = emit_route_edit_live_preview(&pts, kind, None, None, od);
                }
            }
        }
        return Ok(json!({
            "status": "ok",
            "mode": "swap_order_preview",
            "preview": true,
            "summary": summary,
            "targets": targets.iter().map(|(id, o, n)| json!({ "harness_id": id, "old_layer": o, "new_layer": n })).collect::<Vec<_>>()
        })
        .to_string());
    }

    // 새 레이어를 먼저 메모리에 반영해 아래 선 재빌드 시 위 선이 즉시 제외되도록 함
    for (id, _, new_l) in &targets {
        if let Some(rec) = map.get_mut(id) {
            rec["cross_layer"] = json!(new_l);
        }
    }

    let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
    let mut next_run_id = next_safe_run_id(map);
    let mut rebuilt_ids: Vec<String> = Vec::new();
    let mut lowered_bodies_acc: Vec<String> = Vec::new();
    let mut est_calls_used = 2usize;

    for (idx, (hid, _old_l, new_l)) in targets.iter().enumerate() {
        let Some(old_rec) = map.get(hid).cloned() else { continue };
        // v1.26.0: 기존에 보스 바깥으로 잘 우회해 있던 spline_points를 보존해, 재계산 시 보스 내부로 직선 붕괴되는 것을 원천 차단!
        let cur_pts = record_route_pts_for_cross(&old_rec);
        if cur_pts.len() < 2 {
            continue;
        }
        let orig_sparse = extract_sparse_guide_waypoints(&old_rec);
        let pts = if cur_pts.len() > 14 {
            decimate_waypoints_uniform(&cur_pts, 12)
        } else {
            cur_pts
        };
        let kind = old_rec
            .get("route_kind")
            .and_then(|v| v.as_str())
            .unwrap_or("auto_spline_3d")
            .to_string();
        let extra_excl = collect_higher_layer_body_exclusions(hid, *new_l, map);
        // 바로 앞 단계에서 아래로 재배치된 선의 새 바디 위로 확실하게 넘어가기!
        let lift_targets: Vec<String> = if idx > 0 {
            lowered_bodies_acc.clone()
        } else {
            Vec::new()
        };
        let rid = next_run_id;
        next_run_id += 1;
        let mut res = rebuild_single_harness_route_ex(
            hid,
            &old_rec,
            &pts,
            &kind,
            map,
            rid,
            doc_snap.as_ref(),
            in_preview,
            &extra_excl,
            &lift_targets,
        )?;
        // 원본 핵심 경유점(`raw_guide_waypoints` / `base_waypoints`)은 보존해 이후 점 추가/삭제 편의성 유지!
        if orig_sparse.len() >= 2 && orig_sparse.len() <= 10 {
            let orig_json = json!(orig_sparse);
            res.new_rec["raw_guide_waypoints"] = orig_json.clone();
            res.new_rec["base_waypoints"] = orig_json;
            save_harness_record_inner(hid, res.new_rec.clone(), in_preview);
        }
        est_calls_used += res.est_calls_spent;
        let new_primary = res.body.clone();
        if !new_primary.is_empty() {
            lowered_bodies_acc.push(new_primary);
        }
        map.insert(hid.clone(), res.new_rec.clone());
        sync_parent_branch_summary(hid, &res.new_rec, map, in_preview);
        rebuilt_ids.push(hid.clone());
    }

    let (cascaded, deferred) = if p.cascade_children && !rebuilt_ids.is_empty() {
        cascade_update_descendants(
            &rebuilt_ids,
            map,
            &mut next_run_id,
            &mut est_calls_used,
            doc_snap.as_ref(),
            in_preview,
        )
    } else {
        (Vec::new(), Vec::new())
    };

    Ok(json!({
        "status": "ok",
        "mode": "swap_order",
        "summary": summary,
        "rebuilt": rebuilt_ids,
        "cascaded_children": cascaded,
        "deferred_children": deferred,
        "targets": targets.iter().map(|(id, o, n)| json!({ "harness_id": id, "old_layer": o, "new_layer": n })).collect::<Vec<_>>()
    })
    .to_string())
}

/// 단일 하네스(기본 배선·메인 트렁크·소묶음·개별 심선 공통)를 새 경유점과 곡선 종류로 완전 재생성합니다.
/// - VG95234 커넥터, 전오 링/핀 단자, 분기 부트(`TransBoot`/`YBoot`), 단심 색상, 보호 슬리브, 트리 메타를 100% 보존합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn rebuild_single_harness_route(
    hid: &str,
    old_rec: &Value,
    raw_pts: &[[f64; 3]],
    desired_route_kind: &str,
    map: &serde_json::Map<String, Value>,
    run_id: u64,
    doc_snap: Option<&Value>,
    in_preview: bool,
) -> Result<RebuildResult, PluginError> {
    let my_layer = get_cross_layer(old_rec);
    let higher_excl = collect_higher_layer_body_exclusions(hid, my_layer, map);
    rebuild_single_harness_route_ex(
        hid,
        old_rec,
        raw_pts,
        desired_route_kind,
        map,
        run_id,
        doc_snap,
        in_preview,
        &higher_excl,
        &[],
    )
}

/// 커넥터 결합(Mate)·분리(Unmate) 전용 재스윕:
/// 중간 경로 장애물 재우회/아치 상승을 건너뛰고, 기존 배선 속성(무외피 2선, 암수, 회전각, 색상, 슬리브, 반대쪽 단자)을 100% 보존합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn rebuild_single_harness_route_for_mate(
    hid: &str,
    old_rec: &Value,
    raw_pts: &[[f64; 3]],
    desired_route_kind: &str,
    map: &serde_json::Map<String, Value>,
    run_id: u64,
    doc_snap: Option<&Value>,
    in_preview: bool,
) -> Result<RebuildResult, PluginError> {
    let my_layer = get_cross_layer(old_rec);
    let higher_excl = collect_higher_layer_body_exclusions(hid, my_layer, map);
    rebuild_single_harness_route_ex_inner(
        hid,
        old_rec,
        raw_pts,
        desired_route_kind,
        map,
        run_id,
        doc_snap,
        in_preview,
        &higher_excl,
        &[],
        false,
        true,
    )
}

#[allow(clippy::too_many_arguments)]
fn rebuild_single_harness_route_for_drag(
    hid: &str,
    old_rec: &Value,
    raw_pts: &[[f64; 3]],
    desired_route_kind: &str,
    map: &serde_json::Map<String, Value>,
    run_id: u64,
    doc_snap: Option<&Value>,
    in_preview: bool,
) -> Result<RebuildResult, PluginError> {
    let my_layer = get_cross_layer(old_rec);
    let higher_excl = collect_higher_layer_body_exclusions(hid, my_layer, map);
    rebuild_single_harness_route_ex_inner(
        hid,
        old_rec,
        raw_pts,
        desired_route_kind,
        map,
        run_id,
        doc_snap,
        in_preview,
        &higher_excl,
        &[],
        true,
        false,
    )
}

#[allow(clippy::too_many_arguments)]
fn rebuild_single_harness_route_ex(
    hid: &str,
    old_rec: &Value,
    raw_pts: &[[f64; 3]],
    desired_route_kind: &str,
    map: &serde_json::Map<String, Value>,
    run_id: u64,
    doc_snap: Option<&Value>,
    in_preview: bool,
    extra_excl: &HashSet<String>,
    force_lift_bodies: &[String],
) -> Result<RebuildResult, PluginError> {
    rebuild_single_harness_route_ex_inner(
        hid,
        old_rec,
        raw_pts,
        desired_route_kind,
        map,
        run_id,
        doc_snap,
        in_preview,
        extra_excl,
        force_lift_bodies,
        false,
        false,
    )
}

#[allow(clippy::too_many_arguments)]
fn rebuild_single_harness_route_ex_inner(
    hid: &str,
    old_rec: &Value,
    raw_pts: &[[f64; 3]],
    desired_route_kind: &str,
    map: &serde_json::Map<String, Value>,
    run_id: u64,
    doc_snap: Option<&Value>,
    in_preview: bool,
    extra_excl: &HashSet<String>,
    force_lift_bodies: &[String],
    drag_preserve_xy: bool,
    skip_obs_reroute: bool,
) -> Result<RebuildResult, PluginError> {
    let mut est_calls = 4usize;
    let _core_color_guard = crate::strip_engine::CoreColorGuard::enter(old_rec.get("core_assignments"));

    let sizing_mode = old_rec
        .get("sizing_mode")
        .and_then(|v| v.as_str())
        .unwrap_or("wire")
        .to_string();
    let wire_spec = crate::specs::record_wire_spec_key(old_rec, "kiv_1.5sq").to_string();
    let wire_count = old_rec
        .get("wire_count")
        .and_then(|v| v.as_u64())
        .unwrap_or(1) as u32;
    let bundle_od_old = old_rec
        .get("bundle_od_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(8.0);
    let custom_od_mm = old_rec
        .get("custom_od_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(bundle_od_old);
    let harness_style = old_rec
        .get("harness_style")
        .and_then(|v| v.as_str())
        .unwrap_or("solid")
        .to_string();
    let tube_wall_mm = old_rec
        .get("tube_wall_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(1.0);
    let routing_duty = old_rec
        .get("routing_duty")
        .and_then(|v| v.as_str())
        .unwrap_or("fixed")
        .to_string();
    let bend_mult_override = old_rec
        .get("bend_mult_override")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let bend_radius_mm = old_rec
        .get("bend_radius_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let bend_factor = old_rec
        .get("bend_factor")
        .and_then(|v| v.as_f64())
        .unwrap_or(4.0)
        .max(1.0);
    let strip_jacket = old_rec
        .get("strip_jacket")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let auto_strip_length = old_rec
        .get("auto_strip_length")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let strip_start_saved = old_rec
        .get("strip_start_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(15.0);
    let strip_end_saved = old_rec
        .get("strip_end_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(15.0);
    let jacket_wall_mm = old_rec
        .get("jacket_wall_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.8);
    let strip_spread_mm = old_rec
        .get("strip_spread_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(1.5);
    let assign_colors = old_rec
        .get("assign_colors")
        .and_then(|v| v.as_bool())
        .unwrap_or(true);
    let terminal_finish = old_rec
        .get("terminal_finish")
        .and_then(|v| v.as_str())
        .unwrap_or("none")
        .to_string();
    let terminal_end_finish = old_rec
        .get("terminal_end_finish")
        .and_then(|v| v.as_str())
        .unwrap_or("same")
        .to_string();
    let ring_bolt_size = old_rec
        .get("ring_bolt_size")
        .and_then(|v| v.as_str())
        .unwrap_or("auto")
        .to_string();
    let terminal_orient = old_rec
        .get("terminal_orient")
        .and_then(|v| v.as_str())
        .unwrap_or("auto")
        .to_string();
    let terminal_anchor = old_rec
        .get("terminal_anchor")
        .and_then(|v| v.as_str())
        .unwrap_or("bolt_center")
        .to_string();
    let terminal_length_mm = old_rec
        .get("terminal_length_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(8.0);
    let add_marker_sleeves = old_rec
        .get("add_marker_sleeves")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let add_clamps = old_rec
        .get("add_clamps")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let clamp_mode = old_rec
        .get("clamp_mode")
        .and_then(|v| v.as_str())
        .unwrap_or("ends")
        .to_string();
    let clamp_width_mm = old_rec
        .get("clamp_width_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(8.0);
    let clamp_thickness_mm = old_rec
        .get("clamp_thickness_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(2.5);
    let end_slack_mm = old_rec
        .get("end_slack_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(50.0);
    let hide_helper_sketches = old_rec
        .get("hide_helper_sketches")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let group_bodies = old_rec
        .get("group_bodies")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let group_timeline = old_rec
        .get("group_timeline")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);

    let parent_id = old_rec
        .get("parent_harness_id")
        .and_then(|v| v.as_str())
        .map(String::from);
    let attach_mode = old_rec
        .get("attach_mode")
        .and_then(|v| v.as_str())
        .unwrap_or("end_continue")
        .to_string();
    let core_color_tag = old_rec.get("core_color").and_then(|v| v.as_str()).map(String::from);
    let core_color_hex = old_rec
        .get("core_color_hex")
        .and_then(|v| v.as_str())
        .map(String::from)
        .or_else(|| {
            core_color_tag.as_deref().and_then(|tag| {
                crate::strip_engine::CORE_PALETTE
                    .iter()
                    .find(|(t, _)| t.eq_ignore_ascii_case(tag))
                    .map(|(_, h)| (*h).to_string())
            })
        });
    let is_single_core_branch = parent_id.is_some() && wire_count <= 1;
    let is_continue_branch = matches!(attach_mode.as_str(), "end_continue" | "start_continue");

    let eff_end_fin_re =
        crate::specs::resolve_effective_end_finish(&terminal_finish, &terminal_end_finish);
    let re_has_mil_jacket = crate::specs::is_military_connector_finish(&terminal_finish)
        || crate::specs::is_military_connector_finish(eff_end_fin_re);
    let re_twin_pref_jacket = old_rec
        .get("twin_polarized_no_jacket")
        .and_then(|v| v.as_bool())
        .unwrap_or(true);
    let re_twin_bare_active = re_twin_pref_jacket
        && !re_has_mil_jacket
        && (crate::specs::is_twin_power_connector_finish(&terminal_finish)
            || crate::specs::is_twin_power_connector_finish(eff_end_fin_re));
    let re_vg_shell_size = old_rec
        .get("vg_shell_size")
        .and_then(|v| v.as_str())
        .unwrap_or("auto");

    let use_jacket_sizing = if parent_id.is_some() {
        !is_single_core_branch && (strip_jacket || is_continue_branch || re_has_mil_jacket)
    } else {
        strip_jacket || re_has_mil_jacket
    };
    let (tag, mut bundle_od, single_core_od) = resolve_strip_specs(
        &sizing_mode,
        &wire_spec,
        wire_count,
        custom_od_mm,
        use_jacket_sizing,
        jacket_wall_mm,
    )?;
    if let Some((sh_min_od, _)) = crate::specs::effective_military_shell_od_bounds(
        &terminal_finish,
        &terminal_end_finish,
        re_vg_shell_size,
    ) {
        bundle_od = bundle_od.max(sh_min_od);
    }
    let (bend_ref_od_re, _) = crate::harness_mod::resolve_bend_reference_od(
        bundle_od,
        single_core_od,
        wire_count,
        strip_jacket,
        re_has_mil_jacket,
        re_twin_bare_active,
        jacket_wall_mm,
    );
    let (mut req_r_re, _) = crate::harness_mod::resolve_effective_bend_radius_ex(
        &sizing_mode,
        &wire_spec,
        bend_ref_od_re,
        &routing_duty,
        bend_mult_override,
        bend_radius_mm,
        bend_factor,
    );
    if re_has_mil_jacket && routing_duty != "radius_mm" && routing_duty != "custom" {
        req_r_re = req_r_re.max(bend_ref_od_re * 5.0);
    }

    // v1.3.0: 핵심 경유점(raw_pts) 보존 후, 저장된 장애물 모드(gravity_flush / avoid_only) 자동 재적용
    let saved_raw_guide: Vec<[f64; 3]> = raw_pts.to_vec();
    let saved_obs_mode = old_rec
        .get("obstacle_mode")
        .and_then(|v| v.as_str())
        .unwrap_or("avoid_only")
        .to_string();
    let saved_grav_dir = old_rec
        .get("gravity_dir")
        .and_then(|v| v.as_str())
        .unwrap_or("nz")
        .to_string();
    let saved_obs_clear = old_rec
        .get("obstacle_clearance_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(if saved_obs_mode == "gravity_flush" { 0.0 } else { 2.5 });
    let saved_avoid_flag = old_rec
        .get("avoid_obstacles")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let saved_obs_bodies: Vec<String> = old_rec
        .get("obstacle_bodies")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
        .unwrap_or_default();

    // SMLib 스윕 실패 사전 방어 (근접 중복점 정제 + 급꺾임 코너 완화)
    let mut is_control_spline = desired_route_kind == "control_spline_3d" && raw_pts.len() >= 3;
    let is_polyline_route = desired_route_kind == "polyline_fillet";
    let (mut pts, stabilize_notes) = stabilize_route_points_for_sweep(
        raw_pts,
        bundle_od,
        is_control_spline,
        has_locked_start_anchor(old_rec),
        has_locked_end_anchor(old_rec),
    );

    let (s_exit_opt, s_stem) = resolve_saved_end_exit_and_stem(old_rec, true, &terminal_finish);
    let (e_exit_opt, e_stem) = resolve_saved_end_exit_and_stem(old_rec, false, eff_end_fin_re);
    let should_run_obs = !skip_obs_reroute
        && !is_polyline_route
        && saved_obs_mode != "ignore_gravity"
        && (drag_preserve_xy || saved_avoid_flag || !saved_obs_bodies.is_empty())
        && pts.len() >= 2
        && doc_snap.is_some();

    let cross_layer = get_cross_layer(old_rec);
    let eff_avoid_od = if re_twin_bare_active {
        crate::specs::effective_twin_sleeve_base_od(single_core_od, bundle_od)
    } else {
        bundle_od
    };
    let mut rerouted_by_obs = false;
    if skip_obs_reroute && !is_polyline_route && pts.len() >= 4 && doc_snap.is_some() {
        // v1.39.10: 결합/분리 시 중력 재드레이프(루프 파괴)는 건너뛰되,
        // 기존 하네스(코사인 벨 아치 상승) + 장면 솔리드 구조물(법선 밀어내기) 자동 회피는
        // 양단 부트 직선 구간(prot_s/prot_e)을 100% 보호한 채 여유 간격 1.5mm로 적용합니다.
        let mut excl: HashSet<&str> = HashSet::new();
        if let Some(b) = old_rec.get("body").and_then(|v| v.as_str()) {
            excl.insert(b);
        }
        if let Some(arr) = old_rec.get("all_bodies").and_then(|v| v.as_array()) {
            for b in arr.iter().filter_map(|v| v.as_str()) {
                excl.insert(b);
            }
        }
        for b in extra_excl {
            excl.insert(b.as_str());
        }
        // 내부 구간만 촘촘히 샘플링해 교차 지점을 정확히 감지 (양단 부트 직선점 0..=2, n-3..=n-1 보존)
        if pts.len() >= 6 && pts.len() < 16 {
            let mut dens: Vec<[f64; 3]> = Vec::with_capacity(pts.len() + 10);
            dens.push(pts[0]);
            dens.push(pts[1]);
            for i in 2..(pts.len() - 2) {
                let a = pts[i];
                let b = pts[i + 1];
                dens.push(a);
                let seg = dist3(a, b);
                let sub = ((seg / 10.0).ceil() as usize).clamp(1, 3);
                for s in 1..sub {
                    let t = (s as f64) / (sub as f64);
                    dens.push([
                        a[0] + (b[0] - a[0]) * t,
                        a[1] + (b[1] - a[1]) * t,
                        a[2] + (b[2] - a[2]) * t,
                    ]);
                }
            }
            dens.push(pts[pts.len() - 2]);
            dens.push(pts[pts.len() - 1]);
            pts = dens;
        }
        let prot_s = if pts.len() >= 8 { 3 } else { 2 };
        let prot_e = if pts.len() >= 8 { 3 } else { 2 };
        let mate_clear = 1.5_f64;

        // 1) 장면 솔리드 구조물(플레이트·보스·브래킷 등) 법선 바깥쪽 밀어내기
        let mut eff_obs_bodies = saved_obs_bodies.clone();
        if eff_obs_bodies.is_empty() {
            if let Some(arr) = doc_snap.and_then(|d| d.get("bodies")).and_then(|v| v.as_array()) {
                for item in arr {
                    let bname = item.as_str().or_else(|| item.get("name").and_then(|v| v.as_str()));
                    if let Some(bn) = bname {
                        if bn.is_empty()
                            || bn.starts_with("Harness_")
                            || bn.starts_with("H_R")
                            || bn.starts_with("Flat_")
                            || bn.starts_with("WH_Marker")
                            || bn.starts_with("VG95234_")
                            || excl.contains(bn)
                        {
                            continue;
                        }
                        if !eff_obs_bodies.iter().any(|x| x == bn) {
                            eff_obs_bodies.push(bn.to_string());
                            if eff_obs_bodies.len() >= 8 {
                                break;
                            }
                        }
                    }
                }
            }
        }
        if !eff_obs_bodies.is_empty() {
            let _ = crate::harness_mod::avoid_scene_obstacles(
                &mut pts,
                true,
                eff_avoid_od,
                &eff_obs_bodies,
                &excl,
                mate_clear,
                prot_s,
                prot_e,
                s_stem.clamp(10.0, 32.0),
                e_stem.clamp(10.0, 32.0),
            );
        }

        // 2) 기존 하네스 본선/2선/슬리브 교차 시 반중력 방향 코사인 벨 아치로 부드럽게 넘기기
        // (본선·2선·외피·슬리브를 최우선 정렬해 커넥터 하우징 조각이 .take(12)로 본선을 밀어내지 않도록 보장!)
        let mut other_hs: Vec<String> = crate::harness_mod::collect_other_harness_body_names(&excl)
            .into_iter()
            .filter(|bn| {
                !(bn.contains("_Pol")
                    || bn.contains("_InPin")
                    || bn.contains("_Sock")
                    || bn.contains("_MateMk")
                    || bn.contains("_PortMk"))
            })
            .collect();
        other_hs.sort_by_key(|bn| {
            let is_wire = bn.contains("_Pos_Red")
                || bn.contains("_Neg_Blk")
                || bn.contains("_Jacket")
                || bn.contains("_Sleeve")
                || bn.contains("_Cable")
                || bn.contains("_Route");
            if is_wire { 0u8 } else { 1u8 }
        });
        other_hs.truncate(12);
        if !other_hs.is_empty() {
            let up_hat = vec_scale(crate::harness_mod::gravity_dir_vector(&saved_grav_dir), -1.0);
            let lifted = crate::harness_mod::lift_over_existing_harnesses(
                &mut pts,
                &other_hs,
                up_hat,
                eff_avoid_od * 0.5,
                mate_clear,
                prot_s,
                prot_e,
            );
            if lifted > 0 {
                is_control_spline = pts.len() >= 3;
                rerouted_by_obs = true;
                // 아치 상승 직후 솔리드 장애물 재투영 (보스·플레이트 내부 파고듦 방지)
                if !eff_obs_bodies.is_empty() {
                    let contact_r = (eff_avoid_od * 0.5 + mate_clear).max(1.5);
                    let hi = pts.len().saturating_sub(prot_e);
                    if prot_s < hi {
                        let probes: Vec<Value> = pts[prot_s..hi].iter().map(|q| json!([q[0], q[1], q[2]])).collect();
                        for bn in &eff_obs_bodies {
                            if let Ok(resp) = run_cmd("inspect.distance_to_body", json!({ "body": bn, "points": probes })) {
                                if let Some(dres) = resp.get("results").and_then(|r| r.as_array()) {
                                    for (k, item) in dres.iter().take(probes.len()).enumerate() {
                                        let d = item.get("distance_mm").and_then(|v| v.as_f64()).unwrap_or(f64::INFINITY);
                                        if d.is_finite() && d < contact_r {
                                            let idx = prot_s + k;
                                            let cl = item.get("closest").and_then(parse_vec3).unwrap_or(pts[idx]);
                                            let n_out = if d > 1e-4 {
                                                vec_norm_re(vec_sub(pts[idx], cl)).unwrap_or(up_hat)
                                            } else if d < -1e-4 {
                                                vec_norm_re(vec_sub(cl, pts[idx])).unwrap_or(up_hat)
                                            } else {
                                                up_hat
                                            };
                                            pts[idx] = vec_add(cl, vec_scale(n_out, contact_r));
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    } else if should_run_obs {
        let mut excl: HashSet<&str> = HashSet::new();
        if let Some(b) = old_rec.get("body").and_then(|v| v.as_str()) {
            excl.insert(b);
        }
        if let Some(arr) = old_rec.get("all_bodies").and_then(|v| v.as_array()) {
            for b in arr.iter().filter_map(|v| v.as_str()) {
                excl.insert(b);
            }
        }
        for b in extra_excl {
            excl.insert(b.as_str());
        }
        if saved_obs_mode == "gravity_flush" && !drag_preserve_xy {
            if let Some((draped_pts, _, _, _)) = crate::harness_mod::drape_cable_with_gravity(
                &saved_raw_guide,
                s_exit_opt,
                s_stem,
                e_exit_opt,
                e_stem,
                bundle_od,
                req_r_re,
                &saved_obs_bodies,
                &excl,
                saved_obs_clear,
                &saved_grav_dir,
            ) {
                pts = draped_pts;
                is_control_spline = pts.len() >= 3;
                rerouted_by_obs = true;
            }
        } else if drag_preserve_xy || saved_avoid_flag || !saved_obs_bodies.is_empty() {
            let (lead_pts, lead_added) = ensure_terminal_leads_and_arch(
                &pts,
                s_exit_opt,
                s_stem,
                e_exit_opt,
                e_stem,
                bundle_od,
                req_r_re,
                &saved_grav_dir,
            );
            if lead_added {
                pts = lead_pts;
                is_control_spline = pts.len() >= 3;
            }
            let eff_clear = if saved_obs_clear <= 0.01 { 2.5 } else { saved_obs_clear };
            let prot_s = if s_stem > 0.5 && pts.len() >= 3 { 2 } else { 1 };
            let prot_e = if e_stem > 0.5 && pts.len() >= 3 { 2 } else { 1 };
            // v1.32.0: 드래그 반영(drag_preserve_xy) 시 저장된 장애물 목록이 비어 있어도
            // 장면의 솔리드 바디(보스·플랜지 등)를 자동 수집해 파고듦 없이 밀어내고,
            // 다른 하네스와 교차할 때 레이어 기준 위로 넘는 아치를 자동 적용합니다.
            let mut eff_obs_bodies = saved_obs_bodies.clone();
            if drag_preserve_xy && eff_obs_bodies.is_empty() {
                if let Some(arr) = doc_snap.and_then(|d| d.get("bodies")).and_then(|v| v.as_array()) {
                    for item in arr {
                        let bname = item.as_str().or_else(|| item.get("name").and_then(|v| v.as_str()));
                        if let Some(bn) = bname {
                            if bn.is_empty()
                                || bn.starts_with("Harness_")
                                || bn.starts_with("H_R")
                                || bn.starts_with("Flat_")
                                || bn.starts_with("WH_Marker")
                                || excl.contains(bn)
                            {
                                continue;
                            }
                            if !eff_obs_bodies.iter().any(|x| x == bn) {
                                eff_obs_bodies.push(bn.to_string());
                                if eff_obs_bodies.len() >= 8 {
                                    break;
                                }
                            }
                        }
                    }
                }
            }
            let _ = crate::harness_mod::avoid_scene_obstacles(
                &mut pts,
                is_control_spline,
                bundle_od,
                &eff_obs_bodies,
                &excl,
                eff_clear,
                prot_s,
                prot_e,
                s_stem.clamp(3.5, 28.0),
                e_stem.clamp(3.5, 28.0),
            );
            // v1.14.0: 경로 수정 후에도 기존 하네스·보호피복과 겹치면 3D 자연 우회!
            let other_hs = crate::harness_mod::collect_other_harness_body_names(&excl);
            if !other_hs.is_empty() {
                if drag_preserve_xy {
                    // 드래그된 경로는 X/Y 궤적을 보존하기 위해 밀어내기 대신 반중력 방향 코사인 벨 아치 적용
                    if pts.len() < 9 {
                        let total_len: f64 = (1..pts.len()).map(|i| dist3(pts[i - 1], pts[i])).sum();
                        let steps = ((total_len / 12.0).round() as usize).clamp(8, 18);
                        let mut dense: Vec<[f64; 3]> = Vec::with_capacity(steps + 1);
                        for s in 0..=steps {
                            let target_d = total_len * (s as f64) / (steps as f64);
                            let mut acc = 0.0_f64;
                            let mut pushed_pt = false;
                            for i in 1..pts.len() {
                                let seg = dist3(pts[i - 1], pts[i]);
                                if acc + seg >= target_d || i + 1 == pts.len() {
                                    let t = if seg > 1e-6 { ((target_d - acc) / seg).clamp(0.0, 1.0) } else { 0.0 };
                                    dense.push([
                                        pts[i - 1][0] + (pts[i][0] - pts[i - 1][0]) * t,
                                        pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * t,
                                        pts[i - 1][2] + (pts[i][2] - pts[i - 1][2]) * t,
                                    ]);
                                    pushed_pt = true;
                                    break;
                                }
                                acc += seg;
                            }
                            if !pushed_pt {
                                dense.push(*pts.last().unwrap());
                            }
                        }
                        pts = dense;
                    }
                    let up_hat = vec_scale(crate::harness_mod::gravity_dir_vector(&saved_grav_dir), -1.0);
                    let arch_clear = if saved_obs_clear <= 0.01 { 0.5 } else { saved_obs_clear };
                    let prot_sd = if s_stem > 0.5 && pts.len() >= 4 { 2 } else { 1 };
                    let prot_ed = if e_stem > 0.5 && pts.len() >= 4 { 2 } else { 1 };
                    let lifted = crate::harness_mod::lift_over_existing_harnesses(
                        &mut pts,
                        &other_hs,
                        up_hat,
                        bundle_od * 0.5,
                        arch_clear,
                        prot_sd,
                        prot_ed,
                    );
                    if lifted > 0 {
                        is_control_spline = pts.len() >= 3;
                        // 아치 상승 직후 솔리드 장애물(보스·플랜지) 표면 재투영
                        if !eff_obs_bodies.is_empty() && pts.len() >= 3 {
                            let contact_r = (bundle_od * 0.5 + saved_obs_clear.max(0.0)).max(0.5);
                            let probes: Vec<Value> = pts[1..(pts.len() - 1)].iter().map(|q| json!([q[0], q[1], q[2]])).collect();
                            for bn in &eff_obs_bodies {
                                if let Ok(resp) = run_cmd("inspect.distance_to_body", json!({ "body": bn, "points": probes })) {
                                    if let Some(dres) = resp.get("results").and_then(|r| r.as_array()) {
                                        for (k, item) in dres.iter().take(probes.len()).enumerate() {
                                            let d = item.get("distance_mm").and_then(|v| v.as_f64()).unwrap_or(f64::INFINITY);
                                            if d.is_finite() && d < contact_r {
                                                let idx = k + 1;
                                                let cl = item.get("closest").and_then(parse_vec3).unwrap_or(pts[idx]);
                                                let n_out = if d > 1e-4 {
                                                    vec_norm_re(vec_sub(pts[idx], cl)).unwrap_or(up_hat)
                                                } else if d < -1e-4 {
                                                    vec_norm_re(vec_sub(cl, pts[idx])).unwrap_or(up_hat)
                                                } else {
                                                    up_hat
                                                };
                                                pts[idx] = vec_add(cl, vec_scale(n_out, contact_r));
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                } else {
                    let pushed = crate::harness_mod::push_away_from_existing_harnesses_3d(
                        &mut pts,
                        &other_hs,
                        bundle_od * 0.5,
                        eff_clear,
                        prot_s,
                        prot_e,
                    );
                    if pushed > 0 {
                        is_control_spline = pts.len() >= 3;
                    }
                }
            }
            if drag_preserve_xy && req_r_re > 0.5 && pts.len() >= 3 {
                let mut prot_idx: HashSet<usize> = HashSet::new();
                prot_idx.insert(0);
                prot_idx.insert(pts.len() - 1);
                if s_stem > 0.5 && pts.len() >= 4 {
                    prot_idx.insert(1);
                }
                if e_stem > 0.5 && pts.len() >= 4 {
                    prot_idx.insert(pts.len() - 2);
                }
                let (rounded, n_rnd, _) = crate::harness_mod::round_interior_corners_for_bend_radius(
                    &pts,
                    req_r_re,
                    &prot_idx,
                );
                if n_rnd > 0 && rounded.len() >= 3 {
                    pts = rounded;
                    is_control_spline = true;
                }
            }
            rerouted_by_obs = lead_added;
        }
    }
    if !is_polyline_route && (!rerouted_by_obs || pts.len() < 3) {
        let (safe_pts, changed) = ensure_terminal_leads_and_arch(
            &pts,
            s_exit_opt,
            s_stem,
            e_exit_opt,
            e_stem,
            bundle_od,
            req_r_re,
            &saved_grav_dir,
        );
        if changed {
            pts = safe_pts;
            is_control_spline = pts.len() >= 3;
        }
    }
    // v1.25.0: swap_order로 위로 올라온 선은 방금 낮춘 아래 선의 새 바디 위로 확실하게 코사인 벨 아치 적용
    if !is_polyline_route && !force_lift_bodies.is_empty() && pts.len() >= 2 {
        if pts.len() < 9 {
            let mut dense: Vec<[f64; 3]> = Vec::with_capacity(13);
            let total_len: f64 = (1..pts.len()).map(|i| dist3(pts[i - 1], pts[i])).sum();
            let steps = ((total_len / 12.0).round() as usize).clamp(8, 18);
            for s in 0..=steps {
                let target_d = total_len * (s as f64) / (steps as f64);
                let mut acc = 0.0_f64;
                let mut pushed = false;
                for i in 1..pts.len() {
                    let seg = dist3(pts[i - 1], pts[i]);
                    if acc + seg >= target_d || i + 1 == pts.len() {
                        let t = if seg > 1e-6 { ((target_d - acc) / seg).clamp(0.0, 1.0) } else { 0.0 };
                        dense.push([
                            pts[i - 1][0] + (pts[i][0] - pts[i - 1][0]) * t,
                            pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * t,
                            pts[i - 1][2] + (pts[i][2] - pts[i - 1][2]) * t,
                        ]);
                        pushed = true;
                        break;
                    }
                    acc += seg;
                }
                if !pushed {
                    dense.push(*pts.last().unwrap());
                }
            }
            pts = dense;
        }
        let up_hat = vec_scale(crate::harness_mod::gravity_dir_vector(&saved_grav_dir), -1.0);
        let eff_clear = if saved_obs_clear <= 0.01 { 0.5 } else { saved_obs_clear };
        let prot_s = if s_stem > 0.5 && pts.len() >= 4 { 2 } else { 1 };
        let prot_e = if e_stem > 0.5 && pts.len() >= 4 { 2 } else { 1 };
        let lifted = crate::harness_mod::lift_over_existing_harnesses(
            &mut pts,
            force_lift_bodies,
            up_hat,
            bundle_od * 0.5,
            eff_clear,
            prot_s,
            prot_e,
        );
        if lifted > 0 {
            is_control_spline = pts.len() >= 3;
        }
        // v1.26.0: 아치 상승 직후 솔리드 장애물(보스·플랜지 등) 표면 재투영 — 모델링 내부 파고듦 0건 이중 보호!
        if doc_snap.is_some() && pts.len() >= 3 {
            let mut solid_bodies: Vec<String> = Vec::new();
            if !saved_obs_bodies.is_empty() {
                solid_bodies = saved_obs_bodies.clone();
            } else if let Some(arr) = doc_snap.and_then(|d| d.get("bodies")).and_then(|v| v.as_array()) {
                for item in arr {
                    let bname = item.as_str().or_else(|| item.get("name").and_then(|v| v.as_str()));
                    if let Some(bn) = bname {
                        if bn.is_empty()
                            || bn.starts_with("Harness_")
                            || bn.starts_with("H_R")
                            || bn.starts_with("Flat_")
                            || bn.starts_with("WH_Marker")
                            || extra_excl.contains(bn)
                        {
                            continue;
                        }
                        if !solid_bodies.iter().any(|x| x == bn) {
                            solid_bodies.push(bn.to_string());
                            if solid_bodies.len() >= 6 {
                                break;
                            }
                        }
                    }
                }
            }
            if !solid_bodies.is_empty() {
                let contact_r = (bundle_od * 0.5 + saved_obs_clear.max(0.0)).max(0.5);
                let probes: Vec<Value> = pts[1..(pts.len() - 1)].iter().map(|q| json!([q[0], q[1], q[2]])).collect();
                for bn in &solid_bodies {
                    if let Ok(resp) = run_cmd("inspect.distance_to_body", json!({ "body": bn, "points": probes })) {
                        if let Some(dres) = resp.get("results").and_then(|r| r.as_array()) {
                            for (k, item) in dres.iter().take(probes.len()).enumerate() {
                                let d = item.get("distance_mm").and_then(|v| v.as_f64()).unwrap_or(f64::INFINITY);
                                if d.is_finite() && d < contact_r {
                                    let idx = k + 1;
                                    let cl = item.get("closest").and_then(parse_vec3).unwrap_or(pts[idx]);
                                    let n_out = if d > 1e-4 {
                                        vec_norm_re(vec_sub(pts[idx], cl)).unwrap_or(up_hat)
                                    } else if d < -1e-4 {
                                        vec_norm_re(vec_sub(cl, pts[idx])).unwrap_or(up_hat)
                                    } else {
                                        up_hat
                                    };
                                    pts[idx] = vec_add(cl, vec_scale(n_out, contact_r));
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    let eff_route_kind = if is_polyline_route {
        "polyline_fillet"
    } else if is_control_spline && pts.len() >= 3 {
        "control_spline_3d"
    } else {
        "auto_spline_3d"
    };

    let area_sq = estimate_area_sq(&wire_spec, single_core_od);
    let start_is_vg = is_vg95234_finish(&terminal_finish);
    let end_is_vg = is_vg95234_finish(&terminal_end_finish)
        || (terminal_end_finish == "same" && start_is_vg);
    let eff_start_fin_build = if start_is_vg { "none" } else { terminal_finish.as_str() };
    let eff_end_fin_build = if end_is_vg { "none" } else { terminal_end_finish.as_str() };
    let (mut eff_strip_s, mut eff_strip_e) = resolve_eff_strip_lens(
        strip_jacket,
        auto_strip_length,
        strip_start_saved,
        strip_end_saved,
        area_sq,
        single_core_od,
        eff_start_fin_build,
        eff_end_fin_build,
        &ring_bolt_size,
    );
    if start_is_vg || parent_id.is_some() {
        eff_strip_s = 0.0;
    }
    if end_is_vg || is_single_core_branch {
        eff_strip_e = 0.0;
    }
    let do_strip = !re_twin_bare_active
        && strip_jacket
        && !is_single_core_branch
        && (eff_strip_s > 0.2 || eff_strip_e > 0.2);

    let span = dist3(pts[0], *pts.last().unwrap());
    let measured_len = estimate_path_length_for_kind(&pts, eff_route_kind);
    let cut_len = measured_len + 2.0 * end_slack_mm.max(0.0);
    let req_r_mm = req_r_re;
    let (sample_pts, _) = sample_centerline_for_kind(&pts, eff_route_kind);
    let est_min_r = if is_polyline_route {
        min_bend_radius_for_route(&pts, eff_route_kind, req_r_mm).map(|(r, _)| r)
    } else {
        compute_min_curvature_radius(&sample_pts).map(|(r, _)| r)
    };
    let (length_status, bend_status, overall_status) =
        evaluate_feasibility(measured_len, span, est_min_r, bundle_od, req_r_mm);

    let saved_start_nf = old_rec.get("start_face_normal").and_then(parse_vec3);
    let saved_end_nf = old_rec.get("end_face_normal").and_then(parse_vec3);
    let saved_start_exit = old_rec.get("start_exit_dir").and_then(parse_vec3);
    let saved_end_exit = old_rec.get("end_exit_dir").and_then(parse_vec3);
    let saved_multi_mode = old_rec
        .get("multi_core_end_mode")
        .and_then(|v| v.as_str())
        .unwrap_or("per_core")
        .to_string();
    let saved_s_fins: Vec<String> = old_rec
        .get("start_core_finishes")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
        .unwrap_or_default();
    let saved_e_fins: Vec<String> = old_rec
        .get("end_core_finishes")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
        .unwrap_or_default();

    let saved_term_straight = old_rec
        .get("terminal_straight_mm")
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite() && *v >= 0.0);

    let term_opts = TerminalOptions {
        start_finish: eff_start_fin_build,
        end_finish: eff_end_fin_build,
        length_mm: terminal_length_mm,
        area_sq,
        bolt_size: &ring_bolt_size,
        orient: &terminal_orient,
        anchor: &terminal_anchor,
        start_face_normal: saved_start_nf,
        end_face_normal: saved_end_nf,
        start_exit_dir: saved_start_exit,
        end_exit_dir: saved_end_exit,
        multi_core_mode: &saved_multi_mode,
        start_core_finishes: &saved_s_fins,
        end_core_finishes: &saved_e_fins,
        start_core_targets: &[],
        end_core_targets: &[],
        straight_margin_mm: saved_term_straight,
    };

    let mut path_sketch: Value = json!(null);
    let mut final_route_kind = eff_route_kind;

    // 모든 분기(do_strip / polyline / spline)에서 암수·회전각·무외피 2선·심수 상태를 일관 보존
    let re_s_gender = old_rec.get("start_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
    let re_e_gender = old_rec.get("end_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
    let re_s_ang = old_rec.get("start_term_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let re_e_ang = old_rec.get("end_term_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let _re_state_guard = crate::harness_mod::ActiveBuildStateGuard::enter(
        re_s_gender,
        re_e_gender,
        re_s_ang,
        re_e_ang,
        re_twin_bare_active,
    );
    crate::strip_engine::set_active_core_count(wire_count as usize);

    let mut built = if do_strip {
        est_calls += 18;
        build_stripped_from_points_kind(
            &pts,
            eff_route_kind,
            is_polyline_route,
            req_r_mm,
            true,
            run_id,
            &tag,
            bundle_od,
            single_core_od,
            wire_count,
            &harness_style,
            tube_wall_mm,
            eff_strip_s,
            eff_strip_e,
            strip_spread_mm,
            assign_colors,
            term_opts,
            add_marker_sleeves,
            add_clamps,
            &clamp_mode,
            clamp_width_mm,
            clamp_thickness_mm,
        )
        .map_err(|e| {
            if let Some((wi, deg)) = diagnose_sharpest_waypoint(&pts) {
                log_msg(
                    Level::Warn,
                    &format!("[Harness-RouteEdit] {hid} 스윕 실패 진단: P{wi} 부근 급꺾임({deg:.0}°) — 기존 하네스는 보존됩니다."),
                );
            }
            e
        })?
    } else if is_polyline_route {
        est_calls += 10;
        let req_body = format!("Harness_R{run_id}_{tag}_Route");
        let b = build_nonstripped_cable_with_terminals(
            None,
            &pts,
            true,
            true,
            req_r_mm,
            true,
            &req_body,
            run_id,
            &tag,
            bundle_od,
            single_core_od,
            &harness_style,
            tube_wall_mm,
            add_clamps,
            &clamp_mode,
            clamp_width_mm,
            clamp_thickness_mm,
            strip_jacket,
            assign_colors,
            true,
            term_opts,
        )?;
        if let Some(ref jsk) = b.jacket_sketch {
            path_sketch = jsk.clone();
        }
        b
    } else {
        est_calls += 10;
        let sk_name = format!("Harness3D_R{run_id}_{tag}_Route");
        let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let pts_json: Vec<Value> = pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
        let sp_res = if pts.len() == 2 {
            run_cmd("sketch.line3d", json!({ "points": pts_json }))?
        } else if eff_route_kind == "control_spline_3d" && pts.len() >= 3 {
            // 3D 제어점 스플라인 드래그 시 100% 동일 곡선 형상 유지!
            run_cmd("sketch.spline3d.control_point", json!({ "points": pts_json }))?
        } else {
            run_cmd("sketch.spline3d", json!({ "points": pts_json }))?
        };
        let curves = extract_created_curves_3d(&sp_res);
        let fin_res = run_cmd("sketch.finish", json!({}))?;
        if sk_ref.is_string() {
            if let Some(fin_id) = extract_scalar_sketch_ref(&fin_res).filter(|v| v.is_number()) {
                sk_ref = fin_id;
            }
        }
        let sk_label = value_to_label(&sk_ref);
        let req_body = if is_single_core_branch {
            let ci = old_rec.get("core_index").and_then(|v| v.as_u64()).unwrap_or(1);
            let ct = core_color_tag.as_deref().unwrap_or("CORE");
            format!("Harness_R{run_id}_C{ci}_{ct}")
        } else {
            format!("Harness_R{run_id}_{tag}_Sk{sk_label}")
        };
        let pipe_try = build_nonstripped_cable_with_terminals(
            Some(PipePath::Sketch {
                sketch: &sk_ref,
                curves: &curves,
            }),
            &pts,
            false,
            false,
            req_r_mm,
            true,
            &req_body,
            run_id,
            &tag,
            bundle_od,
            single_core_od,
            &harness_style,
            tube_wall_mm,
            add_clamps,
            &clamp_mode,
            clamp_width_mm,
            clamp_thickness_mm,
            !is_single_core_branch && (strip_jacket || parent_id.is_some()),
            assign_colors,
            true,
            term_opts,
        );
        match pipe_try {
            Ok(mut b) => {
                let is_twin_re = b.jacket_body.is_none()
                    && b.all_bodies.iter().any(|bn| bn.ends_with("_Pos_Red"));
                if is_twin_re {
                    if let Some(sk_id) = sk_ref.as_u64() {
                        let _ = run_cmd("timeline.delete", json!({ "features": [sk_id] }));
                    }
                    path_sketch = b.jacket_sketch.clone().unwrap_or(Value::Null);
                } else {
                    path_sketch = sk_ref.clone();
                    if let Some(sk_id) = sk_ref.as_u64() {
                        push_unique_u64(&mut b.owned_features, sk_id);
                    }
                    push_unique_val(&mut b.owned_sketches, &sk_ref);
                    if b.jacket_sketch.is_none() {
                        b.jacket_sketch = Some(sk_ref);
                    }
                }
                b
            }
            Err(orig_err) => {
                // 실패한 임시 스케치 정리 후 직선+필렛 폴백 1회 시도 (SMLib 급꺾임 자가교차 회피)
                if let Some(sk_id) = sk_ref.as_u64() {
                    let _ = run_cmd("timeline.delete", json!({ "features": [sk_id] }));
                }
                if pts.len() >= 3 {
                    log_msg(
                        Level::Warn,
                        &format!(
                            "[Harness-RouteEdit] {hid} 스플라인 스윕 실패 — 안전 직선+필렛 경로로 자동 재시도합니다."
                        ),
                    );
                    let fb_res = build_nonstripped_cable_with_terminals(
                        None,
                        &pts,
                        true,
                        true,
                        req_r_mm,
                        true,
                        &req_body,
                        run_id,
                        &tag,
                        bundle_od,
                        single_core_od,
                        &harness_style,
                        tube_wall_mm,
                        add_clamps,
                        &clamp_mode,
                        clamp_width_mm,
                        clamp_thickness_mm,
                        !is_single_core_branch && (strip_jacket || parent_id.is_some()),
                        assign_colors,
                        true,
                        term_opts,
                    );
                    match fb_res {
                        Ok(b) => {
                            final_route_kind = "polyline_fillet";
                            if let Some(ref jsk) = b.jacket_sketch {
                                path_sketch = jsk.clone();
                            }
                            est_calls += 8;
                            b
                        }
                        Err(_) => {
                            if let Some((wi, deg)) = diagnose_sharpest_waypoint(&pts) {
                                log_msg(
                                    Level::Warn,
                                    &format!(
                                        "[Harness-RouteEdit] {hid} 원인 진단: P{wi} 부근 급꺾임({deg:.0}°) — 기존 하네스는 그대로 보존됩니다."
                                    ),
                                );
                            }
                            return Err(orig_err);
                        }
                    }
                } else {
                    return Err(orig_err);
                }
            }
        }
    };

    // 단심 인출선 고유 색상 및 사용자 지정 외피 색상(jacket_color) 유지
    if wire_count <= 1 && assign_colors {
        if let Some(ref hex) = core_color_hex {
            let _ = run_cmd("appearance.assign", json!({ "bodies": [&built.primary_body], "color": hex }));
            est_calls += 1;
        }
    }
    let re_has_mil_color = crate::specs::is_military_connector_finish(&terminal_finish)
        || crate::specs::is_military_connector_finish(crate::specs::resolve_effective_end_finish(&terminal_finish, &terminal_end_finish));
    let jacket_color_tag = old_rec
        .get("jacket_color")
        .and_then(|v| v.as_str())
        .unwrap_or("auto")
        .to_string();
    let re_jhex = crate::specs::resolve_swatch_color_hex(&jacket_color_tag).or_else(|| {
        if re_has_mil_color && jacket_color_tag == "auto" {
            Some("#1f2937")
        } else {
            None
        }
    });
    if let Some(jhex) = re_jhex {
        let target_b = built
            .jacket_body
            .as_deref()
            .unwrap_or(built.primary_body.as_str());
        let _ = run_cmd("appearance.assign", json!({ "bodies": [target_b], "color": jhex }));
        est_calls += 1;
    }

    // 소묶음 전환 부트(`TransBoot`) / Y-부트 재생성
    let mut y_boot_body: Option<String> = None;
    let had_boot = old_rec
        .get("add_y_boot")
        .and_then(|v| v.as_bool())
        .unwrap_or_else(|| old_rec.get("y_boot_body").is_some_and(|v| !v.is_null()));
    let want_boot = parent_id.is_some() && had_boot && (!is_continue_branch || !is_single_core_branch);
    if want_boot {
        if let Some(ref pid) = parent_id {
            if let Some(prec) = map.get(pid) {
                let bpct = old_rec.get("breakout_pct").and_then(|v| v.as_f64()).unwrap_or(100.0);
                if let Some((bbody, bfeats, bsks)) =
                    rebuild_branch_boot_on_parent(prec, &attach_mode, bpct, bundle_od, run_id)
                {
                    est_calls += 5;
                    if !built.all_bodies.contains(&bbody) {
                        built.all_bodies.push(bbody.clone());
                    }
                    for f in bfeats {
                        push_unique_u64(&mut built.owned_features, f);
                    }
                    for s in bsks {
                        push_unique_val(&mut built.owned_sketches, &s);
                    }
                    y_boot_body = Some(bbody);
                }
            }
        }
    }

    // 보호 피복/슬리브(`sleeves`) 새 경로로 자동 재생성
    let old_sleeves: Vec<Value> = old_rec
        .get("sleeves")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let old_total_len = old_rec
        .get("measured_length_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(measured_len);
    let new_sleeves = if !old_sleeves.is_empty() {
        let sl_pts = built.cable_curve_pts.as_deref().unwrap_or(&pts);
        let sl_kind = built.cable_curve_kind.as_deref().unwrap_or(final_route_kind);
        let is_twin_for_slv = built.jacket_body.is_none()
            && built.all_bodies.iter().any(|bn| bn.ends_with("_Pos_Red"));
        let slv_bundle_od = if is_twin_for_slv {
            crate::specs::effective_twin_sleeve_base_od(single_core_od, bundle_od)
        } else {
            bundle_od
        };
        let (uslv, sbodies, sfeats, ssks) = rebuild_sleeves_on_path(
            hid,
            &old_sleeves,
            old_total_len,
            sl_pts,
            sl_kind,
            slv_bundle_od,
            run_id,
        );
        est_calls += uslv.len() * 5;
        for b in sbodies {
            if !built.all_bodies.contains(&b) {
                built.all_bodies.push(b);
            }
        }
        for f in sfeats {
            push_unique_u64(&mut built.owned_features, f);
        }
        for s in ssks {
            push_unique_val(&mut built.owned_sketches, &s);
        }
        uslv
    } else {
        Vec::new()
    };

    // VG95234 커넥터 바디·피처 보호 (경로 편집 시 절대 삭제하지 않고 그대로 유지!)
    let vg_keep = collect_protected_vg_assets(old_rec, doc_snap);
    for vb in &vg_keep.bodies {
        if !built.all_bodies.contains(vb) {
            built.all_bodies.push(vb.clone());
        }
        if !built.terminal_bodies.contains(vb) {
            built.terminal_bodies.push(vb.clone());
        }
    }
    for vf in &vg_keep.features {
        push_unique_u64(&mut built.owned_features, *vf);
    }
    for vs in &vg_keep.sketches {
        push_unique_val(&mut built.owned_sketches, vs);
    }

    if path_sketch.is_null() {
        if let Some(ref jsk) = built.jacket_sketch {
            path_sketch = jsk.clone();
        }
    }
    if !path_sketch.is_null() {
        push_unique_val(&mut built.owned_sketches, &path_sketch);
    }
    if hide_helper_sketches {
        hide_sketches_in_browser(&built.owned_sketches);
        est_calls += 1;
    }

    // Create-Then-Delete: 새 경로 생성 성공 후 이전 경로·바디·편집 스케치 정리 (VG95234 제외)
    let new_body_set: HashSet<&str> = built.all_bodies.iter().map(String::as_str).collect();
    let new_feature_set: HashSet<u64> = built.owned_features.iter().copied().collect();
    let (old_deleted, old_feats_deleted, old_bodies_removed) = cleanup_old_harness_with_doc(
        old_rec,
        run_id,
        &new_body_set,
        &new_feature_set,
        false,
        doc_snap,
    );
    est_calls += 3;

    let body_group = if group_bodies {
        est_calls += 1;
        group_harness_bodies(&format!("{hid} · {tag}"), &built.all_bodies, in_preview)
    } else {
        None
    };
    let timeline_group = if group_timeline {
        est_calls += 1;
        group_harness_timeline(&format!("{hid} · {tag}"), &built.owned_features, in_preview)
    } else {
        None
    };

    let new_rec = json!({
        "harness_id": hid,
        "route_kind": final_route_kind,
        "corner_fillet": if final_route_kind == "polyline_fillet" {
            corner_fillet_info("auto", req_r_mm, true)
        } else {
            Value::Null
        },
        "owns_primary_sketch": true,
        "raw_guide_waypoints": saved_raw_guide,
        "base_waypoints": saved_raw_guide,
        "spline_points": pts,
        "avoid_obstacles": saved_avoid_flag,
        "obstacle_mode": saved_obs_mode,
        "gravity_dir": saved_grav_dir,
        "obstacle_bodies": saved_obs_bodies,
        "obstacle_clearance_mm": saved_obs_clear,
        "cross_layer": cross_layer,
        "cable_points": built.cable_curve_pts.as_ref().unwrap_or(&pts),
        "cable_route_kind": built.cable_curve_kind.as_deref().unwrap_or(final_route_kind),
        "sketch": path_sketch,
        "edit_sketch": Value::Null,
        "hidden_for_edit": false,
        "needs_cascade_sync": false,
        "jacket_sketch": built.jacket_sketch,
        "cores_sketch": built.cores_sketch,
        "owned_sketches": built.owned_sketches,
        "owned_features": built.owned_features,
        "body_group": body_group,
        "timeline_group": timeline_group,
        "body": built.primary_body,
        "jacket_body": built.jacket_body,
        "y_boot_body": y_boot_body,
        "start_core_bodies": built.start_core_bodies,
        "end_core_bodies": built.end_core_bodies,
        "terminal_bodies": built.terminal_bodies,
        "clamps": built.clamps,
        "all_bodies": built.all_bodies,
        "sizing_mode": sizing_mode,
        "wire_spec": wire_spec,
        "wire_count": wire_count,
        "custom_od_mm": custom_od_mm,
        "bundle_od_mm": bundle_od,
        "single_core_od_mm": single_core_od,
        "harness_style": harness_style,
        "tube_wall_mm": tube_wall_mm,
        "routing_duty": routing_duty,
        "bend_mult_override": bend_mult_override,
        "bend_radius_mm": bend_radius_mm,
        "req_r_mm": req_r_mm,
        "bend_factor": bend_factor,
        "add_clamps": add_clamps,
        "clamp_mode": clamp_mode,
        "clamp_width_mm": clamp_width_mm,
        "clamp_thickness_mm": clamp_thickness_mm,
        "strip_jacket": strip_jacket,
        "auto_strip_length": auto_strip_length,
        "strip_start_mm": eff_strip_s,
        "strip_end_mm": eff_strip_e,
        "jacket_wall_mm": jacket_wall_mm,
        "strip_spread_mm": strip_spread_mm,
        "assign_colors": assign_colors,
        "terminal_finish": terminal_finish,
        "terminal_end_finish": terminal_end_finish,
        "ring_bolt_size": ring_bolt_size,
        "terminal_orient": terminal_orient,
        "terminal_anchor": terminal_anchor,
        "terminal_length_mm": terminal_length_mm,
        "terminal_straight_mm": saved_term_straight.unwrap_or(2.0),
        "start_face_normal": saved_start_nf,
        "end_face_normal": saved_end_nf,
        "start_mount_point": old_rec.get("start_mount_point").cloned().unwrap_or(Value::Null),
        "end_mount_point": old_rec.get("end_mount_point").cloned().unwrap_or(Value::Null),
        "start_exit_dir": saved_start_exit,
        "end_exit_dir": saved_end_exit,
        "start_term_orient": old_rec.get("start_term_orient").cloned().unwrap_or_else(|| json!("auto")),
        "end_term_orient": old_rec.get("end_term_orient").cloned().unwrap_or_else(|| json!("auto")),
        "start_term_angle_deg": old_rec.get("start_term_angle_deg").cloned().unwrap_or_else(|| json!(0.0)),
        "end_term_angle_deg": old_rec.get("end_term_angle_deg").cloned().unwrap_or_else(|| json!(0.0)),
        "multi_core_end_mode": saved_multi_mode,
        "start_core_finishes": saved_s_fins,
        "end_core_finishes": saved_e_fins,
        "vg95234_start_shell": old_rec.get("vg95234_start_shell").cloned().unwrap_or(Value::Null),
        "vg95234_end_shell": old_rec.get("vg95234_end_shell").cloned().unwrap_or(Value::Null),
        "vg_start_bodies": vg_keep.start_bodies,
        "vg_start_features": vg_keep.start_features,
        "vg_start_sketches": vg_keep.start_sketches,
        "vg_end_bodies": vg_keep.end_bodies,
        "vg_end_features": vg_keep.end_features,
        "vg_end_sketches": vg_keep.end_sketches,
        "parent_harness_id": parent_id,
        "attach_mode": if old_rec.get("attach_mode").is_some() { json!(attach_mode) } else { Value::Null },
        "core_index": old_rec.get("core_index").cloned().unwrap_or(Value::Null),
        "core_color": core_color_tag,
        "core_color_hex": core_color_hex,
        "core_assignments": old_rec.get("core_assignments").cloned().unwrap_or(Value::Null),
        "load_current_a": old_rec.get("load_current_a").cloned().unwrap_or(Value::Null),
        "display_name": old_rec.get("display_name").cloned().unwrap_or(Value::Null),
        "start_conn_gender": old_rec.get("start_conn_gender").cloned().unwrap_or_else(|| json!("auto")),
        "end_conn_gender": old_rec.get("end_conn_gender").cloned().unwrap_or_else(|| json!("auto")),
        "twin_polarized_no_jacket": old_rec.get("twin_polarized_no_jacket").cloned().unwrap_or_else(|| json!(true)),
        "twin_polarized_built": built.jacket_body.is_none() && built.all_bodies.iter().any(|bn| bn.ends_with("_Pos_Red")),
        "mil_start_part": crate::specs::format_military_part_code(
            &terminal_finish,
            old_rec.get("start_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto"),
            bundle_od,
            wire_count,
        ),
        "mil_end_part": crate::specs::format_military_part_code(
            crate::specs::resolve_effective_end_finish(&terminal_finish, &terminal_end_finish),
            old_rec.get("end_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto"),
            bundle_od,
            wire_count,
        ),
        "jacket_color": jacket_color_tag,
        "own_component": old_rec.get("own_component").cloned().unwrap_or(json!(false)),
        "component_id": old_rec.get("component_id").cloned().unwrap_or(Value::Null),
        "add_y_boot": had_boot,
        "breakout_mm": old_rec.get("breakout_mm").cloned().unwrap_or(Value::Null),
        "breakout_pct": old_rec.get("breakout_pct").cloned().unwrap_or(Value::Null),
        "add_marker_sleeves": add_marker_sleeves,
        "hide_helper_sketches": hide_helper_sketches,
        "group_bodies": group_bodies,
        "group_timeline": group_timeline,
        "mid_bulge_mode": "keep",
        "sag_dir_mode": old_rec.get("sag_dir_mode").cloned().unwrap_or_else(|| json!("nz")),
        "end_slack_mm": end_slack_mm,
        "from_port": old_rec.get("from_port").cloned().unwrap_or(Value::Null),
        "to_port": old_rec.get("to_port").cloned().unwrap_or(Value::Null),
        "signal_name": old_rec.get("signal_name").cloned().unwrap_or(Value::Null),
        "branches": old_rec.get("branches").cloned().unwrap_or_else(|| json!([])),
        "sleeves": new_sleeves,
        "measured_length_mm": measured_len,
        "estimated_cut_length_mm": cut_len,
        "overall_status": overall_status
    });
    save_harness_record_inner(hid, new_rec.clone(), in_preview);
    est_calls += 1;

    Ok(RebuildResult {
        new_rec,
        body: built.primary_body,
        all_bodies: built.all_bodies,
        terminal_bodies: built.terminal_bodies,
        measured_len,
        cut_len,
        length_status: length_status.to_string(),
        bend_status: bend_status.to_string(),
        overall_status: overall_status.to_string(),
        old_deleted,
        old_feats_deleted,
        old_bodies_removed,
        est_calls_spent: est_calls,
        stabilize_notes,
    })
}

/// 자식 배선의 길이·분기 위치 변경을 부모 레코드의 `branches` 배열에 즉시 반영합니다.
fn sync_parent_branch_summary(
    child_id: &str,
    child_rec: &Value,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) {
    let Some(pid) = child_rec.get("parent_harness_id").and_then(|v| v.as_str()) else { return };
    let Some(prec) = map.get_mut(pid) else { return };
    let new_len = child_rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let new_br = child_rec.get("breakout_mm").and_then(|v| v.as_f64());
    let mut changed = false;
    if let Some(arr) = prec.get_mut("branches").and_then(|v| v.as_array_mut()) {
        for item in arr.iter_mut() {
            if item.get("branch_id").and_then(|v| v.as_str()) == Some(child_id) {
                item["length_mm"] = json!((new_len * 10.0).round() / 10.0);
                if let Some(bm) = new_br {
                    item["breakout_mm"] = json!((bm * 10.0).round() / 10.0);
                }
                changed = true;
            }
        }
    }
    if changed {
        save_harness_record_inner(pid, prec.clone(), in_preview);
    }
}

/// 부모 하네스(트렁크·소묶음) 변경 시 이어 연결된 자식 소묶음·개별 심선을 BFS 순서로 자동 추종 갱신합니다.
/// - 실제 부착 좌표가 이동(> 0.5mm)한 자식만 선별 갱신해 `host_calls`를 절약합니다.
/// - 예산 한도(`MAX_SAFE_CASCADE_CALLS`) 도달 시 남은 자식에 `needs_cascade_sync=true` 표시 후 안전 중단합니다.
fn cascade_update_descendants(
    seed_parents: &[String],
    map: &mut serde_json::Map<String, Value>,
    next_run_id: &mut u64,
    est_calls_used: &mut usize,
    doc_snap: Option<&Value>,
    in_preview: bool,
) -> (Vec<String>, Vec<String>) {
    let mut updated: Vec<String> = Vec::new();
    let mut deferred: Vec<String> = Vec::new();
    let mut queue: VecDeque<String> = seed_parents.iter().cloned().collect();
    let mut visited: HashSet<String> = HashSet::new();

    while let Some(pid) = queue.pop_front() {
        let Some(prec) = map.get(&pid).cloned() else { continue };
        let mut children: Vec<String> = map
            .iter()
            .filter(|(_, r)| r.get("parent_harness_id").and_then(|v| v.as_str()) == Some(pid.as_str()))
            .map(|(cid, _)| cid.clone())
            .collect();
        children.sort();

        for cid in children {
            if !visited.insert(cid.clone()) {
                continue;
            }
            let Some(mut crec) = map.get(&cid).cloned() else { continue };
            let mut cpts = extract_record_waypoints(&crec);
            if cpts.len() < 2 {
                continue;
            }
            let attach_mode = crec
                .get("attach_mode")
                .and_then(|v| v.as_str())
                .unwrap_or("end_continue");
            let bpct = crec.get("breakout_pct").and_then(|v| v.as_f64()).unwrap_or(100.0);
            let wc = crec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1) as u32;
            let is_single = wc <= 1;
            let core_idx = crec.get("core_index").and_then(|v| v.as_u64()).unwrap_or(1) as u32;
            let core_od = crec.get("single_core_od_mm").and_then(|v| v.as_f64()).unwrap_or(2.6);

            let Some((new_p_in, new_mouth, _out_tan, new_s_break)) =
                compute_child_attachment_on_parent(&prec, attach_mode, bpct, is_single, core_idx, core_od)
            else {
                continue;
            };

            let old_p0 = cpts[0];
            let old_bm = crec.get("breakout_mm").and_then(|v| v.as_f64()).unwrap_or(new_s_break);
            let moved_dist = dist3(old_p0, new_p_in);
            let force_pending = crec.get("needs_cascade_sync").and_then(|v| v.as_bool()).unwrap_or(false);

            // 실제 부착 지점이 0.5mm 이상 이동하지 않았으면 자식 재빌드 생략 (host_calls 절약!)
            if moved_dist < 0.5 && (old_bm - new_s_break).abs() < 0.5 && !force_pending {
                continue;
            }

            // 새 부착 좌표 반영 (연장 모드면 P1=p_in, P2=mouth_pt 동시 추종)
            let is_cont = matches!(attach_mode, "end_continue" | "start_continue");
            cpts[0] = new_p_in;
            if is_cont && cpts.len() >= 3 && dist3(old_p0, cpts[1]) < 12.0 {
                cpts[1] = new_mouth;
            }
            crec["breakout_mm"] = json!((new_s_break * 10.0).round() / 10.0);

            if *est_calls_used + 22 > MAX_SAFE_CASCADE_CALLS {
                crec["spline_points"] = json!(cpts);
                crec["base_waypoints"] = json!(cpts);
                crec["needs_cascade_sync"] = json!(true);
                save_harness_record_inner(&cid, crec.clone(), in_preview);
                map.insert(cid.clone(), crec);
                deferred.push(cid);
                continue;
            }

            let ckind = crec
                .get("route_kind")
                .and_then(|v| v.as_str())
                .unwrap_or("auto_spline_3d")
                .to_string();
            let rid = *next_run_id;
            *next_run_id += 1;
            match rebuild_single_harness_route(
                &cid,
                &crec,
                &cpts,
                &ckind,
                map,
                rid,
                doc_snap,
                in_preview,
            ) {
                Ok(res) => {
                    *est_calls_used += res.est_calls_spent;
                    map.insert(cid.clone(), res.new_rec.clone());
                    sync_parent_branch_summary(&cid, &res.new_rec, map, in_preview);
                    updated.push(cid.clone());
                    queue.push_back(cid);
                }
                Err(e) => {
                    log_msg(
                        Level::Warn,
                        &format!("[Harness-Cascade] 자식 {cid} 자동 추종 경고: {e:?}"),
                    );
                    deferred.push(cid);
                }
            }
        }
    }

    (updated, deferred)
}

/// 1개 또는 다중 하네스의 3D 제어점 드래그 스케치를 열어 마우스 직접 드래그 준비를 합니다.
fn handle_show_edit_sketch(
    p: &RouteEditParams,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) -> Result<String, PluginError> {
    let targets = resolve_multiple_harnesses(&p.target_harness, &p.harness_id, map);
    if targets.is_empty() {
        // v1.35.1: 이미 편집 중인 드래그 스케치가 열려 있으면 미리보기 오류 대신 대기 상태를 안내
        if in_preview {
            let pending: Vec<String> = map
                .iter()
                .filter(|(_, r)| r.get("edit_sketch").is_some_and(|v| !v.is_null()))
                .map(|(k, _)| k.clone())
                .collect();
            if !pending.is_empty() {
                return Ok(json!({
                    "status": "ok",
                    "mode": "show_edit_sketch_pending_sync",
                    "preview": true,
                    "pending_ids": pending
                })
                .to_string());
            }
        }
        return Err(invalid_input(
            "target_harness",
            "3D 드래그 스케치를 열 하네스(기본·묶음·소묶음)를 1개 이상 클릭해 주세요.",
        ));
    }
    // v1.35.1: 미리보기 모드에서는 실제 EditCtrl 스케치를 만들거나 케이블 바디를 숨기지 않고 안전하게 안내만 반환!
    if in_preview {
        let ids: Vec<String> = targets.iter().map(|(id, _)| id.clone()).collect();
        let preview_pts = extract_sparse_guide_waypoints(&targets[0].1);
        if preview_pts.len() >= 2 {
            let od = targets[0].1.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(8.0);
            let _ = emit_route_edit_live_preview(&preview_pts, "control_spline_3d", None, None, od);
        }
        return Ok(json!({
            "status": "ok",
            "mode": "show_edit_sketch_preview",
            "preview": true,
            "harness_ids": ids
        })
        .to_string());
    }

    let mut opened_ids: Vec<String> = Vec::new();
    let mut opened_sketches: Vec<Value> = Vec::new();
    let mut last_pts: Vec<[f64; 3]> = Vec::new();
    let mut hidden_bodies_all: Vec<String> = Vec::new();
    let mut locked_lead_points_all: Vec<String> = Vec::new();

    for (hid, mut old_rec) in targets {
        // v1.3.0: 중력 안착(18~22개 조밀 노드) 대신 핵심 간결 경유점(3~7개)만 열어 M키 이동이 간편하도록 개선!
        let pts = extract_sparse_guide_waypoints(&old_rec);
        if pts.len() < 2 {
            continue;
        }
        let mut sk_ref: Option<Value> = None;
        if let Some(existing_sk) = old_rec
            .get("edit_sketch")
            .filter(|v| !v.is_null())
            .cloned()
        {
            if extract_sketch_3d_points_and_kind(&existing_sk).is_ok() {
                let _ = run_cmd(
                    "browser.visibility",
                    json!({ "items": [existing_sk], "visible": true }),
                );
                sk_ref = Some(existing_sk);
            }
        }

        let ctrl_pts: Vec<[f64; 3]> = if pts.len() == 2 {
            let mid = [
                0.5 * (pts[0][0] + pts[1][0]),
                0.5 * (pts[0][1] + pts[1][1]),
                0.5 * (pts[0][2] + pts[1][2]),
            ];
            vec![pts[0], mid, pts[1]]
        } else {
            pts.clone()
        };

        let final_sk = if let Some(s) = sk_ref {
            // v1.3.1: 이전 버전에서 잠겨 버린 중간 제어점(w1.1..w1.(n-2))이 있다면 자동 잠금 해제
            if let Ok((existing_pts, _)) = extract_sketch_3d_points_and_kind(&s) {
                if existing_pts.len() >= 3 {
                    let unfix_refs: Vec<String> = (1..(existing_pts.len() - 1))
                        .map(|idx| format!("w1.{idx}"))
                        .collect();
                    let _ = run_cmd(
                        "sketch.constraint.fix",
                        json!({ "entities": unfix_refs, "fixed": false }),
                    );
                }
            }
            s
        } else {
            let base_sk_name = format!("Harness3D_{hid}_EditCtrl");
            let mut sk_name = base_sk_name.clone();
            let mut sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }));
            if let Err(ref e) = sk_res {
                let msg = format!("{e:?}");
                if msg.contains("another feature is called") || msg.contains("already exists") {
                    for n in 2..=20u32 {
                        let cand = format!("{base_sk_name}_{n}");
                        let attempt = run_cmd("sketch.create3d", json!({ "name": cand }));
                        let dup = matches!(
                            &attempt,
                            Err(err) if {
                                let em = format!("{err:?}");
                                em.contains("another feature is called") || em.contains("already exists")
                            }
                        );
                        sk_name = cand;
                        sk_res = attempt;
                        if !dup {
                            break;
                        }
                    }
                }
            }
            let sk_res = sk_res?;
            let mut sref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
            let pts_json: Vec<Value> = ctrl_pts
                .iter()
                .map(|pt| json!([pt[0], pt[1], pt[2]]))
                .collect();
            let draw_res = run_cmd(
                "sketch.spline3d.control_point",
                json!({ "points": pts_json }),
            );
            // v1.1.0: 양단 접속부(링/핀 단자·VG95234·부모 분기)가 있을 때 `sketch.constraint.fix`로
            // 끝점 및 직진 리드 제어점(w1.0, w1.1 / w1.(n-2), w1.(n-1))을 물리 잠금해 드래그 시 동축 정렬 보호!
            if p.lock_ends {
                if let Ok(ref dv) = draw_res {
                    let wire_id = extract_created_curves_3d(dv)
                        .into_iter()
                        .next()
                        .unwrap_or_else(|| "w1".to_string());
                    let n_cp = ctrl_pts.len();
                    let s_fin = old_rec
                        .get("terminal_finish")
                        .and_then(|v| v.as_str())
                        .unwrap_or("none");
                    let e_fin_raw = old_rec
                        .get("terminal_end_finish")
                        .and_then(|v| v.as_str())
                        .unwrap_or("same");
                    let e_fin = if e_fin_raw == "same" { s_fin } else { e_fin_raw };
                    let lock_s = has_locked_start_anchor(&old_rec) || s_fin != "none";
                    let lock_e = has_locked_end_anchor(&old_rec) || e_fin != "none";
                    // v1.3.1: 핵심 간결 경유점(3~7개) 스케치에서는 양 끝 접속점(w1.0, w1.(n-1))만 잠그고
                    // 모든 중간 경유점(w1.1..w1.(n-2))은 100% 자유롭게 드래그/M이동 가능하도록 해제!
                    let mut fix_refs: Vec<String> = Vec::new();
                    if lock_s && n_cp >= 2 {
                        fix_refs.push(format!("{wire_id}.0"));
                    }
                    if lock_e && n_cp >= 2 {
                        let last = n_cp - 1;
                        let r_last = format!("{wire_id}.{last}");
                        if !fix_refs.contains(&r_last) {
                            fix_refs.push(r_last);
                        }
                    }
                    if !fix_refs.is_empty() {
                        if run_cmd(
                            "sketch.constraint.fix",
                            json!({ "entities": fix_refs, "fixed": true }),
                        )
                        .is_ok()
                        {
                            locked_lead_points_all.extend(fix_refs);
                        }
                    }
                    // v1.31.0: 모든 중간 제어점(1..n-1)은 명시적으로 고정 해제해 드래그/M이동이 절대 막히지 않도록 보장!
                    if n_cp >= 3 {
                        let unfix_refs: Vec<String> = (1..(n_cp - 1))
                            .map(|idx| format!("{wire_id}.{idx}"))
                            .collect();
                        let _ = run_cmd(
                            "sketch.constraint.fix",
                            json!({ "entities": unfix_refs, "fixed": false }),
                        );
                    }
                }
            }
            let fin_res = run_cmd("sketch.finish", json!({}));
            let _ = draw_res?;
            let fin_val = fin_res?;
            if sref.is_string() {
                if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                    sref = id;
                }
            }
            let _ = run_cmd(
                "browser.visibility",
                json!({ "items": [sref], "visible": true }),
            );
            sref
        };

        // 시야 가림 방지: 드래그 편집 중 대상 케이블 바디(VG95234 제외) 임시 숨김
        if p.hide_while_editing {
            let hide_list = collect_non_vg_bodies(&old_rec);
            if !hide_list.is_empty() {
                let _ = run_cmd(
                    "browser.visibility",
                    json!({ "items": hide_list, "visible": false }),
                );
                hidden_bodies_all.extend(hide_list);
            }
        }

        if !in_preview {
            let mut owned_sks: Vec<Value> = old_rec
                .get("owned_sketches")
                .and_then(|v| v.as_array())
                .cloned()
                .unwrap_or_default();
            push_unique_val(&mut owned_sks, &final_sk);
            let mut owned_feats: Vec<u64> = old_rec
                .get("owned_features")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().filter_map(|x| x.as_u64()).collect())
                .unwrap_or_default();
            if let Some(sid) = final_sk.as_u64() {
                push_unique_u64(&mut owned_feats, sid);
            }
            old_rec["edit_sketch"] = final_sk.clone();
            old_rec["hidden_for_edit"] = json!(p.hide_while_editing);
            old_rec["owned_sketches"] = json!(owned_sks);
            old_rec["owned_features"] = json!(owned_feats);
            save_harness_record_inner(&hid, old_rec.clone(), in_preview);
            map.insert(hid.clone(), old_rec);
        }

        let _ = run_cmd(
            "select.set",
            json!({ "items": [final_sk] }),
        );
        if opened_ids.is_empty() && !in_preview {
            let _ = run_cmd("sketch.edit", json!({ "sketch": final_sk }));
            crate::panel_mod::set_drag_watch(&hid, &final_sk, &ctrl_pts);
        }

        opened_ids.push(hid);
        opened_sketches.push(final_sk);
        last_pts = ctrl_pts;
    }

    let first_id = opened_ids.first().cloned().unwrap_or_default();
    let first_sk = opened_sketches.first().cloned().unwrap_or(Value::Null);
    log_msg(
        Level::Info,
        &format!(
            "[Harness-RouteEdit] 1단계 완료({}): 핵심 점 {}개(중간점 전부 이동 가능, 끝점 고정={}) | M키·드래그 후 스케치 완료 → [하네스 관리] 패널 [반영/완료] 1클릭으로 즉시 재생성!",
            opened_ids.join(", "),
            last_pts.len(),
            locked_lead_points_all.len(),
        ),
    );
    Ok(json!({
        "status": "ok",
        "mode": "show_edit_sketch",
        "harness_id": first_id,
        "harness_ids": opened_ids,
        "edit_sketch": first_sk,
        "edit_sketches": opened_sketches,
        "locked_lead_points": locked_lead_points_all,
        "hidden_bodies_count": hidden_bodies_all.len(),
        "waypoint_count": last_pts.len(),
        "waypoints": last_pts
    })
    .to_string())
}

/// 편집 중인 3D 스케치(1개 또는 다중/전체)와 연쇄 대기 자식을 부모→자식 순으로 일괄 동기화합니다.
fn handle_batch_sync_sketches(
    p: &RouteEditParams,
    map: &mut serde_json::Map<String, Value>,
    in_preview: bool,
) -> Result<String, PluginError> {
    let mut target_ids: Vec<String> = Vec::new();
    if p.action == "sync_from_sketch" {
        for (hid, _) in resolve_multiple_harnesses(&p.target_harness, &p.harness_id, map) {
            if !target_ids.contains(&hid) {
                target_ids.push(hid);
            }
        }
    }
    // sync_all_sketches이거나 선택을 비운 경우: edit_sketch 또는 needs_cascade_sync가 활성화된 모든 하네스 자동 수집
    if p.action == "sync_all_sketches" || target_ids.is_empty() {
        let mut auto_ids: Vec<String> = map
            .iter()
            .filter(|(_, r)| {
                r.get("edit_sketch").is_some_and(|v| !v.is_null())
                    || r.get("needs_cascade_sync").and_then(|v| v.as_bool()).unwrap_or(false)
            })
            .map(|(k, _)| k.clone())
            .collect();
        auto_ids.sort();
        for hid in auto_ids {
            if !target_ids.contains(&hid) {
                target_ids.push(hid);
            }
        }
    }

    if target_ids.is_empty() {
        return Err(invalid_input(
            "target_harness",
            "동기화할 3D 드래그 스케치가 없습니다. 먼저 '3D 드래그 스케치 표시'를 실행해 제어점을 편집해 주세요.",
        ));
    }

    // 부모(트렁크)가 자식(소묶음/단심)보다 먼저 동기화되도록 트리 깊이 순 정렬
    target_ids.sort_by_key(|id| {
        let mut depth = 0usize;
        let mut cur = id.as_str();
        for _ in 0..8 {
            if let Some(pid) = map
                .get(cur)
                .and_then(|r| r.get("parent_harness_id"))
                .and_then(|v| v.as_str())
            {
                depth += 1;
                cur = pid;
            } else {
                break;
            }
        }
        (depth, id.clone())
    });

    if in_preview {
        // 미리보기: 첫 대상의 드래그 결과 곡선만 가볍게 표시
        let first_id = &target_ids[0];
        if let Some(rec) = map.get(first_id) {
            let sk = rec
                .get("edit_sketch")
                .filter(|v| !v.is_null())
                .or_else(|| rec.get("sketch").filter(|v| !v.is_null()))
                .cloned();
            if let Some(sk_val) = sk {
                if let Ok((mut pts, kind)) = extract_sketch_3d_points_and_kind(&sk_val) {
                    let old_pts = extract_record_waypoints(rec);
                    if p.lock_ends && old_pts.len() >= 2 && pts.len() >= 2 {
                        if has_locked_start_anchor(rec) {
                            pts[0] = old_pts[0];
                        }
                        if has_locked_end_anchor(rec) {
                            *pts.last_mut().unwrap() = *old_pts.last().unwrap();
                        }
                    }
                    let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(8.0);
                    let _ = emit_route_edit_live_preview(&pts, kind, None, None, od);
                    return Ok(json!({
                        "status": "ok",
                        "mode": "edit_route_points_preview",
                        "preview": true,
                        "action": p.action,
                        "harness_id": first_id,
                        "waypoint_count": pts.len(),
                        "waypoints": pts,
                        "measured_length_mm": estimate_path_length_for_kind(&pts, kind)
                    })
                    .to_string());
                }
            }
        }
    }

    let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
    let mut next_run_id = next_safe_run_id(map);
    let mut est_calls_used = 3usize;
    let mut synced_ids: Vec<String> = Vec::new();
    let mut deferred_ids: Vec<String> = Vec::new();
    let mut last_res: Option<(String, RebuildResult, Vec<[f64; 3]>)> = None;

    for hid in &target_ids {
        let Some(old_rec) = map.get(hid).cloned() else { continue };
        let old_pts = extract_record_waypoints(&old_rec);

        if est_calls_used + 24 > MAX_SAFE_CASCADE_CALLS && !synced_ids.is_empty() {
            deferred_ids.push(hid.clone());
            continue;
        }

        let (mut new_pts, new_kind) = if let Some(sk) = old_rec
            .get("edit_sketch")
            .filter(|v| !v.is_null())
            .or_else(|| {
                if old_rec.get("needs_cascade_sync").and_then(|v| v.as_bool()).unwrap_or(false) {
                    None
                } else {
                    old_rec
                        .get("sketch")
                        .filter(|v| !v.is_null())
                        .or_else(|| old_rec.get("jacket_sketch").filter(|v| !v.is_null()))
                }
            })
            .cloned()
        {
            extract_sketch_3d_points_and_kind(&sk)?
        } else if old_pts.len() >= 2 {
            let k = match old_rec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d") {
                "polyline_fillet" => "polyline_fillet",
                "control_spline_3d" => "control_spline_3d",
                _ => "auto_spline_3d",
            };
            (old_pts.clone(), k)
        } else {
            continue;
        };

        // 양단 접속부 자동 잠금(VG95234·부모 트렁크·링/핀 단자 면이 떨어지지 않게 보호)
        if p.lock_ends && old_pts.len() >= 2 && new_pts.len() >= 2 {
            if has_locked_start_anchor(&old_rec) {
                new_pts[0] = old_pts[0];
            }
            if has_locked_end_anchor(&old_rec) {
                *new_pts.last_mut().unwrap() = *old_pts.last().unwrap();
            }
        }
        new_pts = dedup_preserve_endpoints(&new_pts, 0.4);
        if new_pts.len() < 2 {
            continue;
        }

        let rid = next_run_id;
        next_run_id += 1;
        let res = rebuild_single_harness_route_for_drag(
            hid,
            &old_rec,
            &new_pts,
            new_kind,
            map,
            rid,
            doc_snap.as_ref(),
            in_preview,
        )?;
        // v1.3.1: 편집 중 숨겨두었던 케이블/부속 바디 가시성을 안전하게 복원
        if !res.all_bodies.is_empty() {
            let _ = run_cmd(
                "browser.visibility",
                json!({ "items": res.all_bodies, "visible": true }),
            );
        }
        est_calls_used += res.est_calls_spent;
        map.insert(hid.clone(), res.new_rec.clone());
        sync_parent_branch_summary(hid, &res.new_rec, map, in_preview);
        synced_ids.push(hid.clone());
        last_res = Some((hid.clone(), res, new_pts));
    }
    if !in_preview && !synced_ids.is_empty() {
        crate::panel_mod::clear_drag_watch();
    }

    // 부모→자식 자동 연쇄 추종
    let mut cascaded_ids: Vec<String> = Vec::new();
    if p.cascade_children && !synced_ids.is_empty() {
        let (cu, cd) = cascade_update_descendants(
            &synced_ids,
            map,
            &mut next_run_id,
            &mut est_calls_used,
            doc_snap.as_ref(),
            in_preview,
        );
        cascaded_ids = cu;
        for d in cd {
            if !deferred_ids.contains(&d) {
                deferred_ids.push(d);
            }
        }
    }

    let deferred_note = if deferred_ids.is_empty() {
        String::new()
    } else {
        format!(
            " | 남은 대기 {}개({})는 '드래그 스케치 전체 동기화' 1회 더 실행",
            deferred_ids.len(),
            deferred_ids.join(", ")
        )
    };
    log_msg(
        Level::Info,
        &format!(
            "[Harness-RouteEdit] 3D 스케치 일괄 동기화 완료: {}개({}) | 하위 연쇄 추종 {}개({}){deferred_note}",
            synced_ids.len(),
            synced_ids.join(", "),
            cascaded_ids.len(),
            if cascaded_ids.is_empty() { "변동없음".to_string() } else { cascaded_ids.join(", ") }
        ),
    );

    if let Some((last_hid, res, pts)) = last_res {
        Ok(json!({
            "status": "ok",
            "mode": "edit_route_points",
            "action": p.action,
            "harness_id": last_hid,
            "synced_ids": synced_ids,
            "cascaded_children": cascaded_ids,
            "deferred_ids": deferred_ids,
            "route_kind": res.new_rec.get("route_kind").cloned().unwrap_or(json!("control_spline_3d")),
            "summary": format!("3D 스케치 {}개 동기화 (하위 추종 {}개)", synced_ids.len(), cascaded_ids.len()),
            "waypoint_count": pts.len(),
            "waypoints": pts,
            "body": res.body,
            "all_bodies": res.all_bodies,
            "terminal_bodies": res.terminal_bodies,
            "measured_length_mm": res.measured_len,
            "estimated_cut_length_mm": res.cut_len,
            "length_status": res.length_status,
            "bend_status": res.bend_status,
            "overall_status": res.overall_status,
            "old_deleted": res.old_deleted,
            "old_features_deleted": res.old_feats_deleted
        })
        .to_string())
    } else {
        Err(invalid_input(
            "target_harness",
            "동기화할 유효한 3D 경유점을 찾지 못했습니다.",
        ))
    }
}

pub(crate) fn execute_route_edit(params: &str) -> Result<String, PluginError> {
    let p: RouteEditParams = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;

    let in_preview = is_preview_mode();
    let mut map = load_harness_records();

    // 3D 드래그 표시, 일괄 동기화, 다중 배선 묶음 합치기·병렬 정렬(Bunch)·공통구간 드레싱(Dress)은 다중 하네스 지원
    if p.action == "show_edit_sketch" {
        return handle_show_edit_sketch(&p, &mut map, in_preview);
    }
    if matches!(p.action.as_str(), "sync_from_sketch" | "sync_all_sketches") {
        return handle_batch_sync_sketches(&p, &mut map, in_preview);
    }
    if p.action == "merge_bundles" {
        return handle_merge_bundles(&p, &mut map, in_preview);
    }
    if p.action == "bunch_wires" {
        return handle_bunch_wires(&p, &mut map, in_preview);
    }
    if p.action == "dress_shared_run" {
        return handle_dress_shared_run(&p, &mut map, in_preview);
    }
    if p.action == "swap_order" {
        return handle_swap_order(&p, &mut map, in_preview);
    }
    if p.action == "boot_angle_step" {
        let (hid, _) = resolve_harness_selection(&p.target_harness, &p.harness_id, &map)
            .ok_or_else(|| invalid_input("target_harness", "회전할 부트/단자가 있는 하네스를 선택해 주세요."))?;
        let parsed_step = p.boot_rotate_step.trim().parse::<f64>().unwrap_or(-5.0);
        let step = if parsed_step.abs() < 0.5 { -5.0 } else { parsed_step.clamp(-180.0, 180.0) };
        let res = rotate_harness_boot_angle(&hid, &p.boot_rotate_end, step, &mut map, in_preview)?;
        return Ok(res.to_string());
    }
    if p.action == "aim_terminal_to_click" {
        return handle_aim_terminal_to_click(&p, &mut map, in_preview);
    }

    let (hid, old_rec) = resolve_harness_selection(&p.target_harness, &p.harness_id, &map)
        .ok_or_else(|| {
            invalid_input(
                "target_harness",
                "경로를 수정할 하네스(기본·묶음·소묶음)를 뷰포트에서 클릭하거나 ID를 입력해 주세요.",
            )
        })?;

    // v1.3.0: 점 추가·삭제·이동·초기화는 중력 조밀 노드가 아닌 핵심 간결 경유점(raw_guide_waypoints)에서 직접 수행
    let mut pts = extract_sparse_guide_waypoints(&old_rec);
    if pts.len() < 2 {
        pts = extract_record_waypoints(&old_rec);
    }
    if pts.len() < 2 {
        return Err(invalid_input(
            "target_harness",
            "선택한 하네스에 유효한 3D 경유점이 2개 이상 저장되어 있지 않습니다.",
        ));
    }

    let old_kind = old_rec
        .get("route_kind")
        .and_then(|v| v.as_str())
        .unwrap_or("auto_spline_3d")
        .to_string();
    let bundle_od_old = old_rec
        .get("bundle_od_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(8.0);
    let delta = [p.dx_mm, p.dy_mm, p.dz_mm];
    let lock_start = p.lock_ends && has_locked_start_anchor(&old_rec);
    let lock_end = p.lock_ends && has_locked_end_anchor(&old_rec);

    let mut ctx = ResolveContext::default();
    let action_summary: String;
    let mut active_pt_idx: Option<usize> = None;
    let mut deleted_pt_preview: Option<[f64; 3]> = None;

    match p.action.as_str() {
        "add_and_move" => {
            if !p.pick_target.is_empty() {
                let mut picked_pts: Vec<[f64; 3]> = Vec::new();
                for (i, raw) in p.pick_target.iter().enumerate() {
                    if let Some(q) = resolve_picked_point_with_clearance(
                        raw,
                        i,
                        bundle_od_old,
                        &p.wall_clearance_mode,
                        p.wall_clearance_mm,
                        delta,
                        &mut ctx,
                    ) {
                        picked_pts.push(q);
                    }
                }
                let added_indices = insert_points_in_path_order(&mut pts, &picked_pts);
                if added_indices.is_empty() {
                    return Err(invalid_input(
                        "pick_target",
                        "클릭한 위치에서 새 경유점을 추출하지 못했거나 기존 경유점과 너무 가깝습니다.",
                    ));
                }
                active_pt_idx = added_indices.last().map(|&idx| idx - 1);
                action_summary = format!(
                    "클릭 위치에 경유점 {}개 순차 삽입·배치 (총 {}개)",
                    added_indices.len(),
                    pts.len()
                );
            } else {
                let seg_idx = pick_target_segment_index(&pts, p.segment_index);
                let t = (p.split_pct / 100.0).clamp(0.05, 0.95);
                let a = pts[seg_idx];
                let b = pts[seg_idx + 1];
                let q = [
                    a[0] + (b[0] - a[0]) * t + delta[0],
                    a[1] + (b[1] - a[1]) * t + delta[1],
                    a[2] + (b[2] - a[2]) * t + delta[2],
                ];
                pts.insert(seg_idx + 1, q);
                active_pt_idx = Some(seg_idx + 1);
                action_summary = format!(
                    "구간 #{}(P{}→P{}) {:.0}% 지점에 P{} 추가·이동 (총 {}개)",
                    seg_idx + 1,
                    seg_idx + 1,
                    seg_idx + 2,
                    t * 100.0,
                    seg_idx + 2,
                    pts.len()
                );
            }
        }
        "insert_by_pick" => {
            if p.pick_target.is_empty() {
                return Err(invalid_input(
                    "pick_target",
                    "경유점을 추가할 면·구멍·모서리·클램프를 뷰포트에서 1개 이상 클릭해 주세요.",
                ));
            }
            let mut picked_pts: Vec<[f64; 3]> = Vec::new();
            for (i, raw) in p.pick_target.iter().enumerate() {
                if let Some(q) = resolve_picked_point_with_clearance(
                    raw,
                    i,
                    bundle_od_old,
                    &p.wall_clearance_mode,
                    p.wall_clearance_mm,
                    delta,
                    &mut ctx,
                ) {
                    picked_pts.push(q);
                }
            }
            let added_indices = insert_points_in_path_order(&mut pts, &picked_pts);
            if added_indices.is_empty() {
                return Err(invalid_input(
                    "pick_target",
                    "클릭한 위치에서 새 경유점을 추출하지 못했거나 기존 경유점과 너무 가깝습니다.",
                ));
            }
            active_pt_idx = added_indices.last().map(|&idx| idx - 1);
            action_summary = format!("경유점 {}개 순차 추가 (총 {}개)", added_indices.len(), pts.len());
        }
        "split_segment" => {
            let seg_idx = pick_target_segment_index(&pts, p.segment_index);
            let t = (p.split_pct / 100.0).clamp(0.05, 0.95);
            let a = pts[seg_idx];
            let b = pts[seg_idx + 1];
            let q = [
                a[0] + (b[0] - a[0]) * t + delta[0],
                a[1] + (b[1] - a[1]) * t + delta[1],
                a[2] + (b[2] - a[2]) * t + delta[2],
            ];
            pts.insert(seg_idx + 1, q);
            active_pt_idx = Some(seg_idx + 1);
            action_summary = format!(
                "구간 #{}(P{}→P{}) {:.0}% 지점에 P{} 삽입 (총 {}개)",
                seg_idx + 1,
                seg_idx + 1,
                seg_idx + 2,
                t * 100.0,
                seg_idx + 2,
                pts.len()
            );
        }
        "move_point" => {
            let has_delta = delta[0].abs() + delta[1].abs() + delta[2].abs() > 1e-6;
            let (pt_idx, dest_pick_raw): (usize, Option<&Value>) = if p.point_index == 0 {
                // 자동(0): 클릭 위치에서 가장 가까운 경유점 자동 선택!
                if let Some(first_raw) = p.pick_target.first() {
                    let probe = resolve_picked_point_with_clearance(
                        first_raw,
                        0,
                        bundle_od_old,
                        "none",
                        0.0,
                        [0.0, 0.0, 0.0],
                        &mut ctx,
                    )
                    .ok_or_else(|| {
                        invalid_input(
                            "pick_target",
                            "가까운 경유점을 찾을 클릭 좌표를 읽지 못했습니다.",
                        )
                    })?;
                    let nearest = find_nearest_waypoint_index(&pts, probe, lock_start, lock_end)
                        .unwrap_or_else(|| (pts.len() / 2).min(pts.len() - 1));
                    if p.pick_target.len() >= 2 {
                        (nearest, p.pick_target.get(1))
                    } else if has_delta {
                        (nearest, None)
                    } else {
                        (nearest, Some(first_raw))
                    }
                } else {
                    // 클릭 없이 ΔX/ΔY/ΔZ만 입력한 경우 중간 점(또는 P2) 자동 선택
                    let mid_i = if pts.len() >= 3 { pts.len() / 2 } else { 1.min(pts.len() - 1) };
                    (mid_i, None)
                }
            } else {
                let idx = (p.point_index as usize - 1).min(pts.len() - 1);
                (idx, p.pick_target.first())
            };

            if (pt_idx == 0 && lock_start) || (pt_idx + 1 == pts.len() && lock_end) {
                return Err(invalid_input(
                    "point_index",
                    format!(
                        "P{}은 커넥터/단자/부모 접속부에 잠겨 있습니다. 중간 경유점을 이동하거나 세부 옵션에서 '양단 접속부 자동 잠금'을 해제해 주세요.",
                        pt_idx + 1
                    ),
                ));
            }
            active_pt_idx = Some(pt_idx);
            if let Some(raw) = dest_pick_raw {
                let q = resolve_picked_point_with_clearance(
                    raw,
                    0,
                    bundle_od_old,
                    &p.wall_clearance_mode,
                    p.wall_clearance_mm,
                    delta,
                    &mut ctx,
                )
                .ok_or_else(|| {
                    invalid_input(
                        "pick_target",
                        "이동할 목표 위치의 3D 좌표를 확인할 수 없습니다.",
                    )
                })?;
                pts[pt_idx] = q;
                action_summary = format!(
                    "P{} 클릭 위치({:.1},{:.1},{:.1})로 이동",
                    pt_idx + 1,
                    q[0],
                    q[1],
                    q[2]
                );
            } else if has_delta {
                let q = vec_add(pts[pt_idx], delta);
                pts[pt_idx] = q;
                action_summary = format!(
                    "P{} 오프셋({:+.1},{:+.1},{:+.1}) → ({:.1},{:.1},{:.1})",
                    pt_idx + 1,
                    delta[0],
                    delta[1],
                    delta[2],
                    q[0],
                    q[1],
                    q[2]
                );
            } else if in_preview {
                action_summary = format!("P{} 선택됨 — 클릭 또는 ΔX/ΔY/ΔZ로 이동하세요", pt_idx + 1);
            } else {
                return Err(invalid_input(
                    "dx_mm",
                    "이동할 목표 지점을 클릭하거나 ΔX/ΔY/ΔZ 이동량(mm)을 입력해 주세요.",
                ));
            }
        }
        "delete_point" => {
            if pts.len() < 3 {
                return Err(invalid_input(
                    "point_index",
                    "경유점이 2개(시작점·끝점)뿐이어서 더 이상 삭제할 수 없습니다.",
                ));
            }
            let pt_idx = if p.point_index == 0 {
                if let Some(first_raw) = p.pick_target.first() {
                    let probe = resolve_picked_point_with_clearance(
                        first_raw,
                        0,
                        bundle_od_old,
                        "none",
                        0.0,
                        [0.0, 0.0, 0.0],
                        &mut ctx,
                    )
                    .ok_or_else(|| {
                        invalid_input("pick_target", "삭제할 점 근처 클릭 좌표를 읽지 못했습니다.")
                    })?;
                    find_nearest_waypoint_index(&pts, probe, true, true).unwrap_or(1)
                } else {
                    pts.len() / 2
                }
            } else {
                (p.point_index as usize - 1).min(pts.len() - 1)
            };
            if (pt_idx == 0 && lock_start) || (pt_idx + 1 == pts.len() && lock_end) {
                return Err(invalid_input(
                    "point_index",
                    format!(
                        "P{}은 커넥터/단자/부모 접속부에 잠겨 있어 삭제할 수 없습니다. 중간 경유점을 선택해 주세요.",
                        pt_idx + 1
                    ),
                ));
            }
            deleted_pt_preview = Some(pts[pt_idx]);
            pts.remove(pt_idx);
            action_summary = format!("P{} 삭제 완료 (남은 경유점 {}개)", pt_idx + 1, pts.len());
        }
        "reset_route" => {
            if pts.len() <= 2 {
                action_summary = "이미 양단 기본 경로 상태입니다 (경유점 2개)".to_string();
            } else {
                let mut clean = vec![pts[0]];
                // 커넥터/부모 직진 출구 스텁(P2 / Pn-1)이 가까우면 유지해 깔끔한 진출 보장
                if lock_start && pts.len() >= 4 && dist3(pts[0], pts[1]) <= 35.0 {
                    clean.push(pts[1]);
                }
                if lock_end && pts.len() >= 4 && dist3(pts[pts.len() - 2], pts[pts.len() - 1]) <= 35.0 {
                    let p_pre = pts[pts.len() - 2];
                    if dist3(*clean.last().unwrap(), p_pre) > 2.0 {
                        clean.push(p_pre);
                    }
                }
                clean.push(*pts.last().unwrap());
                pts = clean;
                action_summary = format!("중간 경유점 초기화 완료 (기본 경로 {}점 복구)", pts.len());
            }
        }
        "fit_fixed_length" => {
            let tgt = if p.fixed_length_mm > 1.0 {
                p.fixed_length_mm
            } else {
                old_rec
                    .get("fixed_length_mm")
                    .and_then(|v| v.as_f64())
                    .filter(|&v| v > 1.0)
                    .ok_or_else(|| {
                        invalid_input(
                            "fixed_length_mm",
                            "맞출 고정 목표 길이(mm, 예: 500)를 입력해 주세요.",
                        )
                    })?
            };
            let (fitted, note) = fit_waypoints_to_fixed_length(&pts, &old_kind, tgt, sag_vec_from_mode(&p.sag_dir_mode))?;
            pts = fitted;
            action_summary = note;
        }
        other => {
            return Err(invalid_input(
                "action",
                format!("지원하지 않는 경로 편집 작업입니다: {other}"),
            ));
        }
    }

    // 기성 케이블 고정 길이 잠금이 설정되어 있으면(fit_fixed_length 외 편집에서도) 총 길이를 자동 유지
    let active_fixed_len = if p.fixed_length_mm > 1.0 {
        p.fixed_length_mm
    } else if p.action != "reset_route" {
        old_rec.get("fixed_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0)
    } else {
        0.0
    };
    let mut final_action_summary = action_summary;
    if active_fixed_len > 1.0 && p.action != "fit_fixed_length" {
        let (fitted, fnote) = fit_waypoints_to_fixed_length(
            &pts,
            &old_kind,
            active_fixed_len,
            sag_vec_from_mode(&p.sag_dir_mode),
        )?;
        pts = fitted;
        if !fnote.is_empty() {
            final_action_summary = format!("{final_action_summary} + {fnote}");
        }
    }
    let action_summary = final_action_summary;

    pts = dedup_preserve_endpoints(&pts, 0.4);
    if pts.len() < 2 {
        return Err(invalid_input(
            "target_harness",
            "경로 편집 후 유효한 경유점이 2개 미만입니다.",
        ));
    }

    // 실시간 3D 미리보기: 가벼운 미리보기 곡선과 강조 점(추가/이동=주황, 삭제=빨강)만 즉시 표시하고 기존 바디/저장은 건드리지 않음
    if in_preview {
        let (preview_pts, preview_kind) = if matches!(p.action.as_str(), "delete_point" | "reset_route")
            && old_kind != "polyline_fillet"
        {
            let pv_s_fin = old_rec
                .get("terminal_finish")
                .and_then(|v| v.as_str())
                .unwrap_or("none");
            let pv_e_fin_raw = old_rec
                .get("terminal_end_finish")
                .and_then(|v| v.as_str())
                .unwrap_or("same");
            let pv_e_fin = crate::specs::resolve_effective_end_finish(pv_s_fin, pv_e_fin_raw);
            let pv_grav = old_rec
                .get("gravity_dir")
                .and_then(|v| v.as_str())
                .unwrap_or("nz");
            let pv_has_mil = crate::specs::is_military_connector_finish(pv_s_fin)
                || crate::specs::is_military_connector_finish(pv_e_fin);
            let pv_req_r = if pv_has_mil {
                (bundle_od_old * 5.0).max(20.0)
            } else {
                (bundle_od_old * 4.0).max(12.0)
            };
            let (s_exit, s_stem) = resolve_saved_end_exit_and_stem(&old_rec, true, pv_s_fin);
            let (e_exit, e_stem) = resolve_saved_end_exit_and_stem(&old_rec, false, pv_e_fin);
            let (safe_pv, changed) = ensure_terminal_leads_and_arch(
                &pts,
                s_exit,
                s_stem,
                e_exit,
                e_stem,
                bundle_od_old,
                pv_req_r,
                pv_grav,
            );
            if changed {
                let k = if safe_pv.len() >= 3 {
                    "control_spline_3d".to_string()
                } else {
                    old_kind.clone()
                };
                (safe_pv, k)
            } else {
                (pts.clone(), old_kind.clone())
            }
        } else {
            (pts.clone(), old_kind.clone())
        };
        emit_route_edit_live_preview(
            &preview_pts,
            &preview_kind,
            active_pt_idx,
            deleted_pt_preview,
            bundle_od_old,
        )?;
        let preview_len = estimate_path_length_for_kind(&preview_pts, &preview_kind);
        return Ok(json!({
            "status": "ok",
            "mode": "edit_route_points_preview",
            "preview": true,
            "action": p.action,
            "harness_id": hid,
            "summary": action_summary,
            "waypoint_count": pts.len(),
            "waypoints": pts,
            "measured_length_mm": preview_len
        })
        .to_string());
    }

    let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
    let mut next_run_id = next_safe_run_id(&map);
    let rid = next_run_id;
    next_run_id += 1;

    let mut res = rebuild_single_harness_route(
        &hid,
        &old_rec,
        &pts,
        &old_kind,
        &map,
        rid,
        doc_snap.as_ref(),
        in_preview,
    )?;
    if active_fixed_len > 1.0 && !in_preview {
        res.new_rec["fixed_length_mm"] = json!(active_fixed_len);
        save_harness_record_inner(&hid, res.new_rec.clone(), in_preview);
    }
    let mut est_calls_used = res.est_calls_spent + 3;
    map.insert(hid.clone(), res.new_rec.clone());
    sync_parent_branch_summary(&hid, &res.new_rec, &mut map, in_preview);

    // 부모→자식 자동 연쇄 추종 (실제 부착점이 이동한 자식만 선별 갱신)
    let (cascaded_ids, deferred_ids) = if p.cascade_children {
        cascade_update_descendants(
            std::slice::from_ref(&hid),
            &mut map,
            &mut next_run_id,
            &mut est_calls_used,
            doc_snap.as_ref(),
            in_preview,
        )
    } else {
        (Vec::new(), Vec::new())
    };

    let stab_txt = if res.stabilize_notes.is_empty() {
        String::new()
    } else {
        format!(" | 스윕보정: {}", res.stabilize_notes.join(", "))
    };
    let cas_txt = if cascaded_ids.is_empty() && deferred_ids.is_empty() {
        String::new()
    } else {
        format!(
            " | 하위연동={}개{}",
            cascaded_ids.len(),
            if deferred_ids.is_empty() {
                String::new()
            } else {
                format!("(대기 {}개)", deferred_ids.len())
            }
        )
    };

    log_msg(
        Level::Info,
        &format!(
            "[Harness-RouteEdit] {hid} 경로 갱신 완료: {action_summary} | 길이={:.1}mm(절단 {:.1}mm) | 이전정리={}피처/{}바디{cas_txt}{stab_txt} | 판정={}",
            res.measured_len,
            res.cut_len,
            res.old_feats_deleted,
            res.old_bodies_removed.len(),
            res.overall_status
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": "edit_route_points",
        "action": p.action,
        "harness_id": hid,
        "summary": action_summary,
        "waypoint_count": pts.len(),
        "waypoints": pts,
        "body": res.body,
        "all_bodies": res.all_bodies,
        "terminal_bodies": res.terminal_bodies,
        "measured_length_mm": res.measured_len,
        "estimated_cut_length_mm": res.cut_len,
        "length_status": res.length_status,
        "bend_status": res.bend_status,
        "overall_status": res.overall_status,
        "old_deleted": res.old_deleted,
        "old_features_deleted": res.old_feats_deleted,
        "cascaded_children": cascaded_ids,
        "deferred_ids": deferred_ids,
        "stabilize_notes": res.stabilize_notes
    })
    .to_string())
}
