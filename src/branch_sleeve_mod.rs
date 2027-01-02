//! 보호 피복/마커 슬리브(`add-sleeve-cover`), 기존 배선 이어서 연결·심선 인출·소묶음 연장·Y/T-분기(`branch-harness`),
//! VG95234 포트 간 원클릭 배선(`route-between-ports`) 모듈 (v0.8.0)

use serde::Deserialize;
use serde_json::{json, Value};

use crate::harness_mod::{
    attach_collar_on_frame_tracked, attach_collar_on_frame_tracked_ex,
    build_nonstripped_cable_with_terminals, build_stripped_from_points,
    dedup_preserve_endpoints, dist3, estimate_spline3d_length, extract_created_curves_3d,
    extract_scalar_sketch_ref, group_harness_bodies, group_harness_timeline,
    hide_sketches_in_browser, invalid_input, is_preview_mode, load_harness_records, log_msg,
    mm_expr, next_harness_run_id, parse_vec3, push_unique_u64, push_unique_val,
    resolve_eff_strip_lens, resolve_end_termination_mount, resolve_harness_selection,
    resolve_waypoint, run_cmd, sanitize_dialog_text, save_harness_record_checked,
    save_harness_record_inner, value_to_label,
    vec_add, vec_dot, vec_len, vec_norm, vec_scale, vec_sub, ResolveContext, ResolvedWaypoint,
};
use crate::host::{Level, PluginError};
use crate::specs::{
    estimate_area_sq, evaluate_feasibility, find_wire_resolved, is_vg95234_finish,
};
use crate::strip_engine::{
    compute_bishop_frames, compute_min_curvature_radius, eval_curve_frame, pack_core_offsets,
    resolve_strip_specs, sample_centerline, sample_centerline_for_kind, sample_subcurve_points,
    TerminalOptions, CORE_PALETTE,
};

// ============================================================================
// 1. 보호 피복 / 열수축 튜브 / 편조 슬리브 / 마커 튜브 (`add-sleeve-cover`)
// ============================================================================

#[derive(Debug, Deserialize)]
struct AddSleeveParams {
    #[serde(default = "default_sleeve_action")]
    action: String,
    #[serde(default)]
    target_harness: Vec<Value>,
    #[serde(default)]
    harness_id: String,
    /// 동적 드롭다운 대상 피복 선택값 (예: "1", "2" — 빈 값이면 sleeve_index/클릭/최근 순서 사용)
    #[serde(default)]
    sleeve_target: String,
    /// 수정/삭제 대상 피복 번호 (0=자동: 뷰포트 클릭 피복 우선, 미일치 시 가장 최근 피복)
    #[serde(default)]
    sleeve_index: u32,
    #[serde(default = "default_sleeve_kind")]
    sleeve_kind: String,
    #[serde(default = "default_start_pct")]
    start_pct: f64,
    #[serde(default = "default_end_pct")]
    end_pct: f64,
    #[serde(default = "default_sleeve_wall")]
    wall_thickness_mm: f64,
    /// 파이프형 피복(열수축/편조/주름관/테이프/마커) 적용 시 케이블타이 동시 생성 여부 (기본 false)
    #[serde(default)]
    include_ties_on_sleeve: bool,
    /// 중력 안착(gravity_flush) 하네스에 주름관·두꺼운 피복 적용 시 바닥 파고듦 방지를 위해 자동 상승 보정 (기본 true)
    #[serde(default = "default_true_sleeve")]
    auto_adjust_floor_height: bool,
    /// 주름관·두꺼운 피복 적용 시 피복 외경 기준 최소 굽힘반경(4.0×OD / 3.5×OD)을 계산·경고하고 DRC에 반영 (기본 true)
    #[serde(default = "default_true_sleeve")]
    apply_sleeve_bend_radius: bool,
    /// 주름관·피복 최소 곡률반경 수동 입력 (mm, 0=자동 4.0×OD / 3.5×OD, 5~500mm 직접 입력)
    #[serde(default)]
    sleeve_bend_radius_mm: f64,
    /// 타이/스팟테이프 배치 방식: "pitch"(간격 자동) | "count"(개수 직접 지정)
    #[serde(default = "default_tie_layout")]
    tie_layout_mode: String,
    #[serde(default)]
    add_ties_pitch_mm: f64,
    /// 배치 방식이 "count"일 때 생성할 개수 (1~50)
    #[serde(default)]
    tie_count: u32,
    /// 타이/스팟테이프 폭(mm, 0=자동: 타이 4.5 / 테이프 15.0)
    #[serde(default)]
    tie_width_mm: f64,
    /// 타이/스팟테이프 두께(mm, 0=자동: 타이 1.6 / 테이프 0.8)
    #[serde(default)]
    tie_thickness_mm: f64,
    /// 케이블타이 잠금 헤드 블록 + 꼬리 팁 3D 디테일 생성 여부
    #[serde(default = "default_true_sleeve")]
    add_tie_head: bool,
    /// 케이블타이 잠금 헤드 회전각(°)
    #[serde(default)]
    tie_head_angle_deg: f64,
    /// 주름관 규격: "auto" | "col_7".."col_15" | "ks_16".."ks_42" | "manual"
    #[serde(default = "default_auto")]
    corrugated_spec: String,
    /// 주름관 외경 수동입력 (mm, corrugated_spec == "manual"일 때 사용, 0=자동)
    #[serde(default)]
    corrugated_od_mm: f64,
    /// 주름관 피치 수동입력 (mm, 0=규격 기본 피치)
    #[serde(default)]
    corrugated_pitch_mm: f64,
    #[serde(default = "default_auto")]
    sleeve_color: String,
    #[serde(default)]
    hide_helper_sketches: bool,
}

#[derive(Debug, Clone, Copy)]
struct CorrugatedSpecDef {
    id: &'static str,
    label: &'static str,
    inner_mm: f64,
    outer_mm: f64,
    pitch_mm: f64,
}

/// 소형 콜게이트 튜브(Ø7~15) + KS C 8454 CD/PF 가요전선관(16~42) 표준 치수 테이블
const CORRUGATED_SPECS: &[CorrugatedSpecDef] = &[
    CorrugatedSpecDef { id: "col_7",  label: "콜게이트 Ø7",         inner_mm: 7.3,  outer_mm: 10.7, pitch_mm: 2.5 },
    CorrugatedSpecDef { id: "col_10", label: "콜게이트 Ø10",        inner_mm: 10.7, outer_mm: 14.1, pitch_mm: 2.7 },
    CorrugatedSpecDef { id: "col_13", label: "콜게이트 Ø13",        inner_mm: 13.2, outer_mm: 17.5, pitch_mm: 3.5 },
    CorrugatedSpecDef { id: "col_15", label: "콜게이트 Ø15",        inner_mm: 15.3, outer_mm: 19.5, pitch_mm: 3.8 },
    CorrugatedSpecDef { id: "ks_16",  label: "KS C 8454 CD/PF 16", inner_mm: 15.2, outer_mm: 21.0, pitch_mm: 4.2 },
    CorrugatedSpecDef { id: "ks_22",  label: "KS C 8454 CD/PF 22", inner_mm: 20.9, outer_mm: 27.5, pitch_mm: 4.8 },
    CorrugatedSpecDef { id: "ks_28",  label: "KS C 8454 CD/PF 28", inner_mm: 26.7, outer_mm: 34.0, pitch_mm: 5.2 },
    CorrugatedSpecDef { id: "ks_36",  label: "KS C 8454 CD/PF 36", inner_mm: 36.0, outer_mm: 42.0, pitch_mm: 5.6 },
    CorrugatedSpecDef { id: "ks_42",  label: "KS C 8454 CD/PF 42", inner_mm: 42.0, outer_mm: 48.0, pitch_mm: 6.0 },
];

/// (spec_label, effective_spec_id, outer_od_mm, valley_od_mm, wall_mm, pitch_mm, fit_warn_opt)
pub(crate) fn resolve_corrugated_dims(
    spec_id: &str,
    manual_od_mm: f64,
    manual_pitch_mm: f64,
    bundle_od_mm: f64,
    wall_hint_mm: f64,
) -> (String, String, f64, f64, f64, f64, Option<String>) {
    let min_clear_id = bundle_od_mm + 1.6;
    let wall_fallback = wall_hint_mm.clamp(0.4, 6.0);
    let mut warn: Option<String> = None;

    let (label, eff_id, outer_od, inner_id, def_pitch) = if spec_id == "manual" && manual_od_mm.is_finite() && manual_od_mm >= 2.0 {
        let od = manual_od_mm.clamp(2.0, 200.0);
        let rib_depth = (od * 0.11).clamp(1.0, 4.0);
        let id = (od - 2.0 * rib_depth).max(bundle_od_mm + 0.6);
        let p = (od * 0.22).clamp(2.2, 12.0);
        if od < bundle_od_mm + 1.8 {
            warn = Some(format!(
                "수동 외경(Ø{od:.1}mm)이 배선 외경(Ø{bundle_od_mm:.1}mm) 대비 좁습니다."
            ));
        }
        (format!("수동 Ø{od:.1}"), "manual".to_string(), od.max(bundle_od_mm + 1.6), id, p)
    } else if let Some(d) = CORRUGATED_SPECS.iter().find(|x| x.id == spec_id) {
        if d.inner_mm < bundle_od_mm + 0.2 {
            warn = Some(format!(
                "{}(내경 Ø{:.1}mm)이 배선(Ø{bundle_od_mm:.1}mm)보다 좁아 골 외경을 자동 보정합니다.",
                d.label, d.inner_mm
            ));
        }
        (d.label.to_string(), d.id.to_string(), d.outer_mm.max(bundle_od_mm + 2.0), d.inner_mm, d.pitch_mm)
    } else {
        // auto: 배선 외경 + 여유(1.6mm)를 수용하는 가장 작은 표준 규격 자동 추천
        let picked = CORRUGATED_SPECS
            .iter()
            .find(|x| x.inner_mm >= min_clear_id)
            .copied();
        if let Some(d) = picked {
            (format!("자동→{}", d.label), d.id.to_string(), d.outer_mm, d.inner_mm, d.pitch_mm)
        } else {
            let od = (bundle_od_mm + 8.0).clamp(48.0, 200.0);
            let p = (od * 0.14).clamp(5.5, 12.0);
            (format!("자동→대형 Ø{od:.1}"), "auto".to_string(), od, bundle_od_mm + 2.0, p)
        }
    };

    let pitch = if manual_pitch_mm.is_finite() && manual_pitch_mm >= 1.5 {
        manual_pitch_mm.clamp(1.5, 50.0)
    } else {
        def_pitch
    };
    let rib_h = ((outer_od - inner_id) * 0.42).clamp(0.85, 3.8);
    let valley_od = (outer_od - 2.0 * rib_h).max(bundle_od_mm + 0.8);
    let wall = ((valley_od - bundle_od_mm) * 0.35).clamp(0.45, wall_fallback.max(1.2));
    (label, eff_id, outer_od, valley_od, wall, pitch, warn)
}

pub(crate) fn discard_orphan_sketch(sk_ref: &Value) {
    if let Some(sid) = sk_ref.as_u64() {
        if let Err(e) = run_cmd("timeline.delete", json!({ "features": [sid] })) {
            log_msg(
                Level::Warn,
                &format!("[Harness-Cleanup] 실패 임시 스케치 삭제 경고({sid}): {e:?}"),
            );
        }
    }
}

/// Bishop 프레임 `(origin, x_dir: u, y_dir: t)`에서 `axis: "y"`(=전선 접선) 주위로 360° 회전해
/// 데이텀 평면 없이 사다리꼴/챔퍼형 주름관 리브 링을 생성합니다.
/// - `host_calls: 256` 여유 확보를 위해 최대 32리브로 피치 자동 보정 + 단일 배치 `appearance.assign`
/// - `solid.revolve` 실패 시 검증된 `attach_collar_on_frame_tracked`로 즉시 폴백해 주름 형상 보장
#[allow(clippy::too_many_arguments)]
fn build_corrugated_ribs_on_curve(
    samples: &[[f64; 3]],
    cum_s: &[f64],
    frames: &[([f64; 3], [f64; 3], [f64; 3])],
    span_total: f64,
    valley_od: f64,
    outer_od: f64,
    pitch_mm: f64,
    color_hex: &str,
    label_prefix: &str,
) -> (Vec<String>, Vec<u64>, Vec<Value>, usize) {
    let mut bodies = Vec::new();
    let mut feats = Vec::new();
    let mut sks = Vec::new();
    if samples.len() < 2 || span_total < 2.0 {
        return (bodies, feats, sks, 0);
    }
    // v1.8.1: 초고속 생성 & 미리보기 1:1 일치 + 깔끔한 브라우저 트리
    // - SMLib의 느린 불리언 join(O(N^2))을 완전히 제거하고 검증된 "operation": "new" (최대 32개 사다리꼴 리브)로 복귀
    // - 생성된 리브 바디들은 execute_add_sleeve에서 browser.group 단일 폴더로 깔끔하게 정리
    let eff_pitch = pitch_mm.max(1.5).max(span_total / 32.0);
    let n_ribs = ((span_total / eff_pitch).floor() as usize).clamp(1, 32);
    let mut built_ok = 0usize;
    let rib_base_w = (eff_pitch * 0.72).clamp(1.2, 16.0);
    let rib_top_w = (rib_base_w * 0.44).clamp(0.6, 10.0);
    let rib_mid_w = (rib_base_w * 0.62).clamp(0.9, 13.0);
    let r_base = (valley_od * 0.5 - 0.12).max(0.4);
    let r_outer = (outer_od * 0.5).max(r_base + 0.85);
    let r_sh = r_base + (r_outer - r_base) * 0.76;
    let mid_r = 0.5 * (r_base + r_outer);
    let mut warned_revolve = false;

    for i in 0..n_ribs {
        let s_pos = if n_ribs == 1 {
            span_total * 0.5
        } else {
            let margin = (eff_pitch * 0.45).min(span_total * 0.08);
            margin + (span_total - 2.0 * margin) * (i as f64) / ((n_ribs - 1) as f64)
        };
        let (origin, t_vec, u_vec, v_vec) = eval_curve_frame(samples, cum_s, frames, s_pos);
        let sk_name = format!("{label_prefix}_Rib{}Sk", i + 1);
        let rib_body = format!("{label_prefix}_Rib{}", i + 1);
        let mut built = false;
        if let Ok(sk_res) = run_cmd(
            "sketch.create",
            json!({
                "plane": {
                    "origin": origin,
                    "x_dir": u_vec,
                    "y_dir": t_vec
                },
                "name": sk_name
            }),
        ) {
            let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
            // 6각 라운드·사다리꼴 주름 단면 (r, y) — y축(전선 접선 t_vec) 중심 360° 회전
            let hb = rib_base_w * 0.5;
            let hm = rib_mid_w * 0.5;
            let ht = rib_top_w * 0.5;
            let pts = [
                [r_base, -hb],
                [r_sh, -hm],
                [r_outer, -ht],
                [r_outer, ht],
                [r_sh, hm],
                [r_base, hb],
            ];
            let draw_res = run_cmd("sketch.line", json!({ "points": pts, "closed": true }));
            let fin_res = run_cmd("sketch.finish", json!({}));
            if let Ok(ref fv) = fin_res {
                if sk_ref.is_string() {
                    if let Some(id) = extract_scalar_sketch_ref(fv).filter(|v| v.is_number()) {
                        sk_ref = id;
                    }
                }
            }
            if let (Ok(_), Ok(_)) = (&draw_res, &fin_res) {
                match run_cmd(
                    "solid.revolve",
                    json!({
                        "sketch": sk_ref,
                        "profiles": [{ "point": [mid_r, 0.0] }],
                        "exact_regions": true,
                        "axis": "y",
                        "angle": "360.0000 deg",
                        "convention": "sketch_normal",
                        "operation": "new",
                        "name": rib_body,
                        "body_name": rib_body
                    }),
                ) {
                    Ok(rev_res) => {
                        built_ok += 1;
                        let actual = rev_res
                            .get("created_bodies")
                            .and_then(|v| v.as_array())
                            .and_then(|a| a.first())
                            .and_then(|v| v.as_str())
                            .filter(|s| !s.is_empty())
                            .unwrap_or(&rib_body)
                            .to_string();
                        if !bodies.iter().any(|b| b == &actual) {
                            bodies.push(actual);
                        }
                        if let Some(sid) = sk_ref.as_u64() { push_unique_u64(&mut feats, sid); }
                        if let Some(fid) = rev_res.get("feature").and_then(|v| v.as_u64()) { push_unique_u64(&mut feats, fid); }
                        push_unique_val(&mut sks, &sk_ref);
                        built = true;
                    }
                    Err(e) => {
                        if !warned_revolve {
                            warned_revolve = true;
                            log_msg(Level::Warn, &format!("[Harness-Loom] 리브 revolve 실패({e:?}) -> 원형 리브 링 폴백 사용"));
                        }
                        discard_orphan_sketch(&sk_ref);
                    }
                }
            } else {
                if !warned_revolve {
                    warned_revolve = true;
                    log_msg(Level::Warn, "[Harness-Loom] 리브 스케치 생성 실패 -> 원형 리브 링 폴백 사용");
                }
                discard_orphan_sketch(&sk_ref);
            }
        }
        if !built {
            // 폴백: 검증된 2D 동심원 extrude 리브 링 (주름관 외형이 민짜 파이프로 보이지 않도록 보장)
            if let Ok((cb, cf, cs)) = attach_collar_on_frame_tracked(
                origin,
                u_vec,
                v_vec,
                (valley_od - 0.15).max(0.5),
                rib_base_w,
                (r_outer - r_base).max(0.8),
                &rib_body,
            ) {
                bodies.push(cb);
                for f in cf { push_unique_u64(&mut feats, f); }
                for s in cs { push_unique_val(&mut sks, &s); }
            }
        }
    }
    if !bodies.is_empty() {
        let _ = run_cmd("appearance.assign", json!({ "bodies": bodies, "color": color_hex }));
    }
    let cnt = built_ok.max(bodies.len());
    (bodies, feats, sks, cnt)
}

/// v1.4.0: 보호피복 종류별 시각 특징(열수축 마감 턱, 편조 교차 나선, 절연테이프 겹침 나선, 마커 양단 트림 링)을 생성합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_sleeve_signature_details(
    kind: &str,
    span_pts: &[[f64; 3]],
    span_samples: &[[f64; 3]],
    span_cum_s: &[f64],
    span_frames: &[([f64; 3], [f64; 3], [f64; 3])],
    span_total: f64,
    pipe_od: f64,
    sleeve_od: f64,
    corr_pitch_eff: f64,
    color_hex: &str,
    sleeve_body: &str,
) -> (Vec<String>, Vec<u64>, Vec<Value>, usize) {
    let mut bodies = Vec::new();
    let mut feats = Vec::new();
    let mut sks = Vec::new();
    let mut rib_cnt = 0usize;

    match kind {
        "corrugated_loom" => {
            // v1.7.9: 실물 주름관(KS C 8454)과 동일한 사다리꼴 단면 리브(solid.revolve)를
            // 본체(sleeve_body)에 "operation": "join"으로 통합해 단일 바디(1개)로 생성합니다.
            if span_samples.len() >= 2 {
                let (rb, rf, rs, rc) = build_corrugated_ribs_on_curve(
                    span_samples,
                    span_cum_s,
                    span_frames,
                    span_total,
                    pipe_od,
                    sleeve_od,
                    corr_pitch_eff,
                    color_hex,
                    sleeve_body,
                );
                rib_cnt = rc;
                bodies.extend(rb);
                for f in rf { push_unique_u64(&mut feats, f); }
                for s in rs { push_unique_val(&mut sks, &s); }
            }
        }
        "braided_mesh" => {
            // 편조 슬리브: 슬림한 내부 슬리브(기본 0.60mm) + 가느다란 교차 이중 나선 직조 가닥 + 얇은 열수축 마감 커프
            let weave_col = if color_hex.eq_ignore_ascii_case("#3c4043") { "#6e7681" } else { "#2c313a" };
            let cuff_col = "#16191f";
            let weave_pitch = (pipe_od * 1.35).clamp(9.0, 22.0);
            let strand_od = (pipe_od * 0.085).clamp(0.42, 0.95);
            let r_off = (strand_od * 0.30).max(0.14);
            if span_total >= 8.0 && span_pts.len() >= 2 {
                for (si, (dir, phase, suffix)) in [
                    (1.0_f64, 0.0_f64, "WeaveA"),
                    (-1.0_f64, std::f64::consts::PI, "WeaveB"),
                ]
                .iter()
                .enumerate()
                {
                    if let Ok((wb, wf, ws)) = crate::route_edit_mod::build_helical_strand_body(
                        span_pts,
                        pipe_od,
                        weave_pitch,
                        *phase,
                        *dir,
                        r_off,
                        strand_od,
                        weave_col,
                        &format!("{sleeve_body}_{suffix}"),
                        &format!("{sleeve_body}_W{}Sk", si + 1),
                    ) {
                        bodies.push(wb);
                        for f in wf { push_unique_u64(&mut feats, f); }
                        for s in ws { push_unique_val(&mut sks, &s); }
                    }
                }
            }
            if span_samples.len() >= 2 && span_total >= 6.0 {
                let mut cuff_bs = Vec::new();
                let cuff_w = (pipe_od * 0.45).clamp(3.2, 8.0);
                let cuff_th = (strand_od * 0.72).clamp(0.30, 0.50);
                for (ci, s_pos) in [(cuff_w * 0.5).min(span_total * 0.15), span_total - (cuff_w * 0.5).min(span_total * 0.15)].iter().enumerate() {
                    let (origin, _t, u, v) = eval_curve_frame(span_samples, span_cum_s, span_frames, *s_pos);
                    if let Ok((cb, cf, cs)) = attach_collar_on_frame_tracked_ex(
                        origin, u, v, pipe_od, cuff_w, cuff_th,
                        &format!("{sleeve_body}_Cuff{}", ci + 1),
                        0.0,
                        0.10,
                    ) {
                        cuff_bs.push(cb.clone());
                        bodies.push(cb);
                        for f in cf { push_unique_u64(&mut feats, f); }
                        for s in cs { push_unique_val(&mut sks, &s); }
                    }
                }
                if !cuff_bs.is_empty() {
                    let _ = run_cmd("appearance.assign", json!({ "bodies": cuff_bs, "color": cuff_col }));
                }
            }
        }
        "tape_wrap" => {
            // 절연 테이핑: 0.35mm 베이스 + 12점/회전 정밀 반겹침 나선 리지(+0.14~0.19mm) + 양단 시작/끝 마감 밴드
            let ridge_col = if color_hex.eq_ignore_ascii_case("#202124") { "#3a414c" } else { color_hex };
            let tape_pitch = (pipe_od * 0.72).clamp(4.5, 13.0);
            let ridge_od = (pipe_od * 0.075).clamp(0.32, 0.56);
            let protrude = (ridge_od * 0.42).clamp(0.14, 0.19);
            let r_off = protrude - ridge_od * 0.5 + 0.03;
            if span_total >= 8.0 && span_pts.len() >= 2 {
                if let Ok((tb, tf, ts)) = crate::route_edit_mod::build_helical_strand_body(
                    span_pts,
                    pipe_od,
                    tape_pitch,
                    0.0,
                    1.0,
                    r_off,
                    ridge_od,
                    ridge_col,
                    &format!("{sleeve_body}_Lap"),
                    &format!("{sleeve_body}_LapSk"),
                ) {
                    bodies.push(tb);
                    for f in tf { push_unique_u64(&mut feats, f); }
                    for s in ts { push_unique_val(&mut sks, &s); }
                }
            }
            if span_samples.len() >= 2 && span_total >= 6.0 {
                let mut end_bs = Vec::new();
                let band_w = (pipe_od * 0.50).clamp(3.0, 7.5);
                for (ci, s_pos) in [(band_w * 0.5).min(span_total * 0.16), span_total - (band_w * 0.5).min(span_total * 0.16)].iter().enumerate() {
                    let (origin, _t, u, v) = eval_curve_frame(span_samples, span_cum_s, span_frames, *s_pos);
                    if let Ok((cb, cf, cs)) = attach_collar_on_frame_tracked_ex(
                        origin, u, v, pipe_od, band_w, 0.15,
                        &format!("{sleeve_body}_TapeEnd{}", ci + 1),
                        0.0,
                        0.10,
                    ) {
                        end_bs.push(cb.clone());
                        bodies.push(cb);
                        for f in cf { push_unique_u64(&mut feats, f); }
                        for s in cs { push_unique_val(&mut sks, &s); }
                    }
                }
                if !end_bs.is_empty() {
                    let _ = run_cmd("appearance.assign", json!({ "bodies": end_bs, "color": ridge_col }));
                }
            }
        }
        "heat_shrink" => {
            // 열수축 튜브: 두꺼운 돌출 링 대신 양단에 0.15mm 밀착 수축 마감 단차만 얇게 표현
            if span_samples.len() >= 2 && span_total >= 8.0 {
                let mut cuff_bs = Vec::new();
                for (ci, s_pos) in [(1.2_f64).min(span_total * 0.12), span_total - (1.2_f64).min(span_total * 0.12)].iter().enumerate() {
                    let (origin, _t, u, v) = eval_curve_frame(span_samples, span_cum_s, span_frames, *s_pos);
                    if let Ok((cb, cf, cs)) = attach_collar_on_frame_tracked_ex(
                        origin, u, v, pipe_od, 2.2, 0.15,
                        &format!("{sleeve_body}_ShrinkLip{}", ci + 1),
                        0.0,
                        0.10,
                    ) {
                        cuff_bs.push(cb.clone());
                        bodies.push(cb);
                        for f in cf { push_unique_u64(&mut feats, f); }
                        for s in cs { push_unique_val(&mut sks, &s); }
                    }
                }
                if !cuff_bs.is_empty() {
                    let _ = run_cmd("appearance.assign", json!({ "bodies": cuff_bs, "color": "#15181e" }));
                }
            }
        }
        "marker_yellow" | "marker_white" => {
            // 마커 튜브: 양단에 0.12mm 얇은 인쇄 경계 트림 링만 밀착 표현
            if span_samples.len() >= 2 && span_total >= 8.0 {
                let mut trim_bs = Vec::new();
                for (ci, s_pos) in [(0.9_f64).min(span_total * 0.12), span_total - (0.9_f64).min(span_total * 0.12)].iter().enumerate() {
                    let (origin, _t, u, v) = eval_curve_frame(span_samples, span_cum_s, span_frames, *s_pos);
                    if let Ok((cb, cf, cs)) = attach_collar_on_frame_tracked_ex(
                        origin, u, v, pipe_od, 1.5, 0.12,
                        &format!("{sleeve_body}_Trim{}", ci + 1),
                        0.0,
                        0.10,
                    ) {
                        trim_bs.push(cb.clone());
                        bodies.push(cb);
                        for f in cf { push_unique_u64(&mut feats, f); }
                        for s in cs { push_unique_val(&mut sks, &s); }
                    }
                }
                if !trim_bs.is_empty() {
                    let _ = run_cmd("appearance.assign", json!({ "bodies": trim_bs, "color": "#232830" }));
                }
            }
        }
        _ => {}
    }
    (bodies, feats, sks, rib_cnt)
}

/// 패널 관통 고무 그로밋(중앙 정렬 이중 플랜지 + 오목 패널홈 넥 + 양단 테이퍼 립)을 생성합니다.
pub(crate) fn build_panel_grommet_group(
    span_samples: &[[f64; 3]],
    span_cum_s: &[f64],
    span_frames: &[([f64; 3], [f64; 3], [f64; 3])],
    span_total: f64,
    bundle_od: f64,
    wall: f64,
    color_hex: &str,
    label_prefix: &str,
) -> (Vec<String>, Vec<u64>, Vec<Value>) {
    let mut bodies = Vec::new();
    let mut feats = Vec::new();
    let mut sks = Vec::new();
    if span_samples.len() < 2 || span_total < 2.0 {
        return (bodies, feats, sks);
    }
    let mid_s = span_total * 0.5;
    let g_scale = (bundle_od / 8.0).clamp(0.55, 1.35);
    let fl_th = (bundle_od * 0.36).clamp(1.6, 4.0).max(wall * 1.4);
    let neck_th = (bundle_od * 0.18).clamp(0.9, 2.2);
    let lip_th = (bundle_od * 0.14).clamp(0.7, 1.8);
    for (gi, (ds, w_col, th_col, suffix)) in [
        (-8.2_f64 * g_scale, 3.2_f64 * g_scale, lip_th, "LipA"),
        (-4.4_f64 * g_scale, 3.6_f64 * g_scale, fl_th, "FlangeA"),
        (0.0_f64, 5.2_f64 * g_scale, neck_th, "Neck"),
        (4.4_f64 * g_scale, 3.6_f64 * g_scale, fl_th, "FlangeB"),
        (8.2_f64 * g_scale, 3.2_f64 * g_scale, lip_th, "LipB"),
    ]
    .iter()
    .enumerate()
    {
        let s_pos = (mid_s + ds).clamp(0.5, (span_total - 0.5).max(0.5));
        let (origin, _t, u, v) = eval_curve_frame(span_samples, span_cum_s, span_frames, s_pos);
        if let Ok((gb, gf, gs)) = attach_collar_on_frame_tracked_ex(
            origin,
            u,
            v,
            bundle_od,
            *w_col,
            *th_col,
            &format!("{label_prefix}_{suffix}_{}", gi + 1),
            0.02,
            0.10,
        ) {
            bodies.push(gb);
            for f in gf { push_unique_u64(&mut feats, f); }
            for s in gs { push_unique_val(&mut sks, &s); }
        }
    }
    if !bodies.is_empty() {
        let _ = run_cmd("appearance.assign", json!({ "bodies": bodies, "color": color_hex }));
    }
    (bodies, feats, sks)
}

/// 스파이럴 랩 양쪽 끝단에 스프링링처럼 원형으로 말린 토러스 마감 링(RingA/RingB)을 생성합니다.
pub(crate) fn build_spiral_end_rings(
    span_pts: &[[f64; 3]],
    bundle_od: f64,
    color_hex: &str,
    label_prefix: &str,
) -> (Vec<String>, Vec<u64>, Vec<Value>) {
    let mut bodies = Vec::new();
    let mut feats = Vec::new();
    let mut sks = Vec::new();
    let (samples, cum_s) = sample_centerline_for_kind(span_pts, "auto_spline_3d");
    let total_len = cum_s.last().copied().unwrap_or(0.0);
    if samples.len() < 2 || total_len < 4.0 {
        return (bodies, feats, sks);
    }
    let frames = compute_bishop_frames(&samples);
    let r_helix = bundle_od * 0.5 + (bundle_od * 0.12).clamp(0.8, 2.0);
    let strand_od = (bundle_od * 0.16).clamp(1.2, 2.6);
    let ring_r = (strand_od * 0.54).max(0.55);

    for (ri, (s_pos, suffix)) in [(0.0_f64, "EndRingA"), (total_len, "EndRingB")].iter().enumerate() {
        let (origin, t_vec, u_vec, v_vec) = eval_curve_frame(&samples, &cum_s, &frames, *s_pos);
        let sk_name = format!("{label_prefix}_{suffix}Sk");
        let bname = format!("{label_prefix}_{suffix}");
        let mut built = false;
        if let Ok(sk_res) = run_cmd(
            "sketch.create",
            json!({
                "plane": {
                    "origin": origin,
                    "x_dir": u_vec,
                    "y_dir": t_vec
                },
                "name": sk_name
            }),
        ) {
            let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
            let draw_r = run_cmd(
                "sketch.circle.center",
                json!({ "center": [r_helix, 0.0], "radius": ring_r }),
            );
            let fin_r = run_cmd("sketch.finish", json!({}));
            if let Ok(ref fv) = fin_r {
                if sk_ref.is_string() {
                    if let Some(id) = extract_scalar_sketch_ref(fv).filter(|x| x.is_number()) {
                        sk_ref = id;
                    }
                }
            }
            if draw_r.is_ok() && fin_r.is_ok() {
                if let Ok(rev_res) = run_cmd(
                    "solid.revolve",
                    json!({
                        "sketch": sk_ref,
                        "profiles": [{ "point": [r_helix, 0.0] }],
                        "exact_regions": true,
                        "axis": "y",
                        "angle": "360.0000 deg",
                        "convention": "sketch_normal",
                        "operation": "new",
                        "name": bname,
                        "body_name": bname
                    }),
                ) {
                    let actual = rev_res
                        .get("created_bodies")
                        .and_then(|v| v.as_array())
                        .and_then(|a| a.first())
                        .and_then(|v| v.as_str())
                        .unwrap_or(&bname)
                        .to_string();
                    bodies.push(actual);
                    if let Some(sid) = sk_ref.as_u64() { push_unique_u64(&mut feats, sid); }
                    if let Some(fid) = rev_res.get("feature").and_then(|v| v.as_u64()) { push_unique_u64(&mut feats, fid); }
                    push_unique_val(&mut sks, &sk_ref);
                    built = true;
                } else {
                    discard_orphan_sketch(&sk_ref);
                }
            } else {
                discard_orphan_sketch(&sk_ref);
            }
        }
        if !built {
            if let Ok((cb, cf, cs)) = attach_collar_on_frame_tracked(
                origin,
                u_vec,
                v_vec,
                bundle_od,
                strand_od * 1.15,
                strand_od * 0.9,
                &format!("{label_prefix}_EndCollar{}", ri + 1),
            ) {
                bodies.push(cb);
                for f in cf { push_unique_u64(&mut feats, f); }
                for s in cs { push_unique_val(&mut sks, &s); }
            }
        }
    }
    if !bodies.is_empty() {
        let _ = run_cmd("appearance.assign", json!({ "bodies": bodies, "color": color_hex }));
    }
    (bodies, feats, sks)
}

/// 스팟 테이핑 2단 겹침 랩(기본 넓은 랩 + 중앙 겹침 상단 랩)을 생성합니다.
pub(crate) fn build_spot_tape_band_group(
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    bundle_od: f64,
    band_w: f64,
    band_th: f64,
    color_hex: &str,
    label: &str,
) -> (Vec<String>, Vec<u64>, Vec<Value>) {
    let mut bodies = Vec::new();
    let mut feats = Vec::new();
    let mut sks = Vec::new();
    let base_th = band_th.max(0.10);
    if let Ok((b1, f1, s1)) = attach_collar_on_frame_tracked_ex(
        origin, u, v, bundle_od, band_w, base_th, label, 0.03, 0.10,
    ) {
        bodies.push(b1);
        for f in f1 { push_unique_u64(&mut feats, f); }
        for s in s1 { push_unique_val(&mut sks, &s); }
        // 실제 2겹 반겹침 PVC 스팟 테이프: 기본 0.25mm 위 +0.15mm 겹침 립(밀착 간격 0.0mm)
        let lap_th = (base_th * 0.60).clamp(0.10, 0.35);
        let base_outer_od = bundle_od + 2.0 * (0.03 + base_th);
        if let Ok((b2, f2, s2)) = attach_collar_on_frame_tracked_ex(
            origin,
            u,
            v,
            base_outer_od,
            (band_w * 0.50).max(3.5),
            lap_th,
            &format!("{label}_Lap"),
            0.0,
            0.10,
        ) {
            bodies.push(b2);
            for f in f2 { push_unique_u64(&mut feats, f); }
            for s in s2 { push_unique_val(&mut sks, &s); }
        }
    }
    if !bodies.is_empty() {
        let _ = run_cmd("appearance.assign", json!({ "bodies": bodies, "color": color_hex }));
    }
    (bodies, feats, sks)
}

fn default_sleeve_action() -> String { "add".to_string() }
fn default_sleeve_kind() -> String { "heat_shrink".to_string() }
fn default_tie_layout() -> String { "pitch".to_string() }
fn default_true_sleeve() -> bool { true }
fn default_start_pct() -> f64 { 10.0 }
fn default_end_pct() -> f64 { 90.0 }
fn default_sleeve_wall() -> f64 { 0.50 }

/// 피복 종류별 실물 기준 권장 벽 두께(mm, 편측)
pub(crate) fn recommended_sleeve_wall_mm(kind: &str) -> f64 {
    match kind {
        "heat_shrink" => 0.50,
        "marker_white" | "marker_yellow" => 0.45,
        "braided_mesh" => 0.60,
        "tape_wrap" => 0.35,
        _ => 1.20,
    }
}

fn sleeve_color_label_ko(color_name: &str) -> &'static str {
    match color_name.trim().to_ascii_lowercase().as_str() {
        "black" | "bk" => "검정",
        "gray" | "grey" | "gy" => "회색",
        "white" | "wh" => "흰색",
        "red" | "rd" => "빨강",
        "orange" | "og" => "주황",
        "yellow" | "yl" => "노랑",
        "green" | "gn" => "초록",
        "blue" | "bl" => "파랑",
        "purple" | "violet" | "pu" => "보라",
        "brown" | "br" => "갈색",
        "pink" | "pk" => "분홍",
        "sky" | "sb" => "하늘",
        _ => "기본색",
    }
}

fn parse_sleeve_target_1based(raw: &str) -> Option<usize> {
    let s = raw.trim();
    if s.is_empty() || s == "0" || s == "auto" {
        return None;
    }
    let trimmed = s.strip_prefix('#').unwrap_or(s);
    let digits: String = trimmed.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse::<usize>().ok().filter(|&v| v >= 1)
}

fn resolve_sleeve_target_idx(
    sleeve_target: &str,
    sleeve_index: u32,
    target_harness: &[Value],
    rec: &Value,
    sleeves_len: usize,
) -> usize {
    if sleeves_len == 0 {
        return 0;
    }
    if let Some(n1) = parse_sleeve_target_1based(sleeve_target) {
        return (n1 - 1).min(sleeves_len - 1);
    }
    if sleeve_index > 0 {
        return ((sleeve_index as usize) - 1).min(sleeves_len - 1);
    }
    find_clicked_sleeve_index(target_harness, rec).unwrap_or(sleeves_len - 1)
}

pub(crate) fn resolve_tie_dims(kind: &str, width_mm: f64, thickness_mm: f64) -> (f64, f64) {
    let is_tape = kind == "spot_tape_pitch";
    let w = if width_mm.is_finite() && width_mm >= 1.0 {
        width_mm.clamp(1.0, 50.0)
    } else if is_tape {
        15.0
    } else {
        4.5
    };
    let th = if thickness_mm.is_finite() && thickness_mm >= 0.1 {
        thickness_mm.clamp(0.1, 10.0)
    } else if is_tape {
        0.25
    } else {
        1.6
    };
    (w, th)
}

/// 파이프형 피복(케이블타이 동시 생성 토글 대상) 여부
pub(crate) fn is_pipe_sleeve_kind(kind: &str) -> bool {
    matches!(
        kind,
        "heat_shrink"
            | "braided_mesh"
            | "corrugated_loom"
            | "tape_wrap"
            | "marker_white"
            | "marker_yellow"
    )
}

/// 지정 위치(`pct`: 0~100%)에 기존 보호 피복(단독 타이·스팟테이프·패널 그로밋·공통구간 제외)이 덮여 있으면
/// 가장 큰 외경(mm)을 반환하고, 미피복 구간이면 `base_od`를 반환합니다.
pub(crate) fn resolve_effective_od_at_pct(
    sleeves: &[Value],
    base_od: f64,
    pct: f64,
    exclude_idx: Option<usize>,
) -> f64 {
    let mut max_od = base_od;
    for (i, sl) in sleeves.iter().enumerate() {
        if exclude_idx == Some(i) {
            continue;
        }
        let kind = sl.get("kind").and_then(|v| v.as_str()).unwrap_or("");
        if kind.starts_with("shared_")
            || matches!(kind, "ties_only" | "spot_tape_pitch" | "panel_grommet")
        {
            continue;
        }
        let s0 = sl.get("start_pct").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let s1 = sl.get("end_pct").and_then(|v| v.as_f64()).unwrap_or(100.0);
        if pct + 1e-4 < s0 || pct - 1e-4 > s1 {
            continue;
        }
        let sl_od = if kind == "spiral_wrap" {
            let strand_od = (base_od * 0.16).clamp(1.2, 2.6);
            let r_helix = base_od * 0.5 + (base_od * 0.12).clamp(0.8, 2.0);
            let geom_od = 2.0 * (r_helix + strand_od * 0.5);
            sl.get("od_mm")
                .or_else(|| sl.get("sleeve_od_mm"))
                .and_then(|v| v.as_f64())
                .unwrap_or(geom_od)
                .max(geom_od)
        } else {
            sl.get("od_mm")
                .or_else(|| sl.get("sleeve_od_mm"))
                .and_then(|v| v.as_f64())
                .unwrap_or_else(|| {
                    let w = sl
                        .get("wall_thickness_mm")
                        .or_else(|| sl.get("wall_mm"))
                        .and_then(|v| v.as_f64())
                        .unwrap_or_else(|| recommended_sleeve_wall_mm(kind));
                    base_od + 2.0 * w
                })
        };
        if sl_od.is_finite() && sl_od > max_od {
            max_od = sl_od;
        }
    }
    max_od
}

/// 타이/스팟테이프의 구간 내 정규화 위치(0.0~1.0) 목록을 계산합니다.
pub(crate) fn resolve_tie_fracs(
    span_len: f64,
    layout_mode: &str,
    pitch_mm: f64,
    count_in: u32,
    default_pitch_when_standalone: Option<f64>,
) -> Vec<f64> {
    let n_bands = if layout_mode == "count" && count_in >= 1 {
        (count_in as usize).clamp(1, 50)
    } else {
        let eff_pitch = if pitch_mm.is_finite() && pitch_mm >= 5.0 {
            pitch_mm
        } else if let Some(dp) = default_pitch_when_standalone {
            dp
        } else {
            return Vec::new();
        };
        let raw = ((span_len.max(0.0) / eff_pitch).floor() as usize).saturating_add(1);
        raw.clamp(1, 50)
    };
    if n_bands == 1 {
        vec![0.5]
    } else {
        (0..n_bands)
            .map(|i| 0.06 + 0.88 * (i as f64) / ((n_bands - 1) as f64))
            .collect()
    }
}

/// Bishop 프레임 `(origin, u, v)` 위에서 데이텀 평면 없이 사실적인 3D 케이블타이
/// (챔퍼 스트랩 링 + 모따기 경사 래치 헤드(전면 슬롯 관통 홈) + 쐐기형 테이퍼 꼬리 팁)를 생성합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn attach_cable_tie_on_frame_tracked(
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    inner_od: f64,
    band_w: f64,
    band_th: f64,
    add_head: bool,
    head_angle_deg: f64,
    color_hex: &str,
    label: &str,
) -> Result<(Vec<String>, Vec<u64>, Vec<Value>), PluginError> {
    let mut out_bodies = Vec::new();
    let mut out_feats = Vec::new();
    let mut out_sks = Vec::new();

    // 1) 챔퍼/모따기 성형 타이 스트랩 (y축 = u×v 전선 접선 기준 solid.revolve, 실패 시 collar 폴백)
    let t_vec = vec_norm([
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ])
    .unwrap_or([0.0, 0.0, 1.0]);
    let inner_r = inner_od * 0.5 + 0.08;
    let strap_outer_r = inner_r + band_th.max(0.45);
    let chamfer = (band_th * 0.22).min(band_w * 0.16).clamp(0.12, 0.45);
    let hw = band_w.max(1.0) * 0.5;
    let mut strap_built = false;
    let strap_sk_name = format!("{label}_StrapSk");
    let strap_body_req = format!("{label}_Collar");
    if let Ok(sk_res) = run_cmd(
        "sketch.create",
        json!({
            "plane": {
                "origin": origin,
                "x_dir": u,
                "y_dir": t_vec
            },
            "name": strap_sk_name
        }),
    ) {
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(strap_sk_name));
        let prof = [
            [inner_r, -hw],
            [strap_outer_r - chamfer, -hw],
            [strap_outer_r, -(hw - chamfer)],
            [strap_outer_r, hw - chamfer],
            [strap_outer_r - chamfer, hw],
            [inner_r, hw],
        ];
        let draw_res = run_cmd("sketch.line", json!({ "points": prof, "closed": true }));
        let fin_res = run_cmd("sketch.finish", json!({}));
        if let Ok(ref fv) = fin_res {
            if sk_ref.is_string() {
                if let Some(id) = extract_scalar_sketch_ref(fv).filter(|x| x.is_number()) {
                    sk_ref = id;
                }
            }
        }
        if draw_res.is_ok() && fin_res.is_ok() {
            if let Ok(rev_res) = run_cmd(
                "solid.revolve",
                json!({
                    "sketch": sk_ref,
                    "profiles": [{ "point": [0.5 * (inner_r + strap_outer_r), 0.0] }],
                    "exact_regions": true,
                    "axis": "y",
                    "angle": "360.0000 deg",
                    "convention": "sketch_normal",
                    "operation": "new",
                    "name": strap_body_req,
                    "body_name": strap_body_req
                }),
            ) {
                    let sb = rev_res
                        .get("created_bodies")
                        .and_then(|v| v.as_array())
                        .and_then(|a| a.first())
                        .and_then(|v| v.as_str())
                        .unwrap_or(&strap_body_req)
                        .to_string();
                    out_bodies.push(sb);
                    if let Some(sid) = sk_ref.as_u64() { push_unique_u64(&mut out_feats, sid); }
                    if let Some(fid) = rev_res.get("feature").and_then(|x| x.as_u64()) { push_unique_u64(&mut out_feats, fid); }
                    push_unique_val(&mut out_sks, &sk_ref);
                    strap_built = true;
                } else {
                    discard_orphan_sketch(&sk_ref);
                }
            } else {
                discard_orphan_sketch(&sk_ref);
            }
        }
        if !strap_built {
            let (strap_b, sf, ss) = attach_collar_on_frame_tracked(
                origin,
                u,
                v,
                inner_od,
                band_w,
                band_th,
                label,
            )?;
            out_bodies.push(strap_b);
            for f in sf { push_unique_u64(&mut out_feats, f); }
            for s in ss { push_unique_val(&mut out_sks, &s); }
        }

    if !add_head {
        if !out_bodies.is_empty() {
            let _ = run_cmd("appearance.assign", json!({ "bodies": out_bodies, "color": color_hex }));
        }
        return Ok((out_bodies, out_feats, out_sks));
    }

    // 2) 외경 곡률에 밀착된 모따기·경사 래치 헤드 하우징 + 전면 스트랩 관통 슬롯 홈
    let ang = head_angle_deg.to_radians();
    let (ca, sa) = (ang.cos(), ang.sin());
    let r_hat = vec_norm(vec_add(vec_scale(u, ca), vec_scale(v, sa))).unwrap_or(u);
    let t_hat = vec_norm(vec_add(vec_scale(u, -sa), vec_scale(v, ca))).unwrap_or(v);
    let head_l = (band_w * 1.15).clamp(4.0, 12.0);
    let head_h = (band_th * 1.65).clamp(2.2, 6.8);
    let head_w = (band_w * 1.25).clamp(3.8, 16.0);
    let hl_half = head_l * 0.5;
    let head_base_r = (inner_r + band_th * 0.30).max(inner_r + 0.05);
    let ch = (head_h * 0.24).clamp(0.35, 1.2);
    let top_r = head_base_r + head_h;

    let head_sk_name = format!("{label}_HeadSk");
    let head_body_req = format!("{label}_Head");
    if let Ok(sk_res) = run_cmd(
        "sketch.create",
        json!({
            "plane": {
                "origin": origin,
                "x_dir": r_hat,
                "y_dir": t_hat
            },
            "name": head_sk_name
        }),
    ) {
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(head_sk_name));
        // 8각 모따기 경사 헤드 외곽 + 중앙 스트랩 관통 슬롯 홀
        let outer = [
            [head_base_r, -hl_half * 1.06],
            [head_base_r + head_h * 0.35, -hl_half * 1.06],
            [top_r - ch, -hl_half * 0.88],
            [top_r, -hl_half * 0.62],
            [top_r, hl_half * 0.68],
            [top_r - ch, hl_half * 0.94],
            [head_base_r + head_h * 0.32, hl_half * 1.04],
            [head_base_r, hl_half * 1.04],
        ];
        let slot_r0 = head_base_r + head_h * 0.38;
        let slot_r1 = (head_base_r + head_h * 0.72).max(slot_r0 + 0.42);
        let slot_y0 = -hl_half * 0.42;
        let slot_y1 = hl_half * 0.42;
        let slot = [
            [slot_r0, slot_y0],
            [slot_r1, slot_y0],
            [slot_r1, slot_y1],
            [slot_r0, slot_y1],
        ];
        let draw_outer = run_cmd("sketch.line", json!({ "points": outer, "closed": true }));
        let draw_slot = if draw_outer.is_ok() {
            run_cmd("sketch.line", json!({ "points": slot, "closed": true }))
        } else {
            Ok(Value::Null)
        };
        let draw_ok = draw_outer.is_ok() && draw_slot.is_ok();
        let fin_res = run_cmd("sketch.finish", json!({}));
        if let Ok(ref fv) = fin_res {
            if sk_ref.is_string() {
                if let Some(fin_id) = extract_scalar_sketch_ref(fv).filter(|x| x.is_number()) {
                    sk_ref = fin_id;
                }
            }
        }
        if draw_ok && fin_res.is_ok() {
            if let Ok(ext_res) = run_cmd(
                "solid.extrude",
                json!({
                    "sketch": sk_ref,
                    "profiles": [{ "point": [head_base_r + head_h * 0.19, 0.0] }],
                    "exact_regions": true,
                    "distance": mm_expr(head_w),
                    "direction": "symmetric",
                    "operation": "new",
                    "body_name": head_body_req,
                    "name": head_body_req
                }),
            ) {
                let hb = ext_res
                    .get("created_bodies")
                    .and_then(|v| v.as_array())
                    .and_then(|a| a.first())
                    .and_then(|v| v.as_str())
                    .unwrap_or(&head_body_req)
                    .to_string();
                out_bodies.push(hb);
                if let Some(sid) = sk_ref.as_u64() { push_unique_u64(&mut out_feats, sid); }
                if let Some(fid) = ext_res.get("feature").and_then(|x| x.as_u64()) { push_unique_u64(&mut out_feats, fid); }
                push_unique_val(&mut out_sks, &sk_ref);
            } else {
                discard_orphan_sketch(&sk_ref);
            }
        } else {
            discard_orphan_sketch(&sk_ref);
        }
    }

    // 3) 헤드 슬롯에서 나오는 짧은 플러시 컷 마감 꼬리 팁(Tail)
    let tail_len = (band_w * 0.50).clamp(1.6, 4.5);
    let tail_t = (band_th * 0.58).clamp(0.55, 2.0);
    let tail_tip_t = (tail_t * 0.48).max(0.28);
    let tail_w = (band_w * 0.78).clamp(2.2, 13.0);
    let tail_r0 = head_base_r + head_h * 0.38;
    let tail_sk_name = format!("{label}_TailSk");
    let tail_body_req = format!("{label}_Tail");
    if let Ok(sk_res) = run_cmd(
        "sketch.create",
        json!({
            "plane": {
                "origin": origin,
                "x_dir": r_hat,
                "y_dir": t_hat
            },
            "name": tail_sk_name
        }),
    ) {
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(tail_sk_name));
        let y_start = hl_half * 0.72;
        let y_neck = hl_half + tail_len * 0.58;
        let y_end = hl_half + tail_len;
        let q = [
            [tail_r0, y_start],
            [tail_r0 + tail_t, y_start],
            [tail_r0 + tail_t * 0.92, y_neck],
            [tail_r0 + tail_tip_t, y_end],
            [tail_r0, y_end],
        ];
        let draw_res = run_cmd("sketch.line", json!({ "points": q, "closed": true }));
        let fin_res = run_cmd("sketch.finish", json!({}));
        if let Ok(ref fv) = fin_res {
            if sk_ref.is_string() {
                if let Some(fin_id) = extract_scalar_sketch_ref(fv).filter(|x| x.is_number()) {
                    sk_ref = fin_id;
                }
            }
        }
        if draw_res.is_ok() && fin_res.is_ok() {
            if let Ok(ext_res) = run_cmd(
                "solid.extrude",
                json!({
                    "sketch": sk_ref,
                    "profiles": [{ "point": [tail_r0 + tail_t * 0.45, hl_half + tail_len * 0.35] }],
                    "exact_regions": true,
                    "distance": mm_expr(tail_w),
                    "direction": "symmetric",
                    "operation": "new",
                    "body_name": tail_body_req,
                    "name": tail_body_req
                }),
            ) {
                let tb = ext_res
                    .get("created_bodies")
                    .and_then(|v| v.as_array())
                    .and_then(|a| a.first())
                    .and_then(|v| v.as_str())
                    .unwrap_or(&tail_body_req)
                    .to_string();
                out_bodies.push(tb);
                if let Some(sid) = sk_ref.as_u64() { push_unique_u64(&mut out_feats, sid); }
                if let Some(fid) = ext_res.get("feature").and_then(|x| x.as_u64()) { push_unique_u64(&mut out_feats, fid); }
                push_unique_val(&mut out_sks, &sk_ref);
            } else {
                discard_orphan_sketch(&sk_ref);
            }
        } else {
            discard_orphan_sketch(&sk_ref);
        }
    }

    if !out_bodies.is_empty() {
        let _ = run_cmd("appearance.assign", json!({ "bodies": out_bodies, "color": color_hex }));
    }
    Ok((out_bodies, out_feats, out_sks))
}

fn build_sleeve_dropdown_choices(rec: &Value) -> Vec<Value> {
    let arr = rec.get("sleeves").and_then(|v| v.as_array());
    let len = arr.map(|a| a.len()).unwrap_or(0);
    let mut out = Vec::with_capacity(len + 1);
    let auto_title = if len == 0 {
        "(등록된 피복 없음)".to_string()
    } else {
        sanitize_dialog_text(&format!("자동 (클릭/최근 #{len})"), 120)
    };
    out.push(json!({
        "const": "",
        "title": auto_title
    }));
    if let Some(arr) = arr {
        for (i, sl) in arr.iter().enumerate().take(255) {
            let lbl = sl.get("label").and_then(|v| v.as_str()).unwrap_or("피복");
            let s0 = sl.get("start_pct").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let s1 = sl.get("end_pct").and_then(|v| v.as_f64()).unwrap_or(100.0);
            let col = sl.get("color").and_then(|v| v.as_str()).unwrap_or("auto");
            let col_ko = sleeve_color_label_ko(col);
            out.push(json!({
                "const": (i + 1).to_string(),
                "title": sanitize_dialog_text(&format!("#{}: {lbl} ({s0:.0}~{s1:.0}%, {col_ko})", i + 1), 120)
            }));
        }
    }
    out
}

pub(crate) fn sleeve_style(kind: &str) -> (&'static str, &'static str, &'static str) {
    match kind {
        "braided_mesh" => ("Braid", "#3c4043", "편조 슬리브"),
        "corrugated_loom" => ("Loom", "#4a4f57", "주름관(콜게이트)"),
        "marker_yellow" => ("MarkerY", "#f4b400", "황색 마커 튜브"),
        "marker_white" => ("MarkerW", "#f1f3f4", "마커 튜브"),
        "tape_wrap" => ("Tape", "#202124", "절연 테이핑"),
        "panel_grommet" => ("Grommet", "#181b20", "패널 관통 그로밋"),
        "spot_tape_pitch" => ("SpotTape", "#1c1f24", "스팟 테이핑"),
        "ties_only" => ("CableTie", "#1a1c1e", "케이블타이"),
        "spiral_wrap" => ("SpiralWrap", "#1f2328", "스파이럴 랩(나선)"),
        _ => ("Shrink", "#1f2328", "열수축 튜브"),
    }
}

fn sleeve_entry_bodies(sl: &Value, all_bodies: &[String]) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    if let Some(arr) = sl.get("bodies").and_then(|v| v.as_array()) {
        for b in arr.iter().filter_map(|x| x.as_str()).filter(|s| !s.is_empty()) {
            if !out.iter().any(|x| x == b) {
                out.push(b.to_string());
            }
        }
    }
    if let Some(main_b) = sl.get("body").and_then(|v| v.as_str()).filter(|s| !s.is_empty()) {
        if !out.iter().any(|x| x == main_b) {
            out.push(main_b.to_string());
        }
        // 레거시(v1.0.7 이하) 슬리브에 딸린 타이·그로밋 바디 자동 매칭
        let tie_pfx = format!("{main_b}_Tie");
        let grom_pfx = main_b
            .strip_suffix("_FlangeA_1")
            .map(|p| format!("{p}_"));
        let band_pfx = main_b
            .strip_suffix("_1")
            .filter(|p| p.contains("_SpotTape_R") || p.contains("_CableTie_R"))
            .map(|p| format!("{p}_"));
        for b in all_bodies {
            let matched = b.starts_with(&tie_pfx)
                || grom_pfx.as_deref().is_some_and(|p| b.starts_with(p))
                || band_pfx.as_deref().is_some_and(|p| b.starts_with(p));
            if matched && !out.iter().any(|x| x == b) {
                out.push(b.clone());
            }
        }
    }
    out
}

fn find_clicked_sleeve_index(target_harness: &[Value], rec: &Value) -> Option<usize> {
    let bname = target_harness
        .first()
        .and_then(|it| it.get("body").or_else(|| it.get("name")))
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())?;
    let sleeves = rec.get("sleeves").and_then(|v| v.as_array())?;
    let all_bodies: Vec<String> = rec
        .get("all_bodies")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
        .unwrap_or_default();
    for (idx, sl) in sleeves.iter().enumerate() {
        let sbodies = sleeve_entry_bodies(sl, &all_bodies);
        if sbodies.iter().any(|b| b == bname) {
            return Some(idx);
        }
    }
    None
}

fn format_sleeves_list_short(rec: &Value) -> String {
    let Some(arr) = rec.get("sleeves").and_then(|v| v.as_array()) else {
        return "피복 없음".to_string();
    };
    if arr.is_empty() {
        return "피복 없음".to_string();
    }
    let parts: Vec<String> = arr
        .iter()
        .enumerate()
        .map(|(i, sl)| {
            let lbl = sl.get("label").and_then(|v| v.as_str()).unwrap_or("피복");
            let s0 = sl.get("start_pct").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let s1 = sl.get("end_pct").and_then(|v| v.as_f64()).unwrap_or(100.0);
            let col = sl.get("color").and_then(|v| v.as_str()).unwrap_or("auto");
            if col == "auto" {
                format!("#{}:{lbl}({s0:.0}~{s1:.0}%)", i + 1)
            } else {
                format!("#{}:{lbl}({s0:.0}~{s1:.0}%,{})", i + 1, sleeve_color_label_ko(col))
            }
        })
        .collect();
    format!("피복 {}개 [{}]", arr.len(), parts.join(", "))
}

/// 지정한 인덱스의 보호 피복만 타임라인/바디/BOM에서 깔끔하게 삭제합니다 (부모 하네스 케이블·단자·기타 피복 100% 보존).
fn remove_sleeve_entries(
    hid: &str,
    rec: &mut Value,
    remove_indices: &[usize],
    in_preview: bool,
) -> Result<(usize, usize, Vec<String>), PluginError> {
    use std::collections::HashSet;

    let sleeves = rec
        .get("sleeves")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    if sleeves.is_empty() || remove_indices.is_empty() {
        return Ok((0, 0, Vec::new()));
    }
    let rm_set: HashSet<usize> = remove_indices
        .iter()
        .copied()
        .filter(|&i| i < sleeves.len())
        .collect();
    if rm_set.is_empty() {
        return Ok((0, 0, Vec::new()));
    }

    let all_bodies: Vec<String> = rec
        .get("all_bodies")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
        .unwrap_or_default();

    // 부모 하네스의 본체·심선·단자·VG95234·유지되는 타 피복은 절대 삭제하지 않도록 보호 집합 구성
    let mut protected_bodies: HashSet<String> = HashSet::new();
    for key in ["body", "jacket_body", "y_boot_body"] {
        if let Some(b) = rec.get(key).and_then(|v| v.as_str()).filter(|s| !s.is_empty()) {
            protected_bodies.insert(b.to_string());
        }
    }
    for key in [
        "start_core_bodies",
        "end_core_bodies",
        "terminal_bodies",
        "clamps",
        "vg_start_bodies",
        "vg_end_bodies",
    ] {
        if let Some(arr) = rec.get(key).and_then(|v| v.as_array()) {
            for b in arr.iter().filter_map(|x| x.as_str()) {
                protected_bodies.insert(b.to_string());
            }
        }
    }
    let mut protected_feats: HashSet<u64> = HashSet::new();
    for key in ["sketch", "jacket_sketch", "cores_sketch", "edit_sketch"] {
        if let Some(sid) = rec.get(key).and_then(|v| v.as_u64()) {
            protected_feats.insert(sid);
        }
    }
    for key in ["vg_start_features", "vg_end_features"] {
        if let Some(arr) = rec.get(key).and_then(|v| v.as_array()) {
            for f in arr.iter().filter_map(|x| x.as_u64()) {
                protected_feats.insert(f);
            }
        }
    }
    for (idx, sl) in sleeves.iter().enumerate() {
        if rm_set.contains(&idx) {
            continue;
        }
        for b in sleeve_entry_bodies(sl, &all_bodies) {
            protected_bodies.insert(b);
        }
        if let Some(arr) = sl.get("features").and_then(|v| v.as_array()) {
            for f in arr.iter().filter_map(|x| x.as_u64()) {
                protected_feats.insert(f);
            }
        }
        if let Some(arr) = sl.get("sketches").and_then(|v| v.as_array()) {
            for s in arr.iter().filter_map(|x| x.as_u64()) {
                protected_feats.insert(s);
            }
        }
    }

    let mut del_bodies: Vec<String> = Vec::new();
    let mut del_feats: Vec<u64> = Vec::new();
    let mut del_sk_labels: HashSet<String> = HashSet::new();
    let mut has_legacy_without_feats = false;

    for (idx, sl) in sleeves.iter().enumerate() {
        if !rm_set.contains(&idx) {
            continue;
        }
        for b in sleeve_entry_bodies(sl, &all_bodies) {
            if !protected_bodies.contains(&b) && !del_bodies.contains(&b) {
                del_bodies.push(b);
            }
        }
        let mut sl_feats_found = false;
        if let Some(arr) = sl.get("features").and_then(|v| v.as_array()) {
            for f in arr.iter().filter_map(|x| x.as_u64()) {
                if !protected_feats.contains(&f) {
                    push_unique_u64(&mut del_feats, f);
                    sl_feats_found = true;
                }
            }
        }
        if let Some(arr) = sl.get("sketches").and_then(|v| v.as_array()) {
            for s in arr {
                let lbl = value_to_label(s);
                if !lbl.is_empty() {
                    del_sk_labels.insert(lbl);
                }
                if let Some(sid) = s.as_u64() {
                    if !protected_feats.contains(&sid) {
                        push_unique_u64(&mut del_feats, sid);
                        sl_feats_found = true;
                    }
                }
            }
        }
        if !sl_feats_found {
            has_legacy_without_feats = true;
        }
    }

    // 레거시 피복(v1.0.7 이하)의 경우 document.inspect 타임라인에서 피복 바디/스케치를 생성한 피처 ID 자동 탐색
    if has_legacy_without_feats && !del_bodies.is_empty() {
        if let Ok(doc) = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })) {
            let del_bset: HashSet<&str> = del_bodies.iter().map(String::as_str).collect();
            if let Some(tl) = doc.get("timeline").and_then(|v| v.as_array()) {
                for item in tl {
                    let Some(fid) = item.get("id").or_else(|| item.get("feature")).and_then(|v| v.as_u64()) else {
                        continue;
                    };
                    if protected_feats.contains(&fid) {
                        continue;
                    }
                    let nm = item.get("name").and_then(|v| v.as_str()).unwrap_or("");
                    let body_hit = del_bset.iter().any(|b| nm.contains(b))
                        || item
                            .get("created_bodies")
                            .and_then(|v| v.as_array())
                            .is_some_and(|arr| {
                                arr.iter()
                                    .filter_map(|x| x.as_str())
                                    .any(|b| del_bset.contains(b))
                            });
                    if body_hit {
                        push_unique_u64(&mut del_feats, fid);
                    }
                }
            }
        }
    }

    // v1.8.3: 삭제되는 피복의 브라우저/타임라인 그룹 폴더(있다면)를 먼저 해제해 잔여 빈 폴더 방지
    for (i, sl) in sleeves.iter().enumerate() {
        if rm_set.contains(&i) {
            if let Some(tg) = sl.get("timeline_group").and_then(|v| v.as_u64()) {
                let _ = run_cmd("timeline.ungroup", json!({ "groups": [tg] }));
            }
            if let Some(gid) = sl.get("body_group").and_then(|v| v.as_u64()) {
                let _ = run_cmd("browser.ungroup", json!({ "group": gid }));
            }
        }
    }

    let mut feats_deleted = 0usize;
    if !del_feats.is_empty() {
        del_feats.sort_unstable();
        del_feats.reverse();
        if run_cmd("timeline.delete", json!({ "features": del_feats })).is_ok() {
            feats_deleted = del_feats.len();
        }
    }

    // 타임라인 삭제 후에도 남아 있는 피복 바디가 있으면 solid.remove 폴백 실행
    let mut removed_bodies: Vec<String> = Vec::new();
    if !del_bodies.is_empty() {
        let existing_set: Option<HashSet<String>> = run_cmd(
            "document.inspect",
            json!({ "bodies": "names" }),
        )
        .ok()
        .and_then(|d| {
            d.get("bodies").and_then(|v| v.as_array()).map(|arr| {
                arr.iter()
                    .filter_map(|x| {
                        x.as_str()
                            .or_else(|| x.get("name").and_then(|n| n.as_str()))
                            .map(String::from)
                    })
                    .collect()
            })
        });
        let survivors: Vec<String> = match existing_set {
            Some(ref live) => del_bodies
                .iter()
                .filter(|b| live.contains(b.as_str()))
                .cloned()
                .collect(),
            None if feats_deleted == 0 => del_bodies.clone(),
            None => Vec::new(),
        };
        if !survivors.is_empty() && run_cmd("solid.remove", json!({ "bodies": survivors })).is_ok() {
            removed_bodies = survivors;
        }
    }

    let del_bset: HashSet<&str> = del_bodies.iter().map(String::as_str).collect();
    let del_fset: HashSet<u64> = del_feats.iter().copied().collect();
    let removed_had_lift = sleeves
        .iter()
        .enumerate()
        .filter(|(i, _)| rm_set.contains(i))
        .any(|(_, s)| {
            s.get("floor_lift_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0)
                > 0.05
                || s.get("curve_relaxed")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false)
        });
    let remaining_sleeves: Vec<Value> = sleeves
        .into_iter()
        .enumerate()
        .filter(|(i, _)| !rm_set.contains(i))
        .map(|(_, v)| v)
        .collect();
    let remaining_has_lift = remaining_sleeves.iter().any(|s| {
        s.get("floor_lift_mm")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0)
            > 0.05
            || s.get("curve_relaxed")
                .and_then(|v| v.as_bool())
                .unwrap_or(false)
    });
    let remaining_bodies: Vec<String> = all_bodies
        .into_iter()
        .filter(|b| !del_bset.contains(b.as_str()))
        .collect();
    let remaining_feats: Vec<u64> = rec
        .get("owned_features")
        .and_then(|v| v.as_array())
        .map(|a| {
            a.iter()
                .filter_map(|x| x.as_u64())
                .filter(|f| !del_fset.contains(f))
                .collect()
        })
        .unwrap_or_default();
    let remaining_sks: Vec<Value> = rec
        .get("owned_sketches")
        .and_then(|v| v.as_array())
        .map(|a| {
            a.iter()
                .filter(|s| {
                    let lbl = value_to_label(s);
                    let id_hit = s.as_u64().is_some_and(|id| del_fset.contains(&id));
                    !id_hit && !del_sk_labels.contains(&lbl)
                })
                .cloned()
                .collect()
        })
        .unwrap_or_default();

    rec["sleeves"] = json!(remaining_sleeves);
    rec["all_bodies"] = json!(remaining_bodies);
    rec["owned_features"] = json!(remaining_feats);
    rec["owned_sketches"] = json!(remaining_sks);
    // v1.7.5: 주름관/두꺼운 피복 삭제로 상승 보정 피복이 모두 제거되면 부모 케이블을 원본 바닥 밀착 높이로 자동 복원
    if !in_preview && removed_had_lift && !remaining_has_lift {
        let orig_pts: Vec<[f64; 3]> = rec
            .get("orig_cable_points")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(parse_vec3).collect())
            .unwrap_or_default();
        if orig_pts.len() >= 2 {
            let route_kind = rec
                .get("route_kind")
                .and_then(|v| v.as_str())
                .unwrap_or("auto_spline_3d")
                .to_string();
            let raw_base_od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(8.0);
    let single_od_rec = rec.get("single_core_od_mm").and_then(|v| v.as_f64()).unwrap_or(raw_base_od);
    let is_twin_rec = rec
        .get("twin_polarized_built")
        .and_then(|v| v.as_bool())
        .unwrap_or_else(|| {
            rec.get("all_bodies")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().any(|x| x.as_str().map(|s| s.ends_with("_Pos_Red")).unwrap_or(false)))
                .unwrap_or(false)
        });
    let base_od = if is_twin_rec {
        let env = crate::specs::effective_twin_sleeve_base_od(single_od_rec, raw_base_od);
        log_msg(
            Level::Info,
            &format!("[Harness-Sleeve] 무외피 2선(적/흑) 폭 보정: 등가 배선 외경 Ø{raw_base_od:.1} → Ø{env:.1}mm"),
        );
        env
    } else {
        raw_base_od
    };
            let run_id = next_harness_run_id();
            if is_twin_rec {
                // v1.19.0: 무외피 2선(적/흑) 하네스는 피복 삭제 시 단일 동축 외피 파이프로 덮어쓰지 않고 기존 2선을 보존!
                log_msg(
                    Level::Info,
                    &format!("[Harness-Sleeve] {hid} 무외피 2선(적/흑) 보존 — 동축 외피 복원 생략"),
                );
            } else if rebuild_coaxial_parent_jacket_in_place(
                hid,
                rec,
                &orig_pts,
                &route_kind,
                base_od,
                run_id,
                true,
            ) {
                if let Some(obj) = rec.as_object_mut() {
                    obj.remove("orig_cable_points");
                }
                log_msg(
                    Level::Info,
                    &format!("[Harness-Sleeve] {hid} 피복 삭제 후 원본 케이블 높이로 복원 완료 (바닥 밀착)"),
                );
            }
        }
    }
    if !in_preview {
        save_harness_record_checked(hid, rec.clone(), in_preview)?;
    }

    Ok((rm_set.len(), feats_deleted, if removed_bodies.is_empty() { del_bodies } else { removed_bodies }))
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

fn is_valid_sleeve_kind(kind: &str) -> bool {
    matches!(
        kind,
        "heat_shrink"
            | "braided_mesh"
            | "corrugated_loom"
            | "panel_grommet"
            | "spot_tape_pitch"
            | "ties_only"
            | "tape_wrap"
            | "marker_white"
            | "spiral_wrap"
    )
}

fn normalize_swatch_color(raw: &str) -> Option<&'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "auto" => Some("auto"),
        "black" | "bk" => Some("black"),
        "gray" | "grey" | "gy" => Some("gray"),
        "white" | "wh" => Some("white"),
        "red" | "rd" => Some("red"),
        "orange" | "og" => Some("orange"),
        "yellow" | "yl" => Some("yellow"),
        "green" | "gn" => Some("green"),
        "blue" | "bl" => Some("blue"),
        "purple" | "violet" | "pu" => Some("purple"),
        "brown" | "br" => Some("brown"),
        "pink" | "pk" => Some("pink"),
        "sky" | "sb" => Some("sky"),
        _ => None,
    }
}

fn is_valid_tie_layout_mode(mode: &str) -> bool {
    matches!(mode, "pitch" | "count")
}

fn is_valid_corrugated_spec(spec: &str) -> bool {
    matches!(
        spec,
        "auto"
            | "col_7"
            | "col_10"
            | "col_13"
            | "col_15"
            | "ks_16"
            | "ks_22"
            | "ks_28"
            | "ks_36"
            | "ks_42"
            | "manual"
    )
}

pub(crate) fn update_sleeve_dialog_fields(values_str: &str) -> Result<String, PluginError> {
    use std::cell::RefCell;
    thread_local! {
        static LAST_SLEEVE_LOAD_SIG: RefCell<String> = const { RefCell::new(String::new()) };
        static LAST_SLEEVE_KIND: RefCell<String> = const { RefCell::new(String::new()) };
    }

    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let action = vals.get("action").and_then(|v| v.as_str()).unwrap_or("add");
    let target_harness: Vec<Value> = vals
        .get("target_harness")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let manual_id = vals.get("harness_id").and_then(|v| v.as_str()).unwrap_or("");
    let sleeve_target_raw = vals.get("sleeve_target").and_then(|v| v.as_str()).unwrap_or("");
    let sleeve_index_val = vals.get("sleeve_index").and_then(|v| v.as_u64()).unwrap_or(0) as u32;
    let map = load_harness_records();
    let mut patch = serde_json::Map::new();
    let set_both = |p: &mut serde_json::Map<String, Value>, k: &str, v: Value| {
        p.insert(k.to_string(), json!({ "default": v.clone(), "value": v }));
    };

    if matches!(action, "delete" | "delete_all") {
        for fk in [
            "sleeve_kind",
            "corrugated_spec",
            "corrugated_od_mm",
            "corrugated_pitch_mm",
            "sleeve_color",
            "start_pct",
            "end_pct",
            "wall_thickness_mm",
            "auto_adjust_floor_height",
            "apply_sleeve_bend_radius",
            "sleeve_bend_radius_mm",
            "include_ties_on_sleeve",
            "tie_layout_mode",
            "add_ties_pitch_mm",
            "tie_count",
            "tie_width_mm",
            "tie_thickness_mm",
            "add_tie_head",
            "tie_head_angle_deg",
            "hide_helper_sketches",
        ] {
            patch.insert(fk.to_string(), json!({ "visible": false }));
        }
    }
    if let Some((hid, rec)) = resolve_harness_selection(&target_harness, manual_id, &map) {
        let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(6.0);
        let len = rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let sleeves = rec.get("sleeves").and_then(|v| v.as_array()).cloned().unwrap_or_default();
        let clicked_sl = find_clicked_sleeve_index(&target_harness, &rec);
        let sl_summary = format_sleeves_list_short(&rec);

        if hid.chars().count() <= 120 {
            patch.insert("harness_id".to_string(), json!({ "value": hid }));
        }

        let sl_choices = build_sleeve_dropdown_choices(&rec);
        let sl_valid = sl_choices
            .iter()
            .any(|c| c.get("const").and_then(|v| v.as_str()) == Some(sleeve_target_raw));
        let eff_sleeve_target = if sl_valid { sleeve_target_raw } else { "" };
        if !sleeve_target_raw.is_empty() && !sl_valid {
            set_both(&mut patch, "sleeve_target", json!(""));
        }
        crate::harness_mod::merge_field_choices(&mut patch, "sleeve_target", sl_choices, 120);
        enforce_choices_and_value_bounds(&mut patch, "sleeve_target", 120);

        let eff_idx_opt = if !sleeves.is_empty() {
            Some(resolve_sleeve_target_idx(
                eff_sleeve_target,
                sleeve_index_val,
                &target_harness,
                &rec,
                sleeves.len(),
            ))
        } else {
            None
        };

        if let Some(cidx) = clicked_sl {
            patch.insert(
                "sleeve_index".to_string(),
                json!({ "default": ((cidx + 1) as u64).clamp(1, 20) }),
            );
        }

        // v1.6.0: fresh-sandbox에서는 vals.get("selected_info")로 현재 선택된 (hid, 피복 #) 여부를 무상태 판별하고,
        // selected_info가 생략된 단위 테스트(test_v150 / test_v136)에서만 thread_local! 폴백 사용.
        let sel_info_opt = vals.get("selected_info").and_then(|v| v.as_str());
        if action == "replace" {
            if let Some(tidx) = eff_idx_opt {
                let sl_rec_opt = sleeves.get(tidx);
                let sig_meta = sl_rec_opt
                    .map(|sl| {
                        format!(
                            "{}:{}:{:.1}:{:.1}",
                            sl.get("kind").and_then(|v| v.as_str()).unwrap_or(""),
                            sl.get("color").and_then(|v| v.as_str()).unwrap_or("auto"),
                            sl.get("start_pct").and_then(|v| v.as_f64()).unwrap_or(0.0),
                            sl.get("end_pct").and_then(|v| v.as_f64()).unwrap_or(100.0),
                        )
                    })
                    .unwrap_or_default();
                let load_sig = format!("{hid}#{tidx}:{sig_meta}");
                let need_load = if let Some(sel_info) = sel_info_opt {
                    let expected_prefix = format!("{hid} | 피복 #{} ", tidx + 1);
                    let is_new_or_switched = !sel_info.starts_with(&expected_prefix);
                    LAST_SLEEVE_LOAD_SIG.with(|c| *c.borrow_mut() = load_sig.clone());
                    is_new_or_switched
                } else {
                    LAST_SLEEVE_LOAD_SIG.with(|c| {
                        let prev = c.borrow().clone();
                        if prev != load_sig {
                            *c.borrow_mut() = load_sig.clone();
                            true
                        } else {
                            false
                        }
                    })
                };
                if need_load {
                    if let Some(sl) = sleeves.get(tidx) {
                        if let Some(k) = sl.get("kind").and_then(|v| v.as_str()) {
                            if !k.starts_with("shared_") && is_valid_sleeve_kind(k) {
                                set_both(&mut patch, "sleeve_kind", json!(k));
                            }
                        }
                        if let Some(norm_col) = sl
                            .get("color")
                            .and_then(|v| v.as_str())
                            .and_then(normalize_swatch_color)
                        {
                            set_both(&mut patch, "sleeve_color", json!(norm_col));
                        }
                        if let Some(s0) = sl.get("start_pct").and_then(|v| v.as_f64()).filter(|v| v.is_finite()) {
                            set_both(&mut patch, "start_pct", json!(s0.clamp(0.0, 99.0)));
                        }
                        if let Some(s1) = sl.get("end_pct").and_then(|v| v.as_f64()).filter(|v| v.is_finite()) {
                            set_both(&mut patch, "end_pct", json!(s1.clamp(1.0, 100.0)));
                        }
                        if let Some(w) = sl
                            .get("wall_thickness_mm")
                            .or_else(|| sl.get("wall_mm"))
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite())
                        {
                            set_both(&mut patch, "wall_thickness_mm", json!(w.clamp(0.1, 10.0)));
                        }
                        let lm_raw = sl.get("tie_layout_mode").and_then(|v| v.as_str()).unwrap_or("pitch");
                        let lm = if is_valid_tie_layout_mode(lm_raw) { lm_raw } else { "pitch" };
                        set_both(&mut patch, "tie_layout_mode", json!(lm));
                        let pitch = sl
                            .get("add_ties_pitch_mm")
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite())
                            .unwrap_or(0.0);
                        set_both(&mut patch, "add_ties_pitch_mm", json!(pitch.clamp(0.0, 500.0)));
                        let tc = sl.get("tie_count").and_then(|v| v.as_u64()).unwrap_or(0);
                        if tc > 0 {
                            set_both(&mut patch, "tie_count", json!(tc.clamp(1, 50)));
                        }
                        let k_str = sl.get("kind").and_then(|v| v.as_str()).unwrap_or("");
                        let inc_ties = sl
                            .get("include_ties_on_sleeve")
                            .and_then(|v| v.as_bool())
                            .unwrap_or_else(|| {
                                is_pipe_sleeve_kind(k_str)
                                    && (pitch >= 5.0 || (lm == "count" && tc > 0))
                            });
                        set_both(&mut patch, "include_ties_on_sleeve", json!(inc_ties));
                        let tw = sl
                            .get("tie_width_mm")
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite())
                            .unwrap_or(0.0);
                        set_both(&mut patch, "tie_width_mm", json!(tw.clamp(0.0, 50.0)));
                        let tt = sl
                            .get("tie_thickness_mm")
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite())
                            .unwrap_or(0.0);
                        set_both(&mut patch, "tie_thickness_mm", json!(tt.clamp(0.0, 10.0)));
                        let ah = sl.get("add_tie_head").and_then(|v| v.as_bool()).unwrap_or(true);
                        set_both(&mut patch, "add_tie_head", json!(ah));
                        let ha = sl
                            .get("tie_head_angle_deg")
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite())
                            .unwrap_or(0.0);
                        set_both(&mut patch, "tie_head_angle_deg", json!(ha.clamp(0.0, 360.0)));
                        let cs_raw = sl.get("corrugated_spec").and_then(|v| v.as_str()).unwrap_or("auto");
                        if is_valid_corrugated_spec(cs_raw) {
                            set_both(&mut patch, "corrugated_spec", json!(cs_raw));
                        }
                        let cod = sl
                            .get("corrugated_od_mm")
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite())
                            .unwrap_or(0.0);
                        set_both(&mut patch, "corrugated_od_mm", json!(cod.clamp(0.0, 200.0)));
                        let cp = sl
                            .get("corrugated_pitch_mm")
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite())
                            .unwrap_or(0.0);
                        set_both(&mut patch, "corrugated_pitch_mm", json!(cp.clamp(0.0, 50.0)));
                        LAST_SLEEVE_KIND.with(|ck| *ck.borrow_mut() = k_str.to_string());
                    }
                } else {
                    let cur_k = vals.get("sleeve_kind").and_then(|v| v.as_str()).unwrap_or("heat_shrink");
                    let prev_k_opt = LAST_SLEEVE_KIND.with(|ck| {
                        let prev = ck.borrow().clone();
                        if prev != cur_k {
                            *ck.borrow_mut() = cur_k.to_string();
                            Some(prev)
                        } else {
                            None
                        }
                    });
                    if let Some(prev_k) = prev_k_opt {
                        let rec_w = recommended_sleeve_wall_mm(cur_k);
                        let skip_initial_default = prev_k.is_empty() && (rec_w - 0.50).abs() < 1e-6;
                        if !skip_initial_default && is_pipe_sleeve_kind(cur_k) && cur_k != "corrugated_loom" {
                            set_both(&mut patch, "wall_thickness_mm", json!(rec_w));
                        }
                    }
                }
            }
        } else {
            LAST_SLEEVE_LOAD_SIG.with(|c| c.borrow_mut().clear());
            if !matches!(action, "delete" | "delete_all") {
                let cur_k = vals.get("sleeve_kind").and_then(|v| v.as_str()).unwrap_or("heat_shrink");
                let prev_k_opt = LAST_SLEEVE_KIND.with(|ck| {
                    let prev = ck.borrow().clone();
                    if prev != cur_k {
                        *ck.borrow_mut() = cur_k.to_string();
                        Some(prev)
                    } else {
                        None
                    }
                });
                if let Some(prev_k) = prev_k_opt {
                    let rec_w = recommended_sleeve_wall_mm(cur_k);
                    let skip_initial_default = prev_k.is_empty() && (rec_w - 0.50).abs() < 1e-6;
                    if !skip_initial_default && is_pipe_sleeve_kind(cur_k) && cur_k != "corrugated_loom" {
                        set_both(&mut patch, "wall_thickness_mm", json!(rec_w));
                    }
                }
            } else {
                LAST_SLEEVE_KIND.with(|ck| ck.borrow_mut().clear());
            }
        }

        let cur_kind = vals.get("sleeve_kind").and_then(|v| v.as_str()).unwrap_or("heat_shrink");
        let cur_cspec = vals.get("corrugated_spec").and_then(|v| v.as_str()).unwrap_or("auto");
        let cur_cod = vals.get("corrugated_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let cur_cp = vals.get("corrugated_pitch_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let corr_hint = if cur_kind == "corrugated_loom" && !matches!(action, "delete" | "delete_all") {
            let (clbl, _, cod_eff, _, _, cp_eff, cwarn) =
                resolve_corrugated_dims(cur_cspec, cur_cod, cur_cp, od, 1.2);
            if let Some(w) = cwarn {
                format!(" | 주름관: {clbl}(외경 Ø{cod_eff:.1}, P{cp_eff:.1}mm · ⚠ {w})")
            } else {
                format!(" | 주름관: {clbl}(외경 Ø{cod_eff:.1}, P{cp_eff:.1}mm)")
            }
        } else if matches!(cur_kind, "ties_only" | "spot_tape_pitch") && !matches!(action, "delete" | "delete_all") {
            let s0_ui = vals.get("start_pct").and_then(|v| v.as_f64()).unwrap_or(10.0).clamp(0.0, 99.0);
            let s1_ui = vals.get("end_pct").and_then(|v| v.as_f64()).unwrap_or(90.0).clamp(s0_ui + 1.0, 100.0);
            let excl = if action == "replace" { eff_idx_opt } else { None };
            let mut max_eff = od;
            for k in 0..=4 {
                let pct = s0_ui + (s1_ui - s0_ui) * (k as f64 / 4.0);
                let eff = resolve_effective_od_at_pct(&sleeves, od, pct, excl);
                if eff > max_eff {
                    max_eff = eff;
                }
            }
            if max_eff > od + 0.05 {
                format!(" | 기존 피복 위 자동 외경 밀착(최대 Ø{max_eff:.1}mm)")
            } else {
                String::new()
            }
        } else {
            String::new()
        };
        let msg = match action {
            "replace" => {
                if sleeves.is_empty() {
                    format!("{hid} (Ø{od:.1}mm) | 교체할 기존 피복이 없습니다. 먼저 피복을 추가하세요.")
                } else if let Some(tidx) = eff_idx_opt {
                    format!("{hid} | 피복 #{} 선택됨 · {sl_summary}{corr_hint} → 색상만 바꾸면 즉시 반영!", tidx + 1)
                } else {
                    format!("{hid} | {sl_summary}{corr_hint} → 교체할 피복 선택 후 [피복 적용]")
                }
            }
            "delete" => {
                if sleeves.is_empty() {
                    format!("{hid} | 삭제할 보호 피복이 없습니다.")
                } else if let Some(tidx) = eff_idx_opt {
                    format!("{hid} | 피복 #{}만 삭제 (전선은 유지) · {sl_summary}", tidx + 1)
                } else {
                    format!("{hid} | {sl_summary} → 삭제할 피복 선택 후 [확인] (전선은 유지)")
                }
            }
            "delete_all" => {
                if sleeves.is_empty() {
                    format!("{hid} | 삭제할 보호 피복이 없습니다.")
                } else {
                    format!("{hid} | {sl_summary} 전체 삭제 준비 (부모 전선·단자는 그대로 유지)")
                }
            }
            _ => format!("선택됨: {hid} (Ø{od:.1}mm, {len:.0}mm) | {sl_summary}{corr_hint}"),
        };
        patch.insert(
            "selected_info".to_string(),
            json!({ "value": sanitize_dialog_text(&msg, 260) }),
        );
        let sl_hint = if sleeves.is_empty() {
            "현재 등록된 피복 없음".to_string()
        } else {
            sanitize_dialog_text(&format!("0=자동(최근) | {sl_summary}"), 220)
        };
        if let Some(obj) = patch.get_mut("sleeve_index").and_then(|v| v.as_object_mut()) {
            obj.insert("hint".to_string(), json!(sl_hint));
        } else {
            patch.insert("sleeve_index".to_string(), json!({ "hint": sl_hint }));
        }
    } else {
        LAST_SLEEVE_LOAD_SIG.with(|c| c.borrow_mut().clear());
        LAST_SLEEVE_KIND.with(|ck| ck.borrow_mut().clear());
        if !sleeve_target_raw.is_empty() {
            set_both(&mut patch, "sleeve_target", json!(""));
        }
        let empty_sl = vec![json!({ "const": "", "title": "(대상 하네스 미선택)" })];
        crate::harness_mod::merge_field_choices(&mut patch, "sleeve_target", empty_sl, 120);
        enforce_choices_and_value_bounds(&mut patch, "sleeve_target", 120);
        let hint = match action {
            "replace" | "delete" => format!("수정·삭제할 피복(또는 해당 전선)을 뷰포트에서 클릭하세요 (저장됨 {}개)", map.len()),
            "delete_all" => format!("피복을 모두 지울 전선을 뷰포트에서 클릭하세요 (저장됨 {}개)", map.len()),
            _ => format!("피복을 씌울 전선(또는 기존 피복)을 뷰포트에서 클릭하세요 (저장됨 {}개)", map.len()),
        };
        patch.insert(
            "selected_info".to_string(),
            json!({ "value": sanitize_dialog_text(&hint, 260) }),
        );
    }
    let h_choices = crate::harness_mod::build_harness_dropdown_choices(&map, None, manual_id, 120);
    crate::harness_mod::merge_field_choices(&mut patch, "harness_id", h_choices, 120);
    enforce_choices_and_value_bounds(&mut patch, "harness_id", 120);
    Ok(Value::Object(patch).to_string())
}

/// 대상 하네스의 **실제 전선/외피 바디(`CableSk`/`JacketSk`) 3D 경로**를 최우선 해석합니다.
/// 1) `cable_points` + `cable_route_kind` (v1.0.7+ 저장값 — 단자 후퇴·직선 동축 포함 실제 케이블 곡선)
/// 2) `jacket_sketch` 실시간 `sketch.inspect` 조회 (v1.0.6 이하 기존 하네스에서도 실제 `CableSk` 제어점 추출)
/// 3) 폴백: `spline_points` + `route_kind`
pub(crate) fn resolve_actual_cable_curve(rec: &Value) -> (Vec<[f64; 3]>, String) {
    let saved_cable_pts: Vec<[f64; 3]> = rec
        .get("cable_points")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(parse_vec3).collect())
        .unwrap_or_default();
    if saved_cable_pts.len() >= 2 {
        let rk = rec
            .get("cable_route_kind")
            .or_else(|| rec.get("route_kind"))
            .and_then(|v| v.as_str())
            .unwrap_or("control_spline_3d")
            .to_string();
        return (saved_cable_pts, rk);
    }

    // 기존 저장 하네스(v1.0.6 이하)에 `jacket_sketch`(CableSk/JacketSk)가 있으면 실시간 조회해 실제 경로와 100% 일치시킴
    if let Some(jsk) = rec.get("jacket_sketch").filter(|v| !v.is_null()) {
        if let Ok(insp) = run_cmd("sketch.inspect", json!({ "sketch": jsk })) {
            if let Some(wires) = insp.get("wires").and_then(|v| v.as_array()) {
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
                if ctrl_pts.len() >= 2 {
                    return (ctrl_pts, "control_spline_3d".to_string());
                }
                let mut fit_pts: Vec<[f64; 3]> = Vec::new();
                for w in wires {
                    if let Some(arr) = w.get("points").and_then(|p| p.as_array()) {
                        for item in arr {
                            if let Some(pt) = parse_vec3(item) {
                                fit_pts.push(pt);
                            }
                        }
                    }
                }
                if fit_pts.len() >= 2 {
                    return (fit_pts, "auto_spline_3d".to_string());
                }
            }
        }
    }

    let pts: Vec<[f64; 3]> = rec
        .get("spline_points")
        .or_else(|| rec.get("base_waypoints"))
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(parse_vec3).collect())
        .unwrap_or_default();
    let rk = rec
        .get("route_kind")
        .and_then(|v| v.as_str())
        .unwrap_or("auto_spline_3d")
        .to_string();
    (pts, rk)
}

fn is_sleeve_collinear(pts: &[[f64; 3]], tol_mm: f64) -> bool {
    if pts.len() <= 2 {
        return true;
    }
    let a = pts[0];
    let b = *pts.last().unwrap();
    let ab = vec_sub(b, a);
    let len = vec_len(ab);
    if len < 1e-6 {
        return true;
    }
    let dir = vec_scale(ab, 1.0 / len);
    for &p in &pts[1..(pts.len() - 1)] {
        let ap = vec_sub(p, a);
        let proj = vec_dot(ap, dir);
        let perp = vec_sub(ap, vec_scale(dir, proj));
        if vec_len(perp) > tol_mm {
            return false;
        }
    }
    true
}

/// 보호 피복용 균등 호장 밀집 샘플링 (`step ≈ 3.5 mm`, 10~48구간):
/// 3차 클램프 균일 B-스플라인(`sketch.spline3d.control_point`)에 전달했을 때
/// S자 오버슈트·커스프(Bad CurveCusp) 없이 실제 전선 중심선과 동축(오차 < 0.15 mm)을 유지합니다.
fn sample_dense_sleeve_subcurve(
    samples: &[[f64; 3]],
    cum_s: &[f64],
    frames: &[([f64; 3], [f64; 3], [f64; 3])],
    s_start: f64,
    s_end: f64,
) -> Vec<[f64; 3]> {
    let span = (s_end - s_start).abs();
    if span < 0.5 || samples.len() < 2 {
        return Vec::new();
    }
    let segs = ((span / 3.5).ceil() as usize).clamp(10, 48);
    let mut pts = Vec::with_capacity(segs + 1);
    for k in 0..=segs {
        let t = (k as f64) / (segs as f64);
        let s = s_start + (s_end - s_start) * t;
        let (p, _, _, _) = eval_curve_frame(samples, cum_s, frames, s);
        pts.push(p);
    }
    dedup_preserve_endpoints(&pts, 0.5)
}

/// 주름관/두꺼운 피복 적용 구간(`[lo_pct, hi_pct]`)에 맞춰 부모 케이블 중심선 제어점을
/// 양단 단자 위치(`0%`, `100%`) 및 직선 진출점(`pin_start`, `pin_end`)은 고정한 채
/// 코사인 완충 구간으로 부드럽게 상승 보정합니다.
fn lift_cable_curve_for_sleeve(
    pts: &[[f64; 3]],
    lo_pct: f64,
    hi_pct: f64,
    up: [f64; 3],
    lift: f64,
    pin_start: usize,
    pin_end: usize,
) -> Vec<[f64; 3]> {
    if pts.len() < 3 || lift <= 1e-4 {
        return pts.to_vec();
    }
    let mut cum = Vec::with_capacity(pts.len());
    cum.push(0.0_f64);
    for i in 1..pts.len() {
        let d = vec_len(vec_sub(pts[i], pts[i - 1]));
        cum.push(cum[i - 1] + d);
    }
    let total = *cum.last().unwrap_or(&0.0);
    if total < 1e-3 {
        return pts.to_vec();
    }
    let n = pts.len();
    let ramp = 8.0_f64;
    let lo_start = (lo_pct - ramp).max(0.0);
    let hi_end = (hi_pct + ramp).min(100.0);
    pts.iter()
        .enumerate()
        .map(|(i, &pt)| {
            if i < pin_start || i + pin_end >= n {
                return pt;
            }
            let pct = (cum[i] / total) * 100.0;
            let w = if pct >= lo_pct && pct <= hi_pct {
                1.0
            } else if pct > lo_start && pct < lo_pct {
                let t = ((pct - lo_start) / (lo_pct - lo_start).max(1e-3)).clamp(0.0, 1.0);
                0.5 - 0.5 * (t * std::f64::consts::PI).cos()
            } else if pct > hi_pct && pct < hi_end {
                let t = ((hi_end - pct) / (hi_end - hi_pct).max(1e-3)).clamp(0.0, 1.0);
                0.5 - 0.5 * (t * std::f64::consts::PI).cos()
            } else {
                0.0
            };
            vec_add(pt, vec_scale(up, lift * w))
        })
        .collect()
}

/// 양단 단자 위치 및 직선 진출점(`pin_start`, `pin_end`)은 고정한 채, 곡률반경이 `req_r_mm`보다 좁은
/// 급꺾임 구간을 국부 완충 스무딩(최대 24회)으로 부드럽게 완화합니다.
fn relax_curve_to_min_radius(
    pts: &[[f64; 3]],
    req_r_mm: f64,
    max_iters: usize,
    pin_start: usize,
    pin_end: usize,
) -> (Vec<[f64; 3]>, bool, Option<f64>, Option<f64>) {
    let n = pts.len();
    if n < 3 || !req_r_mm.is_finite() || req_r_mm < 2.0 {
        return (pts.to_vec(), false, None, None);
    }
    let discrete_r = |a: [f64; 3], b: [f64; 3], c: [f64; 3]| -> f64 {
        let ab = vec_sub(b, a);
        let bc = vec_sub(c, b);
        let ac = vec_sub(c, a);
        let la = vec_len(ab);
        let lb = vec_len(bc);
        let lc = vec_len(ac);
        let cross = [
            ab[1] * bc[2] - ab[2] * bc[1],
            ab[2] * bc[0] - ab[0] * bc[2],
            ab[0] * bc[1] - ab[1] * bc[0],
        ];
        let area2 = vec_len(cross);
        if area2 < 1e-6 || la < 1e-4 || lb < 1e-4 || lc < 1e-4 {
            f64::INFINITY
        } else {
            (la * lb * lc) / (2.0 * area2)
        }
    };
    let min_r_of = |cur: &[[f64; 3]]| -> Option<f64> {
        let mut best = f64::INFINITY;
        for i in 1..(cur.len() - 1) {
            let r = discrete_r(cur[i - 1], cur[i], cur[i + 1]);
            if r < best {
                best = r;
            }
        }
        if best.is_finite() { Some(best) } else { None }
    };

    let r_before = min_r_of(pts);
    let mut cur = pts.to_vec();
    let mut changed = false;

    for _ in 0..max_iters {
        let mut tight = vec![0.0_f64; n];
        let mut any_tight = false;
        for i in 1..(n - 1) {
            let r = discrete_r(cur[i - 1], cur[i], cur[i + 1]);
            if r < req_r_mm * 0.98 {
                any_tight = true;
                tight[i] = 1.0_f64;
                if i > 1 {
                    tight[i - 1] = tight[i - 1].max(0.5);
                }
                if i + 1 < n - 1 {
                    tight[i + 1] = tight[i + 1].max(0.5);
                }
            }
        }
        if !any_tight {
            break;
        }
        let mut next = cur.clone();
        let mut max_move = 0.0_f64;
        for i in 1..(n - 1) {
            if i < pin_start || i + pin_end >= n || tight[i] <= 0.0 {
                continue;
            }
            let mid = vec_scale(vec_add(cur[i - 1], cur[i + 1]), 0.5);
            let alpha = 0.35 * tight[i];
            let delta = vec_scale(vec_sub(mid, cur[i]), alpha);
            let dm = vec_len(delta);
            if dm > max_move {
                max_move = dm;
            }
            next[i] = vec_add(cur[i], delta);
        }
        if max_move > 0.02 {
            changed = true;
        }
        cur = next;
        if max_move < 0.02 {
            break;
        }
    }
    let r_after = min_r_of(&cur);
    (cur, changed, r_before, r_after)
}

/// 상승 보정된 중심선(`lifted_pts`)으로 부모 케이블 외피 바디를 동축 재생성해
/// 주름관/두꺼운 피복과 기존 케이블이 항상 정중앙 동축을 유지하도록 합니다.
fn rebuild_coaxial_parent_jacket_in_place(
    hid: &str,
    rec: &mut Value,
    lifted_pts: &[[f64; 3]],
    route_kind: &str,
    base_od: f64,
    run_id: u64,
    hide_sketches: bool,
) -> bool {
    let Some(old_jb) = rec
        .get("jacket_body")
        .or_else(|| rec.get("body"))
        .and_then(|v| v.as_str())
        .map(String::from)
        .filter(|s| !s.is_empty())
    else {
        return false;
    };
    let old_j_sk = rec.get("jacket_sketch").cloned().filter(|v| !v.is_null());
    let sk_name = format!("Harness3D_R{run_id}_{hid}_LiftCableSk");
    let body_name = format!("{old_jb}_L{run_id}");
    let Ok(sk_res) = run_cmd("sketch.create3d", json!({ "name": sk_name })) else {
        return false;
    };
    let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
    let pts_json: Vec<Value> = lifted_pts.iter().map(|q| json!([q[0], q[1], q[2]])).collect();
    let use_ctrl = route_kind == "control_spline_3d" && lifted_pts.len() >= 3;
    let draw_res = if use_ctrl {
        run_cmd("sketch.spline3d", json!({ "points": pts_json, "kind": "control" }))
            .or_else(|_| run_cmd("sketch.spline3d", json!({ "points": pts_json })))
    } else {
        run_cmd("sketch.spline3d", json!({ "points": pts_json }))
    };
    let fin_res = run_cmd("sketch.finish", json!({}));
    if sk_ref.is_string() {
        if let Ok(ref fin) = fin_res {
            if let Some(id) = extract_scalar_sketch_ref(fin).filter(|v| v.is_number()) {
                sk_ref = id;
            }
        }
    }
    let (Ok(crv), Ok(_)) = (draw_res, fin_res) else {
        discard_orphan_sketch(&sk_ref);
        return false;
    };
    let curves = extract_created_curves_3d(&crv);
    if curves.is_empty() {
        discard_orphan_sketch(&sk_ref);
        return false;
    }
    let Ok(pr) = run_cmd(
        "solid.pipe",
        json!({
            "path_sketch": sk_ref,
            "path": curves,
            "diameter": mm_expr(base_od.max(0.5)),
            "operation": "new",
            "name": format!("{body_name} Pipe"),
            "body_name": body_name
        }),
    ) else {
        discard_orphan_sketch(&sk_ref);
        return false;
    };
    let new_body = pr
        .get("created_bodies")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|v| v.as_str())
        .unwrap_or(&body_name)
        .to_string();
    let new_fid = pr.get("feature").and_then(|v| v.as_u64());
    let jcol_raw = rec.get("jacket_color").and_then(|v| v.as_str()).unwrap_or("auto");
    let jcol_hex = crate::specs::resolve_swatch_color_hex(jcol_raw).unwrap_or("#b8bcc4");
    let _ = run_cmd("appearance.assign", json!({ "bodies": [&new_body], "color": jcol_hex }));
    if hide_sketches {
        hide_sketches_in_browser(std::slice::from_ref(&sk_ref));
    }

    // 이전 외피 바디 피처 및 스케치 정리
    let mut del_feats: Vec<u64> = Vec::new();
    if let Ok(insp) = run_cmd("document.inspect", json!({ "bodies": "none" })) {
        if let Some(tl) = insp.get("timeline").and_then(|v| v.as_array()) {
            for item in tl {
                let creates_old = item
                    .get("created_bodies")
                    .and_then(|v| v.as_array())
                    .map(|arr| arr.iter().any(|b| b.as_str() == Some(old_jb.as_str())))
                    .unwrap_or(false);
                if creates_old {
                    if let Some(fid) = item.get("id").and_then(|v| v.as_u64()) {
                        push_unique_u64(&mut del_feats, fid);
                    }
                }
            }
        }
    }
    if let Some(ref osk) = old_j_sk {
        if let Some(sid) = osk.as_u64() {
            push_unique_u64(&mut del_feats, sid);
        }
    }
    if !del_feats.is_empty() {
        del_feats.sort_unstable();
        del_feats.reverse();
        let _ = run_cmd("timeline.delete", json!({ "features": del_feats }));
    }

    let mut all_b: Vec<String> = rec
        .get("all_bodies")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_str()).filter(|s| *s != old_jb.as_str()).map(String::from).collect())
        .unwrap_or_default();
    if !all_b.iter().any(|b| b == &new_body) {
        all_b.push(new_body.clone());
    }
    let mut own_f: Vec<u64> = rec
        .get("owned_features")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_u64()).filter(|id| !del_feats.contains(id)).collect())
        .unwrap_or_default();
    if let Some(sid) = sk_ref.as_u64() {
        push_unique_u64(&mut own_f, sid);
    }
    if let Some(fid) = new_fid {
        push_unique_u64(&mut own_f, fid);
    }
    let mut own_sk: Vec<Value> = rec
        .get("owned_sketches")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter(|s| old_j_sk.as_ref() != Some(*s)).cloned().collect())
        .unwrap_or_default();
    push_unique_val(&mut own_sk, &sk_ref);

    rec["jacket_body"] = json!(new_body);
    rec["body"] = json!(new_body);
    rec["jacket_sketch"] = sk_ref;
    rec["all_bodies"] = json!(all_b);
    rec["owned_features"] = json!(own_f);
    rec["owned_sketches"] = json!(own_sk);
    rec["cable_points"] = json!(lifted_pts);
    rec["spline_points"] = json!(lifted_pts);
    true
}

pub(crate) fn execute_add_sleeve(params: &str) -> Result<String, PluginError> {
    let p: AddSleeveParams = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;

    let in_preview = is_preview_mode();
    let map = load_harness_records();
    let (hid, mut rec) = resolve_harness_selection(&p.target_harness, &p.harness_id, &map)
        .ok_or_else(|| invalid_input("target_harness", "보호 피복을 적용/수정/삭제할 하네스(또는 피복)를 뷰포트에서 클릭하거나 ID를 입력해 주세요."))?;

    let sleeves_len = rec
        .get("sleeves")
        .and_then(|v| v.as_array())
        .map(|a| a.len())
        .unwrap_or(0);

    // 1) 보호 피복 삭제 (`delete` / `delete_all`)
    if p.action == "delete_all" {
        if sleeves_len == 0 {
            return Err(invalid_input("target_harness", format!("{hid}에 삭제할 보호 피복이 없습니다.")));
        }
        let all_idx: Vec<usize> = (0..sleeves_len).collect();
        let (del_cnt, feats_del, bodies_del) = remove_sleeve_entries(&hid, &mut rec, &all_idx, in_preview)?;
        log_msg(
            Level::Info,
            &format!("[Harness-Sleeve] {hid} 보호 피복 전체 삭제 완료: {del_cnt}개 ({feats_del}피처 / {}바디, 부모 전선 유지)", bodies_del.len()),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "delete_all_sleeves",
            "harness_id": hid,
            "deleted_count": del_cnt,
            "deleted_features_count": feats_del,
            "removed_bodies": bodies_del,
            "remaining_sleeves": 0
        })
        .to_string());
    }
    if p.action == "delete" {
        if sleeves_len == 0 {
            return Err(invalid_input("target_harness", format!("{hid}에 삭제할 보호 피복이 없습니다.")));
        }
        let target_idx = resolve_sleeve_target_idx(
            &p.sleeve_target,
            p.sleeve_index,
            &p.target_harness,
            &rec,
            sleeves_len,
        );
        let (del_cnt, feats_del, bodies_del) = remove_sleeve_entries(&hid, &mut rec, &[target_idx], in_preview)?;
        let rem = rec.get("sleeves").and_then(|v| v.as_array()).map(|a| a.len()).unwrap_or(0);
        log_msg(
            Level::Info,
            &format!("[Harness-Sleeve] {hid} 보호 피복 #{} 삭제 완료 ({feats_del}피처 / {}바디, 남은 피복 {rem}개)", target_idx + 1, bodies_del.len()),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "delete_sleeve",
            "harness_id": hid,
            "deleted_index": target_idx + 1,
            "deleted_count": del_cnt,
            "deleted_features_count": feats_del,
            "removed_bodies": bodies_del,
            "remaining_sleeves": rem
        })
        .to_string());
    }

    // 2) 기존 보호 피복 수정/교체 (`replace`):
    //    - 색상만 변경한 경우 형상 삭제·재생성 없이 `appearance.assign` 즉시 반영 (shared_* 포함!)
    //    - 규격·구간·타이 옵션 변경 시 기존 대상 피복 정리 후 즉시 재생성
    let mut replaced_idx_1based: Option<usize> = None;
    let mut replaced_feats_deleted = 0usize;
    if p.action == "replace" && sleeves_len > 0 {
        let target_idx = resolve_sleeve_target_idx(
            &p.sleeve_target,
            p.sleeve_index,
            &p.target_harness,
            &rec,
            sleeves_len,
        );
        if let Some(old_sl) = rec.get("sleeves").and_then(|v| v.as_array()).and_then(|a| a.get(target_idx)).cloned() {
            let old_kind = old_sl.get("kind").and_then(|v| v.as_str()).unwrap_or("heat_shrink");
            let old_col = old_sl.get("color").and_then(|v| v.as_str()).unwrap_or("auto");
            let old_s0 = old_sl.get("start_pct").and_then(|v| v.as_f64()).unwrap_or(10.0);
            let old_s1 = old_sl.get("end_pct").and_then(|v| v.as_f64()).unwrap_or(90.0);
            let old_wall = old_sl.get("wall_thickness_mm").or_else(|| old_sl.get("wall_mm")).and_then(|v| v.as_f64()).unwrap_or(1.2);
            let old_lm = old_sl.get("tie_layout_mode").and_then(|v| v.as_str()).unwrap_or("pitch");
            let old_pitch = old_sl.get("add_ties_pitch_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let old_tc = old_sl.get("tie_count").and_then(|v| v.as_u64()).unwrap_or(0) as u32;
            let old_tw = old_sl.get("tie_width_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let old_tt = old_sl.get("tie_thickness_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let old_ah = old_sl.get("add_tie_head").and_then(|v| v.as_bool()).unwrap_or(true);
            let old_ha = old_sl.get("tie_head_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let old_cs = old_sl.get("corrugated_spec").and_then(|v| v.as_str()).unwrap_or("auto");
            let old_cod = old_sl.get("corrugated_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let old_cp = old_sl.get("corrugated_pitch_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let new_lo = p.start_pct.clamp(0.0, 99.0);
            let new_hi = p.end_pct.clamp(new_lo + 1.0, 100.0);
            let new_wall = p.wall_thickness_mm.clamp(0.1, 10.0);
            let is_shared = old_kind.starts_with("shared_");
            let corr_same = p.sleeve_kind != "corrugated_loom"
                || (old_cs == p.corrugated_spec
                    && (old_cod - p.corrugated_od_mm).abs() < 0.05
                    && (old_cp - p.corrugated_pitch_mm).abs() < 0.05);
            let old_inc_ties = old_sl
                .get("include_ties_on_sleeve")
                .and_then(|v| v.as_bool())
                .unwrap_or_else(|| {
                    is_pipe_sleeve_kind(old_kind)
                        && (old_pitch >= 5.0 || (old_lm == "count" && old_tc > 0))
                });
            let tie_same = if is_pipe_sleeve_kind(&p.sleeve_kind) {
                old_inc_ties == p.include_ties_on_sleeve
                    && (!p.include_ties_on_sleeve
                        || (old_lm == p.tie_layout_mode
                            && (old_pitch - p.add_ties_pitch_mm).abs() < 0.05
                            && (old_lm != "count" || old_tc == p.tie_count)
                            && (old_tw - p.tie_width_mm).abs() < 0.02
                            && (old_tt - p.tie_thickness_mm).abs() < 0.02
                            && old_ah == p.add_tie_head
                            && (old_ha - p.tie_head_angle_deg).abs() < 0.1))
            } else {
                old_lm == p.tie_layout_mode
                    && (old_pitch - p.add_ties_pitch_mm).abs() < 0.05
                    && (old_lm != "count" || old_tc == p.tie_count)
                    && (old_tw - p.tie_width_mm).abs() < 0.02
                    && (old_tt - p.tie_thickness_mm).abs() < 0.02
                    && old_ah == p.add_tie_head
                    && (old_ha - p.tie_head_angle_deg).abs() < 0.1
            };
            let geom_same = is_shared
                || (old_kind == p.sleeve_kind
                    && corr_same
                    && (old_s0 - new_lo).abs() < 0.05
                    && (old_s1 - new_hi).abs() < 0.05
                    && (old_wall - new_wall).abs() < 0.02
                    && tie_same);
            if geom_same {
                let all_bodies: Vec<String> = rec
                    .get("all_bodies")
                    .and_then(|v| v.as_array())
                    .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
                    .unwrap_or_default();
                let target_bodies = sleeve_entry_bodies(&old_sl, &all_bodies);
                let eff_kind_for_col = old_kind.strip_prefix("shared_").unwrap_or(old_kind);
                let (_tag, default_hex, label_ko) = sleeve_style(eff_kind_for_col);
                let color_hex = crate::specs::resolve_swatch_color_hex(&p.sleeve_color).unwrap_or(default_hex);
                if !target_bodies.is_empty() {
                    let _ = run_cmd("appearance.assign", json!({ "bodies": target_bodies, "color": color_hex }));
                }
                if !in_preview {
                    if let Some(arr) = rec.get_mut("sleeves").and_then(|v| v.as_array_mut()) {
                        if let Some(entry) = arr.get_mut(target_idx) {
                            entry["color"] = json!(p.sleeve_color);
                        }
                    }
                    save_harness_record_inner(&hid, rec, in_preview);
                }
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Sleeve] {hid} 피복 #{}({label_ko}) 색상 즉시 변경: {old_col} -> {} ({color_hex}, {}바디 유지)",
                        target_idx + 1,
                        p.sleeve_color,
                        target_bodies.len()
                    ),
                );
                return Ok(json!({
                    "status": "ok",
                    "mode": "update_sleeve_color",
                    "harness_id": hid,
                    "replaced_index": target_idx + 1,
                    "sleeve_kind": old_kind,
                    "sleeve_color": p.sleeve_color,
                    "color_hex": color_hex,
                    "bodies": target_bodies,
                    "rebuilt": false
                })
                .to_string());
            }
        }
        let (_, fdel, _) = remove_sleeve_entries(&hid, &mut rec, &[target_idx], in_preview)?;
        replaced_idx_1based = Some(target_idx + 1);
        replaced_feats_deleted = fdel;
    }

    let (pts, route_kind) = resolve_actual_cable_curve(&rec);
    if pts.len() < 2 {
        return Err(invalid_input("target_harness", "대상 하네스에 경로 좌표가 없습니다."));
    }

    let (samples, cum_s) = sample_centerline_for_kind(&pts, &route_kind);
    let frames = compute_bishop_frames(&samples);
    let total_len = cum_s.last().copied().unwrap_or(0.0);
    if total_len < 3.0 {
        return Err(invalid_input("target_harness", "경로 길이가 너무 짧아 보호 피복을 생성할 수 없습니다."));
    }

    let lo_pct = p.start_pct.clamp(0.0, 99.0);
    let hi_pct = p.end_pct.clamp(lo_pct + 1.0, 100.0);
    let s0 = total_len * (lo_pct / 100.0);
    let s1 = total_len * (hi_pct / 100.0);
    let is_full_span = lo_pct <= 0.5 && hi_pct >= 99.5;
    let (mut span_pts, use_ctrl_spline) = if is_full_span && route_kind != "polyline_fillet" {
        // 전체 구간(0%~100%)은 실제 전선(CableSk)의 원본 곡선 제어점을 100% 그대로 복제 (0.000mm 완전 동축)
        (pts.clone(), route_kind == "control_spline_3d" && pts.len() >= 3)
    } else {
        // 부분 구간은 실제 전선 곡선 위를 균등 호장(~3.5mm)으로 밀집 샘플링해 제어점 B-스플라인으로 생성
        // (오버슈트·자가교차·Bad CurveCusp 원천 방지)
        let dense = sample_dense_sleeve_subcurve(&samples, &cum_s, &frames, s0, s1);
        let use_ctrl = dense.len() >= 3 && !is_sleeve_collinear(&dense, 0.05);
        (dense, use_ctrl)
    };
    if span_pts.len() < 2 {
        return Err(invalid_input("start_pct", "지정한 구간이 너무 짧습니다."));
    }

    let raw_base_od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(8.0);
    let single_od_rec = rec.get("single_core_od_mm").and_then(|v| v.as_f64()).unwrap_or(raw_base_od);
    let is_twin_rec = rec
        .get("twin_polarized_built")
        .and_then(|v| v.as_bool())
        .unwrap_or_else(|| {
            rec.get("all_bodies")
                .and_then(|v| v.as_array())
                .map(|a| a.iter().any(|x| x.as_str().map(|s| s.ends_with("_Pos_Red")).unwrap_or(false)))
                .unwrap_or(false)
        });
    let base_od = if is_twin_rec {
        let env = crate::specs::effective_twin_sleeve_base_od(single_od_rec, raw_base_od);
        log_msg(
            Level::Info,
            &format!("[Harness-Sleeve] 무외피 2선(적/흑) 폭 보정: 등가 배선 외경 Ø{raw_base_od:.1} → Ø{env:.1}mm"),
        );
        env
    } else {
        raw_base_od
    };
    let mut wall = p.wall_thickness_mm.clamp(0.1, 10.0);
    let mut sleeve_od = base_od + 2.0 * wall;
    let mut pipe_od = sleeve_od;
    let mut corr_pitch_eff = 0.0_f64;
    let mut corr_spec_label = String::new();
    let mut corr_spec_eff = p.corrugated_spec.clone();
    if p.sleeve_kind == "corrugated_loom" {
        let (clbl, cid, cod_eff, valley_od, cwall, cp_eff, cwarn) = resolve_corrugated_dims(
            &p.corrugated_spec,
            p.corrugated_od_mm,
            p.corrugated_pitch_mm,
            base_od,
            wall,
        );
        if let Some(w) = cwarn {
            log_msg(Level::Warn, &format!("[Harness-Loom] {w}"));
        }
        corr_spec_label = clbl;
        corr_spec_eff = cid;
        sleeve_od = cod_eff;
        pipe_od = valley_od;
        wall = cwall;
        corr_pitch_eff = cp_eff;
    }

    // v1.7.6: 바닥면 자동 상승 보정(floor_lift_mm)과 주름관·피복 최소 곡률반경 완화(sleeve_bend_radius_mm)를
    // 단일 작업 중심선(work_pts)에 함께 적용한 뒤 부모 케이블과 피복을 1회 동축 재생성합니다.
    let obs_mode_rec = rec
        .get("obstacle_mode")
        .and_then(|v| v.as_str())
        .unwrap_or("avoid_only")
        .to_string();
    let grav_dir_rec = rec
        .get("gravity_dir")
        .and_then(|v| v.as_str())
        .unwrap_or("nz")
        .to_string();
    let run_id = next_harness_run_id();
    let mut work_pts = pts.clone();
    let mut need_cable_rebuild = false;

    let has_start_term = rec
        .get("terminal_finish")
        .and_then(|v| v.as_str())
        .is_some_and(|s| s != "none" && !s.is_empty());
    let has_end_term_raw = rec
        .get("terminal_end_finish")
        .and_then(|v| v.as_str())
        .unwrap_or("same");
    let has_end_term = if has_end_term_raw == "same" {
        has_start_term
    } else {
        has_end_term_raw != "none" && !has_end_term_raw.is_empty()
    };
    let pin_s: usize = if has_start_term && work_pts.len() >= 5 { 2 } else { 1 };
    let pin_e: usize = if has_end_term && work_pts.len() >= 5 { 2 } else { 1 };

    let want_floor_lift = p.auto_adjust_floor_height
        && obs_mode_rec == "gravity_flush"
        && is_pipe_sleeve_kind(&p.sleeve_kind)
        && sleeve_od > base_od + 0.15;
    let floor_lift_mm = if want_floor_lift {
        let lift = ((sleeve_od - base_od) * 0.5).clamp(0.0, 100.0);
        let up = match grav_dir_rec.as_str() {
            "pz" => [0.0, 0.0, -1.0],
            "ny" => [0.0, 1.0, 0.0],
            "py" => [0.0, -1.0, 0.0],
            "nx" => [1.0, 0.0, 0.0],
            "px" => [-1.0, 0.0, 0.0],
            _ => [0.0, 0.0, 1.0],
        };
        work_pts = lift_cable_curve_for_sleeve(&work_pts, lo_pct, hi_pct, up, lift, pin_s, pin_e);
        need_cable_rebuild = true;
        (lift * 100.0).round() / 100.0
    } else {
        0.0
    };

    // v1.8.2: 장애물이 있는 경우(ignore_gravity가 아닌 경우) 무검사 중점 스무딩은 곡선을 보스 내부로
    // 당겨 파고듦을 유발하므로 비활성화하고, 대신 주름관 외경(sleeve_od) 기준 수평 장애물 회피를 수행합니다.
    let mut curve_relaxed = false;
    let sleeve_req_r_target = if p.apply_sleeve_bend_radius
        && is_pipe_sleeve_kind(&p.sleeve_kind)
        && (p.sleeve_bend_radius_mm >= 5.0 || sleeve_od > base_od + 0.15)
    {
        if p.sleeve_bend_radius_mm.is_finite() && p.sleeve_bend_radius_mm >= 5.0 {
            p.sleeve_bend_radius_mm.clamp(5.0, 500.0)
        } else {
            let mult = if p.sleeve_kind == "corrugated_loom" { 4.0 } else { 3.5 };
            let existing_r = rec.get("req_r_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            (sleeve_od * mult).max(existing_r)
        }
    } else {
        0.0
    };
    let obs_bodies_rec: Vec<String> = rec
        .get("obstacle_bodies")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
        .unwrap_or_default();
    let obs_clear_rec = rec
        .get("obstacle_clearance_mm")
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);
    let allow_blind_smooth = obs_mode_rec == "ignore_gravity" && obs_bodies_rec.is_empty();
    if allow_blind_smooth && sleeve_req_r_target >= 5.0 && work_pts.len() >= 3 {
        let (relaxed, did_relax, r_before, r_after) =
            relax_curve_to_min_radius(&work_pts, sleeve_req_r_target, 24, pin_s, pin_e);
        if did_relax {
            work_pts = relaxed;
            curve_relaxed = true;
            need_cable_rebuild = true;
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Loom] 주름관/피복 곡률반경 완화 적용(목표 R={sleeve_req_r_target:.1}mm): R_min {:.1}mm → {:.1}mm",
                    r_before.unwrap_or(0.0),
                    r_after.unwrap_or(0.0)
                ),
            );
        }
    } else if want_floor_lift && !in_preview && work_pts.len() >= 3 {
        use std::collections::HashSet;
        let own_bodies: Vec<String> = rec
            .get("all_bodies")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
            .unwrap_or_default();
        let self_excl: HashSet<&str> = own_bodies.iter().map(String::as_str).collect();
        let use_ctrl_avoid = route_kind == "control_spline_3d" && work_pts.len() >= 3;
        let (_chk, hits, _) = crate::harness_mod::avoid_scene_obstacles(
            &mut work_pts,
            use_ctrl_avoid,
            sleeve_od,
            &obs_bodies_rec,
            &self_excl,
            obs_clear_rec,
            pin_s,
            pin_e,
            if pin_s >= 2 { 6.0 } else { 3.5 },
            if pin_e >= 2 { 6.0 } else { 3.5 },
        );
        if hits > 0 {
            need_cable_rebuild = true;
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Loom] 주름관 외경(Ø{sleeve_od:.1}mm) 기준 수평 장애물 회피 적용: {hits}곳 보정"
                ),
            );
        }
        // v1.14.0: 기존 다른 하네스·보호피복(주름관/편조 등)과 겹치면 3D(X/Y/+Z) 코사인 벨로 자연 우회!
        let other_hs = crate::harness_mod::collect_other_harness_body_names(&self_excl);
        if !other_hs.is_empty() && obs_mode_rec != "ignore_gravity" {
            let pushed = crate::harness_mod::push_away_from_existing_harnesses_3d(
                &mut work_pts,
                &other_hs,
                sleeve_od * 0.5,
                obs_clear_rec,
                pin_s,
                pin_e,
            );
            if pushed > 0 {
                need_cable_rebuild = true;
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Loom] 기존 하네스·보호피복 {}개와 간섭 감지 → 3D 자연 우회 {pushed}곳 보정",
                        other_hs.len()
                    ),
                );
            }
        }
    }

    let mut cable_lifted = false;
    let eff_floor_lift_mm = if need_cable_rebuild && !in_preview {
        if !rec.get("orig_cable_points").is_some_and(|v| v.is_array()) {
            rec["orig_cable_points"] = json!(pts);
        }
        if rebuild_coaxial_parent_jacket_in_place(
            &hid,
            &mut rec,
            &work_pts,
            &route_kind,
            base_od,
            run_id,
            p.hide_helper_sketches,
        ) {
            cable_lifted = true;
            let (lsam, lcum) = sample_centerline_for_kind(&work_pts, &route_kind);
            let lfrm = compute_bishop_frames(&lsam);
            let ltot = lcum.last().copied().unwrap_or(0.0);
            let ls0 = ltot * (lo_pct / 100.0);
            let ls1 = ltot * (hi_pct / 100.0);
            span_pts = if is_full_span && route_kind != "polyline_fillet" {
                work_pts.clone()
            } else {
                sample_dense_sleeve_subcurve(&lsam, &lcum, &lfrm, ls0, ls1)
            };
            if floor_lift_mm > 0.0 {
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Sleeve] 주름관·기존 케이블 동축 높이 보정(+{floor_lift_mm:.2}mm, 방향={grav_dir_rec}): 외경 Ø{sleeve_od:.1}mm vs 심선 Ø{base_od:.1}mm"
                    ),
                );
            }
            floor_lift_mm
        } else {
            curve_relaxed = false;
            0.0
        }
    } else {
        curve_relaxed = false;
        0.0
    };
    let floor_lift_mm = eff_floor_lift_mm;
    let (tag, default_color_hex, label_ko) = sleeve_style(&p.sleeve_kind);
    let color_hex = crate::specs::resolve_swatch_color_hex(&p.sleeve_color).unwrap_or(default_color_hex);
    let sk_name = format!("Harness3D_R{run_id}_{tag}_SleeveSk");

    if p.sleeve_kind == "spiral_wrap" {
        let req_body = format!("{hid}_{tag}_R{run_id}");
        let spiral_pitch = (base_od * 1.15).clamp(8.0, 22.0);
        let (spiral_body, mut new_feats, mut new_sketches) =
            crate::route_edit_mod::build_helical_spiral_wrap_body(
                &span_pts,
                base_od,
                spiral_pitch,
                color_hex,
                &req_body,
                &sk_name,
            )?;
        let (ring_bs, ring_fs, ring_sks) = build_spiral_end_rings(
            &span_pts,
            base_od,
            color_hex,
            &req_body,
        );
        let mut new_bodies = vec![spiral_body.clone()];
        new_bodies.extend(ring_bs);
        for f in ring_fs { push_unique_u64(&mut new_feats, f); }
        for s in ring_sks { push_unique_val(&mut new_sketches, &s); }
        if p.hide_helper_sketches {
            hide_sketches_in_browser(&new_sketches);
        }
        let mut sleeves: Vec<Value> = rec
            .get("sleeves")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        let entry_val = json!({
            "kind": p.sleeve_kind,
            "label": label_ko,
            "color": p.sleeve_color,
            "start_pct": lo_pct,
            "end_pct": hi_pct,
            "start_mm": (s0 * 10.0).round() / 10.0,
            "end_mm": (s1 * 10.0).round() / 10.0,
            "length_mm": ((s1 - s0) * 10.0).round() / 10.0,
            "wall_thickness_mm": wall,
            "wall_mm": wall,
            "od_mm": sleeve_od,
            "sleeve_od_mm": sleeve_od,
            "pitch_mm": spiral_pitch,
            "body": spiral_body,
            "bodies": new_bodies,
            "features": new_feats,
            "sketches": new_sketches,
            "tie_count": 0
        });
        sleeves.push(entry_val);
        let mut all_b: Vec<String> = rec
            .get("all_bodies")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
            .unwrap_or_default();
        for b in &new_bodies {
            if !all_b.contains(b) {
                all_b.push(b.clone());
            }
        }
        let mut owned_f: Vec<u64> = rec
            .get("owned_features")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_u64()).collect())
            .unwrap_or_default();
        for f in new_feats.drain(..) {
            push_unique_u64(&mut owned_f, f);
        }
        let mut owned_s: Vec<Value> = rec
            .get("owned_sketches")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        for s in &new_sketches {
            push_unique_val(&mut owned_s, s);
        }
        if !in_preview {
            rec["all_bodies"] = json!(all_b);
            rec["owned_features"] = json!(owned_f);
            rec["owned_sketches"] = json!(owned_s);
            rec["sleeves"] = json!(sleeves);
            save_harness_record_inner(&hid, rec, in_preview);
        }
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Sleeve] {hid} 3D 나선형 스파이럴 랩 적용 완료: {spiral_body} ({lo_pct:.0}%~{hi_pct:.0}%, 양단 스프링링 {}개)",
                new_bodies.len().saturating_sub(1)
            ),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "add_sleeve_cover",
            "harness_id": hid,
            "sleeve_kind": p.sleeve_kind,
            "sleeve_color": p.sleeve_color,
            "body": spiral_body,
            "bodies": new_bodies,
            "replaced_index": replaced_idx_1based,
            "replaced_features_deleted": replaced_feats_deleted
        })
        .to_string());
    }

    let span_kind = if use_ctrl_spline { "control_spline_3d" } else { "auto_spline_3d" };
    let (span_samples, span_cum_s) = sample_centerline_for_kind(&span_pts, span_kind);
    let span_frames = compute_bishop_frames(&span_samples);
    let span_total = span_cum_s.last().copied().unwrap_or(0.0);

    let sleeve_req_r_mm = if sleeve_req_r_target >= 5.0 {
        let eff_r = sleeve_req_r_target;
        if let Some((actual_r, _)) = crate::strip_engine::compute_min_curvature_radius(&span_samples) {
            if actual_r < eff_r * 0.95 {
                log_msg(
                    Level::Warn,
                    &format!(
                        "[Harness-Loom] 피복 굽힘반경 주의: 실측 R={actual_r:.1}mm < 권장/지정 R_min={eff_r:.1}mm → DRC 검사 시 자동 반영됩니다."
                    ),
                );
            } else {
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Loom] 피복 굽힘반경 OK: 실측 R={actual_r:.1}mm >= 권장/지정 R_min={eff_r:.1}mm"
                    ),
                );
            }
        }
        (eff_r * 100.0).round() / 100.0
    } else {
        0.0
    };

    let mut new_feats: Vec<u64> = Vec::new();
    let mut new_sketches: Vec<Value> = Vec::new();
    let mut new_bodies: Vec<String> = Vec::new();
    let mut tie_bodies: Vec<String> = Vec::new();
    let sleeve_body: String;

    let mut tie_band_count = 0usize;
    let mut over_sleeve_count = 0usize;
    let existing_sleeves: Vec<Value> = rec
        .get("sleeves")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    if p.sleeve_kind == "panel_grommet" {
        // 패널 관통 고무 그로밋: 선택 구간 중앙에 이중 플랜지 + 오목 패널홈 넥 + 양단 테이퍼 립
        let (g_bs, g_fs, g_sks) = build_panel_grommet_group(
            &span_samples,
            &span_cum_s,
            &span_frames,
            span_total,
            base_od,
            wall,
            color_hex,
            &format!("{hid}_Grommet_R{run_id}"),
        );
        sleeve_body = g_bs
            .first()
            .cloned()
            .unwrap_or_else(|| format!("{hid}_Grommet_R{run_id}"));
        new_bodies.extend(g_bs);
        for f in g_fs { push_unique_u64(&mut new_feats, f); }
        for s in g_sks { push_unique_val(&mut new_sketches, &s); }
    } else if matches!(p.sleeve_kind.as_str(), "spot_tape_pitch" | "ties_only") {
        // 일정 간격/개수 2단 겹침 스팟 테이핑 또는 사실적 케이블타이(스트랩 + 래치 헤드 + 테이퍼 꼬리 팁) 단독 배치
        let is_tape = p.sleeve_kind == "spot_tape_pitch";
        let (band_w, band_th) = resolve_tie_dims(&p.sleeve_kind, p.tie_width_mm, p.tie_thickness_mm);
        let span_len = (s1 - s0).max(0.0);
        let fracs = resolve_tie_fracs(
            span_len,
            &p.tie_layout_mode,
            p.add_ties_pitch_mm,
            p.tie_count,
            Some(80.0),
        );
        for (i, frac) in fracs.iter().copied().enumerate() {
            if span_samples.len() < 2 {
                break;
            }
            let (origin, _t, u, v) =
                eval_curve_frame(&span_samples, &span_cum_s, &span_frames, span_total * frac);
            let global_pct = lo_pct + (hi_pct - lo_pct) * frac;
            let eff_od = resolve_effective_od_at_pct(&existing_sleeves, base_od, global_pct, None);
            if eff_od > base_od + 0.05 {
                over_sleeve_count += 1;
            }
            let b_nm = format!("{hid}_{tag}_R{run_id}_{}", i + 1);
            if is_tape {
                let (tbs, tfeats, tsks) = build_spot_tape_band_group(
                    origin, u, v, eff_od, band_w, band_th, color_hex, &b_nm,
                );
                if !tbs.is_empty() {
                    tie_band_count += 1;
                }
                for tb in tbs {
                    tie_bodies.push(tb.clone());
                    new_bodies.push(tb);
                }
                for f in tfeats { push_unique_u64(&mut new_feats, f); }
                for s in tsks { push_unique_val(&mut new_sketches, &s); }
            } else {
                match attach_cable_tie_on_frame_tracked(
                    origin,
                    u,
                    v,
                    eff_od,
                    band_w,
                    band_th,
                    p.add_tie_head,
                    p.tie_head_angle_deg,
                    color_hex,
                    &b_nm,
                ) {
                    Ok((tbs, tfeats, tsks)) => {
                        for tb in tbs {
                            tie_bodies.push(tb.clone());
                            new_bodies.push(tb);
                        }
                        tie_band_count += 1;
                        for f in tfeats { push_unique_u64(&mut new_feats, f); }
                        for s in tsks { push_unique_val(&mut new_sketches, &s); }
                    }
                    Err(e) => {
                        log_msg(Level::Warn, &format!("[Harness-Tie] {b_nm} 생성 실패: {e:?}"));
                    }
                }
            }
        }
        if new_bodies.is_empty() {
            return Err(invalid_input(
                "sleeve_kind",
                format!("{label_ko} 형상을 생성하지 못했습니다. 대상 배선 길이나 타이 옵션을 확인해 주세요."),
            ));
        }
        sleeve_body = tie_bodies
            .first()
            .cloned()
            .unwrap_or_else(|| format!("{hid}_{tag}_R{run_id}"));
    } else {
        let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let draw_res = if span_pts.len() == 2 || is_sleeve_collinear(&span_pts, 0.05) {
            let line_pts = vec![
                json!([span_pts[0][0], span_pts[0][1], span_pts[0][2]]),
                json!([span_pts[span_pts.len() - 1][0], span_pts[span_pts.len() - 1][1], span_pts[span_pts.len() - 1][2]]),
            ];
            run_cmd("sketch.line3d", json!({ "points": line_pts }))
        } else if use_ctrl_spline {
            let pts_json: Vec<Value> = span_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
            run_cmd("sketch.spline3d.control_point", json!({ "points": pts_json }))
        } else {
            let pts_json: Vec<Value> = span_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
            run_cmd("sketch.spline3d", json!({ "points": pts_json }))
        };
        let fin_res = run_cmd("sketch.finish", json!({}));
        let crv_val = draw_res?;
        let fin_val = fin_res?;
        if sk_ref.is_string() {
            if let Some(fin_id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                sk_ref = fin_id;
            }
        }
        let curves = extract_created_curves_3d(&crv_val);
        push_unique_val(&mut new_sketches, &sk_ref);
        if let Some(sid) = sk_ref.as_u64() {
            push_unique_u64(&mut new_feats, sid);
        }

        let req_body = format!("{hid}_{tag}_R{run_id}");
        let pipe_res = match run_cmd(
            "solid.pipe",
            json!({
                "path_sketch": sk_ref,
                "path": curves,
                "diameter": mm_expr(pipe_od),
                "wall": mm_expr(wall),
                "operation": "new",
                "name": format!("{req_body} Pipe"),
                "body_name": req_body
            }),
        ) {
            Ok(v) => v,
            Err(hollow_err) => {
                // 좁은 3D 굴곡 구간에서 중공 내벽 스윕이 SMLib 검사에 걸릴 경우 외경 동일 솔리드 피복으로 안전 폴백
                log_msg(
                    Level::Warn,
                    &format!(
                        "[Harness-Sleeve] 중공 피복 스윕 실패({hollow_err:?}) -> 외경(Ø{pipe_od:.2}mm) 솔리드 피복으로 자동 전환합니다."
                    ),
                );
                run_cmd(
                    "solid.pipe",
                    json!({
                        "path_sketch": sk_ref,
                        "path": curves,
                        "diameter": mm_expr(pipe_od),
                        "operation": "new",
                        "name": format!("{req_body} Pipe"),
                        "body_name": req_body
                    }),
                )?
            }
        };

        sleeve_body = pipe_res
            .get("created_bodies")
            .and_then(|v| v.as_array())
            .and_then(|a| a.first())
            .and_then(|v| v.as_str())
            .unwrap_or(&req_body)
            .to_string();
        let _ = run_cmd("appearance.assign", json!({ "bodies": [&sleeve_body], "color": color_hex }));
        new_bodies.push(sleeve_body.clone());
        if let Some(fid) = pipe_res.get("feature").and_then(|v| v.as_u64()) {
            push_unique_u64(&mut new_feats, fid);
        }

        // v1.4.0: 피복 종류별 고유 3D 시각 특징 적용 (주름관 리브, 편조 교차 나선, 테이프 겹침선, 열수축/마커 트림 링)
        let (sig_bs, sig_fs, sig_sks, rib_cnt) = build_sleeve_signature_details(
            &p.sleeve_kind,
            &span_pts,
            &span_samples,
            &span_cum_s,
            &span_frames,
            span_total,
            pipe_od,
            sleeve_od,
            corr_pitch_eff,
            color_hex,
            &sleeve_body,
        );
        for b in sig_bs { new_bodies.push(b); }
        for f in sig_fs { push_unique_u64(&mut new_feats, f); }
        for s in sig_sks { push_unique_val(&mut new_sketches, &s); }
        if p.sleeve_kind == "corrugated_loom" {
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Loom] {hid} 주름관 형상 적용: {corr_spec_label} | 외경 Ø{sleeve_od:.1}mm / 골 Ø{pipe_od:.1}mm | 피치 {corr_pitch_eff:.1}mm | 리브 {rib_cnt}개"
                ),
            );
        }

        // 선택: `include_ties_on_sleeve` 토글이 켜진 경우에만 피복 위 케이블타이 동시 생성 (데이텀 평면 미생성)
        let span_len = (s1 - s0).max(0.0);
        let fracs = if p.include_ties_on_sleeve {
            resolve_tie_fracs(
                span_len,
                &p.tie_layout_mode,
                p.add_ties_pitch_mm,
                p.tie_count,
                None,
            )
        } else {
            Vec::new()
        };
        if !fracs.is_empty() && span_samples.len() >= 2 {
            let (tw, tt) = resolve_tie_dims("ties_only", p.tie_width_mm, p.tie_thickness_mm);
            for (i, frac) in fracs.iter().copied().enumerate() {
                let (origin, _t, u, v) =
                    eval_curve_frame(&span_samples, &span_cum_s, &span_frames, span_total * frac);
                if let Ok((tbs, tfeats, tsks)) = attach_cable_tie_on_frame_tracked(
                    origin,
                    u,
                    v,
                    sleeve_od,
                    tw,
                    tt,
                    p.add_tie_head,
                    p.tie_head_angle_deg,
                    "#1a1c1e",
                    &format!("{sleeve_body}_Tie{}", i + 1),
                ) {
                    for tb in tbs {
                        tie_bodies.push(tb.clone());
                        new_bodies.push(tb);
                    }
                    tie_band_count += 1;
                    for f in tfeats {
                        push_unique_u64(&mut new_feats, f);
                    }
                    for s in tsks {
                        push_unique_val(&mut new_sketches, &s);
                    }
                }
            }
        }
    }

    if p.hide_helper_sketches {
        hide_sketches_in_browser(&new_sketches);
    }

    // 부모 하네스 레코드에 피복 정보·바디·피처 병합 (삭제 및 BOM 자동 연동)
    if !in_preview {
        // v1.8.3: 리브/타이 등 바디가 4개 이상인 피복은 browser.group 단일 폴더로 묶고,
        //         피처가 2개 이상인 모든 보호피복은 timeline.group으로 피처 트리·기록(타임라인)도 단일 폴더로 묶기
        let sleeve_body_group = if new_bodies.len() >= 4 {
            crate::harness_mod::group_harness_bodies(&sleeve_body, &new_bodies, in_preview)
        } else {
            None
        };
        let disp_lbl = crate::harness_mod::harness_display_label(&hid, &rec);
        let sleeve_timeline_group = if new_feats.len() >= 2 {
            group_harness_timeline(&format!("{disp_lbl} · {label_ko}"), &new_feats, in_preview)
        } else {
            None
        };
        let mut all_bodies: Vec<String> = rec
            .get("all_bodies")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
            .unwrap_or_default();
        for b in &new_bodies {
            if !all_bodies.iter().any(|x| x == b) {
                all_bodies.push(b.clone());
            }
        }
        let mut owned_feats: Vec<u64> = rec
            .get("owned_features")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_u64()).collect())
            .unwrap_or_default();
        for f in &new_feats {
            push_unique_u64(&mut owned_feats, *f);
        }
        let mut owned_sks: Vec<Value> = rec
            .get("owned_sketches")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        for s in &new_sketches {
            push_unique_val(&mut owned_sks, s);
        }
        let mut sleeves: Vec<Value> = rec
            .get("sleeves")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        sleeves.push(json!({
            "kind": p.sleeve_kind,
            "label": label_ko,
            "color": p.sleeve_color,
            "body": sleeve_body,
            "body_group": sleeve_body_group,
            "timeline_group": sleeve_timeline_group,
            "bodies": new_bodies,
            "features": new_feats,
            "sketches": new_sketches,
            "od_mm": sleeve_od,
            "wall_thickness_mm": wall,
            "start_pct": lo_pct,
            "end_pct": hi_pct,
            "start_mm": (s0 * 10.0).round() / 10.0,
            "end_mm": (s1 * 10.0).round() / 10.0,
            "length_mm": ((s1 - s0) * 10.0).round() / 10.0,
            "include_ties_on_sleeve": is_pipe_sleeve_kind(&p.sleeve_kind) && p.include_ties_on_sleeve,
            "tie_layout_mode": p.tie_layout_mode,
            "add_ties_pitch_mm": p.add_ties_pitch_mm,
            "tie_count": if is_pipe_sleeve_kind(&p.sleeve_kind) && !p.include_ties_on_sleeve {
                0
            } else if p.tie_layout_mode == "count" && p.tie_count > 0 {
                p.tie_count as usize
            } else {
                tie_band_count
            },
            "tie_width_mm": p.tie_width_mm,
            "tie_thickness_mm": p.tie_thickness_mm,
            "add_tie_head": p.add_tie_head,
            "tie_head_angle_deg": p.tie_head_angle_deg,
            "corrugated_spec": if p.sleeve_kind == "corrugated_loom" { corr_spec_eff.clone() } else { p.corrugated_spec.clone() },
            "corrugated_od_mm": p.corrugated_od_mm,
            "corrugated_pitch_mm": p.corrugated_pitch_mm,
            "valley_od_mm": pipe_od,
            "floor_lift_mm": floor_lift_mm,
            "auto_adjust_floor_height": p.auto_adjust_floor_height,
            "apply_sleeve_bend_radius": p.apply_sleeve_bend_radius,
            "sleeve_bend_radius_mm": p.sleeve_bend_radius_mm,
            "curve_relaxed": curve_relaxed,
            "sleeve_req_r_mm": sleeve_req_r_mm
        }));
        rec["all_bodies"] = json!(all_bodies);
        rec["owned_features"] = json!(owned_feats);
        rec["owned_sketches"] = json!(owned_sks);
        rec["sleeves"] = json!(sleeves);
        save_harness_record_inner(&hid, rec, in_preview);
    }

    let action_lbl = if let Some(ri) = replaced_idx_1based {
        format!("피복 #{ri} 교체(이전 {replaced_feats_deleted}피처 삭제) → ")
    } else {
        String::new()
    };
    let over_note = if over_sleeve_count > 0 {
        format!(", 기존 피복 위 밀착 {over_sleeve_count}개")
    } else {
        String::new()
    };
    log_msg(
        Level::Info,
        &format!(
            "[Harness-Sleeve] {hid}에 {action_lbl}{label_ko}({sleeve_body}, Ø{sleeve_od:.1}mm, {:.1}~{:.1}mm, 길이 {:.1}mm, 타이 {}개{over_note}) 적용 완료",
            s0,
            s1,
            s1 - s0,
            tie_bodies.len()
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": if replaced_idx_1based.is_some() { "replace_sleeve_cover" } else { "add_sleeve_cover" },
        "harness_id": hid,
        "replaced_index": replaced_idx_1based,
        "sleeve_body": sleeve_body,
        "sleeve_kind": p.sleeve_kind,
        "sleeve_od_mm": sleeve_od,
        "floor_lift_mm": floor_lift_mm,
        "cable_lifted": cable_lifted,
        "curve_relaxed": curve_relaxed,
        "sleeve_req_r_mm": sleeve_req_r_mm,
        "start_mm": s0,
        "end_mm": s1,
        "length_mm": s1 - s0,
        "tie_bodies": tie_bodies
    })
    .to_string())
}

// ============================================================================
// 2. Y/T-분기 하네스 생성 & 분기 Y-부트 (`branch-harness`)
// ============================================================================

#[derive(Debug, Deserialize)]
struct BranchHarnessParams {
    #[serde(default)]
    parent_harness: Vec<Value>,
    #[serde(default)]
    parent_harness_id: String,
    /// `"end_continue"` (끝단 이어연결 100%, UI 기본) | `"start_continue"` (시작단 0%) | `"mid_branch"` (중간 Y/T-분기 5~95%)
    #[serde(default = "default_mid_branch")]
    attach_mode: String,
    #[serde(default = "default_branch_pct")]
    branch_at_pct: f64,
    #[serde(default)]
    branch_waypoints: Vec<Value>,
    #[serde(default = "default_wire_spec")]
    wire_spec: String,
    #[serde(default = "default_branch_cores")]
    wire_count: u32,
    /// 단심(`wire_count == 1`) 인출 색상: `"auto"`(다음 심선 순번 자동) 또는 `"RED"/"BLK"/"GRN"/...`
    #[serde(default = "default_auto")]
    core_color: String,
    #[serde(default = "default_true")]
    strip_end: bool,
    #[serde(default)]
    auto_strip_length: bool,
    #[serde(default = "default_strip_len")]
    strip_end_mm: f64,
    #[serde(default = "default_jacket_wall")]
    jacket_wall_mm: f64,
    #[serde(default = "default_strip_spread")]
    strip_spread_mm: f64,
    #[serde(default = "default_none")]
    terminal_finish: String,
    #[serde(default = "default_auto")]
    ring_bolt_size: String,
    #[serde(default = "default_auto")]
    terminal_orient: String,
    #[serde(default = "default_bolt_center")]
    terminal_anchor: String,
    #[serde(default = "default_terminal_len")]
    terminal_length_mm: f64,
    #[serde(default)]
    custom_name: String,
    #[serde(default = "default_auto")]
    start_conn_gender: String,
    #[serde(default = "default_auto")]
    end_conn_gender: String,
    #[serde(default = "default_true")]
    twin_polarized_no_jacket: bool,
    #[serde(default = "default_auto")]
    jacket_color: String,
    #[serde(default = "default_same")]
    terminal_end_finish: String,
    #[serde(default)]
    start_term_angle_deg: f64,
    #[serde(default = "default_auto")]
    end_term_orient: String,
    #[serde(default)]
    end_term_angle_deg: f64,
    #[serde(default)]
    end_mount_face: Vec<Value>,
    #[serde(default)]
    end_flip_face: bool,
    #[serde(default)]
    end_term_offset_mm: f64,
    #[serde(default = "default_vg_plug")]
    vg_conn_kind: String,
    #[serde(default = "default_auto")]
    vg_shell_size: String,
    #[serde(default = "default_true")]
    auto_bend_radius: bool,
    #[serde(default = "default_true")]
    add_y_boot: bool,
    #[serde(default = "default_true")]
    assign_colors: bool,
    #[serde(default)]
    hide_helper_sketches: bool,
    #[serde(default)]
    group_bodies: bool,
    #[serde(default)]
    group_timeline: bool,
    #[serde(default)]
    own_component: bool,
    #[serde(default)]
    to_port: String,
}

fn default_mid_branch() -> String { "mid_branch".to_string() }
fn default_vg_plug() -> String { "plug".to_string() }
fn default_branch_pct() -> f64 { 50.0 }
fn default_wire_spec() -> String { "kiv_1.5sq".to_string() }
fn default_branch_cores() -> u32 { 2 }
fn default_true() -> bool { true }
fn default_strip_len() -> f64 { 15.0 }
fn default_jacket_wall() -> f64 { 0.8 }
fn default_strip_spread() -> f64 { 1.5 }
fn default_none() -> String { "none".to_string() }
fn default_auto() -> String { "auto".to_string() }
fn default_bolt_center() -> String { "bolt_center".to_string() }
fn default_same() -> String { "same".to_string() }
fn default_terminal_len() -> f64 { 8.0 }

fn count_used_branch_cores(parent_rec: &Value) -> u32 {
    parent_rec
        .get("branches")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .map(|b| b.get("wire_count").and_then(|x| x.as_u64()).unwrap_or(1) as u32)
                .sum()
        })
        .unwrap_or(0)
}

fn resolve_branch_core_color(core_color: &str, core_idx: usize) -> (&'static str, &'static str) {
    let raw = core_color.trim();
    if !raw.is_empty() && !raw.eq_ignore_ascii_case("auto") {
        let up = raw.to_ascii_uppercase();
        if let Some(&(tag, hex)) = CORE_PALETTE.iter().find(|&&(t, _)| t == up) {
            return (tag, hex);
        }
        let mapped_tag = match raw.to_ascii_lowercase().as_str() {
            "red" => Some("RED"),
            "black" => Some("BLK"),
            "green" => Some("GRN"),
            "white" => Some("WHT"),
            "yellow" => Some("YEL"),
            "blue" => Some("BLU"),
            "orange" => Some("ORN"),
            "brown" => Some("BRN"),
            "purple" => Some("VIO"),
            "gray" | "grey" => Some("GRY"),
            "pink" => Some("PNK"),
            "sky" => Some("SKY"),
            _ => None,
        };
        if let Some(t) = mapped_tag {
            if let Some(&(tag, hex)) = CORE_PALETTE.iter().find(|&&(pt, _)| pt == t) {
                return (tag, hex);
            }
            if let Some(hex) = crate::specs::resolve_swatch_color_hex(raw) {
                return (t, hex);
            }
        }
    }
    CORE_PALETTE[core_idx % CORE_PALETTE.len()]
}

pub(crate) fn update_branch_dialog_fields(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let parent_sel: Vec<Value> = vals
        .get("parent_harness")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let manual_id = vals.get("parent_harness_id").and_then(|v| v.as_str()).unwrap_or("");
    let attach_mode = vals
        .get("attach_mode")
        .and_then(|v| v.as_str())
        .unwrap_or("end_continue");
    let pct = vals.get("branch_at_pct").and_then(|v| v.as_f64()).unwrap_or(50.0).clamp(5.0, 95.0);
    let map = load_harness_records();
    let mut patch = serde_json::Map::new();
    let wc_val = vals.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1);
    let tfin = vals.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let eorient = vals.get("end_term_orient").and_then(|v| v.as_str()).unwrap_or("auto");
    let show_orient = matches!(tfin, "ring_terminal" | "fork_terminal" | "vg95234_angle90");
    let is_vg = is_vg95234_finish(tfin);
    patch.insert("branch_at_pct".to_string(), json!({ "visible": matches!(attach_mode, "mid_branch" | "splice_1_to_n") }));
    patch.insert("core_color".to_string(), json!({ "visible": wc_val == 1 }));
    patch.insert("end_term_orient".to_string(), json!({ "visible": show_orient }));
    patch.insert("end_term_angle_deg".to_string(), json!({ "visible": show_orient && eorient == "custom" }));
    patch.insert("ring_bolt_size".to_string(), json!({ "visible": matches!(tfin, "ring_terminal" | "fork_terminal") }));
    if matches!(tfin, "ring_terminal" | "fork_terminal") {
        let br_spec = vals.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("kiv_1.5sq");
        let br_od = find_wire_resolved(br_spec).map(|w| w.od_mm).unwrap_or(2.8);
        let br_area = crate::specs::estimate_area_sq(br_spec, br_od);
        crate::specs::apply_terminal_bolt_dialog_patch(&mut patch, &vals, br_area, br_od, "none", tfin);
    }
    patch.insert("vg_conn_kind".to_string(), json!({ "visible": is_vg }));
    patch.insert("vg_shell_size".to_string(), json!({ "visible": is_vg }));
    patch.insert("strip_end".to_string(), json!({ "visible": wc_val >= 2 }));
    let mut rec_wire_spec: Option<String> = None;
    let mut resolved_parent_hid: Option<String> = None;
    if let Some((hid, rec)) = resolve_harness_selection(&parent_sel, manual_id, &map) {
        let len = rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let wc = rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1) as u32;
        let used = count_used_branch_cores(&rec);
        let rem = wc.saturating_sub(used);
        let (next_tag, _) = CORE_PALETTE[(used as usize) % CORE_PALETTE.len()];
        let wspec = rec.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("");
        if hid.chars().count() <= 80 {
            patch.insert("parent_harness_id".to_string(), json!({ "value": hid }));
        }
        resolved_parent_hid = Some(hid.clone());
        if let Some(w) = (!wspec.is_empty()).then(|| find_wire_resolved(wspec)).flatten() {
            rec_wire_spec = Some(w.id);
        }
        let info = match attach_mode {
            "end_continue" => format!(
                "부모: {hid} ({wc}심, {len:.0}mm) | 끝단 이어연결 | 연결 {used}/{wc}심 → 다음 #{next_idx}({next_tag}) · 잔여 {rem}심",
                next_idx = used + 1
            ),
            "start_continue" => format!(
                "부모: {hid} ({wc}심, {len:.0}mm) | 시작단 이어연결 | 연결 {used}/{wc}심 → 다음 #{next_idx}({next_tag}) · 잔여 {rem}심",
                next_idx = used + 1
            ),
            _ => {
                let br_mm = len * pct / 100.0;
                format!(
                    "부모: {hid} ({wc}심, {len:.1}mm) | 중간 분기 {pct:.0}%({br_mm:.1}mm) | 연결 {used}/{wc}심 · 잔여 {rem}심"
                )
            }
        };
        patch.insert(
            "selected_info".to_string(),
            json!({ "value": sanitize_dialog_text(&info, 260) }),
        );
    } else {
        patch.insert(
            "selected_info".to_string(),
            json!({ "value": sanitize_dialog_text(&format!("이어서 연결할 기존 하네스를 뷰포트에서 클릭하세요 (저장됨 {}개)", map.len()), 260) }),
        );
    }
    let p_choices = crate::harness_mod::build_harness_dropdown_choices(&map, None, manual_id, 80);
    crate::harness_mod::merge_field_choices(&mut patch, "parent_harness_id", p_choices, 80);
    enforce_choices_and_value_bounds(&mut patch, "parent_harness_id", 80);
    let sel_info = vals.get("selected_info").and_then(|v| v.as_str()).unwrap_or("");
    let force_load_record = if let (Some(hid), true) = (resolved_parent_hid.as_deref(), rec_wire_spec.is_some()) {
        let p_space = format!("부모: {hid} ");
        let p_paren = format!("부모: {hid}(");
        !(sel_info.starts_with(&p_space) || sel_info.starts_with(&p_paren))
    } else {
        false
    };
    crate::specs::apply_wire_family_dialog_patch_ex(
        &mut patch,
        &vals,
        rec_wire_spec.as_deref(),
        force_load_record,
    );
    Ok(Value::Object(patch).to_string())
}

pub(crate) fn execute_branch_harness(params: &str) -> Result<String, PluginError> {
    let p: BranchHarnessParams = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;

    let in_preview = is_preview_mode();
    let map = load_harness_records();
    let (parent_id, mut parent_rec) = resolve_harness_selection(&p.parent_harness, &p.parent_harness_id, &map)
        .ok_or_else(|| invalid_input("parent_harness", "이어서 연결할 기존 하네스를 뷰포트에서 클릭하거나 ID를 입력해 주세요."))?;

    let mut ctx = ResolveContext::default();
    let mut dest_wps: Vec<ResolvedWaypoint> = Vec::new();
    for (i, raw) in p.branch_waypoints.iter().enumerate() {
        if let Some(wp) = resolve_waypoint(raw, i, "center", "click", &mut ctx) {
            dest_wps.push(wp);
        } else if let Some(pt) = raw.get("point").and_then(parse_vec3) {
            dest_wps.push(ResolvedWaypoint {
                point: pt,
                normal: None,
                adjacent_normals: Vec::new(),
                edge_tangent: None,
                normal_is_outward: false,
                is_planar_face: false,
                body_name: None,
                label: format!("Dest{}", i + 1),
            });
        }
    }
    if dest_wps.is_empty() {
        return Err(invalid_input("branch_waypoints", "도착 구멍·면·경유점을 1개 이상 선택해 주세요."));
    }

    let parent_pts: Vec<[f64; 3]> = parent_rec
        .get("spline_points")
        .or_else(|| parent_rec.get("base_waypoints"))
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(parse_vec3).collect())
        .unwrap_or_default();
    if parent_pts.len() < 2 {
        return Err(invalid_input("parent_harness", "메인 하네스에 경로 좌표가 없습니다."));
    }

    let parent_wc = parent_rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1).max(1) as u32;
    let parent_od = parent_rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(6.0);
    let used_cores = count_used_branch_cores(&parent_rec);
    let is_single_core = p.wire_count <= 1;
    let is_end_cont = p.attach_mode == "end_continue";
    let is_start_cont = p.attach_mode == "start_continue";
    let is_continue = is_end_cont || is_start_cont;

    // 단심(1심) 인출은 외피 없이 깔끔한 단심 절연선으로, 방산용 연결기 또는 2심 이상 소묶음 연장은 외피(Jacket) 포함 케이블로 치수 계산
    let br_has_mil_od = crate::specs::is_military_connector_finish(&p.terminal_finish)
        || crate::specs::is_military_connector_finish(&p.terminal_end_finish);
    let use_jacket_sizing = br_has_mil_od || (!is_single_core && (p.strip_end || is_continue));
    let (tag, branch_od, single_core_od) = resolve_strip_specs(
        "wire",
        &p.wire_spec,
        p.wire_count,
        6.0,
        use_jacket_sizing,
        p.jacket_wall_mm,
    )?;

    let parent_kind = parent_rec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d");
    let (psamples, pcum_s) = sample_centerline_for_kind(&parent_pts, parent_kind);
    let pframes = compute_bishop_frames(&psamples);
    let p_total = pcum_s.last().copied().unwrap_or(0.0);

    let (s_break, break_pt, out_tan, u_mouth, v_mouth) = if is_end_cont {
        let (pt, tan, u, v) = eval_curve_frame(&psamples, &pcum_s, &pframes, p_total);
        (p_total, pt, tan, u, v)
    } else if is_start_cont {
        let (pt, tan, u, v) = eval_curve_frame(&psamples, &pcum_s, &pframes, 0.0);
        (0.0, pt, vec_scale(tan, -1.0), u, v)
    } else {
        let sb = p_total * (p.branch_at_pct.clamp(5.0, 95.0) / 100.0);
        let (pt, tan, u, v) = eval_curve_frame(&psamples, &pcum_s, &pframes, sb);
        (sb, pt, tan, u, v)
    };

    let run_id = next_harness_run_id();
    let hid = format!("H_R{run_id}");
    let area_sq = estimate_area_sq(&p.wire_spec, single_core_od);
    let req_r = find_wire_resolved(&p.wire_spec)
        .map(|w| w.req_radius_mm(branch_od, "fixed", 0.0))
        .unwrap_or(branch_od * 4.0);

    let _comp_scope = crate::harness_mod::ComponentScope::enter(
        p.own_component,
        &format!("H_R{run_id} · Branch"),
        in_preview,
    );

    // 도착 끝단 단자/커넥터 장착면 자동 감지 + 링/핀/VG95234 정밀 정렬
    let n_dest = dest_wps.len();
    let prev_for_end = if n_dest >= 2 { dest_wps[n_dest - 2].point } else { break_pt };
    let end_mount = resolve_end_termination_mount(
        "E",
        &p.terminal_finish,
        &dest_wps[n_dest - 1],
        prev_for_end,
        &p.end_mount_face,
        p.end_flip_face,
        &p.end_term_orient,
        p.end_term_angle_deg,
        p.end_term_offset_mm,
        area_sq,
        single_core_od,
        branch_od,
        p.wire_count,
        &p.ring_bolt_size,
        p.terminal_length_mm,
        2.0,
        &p.vg_conn_kind,
        &p.vg_shell_size,
        &p.end_conn_gender,
        run_id,
        p.hide_helper_sketches,
        in_preview,
        &mut ctx,
    )?;
    if let Some(anchor) = end_mount.wire_anchor {
        dest_wps[n_dest - 1].point = anchor;
    }

    // 출발점(부모 트렁크 접속점 + 겹침/심선 오프셋) + 곡률반경 보정 진출 + 경유점 + 도착 단자 진출
    let first_dest = dest_wps[0].point;
    let mut branch_pts: Vec<[f64; 3]> = Vec::with_capacity(n_dest + 6);
    if is_continue {
        let (ox, oy) = if is_single_core && parent_wc > 1 {
            let offsets = pack_core_offsets(
                (parent_wc as usize).clamp(1, 16),
                single_core_od,
                parent_od * 0.5,
            );
            let slot = offsets[(used_cores as usize) % offsets.len()];
            (slot[0], slot[1])
        } else {
            (0.0, 0.0)
        };
        let mouth_pt = vec_add(break_pt, vec_add(vec_scale(u_mouth, ox), vec_scale(v_mouth, oy)));
        let overlap_d = (if is_single_core { 2.5_f64 } else { 3.0_f64 }).min(p_total * 0.25);
        let p_in = vec_sub(mouth_pt, vec_scale(out_tan, overlap_d));
        branch_pts.push(p_in);
        branch_pts.push(mouth_pt);

        let span_s = dist3(mouth_pt, first_dest);
        if span_s > 6.0 {
            let to_first = vec_norm(vec_sub(first_dest, mouth_pt)).unwrap_or(out_tan);
            let turn_rad = vec_dot(out_tan, to_first).clamp(-1.0, 1.0).acos();
            let turn_deg = turn_rad.to_degrees();
            let lead_len = if p.auto_bend_radius && turn_deg > 12.0 {
                let bend_lead = req_r * (turn_rad * 0.5).tan().clamp(0.35, 1.25);
                bend_lead.max(12.0).min(span_s * 0.42)
            } else {
                (span_s * 0.22).clamp(8.0, 22.0)
            };
            let p_stub = vec_add(mouth_pt, vec_scale(out_tan, lead_len));
            branch_pts.push(p_stub);
            if p.auto_bend_radius && turn_deg > 70.0 && span_s > lead_len * 2.1 {
                let lat_raw = vec_sub(to_first, vec_scale(out_tan, vec_dot(to_first, out_tan)));
                if let Some(lat) = vec_norm(lat_raw) {
                    let r_eff = req_r.min(span_s * 0.34).max(branch_od * 1.1);
                    let p_sh = vec_add(
                        p_stub,
                        vec_add(vec_scale(out_tan, r_eff * 0.42), vec_scale(lat, r_eff * 0.52)),
                    );
                    if dist3(p_sh, first_dest) > lead_len * 0.6 {
                        branch_pts.push(p_sh);
                    }
                }
            }
        }
    } else {
        // 기존 중간 Y/T-분기 (5~95%)
        branch_pts.push(break_pt);
        let to_dest = vec_sub(first_dest, break_pt);
        let d_dest = vec_len(to_dest);
        if d_dest > 18.0 {
            let dir_dest = vec_scale(to_dest, 1.0 / d_dest);
            let align_tan = if vec_len(vec_add(out_tan, dir_dest)) > vec_len(vec_sub(dir_dest, out_tan)) {
                out_tan
            } else {
                vec_scale(out_tan, -1.0)
            };
            if let Some(blend) = vec_norm(vec_add(vec_scale(align_tan, 0.55), vec_scale(dir_dest, 0.45))) {
                let stub_len = if p.auto_bend_radius {
                    req_r.min(d_dest * 0.35).clamp(10.0, 32.0)
                } else {
                    (d_dest * 0.22).clamp(8.0, 22.0)
                };
                branch_pts.push(vec_add(break_pt, vec_scale(blend, stub_len)));
            }
        }
    }

    for wp in &dest_wps[..(n_dest - 1)] {
        branch_pts.push(wp.point);
    }
    let last_dest_pt = dest_wps[n_dest - 1].point;
    if let Some(fdir) = end_mount.forced_stub_dir {
        let prev_pt = *branch_pts.last().unwrap_or(&break_pt);
        let span_e = dist3(last_dest_pt, prev_pt);
        if span_e > 4.0 {
            let to_prev = vec_norm(vec_sub(prev_pt, last_dest_pt)).unwrap_or(fdir);
            let turn_rad = vec_dot(fdir, to_prev).clamp(-1.0, 1.0).acos();
            let turn_deg = turn_rad.to_degrees();
            let bend_lead = if p.auto_bend_radius && turn_deg > 12.0 {
                req_r * (turn_rad * 0.5).tan().clamp(0.35, 1.25)
            } else {
                0.0
            };
            let eff = end_mount
                .min_stub_len
                .max(15.0)
                .max(bend_lead)
                .min((span_e * 0.44).max(end_mount.min_stub_len.min(span_e * 0.48)));
            let p_estub = vec_add(last_dest_pt, vec_scale(fdir, eff));
            if p.auto_bend_radius && turn_deg > 70.0 && span_e > eff * 2.1 {
                let lat_raw = vec_sub(to_prev, vec_scale(fdir, vec_dot(to_prev, fdir)));
                if let Some(lat) = vec_norm(lat_raw) {
                    let r_eff = req_r.min(span_e * 0.34).max(branch_od * 1.1);
                    let p_sh = vec_add(
                        p_estub,
                        vec_add(vec_scale(fdir, r_eff * 0.42), vec_scale(lat, r_eff * 0.52)),
                    );
                    if dist3(p_sh, prev_pt) > eff * 0.6 {
                        branch_pts.push(p_sh);
                    }
                }
            }
            branch_pts.push(p_estub);
        }
    }
    branch_pts.push(last_dest_pt);
    branch_pts = dedup_preserve_endpoints(&branch_pts, 0.5);

    let eff_br_end_fin = crate::specs::resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish);
    let end_is_vg = is_vg95234_finish(eff_br_end_fin);
    let eff_end_fin_for_strip = if end_is_vg { "none" } else { eff_br_end_fin };
    let (_, mut eff_strip_end) = resolve_eff_strip_lens(
        p.strip_end && !is_single_core,
        p.auto_strip_length,
        0.0,
        p.strip_end_mm,
        area_sq,
        single_core_od,
        "none",
        eff_end_fin_for_strip,
        &p.ring_bolt_size,
    );
    if end_is_vg || is_single_core {
        eff_strip_end = 0.0;
    }

    let eff_br_orient = if p.end_term_orient.trim().is_empty() {
        p.terminal_orient.as_str()
    } else {
        p.end_term_orient.as_str()
    };
    let branch_term_opts = TerminalOptions {
        start_finish: "none",
        end_finish: eff_end_fin_for_strip,
        length_mm: p.terminal_length_mm,
        area_sq,
        bolt_size: &p.ring_bolt_size,
        orient: eff_br_orient,
        anchor: &p.terminal_anchor,
        start_face_normal: None,
        end_face_normal: end_mount.face_normal,
        start_exit_dir: None,
        end_exit_dir: end_mount.exit_dir,
        multi_core_mode: "per_core",
        start_core_finishes: &[],
        end_core_finishes: &[],
        start_core_targets: &[],
        end_core_targets: &[],
        straight_margin_mm: Some(2.0),
    };

    let (core_color_tag, core_color_hex) = resolve_branch_core_color(&p.core_color, used_cores as usize);
    let br_has_mil = crate::specs::is_military_connector_finish(&p.terminal_finish)
        || crate::specs::is_military_connector_finish(eff_br_end_fin);
    let _br_state_guard = crate::harness_mod::ActiveBuildStateGuard::enter(
        &p.start_conn_gender,
        &p.end_conn_gender,
        p.start_term_angle_deg,
        p.end_term_angle_deg,
        p.twin_polarized_no_jacket && !br_has_mil,
    );
    let do_strip_branch = !is_single_core && p.strip_end && eff_strip_end > 0.2;
    let mut built = if do_strip_branch {
        build_stripped_from_points(
            &branch_pts,
            false,
            false,
            req_r,
            true,
            run_id,
            &tag,
            branch_od,
            single_core_od,
            p.wire_count,
            "solid",
            1.0,
            0.0,
            eff_strip_end,
            p.strip_spread_mm,
            p.assign_colors,
            branch_term_opts,
            false,
            false,
            "ends",
            8.0,
            2.5,
        )?
    } else {
        let req_body = if is_single_core {
            format!("Harness_R{run_id}_C{}_{core_color_tag}", used_cores + 1)
        } else {
            format!("Harness_R{run_id}_{tag}_Sub")
        };
        let b = build_nonstripped_cable_with_terminals(
            None,
            &branch_pts,
            false,
            false,
            req_r,
            true,
            &req_body,
            run_id,
            &tag,
            branch_od,
            single_core_od,
            "solid",
            1.0,
            false,
            "ends",
            8.0,
            2.5,
            !is_single_core,
            p.assign_colors,
            true,
            branch_term_opts,
        )?;
        let br_jhex_opt = crate::specs::resolve_swatch_color_hex(&p.jacket_color).or_else(|| {
            if br_has_mil && p.jacket_color == "auto" { Some("#1f2937") } else { None }
        });
        if let Some(jhex) = br_jhex_opt {
            let tb = b.jacket_body.as_deref().unwrap_or(b.primary_body.as_str());
            let _ = run_cmd("appearance.assign", json!({ "bodies": [tb], "color": jhex }));
        }
        // 단심(1심) 인출선은 표준 심선 색상(RED/BLK/GRN...) 자동 적용
        if is_single_core && p.assign_colors {
            let _ = run_cmd(
                "appearance.assign",
                json!({ "bodies": [&b.primary_body], "color": core_color_hex }),
            );
        }
        b
    };

    // VG95234 도착 커넥터 병합
    let mut to_port_val: Value = if p.to_port.trim().is_empty() {
        Value::Null
    } else {
        json!(p.to_port.trim())
    };
    if let Some(ref vg) = end_mount.vg_out {
        to_port_val = json!(format!("{} ({})", vg.connector_id, vg.shell_size));
        for b in &vg.all_bodies {
            if !built.all_bodies.contains(b) { built.all_bodies.push(b.clone()); }
            if !built.terminal_bodies.contains(b) { built.terminal_bodies.push(b.clone()); }
        }
        for s in &vg.owned_sketches { push_unique_val(&mut built.owned_sketches, s); }
        for f in &vg.owned_features { push_unique_u64(&mut built.owned_features, *f); }
    }

    // 열수축 Y-부트 / 소묶음 전환 부트 / 중간 압착 스플라이스(1:N 분배)
    let is_splice = p.attach_mode == "splice_1_to_n";
    let mut y_boot_body: Option<String> = None;
    let want_boot = (p.add_y_boot || is_splice) && p_total >= 15.0 && (!is_continue || !is_single_core);
    if want_boot {
        let boot_od = if is_splice {
            (parent_od.max(branch_od) + 2.8).max(5.5)
        } else {
            parent_od.max(branch_od) + 2.4
        };
        let half_span = if is_splice { 14.0 } else { 12.0 };
        let (b_s0, b_s1) = if is_end_cont {
            ((p_total - 16.0).max(0.0), p_total)
        } else if is_start_cont {
            (0.0, 16.0_f64.min(p_total))
        } else {
            ((s_break - half_span).max(0.0), (s_break + half_span).min(p_total))
        };
        let mut boot_pts = sample_subcurve_points(&psamples, &pcum_s, &pframes, b_s0, b_s1);
        if is_continue && !boot_pts.is_empty() {
            let ext_pt = vec_add(break_pt, vec_scale(out_tan, 6.0));
            if is_end_cont {
                boot_pts.push(ext_pt);
            } else {
                boot_pts.insert(0, ext_pt);
            }
        }
        if boot_pts.len() >= 2 {
            let bsk_name = format!("Harness3D_R{run_id}_YBootSk");
            let bsk_res = run_cmd("sketch.create3d", json!({ "name": bsk_name }))?;
            let mut bsk_ref = extract_scalar_sketch_ref(&bsk_res).unwrap_or_else(|| json!(bsk_name));
            let bpts_json: Vec<Value> = boot_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
            let draw_r = if boot_pts.len() == 2 {
                run_cmd("sketch.line3d", json!({ "points": bpts_json }))
            } else {
                run_cmd("sketch.spline3d", json!({ "points": bpts_json }))
            };
            let fin_r = run_cmd("sketch.finish", json!({}));
            if let (Ok(crv), Ok(fin)) = (draw_r, fin_r) {
                if bsk_ref.is_string() {
                    if let Some(id) = extract_scalar_sketch_ref(&fin).filter(|v| v.is_number()) {
                        bsk_ref = id;
                    }
                }
                let bcurves = extract_created_curves_3d(&crv);
                let bname = if is_splice {
                    format!("Harness_R{run_id}_SpliceShrink")
                } else if is_continue {
                    format!("Harness_R{run_id}_TransBoot")
                } else {
                    format!("Harness_R{run_id}_YBoot")
                };
                if let Ok(pr) = run_cmd(
                    "solid.pipe",
                    json!({
                        "path_sketch": bsk_ref,
                        "path": bcurves,
                        "diameter": mm_expr(boot_od),
                        "operation": "new",
                        "name": format!("{bname} Pipe"),
                        "body_name": bname
                    }),
                ) {
                    let actual_b = pr
                        .get("created_bodies")
                        .and_then(|v| v.as_array())
                        .and_then(|a| a.first())
                        .and_then(|v| v.as_str())
                        .unwrap_or(&bname)
                        .to_string();
                    let _ = run_cmd(
                        "appearance.assign",
                        json!({ "bodies": [&actual_b], "color": if is_splice { "#111827" } else { "#1a1d21" } }),
                    );
                    if let Some(sid) = bsk_ref.as_u64() {
                        push_unique_u64(&mut built.owned_features, sid);
                    }
                    if let Some(fid) = pr.get("feature").and_then(|v| v.as_u64()) {
                        push_unique_u64(&mut built.owned_features, fid);
                    }
                    push_unique_val(&mut built.owned_sketches, &bsk_ref);
                    built.all_bodies.push(actual_b.clone());
                    y_boot_body = Some(actual_b);
                }
                // 스플라이스 중앙 동 압착 배럴 링 표시 (데이텀 평면 미생성)
                if is_splice && boot_pts.len() >= 2 {
                    let (bs, bc) = sample_centerline(&boot_pts, false);
                    let bf = compute_bishop_frames(&bs);
                    let btot = bc.last().copied().unwrap_or(0.0);
                    let (origin, _t, u, v) = eval_curve_frame(&bs, &bc, &bf, btot * 0.5);
                    if let Ok((cb, cf, cs)) = attach_collar_on_frame_tracked(
                        origin,
                        u,
                        v,
                        boot_od * 0.92,
                        6.0,
                        0.8,
                        &format!("Harness_R{run_id}_SpliceBarrel"),
                    ) {
                        let _ = run_cmd("appearance.assign", json!({ "bodies": [&cb], "color": "#c87533" }));
                        built.all_bodies.push(cb);
                        for f in cf { push_unique_u64(&mut built.owned_features, f); }
                        for s in cs { push_unique_val(&mut built.owned_sketches, &s); }
                    }
                }
            }
        }
    }

    if p.hide_helper_sketches {
        hide_sketches_in_browser(&built.owned_sketches);
    }

    let measured_len = estimate_spline3d_length(&branch_pts);
    let cut_len = measured_len + 100.0;
    let role_tag = if is_continue && is_single_core {
        format!("Core#{}_{core_color_tag}", used_cores + 1)
    } else if is_continue {
        format!("Sub{}C", p.wire_count)
    } else {
        "Branch".to_string()
    };
    let body_group = if p.group_bodies {
        group_harness_bodies(&format!("{hid} · {role_tag}({parent_id})"), &built.all_bodies, in_preview)
    } else {
        None
    };
    let timeline_group = if p.group_timeline {
        group_harness_timeline(&format!("{hid} · {role_tag}({parent_id})"), &built.owned_features, in_preview)
    } else {
        None
    };

    let from_port_label = if is_splice {
        format!("SP_R{run_id}({parent_id}@{:.0}mm)", s_break)
    } else if is_end_cont {
        if is_single_core {
            format!("{parent_id}#{}({core_color_tag})", used_cores + 1)
        } else {
            format!("{parent_id}@End(Sub{}C)", p.wire_count)
        }
    } else if is_start_cont {
        format!("{parent_id}@Start")
    } else {
        format!("{parent_id}@{:.0}mm", s_break)
    };
    let eff_pct = if is_end_cont {
        100.0
    } else if is_start_cont {
        0.0
    } else {
        p.branch_at_pct.clamp(5.0, 95.0)
    };

    let branch_rec = json!({
        "harness_id": hid,
        "route_kind": "auto_spline_3d",
        "owns_primary_sketch": true,
        "parent_harness_id": parent_id,
        "attach_mode": p.attach_mode,
        "is_splice": is_splice,
        "splice_label": if is_splice { json!(format!("SP_R{run_id}")) } else { Value::Null },
        "core_index": if is_single_core { json!(used_cores + 1) } else { Value::Null },
        "core_color": if is_single_core { json!(core_color_tag) } else { Value::Null },
        "core_color_hex": if is_single_core { json!(core_color_hex) } else { Value::Null },
        "add_y_boot": p.add_y_boot,
        "breakout_mm": (s_break * 10.0).round() / 10.0,
        "breakout_pct": eff_pct,
        "from_port": from_port_label,
        "to_port": to_port_val,
        "vg95234_end_shell": end_mount.vg_out.as_ref().map(|v| v.shell_size),
        "vg95234_end_kind": end_mount.vg_out.as_ref().map(|v| v.conn_kind),
        "vg95234_end_contact": end_mount.vg_out.as_ref().map(|v| v.contact_gender),
        "vg95234_end_contact_size": end_mount.vg_out.as_ref().map(|v| v.contact_size),
        "vg_conn_kind": p.vg_conn_kind,
        "vg_shell_size": p.vg_shell_size,
        "vg_end_bodies": end_mount.vg_out.as_ref().map(|v| v.all_bodies.clone()).unwrap_or_default(),
        "vg_end_features": end_mount.vg_out.as_ref().map(|v| v.owned_features.clone()).unwrap_or_default(),
        "vg_end_sketches": end_mount.vg_out.as_ref().map(|v| v.owned_sketches.clone()).unwrap_or_default(),
        "base_waypoints": branch_pts,
        "spline_points": branch_pts,
        "sketch": built.jacket_sketch,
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
        "all_bodies": built.all_bodies,
        "sizing_mode": "wire",
        "wire_spec": p.wire_spec,
        "wire_count": p.wire_count,
        "bundle_od_mm": branch_od,
        "single_core_od_mm": single_core_od,
        "harness_style": "solid",
        "strip_jacket": do_strip_branch,
        "auto_strip_length": p.auto_strip_length,
        "strip_start_mm": 0.0,
        "strip_end_mm": eff_strip_end,
        "jacket_wall_mm": p.jacket_wall_mm,
        "strip_spread_mm": p.strip_spread_mm,
        "assign_colors": p.assign_colors,
        "display_name": p.custom_name.trim(),
        "start_conn_gender": p.start_conn_gender,
        "end_conn_gender": p.end_conn_gender,
        "twin_polarized_no_jacket": p.twin_polarized_no_jacket,
        "jacket_color": p.jacket_color,
        "start_term_angle_deg": p.start_term_angle_deg,
        "end_term_angle_deg": p.end_term_angle_deg,
        "end_term_orient": eff_br_orient,
        "mil_end_part": crate::specs::format_military_part_code(eff_br_end_fin, &p.end_conn_gender, branch_od, p.wire_count),
        "terminal_finish": "none",
        "terminal_end_finish": eff_br_end_fin,
        "ring_bolt_size": p.ring_bolt_size,
        "terminal_orient": p.terminal_orient,
        "terminal_anchor": p.terminal_anchor,
        "terminal_length_mm": p.terminal_length_mm,
        "end_face_normal": end_mount.face_normal,
        "end_mount_point": end_mount.mount_point,
        "end_exit_dir": end_mount.exit_dir,
        "end_slack_mm": 50.0,
        "measured_length_mm": measured_len,
        "estimated_cut_length_mm": cut_len,
        "overall_status": "PASS"
    });
    save_harness_record_inner(&hid, branch_rec, in_preview);

    // 부모 레코드에 이어연결/소묶음/분기 이력 기록 (잔여 심수 자동 추적 + 2D Formboard/BOM 연동)
    let new_used_total = used_cores + p.wire_count.max(1);
    if !in_preview {
        let mut branches: Vec<Value> = parent_rec
            .get("branches")
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default();
        branches.push(json!({
            "branch_id": hid,
            "attach_mode": p.attach_mode,
            "breakout_mm": (s_break * 10.0).round() / 10.0,
            "length_mm": (measured_len * 10.0).round() / 10.0,
            "wire_spec": p.wire_spec,
            "wire_count": p.wire_count,
            "core_color": if is_single_core { json!(core_color_tag) } else { Value::Null },
            "to_port": to_port_val.as_str().unwrap_or("")
        }));
        parent_rec["branches"] = json!(branches);
        save_harness_record_inner(&parent_id, parent_rec, in_preview);
    }

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Branch] {hid} {role_tag} 완료 (부모={parent_id} {}/{parent_wc}심, @{:.1}mm) | {}심 Ø{branch_od:.1}mm | 길이={measured_len:.1}mm | 부트={}",
            new_used_total,
            s_break,
            p.wire_count,
            y_boot_body.as_deref().unwrap_or("없음")
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": "branch_harness",
        "attach_mode": p.attach_mode,
        "harness_id": hid,
        "parent_harness_id": parent_id,
        "core_index": if is_single_core { json!(used_cores + 1) } else { Value::Null },
        "core_color": if is_single_core { json!(core_color_tag) } else { Value::Null },
        "parent_used_cores": new_used_total,
        "parent_total_cores": parent_wc,
        "breakout_mm": s_break,
        "body": built.primary_body,
        "y_boot_body": y_boot_body,
        "terminal_bodies": built.terminal_bodies,
        "all_bodies": built.all_bodies,
        "measured_length_mm": measured_len,
        "estimated_cut_length_mm": cut_len
    })
    .to_string())
}

/// 부모 하네스의 최신 경로 위에서 자식(소묶음·개별 심선·Y분기)의 새 부착 좌표(`p_in`, `mouth_pt`, `out_tan`, `s_break`)를 계산합니다.
pub(crate) fn compute_child_attachment_on_parent(
    parent_rec: &Value,
    attach_mode: &str,
    breakout_pct: f64,
    is_single_core: bool,
    core_index_1based: u32,
    single_core_od: f64,
) -> Option<([f64; 3], [f64; 3], [f64; 3], f64)> {
    let parent_pts: Vec<[f64; 3]> = parent_rec
        .get("spline_points")
        .or_else(|| parent_rec.get("base_waypoints"))
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(parse_vec3).collect())
        .unwrap_or_default();
    if parent_pts.len() < 2 {
        return None;
    }
    let parent_kind = parent_rec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d");
    let parent_wc = parent_rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1).max(1) as u32;
    let parent_od = parent_rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(6.0);
    let (psamples, pcum_s) = sample_centerline_for_kind(&parent_pts, parent_kind);
    let pframes = compute_bishop_frames(&psamples);
    let p_total = pcum_s.last().copied().unwrap_or(0.0);
    if p_total < 1.0 {
        return None;
    }

    let is_end_cont = attach_mode == "end_continue";
    let is_start_cont = attach_mode == "start_continue";
    let is_continue = is_end_cont || is_start_cont;

    let (s_break, break_pt, out_tan, u_mouth, v_mouth) = if is_end_cont {
        let (pt, tan, u, v) = eval_curve_frame(&psamples, &pcum_s, &pframes, p_total);
        (p_total, pt, tan, u, v)
    } else if is_start_cont {
        let (pt, tan, u, v) = eval_curve_frame(&psamples, &pcum_s, &pframes, 0.0);
        (0.0, pt, vec_scale(tan, -1.0), u, v)
    } else {
        let sb = p_total * (breakout_pct.clamp(5.0, 95.0) / 100.0);
        let (pt, tan, u, v) = eval_curve_frame(&psamples, &pcum_s, &pframes, sb);
        (sb, pt, tan, u, v)
    };

    if is_continue {
        let (ox, oy) = if is_single_core && parent_wc > 1 {
            let offsets = pack_core_offsets(
                (parent_wc as usize).clamp(1, 16),
                single_core_od,
                parent_od * 0.5,
            );
            let slot_idx = core_index_1based.saturating_sub(1) as usize % offsets.len();
            (offsets[slot_idx][0], offsets[slot_idx][1])
        } else {
            (0.0, 0.0)
        };
        let mouth_pt = vec_add(break_pt, vec_add(vec_scale(u_mouth, ox), vec_scale(v_mouth, oy)));
        let overlap_d = (if is_single_core { 2.5_f64 } else { 3.0_f64 }).min(p_total * 0.25);
        let p_in = vec_sub(mouth_pt, vec_scale(out_tan, overlap_d));
        Some((p_in, mouth_pt, out_tan, s_break))
    } else {
        Some((break_pt, break_pt, out_tan, s_break))
    }
}

/// 경로 수정·부모 연쇄 갱신 시 소묶음 전환 부트(`TransBoot`) 또는 중간 분기 Y-부트(`YBoot`)를 새 부모 경로에 맞춰 재생성합니다.
pub(crate) fn rebuild_branch_boot_on_parent(
    parent_rec: &Value,
    attach_mode: &str,
    breakout_pct: f64,
    branch_od: f64,
    run_id: u64,
) -> Option<(String, Vec<u64>, Vec<Value>)> {
    let parent_pts: Vec<[f64; 3]> = parent_rec
        .get("spline_points")
        .or_else(|| parent_rec.get("base_waypoints"))
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(parse_vec3).collect())
        .unwrap_or_default();
    if parent_pts.len() < 2 {
        return None;
    }
    let parent_kind = parent_rec.get("route_kind").and_then(|v| v.as_str()).unwrap_or("auto_spline_3d");
    let parent_od = parent_rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(6.0);
    let (psamples, pcum_s) = sample_centerline_for_kind(&parent_pts, parent_kind);
    let pframes = compute_bishop_frames(&psamples);
    let p_total = pcum_s.last().copied().unwrap_or(0.0);
    if p_total < 15.0 {
        return None;
    }

    let is_end_cont = attach_mode == "end_continue";
    let is_start_cont = attach_mode == "start_continue";
    let is_continue = is_end_cont || is_start_cont;
    let s_break = if is_end_cont {
        p_total
    } else if is_start_cont {
        0.0
    } else {
        p_total * (breakout_pct.clamp(5.0, 95.0) / 100.0)
    };
    let (break_pt, tan, _, _) = eval_curve_frame(&psamples, &pcum_s, &pframes, s_break);
    let out_tan = if is_start_cont { vec_scale(tan, -1.0) } else { tan };

    let boot_od = parent_od.max(branch_od) + 2.4;
    let (b_s0, b_s1) = if is_end_cont {
        ((p_total - 16.0).max(0.0), p_total)
    } else if is_start_cont {
        (0.0, 16.0_f64.min(p_total))
    } else {
        ((s_break - 12.0).max(0.0), (s_break + 12.0).min(p_total))
    };
    let mut boot_pts = sample_subcurve_points(&psamples, &pcum_s, &pframes, b_s0, b_s1);
    if is_continue && !boot_pts.is_empty() {
        let ext_pt = vec_add(break_pt, vec_scale(out_tan, 6.0));
        if is_end_cont {
            boot_pts.push(ext_pt);
        } else {
            boot_pts.insert(0, ext_pt);
        }
    }
    if boot_pts.len() < 2 {
        return None;
    }

    let bsk_name = format!("Harness3D_R{run_id}_YBootSk");
    let bsk_res = run_cmd("sketch.create3d", json!({ "name": bsk_name })).ok()?;
    let mut bsk_ref = extract_scalar_sketch_ref(&bsk_res).unwrap_or_else(|| json!(bsk_name));
    let bpts_json: Vec<Value> = boot_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
    let draw_r = if boot_pts.len() == 2 {
        run_cmd("sketch.line3d", json!({ "points": bpts_json }))
    } else {
        run_cmd("sketch.spline3d", json!({ "points": bpts_json }))
    };
    let fin_r = run_cmd("sketch.finish", json!({}));
    let (Ok(crv), Ok(fin)) = (draw_r, fin_r) else { return None };
    if bsk_ref.is_string() {
        if let Some(id) = extract_scalar_sketch_ref(&fin).filter(|v| v.is_number()) {
            bsk_ref = id;
        }
    }
    let bcurves = extract_created_curves_3d(&crv);
    let bname = if is_continue {
        format!("Harness_R{run_id}_TransBoot")
    } else if attach_mode == "splice_1_to_n" {
        format!("Harness_R{run_id}_SpliceBoot")
    } else {
        format!("Harness_R{run_id}_YBoot")
    };
    let pr = run_cmd(
        "solid.pipe",
        json!({
            "path_sketch": bsk_ref,
            "path": bcurves,
            "diameter": mm_expr(boot_od),
            "operation": "new",
            "name": format!("{bname} Pipe"),
            "body_name": bname
        }),
    )
    .ok()?;
    let actual_b = pr
        .get("created_bodies")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|v| v.as_str())
        .unwrap_or(&bname)
        .to_string();
    let _ = run_cmd("appearance.assign", json!({ "bodies": [&actual_b], "color": "#1a1d21" }));
    let mut feats = Vec::new();
    if let Some(sid) = bsk_ref.as_u64() {
        push_unique_u64(&mut feats, sid);
    }
    if let Some(fid) = pr.get("feature").and_then(|v| v.as_u64()) {
        push_unique_u64(&mut feats, fid);
    }
    Some((actual_b, feats, vec![bsk_ref]))
}

/// 경로 수정 후 기존 하네스에 씌워진 보호 피복/슬리브(`sleeves`)를 새 경로에 맞춰 자동 재생성합니다.
pub(crate) fn rebuild_sleeves_on_path(
    hid: &str,
    old_sleeves: &[Value],
    old_total_len: f64,
    pts: &[[f64; 3]],
    route_kind: &str,
    bundle_od: f64,
    run_id: u64,
) -> (Vec<Value>, Vec<String>, Vec<u64>, Vec<Value>) {
    let mut updated_sleeves = Vec::new();
    let mut bodies = Vec::new();
    let mut feats = Vec::new();
    let mut sketches = Vec::new();
    if old_sleeves.is_empty() || pts.len() < 2 {
        return (updated_sleeves, bodies, feats, sketches);
    }

    let (samples, cum_s) = sample_centerline_for_kind(pts, route_kind);
    let frames = compute_bishop_frames(&samples);
    let total_len = cum_s.last().copied().unwrap_or(0.0);
    if total_len < 3.0 {
        return (updated_sleeves, bodies, feats, sketches);
    }

    for (idx, sl) in old_sleeves.iter().enumerate() {
        let kind = sl.get("kind").and_then(|v| v.as_str()).unwrap_or("heat_shrink");

        // v1.3.6: 다중 배선 공통 구간 드레싱(`shared_*`)은 단일 배선 경로 수정 시 열수축 튜브로 덮어쓰지 않고 그대로 보존
        if kind.starts_with("shared_") {
            if let Some(arr) = sl.get("bodies").and_then(|v| v.as_array()) {
                for b in arr.iter().filter_map(|x| x.as_str()).filter(|s| !s.is_empty()) {
                    if !bodies.iter().any(|x| x == b) {
                        bodies.push(b.to_string());
                    }
                }
            }
            if let Some(arr) = sl.get("features").and_then(|v| v.as_array()) {
                for f in arr.iter().filter_map(|x| x.as_u64()) {
                    push_unique_u64(&mut feats, f);
                }
            }
            if let Some(arr) = sl.get("sketches").and_then(|v| v.as_array()) {
                for s in arr {
                    push_unique_val(&mut sketches, s);
                }
            }
            updated_sleeves.push(sl.clone());
            continue;
        }

        let (tag, default_color_hex, label_ko) = sleeve_style(kind);
        let saved_color = sl.get("color").and_then(|v| v.as_str()).unwrap_or("auto");
        let color_hex = crate::specs::resolve_swatch_color_hex(saved_color).unwrap_or(default_color_hex);
        let wall = sl
            .get("wall_thickness_mm")
            .or_else(|| sl.get("wall_mm"))
            .and_then(|v| v.as_f64())
            .unwrap_or_else(|| {
                let prev_od = sl
                    .get("od_mm")
                    .or_else(|| sl.get("sleeve_od_mm"))
                    .and_then(|v| v.as_f64())
                    .unwrap_or(bundle_od + 2.4);
                ((prev_od - bundle_od) * 0.5).clamp(0.4, 5.0)
            })
            .clamp(0.1, 10.0);
        let lo_pct = sl
            .get("start_pct")
            .and_then(|v| v.as_f64())
            .unwrap_or_else(|| {
                let s0 = sl.get("start_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                if old_total_len > 1.0 { (s0 / old_total_len * 100.0).clamp(0.0, 98.0) } else { 10.0 }
            })
            .clamp(0.0, 98.0);
        let hi_pct = sl
            .get("end_pct")
            .and_then(|v| v.as_f64())
            .unwrap_or_else(|| {
                let s1 = sl.get("end_mm").and_then(|v| v.as_f64()).unwrap_or(total_len);
                if old_total_len > 1.0 { (s1 / old_total_len * 100.0).clamp(lo_pct + 1.0, 100.0) } else { 90.0 }
            })
            .clamp(lo_pct + 1.0, 100.0);
        let tie_layout_mode = sl.get("tie_layout_mode").and_then(|v| v.as_str()).unwrap_or("pitch");
        let saved_pitch_mm = sl.get("add_ties_pitch_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let saved_tie_count = sl.get("tie_count").and_then(|v| v.as_u64()).unwrap_or(0) as u32;
        let saved_inc_ties = sl
            .get("include_ties_on_sleeve")
            .and_then(|v| v.as_bool())
            .unwrap_or_else(|| {
                is_pipe_sleeve_kind(kind)
                    && (saved_pitch_mm >= 5.0 || (tie_layout_mode == "count" && saved_tie_count > 0))
            });
        let saved_tie_w = sl.get("tie_width_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let saved_tie_t = sl.get("tie_thickness_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let saved_add_head = sl.get("add_tie_head").and_then(|v| v.as_bool()).unwrap_or(true);
        let saved_head_ang = sl.get("tie_head_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let saved_corr_spec = sl.get("corrugated_spec").and_then(|v| v.as_str()).unwrap_or("auto");
        let saved_corr_od = sl.get("corrugated_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let saved_corr_pitch = sl.get("corrugated_pitch_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);

        let s0 = total_len * (lo_pct / 100.0);
        let s1 = total_len * (hi_pct / 100.0);
        let is_full_span = lo_pct <= 0.5 && hi_pct >= 99.5;
        let (span_pts, use_ctrl_spline) = if is_full_span && route_kind != "polyline_fillet" {
            (pts.to_vec(), route_kind == "control_spline_3d" && pts.len() >= 3)
        } else {
            let dense = sample_dense_sleeve_subcurve(&samples, &cum_s, &frames, s0, s1);
            let use_ctrl = dense.len() >= 3 && !is_sleeve_collinear(&dense, 0.05);
            (dense, use_ctrl)
        };
        if span_pts.len() < 2 {
            continue;
        }
        let mut eff_wall = wall;
        let mut sleeve_od = bundle_od + 2.0 * eff_wall;
        let mut pipe_od = sleeve_od;
        let mut corr_pitch_eff = 0.0_f64;
        if kind == "corrugated_loom" {
            let (_clbl, _cid, cod_eff, valley_od, cwall, cp_eff, _cwarn) = resolve_corrugated_dims(
                saved_corr_spec,
                saved_corr_od,
                saved_corr_pitch,
                bundle_od,
                eff_wall,
            );
            sleeve_od = cod_eff;
            pipe_od = valley_od;
            eff_wall = cwall;
            corr_pitch_eff = cp_eff;
        }
        let wall = eff_wall;
        let span_kind = if use_ctrl_spline { "control_spline_3d" } else { "auto_spline_3d" };
        let (span_samples, span_cum_s) = sample_centerline_for_kind(&span_pts, span_kind);
        let span_frames = compute_bishop_frames(&span_samples);
        let span_total = span_cum_s.last().copied().unwrap_or(0.0);
        let sk_name = format!("Harness3D_R{run_id}_{tag}_Slv{}Sk", idx + 1);

        let mut sl_bodies: Vec<String> = Vec::new();
        let mut sl_feats: Vec<u64> = Vec::new();
        let mut sl_sks: Vec<Value> = Vec::new();
        let mut rebuilt_tie_count = saved_tie_count as usize;
        let mut extra_spiral_pitch: Option<f64> = None;

        if kind == "spiral_wrap" {
            let req_body = format!("{hid}_{tag}_R{run_id}_{}", idx + 1);
            let sp_pitch = sl
                .get("pitch_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or_else(|| (bundle_od * 1.15).clamp(8.0, 22.0));
            extra_spiral_pitch = Some(sp_pitch);
            let Ok((sb, sf, ssk)) = crate::route_edit_mod::build_helical_spiral_wrap_body(
                &span_pts,
                bundle_od,
                sp_pitch,
                color_hex,
                &req_body,
                &sk_name,
            ) else {
                continue;
            };
            sl_bodies.push(sb);
            for f in sf { push_unique_u64(&mut sl_feats, f); }
            for s in ssk { push_unique_val(&mut sl_sks, &s); }
            let (ring_bs, ring_fs, ring_sks) = build_spiral_end_rings(
                &span_pts,
                bundle_od,
                color_hex,
                &req_body,
            );
            sl_bodies.extend(ring_bs);
            for f in ring_fs { push_unique_u64(&mut sl_feats, f); }
            for s in ring_sks { push_unique_val(&mut sl_sks, &s); }
        } else if kind == "panel_grommet" {
            let (g_bs, g_fs, g_sks) = build_panel_grommet_group(
                &span_samples,
                &span_cum_s,
                &span_frames,
                span_total,
                bundle_od,
                wall,
                color_hex,
                &format!("{hid}_Grommet_R{run_id}_{}", idx + 1),
            );
            sl_bodies.extend(g_bs);
            for f in g_fs { push_unique_u64(&mut sl_feats, f); }
            for s in g_sks { push_unique_val(&mut sl_sks, &s); }
            if sl_bodies.is_empty() {
                continue;
            }
        } else if matches!(kind, "spot_tape_pitch" | "ties_only") {
            let is_tape = kind == "spot_tape_pitch";
            let (band_w, band_th) = resolve_tie_dims(kind, saved_tie_w, saved_tie_t);
            let fracs = resolve_tie_fracs(
                (s1 - s0).max(0.0),
                tie_layout_mode,
                saved_pitch_mm,
                saved_tie_count,
                Some(80.0),
            );
            rebuilt_tie_count = 0;
            for (bi, frac) in fracs.iter().copied().enumerate() {
                if span_samples.len() < 2 {
                    break;
                }
                let (origin, _t, u, v) =
                    eval_curve_frame(&span_samples, &span_cum_s, &span_frames, span_total * frac);
                let global_pct = lo_pct + (hi_pct - lo_pct) * frac;
                let eff_od = resolve_effective_od_at_pct(old_sleeves, bundle_od, global_pct, Some(idx));
                let b_nm = format!("{hid}_{tag}_R{run_id}_{}_{}", idx + 1, bi + 1);
                if is_tape {
                    let (tbs, tfeats, tsks) = build_spot_tape_band_group(
                        origin, u, v, eff_od, band_w, band_th, color_hex, &b_nm,
                    );
                    if !tbs.is_empty() {
                        rebuilt_tie_count += 1;
                    }
                    for tb in tbs { sl_bodies.push(tb); }
                    for f in tfeats { push_unique_u64(&mut sl_feats, f); }
                    for s in tsks { push_unique_val(&mut sl_sks, &s); }
                } else if let Ok((tbs, tfeats, tsks)) = attach_cable_tie_on_frame_tracked(
                    origin,
                    u,
                    v,
                    eff_od,
                    band_w,
                    band_th,
                    saved_add_head,
                    saved_head_ang,
                    color_hex,
                    &b_nm,
                ) {
                    for tb in tbs { sl_bodies.push(tb); }
                    rebuilt_tie_count += 1;
                    for f in tfeats { push_unique_u64(&mut sl_feats, f); }
                    for s in tsks { push_unique_val(&mut sl_sks, &s); }
                }
            }
            if sl_bodies.is_empty() {
                continue;
            }
        } else {
            let Ok(sk_res) = run_cmd("sketch.create3d", json!({ "name": sk_name })) else { continue };
            let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
            let draw_r = if span_pts.len() == 2 || is_sleeve_collinear(&span_pts, 0.05) {
                let line_pts = vec![
                    json!([span_pts[0][0], span_pts[0][1], span_pts[0][2]]),
                    json!([span_pts[span_pts.len() - 1][0], span_pts[span_pts.len() - 1][1], span_pts[span_pts.len() - 1][2]]),
                ];
                run_cmd("sketch.line3d", json!({ "points": line_pts }))
            } else if use_ctrl_spline {
                let pts_json: Vec<Value> = span_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
                run_cmd("sketch.spline3d.control_point", json!({ "points": pts_json }))
            } else {
                let pts_json: Vec<Value> = span_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
                run_cmd("sketch.spline3d", json!({ "points": pts_json }))
            };
            let fin_r = run_cmd("sketch.finish", json!({}));
            let (Ok(crv), Ok(fin)) = (draw_r, fin_r) else { continue };
            if sk_ref.is_string() {
                if let Some(id) = extract_scalar_sketch_ref(&fin).filter(|v| v.is_number()) {
                    sk_ref = id;
                }
            }
            let curves = extract_created_curves_3d(&crv);
            let req_body = format!("{hid}_{tag}_R{run_id}_{}", idx + 1);
            let pipe_try = run_cmd(
                "solid.pipe",
                json!({
                    "path_sketch": sk_ref,
                    "path": curves,
                    "diameter": mm_expr(pipe_od),
                    "wall": mm_expr(wall),
                    "operation": "new",
                    "name": format!("{req_body} Pipe"),
                    "body_name": req_body
                }),
            )
            .or_else(|_| {
                run_cmd(
                    "solid.pipe",
                    json!({
                        "path_sketch": sk_ref,
                        "path": curves,
                        "diameter": mm_expr(pipe_od),
                        "operation": "new",
                        "name": format!("{req_body} Pipe"),
                        "body_name": req_body
                    }),
                )
            });
            let Ok(pr) = pipe_try else {
                continue;
            };
            let sb = pr
                .get("created_bodies")
                .and_then(|v| v.as_array())
                .and_then(|a| a.first())
                .and_then(|v| v.as_str())
                .unwrap_or(&req_body)
                .to_string();
            let _ = run_cmd("appearance.assign", json!({ "bodies": [&sb], "color": color_hex }));
            if let Some(sid) = sk_ref.as_u64() { push_unique_u64(&mut sl_feats, sid); }
            if let Some(fid) = pr.get("feature").and_then(|v| v.as_u64()) { push_unique_u64(&mut sl_feats, fid); }
            push_unique_val(&mut sl_sks, &sk_ref);
            sl_bodies.push(sb.clone());

            let (sig_bs, sig_fs, sig_sks, _rc) = build_sleeve_signature_details(
                kind,
                &span_pts,
                &span_samples,
                &span_cum_s,
                &span_frames,
                span_total,
                pipe_od,
                sleeve_od,
                corr_pitch_eff,
                color_hex,
                &sb,
            );
            for b in sig_bs { sl_bodies.push(b); }
            for f in sig_fs { push_unique_u64(&mut sl_feats, f); }
            for s in sig_sks { push_unique_val(&mut sl_sks, &s); }

            // 피복 위 추가 케이블타이는 `include_ties_on_sleeve`가 켜진 경우에만 재생성
            let fracs = if saved_inc_ties {
                resolve_tie_fracs(
                    (s1 - s0).max(0.0),
                    tie_layout_mode,
                    saved_pitch_mm,
                    saved_tie_count,
                    None,
                )
            } else {
                Vec::new()
            };
            rebuilt_tie_count = 0;
            if !fracs.is_empty() && span_samples.len() >= 2 {
                let (tw, tt) = resolve_tie_dims("ties_only", saved_tie_w, saved_tie_t);
                for (bi, frac) in fracs.iter().copied().enumerate() {
                    let (origin, _t, u, v) =
                        eval_curve_frame(&span_samples, &span_cum_s, &span_frames, span_total * frac);
                    if let Ok((tbs, tfeats, tsks)) = attach_cable_tie_on_frame_tracked(
                        origin,
                        u,
                        v,
                        sleeve_od,
                        tw,
                        tt,
                        saved_add_head,
                        saved_head_ang,
                        "#1a1c1e",
                        &format!("{sb}_Tie{}", bi + 1),
                    ) {
                        for tb in tbs { sl_bodies.push(tb); }
                        rebuilt_tie_count += 1;
                        for f in tfeats { push_unique_u64(&mut sl_feats, f); }
                        for s in tsks { push_unique_val(&mut sl_sks, &s); }
                    }
                }
            }
        }

        let primary_b = sl_bodies.first().cloned().unwrap_or_default();
        for b in &sl_bodies {
            if !bodies.contains(b) {
                bodies.push(b.clone());
            }
        }
        for &f in &sl_feats { push_unique_u64(&mut feats, f); }
        for s in &sl_sks { push_unique_val(&mut sketches, s); }

        let mut rec_obj = json!({
            "kind": kind,
            "label": label_ko,
            "color": saved_color,
            "body": primary_b,
            "bodies": sl_bodies,
            "features": sl_feats,
            "sketches": sl_sks,
            "od_mm": sleeve_od,
            "wall_thickness_mm": wall,
            "start_pct": lo_pct,
            "end_pct": hi_pct,
            "start_mm": (s0 * 10.0).round() / 10.0,
            "end_mm": (s1 * 10.0).round() / 10.0,
            "length_mm": ((s1 - s0) * 10.0).round() / 10.0,
            "include_ties_on_sleeve": is_pipe_sleeve_kind(kind) && saved_inc_ties,
            "tie_layout_mode": tie_layout_mode,
            "add_ties_pitch_mm": saved_pitch_mm,
            "tie_count": if is_pipe_sleeve_kind(kind) && !saved_inc_ties {
                0
            } else if tie_layout_mode == "count" && saved_tie_count > 0 {
                saved_tie_count as usize
            } else {
                rebuilt_tie_count
            },
            "tie_width_mm": saved_tie_w,
            "tie_thickness_mm": saved_tie_t,
            "add_tie_head": saved_add_head,
            "tie_head_angle_deg": saved_head_ang,
            "corrugated_spec": saved_corr_spec,
            "corrugated_od_mm": saved_corr_od,
            "corrugated_pitch_mm": saved_corr_pitch,
            "valley_od_mm": pipe_od,
            "sleeve_od_mm": sleeve_od,
            "auto_adjust_floor_height": sl.get("auto_adjust_floor_height").and_then(|v| v.as_bool()).unwrap_or(true),
            "apply_sleeve_bend_radius": sl.get("apply_sleeve_bend_radius").and_then(|v| v.as_bool()).unwrap_or(false),
            "sleeve_req_r_mm": sl.get("sleeve_req_r_mm").cloned().unwrap_or(Value::Null),
            "floor_lift_mm": sl.get("floor_lift_mm").cloned().unwrap_or(Value::Null)
        });
        if let Some(sp) = extra_spiral_pitch {
            rec_obj["pitch_mm"] = json!(sp);
            rec_obj["wall_mm"] = json!(wall);
            rec_obj["sleeve_od_mm"] = json!(sleeve_od);
        }
        updated_sleeves.push(rec_obj);
    }

    (updated_sleeves, bodies, feats, sketches)
}

// ============================================================================
// 3. VG95234 등록 포트 ↔ 원클릭 자동 배선 (`route-between-ports`)
// ============================================================================

#[derive(Debug, Deserialize)]
struct RouteBetweenPortsParams {
    #[serde(default)]
    from_port_target: Vec<Value>,
    #[serde(default)]
    to_port_target: Vec<Value>,
    #[serde(default)]
    from_port_id: String,
    #[serde(default)]
    to_port_id: String,
    #[serde(default)]
    mid_waypoints: Vec<Value>,
    #[serde(default)]
    signal_name: String,
    #[serde(default = "default_wire_spec")]
    wire_spec: String,
    #[serde(default = "default_four_cores")]
    wire_count: u32,
    #[serde(default = "default_true")]
    strip_jacket: bool,
    #[serde(default)]
    auto_strip_length: bool,
    #[serde(default = "default_strip_len")]
    strip_start_mm: f64,
    #[serde(default = "default_strip_len")]
    strip_end_mm: f64,
    #[serde(default = "default_jacket_wall")]
    jacket_wall_mm: f64,
    #[serde(default = "default_strip_spread")]
    strip_spread_mm: f64,
    #[serde(default = "default_none")]
    terminal_finish: String,
    #[serde(default = "default_same")]
    terminal_end_finish: String,
    #[serde(default = "default_auto")]
    ring_bolt_size: String,
    #[serde(default = "default_auto")]
    terminal_orient: String,
    #[serde(default = "default_bolt_center")]
    terminal_anchor: String,
    #[serde(default = "default_terminal_len")]
    terminal_length_mm: f64,
    #[serde(default)]
    add_marker_sleeves: bool,
    #[serde(default)]
    custom_name: String,
    #[serde(default = "default_auto")]
    start_conn_gender: String,
    #[serde(default = "default_auto")]
    end_conn_gender: String,
    #[serde(default = "default_true")]
    twin_polarized_no_jacket: bool,
    #[serde(default = "default_auto")]
    jacket_color: String,
    #[serde(default)]
    start_term_angle_deg: f64,
    #[serde(default)]
    end_term_angle_deg: f64,
    #[serde(default = "default_true")]
    assign_colors: bool,
    #[serde(default)]
    sag_mm: f64,
    #[serde(default = "default_end_slack")]
    end_slack_mm: f64,
    #[serde(default)]
    hide_helper_sketches: bool,
    #[serde(default)]
    group_bodies: bool,
    #[serde(default)]
    group_timeline: bool,
}

fn default_four_cores() -> u32 { 4 }
fn default_end_slack() -> f64 { 50.0 }

pub(crate) fn load_connector_ports() -> serde_json::Map<String, Value> {
    let Ok(res) = run_cmd("storage.get", json!({})) else {
        return serde_json::Map::new();
    };
    res.get("document")
        .and_then(|d| d.get("connectors"))
        .and_then(|c| c.as_object())
        .cloned()
        .unwrap_or_default()
}

fn resolve_connector_port(
    pick: &[Value],
    manual_id: &str,
    ports: &serde_json::Map<String, Value>,
) -> Option<(String, Value)> {
    if let Some(bname) = pick
        .first()
        .and_then(|it| it.get("body").or_else(|| it.get("name")))
        .and_then(|v| v.as_str())
    {
        for (cid, rec) in ports {
            let match_primary = rec.get("body_name").and_then(|v| v.as_str()) == Some(bname);
            let match_any = rec
                .get("all_bodies")
                .and_then(|v| v.as_array())
                .map(|arr| arr.iter().any(|x| x.as_str() == Some(bname)))
                .unwrap_or(false);
            if match_primary || match_any {
                return Some((cid.clone(), rec.clone()));
            }
        }
    }
    let id = manual_id.trim();
    if !id.is_empty() {
        if let Some(rec) = ports.get(id) {
            return Some((id.to_string(), rec.clone()));
        }
        for (cid, rec) in ports {
            if cid.eq_ignore_ascii_case(id) {
                return Some((cid.clone(), rec.clone()));
            }
        }
    }
    None
}

pub(crate) fn update_port_route_dialog_fields(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let f_pick = vals.get("from_port_target").and_then(|v| v.as_array()).cloned().unwrap_or_default();
    let t_pick = vals.get("to_port_target").and_then(|v| v.as_array()).cloned().unwrap_or_default();
    let f_man = vals.get("from_port_id").and_then(|v| v.as_str()).unwrap_or("");
    let t_man = vals.get("to_port_id").and_then(|v| v.as_str()).unwrap_or("");

    let ports = load_connector_ports();
    let mut patch = serde_json::Map::new();
    let f_res = resolve_connector_port(&f_pick, f_man, &ports);
    let t_res = resolve_connector_port(&t_pick, t_man, &ports);

    if let Some((ref id, _)) = f_res {
        if id.chars().count() <= 80 {
            patch.insert("from_port_id".to_string(), json!({ "value": id }));
        }
    }
    if let Some((ref id, _)) = t_res {
        if id.chars().count() <= 80 {
            patch.insert("to_port_id".to_string(), json!({ "value": id }));
        }
    }
    let mut ids: Vec<String> = ports.keys().cloned().collect();
    ids.sort();
    let summary = match (&f_res, &t_res) {
        (Some((fid, frec)), Some((tid, trec))) => {
            let fp = frec.get("cable_port").and_then(|c| c.get("xyz_mm")).and_then(parse_vec3).unwrap_or([0.0; 3]);
            let tp = trec.get("cable_port").and_then(|c| c.get("xyz_mm")).and_then(parse_vec3).unwrap_or([0.0; 3]);
            format!("자동 배선 준비: {fid} → {tid} (직선 거리 {:.1}mm)", dist3(fp, tp))
        }
        _ if ids.is_empty() => "등록된 커넥터 포트가 없습니다. '4. VG95234 Ports › 커넥터 포트 등록'을 먼저 실행하세요.".to_string(),
        _ => format!("시작·끝 커넥터를 클릭하거나 ID 입력 | 등록 포트 ({}개): {}", ids.len(), ids.join(", ")),
    };
    patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&summary, 260) }));
    let f_choices = crate::harness_mod::build_port_dropdown_choices(&ports, None, f_man, 80);
    let t_choices = crate::harness_mod::build_port_dropdown_choices(&ports, None, t_man, 80);
    crate::harness_mod::merge_field_choices(&mut patch, "from_port_id", f_choices, 80);
    crate::harness_mod::merge_field_choices(&mut patch, "to_port_id", t_choices, 80);
    enforce_choices_and_value_bounds(&mut patch, "from_port_id", 80);
    let rp_sfin = vals.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let rp_efin = crate::specs::resolve_effective_end_finish(
        rp_sfin,
        vals.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same"),
    );
    let rp_spec = vals.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("kiv_1.5sq");
    let rp_od = find_wire_resolved(rp_spec).map(|w| w.od_mm).unwrap_or(2.8);
    let rp_area = crate::specs::estimate_area_sq(rp_spec, rp_od);
    crate::specs::apply_terminal_bolt_dialog_patch(&mut patch, &vals, rp_area, rp_od, rp_sfin, rp_efin);
    enforce_choices_and_value_bounds(&mut patch, "to_port_id", 80);
    crate::specs::apply_wire_family_dialog_patch(&mut patch, &vals, None);
    Ok(Value::Object(patch).to_string())
}

pub(crate) fn route_between_ports_core(
    from_id: &str,
    from_rec: &Value,
    to_id: &str,
    to_rec: &Value,
    mid_pts: &[[f64; 3]],
    signal_name: &str,
    wire_spec: &str,
    wire_count: u32,
    strip_jacket: bool,
    auto_strip_length: bool,
    strip_start_mm: f64,
    strip_end_mm: f64,
    jacket_wall_mm: f64,
    strip_spread_mm: f64,
    terminal_finish: &str,
    terminal_end_finish: &str,
    ring_bolt_size: &str,
    terminal_orient: &str,
    terminal_anchor: &str,
    terminal_length_mm: f64,
    add_marker_sleeves: bool,
    assign_colors: bool,
    sag_mm: f64,
    end_slack_mm: f64,
    hide_helper_sketches: bool,
    group_bodies: bool,
    group_timeline: bool,
    core_assignments: Vec<Value>,
    load_current_a: Option<f64>,
) -> Result<Value, PluginError> {
    let in_preview = is_preview_mode();
    let core_assignments = if core_assignments.is_empty() { Value::Null } else { json!(core_assignments) };
    let _core_color_guard = crate::strip_engine::CoreColorGuard::enter(Some(&core_assignments));
    let p_start = from_rec
        .get("cable_port")
        .and_then(|c| c.get("xyz_mm"))
        .and_then(parse_vec3)
        .unwrap_or([0.0, 0.0, 0.0]);
    let d_start = vec_norm(
        from_rec
            .get("cable_port")
            .and_then(|c| c.get("dir_xyz"))
            .and_then(parse_vec3)
            .unwrap_or([0.0, 0.0, 1.0]),
    )
    .unwrap_or([0.0, 0.0, 1.0]);
    let stub_s = from_rec.get("default_stub_mm").and_then(|v| v.as_f64()).unwrap_or(20.0);

    let p_end = to_rec
        .get("cable_port")
        .and_then(|c| c.get("xyz_mm"))
        .and_then(parse_vec3)
        .unwrap_or([100.0, 0.0, 0.0]);
    let d_end = vec_norm(
        to_rec
            .get("cable_port")
            .and_then(|c| c.get("dir_xyz"))
            .and_then(parse_vec3)
            .unwrap_or([0.0, 0.0, 1.0]),
    )
    .unwrap_or([0.0, 0.0, 1.0]);
    let stub_e = to_rec.get("default_stub_mm").and_then(|v| v.as_f64()).unwrap_or(20.0);

    let span = dist3(p_start, p_end);
    let eff_stub_s = stub_s.clamp(0.0, span * 0.30);
    let eff_stub_e = stub_e.clamp(0.0, span * 0.30);

    let mut spline_pts: Vec<[f64; 3]> = vec![p_start];
    if eff_stub_s >= 2.0 {
        spline_pts.push(vec_add(p_start, vec_scale(d_start, eff_stub_s)));
    }
    if mid_pts.is_empty() && sag_mm > 0.5 && span > 5.0 {
        let mid = [
            0.5 * (p_start[0] + p_end[0]),
            0.5 * (p_start[1] + p_end[1]),
            0.5 * (p_start[2] + p_end[2]) - sag_mm,
        ];
        spline_pts.push(mid);
    } else {
        spline_pts.extend_from_slice(mid_pts);
    }
    if eff_stub_e >= 2.0 {
        spline_pts.push(vec_add(p_end, vec_scale(d_end, eff_stub_e)));
    }
    spline_pts.push(p_end);

    let rp_has_mil_od = crate::specs::is_military_connector_finish(terminal_finish)
        || crate::specs::is_military_connector_finish(crate::specs::resolve_effective_end_finish(terminal_finish, terminal_end_finish));
    let (tag, bundle_od, single_core_od) = resolve_strip_specs(
        "wire",
        wire_spec,
        wire_count,
        8.0,
        strip_jacket || rp_has_mil_od,
        jacket_wall_mm,
    )?;

    let run_id = next_harness_run_id();
    let hid = format!("H_R{run_id}");
    let base_req_r = find_wire_resolved(wire_spec)
        .map(|w| w.req_radius_mm(bundle_od, "fixed", 0.0))
        .unwrap_or(bundle_od * 4.0);
    let req_r = if rp_has_mil_od { base_req_r.max(bundle_od * 5.0) } else { base_req_r };

    let area_sq = estimate_area_sq(wire_spec, single_core_od);
    let (eff_strip_s, eff_strip_e) = resolve_eff_strip_lens(
        strip_jacket,
        auto_strip_length,
        strip_start_mm,
        strip_end_mm,
        area_sq,
        single_core_od,
        terminal_finish,
        terminal_end_finish,
        ring_bolt_size,
    );
    let port_term_opts = TerminalOptions {
        start_finish: terminal_finish,
        end_finish: terminal_end_finish,
        length_mm: terminal_length_mm,
        area_sq,
        bolt_size: ring_bolt_size,
        orient: terminal_orient,
        anchor: terminal_anchor,
        start_face_normal: None,
        end_face_normal: None,
        start_exit_dir: None,
        end_exit_dir: None,
        multi_core_mode: "per_core",
        start_core_finishes: &[],
        end_core_finishes: &[],
        start_core_targets: &[],
        end_core_targets: &[],
        straight_margin_mm: Some(2.0),
    };
    let built = build_stripped_from_points(
        &spline_pts,
        false,
        false,
        req_r,
        true,
        run_id,
        &tag,
        bundle_od,
        single_core_od,
        wire_count,
        "solid",
        1.0,
        eff_strip_s,
        eff_strip_e,
        strip_spread_mm,
        assign_colors,
        port_term_opts,
        add_marker_sleeves,
        false,
        "ends",
        8.0,
        2.5,
    )?;

    // 외피를 벗기지 않는 단심은 본체 자체가 전선이므로 지정 색을 바로 칠합니다.
    let (body_color_tag, body_color_hex) = if wire_count == 1 && !strip_jacket && assign_colors {
        let c = core_assignments.get(0).cloned().unwrap_or(Value::Null);
        (c["color_tag"].clone(), c["color_hex"].clone())
    } else {
        (Value::Null, Value::Null)
    };
    if body_color_hex.as_str().is_some_and(|h| !h.is_empty()) {
        let _ = run_cmd("appearance.assign", json!({ "bodies": [&built.primary_body], "color": body_color_hex }));
    }

    if hide_helper_sketches {
        hide_sketches_in_browser(&built.owned_sketches);
    }

    let measured_len = estimate_spline3d_length(&spline_pts);
    let cut_len = measured_len + 2.0 * end_slack_mm.max(0.0);
    let (samples, _) = sample_centerline(&spline_pts, false);
    let min_r = compute_min_curvature_radius(&samples).map(|(r, _)| r);
    let (_, _, overall_status) = evaluate_feasibility(measured_len, span, min_r, bundle_od, req_r);

    let label = format!("{hid} · {from_id}→{to_id}");
    let body_group = if group_bodies {
        group_harness_bodies(&label, &built.all_bodies, in_preview)
    } else {
        None
    };
    let timeline_group = if group_timeline {
        group_harness_timeline(&label, &built.owned_features, in_preview)
    } else {
        None
    };

    let sig_val = if signal_name.trim().is_empty() {
        Value::Null
    } else {
        json!(signal_name.trim())
    };
    let rec = json!({
        "harness_id": hid,
        "route_kind": "auto_spline_3d",
        "owns_primary_sketch": true,
        "from_port": from_id,
        "to_port": to_id,
        "signal_name": sig_val,
        "core_assignments": core_assignments,
        "core_color": body_color_tag,
        "core_color_hex": body_color_hex,
        "load_current_a": load_current_a,
        "base_waypoints": [p_start, p_end],
        "spline_points": spline_pts,
        "sketch": built.jacket_sketch,
        "jacket_sketch": built.jacket_sketch,
        "cores_sketch": built.cores_sketch,
        "owned_sketches": built.owned_sketches,
        "owned_features": built.owned_features,
        "body_group": body_group,
        "timeline_group": timeline_group,
        "body": built.primary_body,
        "jacket_body": built.jacket_body,
        "start_core_bodies": built.start_core_bodies,
        "end_core_bodies": built.end_core_bodies,
        "terminal_bodies": built.terminal_bodies,
        "all_bodies": built.all_bodies,
        "sizing_mode": "wire",
        "wire_spec": wire_spec,
        "wire_count": wire_count,
        "bundle_od_mm": bundle_od,
        "single_core_od_mm": single_core_od,
        "harness_style": "solid",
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
        "add_marker_sleeves": add_marker_sleeves,
        "end_slack_mm": end_slack_mm,
        "measured_length_mm": measured_len,
        "estimated_cut_length_mm": cut_len,
        "overall_status": overall_status
    });
    save_harness_record_inner(&hid, rec, in_preview);

    log_msg(
        Level::Info,
        &format!(
            "[Harness-PortRoute] {hid} ({from_id} → {to_id}) 완료 | {wire_spec}×{wire_count}심 (Ø{bundle_od:.1}mm) | 실측={measured_len:.1}mm, 절단={cut_len:.1}mm | {overall_status}"
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": "route_between_ports",
        "harness_id": hid,
        "from_port": from_id,
        "to_port": to_id,
        "body": built.primary_body,
        "all_bodies": built.all_bodies,
        "body_group": body_group,
        "timeline_group": timeline_group,
        "measured_length_mm": measured_len,
        "estimated_cut_length_mm": cut_len,
        "overall_status": overall_status
    }))
}

pub(crate) fn execute_route_between_ports(params: &str) -> Result<String, PluginError> {
    let p: RouteBetweenPortsParams = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
    let ports = load_connector_ports();
    let (from_id, from_rec) = resolve_connector_port(&p.from_port_target, &p.from_port_id, &ports)
        .ok_or_else(|| invalid_input("from_port_id", "시작 커넥터 포트를 뷰포트에서 클릭하거나 ID를 입력해 주세요."))?;
    let (to_id, to_rec) = resolve_connector_port(&p.to_port_target, &p.to_port_id, &ports)
        .ok_or_else(|| invalid_input("to_port_id", "끝 커넥터 포트를 뷰포트에서 클릭하거나 ID를 입력해 주세요."))?;
    if from_id == to_id {
        return Err(invalid_input("to_port_id", "시작 포트와 끝 포트는 서로 다른 커넥터여야 합니다."));
    }

    let mut ctx = ResolveContext::default();
    let mut mid_pts: Vec<[f64; 3]> = Vec::new();
    for (i, raw) in p.mid_waypoints.iter().enumerate() {
        if let Some(wp) = resolve_waypoint(raw, i, "center", "nearest_end", &mut ctx) {
            mid_pts.push(wp.point);
        } else if let Some(pt) = raw.get("point").and_then(parse_vec3) {
            mid_pts.push(pt);
        }
    }

    let rp_has_mil = crate::specs::is_military_connector_finish(&p.terminal_finish)
        || crate::specs::is_military_connector_finish(crate::specs::resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish));
    let _rp_state_guard = crate::harness_mod::ActiveBuildStateGuard::enter(
        &p.start_conn_gender,
        &p.end_conn_gender,
        p.start_term_angle_deg,
        p.end_term_angle_deg,
        p.twin_polarized_no_jacket && !rp_has_mil,
    );
    let mut out = route_between_ports_core(
        &from_id,
        &from_rec,
        &to_id,
        &to_rec,
        &mid_pts,
        &p.signal_name,
        &p.wire_spec,
        p.wire_count,
        p.strip_jacket,
        p.auto_strip_length,
        p.strip_start_mm,
        p.strip_end_mm,
        p.jacket_wall_mm,
        p.strip_spread_mm,
        &p.terminal_finish,
        &p.terminal_end_finish,
        &p.ring_bolt_size,
        &p.terminal_orient,
        &p.terminal_anchor,
        p.terminal_length_mm,
        p.add_marker_sleeves,
        p.assign_colors,
        p.sag_mm,
        p.end_slack_mm,
        p.hide_helper_sketches,
        p.group_bodies,
        p.group_timeline,
        Vec::new(),
        None,
    )?;
    if let Some(hid) = out.get("harness_id").and_then(|v| v.as_str()).map(String::from) {
        let mut hmap = load_harness_records();
        if let Some(rec) = hmap.get_mut(&hid) {
            let bod = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(6.0);
            rec["display_name"] = json!(p.custom_name.trim());
            rec["start_conn_gender"] = json!(p.start_conn_gender);
            rec["end_conn_gender"] = json!(p.end_conn_gender);
            rec["twin_polarized_no_jacket"] = json!(p.twin_polarized_no_jacket);
            rec["jacket_color"] = json!(p.jacket_color);
            rec["start_term_angle_deg"] = json!(p.start_term_angle_deg);
            rec["end_term_angle_deg"] = json!(p.end_term_angle_deg);
            rec["mil_start_part"] = json!(crate::specs::format_military_part_code(&p.terminal_finish, &p.start_conn_gender, bod, p.wire_count));
            rec["mil_end_part"] = json!(crate::specs::format_military_part_code(
                crate::specs::resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish),
                &p.end_conn_gender,
                bod,
                p.wire_count
            ));
            let jhex_opt = crate::specs::resolve_swatch_color_hex(&p.jacket_color).or_else(|| {
                if rp_has_mil && p.jacket_color == "auto" { Some("#1f2937") } else { None }
            });
            if let Some(jhex) = jhex_opt {
                if let Some(tb) = rec.get("jacket_body").or_else(|| rec.get("body")).and_then(|v| v.as_str()) {
                    let _ = run_cmd("appearance.assign", json!({ "bodies": [tb], "color": jhex }));
                }
            }
            if !is_preview_mode() {
                save_harness_record_inner(&hid, rec.clone(), false);
            }
        }
        out["display_name"] = json!(p.custom_name.trim());
    }
    Ok(out.to_string())
}
