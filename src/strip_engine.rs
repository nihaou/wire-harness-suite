//! 외피(Jacket) + 양단 피복 탈피(Strip) + 내부 심선(Internal Cores) + 전오전기 JOR 링단자 / JOP·JOV 핀단자 / JOY Y-단자 / 페룰 + 마커 슬리브 + 다심 개별 분기(Fan-out)/공압착 3D 생성 엔진 (v0.6.0)
//! - 모든 탈피 심선·압착 배럴·핀 팁·식별 마커 슬리브 경로를 단 1개의 공용 3D 스케치(`CoresSk`)에 생성합니다.
//! - JOR 링단자·JOY Y-단자는 실제 프레스 성형 동단자처럼 **원형 링 + 테이퍼 목(Neck/Palm) 일체형 윤곽**과
//!   **압착 배럴 바닥면 평탄 정렬(Flush Bottom)** 로 모델링되며, 기본값(`bolt_center`)에서 클릭한 시작·끝점에 볼트 홀 중심이 일치합니다.

use std::collections::BTreeMap;
use std::cell::RefCell;

thread_local! {
    static ACTIVE_CONN_GENDERS: RefCell<(String, String)> = const { RefCell::new((String::new(), String::new())) };
    static ACTIVE_TERM_ANGLES: RefCell<(f64, f64)> = const { RefCell::new((0.0, 0.0)) };
    static ACTIVE_CORE_COUNT: std::cell::Cell<usize> = const { std::cell::Cell::new(1) };
}

pub(crate) fn set_active_core_count(count: usize) {
    ACTIVE_CORE_COUNT.with(|c| c.set(count.max(1)));
}

pub(crate) fn active_core_count() -> usize {
    ACTIVE_CORE_COUNT.with(|c| c.get().max(1))
}

/// 전 커넥터 통합 접점 기준 암수 해석:
/// - 명시적 `"male"` → `"male"` (돌출 수핀 / Pin)
/// - 명시적 `"female"` → `"female"` (암소켓 구멍 / Socket)
/// - `"auto"`: XT30/60/90 = `"female"`(배터리 측 안전 소켓), Anderson = `"hermaphroditic"`,
///   그 외 원형·군용·상용 플러그 = `"male"`(케이블 측 수핀)
pub(crate) fn effective_conn_gender(finish: &str, raw_gender: &str) -> &'static str {
    match raw_gender.trim().to_ascii_lowercase().as_str() {
        "male" | "pin" | "p" => "male",
        "female" | "socket" | "s" => "female",
        _ => match finish {
            "conn_xt30" | "conn_xt60" | "conn_xt90" => "female",
            "conn_anderson" => "hermaphroditic",
            _ => "male",
        },
    }
}

/// v1.12.0: 현재 생성/수정 중인 케이블의 시작·끝 커넥터 암수(`"auto"|"male"|"female"`) 설정
pub(crate) fn set_active_conn_genders(start_g: &str, end_g: &str) {
    ACTIVE_CONN_GENDERS.with(|cell| {
        *cell.borrow_mut() = (start_g.to_string(), end_g.to_string());
    });
}

/// v1.16.0: 현재 생성/수정 중인 케이블의 시작·끝 회전각(도) 설정 — XT30/60/90 하우징 및 적/흑 2선 극성축 연동
pub(crate) fn set_active_term_angles(start_deg: f64, end_deg: f64) {
    ACTIVE_TERM_ANGLES.with(|cell| {
        let s = if start_deg.is_finite() { start_deg } else { 0.0 };
        let e = if end_deg.is_finite() { end_deg } else { 0.0 };
        *cell.borrow_mut() = (s, e);
    });
}

pub(crate) fn active_term_angle_deg(is_start: bool) -> f64 {
    ACTIVE_TERM_ANGLES.with(|cell| {
        let a = *cell.borrow();
        if is_start { a.0 } else { a.1 }
    })
}

/// 단위 축 `axis` 기준 오른손 회전(Rodrigues 공식)
fn rotate_around_unit_axis(v: [f64; 3], axis: [f64; 3], angle_deg: f64) -> [f64; 3] {
    if angle_deg.abs() < 1e-6 {
        return v;
    }
    let k = match vec_norm(axis) {
        Some(u) => u,
        None => return v,
    };
    let rad = angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let kv = vec_dot(k, v);
    let kxv = vec_cross(k, v);
    vec_add(
        vec_add(vec_scale(v, c), vec_scale(kxv, s)),
        vec_scale(k, kv * (1.0 - c)),
    )
}

/// v1.16.0: 회전각(`angle_deg`)이 반영된 XT30/XT60/XT90 넓이축(±X) 계산
/// - `0°`: 평평한 쪽(-x_ax) = + (빨강), 모따기 쪽(+x_ax) = - (검정)
/// - `180°`: 좌우 +/- 극성 방향 반전
pub(crate) fn xt_wide_axis_deg(t_c: [f64; 3], angle_deg: f64) -> [f64; 3] {
    let ref_up = if t_c[0].abs() < 0.8 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let base = vec_norm(vec_cross(ref_up, t_c)).unwrap_or([1.0, 0.0, 0.0]);
    vec_norm(rotate_around_unit_axis(base, t_c, angle_deg)).unwrap_or(base)
}

/// 단위 축 `t_c`에 수직인 목표 극성/넓이축 `target_x`와 `xt_wide_axis_deg(t_c, angle_deg)`가 일치하도록 회전각(도)을 역산합니다.
pub(crate) fn solve_xt_wide_angle_deg(t_c: [f64; 3], target_x: [f64; 3]) -> f64 {
    let Some(u_t) = vec_norm(t_c) else {
        return 0.0;
    };
    let proj = vec_sub(target_x, vec_scale(u_t, vec_dot(target_x, u_t)));
    let Some(u_tgt) = vec_norm(proj) else {
        return 0.0;
    };
    let base = xt_wide_axis_deg(u_t, 0.0);
    let sin_a = vec_dot(vec_cross(base, u_tgt), u_t);
    let cos_a = vec_dot(base, u_tgt).clamp(-1.0, 1.0);
    let deg = sin_a.atan2(cos_a).to_degrees();
    if deg.is_finite() { deg } else { 0.0 }
}

/// v1.15.0: XT30/XT60/XT90 커넥터 하우징과 극성 2선(+빨강/-검정)이 0.0mm 오차로 공유하는 넓이축(±X) 계산
#[allow(dead_code)]
pub(crate) fn xt_wide_axis(t_c: [f64; 3]) -> [f64; 3] {
    xt_wide_axis_deg(t_c, 0.0)
}

fn active_conn_gender(is_start: bool) -> String {
    ACTIVE_CONN_GENDERS.with(|cell| {
        let g = cell.borrow();
        if is_start { g.0.clone() } else { g.1.clone() }
    })
}
use serde_json::{json, Value};

use crate::harness_mod::{
    dedup_preserve_endpoints, dist3, extract_created_curves_3d, extract_scalar_sketch_ref,
    invalid_input, log_msg, mm_expr, run_cmd, vec_add, vec_cross, vec_dot, vec_len, vec_norm,
    vec_scale, vec_sub,
};
use crate::host::{Level, PluginError};
use crate::specs::{
    calc_bundle_od, find_wire_resolved, resolve_effective_end_finish, resolve_jop_pin_spec,
    resolve_jor_ring_spec,
};

pub(crate) const MAX_VISUAL_CORES: usize = 16;
pub(crate) const JACKET_COLOR_HEX: &str = "#2b3038";
pub(crate) const FERRULE_COLOR_HEX: &str = "#cfd6df";
pub(crate) const JOR_METAL_COLOR_HEX: &str = "#d5dce4";
pub(crate) const COPPER_COLOR_HEX: &str = "#c87533";
pub(crate) const CRIMP_SLEEVE_COLOR_HEX: &str = "#d4a24c";
pub(crate) const MARKER_SLEEVE_COLOR_HEX: &str = "#f4b400";

#[derive(Debug, Clone)]
pub(crate) struct CoreFanoutTarget {
    /// 실제 장착면 위의 중심점 (링 볼트 중심 / 핀 삽입구 중심 / 일반 목표점)
    pub mount_pt: [f64; 3],
    /// 자동 감지 또는 지정된 장착면 외향 법선 (+nf)
    pub face_normal: Option<[f64; 3]>,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct TerminalOptions<'a> {
    pub start_finish: &'a str,
    pub end_finish: &'a str,
    pub length_mm: f64,
    pub area_sq: f64,
    pub bolt_size: &'a str,
    pub orient: &'a str,
    /// `"bolt_center"` (기본: 볼트 홀 중심 = 클릭점, 전선은 배럴 입구까지만 자동 절단) | `"wire_tip"` (클릭점 앞쪽으로 단자 돌출)
    pub anchor: &'a str,
    /// 시작단 기준면 외향 법선 (링단자 뒷면 밀착면 법선 / 핀단자 삽입구 외향 법선)
    pub start_face_normal: Option<[f64; 3]>,
    /// 끝단 기준면 외향 법선
    pub end_face_normal: Option<[f64; 3]>,
    /// 시작단 케이블 진출 방향 (링단자 배럴 출구 방향 / 핀단자 인출 방향; 단자 외향 `t_out = -exit_dir`)
    pub start_exit_dir: Option<[f64; 3]>,
    /// 끝단 케이블 진출 방향
    pub end_exit_dir: Option<[f64; 3]>,
    /// 다심 끝단 처리 방식: `"per_core"`(기본: 심선별 개별 단자) | `"common_crimp"`(다심을 1개 단자에 공압착)
    pub multi_core_mode: &'a str,
    /// 시작단 심선별 개별 단자 목록 (인덱스별 덮어쓰기, 비어 있으면 `start_finish`)
    pub start_core_finishes: &'a [String],
    /// 끝단 심선별 개별 단자 목록 (인덱스별 덮어쓰기, 비어 있으면 `effective_end()`)
    pub end_core_finishes: &'a [String],
    /// 시작단 심선별 개별 목표 위치 (비어 있으면 기본 묶음 벌어짐)
    pub start_core_targets: &'a [CoreFanoutTarget],
    /// 끝단 심선별 개별 목표 위치 (비어 있으면 기본 묶음 벌어짐)
    pub end_core_targets: &'a [CoreFanoutTarget],
    /// 단자 절연 칼라 후단 직선 유지 길이(mm). `None`이면 기존 자동 여유(7~18mm), `Some(v)`이면 0~50mm 지정값 사용.
    pub straight_margin_mm: Option<f64>,
}

pub(crate) fn parse_core_finish_token(tok: &str) -> Option<&'static str> {
    match tok.trim().to_ascii_lowercase().as_str() {
        "ring" | "ring_terminal" | "jor" | "o" | "링" | "링단자" => Some("ring_terminal"),
        "pin" | "pin_terminal" | "jop" | "jov" | "핀" | "핀단자" => Some("pin_terminal"),
        "fork" | "fork_terminal" | "joy" | "y" | "포크" | "y단자" => Some("fork_terminal"),
        "ferrule" | "frl" | "페룰" => Some("ferrule"),
        "bare" | "bare_copper" | "copper" | "cu" | "도체" => Some("bare_copper"),
        "sleeve" | "crimp_sleeve" | "slv" | "슬리브" => Some("crimp_sleeve"),
        "none" | "off" | "-" | "없음" => Some("none"),
        _ => None,
    }
}

/// 2번 심선 단자 드롭다운(`core2_override`) + 3심 이상 규칙 문자열(`spec_str`, 예: `"E1:ring,E2:pin,E3:fork"`)을
/// 심선 인덱스별(`0..count`) 단자 코드 벡터로 전개합니다.
pub(crate) fn build_per_core_finishes(
    is_start: bool,
    count: usize,
    default_finish: &str,
    core2_override: &str,
    spec_str: &str,
) -> Vec<String> {
    let n = count.max(1);
    let base = if default_finish.starts_with("conn_")
        || crate::specs::is_vg95234_finish(default_finish)
        || crate::specs::is_military_connector_finish(default_finish)
        || crate::specs::is_builtin_connector_finish(default_finish)
    {
        "none"
    } else {
        default_finish
    };
    let mut out = vec![base.to_string(); n];
    if n >= 2 {
        let c2 = core2_override.trim();
        if !c2.is_empty() && !c2.eq_ignore_ascii_case("same") {
            if let Some(norm) = parse_core_finish_token(c2) {
                out[1] = norm.to_string();
            }
        }
    }
    for raw in spec_str.split([',', ';', '\n']) {
        let item = raw.trim();
        if item.is_empty() {
            continue;
        }
        let Some((lhs, rhs)) = item.split_once(':').or_else(|| item.split_once('=')) else {
            continue;
        };
        let Some(fin) = parse_core_finish_token(rhs) else {
            continue;
        };
        let key = lhs.trim().to_ascii_uppercase();
        let (applies, num_part) = if let Some(r) = key.strip_prefix('S') {
            (is_start, r)
        } else if let Some(r) = key.strip_prefix('E') {
            (!is_start, r)
        } else if let Some(r) = key.strip_prefix('C') {
            (true, r)
        } else {
            (true, key.as_str())
        };
        if !applies {
            continue;
        }
        if let Ok(one_based) = num_part.trim().parse::<usize>() {
            if one_based >= 1 && one_based <= n {
                out[one_based - 1] = fin.to_string();
            }
        }
    }
    out
}

impl<'a> TerminalOptions<'a> {
    pub(crate) fn effective_end(&self) -> &'a str {
        resolve_effective_end_finish(self.start_finish, self.end_finish)
    }

    pub(crate) fn finish_for_core(&self, is_start: bool, core_idx: usize) -> &str {
        let slice = if is_start {
            self.start_core_finishes
        } else {
            self.end_core_finishes
        };
        if let Some(s) = slice.get(core_idx) {
            let t = s.trim();
            if !t.is_empty() && !t.eq_ignore_ascii_case("same") {
                return t;
            }
        }
        if is_start {
            self.start_finish
        } else {
            self.effective_end()
        }
    }

    pub(crate) fn is_common_crimp(&self) -> bool {
        self.multi_core_mode == "common_crimp"
    }

    pub(crate) fn any_enabled(&self) -> bool {
        let active = |f: &str| !f.is_empty() && f != "none" && !crate::specs::is_vg95234_finish(f);
        active(self.start_finish)
            || active(self.effective_end())
            || self.start_core_finishes.iter().any(|s| active(s))
            || self.end_core_finishes.iter().any(|s| active(s))
    }

    pub(crate) fn is_wire_tip_anchor(&self) -> bool {
        self.anchor == "wire_tip"
    }
}

/// 단자 끝단 정렬·트림·직선 유지 구간 규격 (기준점 `p_tip`에서 전선 쪽 `exit_dir` 방향 거리, mm)
#[derive(Debug, Clone, Copy)]
pub(crate) struct TerminalLeadSpec {
    /// 전선 본체(절연 외피/심선)가 시작(또는 종료)되는 거리 (mm): 단자 배럴/페룰 내부 안전 안착 지점
    pub trim_mm: f64,
    /// 절연 칼라/슬리브/페룰의 후단 끝 위치 (mm)
    pub collar_back_mm: f64,
    /// 전선이 단자 축과 100% 직선 동축을 유지해야 하는 최소 끝점 거리 (mm, 칼라 후단 + 직선 여유)
    pub straight_end_mm: f64,
    /// 실제 단자가 적용되어 직선 동축 정렬이 필요한지 여부
    pub active: bool,
}

/// 모든 단자 타입(링·Y·핀·페룰·노출동선·슬리브)의 **외향 단자 축(`t_term_out`, 전선 → 단자 끝 방향)**을
/// 단일 규칙으로 통일 계산합니다. 전선이 단자에서 빠져나오는 방향은 `exit_dir = -t_term_out`입니다.
pub(crate) fn resolve_terminal_axis(
    finish: &str,
    t_out_raw: [f64; 3],
    face_nrm: Option<[f64; 3]>,
    forced_exit: Option<[f64; 3]>,
) -> [f64; 3] {
    let eff_t_out = match forced_exit.and_then(vec_norm) {
        Some(ed) => vec_scale(ed, -1.0),
        None => vec_norm(t_out_raw).unwrap_or([1.0, 0.0, 0.0]),
    };
    if matches!(finish, "ring_terminal" | "fork_terminal") {
        if let Some(nf) = face_nrm.and_then(vec_norm) {
            let t_proj = vec_sub(eff_t_out, vec_scale(nf, vec_dot(eff_t_out, nf)));
            return vec_norm(t_proj).unwrap_or_else(|| {
                let ref_v = if nf[2].abs() < 0.85 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
                vec_norm(vec_cross(ref_v, nf)).unwrap_or([1.0, 0.0, 0.0])
            });
        }
    }
    if matches!(finish, "pin_terminal" | "ferrule") || crate::specs::is_builtin_connector_finish(finish) {
        if let Some(nf) = face_nrm.and_then(vec_norm) {
            // v1.11.0: 핀단자·압축페룰·내장 7종 커넥터는 부착면이 있으면 기존 수평 방향과 무관하게 항상 법선(+nf)에 수직 직립!
            return vec_scale(nf, -1.0);
        }
    }
    eff_t_out
}

/// 단자 종류별 정확한 전선 절단(후퇴) 거리, 칼라 후단 거리, 직선 유지 구간 거리를 계산합니다.
pub(crate) fn terminal_end_lead_spec(
    finish: &str,
    area_sq: f64,
    core_od_mm: f64,
    bolt_size: &str,
    anchor: &str,
    term_len_mm: f64,
) -> TerminalLeadSpec {
    terminal_end_lead_spec_ex(finish, area_sq, core_od_mm, bolt_size, anchor, term_len_mm, None)
}

/// v1.2.3: 사용자 지정 단자 후단 직선 길이(`straight_margin_override`: 0~50mm)를 반영해
/// 단자 칼라 내부 직선 동축성을 유지하면서 칼라 끝 이후 직선 길이를 자유롭게 조절합니다.
pub(crate) fn terminal_end_lead_spec_ex(
    finish: &str,
    area_sq: f64,
    core_od_mm: f64,
    bolt_size: &str,
    anchor: &str,
    term_len_mm: f64,
    straight_margin_override: Option<f64>,
) -> TerminalLeadSpec {
    if finish.is_empty() || finish == "none" || crate::specs::is_vg95234_finish(finish) {
        return TerminalLeadSpec {
            trim_mm: 0.0,
            collar_back_mm: 0.0,
            straight_end_mm: 0.0,
            active: false,
        };
    }
    let strain_margin = match straight_margin_override {
        Some(v) if v.is_finite() && v >= 0.0 => v.clamp(0.0, 50.0),
        _ => (core_od_mm * 2.5).clamp(7.0, 18.0),
    };
    let is_wire_tip = anchor == "wire_tip";
    match finish {
        "ring_terminal" | "fork_terminal" => {
            let s = resolve_jor_ring_spec(area_sq, core_od_mm, bolt_size, finish == "fork_terminal");
            let ro = s.ring_width_b_mm * 0.5;
            let neck = (ro * 0.65).clamp(2.5, 14.0);
            let ins_len = if s.insulated_collar_color.is_some() {
                (s.barrel_len_e_mm * 0.6).max(3.2)
            } else {
                0.0
            };
            if is_wire_tip {
                let d_barrel_back = s.barrel_len_e_mm * 0.35;
                let d_collar_back = d_barrel_back + ins_len;
                TerminalLeadSpec {
                    trim_mm: 0.0,
                    collar_back_mm: d_collar_back,
                    straight_end_mm: d_collar_back + strain_margin,
                    active: true,
                }
            } else {
                let d_barrel_front = ro + neck * 0.55;
                let d_barrel_back = d_barrel_front + s.barrel_len_e_mm;
                let d_collar_back = d_barrel_back + ins_len;
                // 절연 슬리브(적/청/황)가 있는 링/Y 단자는 전선 피복이 절연 칼라 내부(배럴 후단 ~0.8mm 안쪽)에서
                // 정지하도록 후퇴시켜 전선이 은색 금속 배럴 측면으로 절대 튀어나오지 않게 합니다.
                let trim = if s.insulated_collar_color.is_some() {
                    d_barrel_back - (s.barrel_len_e_mm * 0.15).min(0.8)
                } else {
                    d_barrel_front + s.barrel_len_e_mm * 0.45
                };
                TerminalLeadSpec {
                    trim_mm: trim,
                    collar_back_mm: d_collar_back,
                    straight_end_mm: d_collar_back + strain_margin,
                    active: true,
                }
            }
        }
        "pin_terminal" => {
            let s = resolve_jop_pin_spec(area_sq, core_od_mm);
            if is_wire_tip {
                let d_collar_back = s.collar_len_e_mm * 0.35;
                TerminalLeadSpec {
                    trim_mm: 0.0,
                    collar_back_mm: d_collar_back,
                    straight_end_mm: d_collar_back + strain_margin,
                    active: true,
                }
            } else {
                let d_collar_back = s.pin_len_f_mm + s.collar_len_e_mm;
                let trim = s.pin_len_f_mm + s.collar_len_e_mm * 0.35;
                TerminalLeadSpec {
                    trim_mm: trim,
                    collar_back_mm: d_collar_back,
                    straight_end_mm: d_collar_back + strain_margin,
                    active: true,
                }
            }
        }
        "ferrule" | "bare_copper" => {
            let tlen = term_len_mm.clamp(2.0, 50.0);
            // 압축페룰/노출동선은 전선 외경보다 작으므로 전선 피복을 페룰 후단(0.4mm 중첩)에서 정확히 정지
            let trim = (tlen - 0.4).max(0.5);
            TerminalLeadSpec {
                trim_mm: trim,
                collar_back_mm: tlen,
                straight_end_mm: tlen + strain_margin,
                active: true,
            }
        }
        "crimp_sleeve" => {
            let tlen = term_len_mm.clamp(2.0, 50.0);
            TerminalLeadSpec {
                trim_mm: 0.4,
                collar_back_mm: tlen,
                straight_end_mm: tlen + strain_margin,
                active: true,
            }
        }
        f if crate::specs::is_builtin_connector_finish(f) => {
            let (_, rear_mm) = crate::specs::builtin_connector_profile_mm(f);
            TerminalLeadSpec {
                trim_mm: (rear_mm - 2.0).max(2.0),
                collar_back_mm: rear_mm,
                straight_end_mm: rear_mm + strain_margin,
                active: true,
            }
        }
        _ => TerminalLeadSpec {
            trim_mm: 0.0,
            collar_back_mm: 0.0,
            straight_end_mm: 0.0,
            active: false,
        },
    }
}

/// 전선 끝점(`p_tip`)에 전오 JOR/JOY/JOP 단자를 체결할 때 전선 본체(외피 또는 절연 심선)가
/// 볼트 홀이나 금속 핀을 침범하지 않도록 배럴 입구까지 후퇴시킬 길이(mm)를 반환합니다.
pub(crate) fn terminal_cable_trim_mm(
    finish: &str,
    area_sq: f64,
    core_od_mm: f64,
    bolt_size: &str,
    anchor: &str,
) -> f64 {
    if anchor == "wire_tip" {
        return 0.0;
    }
    match finish {
        "ring_terminal" | "fork_terminal" | "pin_terminal" => {
            terminal_end_lead_spec(finish, area_sq, core_od_mm, bolt_size, anchor, 10.0).trim_mm
        }
        f if crate::specs::is_builtin_connector_finish(f) => {
            terminal_end_lead_spec(f, area_sq, core_od_mm, bolt_size, anchor, 10.0).trim_mm
        }
        _ => 0.0,
    }
}

/// 단자 직선 동축 4점 제어점 열의 끝점(`Q3`)이 단자 기준점(`p0`)으로부터 떨어진 정확한 거리(mm)를 반환합니다.
/// `auto_spline_harness` / `edit_harness`의 `T1` 직선 리드 끝점과 `build_terminal_aligned_control_points_with_bend`의
/// `Q3`가 0.000mm 오차로 일치하도록 단일 공식을 공유합니다.
pub(crate) fn terminal_lead_q3_mm(spec: TerminalLeadSpec) -> f64 {
    if !spec.active {
        return 0.0;
    }
    let trim = spec.trim_mm.max(0.0);
    let req_straight = (spec.straight_end_mm.max(spec.collar_back_mm + 0.2) - trim).max(2.0);
    let lead = (req_straight / 0.62).clamp(3.0, 80.0);
    trim + lead
}

/// 직선 진출 끝점 `t1`에서 단위 방향 `u_dir`로 접선 진출하여 `req_r_mm` 반경의 **정확한 원호**를 그린 뒤
/// 목표점 `target`을 향해 정확히 접선 이탈하는 3D B-스플라인 원호 제어점 목록(`t1` 제외)을 반환합니다.
/// - 90° 직각뿐 아니라 135° 핀단자 수직 진출 후 하향 복귀 같은 둔각 회전에서도 급꺾임/돌출 없이
///   물리적으로 가능한 최대 반경(`r_max`) 이내에서 일정 곡률 반경(`R_eff ≈ req_r_mm`)을 형성합니다.
pub(crate) fn build_tangent_circle_arc_3d(
    t1: [f64; 3],
    u_dir: [f64; 3],
    target: [f64; 3],
    req_r_mm: f64,
    pipe_r_mm: f64,
) -> Vec<[f64; 3]> {
    if !req_r_mm.is_finite() || req_r_mm <= 0.5 {
        return Vec::new();
    }
    let Some(u) = vec_norm(u_dir) else {
        return Vec::new();
    };
    let v = vec_sub(target, t1);
    let dist_v = vec_len(v);
    if dist_v < 2.0 {
        return Vec::new();
    }
    let a = vec_dot(v, u);
    let v_lat = vec_sub(v, vec_scale(u, a));
    let b = vec_len(v_lat);
    let turn_rad = b.atan2(a);
    if turn_rad.to_degrees() < 12.0 || b < 0.8 {
        return Vec::new();
    }
    let Some(w) = vec_norm(v_lat) else {
        return Vec::new();
    };

    // 목표점이 원(중심 O = t1 + R*w, 반경 R) 바깥에 있으면서
    // 이탈 접선이 목표점 방향으로 전진(phi_t2 >= 0.18 rad, sweep <= 2.96 rad)하도록
    // 물리적으로 가능한 최대 반경 r_arc(<= req_r_mm * 1.05)를 이진 탐색으로 산출합니다.
    // (35mm 인접 6홀 플랜지처럼 아래쪽 근거리 경유점으로 수직 핀단자에서 내려갈 때도 절대 빈 배열로 포기하지 않음!)
    let k = 1.10_f64 * 1.10 - 1.0; // 0.21
    let r_geom_max = (-b + (b * b + k * (a * a + b * b)).sqrt()) / k;
    if !r_geom_max.is_finite() || r_geom_max < 1.2 {
        return Vec::new();
    }
    let eval_sweep = |r: f64| -> Option<(f64, f64)> {
        if r <= 0.5 {
            return None;
        }
        let dx = b - r;
        let dy = a;
        let d_oc = (dx * dx + dy * dy).sqrt();
        if d_oc <= r * 1.04 {
            return None;
        }
        let phi_p = dy.atan2(dx);
        let alpha = (r / d_oc).clamp(-1.0, 1.0).acos();
        let phi_t2 = phi_p + alpha;
        let sweep = std::f64::consts::PI - phi_t2;
        if (0.15..=2.96).contains(&sweep) {
            Some((phi_t2, sweep))
        } else {
            None
        }
    };

    let r_floor = (pipe_r_mm * 1.15).max(1.2);
    let r_upper = (req_r_mm * 1.05).min(r_geom_max);
    let (r_arc, phi_t2, sweep) = if let Some((pt2, sw)) = eval_sweep(r_upper) {
        (r_upper, pt2, sw)
    } else {
        // r_upper에서 sweep > 2.96(원이 목표점보다 넓음)인 경우, 전진 접선을 만족하는 최대 반경을 이진 탐색
        let mut lo = r_floor.min(b * 0.44).max(1.2);
        let mut hi = r_upper;
        let mut best: Option<(f64, f64, f64)> = eval_sweep(lo).map(|(p, s)| (lo, p, s));
        for _ in 0..16 {
            let mid = 0.5 * (lo + hi);
            if let Some((p, s)) = eval_sweep(mid) {
                best = Some((mid, p, s));
                lo = mid;
            } else {
                hi = mid;
            }
        }
        match best {
            Some(v) => v,
            None => return Vec::new(),
        }
    };

    let o_ctr = vec_add(t1, vec_scale(w, r_arc));
    let n_arc = ((sweep.to_degrees() / 22.0).ceil() as usize).clamp(3, 8);
    let mut out: Vec<[f64; 3]> = Vec::with_capacity(n_arc + 2);
    for m in 1..=n_arc {
        let phi = std::f64::consts::PI - sweep * (m as f64) / (n_arc as f64);
        let pt = vec_add(
            o_ctr,
            vec_add(
                vec_scale(w, r_arc * phi.cos()),
                vec_scale(u, r_arc * phi.sin()),
            ),
        );
        out.push(pt);
    }
    if let (Some(&t2), Some(&prev)) = (out.last(), if out.len() >= 2 { Some(&out[out.len() - 2]) } else { Some(&t1) }) {
        let arc_chord = dist3(prev, t2);
        let u_out = vec_sub(vec_scale(w, phi_t2.sin()), vec_scale(u, phi_t2.cos()));
        if arc_chord > 0.8 && dist3(t2, target) > arc_chord * 2.2 {
            let guide = vec_add(t2, vec_scale(u_out, arc_chord));
            if dist3(guide, target) > arc_chord * 0.9 {
                out.push(guide);
            }
        }
    }
    out
}

/// 3차 클램프 균일 B-스플라인(`sketch.spline3d.control_point`)의 볼록 껍질 성질을 이용해
/// 단자가 부착된 시작/끝단에서 **4개의 엄격히 공선(collinear)인 제어점**을 단자 배럴 축(`exit_dir`)에 배치하여,
/// 전선이 단자 배럴·절연 칼라·페룰을 통과하고 칼라 뒤 직선 구간(`straight_end_mm`)까지
/// **곡률 0 / 편심 0.000mm의 완전한 직선 동축**을 유지한 뒤 C² 연속으로 부드럽게 휘어지도록 제어점 열을 생성합니다.
/// 반환값: `Some((points, use_control_spline))` (`use_control_spline == false`이면 완전 직선 `sketch.line3d`).
#[allow(clippy::too_many_arguments, dead_code)]
pub(crate) fn build_terminal_aligned_control_points(
    samples: &[[f64; 3]],
    cum_s: &[f64],
    frames: &[([f64; 3], [f64; 3], [f64; 3])],
    s_spec: TerminalLeadSpec,
    e_spec: TerminalLeadSpec,
    dir_s: [f64; 3],
    dir_e: [f64; 3],
) -> Option<(Vec<[f64; 3]>, bool)> {
    build_terminal_aligned_control_points_with_bend(
        samples, cum_s, frames, s_spec, e_spec, dir_s, dir_e, 0.0,
    )
}

/// v1.2.1: `min_bend_r` (목표 최소 곡률반경, mm)을 반영하는 단자 직선 동축 + 원호 전이 B-스플라인 생성기.
/// - 단자 배럴·절연 칼라 구간은 4점 공선 제어점으로 0.000mm 편심 직선을 유지하고,
/// - 직선 끝점(`Q3`) 이후 급꺾임이 감지되면 `build_tangent_circle_arc_3d`로 목표 곡률반경 원호를 삽입하며,
/// - 중간 구간도 거친 22mm 재샘플링 대신 곡률 보존 간격(`3.5~9mm`)으로 샘플링해 기존 코너 원호를 그대로 유지합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_terminal_aligned_control_points_with_bend(
    samples: &[[f64; 3]],
    cum_s: &[f64],
    frames: &[([f64; 3], [f64; 3], [f64; 3])],
    s_spec: TerminalLeadSpec,
    e_spec: TerminalLeadSpec,
    dir_s: [f64; 3],
    dir_e: [f64; 3],
    min_bend_r: f64,
) -> Option<(Vec<[f64; 3]>, bool)> {
    let total_len = cum_s.last().copied().unwrap_or(0.0);
    if samples.len() < 2 || total_len < 3.0 {
        return None;
    }
    if !s_spec.active && !e_spec.active {
        return None;
    }

    let p0 = samples[0];
    let pn = *samples.last().unwrap();

    // 짧은 점퍼선에서도 양단 후퇴 길이가 서로 겹치지 않도록 안전 상한 보정
    let max_trim_total = (total_len - 4.0).max(0.0);
    let mut trim_s = if s_spec.active { s_spec.trim_mm.max(0.0) } else { 0.0 };
    let mut trim_e = if e_spec.active { e_spec.trim_mm.max(0.0) } else { 0.0 };
    if trim_s + trim_e > max_trim_total {
        if trim_s + trim_e > 1e-6 {
            let sc = max_trim_total / (trim_s + trim_e);
            trim_s *= sc;
            trim_e *= sc;
        } else {
            return None;
        }
    }

    let s_entry = if s_spec.active {
        vec_add(p0, vec_scale(dir_s, trim_s))
    } else {
        p0
    };
    let e_entry = if e_spec.active {
        vec_add(pn, vec_scale(dir_e, trim_e))
    } else {
        pn
    };

    let avail = (total_len - trim_s - trim_e).max(0.0);
    let chord = dist3(s_entry, e_entry);
    if avail < 1.5 || chord < 1.0 {
        return None;
    }

    // 클램프 균일 3차 B-스플라인에서 처음 4점(Q0..Q3)이 공선이면 첫 매듭 구간 끝점 C(t4) ≈ Q0 + 0.6389 * L 이므로
    // 원하는 완전 직선 거리(straight_end_mm - trim_mm)를 0.62로 나누어 L을 잡으면
    // 절연 칼라 전체 + 칼라 후단 직선 여유 구간까지 100.000% 수학적 직선이 보장됩니다.
    let mut lead_s = if s_spec.active {
        let req_straight = (s_spec.straight_end_mm.max(s_spec.collar_back_mm + 0.2) - trim_s).max(2.0);
        (req_straight / 0.62).clamp(3.0, 80.0)
    } else {
        0.0
    };
    let mut lead_e = if e_spec.active {
        let req_straight = (e_spec.straight_end_mm.max(e_spec.collar_back_mm + 0.2) - trim_e).max(2.0);
        (req_straight / 0.62).clamp(3.0, 80.0)
    } else {
        0.0
    };

    // 가용 호장 대비 양단 직선 리드가 서로 충돌/역전되지 않도록 비례 축소
    let max_lead_sum = (avail * 0.84).max(2.0);
    if lead_s + lead_e > max_lead_sum && lead_s + lead_e > 1e-6 {
        let sc = max_lead_sum / (lead_s + lead_e);
        lead_s *= sc;
        lead_e *= sc;
    }
    // 3D 직선 현 기준으로도 s_lead와 e_lead가 서로 교차(되돌아감)하지 않도록 추가 보호
    if s_spec.active && e_spec.active && chord > 2.0 {
        let s_lead_chk = vec_add(s_entry, vec_scale(dir_s, lead_s));
        let e_lead_chk = vec_add(e_entry, vec_scale(dir_e, lead_e));
        let chord_dir = vec_sub(e_entry, s_entry);
        let gap_vec = vec_sub(e_lead_chk, s_lead_chk);
        if vec_dot(gap_vec, chord_dir) < 0.0 && (lead_s + lead_e) > chord * 0.72 {
            let sc = (chord * 0.72) / (lead_s + lead_e);
            lead_s *= sc;
            lead_e *= sc;
        }
    }

    let mut ctrl: Vec<[f64; 3]> = Vec::with_capacity(48);
    let q_lead_s = if s_spec.active && lead_s >= 2.4 {
        let q3 = vec_add(s_entry, vec_scale(dir_s, lead_s));
        ctrl.push(s_entry);
        ctrl.push(vec_add(s_entry, vec_scale(dir_s, lead_s / 3.0)));
        ctrl.push(vec_add(s_entry, vec_scale(dir_s, 2.0 * lead_s / 3.0)));
        ctrl.push(q3);
        q3
    } else {
        ctrl.push(s_entry);
        s_entry
    };
    let q_lead_e = if e_spec.active && lead_e >= 2.4 {
        vec_add(e_entry, vec_scale(dir_e, lead_e))
    } else {
        e_entry
    };

    // 중간 구간:
    // 1) 이미 원호 보정된 경로라면 원호 형상이 무너지지 않도록 조밀한 간격(step = 3.5~9mm)으로 보존 샘플링
    // 2) 단자 직진 끝점(Q3/Q_lead_e)에서 원 경로로 급꺾임(>= 25°)이 감지되면 목표 min_bend_r 원호 접선을 직접 삽입!
    let eff_r = if min_bend_r.is_finite() && min_bend_r > 0.5 { min_bend_r } else { 0.0 };
    let arc_step_hint = if eff_r > 0.5 {
        (eff_r * 0.34).clamp(4.0, 9.5)
    } else {
        (lead_s.max(lead_e) * 0.30).clamp(3.0, 10.0)
    };
    let mut mid_s0 = trim_s + lead_s + if s_spec.active { (arc_step_hint * 0.85).clamp(2.5, 6.5) } else { 0.0 };
    let mut mid_s1 = total_len - trim_e - lead_e - if e_spec.active { (arc_step_hint * 0.85).clamp(2.5, 6.5) } else { 0.0 };
    let min_gap = if eff_r > 0.5 {
        (eff_r * 0.16).clamp(1.6, 4.5)
    } else {
        ((lead_s.max(lead_e)) / 3.5).clamp(2.0, 6.0)
    };

    // 시작 단자 직후 급꺾임 검사 및 목표 곡률반경 원호 자동 보강
    let mut arc_start_pt = q_lead_s;
    let d0_s = if s_spec.active && lead_s >= 2.4 { lead_s / 3.0 } else { 0.0 };
    if s_spec.active && lead_s >= 2.4 && eff_r > 0.5 && mid_s1 > mid_s0 + 3.0 {
        let (p_near, _, _, _) = eval_curve_frame(samples, cum_s, frames, mid_s0);
        let to_near = vec_sub(p_near, q_lead_s);
        let sharp_exit = vec_norm(to_near)
            .map(|u| vec_dot(dir_s, u).clamp(-1.0, 1.0).acos().to_degrees() > 26.0)
            .unwrap_or(false)
            || dist3(q_lead_s, p_near) > (lead_s * 0.45).max(9.0);
        if sharp_exit {
            let max_s_aim = if e_spec.active {
                (0.5 * (mid_s0 + mid_s1) - 2.0).max(mid_s0)
            } else {
                (mid_s1 - 4.0).max(mid_s0)
            };
            let s_aim = (mid_s0 + (eff_r * 1.25).clamp(10.0, 42.0)).min(max_s_aim);
            if s_aim > mid_s0 + 1.5 {
                let (p_aim, _, _, _) = eval_curve_frame(samples, cum_s, frames, s_aim);
                let probe_arc = build_tangent_circle_arc_3d(q_lead_s, dir_s, p_aim, eff_r, 1.5);
                if let Some(&first_a) = probe_arc.first() {
                    let c_arc = dist3(q_lead_s, first_a);
                    // 직선 구간(d0_s)에서 짧은 원호 간격(c_arc)으로 전환 시 속도 급감(반경 축소)을 방지하기 위해
                    // 원호 간격과 동일한 직선 정합점을 1개 추가한 뒤 원호를 시작합니다.
                    if c_arc > 1.0 && d0_s > c_arc * 1.25 {
                        let q_match = vec_add(q_lead_s, vec_scale(dir_s, c_arc));
                        if dist3(q_match, q_lead_e) > c_arc * 2.5 {
                            ctrl.push(q_match);
                            arc_start_pt = q_match;
                        }
                    }
                    let arc = if dist3(arc_start_pt, q_lead_s) > 0.1 {
                        build_tangent_circle_arc_3d(arc_start_pt, dir_s, p_aim, eff_r, 1.5)
                    } else {
                        probe_arc
                    };
                    for ap in arc {
                        if dist3(*ctrl.last().unwrap(), ap) >= 1.2 && dist3(ap, q_lead_e) >= min_gap {
                            ctrl.push(ap);
                        }
                    }
                    mid_s0 = s_aim;
                }
            }
        }
    }

    // 끝 단자 직전 급꺾임 검사 및 원호 예약 (역방향 생성 후 반전)
    let mut end_arc_pts: Vec<[f64; 3]> = Vec::new();
    let d0_e = if e_spec.active && lead_e >= 2.4 { lead_e / 3.0 } else { 0.0 };
    if e_spec.active && lead_e >= 2.4 && eff_r > 0.5 && mid_s1 > mid_s0 + 3.0 {
        let (p_near_e, _, _, _) = eval_curve_frame(samples, cum_s, frames, mid_s1);
        let to_near_e = vec_sub(p_near_e, q_lead_e);
        let sharp_exit_e = vec_norm(to_near_e)
            .map(|u| vec_dot(dir_e, u).clamp(-1.0, 1.0).acos().to_degrees() > 26.0)
            .unwrap_or(false)
            || dist3(q_lead_e, p_near_e) > (lead_e * 0.45).max(9.0);
        if sharp_exit_e {
            let min_s_aim_e = (mid_s0 + 4.0).min(mid_s1);
            let s_aim_e = (mid_s1 - (eff_r * 1.25).clamp(10.0, 42.0)).max(min_s_aim_e);
            if s_aim_e < mid_s1 - 1.5 {
                let (p_aim_e, _, _, _) = eval_curve_frame(samples, cum_s, frames, s_aim_e);
                let probe_e = build_tangent_circle_arc_3d(q_lead_e, dir_e, p_aim_e, eff_r, 1.5);
                if let Some(&first_ae) = probe_e.first() {
                    let c_arc_e = dist3(q_lead_e, first_ae);
                    let mut e_arc_origin = q_lead_e;
                    let mut rev_tail: Vec<[f64; 3]> = Vec::new();
                    if c_arc_e > 1.0 && d0_e > c_arc_e * 1.25 {
                        let q_match_e = vec_add(q_lead_e, vec_scale(dir_e, c_arc_e));
                        if dist3(q_match_e, arc_start_pt) > c_arc_e * 2.5 {
                            e_arc_origin = q_match_e;
                            rev_tail.push(q_match_e);
                        }
                    }
                    let arc_e = if dist3(e_arc_origin, q_lead_e) > 0.1 {
                        build_tangent_circle_arc_3d(e_arc_origin, dir_e, p_aim_e, eff_r, 1.5)
                    } else {
                        probe_e
                    };
                    if !arc_e.is_empty() {
                        let mut fwd: Vec<[f64; 3]> = arc_e.into_iter().rev().collect();
                        fwd.extend(rev_tail);
                        end_arc_pts = fwd;
                        mid_s1 = s_aim_e;
                    }
                }
            }
        }
    }

    if mid_s1 > mid_s0 + 2.5 {
        let mid_span = mid_s1 - mid_s0;
        let step_mm = if eff_r > 0.5 {
            let base_step = (eff_r * 0.34).clamp(4.2, 9.5);
            if d0_s > 0.0 { base_step.max((d0_s * 0.72).min(9.5)) } else { base_step }
        } else {
            16.0
        };
        let n_mid = ((mid_span / step_mm).round() as usize).clamp(1, 44);
        let end_guard = end_arc_pts.first().copied().unwrap_or(q_lead_e);
        for k in 0..=n_mid {
            let s = if n_mid == 1 {
                0.5 * (mid_s0 + mid_s1)
            } else {
                mid_s0 + mid_span * (k as f64) / (n_mid as f64)
            };
            let (pm, _, _, _) = eval_curve_frame(samples, cum_s, frames, s);
            let prev_pt = *ctrl.last().unwrap();
            if dist3(prev_pt, pm) < min_gap || dist3(pm, end_guard) < min_gap {
                continue;
            }
            // 직전 제어점에서 되돌아가는 역폴딩 제어점 차단
            if ctrl.len() >= 2 {
                let pp = ctrl[ctrl.len() - 2];
                if let (Some(u1), Some(u2)) = (vec_norm(vec_sub(prev_pt, pp)), vec_norm(vec_sub(pm, prev_pt))) {
                    if vec_dot(u1, u2) < -0.35 && dist3(prev_pt, pm) < min_gap * 2.5 {
                        continue;
                    }
                }
            }
            ctrl.push(pm);
        }
    }

    for ep in end_arc_pts {
        let prev_pt = *ctrl.last().unwrap();
        if dist3(prev_pt, ep) >= 1.2 && dist3(ep, q_lead_e) >= 1.2 {
            // 끝 원호 첫 점이 직전 제어점 대비 급격히 역행하면 해당 중복 가이드 점 생략
            if ctrl.len() >= 2 {
                let pp = ctrl[ctrl.len() - 2];
                if let (Some(u1), Some(u2)) = (vec_norm(vec_sub(prev_pt, pp)), vec_norm(vec_sub(ep, prev_pt))) {
                    if vec_dot(u1, u2) < -0.45 && dist3(prev_pt, ep) < min_gap * 2.2 {
                        continue;
                    }
                }
            }
            ctrl.push(ep);
        }
    }

    let prot_s = if s_spec.active && lead_s >= 2.4 { 4 } else { 1 };
    let mut prot_e = 1usize;
    if e_spec.active && lead_e >= 2.4 {
        let q_lead = q_lead_e;
        let q_23 = vec_add(e_entry, vec_scale(dir_e, 2.0 * lead_e / 3.0));
        let q_13 = vec_add(e_entry, vec_scale(dir_e, lead_e / 3.0));
        if dist3(*ctrl.last().unwrap(), q_lead) >= 1.2 {
            ctrl.push(q_lead);
        }
        ctrl.push(q_23);
        ctrl.push(q_13);
        ctrl.push(e_entry);
        prot_e = 4;
    } else if dist3(*ctrl.last().unwrap(), e_entry) >= 0.5 {
        ctrl.push(e_entry);
    }

    if ctrl.len() < 2 {
        return None;
    }
    if ctrl.len() == 2 || is_nearly_collinear(&ctrl, 0.12) {
        Some((vec![ctrl[0], *ctrl.last().unwrap()], false))
    } else {
        let est_pipe_r = if eff_r > 0.5 { (eff_r * 0.20).clamp(0.75, 4.5) } else { 1.2 };
        sanitize_control_points_for_smlib_pipe(&mut ctrl, est_pipe_r, prot_s, prot_e);
        Some((ctrl, true))
    }
}

/// v1.2.6: 이미 단자 직선 리드(`Q3`/`Q3_e`)와 바닥·장애물 밀착 형상이 완료된 3D 제어점 B-스플라인(`drape_cable_with_gravity` 출력)에서
/// **내부 밀착 제어점은 100% 그대로 보존**하면서 단자 배럴/볼트 홀 내부 중첩 구간(`0..trim_s`, `trim_e..end`)만
/// 4점 공선 리드(`Q0..Q3`, `Q3_e..Q0_e`)로 정밀 트리밍합니다.
/// - 볼록 보스 주변 볼록껍질 수축 및 장애물 무시 원호 덮어쓰기를 원천 방지합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_terminal_aligned_from_control_points(
    ctrl_in: &[[f64; 3]],
    s_spec: TerminalLeadSpec,
    e_spec: TerminalLeadSpec,
    dir_s: [f64; 3],
    dir_e: [f64; 3],
    pipe_r_mm: f64,
) -> Option<(Vec<[f64; 3]>, bool)> {
    if ctrl_in.len() < 4 || (!s_spec.active && !e_spec.active) {
        return None;
    }
    let p0 = ctrl_in[0];
    let pn = *ctrl_in.last().unwrap();
    let trim_s = if s_spec.active { s_spec.trim_mm.max(0.0) } else { 0.0 };
    let trim_e = if e_spec.active { e_spec.trim_mm.max(0.0) } else { 0.0 };
    let lead_s = if s_spec.active {
        let req = (s_spec.straight_end_mm.max(s_spec.collar_back_mm + 0.2) - trim_s).max(2.0);
        (req / 0.62).clamp(3.0, 80.0)
    } else {
        0.0
    };
    let lead_e = if e_spec.active {
        let req = (e_spec.straight_end_mm.max(e_spec.collar_back_mm + 0.2) - trim_e).max(2.0);
        (req / 0.62).clamp(3.0, 80.0)
    } else {
        0.0
    };

    let s_entry = if s_spec.active { vec_add(p0, vec_scale(dir_s, trim_s)) } else { p0 };
    let e_entry = if e_spec.active { vec_add(pn, vec_scale(dir_e, trim_e)) } else { pn };
    let q_lead_s = if s_spec.active { vec_add(s_entry, vec_scale(dir_s, lead_s)) } else { p0 };
    let q_lead_e = if e_spec.active { vec_add(e_entry, vec_scale(dir_e, lead_e)) } else { pn };

    // 시작 스템 일치 검사: ctrl_in[1..=4] 중 q_lead_s와 2.0mm 이내로 일치하는 스템 끝점을 찾음
    let start_interior_idx = if s_spec.active {
        let max_k = ctrl_in.len().saturating_sub(2).min(4);
        let mut found = None;
        for k in 1..=max_k {
            if dist3(ctrl_in[k], q_lead_s) <= 2.2 {
                // 0..=k 구간이 모두 dir_s 축과 공선(편차 <= 0.35mm)인지 확인
                let all_col = (1..=k).all(|j| {
                    let v = vec_sub(ctrl_in[j], p0);
                    let proj = vec_dot(v, dir_s);
                    let perp = vec_len(vec_sub(v, vec_scale(dir_s, proj)));
                    proj >= -0.2 && perp <= 0.35
                });
                if all_col {
                    found = Some(k + 1);
                    break;
                }
            }
        }
        found?
    } else {
        1
    };

    // 끝 스템 일치 검사: 끝에서 1..=4번째 중 q_lead_e와 2.0mm 이내로 일치하는 스템 시작점을 찾음
    let end_interior_excl = if e_spec.active {
        let n = ctrl_in.len();
        let max_k = n.saturating_sub(2).min(4);
        let mut found = None;
        for k in 1..=max_k {
            let idx = n - 1 - k;
            if dist3(ctrl_in[idx], q_lead_e) <= 2.2 {
                let all_col = (idx..(n - 1)).all(|j| {
                    let v = vec_sub(ctrl_in[j], pn);
                    let proj = vec_dot(v, dir_e);
                    let perp = vec_len(vec_sub(v, vec_scale(dir_e, proj)));
                    proj >= -0.2 && perp <= 0.35
                });
                if all_col {
                    found = Some(idx);
                    break;
                }
            }
        }
        found?
    } else {
        ctrl_in.len() - 1
    };

    if start_interior_idx >= end_interior_excl {
        return None;
    }

    let mut out: Vec<[f64; 3]> = Vec::with_capacity(ctrl_in.len() + 4);
    let prot_s = if s_spec.active && lead_s >= 2.4 {
        out.push(s_entry);
        out.push(vec_add(s_entry, vec_scale(dir_s, lead_s / 3.0)));
        out.push(vec_add(s_entry, vec_scale(dir_s, 2.0 * lead_s / 3.0)));
        out.push(q_lead_s);
        4
    } else {
        out.push(s_entry);
        1
    };

    let min_gap = (pipe_r_mm * 1.4).max(2.0);
    for &pt in &ctrl_in[start_interior_idx..end_interior_excl] {
        if dist3(*out.last().unwrap(), pt) >= min_gap && dist3(pt, q_lead_e) >= min_gap {
            out.push(pt);
        }
    }

    let prot_e = if e_spec.active && lead_e >= 2.4 {
        out.push(q_lead_e);
        out.push(vec_add(e_entry, vec_scale(dir_e, 2.0 * lead_e / 3.0)));
        out.push(vec_add(e_entry, vec_scale(dir_e, lead_e / 3.0)));
        out.push(e_entry);
        4
    } else {
        out.push(e_entry);
        1
    };

    if out.len() < 2 {
        return None;
    }
    if out.len() == 2 || is_nearly_collinear(&out, 0.12) {
        Some((vec![out[0], *out.last().unwrap()], false))
    } else {
        sanitize_control_points_for_smlib_pipe(&mut out, pipe_r_mm, prot_s, prot_e);
        Some((out, true))
    }
}

/// v1.2.6: SMLib `solid.pipe` 스윕 실패(`SmBSplineSurface::Test #5 Bad NonMonotonic CPts` / `Test #14 Bad CurveCusp`)
/// 원천 차단기!
/// - 양단 단자 공선 제어점(`0..prot_s`, `n-prot_e..n`)은 **단 0.000mm도 변경하지 않고 보존**하면서,
/// - 내부 제어점의 역폴딩(hairpin reversal)·과밀집 클러스터를 제거하고,
/// - 실제 평가 3차 B-스플라인 곡률 반경이 `R_min >= max(2.15 * pipe_r_mm, 3.2mm)`를 만족할 때까지
///   문제가 발생한 내부 제어점만 국소 완화합니다.
pub(crate) fn sanitize_control_points_for_smlib_pipe(
    ctrl: &mut Vec<[f64; 3]>,
    pipe_r_mm: f64,
    prot_s: usize,
    prot_e: usize,
) {
    if ctrl.len() < 4 {
        return;
    }
    let eff_pr = if pipe_r_mm.is_finite() && pipe_r_mm > 0.2 { pipe_r_mm } else { 1.2 };
    let min_gap = (eff_pr * 1.45).max(2.0);
    let safe_r = (eff_pr * 2.50).max(3.8);

    // 1) 과밀집(< min_gap) 내부 제어점 프루닝 (단자 바로 옆 1번 점은 역폴딩 시 삭제하면 더 뾰족해지므로 제외!)
    for _ in 0..4 {
        let n = ctrl.len();
        let lo = prot_s.min(n.saturating_sub(1));
        let hi = n.saturating_sub(prot_e);
        if hi <= lo + 1 {
            break;
        }
        let mut remove_idx: Option<usize> = None;
        for i in lo..hi {
            let prev = ctrl[i - 1];
            let cur = ctrl[i];
            let next = ctrl[i + 1];
            let d1 = dist3(prev, cur);
            let d2 = dist3(cur, next);
            if d1 < min_gap * 0.75 || d2 < min_gap * 0.75 {
                remove_idx = Some(i);
                break;
            }
            if i > lo && i + 1 < hi {
                if let (Some(u1), Some(u2)) = (vec_norm(vec_sub(cur, prev)), vec_norm(vec_sub(next, cur))) {
                    if vec_dot(u1, u2) < -0.15 {
                        remove_idx = Some(i);
                        break;
                    }
                }
            }
        }
        if let Some(ri) = remove_idx {
            ctrl.remove(ri);
        } else {
            break;
        }
    }

    // 2) 단자 직선 끝점(Q3 / Q3_e) 직후 급반전(예: 수직 핀단자 +Z -> 바닥 -Z 하강) 시
    //    단일 뾰족 정점 대신 부드러운 2점 반원 아치 숄더(ca: 45° -> cb: 평탄 정점)로 분할해
    //    모든 인접 제어 다각형 각도 dot >= +0.35 & R_min >= 2.5*pipe_r 보장
    let enforce_terminal_shoulder = |c: &mut Vec<[f64; 3]>, split_s: &mut bool, split_e: &mut bool| {
        let r_sh = (safe_r * 1.35).clamp(5.0, 10.5);
        // 시작 단자 Q3 직후
        {
            let n = c.len();
            let lo = prot_s.min(n.saturating_sub(1));
            let hi = n.saturating_sub(prot_e);
            if lo < hi && prot_s >= 2 {
                if let Some(dir_s) = vec_norm(vec_sub(c[lo - 1], c[lo - 2])) {
                    let q3 = c[lo - 1];
                    let v1 = vec_sub(c[lo], q3);
                    let proj1 = vec_dot(v1, dir_s);
                    let lat1 = vec_sub(v1, vec_scale(dir_s, proj1));
                    let lat1_len = vec_len(lat1);
                    let next_ref = if lo + 1 < hi { c[lo + 1] } else { c[lo] };
                    let v_nr = vec_sub(next_ref, q3);
                    let proj_nr = vec_dot(v_nr, dir_s);
                    let lat_nr = vec_sub(v_nr, vec_scale(dir_s, proj_nr));
                    let lat_nr_len = vec_len(lat_nr);
                    let dot_q3 = vec_norm(v1).map(|u| vec_dot(dir_s, u)).unwrap_or(1.0);
                    let dot_next = if lo + 1 < hi {
                        match (vec_norm(v1), vec_norm(vec_sub(c[lo + 1], c[lo]))) {
                            (Some(u1), Some(u2)) => vec_dot(u1, u2),
                            _ => 1.0,
                        }
                    } else {
                        1.0
                    };
                    if !*split_s && (dot_next < 0.25 || dot_q3 < 0.45) && lo + 1 < hi && lat_nr_len > r_sh * 0.8 {
                        if let Some(h_dir) = vec_norm(lat_nr) {
                            // 정대칭 반원 아치: ca(45° 상승) -> cb(평탄 정점, ca와 동일 높이!) -> next(45° 하강)
                            let z_a = r_sh * 0.72;
                            let h_a = r_sh * 0.65;
                            let h_b = (r_sh * 1.65).min(lat_nr_len * 0.70).max(h_a + r_sh * 0.75);
                            let ca = vec_add(q3, vec_add(vec_scale(dir_s, z_a), vec_scale(h_dir, h_a)));
                            let cb = vec_add(q3, vec_add(vec_scale(dir_s, z_a), vec_scale(h_dir, h_b)));
                            c[lo] = ca;
                            if dist3(cb, c[lo + 1]) >= min_gap * 0.85 && dist3(ca, cb) >= min_gap * 0.75 {
                                c.insert(lo + 1, cb);
                            }
                            *split_s = true;
                        }
                    } else if *split_s && lo + 1 < hi && (dot_next < 0.20 || dot_q3 < 0.35) {
                        // 분할 후에도 스무딩으로 인해 정점이 꺾이면 평탄 아치(ca.z == cb.z) 재정렬
                        let v2 = vec_sub(c[lo + 1], q3);
                        let p2 = vec_dot(v2, dir_s);
                        let l2 = vec_sub(v2, vec_scale(dir_s, p2));
                        if let Some(h_dir) = vec_norm(l2) {
                            let z_apex = (p2).max(r_sh * 0.55).min(r_sh * 0.85);
                            let h_a = (vec_len(l2) * 0.42).max(r_sh * 0.48);
                            c[lo] = vec_add(q3, vec_add(vec_scale(dir_s, z_apex), vec_scale(h_dir, h_a)));
                            let h_b = vec_len(l2).max(h_a + r_sh * 0.65);
                            c[lo + 1] = vec_add(q3, vec_add(vec_scale(dir_s, z_apex), vec_scale(h_dir, h_b)));
                        }
                    } else if dot_q3 < 0.45 || proj1 < (safe_r * 0.55).max(2.6) {
                        let req_p = ((safe_r * 0.55).max(2.6)).max(lat1_len * 0.72);
                        if proj1 < req_p {
                            c[lo] = vec_add(q3, vec_add(vec_scale(dir_s, req_p), lat1));
                        }
                    }
                }
            }
        }
        // 끝 단자 Q3_e 직전
        {
            let n = c.len();
            let lo = prot_s.min(n.saturating_sub(1));
            let hi = n.saturating_sub(prot_e);
            if lo < hi && prot_e >= 2 && hi > 0 {
                if let Some(dir_e) = vec_norm(vec_sub(c[hi], c[hi + 1])) {
                    let q3e = c[hi];
                    let v1 = vec_sub(c[hi - 1], q3e);
                    let proj1 = vec_dot(v1, dir_e);
                    let lat1 = vec_sub(v1, vec_scale(dir_e, proj1));
                    let lat1_len = vec_len(lat1);
                    let prev_ref = if hi >= lo + 2 { c[hi - 2] } else { c[hi - 1] };
                    let v_pr = vec_sub(prev_ref, q3e);
                    let proj_pr = vec_dot(v_pr, dir_e);
                    let lat_pr = vec_sub(v_pr, vec_scale(dir_e, proj_pr));
                    let lat_pr_len = vec_len(lat_pr);
                    let dot_q3e = vec_norm(v1).map(|u| vec_dot(dir_e, u)).unwrap_or(1.0);
                    let dot_prev = if hi >= lo + 2 {
                        match (vec_norm(v1), vec_norm(vec_sub(c[hi - 2], c[hi - 1]))) {
                            (Some(u1), Some(u2)) => vec_dot(u1, u2),
                            _ => 1.0,
                        }
                    } else {
                        1.0
                    };
                    if !*split_e && (dot_prev < 0.25 || dot_q3e < 0.45) && hi >= lo + 2 && lat_pr_len > r_sh * 0.8 {
                        if let Some(h_dir) = vec_norm(lat_pr) {
                            let z_a = r_sh * 0.72;
                            let h_a = r_sh * 0.65;
                            let h_b = (r_sh * 1.65).min(lat_pr_len * 0.70).max(h_a + r_sh * 0.75);
                            let ca = vec_add(q3e, vec_add(vec_scale(dir_e, z_a), vec_scale(h_dir, h_a)));
                            let cb = vec_add(q3e, vec_add(vec_scale(dir_e, z_a), vec_scale(h_dir, h_b)));
                            c[hi - 1] = ca;
                            if dist3(cb, c[hi - 2]) >= min_gap * 0.85 && dist3(ca, cb) >= min_gap * 0.75 {
                                c.insert(hi - 1, cb);
                            }
                            *split_e = true;
                        }
                    } else if *split_e && hi >= lo + 2 && (dot_prev < 0.20 || dot_q3e < 0.35) {
                        let v2 = vec_sub(c[hi - 2], q3e);
                        let p2 = vec_dot(v2, dir_e);
                        let l2 = vec_sub(v2, vec_scale(dir_e, p2));
                        if let Some(h_dir) = vec_norm(l2) {
                            let z_apex = (p2).max(r_sh * 0.55).min(r_sh * 0.85);
                            let h_a = (vec_len(l2) * 0.42).max(r_sh * 0.48);
                            c[hi - 1] = vec_add(q3e, vec_add(vec_scale(dir_e, z_apex), vec_scale(h_dir, h_a)));
                            let h_b = vec_len(l2).max(h_a + r_sh * 0.65);
                            c[hi - 2] = vec_add(q3e, vec_add(vec_scale(dir_e, z_apex), vec_scale(h_dir, h_b)));
                        }
                    } else if dot_q3e < 0.45 || proj1 < (safe_r * 0.55).max(2.6) {
                        let req_p = ((safe_r * 0.55).max(2.6)).max(lat1_len * 0.72);
                        if proj1 < req_p {
                            c[hi - 1] = vec_add(q3e, vec_add(vec_scale(dir_e, req_p), lat1));
                        }
                    }
                }
            }
        }
    };
    let mut split_s_done = false;
    let mut split_e_done = false;
    enforce_terminal_shoulder(ctrl, &mut split_s_done, &mut split_e_done);

    // 3) 실제 평가 3차 B-스플라인 곡률 반경(정확한 외접원 반경 R_min >= safe_r) 국소 보장 루프 (최대 18회)
    for _ in 0..18 {
        let n = ctrl.len();
        let lo = prot_s.min(n.saturating_sub(1));
        let hi = n.saturating_sub(prot_e);
        if lo >= hi {
            break;
        }
        let (samples, cum_s) = sample_centerline_for_kind(ctrl, "control_spline_3d");
        let tot = cum_s.last().copied().unwrap_or(0.0);
        if samples.len() < 4 || tot < 2.0 {
            break;
        }

        let mut bad_ctrl: Vec<bool> = vec![false; n];
        let mut any_bad = false;
        for k in 1..(samples.len() - 1) {
            if cum_s[k] < 0.3 || tot - cum_s[k] < 0.3 {
                continue;
            }
            let a = samples[k - 1];
            let b = samples[k];
            let c = samples[k + 1];
            let ab = vec_sub(b, a);
            let bc = vec_sub(c, b);
            let d1 = vec_len(ab);
            let d2 = vec_len(bc);
            if d1 < 1e-4 || d2 < 1e-4 {
                continue;
            }
            let cross_len = vec_len(vec_cross(ab, bc));
            let tight = if cross_len > 1e-8 {
                let chord = dist3(a, c);
                let r_exact = (d1 * d2 * chord) / (2.0 * cross_len);
                r_exact < safe_r
            } else {
                false
            };
            if tight {
                any_bad = true;
                let mut best_ci = lo;
                let mut best_d = f64::INFINITY;
                for ci in lo..hi {
                    let d = dist3(ctrl[ci], b);
                    if d < best_d {
                        best_d = d;
                        best_ci = ci;
                    }
                }
                bad_ctrl[best_ci] = true;
                if best_ci > lo {
                    bad_ctrl[best_ci - 1] = true;
                }
                if best_ci + 1 < hi {
                    bad_ctrl[best_ci + 1] = true;
                }
            }
        }

        // 제어 다각형 자체 급꺾임(> 78°)도 함께 완화
        for ci in lo..hi {
            if let (Some(u1), Some(u2)) = (
                vec_norm(vec_sub(ctrl[ci], ctrl[ci - 1])),
                vec_norm(vec_sub(ctrl[ci + 1], ctrl[ci])),
            ) {
                if vec_dot(u1, u2) < 0.20 {
                    bad_ctrl[ci] = true;
                    any_bad = true;
                }
            }
        }

        if !any_bad {
            break;
        }
        let snap = ctrl.clone();
        for ci in lo..hi {
            if !bad_ctrl[ci] {
                continue;
            }
            let prev = snap[ci - 1];
            let cur = snap[ci];
            let next = snap[ci + 1];
            let mut tgt = [
                0.5 * (prev[0] + next[0]),
                0.5 * (prev[1] + next[1]),
                0.5 * (prev[2] + next[2]),
            ];
            // 단자 직선 끝점(Q3) 바로 다음 점이면 접선 전진 성분을 강하게 섞어 원호 반경을 넓힘
            if ci == lo && prot_s >= 2 {
                if let Some(dir_s) = vec_norm(vec_sub(snap[lo - 1], snap[lo - 2])) {
                    let ds = dist3(snap[lo - 1], cur).clamp(4.0, safe_r * 1.4);
                    let p_tan = vec_add(snap[lo - 1], vec_scale(dir_s, ds));
                    tgt = [
                        0.45 * tgt[0] + 0.55 * p_tan[0],
                        0.45 * tgt[1] + 0.55 * p_tan[1],
                        0.45 * tgt[2] + 0.55 * p_tan[2],
                    ];
                }
            } else if ci + 1 == hi && prot_e >= 2 {
                if let Some(dir_e) = vec_norm(vec_sub(snap[hi], snap[hi + 1])) {
                    let ds = dist3(snap[hi], cur).clamp(4.0, safe_r * 1.4);
                    let p_tan = vec_add(snap[hi], vec_scale(dir_e, ds));
                    tgt = [
                        0.45 * tgt[0] + 0.55 * p_tan[0],
                        0.45 * tgt[1] + 0.55 * p_tan[1],
                        0.45 * tgt[2] + 0.55 * p_tan[2],
                    ];
                }
            }
            ctrl[ci] = [
                cur[0] + (tgt[0] - cur[0]) * 0.42,
                cur[1] + (tgt[1] - cur[1]) * 0.42,
                cur[2] + (tgt[2] - cur[2]) * 0.42,
            ];
        }
        enforce_terminal_shoulder(ctrl, &mut split_s_done, &mut split_e_done);
    }
}

pub(crate) fn terminal_finish_spec(
    finish: &str,
    single_core_od_mm: f64,
) -> Option<(&'static str, f64, &'static str, bool)> {
    match finish {
        // (body_tag, terminal_od_mm, color_hex, trim_insulation)
        "ferrule" => Some(("FRL", (single_core_od_mm * 0.85).max(0.6), FERRULE_COLOR_HEX, true)),
        "bare_copper" => Some(("CU", (single_core_od_mm * 0.62).max(0.45), COPPER_COLOR_HEX, true)),
        "crimp_sleeve" => Some(("SLV", single_core_od_mm + 0.35, CRIMP_SLEEVE_COLOR_HEX, false)),
        _ => None,
    }
}

pub(crate) const CORE_PALETTE: &[(&str, &str)] = &[
    ("RED", "#d93025"),
    ("BLK", "#1c2026"),
    ("GRN", "#2e7d32"),
    ("WHT", "#e8eaed"),
    ("YEL", "#f4b400"),
    ("BLU", "#1a73e8"),
    ("ORN", "#ef6c00"),
    ("BRN", "#6d4c41"),
    ("VIO", "#8e24aa"),
    ("GRY", "#80868b"),
    ("PNK", "#d81b60"),
    ("CYN", "#00838f"),
    ("LME", "#7cb342"),
    ("IND", "#3949ab"),
    ("AMB", "#ffb300"),
    ("TEL", "#00897b"),
];

/// 넷리스트·도면에서 쓰는 전선 색 이름(영문·한글·IEC 60757 두 글자)을 표준 태그와 색상값으로 바꿉니다.
/// `Red/White` 같은 2색 전선은 바탕색(첫 색)으로 칠하고 태그에는 두 색을 모두 남깁니다.
/// 뜻이 갈리는 약어(`B`, `GR` 등)는 추측하지 않고 None을 돌려줍니다.
pub(crate) fn resolve_wire_color(raw: &str) -> Option<(String, &'static str)> {
    let one = |word: &str| -> Option<(&'static str, &'static str)> {
        let w = word.to_lowercase();
        let w = w.strip_suffix('색').filter(|s| !s.is_empty()).unwrap_or(&w);
        let tag = match w {
            "red" | "rd" | "빨강" | "빨간" | "적" => "RED",
            "black" | "blk" | "bk" | "검정" | "검은" | "흑" => "BLK",
            "green" | "grn" | "gn" | "초록" | "녹" => "GRN",
            "white" | "wht" | "wh" | "흰" | "하양" | "백" => "WHT",
            "yellow" | "yel" | "ye" | "노랑" | "노란" | "황" => "YEL",
            "blue" | "blu" | "bu" | "파랑" | "파란" | "청" => "BLU",
            "orange" | "orn" | "org" | "og" | "주황" => "ORN",
            "brown" | "brn" | "bn" | "갈" => "BRN",
            "violet" | "purple" | "vio" | "vt" | "보라" | "자" => "VIO",
            "gray" | "grey" | "gry" | "gy" | "회" => "GRY",
            "pink" | "pnk" | "pk" | "분홍" => "PNK",
            "sky" | "skyblue" | "하늘" => return Some(("SKY", "#03a9f4")),
            _ => "",
        };
        CORE_PALETTE
            .iter()
            .find(|(t, _)| *t == tag || t.eq_ignore_ascii_case(w))
            .copied()
    };
    let parts: Vec<&str> = raw.split(['/', '-', '+', ' ']).filter(|s| !s.is_empty()).collect();
    let found: Option<Vec<_>> = parts.iter().map(|w| one(w)).collect();
    let found = found.filter(|f| !f.is_empty())?;
    Some((found.iter().map(|(t, _)| *t).collect::<Vec<_>>().join("/"), found[0].1))
}

/// 알아보지 못한 색 이름에 쓰는 중립 회색
pub(crate) const UNKNOWN_CORE_HEX: &str = "#64748b";

thread_local! {
    /// 지금 만드는 하네스의 심선별 (태그, 색상값). 비어 있거나 모자라면 `CORE_PALETTE` 순서를 씁니다.
    static ACTIVE_CORE_COLORS: RefCell<Vec<(String, String)>> = const { RefCell::new(Vec::new()) };
}

/// 기록의 `core_assignments` 색상을 형상 생성 동안만 적용하고, 끝나면 이전 상태로 되돌립니다.
pub(crate) struct CoreColorGuard(Vec<(String, String)>);

impl CoreColorGuard {
    pub(crate) fn enter(core_assignments: Option<&Value>) -> Self {
        let text = |v: &Value, key: &str| v.get(key).and_then(|x| x.as_str()).unwrap_or("").to_string();
        let colors = core_assignments
            .and_then(|v| v.as_array())
            .map(|a| a.iter().map(|c| (text(c, "color_tag"), text(c, "color_hex"))).collect())
            .unwrap_or_default();
        Self(ACTIVE_CORE_COLORS.with(|c| c.replace(colors)))
    }
}

impl Drop for CoreColorGuard {
    fn drop(&mut self) {
        ACTIVE_CORE_COLORS.with(|c| *c.borrow_mut() = std::mem::take(&mut self.0));
    }
}

/// 심선 `ci`의 (바디 이름용 태그, 색상값)
fn active_core_color(ci: usize) -> (String, String) {
    ACTIVE_CORE_COLORS.with(|c| {
        if let Some((tag, hex)) = c.borrow().get(ci).filter(|(_, hex)| !hex.is_empty()) {
            let safe: String = tag.chars().map(|ch| if ch.is_ascii_alphanumeric() { ch } else { '_' }).collect();
            return (safe, hex.clone());
        }
        let (tag, hex) = CORE_PALETTE[ci % CORE_PALETTE.len()];
        (tag.to_string(), hex.to_string())
    })
}

/// 원형 심선 N가닥을 겹치지 않게 묶었을 때의 외접원 지름 배수(D_bundle / d_single)
pub(crate) fn core_pack_factor(count: u32) -> f64 {
    match count {
        0 | 1 => 1.0,
        2 => 2.0,
        3 => 1.0 + 2.0 / 3.0_f64.sqrt(),                     // 2.1547
        4 => 1.0 + 2.0_f64.sqrt(),                           // 2.4142
        5 => 1.0 + 1.0 / (std::f64::consts::PI / 5.0).sin(), // 2.7013
        6 | 7 => 3.0,
        n => (1.15 * (n as f64).sqrt()).max(3.0),
    }
}

/// 외피 외경(jacket_od_mm)과 단심 외경(single_core_od_mm)을 계산합니다.
/// `strip_enabled == false`일 때는 기존 `calc_bundle_od` 결과를 그대로 유지합니다.
pub(crate) fn resolve_strip_specs(
    sizing_mode: &str,
    wire_spec: &str,
    wire_count: u32,
    custom_od_mm: f64,
    strip_enabled: bool,
    jacket_wall_mm: f64,
) -> Result<(String, f64, f64), PluginError> {
    let n = wire_count.max(1);
    let wall = jacket_wall_mm.clamp(0.2, 15.0);

    if sizing_mode == "custom" {
        if !custom_od_mm.is_finite() || custom_od_mm < 0.5 {
            return Err(invalid_input(
                "custom_od_mm",
                "외경은 0.5 mm 이상이어야 합니다.",
            ));
        }
        let jacket_od = custom_od_mm;
        let inner_d = (jacket_od - 2.0 * wall).max(jacket_od * 0.55);
        let single_od = (inner_d / core_pack_factor(n)).max(0.4);
        let tag = if strip_enabled {
            format!("OD{:.1}_{}C", jacket_od, n)
        } else {
            format!("OD{:.1}", jacket_od)
        };
        return Ok((tag, jacket_od, single_od));
    }

    let ws = find_wire_resolved(wire_spec).ok_or_else(|| {
        invalid_input(
            "wire_spec",
            format!("지원하지 않는 전선 규격입니다: {wire_spec}"),
        )
    })?;
    let single_od = ws.od_mm;
    if !strip_enabled {
        let od = calc_bundle_od(single_od, n);
        return Ok((format!("{}x{}", ws.label, n), od, single_od));
    }

    let core_bundle_od = calc_bundle_od(single_od, n).max(single_od * core_pack_factor(n));
    let jacket_od = core_bundle_od + 2.0 * wall;
    Ok((format!("{}x{}", ws.label, n), jacket_od, single_od))
}

/// N개 심선의 단면 2D 중심 좌표(mm)를 비겹침 원형/동심원 패턴으로 배치합니다.
pub(crate) fn pack_core_offsets(count: usize, single_od: f64, max_envelope_r: f64) -> Vec<[f64; 2]> {
    let n = count.max(1);
    let pitch = single_od * 1.03;
    let mut raw: Vec<[f64; 2]> = Vec::with_capacity(n);

    match n {
        1 => raw.push([0.0, 0.0]),
        2 => {
            let r = 0.5 * pitch;
            raw.push([-r, 0.0]);
            raw.push([r, 0.0]);
        }
        3 => {
            let r = pitch / 3.0_f64.sqrt();
            for i in 0..3 {
                let a = (i as f64) * 2.0 * std::f64::consts::PI / 3.0 + std::f64::consts::FRAC_PI_2;
                raw.push([r * a.cos(), r * a.sin()]);
            }
        }
        4 => {
            let r = pitch / 2.0_f64.sqrt();
            for i in 0..4 {
                let a = (i as f64) * std::f64::consts::FRAC_PI_2 + std::f64::consts::FRAC_PI_4;
                raw.push([r * a.cos(), r * a.sin()]);
            }
        }
        5 => {
            let r = pitch / (2.0 * (std::f64::consts::PI / 5.0).sin());
            for i in 0..5 {
                let a = (i as f64) * 2.0 * std::f64::consts::PI / 5.0 + std::f64::consts::FRAC_PI_2;
                raw.push([r * a.cos(), r * a.sin()]);
            }
        }
        6 => {
            let r = pitch;
            for i in 0..6 {
                let a = (i as f64) * std::f64::consts::PI / 3.0;
                raw.push([r * a.cos(), r * a.sin()]);
            }
        }
        7 => {
            raw.push([0.0, 0.0]);
            let r = pitch;
            for i in 0..6 {
                let a = (i as f64) * std::f64::consts::PI / 3.0;
                raw.push([r * a.cos(), r * a.sin()]);
            }
        }
        _ => {
            // 8심 이상: 1(중앙) + 6(1차 링) + 나머지(2차 링)
            raw.push([0.0, 0.0]);
            let r1 = pitch;
            for i in 0..6 {
                let a = (i as f64) * std::f64::consts::PI / 3.0;
                raw.push([r1 * a.cos(), r1 * a.sin()]);
            }
            let rem = n - 7;
            let r2 = (2.0 * pitch).max(pitch / (2.0 * (std::f64::consts::PI / (rem as f64)).sin()));
            for i in 0..rem {
                let a = (i as f64) * 2.0 * std::f64::consts::PI / (rem as f64);
                raw.push([r2 * a.cos(), r2 * a.sin()]);
            }
        }
    }

    let avail_r = (max_envelope_r - 0.5 * single_od - 0.05).max(0.0);
    let max_off = raw
        .iter()
        .map(|p| (p[0] * p[0] + p[1] * p[1]).sqrt())
        .fold(0.0_f64, f64::max);
    if max_off > avail_r && max_off > 1e-6 {
        let s = avail_r / max_off;
        for p in &mut raw {
            p[0] *= s;
            p[1] *= s;
        }
    }
    raw
}

/// 3D 원호(`start` -> `end`, 중심 `center`)를 실제 원호를 따라 `steps` 등분 샘플링합니다.
pub(crate) fn sample_3d_arc_points(
    start: [f64; 3],
    end: [f64; 3],
    center: [f64; 3],
    steps: usize,
) -> Vec<[f64; 3]> {
    let v0 = vec_sub(start, center);
    let v1 = vec_sub(end, center);
    let r0 = vec_len(v0);
    let r1 = vec_len(v1);
    if r0 < 1e-5 || r1 < 1e-5 {
        return vec![start, end];
    }
    let u0 = vec_scale(v0, 1.0 / r0);
    let u1 = vec_scale(v1, 1.0 / r1);
    let cos_a = vec_dot(u0, u1).clamp(-1.0, 1.0);
    let angle = cos_a.acos();
    if !angle.is_finite() || angle < 1e-4 || (std::f64::consts::PI - angle).abs() < 1e-4 {
        return vec![start, end];
    }
    let sin_a = angle.sin();
    let n = steps.clamp(3, 16);
    let mut pts = Vec::with_capacity(n + 1);
    for k in 0..=n {
        let t = (k as f64) / (n as f64);
        let w0 = ((1.0 - t) * angle).sin() / sin_a;
        let w1 = (t * angle).sin() / sin_a;
        let dir = vec_add(vec_scale(u0, w0), vec_scale(u1, w1));
        let r = r0 * (1.0 - t) + r1 * t;
        pts.push(vec_add(center, vec_scale(dir, r)));
    }
    pts
}

fn catmull_rom_centripetal(p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], p3: [f64; 3], t: f64) -> [f64; 3] {
    let alpha = 0.5_f64;
    let d01 = dist3(p0, p1).max(1e-6).powf(alpha);
    let d12 = dist3(p1, p2).max(1e-6).powf(alpha);
    let d23 = dist3(p2, p3).max(1e-6).powf(alpha);

    let t0 = 0.0;
    let t1 = t0 + d01;
    let t2 = t1 + d12;
    let t3 = t2 + d23;
    let u = t1 + (t2 - t1) * t.clamp(0.0, 1.0);

    let lerp3 = |a: [f64; 3], b: [f64; 3], ta: f64, tb: f64, tv: f64| -> [f64; 3] {
        let denom = (tb - ta).max(1e-9);
        let w = (tv - ta) / denom;
        [
            a[0] + (b[0] - a[0]) * w,
            a[1] + (b[1] - a[1]) * w,
            a[2] + (b[2] - a[2]) * w,
        ]
    };

    let a1 = lerp3(p0, p1, t0, t1, u);
    let a2 = lerp3(p1, p2, t1, t2, u);
    let a3 = lerp3(p2, p3, t2, t3, u);
    let b1 = lerp3(a1, a2, t0, t2, u);
    let b2 = lerp3(a2, a3, t1, t3, u);
    lerp3(b1, b2, t1, t2, u)
}

/// 3D 통과점 목록으로부터 고해상도 중심선 샘플과 누적 호장(`cum_s`)을 계산합니다.
pub(crate) fn sample_centerline(pts: &[[f64; 3]], is_polyline: bool) -> (Vec<[f64; 3]>, Vec<f64>) {
    if pts.len() < 2 {
        return (Vec::new(), Vec::new());
    }
    let mut samples: Vec<[f64; 3]> = Vec::new();
    if is_polyline || pts.len() == 2 {
        for (i, w) in pts.windows(2).enumerate() {
            let seg_len = dist3(w[0], w[1]);
            if seg_len < 1e-6 {
                continue;
            }
            let steps = ((seg_len / 3.0).ceil() as usize).clamp(4, 32);
            let start_k = if i == 0 { 0 } else { 1 };
            for k in start_k..=steps {
                let t = (k as f64) / (steps as f64);
                samples.push([
                    w[0][0] + (w[1][0] - w[0][0]) * t,
                    w[0][1] + (w[1][1] - w[0][1]) * t,
                    w[0][2] + (w[1][2] - w[0][2]) * t,
                ]);
            }
        }
    } else {
        let n = pts.len();
        let p_before = vec_sub(vec_scale(pts[0], 2.0), pts[1]);
        let p_after = vec_sub(vec_scale(pts[n - 1], 2.0), pts[n - 2]);
        let steps_per_span = 20usize;
        for i in 0..(n - 1) {
            let p0 = if i == 0 { p_before } else { pts[i - 1] };
            let p1 = pts[i];
            let p2 = pts[i + 1];
            let p3 = if i + 2 < n { pts[i + 2] } else { p_after };
            let start_k = if i == 0 { 0 } else { 1 };
            for k in start_k..=steps_per_span {
                let t = (k as f64) / (steps_per_span as f64);
                samples.push(catmull_rom_centripetal(p0, p1, p2, p3, t));
            }
        }
    }

    let mut clean_samples: Vec<[f64; 3]> = Vec::with_capacity(samples.len());
    let mut cum_s: Vec<f64> = Vec::with_capacity(samples.len());
    for pt in samples {
        if let Some(&prev) = clean_samples.last() {
            let d = dist3(prev, pt);
            if d < 1e-5 {
                continue;
            }
            let next_s = cum_s.last().copied().unwrap_or(0.0) + d;
            clean_samples.push(pt);
            cum_s.push(next_s);
        } else {
            clean_samples.push(pt);
            cum_s.push(0.0);
        }
    }
    (clean_samples, cum_s)
}

/// 클램프 균일 B-스플라인(`sketch.spline3d.control_point`, degree=3)을 De Boor 알고리즘으로 정밀 평가합니다.
pub(crate) fn eval_clamped_bspline(ctrl: &[[f64; 3]], degree: usize, u_raw: f64) -> [f64; 3] {
    let n = ctrl.len();
    if n == 0 {
        return [0.0, 0.0, 0.0];
    }
    if n == 1 {
        return ctrl[0];
    }
    let p = degree.min(n - 1);
    let u = u_raw.clamp(0.0, 1.0);
    if u <= 0.0 {
        return ctrl[0];
    }
    if u >= 1.0 {
        return ctrl[n - 1];
    }

    let m = n + p; // knots len = m + 1
    let mut knots = vec![0.0_f64; m + 1];
    let interior_spans = (n - p) as f64;
    for i in 0..=m {
        if i <= p {
            knots[i] = 0.0;
        } else if i >= n {
            knots[i] = 1.0;
        } else {
            knots[i] = ((i - p) as f64) / interior_spans;
        }
    }

    // span k such that knots[k] <= u < knots[k+1]
    let mut k = p;
    while k + 1 < n && u >= knots[k + 1] {
        k += 1;
    }

    let mut d: Vec<[f64; 3]> = Vec::with_capacity(p + 1);
    for j in 0..=p {
        d.push(ctrl[k - p + j]);
    }
    for r in 1..=p {
        for j in (r..=p).rev() {
            let idx = j + k - p;
            let denom = knots[idx + 1 + p - r] - knots[idx];
            let alpha = if denom.abs() > 1e-12 {
                (u - knots[idx]) / denom
            } else {
                0.0
            };
            let a = d[j - 1];
            let b = d[j];
            d[j] = [
                (1.0 - alpha) * a[0] + alpha * b[0],
                (1.0 - alpha) * a[1] + alpha * b[1],
                (1.0 - alpha) * a[2] + alpha * b[2],
            ];
        }
    }
    d[p]
}

/// 3D 제어점 스플라인(`sketch.spline3d.control_point`)의 실제 곡선 중심선과 누적 호장(`cum_s`)을 계산합니다.
pub(crate) fn sample_control_spline(ctrl: &[[f64; 3]]) -> (Vec<[f64; 3]>, Vec<f64>) {
    if ctrl.len() < 2 {
        return (Vec::new(), Vec::new());
    }
    if ctrl.len() == 2 {
        return sample_centerline(ctrl, true);
    }
    let degree = 3usize.min(ctrl.len() - 1);
    let steps = ((ctrl.len() - 1) * 20).clamp(28, 180);
    let mut clean_samples: Vec<[f64; 3]> = Vec::with_capacity(steps + 1);
    let mut cum_s: Vec<f64> = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let u = (i as f64) / (steps as f64);
        let pt = eval_clamped_bspline(ctrl, degree, u);
        if let Some(&prev) = clean_samples.last() {
            let d = dist3(prev, pt);
            if d < 1e-5 {
                continue;
            }
            let next_s = cum_s.last().copied().unwrap_or(0.0) + d;
            clean_samples.push(pt);
            cum_s.push(next_s);
        } else {
            clean_samples.push(pt);
            cum_s.push(0.0);
        }
    }
    // 끝점 정밀 보정
    if let (Some(&last_ctrl), Some(last_s)) = (ctrl.last(), clean_samples.last()) {
        let d = dist3(*last_s, last_ctrl);
        if d > 1e-5 {
            let next_s = cum_s.last().copied().unwrap_or(0.0) + d;
            clean_samples.push(last_ctrl);
            cum_s.push(next_s);
        }
    }
    (clean_samples, cum_s)
}

/// 경로 종류(`polyline_fillet` / `control_spline_3d` / `auto_spline_3d`)에 정확히 일치하는 중심선 샘플을 반환합니다.
pub(crate) fn sample_centerline_for_kind(
    pts: &[[f64; 3]],
    route_kind: &str,
) -> (Vec<[f64; 3]>, Vec<f64>) {
    match route_kind {
        "polyline_fillet" => sample_centerline(pts, true),
        "control_spline_3d" => sample_control_spline(pts),
        _ => sample_centerline(pts, false),
    }
}

/// 경로 종류에 맞춘 정밀 경로 총 길이(mm)를 반환합니다.
pub(crate) fn estimate_path_length_for_kind(pts: &[[f64; 3]], route_kind: &str) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    if route_kind == "polyline_fillet" {
        return pts.windows(2).map(|w| dist3(w[0], w[1])).sum();
    }
    let (_, cum_s) = sample_centerline_for_kind(pts, route_kind);
    cum_s.last().copied().unwrap_or(0.0)
}

/// SMLib 파이프 스윕 실패(`Bad NonMonotonic CPts` / `CurveCusp`)를 사전 방지하기 위해
/// 1) 관 반경 대비 너무 가까운 중간 중복점을 정제하고,
/// 2) 급격한 꺾임(> 118°) 꼭짓점은 부드러운 완충점 2개로 자동 완화합니다 (양 끝점 P1/Pn은 절대 이동하지 않음).
pub(crate) fn stabilize_route_points_for_sweep(
    raw_pts: &[[f64; 3]],
    bundle_od: f64,
    is_control_spline: bool,
    lock_start_stub: bool,
    lock_end_stub: bool,
) -> (Vec<[f64; 3]>, Vec<String>) {
    let mut notes: Vec<String> = Vec::new();
    if raw_pts.len() <= 2 {
        return (raw_pts.to_vec(), notes);
    }

    // 1) 과도하게 근접한 중간점 정리 (시작/끝 고정 스텁은 보호)
    let min_sep = (bundle_od * 0.55).clamp(1.2, 8.0);
    let mut pts: Vec<[f64; 3]> = Vec::with_capacity(raw_pts.len());
    pts.push(raw_pts[0]);
    let last_idx = raw_pts.len() - 1;
    let mut dropped = 0usize;
    for i in 1..last_idx {
        let is_locked_stub = (lock_start_stub && i == 1) || (lock_end_stub && i + 1 == last_idx);
        let prev = *pts.last().unwrap();
        let d_prev = dist3(prev, raw_pts[i]);
        let d_end = dist3(raw_pts[i], raw_pts[last_idx]);
        if !is_locked_stub && (d_prev < min_sep || d_end < min_sep) {
            dropped += 1;
            continue;
        }
        pts.push(raw_pts[i]);
    }
    pts.push(raw_pts[last_idx]);
    if dropped > 0 {
        notes.push(format!(
            "근접 중복점 {dropped}개 자동 정리(최소 간격 {min_sep:.1}mm)"
        ));
    }

    if pts.len() < 3 || is_control_spline {
        // 제어점 B-스플라인은 자체가 볼록 껍질 내부에서 부드럽게 감쇠하므로 급꺾임 비벨 생략
        return (pts, notes);
    }

    // 2) 통과 스플라인에서 급격한 꺾임(> 118°) 코너 완화
    let mut relaxed: Vec<[f64; 3]> = Vec::with_capacity(pts.len() + 4);
    relaxed.push(pts[0]);
    let mut eased_count = 0usize;
    let bevel_target = (bundle_od * 1.15).clamp(4.0, 28.0);
    for i in 1..(pts.len() - 1) {
        let a = pts[i - 1];
        let b = pts[i];
        let c = pts[i + 1];
        let v_in = vec_sub(b, a);
        let v_out = vec_sub(c, b);
        let l_in = vec_len(v_in);
        let l_out = vec_len(v_out);
        if l_in > 1e-3 && l_out > 1e-3 {
            let cos_turn = vec_dot(v_in, v_out) / (l_in * l_out);
            // cos_turn < -0.47 => 꺾임 각도 > ~118°
            if cos_turn < -0.47 && l_in > min_sep * 2.0 && l_out > min_sep * 2.0 {
                let d_in = (l_in * 0.28).min(bevel_target);
                let d_out = (l_out * 0.28).min(bevel_target);
                let p_before = vec_sub(b, vec_scale(vec_norm(v_in).unwrap_or([1.0, 0.0, 0.0]), d_in));
                let p_after = vec_add(b, vec_scale(vec_norm(v_out).unwrap_or([1.0, 0.0, 0.0]), d_out));
                if dist3(*relaxed.last().unwrap(), p_before) >= 1.0 {
                    relaxed.push(p_before);
                }
                if dist3(*relaxed.last().unwrap(), p_after) >= 1.0 {
                    relaxed.push(p_after);
                }
                eased_count += 1;
                continue;
            }
        }
        relaxed.push(b);
    }
    relaxed.push(*pts.last().unwrap());
    if eased_count > 0 {
        notes.push(format!(
            "급격한 꺾임 코너 {eased_count}곳 자동 완화(스윕 실패 방지)"
        ));
    }
    (relaxed, notes)
}

/// 직선 폴리라인의 양 끝단을 `strip_start`, `strip_end`만큼 잘라내어 외피용 폴리라인 정점을 반환합니다.
pub(crate) fn trim_polyline_ends(
    pts: &[[f64; 3]],
    strip_start: f64,
    strip_end: f64,
) -> Option<Vec<[f64; 3]>> {
    if pts.len() < 2 {
        return None;
    }
    let total: f64 = pts.windows(2).map(|w| dist3(w[0], w[1])).sum();
    let s0 = strip_start.max(0.0);
    let s1 = (total - strip_end.max(0.0)).max(0.0);
    if s1 - s0 < 2.0 {
        return None;
    }

    let mut out: Vec<[f64; 3]> = Vec::new();
    let mut acc = 0.0_f64;
    for w in pts.windows(2) {
        let seg_len = dist3(w[0], w[1]);
        if seg_len < 1e-6 {
            continue;
        }
        let next = acc + seg_len;
        let interp = |s: f64| -> [f64; 3] {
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
        if next > s0 + 0.3 && next < s1 - 0.3 {
            out.push(w[1]);
        }
        if s1 >= acc - 1e-6 && s1 <= next + 1e-6 {
            out.push(interp(s1));
            break;
        }
        acc = next;
    }

    let deduped = dedup_preserve_endpoints(&out, 0.3);
    if deduped.len() >= 2 {
        Some(deduped)
    } else {
        None
    }
}

/// 최소 회전 평행 이동(Bishop) 프레임을 전체 중심선 샘플에 대해 계산합니다.
pub(crate) fn compute_bishop_frames(samples: &[[f64; 3]]) -> Vec<([f64; 3], [f64; 3], [f64; 3])> {
    let n = samples.len();
    if n < 2 {
        return Vec::new();
    }
    let mut tangents: Vec<[f64; 3]> = Vec::with_capacity(n);
    for i in 0..n {
        let dir = if i == 0 {
            vec_sub(samples[1], samples[0])
        } else if i + 1 == n {
            vec_sub(samples[n - 1], samples[n - 2])
        } else {
            vec_sub(samples[i + 1], samples[i - 1])
        };
        let t = vec_norm(dir)
            .or_else(|| tangents.last().copied())
            .unwrap_or([1.0, 0.0, 0.0]);
        tangents.push(t);
    }

    let t0 = tangents[0];
    let ref_axis = if t0[2].abs() < 0.85 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let mut u = vec_norm(vec_cross(ref_axis, t0)).unwrap_or([0.0, 1.0, 0.0]);
    let mut v = vec_norm(vec_cross(t0, u)).unwrap_or([0.0, 0.0, 1.0]);

    let mut frames = Vec::with_capacity(n);
    frames.push((t0, u, v));

    for i in 1..n {
        let prev_t = tangents[i - 1];
        let curr_t = tangents[i];
        let axis_raw = vec_cross(prev_t, curr_t);
        let sin_a = vec_len(axis_raw);
        let cos_a = vec_dot(prev_t, curr_t).clamp(-1.0, 1.0);
        if sin_a > 1e-7 {
            let axis = vec_scale(axis_raw, 1.0 / sin_a);
            let angle = sin_a.atan2(cos_a);
            let ca = angle.cos();
            let sa = angle.sin();
            let k_dot_u = vec_dot(axis, u);
            let k_cross_u = vec_cross(axis, u);
            u = vec_add(
                vec_add(vec_scale(u, ca), vec_scale(k_cross_u, sa)),
                vec_scale(axis, k_dot_u * (1.0 - ca)),
            );
        }
        u = vec_sub(u, vec_scale(curr_t, vec_dot(u, curr_t)));
        u = vec_norm(u).unwrap_or(u);
        v = vec_norm(vec_cross(curr_t, u)).unwrap_or(v);
        frames.push((curr_t, u, v));
    }
    frames
}

/// 호장 `s`에서의 중심선 좌표와 Bishop 프레임 `(P, T, U, V)`를 선형 보간합니다.
pub(crate) fn eval_curve_frame(
    samples: &[[f64; 3]],
    cum_s: &[f64],
    frames: &[([f64; 3], [f64; 3], [f64; 3])],
    s: f64,
) -> ([f64; 3], [f64; 3], [f64; 3], [f64; 3]) {
    let total = cum_s.last().copied().unwrap_or(0.0);
    let sc = s.clamp(0.0, total);
    if samples.len() <= 1 || total <= 1e-9 {
        let (t, u, v) = frames
            .first()
            .copied()
            .unwrap_or(([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]));
        return (samples[0], t, u, v);
    }

    let idx = match cum_s.binary_search_by(|x| x.partial_cmp(&sc).unwrap_or(std::cmp::Ordering::Equal)) {
        Ok(i) => {
            let (t, u, v) = frames[i];
            return (samples[i], t, u, v);
        }
        Err(ins) => ins.saturating_sub(1).min(samples.len() - 2),
    };

    let s0 = cum_s[idx];
    let s1 = cum_s[idx + 1];
    let alpha = if s1 - s0 > 1e-9 {
        ((sc - s0) / (s1 - s0)).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let p = vec_add(samples[idx], vec_scale(vec_sub(samples[idx + 1], samples[idx]), alpha));
    let (t0, u0, _) = frames[idx];
    let (t1, u1, _) = frames[idx + 1];
    let t = vec_norm(vec_add(vec_scale(t0, 1.0 - alpha), vec_scale(t1, alpha))).unwrap_or(t0);
    let mut u = vec_add(vec_scale(u0, 1.0 - alpha), vec_scale(u1, alpha));
    u = vec_sub(u, vec_scale(t, vec_dot(u, t)));
    let u = vec_norm(u).unwrap_or(u0);
    let v = vec_norm(vec_cross(t, u)).unwrap_or(frames[idx].2);
    (p, t, u, v)
}

/// 호장 구간 `[s_start .. s_end]`에서 외피용 3D 스플라인 점 목록을 추출합니다.
pub(crate) fn sample_subcurve_points(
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
    let segs = ((span / 18.0).ceil() as usize).clamp(3, 20);
    let mut pts = Vec::with_capacity(segs + 1);
    for k in 0..=segs {
        let t = (k as f64) / (segs as f64);
        let s = s_start + (s_end - s_start) * t;
        let (p, _, _, _) = eval_curve_frame(samples, cum_s, frames, s);
        pts.push(p);
    }
    dedup_preserve_endpoints(&pts, 0.4)
}

fn is_nearly_collinear(pts: &[[f64; 3]], tol_mm: f64) -> bool {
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
    for p in &pts[1..pts.len() - 1] {
        let ap = vec_sub(*p, a);
        let proj = vec_dot(ap, dir);
        let perp = vec_sub(ap, vec_scale(dir, proj));
        if vec_len(perp) > tol_mm {
            return false;
        }
    }
    true
}

/// 3D 중심선 샘플에서 Menger 외접원 곡률 반경의 최솟값과 해당 3D 위치 `(min_r_mm, worst_pt)`를 계산합니다.
pub(crate) fn compute_min_curvature_radius(samples: &[[f64; 3]]) -> Option<(f64, [f64; 3])> {
    if samples.len() < 3 {
        return None;
    }
    let mut best_r = f64::INFINITY;
    let mut best_pt = samples[0];
    // 노이즈를 피하기 위해 최소 간격 2 이상 스트라이드로 평가
    let stride = if samples.len() >= 12 { 2 } else { 1 };
    let mut i = stride;
    while i + stride < samples.len() {
        let a = samples[i - stride];
        let b = samples[i];
        let c = samples[i + stride];
        let ab = vec_sub(b, a);
        let bc = vec_sub(c, b);
        let ca = vec_sub(a, c);
        let lab = vec_len(ab);
        let lbc = vec_len(bc);
        let lca = vec_len(ca);
        let cross_len = vec_len(vec_cross(ab, bc));
        if lab > 0.2 && lbc > 0.2 && lca > 0.2 && cross_len > 1e-6 {
            let r = (lab * lbc * lca) / (2.0 * cross_len);
            if r.is_finite() && r < best_r {
                best_r = r;
                best_pt = b;
            }
        }
        i += 1;
    }
    if best_r.is_finite() {
        Some((best_r, best_pt))
    } else {
        None
    }
}

/// 탈피 심선·페룰 경로가 급격한 꺾임(>75°)이나 자가교차 곡률(R < 0.9*OD)을 가지면
/// SMLib `Bad NonMonotonic CPts` 실패를 방지하기 위해 직선 현([시작, 끝])으로 안전하게 정제합니다.
pub(crate) fn sanitize_core_curve_pts(pts: &[[f64; 3]], od_mm: f64) -> Vec<[f64; 3]> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let min_safe_r = (od_mm * 0.9).max(1.2);
    let mut unsafe_bend = false;
    for w in pts.windows(3) {
        let ab = vec_sub(w[1], w[0]);
        let bc = vec_sub(w[2], w[1]);
        let lab = vec_len(ab);
        let lbc = vec_len(bc);
        if lab < 1e-4 || lbc < 1e-4 {
            unsafe_bend = true;
            break;
        }
        let cos_a = (vec_dot(ab, bc) / (lab * lbc)).clamp(-1.0, 1.0);
        if cos_a < 0.25 {
            // 75° 이상 급꺾임 또는 역방향 폴딩 감지
            unsafe_bend = true;
            break;
        }
        let cross_len = vec_len(vec_cross(ab, bc));
        if cross_len > 1e-6 {
            let lca = dist3(w[0], w[2]);
            let r = (lab * lbc * lca) / (2.0 * cross_len);
            if r < min_safe_r {
                unsafe_bend = true;
                break;
            }
        }
    }
    if unsafe_bend {
        vec![pts[0], *pts.last().unwrap()]
    } else {
        pts.to_vec()
    }
}

struct PlannedCoreWire {
    is_start: bool,
    is_terminal: bool,
    is_marker: bool,
    core_idx: usize,
    body_name: String,
    od_mm: f64,
    color_hex: Option<&'static str>,
    pts: Vec<[f64; 3]>,
}

enum HollowShape {
    Poly(Vec<[f64; 2]>),
    Circle { center: [f64; 2], radius: f64 },
}

struct PlannedLugPlate {
    is_fork: bool,
    body_name: String,
    sketch_name: String,
    /// 링 판재 바닥면 평면 원점 (압착 배럴 바닥면과 Flush 정렬)
    origin: [f64; 3],
    x_dir: [f64; 3],
    y_dir: [f64; 3],
    outer_r: f64,
    hole_r: f64,
    neck_len: f64,
    neck_half_w: f64,
    thickness: f64,
    /// v1.11.0: 실제 3D 커넥터 단면 압출용 옵션 (다각형 2D 점들, 색상 HEX)
    custom_poly: Option<(Vec<[f64; 2]>, &'static str)>,
    /// 원형 외곽 압출용 옵션 (반지름, 색상 HEX) — M12 중공 배럴 등에 사용
    outer_circle: Option<(f64, &'static str)>,
    /// 내부 관통 중공 홀 목록 (단일 `solid.extrude`로 불리언 컷 없이 중공 캐비티 생성)
    hollow_holes: Vec<HollowShape>,
    /// 중공 단면의 명시적 프로파일 내부 시드 점
    seed_override: Option<[f64; 2]>,
}

pub(crate) struct StrippedCoresOutput {
    pub(crate) start_core_bodies: Vec<String>,
    pub(crate) end_core_bodies: Vec<String>,
    pub(crate) terminal_bodies: Vec<String>,
    pub(crate) marker_sleeve_bodies: Vec<String>,
    pub(crate) cores_sketch: Option<Value>,
    pub(crate) extra_sketches: Vec<Value>,
    pub(crate) created_features: Vec<u64>,
}

fn compute_lug_y_dir(t_out: [f64; 3], orient: &str) -> [f64; 3] {
    let ref_up = if t_out[2].abs() < 0.85 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let u_base = vec_norm(vec_cross(ref_up, t_out)).unwrap_or([0.0, 1.0, 0.0]);
    if orient == "rotate90" {
        vec_norm(vec_cross(t_out, u_base)).unwrap_or(u_base)
    } else {
        u_base
    }
}

/// 단일 심선/케이블 끝점(`p_tip`, 외향 접선 `t_out`)에 전오 JOR 링단자·JOY Y-단자·JOP/JOV 핀단자를 계획합니다.
#[allow(clippy::too_many_arguments)]
fn plan_jeono_terminal_at_tip(
    finish: &str,
    is_start: bool,
    end_tag: &str,
    core_idx: usize,
    run_id: u64,
    p_tip: [f64; 3],
    t_out: [f64; 3],
    single_core_od_mm: f64,
    opts: TerminalOptions<'_>,
    planned_wires: &mut Vec<PlannedCoreWire>,
    planned_lugs: &mut Vec<PlannedLugPlate>,
) {
    let face_nrm = if is_start {
        opts.start_face_normal.and_then(vec_norm)
    } else {
        opts.end_face_normal.and_then(vec_norm)
    };
    let forced_exit = if is_start {
        opts.start_exit_dir.and_then(vec_norm)
    } else {
        opts.end_exit_dir.and_then(vec_norm)
    };
    let eff_t_out = resolve_terminal_axis(finish, t_out, face_nrm, forced_exit);

    match finish {
        "ring_terminal" | "fork_terminal" => {
            let is_fork = finish == "fork_terminal";
            let spec = resolve_jor_ring_spec(opts.area_sq, single_core_od_mm, opts.bolt_size, is_fork);
            let ro = spec.ring_width_b_mm * 0.5;
            let ri = spec.bolt_hole_d2_mm * 0.5;
            let neck_len = (ro * 0.65).clamp(2.5, 14.0);
            let neck_half_w = (spec.barrel_od_mm * 0.44).min(ro * 0.86).max(1.0);
            let (t_lug, u_lug, n_lug) = if let Some(nf) = face_nrm {
                // 사용자가 선택한 기준면 법선(+nf)에 링단자 뒷면이 0.0mm 밀착되도록 정렬
                let t_dir = eff_t_out;
                let u_dir = vec_norm(vec_cross(nf, t_dir)).unwrap_or([0.0, 1.0, 0.0]);
                (t_dir, u_dir, nf)
            } else {
                let u_dir = compute_lug_y_dir(eff_t_out, opts.orient);
                let n_dir = vec_norm(vec_cross(eff_t_out, u_dir)).unwrap_or([0.0, 0.0, 1.0]);
                (eff_t_out, u_dir, n_dir)
            };
            let tag = if is_fork { "JOY" } else { "JOR" };

            // 기준점: bolt_center(기본: 볼트 홀 중심 = p_tip) vs wire_tip(클릭점 앞쪽으로 단자 돌출)
            let (ring_center, barrel_front, barrel_back) = if opts.is_wire_tip_anchor() && face_nrm.is_none() {
                let b_back = vec_sub(p_tip, vec_scale(t_lug, spec.barrel_len_e_mm * 0.35));
                let b_front = vec_add(b_back, vec_scale(t_lug, spec.barrel_len_e_mm));
                let r_ctr = vec_add(b_front, vec_scale(t_lug, ro + neck_len * 0.55));
                (r_ctr, b_front, b_back)
            } else {
                let r_ctr = p_tip;
                let b_front = vec_sub(r_ctr, vec_scale(t_lug, ro + neck_len * 0.55));
                let b_back = vec_sub(b_front, vec_scale(t_lug, spec.barrel_len_e_mm));
                (r_ctr, b_front, b_back)
            };

            // 압착 배럴 파이프 (바닥면은 -n_lug * barrel_od/2, 링 넥 끝단과 겹쳐 매끄럽게 결합)
            let barrel_weld = vec_add(barrel_front, vec_scale(t_lug, (neck_len * 0.25).min(1.5)));
            if dist3(barrel_back, barrel_weld) >= 0.8 {
                planned_wires.push(PlannedCoreWire {
                    is_start,
                    is_terminal: true,
                    is_marker: false,
                    core_idx,
                    body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{tag}_Brl", core_idx + 1),
                    od_mm: spec.barrel_od_mm,
                    color_hex: Some(JOR_METAL_COLOR_HEX),
                    pts: vec![barrel_back, barrel_weld],
                });
            }
            if let Some(ins_hex) = spec.insulated_collar_color {
                let col_front = vec_add(barrel_back, vec_scale(t_lug, 1.0));
                let col_back = vec_sub(barrel_back, vec_scale(t_lug, (spec.barrel_len_e_mm * 0.6).max(3.2)));
                if dist3(col_back, col_front) >= 0.8 {
                    planned_wires.push(PlannedCoreWire {
                        is_start,
                        is_terminal: true,
                        is_marker: false,
                        core_idx,
                        body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{tag}_Ins", core_idx + 1),
                        od_mm: (spec.barrel_od_mm * 1.18).max(single_core_od_mm + 0.8),
                        color_hex: Some(ins_hex),
                        pts: vec![col_back, col_front],
                    });
                }
            }

            // 실물 JOR/JOY 프레스 동판: 링 바닥면을 압착 배럴 바닥면(-n_lug * barrel_od/2)에 평탄(Flush) 정렬 후 +n_lug 방향 압출
            let flush_origin = vec_sub(ring_center, vec_scale(n_lug, spec.barrel_od_mm * 0.5));
            planned_lugs.push(PlannedLugPlate {
                is_fork,
                body_name: format!(
                    "Harness_R{run_id}_{end_tag}_C{}_{tag}_{}",
                    core_idx + 1,
                    spec.bolt_label
                ),
                sketch_name: format!("Harness2D_R{run_id}_{end_tag}_C{}_{tag}Sk", core_idx + 1),
                origin: flush_origin,
                x_dir: t_lug,
                y_dir: u_lug,
                outer_r: ro,
                hole_r: ri,
                neck_len,
                neck_half_w,
                thickness: spec.plate_t_mm,
                custom_poly: None,
                outer_circle: None,
                hollow_holes: Vec::new(),
                seed_override: None,
            });
        }
        "pin_terminal" => {
            let spec = resolve_jop_pin_spec(opts.area_sq, single_core_od_mm);
            let t_pin = eff_t_out;
            let (pin_tip, pin_base, collar_back) = if opts.is_wire_tip_anchor() && face_nrm.is_none() {
                let c_back = vec_sub(p_tip, vec_scale(t_pin, spec.collar_len_e_mm * 0.35));
                let p_base = vec_add(c_back, vec_scale(t_pin, spec.collar_len_e_mm));
                let p_end = vec_add(p_base, vec_scale(t_pin, spec.pin_len_f_mm));
                (p_end, p_base, c_back)
            } else {
                let p_end = p_tip;
                let p_base = vec_sub(p_end, vec_scale(t_pin, spec.pin_len_f_mm));
                let c_back = vec_sub(p_base, vec_scale(t_pin, spec.collar_len_e_mm));
                (p_end, p_base, c_back)
            };
            let pin_start = vec_sub(pin_base, vec_scale(t_pin, 1.0));
            let collar_front = vec_add(pin_base, vec_scale(t_pin, 0.5));
            if dist3(pin_start, pin_tip) >= 1.0 {
                planned_wires.push(PlannedCoreWire {
                    is_start,
                    is_terminal: true,
                    is_marker: false,
                    core_idx,
                    body_name: format!("Harness_R{run_id}_{end_tag}_C{}_JOP_Pin", core_idx + 1),
                    od_mm: spec.pin_od_mm,
                    color_hex: Some(JOR_METAL_COLOR_HEX),
                    pts: vec![pin_start, pin_tip],
                });
            }
            if dist3(collar_back, collar_front) >= 1.0 {
                planned_wires.push(PlannedCoreWire {
                    is_start,
                    is_terminal: true,
                    is_marker: false,
                    core_idx,
                    body_name: format!("Harness_R{run_id}_{end_tag}_C{}_JOP_Col", core_idx + 1),
                    od_mm: spec.collar_od_mm,
                    color_hex: Some(spec.insulated_collar_color.unwrap_or(JOR_METAL_COLOR_HEX)),
                    pts: vec![collar_back, collar_front],
                });
            }
        }
        "conn_m12"
        | "conn_molex"
        | "conn_jst"
        | "conn_xt30"
        | "conn_xt60"
        | "conn_xt90"
        | "conn_dsub"
        | "conn_anderson"
        | "conn_superseal"
        | "conn_mil38999"
        | "conn_mil26482"
        | "conn_mil5015"
        | "conn_microd" => {
            // v1.11.0: 내장 7종 커넥터 실제 3D 단면 스케치 압출(solid.extrude) + 정밀 축 정렬
            // (XT60 D형, D-Sub 사다리꼴 플랜지, Molex/JST 사각+걸쇠, 앤더슨 듀얼 사각, Superseal 타원 방수, M12 육각 너트)
            let d = single_core_od_mm.max(1.8);
            let t_c = eff_t_out; // 전선 -> 커넥터 앞단 팁 방향 단위 벡터
            let x_ax = xt_wide_axis_deg(t_c, active_term_angle_deg(is_start));
            let y_ax = vec_norm(vec_cross(t_c, x_ax)).unwrap_or([0.0, 1.0, 0.0]);

            let make_rect = |w: f64, h: f64, cy: f64| -> Vec<[f64; 2]> {
                let hw = w * 0.5;
                let hh = h * 0.5;
                vec![[-hw, cy - hh], [hw, cy - hh], [hw, cy + hh], [-hw, cy + hh]]
            };
            let make_chamfer_rect = |w: f64, h: f64, c: f64| -> Vec<[f64; 2]> {
                let hw = w * 0.5;
                let hh = h * 0.5;
                let cc = c.min(hw * 0.45).min(hh * 0.45);
                vec![
                    [-hw + cc, -hh], [hw - cc, -hh],
                    [hw, -hh + cc], [hw, hh - cc],
                    [hw - cc, hh], [-hw + cc, hh],
                    [-hw, hh - cc], [-hw, -hh + cc],
                ]
            };
            let make_hex = |r_af: f64| -> Vec<[f64; 2]> {
                let r = r_af / 0.866_025_4;
                (0..6).map(|k| {
                    let a = (k as f64) * std::f64::consts::FRAC_PI_3;
                    [r * a.cos(), r * a.sin()]
                }).collect()
            };
            let make_xt60_d = |w: f64, h: f64| -> Vec<[f64; 2]> {
                // 시그니처 XT60 D-프로파일: 왼쪽 사각, 오른쪽 2모서리 큰 챔퍼
                let hw = w * 0.5;
                let hh = h * 0.5;
                let ch = hh * 0.55;
                vec![
                    [-hw, -hh], [hw - ch, -hh],
                    [hw, -hh + ch], [hw, hh - ch],
                    [hw - ch, hh], [-hw, hh],
                ]
            };
            let make_dsub_trap = |w: f64, h: f64| -> Vec<[f64; 2]> {
                // 실제 D-Sub 사다리꼴 플랜지 쉘 (좌우 마운팅 귀 느낌 포함)
                let hw = w * 0.5;
                let hh = h * 0.5;
                let wt = hw * 0.78;
                let wb = hw * 0.66;
                vec![[-wt, hh], [wt, hh], [hw, 0.0], [wb, -hh], [-wb, -hh], [-hw, 0.0]]
            };
            let make_knurled_ring = |r_outer: f64, r_inner: f64, teeth: usize| -> Vec<[f64; 2]> {
                let mut pts = Vec::with_capacity(teeth * 2);
                for k in 0..(teeth * 2) {
                    let a = std::f64::consts::TAU * (k as f64) / ((teeth * 2) as f64);
                    let r = if k % 2 == 0 { r_outer } else { r_inner };
                    pts.push([r * a.cos(), r * a.sin()]);
                }
                pts
            };
            let make_bayonet_flange = |side: f64| -> Vec<[f64; 2]> {
                let h = side * 0.5;
                let c = side * 0.14;
                vec![
                    [-h + c, -h], [h - c, -h], [h, -h + c], [h, h - c],
                    [h - c, h], [-h + c, h], [-h, h - c], [-h, -h + c],
                ]
            };
            let make_stadium = |w: f64, h: f64| -> Vec<[f64; 2]> {
                let r = h * 0.5;
                let straight = (w * 0.5 - r).max(0.4);
                let mut pts = Vec::with_capacity(18);
                for k in 0..=8 {
                    let a = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * (k as f64) / 8.0;
                    pts.push([straight + r * a.cos(), r * a.sin()]);
                }
                for k in 0..=8 {
                    let a = std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * (k as f64) / 8.0;
                    pts.push([-straight + r * a.cos(), r * a.sin()]);
                }
                pts
            };

            let mut push_ext_ex = |suf: &str, s0: f64, s1: f64, poly: Vec<[f64; 2]>, outer_circ: Option<f64>, holes: Vec<HollowShape>, seed: Option<[f64; 2]>, hex: &'static str| {
                let len = (s1 - s0).abs();
                if len < 0.5 {
                    return;
                }
                let origin = vec_add(p_tip, vec_scale(t_c, s0.min(s1)));
                planned_lugs.push(PlannedLugPlate {
                    is_fork: false,
                    body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{suf}", core_idx + 1),
                    sketch_name: format!("Harness2D_R{run_id}_{end_tag}_C{}_{suf}Sk", core_idx + 1),
                    origin,
                    x_dir: x_ax,
                    y_dir: y_ax,
                    outer_r: 5.0,
                    hole_r: 0.0,
                    neck_len: 0.0,
                    neck_half_w: 0.0,
                    thickness: len,
                    custom_poly: if outer_circ.is_some() { None } else { Some((poly, hex)) },
                    outer_circle: outer_circ.map(|r| (r, hex)),
                    hollow_holes: holes,
                    seed_override: seed,
                });
            };
            macro_rules! push_ext {
                ($suf:expr, $s0:expr, $s1:expr, $poly:expr, $hex:expr $(,)?) => {
                    push_ext_ex($suf, $s0, $s1, $poly, None, Vec::new(), None, $hex)
                };
            }
            let push_cyl = |suf: &str, s0: f64, s1: f64, seg_od: f64, hex: &'static str, pw: &mut Vec<PlannedCoreWire>| {
                let p0 = vec_add(p_tip, vec_scale(t_c, s0));
                let p1 = vec_add(p_tip, vec_scale(t_c, s1));
                if dist3(p0, p1) >= 0.6 {
                    pw.push(PlannedCoreWire {
                        is_start,
                        is_terminal: true,
                        is_marker: false,
                        core_idx,
                        body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{suf}", core_idx + 1),
                        od_mm: seg_od,
                        color_hex: Some(hex),
                        pts: vec![p0, p1],
                    });
                }
            };

            let skip_pins = crate::harness_mod::is_preview_mode();
            let eff_gender = effective_conn_gender(finish, &active_conn_gender(is_start));
            let n_cores = active_core_count();
            match finish {
                "conn_m12" => {
                    // IEC 61076-2-101 M12×1 A-coded: SW15 육각 커플링 너트 + 실제 중공 M12 배럴(OD 12.0 / ID 9.4) + 4/5/8P 접점
                    let body_od = (d + 8.5).max(14.5).clamp(14.5, 19.0);
                    let m12_r = 6.0_f64;
                    let m12_ir = 4.7_f64;
                    push_cyl("M12_Boot", -22.0, -11.0, (d + 3.8).max(7.2), "#1f2937", planned_wires);
                    push_cyl("M12_Body", -11.5, -1.8, body_od, "#1e293b", planned_wires);
                    push_ext!("M12_Hex", -1.8, 3.2, make_hex(7.5), "#94a3b8");
                    push_ext_ex(
                        "M12_Barrel",
                        3.0,
                        7.5,
                        Vec::new(),
                        Some(m12_r),
                        vec![HollowShape::Circle { center: [0.0, 0.0], radius: m12_ir }],
                        Some([0.5 * (m12_r + m12_ir), 0.0]),
                        "#94a3b8",
                    );
                    push_cyl("M12_Face", 3.0, 5.2, m12_ir * 1.94, "#111827", planned_wires);
                    if !skip_pins {
                        let pin_n = if n_cores <= 4 { 4usize } else if n_cores <= 5 { 5 } else { 8 };
                        let p_ring = if pin_n >= 8 { 2.85 } else { 2.45 };
                        let p_od = if pin_n >= 8 { 0.85 } else { 1.05 };
                        let (s0, s1, col, suf) = if eff_gender == "female" {
                            (4.9, 5.5, "#334155", "Sock")
                        } else {
                            (4.9, 7.6, "#f59e0b", "Pin")
                        };
                        for k in 0..pin_n {
                            let ang = (k as f64) * std::f64::consts::TAU / (pin_n as f64) + std::f64::consts::FRAC_PI_4;
                            let off = vec_add(vec_scale(x_ax, p_ring * ang.cos()), vec_scale(y_ax, p_ring * ang.sin()));
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_M12_{suf}{}", core_idx + 1, k + 1),
                                od_mm: p_od,
                                color_hex: Some(col),
                                pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, s0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, s1))],
                            });
                        }
                    }
                }
                "conn_molex" => {
                    // Molex Mini-Fit Jr. (5557/5559): 4.2mm 피치 2×N(최대 12P), 중공 슈라우드 + 상단 썸 래치
                    let cols = ((n_cores + 1) / 2).clamp(1, 6);
                    let w = (cols as f64) * 4.2 + 1.2;
                    let h = 10.8_f64;
                    let wt = 1.05_f64;
                    push_cyl("Molex_Boot", -14.0, -8.5, (d + 2.8).max(5.5), "#9ca3af", planned_wires);
                    push_ext!("Molex_Hsg", -8.5, 0.4, make_rect(w, h, 0.0), "#f1f5f9");
                    push_ext_ex(
                        "Molex_Shroud",
                        0.0,
                        5.5,
                        make_rect(w, h, 0.0),
                        None,
                        vec![HollowShape::Poly(make_rect((w - wt * 2.0).max(2.0), (h - wt * 2.0).max(2.0), 0.0))],
                        Some([0.0, h * 0.5 - wt * 0.5]),
                        "#f1f5f9",
                    );
                    push_ext!("Molex_Latch", -3.8, 5.2, make_rect((w * 0.48).clamp(3.6, 8.5), 2.1, h * 0.5 + 0.9), "#e2e8f0");
                    if !skip_pins {
                        let p_od = 1.25_f64;
                        let (s0, s1, col, suf) = if eff_gender == "female" {
                            (0.4, 2.2, "#334155", "Sock")
                        } else {
                            (0.4, 5.2, "#f59e0b", "Pin")
                        };
                        let x0 = -0.5 * ((cols - 1) as f64) * 4.2;
                        let mut idx = 0usize;
                        for r in 0..2 {
                            let py = if r == 0 { -2.1 } else { 2.1 };
                            for c in 0..cols {
                                idx += 1;
                                let px = x0 + (c as f64) * 4.2;
                                let off = vec_add(vec_scale(x_ax, px), vec_scale(y_ax, py));
                                planned_wires.push(PlannedCoreWire {
                                    is_start,
                                    is_terminal: true,
                                    is_marker: false,
                                    core_idx,
                                    body_name: format!("Harness_R{run_id}_{end_tag}_C{}_Molex_{suf}{idx}", core_idx + 1),
                                    od_mm: p_od,
                                    color_hex: Some(col),
                                    pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, s0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, s1))],
                                });
                            }
                        }
                    }
                }
                "conn_jst" => {
                    // JST XH (2.5mm 피치): 1×N(2~8P), 실측 폭 B=(n-1)*2.5+3.2 / 높이 5.7 / 중공 캐비티
                    let n_pin = n_cores.clamp(2, 8);
                    let w = ((n_pin - 1) as f64) * 2.5 + 3.2;
                    let h = 5.7_f64;
                    let wt = 0.72_f64;
                    push_ext!("JST_Hsg", -5.8, 0.2, make_rect(w, h, 0.0), "#f8fafc");
                    push_ext_ex(
                        "JST_Shroud",
                        0.0,
                        4.8,
                        make_rect(w, h, 0.0),
                        None,
                        vec![HollowShape::Poly(make_rect((w - wt * 2.0).max(1.8), (h - wt * 2.0).max(1.8), 0.0))],
                        Some([0.0, h * 0.5 - wt * 0.5]),
                        "#f8fafc",
                    );
                    push_ext!("JST_Lip", 3.6, 5.0, make_rect(w + 1.6, 1.4, h * 0.5 + 0.55), "#e2e8f0");
                    if !skip_pins {
                        let p_od = 0.72_f64;
                        let (s0, s1, col, suf) = if eff_gender == "female" {
                            (0.2, 1.8, "#334155", "Sock")
                        } else {
                            (0.2, 4.4, "#f59e0b", "Pin")
                        };
                        let x0 = -0.5 * ((n_pin - 1) as f64) * 2.5;
                        for c in 0..n_pin {
                            let px = x0 + (c as f64) * 2.5;
                            let off = vec_scale(x_ax, px);
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_JST_{suf}{}", core_idx + 1, c + 1),
                                od_mm: p_od,
                                color_hex: Some(col),
                                pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, s0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, s1))],
                            });
                        }
                    }
                }
                "conn_xt30" | "conn_xt60" | "conn_xt90" => {
                    // 공식 Amass XT30/XT60/XT90 데이터시트 + 접점 기준 암수 정렬:
                    // - 극성: 평평한 쪽(-x_ax) = + (빨강), 모따기 쪽(+x_ax) = - (검정)
                    // - 암소켓(female / socket / 기본 auto): 노란 D형 본체 + 듀얼 배럴 노즈 + 금색 소켓 슬리브 + 어두운 내경 구멍 (XT*-F)
                    // - 수핀(male / pin): 노란 D형 본체 + 속 빈 6벽 D형 외곽 슈라우드 + 내부 금색 수핀 2개 (XT*-M)
                    let (front_mm, rear_mm, bw, bh, pitch) = crate::specs::xt_connector_dims_mm(finish);
                    let hp = pitch * 0.5;
                    let boot_od = (bh * 0.72).clamp(2.8, 7.6);
                    let bullet_d: f64 = match finish {
                        "conn_xt30" => 2.0,
                        "conn_xt90" => 4.5,
                        _ => 3.5,
                    };
                    let pfx = match finish {
                        "conn_xt30" => "XT30",
                        "conn_xt90" => "XT90",
                        _ => "XT60",
                    };
                    let gender = effective_conn_gender(finish, &active_conn_gender(is_start));
                    // 후단 개별 검정 열수축 튜브 2개 + 상면 평탄부 안쪽 빨강(+)/검정(-) 극성 식별 점 (모따기/모서리 돌출 방지)
                    for (sgn, psuf, mark_hex) in [(-1.0_f64, "BootP", "#dc2626"), (1.0_f64, "BootN", "#111827")] {
                        let c_off = vec_scale(x_ax, sgn * hp);
                        let p0 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, -rear_mm));
                        let p1 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, -rear_mm * 0.42));
                        if dist3(p0, p1) >= 0.6 {
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{pfx}_{psuf}", core_idx + 1),
                                od_mm: boot_od,
                                color_hex: Some("#111827"),
                                pts: vec![p0, p1],
                            });
                        }
                        let mk_d = (bh * 0.14).clamp(0.75, 1.35);
                        let mk_x = sgn * hp;
                        let mk_y = bh * 0.46;
                        let mk_0 = vec_add(
                            vec_add(vec_add(p_tip, vec_scale(x_ax, mk_x)), vec_scale(y_ax, mk_y)),
                            vec_scale(t_c, -rear_mm * 0.40),
                        );
                        let mk_1 = vec_add(mk_0, vec_scale(t_c, (rear_mm * 0.14).clamp(1.2, 2.2)));
                        planned_wires.push(PlannedCoreWire {
                            is_start,
                            is_terminal: true,
                            is_marker: false,
                            core_idx,
                            body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{pfx}_Pol{}", core_idx + 1, if sgn < 0.0 { "P" } else { "N" }),
                            od_mm: mk_d,
                            color_hex: Some(mark_hex),
                            pts: vec![mk_0, mk_1],
                        });
                    }
                    let body_back = -rear_mm * 0.48;
                    if gender == "male" {
                        // 수핀(Male / XT*-M): 노란 D형 본체와 플러시 정합되는 정확한 45° 마이터 6벽 외곽 슈라우드 + 내부 금색 수핀 2개
                        push_ext!(&format!("{pfx}_Body"), body_back, front_mm * 0.15, make_xt60_d(bw, bh), "#eab308");
                        let hw = bw * 0.50;
                        let hh = bh * 0.50;
                        let wt = (bh * 0.14).clamp(0.80, 1.55);
                        let ch = hh * 0.55;
                        let k = wt * std::f64::consts::SQRT_2 - wt; // 45° 챔퍼 법선 내측 오프셋 (슬리버/틈새 0.0mm)
                        let s0 = front_mm * 0.10;
                        let s1 = front_mm;
                        let o0 = [-hw, -hh];
                        let o1 = [hw - ch, -hh];
                        let o2 = [hw, -hh + ch];
                        let o3 = [hw, hh - ch];
                        let o4 = [hw - ch, hh];
                        let o5 = [-hw, hh];
                        let i0 = [-hw + wt, -hh + wt];
                        let i1 = [hw - ch - k, -hh + wt];
                        let i2 = [hw - wt, -hh + ch + k];
                        let i3 = [hw - wt, hh - ch - k];
                        let i4 = [hw - ch - k, hh - wt];
                        let i5 = [-hw + wt, hh - wt];
                        push_ext!(&format!("{pfx}_ShroudTop"), s0, s1, vec![i5, i4, o4, o5], "#eab308");
                        push_ext!(&format!("{pfx}_ShroudBot"), s0, s1, vec![o0, o1, i1, i0], "#eab308");
                        push_ext!(&format!("{pfx}_ShroudFlat"), s0, s1, vec![o0, i0, i5, o5], "#eab308");
                        push_ext!(&format!("{pfx}_ShroudChTop"), s0, s1, vec![i4, i3, o3, o4], "#eab308");
                        push_ext!(&format!("{pfx}_ShroudChMid"), s0, s1, vec![i2, o2, o3, i3], "#eab308");
                        push_ext!(&format!("{pfx}_ShroudChBot"), s0, s1, vec![o1, o2, i2, i1], "#eab308");
                        for (sgn, psuf) in [(-1.0_f64, "P"), (1.0_f64, "N")] {
                            let c_off = vec_scale(x_ax, sgn * hp);
                            let p0 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, front_mm * 0.10));
                            let p1 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, front_mm * 0.88));
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{pfx}_InPin{psuf}", core_idx + 1),
                                od_mm: bullet_d.min(bh * 0.44),
                                color_hex: Some("#f59e0b"),
                                pts: vec![p0, p1],
                            });
                        }
                    } else {
                        // 암소켓(Female / XT*-F, 기본 auto 포함): 노란 D형 본체 + 수 슈라우드 내벽 안에 간섭 없이 삽입되는 듀얼 배럴 노즈 + 금색 소켓 슬리브 + 어두운 내경 구멍
                        push_ext!(&format!("{pfx}_Body"), body_back, front_mm * 0.12, make_xt60_d(bw, bh), "#eab308");
                        let wt = (bh * 0.14).clamp(0.80, 1.55);
                        let nose_od = (bh - 2.0 * wt - 0.22).max(bullet_d + 0.8).min(pitch - 0.25);
                        for (sgn, nsuf, psuf) in [(-1.0_f64, "NoseP", "P"), (1.0_f64, "NoseN", "N")] {
                            let c_off = vec_scale(x_ax, sgn * hp);
                            let p0 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, front_mm * 0.05));
                            let p1 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, front_mm));
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{pfx}_{nsuf}", core_idx + 1),
                                od_mm: nose_od,
                                color_hex: Some("#eab308"),
                                pts: vec![p0, p1],
                            });
                            let g0 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, front_mm - 1.5));
                            let g1 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, front_mm + 0.08));
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{pfx}_Sock{psuf}", core_idx + 1),
                                od_mm: (bullet_d * 1.25).min(bh * 0.64),
                                color_hex: Some("#f59e0b"),
                                pts: vec![g0, g1],
                            });
                            let b0 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, front_mm - 1.0));
                            let b1 = vec_add(vec_add(p_tip, c_off), vec_scale(t_c, front_mm + 0.16));
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{pfx}_Bore{psuf}", core_idx + 1),
                                od_mm: (bullet_d * 0.82).min(bh * 0.44),
                                color_hex: Some("#111827"),
                                pts: vec![b0, b1],
                            });
                        }
                    }
                }
                "conn_dsub" => {
                    // D-Sub DE-9 / DA-15 / DB-25 실측 규격 (심수 자동 연동 + 2홀 귀 플랜지 + 잭스크류 + 중공 사다리꼴 쉘 + 2열 핀/소켓)
                    let (flange_w, hole_pitch, trap_w, top_n) = if n_cores <= 9 {
                        (30.81_f64, 24.99_f64, 16.90_f64, 5usize)
                    } else if n_cores <= 15 {
                        (39.20_f64, 33.32_f64, 25.25_f64, 8usize)
                    } else {
                        (53.05_f64, 47.04_f64, 38.95_f64, 13usize)
                    };
                    let flange_h = 12.50_f64;
                    let trap_h = 8.40_f64;
                    let shell_wt = 0.85_f64;
                    push_ext!("DSub_Hood", -18.0, -3.5, make_chamfer_rect(trap_w + 4.8, flange_h + 1.2, 2.0), "#1f2937");
                    push_ext_ex(
                        "DSub_Flange",
                        -3.5,
                        -1.3,
                        make_chamfer_rect(flange_w, flange_h, 1.5),
                        None,
                        vec![
                            HollowShape::Circle { center: [-hole_pitch * 0.5, 0.0], radius: 1.525 },
                            HollowShape::Circle { center: [hole_pitch * 0.5, 0.0], radius: 1.525 },
                        ],
                        Some([0.0, 0.0]),
                        "#9ca3af",
                    );
                    push_ext_ex(
                        "DSub_Shell",
                        -1.3,
                        5.5,
                        make_dsub_trap(trap_w, trap_h),
                        None,
                        vec![HollowShape::Poly(make_dsub_trap((trap_w - shell_wt * 2.0).max(6.0), (trap_h - shell_wt * 2.0).max(3.6)))],
                        Some([0.0, trap_h * 0.5 - shell_wt * 0.5]),
                        "#cbd5e1",
                    );
                    push_ext!("DSub_Face", -1.3, 0.6, make_dsub_trap((trap_w - shell_wt * 2.2).max(5.6), (trap_h - shell_wt * 2.2).max(3.2)), "#111827");
                    for (sgn, jsuf) in [(-1.0_f64, "JScrL"), (1.0_f64, "JScrR")] {
                        let off = vec_scale(x_ax, sgn * hole_pitch * 0.5);
                        planned_wires.push(PlannedCoreWire {
                            is_start,
                            is_terminal: true,
                            is_marker: false,
                            core_idx,
                            body_name: format!("Harness_R{run_id}_{end_tag}_C{}_DSub_{jsuf}", core_idx + 1),
                            od_mm: 3.1,
                            color_hex: Some("#94a3b8"),
                            pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, -1.3)), vec_add(vec_add(p_tip, off), vec_scale(t_c, 4.8))],
                        });
                    }
                    if !skip_pins {
                        let vis_cols = top_n.min(5);
                        let p_pitch = if vis_cols > 1 { ((trap_w - 5.2) / ((vis_cols - 1) as f64)).clamp(2.4, 3.2) } else { 2.77 };
                        let x0 = -0.5 * ((vis_cols - 1) as f64) * p_pitch;
                        let (s0, s1, col, suf) = if eff_gender == "female" {
                            (0.6, 1.5, "#334155", "Sock")
                        } else {
                            (0.6, 5.1, "#f59e0b", "Pin")
                        };
                        let mut idx = 0usize;
                        for c in 0..vis_cols {
                            idx += 1;
                            let off = vec_add(vec_scale(x_ax, x0 + (c as f64) * p_pitch), vec_scale(y_ax, 1.42));
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_DSub_{suf}{idx}", core_idx + 1),
                                od_mm: 1.0,
                                color_hex: Some(col),
                                pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, s0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, s1))],
                            });
                        }
                    }
                }
                "conn_anderson" => {
                    // Anderson Powerpole PP15/30/45 실측 규격: 단일 모듈 7.9×7.9mm, 길이 24.6mm, 적/흑 더브테일 결합
                    let mw = 7.9_f64;
                    let mh = 7.9_f64;
                    let mut p_red = make_rect(mw, mh, 0.0);
                    for p in &mut p_red { p[0] -= mw * 0.5 + 0.15; }
                    let mut p_blk = make_rect(mw, mh, 0.0);
                    for p in &mut p_blk { p[0] += mw * 0.5 + 0.15; }
                    push_ext!("And_Red", -15.6, 9.0, p_red, "#dc2626");
                    push_ext!("And_Blk", -15.6, 9.0, p_blk, "#1f2937");
                    push_ext!("And_Dove", -10.0, 5.5, make_rect(1.0, mh * 0.62, 0.0), "#374151");
                    push_ext!("And_CollarR", -16.8, -14.8, make_rect(mw * 0.78, mh * 0.78, 0.0), "#991b1b");
                    push_ext!("And_Tip", 7.8, 9.1, make_rect(mw * 1.72, mh * 0.56, 0.0), "#cbd5e1");
                }
                "conn_superseal" => {
                    // TE AMP Superseal 1.5 실측 규격 (2P 기준 폭 9.3mm~, 높이 15.3mm, 피치 6.0mm)
                    let cols = n_cores.clamp(2, 6);
                    let w = (cols as f64) * 6.0 - 2.7 + 4.8;
                    let h = 15.3_f64;
                    push_ext!("SS_Lock", -16.0, -10.5, make_stadium(w - 2.2, h - 3.0), "#ea580c");
                    push_ext!("SS_Body", -10.5, 4.5, make_stadium(w, h - 1.2), "#1f2937");
                    push_ext!("SS_Seal", 1.8, 5.2, make_stadium(w + 1.2, h), "#eab308");
                    push_ext!("SS_Latch", -3.0, 4.8, make_rect((w * 0.42).clamp(4.0, 9.0), 2.4, h * 0.5 + 0.5), "#374151");
                    push_ext!("SS_Face", 4.3, 5.5, make_stadium((w - 2.6).max(5.0), (h - 4.0).max(6.0)), "#111827");
                    if !skip_pins {
                        let (s0, s1, col, suf) = if eff_gender == "female" {
                            (4.5, 5.65, "#334155", "Sock")
                        } else {
                            (4.5, 7.2, "#f59e0b", "Pin")
                        };
                        let x0 = -0.5 * ((cols - 1) as f64) * 6.0;
                        for c in 0..cols {
                            let off = vec_scale(x_ax, x0 + (c as f64) * 6.0);
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_SS_{suf}{}", core_idx + 1, c + 1),
                                od_mm: 1.5,
                                color_hex: Some(col),
                                pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, s0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, s1))],
                            });
                        }
                    }
                }
                "conn_mil38999" => {
                    // MIL-DTL-38999 Series III — 암수 접점 정합 수정: male=너링 플러그+돌출 수핀, female=사각 플랜지+암소켓!
                    let shell_od = (d * 2.4).max(16.0).clamp(16.0, 38.0);
                    push_cyl("M38999_Boot", -22.0, -12.5, (d + 4.2).max(8.2), "#1f2937", planned_wires);
                    push_cyl("M38999_EMI", -13.0, -7.5, (shell_od * 0.72).max(11.5), "#94a3b8", planned_wires);
                    push_cyl("M38999_Shell", -8.0, 1.5, shell_od * 0.88, "#3f4f3c", planned_wires);
                    if eff_gender == "female" {
                        push_ext!("M38999_Flange", 0.5, 3.3, make_bayonet_flange(shell_od * 1.18), "#364133");
                        push_cyl("M38999_Skirt", 3.0, 8.6, shell_od * 0.84, "#475544", planned_wires);
                        push_cyl("M38999_Face", 8.2, 9.0, shell_od * 0.68, "#111827", planned_wires);
                    } else {
                        push_ext!("M38999_Knurl", 1.0, 7.8, make_knurled_ring(shell_od * 0.56, shell_od * 0.49, 12), "#2f3b2c");
                        push_cyl("M38999_Face", 7.4, 9.0, shell_od * 0.76, "#111827", planned_wires);
                    }
                    let pin_r = (shell_od * 0.19).clamp(2.2, 5.2);
                    let pin_od = (shell_od * 0.085).clamp(1.0, 2.2);
                    if !skip_pins {
                        for k in 0..3 {
                            let ang = (k as f64) * std::f64::consts::TAU / 3.0 - std::f64::consts::FRAC_PI_2;
                            let off = vec_add(vec_scale(x_ax, pin_r * ang.cos()), vec_scale(y_ax, pin_r * ang.sin()));
                            let (s0, s1, col, suf, od_k) = if eff_gender == "female" {
                                (8.3, 9.2, "#334155", "Sock", pin_od * 1.05)
                            } else {
                                (8.4, 11.4, "#f59e0b", "Pin", pin_od)
                            };
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_M38999_{suf}{}", core_idx + 1, k + 1),
                                od_mm: od_k,
                                color_hex: Some(col),
                                pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, s0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, s1))],
                            });
                        }
                    }
                }
                "conn_mil26482" => {
                    // MIL-DTL-26482 Series II — 암수 접점 정합 수정: male=로킹링+수핀, female=사각 플랜지+암소켓!
                    let shell_od = (d * 2.1).max(14.0).clamp(14.0, 32.0);
                    push_cyl("M26482_Boot", -19.0, -10.5, (d + 3.8).max(7.2), "#1f2937", planned_wires);
                    push_cyl("M26482_Shell", -11.0, 1.5, shell_od * 0.82, "#475544", planned_wires);
                    if eff_gender == "female" {
                        push_ext!("M26482_Flange", 0.8, 3.6, make_bayonet_flange(shell_od * 1.22), "#364133");
                        push_cyl("M26482_Skirt", 3.3, 7.2, shell_od * 0.78, "#475544", planned_wires);
                        push_cyl("M26482_Face", 6.8, 7.5, shell_od * 0.62, "#111827", planned_wires);
                    } else {
                        push_ext!("M26482_Lock", 1.2, 6.8, make_knurled_ring(shell_od * 0.48, shell_od * 0.42, 8), "#2c3529");
                        push_cyl("M26482_Face", 6.5, 7.5, shell_od * 0.70, "#111827", planned_wires);
                    }
                    let pin_r = (shell_od * 0.18).clamp(2.0, 4.4);
                    let pin_od = (shell_od * 0.085).clamp(0.95, 2.0);
                    if !skip_pins {
                        for k in 0..3 {
                            let ang = (k as f64) * std::f64::consts::TAU / 3.0 - std::f64::consts::FRAC_PI_2;
                            let off = vec_add(vec_scale(x_ax, pin_r * ang.cos()), vec_scale(y_ax, pin_r * ang.sin()));
                            let (s0, s1, col, suf) = if eff_gender == "female" {
                                (6.8, 7.7, "#334155", "Sock")
                            } else {
                                (6.9, 9.6, "#f59e0b", "Pin")
                            };
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_M26482_{suf}{}", core_idx + 1, k + 1),
                                od_mm: pin_od,
                                color_hex: Some(col),
                                pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, s0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, s1))],
                            });
                        }
                    }
                }
                "conn_mil5015" => {
                    // MIL-DTL-5015 — 암수 접점 정합 수정: male=대형 너링 너트+수핀, female=사각 플랜지+암소켓!
                    let shell_od = (d * 2.8).max(19.0).clamp(19.0, 44.0);
                    push_cyl("M5015_Boot", -24.0, -14.0, (d + 5.0).max(9.5), "#1f2937", planned_wires);
                    push_cyl("M5015_Gland", -14.5, -8.0, shell_od * 0.68, "#64748b", planned_wires);
                    push_cyl("M5015_Shell", -8.5, 2.0, shell_od * 0.86, "#334135", planned_wires);
                    if eff_gender == "female" {
                        push_ext!("M5015_Flange", 1.2, 4.4, make_bayonet_flange(shell_od * 1.20), "#2c3529");
                        push_cyl("M5015_Skirt", 4.0, 10.0, shell_od * 0.82, "#3f4f3c", planned_wires);
                        push_cyl("M5015_Face", 9.6, 10.5, shell_od * 0.68, "#111827", planned_wires);
                    } else {
                        push_ext!("M5015_Nut", 1.8, 9.5, make_knurled_ring(shell_od * 0.58, shell_od * 0.50, 14), "#242e25");
                        push_cyl("M5015_Face", 9.0, 10.5, shell_od * 0.78, "#111827", planned_wires);
                    }
                    let pin_r = (shell_od * 0.21).clamp(2.8, 6.2);
                    let pin_od = (shell_od * 0.085).clamp(1.15, 2.6);
                    if !skip_pins {
                        for k in 0..4 {
                            let ang = (k as f64) * std::f64::consts::FRAC_PI_2 + std::f64::consts::FRAC_PI_4;
                            let off = vec_add(vec_scale(x_ax, pin_r * ang.cos()), vec_scale(y_ax, pin_r * ang.sin()));
                            let (s0, s1, col, suf) = if eff_gender == "female" {
                                (9.6, 10.7, "#334155", "Sock")
                            } else {
                                (9.8, 13.0, "#f59e0b", "Pin")
                            };
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_M5015_{suf}{}", core_idx + 1, k + 1),
                                od_mm: pin_od,
                                color_hex: Some(col),
                                pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, s0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, s1))],
                            });
                        }
                    }
                }
                "conn_microd" => {
                    // MIL-DTL-83513 (Micro-D) 9/15/25P 실측 규격 + 암수 접점 정합 수정(male=수핀, female=암소켓)!
                    let (w, fl_w, hole_p) = if n_cores <= 9 {
                        (14.35_f64, 24.50_f64, 19.6_f64)
                    } else if n_cores <= 15 {
                        (18.16_f64, 28.40_f64, 23.4_f64)
                    } else {
                        (24.51_f64, 34.70_f64, 29.7_f64)
                    };
                    let h = 8.46_f64;
                    push_ext!("MicroD_Hood", -16.0, -3.5, make_chamfer_rect(w * 0.96, h * 0.96, 1.2), "#1f2937");
                    push_ext!("MicroD_Flange", -3.5, -1.0, make_rect(fl_w, h * 1.12, 0.0), "#94a3b8");
                    push_ext!("MicroD_Shell", -1.0, 5.5, make_dsub_trap(w, h * 0.88), "#cbd5e1");
                    push_ext!("MicroD_Face", 4.6, 5.6, make_dsub_trap(w * 0.82, h * 0.66), "#111827");
                    for (sgn, jsuf) in [(-1.0_f64, "JScrL"), (1.0_f64, "JScrR")] {
                        let off = vec_scale(x_ax, sgn * hole_p * 0.5);
                        planned_wires.push(PlannedCoreWire {
                            is_start,
                            is_terminal: true,
                            is_marker: false,
                            core_idx,
                            body_name: format!("Harness_R{run_id}_{end_tag}_C{}_MicroD_{jsuf}", core_idx + 1),
                            od_mm: 2.3,
                            color_hex: Some("#94a3b8"),
                            pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, -1.0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, 6.2))],
                        });
                    }
                    let pin_od = 0.95_f64;
                    if !skip_pins {
                        for (idx, sgn) in [-1.0_f64, 0.0_f64, 1.0_f64].into_iter().enumerate() {
                            let off = vec_scale(x_ax, sgn * w * 0.22);
                            let (s0, s1, col, suf) = if eff_gender == "female" {
                                (4.8, 5.75, "#334155", "Sock")
                            } else {
                                (4.8, 6.8, "#f59e0b", "Pin")
                            };
                            planned_wires.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_MicroD_{suf}{}", core_idx + 1, idx + 1),
                                od_mm: pin_od,
                                color_hex: Some(col),
                                pts: vec![vec_add(vec_add(p_tip, off), vec_scale(t_c, s0)), vec_add(vec_add(p_tip, off), vec_scale(t_c, s1))],
                            });
                        }
                    }
                }
                _ => {}
            }
            // v1.16.0: XT30/60/90과 MIL-DTL 4종은 실물 쉘/플랜지/핀·소켓 형상으로 암수를 구분하므로
            // 인위적인 주황/청색 띠를 붙이지 않고, 일반 커넥터만 식별 띠를 추가합니다.
            if false && !crate::specs::is_builtin_connector_finish(finish) {
                let gender = active_conn_gender(is_start);
                let (front_mm, rear_mm) = crate::specs::builtin_connector_profile_mm(finish);
                if gender == "male" {
                    let bw = (d + 11.0).max(15.2);
                    let bh = (d + 6.8).max(9.8);
                    let b_lo = (-rear_mm + 2.5).min(-2.5);
                    let b_hi = (b_lo + 3.0).min(front_mm - 1.0);
                    push_ext!(
                        "MaleBand",
                        b_lo,
                        b_hi,
                        make_chamfer_rect(bw, bh, 1.4),
                        "#f97316",
                    );
                    let pin_od = (d * 0.42).clamp(1.2, 2.8);
                    let pin_off = (d * 0.65).clamp(1.8, 3.6);
                    for (idx, sgn) in [-1.0_f64, 1.0_f64].into_iter().enumerate() {
                        let base = vec_add(vec_add(p_tip, vec_scale(t_c, front_mm - 0.5)), vec_scale(x_ax, sgn * pin_off));
                        let tip = vec_add(base, vec_scale(t_c, 3.2));
                        planned_wires.push(PlannedCoreWire {
                            is_start,
                            is_terminal: true,
                            is_marker: false,
                            core_idx,
                            body_name: format!("Harness_R{run_id}_{end_tag}_C{}_MalePin{}", core_idx + 1, idx + 1),
                            od_mm: pin_od,
                            color_hex: Some("#f59e0b"),
                            pts: vec![base, tip],
                        });
                    }
                } else if gender == "female" {
                    let cw = (d + 15.5).max(20.5);
                    let ch = (d + 10.5).max(14.5);
                    let c_lo = (-rear_mm * 0.55).min(-3.0);
                    let c_hi = (c_lo + 3.6).min(front_mm - 0.8);
                    push_ext!(
                        "FemCollar",
                        c_lo,
                        c_hi,
                        make_chamfer_rect(cw, ch, 1.8),
                        "#3b82f6",
                    );
                    let sw = (d + 10.5).max(14.0);
                    let sh = (d + 6.5).max(9.5);
                    push_ext!(
                        "FemShroud",
                        front_mm - 0.6,
                        front_mm + 2.6,
                        make_chamfer_rect(sw, sh, 1.4),
                        "#374151",
                    );
                }
            }
        }
        _ => {}
    }
}

fn execute_planned_lugs(
    planned_lugs: &[PlannedLugPlate],
    terminal_bodies: &mut Vec<String>,
    extra_sketches: &mut Vec<Value>,
    created_features: &mut Vec<u64>,
    term_color_buckets: &mut BTreeMap<&'static str, Vec<String>>,
) -> Result<(), PluginError> {
    for lug in planned_lugs {
        let sk_res = run_cmd(
            "sketch.create",
            json!({
                "plane": {
                    "origin": lug.origin,
                    "x_dir": lug.x_dir,
                    "y_dir": lug.y_dir
                },
                "name": lug.sketch_name
            }),
        )?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(lug.sketch_name));
        let ro = lug.outer_r;
        let ri = lug.hole_r.min(ro * 0.78);
        let x_neck = -(ro + lug.neck_len);
        let wn = lug.neck_half_w;
        let mut draw_color: &'static str = JOR_METAL_COLOR_HEX;
        let mut custom_seed: Option<[f64; 2]> = None;
        let draw_res = (|| -> Result<(), PluginError> {
            if let Some((orad, chex)) = lug.outer_circle {
                draw_color = chex;
                run_cmd("sketch.circle.center", json!({ "center": [0.0, 0.0], "radius": orad }))?;
                for hole in &lug.hollow_holes {
                    match hole {
                        HollowShape::Poly(hpts) => {
                            let hv: Vec<Value> = hpts.iter().map(|p| json!([p[0], p[1]])).collect();
                            run_cmd("sketch.line", json!({ "points": hv, "closed": true }))?;
                        }
                        HollowShape::Circle { center, radius } => {
                            run_cmd("sketch.circle.center", json!({ "center": center, "radius": radius }))?;
                        }
                    }
                }
                custom_seed = lug.seed_override.or(Some([orad * 0.75, 0.0]));
            } else if let Some((ref cpts, chex)) = lug.custom_poly {
                draw_color = chex;
                let pts_v: Vec<Value> = cpts.iter().map(|p| json!([p[0], p[1]])).collect();
                run_cmd("sketch.line", json!({ "points": pts_v, "closed": true }))?;
                for hole in &lug.hollow_holes {
                    match hole {
                        HollowShape::Poly(hpts) => {
                            let hv: Vec<Value> = hpts.iter().map(|p| json!([p[0], p[1]])).collect();
                            run_cmd("sketch.line", json!({ "points": hv, "closed": true }))?;
                        }
                        HollowShape::Circle { center, radius } => {
                            run_cmd("sketch.circle.center", json!({ "center": center, "radius": radius }))?;
                        }
                    }
                }
                if let Some(ov) = lug.seed_override {
                    custom_seed = Some(ov);
                } else if !cpts.is_empty() {
                    let cx: f64 = cpts.iter().map(|p| p[0]).sum::<f64>() / (cpts.len() as f64);
                    let cy: f64 = cpts.iter().map(|p| p[1]).sum::<f64>() / (cpts.len() as f64);
                    custom_seed = Some([cx, cy]);
                }
            } else if lug.is_fork {
                // v1.26.0: 실물 전오 JOY 프레스 Y단자 윤곽 — 테이퍼 어깨 곡선 + 반원 포크 팁(2곳) + 반원 U자 볼트 홈
                let front_x = ro * 1.08;
                let tip_r = (0.5 * (ro - ri)).max(0.25);
                let tip_cx = (front_x - tip_r).max(ri * 0.15);
                let mut poly: Vec<Value> = Vec::with_capacity(36);
                let qbez = |p0: [f64; 2], p1: [f64; 2], p2: [f64; 2], t: f64| -> [f64; 2] {
                    let u = 1.0 - t;
                    [
                        u * u * p0[0] + 2.0 * u * t * p1[0] + t * t * p2[0],
                        u * u * p0[1] + 2.0 * u * t * p1[1] + t * t * p2[1],
                    ]
                };
                // 1) 목 후단 하부 → 하단 어깨 곡선 → 하단 외곽 직선
                let b0 = [x_neck, -wn];
                let b1 = [-ro * 0.55, -ro * 0.90];
                let b2 = [-ro * 0.10, -ro];
                for k in 0..=4 {
                    let p = qbez(b0, b1, b2, (k as f64) / 4.0);
                    poly.push(json!(p));
                }
                // 2) 하단 포크 팁 반원 라운드 (-90° → +90°)
                let bot_cy = -ro + tip_r;
                for k in 0..=6 {
                    let a = (-90.0 + 180.0 * (k as f64) / 6.0).to_radians();
                    poly.push(json!([tip_cx + tip_r * a.cos(), bot_cy + tip_r * a.sin()]));
                }
                // 3) 반원 U자 안쪽 볼트 홈 (-90° → -270° 시계 방향: 뒤로 돌아 올라감)
                for k in 0..=8 {
                    let a = (-90.0 - 180.0 * (k as f64) / 8.0).to_radians();
                    poly.push(json!([ri * a.cos(), ri * a.sin()]));
                }
                // 4) 상단 포크 팁 반원 라운드 (-90° → +90°)
                let top_cy = ro - tip_r;
                for k in 0..=6 {
                    let a = (-90.0 + 180.0 * (k as f64) / 6.0).to_radians();
                    poly.push(json!([tip_cx + tip_r * a.cos(), top_cy + tip_r * a.sin()]));
                }
                // 5) 상단 어깨 곡선 → 목 후단 상부
                let t0 = [-ro * 0.10, ro];
                let t1 = [-ro * 0.55, ro * 0.90];
                let t2 = [x_neck, wn];
                for k in 0..=4 {
                    let p = qbez(t0, t1, t2, (k as f64) / 4.0);
                    poly.push(json!(p));
                }
                run_cmd("sketch.line", json!({ "points": poly, "closed": true }))?;
            } else {
                // 실물 전오 JOR 일체형 키홀/팜 윤곽: 원형 링 외곽(-115°..+115° 20분할 원호) + 테이퍼 평탄 목(Neck)
                let arc_steps = 20usize;
                let a_lo = -115.0_f64.to_radians();
                let a_hi = 115.0_f64.to_radians();
                let mut poly: Vec<Value> = Vec::with_capacity(arc_steps + 4);
                for k in 0..=arc_steps {
                    let ang = a_lo + (a_hi - a_lo) * (k as f64) / (arc_steps as f64);
                    poly.push(json!([ro * ang.cos(), ro * ang.sin()]));
                }
                poly.push(json!([x_neck, wn]));
                poly.push(json!([x_neck, -wn]));
                run_cmd("sketch.line", json!({ "points": poly, "closed": true }))?;
                run_cmd("sketch.circle.center", json!({ "center": [0.0, 0.0], "radius": ri }))?;
            }
            Ok(())
        })();
        let fin_res = run_cmd("sketch.finish", json!({}));
        draw_res?;
        let fin_val = fin_res?;
        if sk_ref.is_string() {
            if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                sk_ref = id;
            }
        }
        if let Some(sid) = sk_ref.as_u64() {
            created_features.push(sid);
        }
        extra_sketches.push(sk_ref.clone());

        let seed_pt = if let Some(cs) = custom_seed {
            cs
        } else if lug.is_fork {
            [0.5 * (x_neck - ri * 0.90), 0.0]
        } else {
            [0.5 * (ri + ro), 0.0]
        };
        // 바닥면 Flush 정렬 상태에서 +n_lug 방향으로 단판 두께(t)만큼 단방향 압출
        let ext_res = run_cmd(
            "solid.extrude",
            json!({
                "sketch": sk_ref,
                "profiles": [{ "point": seed_pt }],
                "exact_regions": true,
                "distance": mm_expr(lug.thickness.max(0.5)),
                "direction": "positive",
                "operation": "new",
                "body_name": lug.body_name,
                "name": lug.body_name
            }),
        )?;
        if let Some(fid) = ext_res.get("feature").and_then(|v| v.as_u64()) {
            created_features.push(fid);
        }
        let actual = ext_res
            .get("created_bodies")
            .and_then(|v| v.as_array())
            .and_then(|a| a.first())
            .and_then(|v| v.as_str())
            .unwrap_or(&lug.body_name)
            .to_string();
        terminal_bodies.push(actual.clone());
        term_color_buckets
            .entry(draw_color)
            .or_default()
            .push(actual);
    }
    Ok(())
}

/// 비탈피(`strip_jacket == false`) 단심/다심 케이블의 시작점·끝점에 전오 JOR 링단자·JOP/JOV 핀단자·JOY Y-단자·페룰을 자동 부착합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_direct_end_terminals(
    samples: &[[f64; 3]],
    cum_s: &[f64],
    frames: &[([f64; 3], [f64; 3], [f64; 3])],
    run_id: u64,
    single_core_od_mm: f64,
    assign_colors: bool,
    opts: TerminalOptions<'_>,
) -> Result<StrippedCoresOutput, PluginError> {
    let total_len = cum_s.last().copied().unwrap_or(0.0);
    let mut planned: Vec<PlannedCoreWire> = Vec::new();
    let mut planned_lugs: Vec<PlannedLugPlate> = Vec::new();

    if total_len >= 5.0 && opts.any_enabled() {
        let s_fin = opts.start_finish;
        let e_fin = opts.effective_end();

        let mut add_for_end = |is_start: bool, end_tag: &str, fin: &str| {
            if fin.is_empty() || fin == "none" {
                return;
            }
            let s_pos = if is_start { 0.0 } else { total_len };
            let (p_tip, t_raw, _, _) = eval_curve_frame(samples, cum_s, frames, s_pos);
            let t_out = if is_start { vec_scale(t_raw, -1.0) } else { t_raw };
            if matches!(fin, "ring_terminal" | "fork_terminal" | "pin_terminal")
                || crate::specs::is_builtin_connector_finish(fin)
            {
                plan_jeono_terminal_at_tip(
                    fin,
                    is_start,
                    end_tag,
                    0,
                    run_id,
                    p_tip,
                    t_out,
                    single_core_od_mm,
                    opts,
                    &mut planned,
                    &mut planned_lugs,
                );
            } else if let Some((ttag, tod, hex, _)) = terminal_finish_spec(fin, single_core_od_mm) {
                let face_nrm = if is_start { opts.start_face_normal } else { opts.end_face_normal };
                let forced_exit = if is_start { opts.start_exit_dir } else { opts.end_exit_dir };
                let t_term = resolve_terminal_axis(fin, t_out, face_nrm, forced_exit);
                let tlen = opts.length_mm.clamp(2.0, 50.0).min(total_len * 0.35);
                let p_back = vec_sub(p_tip, vec_scale(t_term, tlen));
                if dist3(p_back, p_tip) >= 0.8 {
                    planned.push(PlannedCoreWire {
                        is_start,
                        is_terminal: true,
                        is_marker: false,
                        core_idx: 0,
                        body_name: format!("Harness_R{run_id}_{end_tag}_C1_{ttag}"),
                        od_mm: tod,
                        color_hex: Some(hex),
                        pts: vec![p_back, p_tip],
                    });
                }
            }
        };

        add_for_end(true, "S", s_fin);
        add_for_end(false, "E", e_fin);
    }

    let mut terminal_bodies: Vec<String> = Vec::new();
    let mut cores_sketch: Option<Value> = None;
    let mut extra_sketches: Vec<Value> = Vec::new();
    let mut created_features: Vec<u64> = Vec::new();
    let mut term_color_buckets: BTreeMap<&'static str, Vec<String>> = BTreeMap::new();

    if !planned.is_empty() {
        let sk_name = format!("Harness3D_R{run_id}_TermsSk");
        let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let draw_res = (|| -> Result<Vec<(usize, Vec<String>)>, PluginError> {
            let mut cmap = Vec::with_capacity(planned.len());
            for (idx, item) in planned.iter().enumerate() {
                let p0 = item.pts[0];
                let p1 = *item.pts.last().unwrap();
                let res = run_cmd(
                    "sketch.line3d",
                    json!({ "points": [[p0[0], p0[1], p0[2]], [p1[0], p1[1], p1[2]]] }),
                )?;
                let curves = extract_created_curves_3d(&res);
                if !curves.is_empty() {
                    cmap.push((idx, curves));
                }
            }
            Ok(cmap)
        })();
        let fin_res = run_cmd("sketch.finish", json!({}));
        let curve_map = draw_res?;
        let fin_val = fin_res?;
        if sk_ref.is_string() {
            if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                sk_ref = id;
            }
        }
        if let Some(sid) = sk_ref.as_u64() {
            created_features.push(sid);
        }
        cores_sketch = Some(sk_ref.clone());

        for (idx, curves) in curve_map {
            let item = &planned[idx];
            let pipe_res = run_cmd(
                "solid.pipe",
                json!({
                    "path_sketch": sk_ref,
                    "path": curves,
                    "diameter": mm_expr(item.od_mm),
                    "operation": "new",
                    "name": format!("{} Pipe", item.body_name),
                    "body_name": item.body_name
                }),
            )?;
            if let Some(fid) = pipe_res.get("feature").and_then(|v| v.as_u64()) {
                created_features.push(fid);
            }
            let actual = pipe_res
                .get("created_bodies")
                .and_then(|v| v.as_array())
                .and_then(|a| a.first())
                .and_then(|v| v.as_str())
                .unwrap_or(&item.body_name)
                .to_string();
            terminal_bodies.push(actual.clone());
            if let Some(hex) = item.color_hex {
                term_color_buckets.entry(hex).or_default().push(actual);
            }
        }
    }

    if !planned_lugs.is_empty() {
        execute_planned_lugs(
            &planned_lugs,
            &mut terminal_bodies,
            &mut extra_sketches,
            &mut created_features,
            &mut term_color_buckets,
        )?;
    }

    if assign_colors {
        for (hex, bodies) in term_color_buckets {
            if !bodies.is_empty() {
                let _ = run_cmd("appearance.assign", json!({ "bodies": bodies, "color": hex }));
            }
        }
    }

    Ok(StrippedCoresOutput {
        start_core_bodies: Vec::new(),
        end_core_bodies: Vec::new(),
        terminal_bodies,
        marker_sleeve_bodies: Vec::new(),
        cores_sketch,
        extra_sketches,
        created_features,
    })
}

/// 탈피된 구간(시작단·끝단 또는 외피 없음 시 전구간)의 모든 심선, 끝단 단자/페룰/전오 JOR·JOP·JOY, 양단 마커 슬리브를
/// 공용 3D 스케치(`CoresSk`) + 2D 러그 압출로 자동 모델링합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_stripped_cores_and_colors(
    samples: &[[f64; 3]],
    cum_s: &[f64],
    frames: &[([f64; 3], [f64; 3], [f64; 3])],
    run_id: u64,
    wire_count: u32,
    single_core_od_mm: f64,
    jacket_od_mm: f64,
    strip_start_mm: f64,
    strip_end_mm: f64,
    strip_spread_mm: f64,
    assign_colors: bool,
    jacket_body: Option<&str>,
    term_opts: TerminalOptions<'_>,
    add_marker_sleeves: bool,
) -> Result<StrippedCoresOutput, PluginError> {
    let total_len = cum_s.last().copied().unwrap_or(0.0);
    set_active_core_count(wire_count.max(1) as usize);
    let has_jacket = jacket_body.is_some();
    let visual_cores = (wire_count.max(1) as usize).min(MAX_VISUAL_CORES);
    if (wire_count as usize) > MAX_VISUAL_CORES {
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Strip] 내부 심수 {wire_count}심 중 대표 {MAX_VISUAL_CORES}심을 탈피 구간에 모델링합니다 (외피 외경은 {wire_count}심 기준 적용)."
            ),
        );
    }

    let offsets = pack_core_offsets(visual_cores, single_core_od_mm, 0.5 * jacket_od_mm);
    let mut planned: Vec<PlannedCoreWire> = Vec::new();
    let mut control_spline_indices: std::collections::HashSet<usize> = std::collections::HashSet::new();
    let mut planned_lugs: Vec<PlannedLugPlate> = Vec::new();
    let min_pt_gap = (single_core_od_mm * 0.35).max(0.35);

    if has_jacket {
        let s_start = strip_start_mm.max(0.0);
        let s_end = strip_end_mm.max(0.0);
        let jacket_len = (total_len - s_start - s_end).max(0.0);
        let overlap = 1.5_f64.min(jacket_len * 0.25);

        let mut plan_end = |is_start: bool,
                            end_tag: &str,
                            end_finish: &str,
                            s_mouth: f64,
                            s_boundary: f64,
                            s_tip: f64,
                            strip_len: f64| {
            let core_targets = if is_start {
                term_opts.start_core_targets
            } else {
                term_opts.end_core_targets
            };
            let end_has_face = if is_start {
                term_opts.start_face_normal.is_some()
            } else {
                term_opts.end_face_normal.is_some()
            };
            let use_common_crimp = term_opts.is_common_crimp()
                && visual_cores > 1
                && core_targets.is_empty()
                && !end_finish.is_empty()
                && end_finish != "none"
                && !crate::specs::is_vg95234_finish(end_finish);

            // (A) 2심 이상 공압착(1단자 합동): 탈피된 여러 심선이 하나의 대형 단자 배럴 입구로 매끄럽게 수렴
            if use_common_crimp {
                let comb_area = term_opts.area_sq * (wire_count.max(1) as f64);
                let comb_od = jacket_od_mm.max(single_core_od_mm * 1.45);
                let is_jeono_lug = matches!(end_finish, "ring_terminal" | "fork_terminal" | "pin_terminal")
                    || crate::specs::is_builtin_connector_finish(end_finish);
                let cyl_spec = terminal_finish_spec(end_finish, comb_od);
                let u_insul_end = if is_jeono_lug {
                    let trim_mm = terminal_cable_trim_mm(
                        end_finish,
                        comb_area,
                        comb_od,
                        term_opts.bolt_size,
                        if end_has_face { "bolt_center" } else { term_opts.anchor },
                    );
                    if trim_mm <= 0.1 {
                        1.0
                    } else {
                        (1.0 - trim_mm / strip_len.max(1.0)).clamp(0.18, 0.90)
                    }
                } else if let Some((_, _, _, true)) = cyl_spec {
                    let tlen = term_opts.length_mm.clamp(2.0, 50.0).min(strip_len * 0.65);
                    (1.0 - tlen / strip_len.max(1.0)).clamp(0.25, 0.90)
                } else {
                    1.0
                };

                let steps_out = 3usize;
                for (ci, &[ox, oy]) in offsets.iter().enumerate() {
                    let mut raw_pts: Vec<[f64; 3]> = Vec::with_capacity(steps_out + 2);
                    if (s_mouth - s_boundary).abs() > 0.2 {
                        let (pm, _, um, vm) = eval_curve_frame(samples, cum_s, frames, s_mouth);
                        raw_pts.push(vec_add(pm, vec_add(vec_scale(um, ox), vec_scale(vm, oy))));
                    }
                    for k in 0..=steps_out {
                        let t = (k as f64) / (steps_out as f64);
                        let u = u_insul_end * t;
                        let s = s_boundary + (s_tip - s_boundary) * u;
                        let shrink = 1.0 - 0.72 * (3.0 * t * t - 2.0 * t * t * t);
                        let (pc, _, uc, vc) = eval_curve_frame(samples, cum_s, frames, s);
                        raw_pts.push(vec_add(
                            pc,
                            vec_add(vec_scale(uc, ox * shrink), vec_scale(vc, oy * shrink)),
                        ));
                    }
                    let clean_pts = sanitize_core_curve_pts(
                        &dedup_preserve_endpoints(&raw_pts, min_pt_gap),
                        single_core_od_mm,
                    );
                    if clean_pts.len() < 2 {
                        continue;
                    }
                    let (color_tag, _) = active_core_color(ci);
                    planned.push(PlannedCoreWire {
                        is_start,
                        is_terminal: false,
                        is_marker: false,
                        core_idx: ci,
                        body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{color_tag}", ci + 1),
                        od_mm: single_core_od_mm,
                        color_hex: None,
                        pts: clean_pts,
                    });
                }

                // 공용 단자 1개를 중심선 끝점에 정확히 배치
                let (p_tip, t_raw, _, _) = eval_curve_frame(samples, cum_s, frames, s_tip);
                let t_out = if is_start { vec_scale(t_raw, -1.0) } else { t_raw };
                let mut comb_opts = term_opts;
                comb_opts.area_sq = comb_area;
                if is_jeono_lug {
                    plan_jeono_terminal_at_tip(
                        end_finish,
                        is_start,
                        end_tag,
                        0,
                        run_id,
                        p_tip,
                        t_out,
                        comb_od,
                        comb_opts,
                        &mut planned,
                        &mut planned_lugs,
                    );
                } else if let Some((ttag, tod, hex, _)) = cyl_spec {
                    let tlen = term_opts.length_mm.clamp(2.0, 50.0).min(strip_len * 0.65);
                    let p_back = vec_sub(p_tip, vec_scale(t_out, tlen));
                    if dist3(p_back, p_tip) >= 0.8 {
                        planned.push(PlannedCoreWire {
                            is_start,
                            is_terminal: true,
                            is_marker: false,
                            core_idx: 0,
                            body_name: format!("Harness_R{run_id}_{end_tag}_C1_{ttag}"),
                            od_mm: tod,
                            color_hex: Some(hex),
                            pts: vec![p_back, p_tip],
                        });
                    }
                }
                return;
            }

            let eff_spread = if visual_cores > 1 {
                strip_spread_mm.max(0.0).min(strip_len * 0.45)
            } else {
                0.0
            };

            let (p_bnd, t_raw_bnd, u_bnd, v_bnd) = eval_curve_frame(samples, cum_s, frames, s_boundary);
            let t_out_bnd = if is_start { vec_scale(t_raw_bnd, -1.0) } else { t_raw_bnd };

            for (ci, &[ox, oy]) in offsets.iter().enumerate() {
                let core_fin = term_opts.finish_for_core(is_start, ci);
                let is_jeono_lug = matches!(core_fin, "ring_terminal" | "fork_terminal" | "pin_terminal")
                    || crate::specs::is_builtin_connector_finish(core_fin);
                let cyl_spec = terminal_finish_spec(core_fin, single_core_od_mm);
                let (color_tag, _) = active_core_color(ci);

                // (B) 심선 ci에 개별 목표 위치(Fan-out Target)가 지정된 경우:
                // 외피 입구에서 해당 심선만의 목표 구멍/장착면으로 부드럽게 분기하고 개별 단자를 정밀 체결
                if let Some(tgt) = core_targets.get(ci) {
                    let p_start_m = vec_add(p_bnd, vec_add(vec_scale(u_bnd, ox), vec_scale(v_bnd, oy)));
                    let nf_opt = tgt.face_normal.and_then(vec_norm);
                    let to_mouth = vec_sub(p_start_m, tgt.mount_pt);
                    let (p_tip, p_wire_end, lead_dist, exit_dir) = match core_fin {
                        "ring_terminal" | "fork_terminal" => {
                            let is_fork = core_fin == "fork_terminal";
                            let spec = resolve_jor_ring_spec(term_opts.area_sq, single_core_od_mm, term_opts.bolt_size, is_fork);
                            let lead = terminal_end_lead_spec(
                                core_fin,
                                term_opts.area_sq,
                                single_core_od_mm,
                                term_opts.bolt_size,
                                if nf_opt.is_some() { "bolt_center" } else { term_opts.anchor },
                                term_opts.length_mm,
                            );
                            let trim = lead.trim_mm;
                            let straight_d = ((lead.straight_end_mm - trim).max(6.0) / 0.62).clamp(8.0, 26.0);
                            if let Some(nf) = nf_opt {
                                let proj = vec_sub(to_mouth, vec_scale(nf, vec_dot(to_mouth, nf)));
                                let ref_v = if nf[2].abs() < 0.85 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
                                let fallback_u = vec_norm(vec_cross(ref_v, nf)).unwrap_or([1.0, 0.0, 0.0]);
                                let ed = vec_norm(proj).unwrap_or(fallback_u);
                                let tip = vec_add(tgt.mount_pt, vec_scale(nf, spec.barrel_od_mm * 0.5));
                                let w_end = vec_add(tip, vec_scale(ed, trim));
                                (tip, w_end, straight_d, ed)
                            } else {
                                let ed = vec_norm(to_mouth).unwrap_or(vec_scale(t_out_bnd, -1.0));
                                let tip = tgt.mount_pt;
                                let w_end = vec_add(tip, vec_scale(ed, trim));
                                (tip, w_end, straight_d, ed)
                            }
                        }
                        "pin_terminal" => {
                            let spec = resolve_jop_pin_spec(term_opts.area_sq, single_core_od_mm);
                            let ed = nf_opt
                                .or_else(|| vec_norm(to_mouth))
                                .unwrap_or([0.0, 0.0, 1.0]);
                            let tip = vec_sub(tgt.mount_pt, vec_scale(ed, spec.pin_len_f_mm));
                            let w_end = vec_add(tgt.mount_pt, vec_scale(ed, spec.collar_len_e_mm * 0.35));
                            let straight_d = ((spec.collar_len_e_mm * 0.65 + 8.0) / 0.62).clamp(8.0, 24.0);
                            (tip, w_end, straight_d, ed)
                        }
                        "ferrule" | "bare_copper" => {
                            let flen = term_opts.length_mm.clamp(2.0, 50.0);
                            let ed = nf_opt
                                .or_else(|| vec_norm(to_mouth))
                                .unwrap_or([0.0, 0.0, 1.0]);
                            let tip = vec_sub(tgt.mount_pt, vec_scale(ed, flen));
                            let w_end = vec_sub(tgt.mount_pt, vec_scale(ed, 0.4));
                            let straight_d = (9.0 / 0.62_f64).clamp(8.0, 20.0);
                            (tip, w_end, straight_d, ed)
                        }
                        _ => {
                            let ed = nf_opt
                                .or_else(|| vec_norm(to_mouth))
                                .unwrap_or(vec_scale(t_out_bnd, -1.0));
                            let tip = tgt.mount_pt;
                            (tip, tip, 10.0, ed)
                        }
                    };

                    let mut raw_pts: Vec<[f64; 3]> = Vec::with_capacity(8);
                    if (s_mouth - s_boundary).abs() > 0.2 {
                        let (pm, _, um, vm) = eval_curve_frame(samples, cum_s, frames, s_mouth);
                        raw_pts.push(vec_add(pm, vec_add(vec_scale(um, ox), vec_scale(vm, oy))));
                    }
                    raw_pts.push(p_start_m);
                    let span_c = dist3(p_start_m, p_wire_end);
                    let eff_lead = lead_dist.min((span_c * 0.48).max(3.0));
                    let launch_d = (span_c * 0.22).clamp(3.0, 14.0);
                    if span_c > launch_d + eff_lead + 3.0 {
                        raw_pts.push(vec_add(p_start_m, vec_scale(t_out_bnd, launch_d)));
                    }
                    // 단자 축(exit_dir) 위에 4개 공선 제어점 배치 → 단자 칼라·배럴 입구 100% 직선 동축 진입
                    if eff_lead >= 3.0 {
                        let q_lead = vec_add(p_wire_end, vec_scale(exit_dir, eff_lead));
                        let q_23 = vec_add(p_wire_end, vec_scale(exit_dir, 2.0 * eff_lead / 3.0));
                        let q_13 = vec_add(p_wire_end, vec_scale(exit_dir, eff_lead / 3.0));
                        if dist3(*raw_pts.last().unwrap(), q_lead) > 1.5 {
                            raw_pts.push(q_lead);
                        }
                        raw_pts.push(q_23);
                        raw_pts.push(q_13);
                    }
                    raw_pts.push(p_wire_end);

                    let clean_pts = dedup_preserve_endpoints(&raw_pts, min_pt_gap.min(0.6));
                    if clean_pts.len() >= 2 {
                        let idx_new = planned.len();
                        if clean_pts.len() >= 3 && !is_nearly_collinear(&clean_pts, 0.08) {
                            control_spline_indices.insert(idx_new);
                        }
                        planned.push(PlannedCoreWire {
                            is_start,
                            is_terminal: false,
                            is_marker: false,
                            core_idx: ci,
                            body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{color_tag}", ci + 1),
                            od_mm: single_core_od_mm,
                            color_hex: None,
                            pts: clean_pts,
                        });
                    }

                    let t_out_core = vec_scale(exit_dir, -1.0);
                    let mut core_opts = term_opts;
                    if is_start {
                        core_opts.start_face_normal = nf_opt;
                        core_opts.start_exit_dir = Some(exit_dir);
                    } else {
                        core_opts.end_face_normal = nf_opt;
                        core_opts.end_exit_dir = Some(exit_dir);
                    }
                    if is_jeono_lug {
                        plan_jeono_terminal_at_tip(
                            core_fin,
                            is_start,
                            end_tag,
                            ci,
                            run_id,
                            p_tip,
                            t_out_core,
                            single_core_od_mm,
                            core_opts,
                            &mut planned,
                            &mut planned_lugs,
                        );
                    } else if let Some((ttag, tod, hex, _)) = cyl_spec {
                        let tlen = term_opts.length_mm.clamp(2.0, 50.0);
                        let p_back = vec_add(p_tip, vec_scale(exit_dir, tlen));
                        if dist3(p_back, p_tip) >= 0.8 {
                            planned.push(PlannedCoreWire {
                                is_start,
                                is_terminal: true,
                                is_marker: false,
                                core_idx: ci,
                                body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{ttag}", ci + 1),
                                od_mm: tod,
                                color_hex: Some(hex),
                                pts: vec![p_back, p_tip],
                            });
                        }
                    }
                    continue;
                }

                // (C) 기본 묶음 탈피 + 심선별 개별 단자(core_fin) 적용
                let active_cyl = cyl_spec.and_then(|(ttag, tod, hex, trim_insul)| {
                    if strip_len >= 3.5 {
                        let tlen = term_opts.length_mm.clamp(2.0, 50.0).min(strip_len * 0.65);
                        if tlen >= 1.5 {
                            return Some((ttag, tod, hex, trim_insul, tlen));
                        }
                    }
                    None
                });
                let u_term_start = if is_jeono_lug {
                    let trim_mm = terminal_cable_trim_mm(
                        core_fin,
                        term_opts.area_sq,
                        single_core_od_mm,
                        term_opts.bolt_size,
                        if end_has_face { "bolt_center" } else { term_opts.anchor },
                    );
                    if trim_mm <= 0.1 {
                        1.0
                    } else {
                        (1.0 - trim_mm / strip_len.max(1.0)).clamp(0.20, 0.92)
                    }
                } else {
                    active_cyl
                        .map(|(_, _, _, _, tlen)| (1.0 - tlen / strip_len).clamp(0.25, 0.92))
                        .unwrap_or(1.0)
                };
                let u_insul_end = if is_jeono_lug {
                    u_term_start
                } else {
                    match active_cyl {
                        Some((_, _, _, true, _)) => u_term_start,
                        _ => 1.0,
                    }
                };

                let steps_out = if eff_spread > 0.05 { 4usize } else { 3usize };
                let r_off = (ox * ox + oy * oy).sqrt();
                let (rx, ry) = if r_off > 1e-6 {
                    (ox / r_off, oy / r_off)
                } else {
                    (0.0, 0.0)
                };
                let eval_offset_pt = |u: f64| -> [f64; 3] {
                    let s = s_boundary + (s_tip - s_boundary) * u;
                    let splay = eff_spread * (3.0 * u * u - 2.0 * u * u * u);
                    let fx = ox + rx * splay;
                    let fy = oy + ry * splay;
                    let (pc, _, uc, vc) = eval_curve_frame(samples, cum_s, frames, s);
                    vec_add(pc, vec_add(vec_scale(uc, fx), vec_scale(vc, fy)))
                };

                let p_tip_std = eval_offset_pt(1.0);
                let p_prev_std = eval_offset_pt(0.75);
                let (_, t_raw_tip, _, _) = eval_curve_frame(samples, cum_s, frames, s_tip);
                let fallback_t_std = if is_start { vec_scale(t_raw_tip, -1.0) } else { t_raw_tip };
                let t_out_std_raw = vec_norm(vec_sub(p_tip_std, p_prev_std)).unwrap_or(fallback_t_std);
                let face_nrm_std = if is_start { term_opts.start_face_normal } else { term_opts.end_face_normal };
                let forced_exit_std = if is_start { term_opts.start_exit_dir } else { term_opts.end_exit_dir };
                let has_any_std_term = is_jeono_lug || active_cyl.is_some();

                let mut raw_pts: Vec<[f64; 3]> = Vec::with_capacity(steps_out + 5);
                if (s_mouth - s_boundary).abs() > 0.2 {
                    let (pm, _, um, vm) = eval_curve_frame(samples, cum_s, frames, s_mouth);
                    raw_pts.push(vec_add(pm, vec_add(vec_scale(um, ox), vec_scale(vm, oy))));
                }
                let mut use_ctrl_core = false;
                if has_any_std_term {
                    let t_term_std = resolve_terminal_axis(core_fin, t_out_std_raw, face_nrm_std, forced_exit_std);
                    let exit_dir_std = vec_scale(t_term_std, -1.0);
                    let trim_dist = if is_jeono_lug {
                        terminal_end_lead_spec(
                            core_fin,
                            term_opts.area_sq,
                            single_core_od_mm,
                            term_opts.bolt_size,
                            if end_has_face { "bolt_center" } else { term_opts.anchor },
                            term_opts.length_mm,
                        )
                        .trim_mm
                        .min(strip_len * 0.78)
                    } else if let Some((_, _, _, true, tlen)) = active_cyl {
                        (tlen - 0.4).max(0.5).min(strip_len * 0.75)
                    } else {
                        0.4
                    };
                    let p_wire_end = vec_add(p_tip_std, vec_scale(exit_dir_std, trim_dist));
                    let p_bnd_c = eval_offset_pt(0.0);
                    raw_pts.push(p_bnd_c);
                    let avail_c = dist3(p_bnd_c, p_wire_end);
                    let lead_c = (avail_c * 0.46).clamp(2.5, 16.0);
                    if avail_c > lead_c + 2.0 {
                        raw_pts.push(eval_offset_pt((u_insul_end * 0.35).clamp(0.12, 0.45)));
                    }
                    if avail_c > 3.5 {
                        let q_lead = vec_add(p_wire_end, vec_scale(exit_dir_std, lead_c));
                        let q_23 = vec_add(p_wire_end, vec_scale(exit_dir_std, 2.0 * lead_c / 3.0));
                        let q_13 = vec_add(p_wire_end, vec_scale(exit_dir_std, lead_c / 3.0));
                        if dist3(*raw_pts.last().unwrap(), q_lead) > 0.8 {
                            raw_pts.push(q_lead);
                        }
                        raw_pts.push(q_23);
                        raw_pts.push(q_13);
                    }
                    raw_pts.push(p_wire_end);
                    use_ctrl_core = true;
                } else {
                    for k in 0..=steps_out {
                        let u = u_insul_end * (k as f64) / (steps_out as f64);
                        raw_pts.push(eval_offset_pt(u));
                    }
                }
                let clean_pts = if use_ctrl_core {
                    dedup_preserve_endpoints(&raw_pts, min_pt_gap.min(0.6))
                } else {
                    sanitize_core_curve_pts(
                        &dedup_preserve_endpoints(&raw_pts, min_pt_gap),
                        single_core_od_mm,
                    )
                };
                if clean_pts.len() < 2 {
                    continue;
                }
                let idx_new = planned.len();
                if use_ctrl_core && clean_pts.len() >= 3 && !is_nearly_collinear(&clean_pts, 0.08) {
                    control_spline_indices.insert(idx_new);
                }
                planned.push(PlannedCoreWire {
                    is_start,
                    is_terminal: false,
                    is_marker: false,
                    core_idx: ci,
                    body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{color_tag}", ci + 1),
                    od_mm: single_core_od_mm,
                    color_hex: None,
                    pts: clean_pts,
                });

                if is_jeono_lug {
                    plan_jeono_terminal_at_tip(
                        core_fin,
                        is_start,
                        end_tag,
                        ci,
                        run_id,
                        p_tip_std,
                        t_out_std_raw,
                        single_core_od_mm,
                        term_opts,
                        &mut planned,
                        &mut planned_lugs,
                    );
                } else if let Some((ttag, tod, hex, _trim_insul, tlen)) = active_cyl {
                    let t_term_std = resolve_terminal_axis(core_fin, t_out_std_raw, face_nrm_std, forced_exit_std);
                    let p_back = vec_sub(p_tip_std, vec_scale(t_term_std, tlen));
                    if dist3(p_back, p_tip_std) >= 0.8 {
                        planned.push(PlannedCoreWire {
                            is_start,
                            is_terminal: true,
                            is_marker: false,
                            core_idx: ci,
                            body_name: format!("Harness_R{run_id}_{end_tag}_C{}_{ttag}", ci + 1),
                            od_mm: tod,
                            color_hex: Some(hex),
                            pts: vec![p_back, p_tip_std],
                        });
                    }
                }
            }
        };

        if s_start > 0.2 {
            plan_end(true, "S", term_opts.start_finish, s_start + overlap, s_start, 0.0, s_start);
        }
        if s_end > 0.2 {
            let b_end = (total_len - s_end).max(0.0);
            plan_end(
                false,
                "E",
                term_opts.effective_end(),
                (b_end - overlap).max(0.0),
                b_end,
                total_len,
                s_end,
            );
        }

        // 양단 식별 마커 슬리브 (탈피 직전 외피 위 10mm 황색 라벨 튜브)
        if add_marker_sleeves && jacket_len >= 16.0 {
            let m_len = 10.0_f64.min(jacket_len * 0.22);
            let m_od = jacket_od_mm + 0.55;
            let b_end = (total_len - s_end).max(0.0);
            for (is_s, mtag, sa, sb) in [
                (true, "S", s_start + 2.0, s_start + 2.0 + m_len),
                (false, "E", b_end - 2.0 - m_len, b_end - 2.0),
            ] {
                if sb > sa + 1.5 && sa >= s_start && sb <= b_end {
                    let mpts = sample_subcurve_points(samples, cum_s, frames, sa, sb);
                    if mpts.len() >= 2 {
                        planned.push(PlannedCoreWire {
                            is_start: is_s,
                            is_terminal: false,
                            is_marker: true,
                            core_idx: 0,
                            body_name: format!("Harness_R{run_id}_{mtag}_Marker"),
                            od_mm: m_od,
                            color_hex: None,
                            pts: mpts,
                        });
                    }
                }
            }
        }
    } else if total_len > 1.0 {
        let steps = ((total_len / 18.0).ceil() as usize).clamp(4, 16);
        let s_fin = term_opts.start_finish;
        let e_fin = term_opts.effective_end();
        let trim_for = |fin: &str| -> f64 {
            if matches!(fin, "ring_terminal" | "fork_terminal" | "pin_terminal")
                || crate::specs::is_builtin_connector_finish(fin)
            {
                terminal_cable_trim_mm(
                    fin,
                    term_opts.area_sq,
                    single_core_od_mm,
                    term_opts.bolt_size,
                    term_opts.anchor,
                )
                .min(total_len * 0.28)
            } else if let Some((_, _, _, true)) = terminal_finish_spec(fin, single_core_od_mm) {
                term_opts.length_mm.clamp(2.0, 50.0).min(total_len * 0.22)
            } else {
                0.0
            }
        };
        let s_lo = trim_for(s_fin);
        let s_hi = (total_len - trim_for(e_fin)).max(s_lo + 1.0);
        for (ci, &[ox, oy]) in offsets.iter().enumerate() {
            let mut raw_pts = Vec::with_capacity(steps + 1);
            for k in 0..=steps {
                let s = s_lo + (s_hi - s_lo) * (k as f64) / (steps as f64);
                let (pc, _, uc, vc) = eval_curve_frame(samples, cum_s, frames, s);
                raw_pts.push(vec_add(pc, vec_add(vec_scale(uc, ox), vec_scale(vc, oy))));
            }
            let clean_pts = sanitize_core_curve_pts(
                &dedup_preserve_endpoints(&raw_pts, min_pt_gap),
                single_core_od_mm,
            );
            if clean_pts.len() < 2 {
                continue;
            }
            let (color_tag, _) = active_core_color(ci);
            planned.push(PlannedCoreWire {
                is_start: true,
                is_terminal: false,
                is_marker: false,
                core_idx: ci,
                body_name: format!("Harness_R{run_id}_Core{}_{color_tag}", ci + 1),
                od_mm: single_core_od_mm,
                color_hex: None,
                pts: clean_pts,
            });

            for (is_s, etag, fin, s_pos) in [(true, "S", s_fin, 0.0), (false, "E", e_fin, total_len)] {
                if fin.is_empty() || fin == "none" {
                    continue;
                }
                let (pc, t_raw, uc, vc) = eval_curve_frame(samples, cum_s, frames, s_pos);
                let p_tip = vec_add(pc, vec_add(vec_scale(uc, ox), vec_scale(vc, oy)));
                let t_out = if is_s { vec_scale(t_raw, -1.0) } else { t_raw };
                if matches!(fin, "ring_terminal" | "fork_terminal" | "pin_terminal")
                    || crate::specs::is_builtin_connector_finish(fin)
                {
                    plan_jeono_terminal_at_tip(
                        fin,
                        is_s,
                        etag,
                        ci,
                        run_id,
                        p_tip,
                        t_out,
                        single_core_od_mm,
                        term_opts,
                        &mut planned,
                        &mut planned_lugs,
                    );
                } else if let Some((ttag, tod, hex, _)) = terminal_finish_spec(fin, single_core_od_mm) {
                    let tlen = term_opts.length_mm.clamp(2.0, 50.0).min(total_len * 0.22);
                    let a = if is_s { (tlen + 0.4).min(total_len * 0.4) } else { (total_len - tlen - 0.4).max(total_len * 0.6) };
                    let (pa, _, ua, va) = eval_curve_frame(samples, cum_s, frames, a);
                    let p_back = vec_add(pa, vec_add(vec_scale(ua, ox), vec_scale(va, oy)));
                    let pts_t = dedup_preserve_endpoints(&[p_back, p_tip], 0.2);
                    if pts_t.len() >= 2 {
                        planned.push(PlannedCoreWire {
                            is_start: is_s,
                            is_terminal: true,
                            is_marker: false,
                            core_idx: ci,
                            body_name: format!("Harness_R{run_id}_{etag}_C{}_{ttag}", ci + 1),
                            od_mm: tod,
                            color_hex: Some(hex),
                            pts: pts_t,
                        });
                    }
                }
            }
        }
    }

    let mut start_core_bodies: Vec<String> = Vec::new();
    let mut end_core_bodies: Vec<String> = Vec::new();
    let mut terminal_bodies: Vec<String> = Vec::new();
    let mut marker_sleeve_bodies: Vec<String> = Vec::new();
    let mut cores_sketch: Option<Value> = None;
    let mut extra_sketches: Vec<Value> = Vec::new();
    let mut created_features: Vec<u64> = Vec::new();
    let mut color_buckets: Vec<Vec<String>> = vec![Vec::new(); visual_cores];
    let mut term_color_buckets: BTreeMap<&'static str, Vec<String>> = BTreeMap::new();

    if !planned.is_empty() {
        let sk_name = format!("Harness3D_R{run_id}_CoresSk");
        let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));

        let draw_res = (|| -> Result<Vec<(usize, Vec<String>)>, PluginError> {
            let mut curve_map: Vec<(usize, Vec<String>)> = Vec::with_capacity(planned.len());
            for (idx, item) in planned.iter().enumerate() {
                let curves = if item.pts.len() == 2 || is_nearly_collinear(&item.pts, 0.08) {
                    let p0 = item.pts[0];
                    let p1 = *item.pts.last().unwrap();
                    let res = run_cmd(
                        "sketch.line3d",
                        json!({ "points": [[p0[0], p0[1], p0[2]], [p1[0], p1[1], p1[2]]] }),
                    )?;
                    extract_created_curves_3d(&res)
                } else if control_spline_indices.contains(&idx) && item.pts.len() >= 3 {
                    let pts_json: Vec<Value> =
                        item.pts.iter().map(|p| json!([p[0], p[1], p[2]])).collect();
                    let res = run_cmd("sketch.spline3d.control_point", json!({ "points": pts_json }))?;
                    extract_created_curves_3d(&res)
                } else {
                    let pts_json: Vec<Value> =
                        item.pts.iter().map(|p| json!([p[0], p[1], p[2]])).collect();
                    let res = run_cmd("sketch.spline3d", json!({ "points": pts_json }))?;
                    extract_created_curves_3d(&res)
                };
                if !curves.is_empty() {
                    curve_map.push((idx, curves));
                }
            }
            Ok(curve_map)
        })();
        let fin_res = run_cmd("sketch.finish", json!({}));
        let curve_map = draw_res?;
        let fin_val = fin_res?;
        if sk_ref.is_string() {
            if let Some(fin_id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                sk_ref = fin_id;
            }
        }
        if let Some(sk_id) = sk_ref.as_u64() {
            created_features.push(sk_id);
        }
        cores_sketch = Some(sk_ref.clone());

        for (idx, curves) in curve_map {
            let item = &planned[idx];
            let diam_expr = mm_expr(item.od_mm);
            let pipe_res = run_cmd(
                "solid.pipe",
                json!({
                    "path_sketch": sk_ref,
                    "path": curves,
                    "diameter": diam_expr,
                    "operation": "new",
                    "name": format!("{} Pipe", item.body_name),
                    "body_name": item.body_name
                }),
            )?;
            if let Some(fid) = pipe_res.get("feature").and_then(|v| v.as_u64()) {
                created_features.push(fid);
            }
            let actual = pipe_res
                .get("created_bodies")
                .and_then(|v| v.as_array())
                .and_then(|a| a.first())
                .and_then(|v| v.as_str())
                .unwrap_or(&item.body_name)
                .to_string();
            if item.is_marker {
                marker_sleeve_bodies.push(actual);
            } else if item.is_terminal {
                terminal_bodies.push(actual.clone());
                if let Some(hex) = item.color_hex {
                    term_color_buckets.entry(hex).or_default().push(actual);
                }
            } else {
                if item.core_idx < color_buckets.len() {
                    color_buckets[item.core_idx].push(actual.clone());
                }
                if item.is_start {
                    start_core_bodies.push(actual);
                } else {
                    end_core_bodies.push(actual);
                }
            }
        }
    }

    if !planned_lugs.is_empty() {
        execute_planned_lugs(
            &planned_lugs,
            &mut terminal_bodies,
            &mut extra_sketches,
            &mut created_features,
            &mut term_color_buckets,
        )?;
    }

    if assign_colors {
        if let Some(jb) = jacket_body {
            let _ = run_cmd(
                "appearance.assign",
                json!({ "bodies": [jb], "color": JACKET_COLOR_HEX }),
            );
        }
        for (ci, bucket) in color_buckets.iter().enumerate() {
            if !bucket.is_empty() {
                let (_, hex) = active_core_color(ci);
                let _ = run_cmd("appearance.assign", json!({ "bodies": bucket, "color": hex }));
            }
        }
        for (hex, bodies) in term_color_buckets {
            if !bodies.is_empty() {
                let _ = run_cmd("appearance.assign", json!({ "bodies": bodies, "color": hex }));
            }
        }
        if !marker_sleeve_bodies.is_empty() {
            let _ = run_cmd(
                "appearance.assign",
                json!({ "bodies": marker_sleeve_bodies, "color": MARKER_SLEEVE_COLOR_HEX }),
            );
        }
    }

    Ok(StrippedCoresOutput {
        start_core_bodies,
        end_core_bodies,
        terminal_bodies,
        marker_sleeve_bodies,
        cores_sketch,
        extra_sketches,
        created_features,
    })
}
