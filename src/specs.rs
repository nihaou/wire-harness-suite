//! 전선 규격(KIV 0.5~240SQ / VCTF / AWG / UL1007 / UL1015 / AVSS / CVVS / LIYCY / Silicone) 라이브러리,
//! 전오전기(JEONO) JOR 링단자 · JOP/JOV 핀단자 · JOY Y-단자 규격 테이블,
//! 선 굵기·단자별 자동 탈피 길이 계산, 단위 중량(g/m), 허용 전류(A), 최소 굽힘 반경(R) 배수,
//! 및 `user-storage@0.1` 기반 사용자 커스텀 전선 규격 관리 (`manage-wire-specs`, v0.4.0)

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::harness_mod::{invalid_input, log_msg, sanitize_dialog_text};
use crate::host::{self, Level, PluginError};

pub struct WireSpec {
    pub id: &'static str,
    #[allow(dead_code)]
    pub cable_family: &'static str,
    pub label: &'static str,
    /// 공칭 도체 단면적 (mm² / SQ) — 전오전기 JOR/JOP 단자 자동 매칭 기준
    pub area_sq: f64,
    /// 피복 포함 완성 외경 (mm) — KS C IEC 60227-3 / 데이터시트 참고값
    pub od_mm: f64,
    /// 고정 배선 최소 굽힘 반경 배수 (R / OD)
    pub fixed_bend_mult: f64,
    /// 가동/굴곡 배선 최소 굽힘 반경 배수 (R / OD)
    pub flexible_bend_mult: f64,
    /// 커널 자가교차 방지 하한 배수 (R / OD)
    #[allow(dead_code)]
    pub kernel_min_mult: f64,
    /// 단심 1m당 예상 중량 (g/m, 구리 도체 + 절연 피복 기준 참고값)
    pub weight_g_per_m: f64,
    /// 단심 허용 전류 (A, 주위 30℃ 기중 단선 참고값)
    pub ampacity_a: f64,
    /// 차폐(Shield) 케이블 여부
    pub shielded: bool,
}

#[allow(dead_code)]
impl WireSpec {
    pub fn bend_mult_for_duty(&self, duty: &str) -> f64 {
        if duty == "flexible" {
            self.flexible_bend_mult
        } else {
            self.fixed_bend_mult
        }
    }

    pub fn req_radius_mm(&self, od_mm: f64, duty: &str, override_mult: f64) -> f64 {
        let mult = if duty == "custom" {
            if override_mult > 0.0 {
                override_mult
            } else {
                self.fixed_bend_mult
            }
        } else if override_mult > 0.0 {
            override_mult
        } else {
            self.bend_mult_for_duty(duty)
        };
        (od_mm * mult).max(od_mm * self.kernel_min_mult)
    }
}

/// 빌트인 + 사용자 커스텀(`user-storage@0.1`) 통합 해석 구조체
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ResolvedWireSpec {
    pub id: String,
    pub label: String,
    #[serde(default = "default_area_sq")]
    pub area_sq: f64,
    pub od_mm: f64,
    pub fixed_bend_mult: f64,
    pub flexible_bend_mult: f64,
    pub weight_g_per_m: f64,
    pub ampacity_a: f64,
    #[serde(default)]
    pub shielded: bool,
}

fn default_area_sq() -> f64 { 1.5 }

impl ResolvedWireSpec {
    pub fn effective_bend_mult(&self, duty: &str, override_mult: f64) -> f64 {
        if duty == "custom" {
            if override_mult > 0.0 {
                override_mult
            } else {
                self.fixed_bend_mult
            }
        } else if override_mult > 0.0 {
            override_mult
        } else if duty == "flexible" {
            self.flexible_bend_mult
        } else {
            self.fixed_bend_mult
        }
    }

    pub fn req_radius_mm(&self, od_mm: f64, duty: &str, override_mult: f64) -> f64 {
        let mult = self.effective_bend_mult(duty, override_mult);
        (od_mm * mult).max(od_mm * 0.5)
    }
}

pub const WIRE_TABLE: &[WireSpec] = &[
    // KIV 제어반 내부 고정 배선 (소형 0.5 ~ 4.0SQ)
    WireSpec { id: "kiv_0.5sq",  cable_family: "KIV", label: "KIV 0.5SQ",  area_sq: 0.5,  od_mm: 2.2,  fixed_bend_mult: 4.0, flexible_bend_mult: 6.0,  kernel_min_mult: 0.5, weight_g_per_m: 9.0,    ampacity_a: 7.0,   shielded: false },
    WireSpec { id: "kiv_0.75sq", cable_family: "KIV", label: "KIV 0.75SQ", area_sq: 0.75, od_mm: 2.4,  fixed_bend_mult: 4.0, flexible_bend_mult: 6.0,  kernel_min_mult: 0.5, weight_g_per_m: 12.0,   ampacity_a: 11.0,  shielded: false },
    WireSpec { id: "kiv_1.5sq",  cable_family: "KIV", label: "KIV 1.5SQ",  area_sq: 1.5,  od_mm: 3.0,  fixed_bend_mult: 4.0, flexible_bend_mult: 6.0,  kernel_min_mult: 0.5, weight_g_per_m: 20.0,   ampacity_a: 19.0,  shielded: false },
    WireSpec { id: "kiv_2.5sq",  cable_family: "KIV", label: "KIV 2.5SQ",  area_sq: 2.5,  od_mm: 3.6,  fixed_bend_mult: 5.0, flexible_bend_mult: 7.0,  kernel_min_mult: 0.5, weight_g_per_m: 31.0,   ampacity_a: 27.0,  shielded: false },
    WireSpec { id: "kiv_4.0sq",  cable_family: "KIV", label: "KIV 4.0SQ",  area_sq: 4.0,  od_mm: 4.2,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 48.0,   ampacity_a: 37.0,  shielded: false },
    // KIV 동력/간선 굵은 전력 전선 (KS C IEC 60227-3, 6 ~ 240SQ)
    WireSpec { id: "kiv_6sq",    cable_family: "KIV", label: "KIV 6SQ",    area_sq: 6.0,   od_mm: 5.0,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 80.0,   ampacity_a: 41.0,  shielded: false },
    WireSpec { id: "kiv_10sq",   cable_family: "KIV", label: "KIV 10SQ",   area_sq: 10.0,  od_mm: 6.3,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 130.0,  ampacity_a: 57.0,  shielded: false },
    WireSpec { id: "kiv_16sq",   cable_family: "KIV", label: "KIV 16SQ",   area_sq: 16.0,  od_mm: 7.8,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 169.0,  ampacity_a: 76.0,  shielded: false },
    WireSpec { id: "kiv_25sq",   cable_family: "KIV", label: "KIV 25SQ",   area_sq: 25.0,  od_mm: 9.7,  fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 262.0,  ampacity_a: 101.0, shielded: false },
    WireSpec { id: "kiv_35sq",   cable_family: "KIV", label: "KIV 35SQ",   area_sq: 35.0,  od_mm: 11.0, fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 357.0,  ampacity_a: 125.0, shielded: false },
    WireSpec { id: "kiv_50sq",   cable_family: "KIV", label: "KIV 50SQ",   area_sq: 50.0,  od_mm: 12.9, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 508.0,  ampacity_a: 151.0, shielded: false },
    WireSpec { id: "kiv_70sq",   cable_family: "KIV", label: "KIV 70SQ",   area_sq: 70.0,  od_mm: 14.8, fixed_bend_mult: 7.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 697.0,  ampacity_a: 192.0, shielded: false },
    WireSpec { id: "kiv_95sq",   cable_family: "KIV", label: "KIV 95SQ",   area_sq: 95.0,  od_mm: 17.0, fixed_bend_mult: 7.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 944.0,  ampacity_a: 232.0, shielded: false },
    WireSpec { id: "kiv_120sq",  cable_family: "KIV", label: "KIV 120SQ",  area_sq: 120.0, od_mm: 18.8, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 1178.0, ampacity_a: 269.0, shielded: false },
    WireSpec { id: "kiv_150sq",  cable_family: "KIV", label: "KIV 150SQ",  area_sq: 150.0, od_mm: 21.2, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 1475.0, ampacity_a: 344.0, shielded: false },
    WireSpec { id: "kiv_185sq",  cable_family: "KIV", label: "KIV 185SQ",  area_sq: 185.0, od_mm: 23.3, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 1817.0, ampacity_a: 392.0, shielded: false },
    WireSpec { id: "kiv_240sq",  cable_family: "KIV", label: "KIV 240SQ",  area_sq: 240.0, od_mm: 26.5, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 2350.0, ampacity_a: 461.0, shielded: false },
    // VCTF (비닐 캡타이어 다심)
    WireSpec { id: "vctf_0.75sq", cable_family: "VCTF", label: "VCTF 0.75SQ", area_sq: 0.75, od_mm: 5.8, fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 45.0, ampacity_a: 7.0,  shielded: false },
    WireSpec { id: "vctf_1.25sq", cable_family: "VCTF", label: "VCTF 1.25SQ", area_sq: 1.25, od_mm: 6.6, fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 62.0, ampacity_a: 12.0, shielded: false },
    WireSpec { id: "vctf_2.0sq",  cable_family: "VCTF", label: "VCTF 2.0SQ",  area_sq: 2.0,  od_mm: 7.8, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 88.0, ampacity_a: 17.0, shielded: false },
    // AWG (범용 신호/계측/하네스)
    WireSpec { id: "awg22", cable_family: "AWG", label: "AWG 22", area_sq: 0.34, od_mm: 1.7, fixed_bend_mult: 4.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 5.2,  ampacity_a: 5.0,  shielded: false },
    WireSpec { id: "awg20", cable_family: "AWG", label: "AWG 20", area_sq: 0.52, od_mm: 2.0, fixed_bend_mult: 4.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 7.5,  ampacity_a: 8.0,  shielded: false },
    WireSpec { id: "awg18", cable_family: "AWG", label: "AWG 18", area_sq: 0.82, od_mm: 2.5, fixed_bend_mult: 5.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 12.0, ampacity_a: 12.0, shielded: false },
    WireSpec { id: "awg16", cable_family: "AWG", label: "AWG 16", area_sq: 1.31, od_mm: 3.1, fixed_bend_mult: 6.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 18.5, ampacity_a: 18.0, shielded: false },
    // UL1007 (300V 전자/제어장비 내부배선)
    WireSpec { id: "ul1007_awg24", cable_family: "UL1007", label: "UL1007 AWG24", area_sq: 0.22, od_mm: 1.4, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 3.4,  ampacity_a: 3.5,  shielded: false },
    WireSpec { id: "ul1007_awg22", cable_family: "UL1007", label: "UL1007 AWG22", area_sq: 0.34, od_mm: 1.6, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 4.8,  ampacity_a: 5.0,  shielded: false },
    WireSpec { id: "ul1007_awg20", cable_family: "UL1007", label: "UL1007 AWG20", area_sq: 0.52, od_mm: 1.8, fixed_bend_mult: 4.0, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 7.0,  ampacity_a: 8.0,  shielded: false },
    WireSpec { id: "ul1007_awg18", cable_family: "UL1007", label: "UL1007 AWG18", area_sq: 0.82, od_mm: 2.1, fixed_bend_mult: 4.5, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 10.5, ampacity_a: 12.0, shielded: false },
    // UL1015 (600V 고내압 제어반 배선)
    WireSpec { id: "ul1015_awg16", cable_family: "UL1015", label: "UL1015 AWG16", area_sq: 1.31, od_mm: 3.1, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 19.0, ampacity_a: 18.0, shielded: false },
    WireSpec { id: "ul1015_awg14", cable_family: "UL1015", label: "UL1015 AWG14", area_sq: 2.08, od_mm: 3.5, fixed_bend_mult: 5.5, flexible_bend_mult: 9.0, kernel_min_mult: 0.5, weight_g_per_m: 28.0, ampacity_a: 25.0, shielded: false },
    // AVSS (자동차용 박육 저압전선, JIS D 6085)
    WireSpec { id: "avss_0.5sq",  cable_family: "AVSS", label: "AVSS 0.5SQ",  area_sq: 0.5,  od_mm: 1.6, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 6.6,  ampacity_a: 11.0, shielded: false },
    WireSpec { id: "avss_1.25sq", cable_family: "AVSS", label: "AVSS 1.25SQ", area_sq: 1.25, od_mm: 2.1, fixed_bend_mult: 4.5, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 14.5, ampacity_a: 19.0, shielded: false },
    WireSpec { id: "avss_2.0sq",  cable_family: "AVSS", label: "AVSS 2.0SQ",  area_sq: 2.0,  od_mm: 2.6, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 22.5, ampacity_a: 27.0, shielded: false },
    // 차폐(Shielded) 및 고굴곡 로봇 케이블
    WireSpec { id: "cvvs_0.75sq",    cable_family: "CVVS",     label: "CVVS 0.75SQ(차폐)", area_sq: 0.75, od_mm: 2.5, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 16.5, ampacity_a: 10.0, shielded: true },
    WireSpec { id: "liycy_0.5sq",    cable_family: "LIYCY",    label: "LIYCY 0.5SQ(차폐)", area_sq: 0.5,  od_mm: 2.1, fixed_bend_mult: 6.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 13.0, ampacity_a: 7.5,  shielded: true },
    WireSpec { id: "silicone_awg16", cable_family: "Silicone", label: "Silicone AWG16(고굴곡)", area_sq: 1.31, od_mm: 3.0, fixed_bend_mult: 3.0, flexible_bend_mult: 5.0, kernel_min_mult: 0.5, weight_g_per_m: 17.5, ampacity_a: 22.0, shielded: false },
];

pub const USER_SPECS_KEY: &str = "custom_wire_specs";

pub fn find_wire(id: &str) -> Option<&'static WireSpec> {
    if let Some(found) = WIRE_TABLE.iter().find(|w| w.id == id) {
        return Some(found);
    }
    let legacy = match id {
        "0.5sq" => "kiv_0.5sq",
        "0.75sq" => "kiv_0.75sq",
        "1.5sq" => "kiv_1.5sq",
        "2.5sq" => "kiv_2.5sq",
        "4.0sq" => "kiv_4.0sq",
        "6sq" => "kiv_6sq",
        "10sq" => "kiv_10sq",
        "16sq" => "kiv_16sq",
        "25sq" => "kiv_25sq",
        "35sq" => "kiv_35sq",
        "50sq" => "kiv_50sq",
        "70sq" => "kiv_70sq",
        "95sq" => "kiv_95sq",
        "120sq" => "kiv_120sq",
        "150sq" => "kiv_150sq",
        "185sq" => "kiv_185sq",
        "240sq" => "kiv_240sq",
        _ => return None,
    };
    WIRE_TABLE.iter().find(|w| w.id == legacy)
}

pub fn load_custom_wire_specs() -> Vec<ResolvedWireSpec> {
    let Ok(Some(raw)) = host::user_storage_get(USER_SPECS_KEY) else {
        return Vec::new();
    };
    serde_json::from_str::<Vec<ResolvedWireSpec>>(&raw).unwrap_or_default()
}

pub fn find_wire_resolved(id: &str) -> Option<ResolvedWireSpec> {
    let trimmed = id.trim();
    if let Some(w) = find_wire(trimmed) {
        return Some(ResolvedWireSpec {
            id: w.id.to_string(),
            label: w.label.to_string(),
            area_sq: w.area_sq,
            od_mm: w.od_mm,
            fixed_bend_mult: w.fixed_bend_mult,
            flexible_bend_mult: w.flexible_bend_mult,
            weight_g_per_m: w.weight_g_per_m,
            ampacity_a: w.ampacity_a,
            shielded: w.shielded,
        });
    }
    load_custom_wire_specs()
        .into_iter()
        .find(|c| c.id.eq_ignore_ascii_case(trimmed) || c.label.eq_ignore_ascii_case(trimmed))
}

/// 전선 규격 ID 또는 단선 외경(mm)에서 공칭 도체 단면적(SQ, mm²)을 추정합니다.
/// 커스텀 외경 입력 시에도 전오전기 JOR/JOP 단자 규격을 자동 매칭하는 데 사용됩니다.
pub fn estimate_area_sq(wire_spec_id: &str, single_core_od_mm: f64) -> f64 {
    if let Some(w) = find_wire_resolved(wire_spec_id) {
        if w.area_sq > 0.05 {
            return w.area_sq;
        }
    }
    // KIV 도체경 ≈ 완성외경 × 0.70 근사
    let d_cond = (single_core_od_mm * 0.70).max(0.8);
    (std::f64::consts::FRAC_PI_4 * d_cond * d_cond).clamp(0.5, 240.0)
}

// ============================================================================
// 전오전기(JEONO ELECTRIC) JOR 링단자 · JOY Y-단자 · JOP/JOV 핀단자 규격표
// ============================================================================

#[derive(Debug, Clone)]
pub struct JorRingSpec {
    /// 전오전기 카탈로그 품번 (예: `JOR 1.25-4`, `JOR 38-8`, `JOR 100-12`, `JOY 2-4`)
    pub model_code: String,
    #[allow(dead_code)]
    pub series_size: &'static str,
    pub bolt_label: &'static str,
    /// 볼트 구멍 내경 d2 (mm)
    pub bolt_hole_d2_mm: f64,
    /// 링(O형) 또는 포크(Y형) 바깥 폭 B (mm)
    pub ring_width_b_mm: f64,
    /// 압착 배럴 외경 D (mm)
    pub barrel_od_mm: f64,
    /// 압착 배럴 길이 E (mm)
    pub barrel_len_e_mm: f64,
    /// 동판 두께 t (mm)
    pub plate_t_mm: f64,
    /// 소형 규격(<=5.5SQ) 절연 칼라 JIS 색상 (8SQ 이상 대용량 나동관 단자는 None)
    pub insulated_collar_color: Option<&'static str>,
}

#[derive(Debug, Clone)]
pub struct JopPinSpec {
    /// 전오전기 카탈로그 품번 (예: `JOV 1.25`, `JOV 2`, `JOV 5.5`, `JOP 8`, `JOP 38`, `JOP 100`)
    pub model_code: String,
    /// 돌출 핀(봉) 외경 (mm)
    pub pin_od_mm: f64,
    /// 돌출 핀(봉) 길이 F (mm)
    pub pin_len_f_mm: f64,
    /// 압착부/절연 슬리브 외경 D (mm)
    pub collar_od_mm: f64,
    /// 압착부/절연 슬리브 길이 E (mm)
    pub collar_len_e_mm: f64,
    /// 소형 규격(<=5.5SQ) PVC 절연 슬리브 JIS 색상 (8SQ 이상은 비절연 JOP 나단자 실버)
    pub insulated_collar_color: Option<&'static str>,
}

fn bolt_hole_from_code(bolt: &str) -> Option<(&'static str, &'static str, f64)> {
    match bolt.trim().to_ascii_uppercase().as_str() {
        "M3" | "3" => Some(("M3", "3", 3.2)),
        "M4" | "4" => Some(("M4", "4", 4.3)),
        "M5" | "5" => Some(("M5", "5", 5.3)),
        "M6" | "6" => Some(("M6", "6", 6.4)),
        "M8" | "8" => Some(("M8", "8", 8.4)),
        "M10" | "10" => Some(("M10", "10", 10.5)),
        "M12" | "12" => Some(("M12", "12", 13.0)),
        "M16" | "16" => Some(("M16", "16", 17.0)),
        _ => None,
    }
}

/// 전선 단면적(SQ)·외경·볼트 지정(`auto` 또는 `M3`~`M16`)에 맞춰
/// 전오전기 **JOR(O형 원형 압착단자)** / **JOY(Y형 포크단자)** 실측 치수를 반환합니다.
pub fn resolve_jor_ring_spec(
    area_sq: f64,
    core_od_mm: f64,
    bolt_override: &str,
    is_fork: bool,
) -> JorRingSpec {
    // (series_size, default_bolt_code, default_B, barrel_D, barrel_E, plate_t, insulated_color)
    let (series, def_bolt, def_b, base_d, base_e, base_t, ins_col): (
        &'static str,
        &'static str,
        f64,
        f64,
        f64,
        f64,
        Option<&'static str>,
    ) = if area_sq <= 1.65 {
        ("1.25", "M4", 8.0, 3.4, 5.0, 0.8, Some("#d93025")) // 적색 (0.5~1.5SQ)
    } else if area_sq <= 2.65 {
        ("2", "M4", 8.5, 4.1, 5.5, 0.8, Some("#1a73e8")) // 청색 (1.5~2.5SQ)
    } else if area_sq <= 6.6 {
        ("5.5", "M5", 9.5, 5.6, 7.0, 1.0, Some("#f4b400")) // 황색 (4.0~6.0SQ)
    } else if area_sq <= 10.5 {
        ("8", "M6", 12.0, 7.2, 11.0, 1.0, None) // 8~10SQ 나동관
    } else if area_sq <= 16.8 {
        ("14", "M6", 12.0, 9.0, 13.0, 1.3, None) // 14~16SQ
    } else if area_sq <= 26.5 {
        ("22", "M8", 16.0, 11.4, 14.0, 1.6, None) // 22~25SQ
    } else if area_sq <= 42.5 {
        ("38", "M8", 16.0, 13.4, 16.0, 1.8, None) // 35~38SQ
    } else if area_sq <= 72.0 {
        ("60", "M10", 22.0, 16.5, 19.0, 2.3, None) // 50~70SQ
    } else if area_sq <= 105.0 {
        ("100", "M12", 24.0, 20.8, 23.0, 2.8, None) // 95~100SQ
    } else if area_sq <= 155.0 {
        ("150", "M12", 29.0, 25.4, 26.0, 3.4, None) // 120~150SQ
    } else if area_sq <= 205.0 {
        ("200", "M12", 32.0, 28.6, 29.0, 3.8, None) // 185~200SQ
    } else {
        ("250", "M16", 38.0, 32.8, 32.0, 4.2, None) // 240~250SQ
    };

    let (bolt_label, bolt_num, d2) = bolt_hole_from_code(bolt_override)
        .or_else(|| bolt_hole_from_code(def_bolt))
        .unwrap_or(("M4", "4", 4.3));

    // 선택한 볼트 홀 크기에 맞춰 링 외경 폭(B)이 항상 충분한 강도(최소 벽두께)를 갖도록 보정
    let min_wall = (base_t * 1.45).clamp(1.2, 7.0);
    let bolt_matched_b = match bolt_label {
        "M3" => 5.5,
        "M4" => 8.0,
        "M5" => 9.5,
        "M6" => 12.0,
        "M8" => 16.0,
        "M10" => 20.0,
        "M12" => 24.0,
        "M16" => 32.0,
        _ => def_b,
    };
    let ring_b = def_b.max(bolt_matched_b).max(d2 + 2.0 * min_wall);
    let barrel_od = base_d.max(core_od_mm * 1.12);
    let prefix = if is_fork { "JOY" } else { "JOR" };

    JorRingSpec {
        model_code: format!("{prefix} {series}-{bolt_num}"),
        series_size: series,
        bolt_label,
        bolt_hole_d2_mm: d2,
        ring_width_b_mm: (ring_b * 10.0).round() / 10.0,
        barrel_od_mm: (barrel_od * 10.0).round() / 10.0,
        barrel_len_e_mm: base_e,
        plate_t_mm: base_t,
        insulated_collar_color: ins_col,
    }
}

/// 전선 단면적(SQ)·외경에 맞춰 전오전기 **JOV(절연 핀단자, <=5.5SQ)** / **JOP(비절연 대용량 핀단자, 8SQ~240SQ)** 치수를 반환합니다.
pub fn resolve_jop_pin_spec(area_sq: f64, core_od_mm: f64) -> JopPinSpec {
    let (code, pin_d, pin_f, base_d, base_e, ins_col): (
        &'static str,
        f64,
        f64,
        f64,
        f64,
        Option<&'static str>,
    ) = if area_sq <= 1.65 {
        ("JOV 1.25", 1.9, 10.0, 4.2, 10.0, Some("#d93025"))
    } else if area_sq <= 2.65 {
        ("JOV 2", 1.9, 11.0, 4.8, 10.5, Some("#1a73e8"))
    } else if area_sq <= 6.6 {
        ("JOV 5.5", 2.5, 12.0, 6.6, 12.5, Some("#f4b400"))
    } else if area_sq <= 10.5 {
        ("JOP 8", 3.6, 13.0, 7.2, 11.0, None)
    } else if area_sq <= 16.8 {
        ("JOP 14", 4.8, 15.0, 9.0, 13.0, None)
    } else if area_sq <= 26.5 {
        ("JOP 22", 6.0, 17.0, 11.4, 14.0, None)
    } else if area_sq <= 42.5 {
        ("JOP 38", 7.5, 19.0, 13.4, 16.0, None)
    } else if area_sq <= 72.0 {
        ("JOP 60", 9.5, 21.0, 16.5, 19.0, None)
    } else if area_sq <= 105.0 {
        ("JOP 100", 12.0, 23.0, 20.8, 23.0, None)
    } else if area_sq <= 155.0 {
        ("JOP 150", 14.5, 25.0, 25.4, 26.0, None)
    } else if area_sq <= 205.0 {
        ("JOP 200", 16.5, 27.0, 28.6, 29.0, None)
    } else {
        ("JOP 250", 18.5, 29.0, 32.8, 32.0, None)
    };

    JopPinSpec {
        model_code: code.to_string(),
        pin_od_mm: pin_d,
        pin_len_f_mm: pin_f,
        collar_od_mm: (base_d.max(core_od_mm * 1.16) * 10.0).round() / 10.0,
        collar_len_e_mm: base_e,
        insulated_collar_color: ins_col,
    }
}

/// 전선 굵기(`area_sq`, `core_od_mm`)와 선택된 끝단 단자(`finish`, `bolt_size`)에 맞춰
/// 실무에 적당한 기본 탈피 길이(mm, 0.5mm 단위 반올림)를 자동 산출합니다.
pub fn compute_auto_strip_length_mm(
    area_sq: f64,
    core_od_mm: f64,
    finish: &str,
    bolt_size: &str,
) -> f64 {
    let raw = match finish {
        "ring_terminal" | "fork_terminal" => {
            let s = resolve_jor_ring_spec(area_sq, core_od_mm, bolt_size, finish == "fork_terminal");
            let ro = s.ring_width_b_mm * 0.5;
            let neck = (ro * 0.65).clamp(2.5, 14.0);
            (ro + neck * 0.55 + s.barrel_len_e_mm + core_od_mm * 0.85).clamp(10.0, 90.0)
        }
        "pin_terminal" => {
            let s = resolve_jop_pin_spec(area_sq, core_od_mm);
            (s.pin_len_f_mm + s.collar_len_e_mm * 0.85 + core_od_mm * 0.5).clamp(12.0, 75.0)
        }
        _ => (core_od_mm * 3.5).clamp(8.0, 65.0),
    };
    (raw * 2.0).round() / 2.0
}

/// 끝단 단자 개별 지정(`terminal_end_finish`)이 `"same"` 또는 빈 값이면 시작단(`start_finish`)을 따릅니다.
pub fn resolve_effective_end_finish<'a>(start_finish: &'a str, end_finish: &'a str) -> &'a str {
    let e = end_finish.trim();
    if e.is_empty() || e == "same" {
        start_finish
    } else {
        e
    }
}

/// BOM/로그용 단자 품명·형번 라벨을 생성합니다 (예: `전오 JOR 38-8`, `전오 JOV 1.25`, `압착페룰`).
pub fn format_terminal_label(
    finish: &str,
    area_sq: f64,
    core_od_mm: f64,
    bolt_size: &str,
) -> String {
    match finish {
        "ring_terminal" => {
            let s = resolve_jor_ring_spec(area_sq, core_od_mm, bolt_size, false);
            format!("전오 {}", s.model_code)
        }
        "fork_terminal" => {
            let s = resolve_jor_ring_spec(area_sq, core_od_mm, bolt_size, true);
            format!("전오 {}", s.model_code)
        }
        "pin_terminal" => {
            let s = resolve_jop_pin_spec(area_sq, core_od_mm);
            format!("전오 {}", s.model_code)
        }
        "ferrule" => "압착페룰".to_string(),
        "bare_copper" => "구리노출".to_string(),
        "crimp_sleeve" => "황동슬리브".to_string(),
        "vg95234_straight" => "VG95234(스트레이트)".to_string(),
        "vg95234_angle90" => "VG95234(90°앵글)".to_string(),
        _ => "없음".to_string(),
    }
}

pub fn is_vg95234_finish(finish: &str) -> bool {
    matches!(finish, "vg95234_straight" | "vg95234_angle90")
}

/// 케이블 외경(mm)에 맞춰 적당한 DIN VG95234 쉘 사이즈 코드를 자동 선택합니다.
pub fn auto_vg95234_shell_for_od(bundle_od_mm: f64) -> &'static str {
    if bundle_od_mm <= 6.5 {
        "10SL"
    } else if bundle_od_mm <= 9.0 {
        "14S"
    } else if bundle_od_mm <= 11.5 {
        "16S"
    } else if bundle_od_mm <= 14.5 {
        "18"
    } else if bundle_od_mm <= 17.5 {
        "20"
    } else if bundle_od_mm <= 20.5 {
        "22"
    } else if bundle_od_mm <= 24.0 {
        "24"
    } else if bundle_od_mm <= 29.0 {
        "28"
    } else if bundle_od_mm <= 35.0 {
        "32"
    } else {
        "36"
    }
}

/// 원형 다심 묶음 외경 간이 근사식: count == 1이면 단선 외경, 이상이면 d * 1.15 * sqrt(n)
pub fn calc_bundle_od(single_od_mm: f64, count: u32) -> f64 {
    if count <= 1 {
        single_od_mm
    } else {
        single_od_mm * 1.15 * (count as f64).sqrt()
    }
}

/// 하네스 예상 총 중량(g)을 계산합니다 (심선 총 중량 + PVC 외피 중량 근사).
pub fn estimate_harness_weight_g(
    wire_spec_id: &str,
    wire_count: u32,
    jacket_od_mm: f64,
    core_od_mm: f64,
    cut_length_mm: f64,
    has_jacket: bool,
) -> (f64, f64) {
    let n = wire_count.max(1) as f64;
    let len_m = (cut_length_mm / 1000.0).max(0.0);
    let single_g_per_m = find_wire_resolved(wire_spec_id)
        .map(|w| w.weight_g_per_m)
        .unwrap_or_else(|| {
            let area_mm2 = std::f64::consts::FRAC_PI_4 * core_od_mm * core_od_mm;
            area_mm2 * 3.2
        });
    let cores_g_per_m = single_g_per_m * n;
    let jacket_g_per_m = if has_jacket && jacket_od_mm > core_od_mm {
        let inner_d = (jacket_od_mm - 1.6).max(core_od_mm);
        let ring_mm2 = std::f64::consts::FRAC_PI_4 * (jacket_od_mm * jacket_od_mm - inner_d * inner_d).max(0.0);
        ring_mm2 * 1.38
    } else {
        0.0
    };
    let total_g_per_m = cores_g_per_m + jacket_g_per_m;
    let total_g = total_g_per_m * len_m;
    ((total_g_per_m * 10.0).round() / 10.0, (total_g * 10.0).round() / 10.0)
}

/// 직선거리·목표길이·추정 최소 굽힘 반경을 종합해 배치 적합성 판정
pub fn evaluate_feasibility(
    target_len_mm: f64,
    straight_dist_mm: f64,
    est_min_r_mm: Option<f64>,
    od_mm: f64,
    req_r_mm: f64,
) -> (&'static str, &'static str, &'static str) {
    let length_status = if target_len_mm <= 0.0 || straight_dist_mm <= 0.0 {
        "OK"
    } else if target_len_mm < straight_dist_mm {
        "TOO_SHORT"
    } else if target_len_mm < straight_dist_mm * 1.03 {
        "TIGHT_SLACK"
    } else {
        "OK"
    };

    let bend_status = match est_min_r_mm {
        None => "OK",
        Some(r) if r < od_mm * 0.5 => "COLLISION_RISK",
        Some(r) if r < req_r_mm => "TIGHT_BEND",
        Some(_) => "OK",
    };

    let overall_status = if length_status == "TOO_SHORT" || bend_status == "COLLISION_RISK" {
        "NG"
    } else if length_status == "TIGHT_SLACK" || bend_status == "TIGHT_BEND" {
        "WARN"
    } else {
        "PASS"
    };

    (length_status, bend_status, overall_status)
}

/// `x-solidcraft-swatch` 색상 키를 표준 RGB Hex로 변환합니다 (`auto`/미지정은 `None`).
pub fn resolve_swatch_color_hex(color_name: &str) -> Option<&'static str> {
    match color_name.trim().to_ascii_lowercase().as_str() {
        "black" | "bk" => Some("#232830"),
        "gray" | "grey" | "gy" => Some("#7a828c"),
        "white" | "wh" => Some("#f1f3f4"),
        "red" | "rd" => Some("#d93025"),
        "orange" | "og" => Some("#f97316"),
        "yellow" | "yl" => Some("#f4b400"),
        "green" | "gn" => Some("#1e8e3e"),
        "blue" | "bl" => Some("#1a73e8"),
        "purple" | "violet" | "pu" => Some("#8430ce"),
        "brown" | "br" => Some("#795548"),
        "pink" | "pk" => Some("#e91e63"),
        "sky" | "sb" => Some("#03a9f4"),
        _ => None,
    }
}

// ============================================================================
// 사용자 커스텀 전선 규격 관리 엔트리 (`manage-wire-specs`, user-storage@0.1)
// ============================================================================

#[derive(Debug, Deserialize)]
struct ManageSpecsParams {
    #[serde(default = "default_list_action")]
    action: String,
    #[serde(default)]
    spec_id: String,
    #[serde(default)]
    label: String,
    #[serde(default = "default_spec_od")]
    od_mm: f64,
    #[serde(default = "default_fixed_m")]
    fixed_bend_mult: f64,
    #[serde(default = "default_flex_m")]
    flexible_bend_mult: f64,
    #[serde(default = "default_weight")]
    weight_g_per_m: f64,
    #[serde(default = "default_amp")]
    ampacity_a: f64,
    #[serde(default)]
    shielded: bool,
}

fn default_list_action() -> String { "list".to_string() }
fn default_spec_od() -> f64 { 2.8 }
fn default_fixed_m() -> f64 { 5.0 }
fn default_flex_m() -> f64 { 8.0 }
fn default_weight() -> f64 { 18.0 }
fn default_amp() -> f64 { 15.0 }

pub(crate) fn update_manage_specs_dialog(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let action = vals.get("action").and_then(|v| v.as_str()).unwrap_or("add_or_update");
    let custom = load_custom_wire_specs();
    let msg = if custom.is_empty() {
        format!("기본 규격 {}종 내장(0.5~240SQ) | 커스텀 없음", WIRE_TABLE.len())
    } else {
        let names: Vec<String> = custom
            .iter()
            .map(|c| format!("{}[Ø{:.1}mm,{:.0}g/m]", c.id, c.od_mm, c.weight_g_per_m))
            .collect();
        format!(
            "기본 {}종 + 커스텀 {}종: {}",
            WIRE_TABLE.len(),
            custom.len(),
            names.join(", ")
        )
    };
    let is_add = action == "add_or_update";
    let show_id = matches!(action, "add_or_update" | "delete");
    let mut patch = serde_json::Map::new();
    patch.insert("saved_specs_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 280) }));
    patch.insert("spec_id".to_string(), json!({ "visible": show_id }));
    for k in ["label", "od_mm", "fixed_bend_mult", "flexible_bend_mult", "weight_g_per_m", "ampacity_a", "shielded"] {
        patch.insert(k.to_string(), json!({ "visible": is_add }));
    }
    Ok(Value::Object(patch).to_string())
}

pub(crate) fn execute_manage_specs(params: &str) -> Result<String, PluginError> {
    let p: ManageSpecsParams = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;

    let mut list = load_custom_wire_specs();
    match p.action.as_str() {
        "add_or_update" => {
            let sid = p.spec_id.trim().to_string();
            if sid.is_empty() || sid.len() > 48 || sid.chars().any(|c| c.is_control() || c.is_whitespace()) {
                return Err(invalid_input("spec_id", "공백 없는 영문/숫자/_/- 규격 ID를 입력해 주세요 (예: robot_6c_0.5sq)."));
            }
            if !p.od_mm.is_finite() || p.od_mm < 0.3 || p.od_mm > 100.0 {
                return Err(invalid_input("od_mm", "단선 외경은 0.3~100 mm 범위여야 합니다."));
            }
            let lbl = if p.label.trim().is_empty() { sid.clone() } else { p.label.trim().to_string() };
            let est_sq = (std::f64::consts::FRAC_PI_4 * (p.od_mm * 0.70).powi(2)).clamp(0.25, 240.0);
            let rec = ResolvedWireSpec {
                id: sid.clone(),
                label: lbl,
                area_sq: (est_sq * 100.0).round() / 100.0,
                od_mm: p.od_mm,
                fixed_bend_mult: p.fixed_bend_mult.clamp(1.0, 30.0),
                flexible_bend_mult: p.flexible_bend_mult.clamp(1.0, 40.0),
                weight_g_per_m: p.weight_g_per_m.clamp(0.1, 5000.0),
                ampacity_a: p.ampacity_a.clamp(0.1, 1000.0),
                shielded: p.shielded,
            };
            if let Some(slot) = list.iter_mut().find(|c| c.id.eq_ignore_ascii_case(&sid)) {
                *slot = rec.clone();
            } else {
                list.push(rec.clone());
            }
            let raw = serde_json::to_string(&list).unwrap_or_else(|_| "[]".to_string());
            host::user_storage_set(USER_SPECS_KEY, &raw)?;
            log_msg(
                Level::Info,
                &format!(
                    "[WireSpecs] 커스텀 규격 저장 완료: {} ({}) Ø{:.2}mm, {:.1}g/m, {:.1}A",
                    rec.id, rec.label, rec.od_mm, rec.weight_g_per_m, rec.ampacity_a
                ),
            );
            Ok(json!({
                "status": "ok",
                "action": "add_or_update",
                "spec": rec,
                "custom_count": list.len()
            })
            .to_string())
        }
        "delete" => {
            let sid = p.spec_id.trim();
            if sid.is_empty() {
                return Err(invalid_input("spec_id", "삭제할 커스텀 규격 ID를 입력해 주세요."));
            }
            let before = list.len();
            list.retain(|c| !c.id.eq_ignore_ascii_case(sid));
            if list.len() == before {
                return Err(invalid_input("spec_id", format!("저장된 커스텀 규격을 찾을 수 없습니다: {sid}")));
            }
            let raw = serde_json::to_string(&list).unwrap_or_else(|_| "[]".to_string());
            host::user_storage_set(USER_SPECS_KEY, &raw)?;
            log_msg(Level::Info, &format!("[WireSpecs] 커스텀 규격 삭제 완료: {sid}"));
            Ok(json!({
                "status": "ok",
                "action": "delete",
                "deleted_id": sid,
                "custom_count": list.len()
            })
            .to_string())
        }
        _ => {
            let builtin: Vec<Value> = WIRE_TABLE
                .iter()
                .map(|w| {
                    json!({
                        "id": w.id,
                        "label": w.label,
                        "area_sq": w.area_sq,
                        "od_mm": w.od_mm,
                        "weight_g_per_m": w.weight_g_per_m,
                        "ampacity_a": w.ampacity_a,
                        "shielded": w.shielded
                    })
                })
                .collect();
            log_msg(
                Level::Info,
                &format!(
                    "[WireSpecs] 기본 규격 {}종(0.5~240SQ), 사용자 커스텀 {}종 등록됨.",
                    builtin.len(),
                    list.len()
                ),
            );
            Ok(json!({
                "status": "ok",
                "action": "list",
                "builtin_count": builtin.len(),
                "custom_count": list.len(),
                "custom_specs": list,
                "builtin_specs": builtin
            })
            .to_string())
        }
    }
}
