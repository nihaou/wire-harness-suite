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
    /// 도체 최고 허용 온도(°C). 이전 버전에서 등록한 커스텀 규격은 PVC(70°C)로 봅니다.
    #[serde(default = "default_max_temp_c")]
    pub max_temp_c: f64,
}

fn default_max_temp_c() -> f64 { 70.0 }

/// 내장 규격의 도체 최고 허용 온도(°C). 등급이 여러 가지거나 분명하지 않은 전선은 낮은 쪽을 씁니다.
fn builtin_max_temp_c(w: &WireSpec) -> f64 {
    match w.cable_family {
        "HIV" => 75.0,
        "UL1007" | "UL1061" | "AVSS" | "Robot" => 80.0,
        "CV" => 90.0,
        "UL1015" | "FLRY" => 105.0,
        "MIL22759" => 150.0,
        "Silicone" | "Teflon" => 200.0,
        // PTFE 절연 동축(RG-316/142)만 고온용이고, 나머지는 PE 절연입니다.
        "Coax" if matches!(w.id, "coax_rg316" | "coax_rg142") => 200.0,
        // KIV, VCTF, CVV, CVVS, LIYCY, AWG 범용, 일반 동축
        _ => 70.0,
    }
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
    // 1. KIV — 제어반·동력 비닐절연전선 (KS C IEC 60227-3, 0.3 ~ 240SQ, 27규격)
    WireSpec { id: "kiv_0.3sq",  cable_family: "KIV", label: "KIV 0.3SQ",  area_sq: 0.3,   od_mm: 1.9,  fixed_bend_mult: 4.0, flexible_bend_mult: 6.0,  kernel_min_mult: 0.5, weight_g_per_m: 6.2,    ampacity_a: 5.0,   shielded: false },
    WireSpec { id: "kiv_0.5sq",  cable_family: "KIV", label: "KIV 0.5SQ",  area_sq: 0.5,   od_mm: 2.2,  fixed_bend_mult: 4.0, flexible_bend_mult: 6.0,  kernel_min_mult: 0.5, weight_g_per_m: 9.0,    ampacity_a: 7.0,   shielded: false },
    WireSpec { id: "kiv_0.75sq", cable_family: "KIV", label: "KIV 0.75SQ", area_sq: 0.75,  od_mm: 2.4,  fixed_bend_mult: 4.0, flexible_bend_mult: 6.0,  kernel_min_mult: 0.5, weight_g_per_m: 12.0,   ampacity_a: 11.0,  shielded: false },
    WireSpec { id: "kiv_1.25sq", cable_family: "KIV", label: "KIV 1.25SQ", area_sq: 1.25,  od_mm: 2.8,  fixed_bend_mult: 4.0, flexible_bend_mult: 6.0,  kernel_min_mult: 0.5, weight_g_per_m: 17.5,   ampacity_a: 16.0,  shielded: false },
    WireSpec { id: "kiv_1.5sq",  cable_family: "KIV", label: "KIV 1.5SQ",  area_sq: 1.5,   od_mm: 3.0,  fixed_bend_mult: 4.0, flexible_bend_mult: 6.0,  kernel_min_mult: 0.5, weight_g_per_m: 20.0,   ampacity_a: 19.0,  shielded: false },
    WireSpec { id: "kiv_2.0sq",  cable_family: "KIV", label: "KIV 2.0SQ",  area_sq: 2.0,   od_mm: 3.3,  fixed_bend_mult: 4.5, flexible_bend_mult: 7.0,  kernel_min_mult: 0.5, weight_g_per_m: 26.0,   ampacity_a: 23.0,  shielded: false },
    WireSpec { id: "kiv_2.5sq",  cable_family: "KIV", label: "KIV 2.5SQ",  area_sq: 2.5,   od_mm: 3.6,  fixed_bend_mult: 5.0, flexible_bend_mult: 7.0,  kernel_min_mult: 0.5, weight_g_per_m: 31.0,   ampacity_a: 27.0,  shielded: false },
    WireSpec { id: "kiv_3.5sq",  cable_family: "KIV", label: "KIV 3.5SQ",  area_sq: 3.5,   od_mm: 4.0,  fixed_bend_mult: 5.5, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 42.0,   ampacity_a: 33.0,  shielded: false },
    WireSpec { id: "kiv_4.0sq",  cable_family: "KIV", label: "KIV 4.0SQ",  area_sq: 4.0,   od_mm: 4.2,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 48.0,   ampacity_a: 37.0,  shielded: false },
    WireSpec { id: "kiv_5.5sq",  cable_family: "KIV", label: "KIV 5.5SQ",  area_sq: 5.5,   od_mm: 4.8,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 72.0,   ampacity_a: 39.0,  shielded: false },
    WireSpec { id: "kiv_6sq",    cable_family: "KIV", label: "KIV 6SQ",    area_sq: 6.0,   od_mm: 5.0,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 80.0,   ampacity_a: 41.0,  shielded: false },
    WireSpec { id: "kiv_8sq",    cable_family: "KIV", label: "KIV 8SQ",    area_sq: 8.0,   od_mm: 5.8,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 105.0,  ampacity_a: 49.0,  shielded: false },
    WireSpec { id: "kiv_10sq",   cable_family: "KIV", label: "KIV 10SQ",   area_sq: 10.0,  od_mm: 6.3,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 130.0,  ampacity_a: 57.0,  shielded: false },
    WireSpec { id: "kiv_14sq",   cable_family: "KIV", label: "KIV 14SQ",   area_sq: 14.0,  od_mm: 7.3,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 155.0,  ampacity_a: 68.0,  shielded: false },
    WireSpec { id: "kiv_16sq",   cable_family: "KIV", label: "KIV 16SQ",   area_sq: 16.0,  od_mm: 7.8,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 169.0,  ampacity_a: 76.0,  shielded: false },
    WireSpec { id: "kiv_22sq",   cable_family: "KIV", label: "KIV 22SQ",   area_sq: 22.0,  od_mm: 9.1,  fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 235.0,  ampacity_a: 93.0,  shielded: false },
    WireSpec { id: "kiv_25sq",   cable_family: "KIV", label: "KIV 25SQ",   area_sq: 25.0,  od_mm: 9.7,  fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 262.0,  ampacity_a: 101.0, shielded: false },
    WireSpec { id: "kiv_35sq",   cable_family: "KIV", label: "KIV 35SQ",   area_sq: 35.0,  od_mm: 11.0, fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 357.0,  ampacity_a: 125.0, shielded: false },
    WireSpec { id: "kiv_38sq",   cable_family: "KIV", label: "KIV 38SQ",   area_sq: 38.0,  od_mm: 11.6, fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 390.0,  ampacity_a: 133.0, shielded: false },
    WireSpec { id: "kiv_50sq",   cable_family: "KIV", label: "KIV 50SQ",   area_sq: 50.0,  od_mm: 12.9, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 508.0,  ampacity_a: 151.0, shielded: false },
    WireSpec { id: "kiv_60sq",   cable_family: "KIV", label: "KIV 60SQ",   area_sq: 60.0,  od_mm: 14.0, fixed_bend_mult: 7.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 610.0,  ampacity_a: 175.0, shielded: false },
    WireSpec { id: "kiv_70sq",   cable_family: "KIV", label: "KIV 70SQ",   area_sq: 70.0,  od_mm: 14.8, fixed_bend_mult: 7.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 697.0,  ampacity_a: 192.0, shielded: false },
    WireSpec { id: "kiv_95sq",   cable_family: "KIV", label: "KIV 95SQ",   area_sq: 95.0,  od_mm: 17.0, fixed_bend_mult: 7.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 944.0,  ampacity_a: 232.0, shielded: false },
    WireSpec { id: "kiv_120sq",  cable_family: "KIV", label: "KIV 120SQ",  area_sq: 120.0, od_mm: 18.8, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 1178.0, ampacity_a: 269.0, shielded: false },
    WireSpec { id: "kiv_150sq",  cable_family: "KIV", label: "KIV 150SQ",  area_sq: 150.0, od_mm: 21.2, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 1475.0, ampacity_a: 344.0, shielded: false },
    WireSpec { id: "kiv_185sq",  cable_family: "KIV", label: "KIV 185SQ",  area_sq: 185.0, od_mm: 23.3, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 1817.0, ampacity_a: 392.0, shielded: false },
    WireSpec { id: "kiv_240sq",  cable_family: "KIV", label: "KIV 240SQ",  area_sq: 240.0, od_mm: 26.5, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 2350.0, ampacity_a: 461.0, shielded: false },

    // 2. HIV — 75℃ 내열 비닐절연전선 (배전반·분전반 간선, 11규격)
    WireSpec { id: "hiv_1.5sq",  cable_family: "HIV", label: "HIV 1.5SQ",  area_sq: 1.5,   od_mm: 3.0,  fixed_bend_mult: 5.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 21.0,   ampacity_a: 21.0,  shielded: false },
    WireSpec { id: "hiv_2.5sq",  cable_family: "HIV", label: "HIV 2.5SQ",  area_sq: 2.5,   od_mm: 3.6,  fixed_bend_mult: 5.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 32.0,   ampacity_a: 29.0,  shielded: false },
    WireSpec { id: "hiv_4.0sq",  cable_family: "HIV", label: "HIV 4.0SQ",  area_sq: 4.0,   od_mm: 4.2,  fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 49.0,   ampacity_a: 39.0,  shielded: false },
    WireSpec { id: "hiv_6sq",    cable_family: "HIV", label: "HIV 6SQ",    area_sq: 6.0,   od_mm: 4.9,  fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 72.0,   ampacity_a: 48.0,  shielded: false },
    WireSpec { id: "hiv_10sq",   cable_family: "HIV", label: "HIV 10SQ",   area_sq: 10.0,  od_mm: 6.1,  fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 118.0,  ampacity_a: 66.0,  shielded: false },
    WireSpec { id: "hiv_16sq",   cable_family: "HIV", label: "HIV 16SQ",   area_sq: 16.0,  od_mm: 7.4,  fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 175.0,  ampacity_a: 88.0,  shielded: false },
    WireSpec { id: "hiv_25sq",   cable_family: "HIV", label: "HIV 25SQ",   area_sq: 25.0,  od_mm: 9.3,  fixed_bend_mult: 7.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 268.0,  ampacity_a: 116.0, shielded: false },
    WireSpec { id: "hiv_35sq",   cable_family: "HIV", label: "HIV 35SQ",   area_sq: 35.0,  od_mm: 10.6, fixed_bend_mult: 7.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 362.0,  ampacity_a: 144.0, shielded: false },
    WireSpec { id: "hiv_50sq",   cable_family: "HIV", label: "HIV 50SQ",   area_sq: 50.0,  od_mm: 12.5, fixed_bend_mult: 7.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 515.0,  ampacity_a: 175.0, shielded: false },
    WireSpec { id: "hiv_70sq",   cable_family: "HIV", label: "HIV 70SQ",   area_sq: 70.0,  od_mm: 14.3, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 705.0,  ampacity_a: 222.0, shielded: false },
    WireSpec { id: "hiv_95sq",   cable_family: "HIV", label: "HIV 95SQ",   area_sq: 95.0,  od_mm: 16.5, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 955.0,  ampacity_a: 268.0, shielded: false },

    // 3. VCTF — 비닐 캡타이어 유연 케이블 (KS/JIS, 8규격)
    WireSpec { id: "vctf_0.5sq",  cable_family: "VCTF", label: "VCTF 0.5SQ",  area_sq: 0.5,  od_mm: 5.2, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 36.0,  ampacity_a: 5.0,  shielded: false },
    WireSpec { id: "vctf_0.75sq", cable_family: "VCTF", label: "VCTF 0.75SQ", area_sq: 0.75, od_mm: 5.8, fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 45.0,  ampacity_a: 7.0,  shielded: false },
    WireSpec { id: "vctf_1.25sq", cable_family: "VCTF", label: "VCTF 1.25SQ", area_sq: 1.25, od_mm: 6.6, fixed_bend_mult: 6.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 62.0,  ampacity_a: 12.0, shielded: false },
    WireSpec { id: "vctf_1.5sq",  cable_family: "VCTF", label: "VCTF 1.5SQ",  area_sq: 1.5,  od_mm: 7.0, fixed_bend_mult: 6.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 72.0,  ampacity_a: 14.0, shielded: false },
    WireSpec { id: "vctf_2.0sq",  cable_family: "VCTF", label: "VCTF 2.0SQ",  area_sq: 2.0,  od_mm: 7.8, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 88.0,  ampacity_a: 17.0, shielded: false },
    WireSpec { id: "vctf_2.5sq",  cable_family: "VCTF", label: "VCTF 2.5SQ",  area_sq: 2.5,  od_mm: 8.4, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 106.0, ampacity_a: 20.0, shielded: false },
    WireSpec { id: "vctf_3.5sq",  cable_family: "VCTF", label: "VCTF 3.5SQ",  area_sq: 3.5,  od_mm: 9.6, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 145.0, ampacity_a: 25.0, shielded: false },
    WireSpec { id: "vctf_5.5sq",  cable_family: "VCTF", label: "VCTF 5.5SQ",  area_sq: 5.5,  od_mm: 11.2, fixed_bend_mult: 7.0, flexible_bend_mult: 11.0, kernel_min_mult: 0.5, weight_g_per_m: 205.0, ampacity_a: 35.0, shielded: false },

    // 4. CV / TFR-CV — 600V 가교폴리에틸렌(XLPE) 동력·난연 케이블 (12규격)
    WireSpec { id: "cv_1.5sq",   cable_family: "CV", label: "TFR-CV 1.5SQ",  area_sq: 1.5,   od_mm: 5.5,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 44.0,   ampacity_a: 24.0,  shielded: false },
    WireSpec { id: "cv_2.5sq",   cable_family: "CV", label: "TFR-CV 2.5SQ",  area_sq: 2.5,   od_mm: 6.0,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 58.0,   ampacity_a: 33.0,  shielded: false },
    WireSpec { id: "cv_4.0sq",   cable_family: "CV", label: "TFR-CV 4.0SQ",  area_sq: 4.0,   od_mm: 6.6,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 76.0,   ampacity_a: 45.0,  shielded: false },
    WireSpec { id: "cv_6sq",     cable_family: "CV", label: "TFR-CV 6SQ",    area_sq: 6.0,   od_mm: 7.2,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 98.0,   ampacity_a: 58.0,  shielded: false },
    WireSpec { id: "cv_10sq",    cable_family: "CV", label: "TFR-CV 10SQ",   area_sq: 10.0,  od_mm: 8.2,  fixed_bend_mult: 7.0, flexible_bend_mult: 11.0, kernel_min_mult: 0.5, weight_g_per_m: 145.0,  ampacity_a: 80.0,  shielded: false },
    WireSpec { id: "cv_16sq",    cable_family: "CV", label: "TFR-CV 16SQ",   area_sq: 16.0,  od_mm: 9.3,  fixed_bend_mult: 7.0, flexible_bend_mult: 11.0, kernel_min_mult: 0.5, weight_g_per_m: 205.0,  ampacity_a: 107.0, shielded: false },
    WireSpec { id: "cv_25sq",    cable_family: "CV", label: "TFR-CV 25SQ",   area_sq: 25.0,  od_mm: 11.0, fixed_bend_mult: 7.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 300.0,  ampacity_a: 138.0, shielded: false },
    WireSpec { id: "cv_35sq",    cable_family: "CV", label: "TFR-CV 35SQ",   area_sq: 35.0,  od_mm: 12.2, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 398.0,  ampacity_a: 169.0, shielded: false },
    WireSpec { id: "cv_50sq",    cable_family: "CV", label: "TFR-CV 50SQ",   area_sq: 50.0,  od_mm: 13.8, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 540.0,  ampacity_a: 207.0, shielded: false },
    WireSpec { id: "cv_70sq",    cable_family: "CV", label: "TFR-CV 70SQ",   area_sq: 70.0,  od_mm: 15.8, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 745.0,  ampacity_a: 268.0, shielded: false },
    WireSpec { id: "cv_95sq",    cable_family: "CV", label: "TFR-CV 95SQ",   area_sq: 95.0,  od_mm: 17.8, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 990.0,  ampacity_a: 328.0, shielded: false },
    WireSpec { id: "cv_120sq",   cable_family: "CV", label: "TFR-CV 120SQ",  area_sq: 120.0, od_mm: 19.6, fixed_bend_mult: 9.0, flexible_bend_mult: 14.0, kernel_min_mult: 0.5, weight_g_per_m: 1240.0, ampacity_a: 382.0, shielded: false },

    // 5. CVV — 제어용 비닐절연 케이블 (비차폐, 6규격)
    WireSpec { id: "cvv_0.75sq", cable_family: "CVV", label: "CVV 0.75SQ", area_sq: 0.75, od_mm: 2.4, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 13.5, ampacity_a: 10.0, shielded: false },
    WireSpec { id: "cvv_1.25sq", cable_family: "CVV", label: "CVV 1.25SQ", area_sq: 1.25, od_mm: 2.8, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 18.5, ampacity_a: 15.0, shielded: false },
    WireSpec { id: "cvv_1.5sq",  cable_family: "CVV", label: "CVV 1.5SQ",  area_sq: 1.5,  od_mm: 3.0, fixed_bend_mult: 5.5, flexible_bend_mult: 9.0, kernel_min_mult: 0.5, weight_g_per_m: 22.0, ampacity_a: 18.0, shielded: false },
    WireSpec { id: "cvv_2.0sq",  cable_family: "CVV", label: "CVV 2.0SQ",  area_sq: 2.0,  od_mm: 3.3, fixed_bend_mult: 6.0, flexible_bend_mult: 9.0, kernel_min_mult: 0.5, weight_g_per_m: 28.0, ampacity_a: 21.0, shielded: false },
    WireSpec { id: "cvv_2.5sq",  cable_family: "CVV", label: "CVV 2.5SQ",  area_sq: 2.5,  od_mm: 3.6, fixed_bend_mult: 6.0, flexible_bend_mult: 9.0, kernel_min_mult: 0.5, weight_g_per_m: 34.0, ampacity_a: 25.0, shielded: false },
    WireSpec { id: "cvv_4.0sq",  cable_family: "CVV", label: "CVV 4.0SQ",  area_sq: 4.0,  od_mm: 4.2, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 51.0, ampacity_a: 34.0, shielded: false },

    // 6. CVVS — 제어용 동테이프 차폐 케이블 (Shielded, 6규격)
    WireSpec { id: "cvvs_0.75sq", cable_family: "CVVS", label: "CVVS 0.75SQ(차폐)", area_sq: 0.75, od_mm: 2.5, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 16.5, ampacity_a: 10.0, shielded: true },
    WireSpec { id: "cvvs_1.25sq", cable_family: "CVVS", label: "CVVS 1.25SQ(차폐)", area_sq: 1.25, od_mm: 2.9, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 22.0, ampacity_a: 15.0, shielded: true },
    WireSpec { id: "cvvs_1.5sq",  cable_family: "CVVS", label: "CVVS 1.5SQ(차폐)",  area_sq: 1.5,  od_mm: 3.2, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 26.0, ampacity_a: 18.0, shielded: true },
    WireSpec { id: "cvvs_2.0sq",  cable_family: "CVVS", label: "CVVS 2.0SQ(차폐)",  area_sq: 2.0,  od_mm: 3.5, fixed_bend_mult: 6.5, flexible_bend_mult: 11.0, kernel_min_mult: 0.5, weight_g_per_m: 33.0, ampacity_a: 21.0, shielded: true },
    WireSpec { id: "cvvs_2.5sq",  cable_family: "CVVS", label: "CVVS 2.5SQ(차폐)",  area_sq: 2.5,  od_mm: 3.8, fixed_bend_mult: 6.5, flexible_bend_mult: 11.0, kernel_min_mult: 0.5, weight_g_per_m: 40.0, ampacity_a: 25.0, shielded: true },
    WireSpec { id: "cvvs_4.0sq",  cable_family: "CVVS", label: "CVVS 4.0SQ(차폐)",  area_sq: 4.0,  od_mm: 4.4, fixed_bend_mult: 7.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 58.0, ampacity_a: 34.0, shielded: true },

    // 7. UL1007 — 300V 80℃ 전자·제어기기 내부배선 (AWG30 ~ AWG16, 8규격)
    WireSpec { id: "ul1007_awg30", cable_family: "UL1007", label: "UL1007 AWG30", area_sq: 0.05, od_mm: 1.1, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 1.5,  ampacity_a: 0.9,  shielded: false },
    WireSpec { id: "ul1007_awg28", cable_family: "UL1007", label: "UL1007 AWG28", area_sq: 0.08, od_mm: 1.2, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 1.9,  ampacity_a: 1.4,  shielded: false },
    WireSpec { id: "ul1007_awg26", cable_family: "UL1007", label: "UL1007 AWG26", area_sq: 0.13, od_mm: 1.3, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 2.5,  ampacity_a: 2.2,  shielded: false },
    WireSpec { id: "ul1007_awg24", cable_family: "UL1007", label: "UL1007 AWG24", area_sq: 0.22, od_mm: 1.4, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 3.4,  ampacity_a: 3.5,  shielded: false },
    WireSpec { id: "ul1007_awg22", cable_family: "UL1007", label: "UL1007 AWG22", area_sq: 0.34, od_mm: 1.6, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 4.8,  ampacity_a: 5.0,  shielded: false },
    WireSpec { id: "ul1007_awg20", cable_family: "UL1007", label: "UL1007 AWG20", area_sq: 0.52, od_mm: 1.8, fixed_bend_mult: 4.0, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 7.0,  ampacity_a: 8.0,  shielded: false },
    WireSpec { id: "ul1007_awg18", cable_family: "UL1007", label: "UL1007 AWG18", area_sq: 0.82, od_mm: 2.1, fixed_bend_mult: 4.5, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 10.5, ampacity_a: 12.0, shielded: false },
    WireSpec { id: "ul1007_awg16", cable_family: "UL1007", label: "UL1007 AWG16", area_sq: 1.31, od_mm: 2.4, fixed_bend_mult: 4.5, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 15.5, ampacity_a: 17.0, shielded: false },

    // 8. UL1015 — 600V 105℃ 고내압 제어반·전원 배선 (AWG26 ~ AWG8, 10규격)
    WireSpec { id: "ul1015_awg26", cable_family: "UL1015", label: "UL1015 AWG26", area_sq: 0.13, od_mm: 2.1, fixed_bend_mult: 4.5, flexible_bend_mult: 7.0,  kernel_min_mult: 0.5, weight_g_per_m: 4.8,  ampacity_a: 2.5,  shielded: false },
    WireSpec { id: "ul1015_awg24", cable_family: "UL1015", label: "UL1015 AWG24", area_sq: 0.22, od_mm: 2.2, fixed_bend_mult: 4.5, flexible_bend_mult: 7.0,  kernel_min_mult: 0.5, weight_g_per_m: 5.8,  ampacity_a: 4.0,  shielded: false },
    WireSpec { id: "ul1015_awg22", cable_family: "UL1015", label: "UL1015 AWG22", area_sq: 0.34, od_mm: 2.4, fixed_bend_mult: 4.5, flexible_bend_mult: 7.5,  kernel_min_mult: 0.5, weight_g_per_m: 7.5,  ampacity_a: 6.0,  shielded: false },
    WireSpec { id: "ul1015_awg20", cable_family: "UL1015", label: "UL1015 AWG20", area_sq: 0.52, od_mm: 2.6, fixed_bend_mult: 4.5, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 9.8,  ampacity_a: 9.0,  shielded: false },
    WireSpec { id: "ul1015_awg18", cable_family: "UL1015", label: "UL1015 AWG18", area_sq: 0.82, od_mm: 2.8, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 13.5, ampacity_a: 13.0, shielded: false },
    WireSpec { id: "ul1015_awg16", cable_family: "UL1015", label: "UL1015 AWG16", area_sq: 1.31, od_mm: 3.1, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 19.0, ampacity_a: 18.0, shielded: false },
    WireSpec { id: "ul1015_awg14", cable_family: "UL1015", label: "UL1015 AWG14", area_sq: 2.08, od_mm: 3.5, fixed_bend_mult: 5.5, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 28.0, ampacity_a: 25.0, shielded: false },
    WireSpec { id: "ul1015_awg12", cable_family: "UL1015", label: "UL1015 AWG12", area_sq: 3.31, od_mm: 4.1, fixed_bend_mult: 5.5, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 41.0, ampacity_a: 33.0, shielded: false },
    WireSpec { id: "ul1015_awg10", cable_family: "UL1015", label: "UL1015 AWG10", area_sq: 5.26, od_mm: 4.9, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 63.0, ampacity_a: 45.0, shielded: false },
    WireSpec { id: "ul1015_awg8",  cable_family: "UL1015", label: "UL1015 AWG8",  area_sq: 8.37, od_mm: 6.4, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 104.0, ampacity_a: 65.0, shielded: false },

    // 9. UL1061 — 박육 SR-PVC 세경 신호·센서 배선 (300V 80℃, 8규격)
    WireSpec { id: "ul1061_awg30", cable_family: "UL1061", label: "UL1061 AWG30", area_sq: 0.05, od_mm: 0.80, fixed_bend_mult: 3.5, flexible_bend_mult: 5.5, kernel_min_mult: 0.5, weight_g_per_m: 1.0, ampacity_a: 0.8,  shielded: false },
    WireSpec { id: "ul1061_awg28", cable_family: "UL1061", label: "UL1061 AWG28", area_sq: 0.08, od_mm: 0.90, fixed_bend_mult: 3.5, flexible_bend_mult: 5.5, kernel_min_mult: 0.5, weight_g_per_m: 1.4, ampacity_a: 1.3,  shielded: false },
    WireSpec { id: "ul1061_awg26", cable_family: "UL1061", label: "UL1061 AWG26", area_sq: 0.13, od_mm: 1.00, fixed_bend_mult: 3.5, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 2.0, ampacity_a: 2.0,  shielded: false },
    WireSpec { id: "ul1061_awg24", cable_family: "UL1061", label: "UL1061 AWG24", area_sq: 0.22, od_mm: 1.15, fixed_bend_mult: 3.5, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 2.8, ampacity_a: 3.2,  shielded: false },
    WireSpec { id: "ul1061_awg22", cable_family: "UL1061", label: "UL1061 AWG22", area_sq: 0.34, od_mm: 1.30, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 4.1, ampacity_a: 4.8,  shielded: false },
    WireSpec { id: "ul1061_awg20", cable_family: "UL1061", label: "UL1061 AWG20", area_sq: 0.52, od_mm: 1.50, fixed_bend_mult: 4.0, flexible_bend_mult: 6.5, kernel_min_mult: 0.5, weight_g_per_m: 6.2, ampacity_a: 7.5,  shielded: false },
    WireSpec { id: "ul1061_awg18", cable_family: "UL1061", label: "UL1061 AWG18", area_sq: 0.82, od_mm: 1.75, fixed_bend_mult: 4.0, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 9.4, ampacity_a: 11.0, shielded: false },
    WireSpec { id: "ul1061_awg16", cable_family: "UL1061", label: "UL1061 AWG16", area_sq: 1.31, od_mm: 2.05, fixed_bend_mult: 4.5, flexible_bend_mult: 7.5, kernel_min_mult: 0.5, weight_g_per_m: 14.2, ampacity_a: 16.0, shielded: false },

    // 10. AWG — 범용 미국규격 하네스 단선 (AWG28 ~ AWG2/0, 16규격)
    WireSpec { id: "awg28",  cable_family: "AWG", label: "AWG 28",  area_sq: 0.08,  od_mm: 1.1,  fixed_bend_mult: 4.0, flexible_bend_mult: 7.0,  kernel_min_mult: 0.5, weight_g_per_m: 1.8,   ampacity_a: 1.4,   shielded: false },
    WireSpec { id: "awg26",  cable_family: "AWG", label: "AWG 26",  area_sq: 0.13,  od_mm: 1.3,  fixed_bend_mult: 4.0, flexible_bend_mult: 7.0,  kernel_min_mult: 0.5, weight_g_per_m: 2.6,   ampacity_a: 2.2,   shielded: false },
    WireSpec { id: "awg24",  cable_family: "AWG", label: "AWG 24",  area_sq: 0.22,  od_mm: 1.5,  fixed_bend_mult: 4.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 3.6,   ampacity_a: 3.5,   shielded: false },
    WireSpec { id: "awg22",  cable_family: "AWG", label: "AWG 22",  area_sq: 0.34,  od_mm: 1.7,  fixed_bend_mult: 4.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 5.2,   ampacity_a: 5.0,   shielded: false },
    WireSpec { id: "awg20",  cable_family: "AWG", label: "AWG 20",  area_sq: 0.52,  od_mm: 2.0,  fixed_bend_mult: 4.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 7.5,   ampacity_a: 8.0,   shielded: false },
    WireSpec { id: "awg18",  cable_family: "AWG", label: "AWG 18",  area_sq: 0.82,  od_mm: 2.5,  fixed_bend_mult: 5.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 12.0,  ampacity_a: 12.0,  shielded: false },
    WireSpec { id: "awg16",  cable_family: "AWG", label: "AWG 16",  area_sq: 1.31,  od_mm: 3.1,  fixed_bend_mult: 6.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 18.5,  ampacity_a: 18.0,  shielded: false },
    WireSpec { id: "awg14",  cable_family: "AWG", label: "AWG 14",  area_sq: 2.08,  od_mm: 3.5,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 27.0,  ampacity_a: 25.0,  shielded: false },
    WireSpec { id: "awg12",  cable_family: "AWG", label: "AWG 12",  area_sq: 3.31,  od_mm: 4.1,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 41.0,  ampacity_a: 33.0,  shielded: false },
    WireSpec { id: "awg10",  cable_family: "AWG", label: "AWG 10",  area_sq: 5.26,  od_mm: 4.9,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 64.0,  ampacity_a: 45.0,  shielded: false },
    WireSpec { id: "awg8",   cable_family: "AWG", label: "AWG 8",   area_sq: 8.37,  od_mm: 6.2,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 102.0, ampacity_a: 65.0,  shielded: false },
    WireSpec { id: "awg6",   cable_family: "AWG", label: "AWG 6",   area_sq: 13.3,  od_mm: 7.6,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 158.0, ampacity_a: 90.0,  shielded: false },
    WireSpec { id: "awg4",   cable_family: "AWG", label: "AWG 4",   area_sq: 21.2,  od_mm: 9.2,  fixed_bend_mult: 6.5, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 245.0, ampacity_a: 120.0, shielded: false },
    WireSpec { id: "awg2",   cable_family: "AWG", label: "AWG 2",   area_sq: 33.6,  od_mm: 11.2, fixed_bend_mult: 7.0, flexible_bend_mult: 11.0, kernel_min_mult: 0.5, weight_g_per_m: 380.0, ampacity_a: 165.0, shielded: false },
    WireSpec { id: "awg1_0", cable_family: "AWG", label: "AWG 1/0", area_sq: 53.5,  od_mm: 13.6, fixed_bend_mult: 7.0, flexible_bend_mult: 11.0, kernel_min_mult: 0.5, weight_g_per_m: 585.0, ampacity_a: 225.0, shielded: false },
    WireSpec { id: "awg2_0", cable_family: "AWG", label: "AWG 2/0", area_sq: 67.4,  od_mm: 15.2, fixed_bend_mult: 7.5, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 735.0, ampacity_a: 265.0, shielded: false },

    // 11. AVSS — 자동차용 박육 저압전선 (JIS D 6085 / JASO D 611, 8규격)
    WireSpec { id: "avss_0.3sq",  cable_family: "AVSS", label: "AVSS 0.3SQ",  area_sq: 0.3,  od_mm: 1.4, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 4.4,  ampacity_a: 8.0,  shielded: false },
    WireSpec { id: "avss_0.5sq",  cable_family: "AVSS", label: "AVSS 0.5SQ",  area_sq: 0.5,  od_mm: 1.6, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 6.6,  ampacity_a: 11.0, shielded: false },
    WireSpec { id: "avss_0.75sq", cable_family: "AVSS", label: "AVSS 0.75SQ", area_sq: 0.75, od_mm: 1.8, fixed_bend_mult: 4.0, flexible_bend_mult: 6.5, kernel_min_mult: 0.5, weight_g_per_m: 9.2,  ampacity_a: 14.0, shielded: false },
    WireSpec { id: "avss_0.85sq", cable_family: "AVSS", label: "AVSS 0.85SQ", area_sq: 0.85, od_mm: 1.9, fixed_bend_mult: 4.0, flexible_bend_mult: 6.5, kernel_min_mult: 0.5, weight_g_per_m: 10.4, ampacity_a: 15.0, shielded: false },
    WireSpec { id: "avss_1.25sq", cable_family: "AVSS", label: "AVSS 1.25SQ", area_sq: 1.25, od_mm: 2.1, fixed_bend_mult: 4.5, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 14.5, ampacity_a: 19.0, shielded: false },
    WireSpec { id: "avss_2.0sq",  cable_family: "AVSS", label: "AVSS 2.0SQ",  area_sq: 2.0,  od_mm: 2.6, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 22.5, ampacity_a: 27.0, shielded: false },
    WireSpec { id: "avss_3.0sq",  cable_family: "AVSS", label: "AVSS 3.0SQ",  area_sq: 3.0,  od_mm: 3.4, fixed_bend_mult: 5.5, flexible_bend_mult: 8.5, kernel_min_mult: 0.5, weight_g_per_m: 34.0, ampacity_a: 36.0, shielded: false },
    WireSpec { id: "avss_5.0sq",  cable_family: "AVSS", label: "AVSS 5.0SQ",  area_sq: 5.0,  od_mm: 4.4, fixed_bend_mult: 6.0, flexible_bend_mult: 9.0, kernel_min_mult: 0.5, weight_g_per_m: 56.0, ampacity_a: 49.0, shielded: false },

    // 12. FLRY — 유럽 자동차용 박육 PVC 전선 (DIN 72551 / ISO 6722, 8규격)
    WireSpec { id: "flry_0.35sq", cable_family: "FLRY", label: "FLRY 0.35SQ", area_sq: 0.35, od_mm: 1.3, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 4.5,  ampacity_a: 9.0,  shielded: false },
    WireSpec { id: "flry_0.5sq",  cable_family: "FLRY", label: "FLRY 0.5SQ",  area_sq: 0.5,  od_mm: 1.5, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 6.3,  ampacity_a: 11.5, shielded: false },
    WireSpec { id: "flry_0.75sq", cable_family: "FLRY", label: "FLRY 0.75SQ", area_sq: 0.75, od_mm: 1.8, fixed_bend_mult: 4.0, flexible_bend_mult: 6.5, kernel_min_mult: 0.5, weight_g_per_m: 9.0,  ampacity_a: 15.0, shielded: false },
    WireSpec { id: "flry_1.0sq",  cable_family: "FLRY", label: "FLRY 1.0SQ",  area_sq: 1.0,  od_mm: 2.0, fixed_bend_mult: 4.5, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 11.8, ampacity_a: 18.0, shielded: false },
    WireSpec { id: "flry_1.5sq",  cable_family: "FLRY", label: "FLRY 1.5SQ",  area_sq: 1.5,  od_mm: 2.3, fixed_bend_mult: 4.5, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 16.8, ampacity_a: 23.0, shielded: false },
    WireSpec { id: "flry_2.5sq",  cable_family: "FLRY", label: "FLRY 2.5SQ",  area_sq: 2.5,  od_mm: 2.9, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 27.5, ampacity_a: 31.0, shielded: false },
    WireSpec { id: "flry_4.0sq",  cable_family: "FLRY", label: "FLRY 4.0SQ",  area_sq: 4.0,  od_mm: 3.6, fixed_bend_mult: 5.5, flexible_bend_mult: 8.5, kernel_min_mult: 0.5, weight_g_per_m: 43.0, ampacity_a: 42.0, shielded: false },
    WireSpec { id: "flry_6.0sq",  cable_family: "FLRY", label: "FLRY 6.0SQ",  area_sq: 6.0,  od_mm: 4.3, fixed_bend_mult: 6.0, flexible_bend_mult: 9.0, kernel_min_mult: 0.5, weight_g_per_m: 64.0, ampacity_a: 54.0, shielded: false },

    // 13. Silicone — 고내열·초유연 실리콘 전선 (UL3135/3239, 200℃, 11규격)
    WireSpec { id: "silicone_awg26", cable_family: "Silicone", label: "Silicone AWG26", area_sq: 0.13, od_mm: 1.5, fixed_bend_mult: 2.5, flexible_bend_mult: 4.5, kernel_min_mult: 0.5, weight_g_per_m: 2.8,   ampacity_a: 3.0,   shielded: false },
    WireSpec { id: "silicone_awg24", cable_family: "Silicone", label: "Silicone AWG24", area_sq: 0.22, od_mm: 1.6, fixed_bend_mult: 2.5, flexible_bend_mult: 4.5, kernel_min_mult: 0.5, weight_g_per_m: 3.8,   ampacity_a: 5.0,   shielded: false },
    WireSpec { id: "silicone_awg22", cable_family: "Silicone", label: "Silicone AWG22", area_sq: 0.34, od_mm: 1.7, fixed_bend_mult: 2.5, flexible_bend_mult: 4.5, kernel_min_mult: 0.5, weight_g_per_m: 5.0,   ampacity_a: 7.5,   shielded: false },
    WireSpec { id: "silicone_awg20", cable_family: "Silicone", label: "Silicone AWG20", area_sq: 0.52, od_mm: 1.9, fixed_bend_mult: 3.0, flexible_bend_mult: 5.0, kernel_min_mult: 0.5, weight_g_per_m: 7.2,   ampacity_a: 11.0,  shielded: false },
    WireSpec { id: "silicone_awg18", cable_family: "Silicone", label: "Silicone AWG18", area_sq: 0.82, od_mm: 2.3, fixed_bend_mult: 3.0, flexible_bend_mult: 5.0, kernel_min_mult: 0.5, weight_g_per_m: 11.2,  ampacity_a: 16.0,  shielded: false },
    WireSpec { id: "silicone_awg16", cable_family: "Silicone", label: "Silicone AWG16", area_sq: 1.31, od_mm: 3.0, fixed_bend_mult: 3.0, flexible_bend_mult: 5.0, kernel_min_mult: 0.5, weight_g_per_m: 17.5,  ampacity_a: 22.0,  shielded: false },
    WireSpec { id: "silicone_awg14", cable_family: "Silicone", label: "Silicone AWG14", area_sq: 2.08, od_mm: 3.5, fixed_bend_mult: 3.5, flexible_bend_mult: 5.5, kernel_min_mult: 0.5, weight_g_per_m: 26.5,  ampacity_a: 32.0,  shielded: false },
    WireSpec { id: "silicone_awg12", cable_family: "Silicone", label: "Silicone AWG12", area_sq: 3.31, od_mm: 4.5, fixed_bend_mult: 3.5, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 42.0,  ampacity_a: 45.0,  shielded: false },
    WireSpec { id: "silicone_awg10", cable_family: "Silicone", label: "Silicone AWG10", area_sq: 5.26, od_mm: 5.5, fixed_bend_mult: 4.0, flexible_bend_mult: 6.0, kernel_min_mult: 0.5, weight_g_per_m: 66.0,  ampacity_a: 65.0,  shielded: false },
    WireSpec { id: "silicone_awg8",  cable_family: "Silicone", label: "Silicone AWG8",  area_sq: 8.37, od_mm: 6.5, fixed_bend_mult: 4.0, flexible_bend_mult: 6.5, kernel_min_mult: 0.5, weight_g_per_m: 102.0, ampacity_a: 90.0,  shielded: false },
    WireSpec { id: "silicone_awg6",  cable_family: "Silicone", label: "Silicone AWG6",  area_sq: 13.3, od_mm: 8.5, fixed_bend_mult: 4.5, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 162.0, ampacity_a: 130.0, shielded: false },

    // 14. Teflon — 불소수지 PTFE/FEP 고내열·내화학 전선 (UL1332, 200~260℃, 9규격)
    WireSpec { id: "teflon_awg28", cable_family: "Teflon", label: "Teflon(FEP) AWG28", area_sq: 0.08, od_mm: 1.0, fixed_bend_mult: 4.0, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 1.9,  ampacity_a: 2.0,  shielded: false },
    WireSpec { id: "teflon_awg26", cable_family: "Teflon", label: "Teflon(FEP) AWG26", area_sq: 0.13, od_mm: 1.1, fixed_bend_mult: 4.0, flexible_bend_mult: 7.0, kernel_min_mult: 0.5, weight_g_per_m: 2.6,  ampacity_a: 3.0,  shielded: false },
    WireSpec { id: "teflon_awg24", cable_family: "Teflon", label: "Teflon(FEP) AWG24", area_sq: 0.22, od_mm: 1.3, fixed_bend_mult: 4.0, flexible_bend_mult: 7.5, kernel_min_mult: 0.5, weight_g_per_m: 3.9,  ampacity_a: 5.0,  shielded: false },
    WireSpec { id: "teflon_awg22", cable_family: "Teflon", label: "Teflon(FEP) AWG22", area_sq: 0.34, od_mm: 1.5, fixed_bend_mult: 4.5, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 5.6,  ampacity_a: 7.5,  shielded: false },
    WireSpec { id: "teflon_awg20", cable_family: "Teflon", label: "Teflon(FEP) AWG20", area_sq: 0.52, od_mm: 1.7, fixed_bend_mult: 4.5, flexible_bend_mult: 8.0, kernel_min_mult: 0.5, weight_g_per_m: 8.2,  ampacity_a: 11.0, shielded: false },
    WireSpec { id: "teflon_awg18", cable_family: "Teflon", label: "Teflon(FEP) AWG18", area_sq: 0.82, od_mm: 2.0, fixed_bend_mult: 5.0, flexible_bend_mult: 8.5, kernel_min_mult: 0.5, weight_g_per_m: 12.2, ampacity_a: 16.0, shielded: false },
    WireSpec { id: "teflon_awg16", cable_family: "Teflon", label: "Teflon(FEP) AWG16", area_sq: 1.31, od_mm: 2.3, fixed_bend_mult: 5.0, flexible_bend_mult: 9.0, kernel_min_mult: 0.5, weight_g_per_m: 17.8, ampacity_a: 23.0, shielded: false },
    WireSpec { id: "teflon_awg14", cable_family: "Teflon", label: "Teflon(FEP) AWG14", area_sq: 2.08, od_mm: 2.8, fixed_bend_mult: 5.5, flexible_bend_mult: 9.5, kernel_min_mult: 0.5, weight_g_per_m: 27.0, ampacity_a: 33.0, shielded: false },
    WireSpec { id: "teflon_awg12", cable_family: "Teflon", label: "Teflon(FEP) AWG12", area_sq: 3.31, od_mm: 3.4, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 41.5, ampacity_a: 45.0, shielded: false },

    // 15. MIL22759 — 군용·항공우주 ETFE/PTFE 경량 전선 (MIL-W-22759/32·34, VG95234 최적, 10규격)
    WireSpec { id: "mil22759_awg26", cable_family: "MIL22759", label: "MIL-W-22759 AWG26", area_sq: 0.13, od_mm: 0.86, fixed_bend_mult: 4.5, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 2.1,  ampacity_a: 3.5,  shielded: false },
    WireSpec { id: "mil22759_awg24", cable_family: "MIL22759", label: "MIL-W-22759 AWG24", area_sq: 0.22, od_mm: 1.02, fixed_bend_mult: 4.5, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 3.1,  ampacity_a: 5.5,  shielded: false },
    WireSpec { id: "mil22759_awg22", cable_family: "MIL22759", label: "MIL-W-22759 AWG22", area_sq: 0.34, od_mm: 1.19, fixed_bend_mult: 5.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 4.6,  ampacity_a: 8.0,  shielded: false },
    WireSpec { id: "mil22759_awg20", cable_family: "MIL22759", label: "MIL-W-22759 AWG20", area_sq: 0.52, od_mm: 1.47, fixed_bend_mult: 5.0, flexible_bend_mult: 8.5,  kernel_min_mult: 0.5, weight_g_per_m: 7.0,  ampacity_a: 11.5, shielded: false },
    WireSpec { id: "mil22759_awg18", cable_family: "MIL22759", label: "MIL-W-22759 AWG18", area_sq: 0.82, od_mm: 1.78, fixed_bend_mult: 5.0, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 10.8, ampacity_a: 16.0, shielded: false },
    WireSpec { id: "mil22759_awg16", cable_family: "MIL22759", label: "MIL-W-22759 AWG16", area_sq: 1.31, od_mm: 2.03, fixed_bend_mult: 5.5, flexible_bend_mult: 9.5,  kernel_min_mult: 0.5, weight_g_per_m: 14.5, ampacity_a: 22.0, shielded: false },
    WireSpec { id: "mil22759_awg14", cable_family: "MIL22759", label: "MIL-W-22759 AWG14", area_sq: 2.08, od_mm: 2.54, fixed_bend_mult: 5.5, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 22.8, ampacity_a: 32.0, shielded: false },
    WireSpec { id: "mil22759_awg12", cable_family: "MIL22759", label: "MIL-W-22759 AWG12", area_sq: 3.31, od_mm: 3.18, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 35.5, ampacity_a: 42.0, shielded: false },
    WireSpec { id: "mil22759_awg10", cable_family: "MIL22759", label: "MIL-W-22759 AWG10", area_sq: 5.26, od_mm: 3.96, fixed_bend_mult: 6.0, flexible_bend_mult: 10.5, kernel_min_mult: 0.5, weight_g_per_m: 56.0, ampacity_a: 58.0, shielded: false },
    WireSpec { id: "mil22759_awg8",  cable_family: "MIL22759", label: "MIL-W-22759 AWG8",  area_sq: 8.37, od_mm: 5.45, fixed_bend_mult: 6.5, flexible_bend_mult: 11.0, kernel_min_mult: 0.5, weight_g_per_m: 96.0, ampacity_a: 82.0, shielded: false },

    // 16. LIYCY — 유럽 편조 차폐 신호·통신 케이블 (DIN VDE 0812, 8규격)
    WireSpec { id: "liycy_0.14sq", cable_family: "LIYCY", label: "LIYCY 0.14SQ(차폐)", area_sq: 0.14, od_mm: 1.5, fixed_bend_mult: 6.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 6.5,  ampacity_a: 2.5,  shielded: true },
    WireSpec { id: "liycy_0.25sq", cable_family: "LIYCY", label: "LIYCY 0.25SQ(차폐)", area_sq: 0.25, od_mm: 1.7, fixed_bend_mult: 6.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 8.5,  ampacity_a: 4.0,  shielded: true },
    WireSpec { id: "liycy_0.34sq", cable_family: "LIYCY", label: "LIYCY 0.34SQ(차폐)", area_sq: 0.34, od_mm: 1.9, fixed_bend_mult: 6.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 10.5, ampacity_a: 5.5,  shielded: true },
    WireSpec { id: "liycy_0.5sq",  cable_family: "LIYCY", label: "LIYCY 0.5SQ(차폐)",  area_sq: 0.5,  od_mm: 2.1, fixed_bend_mult: 6.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 13.0, ampacity_a: 7.5,  shielded: true },
    WireSpec { id: "liycy_0.75sq", cable_family: "LIYCY", label: "LIYCY 0.75SQ(차폐)", area_sq: 0.75, od_mm: 2.4, fixed_bend_mult: 6.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 17.5, ampacity_a: 11.0, shielded: true },
    WireSpec { id: "liycy_1.0sq",  cable_family: "LIYCY", label: "LIYCY 1.0SQ(차폐)",  area_sq: 1.0,  od_mm: 2.7, fixed_bend_mult: 6.5, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 22.0, ampacity_a: 14.0, shielded: true },
    WireSpec { id: "liycy_1.5sq",  cable_family: "LIYCY", label: "LIYCY 1.5SQ(차폐)",  area_sq: 1.5,  od_mm: 3.1, fixed_bend_mult: 6.5, flexible_bend_mult: 12.5, kernel_min_mult: 0.5, weight_g_per_m: 29.0, ampacity_a: 18.0, shielded: true },
    WireSpec { id: "liycy_2.5sq",  cable_family: "LIYCY", label: "LIYCY 2.5SQ(차폐)",  area_sq: 2.5,  od_mm: 3.7, fixed_bend_mult: 7.0, flexible_bend_mult: 13.0, kernel_min_mult: 0.5, weight_g_per_m: 44.0, ampacity_a: 26.0, shielded: true },

    // 17. Robot — 고굴곡 로봇·드래그체인 PUR 가동 케이블 (Chainflex급, 9규격)
    WireSpec { id: "robot_0.25sq", cable_family: "Robot", label: "Robot PUR 0.25SQ", area_sq: 0.25, od_mm: 1.7, fixed_bend_mult: 4.0, flexible_bend_mult: 6.8, kernel_min_mult: 0.5, weight_g_per_m: 7.5,  ampacity_a: 4.0,  shielded: false },
    WireSpec { id: "robot_0.34sq", cable_family: "Robot", label: "Robot PUR 0.34SQ", area_sq: 0.34, od_mm: 1.9, fixed_bend_mult: 4.0, flexible_bend_mult: 6.8, kernel_min_mult: 0.5, weight_g_per_m: 9.2,  ampacity_a: 5.5,  shielded: false },
    WireSpec { id: "robot_0.5sq",  cable_family: "Robot", label: "Robot PUR 0.5SQ",  area_sq: 0.5,  od_mm: 2.1, fixed_bend_mult: 4.0, flexible_bend_mult: 6.8, kernel_min_mult: 0.5, weight_g_per_m: 12.0, ampacity_a: 8.0,  shielded: false },
    WireSpec { id: "robot_0.75sq", cable_family: "Robot", label: "Robot PUR 0.75SQ", area_sq: 0.75, od_mm: 2.4, fixed_bend_mult: 4.0, flexible_bend_mult: 7.5, kernel_min_mult: 0.5, weight_g_per_m: 16.0, ampacity_a: 11.0, shielded: false },
    WireSpec { id: "robot_1.0sq",  cable_family: "Robot", label: "Robot PUR 1.0SQ",  area_sq: 1.0,  od_mm: 2.7, fixed_bend_mult: 4.0, flexible_bend_mult: 7.5, kernel_min_mult: 0.5, weight_g_per_m: 20.5, ampacity_a: 14.0, shielded: false },
    WireSpec { id: "robot_1.5sq",  cable_family: "Robot", label: "Robot PUR 1.5SQ",  area_sq: 1.5,  od_mm: 3.1, fixed_bend_mult: 4.5, flexible_bend_mult: 7.5, kernel_min_mult: 0.5, weight_g_per_m: 28.0, ampacity_a: 19.0, shielded: false },
    WireSpec { id: "robot_2.5sq",  cable_family: "Robot", label: "Robot PUR 2.5SQ",  area_sq: 2.5,  od_mm: 3.7, fixed_bend_mult: 4.5, flexible_bend_mult: 7.5, kernel_min_mult: 0.5, weight_g_per_m: 42.0, ampacity_a: 27.0, shielded: false },
    WireSpec { id: "robot_4.0sq",  cable_family: "Robot", label: "Robot PUR 4.0SQ",  area_sq: 4.0,  od_mm: 4.4, fixed_bend_mult: 5.0, flexible_bend_mult: 8.5, kernel_min_mult: 0.5, weight_g_per_m: 62.0, ampacity_a: 37.0, shielded: false },
    WireSpec { id: "robot_6.0sq",  cable_family: "Robot", label: "Robot PUR 6.0SQ",  area_sq: 6.0,  od_mm: 5.3, fixed_bend_mult: 5.0, flexible_bend_mult: 8.5, kernel_min_mult: 0.5, weight_g_per_m: 90.0, ampacity_a: 48.0, shielded: false },

    // 18. Coax — 동축 RF·영상·안테나 케이블 (50Ω / 75Ω, 6규격)
    WireSpec { id: "coax_rg316", cable_family: "Coax", label: "RG-316 (50Ω PTFE)", area_sq: 0.14, od_mm: 2.5,  fixed_bend_mult: 5.0, flexible_bend_mult: 8.0,  kernel_min_mult: 0.5, weight_g_per_m: 15.0,  ampacity_a: 2.0,  shielded: true },
    WireSpec { id: "coax_rg174", cable_family: "Coax", label: "RG-174 (50Ω PVC)",  area_sq: 0.14, od_mm: 2.8,  fixed_bend_mult: 5.5, flexible_bend_mult: 9.0,  kernel_min_mult: 0.5, weight_g_per_m: 12.5,  ampacity_a: 2.0,  shielded: true },
    WireSpec { id: "coax_rg58",  cable_family: "Coax", label: "RG-58 (50Ω)",       area_sq: 0.52, od_mm: 5.0,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 38.0,  ampacity_a: 6.0,  shielded: true },
    WireSpec { id: "coax_rg142", cable_family: "Coax", label: "RG-142 (50Ω 이중차폐)", area_sq: 0.70, od_mm: 5.0, fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 64.0, ampacity_a: 8.0,  shielded: true },
    WireSpec { id: "coax_rg59",  cable_family: "Coax", label: "RG-59 (75Ω 영상)",  area_sq: 0.32, od_mm: 6.1,  fixed_bend_mult: 6.0, flexible_bend_mult: 10.0, kernel_min_mult: 0.5, weight_g_per_m: 54.0,  ampacity_a: 4.0,  shielded: true },
    WireSpec { id: "coax_rg213", cable_family: "Coax", label: "RG-213 (50Ω 대구경)", area_sq: 3.5, od_mm: 10.3, fixed_bend_mult: 8.0, flexible_bend_mult: 12.0, kernel_min_mult: 0.5, weight_g_per_m: 158.0, ampacity_a: 20.0, shielded: true },
];

#[allow(dead_code)]
pub const WIRE_FAMILIES: &[(&str, &str)] = &[
    ("KIV",      "KIV (제어반·동력 0.3~240SQ)"),
    ("HIV",      "HIV (75℃ 내열 배전반 1.5~95SQ)"),
    ("VCTF",     "VCTF (비닐 캡타이어 유연 0.5~5.5SQ)"),
    ("CV",       "TFR-CV / CV (XLPE 동력·난연 1.5~120SQ)"),
    ("CVV",      "CVV (제어용 비차폐 0.75~4.0SQ)"),
    ("CVVS",     "CVVS (제어용 동테이프 차폐 0.75~4.0SQ)"),
    ("UL1007",   "UL1007 (300V 전자 내부배선 AWG30~16)"),
    ("UL1015",   "UL1015 (600V 제어반 고내압 AWG26~8)"),
    ("UL1061",   "UL1061 (박육 세경 신호선 AWG30~16)"),
    ("AWG",      "AWG (범용 미국규격 AWG28~2/0)"),
    ("AVSS",     "AVSS (자동차용 박육 JIS 0.3~5.0SQ)"),
    ("FLRY",     "FLRY (유럽 자동차용 DIN 0.35~6.0SQ)"),
    ("Silicone", "Silicone (200℃ 초유연 실리콘 AWG26~6)"),
    ("Teflon",   "Teflon PTFE/FEP (260℃ 고내열 AWG28~12)"),
    ("MIL22759", "MIL-W-22759 (군용·항공 경량 AWG26~8)"),
    ("LIYCY",    "LIYCY (유럽 편조 차폐 신호 0.14~2.5SQ)"),
    ("Robot",    "Robot PUR (고굴곡 로봇·드래그체인 0.25~6SQ)"),
    ("Coax",     "Coax RG (동축 RF·영상 50Ω/75Ω)"),
    ("Custom",   "사용자 등록 규격 (Custom)"),
];

/// 주어진 전선 규격 ID가 속한 전선 종류(`wire_family`) 코드를 반환합니다.
pub fn wire_family_for_spec(spec_id: &str) -> String {
    if let Some(w) = find_wire(spec_id) {
        return w.cable_family.to_string();
    }
    let trimmed = spec_id.trim();
    if !trimmed.is_empty()
        && load_custom_wire_specs()
            .iter()
            .any(|c| c.id.eq_ignore_ascii_case(trimmed) || c.label.eq_ignore_ascii_case(trimmed))
    {
        return "Custom".to_string();
    }
    "KIV".to_string()
}

const MAX_LISTED_CHOICES: usize = 256;

/// 선택한 전선 종류(`family`)에 해당하는 선 굵기(`wire_spec`) 동적 드롭다운 목록을 생성합니다.
/// 현재 `current_spec`이 새 종류에 없으면 단면적(`area_sq`)이 가장 비슷한 굵기를 자동 추천해 반환합니다.
pub fn build_wire_spec_choices_for_family(
    family: &str,
    current_spec: &str,
) -> (Vec<Value>, Option<String>) {
    let cur_trim = current_spec.trim();
    let cur_area = find_wire_resolved(cur_trim).map(|w| w.area_sq).unwrap_or(1.5);

    if family == "Custom" {
        let custom = load_custom_wire_specs();
        if !custom.is_empty() {
            let mut choices: Vec<Value> = Vec::with_capacity(custom.len().min(MAX_LISTED_CHOICES));
            let mut seen_ids: std::collections::HashSet<String> = std::collections::HashSet::new();
            let mut cur_in_list = false;
            let mut best_id: Option<(String, f64)> = None;
            for c in &custom {
                let cid = c.id.trim();
                if cid.is_empty() || cid.chars().count() > 64 || !seen_ids.insert(cid.to_string()) {
                    continue;
                }
                if choices.len() >= MAX_LISTED_CHOICES {
                    break;
                }
                if cid == cur_trim {
                    cur_in_list = true;
                }
                let diff = (c.area_sq - cur_area).abs();
                if best_id.as_ref().map(|(_, bd)| diff < *bd).unwrap_or(true) {
                    best_id = Some((cid.to_string(), diff));
                }
                let sh = if c.shielded { " · 차폐" } else { "" };
                let title = sanitize_dialog_text(
                    &format!("{} (Ø{:.1}mm · {:.0}A{sh})", c.label, c.od_mm, c.ampacity_a),
                    120,
                );
                choices.push(json!({ "const": cid, "title": title }));
            }
            if !choices.is_empty() {
                let auto_val = if cur_in_list {
                    None
                } else {
                    best_id.map(|(id, _)| id)
                };
                return (choices, auto_val);
            }
        }
    }

    let eff_family = if WIRE_TABLE.iter().any(|w| w.cable_family == family) {
        family
    } else {
        "KIV"
    };

    let mut choices: Vec<Value> = Vec::new();
    let mut cur_in_list = false;
    let mut best_id: Option<(&'static str, f64)> = None;

    for w in WIRE_TABLE.iter().filter(|w| w.cable_family == eff_family) {
        if w.id == cur_trim {
            cur_in_list = true;
        }
        let diff = (w.area_sq - cur_area).abs();
        if best_id.as_ref().map(|(_, bd)| diff < *bd).unwrap_or(true) {
            best_id = Some((w.id, diff));
        }
        let sh = if w.shielded { " · 차폐" } else { "" };
        let title = sanitize_dialog_text(
            &format!(
                "{} · Ø{:.1}mm ({:.2}mm² · {:.0}A{sh})",
                w.label, w.od_mm, w.area_sq, w.ampacity_a
            ),
            120,
        );
        choices.push(json!({ "const": w.id, "title": title }));
    }

    let auto_val = if cur_in_list {
        None
    } else {
        best_id.map(|(id, _)| id.to_string())
    };
    (choices, auto_val)
}

/// v1.18.0: 커넥터별 데이터시트 권장 전선 단면적(SQ), 고정 심수(2극 극성), 정격 전류(A) 반환
/// 반환: `(min_area_sq, max_area_sq, fixed_wire_count, max_current_a)`
pub fn connector_wire_range(finish: &str) -> Option<(f64, f64, Option<u32>, f64)> {
    match finish {
        "conn_xt30" => Some((0.30, 1.65, Some(2), 30.0)),
        "conn_xt60" => Some((1.25, 4.20, Some(2), 60.0)),
        "conn_xt90" => Some((3.50, 10.50, Some(2), 90.0)),
        "conn_anderson" => Some((1.25, 10.50, Some(2), 45.0)),
        "conn_jst" => Some((0.08, 0.60, None, 3.0)),
        "conn_molex" => Some((0.18, 1.65, None, 9.0)),
        "conn_dsub" => Some((0.08, 0.60, None, 5.0)),
        "conn_microd" => Some((0.08, 0.40, None, 3.0)),
        "conn_m12" => Some((0.12, 1.65, None, 4.0)),
        "conn_superseal" => Some((0.30, 2.70, None, 14.0)),
        "conn_mil38999" => Some((0.12, 4.20, None, 23.0)),
        "conn_mil26482" => Some((0.12, 4.20, None, 23.0)),
        "conn_mil5015" => Some((0.70, 38.0, None, 46.0)),
        "vg95234_straight" | "vg95234_angle90" => Some((0.45, 55.0, None, 60.0)),
        _ => None,
    }
}

/// v1.18.0: 양단 커넥터 조합의 통합 전선 단면적 허용 범위 계산
/// - 두 단 모두 커넥터면 **교집합**을 반환하고, 교집합이 없으면 **합집합 + conflict=true**로 폴백합니다.
/// - 반환: `(min_area, max_area, conflict, fixed_wire_count, min_rated_amp)`
pub fn effective_connector_wire_range(
    start_finish: &str,
    end_finish: &str,
) -> Option<(f64, f64, bool, Option<u32>, Option<f64>)> {
    let eff_end = resolve_effective_end_finish(start_finish, end_finish);
    let r_s = connector_wire_range(start_finish);
    let r_e = connector_wire_range(eff_end);
    match (r_s, r_e) {
        (None, None) => None,
        (Some((lo, hi, fc, amp)), None) | (None, Some((lo, hi, fc, amp))) => {
            Some((lo, hi, false, fc, Some(amp)))
        }
        (Some((lo_s, hi_s, fc_s, amp_s)), Some((lo_e, hi_e, fc_e, amp_e))) => {
            let i_lo = lo_s.max(lo_e);
            let i_hi = hi_s.min(hi_e);
            let fc = fc_s.or(fc_e);
            let min_amp = amp_s.min(amp_e);
            if i_lo <= i_hi + 1e-6 {
                Some((i_lo, i_hi, false, fc, Some(min_amp)))
            } else {
                Some((lo_s.min(lo_e), hi_s.max(hi_e), true, fc, Some(min_amp)))
            }
        }
    }
}

/// v1.18.0: 전선 단면적(SQ)에 맞는 압착단자 권장 기본 볼트 규격과 허용 볼트 목록 반환
pub fn recommended_bolt_codes_for_area(area_sq: f64) -> (&'static str, &'static [&'static str]) {
    if area_sq <= 2.65 {
        ("M4", &["M3", "M4", "M5", "M6"])
    } else if area_sq <= 6.6 {
        ("M5", &["M4", "M5", "M6", "M8"])
    } else if area_sq <= 16.8 {
        ("M6", &["M5", "M6", "M8", "M10"])
    } else if area_sq <= 42.5 {
        ("M8", &["M6", "M8", "M10", "M12"])
    } else if area_sq <= 72.0 {
        ("M10", &["M8", "M10", "M12", "M16"])
    } else if area_sq <= 155.0 {
        ("M12", &["M8", "M10", "M12", "M16"])
    } else {
        ("M16", &["M10", "M12", "M16"])
    }
}

fn jor_color_name_ko(hex: Option<&str>) -> &'static str {
    match hex {
        Some("#d93025") => "적색",
        Some("#1a73e8") => "청색",
        Some("#f4b400") => "황색",
        _ => "나동관",
    }
}

/// v1.18.0: `ring_bolt_size` 드롭다운을 실시간 동적 목록으로 갱신 — 전선 굵기에 맞는 JOR/JOY 형번·권장 볼트·절연 색상 표시
pub fn apply_terminal_bolt_dialog_patch(
    patch: &mut serde_json::Map<String, Value>,
    vals: &Value,
    area_sq: f64,
    core_od_mm: f64,
    start_finish: &str,
    end_finish: &str,
) {
    let eff_end = resolve_effective_end_finish(start_finish, end_finish);
    let is_fork = start_finish == "fork_terminal" || eff_end == "fork_terminal";
    let (def_bolt, allowed) = recommended_bolt_codes_for_area(area_sq);
    let auto_spec = resolve_jor_ring_spec(area_sq, core_od_mm, "auto", is_fork);
    let auto_col = jor_color_name_ko(auto_spec.insulated_collar_color);

    let mut choices: Vec<Value> = Vec::with_capacity(allowed.len() + 1);
    choices.push(json!({
        "const": "auto",
        "title": sanitize_dialog_text(
            &format!("자동 추천 · {} ({} · {auto_col})", auto_spec.model_code, auto_spec.bolt_label),
            120
        )
    }));
    for &b in allowed {
        let sp = resolve_jor_ring_spec(area_sq, core_od_mm, b, is_fork);
        let col = jor_color_name_ko(sp.insulated_collar_color);
        let rec = if b == def_bolt { " ★권장" } else { "" };
        choices.push(json!({
            "const": b,
            "title": sanitize_dialog_text(
                &format!("{b} · {}{rec} ({col})", sp.model_code),
                120
            )
        }));
    }

    let cur_bolt = vals
        .get("ring_bolt_size")
        .and_then(|v| v.as_str())
        .map(str::trim)
        .unwrap_or("auto");
    let mut obj = serde_json::Map::new();
    obj.insert("choices".to_string(), Value::Array(choices));
    if cur_bolt != "auto" && !allowed.contains(&cur_bolt) {
        obj.insert("value".to_string(), json!("auto"));
    }
    patch.insert("ring_bolt_size".to_string(), Value::Object(obj));
}

/// v1.18.0: 선택된 전선 종류 + 양단 커넥터 허용 단면적 교집합에 맞춰 `wire_spec` 드롭다운을 실시간 필터링합니다.
/// - 해당 종류 내에 허용 범위에 맞는 규격이 하나도 없으면 빈 목록 방지를 위해 전체 종류 규격으로 폴백(`fallback_unfiltered = true`).
pub fn build_wire_spec_choices_for_family_and_connectors(
    family: &str,
    current_spec: &str,
    start_finish: &str,
    end_finish: &str,
) -> (Vec<Value>, Option<String>, bool, bool) {
    let range_opt = effective_connector_wire_range(start_finish, end_finish);
    let Some((min_a, max_a, conflict, _, _)) = range_opt else {
        let (ch, av) = build_wire_spec_choices_for_family(family, current_spec);
        return (ch, av, false, false);
    };

    let cur_trim = current_spec.trim();
    let cur_area = find_wire_resolved(cur_trim).map(|w| w.area_sq).unwrap_or(1.5);
    let eff_family = if WIRE_TABLE.iter().any(|w| w.cable_family == family) {
        family
    } else if family == "Custom" {
        "Custom"
    } else {
        "KIV"
    };

    let mut choices: Vec<Value> = Vec::new();
    let mut cur_in_list = false;
    let mut best_id: Option<(String, f64)> = None;

    if eff_family == "Custom" {
        for c in load_custom_wire_specs() {
            if c.area_sq < min_a - 1e-6 || c.area_sq > max_a + 1e-6 {
                continue;
            }
            let cid = c.id.trim();
            if cid.is_empty() || cid.chars().count() > 64 || choices.len() >= MAX_LISTED_CHOICES {
                continue;
            }
            if cid == cur_trim {
                cur_in_list = true;
            }
            let diff = (c.area_sq - cur_area).abs();
            if best_id.as_ref().map(|(_, bd)| diff < *bd).unwrap_or(true) {
                best_id = Some((cid.to_string(), diff));
            }
            let sh = if c.shielded { " · 차폐" } else { "" };
            choices.push(json!({
                "const": cid,
                "title": sanitize_dialog_text(&format!("{} (Ø{:.1}mm · {:.0}A{sh})", c.label, c.od_mm, c.ampacity_a), 120)
            }));
        }
    } else {
        for w in WIRE_TABLE.iter().filter(|w| w.cable_family == eff_family) {
            if w.area_sq < min_a - 1e-6 || w.area_sq > max_a + 1e-6 {
                continue;
            }
            if w.id == cur_trim {
                cur_in_list = true;
            }
            let diff = (w.area_sq - cur_area).abs();
            if best_id.as_ref().map(|(_, bd)| diff < *bd).unwrap_or(true) {
                best_id = Some((w.id.to_string(), diff));
            }
            let sh = if w.shielded { " · 차폐" } else { "" };
            choices.push(json!({
                "const": w.id,
                "title": sanitize_dialog_text(
                    &format!("{} · Ø{:.1}mm ({:.2}mm² · {:.0}A{sh})", w.label, w.od_mm, w.area_sq, w.ampacity_a),
                    120
                )
            }));
        }
    }

    if choices.is_empty() {
        let (ch, av) = build_wire_spec_choices_for_family(family, current_spec);
        return (ch, av, conflict, true);
    }

    let auto_val = if cur_in_list {
        None
    } else {
        best_id.map(|(id, _)| id)
    };
    (choices, auto_val, conflict, false)
}

/// v1.18.0: 상태창(`preview_length_info`)용 실시간 단자 추천·커넥터 정격·호환성 요약 생성
pub fn build_smart_sizing_summary(
    wire_spec: &str,
    wire_count: u32,
    bundle_od_mm: f64,
    core_od_mm: f64,
    start_finish: &str,
    end_finish: &str,
    ring_bolt_size: &str,
    start_gender: &str,
    end_gender: &str,
) -> Option<String> {
    let eff_end = resolve_effective_end_finish(start_finish, end_finish);
    let area_sq = estimate_area_sq(wire_spec, core_od_mm);
    let mut parts: Vec<String> = Vec::new();

    // 1) 압착단자 추천 형번
    if matches!(start_finish, "ring_terminal" | "fork_terminal")
        || matches!(eff_end, "ring_terminal" | "fork_terminal")
    {
        let is_fork = start_finish == "fork_terminal" || eff_end == "fork_terminal";
        let sp = resolve_jor_ring_spec(area_sq, core_od_mm, ring_bolt_size, is_fork);
        parts.push(format!("단자 {}", sp.model_code));
    } else if start_finish == "pin_terminal" || eff_end == "pin_terminal" {
        let sp = resolve_jop_pin_spec(area_sq, core_od_mm);
        parts.push(format!("단자 {}", sp.model_code));
    } else if start_finish == "ferrule" || eff_end == "ferrule" {
        parts.push(format!("페룰 {:.2}SQ", area_sq));
    }

    // 2) MIL-DTL 표준 품번 / VG95234 쉘
    if let Some(code) = format_military_part_code(start_finish, start_gender, bundle_od_mm, wire_count) {
        parts.push(code);
    } else if is_vg95234_finish(start_finish) {
        parts.push(format!("VG-{}", auto_vg95234_shell_for_od(bundle_od_mm)));
    }
    if eff_end != start_finish {
        if let Some(code) = format_military_part_code(eff_end, end_gender, bundle_od_mm, wire_count) {
            parts.push(code);
        } else if is_vg95234_finish(eff_end) {
            parts.push(format!("VG-{}", auto_vg95234_shell_for_od(bundle_od_mm)));
        }
    }

    // 3) 커넥터 허용 단면적 / 정격 전류 / 충돌 경고
    if let Some((lo, hi, conflict, fixed_c, min_amp)) = effective_connector_wire_range(start_finish, end_finish) {
        let amp_txt = min_amp.map(|a| format!("·{a:.0}A")).unwrap_or_default();
        if conflict {
            parts.push(format!("⚠양단 커넥터 굵기 충돌({lo:.2}~{hi:.2}SQ{amp_txt})"));
        } else if area_sq < lo - 1e-4 || area_sq > hi + 1e-4 {
            parts.push(format!("⚠굵기범위 {lo:.2}~{hi:.2}SQ 권장{amp_txt}"));
        } else {
            parts.push(format!("권장 {lo:.2}~{hi:.2}SQ{amp_txt}"));
        }
        if let Some(fc) = fixed_c {
            if wire_count != fc {
                parts.push(format!("⚠{fc}심 권장"));
            }
        }
    }

    if parts.is_empty() {
        None
    } else {
        Some(parts.join(" | "))
    }
}

/// v1.23.0: 방산용 연결기 시리즈별 기본 최소 외피 외경(mm) — 자동 쉘 선택 시 이쑤시개처럼 얇은 선 방지
pub fn military_family_min_cable_od(finish: &str) -> Option<f64> {
    match finish {
        "conn_microd" => Some(4.0),
        "conn_mil26482" => Some(5.5),
        "vg95234_straight" | "vg95234_angle90" => Some(5.5),
        "conn_mil38999" => Some(6.0),
        "conn_mil5015" => Some(8.0),
        _ => None,
    }
}

/// v1.23.0: VG95234 쉘 사이즈별 AS85049/부트 실링 기준 허용 외피 외경 범위 `(min_od, max_od)` (mm)
/// (`backshell_od × 0.38` ~ `backshell_od × 0.72`)
pub fn vg95234_shell_cable_od_bounds(shell_size: &str) -> Option<(f64, f64)> {
    let bs: f64 = match shell_size.trim() {
        "10SL" => 14.5,
        "12S" => 17.0,
        "14S" => 19.5,
        "16S" | "16" => 22.0,
        "18" => 25.0,
        "20" => 28.5,
        "22" => 31.5,
        "24" => 35.0,
        "28" => 40.5,
        "32" => 46.5,
        "36" => 52.5,
        _ => return None,
    };
    let min_od = ((bs * 0.38) * 10.0).round() / 10.0;
    let max_od = ((bs * 0.72) * 10.0).round() / 10.0;
    Some((min_od, max_od))
}

/// v1.23.0: 양단 연결기와 지정 쉘 사이즈(`vg_shell_size`)를 종합한 최소/최대 외피 외경 기준 반환
/// 반환: `Some((min_od_mm, max_od_opt))`
pub fn effective_military_shell_od_bounds(
    start_finish: &str,
    end_finish: &str,
    vg_shell_size: &str,
) -> Option<(f64, Option<f64>)> {
    let eff_end = resolve_effective_end_finish(start_finish, end_finish);
    let has_vg = is_vg95234_finish(start_finish) || is_vg95234_finish(eff_end);
    let mut min_od = 0.0_f64;
    let mut max_od: Option<f64> = None;
    for f in [start_finish, eff_end] {
        if let Some(m) = military_family_min_cable_od(f) {
            min_od = min_od.max(m);
        }
    }
    if has_vg {
        let sh = vg_shell_size.trim();
        if !sh.is_empty() && sh != "auto" {
            if let Some((smin, smax)) = vg95234_shell_cable_od_bounds(sh) {
                min_od = min_od.max(smin);
                max_od = Some(smax);
            }
        }
    }
    if min_od > 0.0 {
        Some((min_od, max_od))
    } else {
        None
    }
}

/// v1.23.0: 방산용 연결기 선택 시 기본 권장 전선 종류(`MIL22759`) 반환
pub fn recommended_wire_family_for_connectors(start_finish: &str, end_finish: &str) -> Option<&'static str> {
    let eff_end = resolve_effective_end_finish(start_finish, end_finish);
    if is_military_connector_finish(start_finish) || is_military_connector_finish(eff_end) {
        Some("MIL22759")
    } else {
        None
    }
}

/// v1.18.0: `dialog@0.1` 훅 — `wire_family` + 양단 커넥터 허용 범위를 함께 반영해 `wire_spec` 동적 목록을 갱신합니다.
pub fn apply_wire_family_dialog_patch_with_connectors(
    patch: &mut serde_json::Map<String, Value>,
    vals: &Value,
    record_spec: Option<&str>,
    force_load_record: bool,
) -> (bool, bool) {
    let s_fin = vals.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let e_fin = vals.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
    let raw_fam = vals.get("wire_family").and_then(|v| v.as_str()).unwrap_or("KIV");
    let raw_spec = vals.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("kiv_1.5sq");
    // v1.23.0: 새 생성/수정 전환 시 군용 연결기를 선택했는데 기본 KIV(1.5SQ) 상태면 군용 전선(MIL22759)으로 자동 전환!
    let mut vals_eff = vals.clone();
    let auto_switched_mil_fam = if record_spec.is_none()
        && !force_load_record
        && raw_fam == "KIV"
        && raw_spec == "kiv_1.5sq"
    {
        if let Some(rec_fam) = recommended_wire_family_for_connectors(s_fin, e_fin) {
            if let Some(o) = vals_eff.as_object_mut() {
                o.insert("wire_family".to_string(), json!(rec_fam));
            }
            patch.insert("wire_family".to_string(), json!({ "value": rec_fam, "default": rec_fam }));
            true
        } else {
            false
        }
    } else {
        false
    };
    let _ = auto_switched_mil_fam;
    apply_wire_family_dialog_patch_ex(patch, &vals_eff, record_spec, force_load_record);
    if effective_connector_wire_range(s_fin, e_fin).is_none() {
        return (false, false);
    }
    let fam = patch
        .get("wire_family")
        .and_then(|v| v.get("value").or_else(|| v.get("default")))
        .and_then(|v| v.as_str())
        .or_else(|| vals_eff.get("wire_family").and_then(|v| v.as_str()))
        .unwrap_or("KIV")
        .to_string();
    let cur_spec = patch
        .get("wire_spec")
        .and_then(|v| v.get("value").or_else(|| v.get("default")))
        .and_then(|v| v.as_str())
        .or_else(|| vals_eff.get("wire_spec").and_then(|v| v.as_str()))
        .unwrap_or("kiv_1.5sq")
        .to_string();
    let (choices, auto_val, conflict, fallback_unfiltered) =
        build_wire_spec_choices_for_family_and_connectors(&fam, &cur_spec, s_fin, e_fin);
    if choices.is_empty() {
        return (conflict, fallback_unfiltered);
    }
    let mut obj = patch
        .get("wire_spec")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    obj.insert("choices".to_string(), Value::Array(choices.clone()));
    if let Some(av) = auto_val {
        if av.chars().count() <= 64
            && choices.iter().any(|c| c.get("const").and_then(|v| v.as_str()) == Some(av.as_str()))
        {
            obj.insert("value".to_string(), json!(av));
            obj.insert("default".to_string(), json!(av));
        }
    }
    patch.insert("wire_spec".to_string(), Value::Object(obj));
    (conflict, fallback_unfiltered)
}

/// `dialog@0.1` 훅 공통 헬퍼: `wire_family` 선택에 맞춰 `wire_spec` 동적 굵기 목록(`choices`)을 갱신하고,
/// 종류를 변경했을 때 가장 가까운 단면적 굵기로 자동 전환해 SolidCraft 0.76 선택 제약을 100% 보장합니다.
/// v1.3.2: `edit-harness`에서 다른 하네스를 새로 선택했을 때(`force_load_record == true`)
/// 다이얼로그의 기존 기본값("KIV")을 무시하고 저장된 레코드의 실제 전선 종류/굵기를 `"value"`로 즉시 복원합니다.
pub fn apply_wire_family_dialog_patch(
    patch: &mut serde_json::Map<String, Value>,
    vals: &Value,
    record_spec: Option<&str>,
) {
    apply_wire_family_dialog_patch_ex(patch, vals, record_spec, false);
}

pub fn apply_wire_family_dialog_patch_ex(
    patch: &mut serde_json::Map<String, Value>,
    vals: &Value,
    record_spec: Option<&str>,
    force_load_record: bool,
) {
    let raw_family = vals
        .get("wire_family")
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty());
    let raw_spec = vals
        .get("wire_spec")
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty());

    let sel_info_waiting = vals
        .get("selected_info")
        .and_then(|v| v.as_str())
        .map(str::trim)
        .map(|s| s.is_empty() || s == "선택 대기...")
        .unwrap_or(false);
    let is_initial_or_switched = force_load_record
        || raw_family.is_none()
        || (sel_info_waiting
            && raw_family == Some("KIV")
            && matches!(raw_spec, None | Some("kiv_1.5sq")));

    // 레코드(edit-harness/branch-harness)에서 규격을 불러올 때:
    // - 하네스를 처음 선택/변경했으면(is_initial_or_switched) 무조건 레코드의 실제 종류·굵기로 value 즉시 동기화!
    // - 이미 선택된 하네스에서 사용자가 wire_family 드롭다운을 직접 바꾼 경우에만 raw_family 우선.
    let canonical_record_spec = record_spec
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(|raw_rs| {
            find_wire_resolved(raw_rs)
                .map(|w| w.id)
                .unwrap_or_else(|| raw_rs.to_string())
        });

    let effective_family = if let Some(fam) = raw_family.filter(|_| !is_initial_or_switched) {
        fam.to_string()
    } else if let Some(ref rs) = canonical_record_spec {
        wire_family_for_spec(rs)
    } else if let Some(sp) = raw_spec {
        wire_family_for_spec(sp)
    } else {
        "KIV".to_string()
    };

    if let Some(ref rs_owned) = canonical_record_spec {
        let rs = rs_owned.as_str();
        let rec_fam = wire_family_for_spec(rs);
        if is_initial_or_switched {
            patch.insert(
                "wire_family".to_string(),
                json!({ "default": rec_fam, "value": rec_fam }),
            );
        } else {
            patch.insert("wire_family".to_string(), json!({ "default": rec_fam }));
        }
        let active_fam = if is_initial_or_switched {
            rec_fam.as_str()
        } else {
            raw_family.unwrap_or(rec_fam.as_str())
        };
        let cur_spec = if is_initial_or_switched {
            rs
        } else {
            raw_spec.unwrap_or(rs)
        };
        let (mut choices, auto_val) = build_wire_spec_choices_for_family(active_fam, cur_spec);
        let target_default = if choices.iter().any(|c| c.get("const").and_then(|v| v.as_str()) == Some(rs)) {
            rs.to_string()
        } else {
            auto_val
                .clone()
                .filter(|av| {
                    choices
                        .iter()
                        .any(|c| c.get("const").and_then(|v| v.as_str()) == Some(av.as_str()))
                })
                .unwrap_or_else(|| {
                    choices
                        .first()
                        .and_then(|c| c.get("const"))
                        .and_then(|v| v.as_str())
                        .unwrap_or("kiv_1.5sq")
                        .to_string()
                })
        };
        if !choices.iter().any(|c| c.get("const").and_then(|v| v.as_str()) == Some(target_default.as_str()))
            && choices.len() < MAX_LISTED_CHOICES
            && !target_default.is_empty()
            && target_default.chars().count() <= 64
        {
            choices.push(json!({ "const": target_default, "title": target_default }));
        }
        let default_in_choices = choices
            .iter()
            .any(|c| c.get("const").and_then(|v| v.as_str()) == Some(target_default.as_str()));
        let mut obj = patch
            .get("wire_spec")
            .and_then(|v| v.as_object())
            .cloned()
            .unwrap_or_default();
        obj.insert("choices".to_string(), Value::Array(choices.clone()));
        if default_in_choices && target_default.chars().count() <= 64 {
            obj.insert("default".to_string(), json!(target_default));
            if is_initial_or_switched {
                obj.insert("value".to_string(), json!(target_default));
            }
        }
        if !is_initial_or_switched {
            if let Some(av) = auto_val {
                if av.chars().count() <= 64
                    && choices
                        .iter()
                        .any(|c| c.get("const").and_then(|v| v.as_str()) == Some(av.as_str()))
                {
                    // 사용자가 wire_family를 바꿨거나 현재 wire_spec이 선택된 종류에 속하지 않으면 value 즉시 동기화
                    obj.insert("value".to_string(), json!(av));
                }
            }
        }
        patch.insert("wire_spec".to_string(), Value::Object(obj));
        return;
    }

    let cur_spec = raw_spec.unwrap_or("kiv_1.5sq");
    let (choices, auto_val) = build_wire_spec_choices_for_family(&effective_family, cur_spec);
    if choices.is_empty() {
        return;
    }
    let mut obj = patch
        .get("wire_spec")
        .and_then(|v| v.as_object())
        .cloned()
        .unwrap_or_default();
    obj.insert("choices".to_string(), Value::Array(choices.clone()));
    if let Some(av) = auto_val {
        if av.chars().count() <= 64
            && choices
                .iter()
                .any(|c| c.get("const").and_then(|v| v.as_str()) == Some(av.as_str()))
        {
            obj.insert("value".to_string(), json!(av));
        }
    }
    patch.insert("wire_spec".to_string(), Value::Object(obj));
}

pub const USER_SPECS_KEY: &str = "custom_wire_specs";

/// 레코드에서 유효 전선 규격 키를 읽습니다 (`custom_wire_spec_id` 우선, 없으면 `wire_spec`).
pub fn record_wire_spec_key<'a>(rec: &'a serde_json::Value, fallback: &'a str) -> &'a str {
    rec.get("custom_wire_spec_id")
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .or_else(|| {
            rec.get("wire_spec")
                .and_then(|v| v.as_str())
                .map(str::trim)
                .filter(|s| !s.is_empty())
        })
        .unwrap_or(fallback)
}

pub fn find_wire(id: &str) -> Option<&'static WireSpec> {
    if let Some(found) = WIRE_TABLE.iter().find(|w| w.id == id) {
        return Some(found);
    }
    let low = id.trim().to_ascii_lowercase();
    if let Some(found) = WIRE_TABLE.iter().find(|w| w.id.to_ascii_lowercase() == low) {
        return Some(found);
    }
    let legacy = match low.as_str() {
        "0.3sq" => "kiv_0.3sq",
        "0.5sq" => "kiv_0.5sq",
        "0.75sq" => "kiv_0.75sq",
        "1.25sq" => "kiv_1.25sq",
        "1.5sq" => "kiv_1.5sq",
        "2.0sq" | "2sq" => "kiv_2.0sq",
        "2.5sq" => "kiv_2.5sq",
        "3.5sq" => "kiv_3.5sq",
        "4.0sq" | "4sq" => "kiv_4.0sq",
        "5.5sq" => "kiv_5.5sq",
        "6.0sq" | "6sq" => "kiv_6sq",
        "8.0sq" | "8sq" => "kiv_8sq",
        "10sq" => "kiv_10sq",
        "14sq" => "kiv_14sq",
        "16sq" => "kiv_16sq",
        "22sq" => "kiv_22sq",
        "25sq" => "kiv_25sq",
        "35sq" => "kiv_35sq",
        "38sq" => "kiv_38sq",
        "50sq" => "kiv_50sq",
        "60sq" => "kiv_60sq",
        "70sq" => "kiv_70sq",
        "95sq" => "kiv_95sq",
        "120sq" => "kiv_120sq",
        "150sq" => "kiv_150sq",
        "185sq" => "kiv_185sq",
        "240sq" => "kiv_240sq",
        other if other.starts_with("awg") && other.len() > 3 && other[3..].chars().all(|c| c.is_ascii_digit()) => {
            return WIRE_TABLE
                .iter()
                .find(|w| w.id.eq_ignore_ascii_case(other) || w.id.eq_ignore_ascii_case(&format!("awg_{}", &other[3..])));
        }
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
            max_temp_c: builtin_max_temp_c(w),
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
        "conn_mil38999" => "MIL-DTL-38999 방산원형".to_string(),
        "conn_mil26482" => "MIL-DTL-26482 베요넷".to_string(),
        "conn_mil5015" => "MIL-DTL-5015 중하중".to_string(),
        "conn_microd" => "MIL-DTL-83513 Micro-D".to_string(),
        "conn_m12" => "M12 원형 커넥터".to_string(),
        "conn_molex" => "Molex Mini-Fit Jr.".to_string(),
        "conn_jst" => "JST XH/SM".to_string(),
        "conn_xt30" => "XT30 소형 전원 커넥터".to_string(),
        "conn_xt60" => "XT60 고전류 커넥터".to_string(),
        "conn_xt90" => "XT90 대형 고전류 커넥터".to_string(),
        "conn_dsub" => "D-Sub 커넥터".to_string(),
        "conn_anderson" => "앤더슨 파워폴".to_string(),
        "conn_superseal" => "TE Superseal 방수".to_string(),
        _ => "없음".to_string(),
    }
}

pub fn is_vg95234_finish(finish: &str) -> bool {
    matches!(finish, "vg95234_straight" | "vg95234_angle90")
}

/// v1.16.0: 군용/방산 연결기(VG95234, MIL-DTL-38999/26482/5015, Micro-D) 여부 판정
/// 양단 중 한쪽이라도 해당하면 심선 수와 무관하게 외피를 강제 적용하고 외피 OD 기준으로 곡률반경을 계산합니다.
pub fn is_military_connector_finish(finish: &str) -> bool {
    matches!(
        finish,
        "vg95234_straight"
            | "vg95234_angle90"
            | "conn_mil38999"
            | "conn_mil26482"
            | "conn_mil5015"
            | "conn_microd"
    )
}

/// v1.10.1: 내장 예시 커넥터 7종(M12, Molex, JST, XT60, D-Sub, 앤더슨 파워폴, TE Superseal) 여부 판정
pub fn is_builtin_connector_finish(finish: &str) -> bool {
    matches!(
        finish,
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
            | "conn_microd"
    )
}

/// v1.15.0: 2극 극성 전원 커넥터(XT30/XT60/XT90/앤더슨 파워폴) 여부 판정
pub fn is_twin_power_connector_finish(finish: &str) -> bool {
    matches!(finish, "conn_xt30" | "conn_xt60" | "conn_xt90" | "conn_anderson")
}

/// v1.15.1: XT30/XT60/XT90 공식 Amass 데이터시트 치수: (front_mm, rear_mm, body_w, body_h, pin_pitch)
pub fn xt_connector_dims_mm(finish: &str) -> (f64, f64, f64, f64, f64) {
    match finish {
        "conn_xt30" => (6.2, 11.0, 10.2, 5.2, 5.0),
        "conn_xt60" => (8.0, 15.0, 15.6, 8.1, 7.2),
        "conn_xt90" => (10.5, 20.0, 21.0, 11.0, 8.0),
        _ => (0.0, 0.0, 0.0, 0.0, 0.0),
    }
}

/// v1.15.0: 내장 커넥터의 (front_tip_mm, rear_boot_mm) 반환 —
/// 장착면에 front_tip_mm 만큼 세워 붙이고, 전선은 rear_boot_mm 뒤에서 직선으로 진출시킵니다.
pub fn builtin_connector_profile_mm(finish: &str) -> (f64, f64) {
    match finish {
        "conn_m12" => (7.5, 18.0),
        "conn_molex" => (5.5, 14.0),
        "conn_jst" => (5.0, 8.0),
        "conn_xt30" => (6.2, 11.0),
        "conn_xt60" => (8.0, 15.0),
        "conn_xt90" => (10.5, 20.0),
        "conn_dsub" => (5.5, 18.0),
        "conn_anderson" => (9.0, 13.0),
        "conn_superseal" => (5.5, 16.0),
        "conn_mil38999" => (9.0, 22.0),
        "conn_mil26482" => (7.5, 19.0),
        "conn_mil5015" => (10.5, 24.0),
        "conn_microd" => (5.5, 16.0),
        _ => (0.0, 0.0),
    }
}

/// 실물 완전 체결 시 커넥터 삽입 깊이(mm) — `mate_gap_mm = 0`에서 이 깊이만큼 물리적으로 삽입됩니다.
pub fn builtin_connector_insert_depth_mm(finish: &str) -> f64 {
    match finish {
        "conn_xt30" => 5.1,
        "conn_xt60" => 6.6,
        "conn_xt90" => 8.6,
        "conn_m12" => 5.8,
        "conn_molex" => 4.2,
        "conn_jst" => 3.8,
        "conn_dsub" => 4.2,
        "conn_anderson" => 7.0,
        "conn_superseal" => 4.2,
        "conn_mil38999" => 7.0,
        "conn_mil26482" => 5.8,
        "conn_mil5015" => 8.2,
        "conn_microd" => 4.2,
        _ => 0.0,
    }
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

/// v1.17.0: MIL-DTL-38999 Series III 표준 쉘 사이즈 코드 자동 매핑 (외경 mm 기준)
pub fn auto_mil38999_shell_for_od(bundle_od_mm: f64) -> &'static str {
    if bundle_od_mm <= 5.5 {
        "09"
    } else if bundle_od_mm <= 7.5 {
        "11"
    } else if bundle_od_mm <= 9.5 {
        "13"
    } else if bundle_od_mm <= 11.8 {
        "15"
    } else if bundle_od_mm <= 14.0 {
        "17"
    } else if bundle_od_mm <= 16.5 {
        "19"
    } else if bundle_od_mm <= 19.2 {
        "21"
    } else if bundle_od_mm <= 22.0 {
        "23"
    } else {
        "25"
    }
}

/// v1.17.0: MIL-DTL-26482 Series II 표준 쉘 사이즈 코드 자동 매핑 (외경 mm 기준)
pub fn auto_mil26482_shell_for_od(bundle_od_mm: f64) -> &'static str {
    if bundle_od_mm <= 5.2 {
        "08"
    } else if bundle_od_mm <= 7.0 {
        "10"
    } else if bundle_od_mm <= 9.2 {
        "12"
    } else if bundle_od_mm <= 11.5 {
        "14"
    } else if bundle_od_mm <= 14.0 {
        "16"
    } else if bundle_od_mm <= 16.5 {
        "18"
    } else if bundle_od_mm <= 19.5 {
        "20"
    } else if bundle_od_mm <= 22.5 {
        "22"
    } else {
        "24"
    }
}

/// v1.17.0: MIL-DTL-5015 표준 쉘 사이즈 코드 자동 매핑 (외경 mm 기준)
pub fn auto_mil5015_shell_for_od(bundle_od_mm: f64) -> &'static str {
    if bundle_od_mm <= 6.5 {
        "10SL"
    } else if bundle_od_mm <= 8.2 {
        "12S"
    } else if bundle_od_mm <= 10.0 {
        "14S"
    } else if bundle_od_mm <= 12.2 {
        "16S"
    } else if bundle_od_mm <= 15.0 {
        "18"
    } else if bundle_od_mm <= 18.0 {
        "20"
    } else if bundle_od_mm <= 21.0 {
        "22"
    } else if bundle_od_mm <= 24.5 {
        "24"
    } else if bundle_od_mm <= 29.0 {
        "28"
    } else if bundle_od_mm <= 35.0 {
        "32"
    } else {
        "36"
    }
}

/// v1.17.0: MIL-DTL-83513 (Micro-D) 극수 기반 표준 쉘 코드 자동 매핑
pub fn auto_microd_shell_for_wires(wire_count: u32) -> &'static str {
    if wire_count <= 9 {
        "A(9P)"
    } else if wire_count <= 15 {
        "B(15P)"
    } else if wire_count <= 21 {
        "C(21P)"
    } else if wire_count <= 25 {
        "D(25P)"
    } else if wire_count <= 31 {
        "E(31P)"
    } else if wire_count <= 37 {
        "F(37P)"
    } else {
        "G(51P)"
    }
}

/// v1.17.0: MIL-DTL 4종 표준 품번·쉘 코드 생성 (BOM/로그/저장 메타데이터 공용)
pub fn format_military_part_code(
    finish: &str,
    gender: &str,
    bundle_od_mm: f64,
    wire_count: u32,
) -> Option<String> {
    let is_recp = gender == "female";
    match finish {
        "conn_mil38999" => {
            let sh = auto_mil38999_shell_for_od(bundle_od_mm);
            let pfx = if is_recp { "D38999/20" } else { "D38999/26" };
            Some(format!("{pfx}-{sh}"))
        }
        "conn_mil26482" => {
            let sh = auto_mil26482_shell_for_od(bundle_od_mm);
            let pfx = if is_recp { "MS3470" } else { "MS3476" };
            Some(format!("{pfx}-{sh}"))
        }
        "conn_mil5015" => {
            let sh = auto_mil5015_shell_for_od(bundle_od_mm);
            let pfx = if is_recp { "MS3102" } else { "MS3106" };
            Some(format!("{pfx}-{sh}"))
        }
        "conn_microd" => {
            let sh = auto_microd_shell_for_wires(wire_count);
            let code = sh.chars().next().unwrap_or('A');
            let pfx = if is_recp { "M83513/04" } else { "M83513/03" };
            Some(format!("{pfx}-{code} ({sh})"))
        }
        _ => None,
    }
}

/// v1.39.0: 군용 5종 커넥터(VG95234 / MIL-DTL-5015 / 38999 / 26482 / 83513 Micro-D) 쉘 ↔ 표준 핀 배열 테이블
#[derive(Debug, Clone, Copy)]
pub struct MilitaryPinOption {
    pub shell: &'static str,
    pub code: &'static str,
    pub pin_count: u32,
    pub contact_size: &'static str,
}

pub const VG95234_PIN_OPTIONS: &[MilitaryPinOption] = &[
    MilitaryPinOption { shell: "10SL", code: "10SL-4", pin_count: 2, contact_size: "#16" },
    MilitaryPinOption { shell: "10SL", code: "10SL-3", pin_count: 3, contact_size: "#16" },
    MilitaryPinOption { shell: "12S",  code: "12S-3",  pin_count: 2, contact_size: "#16" },
    MilitaryPinOption { shell: "14S",  code: "14S-9",  pin_count: 2, contact_size: "#16" },
    MilitaryPinOption { shell: "14S",  code: "14S-7",  pin_count: 3, contact_size: "#16" },
    MilitaryPinOption { shell: "14S",  code: "14S-2",  pin_count: 4, contact_size: "#16" },
    MilitaryPinOption { shell: "14S",  code: "14S-5",  pin_count: 5, contact_size: "#16" },
    MilitaryPinOption { shell: "14S",  code: "14S-6",  pin_count: 6, contact_size: "#16" },
    MilitaryPinOption { shell: "16S",  code: "16S-4",  pin_count: 2, contact_size: "#16" },
    MilitaryPinOption { shell: "16S",  code: "16S-5",  pin_count: 3, contact_size: "#16" },
    MilitaryPinOption { shell: "16S",  code: "16S-1",  pin_count: 7, contact_size: "#16" },
    MilitaryPinOption { shell: "16",   code: "16-11",  pin_count: 2, contact_size: "#12" },
    MilitaryPinOption { shell: "16",   code: "16-10",  pin_count: 3, contact_size: "#12" },
    MilitaryPinOption { shell: "16",   code: "16-9",   pin_count: 4, contact_size: "#12/#16" },
    MilitaryPinOption { shell: "18",   code: "18-3",   pin_count: 2, contact_size: "#12" },
    MilitaryPinOption { shell: "18",   code: "18-10",  pin_count: 4, contact_size: "#12" },
    MilitaryPinOption { shell: "18",   code: "18-11",  pin_count: 5, contact_size: "#12" },
    MilitaryPinOption { shell: "18",   code: "18-12",  pin_count: 6, contact_size: "#16" },
    MilitaryPinOption { shell: "18",   code: "18-9",   pin_count: 7, contact_size: "#12/#16" },
    MilitaryPinOption { shell: "18",   code: "18-8",   pin_count: 8, contact_size: "#12/#16" },
    MilitaryPinOption { shell: "18",   code: "18-1",   pin_count: 10, contact_size: "#16" },
    MilitaryPinOption { shell: "20",   code: "20-2",   pin_count: 1, contact_size: "#0" },
    MilitaryPinOption { shell: "20",   code: "20-4",   pin_count: 4, contact_size: "#12" },
    MilitaryPinOption { shell: "20",   code: "20-15",  pin_count: 7, contact_size: "#12" },
    MilitaryPinOption { shell: "20",   code: "20-7",   pin_count: 8, contact_size: "#16" },
    MilitaryPinOption { shell: "20",   code: "20-16",  pin_count: 9, contact_size: "#12/#16" },
    MilitaryPinOption { shell: "20",   code: "20-27",  pin_count: 14, contact_size: "#16" },
    MilitaryPinOption { shell: "20",   code: "20-29",  pin_count: 17, contact_size: "#16" },
    MilitaryPinOption { shell: "22",   code: "22-2",   pin_count: 3, contact_size: "#8" },
    MilitaryPinOption { shell: "22",   code: "22-22",  pin_count: 4, contact_size: "#8" },
    MilitaryPinOption { shell: "22",   code: "22-23",  pin_count: 8, contact_size: "#12" },
    MilitaryPinOption { shell: "22",   code: "22-19",  pin_count: 14, contact_size: "#16" },
    MilitaryPinOption { shell: "22",   code: "22-14",  pin_count: 19, contact_size: "#16" },
    MilitaryPinOption { shell: "24",   code: "24-2",   pin_count: 7, contact_size: "#12" },
    MilitaryPinOption { shell: "24",   code: "24-10",  pin_count: 7, contact_size: "#8" },
    MilitaryPinOption { shell: "24",   code: "24-11",  pin_count: 9, contact_size: "#8/#12" },
    MilitaryPinOption { shell: "24",   code: "24-5",   pin_count: 16, contact_size: "#16" },
    MilitaryPinOption { shell: "24",   code: "24-28",  pin_count: 24, contact_size: "#16" },
    MilitaryPinOption { shell: "28",   code: "28-6",   pin_count: 3, contact_size: "#4" },
    MilitaryPinOption { shell: "28",   code: "28-2",   pin_count: 14, contact_size: "#12/#16" },
    MilitaryPinOption { shell: "28",   code: "28-16",  pin_count: 20, contact_size: "#16" },
    MilitaryPinOption { shell: "28",   code: "28-11",  pin_count: 22, contact_size: "#12/#16" },
    MilitaryPinOption { shell: "28",   code: "28-12",  pin_count: 26, contact_size: "#16" },
    MilitaryPinOption { shell: "28",   code: "28-21",  pin_count: 37, contact_size: "#16" },
    MilitaryPinOption { shell: "32",   code: "32-17",  pin_count: 4, contact_size: "#4" },
    MilitaryPinOption { shell: "32",   code: "32-1",   pin_count: 5, contact_size: "#0/#12" },
    MilitaryPinOption { shell: "32",   code: "32-6",   pin_count: 23, contact_size: "#4/#8/#12/#16" },
    MilitaryPinOption { shell: "32",   code: "32-7",   pin_count: 35, contact_size: "#12/#16" },
    MilitaryPinOption { shell: "36",   code: "36-5",   pin_count: 4, contact_size: "#0" },
    MilitaryPinOption { shell: "36",   code: "36-6",   pin_count: 6, contact_size: "#0/#4" },
    MilitaryPinOption { shell: "36",   code: "36-9",   pin_count: 31, contact_size: "#4/#8/#12/#16" },
    MilitaryPinOption { shell: "36",   code: "36-15",  pin_count: 35, contact_size: "#16" },
    MilitaryPinOption { shell: "36",   code: "36-10",  pin_count: 48, contact_size: "#16" },
];

pub const MIL38999_PIN_OPTIONS: &[MilitaryPinOption] = &[
    MilitaryPinOption { shell: "09", code: "9-98",  pin_count: 3, contact_size: "#20" },
    MilitaryPinOption { shell: "09", code: "9-35",  pin_count: 6, contact_size: "#22D" },
    MilitaryPinOption { shell: "11", code: "11-2",  pin_count: 2, contact_size: "#16" },
    MilitaryPinOption { shell: "11", code: "11-4",  pin_count: 4, contact_size: "#20" },
    MilitaryPinOption { shell: "11", code: "11-5",  pin_count: 5, contact_size: "#20" },
    MilitaryPinOption { shell: "11", code: "11-98", pin_count: 6, contact_size: "#20" },
    MilitaryPinOption { shell: "11", code: "11-35", pin_count: 13, contact_size: "#22D" },
    MilitaryPinOption { shell: "13", code: "13-4",  pin_count: 4, contact_size: "#16" },
    MilitaryPinOption { shell: "13", code: "13-8",  pin_count: 8, contact_size: "#20" },
    MilitaryPinOption { shell: "13", code: "13-98", pin_count: 10, contact_size: "#20" },
    MilitaryPinOption { shell: "13", code: "13-35", pin_count: 22, contact_size: "#22D" },
    MilitaryPinOption { shell: "15", code: "15-5",  pin_count: 5, contact_size: "#16" },
    MilitaryPinOption { shell: "15", code: "15-15", pin_count: 15, contact_size: "#16/#20" },
    MilitaryPinOption { shell: "15", code: "15-18", pin_count: 18, contact_size: "#20" },
    MilitaryPinOption { shell: "15", code: "15-19", pin_count: 19, contact_size: "#20" },
    MilitaryPinOption { shell: "15", code: "15-35", pin_count: 37, contact_size: "#22D" },
    MilitaryPinOption { shell: "17", code: "17-6",  pin_count: 6, contact_size: "#12" },
    MilitaryPinOption { shell: "17", code: "17-8",  pin_count: 8, contact_size: "#16" },
    MilitaryPinOption { shell: "17", code: "17-26", pin_count: 26, contact_size: "#20" },
    MilitaryPinOption { shell: "17", code: "17-35", pin_count: 55, contact_size: "#22D" },
    MilitaryPinOption { shell: "19", code: "19-11", pin_count: 11, contact_size: "#16" },
    MilitaryPinOption { shell: "19", code: "19-32", pin_count: 32, contact_size: "#20" },
    MilitaryPinOption { shell: "19", code: "19-35", pin_count: 66, contact_size: "#22D" },
    MilitaryPinOption { shell: "21", code: "21-11", pin_count: 11, contact_size: "#12" },
    MilitaryPinOption { shell: "21", code: "21-16", pin_count: 16, contact_size: "#16" },
    MilitaryPinOption { shell: "21", code: "21-41", pin_count: 41, contact_size: "#20" },
    MilitaryPinOption { shell: "21", code: "21-35", pin_count: 79, contact_size: "#22D" },
    MilitaryPinOption { shell: "23", code: "23-21", pin_count: 21, contact_size: "#16" },
    MilitaryPinOption { shell: "23", code: "23-53", pin_count: 53, contact_size: "#20" },
    MilitaryPinOption { shell: "23", code: "23-55", pin_count: 55, contact_size: "#20" },
    MilitaryPinOption { shell: "25", code: "25-19", pin_count: 19, contact_size: "#12" },
    MilitaryPinOption { shell: "25", code: "25-24", pin_count: 24, contact_size: "#12/#16" },
    MilitaryPinOption { shell: "25", code: "25-29", pin_count: 29, contact_size: "#16" },
    MilitaryPinOption { shell: "25", code: "25-61", pin_count: 61, contact_size: "#20" },
];

pub const MIL26482_PIN_OPTIONS: &[MilitaryPinOption] = &[
    MilitaryPinOption { shell: "08", code: "8-2",   pin_count: 2, contact_size: "#20" },
    MilitaryPinOption { shell: "08", code: "8-3",   pin_count: 3, contact_size: "#20" },
    MilitaryPinOption { shell: "08", code: "8-4",   pin_count: 4, contact_size: "#20" },
    MilitaryPinOption { shell: "10", code: "10-6",  pin_count: 6, contact_size: "#20" },
    MilitaryPinOption { shell: "12", code: "12-3",  pin_count: 3, contact_size: "#16" },
    MilitaryPinOption { shell: "12", code: "12-8",  pin_count: 8, contact_size: "#20" },
    MilitaryPinOption { shell: "12", code: "12-10", pin_count: 10, contact_size: "#20" },
    MilitaryPinOption { shell: "14", code: "14-5",  pin_count: 5, contact_size: "#16" },
    MilitaryPinOption { shell: "14", code: "14-12", pin_count: 12, contact_size: "#16/#20" },
    MilitaryPinOption { shell: "14", code: "14-15", pin_count: 15, contact_size: "#16/#20" },
    MilitaryPinOption { shell: "14", code: "14-18", pin_count: 18, contact_size: "#20" },
    MilitaryPinOption { shell: "14", code: "14-19", pin_count: 19, contact_size: "#20" },
    MilitaryPinOption { shell: "16", code: "16-8",  pin_count: 8, contact_size: "#16" },
    MilitaryPinOption { shell: "16", code: "16-23", pin_count: 23, contact_size: "#16/#20" },
    MilitaryPinOption { shell: "16", code: "16-26", pin_count: 26, contact_size: "#20" },
    MilitaryPinOption { shell: "18", code: "18-11", pin_count: 11, contact_size: "#16" },
    MilitaryPinOption { shell: "18", code: "18-32", pin_count: 32, contact_size: "#20" },
    MilitaryPinOption { shell: "20", code: "20-16", pin_count: 16, contact_size: "#16" },
    MilitaryPinOption { shell: "20", code: "20-39", pin_count: 39, contact_size: "#16/#20" },
    MilitaryPinOption { shell: "20", code: "20-41", pin_count: 41, contact_size: "#20" },
    MilitaryPinOption { shell: "22", code: "22-21", pin_count: 21, contact_size: "#16" },
    MilitaryPinOption { shell: "22", code: "22-41", pin_count: 41, contact_size: "#16/#20" },
    MilitaryPinOption { shell: "22", code: "22-55", pin_count: 55, contact_size: "#20" },
];

pub const MICROD_PIN_OPTIONS: &[MilitaryPinOption] = &[
    MilitaryPinOption { shell: "A(9P)",  code: "9P",  pin_count: 9,  contact_size: "#24" },
    MilitaryPinOption { shell: "B(15P)", code: "15P", pin_count: 15, contact_size: "#24" },
    MilitaryPinOption { shell: "C(21P)", code: "21P", pin_count: 21, contact_size: "#24" },
    MilitaryPinOption { shell: "D(25P)", code: "25P", pin_count: 25, contact_size: "#24" },
    MilitaryPinOption { shell: "E(31P)", code: "31P", pin_count: 31, contact_size: "#24" },
    MilitaryPinOption { shell: "F(37P)", code: "37P", pin_count: 37, contact_size: "#24" },
    MilitaryPinOption { shell: "G(51P)", code: "51P", pin_count: 51, contact_size: "#24" },
];

/// 군용 커넥터 종류 문자열을 표준 테이블로 매핑합니다.
pub fn military_pin_table(finish: &str) -> Option<&'static [MilitaryPinOption]> {
    match finish {
        "vg95234" | "vg95234_straight" | "vg95234_angle90" | "conn_mil5015" => Some(VG95234_PIN_OPTIONS),
        "conn_mil38999" => Some(MIL38999_PIN_OPTIONS),
        "conn_mil26482" => Some(MIL26482_PIN_OPTIONS),
        "conn_microd" => Some(MICROD_PIN_OPTIONS),
        _ => None,
    }
}

/// 시작/끝 단자 중 우선 적용할 군용 커넥터 패밀리를 반환합니다 (VG95234 우선).
pub fn active_military_family<'a>(start_fin: &'a str, end_fin: &'a str) -> Option<&'a str> {
    if matches!(start_fin, "vg95234" | "vg95234_straight" | "vg95234_angle90") {
        Some(start_fin)
    } else if matches!(end_fin, "vg95234" | "vg95234_straight" | "vg95234_angle90") {
        Some(end_fin)
    } else if is_military_connector_finish(start_fin) {
        Some(start_fin)
    } else if is_military_connector_finish(end_fin) {
        Some(end_fin)
    } else {
        None
    }
}

/// `mil_pin_choice` 문자열(`"7"`, `"18-1"`, `"18-1|10"`, `""`)에서 핀 수를 파싱합니다.
pub fn parse_mil_pin_choice(raw: &str) -> Option<u32> {
    let s = raw.trim();
    if s.is_empty() || s.eq_ignore_ascii_case("auto") {
        return None;
    }
    if let Some((_, tail)) = s.rsplit_once('|') {
        if let Ok(n) = tail.trim().parse::<u32>() {
            if n >= 1 {
                return Some(n.clamp(1, 200));
            }
        }
    }
    if let Ok(n) = s.parse::<u32>() {
        if n >= 1 {
            return Some(n.clamp(1, 200));
        }
    }
    // 배열 코드(예: "18-1")로도 역조회 허용
    for tbl in [VG95234_PIN_OPTIONS, MIL38999_PIN_OPTIONS, MIL26482_PIN_OPTIONS, MICROD_PIN_OPTIONS] {
        if let Some(opt) = tbl.iter().find(|o| o.code.eq_ignore_ascii_case(s)) {
            return Some(opt.pin_count);
        }
    }
    None
}

/// 선택한 군용 커넥터와 쉘 크기에 따라 드롭다운 `choices` 배열을 생성합니다.
/// - `shell == "auto"`(또는 빈 값): 전체 대표 핀수를 중복 제거해 오름차순으로 보여주고 추천 쉘을 함께 표기합니다.
/// - 특정 쉘(예: `"20"`): 해당 쉘에서 실제 적용 가능한 핀수(배열)만 필터링해 표시합니다.
pub fn military_pin_choices_for(finish: &str, shell: &str) -> Vec<serde_json::Value> {
    let Some(tbl) = military_pin_table(finish) else {
        return Vec::new();
    };
    let sh_trim = shell.trim();
    let is_auto = sh_trim.is_empty() || sh_trim.eq_ignore_ascii_case("auto");
    let mut out: Vec<serde_json::Value> = Vec::new();
    let mut seen: Vec<u32> = Vec::new();
    let is_vg_or_5015 = matches!(finish, "vg95234" | "vg95234_straight" | "vg95234_angle90" | "conn_mil5015");

    if !is_auto && is_vg_or_5015 {
        let mut filtered: Vec<&MilitaryPinOption> = tbl
            .iter()
            .filter(|o| o.shell.eq_ignore_ascii_case(sh_trim))
            .collect();
        filtered.sort_by_key(|o| o.pin_count);
        for o in filtered {
            if seen.contains(&o.pin_count) {
                continue;
            }
            seen.push(o.pin_count);
            out.push(serde_json::json!({
                "const": o.pin_count.to_string(),
                "title": format!("{}핀 · {} ({})", o.pin_count, o.code, o.contact_size)
            }));
        }
    } else {
        let mut all_sorted: Vec<&MilitaryPinOption> = tbl.iter().collect();
        all_sorted.sort_by_key(|o| (o.pin_count, o.shell));
        for o in all_sorted {
            if seen.contains(&o.pin_count) {
                continue;
            }
            seen.push(o.pin_count);
            let title = if finish == "conn_microd" {
                format!("{}핀 · Shell {}", o.pin_count, o.shell)
            } else {
                format!("{}핀 · Shell {} · {} ({})", o.pin_count, o.shell, o.code, o.contact_size)
            };
            out.push(serde_json::json!({
                "const": o.pin_count.to_string(),
                "title": title
            }));
        }
    }
    out
}

/// 특정 VG95234/MIL-5015 쉘에서 허용되는 핀수인지 확인합니다 (드롭다운 안내·보정용).
#[allow(dead_code)]
pub fn is_valid_pin_count_for_shell(finish: &str, shell: &str, pin_count: u32) -> bool {
    let sh_trim = shell.trim();
    if sh_trim.is_empty() || sh_trim.eq_ignore_ascii_case("auto") {
        return true;
    }
    let Some(tbl) = military_pin_table(finish) else {
        return true;
    };
    let is_vg_or_5015 = matches!(finish, "vg95234" | "vg95234_straight" | "vg95234_angle90" | "conn_mil5015");
    if !is_vg_or_5015 {
        return true;
    }
    let any_shell = tbl.iter().any(|o| o.shell.eq_ignore_ascii_case(sh_trim));
    if !any_shell {
        return true;
    }
    tbl.iter()
        .any(|o| o.shell.eq_ignore_ascii_case(sh_trim) && o.pin_count == pin_count)
}

/// v1.17.0: XT30/60/90·Anderson 무외피 2선(적/흑 밀착 병렬) 위 보호피복 적용 시 두 선을 모두 감싸는 등가 외경(mm) 산출
pub fn effective_twin_sleeve_base_od(single_core_od_mm: f64, bundle_od_mm: f64) -> f64 {
    let wire_od = single_core_od_mm.clamp(1.6, 5.2);
    (wire_od * 2.0 + 0.4).max(bundle_od_mm)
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
    #[serde(default = "default_max_temp_c")]
    max_temp_c: f64,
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
    for k in ["label", "od_mm", "fixed_bend_mult", "flexible_bend_mult", "weight_g_per_m", "ampacity_a", "max_temp_c", "shielded"] {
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
            if WIRE_TABLE.iter().any(|w| w.id.eq_ignore_ascii_case(&sid)) {
                return Err(invalid_input(
                    "spec_id",
                    format!("`{sid}`는 기본 내장 규격 ID와 충돌합니다. 다른 커스텀 ID를 사용해 주세요 (예: custom_{sid})."),
                ));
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
                max_temp_c: p.max_temp_c.clamp(40.0, 300.0),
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
