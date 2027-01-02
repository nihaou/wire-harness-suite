//! VG95234 (MIL-DTL-5015 리버스 바요넷) 군용/산업용 원형 커넥터 3D CAD 모델링 엔진 (v0.4.6)
//! - DIN VG95234 규격 쉘 사이즈 12종 (`10SL` ~ `36`) 실측 치수표 내장
//! - **스트레이트(Straight) vs 90° 앵글(Angle 90°)** 명확 분리 지원 (플러그·리셉터클·결합 세트 모두 적용)
//! - 위치(`mount_target`: 원 중심·점·면) + 생성 방향 기준면(`dir_target`) 분리 선택 + 면 법선 오프셋(`face_offset_mm`: +띄움/-안쪽) 지원
//! - 90° 앵글 엘보는 해석적 중공 토러스 회전(`solid.revolve`)으로 생성해 모든 쉘·각도에서 SMLib 스윕 오류 없이 모델링됩니다.
//! - 생성 직후 결합면(`mate_anchor`) 및 케이블 인입포트(`cable_port`)를 `storage@0.1`에 자동 등록하여
//!   `route-between-ports`, `mate-connectors`, `unmate-connectors`와 즉시 연동됩니다.

use std::f64::consts::PI;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::harness_mod::{
    extract_created_curves_3d, extract_scalar_sketch_ref, group_harness_bodies,
    group_harness_timeline, hide_sketches_in_browser, invalid_input, is_preview_mode, log_msg,
    mm_expr, parse_vec3, push_unique_u64, push_unique_val, resolve_waypoint, run_cmd,
    sanitize_dialog_text, vec_add, vec_cross, vec_dot, vec_norm, vec_scale, vec_sub,
    ResolveContext,
};
use crate::host::{Level, PluginError};
use crate::vg95234_mod::{delete_clip_guide_pub, delete_port_pub, load_ports_pub, save_port_pub};

/// DIN VG95234 / MIL-DTL-5015 리버스 바요넷 쉘 실측 치수 (mm)
#[derive(Debug, Clone, Copy)]
pub(crate) struct Vg95234ShellSpec {
    pub size: &'static str,
    /// 리셉터클 결합 배럴 외경 d1 (mm)
    pub barrel_od: f64,
    /// 플러그 바요넷 커플링 너트 외경 D_cpl (mm)
    pub coupling_od: f64,
    /// 사각 플랜지 폭 S (mm)
    pub flange_w: f64,
    /// 플랜지 4홀 중심 피치 R (mm)
    pub hole_pitch: f64,
    /// 플랜지 취부 홀 지름 d2 (mm)
    pub hole_d: f64,
    /// 플랜지 두께 L3 (mm)
    pub flange_t: f64,
    /// 플랜지 전면 결합 배럴 돌출 길이 L2 (mm)
    pub mate_protrusion: f64,
    /// Style A 리셉터클 전체 길이 L1 (mm)
    pub recp_total_len: f64,
    /// Style M 일자 플러그 전체 길이 (백쉘·부트 포함, mm)
    pub plug_total_len: f64,
    /// 후면 백쉘/케이블 글랜드 외경 (mm)
    pub backshell_od: f64,
    /// Style A/B 리셉터클 후면 배럴 외경 D1 (05_VG95234 Style.pdf p.8, mm)
    pub recp_rear_od: f64,
    /// Style M/YHB08SBT 부트 어댑터 립/그루브 외경 D5 (05_VG95234 Style.pdf p.14/16, mm)
    pub endbell_lip_od: f64,
}

pub(crate) const VG95234_SHELLS: &[Vg95234ShellSpec] = &[
    Vg95234ShellSpec { size: "10SL", barrel_od: 18.2, coupling_od: 22.8, flange_w: 25.4, hole_pitch: 18.2, hole_d: 3.2, flange_t: 2.8, mate_protrusion: 14.2, recp_total_len: 24.7, plug_total_len: 50.0, backshell_od: 14.5, recp_rear_od: 16.2, endbell_lip_od: 16.3 },
    Vg95234ShellSpec { size: "12S",  barrel_od: 21.4, coupling_od: 26.0, flange_w: 28.0, hole_pitch: 20.6, hole_d: 3.2, flange_t: 3.2, mate_protrusion: 14.2, recp_total_len: 24.7, plug_total_len: 50.0, backshell_od: 17.0, recp_rear_od: 16.2, endbell_lip_od: 18.0 },
    Vg95234ShellSpec { size: "14S",  barrel_od: 24.6, coupling_od: 29.2, flange_w: 30.0, hole_pitch: 23.0, hole_d: 3.2, flange_t: 3.2, mate_protrusion: 14.2, recp_total_len: 24.7, plug_total_len: 52.0, backshell_od: 19.5, recp_rear_od: 19.2, endbell_lip_od: 20.0 },
    Vg95234ShellSpec { size: "16S",  barrel_od: 27.4, coupling_od: 32.0, flange_w: 32.5, hole_pitch: 24.6, hole_d: 3.2, flange_t: 3.2, mate_protrusion: 14.2, recp_total_len: 24.7, plug_total_len: 52.0, backshell_od: 22.0, recp_rear_od: 22.4, endbell_lip_od: 23.0 },
    Vg95234ShellSpec { size: "16",   barrel_od: 27.4, coupling_od: 32.0, flange_w: 32.5, hole_pitch: 24.6, hole_d: 3.2, flange_t: 3.2, mate_protrusion: 19.0, recp_total_len: 33.8, plug_total_len: 60.0, backshell_od: 22.0, recp_rear_od: 22.4, endbell_lip_od: 23.0 },
    Vg95234ShellSpec { size: "18",   barrel_od: 30.8, coupling_od: 36.5, flange_w: 35.0, hole_pitch: 27.0, hole_d: 3.2, flange_t: 4.0, mate_protrusion: 19.0, recp_total_len: 33.8, plug_total_len: 62.0, backshell_od: 25.0, recp_rear_od: 25.6, endbell_lip_od: 24.5 },
    Vg95234ShellSpec { size: "20",   barrel_od: 34.16, coupling_od: 39.9, flange_w: 38.0, hole_pitch: 29.39, hole_d: 3.23, flange_t: 3.99, mate_protrusion: 19.0, recp_total_len: 33.81, plug_total_len: 64.0, backshell_od: 28.5, recp_rear_od: 28.73, endbell_lip_od: 28.5 },
    Vg95234ShellSpec { size: "22",   barrel_od: 37.4, coupling_od: 43.1, flange_w: 41.0, hole_pitch: 31.8, hole_d: 3.2, flange_t: 4.0, mate_protrusion: 19.0, recp_total_len: 33.8, plug_total_len: 64.0, backshell_od: 31.5, recp_rear_od: 32.0, endbell_lip_od: 30.5 },
    Vg95234ShellSpec { size: "24",   barrel_od: 40.9, coupling_od: 46.6, flange_w: 44.5, hole_pitch: 34.9, hole_d: 3.7, flange_t: 4.0, mate_protrusion: 20.6, recp_total_len: 33.8, plug_total_len: 68.0, backshell_od: 35.0, recp_rear_od: 35.3, endbell_lip_od: 34.5 },
    Vg95234ShellSpec { size: "28",   barrel_od: 46.7, coupling_od: 53.4, flange_w: 50.8, hole_pitch: 39.7, hole_d: 3.7, flange_t: 4.0, mate_protrusion: 20.6, recp_total_len: 33.8, plug_total_len: 70.0, backshell_od: 40.5, recp_rear_od: 41.4, endbell_lip_od: 37.5 },
    Vg95234ShellSpec { size: "32",   barrel_od: 53.4, coupling_od: 60.1, flange_w: 57.0, hole_pitch: 44.5, hole_d: 4.3, flange_t: 4.0, mate_protrusion: 22.2, recp_total_len: 33.8, plug_total_len: 74.0, backshell_od: 46.5, recp_rear_od: 47.8, endbell_lip_od: 44.0 },
    Vg95234ShellSpec { size: "36",   barrel_od: 59.6, coupling_od: 66.3, flange_w: 63.5, hole_pitch: 49.2, hole_d: 4.3, flange_t: 4.0, mate_protrusion: 22.2, recp_total_len: 33.8, plug_total_len: 76.0, backshell_od: 52.5, recp_rear_od: 52.6, endbell_lip_od: 48.5 },
];

pub(crate) fn find_vg95234_shell(size: &str) -> Vg95234ShellSpec {
    let key = size.trim().to_ascii_uppercase();
    VG95234_SHELLS
        .iter()
        .copied()
        .find(|s| s.size.eq_ignore_ascii_case(&key))
        .unwrap_or(VG95234_SHELLS[5]) // default: Shell 18
}

#[derive(Debug, Deserialize)]
struct CreateVg95234Params {
    #[serde(default = "default_vg_action")]
    action: String,
    #[serde(default)]
    target_component: Vec<Value>,
    #[serde(default = "default_hw_vg95234")]
    hardware_family: String,
    #[serde(default)]
    mount_target: Vec<Value>,
    #[serde(default)]
    dir_target: Vec<Value>,
    #[serde(default)]
    connector_id: String,
    #[serde(default = "default_shell_18")]
    shell_size: String,
    #[serde(default = "default_gland_m20")]
    gland_size: String,
    #[serde(default = "default_tb_pitch")]
    tb_pitch_mm: f64,
    #[serde(default = "default_conn_type")]
    connector_type: String,
    #[serde(default = "default_straight")]
    backshell_style: String,
    #[serde(default = "default_boot_preset")]
    boot_orient_preset: String,
    #[serde(default)]
    elbow_angle_deg: f64,
    #[serde(default = "default_boot_bend")]
    boot_bend_deg: f64,
    #[serde(default = "default_pin_count")]
    pin_count: u32,
    #[serde(default)]
    mil_pin_choice: String,
    #[serde(default = "default_auto")]
    contact_gender: String,
    #[serde(default = "default_olive")]
    finish: String,
    #[serde(default = "default_axis_pz")]
    mount_axis: String,
    #[serde(default)]
    flip_direction: bool,
    #[serde(default)]
    face_offset_mm: f64,
    #[serde(default)]
    origin_x: f64,
    #[serde(default)]
    origin_y: f64,
    #[serde(default)]
    origin_z: f64,
    #[serde(default = "default_stub")]
    default_stub_mm: f64,
    #[serde(default = "default_true")]
    auto_register_port: bool,
    #[serde(default = "default_true")]
    hide_helper_sketches: bool,
    #[serde(default = "default_true")]
    group_bodies: bool,
    #[serde(default)]
    group_timeline: bool,
}

fn default_vg_action() -> String { "create".to_string() }
fn default_hw_vg95234() -> String { "vg95234".to_string() }
fn default_gland_m20() -> String { "M20".to_string() }
fn default_tb_pitch() -> f64 { 6.2 }
fn default_shell_18() -> String { "18".to_string() }
fn default_conn_type() -> String { "plug".to_string() }
fn default_straight() -> String { "straight".to_string() }
fn default_boot_preset() -> String { "custom".to_string() }
fn default_boot_bend() -> f64 { 90.0 }
fn default_pin_count() -> u32 { 7 }
fn default_auto() -> String { "auto".to_string() }
fn default_olive() -> String { "olive_drab".to_string() }
fn default_axis_pz() -> String { "pz".to_string() }
fn default_stub() -> f64 { 25.0 }
fn default_true() -> bool { true }

pub(crate) fn resolve_boot_clock_deg(preset: &str, custom_deg: f64) -> f64 {
    match preset.trim() {
        "0" => 0.0,
        "45" => 45.0,
        "90" => 90.0,
        "135" => 135.0,
        "180" => 180.0,
        "225" => 225.0,
        "270" => 270.0,
        "315" => 315.0,
        _ => custom_deg.rem_euclid(360.0),
    }
}

fn finish_colors(finish: &str) -> (&'static str, &'static str) {
    match finish {
        "black_anodized" => ("#22262c", "#181b20"),
        "nickel_silver" => ("#b8c1ca", "#99a3ad"),
        _ => ("#4b5842", "#3b4734"), // 군용 올리브 드랍 (VG95234 표준 카드뮴 도금)
    }
}

fn axis_from_code(code: &str) -> [f64; 3] {
    match code {
        "nz" => [0.0, 0.0, -1.0],
        "px" => [1.0, 0.0, 0.0],
        "nx" => [-1.0, 0.0, 0.0],
        "py" => [0.0, 1.0, 0.0],
        "ny" => [0.0, -1.0, 0.0],
        _ => [0.0, 0.0, 1.0],
    }
}

fn make_frame(axis_raw: [f64; 3]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let z = vec_norm(axis_raw).unwrap_or([0.0, 0.0, 1.0]);
    let ref_v = if z[2].abs() < 0.85 {
        [0.0, 0.0, 1.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let x = vec_norm(vec_cross(ref_v, z)).unwrap_or([1.0, 0.0, 0.0]);
    let y = vec_norm(vec_cross(z, x)).unwrap_or([0.0, 1.0, 0.0]);
    (x, y, z)
}

/// MIL-DTL-5015 / VG95234 표준 접점(AS39029) 실물 치수 (mm)
#[derive(Debug, Clone, Copy)]
pub(crate) struct Vg95234ContactMetrics {
    /// 접점 규격 코드 (`"0"`, `"4"`, `"8"`, `"12"`, `"16"`, `"20"`)
    pub contact_size: &'static str,
    /// 수핀 결합부 실물 외경 (mm)
    pub pin_od_mm: f64,
    /// 암소켓 내경 (끼워맞춤 공차 포함, mm)
    pub socket_bore_mm: f64,
    /// 암소켓 황동/금도금 슬리브 외경 (mm)
    pub socket_outer_mm: f64,
    /// 수핀 돌출 길이 (mm)
    pub pin_protrude_mm: f64,
}

const VG_CONTACT_TABLE: &[(&str, f64, f64, f64)] = &[
    // (contact_size, pin_od_mm, socket_bore_mm, socket_outer_mm) — 05_VG95234 Style.pdf p.18 실측
    ("0", 9.10, 9.15, 13.20),
    ("4", 5.75, 5.80, 8.60),
    ("8", 3.60, 3.65, 6.50),
    ("12", 2.40, 2.45, 4.80),
    ("16", 1.60, 1.65, 3.20),
    ("20", 1.02, 1.10, 1.80),
];

fn preferred_vg_contact_size(shell_size: &str, pin_count: usize) -> &'static str {
    let sh = shell_size.trim().to_ascii_uppercase();
    match sh.as_str() {
        "10SL" | "12S" => {
            if pin_count <= 3 { "16" } else { "20" }
        }
        "14S" => {
            if pin_count <= 1 { "12" } else if pin_count <= 6 { "16" } else { "20" }
        }
        "16S" | "16" => {
            if pin_count <= 2 { "12" } else if pin_count <= 7 { "16" } else { "20" }
        }
        "18" => {
            if pin_count <= 1 { "4" } else if pin_count <= 4 { "12" } else if pin_count <= 10 { "16" } else { "20" }
        }
        "20" | "22" => {
            if pin_count <= 1 { "4" } else if pin_count <= 3 { "8" } else if pin_count <= 8 { "12" } else if pin_count <= 17 { "16" } else { "20" }
        }
        "24" => {
            if pin_count <= 1 { "0" } else if pin_count <= 2 { "4" } else if pin_count <= 5 { "8" } else if pin_count <= 12 { "12" } else { "16" }
        }
        "28" => {
            if pin_count <= 1 { "0" } else if pin_count <= 3 { "4" } else if pin_count <= 6 { "8" } else if pin_count <= 14 { "12" } else { "16" }
        }
        _ => {
            // 32, 36
            if pin_count <= 1 { "0" } else if pin_count <= 3 { "4" } else if pin_count <= 8 { "8" } else if pin_count <= 18 { "12" } else { "16" }
        }
    }
}

/// 쉘 규격·핀 수·인서트 내경에 맞춰 실물 MIL-DTL-5015/VG95234 접점 치수를 산출합니다.
/// 고밀도 배열에서는 인접 소켓 슬리브와 절연벽(최소 0.35mm) 간섭이 없도록 표준 하향 규격을 자동 선택합니다.
pub(crate) fn resolve_vg95234_contact_metrics(
    spec: Vg95234ShellSpec,
    pin_count: usize,
    cavity_r: f64,
) -> Vg95234ContactMetrics {
    let n = pin_count.clamp(1, 19);
    let r_ins = (cavity_r - 0.15).max(2.5);
    let layout = layout_contact_pins(n, (cavity_r - 0.4).max(1.8));
    let min_center_dist = if layout.len() >= 2 {
        let mut md = f64::INFINITY;
        for i in 0..layout.len() {
            for j in (i + 1)..layout.len() {
                let dx = layout[i][0] - layout[j][0];
                let dy = layout[i][1] - layout[j][1];
                let d = (dx * dx + dy * dy).sqrt();
                if d < md {
                    md = d;
                }
            }
        }
        md
    } else {
        r_ins * 2.0
    };
    let max_r_from_rim = layout
        .iter()
        .map(|[x, y]| r_ins - (x * x + y * y).sqrt() - 0.35)
        .fold(f64::INFINITY, f64::min)
        .max(0.5);
    let max_outer_from_pitch = (min_center_dist - 0.35).max(1.0);
    let max_outer_allowed = max_outer_from_pitch.min(max_r_from_rim * 2.0).max(1.0);

    let pref = preferred_vg_contact_size(spec.size, n);
    let start_idx = VG_CONTACT_TABLE
        .iter()
        .position(|(sz, _, _, _)| *sz == pref)
        .unwrap_or(4);

    for &(sz, pin_od, bore, sock_out) in &VG_CONTACT_TABLE[start_idx..] {
        if sock_out <= max_outer_allowed + 0.05 || sz == "20" {
            let eff_sock_out = sock_out.min(max_outer_allowed).max(bore + 0.25);
            let pin_protrude = (pin_od * 1.9 + 3.2).clamp(5.0, 8.8);
            return Vg95234ContactMetrics {
                contact_size: sz,
                pin_od_mm: pin_od,
                socket_bore_mm: bore,
                socket_outer_mm: eff_sock_out,
                pin_protrude_mm: pin_protrude,
            };
        }
    }
    Vg95234ContactMetrics {
        contact_size: "20",
        pin_od_mm: 1.02,
        socket_bore_mm: 1.10,
        socket_outer_mm: 1.65_f64.min(max_outer_allowed).max(1.30),
        pin_protrude_mm: 5.1,
    }
}

/// VG95234 기본 접점 규칙 (v1.36.0):
/// - 바요넷 플러그(`plug`) 기본 = 수핀 (`true`, male pin)
/// - 벽면/박스 리셉터클(`receptacle_wall`/`receptacle_box`/`receptacle`) 기본 = 암소켓 (`false`, female socket hole)
/// - 명시 지정(`"pin"`/`"male"` 또는 `"socket"`/`"female"`)은 하우징 종류와 무관하게 양쪽 모두 적용
pub(crate) fn resolve_vg95234_is_male_pins(conn_kind: &str, contact_gender: &str) -> bool {
    match contact_gender.trim().to_ascii_lowercase().as_str() {
        "pin" | "male" => true,
        "socket" | "female" => false,
        _ => matches!(conn_kind.trim().to_ascii_lowercase().as_str(), "plug" | "style_n_plug90"),
    }
}

/// 원형 인서트 내부에 MIL-DTL-5015 동심원 배열로 `n`개 핀의 2D 좌표 `(x, y)`를 배치합니다.
/// v1.39.0: 멀티 프로파일 `solid.extrude` 최적화 덕분에 1~26핀까지 실형상 3D 배열로 지원!
pub(crate) fn layout_contact_pins(pin_count: usize, cavity_r: f64) -> Vec<[f64; 2]> {
    let n = pin_count.clamp(1, 26);
    let r_max = (cavity_r * 0.72).max(1.5);
    match n {
        1 => vec![[0.0, 0.0]],
        2 => vec![[-r_max * 0.55, 0.0], [r_max * 0.55, 0.0]],
        3..=6 => (0..n)
            .map(|i| {
                let a = (i as f64) * 2.0 * PI / (n as f64) + PI / 2.0;
                [r_max * 0.68 * a.cos(), r_max * 0.68 * a.sin()]
            })
            .collect(),
        7 => {
            let mut pts = vec![[0.0, 0.0]];
            for i in 0..6 {
                let a = (i as f64) * 2.0 * PI / 6.0;
                pts.push([r_max * 0.72 * a.cos(), r_max * 0.72 * a.sin()]);
            }
            pts
        }
        8..=12 => {
            let inner = (n - 7).max(2);
            let outer = n - inner;
            let mut pts = Vec::with_capacity(n);
            for i in 0..inner {
                let a = (i as f64) * 2.0 * PI / (inner as f64);
                pts.push([r_max * 0.34 * a.cos(), r_max * 0.34 * a.sin()]);
            }
            for i in 0..outer {
                let a = (i as f64) * 2.0 * PI / (outer as f64);
                pts.push([r_max * 0.80 * a.cos(), r_max * 0.80 * a.sin()]);
            }
            pts
        }
        13..=19 => {
            // 13..=19: 1 center + 6 inner + remaining outer ring
            let mut pts = vec![[0.0, 0.0]];
            for i in 0..6 {
                let a = (i as f64) * 2.0 * PI / 6.0;
                pts.push([r_max * 0.44 * a.cos(), r_max * 0.44 * a.sin()]);
            }
            let rem = n - 7;
            for i in 0..rem {
                let a = (i as f64) * 2.0 * PI / (rem as f64);
                pts.push([r_max * 0.84 * a.cos(), r_max * 0.84 * a.sin()]);
            }
            pts
        }
        _ => {
            // 20..=26: 1 center + 7 inner + remaining outer ring (balanced density)
            let mut pts = vec![[0.0, 0.0]];
            for i in 0..7 {
                let a = (i as f64) * 2.0 * PI / 7.0;
                pts.push([r_max * 0.43 * a.cos(), r_max * 0.43 * a.sin()]);
            }
            let rem = n - 8;
            for i in 0..rem {
                let a = (i as f64) * 2.0 * PI / (rem as f64) + PI / (rem as f64);
                pts.push([r_max * 0.85 * a.cos(), r_max * 0.85 * a.sin()]);
            }
            pts
        }
    }
}

/// 45° 모따기(챔퍼) 사각 플랜지 + 마스터 키(`0°`, +u) 방향 완만한 원호 정렬 노치 2D 외곽 다각형을 생성합니다.
/// (`vg95234a-20.stp` 실측: `38.0×38.0`, 챔퍼 `2.143mm`, 원호 `R=3.18mm` 중심 `21.42mm` / 깊이 `0.76mm` / 폭 `4.126mm`)
fn chamfered_square_flange_polygon(half_w: f64, chamfer: f64, notch_r: f64, notch_depth: f64) -> Vec<Value> {
    let c = chamfer.clamp(1.2, (half_w * 0.16).max(1.4));
    let nr = notch_r.clamp(1.6, (half_w * 0.30).max(2.0));
    let nd = notch_depth.clamp(0.35, (nr * 0.65).max(0.5));
    let cx = half_w + (nr - nd);
    let dx = cx - half_w;
    let half_chord = (nr * nr - dx * dx).max(0.25).sqrt();
    let alpha = (half_chord / nr).clamp(0.05, 0.99).asin();
    let mut pts = Vec::with_capacity(20);
    // +u 변(0° 마스터 키 방향): 아래쪽 → 외곽 중심 원호 스캘롭 노치 → 위쪽
    pts.push(json!([half_w, -(half_w - c)]));
    pts.push(json!([half_w, -half_chord]));
    let n_arc = 8usize;
    for i in 1..n_arc {
        let a = -alpha + 2.0 * alpha * (i as f64) / (n_arc as f64);
        let nx = cx - nr * a.cos();
        let ny = nr * a.sin();
        pts.push(json!([nx, ny]));
    }
    pts.push(json!([half_w, half_chord]));
    pts.push(json!([half_w, half_w - c]));
    // 나머지 3개 45° 모따기 코너
    pts.push(json!([half_w - c, half_w]));
    pts.push(json!([-(half_w - c), half_w]));
    pts.push(json!([-half_w, half_w - c]));
    pts.push(json!([-half_w, -(half_w - c)]));
    pts.push(json!([-(half_w - c), -half_w]));
    pts.push(json!([half_w - c, -half_w]));
    pts
}

/// 마스터 키홈 슬롯(`0°`, +u)이 뚫린 C형 중공 원통 2D 단면 다각형을 생성합니다.
/// (플러그 돌출 내부 배럴 — 별도 `cut` 불리언 없이 단일 압출 4 host_calls로 생성!)
fn slotted_ring_polygon(r_outer: f64, r_inner: f64, slot_half_w: f64) -> Vec<Value> {
    let sh = slot_half_w.clamp(0.7, r_inner * 0.45);
    let a_out = (sh / r_outer).clamp(0.03, 0.45).asin();
    let a_in = (sh / r_inner).clamp(0.03, 0.48).asin();
    let segs = 32usize;
    let mut pts = Vec::with_capacity(segs * 2 + 4);
    // 외경 원호: +a_out → 2π - a_out
    for i in 0..=segs {
        let t = (i as f64) / (segs as f64);
        let a = a_out + (2.0 * PI - 2.0 * a_out) * t;
        pts.push(json!([r_outer * a.cos(), r_outer * a.sin()]));
    }
    // 내경 원호(역방향): 2π - a_in → +a_in
    for i in 0..=segs {
        let t = (i as f64) / (segs as f64);
        let a = (2.0 * PI - a_in) - (2.0 * PI - 2.0 * a_in) * t;
        pts.push(json!([r_inner * a.cos(), r_inner * a.sin()]));
    }
    pts
}

/// 미세 널링 바요넷 커플링 너트 외곽 다각형을 생성합니다. (단일 sketch.line 1콜 유지)
fn knurled_coupling_polygon(r_outer: f64, r_valley: f64, ribs: usize) -> Vec<Value> {
    let steps = ribs * 4;
    let mut pts = Vec::with_capacity(steps);
    for i in 0..steps {
        let a = (i as f64) * 2.0 * PI / (steps as f64);
        let r = match i % 4 {
            0 | 1 => r_outer,
            _ => r_valley,
        };
        pts.push(json!([r * a.cos(), r * a.sin()]));
    }
    pts
}

struct BuildCtx {
    all_bodies: Vec<String>,
    shell_bodies: Vec<String>,
    coupling_bodies: Vec<String>,
    dark_bodies: Vec<String>,
    stud_bodies: Vec<String>,
    pin_bodies: Vec<String>,
    owned_sketches: Vec<Value>,
    owned_features: Vec<u64>,
}

impl BuildCtx {
    fn new() -> Self {
        Self {
            all_bodies: Vec::new(),
            shell_bodies: Vec::new(),
            coupling_bodies: Vec::new(),
            dark_bodies: Vec::new(),
            stud_bodies: Vec::new(),
            pin_bodies: Vec::new(),
            owned_sketches: Vec::new(),
            owned_features: Vec::new(),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn extrude_2d_profile<F>(
        &mut self,
        sketch_name: &str,
        body_name: &str,
        origin: [f64; 3],
        x_dir: [f64; 3],
        y_dir: [f64; 3],
        distance_mm: f64,
        seed_pt: [f64; 2],
        draw_fn: F,
    ) -> Result<String, PluginError>
    where
        F: FnOnce() -> Result<(), PluginError>,
    {
        let sk_res = run_cmd(
            "sketch.create",
            json!({
                "plane": {
                    "origin": origin,
                    "x_dir": x_dir,
                    "y_dir": y_dir
                },
                "name": sketch_name
            }),
        )?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sketch_name));
        let draw_res = draw_fn();
        let fin_res = run_cmd("sketch.finish", json!({}));
        draw_res?;
        let fin_val = fin_res?;
        if sk_ref.is_string() {
            if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                sk_ref = id;
            }
        }
        if let Some(sid) = sk_ref.as_u64() {
            push_unique_u64(&mut self.owned_features, sid);
        }
        push_unique_val(&mut self.owned_sketches, &sk_ref);

        let ext_res = run_cmd(
            "solid.extrude",
            json!({
                "sketch": sk_ref,
                "profiles": [{ "point": seed_pt }],
                "exact_regions": true,
                "distance": mm_expr(distance_mm.max(0.5)),
                "direction": "positive",
                "operation": "new",
                "body_name": body_name,
                "name": body_name
            }),
        )?;
        if let Some(fid) = ext_res.get("feature").and_then(|v| v.as_u64()) {
            push_unique_u64(&mut self.owned_features, fid);
        }
        let actual = ext_res
            .get("created_bodies")
            .and_then(|v| v.as_array())
            .and_then(|a| a.first())
            .and_then(|v| v.as_str())
            .unwrap_or(body_name)
            .to_string();
        if !self.all_bodies.contains(&actual) {
            self.all_bodies.push(actual.clone());
        }
        Ok(actual)
    }

    /// 동축 계단형 회전체 단면 폴리라인을 단일 `solid.revolve` 1회(총 4 host_calls)로 생성합니다.
    /// `profile_xr`: `(axial_along_w, radial_along_u)` 닫힌 단면 정점 배열.
    #[allow(clippy::too_many_arguments)]
    fn revolve_stepped_shell(
        &mut self,
        sketch_name: &str,
        body_name: &str,
        origin: [f64; 3],
        u: [f64; 3],
        w: [f64; 3],
        profile_xr: &[[f64; 2]],
        seed_xr: [f64; 2],
    ) -> Result<String, PluginError> {
        let sk_res = run_cmd(
            "sketch.create",
            json!({
                "plane": {
                    "origin": origin,
                    "x_dir": w,
                    "y_dir": u
                },
                "name": sketch_name
            }),
        )?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sketch_name));
        let poly: Vec<Value> = profile_xr.iter().map(|p| json!([p[0], p[1]])).collect();
        let draw_res = run_cmd("sketch.line", json!({ "points": poly, "closed": true }));
        let fin_res = run_cmd("sketch.finish", json!({}));
        draw_res?;
        let fin_val = fin_res?;
        if sk_ref.is_string() {
            if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                sk_ref = id;
            }
        }
        if let Some(sid) = sk_ref.as_u64() {
            push_unique_u64(&mut self.owned_features, sid);
        }
        push_unique_val(&mut self.owned_sketches, &sk_ref);

        let rev_res = run_cmd(
            "solid.revolve",
            json!({
                "sketch": sk_ref,
                "profiles": [{ "point": seed_xr }],
                "axis": { "origin": origin, "dir": w },
                "angle": "360 deg",
                "operation": "new",
                "body_name": body_name,
                "name": body_name
            }),
        )?;
        if let Some(fid) = rev_res.get("feature").and_then(|v| v.as_u64()) {
            push_unique_u64(&mut self.owned_features, fid);
        }
        let actual = rev_res
            .get("created_bodies")
            .and_then(|v| v.as_array())
            .and_then(|a| a.first())
            .and_then(|v| v.as_str())
            .unwrap_or(body_name)
            .to_string();
        if !self.all_bodies.contains(&actual) {
            self.all_bodies.push(actual.clone());
        }
        Ok(actual)
    }

    #[allow(clippy::too_many_arguments)]
    fn extrude_cylinder(
        &mut self,
        sketch_name: &str,
        body_name: &str,
        origin: [f64; 3],
        x_dir: [f64; 3],
        y_dir: [f64; 3],
        outer_r: f64,
        inner_r: Option<f64>,
        distance_mm: f64,
    ) -> Result<String, PluginError> {
        let seed = match inner_r {
            Some(ri) if ri > 0.2 && ri < outer_r - 0.2 => [0.5 * (ri + outer_r), 0.0],
            _ => [0.0, 0.0],
        };
        self.extrude_2d_profile(
            sketch_name,
            body_name,
            origin,
            x_dir,
            y_dir,
            distance_mm,
            seed,
            || {
                run_cmd(
                    "sketch.circle.center",
                    json!({ "center": [0.0, 0.0], "radius": outer_r }),
                )?;
                if let Some(ri) = inner_r {
                    if ri > 0.2 && ri < outer_r - 0.2 {
                        run_cmd(
                            "sketch.circle.center",
                            json!({ "center": [0.0, 0.0], "radius": ri }),
                        )?;
                    }
                }
                Ok(())
            },
        )
    }

    /// 암소켓 구멍이 뚫린 네오프렌 절연 인서트를 단일 `solid.extrude`로 생성합니다.
    /// 구멍이 인서트 외곽과 간섭할 정도로 조밀하면 일반 원통 인서트로 안전 폴백합니다.
    #[allow(clippy::too_many_arguments)]
    fn build_socket_insert_with_holes(
        &mut self,
        cid: &str,
        origin: [f64; 3],
        u: [f64; 3],
        v: [f64; 3],
        r_ins: f64,
        ins_len: f64,
        r_hole: f64,
        layout: &[[f64; 2]],
    ) -> Result<String, PluginError> {
        let can_cut = !layout.is_empty()
            && r_hole >= 0.35
            && layout
                .iter()
                .all(|[px, py]| (px * px + py * py).sqrt() + r_hole <= r_ins - 0.25);
        if !can_cut {
            return self.extrude_cylinder(
                &format!("VG_{cid}_InsertSk"),
                &format!("VG95234_{cid}_Insert"),
                origin,
                u,
                v,
                r_ins,
                None,
                ins_len,
            );
        }
        // 외곽 원 둘레 안쪽에서 모든 소켓 홀과 가장 먼 안전 시드점 탐색
        let mut best_seed = [r_ins * 0.92, 0.0];
        let mut best_margin = f64::NEG_INFINITY;
        for k in 0..16 {
            let a = (k as f64) * 2.0 * PI / 16.0;
            let sx = r_ins * 0.91 * a.cos();
            let sy = r_ins * 0.91 * a.sin();
            let min_gap = layout
                .iter()
                .map(|[px, py]| ((sx - px).powi(2) + (sy - py).powi(2)).sqrt() - r_hole)
                .fold(f64::INFINITY, f64::min);
            if min_gap > best_margin {
                best_margin = min_gap;
                best_seed = [sx, sy];
            }
        }
        if best_margin < 0.15 {
            return self.extrude_cylinder(
                &format!("VG_{cid}_InsertSk"),
                &format!("VG95234_{cid}_Insert"),
                origin,
                u,
                v,
                r_ins,
                None,
                ins_len,
            );
        }
        self.extrude_2d_profile(
            &format!("VG_{cid}_InsertSk"),
            &format!("VG95234_{cid}_Insert"),
            origin,
            u,
            v,
            ins_len,
            best_seed,
            || {
                run_cmd(
                    "sketch.circle.center",
                    json!({ "center": [0.0, 0.0], "radius": r_ins }),
                )?;
                for [px, py] in layout {
                    run_cmd(
                        "sketch.circle.center",
                        json!({ "center": [px, py], "radius": r_hole }),
                    )?;
                }
                Ok(())
            },
        )
    }

    /// 암소켓 황동/금도금 슬리브 링 배열을 단일 스케치(`SocketSk`)에 그려 개별 중공 원통으로 돌출합니다.
    #[allow(clippy::too_many_arguments)]
    fn build_socket_sleeves(
        &mut self,
        cid: &str,
        origin: [f64; 3],
        u: [f64; 3],
        v: [f64; 3],
        r_outer: f64,
        r_bore: f64,
        sock_len: f64,
        layout: &[[f64; 2]],
    ) -> Result<(), PluginError> {
        if layout.is_empty() || r_outer <= r_bore + 0.12 || sock_len < 0.6 {
            return Ok(());
        }
        let sk_name = format!("VG_{cid}_SocketSk");
        let sk_res = run_cmd(
            "sketch.create",
            json!({
                "plane": {
                    "origin": origin,
                    "x_dir": u,
                    "y_dir": v
                },
                "name": sk_name
            }),
        )?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let draw_res = (|| -> Result<(), PluginError> {
            for [px, py] in layout {
                run_cmd(
                    "sketch.circle.center",
                    json!({ "center": [px, py], "radius": r_outer }),
                )?;
                run_cmd(
                    "sketch.circle.center",
                    json!({ "center": [px, py], "radius": r_bore }),
                )?;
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
            push_unique_u64(&mut self.owned_features, sid);
        }
        push_unique_val(&mut self.owned_sketches, &sk_ref);

        let mid_r = 0.5 * (r_outer + r_bore);
        let profiles: Vec<Value> = layout
            .iter()
            .map(|[px, py]| json!({ "point": [px + mid_r, *py] }))
            .collect();
        let bname = format!("VG95234_{cid}_Socket");
        let ext_res = run_cmd(
            "solid.extrude",
            json!({
                "sketch": sk_ref,
                "profiles": profiles,
                "exact_regions": true,
                "distance": mm_expr(sock_len.max(0.6)),
                "direction": "positive",
                "operation": "new",
                "body_name": bname,
                "name": bname
            }),
        )?;
        if let Some(fid) = ext_res.get("feature").and_then(|v| v.as_u64()) {
            push_unique_u64(&mut self.owned_features, fid);
        }
        let created: Vec<String> = ext_res
            .get("created_bodies")
            .and_then(|v| v.as_array())
            .map(|arr| {
                arr.iter()
                    .filter_map(|x| x.as_str().map(str::to_string))
                    .collect()
            })
            .unwrap_or_default();
        if created.is_empty() {
            if !self.all_bodies.contains(&bname) {
                self.all_bodies.push(bname.clone());
            }
            self.pin_bodies.push(bname);
        } else {
            for actual in created {
                if !self.all_bodies.contains(&actual) {
                    self.all_bodies.push(actual.clone());
                }
                self.pin_bodies.push(actual);
            }
        }
        Ok(())
    }

    /// 수핀 배열을 단일 스케치(`PinSk`) + 멀티 프로파일 `solid.extrude` 1회로 생성합니다.
    /// (기존 3D 파이프 N회 대비 `N - 1` host_calls 절감!)
    #[allow(clippy::too_many_arguments)]
    fn build_pins_extrude(
        &mut self,
        cid: &str,
        origin: [f64; 3],
        u: [f64; 3],
        v: [f64; 3],
        pin_r: f64,
        pin_len: f64,
        layout: &[[f64; 2]],
    ) -> Result<(), PluginError> {
        if layout.is_empty() || pin_r < 0.15 || pin_len < 0.6 {
            return Ok(());
        }
        let sk_name = format!("VG_{cid}_PinSk");
        let sk_res = run_cmd(
            "sketch.create",
            json!({
                "plane": {
                    "origin": origin,
                    "x_dir": u,
                    "y_dir": v
                },
                "name": sk_name
            }),
        )?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let draw_res = (|| -> Result<(), PluginError> {
            for [px, py] in layout {
                run_cmd(
                    "sketch.circle.center",
                    json!({ "center": [px, py], "radius": pin_r }),
                )?;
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
            push_unique_u64(&mut self.owned_features, sid);
        }
        push_unique_val(&mut self.owned_sketches, &sk_ref);

        let profiles: Vec<Value> = layout
            .iter()
            .map(|[px, py]| json!({ "point": [*px, *py] }))
            .collect();
        let bname = format!("VG95234_{cid}_Pin");
        let ext_res = run_cmd(
            "solid.extrude",
            json!({
                "sketch": sk_ref,
                "profiles": profiles,
                "exact_regions": true,
                "distance": mm_expr(pin_len.max(0.6)),
                "direction": "positive",
                "operation": "new",
                "body_name": bname,
                "name": bname
            }),
        )?;
        if let Some(fid) = ext_res.get("feature").and_then(|v| v.as_u64()) {
            push_unique_u64(&mut self.owned_features, fid);
        }
        let created: Vec<String> = ext_res
            .get("created_bodies")
            .and_then(|v| v.as_array())
            .map(|arr| {
                arr.iter()
                    .filter_map(|x| x.as_str().map(str::to_string))
                    .collect()
            })
            .unwrap_or_default();
        if created.is_empty() {
            if !self.all_bodies.contains(&bname) {
                self.all_bodies.push(bname.clone());
            }
            self.pin_bodies.push(bname);
        } else {
            for actual in created {
                if !self.all_bodies.contains(&actual) {
                    self.all_bodies.push(actual.clone());
                }
                self.pin_bodies.push(actual);
            }
        }
        Ok(())
    }

    /// 리셉터클 전면 배럴에 실제 STEP 기반 리버스 바요넷 특징 형상을 반영합니다:
    /// 1) 외벽 `0° / 120° / 240°` 전면 림 개구 3줄 나선형 바요넷 가이드 캠 홈 (`solid.pipe` `cut`, `targets: [barrel_body]`)
    ///    — 15점 균등 원통 나선 스플라인으로 외벽에 밀착, 별도 `KeywayCut` 없음!
    /// 2) 마스터 키(`0°`, +u) 내측 축방향 가이드 키 리브 (`solid.extrude` `join`, `targets: [barrel_body]`)
    ///    — 플랜지 반원 정렬 노치 & 바요넷 홈 #1 입구와 동일 각도 정렬!
    #[allow(clippy::too_many_arguments)]
    fn cut_receptacle_bayonet_grooves_and_keyway(
        &mut self,
        cid: &str,
        barrel_body: &str,
        origin: [f64; 3],
        u: [f64; 3],
        v: [f64; 3],
        w: [f64; 3],
        flange_t: f64,
        mate_protrusion: f64,
        r_barrel: f64,
        r_cavity: f64,
        _socket_recess_mm: Option<f64>,
    ) {
        let wall_t = (r_barrel - r_cavity).max(1.2);
        let groove_d = (r_barrel * 0.145).clamp(1.7, 2.9).min(wall_t * 1.15);
        // 홈 깊이가 내벽(r_cavity)을 관통하지 않도록 최소 0.65mm 잔벽 유지 (Shell 20 STEP: 17.08 -> 14.94)
        let cut_depth = (wall_t - 0.65).clamp(0.75, 1.85);
        let r_path = r_barrel + groove_d * 0.5 - cut_depth;
        let s_front = flange_t + mate_protrusion;
        let s_top = s_front + 0.8;
        let s_bot = (flange_t + 6.95).min(s_front - 6.0);

        if s_top > s_bot + 1.5 {
            let sk_name = format!("VG_{cid}_GrooveSk");
            if let Ok(sk_res) = run_cmd("sketch.create3d", json!({ "name": sk_name })) {
                let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
                let mut groove_curves: Vec<Vec<String>> = Vec::new();
                for k in 0..3 {
                    // STEP 실측: 바요넷 홈 입구 #1이 마스터 키(0°, +u)와 동일 각도에 위치, 120° 간격 +60° 감김!
                    // v1.39.3: 6점 매끈한 원통 헬릭스 스플라인 (15점 대비 커널 pipe_cut ~2.0배 고속화!)
                    let a0_deg = 120.0 * (k as f64);
                    let n_seg = 5usize;
                    let mut pts = Vec::with_capacity(n_seg + 1);
                    for i in 0..=n_seg {
                        let t = (i as f64) / (n_seg as f64);
                        let ang = (a0_deg + 60.0 * t).to_radians();
                        let s = s_top - (s_top - s_bot) * t.powf(0.92);
                        let pt = vec_add(
                            vec_add(origin, vec_scale(w, s)),
                            vec_add(vec_scale(u, r_path * ang.cos()), vec_scale(v, r_path * ang.sin())),
                        );
                        pts.push(json!([pt[0], pt[1], pt[2]]));
                    }
                    if let Ok(r) = run_cmd("sketch.spline3d", json!({ "points": pts })) {
                        let c = extract_created_curves_3d(&r);
                        if !c.is_empty() {
                            groove_curves.push(c);
                        }
                    }
                }
                let fin_res = run_cmd("sketch.finish", json!({}));
                if sk_ref.is_string() {
                    if let Ok(fin_val) = fin_res {
                        if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                            sk_ref = id;
                        }
                    }
                }
                if let Some(sid) = sk_ref.as_u64() {
                    push_unique_u64(&mut self.owned_features, sid);
                }
                push_unique_val(&mut self.owned_sketches, &sk_ref);

                for (k, curves) in groove_curves.into_iter().enumerate() {
                    match run_cmd(
                        "solid.pipe",
                        json!({
                            "path_sketch": sk_ref,
                            "path": curves,
                            "diameter": mm_expr(groove_d),
                            "operation": "cut",
                            "targets": [barrel_body],
                            "name": format!("VG_{cid}_BayoGroove{}", k + 1)
                        }),
                    ) {
                        Ok(res) => {
                            if let Some(fid) = res.get("feature").and_then(|v| v.as_u64()) {
                                push_unique_u64(&mut self.owned_features, fid);
                            }
                        }
                        Err(e) => {
                            log_msg(Level::Warn, &format!("[VG95234] 바요넷 가이드 홈 컷 스킵 ({cid}#{}): {e:?}", k + 1));
                        }
                    }
                }
            }
        }

        // 마스터 키(0°, +u) 내측 축방향 가이드 키 리브 (VG95234 Style A STEP 실측: 플랜지 노치 & 홈 #1과 동일 각도!)
        let rib_w = (r_barrel * 0.12).clamp(1.6, 2.4);
        let rib_h = (r_barrel * 0.095).clamp(1.2, 1.9);
        let rib_len = (mate_protrusion - 0.8).max(4.0);
        let rib_orig = vec_add(origin, vec_scale(w, flange_t));
        let rib_sk_name = format!("VG_{cid}_InnerKeySk");
        if let Ok(sk_res) = run_cmd(
            "sketch.create",
            json!({
                "plane": { "origin": rib_orig, "x_dir": u, "y_dir": v },
                "name": rib_sk_name
            }),
        ) {
            let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(rib_sk_name));
            let draw_ok = run_cmd(
                "sketch.line",
                json!({
                    "points": [
                        [r_cavity + 0.35, -rib_w * 0.5],
                        [r_cavity - rib_h, -rib_w * 0.5],
                        [r_cavity - rib_h, rib_w * 0.5],
                        [r_cavity + 0.35, rib_w * 0.5]
                    ],
                    "closed": true
                }),
            )
            .is_ok();
            let fin_res = run_cmd("sketch.finish", json!({}));
            if sk_ref.is_string() {
                if let Ok(fin_val) = fin_res {
                    if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                        sk_ref = id;
                    }
                }
            }
            if let Some(sid) = sk_ref.as_u64() {
                push_unique_u64(&mut self.owned_features, sid);
            }
            push_unique_val(&mut self.owned_sketches, &sk_ref);

            if draw_ok {
                match run_cmd(
                    "solid.extrude",
                    json!({
                        "sketch": sk_ref,
                        "profiles": [{ "point": [r_cavity - rib_h * 0.4, 0.0] }],
                        "exact_regions": true,
                        "distance": mm_expr(rib_len),
                        "direction": "positive",
                        "operation": "join",
                        "targets": [barrel_body],
                        "name": format!("VG_{cid}_InnerKeyRib")
                    }),
                ) {
                    Ok(res) => {
                        if let Some(fid) = res.get("feature").and_then(|v| v.as_u64()) {
                            push_unique_u64(&mut self.owned_features, fid);
                        }
                    }
                    Err(e) => {
                        log_msg(Level::Warn, &format!("[VG95234] 내측 키 리브 스킵 ({cid}): {e:?}"));
                    }
                }
            }
        }
    }

    /// 3개 바요넷 로킹 핀(플러그 커플링 너트 내측 전면)을 생성합니다.
    /// (마스터 키홈 슬롯이 있는 돌출 내부 배럴 + 핀 배열은 멀티 프로파일 `solid.extrude`로 분리해 host_calls 절감!)
    #[allow(clippy::too_many_arguments)]
    fn build_studs_and_pins(
        &mut self,
        cid: &str,
        origin: [f64; 3],
        u: [f64; 3],
        v: [f64; 3],
        w: [f64; 3],
        inward_bayonet_pins: Option<(f64, f64, f64)>, // (s_axial, inner_cpl_r, pin_d)
        _unused_key_tab: Option<(f64, f64, f64, f64)>,
        _unused_pins_spec: Option<(f64, f64, f64, f64, usize)>,
    ) -> Result<(), PluginError> {
        let mut items: Vec<(String, f64, u8, [f64; 3], [f64; 3])> = Vec::new();
        // kind: 1 = stainless inward bayonet roller pin
        if let Some((s_ax, inner_r, pin_d)) = inward_bayonet_pins {
            let pin_inward = (pin_d * 0.62).clamp(1.0, 2.0);
            let center_ax = vec_add(origin, vec_scale(w, s_ax));
            for k in 0..3 {
                // STEP 실측: 핀 #1이 마스터 키홈 슬롯(0°, +u)과 동일 각도, 120° 간격으로 리셉터클 홈 입구와 1:1 정합!
                let ang = -(120.0 * (k as f64)).to_radians();
                let rad_dir = vec_add(vec_scale(u, ang.cos()), vec_scale(v, ang.sin()));
                let p0 = vec_add(center_ax, vec_scale(rad_dir, inner_r + 0.65));
                let p1 = vec_add(center_ax, vec_scale(rad_dir, (inner_r - pin_inward).max(2.0)));
                items.push((format!("VG_{cid}_BayoPin{}", k + 1), pin_d, 1, p0, p1));
            }
        }
        if items.is_empty() {
            return Ok(());
        }

        let sk_name = format!("VG_{cid}_DetailsSk");
        let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let draw_res = (|| -> Result<Vec<(usize, Vec<String>)>, PluginError> {
            let mut cmap = Vec::with_capacity(items.len());
            for (idx, (_, _, _, p0, p1)) in items.iter().enumerate() {
                let r = run_cmd(
                    "sketch.line3d",
                    json!({ "points": [[p0[0], p0[1], p0[2]], [p1[0], p1[1], p1[2]]] }),
                )?;
                let curves = extract_created_curves_3d(&r);
                if !curves.is_empty() {
                    cmap.push((idx, curves));
                }
            }
            Ok(cmap)
        })();
        let fin_res = run_cmd("sketch.finish", json!({}));
        let cmap = draw_res?;
        let fin_val = fin_res?;
        if sk_ref.is_string() {
            if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                sk_ref = id;
            }
        }
        if let Some(sid) = sk_ref.as_u64() {
            push_unique_u64(&mut self.owned_features, sid);
        }
        push_unique_val(&mut self.owned_sketches, &sk_ref);

        for (idx, curves) in cmap {
            let (ref bname, od, kind, _, _) = items[idx];
            let pr = run_cmd(
                "solid.pipe",
                json!({
                    "path_sketch": sk_ref,
                    "path": curves,
                    "diameter": mm_expr(od),
                    "operation": "new",
                    "name": format!("{bname} Pipe"),
                    "body_name": bname
                }),
            )?;
            if let Some(fid) = pr.get("feature").and_then(|v| v.as_u64()) {
                push_unique_u64(&mut self.owned_features, fid);
            }
            let actual = pr
                .get("created_bodies")
                .and_then(|v| v.as_array())
                .and_then(|a| a.first())
                .and_then(|v| v.as_str())
                .unwrap_or(bname)
                .to_string();
            if !self.all_bodies.contains(&actual) {
                self.all_bodies.push(actual.clone());
            }
            match kind {
                1 => self.stud_bodies.push(actual),
                2 => self.shell_bodies.push(actual),
                _ => self.pin_bodies.push(actual),
            }
        }
        Ok(())
    }

    fn apply_colors(&self, finish: &str) {
        let (shell_hex, cpl_hex) = finish_colors(finish);
        if !self.shell_bodies.is_empty() {
            let _ = run_cmd("appearance.assign", json!({ "bodies": self.shell_bodies, "color": shell_hex }));
        }
        if !self.coupling_bodies.is_empty() {
            let _ = run_cmd("appearance.assign", json!({ "bodies": self.coupling_bodies, "color": cpl_hex }));
        }
        if !self.dark_bodies.is_empty() {
            let _ = run_cmd("appearance.assign", json!({ "bodies": self.dark_bodies, "color": "#1d2127" }));
        }
        if !self.stud_bodies.is_empty() {
            let _ = run_cmd("appearance.assign", json!({ "bodies": self.stud_bodies, "color": "#d5dce4" }));
        }
        if !self.pin_bodies.is_empty() {
            let _ = run_cmd("appearance.assign", json!({ "bodies": self.pin_bodies, "color": "#d6a438" }));
        }
    }

    /// 앵글 엘보 백쉘 + 고무 케이블 부트를 해석적 중공 토러스 회전(`solid.revolve`)으로 생성하고
    /// 최종 케이블 출구 `(port_pt, port_dir)`를 반환합니다.
    /// - `boot_clock_deg`: 커넥터 축 주위 부트 출구 회전각 (0°~360°)
    /// - `boot_bend_deg`: 후면 축에서 꺾이는 엘보 각도 (30°~135°, 기본 90°)
    #[allow(clippy::too_many_arguments)]
    fn build_angled_elbow_and_boot(
        &mut self,
        cid: &str,
        spec: Vg95234ShellSpec,
        elbow_start: [f64; 3],
        u: [f64; 3],
        v: [f64; 3],
        back_dir: [f64; 3],
        boot_clock_deg: f64,
        boot_bend_deg: f64,
    ) -> Result<([f64; 3], [f64; 3]), PluginError> {
        let bs_r = spec.backshell_od * 0.5;
        let ri = (bs_r * 0.60).max(2.0).min(bs_r - 1.0);
        let phi = boot_clock_deg.to_radians();
        let bend_deg = boot_bend_deg.clamp(30.0, 135.0);
        let theta = bend_deg.to_radians();
        let e_dir = vec_norm(vec_add(vec_scale(u, phi.cos()), vec_scale(v, phi.sin())))
            .unwrap_or(u);
        // 회전 반경 bend_r > bs_r + 3.0mm 보장 → 단면 링이 회전축(Y)과 절대 교차하지 않음
        // 05_VG95234 Style.pdf p.16 (YHB08SBT) 비율을 참조해 컴팩트한 90° 엘보 곡률 적용
        let bend_r = (spec.backshell_od * 0.72).max(bs_r + 3.2).clamp(12.0, 34.0);
        let center_arc = vec_add(elbow_start, vec_scale(e_dir, bend_r));
        let elbow_end = vec_add(
            center_arc,
            vec_add(
                vec_scale(back_dir, bend_r * theta.sin()),
                vec_scale(e_dir, -bend_r * theta.cos()),
            ),
        );
        let boot_dir = vec_norm(vec_add(
            vec_scale(back_dir, theta.cos()),
            vec_scale(e_dir, theta.sin()),
        ))
        .unwrap_or(e_dir);

        // 스케치 평면: 원점 = center_arc, x_dir = -e_dir (단면 중심 = [bend_r, 0]),
        // y_dir = e_dir × back_dir (회전축 = 스케치 Y축) => sketch_normal = x_dir × y_dir = +back_dir
        let sk_x = vec_scale(e_dir, -1.0);
        let sk_y = vec_norm(vec_cross(e_dir, back_dir)).unwrap_or(v);
        let esk_name = format!("VG_{cid}_ElbowSk");
        let esk_res = run_cmd(
            "sketch.create",
            json!({
                "plane": {
                    "origin": center_arc,
                    "x_dir": sk_x,
                    "y_dir": sk_y
                },
                "name": esk_name
            }),
        )?;
        let mut esk_ref = extract_scalar_sketch_ref(&esk_res).unwrap_or_else(|| json!(esk_name));
        let draw_res = (|| -> Result<(), PluginError> {
            run_cmd(
                "sketch.circle.center",
                json!({ "center": [bend_r, 0.0], "radius": bs_r }),
            )?;
            run_cmd(
                "sketch.circle.center",
                json!({ "center": [bend_r, 0.0], "radius": ri }),
            )?;
            Ok(())
        })();
        let fin_res = run_cmd("sketch.finish", json!({}));
        draw_res?;
        let fin_val = fin_res?;
        if esk_ref.is_string() {
            if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                esk_ref = id;
            }
        }
        if let Some(sid) = esk_ref.as_u64() {
            push_unique_u64(&mut self.owned_features, sid);
        }
        push_unique_val(&mut self.owned_sketches, &esk_ref);

        let elbow_name = format!("VG95234_{cid}_Elbow90");
        let rev_res = run_cmd(
            "solid.revolve",
            json!({
                "sketch": esk_ref,
                "profiles": [{ "point": [bend_r + 0.5 * (ri + bs_r), 0.0] }],
                "exact_regions": true,
                "axis": "y",
                "angle": format!("{:.4} deg", bend_deg),
                "convention": "sketch_normal",
                "operation": "new",
                "name": elbow_name,
                "body_name": elbow_name
            }),
        )?;
        if let Some(fid) = rev_res.get("feature").and_then(|v| v.as_u64()) {
            push_unique_u64(&mut self.owned_features, fid);
        }
        let actual_e = rev_res
            .get("created_bodies")
            .and_then(|v| v.as_array())
            .and_then(|a| a.first())
            .and_then(|v| v.as_str())
            .unwrap_or(&elbow_name)
            .to_string();
        self.all_bodies.push(actual_e.clone());
        self.shell_bodies.push(actual_e);

        // 엘보 출구 스텝 클램프/부트 리텐션 칼라 (YHB08SBT p.16 특징 형상)
        let (eu, ev, _) = make_frame(boot_dir);
        let lip_len = 3.2;
        let lip_r = (spec.endbell_lip_od * 0.5).max(bs_r * 1.06);
        let lip_body = self.extrude_cylinder(
            &format!("VG_{cid}_ElbowLipSk"),
            &format!("VG95234_{cid}_ElbowLip"),
            elbow_end,
            eu,
            ev,
            lip_r,
            Some((bs_r * 0.58).max(2.0)),
            lip_len,
        )?;
        self.coupling_bodies.push(lip_body);

        // 엘보 출구 고무 케이블 부트
        let boot_len = (spec.backshell_od * 0.50).clamp(9.0, 18.0);
        let boot_r = (bs_r * 0.76).max(3.5);
        let boot_start = vec_add(elbow_end, vec_scale(boot_dir, lip_len));
        let boot_body = self.extrude_cylinder(
            &format!("VG_{cid}_BootSk"),
            &format!("VG95234_{cid}_Boot"),
            boot_start,
            eu,
            ev,
            boot_r,
            Some((boot_r * 0.56).max(2.0)),
            boot_len,
        )?;
        self.dark_bodies.push(boot_body);

        Ok((vec_add(boot_start, vec_scale(boot_dir, boot_len)), boot_dir))
    }
}

struct BuiltConnector {
    connector_id: String,
    primary_body: String,
    all_bodies: Vec<String>,
    mate_pt: [f64; 3],
    mate_dir: [f64; 3],
    port_pt: [f64; 3],
    port_dir: [f64; 3],
    body_group: Option<u64>,
    timeline_group: Option<u64>,
    record: Value,
}

#[allow(clippy::too_many_arguments)]
fn build_receptacle(
    cid: &str,
    spec: Vg95234ShellSpec,
    with_backshell: bool,
    is_angle90: bool,
    is_dummy: bool,
    boot_clock_deg: f64,
    boot_bend_deg: f64,
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    w: [f64; 3], // +w = front mating direction outward from panel
    pin_count: u32,
    max_visual_pins: usize,
    is_male_pins: bool,
    finish: &str,
    default_stub_mm: f64,
    hide_sketches: bool,
    group_bodies: bool,
    group_timeline: bool,
    in_preview: bool,
) -> Result<BuiltConnector, PluginError> {
    let mut ctx = BuildCtx::new();
    let r_barrel = spec.barrel_od * 0.5;
    let wall = (spec.barrel_od * 0.104).clamp(1.8, 3.8);
    let r_cavity = (r_barrel - wall).max(3.5);
    let hw = spec.flange_w * 0.5;
    let hp = spec.hole_pitch * 0.5;
    let hole_r = spec.hole_d * 0.5;
    let chamfer = (spec.flange_w * (2.143 / 38.0)).clamp(1.4, 3.8);
    let notch_r = (spec.flange_w * (3.18 / 38.0)).clamp(1.8, 5.4);
    let notch_depth = (spec.flange_w * (0.76 / 38.0)).clamp(0.45, 1.3);

    // 1) 사각 취부 플랜지 (vg95234a-20.stp 실측: 38.0×38.0, 45° 모따기 2.143mm, 0° 완만한 원호 스캘롭 깊이 0.76mm)
    let flange_seed = [0.5 * (r_cavity + hw - notch_depth), 0.0];
    let flange_body = ctx.extrude_2d_profile(
        &format!("VG_{cid}_FlangeSk"),
        &format!("VG95234_{cid}_Flange"),
        origin,
        u,
        v,
        spec.flange_t,
        flange_seed,
        || {
            let poly = chamfered_square_flange_polygon(hw, chamfer, notch_r, notch_depth);
            run_cmd("sketch.line", json!({ "points": poly, "closed": true }))?;
            run_cmd("sketch.circle.center", json!({ "center": [0.0, 0.0], "radius": r_cavity }))?;
            for (hx, hy) in [(hp, hp), (-hp, hp), (-hp, -hp), (hp, -hp)] {
                run_cmd("sketch.circle.center", json!({ "center": [hx, hy], "radius": hole_r }))?;
            }
            Ok(())
        },
    )?;
    ctx.shell_bodies.push(flange_body.clone());

    // 2) 동축 쉘 통합 회전체 (`Barrel + Rear [+ Backshell]`) — 단일 `solid.revolve` 1회! (host_calls 10~15회 -> 4회)
    //    vg95234a-20.stp 실측: 전면 배럴 19.00mm(끝단 0.75mm 외측 챔퍼) + 플랜지 3.99mm + 후면 배럴 10.82mm = 총 33.81mm
    let rear_boss_len = if is_dummy {
        0.0
    } else {
        (spec.recp_total_len - spec.mate_protrusion - spec.flange_t).max(6.5)
    };
    let rear_r = (spec.recp_rear_od * 0.5).max(r_cavity + 0.8);
    let rear_in = (rear_r - (spec.recp_rear_od * 0.060).clamp(1.2, 2.2)).max(2.5);
    let s_front = spec.flange_t + spec.mate_protrusion;
    let tip_ch = (wall * 0.21).clamp(0.45, 0.85);
    let use_straight_bs = !is_dummy && with_backshell && !is_angle90;
    let bs_len = (spec.backshell_od * 0.72).clamp(12.0, 26.0);
    let bs_r = spec.backshell_od * 0.5;
    let bs_in = (bs_r * 0.62).max(2.5).min(rear_in).min(bs_r - 1.2);
    let shell_profile: Vec<[f64; 2]> = if is_dummy {
        // VG95234 Style BOD (Dummy Receptacle): 후면 배럴 없음, L3 = flange_t + mate_protrusion (Shell 20: 22.99mm)
        vec![
            [0.0, r_cavity],
            [0.0, r_barrel],
            [s_front - tip_ch, r_barrel],
            [s_front, r_barrel - tip_ch],
            [s_front, r_cavity],
        ]
    } else if use_straight_bs {
        let s_bs = -rear_boss_len - bs_len;
        vec![
            [s_bs, bs_in],
            [s_bs, bs_r],
            [-rear_boss_len, bs_r],
            [-rear_boss_len, rear_r],
            [0.0, rear_r],
            [0.0, r_barrel],
            [s_front - tip_ch, r_barrel],
            [s_front, r_barrel - tip_ch],
            [s_front, r_cavity],
            [0.0, r_cavity],
            [0.0, rear_in],
            [-rear_boss_len, rear_in],
            [-rear_boss_len, bs_in],
        ]
    } else {
        vec![
            [-rear_boss_len, rear_in],
            [-rear_boss_len, rear_r],
            [0.0, rear_r],
            [0.0, r_barrel],
            [s_front - tip_ch, r_barrel],
            [s_front, r_barrel - tip_ch],
            [s_front, r_cavity],
            [0.0, r_cavity],
            [0.0, rear_in],
        ]
    };
    let shell_seed = [spec.flange_t + spec.mate_protrusion * 0.5, 0.5 * (r_cavity + r_barrel)];
    let barrel_body = ctx.revolve_stepped_shell(
        &format!("VG_{cid}_BarrelSk"),
        &format!("VG95234_{cid}_Barrel"),
        origin,
        u,
        w,
        &shell_profile,
        shell_seed,
    )?;
    let socket_recess = if !is_male_pins {
        Some((spec.mate_protrusion * 0.075).clamp(1.1, 1.8))
    } else {
        None
    };
    if !in_preview {
        ctx.cut_receptacle_bayonet_grooves_and_keyway(
            cid,
            &barrel_body,
            origin,
            u,
            v,
            w,
            spec.flange_t,
            spec.mate_protrusion,
            r_barrel,
            r_cavity,
            socket_recess,
        );
    }
    ctx.shell_bodies.push(barrel_body);

    // 3) 후면 90° 엘보 또는 스트레이트 부트 리텐션 립 + 고무 부트 (Style BOD 더미 리셉터클은 후면 배럴/포트 없음)
    let (port_pt, port_dir) = if is_dummy {
        (origin, vec_scale(w, -1.0))
    } else if is_angle90 {
        let elbow_start = vec_sub(origin, vec_scale(w, (rear_boss_len - 1.0).max(2.0)));
        ctx.build_angled_elbow_and_boot(
            cid,
            spec,
            elbow_start,
            u,
            v,
            vec_scale(w, -1.0),
            boot_clock_deg,
            boot_bend_deg,
        )?
    } else if use_straight_bs {
        let lip_len = 2.6;
        let boot_len = (spec.backshell_od * 0.50).clamp(9.0, 18.0);
        let lip_r = (spec.endbell_lip_od * 0.5).max(bs_r * 1.06);
        let lip_orig = vec_sub(origin, vec_scale(w, rear_boss_len + bs_len + lip_len));
        let lip_body = ctx.extrude_cylinder(
            &format!("VG_{cid}_BootLipSk"),
            &format!("VG95234_{cid}_BootLip"),
            lip_orig,
            u,
            v,
            lip_r,
            Some((bs_r * 0.60).max(2.5)),
            lip_len,
        )?;
        ctx.coupling_bodies.push(lip_body);

        let boot_r = (bs_r * 0.76).max(3.5);
        let boot_orig = vec_sub(origin, vec_scale(w, rear_boss_len + bs_len + lip_len + boot_len));
        let boot_body = ctx.extrude_cylinder(
            &format!("VG_{cid}_BootSk"),
            &format!("VG95234_{cid}_Boot"),
            boot_orig,
            u,
            v,
            boot_r,
            Some((boot_r * 0.58).max(2.0)),
            boot_len,
        )?;
        ctx.dark_bodies.push(boot_body);
        (
            vec_sub(origin, vec_scale(w, rear_boss_len + bs_len + lip_len + boot_len)),
            vec_scale(w, -1.0),
        )
    } else {
        (vec_sub(origin, vec_scale(w, rear_boss_len)), vec_scale(w, -1.0))
    };

    // 4) 내부 네오프렌 절연 인서트 + 5) 실물 치수 수핀/암소켓 배열 (바요넷 홈/키홈/내측키는 전면 배럴 반영 완료)
    //    - 암소켓(socket): 참조 사진처럼 전면 림에 거의 맞닿게(recess ≈ 1.4mm) 배치
    //    - 수핀(pin): 돌출 핀 끝단이 배럴 림 안쪽에 보호되도록 깊이를 맞춤
    let pin_vis = (pin_count as usize).min(max_visual_pins);
    let cm = resolve_vg95234_contact_metrics(spec, pin_vis, r_cavity);
    let s_front_recp = spec.flange_t + spec.mate_protrusion;
    let ins_orig_s = spec.flange_t - 0.5;
    let ins_face_s = match socket_recess {
        Some(rec) => s_front_recp - rec,
        None => (s_front_recp - cm.pin_protrude_mm - 1.4).max(spec.flange_t + 2.5),
    };
    let ins_len = (ins_face_s - ins_orig_s).max(3.5);
    let ins_orig = vec_add(origin, vec_scale(w, ins_orig_s));
    let ins_r = (r_cavity - 0.15).max(2.5);
    let layout = layout_contact_pins(pin_vis, (r_cavity - 0.4).max(1.8));
    let r_sock_out = cm.socket_outer_mm * 0.5;
    let r_sock_bore = cm.socket_bore_mm * 0.5;

    if is_dummy {
        // Style BOD (Dummy Receptacle): 절연 인서트·핀/소켓 없는 중공 더스트/거치용 리셉터클
    } else if in_preview {
        // v1.39.2: 미리보기 고속 외형 유지형 — 바요넷 홈 컷·내측 키 리브·핀/소켓 배열·구멍 절삭만 생략
        let ins_body = ctx.extrude_cylinder(
            &format!("VG_{cid}_InsertSk"),
            &format!("VG95234_{cid}_Insert"),
            ins_orig,
            u,
            v,
            ins_r,
            None,
            ins_len,
        )?;
        ctx.dark_bodies.push(ins_body);
    } else if is_male_pins {
        let ins_body = ctx.extrude_cylinder(
            &format!("VG_{cid}_InsertSk"),
            &format!("VG95234_{cid}_Insert"),
            ins_orig,
            u,
            v,
            ins_r,
            None,
            ins_len,
        )?;
        ctx.dark_bodies.push(ins_body);

        let pin_s0 = ins_face_s - 1.2;
        let pin_s1 = (ins_face_s + cm.pin_protrude_mm).min(spec.flange_t + spec.mate_protrusion - 0.8);
        let pin_orig = vec_add(origin, vec_scale(w, pin_s0));
        ctx.build_pins_extrude(
            cid,
            pin_orig,
            u,
            v,
            cm.pin_od_mm * 0.5,
            (pin_s1 - pin_s0).max(1.2),
            &layout,
        )?;
    } else {
        let ins_body = ctx.build_socket_insert_with_holes(
            cid,
            ins_orig,
            u,
            v,
            ins_r,
            ins_len,
            r_sock_out + 0.04,
            &layout,
        )?;
        ctx.dark_bodies.push(ins_body);

        let sock_len = 2.85_f64.min((ins_len - 1.2).max(1.2));
        let sock_orig = vec_add(origin, vec_scale(w, ins_face_s - sock_len - 0.15));
        ctx.build_socket_sleeves(cid, sock_orig, u, v, r_sock_out, r_sock_bore, sock_len, &layout)?;
    }

    ctx.apply_colors(finish);
    if hide_sketches && !in_preview {
        hide_sketches_in_browser(&ctx.owned_sketches);
    }

    let style_label = if is_dummy {
        "dummy_bod"
    } else if is_angle90 {
        "angle90"
    } else if with_backshell {
        "straight"
    } else {
        "box_mount"
    };
    let grp_tag = if is_dummy {
        "BOD".to_string()
    } else if is_angle90 {
        format!("{}°", boot_bend_deg.round() as i32)
    } else if with_backshell {
        "B".to_string()
    } else {
        "A".to_string()
    };
    let grp_name = format!("VG95234_{cid} [{} {grp_tag}]", spec.size);
    let body_group = if group_bodies {
        group_harness_bodies(&grp_name, &ctx.all_bodies, in_preview)
    } else {
        None
    };
    let timeline_group = if group_timeline {
        group_harness_timeline(&grp_name, &ctx.owned_features, in_preview)
    } else {
        None
    };

    let mate_pt = vec_add(origin, vec_scale(w, spec.flange_t + spec.mate_protrusion));
    let mate_dir = w;
    let insert_depth = (spec.mate_protrusion * 0.65).clamp(8.0, 15.0);

    let record = json!({
        "connector_id": cid,
        "hardware_family": "vg95234",
        "connector_type": if is_dummy { "receptacle_dummy" } else if with_backshell { "receptacle_wall" } else { "receptacle_box" },
        "backshell_style": if is_angle90 { "angle90" } else { "straight" },
        "finish": finish,
        "origin_mm": origin,
        "mount_dir_xyz": w,
        "body_name": flange_body,
        "all_bodies": ctx.all_bodies,
        "owned_sketches": ctx.owned_sketches,
        "owned_features": ctx.owned_features,
        "body_group": body_group,
        "timeline_group": timeline_group,
        "shell_size": spec.size,
        "style": style_label,
        "gender": "receptacle",
        "contact_gender": if is_male_pins { "pin" } else { "socket" },
        "contact_size": cm.contact_size,
        "pin_od_mm": cm.pin_od_mm,
        "socket_bore_mm": cm.socket_bore_mm,
        "socket_outer_mm": cm.socket_outer_mm,
        "pin_count": pin_count,
        "boot_angle_deg": if is_angle90 { json!(boot_clock_deg) } else { Value::Null },
        "boot_bend_deg": if is_angle90 { json!(boot_bend_deg) } else { Value::Null },
        "mate_anchor": { "xyz_mm": mate_pt, "dir_xyz": mate_dir },
        "cable_port": { "xyz_mm": port_pt, "dir_xyz": port_dir },
        "default_stub_mm": default_stub_mm,
        "insert_depth_mm": insert_depth,
        "mated_to": null
    });

    Ok(BuiltConnector {
        connector_id: cid.to_string(),
        primary_body: flange_body,
        all_bodies: ctx.all_bodies,
        mate_pt,
        mate_dir,
        port_pt,
        port_dir,
        body_group,
        timeline_group,
        record,
    })
}

#[allow(clippy::too_many_arguments)]
fn build_plug(
    cid: &str,
    spec: Vg95234ShellSpec,
    is_elbow90: bool,
    boot_clock_deg: f64,
    boot_bend_deg: f64,
    origin: [f64; 3], // front mating face center
    u: [f64; 3],
    v: [f64; 3],
    w: [f64; 3], // +w = mating direction pointing INTO receptacle; body extends along -w
    pin_count: u32,
    max_visual_pins: usize,
    is_male_pins: bool,
    finish: &str,
    default_stub_mm: f64,
    mated_to: Option<&str>,
    hide_sketches: bool,
    group_bodies: bool,
    group_timeline: bool,
    in_preview: bool,
) -> Result<BuiltConnector, PluginError> {
    let mut ctx = BuildCtx::new();
    let r_cpl = spec.coupling_od * 0.5;
    let r_cpl_valley = (r_cpl - 0.70).max(r_cpl * 0.94);
    let r_barrel = spec.barrel_od * 0.5;
    let r_inner_cpl = (r_barrel + 0.15).min(r_cpl_valley - 1.2);
    let r_cavity = (r_barrel - 2.2).max(3.5);
    let cpl_end = (spec.mate_protrusion * 1.05).clamp(15.0, 24.0);
    // STEP 실측 (Style M/K Shell 20): 내부 배럴이 커플링 너트보다 ~5mm 앞으로 돌출 + 축방향 키홈 슬롯(0°, +u)!
    let inner_protrude = (spec.mate_protrusion * 0.27).clamp(3.8, 5.6);
    let cpl_len = (cpl_end - inner_protrude).max(10.0);
    let inner_bar_od = (r_cavity - 0.30).max(r_cavity * 0.90);
    let inner_bar_id = (inner_bar_od - 1.25).max(3.8);
    let slot_half_w = ((r_barrel * 0.12).clamp(1.6, 2.4) + 0.50) * 0.5;

    // 1) 전면 36-리브 미세 널링 바요넷 커플링 너트 (미리보기에서는 단순 중공 원통으로 고속 표시!)
    let cpl_orig = vec_sub(origin, vec_scale(w, cpl_end));
    let cpl_body = if in_preview {
        ctx.extrude_cylinder(
            &format!("VG_{cid}_CouplingSk"),
            &format!("VG95234_{cid}_Coupling"),
            cpl_orig,
            u,
            v,
            r_cpl,
            Some(r_inner_cpl),
            cpl_len,
        )?
    } else {
        let cpl_seed = [0.5 * (r_inner_cpl + r_cpl_valley), 0.0];
        ctx.extrude_2d_profile(
            &format!("VG_{cid}_CouplingSk"),
            &format!("VG95234_{cid}_Coupling"),
            cpl_orig,
            u,
            v,
            cpl_len,
            cpl_seed,
            || {
                let poly = knurled_coupling_polygon(r_cpl, r_cpl_valley, 36);
                run_cmd("sketch.line", json!({ "points": poly, "closed": true }))?;
                run_cmd("sketch.circle.center", json!({ "center": [0.0, 0.0], "radius": r_inner_cpl }))?;
                Ok(())
            },
        )?
    };
    ctx.coupling_bodies.push(cpl_body.clone());

    // 1b) 돌출 내부 배럴 + 마스터 키홈 슬롯(0°, +u) (미리보기에서는 단순 중공 원통!)
    let inner_bar_orig = vec_sub(origin, vec_scale(w, cpl_end + 1.0));
    let inner_bar_body = if in_preview {
        ctx.extrude_cylinder(
            &format!("VG_{cid}_InnerBarrelSk"),
            &format!("VG95234_{cid}_InnerBarrel"),
            inner_bar_orig,
            u,
            v,
            inner_bar_od,
            Some(inner_bar_id),
            cpl_end + 1.0,
        )?
    } else {
        let inner_bar_seed = [-0.5 * (inner_bar_od + inner_bar_id), 0.0];
        ctx.extrude_2d_profile(
            &format!("VG_{cid}_InnerBarrelSk"),
            &format!("VG95234_{cid}_InnerBarrel"),
            inner_bar_orig,
            u,
            v,
            cpl_end + 1.0,
            inner_bar_seed,
            || {
                let poly = slotted_ring_polygon(inner_bar_od, inner_bar_id, slot_half_w);
                run_cmd("sketch.line", json!({ "points": poly, "closed": true }))?;
                Ok(())
            },
        )?
    };
    ctx.shell_bodies.push(inner_bar_body);

    // 2) 플러그 메인 바디 하우징 [+ 스트레이트 백쉘] — 동축 회전체 `solid.revolve` 1회 통합!
    let body_len = (spec.plug_total_len * 0.28).clamp(12.0, 22.0);
    let main_r = (r_barrel * 0.96).max(r_cavity + 1.2);
    let main_in = (r_cavity * 0.80).max(2.5);
    let bs_r = spec.backshell_od * 0.5;
    let rem = (spec.plug_total_len - cpl_end - body_len).max(16.0);
    let lip_len = 2.8;
    let bs_len = (rem - lip_len).max(8.0) * 0.56;
    let boot_len = (rem - lip_len - bs_len).max(7.0);
    let s_body_front = -cpl_end + 2.0;
    let s_body_rear = -cpl_end - body_len;
    let body_profile: Vec<[f64; 2]> = if !is_elbow90 {
        let s_bs_rear = s_body_rear - bs_len;
        let bs_in = (bs_r * 0.60).max(2.5).min(main_in).min(bs_r - 1.2);
        vec![
            [s_bs_rear, bs_in],
            [s_bs_rear, bs_r],
            [s_body_rear, bs_r],
            [s_body_rear, main_r],
            [s_body_front, main_r],
            [s_body_front, main_in],
            [s_body_rear, main_in],
            [s_body_rear, bs_in],
        ]
    } else {
        vec![
            [s_body_rear, main_in],
            [s_body_rear, main_r],
            [s_body_front, main_r],
            [s_body_front, main_in],
        ]
    };
    let body_seed = [-cpl_end - body_len * 0.5, 0.5 * (main_in + main_r)];
    let main_body = ctx.revolve_stepped_shell(
        &format!("VG_{cid}_BodySk"),
        &format!("VG95234_{cid}_Body"),
        origin,
        u,
        w,
        &body_profile,
        body_seed,
    )?;
    ctx.shell_bodies.push(main_body);

    let collar_len = 3.2;
    let collar_r = (r_barrel * 1.02).min(r_cpl * 0.96).max(main_r + 0.5);
    let collar_orig = vec_sub(origin, vec_scale(w, cpl_end + body_len + 0.8));
    let collar_body = ctx.extrude_cylinder(
        &format!("VG_{cid}_CollarSk"),
        &format!("VG95234_{cid}_Collar"),
        collar_orig,
        u,
        v,
        collar_r,
        Some((r_cavity * 0.78).max(2.5)),
        collar_len,
    )?;
    ctx.coupling_bodies.push(collar_body);

    // 3) 전면 절연 인서트 + 실물 치수 골드 수핀/암소켓 배열 (돌출 내부 배럴 안쪽 배치)
    let pin_vis = (pin_count as usize).min(max_visual_pins);
    let cm = resolve_vg95234_contact_metrics(spec, pin_vis, inner_bar_id);
    let ins_orig_s = -cpl_end - 1.0;
    let ins_front_s = if is_male_pins {
        (-1.2 - cm.pin_protrude_mm).max(ins_orig_s + 4.0)
    } else {
        (-cpl_end * 0.16).max(ins_orig_s + 4.0)
    };
    let ins_len = (ins_front_s - ins_orig_s).max(3.5);
    let ins_orig = vec_add(origin, vec_scale(w, ins_orig_s));
    let ins_r = (inner_bar_id - 0.15).max(2.5);
    let layout = layout_contact_pins(pin_vis, (inner_bar_id - 0.4).max(1.8));
    let r_sock_out = cm.socket_outer_mm * 0.5;
    let r_sock_bore = cm.socket_bore_mm * 0.5;

    let bayo_pin_d = (spec.barrel_od * 0.075).clamp(1.6, 2.8);
    // STEP 실측: 스테인리스 로킹 핀이 커플링 너트 전면 림 바로 안쪽에 박힘
    let bayo_pin_s = -inner_protrude - bayo_pin_d * 1.15;

    if in_preview {
        // v1.39.2: 미리보기 고속 외형 유지형 — 롤러 핀 3개·핀/소켓 배열·구멍 절삭만 생략
        let ins_body = ctx.extrude_cylinder(
            &format!("VG_{cid}_InsertSk"),
            &format!("VG95234_{cid}_Insert"),
            ins_orig,
            u,
            v,
            ins_r,
            None,
            ins_len,
        )?;
        ctx.dark_bodies.push(ins_body);
    } else if is_male_pins {
        let ins_body = ctx.extrude_cylinder(
            &format!("VG_{cid}_InsertSk"),
            &format!("VG95234_{cid}_Insert"),
            ins_orig,
            u,
            v,
            ins_r,
            None,
            ins_len,
        )?;
        ctx.dark_bodies.push(ins_body);

        let pin_s0 = ins_front_s - 1.2;
        let pin_s1 = (ins_front_s + cm.pin_protrude_mm).min(-0.8);
        let pin_orig = vec_add(origin, vec_scale(w, pin_s0));
        ctx.build_pins_extrude(
            cid,
            pin_orig,
            u,
            v,
            cm.pin_od_mm * 0.5,
            (pin_s1 - pin_s0).max(1.2),
            &layout,
        )?;
        ctx.build_studs_and_pins(
            cid,
            origin,
            u,
            v,
            w,
            Some((bayo_pin_s, r_inner_cpl, bayo_pin_d)),
            None,
            None,
        )?;
    } else {
        let ins_body = ctx.build_socket_insert_with_holes(
            cid,
            ins_orig,
            u,
            v,
            ins_r,
            ins_len,
            r_sock_out + 0.04,
            &layout,
        )?;
        ctx.dark_bodies.push(ins_body);

        let sock_len = 2.85_f64.min((ins_len - 1.2).max(1.2));
        let sock_orig = vec_add(origin, vec_scale(w, ins_front_s - sock_len - 0.15));
        ctx.build_socket_sleeves(cid, sock_orig, u, v, r_sock_out, r_sock_bore, sock_len, &layout)?;

        ctx.build_studs_and_pins(
            cid,
            origin,
            u,
            v,
            w,
            Some((bayo_pin_s, r_inner_cpl, bayo_pin_d)),
            None,
            None,
        )?;
    }

    // 4) 후면 부트 리텐션 립 + 케이블 부트 (스트레이트 vs 90° 앵글 + 부트 각도 설정)
    // 참고: plug는 mating 방향(+w)이 패널/리셉터클을 향하고, 본체·백쉘·부트는 외향(-w)으로 연장됩니다.
    // v는 오른손 좌표계(u × v = w)를 위해 -v_world이므로 부트 시계방향 기준에는 -v(= +v_world)를 사용합니다.
    let (port_pt, port_dir) = if is_elbow90 {
        let elbow_start = vec_sub(origin, vec_scale(w, cpl_end + body_len - 1.0));
        ctx.build_angled_elbow_and_boot(
            cid,
            spec,
            elbow_start,
            u,
            vec_scale(v, -1.0),
            vec_scale(w, -1.0),
            boot_clock_deg,
            boot_bend_deg,
        )?
    } else {
        // Style M 부트 어댑터 리텐션 립 (05_VG95234 Style.pdf p.14 D5 단차)
        let lip_r = (spec.endbell_lip_od * 0.5).max(bs_r * 1.06);
        let lip_orig = vec_sub(origin, vec_scale(w, cpl_end + body_len + bs_len + lip_len));
        let lip_body = ctx.extrude_cylinder(
            &format!("VG_{cid}_BootLipSk"),
            &format!("VG95234_{cid}_BootLip"),
            lip_orig,
            u,
            v,
            lip_r,
            Some((bs_r * 0.58).max(2.5)),
            lip_len + 0.4,
        )?;
        ctx.coupling_bodies.push(lip_body);

        let boot_r = (bs_r * 0.74).max(3.5);
        let boot_orig = vec_sub(origin, vec_scale(w, cpl_end + body_len + bs_len + lip_len + boot_len));
        let boot_body = ctx.extrude_cylinder(
            &format!("VG_{cid}_BootSk"),
            &format!("VG95234_{cid}_Boot"),
            boot_orig,
            u,
            v,
            boot_r,
            Some((boot_r * 0.55).max(2.0)),
            boot_len + 0.5,
        )?;
        ctx.dark_bodies.push(boot_body);

        (
            vec_sub(origin, vec_scale(w, cpl_end + body_len + bs_len + lip_len + boot_len)),
            vec_scale(w, -1.0),
        )
    };

    ctx.apply_colors(finish);
    if hide_sketches && !in_preview {
        hide_sketches_in_browser(&ctx.owned_sketches);
    }

    let style_label = if is_elbow90 { "angle90" } else { "straight" };
    let grp_name = format!(
        "VG95234_{cid} [{} {}]",
        spec.size,
        if is_elbow90 {
            format!("{}°", boot_bend_deg.round() as i32)
        } else {
            "STR".to_string()
        }
    );
    let body_group = if group_bodies {
        group_harness_bodies(&grp_name, &ctx.all_bodies, in_preview)
    } else {
        None
    };
    let timeline_group = if group_timeline {
        group_harness_timeline(&grp_name, &ctx.owned_features, in_preview)
    } else {
        None
    };

    let insert_depth = (spec.mate_protrusion * 0.65).clamp(8.0, 15.0);
    let record = json!({
        "connector_id": cid,
        "hardware_family": "vg95234",
        "connector_type": "plug",
        "backshell_style": if is_elbow90 { "angle90" } else { "straight" },
        "finish": finish,
        "origin_mm": origin,
        "mount_dir_xyz": vec_scale(w, -1.0),
        "body_name": cpl_body,
        "all_bodies": ctx.all_bodies,
        "owned_sketches": ctx.owned_sketches,
        "owned_features": ctx.owned_features,
        "body_group": body_group,
        "timeline_group": timeline_group,
        "shell_size": spec.size,
        "style": style_label,
        "gender": "plug",
        "contact_gender": if is_male_pins { "pin" } else { "socket" },
        "contact_size": cm.contact_size,
        "pin_od_mm": cm.pin_od_mm,
        "socket_bore_mm": cm.socket_bore_mm,
        "socket_outer_mm": cm.socket_outer_mm,
        "pin_count": pin_count,
        "boot_angle_deg": if is_elbow90 { json!(boot_clock_deg) } else { Value::Null },
        "boot_bend_deg": if is_elbow90 { json!(boot_bend_deg) } else { Value::Null },
        "mate_anchor": { "xyz_mm": origin, "dir_xyz": w },
        "cable_port": { "xyz_mm": port_pt, "dir_xyz": port_dir },
        "default_stub_mm": default_stub_mm,
        "insert_depth_mm": insert_depth,
        "mated_to": mated_to
    });

    Ok(BuiltConnector {
        connector_id: cid.to_string(),
        primary_body: cpl_body,
        all_bodies: ctx.all_bodies,
        mate_pt: origin,
        mate_dir: w,
        port_pt,
        port_dir,
        body_group,
        timeline_group,
        record,
    })
}

fn is_face_selection(raw: &Value) -> bool {
    raw.get("type")
        .and_then(|v| v.as_str())
        .map(|s| s.eq_ignore_ascii_case("face"))
        .unwrap_or(false)
}

fn resolve_direction_from_target(
    dir_target: &[Value],
    ctx: &mut ResolveContext,
) -> Option<[f64; 3]> {
    let raw = dir_target.first()?;
    let wp = resolve_waypoint(raw, 0, "center", "click", ctx)?;
    wp.normal.or(wp.edge_tangent).and_then(vec_norm)
}

/// 배치 위치(`mount_target`)와 생성 방향 기준면(`dir_target`)에서 최종 `(origin, axis, dir_src_label, has_face_dir, has_pick_origin)`을 계산합니다.
/// - `dir_target`을 선택하면 해당 면의 법선(또는 원통축/모서리 방향)을 생성 방향으로 사용합니다 (`has_face_dir = true`).
/// - `dir_target`이 비어 있고 `mount_target` 자체가 면(`face`)이면 장착면 법선을 사용합니다 (`has_face_dir = true`).
/// - 그 외(원 중심점·스케치점·꼭짓점 선택 또는 수동 원점이며 방향 면 미선택)는 수동 축(`mount_axis`: ±X/±Y/±Z)을 사용합니다 (`has_face_dir = false`).
#[allow(clippy::too_many_arguments)]
fn resolve_mount_origin_and_axis(
    mount_target: &[Value],
    dir_target: &[Value],
    mount_axis: &str,
    flip_direction: bool,
    origin_x: f64,
    origin_y: f64,
    origin_z: f64,
) -> ([f64; 3], [f64; 3], &'static str, bool, bool) {
    let mut rctx = ResolveContext::default();
    let mount_raw = mount_target.first();
    let mount_wp = mount_raw.and_then(|raw| resolve_waypoint(raw, 0, "center", "click", &mut rctx));
    let (origin, has_pick_origin) = match &mount_wp {
        Some(wp) => (wp.point, true),
        None => ([origin_x, origin_y, origin_z], false),
    };

    let (raw_axis, dir_src, has_face_dir) =
        if let Some(d) = resolve_direction_from_target(dir_target, &mut rctx) {
            (d, "기준면", true)
        } else if mount_raw.map(is_face_selection).unwrap_or(false) {
            if let Some(n) = mount_wp.as_ref().and_then(|wp| wp.normal).and_then(vec_norm) {
                (n, "장착면", true)
            } else {
                (axis_from_code(mount_axis), "수동축", false)
            }
        } else {
            (axis_from_code(mount_axis), "수동축", false)
        };

    let axis = if flip_direction {
        vec_scale(raw_axis, -1.0)
    } else {
        raw_axis
    };
    (origin, axis, dir_src, has_face_dir, has_pick_origin)
}

fn resolve_existing_component(
    target_component: &[Value],
    mount_target: &[Value],
    connector_id: &str,
    ports: &serde_json::Map<String, Value>,
) -> Option<(String, Value)> {
    let pick_body = target_component
        .first()
        .or_else(|| mount_target.first())
        .and_then(|it| it.get("body").or_else(|| it.get("name")))
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty());

    if let Some(bname) = pick_body {
        for (cid, rec) in ports {
            if rec.get("body_name").and_then(|v| v.as_str()) == Some(bname) {
                return Some((cid.clone(), rec.clone()));
            }
            if rec
                .get("all_bodies")
                .and_then(|v| v.as_array())
                .is_some_and(|arr| arr.iter().any(|x| x.as_str() == Some(bname)))
            {
                return Some((cid.clone(), rec.clone()));
            }
        }
    }
    let id = connector_id.trim();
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

fn delete_component_assets(
    cid: &str,
    rec: &Value,
    ports: &serde_json::Map<String, Value>,
    in_preview: bool,
) -> (usize, Vec<String>) {
    use std::collections::HashSet;

    if let Some(bg) = rec.get("body_group").and_then(|v| v.as_u64()) {
        let _ = run_cmd("browser.ungroup", json!({ "group": bg }));
    }
    if let Some(tg) = rec.get("timeline_group").and_then(|v| v.as_u64()) {
        let _ = run_cmd("timeline.ungroup", json!({ "group": tg }));
    }

    let mut del_feats: Vec<u64> = Vec::new();
    if let Some(arr) = rec.get("owned_features").and_then(|v| v.as_array()) {
        for f in arr.iter().filter_map(|x| x.as_u64()) {
            push_unique_u64(&mut del_feats, f);
        }
    }
    if let Some(arr) = rec.get("owned_sketches").and_then(|v| v.as_array()) {
        for s in arr.iter().filter_map(|x| x.as_u64()) {
            push_unique_u64(&mut del_feats, s);
        }
    }

    let mut all_bodies: Vec<String> = rec
        .get("all_bodies")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|x| x.as_str().map(String::from))
                .filter(|s| !s.is_empty())
                .collect()
        })
        .unwrap_or_default();
    if all_bodies.is_empty() {
        if let Some(b) = rec.get("body_name").and_then(|v| v.as_str()).filter(|s| !s.is_empty()) {
            all_bodies.push(b.to_string());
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

    let mut removed_bodies: Vec<String> = Vec::new();
    if !all_bodies.is_empty() {
        let live_bodies: Option<HashSet<String>> = run_cmd("document.inspect", json!({ "bodies": "names" }))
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
        let survivors: Vec<String> = match live_bodies {
            Some(ref live) => all_bodies.iter().filter(|b| live.contains(b.as_str())).cloned().collect(),
            None if feats_deleted == 0 => all_bodies.clone(),
            None => Vec::new(),
        };
        if !survivors.is_empty() && run_cmd("solid.remove", json!({ "bodies": survivors })).is_ok() {
            removed_bodies = survivors;
        }
    }

    if !in_preview {
        delete_port_pub(cid);
        if rec.get("hardware_family").and_then(|v| v.as_str()) == Some("cable_gland") {
            delete_clip_guide_pub(&format!("CLIP_{cid}"));
        }
        // 결합 상대 커넥터의 mated_to 참조 정리
        if let Some(partner_id) = rec.get("mated_to").and_then(|v| v.as_str()) {
            if let Some(prec) = ports.get(partner_id) {
                if prec.get("mated_to").and_then(|v| v.as_str()) == Some(cid) {
                    let mut updated = prec.clone();
                    updated["mated_to"] = Value::Null;
                    save_port_pub(partner_id, updated);
                }
            }
        }
    }

    (feats_deleted, if removed_bodies.is_empty() { all_bodies } else { removed_bodies })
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

pub(crate) fn update_create_vg95234_dialog(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let action = vals.get("action").and_then(|v| v.as_str()).unwrap_or("create");
    let target_comp: Vec<Value> = vals
        .get("target_component")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let mount_pick: Vec<Value> = vals
        .get("mount_target")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let dir_pick: Vec<Value> = vals
        .get("dir_target")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let manual_cid = vals.get("connector_id").and_then(|v| v.as_str()).unwrap_or("");

    let mut patch = serde_json::Map::new();
    let fam_cur = vals.get("hardware_family").and_then(|v| v.as_str()).unwrap_or("vg95234");
    let bstyle_cur = vals.get("backshell_style").and_then(|v| v.as_str()).unwrap_or("straight");
    let preset_cur = vals.get("boot_orient_preset").and_then(|v| v.as_str()).unwrap_or("0");
    let is_del = action == "delete";
    patch.insert("target_component".to_string(), json!({ "visible": matches!(action, "replace" | "delete") }));
    if !is_del {
        let is_vg = fam_cur == "vg95234";
        let is_dt = fam_cur == "deutsch_dt";
        let is_gland = fam_cur == "cable_gland";
        let is_tb = fam_cur == "din_terminal_block";
        patch.insert("connector_type".to_string(), json!({ "visible": is_vg || is_dt }));
        patch.insert("backshell_style".to_string(), json!({ "visible": is_vg }));
        patch.insert("boot_orient_preset".to_string(), json!({ "visible": is_vg && bstyle_cur == "angle90" }));
        patch.insert("elbow_angle_deg".to_string(), json!({ "visible": is_vg && bstyle_cur == "angle90" && preset_cur == "custom" }));
        patch.insert("boot_bend_deg".to_string(), json!({ "visible": is_vg && bstyle_cur == "angle90" }));
        patch.insert("shell_size".to_string(), json!({ "visible": is_vg }));
        patch.insert("mil_pin_choice".to_string(), json!({ "visible": is_vg }));
        patch.insert("gland_size".to_string(), json!({ "visible": is_gland }));
        patch.insert("tb_pitch_mm".to_string(), json!({ "visible": is_tb }));
        patch.insert("contact_gender".to_string(), json!({ "visible": is_vg || is_dt }));
        if is_vg {
            let sh_cur = vals.get("shell_size").and_then(|v| v.as_str()).unwrap_or("18");
            let choices = crate::specs::military_pin_choices_for("vg95234", sh_cur);
            let cur_choice = vals.get("mil_pin_choice").and_then(|v| v.as_str()).unwrap_or("");
            let cur_pin = vals.get("pin_count").and_then(|v| v.as_u64()).unwrap_or(7) as u32;
            let chosen_n = crate::specs::parse_mil_pin_choice(cur_choice).unwrap_or(cur_pin);
            let mut val_s = chosen_n.to_string();
            if !choices.iter().any(|c| c.get("const").and_then(|x| x.as_str()) == Some(val_s.as_str())) {
                if let Some(first_c) = choices.first().and_then(|c| c.get("const")).and_then(|x| x.as_str()) {
                    val_s = first_c.to_string();
                }
            }
            if let Ok(vn) = val_s.parse::<u32>() {
                patch.insert("pin_count".to_string(), json!({ "value": vn }));
            }
            patch.insert("mil_pin_choice".to_string(), json!({ "visible": true, "choices": choices, "value": val_s }));
        }
    }

    if action == "delete" || action == "replace" {
        if action == "delete" {
            for fk in [
                "hardware_family", "connector_type", "backshell_style", "boot_orient_preset",
                "elbow_angle_deg", "boot_bend_deg", "shell_size", "mil_pin_choice", "gland_size", "tb_pitch_mm",
                "pin_count", "contact_gender", "finish", "mount_target", "dir_target", "mount_axis",
                "flip_direction", "face_offset_mm", "origin_x", "origin_y", "origin_z",
                "default_stub_mm", "auto_register_port", "hide_helper_sketches", "group_bodies",
                "group_timeline",
            ] {
                patch.insert(fk.to_string(), json!({ "visible": false }));
            }
        }
        let ports = load_ports_pub();
        let mut ids: Vec<String> = ports.keys().cloned().collect();
        ids.sort();
        if let Some((cid, rec)) = resolve_existing_component(&target_comp, &mount_pick, manual_cid, &ports) {
            if cid.chars().count() <= 64 {
                patch.insert("connector_id".to_string(), json!({ "value": cid }));
            }
            let sh = rec.get("shell_size").and_then(|v| v.as_str()).unwrap_or("-");
            let fam = rec.get("hardware_family").and_then(|v| v.as_str()).unwrap_or("vg95234");
            let bcnt = rec.get("all_bodies").and_then(|v| v.as_array()).map(|a| a.len()).unwrap_or(1);

            if action == "delete" {
                patch.insert("mount_axis".to_string(), json!({ "visible": false }));
                let msg = format!("삭제 대상: {cid} ({fam} / {sh}, 바디 {bcnt}개) → [확인] 시 3D 바디·타임라인·포트 완전 삭제");
                patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 280) }));
                let p_choices = crate::harness_mod::build_port_dropdown_choices(&ports, None, manual_cid, 64);
                crate::harness_mod::merge_field_choices(&mut patch, "connector_id", p_choices, 64);
                enforce_choices_and_value_bounds(&mut patch, "connector_id", 64);
                return Ok(Value::Object(patch).to_string());
            }

            // replace 모드: 기존 부품 규격·좌표 자동 채움
            if matches!(fam, "vg95234" | "deutsch_dt" | "cable_gland" | "din_terminal_block") {
                patch.insert("hardware_family".to_string(), json!({ "default": fam }));
            }
            if fam == "vg95234" {
                if let Some(shell_spec) = VG95234_SHELLS.iter().find(|s| s.size.eq_ignore_ascii_case(sh)) {
                    patch.insert("shell_size".to_string(), json!({ "default": shell_spec.size }));
                }
            }
            if let Some(bs) = rec.get("backshell_style").and_then(|v| v.as_str()) {
                if matches!(bs, "straight" | "angle90") {
                    patch.insert("backshell_style".to_string(), json!({ "default": bs }));
                }
            }
            if let Some(ct) = rec.get("connector_type").and_then(|v| v.as_str()) {
                if matches!(ct, "plug" | "receptacle_wall" | "receptacle_box" | "receptacle_dummy" | "mated_pair") {
                    patch.insert("connector_type".to_string(), json!({ "default": ct }));
                }
            }
            if let Some(cg) = rec.get("contact_gender").and_then(|v| v.as_str()) {
                if matches!(cg, "auto" | "pin" | "socket") {
                    patch.insert("contact_gender".to_string(), json!({ "default": cg }));
                }
            }
            if let Some(pc) = rec.get("pin_count").and_then(|v| v.as_u64()) {
                patch.insert("pin_count".to_string(), json!({ "default": pc.clamp(1, 37) }));
            }
            if let Some(fin) = rec.get("finish").and_then(|v| v.as_str()) {
                if matches!(fin, "olive_drab" | "black_anodized" | "nickel_silver") {
                    patch.insert("finish".to_string(), json!({ "default": fin }));
                }
            }
            if let Some(org) = rec.get("origin_mm").and_then(parse_vec3) {
                if org[0].is_finite() {
                    patch.insert(
                        "origin_x".to_string(),
                        json!({ "default": ((org[0] * 1000.0).round() / 1000.0).clamp(-10000.0, 10000.0) }),
                    );
                }
                if org[1].is_finite() {
                    patch.insert(
                        "origin_y".to_string(),
                        json!({ "default": ((org[1] * 1000.0).round() / 1000.0).clamp(-10000.0, 10000.0) }),
                    );
                }
                if org[2].is_finite() {
                    patch.insert(
                        "origin_z".to_string(),
                        json!({ "default": ((org[2] * 1000.0).round() / 1000.0).clamp(-10000.0, 10000.0) }),
                    );
                }
            }
            let msg = format!("교체 대상: {cid} ({fam} / {sh}) → 규격·방향·오프셋 변경 후 [확인] (위치 미지정 시 기존 위치 유지)");
            patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 280) }));
            let p_choices = crate::harness_mod::build_port_dropdown_choices(&ports, None, manual_cid, 64);
            crate::harness_mod::merge_field_choices(&mut patch, "connector_id", p_choices, 64);
            enforce_choices_and_value_bounds(&mut patch, "connector_id", 64);
            return Ok(Value::Object(patch).to_string());
        } else {
            if action == "delete" {
                patch.insert("mount_axis".to_string(), json!({ "visible": false }));
            }
            let msg = if ids.is_empty() {
                "수정·삭제할 생성된 커넥터/글랜드/단자대가 없습니다.".to_string()
            } else {
                format!("뷰포트에서 수정·삭제할 커넥터/글랜드/단자대를 클릭하세요 | 등록됨 ({}개): {}", ids.len(), ids.join(", "))
            };
            patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 280) }));
            let p_choices = crate::harness_mod::build_port_dropdown_choices(&ports, None, manual_cid, 64);
            crate::harness_mod::merge_field_choices(&mut patch, "connector_id", p_choices, 64);
            enforce_choices_and_value_bounds(&mut patch, "connector_id", 64);
            return Ok(Value::Object(patch).to_string());
        }
    }
    // create 모드에서는 새 ID를 자유 입력할 수 있도록 동적 목록을 빈 배열로 초기화
    crate::harness_mod::merge_field_choices(&mut patch, "connector_id", Vec::new(), 64);

    let shell_sz = vals.get("shell_size").and_then(|v| v.as_str()).unwrap_or("18");
    let ctype = vals.get("connector_type").and_then(|v| v.as_str()).unwrap_or("plug");
    let bstyle = vals.get("backshell_style").and_then(|v| v.as_str()).unwrap_or("straight");
    let preset = vals.get("boot_orient_preset").and_then(|v| v.as_str()).unwrap_or("0");
    let custom_deg = vals.get("elbow_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let bend_deg = vals.get("boot_bend_deg").and_then(|v| v.as_f64()).unwrap_or(90.0).clamp(30.0, 135.0);
    let mount_axis = vals.get("mount_axis").and_then(|v| v.as_str()).unwrap_or("pz");
    let flip = vals.get("flip_direction").and_then(|v| v.as_bool()).unwrap_or(false);
    let face_off = vals
        .get("face_offset_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0)
        .clamp(-2000.0, 2000.0);
    let ox = vals.get("origin_x").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let oy = vals.get("origin_y").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let oz = vals.get("origin_z").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let spec = find_vg95234_shell(shell_sz);

    let (base_origin, axis, dir_src, has_face_dir, has_pick_origin) =
        resolve_mount_origin_and_axis(&mount_pick, &dir_pick, mount_axis, flip, ox, oy, oz);
    let final_origin = if face_off.abs() > 1e-9 {
        vec_add(base_origin, vec_scale(axis, face_off))
    } else {
        base_origin
    };

    // 생성 방향 기준면(또는 장착면)이 선택되면 수동 X/Y/Z 축 옵션을 숨기고, 면 미선택 시에만 표시
    patch.insert("mount_axis".to_string(), json!({ "visible": !has_face_dir }));
    if has_pick_origin {
        if base_origin[0].is_finite() {
            patch.insert(
                "origin_x".to_string(),
                json!({ "value": ((base_origin[0] * 1000.0).round() / 1000.0).clamp(-10000.0, 10000.0) }),
            );
        }
        if base_origin[1].is_finite() {
            patch.insert(
                "origin_y".to_string(),
                json!({ "value": ((base_origin[1] * 1000.0).round() / 1000.0).clamp(-10000.0, 10000.0) }),
            );
        }
        if base_origin[2].is_finite() {
            patch.insert(
                "origin_z".to_string(),
                json!({ "value": ((base_origin[2] * 1000.0).round() / 1000.0).clamp(-10000.0, 10000.0) }),
            );
        }
    }
    let off_note = if face_off.abs() > 1e-6 {
        format!(" [오프셋 {face_off:+.1}mm]")
    } else {
        String::new()
    };
    let loc_note = if has_pick_origin {
        format!(
            "위치({:.1},{:.1},{:.1}){off_note}",
            final_origin[0], final_origin[1], final_origin[2]
        )
    } else {
        format!("수동 원점{off_note}")
    };
    let dir_note = format!("방향={dir_src}({:.2},{:.2},{:.2})", axis[0], axis[1], axis[2]);
    let is_angle = bstyle == "angle90" || matches!(ctype, "style_n_plug90" | "mated_pair_90");
    let type_lbl = match ctype {
        "receptacle_box" | "style_a_receptacle" => "리셉터클(박스)",
        "receptacle_wall" | "style_b_receptacle" => "리셉터클(벽면)",
        "mated_pair" | "mated_pair_90" => "결합 세트(J+P)",
        _ => "바요넷 플러그",
    };
    let clk = resolve_boot_clock_deg(preset, custom_deg);
    let style_lbl = if is_angle {
        format!("90° 앵글(부트 {clk:.0}°/꺾임 {bend_deg:.0}°)")
    } else if clk.abs() > 1e-3 {
        format!("스트레이트(회전 {clk:.0}°)")
    } else {
        "스트레이트".to_string()
    };
    let pin_cnt_hk = patch
        .get("pin_count")
        .and_then(|v| v.get("value"))
        .and_then(|v| v.as_u64())
        .or_else(|| vals.get("pin_count").and_then(|v| v.as_u64()))
        .unwrap_or(7)
        .clamp(1, 48) as usize;
    let cg_hk = vals.get("contact_gender").and_then(|v| v.as_str()).unwrap_or("auto");
    let r_cav_hk = (spec.barrel_od * 0.5 - (spec.barrel_od * 0.085).clamp(1.5, 3.0)).max(3.5);
    let cm_hk = resolve_vg95234_contact_metrics(spec, pin_cnt_hk.min(26), r_cav_hk);
    let is_pins_hk = resolve_vg95234_is_male_pins(ctype, cg_hk);
    let contact_lbl = if ctype == "mated_pair" || ctype == "mated_pair_90" {
        if is_pins_hk {
            format!("플러그=수핀#{}(Ø{:.2}) + 리셉터클=암소켓(Ø{:.2})", cm_hk.contact_size, cm_hk.pin_od_mm, cm_hk.socket_bore_mm)
        } else {
            format!("플러그=암소켓#{}(Ø{:.2}) + 리셉터클=수핀(Ø{:.2})", cm_hk.contact_size, cm_hk.socket_bore_mm, cm_hk.pin_od_mm)
        }
    } else if is_pins_hk {
        format!("수핀#{}(Ø{:.2}mm)", cm_hk.contact_size, cm_hk.pin_od_mm)
    } else {
        format!("암소켓#{}(내경Ø{:.2}mm)", cm_hk.contact_size, cm_hk.socket_bore_mm)
    };
    let info = format!(
        "VG95234 Shell {} · {type_lbl} · {contact_lbl} · {style_lbl} | {loc_note} · {dir_note}",
        spec.size
    );
    patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&info, 280) }));
    Ok(Value::Object(patch).to_string())
}

pub(crate) struct HarnessEndVgOutput {
    pub connector_id: String,
    pub shell_size: &'static str,
    pub conn_kind: &'static str,
    pub contact_gender: &'static str,
    pub contact_size: &'static str,
    #[allow(dead_code)]
    pub pin_od_mm: f64,
    pub port_pt: [f64; 3],
    pub port_dir: [f64; 3],
    pub all_bodies: Vec<String>,
    pub owned_sketches: Vec<Value>,
    pub owned_features: Vec<u64>,
}

/// 케이블 라우팅(`auto-spline-harness`)의 시작단 또는 끝단에 VG95234 커넥터를 직접 생성·등록하고,
/// 케이블이 자연스럽게 이어져 나올 고무 부트 출구(`port_pt`, `port_dir`)를 반환합니다.
/// 기본 접점은 v1.36.0 기준 `plug = 수핀(pin)`, `receptacle_wall/receptacle = 암소켓(socket)`입니다.
#[allow(clippy::too_many_arguments, dead_code)]
pub(crate) fn build_vg95234_for_harness_end(
    end_tag: &str,
    run_id: u64,
    origin: [f64; 3],
    outward_axis: [f64; 3],
    towards_pt: [f64; 3],
    is_angle90: bool,
    vg_conn_kind: &str,
    vg_shell_size: &str,
    bundle_od_mm: f64,
    wire_count: u32,
    orient_preset: &str,
    custom_angle_deg: f64,
    boot_bend_deg: f64,
    hide_sketches: bool,
    in_preview: bool,
) -> Result<HarnessEndVgOutput, PluginError> {
    build_vg95234_for_harness_end_ex(
        end_tag,
        run_id,
        origin,
        outward_axis,
        towards_pt,
        is_angle90,
        vg_conn_kind,
        vg_shell_size,
        "auto",
        bundle_od_mm,
        wire_count,
        orient_preset,
        custom_angle_deg,
        boot_bend_deg,
        hide_sketches,
        in_preview,
    )
}

/// 하우징(`vg_conn_kind`: `"plug"`/`"receptacle_wall"`/`"mated_pair"`)과
/// 내부 접점(`contact_gender`: `"auto"`/`"pin"`/`"male"`/`"socket"`/`"female"`)을
/// 완전히 분리해 VG95234 커넥터를 생성합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_vg95234_for_harness_end_ex(
    end_tag: &str,
    run_id: u64,
    origin: [f64; 3],
    outward_axis: [f64; 3],
    towards_pt: [f64; 3],
    is_angle90: bool,
    vg_conn_kind: &str,
    vg_shell_size: &str,
    contact_gender: &str,
    bundle_od_mm: f64,
    wire_count: u32,
    orient_preset: &str,
    custom_angle_deg: f64,
    boot_bend_deg: f64,
    hide_sketches: bool,
    in_preview: bool,
) -> Result<HarnessEndVgOutput, PluginError> {
    let shell_key = if vg_shell_size.trim().is_empty() || vg_shell_size.eq_ignore_ascii_case("auto") {
        crate::specs::auto_vg95234_shell_for_od(bundle_od_mm)
    } else {
        vg_shell_size.trim()
    };
    let spec = find_vg95234_shell(shell_key);
    let (u0, v0, w) = make_frame(outward_axis);
    let bend_deg = boot_bend_deg.clamp(30.0, 135.0);

    // 부트/커넥터 회전각: "auto"이면 상대 끝점(towards_pt)을 향하는 평면 투영 각도를 자동 계산
    let boot_clock_deg = if orient_preset.eq_ignore_ascii_case("auto") || orient_preset.trim().is_empty() {
        let to_other = vec_sub(towards_pt, origin);
        let proj_u = vec_dot(to_other, u0);
        let proj_v = vec_dot(to_other, v0);
        if proj_u * proj_u + proj_v * proj_v > 1e-6 {
            proj_v.atan2(proj_u).to_degrees().rem_euclid(360.0)
        } else {
            0.0
        }
    } else {
        resolve_boot_clock_deg(orient_preset, custom_angle_deg)
    };
    // 스트레이트형 커넥터도 부트 회전각과 동일하게 플랜지·바요넷 키 방향(u, v)을 회전 배치
    let (u, v) = if !is_angle90 && boot_clock_deg.abs() > 1e-6 {
        let rad = boot_clock_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let ur = vec_norm(vec_add(vec_scale(u0, c), vec_scale(v0, s))).unwrap_or(u0);
        let vr = vec_norm(vec_add(vec_scale(u0, -s), vec_scale(v0, c))).unwrap_or(v0);
        (ur, vr)
    } else {
        (u0, v0)
    };

    let cid = format!("VG_R{run_id}_{end_tag}");
    let pin_cnt = wire_count.clamp(1, 48);

    // v1.15.3: host_calls 512 여유 확보로 미리보기에서도 VG95234 실제 3D 형상을 실시간 표시!
    if false && in_preview {
        let cpl_len = (spec.mate_protrusion * 1.05).clamp(15.0, 24.0);
        let body_len = (spec.plug_total_len * 0.28).clamp(12.0, 22.0);
        let (port_pt, port_dir) = if vg_conn_kind == "receptacle_wall" {
            let rear_boss = (spec.recp_total_len - spec.mate_protrusion - spec.flange_t).max(6.5);
            let bs_len = (spec.backshell_od * 0.72).clamp(12.0, 26.0);
            let boot_len = (spec.backshell_od * 0.55).clamp(10.0, 20.0);
            if is_angle90 {
                let phi = boot_clock_deg.to_radians();
                let theta = bend_deg.to_radians();
                let e_dir = vec_norm(vec_add(vec_scale(u, phi.cos()), vec_scale(v, phi.sin()))).unwrap_or(u);
                let back_dir = vec_scale(w, -1.0);
                let bend_r = (spec.backshell_od * 0.80).max(spec.backshell_od * 0.5 + 3.5).clamp(13.0, 38.0);
                let es = vec_sub(origin, vec_scale(w, (rear_boss - 1.0).max(2.0)));
                let ca = vec_add(es, vec_scale(e_dir, bend_r));
                let ee = vec_add(ca, vec_add(vec_scale(back_dir, bend_r * theta.sin()), vec_scale(e_dir, -bend_r * theta.cos())));
                let bd = vec_norm(vec_add(vec_scale(back_dir, theta.cos()), vec_scale(e_dir, theta.sin()))).unwrap_or(e_dir);
                (vec_add(ee, vec_scale(bd, boot_len)), bd)
            } else {
                (vec_sub(origin, vec_scale(w, rear_boss + bs_len + boot_len)), vec_scale(w, -1.0))
            }
        } else if is_angle90 {
            let phi = boot_clock_deg.to_radians();
            let theta = bend_deg.to_radians();
            let e_dir = vec_norm(vec_add(vec_scale(u, phi.cos()), vec_scale(v, phi.sin()))).unwrap_or(u);
            let bend_r = (spec.backshell_od * 0.80).max(spec.backshell_od * 0.5 + 3.5).clamp(13.0, 38.0);
            let boot_len = (spec.backshell_od * 0.55).clamp(10.0, 20.0);
            let base_shift = if vg_conn_kind == "mated_pair" {
                let ov = (spec.mate_protrusion * 0.72).clamp(8.0, 16.0);
                spec.flange_t + spec.mate_protrusion - ov
            } else {
                0.0
            };
            let es = vec_add(origin, vec_scale(w, base_shift + cpl_len + body_len - 1.0));
            let ca = vec_add(es, vec_scale(e_dir, bend_r));
            let ee = vec_add(ca, vec_add(vec_scale(w, bend_r * theta.sin()), vec_scale(e_dir, -bend_r * theta.cos())));
            let bd = vec_norm(vec_add(vec_scale(w, theta.cos()), vec_scale(e_dir, theta.sin()))).unwrap_or(e_dir);
            (vec_add(ee, vec_scale(bd, boot_len)), bd)
        } else {
            let base_shift = if vg_conn_kind == "mated_pair" {
                let ov = (spec.mate_protrusion * 0.72).clamp(8.0, 16.0);
                spec.flange_t + spec.mate_protrusion - ov
            } else {
                0.0
            };
            (vec_add(origin, vec_scale(w, base_shift + spec.plug_total_len)), w)
        };
        return Ok(HarnessEndVgOutput {
            connector_id: cid,
            shell_size: spec.size,
            conn_kind: "plug",
            contact_gender: "pin",
            contact_size: "16",
            pin_od_mm: 1.59,
            port_pt,
            port_dir,
            all_bodies: Vec::new(),
            owned_sketches: Vec::new(),
            owned_features: Vec::new(),
        });
    }

    let r_cav_est = (spec.barrel_od * 0.5 - (spec.barrel_od * 0.085).clamp(1.5, 3.0)).max(3.5);
    let cm_meta = resolve_vg95234_contact_metrics(spec, (pin_cnt as usize).min(26), r_cav_est);
    let mut all_bodies = Vec::new();
    let mut owned_sketches = Vec::new();
    let mut owned_features = Vec::new();
    let (final_cid, eff_kind_lbl, eff_contact_lbl, port_pt, port_dir) = if vg_conn_kind == "mated_pair" {
        let j_id = format!("{cid}_J");
        let p_id = format!("{cid}_P");
        // v1.36.0 기본: 플러그=수핀(true), 리셉터클=암소켓(false). contact_gender 명시 시 양쪽 상보 반전!
        let plug_is_pins = resolve_vg95234_is_male_pins("plug", contact_gender);
        let recp_is_pins = !plug_is_pins;
        let recp = build_receptacle(
            &j_id, spec, false, false, false, 0.0, 90.0, origin, u, v, w, pin_cnt, 12, recp_is_pins,
            "olive_drab", 25.0, hide_sketches, false, false, in_preview,
        )?;
        let overlap = (spec.mate_protrusion * 0.72).clamp(8.0, 16.0);
        let plug_mate_origin = vec_sub(recp.mate_pt, vec_scale(w, overlap));
        let plug = build_plug(
            &p_id, spec, is_angle90, boot_clock_deg, bend_deg,
            plug_mate_origin, u, vec_scale(v, -1.0), vec_scale(w, -1.0),
            pin_cnt, 12, plug_is_pins, "olive_drab", 25.0, Some(&j_id),
            hide_sketches, false, false, in_preview,
        )?;
        save_port_pub(&j_id, recp.record.clone());
        save_port_pub(&p_id, plug.record.clone());
        all_bodies.extend(recp.all_bodies);
        all_bodies.extend(plug.all_bodies);
        if let Some(arr) = recp.record.get("owned_sketches").and_then(|x| x.as_array()) {
            for s in arr { push_unique_val(&mut owned_sketches, s); }
        }
        if let Some(arr) = plug.record.get("owned_sketches").and_then(|x| x.as_array()) {
            for s in arr { push_unique_val(&mut owned_sketches, s); }
        }
        if let Some(arr) = recp.record.get("owned_features").and_then(|x| x.as_array()) {
            for f in arr.iter().filter_map(|x| x.as_u64()) { push_unique_u64(&mut owned_features, f); }
        }
        if let Some(arr) = plug.record.get("owned_features").and_then(|x| x.as_array()) {
            for f in arr.iter().filter_map(|x| x.as_u64()) { push_unique_u64(&mut owned_features, f); }
        }
        (p_id, "mated_pair", if plug_is_pins { "pin" } else { "socket" }, plug.port_pt, plug.port_dir)
    } else if vg_conn_kind == "receptacle_wall" || vg_conn_kind == "receptacle" || vg_conn_kind == "receptacle_box" {
        // vg95234a-20.stp / vg95234b-20.stp 실측: 일자 벽면·박스 리셉터클은 후면 연장 백쉘 없이 총 33.81mm 단차 쉘 유지
        let with_bs = is_angle90;
        let recp_is_pins = resolve_vg95234_is_male_pins("receptacle_wall", contact_gender);
        let recp = build_receptacle(
            &cid, spec, with_bs, is_angle90, false, boot_clock_deg, bend_deg,
            origin, u, v, w, pin_cnt, 26, recp_is_pins, "olive_drab", 25.0,
            hide_sketches, false, false, in_preview,
        )?;
        save_port_pub(&cid, recp.record.clone());
        all_bodies.extend(recp.all_bodies);
        if let Some(arr) = recp.record.get("owned_sketches").and_then(|x| x.as_array()) {
            for s in arr { push_unique_val(&mut owned_sketches, s); }
        }
        if let Some(arr) = recp.record.get("owned_features").and_then(|x| x.as_array()) {
            for f in arr.iter().filter_map(|x| x.as_u64()) { push_unique_u64(&mut owned_features, f); }
        }
        (cid, "receptacle_wall", if recp_is_pins { "pin" } else { "socket" }, recp.port_pt, recp.port_dir)
    } else {
        // 기본: 바요넷 플러그 (선택 면 법선 +w 바깥쪽으로 돌출, 기본 내부 접점 = 수핀!)
        let plug_is_pins = resolve_vg95234_is_male_pins("plug", contact_gender);
        let plug = build_plug(
            &cid, spec, is_angle90, boot_clock_deg, bend_deg,
            origin, u, vec_scale(v, -1.0), vec_scale(w, -1.0),
            pin_cnt, 26, plug_is_pins, "olive_drab", 25.0, None,
            hide_sketches, false, false, in_preview,
        )?;
        save_port_pub(&cid, plug.record.clone());
        all_bodies.extend(plug.all_bodies);
        if let Some(arr) = plug.record.get("owned_sketches").and_then(|x| x.as_array()) {
            for s in arr { push_unique_val(&mut owned_sketches, s); }
        }
        if let Some(arr) = plug.record.get("owned_features").and_then(|x| x.as_array()) {
            for f in arr.iter().filter_map(|x| x.as_u64()) { push_unique_u64(&mut owned_features, f); }
        }
        (cid, "plug", if plug_is_pins { "pin" } else { "socket" }, plug.port_pt, plug.port_dir)
    };

    Ok(HarnessEndVgOutput {
        connector_id: final_cid,
        shell_size: spec.size,
        conn_kind: eff_kind_lbl,
        contact_gender: eff_contact_lbl,
        contact_size: cm_meta.contact_size,
        pin_od_mm: cm_meta.pin_od_mm,
        port_pt,
        port_dir,
        all_bodies,
        owned_sketches,
        owned_features,
    })
}

/// 전개도(3D 평면 펼침) 전용 VG95234 외형 생성: `document.connectors`에 가짜 포트를 등록하지 않고
/// 실제 바요넷 플러그/부트 3D 솔리드만 생성해 `all_bodies`/`owned_features`/`owned_sketches`를 반환합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_vg95234_visual_only(
    cid: &str,
    origin: [f64; 3],
    cable_exit_dir: [f64; 3],
    is_angle90: bool,
    vg_shell_size: &str,
    bundle_od_mm: f64,
    wire_count: u32,
    max_visual_pins: usize,
) -> Result<HarnessEndVgOutput, PluginError> {
    let shell_key = if vg_shell_size.trim().is_empty() || vg_shell_size.eq_ignore_ascii_case("auto") {
        crate::specs::auto_vg95234_shell_for_od(bundle_od_mm)
    } else {
        vg_shell_size.trim()
    };
    let spec = find_vg95234_shell(shell_key);
    let (u, v, w) = make_frame(cable_exit_dir);
    let pin_cnt = wire_count.clamp(1, 48);
    let r_cav_est = (spec.barrel_od * 0.5 - (spec.barrel_od * 0.085).clamp(1.5, 3.0)).max(3.5);
    let cm_meta = resolve_vg95234_contact_metrics(spec, (pin_cnt as usize).min(max_visual_pins), r_cav_est);
    let plug = build_plug(
        cid,
        spec,
        is_angle90,
        0.0,
        90.0,
        origin,
        u,
        vec_scale(v, -1.0),
        vec_scale(w, -1.0),
        pin_cnt,
        max_visual_pins,
        true,
        "olive_drab",
        18.0,
        None,
        true,
        false,
        false,
        false,
    )?;
    let mut owned_sketches = Vec::new();
    if let Some(arr) = plug.record.get("owned_sketches").and_then(|x| x.as_array()) {
        for s in arr { push_unique_val(&mut owned_sketches, s); }
    }
    let mut owned_features = Vec::new();
    if let Some(arr) = plug.record.get("owned_features").and_then(|x| x.as_array()) {
        for f in arr.iter().filter_map(|x| x.as_u64()) { push_unique_u64(&mut owned_features, f); }
    }
    Ok(HarnessEndVgOutput {
        connector_id: cid.to_string(),
        shell_size: spec.size,
        conn_kind: "plug",
        contact_gender: "pin",
        contact_size: cm_meta.contact_size,
        pin_od_mm: cm_meta.pin_od_mm,
        port_pt: plug.port_pt,
        port_dir: plug.port_dir,
        all_bodies: plug.all_bodies,
        owned_sketches,
        owned_features,
    })
}

pub(crate) fn execute_create_vg95234(params: &str) -> Result<String, PluginError> {
    let mut p: CreateVg95234Params = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
    if p.hardware_family == "vg95234" {
        if let Some(n) = crate::specs::parse_mil_pin_choice(&p.mil_pin_choice) {
            p.pin_count = n.clamp(1, 48);
        }
    }

    let in_preview = is_preview_mode();
    let spec = find_vg95234_shell(&p.shell_size);
    let ports = load_ports_pub();

    // 0) 기존 커넥터·글랜드·단자대 삭제 (`delete`)
    if p.action == "delete" {
        let (cid, rec) = resolve_existing_component(&p.target_component, &p.mount_target, &p.connector_id, &ports)
            .ok_or_else(|| {
                let mut ids: Vec<String> = ports.keys().cloned().collect();
                ids.sort();
                invalid_input(
                    "target_component",
                    format!(
                        "삭제할 커넥터·글랜드·단자대를 뷰포트에서 클릭하거나 ID를 입력해 주세요. (등록됨: {})",
                        if ids.is_empty() { "없음".to_string() } else { ids.join(", ") }
                    ),
                )
            })?;
        let (feats_del, bodies_del) = delete_component_assets(&cid, &rec, &ports, in_preview);
        log_msg(
            Level::Info,
            &format!("[Hardware-Delete] {cid} 완전 삭제 완료 ({feats_del}피처 / {}바디 + 포트 등록 해제)", bodies_del.len()),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "delete_vg95234",
            "deleted_id": cid,
            "deleted_features_count": feats_del,
            "removed_bodies": bodies_del
        })
        .to_string());
    }

    // 1) 기존 부품 수정/교체 (`replace`): 기존 좌표·축 계승 후 구 부품 삭제 → 동일 ID로 재생성
    let mut replaced_cid: Option<String> = None;
    let mut inherited_origin: Option<[f64; 3]> = None;
    let mut inherited_axis: Option<[f64; 3]> = None;
    if p.action == "replace" {
        let (old_cid, old_rec) = resolve_existing_component(&p.target_component, &p.mount_target, &p.connector_id, &ports)
            .ok_or_else(|| {
                invalid_input(
                    "target_component",
                    "교체할 기존 커넥터·글랜드·단자대를 뷰포트에서 클릭하거나 ID를 입력해 주세요.",
                )
            })?;
        inherited_origin = old_rec
            .get("origin_mm")
            .and_then(parse_vec3)
            .or_else(|| old_rec.get("mate_anchor").and_then(|m| m.get("xyz_mm")).and_then(parse_vec3));
        inherited_axis = old_rec.get("mount_dir_xyz").and_then(parse_vec3).and_then(vec_norm);
        let (fdel, bdel) = delete_component_assets(&old_cid, &old_rec, &ports, in_preview);
        log_msg(
            Level::Info,
            &format!("[Hardware-Replace] 기존 {old_cid} 정리 완료 ({fdel}피처 / {}바디) → 새 규격으로 재생성", bdel.len()),
        );
        replaced_cid = Some(old_cid);
    }

    // 배치 원점(원 중심·점·면)과 생성 방향(기준면 우선 → 장착면 → 미선택 시 수동 ±X/±Y/±Z 축) 결정 후
    // 면 법선 오프셋(face_offset_mm: +띄움 / -안쪽)을 적용합니다.
    let (mut base_origin, mut axis, _dir_src, has_face_dir, has_pick_origin) = resolve_mount_origin_and_axis(
        &p.mount_target,
        &p.dir_target,
        &p.mount_axis,
        p.flip_direction,
        p.origin_x,
        p.origin_y,
        p.origin_z,
    );
    if !has_pick_origin && p.origin_x.abs() + p.origin_y.abs() + p.origin_z.abs() < 1e-6 {
        if let Some(org) = inherited_origin {
            base_origin = org;
        }
    }
    if !has_face_dir && p.mount_axis == "pz" {
        if let Some(ax) = inherited_axis {
            axis = if p.flip_direction { vec_scale(ax, -1.0) } else { ax };
        }
    }
    let face_off = p.face_offset_mm.clamp(-2000.0, 2000.0);
    let origin = if face_off.abs() > 1e-9 {
        vec_add(base_origin, vec_scale(axis, face_off))
    } else {
        base_origin
    };
    let (u0, v0, w) = make_frame(axis);

    let next_idx = ports.len() + 1;
    let base_id = replaced_cid
        .as_deref()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| p.connector_id.trim());
    let is_angle90 = p.backshell_style == "angle90"
        || matches!(p.connector_type.as_str(), "style_n_plug90" | "mated_pair_90");
    let boot_clock_deg = resolve_boot_clock_deg(&p.boot_orient_preset, p.elbow_angle_deg);
    let boot_bend_deg = p.boot_bend_deg.clamp(30.0, 135.0);
    // 스트레이트형도 부트 각도와 동일하게 플랜지·키웨이 회전 방향 적용
    let (u, v) = if !is_angle90 && boot_clock_deg.abs() > 1e-6 {
        let rad = boot_clock_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let ur = vec_norm(vec_add(vec_scale(u0, c), vec_scale(v0, s))).unwrap_or(u0);
        let vr = vec_norm(vec_add(vec_scale(u0, -s), vec_scale(v0, c))).unwrap_or(v0);
        (ur, vr)
    } else {
        (u0, v0)
    };

    // v1.0.0 산업/전장 다빈도 3D 부품 디스패치 (Deutsch DT / 방수 케이블 글랜드 / DIN 단자대)
    match p.hardware_family.as_str() {
        "deutsch_dt" => {
            return crate::hardware_builder::build_deutsch_dt_hardware(
                base_id,
                next_idx,
                &p.connector_type,
                p.pin_count,
                &p.finish,
                origin,
                u,
                v,
                w,
                p.default_stub_mm,
                p.auto_register_port,
                p.hide_helper_sketches,
                p.group_bodies,
                p.group_timeline,
                in_preview,
            );
        }
        "cable_gland" => {
            return crate::hardware_builder::build_cable_gland_hardware(
                base_id,
                next_idx,
                &p.gland_size,
                &p.finish,
                origin,
                u,
                v,
                w,
                p.default_stub_mm,
                p.auto_register_port,
                p.hide_helper_sketches,
                p.group_bodies,
                p.group_timeline,
                in_preview,
            );
        }
        "din_terminal_block" => {
            return crate::hardware_builder::build_din_terminal_block_hardware(
                base_id,
                next_idx,
                p.pin_count,
                p.tb_pitch_mm,
                &p.finish,
                origin,
                u,
                v,
                w,
                p.default_stub_mm,
                p.auto_register_port,
                p.hide_helper_sketches,
                p.group_bodies,
                p.group_timeline,
                in_preview,
            );
        }
        _ => {}
    }

    let is_pair = matches!(p.connector_type.as_str(), "mated_pair" | "mated_pair_90");
    let is_recp = matches!(
        p.connector_type.as_str(),
        "receptacle_box" | "receptacle_wall" | "receptacle_dummy" | "style_a_receptacle" | "style_b_receptacle" | "style_bod_dummy"
    );
    let mut created: Vec<BuiltConnector> = Vec::new();

    if is_pair {
        let j_id = if base_id.is_empty() {
            format!("J{next_idx}")
        } else {
            format!("{base_id}_J")
        };
        let p_id = if base_id.is_empty() {
            format!("P{next_idx}")
        } else {
            format!("{base_id}_P")
        };
        let plug_is_pins = resolve_vg95234_is_male_pins("plug", &p.contact_gender);
        let recp_is_pins = !plug_is_pins;
        let recp = build_receptacle(
            &j_id,
            spec,
            false,
            false,
            false,
            0.0,
            90.0,
            origin,
            u,
            v,
            w,
            p.pin_count,
            12, // 결합 세트는 호스트 호출 절감을 위해 대표 최대 12핀
            recp_is_pins,
            &p.finish,
            p.default_stub_mm,
            p.hide_helper_sketches,
            p.group_bodies,
            p.group_timeline,
            in_preview,
        )?;

        // 플러그는 리셉터클 전면 배럴 위에 리버스 바요넷 결합 상태로 자동 정렬
        let overlap = (spec.mate_protrusion * 0.72).clamp(8.0, 16.0);
        let plug_mate_origin = vec_sub(recp.mate_pt, vec_scale(w, overlap));
        let plug_w = vec_scale(w, -1.0); // 리셉터클을 향해 결합
        let plug_u = u;
        let plug_v = vec_scale(v, -1.0); // 오른손 좌표계 유지 (u × (-v) = -w)
        let plug = build_plug(
            &p_id,
            spec,
            is_angle90,
            boot_clock_deg,
            boot_bend_deg,
            plug_mate_origin,
            plug_u,
            plug_v,
            plug_w,
            p.pin_count,
            12,
            plug_is_pins,
            &p.finish,
            p.default_stub_mm,
            Some(&j_id),
            p.hide_helper_sketches,
            p.group_bodies,
            p.group_timeline,
            in_preview,
        )?;
        created.push(recp);
        created.push(plug);
    } else if is_recp {
        let cid = if base_id.is_empty() {
            format!("J{next_idx}")
        } else {
            base_id.to_string()
        };
        // vg95234a-20.stp / vg95234b-20.stp 실측: 일자 벽면·박스 리셉터클은 후면 연장 백쉘 없이 총 33.81mm 단차 쉘 유지
        // Style BOD (receptacle_dummy): 후면 배럴·인서트·핀 없는 더미 리셉터클 (L3 = flange_t + mate_protrusion)
        let is_dummy = matches!(p.connector_type.as_str(), "receptacle_dummy" | "style_bod_dummy");
        let with_bs = !is_dummy && is_angle90;
        let recp_is_pins = resolve_vg95234_is_male_pins("receptacle_wall", &p.contact_gender);
        let recp = build_receptacle(
            &cid,
            spec,
            with_bs,
            !is_dummy && is_angle90,
            is_dummy,
            boot_clock_deg,
            boot_bend_deg,
            origin,
            u,
            v,
            w,
            p.pin_count,
            26,
            recp_is_pins,
            &p.finish,
            p.default_stub_mm,
            p.hide_helper_sketches,
            p.group_bodies,
            p.group_timeline,
            in_preview,
        )?;
        created.push(recp);
    } else {
        let cid = if base_id.is_empty() {
            format!("P{next_idx}")
        } else {
            base_id.to_string()
        };
        // 단독 플러그도 선택한 면 법선(+w) 바깥쪽으로 본체·커플링너트·백쉘·부트가 돌출되도록
        // mating 축을 -w(패널/리셉터클 쪽)로, 본체 연장(-plug_w)을 +w(선택 면 법선 방향)로 정렬합니다.
        let plug_w = vec_scale(w, -1.0);
        let plug_u = u;
        let plug_v = vec_scale(v, -1.0);
        let plug_is_pins = resolve_vg95234_is_male_pins("plug", &p.contact_gender);
        let plug = build_plug(
            &cid,
            spec,
            is_angle90,
            boot_clock_deg,
            boot_bend_deg,
            origin,
            plug_u,
            plug_v,
            plug_w,
            p.pin_count,
            26,
            plug_is_pins,
            &p.finish,
            p.default_stub_mm,
            None,
            p.hide_helper_sketches,
            p.group_bodies,
            p.group_timeline,
            in_preview,
        )?;
        created.push(plug);
    }

    if p.auto_register_port && !in_preview {
        for c in &created {
            save_port_pub(&c.connector_id, c.record.clone());
        }
    }

    let ids: Vec<&str> = created.iter().map(|c| c.connector_id.as_str()).collect();
    let total_bodies: usize = created.iter().map(|c| c.all_bodies.len()).sum();
    log_msg(
        Level::Info,
        &format!(
            "[VG95234-3D] 모델링 완료: {} | Shell {} ({} / {}, {}핀{}) | 바디 {}개 | 포트 자동등록={}",
            ids.join(" + "),
            spec.size,
            p.connector_type,
            if is_angle90 { "angle90" } else { "straight" },
            p.pin_count,
            if is_angle90 {
                format!(", 부트방향={boot_clock_deg:.0}°/꺾임={boot_bend_deg:.0}°")
            } else {
                String::new()
            },
            total_bodies,
            p.auto_register_port
        ),
    );

    let out_items: Vec<Value> = created
        .iter()
        .map(|c| {
            json!({
                "connector_id": c.connector_id,
                "body": c.primary_body,
                "all_bodies": c.all_bodies,
                "mate_anchor": { "xyz_mm": c.mate_pt, "dir_xyz": c.mate_dir },
                "cable_port": { "xyz_mm": c.port_pt, "dir_xyz": c.port_dir },
                "body_group": c.body_group,
                "timeline_group": c.timeline_group
            })
        })
        .collect();

    Ok(json!({
        "status": "ok",
        "mode": "create_vg95234",
        "shell_size": spec.size,
        "connector_type": p.connector_type,
        "backshell_style": if is_angle90 { "angle90" } else { "straight" },
        "boot_angle_deg": if is_angle90 { json!(boot_clock_deg) } else { Value::Null },
        "boot_bend_deg": if is_angle90 { json!(boot_bend_deg) } else { Value::Null },
        "face_offset_mm": face_off,
        "pin_count": p.pin_count,
        "auto_registered": p.auto_register_port,
        "connectors": out_items
    })
    .to_string())
}
