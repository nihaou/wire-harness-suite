//! SolidCraft 와이어 하네스 라우팅 & 원클릭 3D 스플라인 플러그인 v0.9.0 (craft:plugin@0.2.0)

use std::collections::{HashMap, HashSet};
use serde::Deserialize;
use serde_json::{json, Value};

use crate::host::{self, CommandFailure, FieldFailure, Level, PluginError};
use crate::specs::{
    calc_bundle_od, compute_auto_strip_length_mm, estimate_area_sq, evaluate_feasibility,
    find_wire_resolved, format_terminal_label, is_vg95234_finish, resolve_effective_end_finish,
    resolve_jop_pin_spec, resolve_jor_ring_spec,
};
use crate::strip_engine::{
    build_direct_end_terminals, build_per_core_finishes, build_stripped_cores_and_colors,
    build_tangent_circle_arc_3d, build_terminal_aligned_control_points_with_bend,
    build_terminal_aligned_from_control_points, compute_bishop_frames,
    compute_min_curvature_radius, eval_curve_frame, resolve_strip_specs, resolve_terminal_axis,
    sample_3d_arc_points, sample_centerline, sample_centerline_for_kind, sample_subcurve_points,
    sanitize_control_points_for_smlib_pipe, terminal_end_lead_spec_ex, terminal_lead_q3_mm,
    trim_polyline_ends, CoreFanoutTarget, TerminalLeadSpec, TerminalOptions, JACKET_COLOR_HEX,
};
use crate::vg95234_builder::{
    build_vg95234_for_harness_end_ex, resolve_boot_clock_deg, resolve_vg95234_is_male_pins,
    HarnessEndVgOutput,
};

// ============================================================================
// 공통 파라미터 & 기본값
// ============================================================================

#[derive(Debug, Deserialize)]
struct HarnessParams {
    path_selection: Vec<Value>,
    #[serde(default = "default_solid")]
    harness_style: String,
    #[serde(default = "default_wire_mode")]
    sizing_mode: String,
    #[serde(default = "default_wire_spec")]
    wire_spec: String,
    #[serde(default = "default_wire_count")]
    wire_count: u32,
    #[serde(default = "default_custom_od")]
    custom_od_mm: f64,
    #[serde(default = "default_tube_wall")]
    tube_wall_mm: f64,
    #[serde(default = "default_true")]
    auto_bend_radius: bool,
    #[serde(default = "default_bend_factor")]
    bend_factor: f64,
    #[serde(default = "default_true")]
    auto_clamp_radius: bool,
    #[serde(default = "default_end_slack")]
    end_slack_mm: f64,
    #[serde(default)]
    add_clamps: bool,
    #[serde(default = "default_clamp_mode")]
    clamp_mode: String,
    #[serde(default = "default_clamp_width")]
    clamp_width_mm: f64,
    #[serde(default = "default_clamp_thickness")]
    clamp_thickness_mm: f64,
    #[allow(dead_code)]
    #[serde(default = "default_clamp_pitch")]
    clamp_pitch_mm: f64,
    #[serde(default)]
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
    #[serde(default = "default_true")]
    assign_colors: bool,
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
    custom_wire_spec_id: String,
    #[serde(default)]
    hide_helper_sketches: bool,
    #[serde(default)]
    hide_source_sketch: bool,
    #[serde(default)]
    group_bodies: bool,
    #[serde(default)]
    group_timeline: bool,
    #[serde(default)]
    own_component: bool,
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
}

#[derive(Debug, Deserialize)]
struct ConnectPointsParams {
    #[serde(default = "default_points_and_edges")]
    pick_source_mode: String,
    #[serde(default)]
    points_selection: Vec<Value>,
    #[serde(default)]
    edges_selection: Vec<Value>,
    #[serde(default)]
    mixed_selection: Vec<Value>,
    #[serde(default = "default_points_then_edges")]
    combine_order: String,
    #[serde(default)]
    extra_coords: String,
    #[serde(default = "default_nearest_end")]
    edge_snap_mode: String,
    #[serde(default = "default_center")]
    face_pick_mode: String,
    #[serde(default = "default_polyline_3d")]
    line_mode: String,
    #[serde(default)]
    closed_loop: bool,
    #[serde(default)]
    create_pipe: bool,
    #[serde(default = "default_solid")]
    harness_style: String,
    #[serde(default = "default_wire_mode")]
    sizing_mode: String,
    #[serde(default = "default_wire_spec")]
    wire_spec: String,
    #[serde(default = "default_wire_count")]
    wire_count: u32,
    #[serde(default = "default_custom_od")]
    custom_od_mm: f64,
    #[serde(default = "default_true")]
    preview_markers: bool,
    #[serde(default = "default_marker_radius")]
    marker_radius_mm: f64,
    #[serde(default)]
    create_point3d: bool,
    #[serde(default = "default_tube_wall")]
    tube_wall_mm: f64,
    #[serde(default)]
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
    #[serde(default = "default_true")]
    assign_colors: bool,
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
    custom_wire_spec_id: String,
    #[serde(default)]
    hide_helper_sketches: bool,
    #[serde(default)]
    group_bodies: bool,
    #[serde(default)]
    group_timeline: bool,
}

#[derive(Debug, Deserialize)]
struct AutoSplineParams {
    waypoints: Vec<Value>,
    #[serde(default)]
    custom_name: String,
    #[serde(default = "default_fit")]
    spline_type: String,
    #[serde(default)]
    force_fit_spline: bool,
    #[serde(default = "default_true")]
    create_pipe: bool,
    #[serde(default = "default_center")]
    face_pick_mode: String,
    #[serde(default = "default_click")]
    edge_snap_mode: String,
    #[serde(default = "default_auto")]
    start_dir_mode: String,
    #[serde(default)]
    start_dir_ref: Vec<Value>,
    #[serde(default = "default_stub_offset")]
    start_stub_mm: f64,
    #[serde(default = "default_auto")]
    end_dir_mode: String,
    #[serde(default)]
    end_dir_ref: Vec<Value>,
    #[serde(default = "default_stub_offset")]
    end_stub_mm: f64,
    #[serde(default = "default_true")]
    auto_clamp_stub: bool,
    /// 자동 방향 생성 시 전선 규격의 최소 곡률 반경(R_min)을 감안해 진출 길이와 굽힘 어께점을 자동 배치
    #[serde(default)]
    auto_bend_radius: bool,
    /// 등록된 배선 클립/덕트/케이블글랜드 가이드를 자동으로 경유해 라우팅
    #[serde(default)]
    auto_route_clips: bool,
    #[serde(default = "default_none")]
    mid_bulge_mode: String,
    #[serde(default = "default_nz")]
    sag_dir_mode: String,
    #[serde(default)]
    sag_dir_ref: Vec<Value>,
    #[serde(default = "default_mid_bulge")]
    mid_bulge_mm: f64,
    #[serde(default = "default_target_length")]
    target_length_mm: f64,
    #[serde(default = "default_extra_length")]
    extra_length_mm: f64,
    #[serde(default = "default_extra_pct")]
    extra_length_pct: f64,
    #[serde(default = "default_catenary_segments")]
    catenary_segments: u32,
    #[serde(default)]
    mid_offset_x: f64,
    #[serde(default)]
    mid_offset_y: f64,
    #[serde(default = "default_mid_bulge")]
    mid_offset_z: f64,
    #[serde(default = "default_half_od")]
    wall_clearance_mode: String,
    #[serde(default = "default_wall_clearance")]
    wall_clearance_mm: f64,
    #[serde(default = "default_solid")]
    harness_style: String,
    #[serde(default = "default_wire_mode")]
    sizing_mode: String,
    #[serde(default = "default_wire_spec")]
    wire_spec: String,
    #[serde(default = "default_wire_count")]
    wire_count: u32,
    #[serde(default = "default_custom_od")]
    custom_od_mm: f64,
    #[serde(default = "default_tube_wall")]
    tube_wall_mm: f64,
    #[serde(default = "default_routing_duty")]
    routing_duty: String,
    #[serde(default)]
    bend_mult_override: f64,
    #[serde(default = "default_bend_radius_mm")]
    bend_radius_mm: f64,
    #[serde(default = "default_end_slack")]
    end_slack_mm: f64,
    #[serde(default)]
    add_clamps: bool,
    #[serde(default = "default_clamp_mode")]
    clamp_mode: String,
    #[serde(default = "default_clamp_width")]
    clamp_width_mm: f64,
    #[serde(default = "default_true")]
    preview_markers: bool,
    #[serde(default = "default_marker_radius")]
    marker_radius_mm: f64,
    #[serde(default)]
    create_point3d: bool,
    #[serde(default = "default_clamp_thickness")]
    clamp_thickness_mm: f64,
    #[allow(dead_code)]
    #[serde(default = "default_clamp_pitch")]
    clamp_pitch_mm: f64,
    #[serde(default)]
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
    #[serde(default = "default_true")]
    assign_colors: bool,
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
    #[serde(default = "default_terminal_straight_mm")]
    terminal_straight_mm: f64,
    #[serde(default)]
    add_marker_sleeves: bool,
    #[serde(default)]
    start_mount_face: Vec<Value>,
    #[serde(default)]
    start_flip_face: bool,
    #[serde(default = "default_auto")]
    start_term_orient: String,
    #[serde(default = "default_auto")]
    start_conn_gender: String,
    #[serde(default)]
    start_term_angle_deg: f64,
    #[serde(default)]
    start_term_offset_mm: f64,
    #[serde(default)]
    end_mount_face: Vec<Value>,
    #[serde(default)]
    end_flip_face: bool,
    #[serde(default = "default_auto")]
    end_term_orient: String,
    #[serde(default = "default_auto")]
    end_conn_gender: String,
    #[serde(default = "default_true")]
    twin_polarized_no_jacket: bool,
    #[serde(default)]
    end_term_angle_deg: f64,
    #[serde(default)]
    end_term_offset_mm: f64,
    #[serde(default = "default_vg_plug")]
    vg_conn_kind: String,
    #[serde(default)]
    start_vg_conn_kind: String,
    #[serde(default)]
    end_vg_conn_kind: String,
    #[serde(default = "default_auto")]
    vg_shell_size: String,
    #[serde(default)]
    mil_pin_choice: String,
    #[serde(default = "default_per_core")]
    multi_core_end_mode: String,
    #[serde(default)]
    start_core_targets: Vec<Value>,
    #[serde(default)]
    end_core_targets: Vec<Value>,
    #[serde(default = "default_same")]
    start_core2_finish: String,
    #[serde(default = "default_same")]
    end_core2_finish: String,
    #[serde(default)]
    core_terminals_spec: String,
    #[serde(default)]
    custom_wire_spec_id: String,
    #[serde(default = "default_auto")]
    jacket_color: String,
    #[serde(default)]
    avoid_obstacles: bool,
    #[serde(default)]
    obstacle_targets: Vec<Value>,
    #[serde(default = "default_obstacle_mode")]
    obstacle_mode: String,
    #[serde(default = "default_nz")]
    gravity_dir: String,
    #[serde(default = "default_obstacle_clearance")]
    obstacle_clearance_mm: f64,
    #[serde(default)]
    own_component: bool,
    #[serde(default)]
    hide_helper_sketches: bool,
    #[serde(default)]
    group_bodies: bool,
    #[serde(default)]
    group_timeline: bool,
}

#[derive(Debug, Deserialize)]
struct MovePathPointParams {
    points_selection: Vec<Value>,
    #[serde(default = "default_relative")]
    move_mode: String,
    #[serde(default = "default_axis_z")]
    axis_mode: String,
    #[serde(default)]
    move_distance_mm: f64,
    #[serde(default)]
    dx_mm: f64,
    #[serde(default)]
    dy_mm: f64,
    #[serde(default)]
    dz_mm: f64,
    #[serde(default)]
    target_x_mm: f64,
    #[serde(default)]
    target_y_mm: f64,
    #[serde(default)]
    target_z_mm: f64,
    #[serde(default = "default_true")]
    preview_markers: bool,
    #[serde(default = "default_marker_radius")]
    marker_radius_mm: f64,
    #[serde(default = "default_true")]
    preview_origin_marker: bool,
}

#[derive(Debug, Deserialize)]
struct EditHarnessParams {
    #[serde(default)]
    target_harness: Vec<Value>,
    #[serde(default)]
    harness_id: String,
    #[serde(default)]
    custom_name: String,
    #[serde(default = "default_wire_mode")]
    sizing_mode: String,
    #[serde(default = "default_wire_spec")]
    wire_spec: String,
    #[serde(default = "default_wire_count")]
    wire_count: u32,
    #[serde(default = "default_custom_od")]
    custom_od_mm: f64,
    #[serde(default = "default_routing_duty")]
    routing_duty: String,
    #[serde(default)]
    bend_mult_override: f64,
    #[serde(default = "default_bend_radius_mm")]
    bend_radius_mm: f64,
    #[serde(default = "default_solid")]
    harness_style: String,
    #[serde(default = "default_tube_wall")]
    tube_wall_mm: f64,
    #[serde(default)]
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
    #[serde(default = "default_true")]
    assign_colors: bool,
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
    #[serde(default = "default_terminal_straight_mm")]
    terminal_straight_mm: f64,
    #[serde(default)]
    add_marker_sleeves: bool,
    #[serde(default)]
    custom_wire_spec_id: String,
    #[serde(default = "default_keep")]
    mid_bulge_mode: String,
    #[serde(default = "default_nz")]
    sag_dir_mode: String,
    #[serde(default = "default_mid_bulge")]
    mid_bulge_mm: f64,
    #[serde(default = "default_extra_length")]
    extra_length_mm: f64,
    #[serde(default = "default_target_length")]
    target_length_mm: f64,
    #[serde(default = "default_end_slack")]
    end_slack_mm: f64,
    #[serde(default = "default_bend_factor")]
    bend_factor: f64,
    #[serde(default)]
    add_clamps: bool,
    #[serde(default = "default_clamp_mode")]
    clamp_mode: String,
    #[serde(default = "default_clamp_width")]
    clamp_width_mm: f64,
    #[serde(default = "default_clamp_thickness")]
    clamp_thickness_mm: f64,
    #[allow(dead_code)]
    #[serde(default = "default_clamp_pitch")]
    clamp_pitch_mm: f64,
    #[serde(default = "default_true")]
    delete_old_body: bool,
    #[serde(default = "default_auto")]
    jacket_color: String,
    #[serde(default)]
    avoid_obstacles: bool,
    #[serde(default)]
    obstacle_targets: Vec<Value>,
    #[serde(default = "default_obstacle_mode")]
    obstacle_mode: String,
    #[serde(default = "default_nz")]
    gravity_dir: String,
    #[serde(default = "default_obstacle_clearance")]
    obstacle_clearance_mm: f64,
    #[serde(default)]
    own_component: bool,
    #[serde(default)]
    hide_helper_sketches: bool,
    #[serde(default)]
    group_bodies: bool,
    #[serde(default)]
    group_timeline: bool,
    #[serde(default)]
    start_mount_face: Vec<Value>,
    #[serde(default)]
    start_term_offset_mm: f64,
    #[serde(default = "default_auto")]
    start_term_orient: String,
    #[serde(default = "default_auto")]
    start_conn_gender: String,
    #[serde(default)]
    start_term_angle_deg: f64,
    #[serde(default)]
    start_term_rel_step: String,
    #[serde(default)]
    start_flip_face: bool,
    #[serde(default)]
    end_mount_face: Vec<Value>,
    #[serde(default)]
    end_term_offset_mm: f64,
    #[serde(default = "default_auto")]
    end_term_orient: String,
    #[serde(default = "default_auto")]
    end_conn_gender: String,
    #[serde(default = "default_true")]
    twin_polarized_no_jacket: bool,
    #[serde(default)]
    end_term_angle_deg: f64,
    #[serde(default)]
    end_term_rel_step: String,
    #[serde(default)]
    end_flip_face: bool,
    #[serde(default = "default_true")]
    auto_bend_radius: bool,
    #[serde(default = "default_auto")]
    vg_conn_kind: String,
    #[serde(default = "default_auto")]
    start_vg_conn_kind: String,
    #[serde(default = "default_auto")]
    end_vg_conn_kind: String,
    #[serde(default = "default_auto")]
    vg_shell_size: String,
    #[serde(default)]
    mil_pin_choice: String,
}

#[derive(Debug, Deserialize)]
struct InspectHarnessParams {
    #[serde(default)]
    target_harness: Vec<Value>,
    #[serde(default)]
    harness_id: String,
}

#[derive(Debug, Deserialize)]
struct DeleteHarnessParams {
    #[serde(default)]
    target_harness: Vec<Value>,
    #[serde(default)]
    harness_id: String,
    #[serde(default)]
    delete_source_sketch: bool,
    #[serde(default)]
    delete_all_harnesses: bool,
    #[serde(default)]
    delete_children: bool,
}

fn default_keep() -> String { "keep".to_string() }
fn default_strip_len() -> f64 { 15.0 }
fn default_jacket_wall() -> f64 { 0.8 }
fn default_strip_spread() -> f64 { 1.5 }
fn default_terminal_len() -> f64 { 8.0 }
fn default_terminal_straight_mm() -> f64 { 2.0 }
fn default_obstacle_clearance() -> f64 { 2.5 }
fn default_obstacle_mode() -> String { "gravity_flush".to_string() }
fn default_clamp_pitch() -> f64 { 80.0 }
fn default_solid() -> String { "solid".to_string() }
fn default_wire_mode() -> String { "wire".to_string() }
fn default_wire_spec() -> String { "kiv_1.5sq".to_string() }
fn default_routing_duty() -> String { "fixed".to_string() }
fn default_bend_radius_mm() -> f64 { 20.0 }
fn default_wire_count() -> u32 { 1 }
fn default_per_core() -> String { "per_core".to_string() }
fn default_custom_od() -> f64 { 8.0 }
fn default_tube_wall() -> f64 { 1.0 }
fn default_true() -> bool { true }
fn default_bend_factor() -> f64 { 4.0 }
fn default_end_slack() -> f64 { 50.0 }
fn default_clamp_mode() -> String { "ends".to_string() }
fn default_clamp_width() -> f64 { 8.0 }
fn default_clamp_thickness() -> f64 { 2.5 }
fn default_fit() -> String { "fit".to_string() }
fn default_center() -> String { "center".to_string() }
fn default_stub_offset() -> f64 { 15.0 }
fn default_half_od() -> String { "half_od".to_string() }
fn default_wall_clearance() -> f64 { 5.0 }
fn default_auto() -> String { "auto".to_string() }
fn default_vg_plug() -> String { "plug".to_string() }
fn default_bolt_center() -> String { "bolt_center".to_string() }
fn default_none() -> String { "none".to_string() }
fn default_same() -> String { "same".to_string() }
fn default_mid_bulge() -> f64 { 20.0 }
fn default_nz() -> String { "nz".to_string() }
fn default_target_length() -> f64 { 0.0 }
fn default_extra_length() -> f64 { 10.0 }
fn default_extra_pct() -> f64 { 5.0 }
fn default_catenary_segments() -> u32 { 6 }
fn default_click() -> String { "click".to_string() }
fn default_nearest_end() -> String { "nearest_end".to_string() }
fn default_polyline_3d() -> String { "polyline_3d".to_string() }
fn default_points_and_edges() -> String { "points_and_edges".to_string() }
fn default_points_then_edges() -> String { "points_then_edges".to_string() }
fn default_marker_radius() -> f64 { 2.0 }
fn default_relative() -> String { "relative".to_string() }
fn default_axis_z() -> String { "z".to_string() }
const MAX_PREVIEW_MARKERS: usize = 32;

/// SolidCraft 공식 `plugin.preview` 명령으로 현재 실행이 실시간 미리보기(`preview: true`)인지 확인합니다.
/// 미리보기에서는 폐기되는 임시(scratch) 세션에서만 실행되므로, 마커 구체를 안전하게 표시할 수 있습니다.
pub(crate) fn is_preview_mode() -> bool {
    run_cmd("plugin.preview", json!({}))
        .ok()
        .and_then(|v| v.get("preview").and_then(|b| b.as_bool()))
        .unwrap_or(false)
}

/// Preview 세션에서 선택·계산된 3D 좌표마다 임시 구체(`solid.sphere`) 마커를 표시합니다.
pub(crate) fn spawn_preview_markers(
    pts: &[[f64; 3]],
    radius_mm: f64,
    run_id: u64,
    prefix: &str,
) -> Result<Vec<String>, PluginError> {
    let r = (radius_mm.clamp(0.2, 50.0) * 10000.0).round() / 10000.0;
    let mut created = Vec::new();
    let count = pts.len().min(MAX_PREVIEW_MARKERS);
    if pts.len() > MAX_PREVIEW_MARKERS {
        log_msg(
            Level::Warn,
            &format!(
                "[Harness] 미리보기 마커는 성능을 위해 최대 {MAX_PREVIEW_MARKERS}개까지만 표시합니다 (입력 {}점).",
                pts.len()
            ),
        );
    }
    for (i, pt) in pts.iter().take(count).enumerate() {
        if !pt[0].is_finite() || !pt[1].is_finite() || !pt[2].is_finite() {
            continue;
        }
        let bname = format!("{prefix}_R{run_id}_P{}", i + 1);
        let res = run_cmd(
            "solid.sphere",
            json!({
                "radius": r,
                "center": [pt[0], pt[1], pt[2]],
                "operation": "new",
                "body_name": bname,
                "name": bname
            }),
        )?;
        let actual = res
            .get("created_bodies")
            .and_then(|v| v.as_array())
            .and_then(|a| a.first())
            .and_then(|v| v.as_str())
            .unwrap_or(&bname)
            .to_string();
        created.push(actual);
    }
    Ok(created)
}

/// 열린 3D 스케치(`sketch.create3d`) 안에 통과점(`sketch.point3d`)을 생성합니다.
/// SolidCraft는 거부된 호출 1회만으로 트랜잭션을 오염(poison)시키므로 폴백 재시도 없이 단일 호출합니다.
fn emit_sketch_points3d(pts: &[[f64; 3]], log_tag: &str) -> Result<Vec<String>, PluginError> {
    let mut point_ids: Vec<String> = Vec::with_capacity(pts.len());
    for (i, pt) in pts.iter().enumerate() {
        if !pt[0].is_finite() || !pt[1].is_finite() || !pt[2].is_finite() {
            continue;
        }
        let res = run_cmd(
            "sketch.point3d",
            json!({ "point": [pt[0], pt[1], pt[2]] }),
        )?;
        if i == 0 {
            log_msg(
                Level::Info,
                &format!("[{log_tag}] sketch.point3d 응답 예시: {res}"),
            );
        }
        let mut found_any = false;
        if let Some(pid) = res
            .get("point")
            .or_else(|| res.get("id"))
            .and_then(|v| v.as_str())
        {
            if !pid.is_empty() && !point_ids.contains(&pid.to_string()) {
                point_ids.push(pid.to_string());
                found_any = true;
            }
        }
        if !found_any {
            if let Some(arr) = res
                .get("points")
                .or_else(|| res.get("created").and_then(|c| c.get("points")))
                .and_then(|v| v.as_array())
            {
                for item in arr {
                    if let Some(s) = item.as_str() {
                        if !s.is_empty() && !point_ids.contains(&s.to_string()) {
                            point_ids.push(s.to_string());
                        }
                    }
                }
            }
        }
    }
    Ok(point_ids)
}

pub(crate) fn invalid_input(field: &str, reason: impl Into<String>) -> PluginError {
    PluginError::InvalidInput(FieldFailure {
        field: field.to_string(),
        reason: reason.into(),
    })
}

pub(crate) fn log_msg(level: Level, msg: &str) {
    host::log(level, msg);
}

pub(crate) fn run_cmd(cmd: &str, args: Value) -> Result<Value, PluginError> {
    let raw = host::run_command(cmd, &args.to_string())?;
    if raw.trim().is_empty() {
        return Ok(json!({}));
    }
    serde_json::from_str(&raw).map_err(|e| {
        PluginError::CommandFailed(CommandFailure {
            command: cmd.to_string(),
            reason: format!("응답 JSON 파싱 실패: {e}"),
        })
    })
}

/// 인치/cm 단위 문서에서도 항상 정확한 밀리미터(mm)로 해석되도록 명시적 단위 표현식을 반환합니다.
pub(crate) fn mm_expr(val: f64) -> String {
    let rounded = (val * 10000.0).round() / 10000.0;
    format!("{rounded} mm")
}

pub(crate) fn value_to_label(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        Value::Number(n) => n.to_string(),
        other => other.to_string().replace('"', ""),
    }
}

/// 전선 굵기·단자에 맞춰 시작/끝 유효 탈피 길이(mm)를 결정합니다.
/// - `auto_strip_length == true`일 때 전선 단면적(SQ)·외경·전오 단자 치수에 비례한 실무 탈피 길이를 자동 적용합니다.
/// - 한쪽 끝을 명시적으로 0으로 지정하고 반대쪽을 >0으로 둔 경우는 한쪽만 탈피하는 의도를 존중합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn resolve_eff_strip_lens(
    strip_jacket: bool,
    auto_strip_length: bool,
    strip_start_mm: f64,
    strip_end_mm: f64,
    area_sq: f64,
    single_core_od: f64,
    start_finish: &str,
    end_finish: &str,
    ring_bolt_size: &str,
) -> (f64, f64) {
    if !strip_jacket {
        return (0.0, 0.0);
    }
    if auto_strip_length {
        let eff_end_fin = resolve_effective_end_finish(start_finish, end_finish);
        let auto_s = compute_auto_strip_length_mm(area_sq, single_core_od, start_finish, ring_bolt_size);
        let auto_e = compute_auto_strip_length_mm(area_sq, single_core_od, eff_end_fin, ring_bolt_size);
        let s = if strip_start_mm <= 0.01 && strip_end_mm > 0.2 { 0.0 } else { auto_s };
        let e = if strip_end_mm <= 0.01 && strip_start_mm > 0.2 { 0.0 } else { auto_e };
        (s, e)
    } else {
        (strip_start_mm.max(0.0), strip_end_mm.max(0.0))
    }
}

/// `<sketch_id>:<point_id>` 형식을 분리합니다.
fn split_qualified_point_id(id: &str) -> (Option<u64>, &str) {
    if let Some((sk_str, pt_id)) = id.split_once(':') {
        if let Ok(sk_id) = sk_str.parse::<u64>() {
            return (Some(sk_id), pt_id);
        }
    }
    (None, id)
}

// ============================================================================
// 3D 벡터 및 평면 좌표계 유틸리티
// ============================================================================

pub(crate) fn vec_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub(crate) fn vec_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(crate) fn vec_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn vec_neg(a: [f64; 3]) -> [f64; 3] {
    [-a[0], -a[1], -a[2]]
}

pub(crate) fn vec_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(crate) fn vec_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub(crate) fn vec_len(a: [f64; 3]) -> f64 {
    vec_dot(a, a).sqrt()
}

pub(crate) fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    vec_len(vec_sub(a, b))
}

pub(crate) fn vec_norm(a: [f64; 3]) -> Option<[f64; 3]> {
    let l = vec_len(a);
    if l.is_finite() && l > 1e-9 {
        Some([a[0] / l, a[1] / l, a[2] / l])
    } else {
        None
    }
}

fn dist_point_to_segment(p: [f64; 3], a: [f64; 3], b: [f64; 3]) -> f64 {
    let ab = vec_sub(b, a);
    let len2 = vec_dot(ab, ab);
    if len2 <= 1e-12 {
        return dist3(p, a);
    }
    let t = (vec_dot(vec_sub(p, a), ab) / len2).clamp(0.0, 1.0);
    let proj = vec_add(a, vec_scale(ab, t));
    dist3(p, proj)
}

/// 점 `p`를 무한 직선 `(origin, unit_axis)` 위로 투영합니다.
fn project_point_onto_line(p: [f64; 3], origin: [f64; 3], unit_axis: [f64; 3]) -> [f64; 3] {
    let t = vec_dot(vec_sub(p, origin), unit_axis);
    vec_add(origin, vec_scale(unit_axis, t))
}

pub(crate) fn parse_vec3(v: &Value) -> Option<[f64; 3]> {
    if let Some(arr) = v.as_array() {
        if arr.len() >= 3 {
            let x = arr[0].as_f64()?;
            let y = arr[1].as_f64()?;
            let z = arr[2].as_f64()?;
            if x.is_finite() && y.is_finite() && z.is_finite() {
                return Some([x, y, z]);
            }
        }
    }
    if let Some(obj) = v.as_object() {
        let x = obj.get("x").and_then(|n| n.as_f64())?;
        let y = obj.get("y").and_then(|n| n.as_f64())?;
        let z = obj.get("z").and_then(|n| n.as_f64())?;
        if x.is_finite() && y.is_finite() && z.is_finite() {
            return Some([x, y, z]);
        }
    }
    None
}

fn parse_vec2(v: &Value) -> Option<[f64; 2]> {
    if let Some(arr) = v.as_array() {
        if arr.len() == 2 {
            let x = arr[0].as_f64()?;
            let y = arr[1].as_f64()?;
            if x.is_finite() && y.is_finite() {
                return Some([x, y]);
            }
        }
    }
    if let Some(obj) = v.as_object() {
        let x = obj.get("x").or_else(|| obj.get("u")).and_then(|n| n.as_f64())?;
        let y = obj.get("y").or_else(|| obj.get("v")).and_then(|n| n.as_f64())?;
        if x.is_finite() && y.is_finite() {
            return Some([x, y]);
        }
    }
    None
}

fn extract_vec3_any(v: &Value, keys: &[&str], depth: usize) -> Option<[f64; 3]> {
    if depth > 4 {
        return None;
    }
    if let Some(obj) = v.as_object() {
        for &k in keys {
            if let Some(val) = obj.get(k) {
                if let Some(p) = parse_vec3(val) {
                    return Some(p);
                }
            }
        }
        for sub_k in ["items", "geometry", "circle", "arc", "cylinder", "cone", "plane", "face", "edge"] {
            if let Some(sub) = obj.get(sub_k) {
                if let Some(arr) = sub.as_array() {
                    if let Some(first) = arr.first() {
                        if let Some(p) = extract_vec3_any(first, keys, depth + 1) {
                            return Some(p);
                        }
                    }
                } else if let Some(p) = extract_vec3_any(sub, keys, depth + 1) {
                    return Some(p);
                }
            }
        }
    }
    None
}

fn extract_bbox_pair(v: &Value) -> Option<([f64; 3], [f64; 3])> {
    let bb = v
        .get("bbox")
        .or_else(|| v.get("bounding_box"))
        .or_else(|| {
            v.get("items")
                .and_then(|a| a.as_array())
                .and_then(|a| a.first())
                .and_then(|x| x.get("bbox").or_else(|| x.get("bounding_box")))
        })?;
    let mn = bb.get("min").and_then(parse_vec3)?;
    let mx = bb.get("max").and_then(parse_vec3)?;
    Some((mn, mx))
}

fn extract_bbox_midpoint(v: &Value) -> Option<[f64; 3]> {
    let (mn, mx) = extract_bbox_pair(v)?;
    Some([
        0.5 * (mn[0] + mx[0]),
        0.5 * (mn[1] + mx[1]),
        0.5 * (mn[2] + mx[2]),
    ])
}

/// 직선 모서리/스케치 선의 응답에서 단위 접선 방향 벡터를 추출합니다.
fn extract_edge_tangent(res: &Value) -> Option<[f64; 3]> {
    if let Some(d) = extract_vec3_any(res, &["tangent", "direction", "line_direction", "dir"], 0)
        .and_then(vec_norm)
    {
        return Some(d);
    }
    let p_start = extract_vec3_any(res, &["start", "p0", "from", "start_point"], 0);
    let p_end = extract_vec3_any(res, &["end", "p1", "to", "end_point"], 0);
    if let (Some(a), Some(b)) = (p_start, p_end) {
        if let Some(d) = vec_norm(vec_sub(b, a)) {
            return Some(d);
        }
    }
    if let Some((mn, mx)) = extract_bbox_pair(res) {
        let dx = (mx[0] - mn[0]).abs();
        let dy = (mx[1] - mn[1]).abs();
        let dz = (mx[2] - mn[2]).abs();
        if dx > 0.2 && dy < 0.08 && dz < 0.08 {
            return Some([1.0, 0.0, 0.0]);
        }
        if dy > 0.2 && dx < 0.08 && dz < 0.08 {
            return Some([0.0, 1.0, 0.0]);
        }
        if dz > 0.2 && dx < 0.08 && dy < 0.08 {
            return Some([0.0, 0.0, 1.0]);
        }
    }
    None
}

/// 응답에서 직선 모서리/선분의 양 끝점 `(start, end)` 3D 좌표를 재귀 탐색합니다.
fn extract_line_endpoints(v: &Value, depth: usize) -> Option<([f64; 3], [f64; 3])> {
    if depth > 5 {
        return None;
    }
    if let Some(obj) = v.as_object() {
        let s = obj
            .get("start")
            .or_else(|| obj.get("start_point"))
            .or_else(|| obj.get("p0"))
            .or_else(|| obj.get("from"))
            .and_then(parse_vec3);
        let e = obj
            .get("end")
            .or_else(|| obj.get("end_point"))
            .or_else(|| obj.get("p1"))
            .or_else(|| obj.get("to"))
            .and_then(parse_vec3);
        if let (Some(p0), Some(p1)) = (s, e) {
            return Some((p0, p1));
        }
        for sub_k in ["item", "items", "geometry", "line", "segment", "curve", "edge", "a", "first", "results"] {
            if let Some(sub) = obj.get(sub_k) {
                if let Some(pair) = extract_line_endpoints(sub, depth + 1) {
                    return Some(pair);
                }
            }
        }
    } else if let Some(arr) = v.as_array() {
        for elem in arr {
            if let Some(pair) = extract_line_endpoints(elem, depth + 1) {
                return Some(pair);
            }
        }
    }
    None
}

fn infer_line_endpoints_from_1d_bbox(v: &Value) -> Option<([f64; 3], [f64; 3])> {
    let (mn, mx) = extract_bbox_pair(v)?;
    let dx = (mx[0] - mn[0]).abs();
    let dy = (mx[1] - mn[1]).abs();
    let dz = (mx[2] - mn[2]).abs();
    let eps = 0.08;
    if (dx > 0.2 && dy < eps && dz < eps)
        || (dy > 0.2 && dx < eps && dz < eps)
        || (dz > 0.2 && dx < eps && dy < eps)
    {
        Some((mn, mx))
    } else {
        None
    }
}

#[derive(Debug, Clone)]
pub(crate) struct SketchPlaneFrame {
    pub(crate) origin: [f64; 3],
    x_dir: [f64; 3],
    y_dir: [f64; 3],
    normal: [f64; 3],
}

impl SketchPlaneFrame {
    fn to_world_3d(&self, uv: [f64; 2]) -> [f64; 3] {
        vec_add(
            self.origin,
            vec_add(vec_scale(self.x_dir, uv[0]), vec_scale(self.y_dir, uv[1])),
        )
    }
}

#[derive(Debug, Clone)]
struct CachedSketchData {
    plane: Option<SketchPlaneFrame>,
    raw_inspect: Option<Value>,
}

#[derive(Debug, Clone)]
struct BodyFaceInfo {
    index: Option<u64>,
    name: Option<String>,
    centroid: Option<[f64; 3]>,
    point: Option<[f64; 3]>,
    normal: Option<[f64; 3]>,
    cyl_origin: Option<[f64; 3]>,
    cyl_axis: Option<[f64; 3]>,
    is_cylindrical: bool,
}

#[derive(Debug, Clone)]
struct BodyEdgeInfo {
    index: usize,
    #[allow(dead_code)]
    name: Option<String>,
    mid: [f64; 3],
    length: f64,
    start: Option<[f64; 3]>,
    end: Option<[f64; 3]>,
}

#[derive(Debug, Default)]
pub(crate) struct ResolveContext {
    faces: HashMap<String, Vec<BodyFaceInfo>>,
    edges: HashMap<String, Vec<BodyEdgeInfo>>,
    sketches: HashMap<String, CachedSketchData>,
    doc_sketches_cache: Option<Option<Value>>,
}

impl ResolveContext {
    fn get_body_faces(&mut self, body_name: &str) -> &[BodyFaceInfo] {
        if !self.faces.contains_key(body_name) {
            let mut parsed: Vec<BodyFaceInfo> = Vec::new();
            if let Ok(res) = run_cmd("model.faces", json!({ "body": body_name })) {
                let arr_opt = res
                    .get("faces")
                    .or_else(|| res.get("items"))
                    .and_then(|v| v.as_array())
                    .or_else(|| res.as_array());
                if let Some(arr) = arr_opt {
                    for (arr_idx, f) in arr.iter().enumerate() {
                        let explicit_idx = f.get("index").and_then(|v| v.as_u64()).or(Some(arr_idx as u64));
                        let name = f
                            .get("name")
                            .or_else(|| f.get("id"))
                            .and_then(|v| v.as_str())
                            .map(|s| s.to_string());
                        let centroid = f
                            .get("centroid")
                            .or_else(|| f.get("center"))
                            .or_else(|| f.get("center_mm"))
                            .or_else(|| f.get("centre"))
                            .and_then(parse_vec3);
                        let point = f.get("point").or_else(|| f.get("origin")).and_then(parse_vec3);
                        // SolidCraft model.faces의 공식 평면 법선 키는 `plane_normal`입니다.
                        let normal = f
                            .get("plane_normal")
                            .or_else(|| f.get("normal"))
                            .or_else(|| f.get("face_normal"))
                            .and_then(parse_vec3)
                            .and_then(vec_norm);
                        let cyl_obj = f.get("cylinder").filter(|v| !v.is_null());
                        let cone_obj = f.get("cone").filter(|v| !v.is_null());
                        let cyl_origin = cyl_obj
                            .and_then(|c| c.get("origin").or_else(|| c.get("center")).and_then(parse_vec3))
                            .or_else(|| cone_obj.and_then(|c| c.get("apex").and_then(parse_vec3)))
                            .or_else(|| f.get("axis_origin").and_then(parse_vec3));
                        let cyl_axis = cyl_obj
                            .and_then(|c| c.get("axis").or_else(|| c.get("direction")).and_then(parse_vec3))
                            .or_else(|| cone_obj.and_then(|c| c.get("axis").and_then(parse_vec3)))
                            .or_else(|| f.get("axis").or_else(|| f.get("axis_direction")).and_then(parse_vec3))
                            .and_then(vec_norm);
                        let kind_lc = f
                            .get("surface_type")
                            .or_else(|| f.get("kind"))
                            .or_else(|| f.get("surface"))
                            .or_else(|| f.get("type"))
                            .and_then(|v| v.as_str())
                            .unwrap_or("")
                            .to_ascii_lowercase();
                        let is_cylindrical = cyl_obj.is_some()
                            || cone_obj.is_some()
                            || kind_lc.contains("cyl")
                            || kind_lc.contains("cone")
                            || (normal.is_none() && cyl_axis.is_some());
                        parsed.push(BodyFaceInfo {
                            index: explicit_idx,
                            name,
                            centroid,
                            point,
                            normal,
                            cyl_origin,
                            cyl_axis,
                            is_cylindrical,
                        });
                    }
                }
            }
            self.faces.insert(body_name.to_string(), parsed);
        }
        self.faces.get(body_name).map(|v| v.as_slice()).unwrap_or(&[])
    }

    fn get_body_edges(&mut self, body_name: &str) -> &[BodyEdgeInfo] {
        if !self.edges.contains_key(body_name) {
            let mut parsed: Vec<BodyEdgeInfo> = Vec::new();
            if let Ok(res) = run_cmd("model.edges", json!({ "body": body_name })) {
                let arr_opt = res
                    .get("edges")
                    .or_else(|| res.get("items"))
                    .and_then(|v| v.as_array())
                    .or_else(|| res.as_array());
                if let Some(arr) = arr_opt {
                    for (arr_idx, e) in arr.iter().enumerate() {
                        let index = e
                            .get("index")
                            .and_then(|v| v.as_u64())
                            .map(|u| u as usize)
                            .unwrap_or(arr_idx);
                        let name = e
                            .get("name")
                            .and_then(|v| v.as_str())
                            .map(|s| s.to_string());
                        let start = e.get("start").and_then(parse_vec3);
                        let end = e.get("end").and_then(parse_vec3);
                        let mid = e
                            .get("mid")
                            .or_else(|| e.get("midpoint"))
                            .and_then(parse_vec3)
                            .or_else(|| match (start, end) {
                                (Some(a), Some(b)) => Some([
                                    0.5 * (a[0] + b[0]),
                                    0.5 * (a[1] + b[1]),
                                    0.5 * (a[2] + b[2]),
                                ]),
                                _ => None,
                            });
                        let Some(mid) = mid else {
                            continue;
                        };
                        let length = e
                            .get("length")
                            .or_else(|| e.get("length_mm"))
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite() && *v >= 0.0)
                            .unwrap_or_else(|| match (start, end) {
                                (Some(a), Some(b)) => dist3(a, b),
                                _ => 0.0,
                            });
                        parsed.push(BodyEdgeInfo {
                            index,
                            name,
                            mid,
                            length,
                            start,
                            end,
                        });
                    }
                }
            }
            self.edges.insert(body_name.to_string(), parsed);
        }
        self.edges.get(body_name).map(|v| v.as_slice()).unwrap_or(&[])
    }

    fn get_doc_sketches(&mut self) -> Option<&Value> {
        if self.doc_sketches_cache.is_none() {
            let fetched = run_cmd(
                "document.inspect",
                json!({
                    "sketch_counts": true,
                    "timeline": false,
                    "bodies": false
                }),
            )
            .ok();
            self.doc_sketches_cache = Some(fetched);
        }
        self.doc_sketches_cache.as_ref().and_then(|o| o.as_ref())
    }

    fn get_sketch_data(&mut self, sketch_ref: &Value) -> Option<CachedSketchData> {
        let key = value_to_label(sketch_ref);
        if key.is_empty() {
            return None;
        }
        if let Some(cached) = self.sketches.get(&key) {
            return Some(cached.clone());
        }
        let mut plane: Option<SketchPlaneFrame> = None;
        let mut raw_inspect: Option<Value> = None;

        if let Ok(res) = run_cmd("sketch.inspect", json!({ "sketch": sketch_ref })) {
            plane = parse_plane_frame_from_value(&res);
            raw_inspect = Some(res);
        }

        if plane.is_none() || raw_inspect.is_none() {
            let matched_sk: Option<(Option<String>, Option<SketchPlaneFrame>)> =
                self.get_doc_sketches().and_then(|doc| {
                    let sketches = doc
                        .get("sketches")
                        .or_else(|| doc.get("features"))
                        .and_then(|v| v.as_array())?;
                    for sk in sketches {
                        let id_match = json_id_matches(
                            sk.get("id").or_else(|| sk.get("feature")).or_else(|| sk.get("sketch")),
                            &key,
                        );
                        let name_match = sk.get("name").and_then(|v| v.as_str()) == Some(key.as_str());
                        if id_match || name_match {
                            let sname = sk.get("name").and_then(|v| v.as_str()).map(String::from);
                            let sk_plane = parse_plane_frame_from_value(sk);
                            return Some((sname, sk_plane));
                        }
                    }
                    None
                });
            if let Some((sname, doc_plane)) = matched_sk {
                if raw_inspect.is_none() {
                    if let Some(name) = sname {
                        if let Ok(res) = run_cmd("sketch.inspect", json!({ "sketch": name })) {
                            plane = parse_plane_frame_from_value(&res);
                            raw_inspect = Some(res);
                        }
                    }
                }
                if plane.is_none() {
                    plane = doc_plane;
                }
            }
        }

        let data = CachedSketchData { plane, raw_inspect };
        self.sketches.insert(key, data.clone());
        Some(data)
    }
}

fn find_body_edge<'a>(
    edges: &'a [BodyEdgeInfo],
    idx_req: Option<usize>,
    click_pt: Option<[f64; 3]>,
) -> Option<&'a BodyEdgeInfo> {
    if let Some(target_idx) = idx_req {
        if let Some(e) = edges.iter().find(|e| e.index == target_idx) {
            return Some(e);
        }
    }
    if let Some(cp) = click_pt {
        let mut best: Option<(f64, &BodyEdgeInfo)> = None;
        for e in edges {
            let d = match (e.start, e.end) {
                (Some(a), Some(b)) if dist3(a, b) > 1e-6 => {
                    dist_point_to_segment(cp, a, b).min(dist3(cp, e.mid))
                }
                _ => dist3(cp, e.mid),
            };
            if best.map(|(bd, _)| d < bd).unwrap_or(true) {
                best = Some((d, e));
            }
        }
        return best.map(|(_, e)| e);
    }
    None
}

fn plane_frame_from_name(name: &str) -> Option<SketchPlaneFrame> {
    match name.trim().to_ascii_uppercase().as_str() {
        "XY" | "TOP" | "BOTTOM" => Some(SketchPlaneFrame {
            origin: [0.0, 0.0, 0.0],
            x_dir: [1.0, 0.0, 0.0],
            y_dir: [0.0, 1.0, 0.0],
            normal: [0.0, 0.0, 1.0],
        }),
        "XZ" | "FRONT" | "BACK" => Some(SketchPlaneFrame {
            origin: [0.0, 0.0, 0.0],
            x_dir: [1.0, 0.0, 0.0],
            y_dir: [0.0, 0.0, -1.0],
            normal: [0.0, 1.0, 0.0],
        }),
        "YZ" | "RIGHT" | "LEFT" => Some(SketchPlaneFrame {
            origin: [0.0, 0.0, 0.0],
            x_dir: [0.0, 1.0, 0.0],
            y_dir: [0.0, 0.0, 1.0],
            normal: [1.0, 0.0, 0.0],
        }),
        _ => None,
    }
}

fn frame_from_origin_normal(origin: [f64; 3], normal: [f64; 3]) -> Option<SketchPlaneFrame> {
    let n = vec_norm(normal)?;
    let ref_v = if n[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [0.0, 1.0, 0.0] };
    let x_dir = vec_norm(vec_cross(ref_v, n)).unwrap_or([1.0, 0.0, 0.0]);
    let y_dir = vec_norm(vec_cross(n, x_dir)).unwrap_or([0.0, 1.0, 0.0]);
    Some(SketchPlaneFrame {
        origin,
        x_dir,
        y_dir,
        normal: n,
    })
}

pub(crate) fn parse_plane_frame_from_value(v: &Value) -> Option<SketchPlaneFrame> {
    if let Some(s) = v.as_str() {
        return plane_frame_from_name(s);
    }
    let obj = v.as_object()?;
    // 어셈블리 배치 변환이 반영된 `world_plane`을 최우선으로 사용합니다.
    for key in ["world_plane", "plane", "definition"] {
        if let Some(sub_plane) = obj.get(key) {
            if let Some(fr) = parse_plane_frame_from_value(sub_plane) {
                return Some(fr);
            }
        }
    }
    let origin = obj
        .get("origin")
        .or_else(|| obj.get("plane_origin"))
        .or_else(|| obj.get("center"))
        .and_then(parse_vec3)
        .unwrap_or([0.0, 0.0, 0.0]);
    let x_dir = obj
        .get("x_dir")
        .or_else(|| obj.get("x_axis"))
        .or_else(|| obj.get("u_dir"))
        .or_else(|| obj.get("x"))
        .and_then(parse_vec3)
        .and_then(vec_norm);
    let y_dir = obj
        .get("y_dir")
        .or_else(|| obj.get("y_axis"))
        .or_else(|| obj.get("v_dir"))
        .or_else(|| obj.get("y"))
        .and_then(parse_vec3)
        .and_then(vec_norm);
    let explicit_n = obj
        .get("normal")
        .or_else(|| obj.get("plane_normal"))
        .or_else(|| obj.get("sketch_normal"))
        .or_else(|| obj.get("face_normal"))
        .or_else(|| obj.get("z_dir"))
        .and_then(parse_vec3)
        .and_then(vec_norm);

    if let (Some(xd), Some(yd)) = (x_dir, y_dir) {
        let normal = explicit_n.or_else(|| vec_norm(vec_cross(xd, yd)))?;
        return Some(SketchPlaneFrame {
            origin,
            x_dir: xd,
            y_dir: yd,
            normal,
        });
    }
    if let Some(n) = explicit_n {
        return frame_from_origin_normal(origin, n);
    }
    None
}

fn extract_plane_normal_any(v: &Value) -> Option<[f64; 3]> {
    if let Some(fr) = parse_plane_frame_from_value(v) {
        return Some(fr.normal);
    }
    extract_vec3_any(
        v,
        &[
            "plane_normal",
            "normal",
            "sketch_normal",
            "face_normal",
            "axis",
            "axis_direction",
            "direction",
        ],
        0,
    )
    .and_then(vec_norm)
}

fn resolve_2d_or_3d_point(v: &Value, plane: Option<&SketchPlaneFrame>) -> Option<[f64; 3]> {
    if let Some(p3) = parse_vec3(v) {
        return Some(p3);
    }
    if let (Some(uv), Some(pf)) = (parse_vec2(v), plane) {
        return Some(pf.to_world_3d(uv));
    }
    None
}

fn json_id_matches(v: Option<&Value>, target: &str) -> bool {
    match v {
        Some(Value::String(s)) => s == target,
        Some(Value::Number(n)) => n.to_string() == target,
        _ => false,
    }
}

/// `sketch.inspect`의 `points` 배열/맵에서 `point_id`의 월드 3D 좌표를 조회합니다.
fn lookup_point_in_sketch_points(
    raw_inspect: &Value,
    point_id: &str,
    plane: Option<&SketchPlaneFrame>,
) -> Option<[f64; 3]> {
    let extract_pt = |item: &Value| -> Option<[f64; 3]> {
        for k in [
            "world",
            "world_point",
            "position_3d",
            "at",
            "point",
            "pos",
            "position",
            "coords",
            "uv",
            "location",
            "xy",
        ] {
            if let Some(val) = item.get(k) {
                if let Some(p3) = resolve_2d_or_3d_point(val, plane) {
                    return Some(p3);
                }
            }
        }
        resolve_2d_or_3d_point(item, plane)
    };

    let pts_val = raw_inspect.get("points")?;
    if let Some(pts) = pts_val.as_array() {
        for item in pts {
            if json_id_matches(item.get("id").or_else(|| item.get("name")), point_id) {
                if let Some(p3) = extract_pt(item) {
                    return Some(p3);
                }
            }
        }
    } else if let Some(pts_map) = pts_val.as_object() {
        if let Some(item) = pts_map.get(point_id) {
            if let Some(p3) = extract_pt(item) {
                return Some(p3);
            }
        }
    }
    None
}

/// 곡선 객체의 좌표 필드(2D `*_at`, 3D `[x,y,z]`, 또는 포인트 ID 문자열)를 월드 3D 좌표로 해석합니다.
fn resolve_curve_point_field(
    raw_inspect: &Value,
    curve: &Value,
    keys: &[&str],
    plane: Option<&SketchPlaneFrame>,
) -> Option<[f64; 3]> {
    for &k in keys {
        if let Some(val) = curve.get(k) {
            if let Some(p3) = resolve_2d_or_3d_point(val, plane) {
                return Some(p3);
            }
            if let Some(pid) = val.as_str() {
                if let Some(p3) = lookup_point_in_sketch_points(raw_inspect, pid, plane) {
                    return Some(p3);
                }
            }
        }
    }
    None
}

/// `sketch.inspect` 응답의 모든 곡선/와이어 컨테이너(`curves`, `wires`, `entities`, `geometry`)를 순회해 ID가 일치하는 항목을 수집합니다.
fn find_matching_sketch_curves<'a>(raw_inspect: &'a Value, curve_id: &str) -> Vec<(bool, &'a Value)> {
    let mut matched: Vec<(bool, &'a Value)> = Vec::new();
    for (container_key, is_wire) in [
        ("curves", false),
        ("wires", true),
        ("entities", false),
        ("geometry", false),
    ] {
        if let Some(cc) = raw_inspect.get(container_key) {
            if let Some(arr) = cc.as_array() {
                for c in arr {
                    if json_id_matches(c.get("id").or_else(|| c.get("name")), curve_id) {
                        matched.push((is_wire, c));
                    }
                }
            } else if let Some(obj) = cc.as_object() {
                if let Some(c) = obj.get(curve_id) {
                    matched.push((is_wire, c));
                }
            }
        }
    }
    matched
}

pub(crate) fn lookup_sketch_point_world_3d(
    raw_inspect: &Value,
    raw_point_id: &str,
    plane: Option<&SketchPlaneFrame>,
) -> Option<[f64; 3]> {
    let (_, point_id) = split_qualified_point_id(raw_point_id);

    // 1) points 배열/맵에서 직접 조회 (`world` 우선, `at` 폴백)
    if let Some(p3) = lookup_point_in_sketch_points(raw_inspect, point_id, plane) {
        return Some(p3);
    }

    // 2) `curve.start` / `curve.end` / `curve.center` / `w1` (단독 3D 포인트 와이어) 조회
    let (curve_id, sub_part) = point_id
        .split_once('.')
        .map(|(a, b)| (a, b.to_ascii_lowercase()))
        .unwrap_or((point_id, String::new()));

    let matched = find_matching_sketch_curves(raw_inspect, curve_id);
    for (_, c) in matched {
        let resolve_start = || -> Option<[f64; 3]> {
            resolve_curve_point_field(raw_inspect, c, &["start_at", "start", "p0", "from", "start_point"], plane)
                .or_else(|| c.get("arc").and_then(|a| a.get("start")).and_then(parse_vec3))
                .or_else(|| {
                    c.get("points_at")
                        .and_then(|a| a.as_array())
                        .and_then(|a| a.first())
                        .and_then(|v| resolve_2d_or_3d_point(v, plane))
                })
                .or_else(|| {
                    c.get("control")
                        .and_then(|ctrl| ctrl.get("points"))
                        .and_then(|a| a.as_array())
                        .and_then(|a| a.first())
                        .and_then(parse_vec3)
                })
                .or_else(|| {
                    c.get("points")
                        .and_then(|a| a.as_array())
                        .and_then(|a| a.first())
                        .and_then(|v| {
                            resolve_2d_or_3d_point(v, plane)
                                .or_else(|| v.as_str().and_then(|pid| lookup_point_in_sketch_points(raw_inspect, pid, plane)))
                        })
                })
        };
        let resolve_end = || -> Option<[f64; 3]> {
            resolve_curve_point_field(raw_inspect, c, &["end_at", "end", "p1", "to", "end_point"], plane)
                .or_else(|| c.get("arc").and_then(|a| a.get("end")).and_then(parse_vec3))
                .or_else(|| {
                    c.get("points_at")
                        .and_then(|a| a.as_array())
                        .and_then(|a| a.last())
                        .and_then(|v| resolve_2d_or_3d_point(v, plane))
                })
                .or_else(|| {
                    c.get("control")
                        .and_then(|ctrl| ctrl.get("points"))
                        .and_then(|a| a.as_array())
                        .and_then(|a| a.last())
                        .and_then(parse_vec3)
                })
                .or_else(|| {
                    c.get("points")
                        .and_then(|a| a.as_array())
                        .and_then(|a| a.last())
                        .and_then(|v| {
                            resolve_2d_or_3d_point(v, plane)
                                .or_else(|| v.as_str().and_then(|pid| lookup_point_in_sketch_points(raw_inspect, pid, plane)))
                        })
                })
        };

        match sub_part.as_str() {
            "start" | "p0" | "from" => {
                if let Some(p3) = resolve_start() {
                    return Some(p3);
                }
            }
            "end" | "p1" | "to" => {
                if let Some(p3) = resolve_end() {
                    return Some(p3);
                }
            }
            "center" | "centre" => {
                if let Some(p3) = resolve_curve_point_field(
                    raw_inspect,
                    c,
                    &["center_at", "center", "centre", "center_point"],
                    plane,
                )
                .or_else(|| c.get("arc").and_then(|a| a.get("center")).and_then(parse_vec3))
                {
                    return Some(p3);
                }
            }
            "mid" | "midpoint" => {
                if let (Some(a), Some(b)) = (resolve_start(), resolve_end()) {
                    return Some([
                        0.5 * (a[0] + b[0]),
                        0.5 * (a[1] + b[1]),
                        0.5 * (a[2] + b[2]),
                    ]);
                }
            }
            _ => {
                if let Some(p3) = resolve_curve_point_field(
                    raw_inspect,
                    c,
                    &["point", "center_at", "center", "position", "start_at", "start"],
                    plane,
                ) {
                    return Some(p3);
                }
            }
        }
    }
    None
}

#[derive(Debug, Clone)]
pub(crate) struct SketchCurveInfo {
    id: String,
    pub(crate) is_3d: bool,
    pub(crate) is_straight_line: bool,
    is_linked: bool,
    pub(crate) start: Option<[f64; 3]>,
    pub(crate) end: Option<[f64; 3]>,
    center: Option<[f64; 3]>,
    radius: Option<f64>,
    approx_length: Option<f64>,
}

fn parse_sketch_curve_entry(
    raw_inspect: &Value,
    c: &Value,
    is_wire: bool,
    plane: Option<&SketchPlaneFrame>,
) -> Option<SketchCurveInfo> {
    let id = c
        .get("id")
        .or_else(|| c.get("name"))
        .and_then(|v| v.as_str())?
        .to_string();
    let is_linked = c.get("link").map(|v| !v.is_null()).unwrap_or(false);

    if is_wire {
        let arc = c.get("arc").filter(|v| !v.is_null());
        let control = c.get("control").filter(|v| !v.is_null());
        let pt_count = c.get("points").and_then(|v| v.as_u64()).unwrap_or(0);
        let start = c
            .get("start")
            .and_then(parse_vec3)
            .or_else(|| arc.and_then(|a| a.get("start")).and_then(parse_vec3))
            .or_else(|| {
                control
                    .and_then(|ctrl| ctrl.get("points"))
                    .and_then(|a| a.as_array())
                    .and_then(|a| a.first())
                    .and_then(parse_vec3)
            });
        let end = c
            .get("end")
            .and_then(parse_vec3)
            .or_else(|| arc.and_then(|a| a.get("end")).and_then(parse_vec3))
            .or_else(|| {
                control
                    .and_then(|ctrl| ctrl.get("points"))
                    .and_then(|a| a.as_array())
                    .and_then(|a| a.last())
                    .and_then(parse_vec3)
            });
        let center = arc.and_then(|a| a.get("center")).and_then(parse_vec3);
        let radius = arc.and_then(|a| a.get("radius")).and_then(|v| v.as_f64());
        let is_straight_line = arc.is_none() && control.is_none() && !is_linked && pt_count == 2;
        let approx_length = if let (Some(r), Some(sweep)) = (
            radius,
            arc.and_then(|a| a.get("sweep_deg")).and_then(|v| v.as_f64()),
        ) {
            Some(r * sweep.abs().to_radians())
        } else if let Some(ctrl_pts) = control
            .and_then(|ctrl| ctrl.get("points"))
            .and_then(|a| a.as_array())
        {
            let pts: Vec<[f64; 3]> = ctrl_pts.iter().filter_map(parse_vec3).collect();
            if pts.len() >= 2 {
                Some(estimate_spline3d_length(&pts))
            } else {
                None
            }
        } else if let (Some(a), Some(b)) = (start, end) {
            Some(dist3(a, b))
        } else {
            None
        };

        return Some(SketchCurveInfo {
            id,
            is_3d: true,
            is_straight_line,
            is_linked,
            start,
            end,
            center,
            radius,
            approx_length,
        });
    }

    let ctype = c
        .get("type")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    let start = resolve_curve_point_field(raw_inspect, c, &["start_at", "start", "p0", "from", "start_point"], plane)
        .or_else(|| {
            c.get("points_at")
                .and_then(|a| a.as_array())
                .and_then(|a| a.first())
                .and_then(|v| resolve_2d_or_3d_point(v, plane))
        })
        .or_else(|| {
            c.get("points")
                .and_then(|a| a.as_array())
                .and_then(|a| a.first())
                .and_then(|v| {
                    resolve_2d_or_3d_point(v, plane)
                        .or_else(|| v.as_str().and_then(|pid| lookup_point_in_sketch_points(raw_inspect, pid, plane)))
                })
        });
    let end = resolve_curve_point_field(raw_inspect, c, &["end_at", "end", "p1", "to", "end_point"], plane)
        .or_else(|| {
            c.get("points_at")
                .and_then(|a| a.as_array())
                .and_then(|a| a.last())
                .and_then(|v| resolve_2d_or_3d_point(v, plane))
        })
        .or_else(|| {
            c.get("points")
                .and_then(|a| a.as_array())
                .and_then(|a| a.last())
                .and_then(|v| {
                    resolve_2d_or_3d_point(v, plane)
                        .or_else(|| v.as_str().and_then(|pid| lookup_point_in_sketch_points(raw_inspect, pid, plane)))
                })
        });
    let center = resolve_curve_point_field(raw_inspect, c, &["center_at", "center", "centre", "center_point"], plane);
    let radius = c.get("radius").and_then(|v| v.as_f64());

    let is_straight_line = if !ctype.is_empty() {
        ctype == "line"
    } else {
        center.is_none() && radius.is_none() && start.is_some() && end.is_some()
    };

    let approx_length = match ctype.as_str() {
        "line" => match (start, end) {
            (Some(a), Some(b)) => Some(dist3(a, b)),
            _ => None,
        },
        "circle" => radius.map(|r| std::f64::consts::TAU * r),
        "spline" => {
            let pts: Vec<[f64; 3]> = if let Some(arr) = c.get("points_at").and_then(|a| a.as_array()) {
                arr.iter().filter_map(|v| resolve_2d_or_3d_point(v, plane)).collect()
            } else if let Some(arr) = c.get("points").and_then(|a| a.as_array()) {
                arr.iter()
                    .filter_map(|v| {
                        resolve_2d_or_3d_point(v, plane)
                            .or_else(|| v.as_str().and_then(|pid| lookup_point_in_sketch_points(raw_inspect, pid, plane)))
                    })
                    .collect()
            } else {
                Vec::new()
            };
            if pts.len() >= 2 {
                Some(estimate_spline3d_length(&pts))
            } else {
                None
            }
        }
        _ => match (start, end) {
            (Some(a), Some(b)) => Some(dist3(a, b)),
            _ => None,
        },
    };

    Some(SketchCurveInfo {
        id,
        is_3d: false,
        is_straight_line,
        is_linked,
        start,
        end,
        center,
        radius,
        approx_length,
    })
}

fn collect_sketch_curve_map(
    raw_inspect: &Value,
    plane: Option<&SketchPlaneFrame>,
) -> HashMap<String, SketchCurveInfo> {
    let mut map = HashMap::new();
    for (container_key, is_wire) in [("curves", false), ("wires", true)] {
        if let Some(arr) = raw_inspect.get(container_key).and_then(|v| v.as_array()) {
            for c in arr {
                if let Some(info) = parse_sketch_curve_entry(raw_inspect, c, is_wire, plane) {
                    map.insert(info.id.clone(), info);
                }
            }
        }
    }
    map
}

pub(crate) fn lookup_sketch_curve_info(
    raw_inspect: &Value,
    curve_id: &str,
    plane: Option<&SketchPlaneFrame>,
) -> Option<SketchCurveInfo> {
    for (is_wire, c) in find_matching_sketch_curves(raw_inspect, curve_id) {
        if let Some(info) = parse_sketch_curve_entry(raw_inspect, c, is_wire, plane) {
            return Some(info);
        }
    }
    None
}

// ============================================================================
// 원클릭 3D 스플라인 경유점 해석기 (꼭짓점·홀·면·모서리·스케치 점/곡선)
// ============================================================================

#[derive(Debug, Clone)]
pub(crate) struct ResolvedWaypoint {
    pub(crate) point: [f64; 3],
    pub(crate) normal: Option<[f64; 3]>,
    /// 직선 모서리/꼭짓점을 공유하는 인접 평면들의 외향 법선 목록 (보통 1~3개)
    pub(crate) adjacent_normals: Vec<[f64; 3]>,
    /// 직선 모서리/스케치 선 자체의 단위 접선 방향 (`along_edge` 모드용)
    pub(crate) edge_tangent: Option<[f64; 3]>,
    /// true면 솔리드 바디의 정확한 외향 법선, false면 ±양방향 축(이웃 점 방향으로 자동 정렬)
    pub(crate) normal_is_outward: bool,
    /// true면 중간 평면 클릭 시 케이블 반지름(OD/2 + 0.5mm)만큼 자동 띄우기 대상
    pub(crate) is_planar_face: bool,
    /// 원본 솔리드 바디 이름 (원통 홀 클릭 시 인접 평면 장착면 자동 탐색용)
    pub(crate) body_name: Option<String>,
    pub(crate) label: String,
}

fn find_adjacent_planar_normals(
    body_name: &str,
    pt: [f64; 3],
    edge_tangent: Option<[f64; 3]>,
    ctx: &mut ResolveContext,
) -> Vec<[f64; 3]> {
    let faces = ctx.get_body_faces(body_name);
    let mut hits: Vec<(f64, [f64; 3])> = Vec::new();

    for f in faces {
        if f.is_cylindrical {
            continue;
        }
        let n = match f.normal {
            Some(nv) => nv,
            None => continue,
        };
        if let Some(et) = edge_tangent {
            if vec_dot(n, et).abs() > 0.15 {
                continue;
            }
        }
        let fp = match f.point.or(f.centroid) {
            Some(p) => p,
            None => continue,
        };
        let plane_dist = vec_dot(vec_sub(pt, fp), n).abs();
        if plane_dist <= 0.6 {
            let center_dist = f.centroid.map(|c| dist3(pt, c)).unwrap_or(plane_dist);
            let score = plane_dist * 100.0 + center_dist;
            hits.push((score, n));
        }
    }

    hits.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let mut unique: Vec<[f64; 3]> = Vec::new();
    for (_, n) in hits {
        let dup = unique.iter().any(|&ex| vec_dot(ex, n) > 0.98);
        if !dup {
            unique.push(n);
            if unique.len() >= 3 {
                break;
            }
        }
    }
    unique
}

fn find_coplanar_outward_normal(
    body_name: &str,
    pt: [f64; 3],
    axis_hint: Option<[f64; 3]>,
    ctx: &mut ResolveContext,
) -> Option<[f64; 3]> {
    let faces = ctx.get_body_faces(body_name);
    let mut best: Option<(f64, [f64; 3])> = None;
    for f in faces {
        if f.is_cylindrical {
            continue;
        }
        let n = match f.normal {
            Some(nv) => nv,
            None => continue,
        };
        if let Some(ah) = axis_hint {
            if vec_dot(n, ah).abs() < 0.95 {
                continue;
            }
        }
        let fp = match f.point.or(f.centroid) {
            Some(p) => p,
            None => continue,
        };
        let plane_dist = vec_dot(vec_sub(pt, fp), n).abs();
        if plane_dist <= 0.5 {
            let center_dist = f.centroid.map(|c| dist3(pt, c)).unwrap_or(plane_dist);
            let score = plane_dist * 100.0 + center_dist;
            if best.map(|(bs, _)| score < bs).unwrap_or(true) {
                best = Some((score, n));
            }
        }
    }
    best.map(|(_, n)| n)
}

pub(crate) fn resolve_waypoint(
    raw_item: &Value,
    idx: usize,
    face_pick_mode: &str,
    edge_snap_mode: &str,
    ctx: &mut ResolveContext,
) -> Option<ResolvedWaypoint> {
    let fallback_pt = raw_item
        .get("point")
        .or_else(|| raw_item.get("position"))
        .and_then(parse_vec3);
    let item_body = raw_item
        .get("body")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .map(|s| s.to_string());
    let sel_type = raw_item
        .get("type")
        .and_then(|t| t.as_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    // 1) 바디 꼭짓점 / 스냅점 (`Sel::Vertex`) — `point`에 이미 정확한 월드 좌표가 담겨 있음
    if sel_type == "vertex" {
        let pt = fallback_pt.or_else(|| {
            run_cmd("inspect.measure", json!({ "items": [raw_item] }))
                .ok()
                .and_then(|res| extract_vec3_any(&res, &["position", "point"], 0))
        })?;
        let adjacent_normals = item_body
            .as_deref()
            .map(|b| find_adjacent_planar_normals(b, pt, None, ctx))
            .unwrap_or_default();
        let normal_is_outward = !adjacent_normals.is_empty();
        let primary_normal = adjacent_normals.first().copied();
        return Some(ResolvedWaypoint {
            point: pt,
            normal: primary_normal,
            adjacent_normals,
            edge_tangent: None,
            normal_is_outward,
            is_planar_face: false,
            body_name: item_body,
            label: format!("WP{}(꼭짓점)", idx + 1),
        });
    }

    // 2) 스케치 점 / 외부 스케치 점 / 구성 점
    if sel_type.contains("point") {
        let raw_point_id = raw_item
            .get("id")
            .or_else(|| raw_item.get("point_id"))
            .or_else(|| raw_item.get("entity"))
            .or_else(|| raw_item.get("point").filter(|v| v.is_string() || v.is_number()))
            .map(value_to_label);
        let prefix_sketch = raw_point_id
            .as_deref()
            .and_then(|pid| split_qualified_point_id(pid).0)
            .map(|id| json!(id));

        let sketch_ref = raw_item
            .get("sketch")
            .or_else(|| raw_item.get("sketch_id"))
            .or_else(|| raw_item.get("sketch_name"))
            .cloned()
            .or(prefix_sketch);

        let sk_data = sketch_ref.as_ref().and_then(|sr| ctx.get_sketch_data(sr));
        let sk_plane = sk_data.as_ref().and_then(|d| d.plane.as_ref());

        // 캐시된 sketch.inspect로 먼저 조회 (호스트 호출 절약) -> placed_sketch_point나 미매칭 시 inspect.measure로 조회
        let mut pt = if sel_type == "placed_sketch_point" {
            None
        } else {
            raw_point_id.as_deref().and_then(|pid| {
                let raw_sk = sk_data.as_ref()?.raw_inspect.as_ref()?;
                lookup_sketch_point_world_3d(raw_sk, pid, sk_plane)
            })
        };

        let mut measure_res: Option<Value> = None;
        if pt.is_none() {
            measure_res = run_cmd("inspect.measure", json!({ "items": [raw_item] })).ok();
            pt = measure_res
                .as_ref()
                .and_then(|res| {
                    extract_vec3_any(
                        res,
                        &["position", "point", "pos", "center", "center_mm", "origin", "vertex", "coords"],
                        0,
                    )
                    .or_else(|| extract_bbox_midpoint(res))
                })
                .or(fallback_pt);
        }

        let pt = pt?;
        let normal = sk_plane
            .map(|pf| pf.normal)
            .or_else(|| measure_res.as_ref().and_then(extract_plane_normal_any));

        return Some(ResolvedWaypoint {
            point: pt,
            normal,
            adjacent_normals: Vec::new(),
            edge_tangent: None,
            normal_is_outward: false,
            is_planar_face: false,
            body_name: item_body,
            label: format!("WP{}(점)", idx + 1),
        });
    }

    // 3) 면 (평면 면 또는 원통/원뿔 홀 면)
    if sel_type == "face" {
        let matched_face: Option<BodyFaceInfo> = item_body.as_deref().and_then(|bname| {
            let faces = ctx.get_body_faces(bname);
            let idx_req = raw_item.get("index").and_then(|v| v.as_u64());
            let name_req = raw_item
                .get("name")
                .or_else(|| raw_item.get("face"))
                .and_then(|v| v.as_str());
            if let Some(target_idx) = idx_req {
                if let Some(f) = faces.iter().find(|f| f.index == Some(target_idx)) {
                    return Some(f.clone());
                }
            }
            if let Some(target_name) = name_req {
                if let Some(f) = faces.iter().find(|f| f.name.as_deref() == Some(target_name)) {
                    return Some(f.clone());
                }
            }
            if let Some(cp) = fallback_pt {
                let mut best: Option<(f64, &BodyFaceInfo)> = None;
                for f in faces {
                    if let Some(fc) = f.centroid.or(f.point) {
                        let d = dist3(cp, fc);
                        if best.map(|(bd, _)| d < bd).unwrap_or(true) {
                            best = Some((d, f));
                        }
                    }
                }
                return best.map(|(_, f)| f.clone());
            }
            None
        });

        if let Some(mf) = matched_face {
            if mf.is_cylindrical {
                // 원통/원뿔 홀 면: 분할된 반원통 메쉬 중심(centroid) 대신 inspect.measure의 정확한 축 중심(center) 우선 사용
                let measure_res = run_cmd("inspect.measure", json!({ "items": [raw_item] })).ok();
                let measure_center = measure_res
                    .as_ref()
                    .and_then(|r| extract_vec3_any(r, &["center", "center_mm", "centre"], 0));
                let cyl_axis = mf
                    .cyl_axis
                    .or_else(|| measure_res.as_ref().and_then(extract_plane_normal_any));
                let projected_center = match (mf.cyl_origin, cyl_axis, mf.centroid.or(fallback_pt)) {
                    (Some(orig), Some(ax), Some(ref_pt)) => Some(project_point_onto_line(ref_pt, orig, ax)),
                    _ => None,
                };
                let cyl_center = measure_center
                    .or(projected_center)
                    .or(mf.cyl_origin)
                    .or(mf.centroid)
                    .or(fallback_pt)?;
                return Some(ResolvedWaypoint {
                    point: cyl_center,
                    normal: cyl_axis,
                    adjacent_normals: Vec::new(),
                    edge_tangent: None,
                    normal_is_outward: false,
                    is_planar_face: false,
                    body_name: item_body,
                    label: format!("WP{}(원통홀)", idx + 1),
                });
            } else {
                let need_measure = mf.normal.is_none() || (mf.centroid.is_none() && mf.point.is_none());
                let measure_res = if need_measure {
                    run_cmd("inspect.measure", json!({ "items": [raw_item] })).ok()
                } else {
                    None
                };
                let face_center = mf
                    .centroid
                    .or(mf.point)
                    .or_else(|| measure_res.as_ref().and_then(extract_bbox_midpoint));
                let pt = if face_pick_mode == "click" {
                    fallback_pt.or(face_center)?
                } else {
                    face_center.or(fallback_pt)?
                };
                let normal = mf
                    .normal
                    .or_else(|| measure_res.as_ref().and_then(extract_plane_normal_any));
                return Some(ResolvedWaypoint {
                    point: pt,
                    normal,
                    adjacent_normals: normal.into_iter().collect(),
                    edge_tangent: None,
                    normal_is_outward: true,
                    is_planar_face: true,
                    body_name: item_body,
                    label: format!("WP{}(평면)", idx + 1),
                });
            }
        }

        // model.faces 미매칭 시 inspect.measure 폴백
        let measure_res = run_cmd("inspect.measure", json!({ "items": [raw_item] })).ok();
        let pt = if face_pick_mode == "click" {
            fallback_pt.or_else(|| {
                measure_res.as_ref().and_then(|r| {
                    extract_vec3_any(r, &["centroid", "center", "center_mm", "point"], 0)
                        .or_else(|| extract_bbox_midpoint(r))
                })
            })?
        } else {
            measure_res
                .as_ref()
                .and_then(|r| {
                    extract_vec3_any(r, &["centroid", "center", "center_mm", "point"], 0)
                        .or_else(|| extract_bbox_midpoint(r))
                })
                .or(fallback_pt)?
        };
        let normal = measure_res.as_ref().and_then(extract_plane_normal_any);
        return Some(ResolvedWaypoint {
            point: pt,
            normal,
            adjacent_normals: normal.into_iter().collect(),
            edge_tangent: None,
            normal_is_outward: true,
            is_planar_face: true,
            body_name: item_body,
            label: format!("WP{}(면)", idx + 1),
        });
    }

    // 4) 모서리(원형 홀 림 또는 직선 모서리) & 스케치 곡선(원/호/선분/스플라인)
    let is_sketch_curve = sel_type.contains("sketch_curve") || raw_item.get("sketch").is_some();
    let measure_res = run_cmd("inspect.measure", json!({ "items": [raw_item] })).ok();

    let sk_curve_data: Option<(Option<SketchPlaneFrame>, Option<SketchCurveInfo>)> = if is_sketch_curve {
        let sk_data = raw_item
            .get("sketch")
            .or_else(|| raw_item.get("sketch_id"))
            .and_then(|sr| ctx.get_sketch_data(sr));
        let cid = raw_item
            .get("id")
            .or_else(|| raw_item.get("curve"))
            .or_else(|| raw_item.get("entity"))
            .and_then(|v| v.as_str());
        match (sk_data, cid) {
            (Some(d), Some(c)) => {
                let info = d
                    .raw_inspect
                    .as_ref()
                    .and_then(|raw_sk| lookup_sketch_curve_info(raw_sk, c, d.plane.as_ref()));
                Some((d.plane, info))
            }
            (Some(d), None) => Some((d.plane, None)),
            _ => None,
        }
    } else {
        None
    };

    let sk_plane_normal = sk_curve_data.as_ref().and_then(|(p, _)| p.as_ref().map(|pf| pf.normal));
    let sk_curve_info = sk_curve_data.as_ref().and_then(|(_, info)| info.as_ref());

    let circle_center = measure_res
        .as_ref()
        .and_then(|r| {
            extract_vec3_any(
                r,
                &["center", "center_mm", "centre", "centre_mm", "circle_center", "arc_center", "axis_origin"],
                0,
            )
        })
        .or_else(|| sk_curve_info.and_then(|ci| ci.center));
    let has_circle_dim = measure_res
        .as_ref()
        .map(|r| {
            let check = |obj: &Value| {
                obj.get("radius").is_some()
                    || obj.get("radius_mm").is_some()
                    || obj.get("diameter").is_some()
                    || obj.get("diameter_mm").is_some()
            };
            check(r)
                || r.get("items")
                    .and_then(|a| a.as_array())
                    .and_then(|a| a.first())
                    .map(check)
                    .unwrap_or(false)
        })
        .unwrap_or(false)
        || sk_curve_info.and_then(|ci| ci.radius).is_some();

    if circle_center.is_some() || has_circle_dim {
        let pt = circle_center
            .or_else(|| measure_res.as_ref().and_then(extract_bbox_midpoint))
            .or(fallback_pt)?;
        let axis_hint = sk_plane_normal.or_else(|| measure_res.as_ref().and_then(extract_plane_normal_any));

        // 원형 홀 모서리가 속한 바디의 동일 평면 외향 법선 탐색
        let outward_n = item_body
            .as_deref()
            .and_then(|b| find_coplanar_outward_normal(b, pt, axis_hint, ctx));
        let (normal, is_outward) = match outward_n {
            Some(on) => (Some(on), true),
            None => (axis_hint, false),
        };
        return Some(ResolvedWaypoint {
            point: pt,
            normal,
            adjacent_normals: normal.into_iter().collect(),
            edge_tangent: None,
            normal_is_outward: is_outward,
            is_planar_face: false,
            body_name: item_body,
            label: format!("WP{}(홀중심)", idx + 1),
        });
    }

    // 직선 모서리 / 스케치 선분: model.edges + sketch.inspect + inspect.measure에서 양 끝점 및 중점 조회
    let body_edge_match: Option<BodyEdgeInfo> = if !is_sketch_curve {
        item_body.as_deref().and_then(|bname| {
            let idx_req = raw_item.get("index").and_then(|v| v.as_u64()).map(|u| u as usize);
            let edges = ctx.get_body_edges(bname);
            find_body_edge(edges, idx_req, fallback_pt).cloned()
        })
    } else {
        None
    };

    let body_edge_ep = body_edge_match
        .as_ref()
        .and_then(|e| match (e.start, e.end) {
            (Some(a), Some(b)) if dist3(a, b) > 1e-6 => Some((a, b)),
            _ => None,
        });
    let sketch_curve_ep = sk_curve_info.and_then(|ci| match (ci.start, ci.end) {
        (Some(a), Some(b)) if dist3(a, b) > 1e-6 => Some((a, b)),
        _ => None,
    });

    let line_endpoints = body_edge_ep
        .or(sketch_curve_ep)
        .or_else(|| {
            measure_res
                .as_ref()
                .and_then(|r| extract_line_endpoints(r, 0).or_else(|| infer_line_endpoints_from_1d_bbox(r)))
        });
    let body_edge_mid = body_edge_match.as_ref().map(|e| e.mid);

    let (pt, wp_label) = match edge_snap_mode {
        "nearest_end" => {
            if let Some((p0, p1)) = line_endpoints {
                let (snapped, end_idx) = if let Some(cp) = fallback_pt {
                    if dist3(cp, p0) <= dist3(cp, p1) {
                        (p0, 0)
                    } else {
                        (p1, 1)
                    }
                } else {
                    (p0, 0)
                };
                (snapped, format!("WP{}(꼭짓점{})", idx + 1, end_idx))
            } else {
                let p = fallback_pt
                    .or(body_edge_mid)
                    .or_else(|| measure_res.as_ref().and_then(extract_bbox_midpoint))
                    .or_else(|| {
                        measure_res.as_ref().and_then(|r| {
                            extract_vec3_any(r, &["mid", "midpoint", "centroid", "point", "start"], 0)
                        })
                    })?;
                (p, format!("WP{}(모서리)", idx + 1))
            }
        }
        "midpoint" => {
            if let Some(m) = body_edge_mid {
                (m, format!("WP{}(중점)", idx + 1))
            } else if let Some((p0, p1)) = line_endpoints {
                (
                    [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2])],
                    format!("WP{}(중점)", idx + 1),
                )
            } else {
                let p = measure_res
                    .as_ref()
                    .and_then(extract_bbox_midpoint)
                    .or(fallback_pt)?;
                (p, format!("WP{}(중점)", idx + 1))
            }
        }
        _ => {
            let p = fallback_pt
                .or(body_edge_mid)
                .or_else(|| {
                    line_endpoints.map(|(p0, p1)| [0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2])])
                })
                .or_else(|| measure_res.as_ref().and_then(extract_bbox_midpoint))
                .or_else(|| {
                    measure_res.as_ref().and_then(|r| {
                        extract_vec3_any(r, &["mid", "midpoint", "centroid", "point", "start"], 0)
                    })
                })?;
            (p, format!("WP{}(모서리)", idx + 1))
        }
    };

    let edge_tangent = line_endpoints
        .and_then(|(p0, p1)| vec_norm(vec_sub(p1, p0)))
        .or_else(|| measure_res.as_ref().and_then(extract_edge_tangent));

    // 1) 솔리드 바디 모서리면 인접 평면 외향 법선(보통 2개)을 자동 수집
    let mut adjacent_normals: Vec<[f64; 3]> = item_body
        .as_deref()
        .map(|b| find_adjacent_planar_normals(b, pt, edge_tangent, ctx))
        .unwrap_or_default();

    // 2) 스케치 선분이면 소속 스케치 평면 법선을 보조 후보로 사용
    let mut normal_is_outward = !adjacent_normals.is_empty();
    if adjacent_normals.is_empty() && is_sketch_curve {
        if let Some(sk_n) = sk_plane_normal {
            adjacent_normals.push(sk_n);
            normal_is_outward = false;
        }
    }

    let primary_normal = adjacent_normals
        .first()
        .copied()
        .or_else(|| measure_res.as_ref().and_then(extract_plane_normal_any));

    Some(ResolvedWaypoint {
        point: pt,
        normal: primary_normal,
        adjacent_normals,
        edge_tangent,
        normal_is_outward,
        is_planar_face: false,
        body_name: item_body,
        label: wp_label,
    })
}

// ============================================================================
// 공통 규격·파이프·칼라 생성 함수
// ============================================================================

pub(crate) enum PipePath<'a> {
    Sketch {
        sketch: &'a Value,
        curves: &'a [String],
    },
    BodyEdges {
        body: &'a str,
        edge_points: &'a [[f64; 3]],
    },
}

#[allow(dead_code)]
fn resolve_bundle_spec(
    sizing_mode: &str,
    wire_spec: &str,
    wire_count: u32,
    custom_od_mm: f64,
) -> Result<(String, f64), PluginError> {
    if sizing_mode == "custom" {
        if !custom_od_mm.is_finite() || custom_od_mm < 0.5 {
            return Err(invalid_input("custom_od_mm", "외경은 0.5 mm 이상이어야 합니다."));
        }
        Ok((format!("OD{:.1}", custom_od_mm), custom_od_mm))
    } else {
        let spec = find_wire_resolved(wire_spec).ok_or_else(|| {
            invalid_input("wire_spec", format!("알 수 없는 전선 규격: {wire_spec}"))
        })?;
        let count = wire_count.max(1);
        Ok((
            format!("{}x{}", spec.label, count),
            calc_bundle_od(spec.od_mm, count),
        ))
    }
}

/// 접선 벡터 `t`에 수직인 직교 평면 기저 `(x_dir, y_dir)`를 계산합니다 (데이텀 평면 미생성용).
pub(crate) fn ortho_frame_from_tangent(t: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let tn = vec_norm(t).unwrap_or([1.0, 0.0, 0.0]);
    let ref_v = if tn[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = vec_norm(vec_cross(tn, ref_v)).unwrap_or([0.0, 1.0, 0.0]);
    let v = vec_norm(vec_cross(tn, u)).unwrap_or([0.0, 0.0, 1.0]);
    (u, v)
}

/// v1.2.4: `construct.plane.along_path`(데이텀/구성 평면)을 생성하지 않고,
/// Bishop 프레임 `(origin, x_dir, y_dir)` 위 직접 동심원 스케치 + 대칭 돌출로 중공 클램프/타이/그로밋 칼라를 생성합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn attach_collar_on_frame_tracked(
    origin: [f64; 3],
    x_dir: [f64; 3],
    y_dir: [f64; 3],
    inner_od: f64,
    width: f64,
    thickness: f64,
    label: &str,
) -> Result<(String, Vec<u64>, Vec<Value>), PluginError> {
    attach_collar_on_frame_tracked_ex(origin, x_dir, y_dir, inner_od, width, thickness, label, 0.1, 0.5)
}

/// 반경 여유(`radial_gap`)와 최소 두께(`min_thickness`)를 직접 제어하는 칼라 생성 함수 (박막 스팟 테이프용).
#[allow(clippy::too_many_arguments)]
pub(crate) fn attach_collar_on_frame_tracked_ex(
    origin: [f64; 3],
    x_dir: [f64; 3],
    y_dir: [f64; 3],
    inner_od: f64,
    width: f64,
    thickness: f64,
    label: &str,
    radial_gap: f64,
    min_thickness: f64,
) -> Result<(String, Vec<u64>, Vec<Value>), PluginError> {
    let collar_sk_name = format!("{label}_Sk");
    let collar_body = format!("{label}_Collar");
    let mut created_features: Vec<u64> = Vec::new();
    let mut created_sketches: Vec<Value> = Vec::new();

    let inner_r = inner_od * 0.5 + radial_gap.max(0.0);
    let outer_r = inner_r + thickness.max(min_thickness.max(0.08));
    let mid_r = 0.5 * (inner_r + outer_r);

    let sk_res = run_cmd(
        "sketch.create",
        json!({
            "plane": {
                "origin": origin,
                "x_dir": x_dir,
                "y_dir": y_dir
            },
            "name": collar_sk_name
        }),
    )?;
    let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(collar_sk_name));

    let draw_result = (|| -> Result<(), PluginError> {
        run_cmd(
            "sketch.circle.center",
            json!({ "center": [0.0, 0.0], "radius": outer_r }),
        )?;
        run_cmd(
            "sketch.circle.center",
            json!({ "center": [0.0, 0.0], "radius": inner_r }),
        )?;
        Ok(())
    })();
    let finish_res = run_cmd("sketch.finish", json!({}));
    draw_result?;
    let fin_val = finish_res?;
    if sk_ref.is_string() {
        if let Some(fin_id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
            sk_ref = fin_id;
        }
    }
    if let Some(sk_id) = sk_ref.as_u64() {
        created_features.push(sk_id);
    }
    created_sketches.push(sk_ref.clone());

    let ext_res = run_cmd(
        "solid.extrude",
        json!({
            "sketch": sk_ref,
            "profiles": [{ "point": [mid_r, 0.0] }],
            "exact_regions": true,
            "distance": mm_expr(width.max(1.0)),
            "direction": "symmetric",
            "operation": "new",
            "body_name": collar_body,
            "name": format!("{label}_Collar")
        }),
    )?;
    if let Some(fid) = ext_res.get("feature").and_then(|v| v.as_u64()) {
        created_features.push(fid);
    }
    let actual_collar = ext_res
        .get("created_bodies")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|v| v.as_str())
        .unwrap_or(&collar_body)
        .to_string();

    Ok((actual_collar, created_features, created_sketches))
}

#[cfg_attr(not(test), allow(dead_code))]
pub(crate) fn attach_collar_on_frame(
    origin: [f64; 3],
    x_dir: [f64; 3],
    y_dir: [f64; 3],
    inner_od: f64,
    width: f64,
    thickness: f64,
    label: &str,
) -> Result<String, PluginError> {
    let (body, _, _) = attach_collar_on_frame_tracked(origin, x_dir, y_dir, inner_od, width, thickness, label)?;
    Ok(body)
}

fn clamp_pitch_count(seg_count: usize) -> usize {
    // 기본 피치 기반 분배: 세그먼트가 많으면 최대 8개, 단일 스플라인이면 5개 (시작/끝 + 중간 3개)
    seg_count.max(5).min(8)
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_pipe_and_clamps_tracked(
    pipe_path: PipePath<'_>,
    req_body: &str,
    bundle_od: f64,
    harness_style: &str,
    tube_wall_mm: f64,
    add_clamps: bool,
    clamp_mode: &str,
    clamp_width_mm: f64,
    clamp_thickness_mm: f64,
) -> Result<(String, bool, Vec<String>, Vec<u64>, Vec<Value>), PluginError> {
    build_pipe_and_clamps_with_centerline_tracked(
        pipe_path,
        None,
        req_body,
        bundle_od,
        harness_style,
        tube_wall_mm,
        add_clamps,
        clamp_mode,
        clamp_width_mm,
        clamp_thickness_mm,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_pipe_and_clamps_with_centerline_tracked(
    pipe_path: PipePath<'_>,
    centerline: Option<(&[[f64; 3]], &str)>,
    req_body: &str,
    bundle_od: f64,
    harness_style: &str,
    tube_wall_mm: f64,
    add_clamps: bool,
    clamp_mode: &str,
    clamp_width_mm: f64,
    clamp_thickness_mm: f64,
) -> Result<(String, bool, Vec<String>, Vec<u64>, Vec<Value>), PluginError> {
    let mut created_features: Vec<u64> = Vec::new();
    let mut created_sketches: Vec<Value> = Vec::new();

    let make_pipe_args = |wall_opt: Option<f64>| -> Value {
        let mut obj = match pipe_path {
            PipePath::Sketch { sketch, curves } => json!({
                "path_sketch": sketch,
                "path": curves,
                "diameter": mm_expr(bundle_od),
                "operation": "new",
                "name": format!("{req_body} Pipe"),
                "body_name": req_body
            }),
            PipePath::BodyEdges { body, edge_points } => {
                let pts: Vec<Value> = edge_points.iter().map(|p| json!([p[0], p[1], p[2]])).collect();
                json!({
                    "path_body": body,
                    "path_edges": pts,
                    "diameter": mm_expr(bundle_od),
                    "operation": "new",
                    "name": format!("{req_body} Pipe"),
                    "body_name": req_body
                })
            }
        };
        if let Some(w) = wall_opt {
            if let Some(map) = obj.as_object_mut() {
                map.insert("wall".to_string(), json!(mm_expr(w)));
            }
        }
        obj
    };

    let want_tube = harness_style == "tube";
    let wall_clamped = tube_wall_mm.max(0.2);
    let can_hollow = want_tube && (bundle_od - 2.0 * wall_clamped > 0.3);

    if want_tube && !can_hollow {
        log_msg(
            Level::Warn,
            &format!(
                "[Harness] 튜브 두께({wall_clamped:.2}mm)가 외경({bundle_od:.2}mm) 대비 너무 두꺼워 솔리드로 생성합니다."
            ),
        );
    }

    let (pipe_out, hollowed) = if can_hollow {
        match run_cmd("solid.pipe", make_pipe_args(Some(wall_clamped))) {
            Ok(out) => (out, true),
            Err(e) => {
                log_msg(
                    Level::Warn,
                    &format!("[Harness] 중공 튜브(wall={wall_clamped:.2}mm) 생성 실패({e:?}), 솔리드로 폴백합니다."),
                );
                (run_cmd("solid.pipe", make_pipe_args(None))?, false)
            }
        }
    } else {
        (run_cmd("solid.pipe", make_pipe_args(None))?, false)
    };

    if let Some(fid) = pipe_out.get("feature").and_then(|v| v.as_u64()) {
        created_features.push(fid);
    }

    let actual_body = pipe_out
        .get("created_bodies")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .and_then(|v| v.as_str())
        .unwrap_or(req_body)
        .to_string();

    let mut clamps_created: Vec<String> = Vec::new();
    if add_clamps {
        // v1.2.4: 데이텀 평면(`construct.plane.along_path`) 없이 중심선 Bishop 프레임 위 직접 칼라 생성
        let seg_count_hint = match pipe_path {
            PipePath::Sketch { curves, .. } => curves.len(),
            PipePath::BodyEdges { edge_points, .. } => edge_points.len(),
        };
        let frac_spots: Vec<(f64, String)> = if clamp_mode == "pitch" {
            let count = clamp_pitch_count(seg_count_hint);
            (0..count)
                .map(|i| {
                    let frac = if count <= 1 {
                        0.5
                    } else {
                        0.06 + 0.88 * (i as f64) / ((count - 1) as f64)
                    };
                    (frac, format!("Tie{}", i + 1))
                })
                .collect()
        } else {
            let mut v = vec![(0.05_f64, "Start".to_string()), (0.95_f64, "End".to_string())];
            if clamp_mode == "ends_and_mid" {
                v.push((0.5_f64, "Mid".to_string()));
            }
            v
        };

        let frame_spots: Vec<([f64; 3], [f64; 3], [f64; 3], String)> =
            if let Some((cpts, ckind)) = centerline.filter(|(pts, _)| pts.len() >= 2) {
                let (samples, cum_s) = sample_centerline_for_kind(cpts, ckind);
                let frames = compute_bishop_frames(&samples);
                let total = cum_s.last().copied().unwrap_or(0.0);
                frac_spots
                    .iter()
                    .map(|(frac, suffix)| {
                        let (origin, _t, u, v) = eval_curve_frame(&samples, &cum_s, &frames, total * frac);
                        (origin, u, v, suffix.clone())
                    })
                    .collect()
            } else {
                match pipe_path {
                    PipePath::BodyEdges { edge_points, .. } if !edge_points.is_empty() => {
                        let n_e = edge_points.len();
                        frac_spots
                            .iter()
                            .map(|(frac, suffix)| {
                                let idx = (((*frac) * (n_e as f64)).floor() as usize).min(n_e - 1);
                                let origin = edge_points[idx];
                                let tan = if n_e >= 2 {
                                    let other = if idx + 1 < n_e { edge_points[idx + 1] } else { edge_points[idx - 1] };
                                    if idx + 1 < n_e { vec_sub(other, origin) } else { vec_sub(origin, other) }
                                } else {
                                    [1.0, 0.0, 0.0]
                                };
                                let (u, v) = ortho_frame_from_tangent(tan);
                                (origin, u, v, suffix.clone())
                            })
                            .collect()
                    }
                    PipePath::Sketch { sketch, curves } if !curves.is_empty() => {
                        let mut ctx = ResolveContext::default();
                        let cinfo = ctx
                            .get_sketch_data(sketch)
                            .and_then(|d| d.raw_inspect.as_ref().map(|r| collect_sketch_curve_map(r, d.plane.as_ref())))
                            .unwrap_or_default();
                        let poly = chain_sketch_curves_with_arcs(curves, &cinfo);
                        if poly.len() >= 2 {
                            let (samples, cum_s) = sample_centerline_for_kind(&poly, "polyline_fillet");
                            let frames = compute_bishop_frames(&samples);
                            let total = cum_s.last().copied().unwrap_or(0.0);
                            frac_spots
                                .iter()
                                .map(|(frac, suffix)| {
                                    let (origin, _t, u, v) = eval_curve_frame(&samples, &cum_s, &frames, total * frac);
                                    (origin, u, v, suffix.clone())
                                })
                                .collect()
                        } else {
                            Vec::new()
                        }
                    }
                    _ => Vec::new(),
                }
            };

        for (origin, u, v, suffix) in frame_spots {
            match attach_collar_on_frame_tracked(
                origin,
                u,
                v,
                bundle_od,
                clamp_width_mm,
                clamp_thickness_mm,
                &format!("{actual_body}_{suffix}"),
            ) {
                Ok((b, cf, cs)) => {
                    clamps_created.push(b);
                    created_features.extend(cf);
                    created_sketches.extend(cs);
                }
                Err(e) => log_msg(
                    Level::Warn,
                    &format!("[Harness] 칼라 배치({suffix}) 건너뜀: {e:?}"),
                ),
            }
        }
    }

    Ok((actual_body, hollowed, clamps_created, created_features, created_sketches))
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_pipe_and_clamps(
    pipe_path: PipePath<'_>,
    req_body: &str,
    bundle_od: f64,
    harness_style: &str,
    tube_wall_mm: f64,
    add_clamps: bool,
    clamp_mode: &str,
    clamp_width_mm: f64,
    clamp_thickness_mm: f64,
) -> Result<(String, bool, Vec<String>), PluginError> {
    let (body, hollowed, clamps, _, _) = build_pipe_and_clamps_tracked(
        pipe_path,
        req_body,
        bundle_od,
        harness_style,
        tube_wall_mm,
        add_clamps,
        clamp_mode,
        clamp_width_mm,
        clamp_thickness_mm,
    )?;
    Ok((body, hollowed, clamps))
}

// ============================================================================
// 엔트리 1: 원클릭 3D 스플라인 배선 (auto-spline-harness)
// ============================================================================

/// 3D 통과점 목록에 대해 Catmull-Rom 보간 곡선 길이를 수치 적분으로 추정합니다.
pub(crate) fn estimate_spline3d_length(pts: &[[f64; 3]]) -> f64 {
    let n = pts.len();
    if n < 2 {
        return 0.0;
    }
    if n == 2 {
        return dist3(pts[0], pts[1]);
    }
    let steps = 16usize;
    let mut total = 0.0;
    for i in 0..(n - 1) {
        let p0 = if i == 0 { pts[0] } else { pts[i - 1] };
        let p1 = pts[i];
        let p2 = pts[i + 1];
        let p3 = if i + 2 >= n { pts[n - 1] } else { pts[i + 2] };
        let mut prev = p1;
        for s in 1..=steps {
            let t = (s as f64) / (steps as f64);
            let t2 = t * t;
            let t3 = t2 * t;
            let mut cur = [0.0; 3];
            for k in 0..3 {
                cur[k] = 0.5
                    * ((2.0 * p1[k])
                        + (-p0[k] + p2[k]) * t
                        + (2.0 * p0[k] - 5.0 * p1[k] + 4.0 * p2[k] - p3[k]) * t2
                        + (-p0[k] + 3.0 * p1[k] - 3.0 * p2[k] + p3[k]) * t3);
            }
            total += dist3(prev, cur);
            prev = cur;
        }
    }
    total
}

/// 근접 중복점을 제거하되 시작점과 최종 끝점 좌표는 반드시 보존합니다.
pub(crate) fn dedup_preserve_endpoints(raw_pts: &[[f64; 3]], min_dist: f64) -> Vec<[f64; 3]> {
    if raw_pts.is_empty() {
        return Vec::new();
    }
    let mut out: Vec<[f64; 3]> = Vec::with_capacity(raw_pts.len());
    let last_idx = raw_pts.len() - 1;
    for (i, &pt) in raw_pts.iter().enumerate() {
        if i == 0 {
            out.push(pt);
        } else if i == last_idx {
            // 끝점이 직전 보조점과 너무 가까우면 직전 보조점을 버리고 정확한 최종 끝점을 유지
            while out.len() > 1 && dist3(*out.last().unwrap(), pt) < min_dist {
                out.pop();
            }
            if dist3(*out.last().unwrap(), pt) >= min_dist {
                out.push(pt);
            }
        } else if dist3(*out.last().unwrap(), pt) >= min_dist {
            out.push(pt);
        }
    }
    out
}

fn as_scalar_sketch_ref(v: &Value) -> Option<Value> {
    match v {
        Value::Number(n) if n.is_u64() || n.is_i64() => Some(Value::Number(n.clone())),
        Value::String(s) if !s.trim().is_empty() => Some(Value::String(s.clone())),
        _ => None,
    }
}

pub(crate) fn extract_scalar_sketch_ref(v: &Value) -> Option<Value> {
    let obj = v.as_object()?;
    for key in ["sketch_id", "id", "feature_id", "feature", "sketch", "name"] {
        if let Some(val) = obj.get(key) {
            if let Some(scalar) = as_scalar_sketch_ref(val) {
                return Some(scalar);
            }
            if let Some(sub) = val.as_object() {
                for sub_k in ["id", "sketch_id", "feature_id", "name"] {
                    if let Some(sub_val) = sub.get(sub_k).and_then(as_scalar_sketch_ref) {
                        return Some(sub_val);
                    }
                }
            }
        }
    }
    None
}

pub(crate) fn extract_created_curves_3d(res: &Value) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for arr_key in ["curves", "wires", "created_curves", "entities"] {
        if let Some(arr) = res.get(arr_key).and_then(|v| v.as_array()) {
            for item in arr {
                if let Some(s) = item.as_str() {
                    if !s.is_empty() && !out.contains(&s.to_string()) {
                        out.push(s.to_string());
                    }
                }
            }
        }
    }
    if out.is_empty() {
        if let Some(created_obj) = res.get("created").and_then(|v| v.as_object()) {
            for sub_key in ["curves", "wires", "entities"] {
                if let Some(arr) = created_obj.get(sub_key).and_then(|v| v.as_array()) {
                    for item in arr {
                        if let Some(s) = item.as_str() {
                            if !s.is_empty() && !out.contains(&s.to_string()) {
                                out.push(s.to_string());
                            }
                        }
                    }
                }
            }
        }
    }
    if out.is_empty() {
        for key in ["curve", "wire", "id"] {
            if let Some(s) = res.get(key).and_then(|v| v.as_str()) {
                if !s.is_empty() {
                    out.push(s.to_string());
                    break;
                }
            }
        }
    }
    out
}

fn scan_max_harness_run_id(v: &Value, max_id: &mut u64) {
    match v {
        Value::String(s) => {
            for prefix in [
                "Harness3D_R",
                "Harness_R",
                "Line3D_R",
                "Points3D_R",
                "WH_PreviewPt_R",
                "WH_PreviewMoveTo_R",
                "WH_PreviewMoveFrom_R",
                "_CableTie_R",
                "_Loom_R",
                "_Shrink_R",
                "_Braid_R",
                "_Tape_R",
                "_SpotTape_R",
                "_Grommet_R",
                "_SpiralWrap_R",
                "_MarkerY_R",
                "_MarkerW_R",
            ] {
                let mut rest = s.as_str();
                while let Some(idx) = rest.find(prefix) {
                    let after = &rest[(idx + prefix.len())..];
                    let digits: String = after.chars().take_while(|c| c.is_ascii_digit()).collect();
                    if let Ok(n) = digits.parse::<u64>() {
                        if n > *max_id {
                            *max_id = n;
                        }
                    }
                    rest = after;
                }
            }
        }
        Value::Array(arr) => {
            for item in arr {
                scan_max_harness_run_id(item, max_id);
            }
        }
        Value::Object(map) => {
            for val in map.values() {
                scan_max_harness_run_id(val, max_id);
            }
        }
        _ => {}
    }
}

/// 경량 `document.inspect` 호출로 기존 `Harness3D_R{n}` / `Harness_R{n}` / `Line3D_R{n}` 번호를 스캔합니다.
pub(crate) fn next_harness_run_id() -> u64 {
    let mut max_id = 0u64;
    if let Ok(doc) = run_cmd(
        "document.inspect",
        json!({
            "timeline": "summary",
            "bodies": "names"
        }),
    ) {
        scan_max_harness_run_id(&doc, &mut max_id);
    }
    max_id + 1
}

fn resolve_reference_direction(
    ref_items: &[Value],
    ctx: &mut ResolveContext,
) -> Option<([f64; 3], bool)> {
    let raw = ref_items.first()?;
    let wp = resolve_waypoint(raw, 0, "center", "click", ctx)?;
    let sel_type = raw
        .get("type")
        .and_then(|t| t.as_str())
        .unwrap_or("")
        .to_ascii_lowercase();

    if (sel_type == "edge" || sel_type.contains("sketch_curve")) && wp.edge_tangent.is_some() {
        return Some((wp.edge_tangent.unwrap(), false));
    }
    if let Some(n) = wp.normal {
        return Some((n, wp.normal_is_outward));
    }
    if let Some(et) = wp.edge_tangent {
        return Some((et, false));
    }
    None
}

fn pick_adjacent_normal(
    adj: &[[f64; 3]],
    toward_neighbor: [f64; 3],
    pick_alt: bool,
) -> Option<[f64; 3]> {
    if adj.is_empty() {
        return None;
    }
    if adj.len() == 1 {
        return Some(adj[0]);
    }
    let tn = vec_norm(toward_neighbor).unwrap_or([0.0, 0.0, 1.0]);
    let mut scored: Vec<(f64, [f64; 3])> = adj
        .iter()
        .map(|&n| (vec_dot(n, tn), n))
        .collect();
    scored.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
    if pick_alt {
        Some(scored[1].1)
    } else {
        Some(scored[0].1)
    }
}

fn resolve_end_stub_dir(
    mode: &str,
    wp: &ResolvedWaypoint,
    toward_neighbor: [f64; 3],
    ref_dir_opt: Option<([f64; 3], bool)>,
    end_label: &str,
) -> Option<[f64; 3]> {
    let orient_toward = |v: [f64; 3], is_outward: bool| -> [f64; 3] {
        if !is_outward && vec_dot(v, toward_neighbor) < 0.0 {
            vec_neg(v)
        } else {
            v
        }
    };

    let auto_dir = || -> Option<[f64; 3]> {
        if wp.adjacent_normals.len() >= 2 && wp.normal_is_outward {
            pick_adjacent_normal(&wp.adjacent_normals, toward_neighbor, false)
        } else if let Some(nv) = wp.normal {
            Some(orient_toward(nv, wp.normal_is_outward))
        } else if let Some(et) = wp.edge_tangent {
            Some(orient_toward(et, false))
        } else {
            vec_norm(toward_neighbor)
        }
    };

    match mode {
        "px" => Some([1.0, 0.0, 0.0]),
        "nx" => Some([-1.0, 0.0, 0.0]),
        "py" => Some([0.0, 1.0, 0.0]),
        "ny" => Some([0.0, -1.0, 0.0]),
        "pz" => Some([0.0, 0.0, 1.0]),
        "nz" => Some([0.0, 0.0, -1.0]),
        "adj_alt" => {
            if wp.adjacent_normals.len() >= 2 {
                pick_adjacent_normal(&wp.adjacent_normals, toward_neighbor, true)
            } else {
                log_msg(
                    Level::Warn,
                    &format!("[Harness-Auto] {end_label}: 인접 평면이 2개 미만이어서 자동 방향으로 대체합니다."),
                );
                auto_dir()
            }
        }
        "edge_bisector" => {
            if wp.adjacent_normals.len() >= 2 {
                let sum = vec_add(wp.adjacent_normals[0], wp.adjacent_normals[1]);
                vec_norm(sum).or_else(auto_dir)
            } else {
                auto_dir()
            }
        }
        "along_edge" => {
            if let Some(et) = wp.edge_tangent {
                Some(orient_toward(et, false))
            } else {
                log_msg(
                    Level::Warn,
                    &format!("[Harness-Auto] {end_label}: 모서리 접선이 감지되지 않아 자동 방향으로 대체합니다."),
                );
                auto_dir()
            }
        }
        "along_edge_flip" => {
            if let Some(et) = wp.edge_tangent {
                Some(vec_neg(orient_toward(et, false)))
            } else {
                log_msg(
                    Level::Warn,
                    &format!("[Harness-Auto] {end_label}: 모서리 접선이 감지되지 않아 자동 반전으로 대체합니다."),
                );
                auto_dir().map(vec_neg)
            }
        }
        "ref_pick" => {
            if let Some((rv, is_out)) = ref_dir_opt {
                Some(orient_toward(rv, is_out))
            } else {
                log_msg(
                    Level::Info,
                    &format!("[Harness-Auto] {end_label}: 기준 면/모서리가 선택되지 않아 자동 방향으로 임시 적용합니다."),
                );
                auto_dir()
            }
        }
        "ref_pick_flip" => {
            if let Some((rv, is_out)) = ref_dir_opt {
                Some(vec_neg(orient_toward(rv, is_out)))
            } else {
                log_msg(
                    Level::Info,
                    &format!("[Harness-Auto] {end_label}: 기준 면/모서리가 선택되지 않아 자동 반전으로 임시 적용합니다."),
                );
                auto_dir().map(vec_neg)
            }
        }
        "auto_flip" => auto_dir().map(vec_neg),
        _ => auto_dir(),
    }
}

fn circumradius_3pts(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> Option<f64> {
    let ab = vec_sub(b, a);
    let bc = vec_sub(c, b);
    let ca = vec_sub(a, c);
    let l1 = vec_len(ab);
    let l2 = vec_len(bc);
    let l3 = vec_len(ca);
    if l1 < 1e-6 || l2 < 1e-6 || l3 < 1e-6 {
        return None;
    }
    let area2 = vec_len(vec_cross(ab, vec_sub(c, a)));
    if area2 < 1e-6 {
        return None;
    }
    Some((l1 * l2 * l3) / (2.0 * area2))
}

/// v1.21.0: 외피가 존재하는 경우(탈피 ON · 방산용 연결기 · 무외피 2선이 아닌 다심 케이블)
/// 곡률반경 계산 기준 외경을 실제 외피 OD(+ 2 × jacket_wall_mm)로 반환합니다.
/// 반환: `(bend_ref_od_mm, uses_outer_jacket)`
pub(crate) fn resolve_bend_reference_od(
    bundle_od: f64,
    single_core_od: f64,
    wire_count: u32,
    strip_jacket: bool,
    has_military: bool,
    twin_bare_active: bool,
    jacket_wall_mm: f64,
) -> (f64, bool) {
    let wall = jacket_wall_mm.clamp(0.2, 15.0);
    if twin_bare_active && !has_military {
        (single_core_od.max(1.5), false)
    } else if strip_jacket || has_military {
        (bundle_od.max(single_core_od), true)
    } else if wire_count >= 2 {
        ((bundle_od + 2.0 * wall).max(bundle_od), true)
    } else {
        (bundle_od.max(single_core_od), false)
    }
}

/// v1.2.1: `routing_duty == "radius_mm"` 직접 곡률반경(mm)까지 통합 해석합니다.
/// - `fixed` / `flexible` 모드에서는 숨겨진 `bend_mult_override` 기본값(4.0)이 규격 배수를 덮어쓰지 않도록 차단합니다.
pub(crate) fn resolve_effective_bend_radius_ex(
    sizing_mode: &str,
    spec_key: &str,
    bundle_od: f64,
    routing_duty: &str,
    bend_mult_override: f64,
    bend_radius_mm: f64,
    fallback_fixed_mult: f64,
) -> (f64, f64) {
    let min_r = (bundle_od * 0.5).max(0.5);
    if routing_duty == "radius_mm" && bend_radius_mm.is_finite() && bend_radius_mm > 0.0 {
        let r_req = bend_radius_mm.clamp(min_r, 500.0);
        let mult = (r_req / bundle_od.max(0.5)).max(0.5);
        return (r_req, mult);
    }
    if sizing_mode == "wire" {
        if let Some(ws) = find_wire_resolved(spec_key) {
            let mult = ws.effective_bend_mult(routing_duty, bend_mult_override);
            return ((bundle_od * mult).max(min_r), mult);
        }
    }
    let mult = if routing_duty == "custom" {
        if bend_mult_override > 0.0 {
            bend_mult_override
        } else {
            fallback_fixed_mult.max(1.0)
        }
    } else if routing_duty == "flexible" {
        8.0
    } else {
        fallback_fixed_mult.max(1.0)
    };
    ((bundle_od * mult).max(min_r), mult)
}

/// v1.2.1: 시작/끝 단자 또는 면 법선 진출부에서 **직선 리드 + 정확한 접선 원호(`build_tangent_circle_arc_3d`)**
/// 제어점 열(`p_end` 제외)을 생성합니다.
/// 반환: `(제어점 열, 원호 삽입 여부)`
#[allow(clippy::too_many_arguments)]
fn build_bend_aware_lead_points(
    p_end: [f64; 3],
    exit_dir: [f64; 3],
    aim_target: [f64; 3],
    raw_neighbor: [f64; 3],
    base_stub: f64,
    min_stub: f64,
    is_forced: bool,
    auto_clamp_stub: bool,
    auto_bend_radius: bool,
    req_r_mm: f64,
    pipe_radius: f64,
    tag_ko: &str,
) -> (Vec<[f64; 3]>, bool) {
    let span = dist3(p_end, raw_neighbor);
    if span < 1.5 {
        return (Vec::new(), false);
    }
    let to_nbr = vec_norm(vec_sub(raw_neighbor, p_end)).unwrap_or(exit_dir);
    let turn_rad = vec_dot(exit_dir, to_nbr).clamp(-1.0, 1.0).acos();
    let turn_deg = turn_rad.to_degrees();

    if !auto_bend_radius {
        if is_forced {
            let req_len = base_stub.max(min_stub);
            let eff = if auto_clamp_stub && span > 4.0 {
                req_len.min((span * 0.42).max(min_stub.min(span * 0.48)))
            } else {
                req_len
            };
            if eff >= 1.0 {
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Auto] {tag_ko} 단자정렬 진출: ({:.2},{:.2},{:.2}) × {:.1}mm",
                        exit_dir[0], exit_dir[1], exit_dir[2], eff
                    ),
                );
                return (vec![vec_add(p_end, vec_scale(exit_dir, eff))], false);
            }
            return (Vec::new(), false);
        } else {
            let Some(eff) = compute_safe_stub_length(
                base_stub,
                exit_dir,
                p_end,
                raw_neighbor,
                auto_clamp_stub,
                tag_ko,
            ) else {
                return (Vec::new(), false);
            };
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Auto] {tag_ko} 진출: ({:.2},{:.2},{:.2}) × {:.1}mm",
                    exit_dir[0], exit_dir[1], exit_dir[2], eff
                ),
            );
            return (vec![vec_add(p_end, vec_scale(exit_dir, eff))], false);
        }
    }

    // 직선 리드 길이(eff): 단자·커넥터 강제 진출 시 최소 직선 구간(min_stub == Q3)을 확보하되
    // 수직 핀단자처럼 다음 경유점과 수직·반대 방향(dot <= 0.35)으로 진출할 때는
    // 수평 스팬(span*0.44)으로 수직 리드를 잘라 T1과 Q3가 어긋나는 문제를 원천 방지합니다.
    let desired = if is_forced {
        min_stub.max(base_stub.min(min_stub * 1.15))
    } else {
        base_stub
    };
    let forward_align = vec_dot(exit_dir, to_nbr);
    let eff = if auto_clamp_stub && (!is_forced || forward_align > 0.35) {
        let max_safe = (span * 0.44).max(min_stub.min(span * 0.48));
        desired.min(max_safe)
    } else {
        desired
    };
    if eff < 1.0 {
        return (Vec::new(), false);
    }

    let t1 = vec_add(p_end, vec_scale(exit_dir, eff));
    let arc_pts = build_tangent_circle_arc_3d(t1, exit_dir, aim_target, req_r_mm, pipe_radius);

    if !arc_pts.is_empty() {
        let mut pts_out: Vec<[f64; 3]> = Vec::with_capacity(arc_pts.len() + 4);
        let arc_chord = dist3(t1, arc_pts[0]);
        // p_end + 3개 공선 직선점 + 원호 간격 정합점으로 속도 급감(반경 축소) 없이 정확한 R_req 원호 형성
        if eff >= 3.0 {
            let p_1 = vec_add(p_end, vec_scale(exit_dir, eff / 3.0));
            let p_2 = vec_add(p_end, vec_scale(exit_dir, 2.0 * eff / 3.0));
            pts_out.push(p_1);
            pts_out.push(p_2);
            if arc_chord > 1.0 && (eff / 3.0) > arc_chord * 1.35 {
                let p_match = vec_sub(t1, vec_scale(exit_dir, arc_chord));
                if dist3(p_2, p_match) > 0.8 {
                    pts_out.push(p_match);
                }
            }
        }
        pts_out.push(t1);
        pts_out.extend(arc_pts);
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Auto] {tag_ko} 원호 곡률반경 보정 진출(R_req={req_r_mm:.1}mm, 꺾임={turn_deg:.0}°): ({:.2},{:.2},{:.2}) × {:.1}mm (원호 제어점 {}개)",
                exit_dir[0],
                exit_dir[1],
                exit_dir[2],
                eff,
                pts_out.len()
            ),
        );
        (pts_out, true)
    } else {
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Auto] {tag_ko} 직선 진출(꺾임={turn_deg:.0}°): ({:.2},{:.2},{:.2}) × {:.1}mm",
                exit_dir[0], exit_dir[1], exit_dir[2], eff
            ),
        );
        (vec![t1], false)
    }
}

/// 3점 이상 3D 경로의 내부 코너(`turn_deg >= 18°`)마다 `req_r_mm` (= 외경 × 굽힘 배수)에 맞춘
/// **속도 정합 실제 원호 3차 클램프 균일 B-스플라인 제어점**을 삽입합니다.
/// - 각 코너에 기하학적 접선 후퇴 거리 `t = (1.06 * req_r) * tan(θ/2)` (인접 구간 대칭 상한 `0.80 * L`)으로
///   실제 원호 위의 균등 분할점(3~5점)과 직선 구간 진입/이탈 속도 정합 가이드점(`arc_chord`, `2*arc_chord`)을 배치합니다.
/// - 30°~150° 전 각도에서 `R_min ≈ R_req` (±4% 이내)를 달성하며, 좁은 삼각형/짧은 구간에서도 물리 최대 반경의 ~90%를 확보합니다.
/// - 반환: `(보정된 제어점 목록, 라운딩된 코너 수, 구간 길이로 축소된 경우 최소 적용 반경 Option<f64>)`
pub(crate) fn round_interior_corners_for_bend_radius(
    pts: &[[f64; 3]],
    req_r_mm: f64,
    protected_indices: &HashSet<usize>,
) -> (Vec<[f64; 3]>, usize, Option<f64>) {
    let n = pts.len();
    if n < 3 || !req_r_mm.is_finite() || req_r_mm <= 0.5 {
        return (pts.to_vec(), 0, None);
    }
    let seg_lens: Vec<f64> = (0..(n - 1)).map(|i| dist3(pts[i], pts[i + 1])).collect();
    let mut t_req = vec![0.0_f64; n];
    let mut thetas = vec![0.0_f64; n];

    // 3차 B-스플라인 내접 특성(~6% 반경 수축)을 상쇄하는 1.06 보정 계수 적용
    let r_target = req_r_mm * 1.06;
    for i in 1..(n - 1) {
        if protected_indices.contains(&i) {
            continue;
        }
        let Some(u_in) = vec_norm(vec_sub(pts[i], pts[i - 1])) else { continue };
        let Some(u_out) = vec_norm(vec_sub(pts[i + 1], pts[i])) else { continue };
        let theta = vec_dot(u_in, u_out).clamp(-1.0, 1.0).acos();
        thetas[i] = theta;
        if theta.to_degrees() < 18.0 {
            continue;
        }
        t_req[i] = r_target * (theta * 0.5).tan();
    }

    // 대칭 구간 상한(cap = 0.80) 적용: 연속 코너가 겹치지 않고 인접 스텁과의 속도 점프를 방지해 단조성 보장
    let mut t_eff = t_req.clone();
    for i in 1..(n - 1) {
        if t_eff[i] <= 0.0 {
            continue;
        }
        let max_prev = if i > 1 && t_req[i - 1] > 0.0 {
            0.40 * seg_lens[i - 1]
        } else {
            0.80 * seg_lens[i - 1]
        };
        let max_next = if i + 1 < n - 1 && t_req[i + 1] > 0.0 {
            0.40 * seg_lens[i]
        } else {
            0.80 * seg_lens[i]
        };
        t_eff[i] = t_eff[i].min(max_prev).min(max_next);
    }
    for k in 0..(n - 1) {
        let s_need = t_eff[k] + t_eff[k + 1];
        let cap = 0.80 * seg_lens[k];
        if s_need > cap && s_need > 1e-6 {
            let sc = cap / s_need;
            t_eff[k] *= sc;
            t_eff[k + 1] *= sc;
        }
    }

    let mut out: Vec<[f64; 3]> = Vec::with_capacity(n * 8);
    out.push(pts[0]);
    let mut rounded = 0usize;
    let mut clamped_min_r: Option<f64> = None;

    for i in 1..(n - 1) {
        let te = t_eff[i];
        let theta = thetas[i];
        if te < 1.2 || theta.to_degrees() < 18.0 {
            out.push(pts[i]);
            continue;
        }
        let Some(u_in) = vec_norm(vec_sub(pts[i], pts[i - 1])) else {
            out.push(pts[i]);
            continue;
        };
        let Some(u_out) = vec_norm(vec_sub(pts[i + 1], pts[i])) else {
            out.push(pts[i]);
            continue;
        };
        let Some(w_dir) = vec_norm(vec_sub(u_out, u_in)) else {
            out.push(pts[i]);
            continue;
        };
        let t1 = vec_sub(pts[i], vec_scale(u_in, te));
        let t2 = vec_add(pts[i], vec_scale(u_out, te));
        let half = theta * 0.5;
        let tan_h = half.tan().max(1e-6);
        let cos_h = half.cos().max(1e-6);
        let r_eff = te / tan_h;
        if te + 0.1 < t_req[i] {
            let r_actual_est = r_eff / 1.06;
            clamped_min_r = Some(clamped_min_r.map_or(r_actual_est, |c| c.min(r_actual_est)));
        }

        let o_ctr = vec_add(pts[i], vec_scale(w_dir, r_eff / cos_h));
        let Some(e1) = vec_norm(vec_sub(t1, o_ctr)) else {
            out.push(pts[i]);
            continue;
        };
        let e2_raw = vec_sub(t2, o_ctr);
        let Some(e2) = vec_norm(vec_sub(e2_raw, vec_scale(e1, vec_dot(e2_raw, e1)))) else {
            out.push(pts[i]);
            continue;
        };

        let n_arc: usize = if theta.to_degrees() >= 55.0 { 5 } else { 3 };
        let mut arc_pts: Vec<[f64; 3]> = Vec::with_capacity(n_arc);
        for m in 0..n_arc {
            let ang = theta * (m as f64) / ((n_arc - 1) as f64);
            let pt = vec_add(
                o_ctr,
                vec_add(
                    vec_scale(e1, r_eff * ang.cos()),
                    vec_scale(e2, r_eff * ang.sin()),
                ),
            );
            arc_pts.push(pt);
        }
        let arc_chord = dist3(arc_pts[0], arc_pts[1]);

        // 균일 매듭 B-스플라인에서 긴 직선 -> 짧은 원호 전환 시 속도 급감으로 인한 곡률 왜곡 방지
        let prev_p = *out.last().unwrap();
        let d_in = dist3(prev_p, t1);
        if arc_chord > 0.5 && d_in > arc_chord * 1.5 {
            if d_in > arc_chord * 2.5 {
                out.push(vec_sub(t1, vec_scale(u_in, arc_chord * 2.0)));
            }
            out.push(vec_sub(t1, vec_scale(u_in, arc_chord)));
        }
        out.extend(arc_pts);
        let rem_out = (seg_lens[i] - te - t_eff[i + 1]).max(0.0);
        if arc_chord > 0.5 && rem_out > arc_chord * 1.5 {
            out.push(vec_add(t2, vec_scale(u_out, arc_chord)));
            if rem_out > arc_chord * 3.0 {
                out.push(vec_add(t2, vec_scale(u_out, arc_chord * 2.0)));
            }
        }
        rounded += 1;
    }
    out.push(pts[n - 1]);
    (out, rounded, clamped_min_r)
}

fn inspect_spline_ctrl_stats(pts: &[[f64; 3]], is_control: bool) -> (f64, f64, Option<f64>) {
    let n = pts.len();
    let mut min_seg = f64::INFINITY;
    let mut max_turn_deg = 0.0_f64;

    for i in 0..(n.saturating_sub(1)) {
        let d = dist3(pts[i], pts[i + 1]);
        if d < min_seg {
            min_seg = d;
        }
    }
    if !min_seg.is_finite() {
        min_seg = 0.0;
    }

    if n >= 3 {
        for i in 1..(n - 1) {
            if let (Some(u1), Some(u2)) = (
                vec_norm(vec_sub(pts[i], pts[i - 1])),
                vec_norm(vec_sub(pts[i + 1], pts[i])),
            ) {
                let c = vec_dot(u1, u2).clamp(-1.0, 1.0);
                let deg = c.acos().to_degrees();
                if deg > max_turn_deg {
                    max_turn_deg = deg;
                }
            }
        }
    }

    let mut sampled: Vec<[f64; 3]> = Vec::new();
    if n <= 2 {
        sampled.extend_from_slice(pts);
    } else if is_control {
        let (bspline_samples, _) = crate::strip_engine::sample_centerline_for_kind(pts, "control_spline_3d");
        sampled.extend(bspline_samples);
    } else {
        let steps = 12usize;
        for i in 0..(n - 1) {
            let p0 = if i == 0 { pts[0] } else { pts[i - 1] };
            let p1 = pts[i];
            let p2 = pts[i + 1];
            let p3 = if i + 2 >= n { pts[n - 1] } else { pts[i + 2] };
            for s in 0..steps {
                let t = (s as f64) / (steps as f64);
                let t2 = t * t;
                let t3 = t2 * t;
                let mut cur = [0.0; 3];
                for k in 0..3 {
                    cur[k] = 0.5
                        * ((2.0 * p1[k])
                            + (-p0[k] + p2[k]) * t
                            + (2.0 * p0[k] - 5.0 * p1[k] + 4.0 * p2[k] - p3[k]) * t2
                            + (-p0[k] + 3.0 * p1[k] - 3.0 * p2[k] + p3[k]) * t3);
                }
                sampled.push(cur);
            }
        }
        sampled.push(pts[n - 1]);
    }

    let mut min_r: Option<f64> = None;
    if sampled.len() >= 3 {
        for i in 1..(sampled.len() - 1) {
            if let Some(r) = circumradius_3pts(sampled[i - 1], sampled[i], sampled[i + 1]) {
                min_r = Some(min_r.map_or(r, |cur| cur.min(r)));
            }
        }
    }
    (min_seg, max_turn_deg, min_r)
}

fn compute_safe_stub_length(
    req_len: f64,
    dir: [f64; 3],
    origin: [f64; 3],
    neighbor: [f64; 3],
    auto_clamp: bool,
    end_label: &str,
) -> Option<f64> {
    if req_len <= 0.1 {
        return None;
    }
    let to_nbr = vec_sub(neighbor, origin);
    let nbr_dist = vec_len(to_nbr);
    if nbr_dist < 1.0 {
        return None;
    }
    if !auto_clamp {
        return Some(req_len);
    }

    let nbr_u = vec_scale(to_nbr, 1.0 / nbr_dist);
    let align = vec_dot(dir, nbr_u);

    let max_by_dist = nbr_dist * 0.35;
    let mut eff = req_len.min(max_by_dist);

    if align < -0.35 {
        log_msg(
            Level::Warn,
            &format!(
                "[Harness-Auto] {end_label}: 진출 방향이 다음 지점과 반대쪽(cos={align:.2})이어서 스플라인 접힘 방지를 위해 진출 보조점을 생략했습니다. 방향 모드를 변경해 보세요."
            ),
        );
        return None;
    }

    // 진출 보조점에서 다음 지점으로 꺾이는 각도가 급격한 헤어핀(>110°)이면 스텁 길이를 안전하게 축소/생략합니다.
    let stub_pt = vec_add(origin, vec_scale(dir, eff));
    if let Some(after_u) = vec_norm(vec_sub(neighbor, stub_pt)) {
        let turn_cos = vec_dot(dir, after_u);
        if turn_cos < -0.35 {
            let short = (nbr_dist * 0.16).min(eff * 0.5);
            if short < 1.5 {
                log_msg(
                    Level::Warn,
                    &format!(
                        "[Harness-Auto] {end_label}: 진출 보조점 급꺾임(cos={turn_cos:.2}) 방지를 위해 진출 보조점을 생략했습니다."
                    ),
                );
                return None;
            }
            eff = short;
            log_msg(
                Level::Warn,
                &format!(
                    "[Harness-Auto] {end_label}: 급꺾임 방지를 위해 진출 여유를 {eff:.1}mm로 축소했습니다."
                ),
            );
        }
    }

    if eff + 0.05 < req_len {
        log_msg(
            Level::Warn,
            &format!(
                "[Harness-Auto] {end_label}: 진출 여유 자동 축소 {req_len:.1}mm -> {eff:.1}mm (이웃 거리 {nbr_dist:.1}mm의 35% 상한)"
            ),
        );
    }
    if eff < 1.0 {
        None
    } else {
        Some(eff)
    }
}

fn resolve_sag_dir_vec(
    mode: &str,
    ref_items: &[Value],
    ctx: &mut ResolveContext,
) -> ([f64; 3], &'static str) {
    match mode {
        "pz" => ([0.0, 0.0, 1.0], "+Z"),
        "px" => ([1.0, 0.0, 0.0], "+X"),
        "nx" => ([-1.0, 0.0, 0.0], "-X"),
        "py" => ([0.0, 1.0, 0.0], "+Y"),
        "ny" => ([0.0, -1.0, 0.0], "-Y"),
        "ref_pick" | "ref_pick_flip" => {
            if let Some((rv, _)) = resolve_reference_direction(ref_items, ctx) {
                if mode == "ref_pick_flip" {
                    (vec_neg(rv), "기준반대")
                } else {
                    (rv, "기준방향")
                }
            } else {
                log_msg(
                    Level::Warn,
                    "[Harness-Auto] 처짐 기준 면/모서리가 선택되지 않아 -Z 기본 방향으로 대체합니다.",
                );
                ([0.0, 0.0, -1.0], "-Z(기본)")
            }
        }
        _ => ([0.0, 0.0, -1.0], "-Z"),
    }
}

fn resolve_fixed_bulge_vec(p: &AutoSplineParams, sag_dir: [f64; 3]) -> Option<[f64; 3]> {
    match p.mid_bulge_mode.as_str() {
        "fixed_mm" => {
            let d = p.mid_bulge_mm.max(0.0);
            if d > 0.1 { Some(vec_scale(sag_dir, d)) } else { None }
        }
        "sag_z" => {
            let d = p.mid_bulge_mm.max(0.0);
            if d > 0.1 { Some([0.0, 0.0, -d]) } else { None }
        }
        "arch_z" => {
            let d = p.mid_bulge_mm.max(0.0);
            if d > 0.1 { Some([0.0, 0.0, d]) } else { None }
        }
        "custom_xyz" => {
            let v = [p.mid_offset_x, p.mid_offset_y, p.mid_offset_z];
            if vec_len(v) > 0.1 { Some(v) } else { None }
        }
        _ => None,
    }
}

/// 임의 방향 단위 벡터 `sag_dir`로 처지는 3D 일반화 현수선(Catenary)의 중간 통과점(양 끝점 제외)과
/// `(최대처짐 mm, 구간 내 실제 최소곡률반경 R_min mm)`을 계산합니다.
pub(crate) fn sample_general_catenary(
    p_a: [f64; 3],
    p_b: [f64; 3],
    target_len: f64,
    sag_dir: [f64; 3],
    segments: usize,
) -> Result<(Vec<[f64; 3]>, f64, f64), &'static str> {
    let g = vec_norm(sag_dir).ok_or("invalid_dir")?;
    let up = vec_neg(g);
    let chord = vec_sub(p_b, p_a);
    let d = vec_len(chord);
    if !target_len.is_finite() || target_len <= d + 1e-4 {
        return Err("too_short");
    }

    let v_rise = vec_dot(chord, up);
    let h_vec = vec_sub(chord, vec_scale(up, v_rise));
    let h_span = vec_len(h_vec);
    if h_span < 1e-4 {
        return Err("parallel_to_sag_dir");
    }

    let e_h = vec_scale(h_vec, 1.0 / h_span);
    let rad = target_len * target_len - v_rise * v_rise;
    if rad <= h_span * h_span {
        return Err("too_short");
    }
    let rhs = rad.sqrt() / h_span;
    if !rhs.is_finite() || rhs <= 1.0 {
        return Err("too_short");
    }

    let mut lo = 1e-12_f64;
    let mut hi = 1.0_f64;
    while hi.sinh() / hi < rhs {
        hi *= 2.0;
        if hi > 600.0 || !hi.sinh().is_finite() {
            return Err("overflow");
        }
    }
    for _ in 0..70 {
        let mid = 0.5 * (lo + hi);
        if mid.sinh() / mid < rhs {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let u = 0.5 * (lo + hi);
    let a = h_span / (2.0 * u);
    let denom = 2.0 * a * u.sinh();
    if !a.is_finite() || a <= 1e-9 || !denom.is_finite() || denom.abs() < 1e-15 {
        return Err("overflow");
    }
    let t_val = v_rise / denom;
    if !t_val.is_finite() {
        return Err("overflow");
    }
    let xc = -a * t_val.asinh();
    let beta = (-0.5 * h_span - xc) / a;
    let alpha_end = (0.5 * h_span - xc) / a;

    // 스팬 [-h_span/2, +h_span/2] 내에서의 실제 최소 곡률 반경 R_min = a * cosh^2(min|alpha|)
    let min_abs_alpha = if beta <= 0.0 && alpha_end >= 0.0 {
        0.0
    } else {
        beta.abs().min(alpha_end.abs())
    };
    let span_min_r = a * min_abs_alpha.cosh().powi(2);

    let segs = segments.clamp(4, 10);
    let mut mids: Vec<[f64; 3]> = Vec::with_capacity(segs - 1);
    let mut max_deflect = 0.0_f64;

    for k in 1..segs {
        let t = (k as f64) / (segs as f64);
        let s = -0.5 * h_span + h_span * t;
        let alpha = (s - xc) / a;
        let z_rel = 2.0 * a * (0.5 * (alpha + beta)).sinh() * (0.5 * (alpha - beta)).sinh();
        let pt = vec_add(
            p_a,
            vec_add(vec_scale(e_h, s + 0.5 * h_span), vec_scale(up, z_rel)),
        );
        let chord_pt = vec_add(p_a, vec_scale(chord, t));
        let defl = vec_dot(vec_sub(pt, chord_pt), g);
        if defl > max_deflect {
            max_deflect = defl;
        }
        mids.push(pt);
    }

    Ok((mids, max_deflect, span_min_r))
}

/// 양 끝점(`p_a`, `p_b`)을 포함한 3D 일반화 현수선 점 목록과 구간 최소 곡률 반경(`Option<f64>`)을 반환합니다.
fn build_catenary_points(
    p_a: [f64; 3],
    p_b: [f64; 3],
    target_len: f64,
    sag_dir: [f64; 3],
    segments: usize,
) -> (Vec<[f64; 3]>, Option<f64>) {
    match sample_general_catenary(p_a, p_b, target_len, sag_dir, segments) {
        Ok((mids, _defl, r_min)) => {
            let mut full = Vec::with_capacity(mids.len() + 2);
            full.push(p_a);
            full.extend(mids);
            full.push(p_b);
            (full, Some(r_min))
        }
        Err(_) => (vec![p_a, p_b], None),
    }
}

pub(crate) struct BuiltHarnessSolids {
    pub(crate) primary_body: String,
    pub(crate) jacket_body: Option<String>,
    pub(crate) jacket_sketch: Option<Value>,
    pub(crate) cores_sketch: Option<Value>,
    pub(crate) start_core_bodies: Vec<String>,
    pub(crate) end_core_bodies: Vec<String>,
    pub(crate) terminal_bodies: Vec<String>,
    #[allow(dead_code)]
    pub(crate) marker_sleeve_bodies: Vec<String>,
    pub(crate) clamps: Vec<String>,
    pub(crate) all_bodies: Vec<String>,
    pub(crate) owned_sketches: Vec<Value>,
    pub(crate) owned_features: Vec<u64>,
    pub(crate) hollowed: bool,
    pub(crate) clamped_corners: usize,
    /// 실제 전선/외피 바디(`CableSk`/`JacketSk`) 스윕에 사용된 최종 3D 경로 점열(단자 후퇴·직선 동축 포함)
    pub(crate) cable_curve_pts: Option<Vec<[f64; 3]>>,
    /// `cable_curve_pts`의 곡선 종류 (`control_spline_3d` / `auto_spline_3d` / `polyline_fillet`)
    pub(crate) cable_curve_kind: Option<String>,
}

pub(crate) fn push_unique_u64(dst: &mut Vec<u64>, id: u64) {
    if !dst.contains(&id) {
        dst.push(id);
    }
}

pub(crate) fn push_unique_val(dst: &mut Vec<Value>, v: &Value) {
    if v.is_null() {
        return;
    }
    let lbl = value_to_label(v);
    if lbl.is_empty() {
        return;
    }
    if !dst.iter().any(|x| value_to_label(x) == lbl) {
        dst.push(v.clone());
    }
}

/// 플러그인이 생성한 보조 2D/3D 스케치를 뷰포트에서 숨겨 깔끔하게 유지합니다.
/// 배치 숨김 중 하나라도 실패할 경우 개별 숨김으로 폴백해 나머지 스케치가 노출되는 문제를 방지합니다.
pub(crate) fn hide_sketches_in_browser(sketches: &[Value]) {
    let mut items: Vec<Value> = Vec::new();
    for sk in sketches {
        if sk.is_number() || sk.as_str().map(|s| !s.is_empty()).unwrap_or(false) {
            push_unique_val(&mut items, sk);
        }
    }
    if items.is_empty() {
        return;
    }
    if run_cmd(
        "browser.visibility",
        json!({ "items": items, "visible": false }),
    )
    .is_err()
        && items.len() > 1
    {
        for it in &items {
            let _ = run_cmd(
                "browser.visibility",
                json!({ "items": [it], "visible": false }),
            );
        }
    }
}

/// 하네스의 모든 바디(외피 + 탈피 심선 + 단자/페룰 + 클램프)를 브라우저의 단일 그룹 폴더로 묶습니다.
pub(crate) fn group_harness_bodies(group_name: &str, bodies: &[String], in_preview: bool) -> Option<u64> {
    if in_preview || bodies.is_empty() {
        return None;
    }
    let clean_name = sanitize_dialog_text(group_name, 100);
    match run_cmd(
        "browser.group",
        json!({ "folder": "bodies", "name": clean_name, "items": bodies }),
    ) {
        Ok(res) => res.get("group").and_then(|v| v.as_u64()),
        Err(e) => {
            log_msg(
                Level::Warn,
                &format!("[Harness] 바디 폴더 그룹화 경고({clean_name}): {e:?}"),
            );
            None
        }
    }
}

/// 타임라인 전체 순서(`tl_ids`)에서 이미 다른 폴더에 속한 ID(`foldered_ids`)를 제외하고,
/// 요청된 피처(`requested`) 중 **가장 긴 완전 연속 구간**만 추출해 `timeline.group`의
/// `not_contiguous` 거부(트랜잭션 롤백)를 수학적으로 원천 차단합니다.
pub(crate) fn select_contiguous_timeline_run(
    tl_ids: &[u64],
    foldered_ids: &HashSet<u64>,
    requested: &[u64],
) -> Vec<u64> {
    let req_set: HashSet<u64> = requested
        .iter()
        .copied()
        .filter(|id| !foldered_ids.contains(id))
        .collect();
    if req_set.len() < 2 {
        return Vec::new();
    }

    let mut best: Vec<u64> = Vec::new();
    let mut cur: Vec<u64> = Vec::new();
    for &tid in tl_ids {
        if req_set.contains(&tid) {
            cur.push(tid);
        } else {
            if cur.len() >= best.len() && cur.len() >= 2 {
                best = std::mem::take(&mut cur);
            } else {
                cur.clear();
            }
        }
    }
    if cur.len() >= best.len() && cur.len() >= 2 {
        best = cur;
    }
    best
}

/// 하네스 생성 중 만들어진 모든 타임라인 피처(스케치·파이프·페룰·클램프)를 단일 타임라인 폴더로 묶습니다.
/// `document.inspect`로 실제 타임라인 순서를 사전 검증해 비연속 구간에 의한 롤백을 원천 방지합니다.
pub(crate) fn group_harness_timeline(
    group_name: &str,
    features: &[u64],
    in_preview: bool,
) -> Option<u64> {
    if in_preview || features.len() < 2 {
        return None;
    }
    let clean_name = sanitize_dialog_text(group_name, 100);

    let to_group: Vec<u64> = match run_cmd(
        "document.inspect",
        json!({ "timeline": "summary", "bodies": false }),
    ) {
        Ok(doc) => {
            let tl_ids: Vec<u64> = doc
                .get("timeline")
                .and_then(|v| v.as_array())
                .map(|arr| {
                    arr.iter()
                        .filter_map(|row| row.get("id").and_then(|v| v.as_u64()))
                        .collect()
                })
                .unwrap_or_default();
            if tl_ids.is_empty() {
                // 단위 테스트 목(mock) 등 타임라인이 비어 있는 경우 그대로 전달
                features.to_vec()
            } else {
                let mut foldered: HashSet<u64> = HashSet::new();
                if let Some(folders) = doc.get("timeline_folders").and_then(|v| v.as_array()) {
                    for f in folders {
                        if let Some(fids) = f.get("features").and_then(|v| v.as_array()) {
                            for id in fids.iter().filter_map(|v| v.as_u64()) {
                                foldered.insert(id);
                            }
                        }
                    }
                }
                select_contiguous_timeline_run(&tl_ids, &foldered, features)
            }
        }
        Err(_) => features.to_vec(),
    };

    if to_group.len() < 2 {
        return None;
    }

    match run_cmd(
        "timeline.group",
        json!({ "name": clean_name, "features": to_group }),
    ) {
        Ok(res) => res.get("group").and_then(|v| v.as_u64()),
        Err(e) => {
            log_msg(
                Level::Warn,
                &format!("[Harness] 타임라인 폴더 그룹화 경고({clean_name}): {e:?}"),
            );
            None
        }
    }
}

/// 브라우저 그룹이 실제로 존재하는지 `browser.find`로 사전 확인한 뒤에만 `browser.ungroup`을 호출해
/// 수동 삭제된 폴더로 인한 트랜잭션 오염(롤백)을 원천 차단합니다.
pub(crate) fn ungroup_if_exists(group_id: u64) -> bool {
    let target_key = group_id.to_string();
    let exists = run_cmd("browser.find", json!({ "kinds": ["group"] }))
        .ok()
        .and_then(|res| {
            res.get("found")
                .and_then(|v| v.as_array())
                .map(|arr| {
                    arr.iter()
                        .any(|item| item.get("key").and_then(|k| k.as_str()) == Some(target_key.as_str()))
                })
        })
        .unwrap_or(false);
    if !exists {
        return false;
    }
    run_cmd("browser.ungroup", json!({ "group": group_id })).is_ok()
}

/// 하네스 레코드에 포함된 VG95234 커넥터 바디·피처·스케치를 추출해 경로/규격 편집 시 삭제되지 않도록 보호합니다.
/// - v0.9.0+ 명시적 `vg_start_*` / `vg_end_*` 필드 우선 사용
/// - v0.5.0~v0.8.0 레거시 레코드도 `VG95234_` 바디명·타임라인 피처명 패턴으로 자동 감지해 보호합니다.
pub(crate) struct ProtectedVgAssets {
    pub bodies: Vec<String>,
    pub features: Vec<u64>,
    pub sketches: Vec<Value>,
    pub start_bodies: Vec<String>,
    pub start_features: Vec<u64>,
    pub start_sketches: Vec<Value>,
    pub end_bodies: Vec<String>,
    pub end_features: Vec<u64>,
    pub end_sketches: Vec<Value>,
}

pub(crate) fn collect_protected_vg_assets(
    rec: &Value,
    doc_snapshot: Option<&Value>,
) -> ProtectedVgAssets {
    let read_strs = |key: &str| -> Vec<String> {
        rec.get(key)
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
            .unwrap_or_default()
    };
    let read_u64s = |key: &str| -> Vec<u64> {
        rec.get(key)
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_u64()).collect())
            .unwrap_or_default()
    };
    let read_vals = |key: &str| -> Vec<Value> {
        rec.get(key)
            .and_then(|v| v.as_array())
            .cloned()
            .unwrap_or_default()
    };

    let mut start_bodies = read_strs("vg_start_bodies");
    let mut start_features = read_u64s("vg_start_features");
    let start_sketches = read_vals("vg_start_sketches");
    let mut end_bodies = read_strs("vg_end_bodies");
    let mut end_features = read_u64s("vg_end_features");
    let end_sketches = read_vals("vg_end_sketches");

    let mut bodies: Vec<String> = Vec::new();
    for b in start_bodies.iter().chain(end_bodies.iter()) {
        if !bodies.contains(b) {
            bodies.push(b.clone());
        }
    }
    // 레거시 v0.5~v0.8 레코드 호환: all_bodies / terminal_bodies 안의 VG95234_ 바디 자동 보호
    for key in ["all_bodies", "terminal_bodies"] {
        if let Some(arr) = rec.get(key).and_then(|v| v.as_array()) {
            for b in arr.iter().filter_map(|v| v.as_str()) {
                if b.starts_with("VG95234_") && !bodies.iter().any(|x| x == b) {
                    bodies.push(b.to_string());
                    if start_bodies.is_empty() && rec.get("vg95234_start_shell").is_some_and(|v| !v.is_null()) {
                        start_bodies.push(b.to_string());
                    } else if !end_bodies.iter().any(|x| x == b) {
                        end_bodies.push(b.to_string());
                    }
                }
            }
        }
    }

    let mut features: Vec<u64> = Vec::new();
    for f in start_features.iter().chain(end_features.iter()) {
        push_unique_u64(&mut features, *f);
    }
    // 레거시 VG95234 피처 보호: explicit vg_*_features가 없는데 VG95234 바디가 있으면 타임라인에서 VG95234_ 접두사 피처 자동 보호
    if features.is_empty() && !bodies.is_empty() {
        let mut owned_set: HashSet<u64> = HashSet::new();
        if let Some(arr) = rec.get("owned_features").and_then(|v| v.as_array()) {
            for id in arr.iter().filter_map(|v| v.as_u64()) {
                owned_set.insert(id);
            }
        }
        let fetched;
        let doc_ref = if let Some(d) = doc_snapshot {
            Some(d)
        } else {
            fetched = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
            fetched.as_ref()
        };
        if let Some(doc) = doc_ref {
            if let Some(tl) = doc.get("timeline").and_then(|v| v.as_array()) {
                for item in tl {
                    let Some(id) = item.get("id").and_then(|v| v.as_u64()) else { continue };
                    if !owned_set.contains(&id) {
                        continue;
                    }
                    let name = item.get("name").and_then(|v| v.as_str()).unwrap_or("");
                    if name.contains("VG95234") {
                        push_unique_u64(&mut features, id);
                        if rec.get("vg95234_start_shell").is_some_and(|v| !v.is_null()) {
                            push_unique_u64(&mut start_features, id);
                        } else {
                            push_unique_u64(&mut end_features, id);
                        }
                    }
                }
            }
        }
    }

    let mut sketches: Vec<Value> = Vec::new();
    for s in start_sketches.iter().chain(end_sketches.iter()) {
        push_unique_val(&mut sketches, s);
    }

    ProtectedVgAssets {
        bodies,
        features,
        sketches,
        start_bodies,
        start_features,
        start_sketches,
        end_bodies,
        end_features,
        end_sketches,
    }
}

/// `edit-harness` 교체 또는 `delete-harness` 삭제 시 이전 하네스의 모든 플러그인 생성 스케치·피처·바디·빈 그룹 폴더를 완전 삭제합니다.
/// - SolidCraft `timeline.delete`는 스케치 삭제 시 종속 파이프/바디도 함께 정리하므로 이전 경로가 남지 않습니다.
/// - `document.inspect`로 현재 살아있는 피처만 필터링해 안전하게 삭제하고, 남은 레거시 바디가 있으면 `solid.remove`로 보완합니다.
#[allow(dead_code)]
pub(crate) fn cleanup_old_harness(
    old_rec: &Value,
    new_run_id: u64,
    new_body_set: &HashSet<&str>,
    new_feature_set: &HashSet<u64>,
) -> (bool, usize, Vec<String>) {
    cleanup_old_harness_with_doc(old_rec, new_run_id, new_body_set, new_feature_set, false, None)
}

pub(crate) fn cleanup_old_harness_with_doc(
    old_rec: &Value,
    new_run_id: u64,
    new_body_set: &HashSet<&str>,
    new_feature_set: &HashSet<u64>,
    force_delete_primary_sketch: bool,
    doc_snapshot: Option<&Value>,
) -> (bool, usize, Vec<String>) {
    cleanup_old_harness_ex(
        old_rec,
        new_run_id,
        new_body_set,
        new_feature_set,
        force_delete_primary_sketch,
        doc_snapshot,
    )
}

fn cleanup_old_harness_ex(
    old_rec: &Value,
    new_run_id: u64,
    new_body_set: &HashSet<&str>,
    new_feature_set: &HashSet<u64>,
    force_delete_primary_sketch: bool,
    doc_snapshot: Option<&Value>,
) -> (bool, usize, Vec<String>) {
    let mut existing_feature_ids: HashSet<u64> = HashSet::new();
    let mut existing_timeline_folder_ids: HashSet<u64> = HashSet::new();
    let mut existing_sketches: Vec<(u64, String)> = Vec::new();
    let mut existing_bodies: HashSet<String> = HashSet::new();
    let mut has_doc_snapshot = false;

    let fetched_doc;
    let doc_opt = if let Some(d) = doc_snapshot {
        Some(d)
    } else {
        fetched_doc = run_cmd(
            "document.inspect",
            json!({ "timeline": "summary", "bodies": "names" }),
        )
        .ok();
        fetched_doc.as_ref()
    };

    if let Some(doc) = doc_opt {
        has_doc_snapshot = true;
        if let Some(tfs) = doc.get("timeline_folders").and_then(|v| v.as_array()) {
            for tf in tfs {
                if let Some(id) = tf.get("id").and_then(|v| v.as_u64()) {
                    existing_timeline_folder_ids.insert(id);
                }
            }
        }
        if let Some(tl) = doc.get("timeline").and_then(|v| v.as_array()) {
            for item in tl {
                if let Some(id) = item.get("id").and_then(|v| v.as_u64()) {
                    existing_feature_ids.insert(id);
                    if let Some(name) = item.get("name").and_then(|v| v.as_str()) {
                        let ty = item
                            .get("kind")
                            .or_else(|| item.get("type"))
                            .and_then(|v| v.as_str())
                            .unwrap_or("");
                        if ty.to_ascii_lowercase().contains("sketch")
                            || name.ends_with("Sk")
                            || name.starts_with("Harness3D_")
                        {
                            existing_sketches.push((id, name.to_string()));
                        }
                    }
                }
            }
        }
        if let Some(sks) = doc.get("sketches").and_then(|v| v.as_array()) {
            for sk in sks {
                if let Some(id) = sk.get("id").and_then(|v| v.as_u64()) {
                    existing_feature_ids.insert(id);
                    if let Some(name) = sk.get("name").and_then(|v| v.as_str()) {
                        existing_sketches.push((id, name.to_string()));
                    }
                }
            }
        }
        if let Some(bodies) = doc.get("bodies").and_then(|v| v.as_array()) {
            for b in bodies {
                if let Some(name) = b.as_str().or_else(|| b.get("name").and_then(|v| v.as_str())) {
                    existing_bodies.insert(name.to_string());
                }
            }
        }
    }

    let mut features_to_delete: Vec<u64> = Vec::new();
    let mut consider_fid = |id: u64| {
        if !new_feature_set.contains(&id) && existing_feature_ids.contains(&id) {
            push_unique_u64(&mut features_to_delete, id);
        }
    };

    // 1) v0.3.3+ 명시적 owned_features / owned_sketches
    if let Some(arr) = old_rec.get("owned_features").and_then(|v| v.as_array()) {
        for fid in arr.iter().filter_map(|v| v.as_u64()) {
            consider_fid(fid);
        }
    }
    if let Some(arr) = old_rec.get("owned_sketches").and_then(|v| v.as_array()) {
        for sid in arr.iter().filter_map(|v| v.as_u64()) {
            consider_fid(sid);
        }
    }
    for key in ["jacket_sketch", "cores_sketch"] {
        if let Some(sid) = old_rec.get(key).and_then(|v| v.as_u64()) {
            consider_fid(sid);
        }
    }
    let owns_primary = force_delete_primary_sketch
        || old_rec
            .get("owns_primary_sketch")
            .and_then(|v| v.as_bool())
            .unwrap_or_else(|| {
                old_rec.get("route_kind").and_then(|v| v.as_str()) == Some("auto_spline_3d")
            });
    if owns_primary {
        if let Some(sid) = old_rec.get("sketch").and_then(|v| v.as_u64()) {
            consider_fid(sid);
        }
    }

    // 2) 레거시(v0.3.2 이전) 하네스용 보조 스케치 이름 접두사(Harness_R{old_n}_*_Sk / Harness3D_R{old_n}_*) 자동 탐색
    let mut old_run_nums: Vec<u64> = Vec::new();
    let mut collect_run_num = |bname: &str| {
        if let Some(idx) = bname.find("_R") {
            let digits: String = bname[idx + 2..].chars().take_while(|c| c.is_ascii_digit()).collect();
            if let Ok(n) = digits.parse::<u64>() {
                if n != new_run_id && !old_run_nums.contains(&n) {
                    old_run_nums.push(n);
                }
            }
        }
    };
    if let Some(ob) = old_rec.get("body").and_then(|v| v.as_str()) {
        collect_run_num(ob);
    }
    if let Some(arr) = old_rec.get("all_bodies").and_then(|v| v.as_array()) {
        for b in arr.iter().filter_map(|v| v.as_str()) {
            collect_run_num(b);
        }
    }
    for old_n in old_run_nums {
        let pfx_3d = format!("Harness3D_R{old_n}_");
        let pfx_line = format!("Harness3D_Line_R{old_n}");
        let pfx_core = format!("Harness_R{old_n}_");
        for (sid, sname) in &existing_sketches {
            if sname.starts_with(&pfx_3d)
                || sname == &pfx_line
                || (sname.starts_with(&pfx_core) && sname.ends_with("_Sk"))
            {
                consider_fid(*sid);
            }
        }
    }

    // 이전 타임라인 폴더가 남아 있으면 먼저 안전하게 그룹 해제 (존재할 때만 호출)
    if let Some(old_tgroup) = old_rec.get("timeline_group").and_then(|v| v.as_u64()) {
        if existing_timeline_folder_ids.contains(&old_tgroup) {
            let _ = run_cmd("timeline.ungroup", json!({ "groups": [old_tgroup] }));
        }
    }
    if let Some(sleeves) = old_rec.get("sleeves").and_then(|v| v.as_array()) {
        for sl in sleeves {
            if let Some(tg) = sl.get("timeline_group").and_then(|v| v.as_u64()) {
                if existing_timeline_folder_ids.contains(&tg) {
                    let _ = run_cmd("timeline.ungroup", json!({ "groups": [tg] }));
                }
            }
        }
    }

    let mut deleted_any = false;
    let mut deleted_feature_count = 0usize;
    if !features_to_delete.is_empty() {
        match run_cmd("timeline.delete", json!({ "features": features_to_delete })) {
            Ok(_) => {
                deleted_any = true;
                deleted_feature_count = features_to_delete.len();
            }
            Err(e) => {
                log_msg(
                    Level::Warn,
                    &format!("[Harness-Edit] timeline.delete 경고: {e:?}"),
                );
            }
        }
    }

    // 이전 바디 폴더가 아직 존재하면 안전하게 그룹 해제 (수동 삭제 시 트랜잭션 오염 방지)
    if let Some(old_gid) = old_rec.get("body_group").and_then(|v| v.as_u64()) {
        ungroup_if_exists(old_gid);
    }
    if let Some(sleeves) = old_rec.get("sleeves").and_then(|v| v.as_array()) {
        for sl in sleeves {
            if let Some(gid) = sl.get("body_group").and_then(|v| v.as_u64()) {
                ungroup_if_exists(gid);
            }
        }
    }

    // 3) timeline.delete 이후에도 남아 있는 구 바디(예: 사용자 스케치 위 직접 파이프나 구버전/극성 레코드)만 solid.remove 폴백
    let mut candidate_old_bodies: Vec<String> = Vec::new();
    let mut push_cand = |b: &str| {
        if !b.is_empty() && !new_body_set.contains(b) && !candidate_old_bodies.iter().any(|x| x == b) {
            candidate_old_bodies.push(b.to_string());
        }
    };
    if let Some(arr) = old_rec.get("all_bodies").and_then(|v| v.as_array()) {
        for b in arr.iter().filter_map(|v| v.as_str()) {
            push_cand(b);
        }
    }
    if let Some(ob) = old_rec.get("body").and_then(|v| v.as_str()) {
        push_cand(ob);
    }
    if let Some(jb) = old_rec.get("jacket_body").and_then(|v| v.as_str()) {
        push_cand(jb);
    }
    if let Some(pb) = old_rec.get("plus").and_then(|p| p.get("body")).and_then(|v| v.as_str()) {
        push_cand(pb);
    }
    if let Some(mb) = old_rec.get("minus").and_then(|p| p.get("body")).and_then(|v| v.as_str()) {
        push_cand(mb);
    }
    if let Some(brs) = old_rec.get("branches").and_then(|v| v.as_array()) {
        for br in brs {
            if let Some(bb) = br.get("body").and_then(|v| v.as_str()) {
                push_cand(bb);
            }
        }
    }

    let mut removed_bodies: Vec<String> = Vec::new();
    if !candidate_old_bodies.is_empty() {
        let surviving: Vec<String> = if deleted_feature_count > 0 {
            // timeline.delete 이후 실제로 남은 바디만 재확인
            if let Ok(doc2) = run_cmd("document.inspect", json!({ "timeline": false, "bodies": "names" })) {
                let live: HashSet<String> = doc2
                    .get("bodies")
                    .and_then(|v| v.as_array())
                    .map(|arr| {
                        arr.iter()
                            .filter_map(|b| b.as_str().or_else(|| b.get("name").and_then(|v| v.as_str())).map(String::from))
                            .collect()
                    })
                    .unwrap_or_default();
                candidate_old_bodies
                    .into_iter()
                    .filter(|b| live.contains(b))
                    .collect()
            } else {
                Vec::new()
            }
        } else if has_doc_snapshot && !existing_bodies.is_empty() {
            candidate_old_bodies
                .into_iter()
                .filter(|b| existing_bodies.contains(b))
                .collect()
        } else {
            candidate_old_bodies
        };

        if !surviving.is_empty() {
            if run_cmd("solid.remove", json!({ "bodies": surviving })).is_ok() {
                deleted_any = true;
                removed_bodies = surviving;
            }
        }
    }

    (deleted_any, deleted_feature_count, removed_bodies)
}

/// 스케치 곡선 체인(직선 + 이미 필렛된 원호 포함)을 연속 3D 점열로 변환합니다.
fn chain_sketch_curves_with_arcs(
    raw_curves: &[String],
    curve_info: &HashMap<String, SketchCurveInfo>,
) -> Vec<[f64; 3]> {
    let mut seg_pts: Vec<Vec<[f64; 3]>> = Vec::new();
    for cid in raw_curves {
        let Some(ci) = curve_info.get(cid) else { continue };
        let (Some(a), Some(b)) = (ci.start, ci.end) else { continue };
        if !ci.is_straight_line {
            if let Some(center) = ci.center {
                seg_pts.push(sample_3d_arc_points(a, b, center, 8));
                continue;
            }
        }
        seg_pts.push(vec![a, b]);
    }
    if seg_pts.is_empty() {
        return Vec::new();
    }
    if seg_pts.len() == 1 {
        return dedup_preserve_endpoints(&seg_pts[0], 0.3);
    }

    let first = &seg_pts[0];
    let second = &seg_pts[1];
    let f_start = first[0];
    let f_end = *first.last().unwrap();
    let s_start = second[0];
    let s_end = *second.last().unwrap();
    let d_end = dist3(f_end, s_start).min(dist3(f_end, s_end));
    let d_start = dist3(f_start, s_start).min(dist3(f_start, s_end));

    let mut pts: Vec<[f64; 3]> = if d_start < d_end {
        first.iter().rev().copied().collect()
    } else {
        first.clone()
    };

    for seg in &seg_pts[1..] {
        let last = *pts.last().unwrap();
        let sa = seg[0];
        let sb = *seg.last().unwrap();
        let iter_pts: Vec<[f64; 3]> = if dist3(last, sb) < dist3(last, sa) {
            seg.iter().rev().copied().collect()
        } else {
            seg.clone()
        };
        for p in iter_pts {
            if dist3(*pts.last().unwrap(), p) > 0.25 {
                pts.push(p);
            }
        }
    }
    dedup_preserve_endpoints(&pts, 0.3)
}

fn chain_segments_to_polyline(segs: &[([f64; 3], [f64; 3])]) -> Vec<[f64; 3]> {
    if segs.is_empty() {
        return Vec::new();
    }
    if segs.len() == 1 {
        return vec![segs[0].0, segs[0].1];
    }
    let (a0, b0) = segs[0];
    let (a1, b1) = segs[1];
    let d_b0 = dist3(b0, a1).min(dist3(b0, b1));
    let d_a0 = dist3(a0, a1).min(dist3(a0, b1));
    let mut pts = if d_a0 < d_b0 {
        vec![b0, a0]
    } else {
        vec![a0, b0]
    };
    for &(sa, sb) in &segs[1..] {
        let last = *pts.last().unwrap();
        if dist3(last, sb) < dist3(last, sa) {
            if dist3(last, sb) > 0.5 {
                pts.push(sb);
            }
            pts.push(sa);
        } else {
            if dist3(last, sa) > 0.5 {
                pts.push(sa);
            }
            pts.push(sb);
        }
    }
    dedup_preserve_endpoints(&pts, 0.3)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_trimmed_polyline_jacket(
    jacket_poly: &[[f64; 3]],
    req_body: &str,
    jacket_od: f64,
    harness_style: &str,
    tube_wall_mm: f64,
    auto_bend_radius: bool,
    min_bend_r: f64,
    auto_clamp_radius: bool,
    add_clamps: bool,
    clamp_mode: &str,
    clamp_width_mm: f64,
    clamp_thickness_mm: f64,
    run_id: u64,
    tag: &str,
) -> Result<(Value, String, bool, Vec<String>, usize, Vec<u64>, Vec<Value>), PluginError> {
    let mut created_features: Vec<u64> = Vec::new();
    let mut created_sketches: Vec<Value> = Vec::new();
    let sk_name = format!("Harness3D_R{run_id}_{tag}_JacketSk");
    let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
    let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
    let pts_json: Vec<Value> = jacket_poly.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
    let draw_res = run_cmd("sketch.line3d", json!({ "points": pts_json }));
    let fin_res = run_cmd("sketch.finish", json!({}));
    let line_val = draw_res?;
    let fin_val = fin_res?;
    if sk_ref.is_string() {
        if let Some(fin_id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
            sk_ref = fin_id;
        }
    }
    if let Some(sk_id) = sk_ref.as_u64() {
        push_unique_u64(&mut created_features, sk_id);
    }
    push_unique_val(&mut created_sketches, &sk_ref);

    let raw_curves = extract_created_curves_3d(&line_val);
    let (curves, clamped_corners) = if auto_bend_radius && raw_curves.len() >= 2 && raw_curves.len() + 1 == jacket_poly.len() {
        let mut curve_lengths: HashMap<String, f64> = HashMap::new();
        let mut curve_info: HashMap<String, SketchCurveInfo> = HashMap::new();
        for (i, cid) in raw_curves.iter().enumerate() {
            let a = jacket_poly[i];
            let b = jacket_poly[i + 1];
            let len = dist3(a, b);
            curve_lengths.insert(cid.clone(), len);
            curve_info.insert(
                cid.clone(),
                SketchCurveInfo {
                    id: cid.clone(),
                    is_3d: true,
                    is_straight_line: true,
                    is_linked: false,
                    start: Some(a),
                    end: Some(b),
                    center: None,
                    radius: None,
                    approx_length: Some(len),
                },
            );
        }
        apply_bend_fillets(
            &sk_ref,
            &raw_curves,
            min_bend_r,
            auto_clamp_radius,
            &curve_lengths,
            &curve_info,
        )
    } else {
        (raw_curves, 0)
    };

    let (actual_body, hollowed, clamps, pipe_feats, collar_sks) = build_pipe_and_clamps_with_centerline_tracked(
        PipePath::Sketch {
            sketch: &sk_ref,
            curves: &curves,
        },
        Some((jacket_poly, "polyline_fillet")),
        req_body,
        jacket_od,
        harness_style,
        tube_wall_mm,
        add_clamps,
        clamp_mode,
        clamp_width_mm,
        clamp_thickness_mm,
    )?;
    for f in pipe_feats {
        push_unique_u64(&mut created_features, f);
    }
    for s in collar_sks {
        push_unique_val(&mut created_sketches, &s);
    }
    Ok((
        sk_ref,
        actual_body,
        hollowed,
        clamps,
        clamped_corners,
        created_features,
        created_sketches,
    ))
}

/// 비탈피(`strip_jacket == false`) 케이블 본체를 생성하고, 끝단에 전오 JOR/JOY/JOP 단자(`bolt_center` 기준)가
/// 지정된 경우 전선이 볼트 홀·금속 핀 내부를 침범하지 않도록 배럴 입구까지 자동으로 후퇴(Trim) 스윕한 뒤 단자를 부착합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_nonstripped_cable_with_terminals(
    fallback_path: Option<PipePath<'_>>,
    centerline_pts: &[[f64; 3]],
    is_polyline: bool,
    auto_bend_radius: bool,
    min_bend_r: f64,
    auto_clamp_radius: bool,
    req_body: &str,
    run_id: u64,
    tag: &str,
    bundle_od: f64,
    single_core_od: f64,
    harness_style: &str,
    tube_wall_mm: f64,
    add_clamps: bool,
    clamp_mode: &str,
    clamp_width_mm: f64,
    clamp_thickness_mm: f64,
    color_jacket_dark: bool,
    assign_colors: bool,
    attach_terminals: bool,
    term_opts: TerminalOptions<'_>,
) -> Result<BuiltHarnessSolids, PluginError> {
    let rk = if is_polyline { "polyline_fillet" } else { "auto_spline_3d" };
    build_nonstripped_cable_with_terminals_kind(
        fallback_path,
        centerline_pts,
        rk,
        is_polyline,
        auto_bend_radius,
        min_bend_r,
        auto_clamp_radius,
        req_body,
        run_id,
        tag,
        bundle_od,
        single_core_od,
        harness_style,
        tube_wall_mm,
        add_clamps,
        clamp_mode,
        clamp_width_mm,
        clamp_thickness_mm,
        color_jacket_dark,
        assign_colors,
        attach_terminals,
        term_opts,
    )
}

std::thread_local! {
    static ACTIVE_TWIN_POLARIZED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

pub(crate) fn set_active_twin_polarized(enabled: bool) {
    ACTIVE_TWIN_POLARIZED.with(|c| c.set(enabled));
}

fn active_twin_polarized() -> bool {
    ACTIVE_TWIN_POLARIZED.with(|c| c.get())
}

/// v1.19.0: `thread_local!` 빌드 상태(암수·회전각·무외피 2선)를 함수 종료 시 자동 초기화해
/// 동일 WASM 세션 내 다음 명령으로 상태가 누수되지 않도록 보장하는 RAII 가드
pub(crate) struct ActiveBuildStateGuard;

impl ActiveBuildStateGuard {
    pub(crate) fn enter(
        start_gender: &str,
        end_gender: &str,
        start_angle_deg: f64,
        end_angle_deg: f64,
        twin_polarized: bool,
    ) -> Self {
        crate::strip_engine::set_active_conn_genders(start_gender, end_gender);
        crate::strip_engine::set_active_term_angles(start_angle_deg, end_angle_deg);
        set_active_twin_polarized(twin_polarized);
        Self
    }
}

impl Drop for ActiveBuildStateGuard {
    fn drop(&mut self) {
        crate::strip_engine::set_active_conn_genders("auto", "auto");
        crate::strip_engine::set_active_term_angles(0.0, 0.0);
        crate::strip_engine::set_active_core_count(1);
        set_active_twin_polarized(false);
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_nonstripped_cable_with_terminals_kind(
    fallback_path: Option<PipePath<'_>>,
    centerline_pts: &[[f64; 3]],
    route_kind: &str,
    is_polyline: bool,
    auto_bend_radius: bool,
    min_bend_r: f64,
    auto_clamp_radius: bool,
    req_body: &str,
    run_id: u64,
    tag: &str,
    bundle_od: f64,
    single_core_od: f64,
    harness_style: &str,
    tube_wall_mm: f64,
    add_clamps: bool,
    clamp_mode: &str,
    clamp_width_mm: f64,
    clamp_thickness_mm: f64,
    color_jacket_dark: bool,
    assign_colors: bool,
    attach_terminals: bool,
    term_opts: TerminalOptions<'_>,
) -> Result<BuiltHarnessSolids, PluginError> {
    let eff_term_od = bundle_od.max(single_core_od);
    let s_anchor = if term_opts.start_face_normal.is_some() { "bolt_center" } else { term_opts.anchor };
    let e_anchor = if term_opts.end_face_normal.is_some() { "bolt_center" } else { term_opts.anchor };
    let s_lead = if attach_terminals {
        terminal_end_lead_spec_ex(
            term_opts.start_finish,
            term_opts.area_sq,
            eff_term_od,
            term_opts.bolt_size,
            s_anchor,
            term_opts.length_mm,
            term_opts.straight_margin_mm,
        )
    } else {
        TerminalLeadSpec { trim_mm: 0.0, collar_back_mm: 0.0, straight_end_mm: 0.0, active: false }
    };
    let e_lead = if attach_terminals {
        terminal_end_lead_spec_ex(
            term_opts.effective_end(),
            term_opts.area_sq,
            eff_term_od,
            term_opts.bolt_size,
            e_anchor,
            term_opts.length_mm,
            term_opts.straight_margin_mm,
        )
    } else {
        TerminalLeadSpec { trim_mm: 0.0, collar_back_mm: 0.0, straight_end_mm: 0.0, active: false }
    };
    let trim_s = s_lead.trim_mm;
    let trim_e = e_lead.trim_mm;

    let twin_active = active_twin_polarized()
        && centerline_pts.len() >= 2
        && (crate::specs::is_twin_power_connector_finish(term_opts.start_finish)
            || crate::specs::is_twin_power_connector_finish(term_opts.effective_end()))
        && !crate::specs::is_military_connector_finish(term_opts.start_finish)
        && !crate::specs::is_military_connector_finish(term_opts.effective_end());

    let mut built_trimmed: Option<BuiltHarnessSolids> = None;
    if !twin_active && (s_lead.active || e_lead.active) && centerline_pts.len() >= 2 {
        let (samples, cum_s) = sample_centerline_for_kind(centerline_pts, route_kind);
        let frames = compute_bishop_frames(&samples);
        let total_len = cum_s.last().copied().unwrap_or(0.0);
        if total_len > trim_s + trim_e + 4.0 {
            if is_polyline {
                if let Some(jpoly) = trim_polyline_ends(centerline_pts, trim_s, trim_e) {
                    let (jsk, jb, hol, cl, cc, jf, jsks) = build_trimmed_polyline_jacket(
                        &jpoly,
                        req_body,
                        bundle_od,
                        harness_style,
                        tube_wall_mm,
                        auto_bend_radius,
                        min_bend_r,
                        auto_clamp_radius,
                        add_clamps,
                        clamp_mode,
                        clamp_width_mm,
                        clamp_thickness_mm,
                        run_id,
                        tag,
                    )?;
                    let mut all_bodies = vec![jb.clone()];
                    all_bodies.extend(cl.iter().cloned());
                    built_trimmed = Some(BuiltHarnessSolids {
                        primary_body: jb.clone(),
                        jacket_body: Some(jb),
                        jacket_sketch: Some(jsk),
                        cores_sketch: None,
                        start_core_bodies: Vec::new(),
                        end_core_bodies: Vec::new(),
                        terminal_bodies: Vec::new(),
                        marker_sleeve_bodies: Vec::new(),
                        clamps: cl,
                        all_bodies,
                        owned_sketches: jsks,
                        owned_features: jf,
                        hollowed: hol,
                        clamped_corners: cc,
                        cable_curve_pts: Some(jpoly),
                        cable_curve_kind: Some("polyline_fillet".to_string()),
                    });
                }
            } else {
                // 단자 배럴/절연 칼라/페룰 축과 100% 직선 동축으로 정렬된 제어점 B-스플라인 생성
                let t_raw_s = frames.first().map(|f| f.0).unwrap_or([1.0, 0.0, 0.0]);
                let t_raw_e = frames.last().map(|f| f.0).unwrap_or([1.0, 0.0, 0.0]);
                let t_term_s = resolve_terminal_axis(
                    term_opts.start_finish,
                    vec_scale(t_raw_s, -1.0),
                    term_opts.start_face_normal,
                    term_opts.start_exit_dir,
                );
                let t_term_e = resolve_terminal_axis(
                    term_opts.effective_end(),
                    t_raw_e,
                    term_opts.end_face_normal,
                    term_opts.end_exit_dir,
                );
                let dir_s = vec_scale(t_term_s, -1.0);
                let dir_e = vec_scale(t_term_e, -1.0);
                let pipe_r_mm = bundle_od * 0.5;
                // v1.2.6: 중력 자연 안착(control_spline_3d)처럼 이미 단자 스템(Q3/Q3_e)과 바닥 밀착 형상이
                // 완료된 제어점 곡선은 내부 제어점을 그대로 보존해 보스 수축·원호 덮어쓰기를 원천 방지
                let aligned = if route_kind == "control_spline_3d" {
                    build_terminal_aligned_from_control_points(
                        centerline_pts,
                        s_lead,
                        e_lead,
                        dir_s,
                        dir_e,
                        pipe_r_mm,
                    )
                    .or_else(|| {
                        build_terminal_aligned_control_points_with_bend(
                            &samples,
                            &cum_s,
                            &frames,
                            s_lead,
                            e_lead,
                            dir_s,
                            dir_e,
                            min_bend_r,
                        )
                    })
                } else {
                    build_terminal_aligned_control_points_with_bend(
                        &samples,
                        &cum_s,
                        &frames,
                        s_lead,
                        e_lead,
                        dir_s,
                        dir_e,
                        min_bend_r,
                    )
                };
                let (mut jpts, use_ctrl) = match aligned {
                    Some(v) => v,
                    None => (sample_subcurve_points(&samples, &cum_s, &frames, trim_s, total_len - trim_e), false),
                };
                if use_ctrl && jpts.len() >= 4 {
                    let ps = if s_lead.active { 4 } else { 1 };
                    let pe = if e_lead.active { 4 } else { 1 };
                    sanitize_control_points_for_smlib_pipe(&mut jpts, pipe_r_mm, ps, pe);
                }
                if jpts.len() >= 2 {
                    let sk_name = format!("Harness3D_R{run_id}_{tag}_CableSk");
                    let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
                    let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
                    let pts_json: Vec<Value> = jpts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
                    let draw_res = if jpts.len() == 2 {
                        run_cmd("sketch.line3d", json!({ "points": pts_json }))
                    } else if use_ctrl {
                        run_cmd("sketch.spline3d.control_point", json!({ "points": pts_json }))
                    } else {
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
                    let jcurves = extract_created_curves_3d(&crv_val);
                    let jkind_str = if use_ctrl { "control_spline_3d" } else { "auto_spline_3d" };
                    let (jb, hol, cl, mut pf, mut cs) = build_pipe_and_clamps_with_centerline_tracked(
                        PipePath::Sketch {
                            sketch: &sk_ref,
                            curves: &jcurves,
                        },
                        Some((&jpts, jkind_str)),
                        req_body,
                        bundle_od,
                        harness_style,
                        tube_wall_mm,
                        add_clamps,
                        clamp_mode,
                        clamp_width_mm,
                        clamp_thickness_mm,
                    )?;
                    if let Some(sk_id) = sk_ref.as_u64() {
                        push_unique_u64(&mut pf, sk_id);
                    }
                    push_unique_val(&mut cs, &sk_ref);
                    let mut all_bodies = vec![jb.clone()];
                    all_bodies.extend(cl.iter().cloned());
                    built_trimmed = Some(BuiltHarnessSolids {
                        primary_body: jb.clone(),
                        jacket_body: Some(jb),
                        jacket_sketch: Some(sk_ref),
                        cores_sketch: None,
                        start_core_bodies: Vec::new(),
                        end_core_bodies: Vec::new(),
                        terminal_bodies: Vec::new(),
                        marker_sleeve_bodies: Vec::new(),
                        clamps: cl,
                        all_bodies,
                        owned_sketches: cs,
                        owned_features: pf,
                        hollowed: hol,
                        clamped_corners: 0,
                        cable_curve_pts: Some(jpts),
                        cable_curve_kind: Some(if use_ctrl { "control_spline_3d" } else { "auto_spline_3d" }.to_string()),
                    });
                }
            }
        }
    }

    if twin_active {
        // v1.16.0: XT30·XT60·XT90·앤더슨 파워폴 전용 — 외피 없이 극성 2선(+빨강 / -검정) 개별 평행 배선!
        // (상단에서 !twin_active 가드로 가운데 _CableSk 및 회색 파이프 생성을 원천 차단해 찌꺼기가 절대 남지 않음)
        let (raw_samples, raw_cum) = sample_centerline_for_kind(centerline_pts, route_kind);
        let total_len = raw_cum.last().copied().unwrap_or(0.0);
        if total_len > 2.0 && raw_samples.len() >= 2 {
            let s_fin = term_opts.start_finish;
            let e_fin = term_opts.effective_end();
            let xt_ref = if matches!(s_fin, "conn_xt30" | "conn_xt60" | "conn_xt90") {
                Some(s_fin)
            } else if matches!(e_fin, "conn_xt30" | "conn_xt60" | "conn_xt90") {
                Some(e_fin)
            } else {
                None
            };
            let s_trim = if crate::specs::is_twin_power_connector_finish(s_fin) {
                (crate::specs::builtin_connector_profile_mm(s_fin).1 - 2.0).max(0.0)
            } else {
                0.0
            }
            .min(total_len * 0.35);
            let e_trim = if crate::specs::is_twin_power_connector_finish(e_fin) {
                (crate::specs::builtin_connector_profile_mm(e_fin).1 - 2.0).max(0.0)
            } else {
                0.0
            }
            .min(total_len * 0.35);
            let s_lo = s_trim;
            let s_hi = (total_len - e_trim).max(s_lo + 2.0);
            let n_steps = ((s_hi - s_lo) / 6.0).ceil().clamp(8.0, 36.0) as usize;
            let s_is_xt_sz = matches!(s_fin, "conn_xt30" | "conn_xt60" | "conn_xt90");
            let e_is_xt_sz = matches!(e_fin, "conn_xt30" | "conn_xt60" | "conn_xt90");
            let wire_od = if let Some(xf) = xt_ref {
                let (_, _, _, bh_s, _) = crate::specs::xt_connector_dims_mm(xf);
                let bh_min = if s_is_xt_sz && e_is_xt_sz {
                    bh_s.min(crate::specs::xt_connector_dims_mm(e_fin).3)
                } else {
                    bh_s
                };
                let max_w = (bh_min * 0.62).clamp(2.2, 5.2);
                single_core_od.clamp(1.6, max_w)
            } else {
                single_core_od.max(1.5)
            };
            let snug_half = wire_od * 0.50;
            // v1.19.0: 양단 개별 핀 간격(XT30↔XT90 혼합 시 각각 5.0/2 vs 8.0/2 일치, 비XT 단자는 snug_half로 수렴!)
            let sep_for_end = |fin: &str| -> f64 {
                if matches!(fin, "conn_xt30" | "conn_xt60" | "conn_xt90") {
                    crate::specs::xt_connector_dims_mm(fin).4 * 0.5
                } else if fin == "conn_anderson" {
                    (wire_od * 0.56).max(1.8)
                } else {
                    snug_half
                }
            };
            let half_sep_s = sep_for_end(s_fin);
            let half_sep_e = sep_for_end(e_fin);
            // v1.17.0: 양단 XT30/60/90 회전각(start_term_angle_deg → end_term_angle_deg) 부드러운 twist slerp 보간!
            let init_t = vec_norm(vec_sub(raw_samples[1], raw_samples[0])).unwrap_or([0.0, 0.0, 1.0]);
            let s_is_xt = matches!(s_fin, "conn_xt30" | "conn_xt60" | "conn_xt90");
            let e_is_xt = matches!(e_fin, "conn_xt30" | "conn_xt60" | "conn_xt90");
            let s_ang = crate::strip_engine::active_term_angle_deg(true);
            let e_ang = crate::strip_engine::active_term_angle_deg(false);
            let xt_angle_start = if s_is_xt { s_ang } else { e_ang };
            let mut u_xt = crate::strip_engine::xt_wide_axis_deg(vec_scale(init_t, -1.0), xt_angle_start);
            let mut prev_u = u_xt;
            let mut all_bodies: Vec<String> = Vec::new();
            let mut owned_sketches: Vec<Value> = Vec::new();
            let mut owned_features: Vec<u64> = Vec::new();
            let mut primary_body = String::new();
            let mut sample_ts: Vec<[f64; 3]> = Vec::with_capacity(n_steps + 1);
            let mut sample_us: Vec<[f64; 3]> = (0..=n_steps)
                .map(|k| {
                    let s = s_lo + (s_hi - s_lo) * (k as f64) / (n_steps as f64);
                    let mut idx = 0usize;
                    while idx + 1 < raw_cum.len() && raw_cum[idx + 1] < s {
                        idx += 1;
                    }
                    let ni = (idx + 1).min(raw_samples.len() - 1);
                    let tang = vec_norm(vec_sub(raw_samples[ni], raw_samples[idx])).unwrap_or(init_t);
                    sample_ts.push(tang);
                    let proj = vec_sub(prev_u, vec_scale(tang, vec_dot(prev_u, tang)));
                    u_xt = vec_norm(proj).unwrap_or(prev_u);
                    prev_u = u_xt;
                    u_xt
                })
                .collect();
            if e_is_xt && sample_us.len() >= 2 {
                let end_tang = sample_ts[n_steps];
                let u_end_raw = crate::strip_engine::xt_wide_axis_deg(end_tang, e_ang);
                let u_end_tgt = vec_norm(vec_sub(u_end_raw, vec_scale(end_tang, vec_dot(u_end_raw, end_tang))))
                    .unwrap_or(sample_us[n_steps]);
                let cross_z = vec_dot(vec_cross(sample_us[n_steps], u_end_tgt), end_tang);
                let dot_z = vec_dot(sample_us[n_steps], u_end_tgt).clamp(-1.0, 1.0);
                let delta_rad = cross_z.atan2(dot_z);
                if delta_rad.abs() > 1e-3 {
                    let span_len = s_hi - s_lo;
                    for k in 0..=n_steps {
                        let w = if !s_is_xt {
                            // 시작단이 XT가 아니면 전체 구간을 끝단 극성축에 고정(불필요한 비틀림 없음)
                            1.0
                        } else if span_len <= 20.0 {
                            0.0
                        } else {
                            let s = s_lo + span_len * (k as f64) / (n_steps as f64);
                            let pad = 6.0_f64.min(span_len * 0.2);
                            let raw_t = ((s - (s_lo + pad)) / (span_len - 2.0 * pad).max(1.0)).clamp(0.0, 1.0);
                            raw_t * raw_t * (3.0 - 2.0 * raw_t)
                        };
                        if w > 1e-5 {
                            sample_us[k] = vec_norm(rotate_vec_around_unit_axis(
                                sample_us[k],
                                sample_ts[k],
                                (delta_rad * w).to_degrees(),
                            ))
                            .unwrap_or(sample_us[k]);
                        }
                    }
                }
            }
            // v1.19.0: 평평한 쪽(-x_ax) = + 빨강(Pos_Red), 모따기 쪽(+x_ax) = - 검정(Neg_Blk)
            // 본선 구간은 두 선이 빈틈 없이 밀착(snug_half), 양단 커넥터 부트 근처(14mm)에서만 각 단의 실제 핀 간격으로 부드럽게 맞춤!
            let flare_dist = 14.0_f64;
            for (sgn, suf, hex) in [(-1.0_f64, "Pos_Red", "#dc2626"), (1.0_f64, "Neg_Blk", "#111827")] {
                let mut wpts: Vec<[f64; 3]> = Vec::with_capacity(n_steps + 1);
                for k in 0..=n_steps {
                    let s = s_lo + (s_hi - s_lo) * (k as f64) / (n_steps as f64);
                    let mut idx = 0usize;
                    while idx + 1 < raw_cum.len() && raw_cum[idx + 1] < s {
                        idx += 1;
                    }
                    let ni = (idx + 1).min(raw_samples.len() - 1);
                    let den = (raw_cum[ni] - raw_cum[idx]).max(1e-6);
                    let lt = ((s - raw_cum[idx]) / den).clamp(0.0, 1.0);
                    let pm = [
                        raw_samples[idx][0] + (raw_samples[ni][0] - raw_samples[idx][0]) * lt,
                        raw_samples[idx][1] + (raw_samples[ni][1] - raw_samples[idx][1]) * lt,
                        raw_samples[idx][2] + (raw_samples[ni][2] - raw_samples[idx][2]) * lt,
                    ];
                    let d_s = s - s_lo;
                    let d_e = s_hi - s;
                    let flare_fn = |d: f64| -> f64 {
                        if d < flare_dist {
                            let t = 1.0 - (d / flare_dist);
                            t * t * (3.0 - 2.0 * t)
                        } else {
                            0.0
                        }
                    };
                    let cur_sep = snug_half
                        + (half_sep_s - snug_half) * flare_fn(d_s)
                        + (half_sep_e - snug_half) * flare_fn(d_e);
                    wpts.push(vec_add(pm, vec_scale(sample_us[k], sgn * cur_sep)));
                }
                let prot_w = if wpts.len() >= 10 { 3 } else if wpts.len() >= 6 { 2 } else { 1 };
                sanitize_control_points_for_smlib_pipe(&mut wpts, wire_od * 0.5, prot_w, prot_w);
                let sk_nm = format!("Harness3D_R{run_id}_{tag}_{suf}_Sk");
                let rollback_twin = |extra_sk: Option<&Value>, feats: &[u64], bodies: &[String]| {
                    let mut del_f: Vec<u64> = feats.to_vec();
                    if let Some(sk) = extra_sk.and_then(|v| v.as_u64()) {
                        if !del_f.contains(&sk) {
                            del_f.push(sk);
                        }
                    }
                    if !del_f.is_empty() {
                        let _ = run_cmd("timeline.delete", json!({ "features": del_f }));
                    }
                    if !bodies.is_empty() {
                        let _ = run_cmd("solid.remove", json!({ "bodies": bodies }));
                    }
                };
                let sk_res = match run_cmd("sketch.create3d", json!({ "name": sk_nm })) {
                    Ok(v) => v,
                    Err(e) => {
                        rollback_twin(None, &owned_features, &all_bodies);
                        return Err(e);
                    }
                };
                let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_nm));
                let wpts_j: Vec<Value> = wpts.iter().map(|q| json!([q[0], q[1], q[2]])).collect();
                let sp_res = match run_cmd("sketch.spline3d.control_point", json!({ "points": wpts_j })) {
                    Ok(v) => v,
                    Err(e) => {
                        rollback_twin(Some(&sk_ref), &owned_features, &all_bodies);
                        return Err(e);
                    }
                };
                let curves = extract_created_curves_3d(&sp_res);
                let fin_res = match run_cmd("sketch.finish", json!({})) {
                    Ok(v) => v,
                    Err(e) => {
                        rollback_twin(Some(&sk_ref), &owned_features, &all_bodies);
                        return Err(e);
                    }
                };
                if sk_ref.is_string() {
                    if let Some(fid) = extract_scalar_sketch_ref(&fin_res).filter(|v| v.is_number()) {
                        sk_ref = fid;
                    }
                }
                let bname = format!("Harness_R{run_id}_{tag}_{suf}");
                let p_first = run_cmd(
                    "solid.pipe",
                    json!({
                        "path_sketch": sk_ref,
                        "path": curves,
                        "diameter": mm_expr(wire_od),
                        "operation": "new",
                        "body_name": bname,
                        "name": format!("{bname} Pipe")
                    }),
                );
                let p_res = match p_first {
                    Ok(ok) => {
                        if let Some(sk_id) = sk_ref.as_u64() {
                            push_unique_u64(&mut owned_features, sk_id);
                        }
                        push_unique_val(&mut owned_sketches, &sk_ref);
                        ok
                    }
                    Err(e) if {
                        let m = format!("{e:?}");
                        wpts.len() >= 4 && (m.contains("NonMonotonic") || m.contains("CurveCusp") || m.contains("SMLib sweep"))
                    } => {
                        if let Some(old_id) = sk_ref.as_u64() {
                            let _ = run_cmd("timeline.delete", json!({ "features": [old_id] }));
                        }
                        let nw = wpts.len();
                        let prot_r = if nw >= 10 { 3 } else if nw >= 6 { 2 } else { 1 };
                        if nw > prot_r * 2 {
                            for _ in 0..4 {
                                let prev = wpts.clone();
                                // 양단 부트 내부·직후 제어점(0..prot_r, nw-prot_r..nw)을 고정해
                                // 한쪽 선만 부트 옆면으로 꺾이는 현상을 원천 차단!
                                for i in prot_r..(nw - prot_r) {
                                    for c in 0..3 {
                                        wpts[i][c] = prev[i][c] * 0.50 + (prev[i - 1][c] + prev[i + 1][c]) * 0.25;
                                    }
                                }
                            }
                        }
                        sanitize_control_points_for_smlib_pipe(&mut wpts, wire_od * 0.5, prot_r, prot_r);
                        let sk_nm2 = format!("Harness3D_R{run_id}_{tag}_{suf}_FixSk");
                        let sk_res2 = match run_cmd("sketch.create3d", json!({ "name": sk_nm2 })) {
                            Ok(v) => v,
                            Err(e2) => {
                                rollback_twin(None, &owned_features, &all_bodies);
                                return Err(e2);
                            }
                        };
                        let mut sk_ref2 = extract_scalar_sketch_ref(&sk_res2).unwrap_or_else(|| json!(sk_nm2));
                        let wpts_j2: Vec<Value> = wpts.iter().map(|q| json!([q[0], q[1], q[2]])).collect();
                        let sp_res2 = match run_cmd("sketch.spline3d.control_point", json!({ "points": wpts_j2 })) {
                            Ok(v) => v,
                            Err(e2) => {
                                rollback_twin(Some(&sk_ref2), &owned_features, &all_bodies);
                                return Err(e2);
                            }
                        };
                        let curves2 = extract_created_curves_3d(&sp_res2);
                        let fin_res2 = match run_cmd("sketch.finish", json!({})) {
                            Ok(v) => v,
                            Err(e2) => {
                                rollback_twin(Some(&sk_ref2), &owned_features, &all_bodies);
                                return Err(e2);
                            }
                        };
                        if sk_ref2.is_string() {
                            if let Some(fid) = extract_scalar_sketch_ref(&fin_res2).filter(|v| v.is_number()) {
                                sk_ref2 = fid;
                            }
                        }
                        let pipe2 = run_cmd(
                            "solid.pipe",
                            json!({
                                "path_sketch": sk_ref2,
                                "path": curves2,
                                "diameter": mm_expr(wire_od),
                                "operation": "new",
                                "body_name": bname,
                                "name": format!("{bname} Pipe")
                            }),
                        );
                        match pipe2 {
                            Ok(ok) => {
                                if let Some(sk_id) = sk_ref2.as_u64() {
                                    push_unique_u64(&mut owned_features, sk_id);
                                }
                                push_unique_val(&mut owned_sketches, &sk_ref2);
                                ok
                            }
                            Err(e2) => {
                                rollback_twin(Some(&sk_ref2), &owned_features, &all_bodies);
                                return Err(e2);
                            }
                        }
                    }
                    Err(e) => {
                        rollback_twin(Some(&sk_ref), &owned_features, &all_bodies);
                        return Err(e);
                    }
                };
                if let Some(fid) = p_res.get("feature").and_then(|v| v.as_u64()) {
                    push_unique_u64(&mut owned_features, fid);
                }
                let actual = p_res
                    .get("created_bodies")
                    .and_then(|v| v.as_array())
                    .and_then(|a| a.first())
                    .and_then(|v| v.as_str())
                    .unwrap_or(&bname)
                    .to_string();
                let _ = run_cmd("appearance.assign", json!({ "bodies": [&actual], "color": hex }));
                if primary_body.is_empty() {
                    primary_body = actual.clone();
                }
                all_bodies.push(actual);
            }
            let mut b = BuiltHarnessSolids {
                primary_body,
                jacket_body: None,
                jacket_sketch: owned_sketches.first().cloned(),
                cores_sketch: None,
                start_core_bodies: Vec::new(),
                end_core_bodies: Vec::new(),
                terminal_bodies: Vec::new(),
                marker_sleeve_bodies: Vec::new(),
                clamps: Vec::new(),
                all_bodies,
                owned_sketches,
                owned_features,
                hollowed: false,
                clamped_corners: 0,
                cable_curve_pts: Some(centerline_pts.to_vec()),
                cable_curve_kind: Some(route_kind.to_string()),
            };
            if term_opts.any_enabled() {
                attach_direct_terminals_if_requested(
                    &mut b,
                    centerline_pts,
                    is_polyline,
                    run_id,
                    bundle_od.max(single_core_od),
                    assign_colors,
                    term_opts,
                )?;
            }
            return Ok(b);
        }
    }

    let mut b = if let Some(bt) = built_trimmed {
        bt
    } else if let Some(fp) = fallback_path {
        let cl_opt = (centerline_pts.len() >= 2).then_some((centerline_pts, route_kind));
        let (actual_body, hollowed, clamps_created, pipe_feats, collar_sks) = build_pipe_and_clamps_with_centerline_tracked(
            fp,
            cl_opt,
            req_body,
            bundle_od,
            harness_style,
            tube_wall_mm,
            add_clamps,
            clamp_mode,
            clamp_width_mm,
            clamp_thickness_mm,
        )?;
        let mut all_bodies = vec![actual_body.clone()];
        all_bodies.extend(clamps_created.iter().cloned());
        BuiltHarnessSolids {
            primary_body: actual_body.clone(),
            jacket_body: Some(actual_body),
            jacket_sketch: None,
            cores_sketch: None,
            start_core_bodies: Vec::new(),
            end_core_bodies: Vec::new(),
            terminal_bodies: Vec::new(),
            marker_sleeve_bodies: Vec::new(),
            clamps: clamps_created,
            all_bodies,
            owned_sketches: collar_sks,
            owned_features: pipe_feats,
            hollowed,
            clamped_corners: 0,
            cable_curve_pts: Some(centerline_pts.to_vec()),
            cable_curve_kind: Some(route_kind.to_string()),
        }
    } else if is_polyline {
        let (jsk, jb, hol, cl, cc, jf, jsks) = build_trimmed_polyline_jacket(
            centerline_pts,
            req_body,
            bundle_od,
            harness_style,
            tube_wall_mm,
            auto_bend_radius,
            min_bend_r,
            auto_clamp_radius,
            add_clamps,
            clamp_mode,
            clamp_width_mm,
            clamp_thickness_mm,
            run_id,
            tag,
        )?;
        let mut all_bodies = vec![jb.clone()];
        all_bodies.extend(cl.iter().cloned());
        BuiltHarnessSolids {
            primary_body: jb.clone(),
            jacket_body: Some(jb),
            jacket_sketch: Some(jsk),
            cores_sketch: None,
            start_core_bodies: Vec::new(),
            end_core_bodies: Vec::new(),
            terminal_bodies: Vec::new(),
            marker_sleeve_bodies: Vec::new(),
            clamps: cl,
            all_bodies,
            owned_sketches: jsks,
            owned_features: jf,
            hollowed: hol,
            clamped_corners: cc,
            cable_curve_pts: Some(centerline_pts.to_vec()),
            cable_curve_kind: Some("polyline_fillet".to_string()),
        }
    } else {
        let sk_name = format!("Harness3D_R{run_id}_{tag}_CableSk");
        let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let pts_json: Vec<Value> = centerline_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
        let draw_res = if centerline_pts.len() == 2 {
            run_cmd("sketch.line3d", json!({ "points": pts_json }))
        } else if route_kind == "control_spline_3d" {
            run_cmd("sketch.spline3d.control_point", json!({ "points": pts_json }))
        } else {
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
        let (actual_body, hollowed, cl, mut pipe_feats, mut collar_sks) = build_pipe_and_clamps_with_centerline_tracked(
            PipePath::Sketch {
                sketch: &sk_ref,
                curves: &curves,
            },
            Some((centerline_pts, route_kind)),
            req_body,
            bundle_od,
            harness_style,
            tube_wall_mm,
            add_clamps,
            clamp_mode,
            clamp_width_mm,
            clamp_thickness_mm,
        )?;
        if let Some(sk_id) = sk_ref.as_u64() {
            push_unique_u64(&mut pipe_feats, sk_id);
        }
        push_unique_val(&mut collar_sks, &sk_ref);
        let mut all_bodies = vec![actual_body.clone()];
        all_bodies.extend(cl.iter().cloned());
        BuiltHarnessSolids {
            primary_body: actual_body.clone(),
            jacket_body: Some(actual_body),
            jacket_sketch: Some(sk_ref),
            cores_sketch: None,
            start_core_bodies: Vec::new(),
            end_core_bodies: Vec::new(),
            terminal_bodies: Vec::new(),
            marker_sleeve_bodies: Vec::new(),
            clamps: cl,
            all_bodies,
            owned_sketches: collar_sks,
            owned_features: pipe_feats,
            hollowed,
            clamped_corners: 0,
            cable_curve_pts: Some(centerline_pts.to_vec()),
            cable_curve_kind: Some(route_kind.to_string()),
        }
    };

    if color_jacket_dark && assign_colors {
        if let Some(ref jb) = b.jacket_body {
            let _ = run_cmd(
                "appearance.assign",
                json!({ "bodies": [jb], "color": JACKET_COLOR_HEX }),
            );
        }
    }

    if attach_terminals && centerline_pts.len() >= 2 {
        attach_direct_terminals_if_requested(
            &mut b,
            centerline_pts,
            is_polyline,
            run_id,
            eff_term_od,
            assign_colors,
            term_opts,
        )?;
    }
    Ok(b)
}

/// 비탈피(`strip_jacket == false`) 단심/다심 전력 케이블의 시작점·끝점에 전오 JOR 링단자·JOP/JOV 핀단자·JOY Y-단자·페룰을 자동 부착합니다.
pub(crate) fn attach_direct_terminals_if_requested(
    built: &mut BuiltHarnessSolids,
    centerline_pts: &[[f64; 3]],
    is_polyline: bool,
    run_id: u64,
    single_core_od: f64,
    assign_colors: bool,
    term_opts: TerminalOptions<'_>,
) -> Result<(), PluginError> {
    if !term_opts.any_enabled() || centerline_pts.len() < 2 {
        return Ok(());
    }
    let (samples, cum_s) = sample_centerline(centerline_pts, is_polyline);
    let frames = compute_bishop_frames(&samples);
    let tout = build_direct_end_terminals(
        &samples,
        &cum_s,
        &frames,
        run_id,
        single_core_od,
        assign_colors,
        term_opts,
    )?;
    if tout.cores_sketch.is_some() {
        built.cores_sketch = tout.cores_sketch.clone();
    }
    if let Some(ref csk) = tout.cores_sketch {
        push_unique_val(&mut built.owned_sketches, csk);
    }
    for esk in &tout.extra_sketches {
        push_unique_val(&mut built.owned_sketches, esk);
    }
    for f in tout.created_features {
        push_unique_u64(&mut built.owned_features, f);
    }
    for tb in tout.terminal_bodies {
        if !built.all_bodies.contains(&tb) {
            built.all_bodies.push(tb.clone());
        }
        built.terminal_bodies.push(tb);
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_stripped_from_points(
    centerline_pts: &[[f64; 3]],
    is_polyline: bool,
    auto_bend_radius: bool,
    min_bend_r: f64,
    auto_clamp_radius: bool,
    run_id: u64,
    tag: &str,
    jacket_od: f64,
    single_core_od: f64,
    wire_count: u32,
    harness_style: &str,
    tube_wall_mm: f64,
    strip_start_mm: f64,
    strip_end_mm: f64,
    strip_spread_mm: f64,
    assign_colors: bool,
    term_opts: TerminalOptions<'_>,
    add_marker_sleeves: bool,
    add_clamps: bool,
    clamp_mode: &str,
    clamp_width_mm: f64,
    clamp_thickness_mm: f64,
) -> Result<BuiltHarnessSolids, PluginError> {
    let kind = if is_polyline { "polyline_fillet" } else { "auto_spline_3d" };
    build_stripped_from_points_kind(
        centerline_pts,
        kind,
        auto_bend_radius,
        min_bend_r,
        auto_clamp_radius,
        run_id,
        tag,
        jacket_od,
        single_core_od,
        wire_count,
        harness_style,
        tube_wall_mm,
        strip_start_mm,
        strip_end_mm,
        strip_spread_mm,
        assign_colors,
        term_opts,
        add_marker_sleeves,
        add_clamps,
        clamp_mode,
        clamp_width_mm,
        clamp_thickness_mm,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_stripped_from_points_kind(
    centerline_pts: &[[f64; 3]],
    route_kind: &str,
    auto_bend_radius: bool,
    min_bend_r: f64,
    auto_clamp_radius: bool,
    run_id: u64,
    tag: &str,
    jacket_od: f64,
    single_core_od: f64,
    wire_count: u32,
    harness_style: &str,
    tube_wall_mm: f64,
    strip_start_mm: f64,
    strip_end_mm: f64,
    strip_spread_mm: f64,
    assign_colors: bool,
    term_opts: TerminalOptions<'_>,
    add_marker_sleeves: bool,
    add_clamps: bool,
    clamp_mode: &str,
    clamp_width_mm: f64,
    clamp_thickness_mm: f64,
) -> Result<BuiltHarnessSolids, PluginError> {
    let is_polyline = route_kind == "polyline_fillet";
    let (samples, cum_s) = sample_centerline_for_kind(centerline_pts, route_kind);
    let frames = compute_bishop_frames(&samples);
    let total_len = cum_s.last().copied().unwrap_or(0.0);
    let s_start = strip_start_mm.max(0.0);
    let s_end = strip_end_mm.max(0.0);
    let direct_s = s_start <= 0.2
        && !term_opts.start_finish.is_empty()
        && term_opts.start_finish != "none";
    let direct_e = s_end <= 0.2
        && !term_opts.effective_end().is_empty()
        && term_opts.effective_end() != "none";
    let eff_dir_od = jacket_od.max(single_core_od);
    let direct_s_lead = if direct_s {
        terminal_end_lead_spec_ex(
            term_opts.start_finish,
            term_opts.area_sq,
            eff_dir_od,
            term_opts.bolt_size,
            if term_opts.start_face_normal.is_some() { "bolt_center" } else { term_opts.anchor },
            term_opts.length_mm,
            term_opts.straight_margin_mm,
        )
    } else {
        TerminalLeadSpec { trim_mm: 0.0, collar_back_mm: 0.0, straight_end_mm: 0.0, active: false }
    };
    let direct_e_lead = if direct_e {
        terminal_end_lead_spec_ex(
            term_opts.effective_end(),
            term_opts.area_sq,
            eff_dir_od,
            term_opts.bolt_size,
            if term_opts.end_face_normal.is_some() { "bolt_center" } else { term_opts.anchor },
            term_opts.length_mm,
            term_opts.straight_margin_mm,
        )
    } else {
        TerminalLeadSpec { trim_mm: 0.0, collar_back_mm: 0.0, straight_end_mm: 0.0, active: false }
    };
    let direct_trim_s = direct_s_lead.trim_mm;
    let direct_trim_e = direct_e_lead.trim_mm;
    let j_s0 = s_start.max(direct_trim_s);
    let j_e_trim = s_end.max(direct_trim_e);
    let s1 = (total_len - j_e_trim).max(0.0);

    let mut jacket_body: Option<String> = None;
    let mut jacket_sketch: Option<Value> = None;
    let mut jacket_curve_pts: Option<Vec<[f64; 3]>> = None;
    let mut jacket_curve_kind: Option<String> = None;
    let mut hollowed = false;
    let mut clamps: Vec<String> = Vec::new();
    let mut clamped_corners = 0usize;
    let mut owned_sketches: Vec<Value> = Vec::new();
    let mut owned_features: Vec<u64> = Vec::new();

    if s1 - j_s0 >= 2.0 {
        let req_jacket = format!("Harness_R{run_id}_{tag}_Jacket");
        if is_polyline {
            if let Some(jpoly) = trim_polyline_ends(centerline_pts, j_s0, j_e_trim) {
                let (jsk, jb, hol, cl, cc, jf, jsks) = build_trimmed_polyline_jacket(
                    &jpoly,
                    &req_jacket,
                    jacket_od,
                    harness_style,
                    tube_wall_mm,
                    auto_bend_radius,
                    min_bend_r,
                    auto_clamp_radius,
                    add_clamps,
                    clamp_mode,
                    clamp_width_mm,
                    clamp_thickness_mm,
                    run_id,
                    tag,
                )?;
                jacket_sketch = Some(jsk);
                jacket_body = Some(jb);
                jacket_curve_pts = Some(jpoly);
                jacket_curve_kind = Some("polyline_fillet".to_string());
                hollowed = hol;
                clamps = cl;
                clamped_corners = cc;
                for f in jf {
                    push_unique_u64(&mut owned_features, f);
                }
                for s in jsks {
                    push_unique_val(&mut owned_sketches, &s);
                }
            }
        } else {
            let (jpts, use_ctrl) = if direct_s_lead.active || direct_e_lead.active {
                let t_raw_s = frames.first().map(|f| f.0).unwrap_or([1.0, 0.0, 0.0]);
                let t_raw_e = frames.last().map(|f| f.0).unwrap_or([1.0, 0.0, 0.0]);
                let dir_s = vec_scale(
                    resolve_terminal_axis(
                        term_opts.start_finish,
                        vec_scale(t_raw_s, -1.0),
                        term_opts.start_face_normal,
                        term_opts.start_exit_dir,
                    ),
                    -1.0,
                );
                let dir_e = vec_scale(
                    resolve_terminal_axis(
                        term_opts.effective_end(),
                        t_raw_e,
                        term_opts.end_face_normal,
                        term_opts.end_exit_dir,
                    ),
                    -1.0,
                );
                if direct_s_lead.active && direct_e_lead.active {
                    build_terminal_aligned_control_points_with_bend(
                        &samples, &cum_s, &frames, direct_s_lead, direct_e_lead, dir_s, dir_e, min_bend_r,
                    )
                    .unwrap_or_else(|| (sample_subcurve_points(&samples, &cum_s, &frames, j_s0, s1), false))
                } else {
                    let sub = sample_subcurve_points(
                        &samples,
                        &cum_s,
                        &frames,
                        if direct_s_lead.active { 0.0 } else { j_s0 },
                        if direct_e_lead.active { total_len } else { s1 },
                    );
                    let (sub_s, sub_c) = sample_centerline(&sub, false);
                    let sub_f = compute_bishop_frames(&sub_s);
                    let inactive = TerminalLeadSpec { trim_mm: 0.0, collar_back_mm: 0.0, straight_end_mm: 0.0, active: false };
                    build_terminal_aligned_control_points_with_bend(
                        &sub_s,
                        &sub_c,
                        &sub_f,
                        if direct_s_lead.active { direct_s_lead } else { inactive },
                        if direct_e_lead.active { direct_e_lead } else { inactive },
                        dir_s,
                        dir_e,
                        min_bend_r,
                    )
                    .unwrap_or_else(|| (sample_subcurve_points(&samples, &cum_s, &frames, j_s0, s1), false))
                }
            } else {
                (sample_subcurve_points(&samples, &cum_s, &frames, j_s0, s1), false)
            };
            if jpts.len() >= 2 {
                let sk_name = format!("Harness3D_R{run_id}_{tag}_JacketSk");
                let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
                let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
                let pts_json: Vec<Value> = jpts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
                let draw_res = if jpts.len() == 2 {
                    run_cmd("sketch.line3d", json!({ "points": pts_json }))
                } else if use_ctrl {
                    run_cmd("sketch.spline3d.control_point", json!({ "points": pts_json }))
                } else {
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
                if let Some(sk_id) = sk_ref.as_u64() {
                    push_unique_u64(&mut owned_features, sk_id);
                }
                push_unique_val(&mut owned_sketches, &sk_ref);

                let jcurves = extract_created_curves_3d(&crv_val);
                let jkind_str = if use_ctrl { "control_spline_3d" } else { "auto_spline_3d" };
                let (jb, hol, cl, pf, cs) = build_pipe_and_clamps_with_centerline_tracked(
                    PipePath::Sketch {
                        sketch: &sk_ref,
                        curves: &jcurves,
                    },
                    Some((&jpts, jkind_str)),
                    &req_jacket,
                    jacket_od,
                    harness_style,
                    tube_wall_mm,
                    add_clamps,
                    clamp_mode,
                    clamp_width_mm,
                    clamp_thickness_mm,
                )?;
                for f in pf {
                    push_unique_u64(&mut owned_features, f);
                }
                for s in cs {
                    push_unique_val(&mut owned_sketches, &s);
                }
                jacket_sketch = Some(sk_ref);
                jacket_body = Some(jb);
                jacket_curve_pts = Some(jpts);
                jacket_curve_kind = Some(if use_ctrl { "control_spline_3d" } else { "auto_spline_3d" }.to_string());
                hollowed = hol;
                clamps = cl;
            }
        }
    } else {
        log_msg(
            Level::Warn,
            &format!(
                "[Harness-Strip] 양단 탈피 합({:.1}mm)이 전체 경로 길이({total_len:.1}mm) 이상이어서 외피를 생략하고 내부 심선만 생성합니다.",
                s_start + s_end
            ),
        );
    }

    let cores_out = build_stripped_cores_and_colors(
        &samples,
        &cum_s,
        &frames,
        run_id,
        wire_count,
        single_core_od,
        jacket_od,
        s_start,
        s_end,
        strip_spread_mm,
        assign_colors,
        jacket_body.as_deref(),
        term_opts,
        add_marker_sleeves,
    )?;

    for f in cores_out.created_features {
        push_unique_u64(&mut owned_features, f);
    }
    if let Some(ref csk) = cores_out.cores_sketch {
        push_unique_val(&mut owned_sketches, csk);
    }
    for esk in &cores_out.extra_sketches {
        push_unique_val(&mut owned_sketches, esk);
    }

    let mut all_bodies: Vec<String> = Vec::new();
    if let Some(ref jb) = jacket_body {
        all_bodies.push(jb.clone());
    }
    all_bodies.extend(cores_out.start_core_bodies.iter().cloned());
    all_bodies.extend(cores_out.end_core_bodies.iter().cloned());
    all_bodies.extend(cores_out.terminal_bodies.iter().cloned());
    all_bodies.extend(cores_out.marker_sleeve_bodies.iter().cloned());
    all_bodies.extend(clamps.iter().cloned());

    let primary_body = jacket_body
        .clone()
        .or_else(|| cores_out.start_core_bodies.first().cloned())
        .or_else(|| cores_out.end_core_bodies.first().cloned())
        .unwrap_or_else(|| format!("Harness_R{run_id}_{tag}"));

    let mut built_out = BuiltHarnessSolids {
        primary_body,
        jacket_body,
        jacket_sketch,
        cores_sketch: cores_out.cores_sketch,
        start_core_bodies: cores_out.start_core_bodies,
        end_core_bodies: cores_out.end_core_bodies,
        terminal_bodies: cores_out.terminal_bodies,
        marker_sleeve_bodies: cores_out.marker_sleeve_bodies,
        clamps,
        all_bodies,
        owned_sketches,
        owned_features,
        hollowed,
        clamped_corners,
        cable_curve_pts: jacket_curve_pts,
        cable_curve_kind: jacket_curve_kind,
    };

    if direct_s || direct_e {
        let dir_opts = TerminalOptions {
            start_finish: if direct_s { term_opts.start_finish } else { "none" },
            end_finish: if direct_e { term_opts.effective_end() } else { "none" },
            length_mm: term_opts.length_mm,
            area_sq: term_opts.area_sq,
            bolt_size: term_opts.bolt_size,
            orient: term_opts.orient,
            anchor: term_opts.anchor,
            start_face_normal: term_opts.start_face_normal,
            end_face_normal: term_opts.end_face_normal,
            start_exit_dir: term_opts.start_exit_dir,
            end_exit_dir: term_opts.end_exit_dir,
            multi_core_mode: term_opts.multi_core_mode,
            start_core_finishes: term_opts.start_core_finishes,
            end_core_finishes: term_opts.end_core_finishes,
            start_core_targets: term_opts.start_core_targets,
            end_core_targets: term_opts.end_core_targets,
            straight_margin_mm: term_opts.straight_margin_mm,
        };
        attach_direct_terminals_if_requested(
            &mut built_out,
            centerline_pts,
            is_polyline,
            run_id,
            single_core_od,
            assign_colors,
            dir_opts,
        )?;
    }

    Ok(built_out)
}

pub(crate) struct EndMountResolved {
    pub(crate) wire_anchor: Option<[f64; 3]>,
    pub(crate) mount_point: Option<[f64; 3]>,
    pub(crate) forced_stub_dir: Option<[f64; 3]>,
    pub(crate) min_stub_len: f64,
    pub(crate) face_normal: Option<[f64; 3]>,
    pub(crate) exit_dir: Option<[f64; 3]>,
    pub(crate) vg_out: Option<HarnessEndVgOutput>,
}

fn make_plane_basis_harness(n_raw: [f64; 3]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let z = vec_norm(n_raw).unwrap_or([0.0, 0.0, 1.0]);
    let ref_v = if z[2].abs() < 0.85 {
        [0.0, 0.0, 1.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = vec_norm(vec_cross(ref_v, z)).unwrap_or([1.0, 0.0, 0.0]);
    let v = vec_norm(vec_cross(z, u)).unwrap_or([0.0, 1.0, 0.0]);
    (u, v, z)
}

/// 원통 홀 면을 클릭했을 때 별도의 장착면 클릭 없이도 해당 바디의 인접 평면(진입면)과 외향 법선(+nf)을 자동 감지합니다.
fn auto_detect_cyl_entry_face(
    body_name: &str,
    cyl_center: [f64; 3],
    cyl_axis: [f64; 3],
    towards_pt: [f64; 3],
    ctx: &mut ResolveContext,
) -> Option<([f64; 3], [f64; 3])> {
    let ax = vec_norm(cyl_axis)?;
    let to_other = vec_norm(vec_sub(towards_pt, cyl_center)).unwrap_or([0.0, 0.0, 1.0]);
    let faces = ctx.get_body_faces(body_name);
    let mut best: Option<(f64, [f64; 3], [f64; 3])> = None;

    for f in faces {
        if f.is_cylindrical {
            continue;
        }
        let Some(n_raw) = f.normal else { continue };
        let Some(n) = vec_norm(n_raw) else { continue };
        let denom = vec_dot(ax, n);
        if denom.abs() < 0.92 {
            continue;
        }
        let Some(fp) = f.point.or(f.centroid) else { continue };
        let plane_dist = vec_dot(vec_sub(fp, cyl_center), n);
        if plane_dist.abs() > 40.0 {
            continue;
        }
        let p_on_face = vec_add(cyl_center, vec_scale(ax, plane_dist / denom));
        let align = vec_dot(n, to_other) + 0.04 * n[2];
        // 상대 지점 쪽을 향하고 원통 중심에서 너무 멀지 않은 평면 진입면 선호
        let score = align * 10.0 - plane_dist.abs() * 0.02;
        if best.map(|(bs, _, _)| score > bs).unwrap_or(true) {
            best = Some((score, p_on_face, n));
        }
    }
    best.map(|(_, p, n)| (p, n))
}

/// 다심 개별 목표점(`start_core_targets` / `end_core_targets`) 클릭 목록을 해석해
/// 각 심선의 장착면 중심점(`mount_pt`)과 자동 감지된 외향 법선(`face_normal`)을 반환합니다.
fn resolve_fanout_core_targets(
    picks: &[Value],
    ref_pt: [f64; 3],
    face_pick_mode: &str,
    edge_snap_mode: &str,
    ctx: &mut ResolveContext,
) -> Vec<CoreFanoutTarget> {
    let mut out = Vec::with_capacity(picks.len());
    for (i, raw) in picks.iter().enumerate() {
        let Some(wp) = resolve_waypoint(raw, i, face_pick_mode, edge_snap_mode, ctx) else {
            continue;
        };
        let (mount_pt, face_normal) = if wp.is_planar_face || wp.normal_is_outward {
            (wp.point, wp.normal.and_then(vec_norm))
        } else if let (Some(bname), Some(ax)) = (wp.body_name.as_deref(), wp.normal) {
            if let Some((pf, nf)) = auto_detect_cyl_entry_face(bname, wp.point, ax, ref_pt, ctx) {
                (pf, Some(nf))
            } else {
                (wp.point, vec_norm(ax))
            }
        } else {
            (wp.point, wp.normal.and_then(vec_norm))
        };
        out.push(CoreFanoutTarget {
            mount_pt,
            face_normal,
        });
    }
    out
}

/// 시작단/끝단의 단자 종류(링단자·Y단자·핀단자·페룰·VG95234)와 선택된 장착 기준면(`mount_face`)·자동 감지 장착면·회전 방향을 해석합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn resolve_end_termination_mount(
    end_tag: &str,
    finish: &str,
    wp_end: &ResolvedWaypoint,
    other_pt: [f64; 3],
    mount_face_pick: &[Value],
    flip_face: bool,
    orient_preset: &str,
    angle_deg: f64,
    offset_mm: f64,
    area_sq: f64,
    single_core_od: f64,
    bundle_od: f64,
    wire_count: u32,
    ring_bolt_size: &str,
    terminal_length_mm: f64,
    terminal_straight_mm: f64,
    vg_conn_kind: &str,
    vg_shell_size: &str,
    vg_contact_gender: &str,
    run_id: u64,
    hide_sketches: bool,
    in_preview: bool,
    ctx: &mut ResolveContext,
) -> Result<EndMountResolved, PluginError> {
    let mut out = EndMountResolved {
        wire_anchor: None,
        mount_point: None,
        forced_stub_dir: None,
        min_stub_len: 0.0,
        face_normal: None,
        exit_dir: None,
        vg_out: None,
    };
    if finish.is_empty() || finish == "none" {
        return Ok(out);
    }

    let picked_face_wp = mount_face_pick
        .first()
        .and_then(|raw| resolve_waypoint(raw, 0, "center", "click", ctx));
    let picked_face_nrm = picked_face_wp
        .as_ref()
        .and_then(|wp| wp.normal.or(wp.edge_tangent))
        .and_then(vec_norm);

    let has_explicit_face = picked_face_nrm.is_some();

    // 장착면을 별도 클릭하지 않아도:
    // 1) 평면 면 / 원형 홀 모서리 / 면 위 꼭짓점 클릭 시 이미 찾은 외향 법선(`normal_is_outward`) 자동 사용
    // 2) 원통 홀 면 클릭 시 인접 평면 진입면(`auto_detect_cyl_entry_face`) 자동 감지 + 중심점 평면 투영!
    let auto_cyl = if !has_explicit_face && !wp_end.is_planar_face && !wp_end.normal_is_outward {
        match (wp_end.body_name.as_deref(), wp_end.normal) {
            (Some(bname), Some(ax)) => auto_detect_cyl_entry_face(bname, wp_end.point, ax, other_pt, ctx),
            _ => None,
        }
    } else {
        None
    };

    let auto_has_face = wp_end.is_planar_face || wp_end.normal_is_outward || auto_cyl.is_some();
    let base_nrm = picked_face_nrm
        .or_else(|| auto_cyl.map(|(_, nf)| nf))
        .or_else(|| {
            if wp_end.is_planar_face || wp_end.normal_is_outward || is_vg95234_finish(finish) {
                wp_end.normal.and_then(vec_norm)
            } else {
                None
            }
        });
    let face_nrm = base_nrm.map(|n| if flip_face { vec_scale(n, -1.0) } else { n });

    let base_mount_pt = match (&picked_face_wp, face_nrm) {
        (Some(fwp), Some(nf)) if fwp.is_planar_face => {
            let delta = vec_sub(fwp.point, wp_end.point);
            let dist_plane = vec_dot(delta, nf);
            if dist_plane.abs() > 1e-6 {
                if let Some(ax) = wp_end.normal.and_then(vec_norm) {
                    let denom = vec_dot(ax, nf);
                    if denom.abs() > 0.7 {
                        vec_add(wp_end.point, vec_scale(ax, dist_plane / denom))
                    } else {
                        vec_add(wp_end.point, vec_scale(nf, dist_plane))
                    }
                } else {
                    vec_add(wp_end.point, vec_scale(nf, dist_plane))
                }
            } else {
                wp_end.point
            }
        }
        _ => auto_cyl.map(|(p_face, _)| p_face).unwrap_or(wp_end.point),
    };

    let off = offset_mm.clamp(-2000.0, 2000.0);
    let offset_dir = face_nrm
        .or_else(|| auto_cyl.and_then(|(_, ax)| vec_norm(ax)))
        .or_else(|| vec_norm(vec_sub(other_pt, base_mount_pt)));
    let p_mount = match offset_dir {
        Some(dir) if off.abs() > 1e-9 => vec_add(base_mount_pt, vec_scale(dir, off)),
        _ => base_mount_pt,
    };

    if is_vg95234_finish(finish) {
        let outward = face_nrm
            .or_else(|| vec_norm(vec_sub(other_pt, p_mount)))
            .unwrap_or([0.0, 0.0, 1.0]);
        let is_angle90 = finish == "vg95234_angle90";
        let vg = build_vg95234_for_harness_end_ex(
            end_tag,
            run_id,
            p_mount,
            outward,
            other_pt,
            is_angle90,
            vg_conn_kind,
            vg_shell_size,
            vg_contact_gender,
            bundle_od,
            wire_count,
            orient_preset,
            angle_deg,
            90.0,
            hide_sketches,
            in_preview,
        )?;
        out.wire_anchor = Some(vg.port_pt);
        out.mount_point = Some(p_mount);
        out.forced_stub_dir = Some(vg.port_dir);
        out.min_stub_len = 20.0;
        out.face_normal = Some(outward);
        out.exit_dir = Some(vg.port_dir);
        out.vg_out = Some(vg);
        return Ok(out);
    }

    match finish {
        "ring_terminal" | "fork_terminal" => {
            // 기준면이 없더라도 사용자가 배치 방향각(0°~360°)을 명시하면 수평 기준면(+Z)으로 부트처럼 방향 회전 지원
            let eff_nf = face_nrm.or_else(|| {
                if !orient_preset.eq_ignore_ascii_case("auto") && !orient_preset.trim().is_empty() {
                    Some(if flip_face { [0.0, 0.0, -1.0] } else { [0.0, 0.0, 1.0] })
                } else {
                    None
                }
            });
            if let Some(nf) = eff_nf {
                let (u_pl, v_pl, _) = make_plane_basis_harness(nf);
                let exit_dir = if orient_preset.eq_ignore_ascii_case("auto") || orient_preset.trim().is_empty() {
                    let v_to = vec_sub(other_pt, p_mount);
                    let proj = vec_sub(v_to, vec_scale(nf, vec_dot(v_to, nf)));
                    vec_norm(proj).unwrap_or(u_pl)
                } else {
                    let ang = resolve_boot_clock_deg(orient_preset, angle_deg).to_radians();
                    vec_norm(vec_add(vec_scale(u_pl, ang.cos()), vec_scale(v_pl, ang.sin())))
                        .unwrap_or(u_pl)
                };
                let is_fork = finish == "fork_terminal";
                let spec = resolve_jor_ring_spec(area_sq, single_core_od, ring_bolt_size, is_fork);
                let lead = terminal_end_lead_spec_ex(finish, area_sq, single_core_od, ring_bolt_size, "bolt_center", terminal_length_mm, Some(terminal_straight_mm));
                // 링단자 뒷면이 p_mount(선택 면 또는 자동감지 면)에 0mm 밀착되도록 전선 중심선을 +nf * barrel_od/2 만큼 평행 부양
                out.wire_anchor = Some(vec_add(p_mount, vec_scale(nf, spec.barrel_od_mm * 0.5)));
                out.mount_point = Some(p_mount);
                out.forced_stub_dir = Some(exit_dir);
                out.min_stub_len = terminal_lead_q3_mm(lead).max(lead.collar_back_mm + 1.0);
                out.face_normal = Some(nf);
                out.exit_dir = Some(exit_dir);
            }
        }
        "pin_terminal" => {
            if let Some(nf) = face_nrm {
                if has_explicit_face || auto_has_face || wp_end.normal.is_some() {
                    let spec = resolve_jop_pin_spec(area_sq, single_core_od);
                    let lead = terminal_end_lead_spec_ex(finish, area_sq, single_core_od, ring_bolt_size, "bolt_center", terminal_length_mm, Some(terminal_straight_mm));
                    out.wire_anchor = Some(vec_sub(p_mount, vec_scale(nf, spec.pin_len_f_mm)));
                    out.mount_point = Some(p_mount);
                    out.forced_stub_dir = Some(nf);
                    out.min_stub_len = terminal_lead_q3_mm(lead).max(spec.pin_len_f_mm + spec.collar_len_e_mm + 1.0);
                    out.face_normal = Some(nf);
                    out.exit_dir = Some(nf);
                }
            }
        }
        "ferrule" => {
            if let Some(nf) = face_nrm {
                if has_explicit_face || auto_has_face {
                    let flen = terminal_length_mm.clamp(2.0, 50.0);
                    let lead = terminal_end_lead_spec_ex(finish, area_sq, single_core_od, ring_bolt_size, "bolt_center", terminal_length_mm, Some(terminal_straight_mm));
                    out.wire_anchor = Some(vec_sub(p_mount, vec_scale(nf, flen)));
                    out.mount_point = Some(p_mount);
                    out.forced_stub_dir = Some(nf);
                    out.min_stub_len = terminal_lead_q3_mm(lead).max(flen + 2.0);
                    out.face_normal = Some(nf);
                    out.exit_dir = Some(nf);
                }
            }
        }
        f if crate::specs::is_builtin_connector_finish(f) => {
            // v1.10.1: 내장 7종 커넥터도 핀단자처럼 부착면 법선(+nf) 방향으로 똑바로 세우고
            // 앞단 팁을 p_mount에 밀착, 후단 부트에서 직선으로 전선을 진출시켜 SMLib 꺾임/자가교차 방지!
            let (front_mm, rear_mm) = crate::specs::builtin_connector_profile_mm(f);
            let nf = face_nrm
                .or_else(|| vec_norm(vec_sub(other_pt, p_mount)))
                .unwrap_or([0.0, 0.0, 1.0]);
            let lead = terminal_end_lead_spec_ex(
                f,
                area_sq,
                single_core_od,
                ring_bolt_size,
                "bolt_center",
                terminal_length_mm,
                Some(terminal_straight_mm),
            );
            out.wire_anchor = Some(vec_add(p_mount, vec_scale(nf, front_mm)));
            out.mount_point = Some(p_mount);
            out.forced_stub_dir = Some(nf);
            out.min_stub_len = terminal_lead_q3_mm(lead).max(rear_mm + 4.0);
            out.face_normal = Some(nf);
            out.exit_dir = Some(nf);
        }
        _ => {}
    }

    Ok(out)
}

/// v1.1.0 독립 컴포넌트(`own_component`) RAII 스코프 가드:
/// 활성화 시 `component.create`로 전용 컴포넌트를 만들고 활성화하며,
/// 정상 완료 또는 에러 조기 반환 시 `Drop`에서 반드시 루트 컴포넌트(`0`)를 복원합니다.
pub(crate) struct ComponentScope {
    pub component_id: Option<Value>,
    pub feature_id: Option<u64>,
    active: bool,
}

impl ComponentScope {
    pub fn enter(enabled: bool, name: &str, in_preview: bool) -> Self {
        if !enabled || in_preview {
            return Self {
                component_id: None,
                feature_id: None,
                active: false,
            };
        }
        match run_cmd(
            "component.create",
            json!({ "name": name, "parent": "root", "activate": true }),
        ) {
            Ok(res) => {
                let cid = res
                    .get("component")
                    .or_else(|| res.get("id"))
                    .cloned();
                let fid = res.get("feature").and_then(|v| v.as_u64());
                log_msg(
                    Level::Info,
                    &format!("[Harness-Component] 독립 컴포넌트 생성·활성화: {name}"),
                );
                Self {
                    component_id: cid,
                    feature_id: fid,
                    active: true,
                }
            }
            Err(e) => {
                log_msg(
                    Level::Warn,
                    &format!("[Harness-Component] 독립 컴포넌트 생성 건너뜀({name}): {e:?}"),
                );
                Self {
                    component_id: None,
                    feature_id: None,
                    active: false,
                }
            }
        }
    }
}

impl Drop for ComponentScope {
    fn drop(&mut self) {
        if self.active {
            let _ = run_cmd("component.activate", json!({ "component": 0 }));
            self.active = false;
        }
    }
}

fn is_harness_or_helper_body_name(name: &str) -> bool {
    name.starts_with("Harness_")
        || name.starts_with("WH_")
        || name.starts_with("VG95234_")
        || name.starts_with("VG_")
        || name.starts_with("Flat_")
        || name.starts_with("H_R")
}

/// v1.9.0: 다른 기존 하네스 바디 목록 수집 (자기 자신, 마커 구체, 전개 바디 제외)
pub(crate) fn collect_other_harness_body_names(exclude_bodies: &HashSet<&str>) -> Vec<String> {
    let Ok(doc) = run_cmd("document.inspect", json!({ "bodies": "names" })) else {
        return Vec::new();
    };
    let Some(arr) = doc.get("bodies").and_then(|v| v.as_array()) else {
        return Vec::new();
    };
    let mut out: Vec<String> = Vec::new();
    for item in arr {
        let bname = item
            .as_str()
            .or_else(|| item.get("name").and_then(|v| v.as_str()));
        if let Some(bn) = bname {
            if bn.is_empty() || exclude_bodies.contains(bn) {
                continue;
            }
            if bn.starts_with("Flat_")
                || bn.starts_with("WH_Marker")
                || bn.contains("_Marker")
                || bn.ends_with("_Helper")
                || bn.contains("_Rib")
                || bn.contains("_Boot")
                || bn.contains("_Pin")
                || bn.contains("_Bore")
                || bn.contains("_Shroud")
                || bn.contains("_Nose")
                || bn.contains("_Flange")
                || bn.contains("_Latch")
                || bn.contains("_Seal")
                || bn.contains("_JOR")
                || bn.contains("_JOY")
                || bn.contains("_JOP")
                || bn.contains("_Brl")
                || bn.contains("_Ins")
                || bn.contains("_Hex")
                || bn.contains("_Knurl")
                || bn.contains("_Face")
                || bn.contains("_Cap")
                || bn.contains("_Shell")
                || bn.contains("_Hood")
                || bn.contains("_Gland")
                || bn.contains("_JScr")
                || bn.contains("_Pol")
                || bn.contains("_Skirt")
                || bn.contains("_Sock")
            {
                continue;
            }
            if (bn.starts_with("Harness_") || bn.starts_with("H_R"))
                && !out.iter().any(|x| x == bn)
            {
                out.push(bn.to_string());
                if out.len() >= 6 {
                    break;
                }
            }
        }
    }
    out
}

/// v1.9.0: 다른 기존 하네스와 교차·관통할 때 반중력 방향(`up_hat`)으로
/// 부드러운 코사인 벨 아치를 만들어 기존 배선 위로 자연스럽게 넘어가게 합니다.
pub(crate) fn lift_over_existing_harnesses(
    nodes: &mut Vec<[f64; 3]>,
    other_harness_bodies: &[String],
    up_hat: [f64; 3],
    new_radius: f64,
    clearance_mm: f64,
    pin_start: usize,
    pin_end: usize,
) -> usize {
    if other_harness_bodies.is_empty() || nodes.len() <= pin_start + pin_end {
        return 0;
    }
    let n = nodes.len();
    let lo = pin_start.min(n.saturating_sub(1));
    let hi = n.saturating_sub(pin_end);
    if lo >= hi {
        return 0;
    }
    let req_dist = (new_radius + clearance_mm.max(0.0) + 0.5).max(1.0);
    let mut total_lifted = 0usize;

    for _pass in 0..2 {
        let probes_json: Vec<Value> = nodes[lo..hi].iter().map(|q| json!([q[0], q[1], q[2]])).collect();
        let mut min_dists = vec![f64::INFINITY; probes_json.len()];
        let mut any_api = false;
        for bname in other_harness_bodies {
            let dist_results: Option<Vec<Value>> = run_cmd(
                "inspect.distance_to_body",
                json!({ "body": bname, "points": probes_json }),
            )
            .ok()
            .and_then(|v| v.get("results").and_then(|r| r.as_array()).cloned())
            .filter(|arr| !arr.is_empty());
            if let Some(dresults) = dist_results {
                for (i, item) in dresults.iter().take(min_dists.len()).enumerate() {
                    if let Some(d) = item.get("distance_mm").and_then(|v| v.as_f64()).filter(|d| d.is_finite()) {
                        any_api = true;
                        if d < min_dists[i] {
                            min_dists[i] = d;
                        }
                    }
                }
            }
        }
        if !any_api {
            break;
        }
        // 누적 호장 계산 (부드러운 종형 곡선 분배용)
        let mut cum = vec![0.0f64; n];
        for i in 1..n {
            cum[i] = cum[i - 1] + dist3(nodes[i - 1], nodes[i]);
        }
        let mut lifts = vec![0.0f64; n];
        let mut pass_hits = 0usize;
        let bell_half_mm = (new_radius * 8.0).clamp(10.0, 18.0);
        for (k, &md) in min_dists.iter().enumerate() {
            if md.is_finite() && md < req_dist - 0.1 {
                let idx = lo + k;
                let need = (req_dist - md).clamp(0.0, 40.0);
                if need < 0.15 {
                    continue;
                }
                pass_hits += 1;
                let s0 = cum[idx];
                for j in lo..hi {
                    let ds = (cum[j] - s0).abs();
                    if ds <= bell_half_mm {
                        let w = 0.5 * (1.0 + (std::f64::consts::PI * ds / bell_half_mm).cos());
                        let cand = need * w;
                        if cand > lifts[j] {
                            lifts[j] = cand;
                        }
                    }
                }
            }
        }
        if pass_hits == 0 {
            break;
        }
        for j in lo..hi {
            if lifts[j] > 1e-4 {
                nodes[j] = vec_add(nodes[j], vec_scale(up_hat, lifts[j]));
            }
        }
        total_lifted += pass_hits;
    }
    total_lifted
}

/// v1.14.0: 레코드에 사용자 지정 케이블명/도번(`display_name`)이 있으면 반환하고, 없으면 내부 ID(`hid`)를 반환합니다.
/// 케이블 본체(외피 또는 단심)의 원래 색상. 본체가 적/흑 2선으로 나뉜 배선이면 + 심선 색입니다.
pub(crate) fn base_cable_color_hex(rec: &Value, jacket_color: &str) -> String {
    let text = |key: &str| rec.get(key).and_then(|v| v.as_str()).filter(|s| !s.is_empty());
    let assign_colors = rec.get("assign_colors").and_then(|v| v.as_bool()).unwrap_or(true);
    if text("jacket_body").is_none() && text("body").is_some_and(|b| b.ends_with("_Pos_Red")) {
        return crate::strip_engine::CORE_PALETTE[0].1.to_string();
    }
    if let Some(hex) = crate::specs::resolve_swatch_color_hex(jacket_color) {
        return hex.to_string();
    }
    if rec.get("merged_from").is_some_and(|v| v.is_array()) {
        return "#232830".to_string(); // 한 묶음 통합(merge_bundles) 외피
    }
    let s_fin = text("terminal_finish").unwrap_or("none");
    let e_fin = crate::specs::resolve_effective_end_finish(s_fin, text("terminal_end_finish").unwrap_or("same"));
    if crate::specs::is_military_connector_finish(s_fin) || crate::specs::is_military_connector_finish(e_fin) {
        return "#1f2937".to_string();
    }
    if assign_colors && rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1) <= 1 {
        if let Some(hex) = text("core_color_hex") {
            return hex.to_string();
        }
    }
    if assign_colors
        && (rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1) >= 2
            || rec.get("strip_jacket").and_then(|v| v.as_bool()) == Some(true))
        && text("jacket_body").is_some()
    {
        return crate::strip_engine::JACKET_COLOR_HEX.to_string();
    }
    "#9ca3af".to_string()
}

pub(crate) fn harness_display_label(hid: &str, rec: &Value) -> String {
    rec.get("display_name")
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(String::from)
        .unwrap_or_else(|| hid.to_string())
}

/// v1.14.0: 기존 하네스 및 보호피복(주름관·편조 등)과 간섭 시
/// 3D 최근접 표면 법선(`p - closest`, 수평 X/Y 분리 및 교차 +Z 상승 자동 대응) 방향으로
/// 부드러운 코사인 벨(±16mm) 오프셋을 적용해 자연스럽게 우회합니다.
pub(crate) fn push_away_from_existing_harnesses_3d(
    nodes: &mut Vec<[f64; 3]>,
    other_harness_bodies: &[String],
    new_radius: f64,
    clearance_mm: f64,
    pin_start: usize,
    pin_end: usize,
) -> usize {
    if other_harness_bodies.is_empty() || nodes.len() <= pin_start + pin_end {
        return 0;
    }
    let n = nodes.len();
    let lo = pin_start.min(n.saturating_sub(1));
    let hi = n.saturating_sub(pin_end);
    if lo >= hi {
        return 0;
    }
    let req_dist = (new_radius + clearance_mm.max(0.0) + 0.5).max(1.0);
    let mut total_pushed = 0usize;

    for _pass in 0..2 {
        let probes_json: Vec<Value> = nodes[lo..hi].iter().map(|q| json!([q[0], q[1], q[2]])).collect();
        let mut best: Vec<(f64, [f64; 3])> = nodes[lo..hi].iter().map(|&p| (f64::INFINITY, p)).collect();
        let mut any_api = false;
        for bname in other_harness_bodies {
            let dist_results: Option<Vec<Value>> = run_cmd(
                "inspect.distance_to_body",
                json!({ "body": bname, "points": probes_json }),
            )
            .ok()
            .and_then(|v| v.get("results").and_then(|r| r.as_array()).cloned())
            .filter(|arr| !arr.is_empty());
            if let Some(dresults) = dist_results {
                for (i, item) in dresults.iter().take(best.len()).enumerate() {
                    if let Some(d) = item.get("distance_mm").and_then(|v| v.as_f64()).filter(|d| d.is_finite()) {
                        any_api = true;
                        if d < best[i].0 {
                            let cl = item.get("closest").and_then(parse_vec3).unwrap_or(nodes[lo + i]);
                            best[i] = (d, cl);
                        }
                    }
                }
            }
        }
        if !any_api {
            break;
        }
        let mut cum = vec![0.0f64; n];
        for i in 1..n {
            cum[i] = cum[i - 1] + dist3(nodes[i - 1], nodes[i]);
        }
        let mut disp = vec![[0.0f64; 3]; n];
        let mut pass_hits = 0usize;
        let bell_half_mm = (new_radius * 4.5).clamp(12.0, 22.0);
        for (k, &(md, closest)) in best.iter().enumerate() {
            if md.is_finite() && md < req_dist - 0.1 {
                let idx = lo + k;
                let need = (req_dist - md).clamp(0.0, 35.0);
                if need < 0.15 {
                    continue;
                }
                let raw_n = vec_sub(nodes[idx], closest);
                let n_out = vec_norm(raw_n).unwrap_or([1.0, 0.0, 0.0]);
                pass_hits += 1;
                let s0 = cum[idx];
                for j in lo..hi {
                    let ds = (cum[j] - s0).abs();
                    if ds <= bell_half_mm {
                        let w = 0.5 * (1.0 + (std::f64::consts::PI * ds / bell_half_mm).cos());
                        let cand = vec_scale(n_out, need * w);
                        if vec_len(cand) > vec_len(disp[j]) {
                            disp[j] = cand;
                        }
                    }
                }
            }
        }
        if pass_hits == 0 {
            break;
        }
        for j in lo..hi {
            if vec_len(disp[j]) > 1e-4 {
                nodes[j] = vec_add(nodes[j], disp[j]);
            }
        }
        total_pushed += pass_hits;
    }
    total_pushed
}

/// v1.9.0: 부착면 평면 내에서 벡터 `v`를 단위 법선 `axis` 기준으로 `angle_deg` 회전 (로드리게스 공식)
pub(crate) fn rotate_vec_around_unit_axis(v: [f64; 3], axis: [f64; 3], angle_deg: f64) -> [f64; 3] {
    let rad = angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let kv = vec_cross(axis, v);
    let kd = vec_dot(axis, v);
    [
        v[0] * c + kv[0] * s + axis[0] * kd * (1.0 - c),
        v[1] * c + kv[1] * s + axis[1] * kd * (1.0 - c),
        v[2] * c + kv[2] * s + axis[2] * kd * (1.0 - c),
    ]
}

/// v1.9.0: 단자 진출 방향이 가운데 보스 등 장애물을 향할 때 부착면 평면 내에서
/// 최대 ±60°(10° 간격) 범위로 최소 각도만큼 자동 회전해 자연스럽게 우회 진출시킵니다.
#[allow(clippy::too_many_arguments)]
fn auto_adjust_terminal_angle_away_from_obstacles(
    base_pt: [f64; 3],
    face_normal: Option<[f64; 3]>,
    peer_pt: [f64; 3],
    base_angle_deg: f64,
    term_orient: &str,
    probe_len_mm: f64,
    bundle_od: f64,
    obstacle_bodies: &[String],
    clearance_mm: f64,
) -> (f64, Option<f64>) {
    if obstacle_bodies.is_empty() || (!term_orient.is_empty() && !term_orient.eq_ignore_ascii_case("auto")) {
        return (base_angle_deg, None);
    }
    let Some(n_hat) = face_normal.and_then(vec_norm) else {
        return (base_angle_deg, None);
    };
    let to_peer = vec_sub(peer_pt, base_pt);
    let proj = vec_sub(to_peer, vec_scale(n_hat, vec_dot(to_peer, n_hat)));
    let Some(base_dir0) = vec_norm(proj) else {
        return (base_angle_deg, None);
    };
    let dir0 = if base_angle_deg.abs() > 1e-4 {
        vec_norm(rotate_vec_around_unit_axis(base_dir0, n_hat, base_angle_deg)).unwrap_or(base_dir0)
    } else {
        base_dir0
    };

    let deltas: [f64; 13] = [
        0.0, 10.0, -10.0, 20.0, -20.0, 30.0, -30.0, 40.0, -40.0, 50.0, -50.0, 60.0, -60.0,
    ];
    let p_len = probe_len_mm.clamp(10.0, 28.0);
    let mut probes: Vec<[f64; 3]> = Vec::with_capacity(deltas.len() * 2);
    for &d_deg in &deltas {
        let dir = vec_norm(rotate_vec_around_unit_axis(dir0, n_hat, d_deg)).unwrap_or(dir0);
        probes.push(vec_add(base_pt, vec_scale(dir, p_len * 0.65)));
        probes.push(vec_add(base_pt, vec_scale(dir, p_len)));
    }
    let mut dist_unsupported: HashSet<String> = HashSet::new();
    let mut mesh_skip: HashSet<String> = HashSet::new();
    let req_d = (bundle_od * 0.5 + clearance_mm.max(0.0) + 2.0).max(3.5);
    let (hits, any_api) = query_min_distance_across_bodies(
        obstacle_bodies,
        &probes,
        &mut dist_unsupported,
        &mut mesh_skip,
        req_d,
    );
    if !any_api || hits.len() < deltas.len() * 2 {
        return (base_angle_deg, None);
    }

    let score_of = |idx: usize| -> f64 {
        let d1 = hits[idx * 2].min_dist;
        let d2 = hits[idx * 2 + 1].min_dist;
        d1.min(d2)
    };
    let d0 = score_of(0);
    if !d0.is_finite() || d0 >= req_d {
        return (base_angle_deg, None);
    }
    let mut best_idx = 0usize;
    let mut best_d = d0;
    for (idx, &d_deg) in deltas.iter().enumerate().skip(1) {
        let s = score_of(idx);
        if s.is_finite() && s >= req_d {
            return (base_angle_deg + d_deg, Some(d_deg));
        }
        if s.is_finite() && s > best_d + 0.5 {
            best_d = s;
            best_idx = idx;
        }
    }
    if best_idx > 0 {
        let chosen = deltas[best_idx];
        (base_angle_deg + chosen, Some(chosen))
    } else {
        (base_angle_deg, None)
    }
}

/// 사용자가 뷰포트에서 선택한 장애물(`obstacle_targets`: 바디 또는 면)에서 중복 없는 바디 이름 목록을 추출합니다.
pub(crate) fn extract_obstacle_body_names(picks: &[Value], exclude: &HashSet<&str>) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for item in picks {
        let bname = item
            .get("body")
            .or_else(|| item.get("name"))
            .and_then(|v| v.as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty());
        if let Some(bn) = bname {
            if !exclude.contains(bn) && !out.iter().any(|x| x == bn) {
                out.push(bn.to_string());
                if out.len() >= 8 {
                    break;
                }
            }
        }
    }
    out
}

#[derive(Debug, Clone)]
struct MultiBodyDistHit {
    min_dist: f64,
    closest: [f64; 3],
    exact_distance: bool,
}

/// 여러 장애물 바디에 대해 점 목록의 최소 부호 거리(`inspect.distance_to_body` 우선 + `inspect.classify_points` 폴백)를
/// 한 번의 배치 호출로 계산합니다.
fn query_min_distance_across_bodies(
    bodies: &[String],
    pts: &[[f64; 3]],
    dist_unsupported: &mut HashSet<String>,
    mesh_skip: &mut HashSet<String>,
    safe_margin: f64,
) -> (Vec<MultiBodyDistHit>, bool) {
    let mut best: Vec<MultiBodyDistHit> = pts
        .iter()
        .map(|&p| MultiBodyDistHit {
            min_dist: f64::INFINITY,
            closest: p,
            exact_distance: false,
        })
        .collect();
    if pts.is_empty() || bodies.is_empty() {
        return (best, false);
    }
    let pts_json: Vec<Value> = pts.iter().map(|q| json!([q[0], q[1], q[2]])).collect();
    let mut any_dist_api = false;

    for bname in bodies {
        if mesh_skip.contains(bname) {
            continue;
        }
        if !dist_unsupported.contains(bname) {
            let dist_results: Option<Vec<Value>> = run_cmd(
                "inspect.distance_to_body",
                json!({ "body": bname, "points": pts_json }),
            )
            .ok()
            .and_then(|v| v.get("results").and_then(|r| r.as_array()).cloned())
            .filter(|arr| {
                !arr.is_empty()
                    && arr
                        .iter()
                        .any(|it| it.get("distance_mm").and_then(|d| d.as_f64()).is_some())
            });

            if let Some(dresults) = dist_results {
                any_dist_api = true;
                for (i, item) in dresults.iter().take(pts.len()).enumerate() {
                    let d = item
                        .get("distance_mm")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(f64::INFINITY);
                    if d.is_finite() && d < best[i].min_dist {
                        best[i].min_dist = d;
                        best[i].closest = item.get("closest").and_then(parse_vec3).unwrap_or(pts[i]);
                        best[i].exact_distance = true;
                    }
                }
                continue;
            } else {
                dist_unsupported.insert(bname.clone());
            }
        }

        // 폴백: inspect.classify_points (구버전 호스트 또는 distance_to_body 미지원 바디)
        match run_cmd(
            "inspect.classify_points",
            json!({ "body": bname, "points": pts_json }),
        ) {
            Ok(v) => {
                if let Some(arr) = v.get("results").and_then(|r| r.as_array()) {
                    for (i, item) in arr.iter().take(pts.len()).enumerate() {
                        let cls = item.get("class").and_then(|c| c.as_str()).unwrap_or("outside");
                        let pseudo_d = match cls {
                            "inside" => -safe_margin,
                            "on" => 0.0,
                            _ => safe_margin + 10.0,
                        };
                        if pseudo_d < best[i].min_dist {
                            best[i].min_dist = pseudo_d;
                            best[i].closest = pts[i];
                            best[i].exact_distance = false;
                            if let Some(n) = item.get("normal").and_then(parse_vec3).and_then(vec_norm) {
                                best[i].closest = vec_sub(pts[i], vec_scale(n, 0.05));
                            }
                        }
                    }
                }
            }
            Err(_) => {
                mesh_skip.insert(bname.clone());
            }
        }
    }

    (best, any_dist_api)
}

/// 바닥면 밀착(`d ≈ 0`), 모서리/보스 스침(`0 < d < safe_margin`), 내부 관통(`d < 0`) 지점에서
/// 선택한 모든 장애물 바디로부터 `safe_margin` 이상 안전 이격되면서 이동 거리가 최소인 최적 우회점을 찾습니다.
#[allow(clippy::too_many_arguments)]
fn find_best_obstacle_escape_point(
    p_hit: [f64; 3],
    closest: [f64; 3],
    deep_d: f64,
    exact_dist: bool,
    t_hat: [f64; 3],
    obstacle_bodies: &[String],
    dist_unsupported: &mut HashSet<String>,
    mesh_skip: &mut HashSet<String>,
    safe_margin: f64,
    lift_target: f64,
) -> [f64; 3] {
    let tn = vec_norm(t_hat).unwrap_or([1.0, 0.0, 0.0]);
    let mut dirs: Vec<[f64; 3]> = Vec::new();
    let push_dir = |dirs: &mut Vec<[f64; 3]>, d: [f64; 3], allow_along_tangent: bool| {
        if let Some(dn) = vec_norm(d) {
            // 경로 진행축(±t_hat)과 거의 평행한 방향은 장애물을 둘러가지 못하고 직선 위 앞뒤로만 후퇴하므로 차단
            if !allow_along_tangent && vec_dot(dn, tn).abs() > 0.72 {
                return;
            }
            if !dirs.iter().any(|&ex| vec_dot(ex, dn) > 0.94) {
                dirs.push(dn);
            }
        }
    };

    // 1) 표면 최근접점 기반 실제 외곽 법선 추출
    let mut primary_out: Option<[f64; 3]> = None;
    if exact_dist && deep_d > 1e-4 {
        if let Some(n) = vec_norm(vec_sub(p_hit, closest)) {
            primary_out = Some(n);
            push_dir(&mut dirs, n, true);
        }
    } else if exact_dist && deep_d < -1e-4 {
        if let Some(n) = vec_norm(vec_sub(closest, p_hit)) {
            primary_out = Some(n);
            push_dir(&mut dirs, n, false);
        }
    } else if exact_dist {
        // 점이 바닥면/벽면 정중앙(d ≈ 0, p_hit ≈ closest)에 정확히 붙어 있을 때:
        // 6축 미소 프로브(±1.5mm)로 실제 외곽 방향(가장 큰 양의 거리)을 정확히 감지합니다.
        let axis_dirs = [
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
            [1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, -1.0, 0.0],
        ];
        let tiny_pts: Vec<[f64; 3]> = axis_dirs
            .iter()
            .map(|&ad| vec_add(p_hit, vec_scale(ad, 1.5)))
            .collect();
        let (tiny_hits, _) = query_min_distance_across_bodies(
            obstacle_bodies,
            &tiny_pts,
            dist_unsupported,
            mesh_skip,
            safe_margin,
        );
        let mut best_ad: Option<([f64; 3], f64)> = None;
        for (ad, th) in axis_dirs.iter().zip(tiny_hits.iter()) {
            if th.min_dist.is_finite() && th.min_dist > 0.05 {
                if best_ad.map(|(_, bd)| th.min_dist > bd).unwrap_or(true) {
                    best_ad = Some((*ad, th.min_dist));
                }
            }
        }
        if let Some((ad, _)) = best_ad {
            primary_out = Some(ad);
            push_dir(&mut dirs, ad, true);
        }
    } else if dist3(p_hit, closest) > 1e-4 {
        if let Some(n) = vec_norm(vec_sub(p_hit, closest)) {
            primary_out = Some(n);
            push_dir(&mut dirs, n, false);
        }
    }

    // 2) 경로 접선 직교 방향(상/좌/우/하) + 바닥·보스 오목 코너 45° 대각선 탈출 방향
    let up_ref = if tn[2].abs() < 0.85 {
        [0.0, 0.0, 1.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    if let Some(side) = vec_norm(vec_cross(tn, up_ref)) {
        let up = vec_norm(vec_cross(side, tn)).unwrap_or(up_ref);
        push_dir(&mut dirs, up, false);
        push_dir(&mut dirs, side, false);
        push_dir(&mut dirs, vec_scale(side, -1.0), false);
        push_dir(&mut dirs, vec_scale(up, -1.0), false);
        if let Some(out_n) = primary_out {
            push_dir(&mut dirs, vec_add(out_n, up), false);
            push_dir(&mut dirs, vec_add(out_n, [0.0, 0.0, 1.0]), false);
            push_dir(&mut dirs, vec_add(out_n, side), false);
            push_dir(&mut dirs, vec_sub(out_n, side), false);
        } else {
            push_dir(&mut dirs, vec_add(up, side), false);
            push_dir(&mut dirs, vec_sub(up, side), false);
        }
    }
    push_dir(&mut dirs, [0.0, 0.0, 1.0], false);
    if dirs.is_empty() {
        push_dir(&mut dirs, [0.0, 0.0, 1.0], true);
        push_dir(&mut dirs, [0.0, 1.0, 0.0], true);
    }

    let anchor = if exact_dist && deep_d.abs() < 50.0 { closest } else { p_hit };
    let tiers = [
        lift_target,
        safe_margin * 2.0 + 1.5,
        safe_margin * 3.5 + 3.0,
        safe_margin * 6.0 + 5.0,
    ];
    let mut cand_pts: Vec<([f64; 3], [f64; 3])> = Vec::with_capacity(dirs.len() * tiers.len());
    for &dist_off in &tiers {
        for &d in &dirs {
            cand_pts.push((vec_add(anchor, vec_scale(d, dist_off)), d));
        }
    }
    let cand_only: Vec<[f64; 3]> = cand_pts.iter().map(|(q, _)| *q).collect();

    let (chits, _) = query_min_distance_across_bodies(
        obstacle_bodies,
        &cand_only,
        dist_unsupported,
        mesh_skip,
        safe_margin,
    );

    let mut best_clear: Option<([f64; 3], f64)> = None;
    let mut best_fallback: Option<([f64; 3], f64)> = None;
    for (ci, hit) in chits.iter().enumerate() {
        let (mut q, d_dir) = cand_pts[ci];
        let d = hit.min_dist;
        if !d.is_finite() {
            continue;
        }
        if d >= safe_margin - 1e-3 {
            // classify_points 폴백은 경계 밖 여부만 판정하므로 탈출 직후 외경+여유만큼 추가 이격
            if !hit.exact_distance {
                q = vec_add(q, vec_scale(d_dir, safe_margin));
            }
            let move_cost = dist3(q, p_hit) - if q[2] > p_hit[2] { 0.15 } else { 0.0 };
            if best_clear.map(|(_, bc)| move_cost < bc).unwrap_or(true) {
                best_clear = Some((q, move_cost));
            }
        } else if best_fallback.map(|(_, bd)| d > bd).unwrap_or(true) {
            best_fallback = Some((q, d));
        }
    }

    if let Some((q, _)) = best_clear {
        q
    } else if let Some((q, _)) = best_fallback {
        q
    } else {
        cand_pts[0].0
    }
}

/// v1.2.4 선택형/자동 3D 장애물 회피 (`inspect.distance_to_body` 우선 + `inspect.classify_points` 폴백):
/// - `explicit_bodies`가 비어 있지 않으면 **선택한 바디만** 정밀 검사해 회피합니다.
/// - `explicit_bodies`가 비어 있으면 장면의 비-하네스 바디를 자동 스캔합니다(`exclude_bodies` 제외).
/// - Phase A: 바닥면/벽면에 붙어 찍힌 내부 경유점을 직접 외곽으로 띄웁니다(단자 직선 리드 구간은 보호).
/// - Phase B: 실제 평가 곡선(40점)을 최대 5패스 검사해 경로살 스침·보스 관통·B-스플라인 수축까지 완전 우회합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn avoid_scene_obstacles(
    spline_pts: &mut Vec<[f64; 3]>,
    use_control: bool,
    bundle_od: f64,
    explicit_bodies: &[String],
    exclude_bodies: &HashSet<&str>,
    clearance_mm: f64,
    protect_start: usize,
    protect_end: usize,
    start_exempt_mm: f64,
    end_exempt_mm: f64,
) -> (usize, usize, Vec<String>) {
    if spline_pts.len() < 2 {
        return (0, 0, Vec::new());
    }
    let selective_mode = !explicit_bodies.is_empty();
    let mut obstacle_bodies: Vec<String> = Vec::new();

    if selective_mode {
        for bn in explicit_bodies {
            if !bn.is_empty() && !exclude_bodies.contains(bn.as_str()) && !obstacle_bodies.contains(bn) {
                obstacle_bodies.push(bn.clone());
            }
        }
    } else {
        let Ok(doc) = run_cmd("document.inspect", json!({ "bodies": "names" })) else {
            return (0, 0, Vec::new());
        };
        if let Some(arr) = doc.get("bodies").and_then(|v| v.as_array()) {
            for item in arr {
                let bname = item
                    .as_str()
                    .or_else(|| item.get("name").and_then(|v| v.as_str()));
                if let Some(bn) = bname.filter(|s| {
                    !s.is_empty()
                        && !exclude_bodies.contains(*s)
                        && !is_harness_or_helper_body_name(s)
                }) {
                    if !obstacle_bodies.iter().any(|x| x == bn) {
                        obstacle_bodies.push(bn.to_string());
                        if obstacle_bodies.len() >= 8 {
                            break;
                        }
                    }
                }
            }
        }
    }
    if obstacle_bodies.is_empty() {
        return (0, 0, Vec::new());
    }

    let eff_clear = clearance_mm.clamp(0.0, 30.0);
    let safe_margin = (bundle_od * 0.5 + eff_clear + 0.05).clamp(0.4, 45.0);
    let lift_base = safe_margin + if eff_clear < 0.1 { 0.05 } else { 0.5 };
    let p_start_anchor = spline_pts[0];
    let p_end_anchor = *spline_pts.last().unwrap();
    let mut total_hits = 0usize;
    let mut used_distance_api = false;
    let mut dist_unsupported: HashSet<String> = HashSet::new();
    let mut mesh_skip: HashSet<String> = HashSet::new();

    let prot_s = protect_start.max(1);
    let prot_e = protect_end.max(1);

    // Phase A: 바닥면/벽면에 직접 맞닿은 내부 경유점(단자 고정부 제외)을 우선 외곽으로 이격
    if spline_pts.len() > prot_s + prot_e {
        let interior_indices: Vec<usize> = (prot_s..(spline_pts.len() - prot_e))
            .filter(|&idx| {
                let q = spline_pts[idx];
                dist3(q, p_start_anchor) >= start_exempt_mm
                    && dist3(q, p_end_anchor) >= end_exempt_mm
            })
            .collect();
        if !interior_indices.is_empty() {
            let iq_pts: Vec<[f64; 3]> = interior_indices.iter().map(|&i| spline_pts[i]).collect();
            let (ihits, d_api) = query_min_distance_across_bodies(
                &obstacle_bodies,
                &iq_pts,
                &mut dist_unsupported,
                &mut mesh_skip,
                safe_margin,
            );
            used_distance_api |= d_api;
            for (&sp_idx, hit) in interior_indices.iter().zip(ihits.iter()) {
                if hit.min_dist.is_finite() && hit.min_dist < safe_margin - 0.05 {
                    let prev_p = spline_pts[sp_idx.saturating_sub(1)];
                    let next_p = spline_pts[(sp_idx + 1).min(spline_pts.len() - 1)];
                    let t_hat = vec_norm(vec_sub(next_p, prev_p)).unwrap_or([1.0, 0.0, 0.0]);
                    let lifted = find_best_obstacle_escape_point(
                        spline_pts[sp_idx],
                        hit.closest,
                        hit.min_dist,
                        hit.exact_distance,
                        t_hat,
                        &obstacle_bodies,
                        &mut dist_unsupported,
                        &mut mesh_skip,
                        safe_margin,
                        lift_base,
                    );
                    spline_pts[sp_idx] = lifted;
                    total_hits += 1;
                }
            }
        }
    }

    // Phase B: 실제 평가 곡선(40등분) 다중 패스 검사 — 바닥 스침·보스 모서리·B-스플라인 수축 완전 회피
    for pass in 0..5usize {
        let kind = if (use_control || total_hits > 0) && spline_pts.len() >= 3 {
            "control_spline_3d"
        } else {
            "auto_spline_3d"
        };
        let (samples, cum_s) = sample_centerline_for_kind(spline_pts, kind);
        let total_len = cum_s.last().copied().unwrap_or(0.0);
        if samples.len() < 2 || total_len < 6.0 {
            break;
        }

        let s_lo = start_exempt_mm.max(total_len * 0.04).min(total_len * 0.25);
        let s_hi = (total_len - end_exempt_mm.max(total_len * 0.04)).max(total_len * 0.75);
        if s_hi <= s_lo + 1.0 {
            break;
        }

        let n_probe = 40usize;
        let mut probe_pts: Vec<[f64; 3]> = Vec::with_capacity(n_probe);
        let mut probe_fracs: Vec<f64> = Vec::with_capacity(n_probe);
        for k in 0..n_probe {
            let s_tgt = s_lo + (s_hi - s_lo) * (k as f64) / ((n_probe - 1) as f64);
            let mut idx = 0usize;
            while idx + 1 < cum_s.len() && cum_s[idx + 1] < s_tgt {
                idx += 1;
            }
            let ni = (idx + 1).min(samples.len() - 1);
            let den = (cum_s[ni] - cum_s[idx]).max(1e-6);
            let lt = ((s_tgt - cum_s[idx]) / den).clamp(0.0, 1.0);
            probe_pts.push([
                samples[idx][0] + (samples[ni][0] - samples[idx][0]) * lt,
                samples[idx][1] + (samples[ni][1] - samples[idx][1]) * lt,
                samples[idx][2] + (samples[ni][2] - samples[idx][2]) * lt,
            ]);
            probe_fracs.push((s_tgt / total_len).clamp(0.02, 0.98));
        }

        let (phits, d_api) = query_min_distance_across_bodies(
            &obstacle_bodies,
            &probe_pts,
            &mut dist_unsupported,
            &mut mesh_skip,
            safe_margin,
        );
        used_distance_api |= d_api;

        let mut detours: Vec<(f64, [f64; 3], [f64; 3])> = Vec::new();
        let n_check = phits.len().min(probe_pts.len());
        let mut i = 0usize;
        while i < n_check {
            if !phits[i].min_dist.is_finite() || phits[i].min_dist >= safe_margin - 0.05 {
                i += 1;
                continue;
            }
            let run_start = i;
            let mut deep_idx = i;
            let mut deep_d = phits[i].min_dist;
            while i < n_check {
                let di = phits[i].min_dist;
                if !di.is_finite() || di >= safe_margin - 0.05 {
                    break;
                }
                if di < deep_d {
                    deep_d = di;
                    deep_idx = i;
                }
                i += 1;
            }
            let run_end = i - 1;
            let p_hit = probe_pts[deep_idx];
            if dist3(p_hit, p_start_anchor) < start_exempt_mm
                || dist3(p_hit, p_end_anchor) < end_exempt_mm
            {
                continue;
            }
            let prev_p = probe_pts[run_start.saturating_sub(1)];
            let next_p = probe_pts[(run_end + 1).min(probe_pts.len() - 1)];
            let t_hat = vec_norm(vec_sub(next_p, prev_p)).unwrap_or([1.0, 0.0, 0.0]);
            let lift_now = lift_base + (pass as f64) * 1.1;
            let chosen = find_best_obstacle_escape_point(
                p_hit,
                phits[deep_idx].closest,
                deep_d,
                phits[deep_idx].exact_distance,
                t_hat,
                &obstacle_bodies,
                &mut dist_unsupported,
                &mut mesh_skip,
                safe_margin,
                lift_now,
            );
            detours.push((probe_fracs[deep_idx], p_hit, chosen));
            total_hits += 1;
        }

        if detours.is_empty() {
            break;
        }

        detours.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        for (_frac, p_hit, q) in detours {
            let n_cur = spline_pts.len();
            let lo_edit = prot_s.min(n_cur.saturating_sub(1));
            let hi_edit = n_cur.saturating_sub(prot_e);

            let mut near_idx: Option<(usize, f64)> = None;
            if lo_edit < hi_edit {
                for idx in lo_edit..hi_edit {
                    let d = dist3(spline_pts[idx], p_hit);
                    if d < (safe_margin * 1.6).max(7.0) {
                        if near_idx.map(|(_, bd)| d < bd).unwrap_or(true) {
                            near_idx = Some((idx, d));
                        }
                    }
                }
            }
            if let Some((idx, _)) = near_idx {
                spline_pts[idx] = q;
            } else {
                let min_seg = prot_s.saturating_sub(1).min(n_cur.saturating_sub(2));
                let max_seg = n_cur.saturating_sub(prot_e + 1).max(min_seg);
                let mut best_seg = min_seg;
                let mut best_d2 = f64::INFINITY;
                for si in min_seg..=max_seg {
                    let a = spline_pts[si];
                    let b = spline_pts[si + 1];
                    let ab = vec_sub(b, a);
                    let l2 = vec_dot(ab, ab).max(1e-9);
                    let t = (vec_dot(vec_sub(p_hit, a), ab) / l2).clamp(0.0, 1.0);
                    let proj = vec_add(a, vec_scale(ab, t));
                    let diff = vec_sub(p_hit, proj);
                    let d2 = vec_dot(diff, diff);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_seg = si;
                    }
                }
                spline_pts.insert(best_seg + 1, q);
            }
        }

        if spline_pts.len() > prot_s + prot_e + 1 {
            let mut cleaned: Vec<[f64; 3]> = Vec::with_capacity(spline_pts.len());
            cleaned.extend_from_slice(&spline_pts[..prot_s]);
            let mid_end = spline_pts.len() - prot_e;
            for &pt in &spline_pts[prot_s..mid_end] {
                if dist3(*cleaned.last().unwrap(), pt) >= 1.5 {
                    cleaned.push(pt);
                }
            }
            cleaned.extend_from_slice(&spline_pts[mid_end..]);
            *spline_pts = cleaned;
        }
    }

    let checked_bodies: Vec<String> = obstacle_bodies
        .into_iter()
        .filter(|b| !mesh_skip.contains(b))
        .collect();
    let checked_count = checked_bodies.len();
    let engine_tag = if used_distance_api {
        "inspect.distance_to_body"
    } else {
        "inspect.classify_points"
    };
    let mode_tag = if selective_mode { "선택 장애물" } else { "장면 전체" };
    if total_hits > 0 {
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Auto] 3D {mode_tag} 회피({engine_tag}): {}개 바디({}) 검사 → 충돌·바닥밀착·스침 {total_hits}곳 우회 완료 (표면 여유 {eff_clear:.1}mm, 중심 {safe_margin:.1}mm)",
                checked_count,
                checked_bodies.join(", ")
            ),
        );
    } else if checked_count > 0 {
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Auto] 3D {mode_tag} 검사({engine_tag}): {}개 바디({}) 모두 안전 이격 충족 (표면 여유 {eff_clear:.1}mm)",
                checked_count,
                checked_bodies.join(", ")
            ),
        );
    }
    (checked_count, total_hits, checked_bodies)
}

pub(crate) fn gravity_dir_vector(mode: &str) -> [f64; 3] {
    match mode {
        "pz" => [0.0, 0.0, 1.0],
        "ny" => [0.0, -1.0, 0.0],
        "py" => [0.0, 1.0, 0.0],
        "nx" => [-1.0, 0.0, 0.0],
        "px" => [1.0, 0.0, 0.0],
        _ => [0.0, 0.0, -1.0],
    }
}

fn resample_polyline_uniform(pts: &[[f64; 3]], count: usize) -> Vec<[f64; 3]> {
    if pts.len() < 2 || count < 2 {
        return pts.to_vec();
    }
    let mut cum: Vec<f64> = Vec::with_capacity(pts.len());
    cum.push(0.0);
    for w in pts.windows(2) {
        cum.push(cum.last().copied().unwrap_or(0.0) + dist3(w[0], w[1]));
    }
    let total = *cum.last().unwrap_or(&0.0);
    if total < 1e-6 {
        return vec![pts[0], *pts.last().unwrap()];
    }
    let mut out = Vec::with_capacity(count);
    for k in 0..count {
        let s_tgt = total * (k as f64) / ((count - 1) as f64);
        let mut idx = 0usize;
        while idx + 1 < cum.len() && cum[idx + 1] < s_tgt {
            idx += 1;
        }
        let ni = (idx + 1).min(pts.len() - 1);
        let den = (cum[ni] - cum[idx]).max(1e-9);
        let lt = ((s_tgt - cum[idx]) / den).clamp(0.0, 1.0);
        out.push([
            pts[idx][0] + (pts[ni][0] - pts[idx][0]) * lt,
            pts[idx][1] + (pts[ni][1] - pts[idx][1]) * lt,
            pts[idx][2] + (pts[ni][2] - pts[idx][2]) * lt,
        ]);
    }
    out
}

/// v1.2.5 중력 자연 안착 + 바닥 밀착 물리 시뮬레이션(Discrete Elastic Rod + Gravity + Exact SDF Contact):
/// - 양단 단자 직선 진출부(`start_stem_mm`, `end_stem_mm`)와 접선 방향을 100% 유지하면서,
/// - 중력(`gravity_dir`)으로 전선을 바닥면까지 자연스럽게 내려 `OD/2 + clearance_mm (+ 0.05mm)` 위치에
///   들뜸·물결(S-wave) 없이 완전 밀착시키고, 보스·벽면 외곽을 매끄럽게 감싸 돌아갑니다.
/// - `inspect.distance_to_body`를 지원하지 않는 구버전 바디에서는 `None`을 반환해 기존 회피 엔진으로 폴백합니다.
#[allow(clippy::too_many_arguments)]
pub(crate) fn drape_cable_with_gravity(
    guide_waypoints: &[[f64; 3]],
    start_exit_dir: Option<[f64; 3]>,
    start_stem_mm: f64,
    end_exit_dir: Option<[f64; 3]>,
    end_stem_mm: f64,
    bundle_od: f64,
    req_r_mm: f64,
    explicit_bodies: &[String],
    exclude_bodies: &HashSet<&str>,
    clearance_mm: f64,
    gravity_mode: &str,
) -> Option<(Vec<[f64; 3]>, usize, usize, Vec<String>)> {
    if guide_waypoints.len() < 2 {
        return None;
    }
    let selective_mode = !explicit_bodies.is_empty();
    let mut obstacle_bodies: Vec<String> = Vec::new();
    if selective_mode {
        for bn in explicit_bodies {
            if !bn.is_empty() && !exclude_bodies.contains(bn.as_str()) && !obstacle_bodies.contains(bn) {
                obstacle_bodies.push(bn.clone());
            }
        }
    } else {
        let doc = run_cmd("document.inspect", json!({ "bodies": "names" })).ok()?;
        if let Some(arr) = doc.get("bodies").and_then(|v| v.as_array()) {
            for item in arr {
                let bname = item
                    .as_str()
                    .or_else(|| item.get("name").and_then(|v| v.as_str()));
                if let Some(bn) = bname.filter(|s| {
                    !s.is_empty()
                        && !exclude_bodies.contains(*s)
                        && !is_harness_or_helper_body_name(s)
                }) {
                    if !obstacle_bodies.iter().any(|x| x == bn) {
                        obstacle_bodies.push(bn.to_string());
                        if obstacle_bodies.len() >= 8 {
                            break;
                        }
                    }
                }
            }
        }
    }
    if obstacle_bodies.is_empty() {
        return None;
    }

    let eff_clear = clearance_mm.clamp(0.0, 30.0);
    // 0.05mm 미세 커널 여유: 시각적으로 100% 바닥 밀착되면서 SMLib 접촉 자가간섭을 방지
    let contact_r = (bundle_od * 0.5 + eff_clear + 0.05).max(0.35);
    let g_hat = gravity_dir_vector(gravity_mode);
    let up_hat = vec_neg(g_hat);
    let height_of = |pt: [f64; 3]| -> f64 { vec_dot(pt, up_hat) };
    let lift_to_height = |pt: [f64; 3], min_h: f64| -> [f64; 3] {
        let cur_h = vec_dot(pt, up_hat);
        if cur_h < min_h {
            vec_add(pt, vec_scale(up_hat, min_h - cur_h))
        } else {
            pt
        }
    };
    let deck_height_of_probe = |probe_pt: [f64; 3], hit: &MultiBodyDistHit, max_d: f64| -> Option<f64> {
        if !hit.min_dist.is_finite() || !hit.exact_distance || hit.min_dist > max_d {
            return None;
        }
        let n_p = if hit.min_dist > 1e-4 {
            vec_norm(vec_sub(probe_pt, hit.closest))?
        } else if hit.min_dist < -1e-4 {
            vec_norm(vec_sub(hit.closest, probe_pt))?
        } else {
            up_hat
        };
        if vec_dot(n_p, up_hat) > 0.72 {
            Some(vec_dot(hit.closest, up_hat))
        } else {
            None
        }
    };
    let is_wall_probe = |probe_pt: [f64; 3], hit: &MultiBodyDistHit, max_d: f64| -> bool {
        if !hit.min_dist.is_finite() || !hit.exact_distance || hit.min_dist > max_d {
            return false;
        }
        let n_p = if hit.min_dist > 1e-4 {
            vec_norm(vec_sub(probe_pt, hit.closest))
        } else if hit.min_dist < -1e-4 {
            vec_norm(vec_sub(hit.closest, probe_pt))
        } else {
            None
        };
        n_p.map(|n| vec_dot(n, up_hat) <= 0.72).unwrap_or(false)
    };

    let start_tip = guide_waypoints[0];
    let end_tip = *guide_waypoints.last().unwrap();
    let s_dir = start_exit_dir.and_then(vec_norm);
    let e_dir = end_exit_dir.and_then(vec_norm);
    let has_s_stem = start_stem_mm > 1.0 && s_dir.is_some();
    let has_e_stem = end_stem_mm > 1.0 && e_dir.is_some();

    let p_s_exit = if has_s_stem {
        vec_add(start_tip, vec_scale(s_dir.unwrap(), start_stem_mm))
    } else {
        start_tip
    };
    let p_e_exit = if has_e_stem {
        vec_add(end_tip, vec_scale(e_dir.unwrap(), end_stem_mm))
    } else {
        end_tip
    };

    let eff_req_r = req_r_mm.max(bundle_od * 2.5).clamp(4.5, 95.0);
    // 5-점 십자 풋프린트 반경: Ø10~Ø15mm 볼트 관통홀을 임의 오프셋에서도 3개 이상 팔이 고체 바닥을 감지해
    // 100% 교량 지지하면서, 플랜지 보스 측면(r=25~35mm 간격 10mm)을 침범하지 않도록 7.8~13.0mm로 최적화
    let bridge_w = (bundle_od * 2.6).clamp(7.8, 13.0);

    let mut init_poly: Vec<[f64; 3]> = Vec::with_capacity(guide_waypoints.len() + 12);
    init_poly.push(p_s_exit);
    let mut s_arch_protect_pts: Vec<[f64; 3]> = Vec::new();
    let mut e_arch_protect_pts: Vec<[f64; 3]> = Vec::new();
    // v1.22.0: 기존 18mm 하드캡을 제거하고, 실제 외피 곡률반경(eff_req_r)을 따르는
    // 다점 원호(90°~112°)를 생성해 수직 커넥터(MIL-DTL-38999/VG95234/XT90 등) 직후 급꺾임(U턴)을 원천 제거!
    let build_vertical_exit_arc = |p_exit: [f64; 3],
                                   exit_u: [f64; 3],
                                   target_pt: [f64; 3]|
     -> Vec<[f64; 3]> {
        let v_to = vec_sub(target_pt, p_exit);
        let h_proj = vec_sub(v_to, vec_scale(up_hat, vec_dot(v_to, up_hat)));
        let h_dist = vec_len(h_proj);
        let Some(h_dir) = vec_norm(h_proj) else {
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
        let mut pts = Vec::with_capacity(4);
        for k in 1..=4 {
            let th = (max_deg * (k as f64) / 4.0).to_radians();
            pts.push(vec_add(
                center,
                vec_add(
                    vec_scale(h_dir, -r_arch * th.cos()),
                    vec_scale(exit_u, r_arch * th.sin()),
                ),
            ));
        }
        pts
    };
    if has_s_stem && vec_dot(s_dir.unwrap(), g_hat) < -0.5 {
        let next_ref = if guide_waypoints.len() >= 3 { guide_waypoints[1] } else { p_e_exit };
        let arc_pts = build_vertical_exit_arc(p_s_exit, s_dir.unwrap(), next_ref);
        s_arch_protect_pts = arc_pts.clone();
        init_poly.extend(arc_pts);
    }
    for &wp in &guide_waypoints[1..guide_waypoints.len().saturating_sub(1)] {
        if dist3(wp, start_tip) > (start_stem_mm * 0.65).max(2.0)
            && dist3(wp, end_tip) > (end_stem_mm * 0.65).max(2.0)
            && dist3(*init_poly.last().unwrap(), wp) > 1.0
        {
            init_poly.push(wp);
        }
    }
    if has_e_stem && vec_dot(e_dir.unwrap(), g_hat) < -0.5 {
        let prev_ref = *init_poly.last().unwrap();
        let arc_pts = build_vertical_exit_arc(p_e_exit, e_dir.unwrap(), prev_ref);
        e_arch_protect_pts = arc_pts.clone();
        for q in arc_pts.into_iter().rev() {
            if dist3(*init_poly.last().unwrap(), q) > 2.0 {
                init_poly.push(q);
            }
        }
    }
    if dist3(*init_poly.last().unwrap(), p_e_exit) > 1.0 {
        init_poly.push(p_e_exit);
    }
    if init_poly.len() < 2 {
        return None;
    }

    let n_nodes = 20usize;
    let m_int = n_nodes - 2; // 18개 내부 노드 × 5점 십자 프로브 = 90점/호출 (호스트 한도 256점 이내!)
    let mut nodes = resample_polyline_uniform(&init_poly, n_nodes);
    if nodes.len() < 4 {
        return None;
    }
    let arc_chain_len = |p0: [f64; 3], rest: &[[f64; 3]]| -> f64 {
        let mut tot = 0.0;
        let mut prev = p0;
        for &q in rest {
            tot += dist3(prev, q);
            prev = q;
        }
        tot
    };
    let init_total_len: f64 = init_poly.windows(2).map(|w| dist3(w[0], w[1])).sum();
    let s_arch_len = arc_chain_len(p_s_exit, &s_arch_protect_pts);
    let e_arch_len = arc_chain_len(p_e_exit, &e_arch_protect_pts);
    let mut s_arch_guard = if has_s_stem && s_arch_len > 1.0 && init_total_len > 1.0 {
        ((s_arch_len / init_total_len) * ((n_nodes - 1) as f64))
            .floor()
            .clamp(2.0, (n_nodes / 2) as f64) as usize
    } else {
        1usize
    };
    let mut e_arch_guard = if has_e_stem && e_arch_len > 1.0 && init_total_len > 1.0 {
        ((e_arch_len / init_total_len) * ((n_nodes - 1) as f64))
            .floor()
            .clamp(2.0, (n_nodes / 2) as f64) as usize
    } else {
        1usize
    };
    if s_arch_guard + e_arch_guard >= n_nodes - 3 {
        let cap = (n_nodes - 4) / 2;
        s_arch_guard = s_arch_guard.min(cap.max(1));
        e_arch_guard = e_arch_guard.min(cap.max(1));
    }
    let s_rigid_arch = (has_s_stem && !s_arch_protect_pts.is_empty()) && eff_req_r >= 20.0;
    let e_rigid_arch = (has_e_stem && !e_arch_protect_pts.is_empty()) && eff_req_r >= 20.0;
    if !s_rigid_arch {
        s_arch_guard = 1;
    }
    if !e_rigid_arch {
        e_arch_guard = 1;
    }
    let s_arch_active = s_rigid_arch;
    let e_arch_active = e_rigid_arch;

    let mut dist_unsupported: HashSet<String> = HashSet::new();
    let mut mesh_skip: HashSet<String> = HashSet::new();

    // 1) 보스/벽 내부 깊숙이 관통한 초기 노드 선행 탈출 + 양단 수평 단자 바닥 지지 여부 판정 (단일 배치 호출)
    let mut init_batch: Vec<[f64; 3]> = Vec::with_capacity(m_int + 4);
    init_batch.extend_from_slice(&nodes[1..(n_nodes - 1)]);
    // 양단 출구 주변 바닥 감지 프로브 (수평 링단자가 볼트홀 바로 위에 놓여도 바닥 기준 유지)
    let s_side_ref = s_dir
        .and_then(|d| vec_norm(vec_cross(d, up_hat)))
        .unwrap_or_else(|| {
            let ax = if up_hat[0].abs() < 0.8 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
            vec_norm(vec_cross(ax, up_hat)).unwrap_or([1.0, 0.0, 0.0])
        });
    let e_side_ref = e_dir
        .and_then(|d| vec_norm(vec_cross(d, up_hat)))
        .unwrap_or(s_side_ref);
    init_batch.push(vec_add(p_s_exit, vec_scale(s_side_ref, bridge_w)));
    init_batch.push(vec_sub(p_s_exit, vec_scale(s_side_ref, bridge_w)));
    init_batch.push(vec_add(p_e_exit, vec_scale(e_side_ref, bridge_w)));
    init_batch.push(vec_sub(p_e_exit, vec_scale(e_side_ref, bridge_w)));

    let (init_hits, any_dist_api) = query_min_distance_across_bodies(
        &obstacle_bodies,
        &init_batch,
        &mut dist_unsupported,
        &mut mesh_skip,
        contact_r,
    );
    if !any_dist_api {
        return None;
    }

    let mut on_contact: Vec<Option<[f64; 3]>> = vec![None; n_nodes];
    // 양단 출구가 수평 바닥면 위에 안착된 경우(예: 링단자) 종방향 홀 브리징의 고정 앵커로 등록
    let s_horiz_on_deck = s_dir.map(|d| vec_dot(d, up_hat).abs() < 0.35).unwrap_or(false)
        && (deck_height_of_probe(init_batch[m_int], &init_hits[m_int], contact_r + 4.0).is_some()
            || deck_height_of_probe(init_batch[m_int + 1], &init_hits[m_int + 1], contact_r + 4.0).is_some());
    let e_horiz_on_deck = e_dir.map(|d| vec_dot(d, up_hat).abs() < 0.35).unwrap_or(false)
        && (deck_height_of_probe(init_batch[m_int + 2], &init_hits[m_int + 2], contact_r + 4.0).is_some()
            || deck_height_of_probe(init_batch[m_int + 3], &init_hits[m_int + 3], contact_r + 4.0).is_some());
    if s_horiz_on_deck {
        on_contact[0] = Some(up_hat);
    }
    if e_horiz_on_deck {
        on_contact[n_nodes - 1] = Some(up_hat);
    }

    let mut contact_events = 0usize;
    for k in 0..m_int {
        let i = k + 1;
        let hit = &init_hits[k];
        if hit.min_dist.is_finite() && hit.min_dist < -0.5 {
            let t_hat = vec_norm(vec_sub(nodes[i + 1], nodes[i - 1])).unwrap_or([1.0, 0.0, 0.0]);
            nodes[i] = find_best_obstacle_escape_point(
                nodes[i],
                hit.closest,
                hit.min_dist,
                hit.exact_distance,
                t_hat,
                &obstacle_bodies,
                &mut dist_unsupported,
                &mut mesh_skip,
                contact_r,
                contact_r + 0.6,
            );
            contact_events += 1;
        }
    }

    let init_chain_len: f64 = nodes.windows(2).map(|w| dist3(w[0], w[1])).sum();
    let base_ds = (init_chain_len / ((n_nodes - 1) as f64)).max(2.5);
    let min_ds = (base_ds * 0.60).max(2.0);
    let max_ds = (base_ds * 1.38).max(min_ds + 1.5);

    let n_iters = if obstacle_bodies.len() <= 2 { 20usize } else { 15usize };

    // 5-점 십자 풋프린트 접촉·홀브리징 단일 배치 평가 클로저용 보조 함수
    let build_cross_probes = |nds: &[[f64; 3]]| -> Vec<[f64; 3]> {
        let mut batch = Vec::with_capacity(m_int * 5);
        for i in 1..(n_nodes - 1) {
            let p = nds[i];
            let raw_t = vec_sub(nds[i + 1], nds[i - 1]);
            let t_horiz = vec_sub(raw_t, vec_scale(up_hat, vec_dot(raw_t, up_hat)));
            let tan_u = vec_norm(t_horiz).unwrap_or_else(|| {
                let ax = if up_hat[0].abs() < 0.8 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
                vec_norm(vec_cross(ax, up_hat)).unwrap_or([1.0, 0.0, 0.0])
            });
            let side_u = vec_norm(vec_cross(tan_u, up_hat)).unwrap_or([0.0, 1.0, 0.0]);
            batch.push(p);
            batch.push(vec_add(p, vec_scale(side_u, bridge_w)));
            batch.push(vec_sub(p, vec_scale(side_u, bridge_w)));
            batch.push(vec_add(p, vec_scale(tan_u, bridge_w)));
            batch.push(vec_sub(p, vec_scale(tan_u, bridge_w)));
        }
        batch
    };

    // 2) 중력 + 5-점 십자 홀 브리징 + 종방향 홀 브리징 + 탄성 강성 + 정밀 SDF 표면 접촉 반복
    for iter in 0..n_iters {
        let frac = (iter as f64) / (n_iters as f64);
        let step_g = 2.6 * (1.0 - 0.50 * frac);

        // (A) 중력 인가 (v1.22.0: 실제 원호 호장 비율로 산출한 수직 출구 원호 구간은 중력으로 찌그러지지 않게 보호!)
        for i in 1..(n_nodes - 1) {
            let ws = if has_s_stem {
                if i <= s_arch_guard {
                    0.0
                } else {
                    (((i - s_arch_guard) as f64) / 3.0).min(1.0)
                }
            } else {
                1.0
            };
            let we = if has_e_stem {
                let d_end = n_nodes - 1 - i;
                if d_end <= e_arch_guard {
                    0.0
                } else {
                    (((d_end - e_arch_guard) as f64) / 3.0).min(1.0)
                }
            } else {
                1.0
            };
            let grounded_floor = on_contact[i]
                .map(|n| vec_dot(n, up_hat) > 0.72)
                .unwrap_or(false);
            let g_step = if grounded_floor { step_g * 0.35 } else { step_g };
            nodes[i] = vec_add(nodes[i], vec_scale(g_hat, g_step * ws * we));
        }

        // (B) 종방향 홀/슬롯 브리징: 좌우 7노드 이내 바닥 지지면이 같은 높이(|Δh| < 4mm)이면 홀 위를 평탄하게 교량 지지
        for i in 1..(n_nodes - 1) {
            let is_floor = on_contact[i]
                .map(|n| vec_dot(n, up_hat) > 0.72)
                .unwrap_or(false);
            if is_floor {
                continue;
            }
            let left_f = (1..=7)
                .filter_map(|d| i.checked_sub(d))
                .find(|&li| on_contact[li].map(|n| vec_dot(n, up_hat) > 0.72).unwrap_or(false));
            let right_f = (1..=7)
                .map(|d| i + d)
                .take_while(|&ri| ri < n_nodes)
                .find(|&ri| on_contact[ri].map(|n| vec_dot(n, up_hat) > 0.72).unwrap_or(false));
            if let (Some(li), Some(ri)) = (left_f, right_f) {
                let hl = height_of(nodes[li]);
                let hr = height_of(nodes[ri]);
                if (hl - hr).abs() < 4.0 {
                    let t = ((i - li) as f64) / ((ri - li).max(1) as f64);
                    let h_bridge = hl * (1.0 - t) + hr * t;
                    if height_of(nodes[i]) < h_bridge {
                        nodes[i] = lift_to_height(nodes[i], h_bridge);
                    }
                }
            }
        }

        // (C) 탄성 굽힘 강성 & 바닥 착지부 부드러운 엘보 + 양단 접선(C1) 유지
        //     (v1.22.0: 수직 출구 원호 노드는 라플라시안 수축을 건너뛰어 실제 외피 R_req 원호 높이를 보존!)
        let mut next_nodes = nodes.clone();
        for i in 1..(n_nodes - 1) {
            let in_s_arch = s_arch_active && i <= s_arch_guard;
            let in_e_arch = e_arch_active && (n_nodes - 1 - i) <= e_arch_guard;
            if in_s_arch || in_e_arch {
                continue;
            }
            let prev = nodes[i - 1];
            let cur = nodes[i];
            let next = nodes[i + 1];
            let mut m_target = [
                0.5 * (prev[0] + next[0]),
                0.5 * (prev[1] + next[1]),
                0.5 * (prev[2] + next[2]),
            ];

            if i == 1 && has_s_stem {
                let ds0 = dist3(nodes[0], cur).max(min_ds);
                let p_tan = vec_add(nodes[0], vec_scale(s_dir.unwrap(), ds0));
                let w_tan = if vec_dot(s_dir.unwrap(), g_hat) < -0.5 { 0.45 } else { 0.58 };
                m_target = [
                    p_tan[0] * w_tan + m_target[0] * (1.0 - w_tan),
                    p_tan[1] * w_tan + m_target[1] * (1.0 - w_tan),
                    p_tan[2] * w_tan + m_target[2] * (1.0 - w_tan),
                ];
            } else if i == n_nodes - 2 && has_e_stem {
                let dse = dist3(nodes[n_nodes - 1], cur).max(min_ds);
                let p_tan = vec_add(nodes[n_nodes - 1], vec_scale(e_dir.unwrap(), dse));
                let w_tan = if vec_dot(e_dir.unwrap(), g_hat) < -0.5 { 0.45 } else { 0.58 };
                m_target = [
                    p_tan[0] * w_tan + m_target[0] * (1.0 - w_tan),
                    p_tan[1] * w_tan + m_target[1] * (1.0 - w_tan),
                    p_tan[2] * w_tan + m_target[2] * (1.0 - w_tan),
                ];
            }

            let r_loc = circumradius_3pts(prev, cur, next);
            let tight_bend = r_loc.map(|r| r < eff_req_r).unwrap_or(false);
            let alpha = if tight_bend { 0.46 } else { 0.30 };
            let mut delta = vec_scale(vec_sub(m_target, cur), alpha);

            if let Some(n_out) = on_contact[i] {
                let vn = vec_dot(delta, n_out);
                if vn > 0.0 && !tight_bend {
                    delta = vec_sub(delta, vec_scale(n_out, vn));
                }
            }
            next_nodes[i] = vec_add(cur, delta);
        }
        nodes = next_nodes;

        // (D) 균일 호장 분포 유지 (PBD 2패스)
        for _ in 0..2 {
            for i in 0..(n_nodes - 1) {
                let diff = vec_sub(nodes[i + 1], nodes[i]);
                let d = vec_len(diff);
                if d < 1e-6 {
                    continue;
                }
                let tgt = d.clamp(min_ds, max_ds);
                if (d - tgt).abs() < 1e-4 {
                    continue;
                }
                let corr = vec_scale(diff, (d - tgt) / d);
                let pin_i = (s_arch_active && i <= s_arch_guard)
                    || (e_arch_active && (n_nodes - 1 - i) <= e_arch_guard);
                let pin_j = (s_arch_active && (i + 1) <= s_arch_guard)
                    || (e_arch_active && (n_nodes - 1 - (i + 1)) <= e_arch_guard);
                if i == 0 || pin_i {
                    if !pin_j && i + 1 < n_nodes - 1 {
                        nodes[i + 1] = vec_sub(nodes[i + 1], corr);
                    }
                } else if i + 1 == n_nodes - 1 || pin_j {
                    nodes[i] = vec_add(nodes[i], corr);
                } else {
                    nodes[i] = vec_add(nodes[i], vec_scale(corr, 0.5));
                    nodes[i + 1] = vec_sub(nodes[i + 1], vec_scale(corr, 0.5));
                }
            }
        }

        // (E) 정밀 3D CAD 표면 접촉 투영 + 5-점 십자 볼트 관통홀 즉시 교량 지지 (단일 90점 배치 호출!)
        let cross_pts = build_cross_probes(&nodes);
        let (hits, _) = query_min_distance_across_bodies(
            &obstacle_bodies,
            &cross_pts,
            &mut dist_unsupported,
            &mut mesh_skip,
            contact_r,
        );
        let deck_probe_d = contact_r + 4.5;
        for k in 0..m_int {
            let i = k + 1;
            let base = k * 5;
            let h_c = &hits[base];
            let mut cur_contact: Option<[f64; 3]> = None;

            // 1) 중심점 직접 표면 접촉/관통 밀어내기
            if h_c.min_dist.is_finite() {
                if h_c.min_dist < contact_r {
                    let n_out = if h_c.exact_distance && h_c.min_dist > 1e-4 {
                        vec_norm(vec_sub(nodes[i], h_c.closest)).unwrap_or(up_hat)
                    } else if h_c.exact_distance && h_c.min_dist < -1e-4 {
                        vec_norm(vec_sub(h_c.closest, nodes[i])).unwrap_or(up_hat)
                    } else {
                        up_hat
                    };
                    nodes[i] = vec_add(h_c.closest, vec_scale(n_out, contact_r));
                    cur_contact = Some(n_out);
                    contact_events += 1;
                } else if h_c.min_dist <= contact_r + 0.45 {
                    cur_contact = vec_norm(vec_sub(nodes[i], h_c.closest));
                }
            }

            // 2) 5-점 십자 풋프린트 볼트 관통홀/슬롯 교량 감지 (중심이 바닥면에 직접 안 닿아도 홀 위면 즉시 지지!)
            let is_already_floor = cur_contact
                .map(|n| vec_dot(n, up_hat) > 0.72)
                .unwrap_or(false);
            if !is_already_floor {
                let d_l = deck_height_of_probe(cross_pts[base + 1], &hits[base + 1], deck_probe_d);
                let d_r = deck_height_of_probe(cross_pts[base + 2], &hits[base + 2], deck_probe_d);
                let d_f = deck_height_of_probe(cross_pts[base + 3], &hits[base + 3], deck_probe_d);
                let d_b = deck_height_of_probe(cross_pts[base + 4], &hits[base + 4], deck_probe_d);
                let mut d_vals: Vec<f64> = Vec::with_capacity(4);
                for opt in [d_l, d_r, d_f, d_b] {
                    if let Some(h) = opt {
                        d_vals.push(h);
                    }
                }
                let wall_arms = (1..=4)
                    .filter(|&a| is_wall_probe(cross_pts[base + a], &hits[base + a], contact_r + 3.0))
                    .count();
                let opp_side_ok = matches!((d_l, d_r), (Some(a), Some(b)) if (a - b).abs() <= 3.5);
                let opp_tan_ok = matches!((d_f, d_b), (Some(a), Some(b)) if (a - b).abs() <= 3.5);
                let spread_ok = if d_vals.len() >= 2 {
                    let mn = d_vals.iter().copied().fold(f64::INFINITY, f64::min);
                    let mx = d_vals.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                    (mx - mn) <= 3.5
                } else {
                    false
                };
                // 3개 이상 팔이 동일 높이 바닥 감지 OR 마주보는 한 쌍이 바닥 감지 OR 보스 벽 인접 홀(2팔 바닥 + 1팔 벽)
                let over_hole = opp_side_ok
                    || opp_tan_ok
                    || (d_vals.len() >= 3 && spread_ok)
                    || (d_vals.len() >= 2 && spread_ok && wall_arms >= 1);
                if over_hole && !d_vals.is_empty() {
                    let avg_deck = d_vals.iter().sum::<f64>() / (d_vals.len() as f64);
                    let h_bridge = avg_deck + contact_r;
                    if height_of(nodes[i]) <= h_bridge + 0.55 {
                        nodes[i] = lift_to_height(nodes[i], h_bridge);
                        cur_contact = Some(up_hat);
                        contact_events += 1;
                    }
                }
            }
            on_contact[i] = cur_contact;
        }
    }

    // 3) 최종 순수 접촉 + 홀 브리징 정밀 보정
    let final_cross = build_cross_probes(&nodes);
    let (final_hits, _) = query_min_distance_across_bodies(
        &obstacle_bodies,
        &final_cross,
        &mut dist_unsupported,
        &mut mesh_skip,
        contact_r,
    );
    let mut grounded_count = 0usize;
    let deck_probe_d = contact_r + 4.5;
    for k in 0..m_int {
        let i = k + 1;
        let base = k * 5;
        let hit = &final_hits[base];
        let mut floor_locked = false;
        if hit.min_dist.is_finite() {
            if hit.min_dist < contact_r {
                let n_out = if hit.exact_distance && hit.min_dist > 1e-4 {
                    vec_norm(vec_sub(nodes[i], hit.closest)).unwrap_or(up_hat)
                } else if hit.exact_distance && hit.min_dist < -1e-4 {
                    vec_norm(vec_sub(hit.closest, nodes[i])).unwrap_or(up_hat)
                } else {
                    up_hat
                };
                nodes[i] = vec_add(hit.closest, vec_scale(n_out, contact_r));
                grounded_count += 1;
                floor_locked = vec_dot(n_out, up_hat) > 0.72;
            } else if hit.min_dist <= contact_r + 0.45 {
                grounded_count += 1;
                floor_locked = vec_norm(vec_sub(nodes[i], hit.closest))
                    .map(|n| vec_dot(n, up_hat) > 0.72)
                    .unwrap_or(false);
            }
        }
        if !floor_locked {
            let d_l = deck_height_of_probe(final_cross[base + 1], &final_hits[base + 1], deck_probe_d);
            let d_r = deck_height_of_probe(final_cross[base + 2], &final_hits[base + 2], deck_probe_d);
            let d_f = deck_height_of_probe(final_cross[base + 3], &final_hits[base + 3], deck_probe_d);
            let d_b = deck_height_of_probe(final_cross[base + 4], &final_hits[base + 4], deck_probe_d);
            let d_vals: Vec<f64> = [d_l, d_r, d_f, d_b].into_iter().flatten().collect();
            let opp_ok = matches!((d_l, d_r), (Some(a), Some(b)) if (a - b).abs() <= 3.5)
                || matches!((d_f, d_b), (Some(a), Some(b)) if (a - b).abs() <= 3.5);
            if (opp_ok || d_vals.len() >= 3) && !d_vals.is_empty() {
                let avg_deck = d_vals.iter().sum::<f64>() / (d_vals.len() as f64);
                let h_bridge = avg_deck + contact_r;
                if height_of(nodes[i]) <= h_bridge + 0.55 {
                    nodes[i] = lift_to_height(nodes[i], h_bridge);
                    grounded_count += 1;
                }
            }
        }
    }

    // v1.9.0: 다른 기존 하네스(회색 선 등)와 교차 시 +반중력(up_hat) 방향으로 자연스럽게 아치 상승!
    let other_harnesses = collect_other_harness_body_names(exclude_bodies);
    if !other_harnesses.is_empty() {
        let lifted = lift_over_existing_harnesses(
            &mut nodes,
            &other_harnesses,
            up_hat,
            bundle_od * 0.5,
            clearance_mm,
            1,
            1,
        );
        if lifted > 0 {
            contact_events += lifted;
            // v1.26.0: 아치 상승 보정 후에도 솔리드 장애물(보스·플랜지 등) 안으로 파고든 노드가 있으면 즉시 표면 바깥으로 재투영!
            let post_pts: Vec<[f64; 3]> = nodes[1..(nodes.len() - 1)].to_vec();
            if !post_pts.is_empty() && !obstacle_bodies.is_empty() {
                let (post_hits, _) = query_min_distance_across_bodies(
                    &obstacle_bodies,
                    &post_pts,
                    &mut dist_unsupported,
                    &mut mesh_skip,
                    contact_r,
                );
                for (k, hit) in post_hits.iter().enumerate() {
                    if hit.min_dist.is_finite() && hit.min_dist < contact_r {
                        let idx = k + 1;
                        let n_out = if hit.exact_distance && hit.min_dist > 1e-4 {
                            vec_norm(vec_sub(nodes[idx], hit.closest)).unwrap_or(up_hat)
                        } else if hit.exact_distance && hit.min_dist < -1e-4 {
                            vec_norm(vec_sub(hit.closest, nodes[idx])).unwrap_or(up_hat)
                        } else {
                            up_hat
                        };
                        nodes[idx] = vec_add(hit.closest, vec_scale(n_out, contact_r));
                    }
                }
            }
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Cross] 기존 하네스 {}개 교차 감지 → 위로 넘어가기 아치 {}곳 보정 (이격 {:.1}mm)",
                    other_harnesses.len(),
                    lifted,
                    clearance_mm.max(0.5)
                ),
            );
        }
    }

    // 4) 4점 공선 단자 스템 + 균일 간격 내부 제어점 조립
    //    (v1.22.0: 강성 외피 원호 시에만 정점을 보존하도록 간격 하한 조정, 얇은 선은 기존 1.8×OD 유지로 SMLib 안전 확보)
    let min_ctrl_gap = if s_arch_active || e_arch_active {
        (bundle_od * 1.15).max(5.0)
    } else {
        (bundle_od * 1.8).max(5.5)
    };
    let mut ctrl: Vec<[f64; 3]> = Vec::with_capacity(24);
    if has_s_stem && dist3(start_tip, p_s_exit) > 1.5 {
        let sd = s_dir.unwrap();
        let ds_s = (start_stem_mm * 0.22).clamp(2.0, (start_stem_mm / 3.0).max(2.0));
        ctrl.push(start_tip);
        ctrl.push(vec_sub(p_s_exit, vec_scale(sd, 2.0 * ds_s)));
        ctrl.push(vec_sub(p_s_exit, vec_scale(sd, ds_s)));
        ctrl.push(p_s_exit);
    } else {
        ctrl.push(start_tip);
    }
    let prot_s = ctrl.len();

    for i in 1..(n_nodes - 1) {
        let pt = nodes[i];
        if dist3(*ctrl.last().unwrap(), pt) >= min_ctrl_gap && dist3(pt, p_e_exit) >= min_ctrl_gap {
            ctrl.push(pt);
        }
    }

    let prot_e = if has_e_stem && dist3(p_e_exit, end_tip) > 1.5 {
        let ed = e_dir.unwrap();
        let ds_e = (end_stem_mm * 0.22).clamp(2.0, (end_stem_mm / 3.0).max(2.0));
        ctrl.push(p_e_exit);
        ctrl.push(vec_sub(p_e_exit, vec_scale(ed, ds_e)));
        ctrl.push(vec_sub(p_e_exit, vec_scale(ed, 2.0 * ds_e)));
        ctrl.push(end_tip);
        4
    } else {
        ctrl.push(end_tip);
        1
    };

    // 5) SMLib Bad NonMonotonic CPts 원천 차단 곡률 정화 (단자 4점 스템은 0.000mm 불변 보존!)
    sanitize_control_points_for_smlib_pipe(&mut ctrl, bundle_od * 0.5, prot_s, prot_e);

    // 6) 실제 평가 B-스플라인 곡선 3패스 보정 (볼록 보스 감싸기 시 볼록껍질 수축만 정밀 보정)
    let exempt_s = if has_s_stem { start_stem_mm.clamp(4.0, 28.0) } else { 3.5 };
    let exempt_e = if has_e_stem { end_stem_mm.clamp(4.0, 28.0) } else { 3.5 };
    for _ in 0..3 {
        let lo_c = prot_s.min(ctrl.len().saturating_sub(1));
        let hi_c = ctrl.len().saturating_sub(prot_e);
        let (samples, cum_s) = sample_centerline_for_kind(&ctrl, "control_spline_3d");
        let tot = cum_s.last().copied().unwrap_or(0.0);
        if samples.len() < 4 || tot < 8.0 || lo_c >= hi_c {
            break;
        }
        let s_lo = exempt_s.min(tot * 0.25);
        let s_hi = (tot - exempt_e).max(tot * 0.75);
        if s_hi <= s_lo + 1.0 {
            break;
        }
        let n_chk = 32usize;
        let mut chk_pts = Vec::with_capacity(n_chk);
        for k in 0..n_chk {
            let s_t = s_lo + (s_hi - s_lo) * (k as f64) / ((n_chk - 1) as f64);
            let mut idx = 0usize;
            while idx + 1 < cum_s.len() && cum_s[idx + 1] < s_t {
                idx += 1;
            }
            let ni = (idx + 1).min(samples.len() - 1);
            let den = (cum_s[ni] - cum_s[idx]).max(1e-6);
            let lt = ((s_t - cum_s[idx]) / den).clamp(0.0, 1.0);
            chk_pts.push([
                samples[idx][0] + (samples[ni][0] - samples[idx][0]) * lt,
                samples[idx][1] + (samples[ni][1] - samples[idx][1]) * lt,
                samples[idx][2] + (samples[ni][2] - samples[idx][2]) * lt,
            ]);
        }
        let (chits, _) = query_min_distance_across_bodies(
            &obstacle_bodies,
            &chk_pts,
            &mut dist_unsupported,
            &mut mesh_skip,
            contact_r,
        );
        let mut nudged = false;
        let mut best_push: HashMap<usize, [f64; 3]> = HashMap::new();
        for (q, hit) in chk_pts.iter().zip(chits.iter()) {
            if !hit.min_dist.is_finite() || hit.min_dist >= contact_r - 0.04 {
                continue;
            }
            let deficit = (contact_r - hit.min_dist) * 1.40 + 0.12;
            let n_out = if hit.min_dist > 1e-4 {
                vec_norm(vec_sub(*q, hit.closest)).unwrap_or(up_hat)
            } else if hit.min_dist < -1e-4 {
                vec_norm(vec_sub(hit.closest, *q)).unwrap_or(up_hat)
            } else {
                up_hat
            };
            let push_v = vec_scale(n_out, deficit);
            let mut near = lo_c;
            let mut near_d = f64::INFINITY;
            for ci in lo_c..hi_c {
                let d = dist3(ctrl[ci], *q);
                if d < near_d {
                    near_d = d;
                    near = ci;
                }
            }
            let entry = best_push.entry(near).or_insert([0.0, 0.0, 0.0]);
            if vec_len(push_v) > vec_len(*entry) {
                *entry = push_v;
            }
            nudged = true;
        }
        if !nudged {
            break;
        }
        for (ci, pv) in best_push {
            ctrl[ci] = vec_add(ctrl[ci], pv);
        }
    }

    // v1.10.2: 6단계 B-스플라인 평가 보정 이후에 다시 한 번 SMLib 자가교차/역폴딩 정화!
    // (수정 모드·VG95234·수직 핀단자·내장 커넥터에서 Bad NonMonotonic CPts 원천 차단)
    sanitize_control_points_for_smlib_pipe(&mut ctrl, bundle_od * 0.5, prot_s, prot_e);

    let checked_bodies: Vec<String> = obstacle_bodies
        .into_iter()
        .filter(|b| !mesh_skip.contains(b))
        .collect();
    let checked_count = checked_bodies.len();
    let mode_tag = if selective_mode { "선택 장애물" } else { "장면 전체" };
    log_msg(
        Level::Info,
        &format!(
            "[Harness-Gravity] 3D 중력 자연 안착({mode_tag}, 방향={gravity_mode}): {}개 바디({}) | 표면 밀착 노드 {grounded_count}개 · 이격 여유 {eff_clear:.1}mm (중심 {contact_r:.2}mm)",
            checked_count,
            checked_bodies.join(", ")
        ),
    );
    Some((ctrl, checked_count, contact_events.max(grounded_count), checked_bodies))
}

/// v1.3.5: 생성·수정 시 사용자가 지정한 `target_length_mm`(>0)에 맞춰
/// - 중력 안착(`gravity_flush`) 모드에서는 보스 반대쪽 수평(바닥 밀착) 여유 아치로 길이를 흡수하고
/// - 일반/우회 모드에서는 `sag_dir_vec` 방향으로 부드럽게 부풀려 정확한 총 길이를 맞춥니다.
/// - 양단 단자 4점 직선 스템(`0..prot_s`, `n-prot_e..n`)은 0.000mm 불변으로 보호합니다.
#[allow(clippy::too_many_arguments)]
fn fit_spline_to_target_length_mm(
    spline_pts: &mut Vec<[f64; 3]>,
    use_control: &mut bool,
    target_len_mm: f64,
    bundle_od: f64,
    prot_s: usize,
    prot_e: usize,
    gravity_mode: &str,
    prefer_planar_flush: bool,
    obstacle_bodies: &[String],
    clearance_mm: f64,
    sag_dir_vec: [f64; 3],
) -> Option<(f64, f64, &'static str)> {
    if !target_len_mm.is_finite() || target_len_mm <= 0.5 || spline_pts.len() < 2 {
        return None;
    }
    let eff_kind_init = if *use_control && spline_pts.len() >= 3 {
        "control_spline_3d"
    } else {
        "auto_spline_3d"
    };
    let cur_len = crate::strip_engine::sample_centerline_for_kind(spline_pts, eff_kind_init)
        .1
        .last()
        .copied()
        .unwrap_or(0.0);
    if target_len_mm <= cur_len + 0.45 {
        if target_len_mm + 1.0 < cur_len {
            log_msg(
                Level::Warn,
                &format!(
                    "[Harness-Len] 목표 선 길이({target_len_mm:.1}mm)가 현재 자연 경로({cur_len:.1}mm)보다 짧아 현재 경로를 유지합니다."
                ),
            );
        }
        return None;
    }

    let extra_needed = target_len_mm - cur_len;
    // 내부 자유 제어점이 부족하면(2~4점 경로) 양단 보호점을 유지한 채 내부를 균일 분할해 부드러운 아치 확보
    let min_needed_pts = prot_s + prot_e + 3;
    if spline_pts.len() < min_needed_pts {
        let p_a = spline_pts[prot_s.saturating_sub(1)];
        let p_b = spline_pts[spline_pts.len() - prot_e.max(1)];
        let insert_at = prot_s.min(spline_pts.len().saturating_sub(prot_e));
        let remove_end = spline_pts.len().saturating_sub(prot_e);
        if remove_end >= insert_at {
            spline_pts.drain(insert_at..remove_end);
        }
        let n_add = 5usize;
        for k in 1..=n_add {
            let t = (k as f64) / ((n_add + 1) as f64);
            spline_pts.insert(
                insert_at + (k - 1),
                [
                    p_a[0] + (p_b[0] - p_a[0]) * t,
                    p_a[1] + (p_b[1] - p_a[1]) * t,
                    p_a[2] + (p_b[2] - p_a[2]) * t,
                ],
            );
        }
    }
    *use_control = true;

    let n = spline_pts.len();
    let lo = prot_s.min(n.saturating_sub(1));
    let hi = n.saturating_sub(prot_e);
    if lo >= hi {
        return None;
    }

    let up_hat = vec_neg(gravity_dir_vector(gravity_mode));
    let p_s = spline_pts[0];
    let p_e = spline_pts[n - 1];
    let chord_mid = vec_scale(vec_add(p_s, p_e), 0.5);
    let chord_vec = vec_sub(p_e, p_s);
    let mut cur_mid = [0.0; 3];
    for &pt in &spline_pts[lo..hi] {
        cur_mid = vec_add(cur_mid, pt);
    }
    cur_mid = vec_scale(cur_mid, 1.0 / ((hi - lo) as f64));

    let (bow_dir, side_label) = if prefer_planar_flush {
        let h_chord = vec_sub(chord_vec, vec_scale(up_hat, vec_dot(chord_vec, up_hat)));
        let lat_base = vec_norm(vec_cross(h_chord, up_hat))
            .unwrap_or_else(|| {
                let ax = if up_hat[0].abs() < 0.8 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
                vec_norm(vec_cross(ax, up_hat)).unwrap_or([1.0, 0.0, 0.0])
            });
        // 이미 한쪽(예: 중앙 보스 바깥쪽)으로 휘어져 있는 경우 그 바깥 방향을 유지해 보스를 되관통하지 않음!
        let cur_off = vec_dot(vec_sub(cur_mid, chord_mid), lat_base);
        let dir_candidate = if cur_off.abs() > 2.0 {
            if cur_off > 0.0 { lat_base } else { vec_neg(lat_base) }
        } else if !obstacle_bodies.is_empty() {
            let mut du = HashSet::new();
            let mut ms = HashSet::new();
            let probe_p = vec_add(cur_mid, vec_scale(lat_base, 18.0));
            let probe_n = vec_sub(cur_mid, vec_scale(lat_base, 18.0));
            let (hits, ok) = query_min_distance_across_bodies(
                obstacle_bodies,
                &[probe_p, probe_n],
                &mut du,
                &mut ms,
                bundle_od * 0.5 + clearance_mm,
            );
            if ok && hits[1].min_dist > hits[0].min_dist + 0.5 {
                vec_neg(lat_base)
            } else {
                lat_base
            }
        } else {
            lat_base
        };
        (dir_candidate, "수평·바닥밀착 아치")
    } else {
        let ch_u = vec_norm(chord_vec).unwrap_or([1.0, 0.0, 0.0]);
        let perp = vec_sub(sag_dir_vec, vec_scale(ch_u, vec_dot(sag_dir_vec, ch_u)));
        let dir = vec_norm(perp).unwrap_or_else(|| {
            let ax = if ch_u[2].abs() < 0.85 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
            vec_norm(vec_cross(ch_u, ax)).unwrap_or([0.0, 1.0, 0.0])
        });
        (dir, "여유 아치")
    };

    // v1.3.5: 중력 안착(prefer_planar_flush) 시 이미 완성된 양단 수직 핀 아치 숄더를 건드리지 않도록
    // 바닥면 높이(중앙값 ±2.0mm) 구간의 내부 제어점만 수평 아치 대상으로 선택
    let (bow_lo, bow_hi) = if prefer_planar_flush && hi >= lo + 5 {
        let mut hs: Vec<f64> = spline_pts[lo..hi]
            .iter()
            .map(|pt| vec_dot(*pt, up_hat))
            .collect();
        hs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let floor_h = hs[hs.len() / 2];
        let mut bl = lo;
        while bl + 3 < hi && vec_dot(spline_pts[bl], up_hat) > floor_h + 2.0 {
            bl += 1;
        }
        let mut bh = hi;
        while bh > bl + 3 && vec_dot(spline_pts[bh - 1], up_hat) > floor_h + 2.0 {
            bh -= 1;
        }
        if bh >= bl + 2 {
            (bl, bh)
        } else {
            (lo, hi)
        }
    } else {
        (lo, hi)
    };
    let san_ps = bow_lo.max(prot_s);
    let san_pe = (n - bow_hi).max(prot_e);

    let base_pts = spline_pts.clone();
    let base_arc: Vec<f64> = {
        let mut acc = vec![0.0; n];
        for i in 1..n {
            acc[i] = acc[i - 1] + dist3(base_pts[i - 1], base_pts[i]);
        }
        acc
    };
    let s_lo = base_arc[bow_lo.saturating_sub(1)];
    let s_hi = base_arc[bow_hi.min(n - 1)];
    let s_span = (s_hi - s_lo).max(1e-6);

    // Hann 윈도우(sin²(πu)): 양단 경계에서 변위=0, 기울기=0이라 급꺾임/아치 붕괴 없이 매끄럽게 확장
    let eval_bow = |h: f64| -> Vec<[f64; 3]> {
        let mut c = base_pts.clone();
        for i in bow_lo..bow_hi {
            let u = ((base_arc[i] - s_lo) / s_span).clamp(0.0, 1.0);
            let s = (std::f64::consts::PI * u).sin();
            let w = s * s;
            c[i] = vec_add(base_pts[i], vec_scale(bow_dir, h * w));
        }
        c
    };

    let len_of = |c: &[[f64; 3]]| -> f64 {
        crate::strip_engine::sample_centerline_for_kind(c, "control_spline_3d")
            .1
            .last()
            .copied()
            .unwrap_or(0.0)
    };

    let mut lo_h = 0.0_f64;
    let mut hi_h = (extra_needed * 1.6).max(16.0);
    for _ in 0..8 {
        if len_of(&eval_bow(hi_h)) >= target_len_mm || hi_h > 2500.0 {
            break;
        }
        hi_h *= 1.8;
    }
    for _ in 0..26 {
        let mid_h = 0.5 * (lo_h + hi_h);
        if len_of(&eval_bow(mid_h)) < target_len_mm {
            lo_h = mid_h;
        } else {
            hi_h = mid_h;
        }
    }
    let mut best_h = 0.5 * (lo_h + hi_h);
    let mut best_pts = eval_bow(best_h);

    let enforce_clearance_and_sanitize = |pts: &mut Vec<[f64; 3]>| {
        if prefer_planar_flush && !obstacle_bodies.is_empty() && bow_lo < pts.len() {
            let end_idx = pts.len().saturating_sub(san_pe).max(bow_lo);
            if end_idx > bow_lo {
                let contact_r = (bundle_od * 0.5 + clearance_mm.clamp(0.0, 30.0) + 0.05).max(0.35);
                let mut du = HashSet::new();
                let mut ms = HashSet::new();
                let (hits, ok) = query_min_distance_across_bodies(
                    obstacle_bodies,
                    &pts[bow_lo..end_idx],
                    &mut du,
                    &mut ms,
                    contact_r,
                );
                if ok {
                    for (k, hit) in hits.iter().enumerate() {
                        if hit.min_dist.is_finite() && hit.min_dist < contact_r - 0.05 {
                            let i = bow_lo + k;
                            let n_out = if hit.exact_distance && hit.min_dist > 1e-4 {
                                vec_norm(vec_sub(pts[i], hit.closest)).unwrap_or(up_hat)
                            } else {
                                bow_dir
                            };
                            let mut pushed = vec_add(hit.closest, vec_scale(n_out, contact_r));
                            let h_diff = vec_dot(vec_sub(pts[i], pushed), up_hat);
                            if h_diff > 0.0 {
                                pushed = vec_add(pushed, vec_scale(up_hat, h_diff));
                            }
                            pts[i] = pushed;
                        }
                    }
                }
                // 샘플링된 실제 B-스플라인 곡선 기준 보스 측면 비관통 2패스 보정 (바닥 높이 보존)
                for _ in 0..2 {
                    let (sm, cs) = crate::strip_engine::sample_centerline_for_kind(pts, "control_spline_3d");
                    let tot = cs.last().copied().unwrap_or(0.0);
                    let e_idx = pts.len().saturating_sub(san_pe).max(bow_lo);
                    if sm.len() < 4 || tot < 12.0 || e_idx <= bow_lo {
                        break;
                    }
                    let chk_lo = 18.0_f64.min(tot * 0.22);
                    let chk_hi = (tot - 16.0).max(tot * 0.78);
                    if chk_hi <= chk_lo + 1.0 {
                        break;
                    }
                    let n_chk = 28usize;
                    let mut chk_pts = Vec::with_capacity(n_chk);
                    for m in 0..n_chk {
                        let st = chk_lo + (chk_hi - chk_lo) * (m as f64) / ((n_chk - 1) as f64);
                        let mut ix = 0usize;
                        while ix + 1 < cs.len() && cs[ix + 1] < st {
                            ix += 1;
                        }
                        let ni = (ix + 1).min(sm.len() - 1);
                        let den = (cs[ni] - cs[ix]).max(1e-6);
                        let f = ((st - cs[ix]) / den).clamp(0.0, 1.0);
                        chk_pts.push([
                            sm[ix][0] + (sm[ni][0] - sm[ix][0]) * f,
                            sm[ix][1] + (sm[ni][1] - sm[ix][1]) * f,
                            sm[ix][2] + (sm[ni][2] - sm[ix][2]) * f,
                        ]);
                    }
                    let (chits, cok) = query_min_distance_across_bodies(
                        obstacle_bodies,
                        &chk_pts,
                        &mut du,
                        &mut ms,
                        contact_r,
                    );
                    if !cok {
                        break;
                    }
                    let mut nudged = false;
                    for (q, hit) in chk_pts.iter().zip(chits.iter()) {
                        if !hit.min_dist.is_finite() || hit.min_dist >= contact_r - 0.04 {
                            continue;
                        }
                        let def = (contact_r - hit.min_dist) * 1.45 + 0.14;
                        let n_out = if hit.min_dist > 1e-4 {
                            vec_norm(vec_sub(*q, hit.closest)).unwrap_or(bow_dir)
                        } else if hit.min_dist < -1e-4 {
                            vec_norm(vec_sub(hit.closest, *q)).unwrap_or(bow_dir)
                        } else {
                            bow_dir
                        };
                        let mut near = bow_lo;
                        let mut nd = f64::INFINITY;
                        for ci in bow_lo..e_idx {
                            let d = dist3(pts[ci], *q);
                            if d < nd {
                                nd = d;
                                near = ci;
                            }
                        }
                        let orig_h = vec_dot(pts[near], up_hat);
                        let mut np = vec_add(pts[near], vec_scale(n_out, def));
                        let dh = orig_h - vec_dot(np, up_hat);
                        if dh > 0.0 {
                            np = vec_add(np, vec_scale(up_hat, dh));
                        }
                        pts[near] = np;
                        nudged = true;
                    }
                    if !nudged {
                        break;
                    }
                }
            }
        }
        if !prefer_planar_flush {
            sanitize_control_points_for_smlib_pipe(pts, bundle_od * 0.5, san_ps, san_pe);
        } else {
            // 중력 안착 경로는 양단 숄더가 이미 검증 완료되었으므로 바닥 아치 구간에서 최소 반경 미달일 때만 보정
            let (sm, _) = crate::strip_engine::sample_centerline_for_kind(pts, "control_spline_3d");
            let floor_r = crate::strip_engine::compute_min_curvature_radius(&sm).map(|(r, _)| r);
            if floor_r.map(|r| r < (bundle_od * 0.95).max(2.6)).unwrap_or(false) && san_ps + san_pe + 2 < pts.len() {
                sanitize_control_points_for_smlib_pipe(pts, bundle_od * 0.5, san_ps, san_pe);
            }
        }
    };

    enforce_clearance_and_sanitize(&mut best_pts);
    let mut final_len = len_of(&best_pts);
    // 클리어런스/스무딩 보정으로 오차가 커졌으면 보정 포함 실측 길이 기준 폐루프 재탐색(최대 6회)
    if (final_len - target_len_mm).abs() > 1.2 {
        let mut c_lo = (best_h * 0.5).max(0.0);
        let mut c_hi = (best_h * 1.8).max(best_h + 10.0);
        if final_len < target_len_mm {
            c_lo = best_h;
        } else {
            c_hi = best_h;
        }
        for _ in 0..6 {
            let mh = 0.5 * (c_lo + c_hi);
            let mut cand = eval_bow(mh);
            enforce_clearance_and_sanitize(&mut cand);
            let ml = len_of(&cand);
            if (ml - target_len_mm).abs() < (final_len - target_len_mm).abs() {
                best_h = mh;
                best_pts = cand;
                final_len = ml;
            }
            if ml < target_len_mm {
                c_lo = mh;
            } else {
                c_hi = mh;
            }
        }
    }
    *spline_pts = best_pts;
    log_msg(
        Level::Info,
        &format!(
            "[Harness-Len] 목표 선 길이 맞춤({side_label}): 요청={target_len_mm:.1}mm -> 실측={final_len:.1}mm (기존 {cur_len:.1}mm, 외측 여유 +{best_h:.1}mm)"
        ),
    );
    Some((final_len, best_h, side_label))
}

/// v1.3.5: 미리보기 모드 전용 3D 선 길이 텍스트 라벨(`sketch.text`) — 실제 생성 시에는 전혀 생성되지 않음
fn emit_preview_length_label(
    spline_pts: &[[f64; 3]],
    route_kind: &str,
    measured_len: f64,
    target_len_mm: f64,
    bundle_od: f64,
    run_id: u64,
) {
    let (samples, cum) = crate::strip_engine::sample_centerline_for_kind(spline_pts, route_kind);
    let total = cum.last().copied().unwrap_or(0.0);
    if samples.len() < 2 || total < 1.0 {
        return;
    }
    let half = total * 0.5;
    let mut mid = samples[samples.len() / 2];
    for i in 0..cum.len().saturating_sub(1) {
        if cum[i + 1] >= half {
            let den = (cum[i + 1] - cum[i]).max(1e-6);
            let f = ((half - cum[i]) / den).clamp(0.0, 1.0);
            mid = [
                samples[i][0] + (samples[i + 1][0] - samples[i][0]) * f,
                samples[i][1] + (samples[i + 1][1] - samples[i][1]) * f,
                samples[i][2] + (samples[i + 1][2] - samples[i][2]) * f,
            ];
            break;
        }
    }
    let z_lbl = mid[2] + (bundle_od * 0.5 + 5.5).max(6.5);
    let sk_name = format!("Harness3D_R{run_id}_LenLbl");
    let lbl = if target_len_mm > 0.5 {
        format!("{measured_len:.1} / {target_len_mm:.1} mm")
    } else {
        format!("{measured_len:.1} mm")
    };
    if run_cmd(
        "sketch.create",
        json!({
            "name": sk_name,
            "plane": {
                "origin": [0.0, 0.0, z_lbl],
                "x_dir": [1.0, 0.0, 0.0],
                "y_dir": [0.0, 1.0, 0.0]
            }
        }),
    )
    .is_ok()
    {
        let _ = run_cmd(
            "sketch.text",
            json!({
                "text": lbl,
                "at": [mid[0] - 10.0, mid[1]],
                "height": 4.2
            }),
        );
        let _ = run_cmd("sketch.finish", json!({}));
    }
}

fn auto_spline_harness(p: &AutoSplineParams) -> Result<String, PluginError> {
    let in_preview = is_preview_mode();
    let allow_single_preview = in_preview && p.preview_markers;
    let has_start_fanout_input = p.wire_count >= 2 && !p.start_core_targets.is_empty();
    let has_end_fanout_input = p.wire_count >= 2 && !p.end_core_targets.is_empty();
    let has_any_fanout_input = has_start_fanout_input || has_end_fanout_input;
    let eff_min_wp = if has_start_fanout_input && has_end_fanout_input {
        0
    } else if has_any_fanout_input {
        1
    } else {
        2
    };
    if p.waypoints.len() < eff_min_wp && !(allow_single_preview && p.waypoints.len() == 1) {
        return Err(invalid_input(
            "waypoints",
            "최소 2개 이상의 통과 지점(시작점·끝점)을 선택해 주세요.",
        ));
    }

    let spec_key = if p.custom_wire_spec_id.trim().is_empty() { p.wire_spec.as_str() } else { p.custom_wire_spec_id.trim() };
    let effective_strip_flag = p.strip_jacket || has_any_fanout_input;
    let end_fin_preview_check = resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish);
    let has_military_auto = crate::specs::is_military_connector_finish(&p.terminal_finish)
        || crate::specs::is_military_connector_finish(end_fin_preview_check);
    let (tag, mut bundle_od, single_core_od) = resolve_strip_specs(
        &p.sizing_mode,
        spec_key,
        p.wire_count,
        p.custom_od_mm,
        effective_strip_flag || has_military_auto,
        p.jacket_wall_mm,
    )?;
    if let Some((sh_min_od, sh_max_opt)) =
        crate::specs::effective_military_shell_od_bounds(&p.terminal_finish, end_fin_preview_check, &p.vg_shell_size)
    {
        let raw_b_od = bundle_od;
        if bundle_od < sh_min_od {
            bundle_od = sh_min_od;
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Military] 쉘 최소 외피 OD 보정: Ø{raw_b_od:.2} → Ø{bundle_od:.2}mm (쉘={})",
                    p.vg_shell_size
                ),
            );
        } else if let Some(sh_max) = sh_max_opt {
            if raw_b_od > sh_max + 0.1 {
                log_msg(
                    Level::Warn,
                    &format!(
                        "[Harness-Military] 주의: 외피 Ø{raw_b_od:.2}mm가 쉘({}) 최대 허용 Ø{sh_max:.1}mm를 초과합니다.",
                        p.vg_shell_size
                    ),
                );
            }
        }
    }
    let mil_s_part_auto = crate::specs::format_military_part_code(&p.terminal_finish, &p.start_conn_gender, bundle_od, p.wire_count);
    let mil_e_part_auto = crate::specs::format_military_part_code(end_fin_preview_check, &p.end_conn_gender, bundle_od, p.wire_count);
    if has_military_auto && !effective_strip_flag {
        let mut pnote = Vec::new();
        if let Some(ref c) = mil_s_part_auto { pnote.push(format!("시작={c}")); }
        if let Some(ref c) = mil_e_part_auto { pnote.push(format!("끝={c}")); }
        let pstr = if pnote.is_empty() { String::new() } else { format!(" | 품번 {}", pnote.join(", ")) };
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Military] 방산용 연결기 감지 → 심선 수({}C)와 무관하게 외피 강제 적용(Ø{bundle_od:.2}mm, 심선 Ø{single_core_od:.2}mm) 및 외피 OD 기준 곡률반경 산정{pstr}",
                p.wire_count
            ),
        );
    }

    let mut ctx = ResolveContext::default();
    let mut resolved: Vec<ResolvedWaypoint> = Vec::with_capacity(p.waypoints.len());

    for (idx, item) in p.waypoints.iter().enumerate() {
        match resolve_waypoint(item, idx, &p.face_pick_mode, &p.edge_snap_mode, &mut ctx) {
            Some(wp) => {
                let n_str = wp
                    .normal
                    .map(|n| format!("({:.2},{:.2},{:.2})", n[0], n[1], n[2]))
                    .unwrap_or_else(|| "없음".to_string());
                let t_str = wp
                    .edge_tangent
                    .map(|t| format!("({:.2},{:.2},{:.2})", t[0], t[1], t[2]))
                    .unwrap_or_else(|| "없음".to_string());
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Auto] {}: ({:.2}, {:.2}, {:.2}), 법선={n_str}, 인접면={}개, 접선={t_str}",
                        wp.label, wp.point[0], wp.point[1], wp.point[2], wp.adjacent_normals.len()
                    ),
                );
                resolved.push(wp);
            }
            None => {
                log_msg(
                    Level::Warn,
                    &format!(
                        "[Harness-Auto] {}번 선택 항목의 3D 좌표를 추출할 수 없어 건너뜁니다: {item}",
                        idx + 1
                    ),
                );
            }
        }
    }

    // 다심 개별 심선 목표점(Fan-out) 해석: 1개 시작점 + 끝단 개별 위치들만 선택해도 외피 끝점을 중심점으로 자동 합성!
    let ref_for_start_fan = resolved.last().map(|w| w.point).unwrap_or([0.0, 0.0, 0.0]);
    let ref_for_end_fan = resolved.first().map(|w| w.point).unwrap_or([0.0, 0.0, 0.0]);
    let start_fanout_targets = if has_start_fanout_input {
        resolve_fanout_core_targets(
            &p.start_core_targets,
            ref_for_start_fan,
            &p.face_pick_mode,
            &p.edge_snap_mode,
            &mut ctx,
        )
    } else {
        Vec::new()
    };
    let end_fanout_targets = if has_end_fanout_input {
        resolve_fanout_core_targets(
            &p.end_core_targets,
            ref_for_end_fan,
            &p.face_pick_mode,
            &p.edge_snap_mode,
            &mut ctx,
        )
    } else {
        Vec::new()
    };
    let centroid_of = |tgts: &[CoreFanoutTarget]| -> Option<[f64; 3]> {
        if tgts.is_empty() {
            return None;
        }
        let n = tgts.len() as f64;
        let mut s = [0.0, 0.0, 0.0];
        for t in tgts {
            s[0] += t.mount_pt[0];
            s[1] += t.mount_pt[1];
            s[2] += t.mount_pt[2];
        }
        Some([s[0] / n, s[1] / n, s[2] / n])
    };
    if !start_fanout_targets.is_empty() && (resolved.is_empty() || (resolved.len() == 1 && end_fanout_targets.is_empty())) {
        if let Some(c) = centroid_of(&start_fanout_targets) {
            resolved.insert(
                0,
                ResolvedWaypoint {
                    point: c,
                    normal: None,
                    adjacent_normals: Vec::new(),
                    edge_tangent: None,
                    normal_is_outward: false,
                    is_planar_face: false,
                    body_name: None,
                    label: "WP_S(다심분기중심)".to_string(),
                },
            );
        }
    }
    if !end_fanout_targets.is_empty() && resolved.len() < 2 {
        if let Some(c) = centroid_of(&end_fanout_targets) {
            resolved.push(ResolvedWaypoint {
                point: c,
                normal: None,
                adjacent_normals: Vec::new(),
                edge_tangent: None,
                normal_is_outward: false,
                is_planar_face: false,
                body_name: None,
                label: "WP_E(다심분기중심)".to_string(),
            });
        }
    }

    if resolved.len() == 1 && allow_single_preview {
        let wp_pts = [resolved[0].point];
        let run_id = next_harness_run_id();
        let mut path_sketch: Option<Value> = None;
        let mut created_points: Vec<String> = Vec::new();
        if p.create_point3d {
            let sk_name = format!("Harness3D_R{run_id}_{tag}");
            let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
            let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
            let pt_res = emit_sketch_points3d(&wp_pts, "Harness-Auto");
            let fin_res = run_cmd("sketch.finish", json!({}));
            created_points = pt_res?;
            let fin_val = fin_res?;
            if sk_ref.is_string() {
                if let Some(fin_id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                    sk_ref = fin_id;
                }
            }
            path_sketch = Some(sk_ref);
        }
        let marker_bodies = spawn_preview_markers(&wp_pts, p.marker_radius_mm, run_id, "WH_PreviewPt")?;
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Auto] 미리보기: 1번 지점 마커 표시 ({:.2}, {:.2}, {:.2}) — 2번째 지점을 선택하면 스플라인이 생성됩니다.",
                wp_pts[0][0], wp_pts[0][1], wp_pts[0][2]
            ),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "preview_single_point",
            "preview": true,
            "sketch": path_sketch,
            "created_points": created_points,
            "marker_bodies": marker_bodies,
            "waypoint_count": 1
        })
        .to_string());
    }

    if resolved.len() < 2 {
        return Err(invalid_input(
            "waypoints",
            "3D 좌표를 인식한 지점이 2개 미만입니다. 꼭짓점·홀 모서리·면·스케치 점을 다시 선택해 주세요.",
        ));
    }

    // 중간 평면 벽면 클릭 시 케이블 반지름(OD/2 + 0.5mm) 또는 사용자 지정 거리만큼 바깥으로 띄우기
    let wall_offset = match p.wall_clearance_mode.as_str() {
        "half_od" => bundle_od * 0.5 + 0.5,
        "custom" => p.wall_clearance_mm.max(0.0),
        _ => 0.0,
    };
    let n_wp = resolved.len();
    if wall_offset > 0.01 && n_wp >= 3 {
        for i in 1..(n_wp - 1) {
            if resolved[i].is_planar_face {
                if let Some(nv) = resolved[i].normal {
                    resolved[i].point = vec_add(resolved[i].point, vec_scale(nv, wall_offset));
                    log_msg(
                        Level::Info,
                        &format!(
                            "[Harness-Auto] {} 벽면 이격 +{:.1}mm 적용 -> ({:.2}, {:.2}, {:.2})",
                            resolved[i].label,
                            wall_offset,
                            resolved[i].point[0],
                            resolved[i].point[1],
                            resolved[i].point[2]
                        ),
                    );
                }
            }
        }
    }

    // 시작단·끝단 단자 장착 기준면(링단자 뒷면 밀착 + 방향각 / 핀단자 구멍 삽입 + 축 추종 / VG95234 3D 커넥터 직결) 해석
    // 단, 다심 개별 목표점(Fan-out)이 지정된 끝단은 각 심선이 자기 목표 구멍·면에 직접 정밀 체결되므로 단일 끝점 오프셋을 생략합니다.
    let run_id = next_harness_run_id();
    let area_sq = estimate_area_sq(spec_key, single_core_od);
    let eff_end_finish_orig = resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish);
    let raw_p0 = resolved[0].point;
    let raw_pn = resolved[n_wp - 1].point;
    let empty_mount = || EndMountResolved {
        wire_anchor: None,
        mount_point: None,
        forced_stub_dir: None,
        min_stub_len: 0.0,
        face_normal: None,
        exit_dir: None,
        vg_out: None,
    };
    let empty_exclude_early: HashSet<&str> = HashSet::new();
    let early_selected_obstacles = extract_obstacle_body_names(&p.obstacle_targets, &empty_exclude_early);
    let obstacle_avoid_active_early =
        p.obstacle_mode != "ignore_gravity" && (!early_selected_obstacles.is_empty() || p.avoid_obstacles);
    let mut term_angle_probe_bodies: Vec<String> = Vec::new();
    if obstacle_avoid_active_early {
        if !early_selected_obstacles.is_empty() {
            term_angle_probe_bodies = early_selected_obstacles.clone();
        } else if let Ok(doc_b) = run_cmd("document.inspect", json!({ "bodies": "names" })) {
            if let Some(arr) = doc_b.get("bodies").and_then(|v| v.as_array()) {
                for item in arr {
                    let bname = item.as_str().or_else(|| item.get("name").and_then(|v| v.as_str()));
                    if let Some(bn) = bname.filter(|s| !s.is_empty() && !is_harness_or_helper_body_name(s)) {
                        if !term_angle_probe_bodies.iter().any(|x| x == bn) {
                            term_angle_probe_bodies.push(bn.to_string());
                            if term_angle_probe_bodies.len() >= 8 {
                                break;
                            }
                        }
                    }
                }
            }
        }
    }
    let eff_start_term_angle = if matches!(p.terminal_finish.as_str(), "ring_terminal" | "fork_terminal" | "pin_terminal" | "ferrule")
        && !term_angle_probe_bodies.is_empty()
    {
        let peer_s = if n_wp >= 3 { resolved[1].point } else { raw_pn };
        let (adj, d_opt) = auto_adjust_terminal_angle_away_from_obstacles(
            resolved[0].point,
            resolved[0].normal,
            peer_s,
            p.start_term_angle_deg,
            &p.start_term_orient,
            (bundle_od * 4.5).clamp(14.0, 26.0),
            bundle_od,
            &term_angle_probe_bodies,
            p.obstacle_clearance_mm,
        );
        if let Some(d_deg) = d_opt {
            log_msg(
                Level::Info,
                &format!("[Harness-TermAngle] 시작단 단자 각도 자동 보정: {d_deg:+.0}° (보스·장애물 회피)"),
            );
        }
        adj
    } else {
        p.start_term_angle_deg
    };
    let eff_end_term_angle = if matches!(eff_end_finish_orig, "ring_terminal" | "fork_terminal" | "pin_terminal" | "ferrule")
        && !term_angle_probe_bodies.is_empty()
    {
        let peer_e = if n_wp >= 3 { resolved[n_wp - 2].point } else { raw_p0 };
        let (adj, d_opt) = auto_adjust_terminal_angle_away_from_obstacles(
            resolved[n_wp - 1].point,
            resolved[n_wp - 1].normal,
            peer_e,
            p.end_term_angle_deg,
            &p.end_term_orient,
            (bundle_od * 4.5).clamp(14.0, 26.0),
            bundle_od,
            &term_angle_probe_bodies,
            p.obstacle_clearance_mm,
        );
        if let Some(d_deg) = d_opt {
            log_msg(
                Level::Info,
                &format!("[Harness-TermAngle] 끝단 단자 각도 자동 보정: {d_deg:+.0}° (보스·장애물 회피)"),
            );
        }
        adj
    } else {
        p.end_term_angle_deg
    };
    // v1.36.0 / v1.37.0: 시작/끝 하우징 구성(`start_vg_conn_kind`/`end_vg_conn_kind`, 구 `vg_conn_kind` 폴백)과
    // 내부 접점(`start_conn_gender`/`end_conn_gender`) 완전 분리!
    let eff_vg_kind_s = normalize_vg_kind(&p.start_vg_conn_kind)
        .or_else(|| normalize_vg_kind(&p.vg_conn_kind))
        .unwrap_or("plug");
    let eff_vg_kind_e = normalize_vg_kind(&p.end_vg_conn_kind)
        .or_else(|| normalize_vg_kind(&p.vg_conn_kind))
        .unwrap_or("plug");
    let start_mount = if start_fanout_targets.is_empty() {
        resolve_end_termination_mount(
            "S",
            &p.terminal_finish,
            &resolved[0],
            if n_wp >= 3 { resolved[1].point } else { raw_pn },
            &p.start_mount_face,
            p.start_flip_face,
            &p.start_term_orient,
            eff_start_term_angle,
            p.start_term_offset_mm,
            area_sq,
            single_core_od,
            bundle_od,
            p.wire_count,
            &p.ring_bolt_size,
            p.terminal_length_mm,
            p.terminal_straight_mm,
            eff_vg_kind_s,
            &p.vg_shell_size,
            &p.start_conn_gender,
            run_id,
            p.hide_helper_sketches,
            in_preview,
            &mut ctx,
        )?
    } else {
        empty_mount()
    };
    let end_mount = if end_fanout_targets.is_empty() {
        resolve_end_termination_mount(
            "E",
            eff_end_finish_orig,
            &resolved[n_wp - 1],
            if n_wp >= 3 { resolved[n_wp - 2].point } else { raw_p0 },
            &p.end_mount_face,
            p.end_flip_face,
            &p.end_term_orient,
            eff_end_term_angle,
            p.end_term_offset_mm,
            area_sq,
            single_core_od,
            bundle_od,
            p.wire_count,
            &p.ring_bolt_size,
            p.terminal_length_mm,
            p.terminal_straight_mm,
            eff_vg_kind_e,
            &p.vg_shell_size,
            &p.end_conn_gender,
            run_id,
            p.hide_helper_sketches,
            in_preview,
            &mut ctx,
        )?
    } else {
        empty_mount()
    };
    if let Some(anchor) = start_mount.wire_anchor {
        resolved[0].point = anchor;
    }
    if let Some(anchor) = end_mount.wire_anchor {
        resolved[n_wp - 1].point = anchor;
    }

    // v1.0.0 클립/덕트/케이블글랜드 가이드 자동 경유 (`auto_route_clips`)
    let mut routed_clip_ids: Vec<String> = Vec::new();
    if p.auto_route_clips && n_wp == 2 {
        let p0 = resolved[0].point;
        let p1 = resolved[1].point;
        let span = dist3(p0, p1);
        let corridor_r = (span * 0.45).clamp(60.0, 260.0);
        let clips = collect_corridor_clip_guides(p0, p1, corridor_r);
        if !clips.is_empty() {
            let last_wp = resolved.pop().unwrap();
            for (gid, cpt) in clips {
                routed_clip_ids.push(gid.clone());
                resolved.push(ResolvedWaypoint {
                    point: cpt,
                    normal: None,
                    adjacent_normals: Vec::new(),
                    edge_tangent: None,
                    normal_is_outward: false,
                    is_planar_face: false,
                    body_name: None,
                    label: format!("Clip({gid})"),
                });
            }
            resolved.push(last_wp);
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Clip] 등록 클립/덕트 가이드 {}개 자동 경유: {}",
                    routed_clip_ids.len(),
                    routed_clip_ids.join(" → ")
                ),
            );
        }
    }
    let n_wp = resolved.len();

    let start_stub = p.start_stub_mm.max(0.0);
    let end_stub = p.end_stub_mm.max(0.0);
    // 전선 규격 및 곡률반경 설정 기반 최소 굽힘 반경(req_r_mm) 및 유효 굽힘 배수(eff_bend_mult)를 진출 방향 계산 전에 미리 산출
    let pipe_radius_early = bundle_od * 0.5;
    let twin_bare_auto = p.twin_polarized_no_jacket
        && !has_military_auto
        && (crate::specs::is_twin_power_connector_finish(&p.terminal_finish)
            || crate::specs::is_twin_power_connector_finish(eff_end_finish_orig));
    let (bend_ref_od, bend_uses_jacket) = resolve_bend_reference_od(
        bundle_od,
        single_core_od,
        p.wire_count,
        effective_strip_flag,
        has_military_auto,
        twin_bare_auto,
        p.jacket_wall_mm,
    );
    let (req_r_mm, eff_bend_mult) = resolve_effective_bend_radius_ex(
        &p.sizing_mode,
        spec_key,
        bend_ref_od,
        &p.routing_duty,
        p.bend_mult_override,
        p.bend_radius_mm,
        if has_military_auto { 5.0 } else { 4.0 },
    );
    // v1.22.0: 군용/방산 연결기(외피 강제 적용)는 기본 fixed 모드에서도 최소 5.0×외피OD 굽힘반경 확보!
    let (req_r_mm, eff_bend_mult) = if has_military_auto
        && p.routing_duty == "fixed"
        && eff_bend_mult < 5.0
    {
        let r5 = (bend_ref_od * 5.0).max(req_r_mm);
        (r5, 5.0)
    } else {
        (req_r_mm, eff_bend_mult)
    };
    if bend_uses_jacket && (bend_ref_od - bundle_od).abs() > 0.05 {
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Bend] 외피 기준 곡률반경 적용: 외피 Ø{bend_ref_od:.2}mm × {eff_bend_mult:.1}배 → R_req={req_r_mm:.1}mm"
            ),
        );
    }

    let is_catenary_mode = matches!(
        p.mid_bulge_mode.as_str(),
        "catenary_total" | "catenary_extra_mm" | "catenary_extra_pct"
    );
    let needs_sag_dir = is_catenary_mode || p.mid_bulge_mode == "fixed_mm";
    let (sag_dir_vec, sag_dir_label) = if needs_sag_dir {
        resolve_sag_dir_vec(&p.sag_dir_mode, &p.sag_dir_ref, &mut ctx)
    } else {
        ([0.0, 0.0, -1.0], "-Z")
    };
    let bulge_vec = resolve_fixed_bulge_vec(p, sag_dir_vec);

    let start_ref_dir = if matches!(p.start_dir_mode.as_str(), "ref_pick" | "ref_pick_flip") {
        resolve_reference_direction(&p.start_dir_ref, &mut ctx)
    } else {
        None
    };
    let end_ref_dir = if matches!(p.end_dir_mode.as_str(), "ref_pick" | "ref_pick_flip") {
        resolve_reference_direction(&p.end_dir_ref, &mut ctx)
    } else {
        None
    };

    // 2점 고정 처짐/아치 모드일 때는 중간 아치 목표점을 기준으로 진출 방향 정렬도를 판정합니다.
    let start_neighbor = if n_wp == 2 {
        if let Some(bv) = bulge_vec {
            let mid = vec_scale(vec_add(resolved[0].point, resolved[1].point), 0.5);
            vec_add(mid, bv)
        } else {
            resolved[1].point
        }
    } else {
        resolved[1].point
    };

    let end_neighbor = if n_wp == 2 {
        if let Some(bv) = bulge_vec {
            let mid = vec_scale(vec_add(resolved[0].point, resolved[1].point), 0.5);
            vec_add(mid, bv)
        } else {
            resolved[0].point
        }
    } else {
        resolved[n_wp - 2].point
    };

    let start_exit_resolved: Option<([f64; 3], f64, bool)> = if let Some(fdir) = start_mount.forced_stub_dir {
        Some((fdir, start_mount.min_stub_len, true))
    } else if start_stub > 0.1 {
        let to_next = vec_sub(start_neighbor, resolved[0].point);
        resolve_end_stub_dir(&p.start_dir_mode, &resolved[0], to_next, start_ref_dir, "시작점")
            .map(|nv| (nv, 0.0, false))
    } else {
        None
    };
    let end_exit_resolved: Option<([f64; 3], f64, bool)> = if let Some(fdir) = end_mount.forced_stub_dir {
        Some((fdir, end_mount.min_stub_len, true))
    } else if end_stub > 0.1 {
        let last = &resolved[n_wp - 1];
        let to_prev = vec_sub(end_neighbor, last.point);
        resolve_end_stub_dir(&p.end_dir_mode, last, to_prev, end_ref_dir, "끝점")
            .map(|nv| (nv, 0.0, false))
    } else {
        None
    };

    // 2점 동일 방향 진출(예: 양단 수직 핀단자 +Z)에서는 두 원호의 정확한 공통 외접선 목표점(T1_other + u_other * R_bridge)
    // 으로 조준하여 90° 원호 → 수평 직선 → 90° 원호의 매끈한 브리지 형상을 생성합니다.
    let (start_aim, end_aim, bridge_r_cap) = if n_wp == 2 && bulge_vec.is_none() && !is_catenary_mode {
        if let (Some((sdir, smin, sforc)), Some((edir, emin, eforc))) = (start_exit_resolved, end_exit_resolved) {
            let span2 = dist3(resolved[0].point, resolved[1].point);
            let eff_s = if sforc { smin.max(start_stub.min(smin * 1.15)) } else { start_stub };
            let eff_e = if eforc { emin.max(end_stub.min(emin * 1.15)) } else { end_stub };
            let s_fwd = vec_norm(vec_sub(resolved[1].point, resolved[0].point)).map(|u| vec_dot(sdir, u)).unwrap_or(0.0);
            let e_fwd = vec_norm(vec_sub(resolved[0].point, resolved[1].point)).map(|u| vec_dot(edir, u)).unwrap_or(0.0);
            let eff_s = if p.auto_clamp_stub && (!sforc || s_fwd > 0.35) { eff_s.min((span2 * 0.44).max(smin.min(span2 * 0.48))) } else { eff_s };
            let eff_e = if p.auto_clamp_stub && (!eforc || e_fwd > 0.35) { eff_e.min((span2 * 0.44).max(emin.min(span2 * 0.48))) } else { eff_e };
            let t1_s = vec_add(resolved[0].point, vec_scale(sdir, eff_s));
            let t1_e = vec_add(resolved[1].point, vec_scale(edir, eff_e));
            let d_t1 = dist3(t1_s, t1_e);
            if vec_dot(sdir, edir) > 0.25 && d_t1 > 4.0 {
                let r_br = req_r_mm.min(d_t1 * 0.44).max(pipe_radius_early * 1.15);
                (
                    vec_add(t1_e, vec_scale(edir, r_br)),
                    vec_add(t1_s, vec_scale(sdir, r_br)),
                    r_br,
                )
            } else {
                (t1_e, t1_s, req_r_mm.min(d_t1 * 0.44).max(pipe_radius_early * 1.15))
            }
        } else {
            (start_neighbor, end_neighbor, req_r_mm)
        }
    } else {
        (start_neighbor, end_neighbor, req_r_mm)
    };

    let (start_lead_pts, start_has_arc) = if let Some((sdir, smin, sforc)) = start_exit_resolved {
        build_bend_aware_lead_points(
            resolved[0].point,
            sdir,
            start_aim,
            start_neighbor,
            start_stub,
            smin,
            sforc,
            p.auto_clamp_stub,
            p.auto_bend_radius && !is_catenary_mode,
            bridge_r_cap,
            pipe_radius_early,
            if sforc { "시작단" } else { "시작점" },
        )
    } else {
        (Vec::new(), false)
    };
    let start_stub_pt: Option<[f64; 3]> = start_lead_pts.last().copied();

    let (end_lead_pts, end_has_arc) = if let Some((edir, emin, eforc)) = end_exit_resolved {
        let last = &resolved[n_wp - 1];
        build_bend_aware_lead_points(
            last.point,
            edir,
            end_aim,
            end_neighbor,
            end_stub,
            emin,
            eforc,
            p.auto_clamp_stub,
            p.auto_bend_radius && !is_catenary_mode,
            bridge_r_cap,
            pipe_radius_early,
            if eforc { "끝단" } else { "끝점" },
        )
    } else {
        (Vec::new(), false)
    };
    let end_stub_pt: Option<[f64; 3]> = end_lead_pts.last().copied();

    let mut raw_pts: Vec<[f64; 3]> = Vec::with_capacity(n_wp + 14);
    let mut catenary_max_deflect: Option<f64> = None;
    let mut catenary_min_r: Option<f64> = None;
    let mut catenary_target_total: Option<f64> = None;

    raw_pts.push(resolved[0].point);
    for sp in &start_lead_pts {
        raw_pts.push(*sp);
    }

    if is_catenary_mode {
        if p.spline_type == "control" {
            log_msg(
                Level::Warn,
                "[Harness-Auto] 현수선 처짐에는 통과 스플라인(fit) 방식을 권장합니다 (control 방식은 곡선이 안쪽으로 당겨져 실제 길이가 짧아질 수 있음).",
            );
        }
        let start_stub_len = start_stub_pt
            .map(|sp| dist3(resolved[0].point, sp))
            .unwrap_or(0.0);
        let end_stub_len = end_stub_pt
            .map(|ep| dist3(resolved[n_wp - 1].point, ep))
            .unwrap_or(0.0);

        let mut anchors: Vec<[f64; 3]> = Vec::with_capacity(n_wp);
        anchors.push(start_stub_pt.unwrap_or(resolved[0].point));
        for wp in &resolved[1..(n_wp - 1)] {
            anchors.push(wp.point);
        }
        anchors.push(end_stub_pt.unwrap_or(resolved[n_wp - 1].point));

        let n_spans = anchors.len() - 1;
        let span_dists: Vec<f64> = (0..n_spans)
            .map(|i| dist3(anchors[i], anchors[i + 1]))
            .collect();
        let sum_span_dist: f64 = span_dists.iter().sum();
        let min_total_len = start_stub_len + sum_span_dist + end_stub_len;

        let span_targets: Option<Vec<f64>> = match p.mid_bulge_mode.as_str() {
            "catenary_total" => {
                let req_total = p.target_length_mm.max(0.0);
                catenary_target_total = Some(req_total);
                let rem_len = req_total - start_stub_len - end_stub_len;
                if sum_span_dist < 1.0 || rem_len <= sum_span_dist + 0.05 {
                    log_msg(
                        Level::Warn,
                        &format!(
                            "[Harness-Auto] 목표 총 길이({req_total:.1}mm)가 최소 직선 경로({min_total_len:.1}mm = 진출 {:.1}+스팬 {:.1}) 이하이어서 처짐 없이 연결합니다.",
                            start_stub_len + end_stub_len,
                            sum_span_dist
                        ),
                    );
                    None
                } else {
                    let extra_total = rem_len - sum_span_dist;
                    Some(
                        span_dists
                            .iter()
                            .map(|&d| d + extra_total * (d / sum_span_dist))
                            .collect(),
                    )
                }
            }
            "catenary_extra_mm" => {
                let extra_total = p.extra_length_mm.max(0.0);
                catenary_target_total = Some(min_total_len + extra_total);
                if sum_span_dist < 1.0 || extra_total <= 0.05 {
                    log_msg(
                        Level::Info,
                        "[Harness-Auto] 여유 길이(+mm)가 0에 가까워 처짐 없이 연결합니다.",
                    );
                    None
                } else {
                    Some(
                        span_dists
                            .iter()
                            .map(|&d| d + extra_total * (d / sum_span_dist))
                            .collect(),
                    )
                }
            }
            "catenary_extra_pct" => {
                let pct = p.extra_length_pct.max(0.0);
                catenary_target_total =
                    Some(start_stub_len + sum_span_dist * (1.0 + pct / 100.0) + end_stub_len);
                if sum_span_dist < 1.0 || pct <= 0.01 {
                    log_msg(
                        Level::Info,
                        "[Harness-Auto] 여유 비율(+%)이 0에 가까워 처짐 없이 연결합니다.",
                    );
                    None
                } else {
                    let factor = 1.0 + pct / 100.0;
                    Some(span_dists.iter().map(|&d| d * factor).collect())
                }
            }
            _ => None,
        };

        let segs_per_span = if n_spans == 1 {
            (p.catenary_segments as usize).clamp(4, 10)
        } else {
            (p.catenary_segments as usize).clamp(4, 6)
        };

        for i in 0..n_spans {
            if i > 0 {
                raw_pts.push(anchors[i]);
            }
            if let Some(ref targets) = span_targets {
                let d_i = span_dists[i];
                let tgt_i = targets[i];
                if d_i >= 1.0 && tgt_i > d_i + 0.05 {
                    match sample_general_catenary(
                        anchors[i],
                        anchors[i + 1],
                        tgt_i,
                        sag_dir_vec,
                        segs_per_span,
                    ) {
                        Ok((mids, defl, r_min)) => {
                            catenary_max_deflect =
                                Some(catenary_max_deflect.map_or(defl, |c| c.max(defl)));
                            catenary_min_r =
                                Some(catenary_min_r.map_or(r_min, |c| c.min(r_min)));
                            log_msg(
                                Level::Info,
                                &format!(
                                    "[Harness-Auto] 현수선(방향={sag_dir_label}, 구간 {}/{n_spans}): 스팬={d_i:.1}mm -> 목표={tgt_i:.1}mm | 최대처짐={defl:.2}mm | 최저반경Rmin={r_min:.1}mm",
                                    i + 1
                                ),
                            );
                            if r_min < bundle_od * 0.5 * 1.15 {
                                log_msg(
                                    Level::Warn,
                                    &format!(
                                        "[Harness-Auto] 현수선 구간 {} 곡률 반경(Rmin={r_min:.1}mm)이 관 반경({:.2}mm)에 근접합니다. 측면 방향(+X/-X/+Y/-Y)을 고르거나 여유 길이를 줄여 보세요.",
                                        i + 1,
                                        bundle_od * 0.5
                                    ),
                                );
                            }
                            raw_pts.extend(mids);
                        }
                        Err("parallel_to_sag_dir") => {
                            log_msg(
                                Level::Warn,
                                &format!(
                                    "[Harness-Auto] 구간 {}: 선택한 처짐 방향({sag_dir_label})이 두 지점 연결선과 평행합니다. 다른 측면 축(+X/-X/+Y/-Y)을 선택하세요 (이번 구간은 직선 유지).",
                                    i + 1
                                ),
                            );
                        }
                        Err(reason) => {
                            log_msg(
                                Level::Warn,
                                &format!(
                                    "[Harness-Auto] 구간 {} 현수선 계산 생략({reason}, 스팬={d_i:.1}mm, 목표={tgt_i:.1}mm).",
                                    i + 1
                                ),
                            );
                        }
                    }
                }
            }
        }
    } else if n_wp == 2 {
        if let Some(bv) = bulge_vec {
            let p_a = start_stub_pt.unwrap_or(resolved[0].point);
            let p_b = end_stub_pt.unwrap_or(resolved[1].point);
            let mid = [
                0.5 * (p_a[0] + p_b[0]) + bv[0],
                0.5 * (p_a[1] + p_b[1]) + bv[1],
                0.5 * (p_a[2] + p_b[2]) + bv[2],
            ];
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Auto] 중간 처짐·아치({sag_dir_label}) 자동 삽입: ({:.2}, {:.2}, {:.2}), 오프셋=({:.1},{:.1},{:.1})",
                    mid[0], mid[1], mid[2], bv[0], bv[1], bv[2]
                ),
            );
            raw_pts.push(mid);
        }
    } else {
        for wp in &resolved[1..(n_wp - 1)] {
            let pt = match bulge_vec {
                Some(bv) => vec_add(wp.point, bv),
                None => wp.point,
            };
            raw_pts.push(pt);
        }
        if let Some(bv) = bulge_vec {
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Auto] 중간 경유점 {}개({sag_dir_label})에 오프셋=({:.1},{:.1},{:.1}) 적용",
                    n_wp - 2,
                    bv[0],
                    bv[1],
                    bv[2]
                ),
            );
        }
    }

    for ep in end_lead_pts.iter().rev() {
        raw_pts.push(*ep);
    }
    raw_pts.push(resolved[n_wp - 1].point);

    let mut spline_pts = dedup_preserve_endpoints(&raw_pts, 0.5);
    if spline_pts.len() < 2 {
        return Err(invalid_input(
            "waypoints",
            "선택한 지점들이 서로 너무 가깝습니다(0.5 mm 미만). 떨어진 지점 2개 이상을 선택해 주세요.",
        ));
    }

    // v1.2.1: 시작/끝 접선 원호가 삽입된 경우에도 제어점 B-스플라인(`control`)을 사용해 원호 형상과 직선 동축을 100% 보존
    let mut use_control = (p.spline_type == "control" || start_has_arc || end_has_arc) && spline_pts.len() >= 3;
    let pipe_radius_pre = bundle_od * 0.5;
    let (_, raw_pre_turn, _) = inspect_spline_ctrl_stats(&spline_pts, use_control);

    // 3점 이상 경유점 경로에서 auto_bend_radius 활성화 시, 시작·끝 원호점을 제외한 내부 코너에
    // R_req 보정 3차 클램프 B-스플라인 제어점을 자동 삽입해 곡률반경이 형상에 직접 반영되도록 함
    if p.auto_bend_radius && !is_catenary_mode && spline_pts.len() >= 3 && req_r_mm > 0.5 {
        let mut protected_leads: HashSet<usize> = HashSet::new();
        if start_has_arc && !start_lead_pts.is_empty() {
            for k in 1..=start_lead_pts.len() {
                if k < spline_pts.len() - 1 {
                    protected_leads.insert(k);
                }
            }
        }
        if end_has_arc && !end_lead_pts.is_empty() {
            let n_sp = spline_pts.len();
            for k in 1..=end_lead_pts.len() {
                if n_sp > k + 1 {
                    protected_leads.insert(n_sp - 1 - k);
                }
            }
        }
        let (rounded_pts, rounded_cnt, clamped_r_opt) =
            round_interior_corners_for_bend_radius(&spline_pts, req_r_mm, &protected_leads);
        if rounded_cnt > 0 {
            spline_pts = dedup_preserve_endpoints(&rounded_pts, 0.5);
            if spline_pts.len() >= 3 {
                use_control = true;
            }
            if let Some(cr) = clamped_r_opt {
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Auto] 굽힘 반경 보정 적용: 내부 코너 {rounded_cnt}곳 (요청 R={req_r_mm:.1}mm / {eff_bend_mult:.1}×OD → 인접 구간 길이 제한으로 물리 최대 R≈{cr:.1}mm 자동 적용)"
                    ),
                );
            } else {
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Auto] 굽힘 반경 보정 적용: 내부 코너 {rounded_cnt}곳에 R_req={req_r_mm:.1}mm ({eff_bend_mult:.1}×OD) 실제 원호 B-스플라인 반영"
                    ),
                );
            }
        }
    }

    if p.create_pipe && spline_pts.len() >= 3 {
        let (_, pre_turn, pre_min_r) = inspect_spline_ctrl_stats(&spline_pts, use_control);
        let needs_relax = pre_turn > 120.0
            || pre_min_r.map(|r| r < pipe_radius_pre * 0.45).unwrap_or(false);
        if needs_relax {
            let eff_turn = raw_pre_turn.max(pre_turn);
            let mut relaxed: Vec<[f64; 3]> = Vec::with_capacity(spline_pts.len() + 4);
            relaxed.push(spline_pts[0]);
            for i in 1..(spline_pts.len() - 1) {
                let a = spline_pts[i - 1];
                let b = spline_pts[i];
                let c = spline_pts[i + 1];
                let ab = vec_sub(b, a);
                let bc = vec_sub(c, b);
                let lab = vec_len(ab);
                let lbc = vec_len(bc);
                let sharp = if let (Some(u1), Some(u2)) = (vec_norm(ab), vec_norm(bc)) {
                    let turn = vec_dot(u1, u2).clamp(-1.0, 1.0).acos().to_degrees();
                    turn > 95.0
                } else {
                    false
                };
                if sharp && lab > 2.0 && lbc > 2.0 {
                    let pull_a = (lab * 0.35).min((pipe_radius_pre * 2.2).max(4.0));
                    let pull_b = (lbc * 0.35).min((pipe_radius_pre * 2.2).max(4.0));
                    let p_in = vec_sub(b, vec_scale(ab, pull_a / lab));
                    let p_out = vec_add(b, vec_scale(bc, pull_b / lbc));
                    relaxed.push(p_in);
                    relaxed.push(p_out);
                } else {
                    relaxed.push(b);
                }
            }
            relaxed.push(*spline_pts.last().unwrap());
            spline_pts = dedup_preserve_endpoints(&relaxed, 0.8);
            if spline_pts.len() >= 3 {
                use_control = true;
            }
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Auto] 급꺾임({eff_turn:.0}deg) 스윕 자가교차 방지를 위해 코너 자동 완화 및 제어점 스플라인으로 전환했습니다."
                ),
            );
        }
    }

    // v1.2.5: 선택 장애물(`obstacle_targets`) 우선 + 중력 자연 안착(`gravity_flush`) / 단순 우회(`avoid_only`) / 중력·회피 무시(`ignore_gravity`)
    let empty_exclude: HashSet<&str> = HashSet::new();
    let selected_obstacles = extract_obstacle_body_names(&p.obstacle_targets, &empty_exclude);
    let obstacle_avoid_active =
        p.obstacle_mode != "ignore_gravity" && (!selected_obstacles.is_empty() || p.avoid_obstacles);
    if p.obstacle_mode == "ignore_gravity" && p.create_pipe {
        log_msg(
            Level::Info,
            "[Harness-Route] 중력·회피 무시 모드: 입력된 라인/경유점 그대로 생성합니다.",
        );
    }
    let mut obstacles_avoided_hits = 0usize;
    let mut obstacles_checked_bodies = 0usize;
    let mut active_obstacle_bodies: Vec<String> = selected_obstacles.clone();
    let mut used_gravity_drape = false;
    if obstacle_avoid_active && p.create_pipe && spline_pts.len() >= 2 {
        let s_exit_dir_opt = start_mount.exit_dir.or_else(|| start_exit_resolved.map(|(d, _, _)| d));
        let e_exit_dir_opt = end_mount.exit_dir.or_else(|| end_exit_resolved.map(|(d, _, _)| d));
        let s_stem_mm = if start_mount.min_stub_len > 0.5 {
            start_mount.min_stub_len.clamp(4.0, 45.0)
        } else {
            0.0
        };
        let e_stem_mm = if end_mount.min_stub_len > 0.5 {
            end_mount.min_stub_len.clamp(4.0, 45.0)
        } else {
            0.0
        };

        let draped = if p.obstacle_mode == "gravity_flush" {
            let raw_guide: Vec<[f64; 3]> = resolved.iter().map(|r| r.point).collect();
            drape_cable_with_gravity(
                &raw_guide,
                s_exit_dir_opt,
                s_stem_mm,
                e_exit_dir_opt,
                e_stem_mm,
                bundle_od,
                req_r_mm,
                &selected_obstacles,
                &empty_exclude,
                p.obstacle_clearance_mm,
                &p.gravity_dir,
            )
        } else {
            None
        };

        if let Some((draped_pts, checked, hits, bodies_used)) = draped {
            spline_pts = draped_pts;
            use_control = spline_pts.len() >= 3;
            used_gravity_drape = true;
            obstacles_checked_bodies = checked;
            obstacles_avoided_hits = hits;
            if !selected_obstacles.is_empty() {
                active_obstacle_bodies = bodies_used;
            }
        } else {
            let eff_avoid_clear = if p.obstacle_mode == "avoid_only" && p.obstacle_clearance_mm <= 0.01 {
                log_msg(
                    Level::Info,
                    "[Harness-Avoid] 단순 우회 모드: 이격 여유가 0.0mm이므로 바닥 밀착과 구분하기 위해 기본 2.5mm 이격을 자동 적용합니다.",
                );
                2.5
            } else {
                p.obstacle_clearance_mm
            };
            let prot_s = if start_mount.min_stub_len > 0.5 && !start_lead_pts.is_empty() { 2 } else { 1 };
            let prot_e = if end_mount.min_stub_len > 0.5 && !end_lead_pts.is_empty() { 2 } else { 1 };
            let exempt_s = if start_mount.min_stub_len > 0.5 {
                start_mount.min_stub_len.clamp(4.0, 28.0)
            } else {
                3.5
            };
            let exempt_e = if end_mount.min_stub_len > 0.5 {
                end_mount.min_stub_len.clamp(4.0, 28.0)
            } else {
                3.5
            };
            let (checked, hits, bodies_used) = avoid_scene_obstacles(
                &mut spline_pts,
                use_control,
                bundle_od,
                &selected_obstacles,
                &empty_exclude,
                eff_avoid_clear,
                prot_s,
                prot_e,
                exempt_s,
                exempt_e,
            );
            obstacles_checked_bodies = checked;
            obstacles_avoided_hits = hits;
            if !selected_obstacles.is_empty() {
                active_obstacle_bodies = bodies_used;
            }
            if hits > 0 && spline_pts.len() >= 3 {
                use_control = true;
                if p.auto_bend_radius && req_r_mm > 0.5 {
                    let mut prot: HashSet<usize> = HashSet::new();
                    if start_has_arc {
                        for k in 1..=start_lead_pts.len().min(spline_pts.len().saturating_sub(2)) {
                            prot.insert(k);
                        }
                    }
                    if end_has_arc {
                        let n_sp = spline_pts.len();
                        for k in 1..=end_lead_pts.len().min(n_sp.saturating_sub(2)) {
                            prot.insert(n_sp - 1 - k);
                        }
                    }
                    let (rpts, rcnt, _) = round_interior_corners_for_bend_radius(&spline_pts, req_r_mm, &prot);
                    if rcnt > 0 {
                        spline_pts = dedup_preserve_endpoints(&rpts, 0.5);
                        let (_, rehits, _) = avoid_scene_obstacles(
                            &mut spline_pts,
                            true,
                            bundle_od,
                            &selected_obstacles,
                            &empty_exclude,
                            eff_avoid_clear,
                            prot_s,
                            prot_e,
                            exempt_s,
                            exempt_e,
                        );
                        obstacles_avoided_hits += rehits;
                    }
                }
            }
            let other_h = collect_other_harness_body_names(&empty_exclude);
            if !other_h.is_empty() && spline_pts.len() >= 3 {
                let up_v = vec_scale(sag_dir_vector(&p.gravity_dir), -1.0);
                let lifted = lift_over_existing_harnesses(
                    &mut spline_pts,
                    &other_h,
                    up_v,
                    bundle_od * 0.5,
                    eff_avoid_clear,
                    prot_s,
                    prot_e,
                );
                if lifted > 0 {
                    obstacles_avoided_hits += lifted;
                    use_control = true;
                    log_msg(
                        Level::Info,
                        &format!("[Harness-Cross] 기존 하네스 {}개 교차 → 위로 넘어가기 {}곳 보정", other_h.len(), lifted),
                    );
                }
            }
        }
    }

    // v1.3.5: 목표 선 길이(`target_length_mm > 0`)가 지정된 경우 중력 안착/우회 이후에
    // 보스 반대쪽 수평·바닥밀착 여유 아치(또는 일반 아치)로 정확한 mm 길이에 자동 맞춤
    let direct_target_len = p.target_length_mm;
    let mut target_len_applied: Option<(f64, f64, &'static str)> = None;
    if direct_target_len > 0.5 && p.create_pipe && spline_pts.len() >= 2 && p.mid_bulge_mode != "catenary_total" {
        let ps = if used_gravity_drape && start_mount.min_stub_len > 0.5 {
            4.min(spline_pts.len().saturating_sub(1))
        } else if start_mount.min_stub_len > 0.5 && !start_lead_pts.is_empty() {
            (1 + start_lead_pts.len()).min(spline_pts.len().saturating_sub(2))
        } else {
            1
        };
        let pe = if used_gravity_drape && end_mount.min_stub_len > 0.5 {
            4.min(spline_pts.len().saturating_sub(1))
        } else if end_mount.min_stub_len > 0.5 && !end_lead_pts.is_empty() {
            (1 + end_lead_pts.len()).min(spline_pts.len().saturating_sub(2))
        } else {
            1
        };
        target_len_applied = fit_spline_to_target_length_mm(
            &mut spline_pts,
            &mut use_control,
            direct_target_len,
            bundle_od,
            ps,
            pe,
            &p.gravity_dir,
            used_gravity_drape,
            &active_obstacle_bodies,
            p.obstacle_clearance_mm,
            sag_dir_vec,
        );
    }

    // v1.2.6: 비-중력 제어점 B-스플라인 경로도 SMLib 파이프 스윕 자가교차 사전 차단
    // (중력 안착 경로는 이미 4점 스템을 보존하며 sanitize 완료되었으므로 건드리지 않음)
    if p.create_pipe && use_control && !used_gravity_drape && target_len_applied.is_none() && spline_pts.len() >= 4 {
        let ps = if start_mount.min_stub_len > 0.5 && !start_lead_pts.is_empty() {
            (1 + start_lead_pts.len()).min(spline_pts.len() - 2)
        } else {
            1
        };
        let pe = if end_mount.min_stub_len > 0.5 && !end_lead_pts.is_empty() {
            (1 + end_lead_pts.len()).min(spline_pts.len() - 2)
        } else {
            1
        };
        if ps + pe < spline_pts.len() {
            sanitize_control_points_for_smlib_pipe(&mut spline_pts, bundle_od * 0.5, ps, pe);
        }
    }

    // v1.1.0: 독립 컴포넌트 모드(`own_component`): RAII 가드로 종료/에러 시 루트 컴포넌트(0) 복원 보장
    let custom_disp = p.custom_name.trim().to_string();
    let eff_label_auto = if custom_disp.is_empty() {
        format!("H_R{run_id}")
    } else {
        custom_disp.clone()
    };
    let comp_scope = ComponentScope::enter(
        p.own_component,
        &format!("{eff_label_auto} · {tag}"),
        in_preview,
    );

    // 1) 발급된 run_id로 3D 스케치 및 스플라인 작성
    let _build_state_guard = ActiveBuildStateGuard::enter(
        &p.start_conn_gender,
        &p.end_conn_gender,
        eff_start_term_angle,
        eff_end_term_angle,
        p.twin_polarized_no_jacket && !has_military_auto,
    );
    let sk_name = format!("Harness3D_R{run_id}_{tag}");
    let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
    let mut path_sketch = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));

    let pts_json: Vec<Value> = spline_pts
        .iter()
        .map(|pt| json!([pt[0], pt[1], pt[2]]))
        .collect();

    if p.force_fit_spline && p.spline_type == "fit" {
        if use_control {
            log_msg(
                Level::Info,
                "[Harness-Auto] 통과 스플라인 강제 유지: 중력·회피·곡률보정이 켜져 있어도 sketch.spline3d로 생성합니다.",
            );
        }
        use_control = false;
    } else if p.spline_type == "fit" && use_control {
        log_msg(
            Level::Info,
            "[Harness-Auto] 통과 스플라인 자동 전환: 원호·곡률·중력·회피 안정성을 위해 제어점 스플라인으로 생성합니다. ('통과 스플라인 강제 유지'로 해제 가능)",
        );
    } else if p.spline_type == "control" && !use_control {
        log_msg(
            Level::Info,
            "[Harness-Auto] 제어점 스플라인은 3점 이상 필요하므로 2점 통과 스플라인(sketch.spline3d)으로 생성합니다.",
        );
    }
    let spline_cmd = if use_control {
        "sketch.spline3d.control_point"
    } else {
        "sketch.spline3d"
    };
    let wp_pts: Vec<[f64; 3]> = resolved.iter().map(|wp| wp.point).collect();
    let (sp_res_opt, created_points_res) = match run_cmd(spline_cmd, json!({ "points": pts_json })) {
        Ok(sp_res) => {
            let pts_res = if p.create_point3d {
                emit_sketch_points3d(&wp_pts, "Harness-Auto")
            } else {
                Ok(Vec::new())
            };
            (Ok(sp_res), pts_res)
        }
        Err(e) => (Err(e), Ok(Vec::new())),
    };
    let fin_res = run_cmd("sketch.finish", json!({}));
    let sp_res = sp_res_opt?;
    let created_points = created_points_res?;
    let fin_val = fin_res?;

    let curves = extract_created_curves_3d(&sp_res);
    if path_sketch.is_string() {
        if let Some(fin_id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
            path_sketch = fin_id;
        }
    }

    if curves.is_empty() {
        return Err(PluginError::CommandFailed(CommandFailure {
            command: spline_cmd.to_string(),
            reason: format!("생성된 3D 스플라인 곡선 ID를 찾을 수 없습니다: {sp_res}"),
        }));
    }

    let marker_bodies = if in_preview && p.preview_markers {
        spawn_preview_markers(&wp_pts, p.marker_radius_mm, run_id, "WH_PreviewPt")?
    } else {
        Vec::new()
    };

    let route_kind_eff = if use_control {
        "control_spline_3d"
    } else {
        "auto_spline_3d"
    };
    let measured_len = if use_control {
        crate::strip_engine::sample_centerline_for_kind(&spline_pts, route_kind_eff)
            .1
            .last()
            .copied()
            .unwrap_or_else(|| estimate_spline3d_length(&spline_pts))
    } else {
        estimate_spline3d_length(&spline_pts)
    };
    if in_preview {
        emit_preview_length_label(
            &spline_pts,
            route_kind_eff,
            measured_len,
            p.target_length_mm,
            bundle_od,
            run_id,
        );
    }
    let cut_len = measured_len + 2.0 * p.end_slack_mm.max(0.0);

    let (min_seg_mm, max_turn_deg, est_min_r) = inspect_spline_ctrl_stats(&spline_pts, use_control);
    let r_str = est_min_r
        .map(|r| format!("{r:.1}mm"))
        .unwrap_or_else(|| "직선".to_string());
    let pts_summary: String = if spline_pts.len() <= 8 {
        spline_pts
            .iter()
            .map(|pt| format!("({:.1},{:.1},{:.1})", pt[0], pt[1], pt[2]))
            .collect::<Vec<String>>()
            .join("->")
    } else {
        let head = spline_pts[..3]
            .iter()
            .map(|pt| format!("({:.1},{:.1},{:.1})", pt[0], pt[1], pt[2]))
            .collect::<Vec<String>>()
            .join("->");
        let tail = spline_pts[spline_pts.len() - 2..]
            .iter()
            .map(|pt| format!("({:.1},{:.1},{:.1})", pt[0], pt[1], pt[2]))
            .collect::<Vec<String>>()
            .join("->");
        format!("{head}->..({}점)..->{tail}", spline_pts.len())
    };
    let pipe_radius = bundle_od * 0.5;
    let straight_dist_mm: f64 = resolved
        .windows(2)
        .map(|w| dist3(w[0].point, w[1].point))
        .sum();
    let chord_dist_mm = dist3(resolved[0].point, resolved[n_wp - 1].point);
    // 비-현수선(일반 다점 곡선)에서 코너 라운딩으로 인해 직선합보다 짧아지는 것은 정상 기하이므로,
    // 현수선 목표 길이가 지정된 경우에만 직선합과 비교하고 그 외에는 양단 직선거리(chord)와 비교합니다.
    let (target_check_len, length_ref_dist_mm) = match catenary_target_total {
        Some(ct) => (ct, straight_dist_mm),
        None => (measured_len, chord_dist_mm),
    };
    let (length_status, bend_status, overall_status) = evaluate_feasibility(
        target_check_len,
        length_ref_dist_mm,
        est_min_r,
        bundle_od,
        req_r_mm,
    );
    log_msg(
        Level::Info,
        &format!(
            "[Harness-Auto] 진단: 점={pts_summary} | 직선합={straight_dist_mm:.1}mm | 목표/추정={target_check_len:.1}/{measured_len:.1}mm | 최소구간={min_seg_mm:.1}mm | 최대꺾임={max_turn_deg:.0}deg | 추정Rmin={r_str} vs 권장R={req_r_mm:.1}mm | 판정={overall_status}(길이={length_status}, 굽힘={bend_status})"
        ),
    );
    if max_turn_deg > 110.0 || est_min_r.map(|r| r < pipe_radius * 1.15).unwrap_or(false) {
        log_msg(
            Level::Warn,
            &format!(
                "[Harness-Auto] 주의: 급격한 꺾임({max_turn_deg:.0}deg) 또는 좁은 곡률 반경(추정 {r_str} vs 관반경 {pipe_radius:.2}mm)이 감지되어 SMLib 스윕이 실패할 수 있습니다."
            ),
        );
    }

    if !p.create_pipe {
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Auto] 곡선만 생성 완료: {sk_name}(ID={}) | 통과점 {}개(보조포함 {}점) | 추정길이={measured_len:.1}mm | 예상 절단={cut_len:.1}mm",
                value_to_label(&path_sketch),
                resolved.len(),
                spline_pts.len(),
            ),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "auto_spline_curve_only",
            "preview": in_preview,
            "sketch": path_sketch,
            "curves": curves,
            "created_points": created_points,
            "marker_bodies": marker_bodies,
            "bundle_od_mm": bundle_od,
            "measured_length_mm": measured_len,
            "estimated_cut_length_mm": cut_len,
            "min_seg_mm": min_seg_mm,
            "max_turn_deg": max_turn_deg,
            "est_min_r_mm": est_min_r,
            "sag_dir_mode": p.sag_dir_mode,
            "catenary_target_total_mm": catenary_target_total,
            "catenary_max_deflect_mm": catenary_max_deflect,
            "catenary_min_r_mm": catenary_min_r,
            "straight_dist_mm": straight_dist_mm,
            "req_r_mm": req_r_mm,
            "length_status": length_status,
            "bend_status": bend_status,
            "overall_status": overall_status
        })
        .to_string());
    }

    let sk_label = value_to_label(&path_sketch);
    let req_body = format!("Harness_R{run_id}_{tag}_Sk{sk_label}");
    let start_is_vg = is_vg95234_finish(&p.terminal_finish);
    let end_is_vg = is_vg95234_finish(eff_end_finish_orig);
    let eff_start_fin_for_strip = if start_is_vg { "none" } else { p.terminal_finish.as_str() };
    let eff_end_fin_for_strip = if end_is_vg { "none" } else { eff_end_finish_orig };
    let (mut eff_strip_s, mut eff_strip_e) = resolve_eff_strip_lens(
        effective_strip_flag,
        p.auto_strip_length,
        p.strip_start_mm,
        p.strip_end_mm,
        area_sq,
        single_core_od,
        eff_start_fin_for_strip,
        eff_end_fin_for_strip,
        &p.ring_bolt_size,
    );
    if start_is_vg {
        eff_strip_s = 0.0;
    } else if !start_fanout_targets.is_empty() {
        let max_sp = start_fanout_targets
            .iter()
            .map(|t| dist3(t.mount_pt, spline_pts[0]))
            .fold(0.0_f64, f64::max);
        let fan_min = (max_sp * 0.85).clamp(18.0, 65.0).min(measured_len * 0.42);
        eff_strip_s = eff_strip_s.max(fan_min);
    }
    if end_is_vg {
        eff_strip_e = 0.0;
    } else if !end_fanout_targets.is_empty() {
        let p_end_ref = *spline_pts.last().unwrap();
        let max_sp = end_fanout_targets
            .iter()
            .map(|t| dist3(t.mount_pt, p_end_ref))
            .fold(0.0_f64, f64::max);
        let fan_min = (max_sp * 0.85).clamp(18.0, 65.0).min(measured_len * 0.42);
        eff_strip_e = eff_strip_e.max(fan_min);
    }

    let start_core_finishes = if p.wire_count >= 2 && !start_is_vg {
        build_per_core_finishes(
            true,
            p.wire_count as usize,
            eff_start_fin_for_strip,
            &p.start_core2_finish,
            &p.core_terminals_spec,
        )
    } else {
        Vec::new()
    };
    let end_core_finishes = if p.wire_count >= 2 && !end_is_vg {
        build_per_core_finishes(
            false,
            p.wire_count as usize,
            eff_end_fin_for_strip,
            &p.end_core2_finish,
            &p.core_terminals_spec,
        )
    } else {
        Vec::new()
    };

    let do_strip = !twin_bare_auto && effective_strip_flag && (eff_strip_s > 0.2 || eff_strip_e > 0.2);
    let term_opts = TerminalOptions {
        start_finish: eff_start_fin_for_strip,
        end_finish: eff_end_fin_for_strip,
        length_mm: p.terminal_length_mm,
        area_sq,
        bolt_size: &p.ring_bolt_size,
        orient: &p.terminal_orient,
        anchor: &p.terminal_anchor,
        start_face_normal: start_mount.face_normal,
        end_face_normal: end_mount.face_normal,
        start_exit_dir: start_mount.exit_dir,
        end_exit_dir: end_mount.exit_dir,
        multi_core_mode: &p.multi_core_end_mode,
        start_core_finishes: &start_core_finishes,
        end_core_finishes: &end_core_finishes,
        start_core_targets: &start_fanout_targets,
        end_core_targets: &end_fanout_targets,
        straight_margin_mm: Some(p.terminal_straight_mm),
    };

    let mut built = if do_strip {
        build_stripped_from_points_kind(
            &spline_pts,
            route_kind_eff,
            false,
            req_r_mm,
            true,
            run_id,
            &tag,
            bundle_od,
            single_core_od,
            p.wire_count,
            &p.harness_style,
            p.tube_wall_mm,
            eff_strip_s,
            eff_strip_e,
            p.strip_spread_mm,
            p.assign_colors,
            term_opts,
            p.add_marker_sleeves,
            p.add_clamps,
            &p.clamp_mode,
            p.clamp_width_mm,
            p.clamp_thickness_mm,
        )?
    } else {
        build_nonstripped_cable_with_terminals_kind(
            Some(PipePath::Sketch {
                sketch: &path_sketch,
                curves: &curves,
            }),
            &spline_pts,
            route_kind_eff,
            false,
            false,
            if p.auto_bend_radius { req_r_mm } else { 0.0 },
            true,
            &req_body,
            run_id,
            &tag,
            bundle_od,
            single_core_od,
            &p.harness_style,
            p.tube_wall_mm,
            p.add_clamps,
            &p.clamp_mode,
            p.clamp_width_mm,
            p.clamp_thickness_mm,
            p.strip_jacket,
            p.assign_colors,
            true,
            term_opts,
        )?
    };

    let is_twin_built = built.jacket_body.is_none()
        && built.all_bodies.iter().any(|b| b.ends_with("_Pos_Red"));
    if is_twin_built {
        // v1.16.0: XT30/60/90 적·흑 2선 무외피 모드에서는 기준 중심선 스케치가 두 선 사이 흰색/노란색 찌꺼기로 남지 않도록 즉시 삭제!
        if let Some(sk_id) = path_sketch.as_u64() {
            let _ = run_cmd("timeline.delete", json!({ "features": [sk_id] }));
        }
        path_sketch = built.jacket_sketch.clone().unwrap_or(Value::Null);
    } else {
        if let Some(sk_id) = path_sketch.as_u64() {
            push_unique_u64(&mut built.owned_features, sk_id);
        }
        push_unique_val(&mut built.owned_sketches, &path_sketch);
    }

    let mut from_port_val: Value = Value::Null;
    let mut to_port_val: Value = Value::Null;
    if let Some(ref vg) = start_mount.vg_out {
        from_port_val = json!(format!("{} ({})", vg.connector_id, vg.shell_size));
        for b in &vg.all_bodies {
            if !built.all_bodies.contains(b) { built.all_bodies.push(b.clone()); }
            if !built.terminal_bodies.contains(b) { built.terminal_bodies.push(b.clone()); }
        }
        for s in &vg.owned_sketches { push_unique_val(&mut built.owned_sketches, s); }
        for f in &vg.owned_features { push_unique_u64(&mut built.owned_features, *f); }
    }
    if let Some(ref vg) = end_mount.vg_out {
        to_port_val = json!(format!("{} ({})", vg.connector_id, vg.shell_size));
        for b in &vg.all_bodies {
            if !built.all_bodies.contains(b) { built.all_bodies.push(b.clone()); }
            if !built.terminal_bodies.contains(b) { built.terminal_bodies.push(b.clone()); }
        }
        for s in &vg.owned_sketches { push_unique_val(&mut built.owned_sketches, s); }
        for f in &vg.owned_features { push_unique_u64(&mut built.owned_features, *f); }
    }

    if p.hide_helper_sketches {
        hide_sketches_in_browser(&built.owned_sketches);
    }

    // v1.16.0: 사용자 지정 외피 색상(`jacket_color`) 적용 — 방산용 연결기 기본값(auto)은 흑색 군용 재킷(#1f2937)
    let jhex_opt = crate::specs::resolve_swatch_color_hex(&p.jacket_color).or_else(|| {
        if has_military_auto && p.jacket_color == "auto" {
            Some("#1f2937")
        } else {
            None
        }
    });
    if !is_twin_built {
        if let Some(jhex) = jhex_opt {
            let tgt_b = built
                .jacket_body
                .as_deref()
                .unwrap_or(built.primary_body.as_str());
            let _ = run_cmd("appearance.assign", json!({ "bodies": [tgt_b], "color": jhex }));
        }
    }

    let created_component_id = comp_scope.component_id.clone();
    drop(comp_scope);

    let actual_body = built.primary_body.clone();
    let hollowed = built.hollowed;
    let clamps_created = built.clamps.clone();
    let hid = format!("H_R{run_id}");
    let body_group = if p.group_bodies {
        group_harness_bodies(&format!("{eff_label_auto} · {tag}"), &built.all_bodies, in_preview)
    } else {
        None
    };
    let timeline_group = if p.group_timeline {
        group_harness_timeline(&format!("{eff_label_auto} · {tag}"), &built.owned_features, in_preview)
    } else {
        None
    };

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Auto] 완료({hid}): {actual_body} | 외피OD={bundle_od:.2}mm, 심선={}×Ø{single_core_od:.2}mm | 굽힘R={req_r_mm:.1}mm({eff_bend_mult:.1}×OD, 실측={r_str}) | 탈피={:.1}/{:.1}mm(시작심선 {}개, 끝심선 {}개) | 측정={measured_len:.1}mm | 예상 절단={cut_len:.1}mm | 칼라 {}개",
            p.wire_count,
            if do_strip { eff_strip_s } else { 0.0 },
            if do_strip { eff_strip_e } else { 0.0 },
            built.start_core_bodies.len(),
            built.end_core_bodies.len(),
            clamps_created.len()
        ),
    );

    let out_val = json!({
        "status": "ok",
        "mode": "auto_spline_3d",
        "harness_id": hid,
        "display_name": custom_disp,
        "preview": in_preview,
        "sketch": path_sketch,
        "jacket_sketch": built.jacket_sketch,
        "cores_sketch": built.cores_sketch,
        "body_group": body_group,
        "timeline_group": timeline_group,
        "curves": curves,
        "created_points": created_points,
        "marker_bodies": marker_bodies,
        "body": actual_body,
        "jacket_body": built.jacket_body,
        "start_core_bodies": built.start_core_bodies,
        "end_core_bodies": built.end_core_bodies,
        "terminal_bodies": built.terminal_bodies,
        "clamps": built.clamps,
        "all_bodies": built.all_bodies,
        "bundle_od_mm": bundle_od,
        "single_core_od_mm": single_core_od,
        "wire_count": p.wire_count,
        "strip_jacket": p.strip_jacket,
        "auto_strip_length": p.auto_strip_length,
        "strip_start_mm": eff_strip_s,
        "strip_end_mm": eff_strip_e,
        "terminal_anchor": p.terminal_anchor,
        "waypoint_count": resolved.len(),
        "spline_point_count": spline_pts.len(),
        "measured_length_mm": measured_len,
        "target_length_mm": p.target_length_mm,
        "estimated_cut_length_mm": cut_len,
        "sag_dir_mode": p.sag_dir_mode,
        "catenary_target_total_mm": catenary_target_total,
        "catenary_max_deflect_mm": catenary_max_deflect,
        "catenary_min_r_mm": catenary_min_r,
        "straight_dist_mm": straight_dist_mm,
        "req_r_mm": req_r_mm,
        "bend_mult_effective": eff_bend_mult,
        "est_min_r_mm": est_min_r,
        "length_status": length_status,
        "bend_status": bend_status,
        "overall_status": overall_status,
        "hollowed": hollowed,
        "clamps": clamps_created,
        "jacket_color": p.jacket_color,
        "avoid_obstacles": obstacle_avoid_active,
        "obstacle_mode": p.obstacle_mode,
        "gravity_dir": p.gravity_dir,
        "obstacle_bodies": active_obstacle_bodies,
        "obstacle_clearance_mm": p.obstacle_clearance_mm,
        "obstacles_checked": obstacles_checked_bodies,
        "obstacles_avoided": obstacles_avoided_hits,
        "own_component": p.own_component,
        "component_id": created_component_id
    });
    let base_wp_json: Vec<Value> = resolved.iter().map(|r| json!(r.point)).collect();
    save_harness_record_inner(
        &hid,
        json!({
            "harness_id": hid,
        "display_name": custom_disp,
            "route_kind": route_kind_eff,
            "owns_primary_sketch": true,
            "raw_guide_waypoints": base_wp_json.clone(),
            "base_waypoints": base_wp_json,
            "spline_points": spline_pts,
            "cable_points": built.cable_curve_pts.as_ref().unwrap_or(&spline_pts),
            "cable_route_kind": built.cable_curve_kind.as_deref().unwrap_or(route_kind_eff),
            "req_r_mm": req_r_mm,
            "bend_mult_effective": eff_bend_mult,
            "sketch": path_sketch,
            "jacket_sketch": built.jacket_sketch,
            "cores_sketch": built.cores_sketch,
            "owned_sketches": built.owned_sketches,
            "owned_features": built.owned_features,
            "body_group": body_group,
        "timeline_group": timeline_group,
            "body": actual_body,
            "jacket_body": built.jacket_body,
            "start_core_bodies": built.start_core_bodies,
            "end_core_bodies": built.end_core_bodies,
            "terminal_bodies": built.terminal_bodies,
            "clamps": clamps_created,
            "all_bodies": built.all_bodies,
            "sizing_mode": p.sizing_mode,
            "wire_spec": p.wire_spec,
            "custom_wire_spec_id": p.custom_wire_spec_id.trim(),
            "wire_count": p.wire_count,
            "custom_od_mm": p.custom_od_mm,
            "bundle_od_mm": bundle_od,
            "single_core_od_mm": single_core_od,
            "harness_style": p.harness_style,
            "tube_wall_mm": p.tube_wall_mm,
            "routing_duty": p.routing_duty,
            "bend_mult_override": p.bend_mult_override,
            "bend_radius_mm": p.bend_radius_mm,
            "start_stub_mm": start_stub,
            "end_stub_mm": end_stub,
            "auto_bend_radius": p.auto_bend_radius,
            "start_min_stub_mm": start_mount.min_stub_len,
            "end_min_stub_mm": end_mount.min_stub_len,
            "add_clamps": p.add_clamps,
            "clamp_mode": p.clamp_mode,
            "clamp_width_mm": p.clamp_width_mm,
            "clamp_thickness_mm": p.clamp_thickness_mm,
            "strip_jacket": effective_strip_flag,
            "auto_strip_length": p.auto_strip_length,
            "strip_start_mm": eff_strip_s,
            "strip_end_mm": eff_strip_e,
            "jacket_wall_mm": p.jacket_wall_mm,
            "strip_spread_mm": p.strip_spread_mm,
            "assign_colors": p.assign_colors,
            "jacket_color": p.jacket_color,
            "avoid_obstacles": obstacle_avoid_active,
            "obstacle_mode": p.obstacle_mode,
            "gravity_dir": p.gravity_dir,
            "obstacle_bodies": active_obstacle_bodies,
            "obstacle_clearance_mm": p.obstacle_clearance_mm,
            "own_component": p.own_component,
            "component_id": created_component_id,
            "terminal_finish": p.terminal_finish,
            "terminal_end_finish": p.terminal_end_finish,
            "multi_core_end_mode": p.multi_core_end_mode,
            "start_core_finishes": start_core_finishes,
            "end_core_finishes": end_core_finishes,
            "ring_bolt_size": p.ring_bolt_size,
            "terminal_orient": p.terminal_orient,
            "terminal_anchor": p.terminal_anchor,
            "terminal_length_mm": p.terminal_length_mm,
            "terminal_straight_mm": p.terminal_straight_mm,
            "start_face_normal": start_mount.face_normal,
            "end_face_normal": end_mount.face_normal,
            "start_mount_point": start_mount.mount_point,
            "end_mount_point": end_mount.mount_point,
            "start_term_offset_mm": p.start_term_offset_mm.clamp(-2000.0, 2000.0),
            "end_term_offset_mm": p.end_term_offset_mm.clamp(-2000.0, 2000.0),
            "start_exit_dir": start_mount.exit_dir.or_else(|| start_exit_resolved.map(|(d, _, _)| d)),
            "end_exit_dir": end_mount.exit_dir.or_else(|| end_exit_resolved.map(|(d, _, _)| d)),
            "start_term_orient": p.start_term_orient,
            "end_term_orient": p.end_term_orient,
            "start_term_angle_deg": p.start_term_angle_deg,
            "end_term_angle_deg": p.end_term_angle_deg,
            "add_marker_sleeves": p.add_marker_sleeves,
            "hide_helper_sketches": p.hide_helper_sketches,
            "group_bodies": p.group_bodies,
            "group_timeline": p.group_timeline,
            "mid_bulge_mode": p.mid_bulge_mode,
            "sag_dir_mode": p.sag_dir_mode,
            "mid_bulge_mm": p.mid_bulge_mm,
            "extra_length_mm": p.extra_length_mm,
            "target_length_mm": p.target_length_mm,
            "end_slack_mm": p.end_slack_mm,
            "from_port": from_port_val,
            "to_port": to_port_val,
            "vg95234_start_shell": start_mount.vg_out.as_ref().map(|v| v.shell_size),
            "vg95234_end_shell": end_mount.vg_out.as_ref().map(|v| v.shell_size),
            "vg95234_start_kind": start_mount.vg_out.as_ref().map(|v| v.conn_kind),
            "vg95234_end_kind": end_mount.vg_out.as_ref().map(|v| v.conn_kind),
            "vg95234_start_contact": start_mount.vg_out.as_ref().map(|v| v.contact_gender),
            "vg95234_end_contact": end_mount.vg_out.as_ref().map(|v| v.contact_gender),
            "vg95234_start_contact_size": start_mount.vg_out.as_ref().map(|v| v.contact_size),
            "vg95234_end_contact_size": end_mount.vg_out.as_ref().map(|v| v.contact_size),
            "vg_conn_kind": eff_vg_kind_s,
            "start_vg_conn_kind": eff_vg_kind_s,
            "end_vg_conn_kind": eff_vg_kind_e,
            "vg_shell_size": p.vg_shell_size,
            "mil_start_part": mil_s_part_auto,
            "mil_end_part": mil_e_part_auto,
            "start_conn_gender": p.start_conn_gender,
            "end_conn_gender": p.end_conn_gender,
            "twin_polarized_no_jacket": p.twin_polarized_no_jacket,
            "twin_polarized_built": is_twin_built,
            "vg_start_bodies": start_mount.vg_out.as_ref().map(|v| v.all_bodies.clone()).unwrap_or_default(),
            "vg_start_features": start_mount.vg_out.as_ref().map(|v| v.owned_features.clone()).unwrap_or_default(),
            "vg_start_sketches": start_mount.vg_out.as_ref().map(|v| v.owned_sketches.clone()).unwrap_or_default(),
            "vg_end_bodies": end_mount.vg_out.as_ref().map(|v| v.all_bodies.clone()).unwrap_or_default(),
            "vg_end_features": end_mount.vg_out.as_ref().map(|v| v.owned_features.clone()).unwrap_or_default(),
            "vg_end_sketches": end_mount.vg_out.as_ref().map(|v| v.owned_sketches.clone()).unwrap_or_default(),
            "measured_length_mm": measured_len,
            "estimated_cut_length_mm": cut_len,
            "overall_status": overall_status
        }),
        in_preview,
    );
    Ok(out_val.to_string())
}

// ============================================================================
// 엔트리 2: 기존 스케치 / 바디 모서리 경로 하네스 라우팅 (route-harness)
// ============================================================================

fn extract_item_curve_id(item: &Value) -> Option<String> {
    item.as_object().and_then(|obj| {
        obj.get("curve")
            .or_else(|| obj.get("id"))
            .or_else(|| obj.get("entity"))
            .and_then(|v| v.as_str())
            .map(|s| s.to_string())
    })
}

enum RoutePathInput {
    Sketch {
        sketch: Value,
        curves: Vec<String>,
    },
    BodyEdges {
        body: String,
        edge_items: Vec<(Option<usize>, Option<[f64; 3]>, Value)>,
    },
}

fn classify_route_selection(sel: &[Value]) -> Result<RoutePathInput, PluginError> {
    if sel.is_empty() {
        return Err(invalid_input(
            "path_selection",
            "경로로 사용할 스케치 선분 또는 바디 모서리를 1개 이상 선택해 주세요.",
        ));
    }

    let mut sketch_val: Option<Value> = None;
    let mut sketch_key: Option<String> = None;
    let mut curves: Vec<String> = Vec::new();

    let mut body_name: Option<String> = None;
    let mut edge_items: Vec<(Option<usize>, Option<[f64; 3]>, Value)> = Vec::new();
    let mut seen_edge_idx: HashSet<usize> = HashSet::new();

    for item in sel {
        let Some(obj) = item.as_object() else {
            continue;
        };
        let sel_type = obj
            .get("type")
            .and_then(|v| v.as_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        if sel_type == "edge" || (obj.get("body").is_some() && obj.get("sketch").is_none()) {
            let b = obj
                .get("body")
                .and_then(|v| v.as_str())
                .filter(|s| !s.is_empty())
                .ok_or_else(|| {
                    invalid_input("path_selection", "선택한 모서리에서 바디 이름을 읽을 수 없습니다.")
                })?;
            if let Some(ref existing) = body_name {
                if existing != b {
                    return Err(invalid_input(
                        "path_selection",
                        format!("서로 다른 바디(`{existing}`, `{b}`)의 모서리는 하나의 파이프 경로로 묶을 수 없습니다. 같은 바디의 연속 모서리만 선택해 주세요."),
                    ));
                }
            } else {
                body_name = Some(b.to_string());
            }
            let idx = obj.get("index").and_then(|v| v.as_u64()).map(|u| u as usize);
            let pt = obj.get("point").and_then(parse_vec3);
            if let Some(i) = idx {
                if !seen_edge_idx.insert(i) {
                    continue;
                }
            }
            edge_items.push((idx, pt, item.clone()));
        } else if let (Some(sk), Some(cv)) = (obj.get("sketch").cloned(), extract_item_curve_id(item)) {
            let k = value_to_label(&sk);
            if let Some(ref existing_k) = sketch_key {
                if existing_k != &k {
                    return Err(invalid_input(
                        "path_selection",
                        format!("서로 다른 스케치({existing_k}, {k})의 선분이 섞여 있습니다. 하나의 스케치 안의 선분만 선택해 주세요."),
                    ));
                }
            } else {
                sketch_key = Some(k);
                sketch_val = Some(sk);
            }
            if !curves.contains(&cv) {
                curves.push(cv);
            }
        }
    }

    if !curves.is_empty() && !edge_items.is_empty() {
        return Err(invalid_input(
            "path_selection",
            "스케치 선분과 바디 모서리를 동시에 섞어서 라우팅할 수 없습니다. 한 종류의 연속 경로만 선택해 주세요.",
        ));
    }

    if let (Some(sk), false) = (sketch_val, curves.is_empty()) {
        return Ok(RoutePathInput::Sketch { sketch: sk, curves });
    }
    if let (Some(b), false) = (body_name, edge_items.is_empty()) {
        return Ok(RoutePathInput::BodyEdges {
            body: b,
            edge_items,
        });
    }

    Err(invalid_input(
        "path_selection",
        "스케치 선분 ID 또는 바디 모서리 정보를 읽을 수 없습니다. 2D/3D 스케치 선분이나 바디 모서리를 선택해 주세요.",
    ))
}

fn is_non_line_curve_id_heuristic(id: &str) -> bool {
    let lower = id.to_ascii_lowercase();
    lower.starts_with('a')
        || lower.starts_with('c')
        || lower.starts_with('s')
        || lower.starts_with('e')
        || lower.contains("arc")
        || lower.contains("circle")
        || lower.contains("spline")
}

fn extract_fillet_arc_id(res: &Value) -> Option<String> {
    for key in ["curve", "arc", "fillet", "id", "entity", "created_curve"] {
        if let Some(s) = res.get(key).and_then(|v| v.as_str()) {
            if !s.is_empty() {
                return Some(s.to_string());
            }
        }
    }
    for arr_key in ["curves", "created", "created_curves", "entities"] {
        if let Some(s) = res
            .get(arr_key)
            .and_then(|v| v.as_array())
            .and_then(|arr| arr.first())
            .and_then(|v| v.as_str())
        {
            if !s.is_empty() {
                return Some(s.to_string());
            }
        }
    }
    if let Some(created_obj) = res.get("created").and_then(|v| v.as_object()) {
        for sub_key in ["curves", "arcs", "entities"] {
            if let Some(s) = created_obj
                .get(sub_key)
                .and_then(|v| v.as_array())
                .and_then(|arr| arr.first())
                .and_then(|v| v.as_str())
            {
                if !s.is_empty() {
                    return Some(s.to_string());
                }
            }
        }
    }
    None
}

fn extract_used_up_lines(res: &Value) -> Vec<String> {
    let mut used = Vec::new();
    if let Some(arr) = res.get("used_up_lines").and_then(|v| v.as_array()) {
        for entry in arr {
            if let Some(s) = entry.as_str() {
                used.push(s.to_string());
            } else if let Some(s) = entry.get("line").and_then(|v| v.as_str()) {
                used.push(s.to_string());
            }
        }
    }
    used
}

fn extract_length_mm(res: &Value) -> Option<(Option<String>, f64)> {
    for key in ["length_mm", "length", "circumference", "arc_length"] {
        if let Some(v) = res.get(key).and_then(|x| x.as_f64()) {
            let id = res.get("id").and_then(|x| x.as_str()).map(|s| s.to_string());
            return Some((id, v));
        }
    }
    if let Some(first) = res
        .get("items")
        .and_then(|x| x.as_array())
        .and_then(|a| a.first())
    {
        for key in ["length_mm", "length", "circumference", "arc_length"] {
            if let Some(v) = first.get(key).and_then(|x| x.as_f64()) {
                let id = first.get("id").and_then(|x| x.as_str()).map(|s| s.to_string());
                return Some((id, v));
            }
        }
    }
    None
}

/// 두 직선 세그먼트가 공유 꼭짓점에서 만나는 경우 꺾임 각도(라디안, 0=직선, PI/2=직각, PI=180도 되돌아감)를 계산합니다.
fn shared_corner_turn_angle(
    a: ([f64; 3], [f64; 3]),
    b: ([f64; 3], [f64; 3]),
) -> Option<f64> {
    let eps = 0.1;
    // 코너로 들어오는 벡터 u_in, 코너에서 나가는 벡터 u_out
    let (u_in, u_out) = if dist3(a.1, b.0) <= eps {
        (vec_norm(vec_sub(a.1, a.0))?, vec_norm(vec_sub(b.1, b.0))?)
    } else if dist3(a.1, b.1) <= eps {
        (vec_norm(vec_sub(a.1, a.0))?, vec_norm(vec_sub(b.0, b.1))?)
    } else if dist3(a.0, b.0) <= eps {
        (vec_norm(vec_sub(a.0, a.1))?, vec_norm(vec_sub(b.1, b.0))?)
    } else if dist3(a.0, b.1) <= eps {
        (vec_norm(vec_sub(a.0, a.1))?, vec_norm(vec_sub(b.0, b.1))?)
    } else {
        return None;
    };
    let cos_a = vec_dot(u_in, u_out).clamp(-1.0, 1.0);
    Some(cos_a.acos())
}

fn compute_safe_corner_radius(
    idx: usize,
    total_curves: usize,
    a: &str,
    b: &str,
    target_radius: f64,
    auto_clamp: bool,
    curve_lengths: &HashMap<String, f64>,
    turn_angle_rad: Option<f64>,
) -> f64 {
    if !auto_clamp {
        return target_radius;
    }
    // 끝 세그먼트는 한쪽 코너에만 참여하므로 최대 40%, 중간 세그먼트는 양쪽 코너에 참여하므로 최대 35%로 제한
    let factor_a = if idx == 0 { 0.40 } else { 0.35 };
    let factor_b = if idx + 1 == total_curves - 1 { 0.40 } else { 0.35 };

    // 꺾임 각도 alpha에 대해 필렛 트리밍 길이 = R * tan(alpha / 2)
    let tan_half = turn_angle_rad
        .map(|alpha| (0.5 * alpha).tan().max(0.05))
        .unwrap_or(1.0);

    let mut eff = target_radius;
    if let Some(&len_a) = curve_lengths.get(a) {
        eff = eff.min((len_a * factor_a) / tan_half);
    }
    if let Some(&len_b) = curve_lengths.get(b) {
        eff = eff.min((len_b * factor_b) / tan_half);
    }
    (eff * 10.0).floor() / 10.0
}

/// `polyline_fillet` 경로에 실제로 적용되는 코너 필렛 중 가장 작은 반경과 그 꼭짓점을 반환합니다.
/// 생성 시 사용하는 `compute_safe_corner_radius`(짧은 구간 자동 축소 포함)를 그대로 사용하며,
/// 필렛이 들어가지 않는 코너는 반경 0(꺾인 모서리)으로 봅니다. 꺾임이 없으면 `None`입니다.
pub(crate) fn min_polyline_corner_radius(
    poly: &[[f64; 3]],
    target_radius: f64,
    auto_fillet: bool,
    auto_clamp: bool,
) -> Option<(f64, [f64; 3])> {
    let mut pts: Vec<[f64; 3]> = Vec::with_capacity(poly.len());
    for p in poly {
        if pts.last().map(|q| dist3(*q, *p) > 1e-6).unwrap_or(true) {
            pts.push(*p);
        }
    }
    if pts.len() < 3 {
        return None;
    }
    let seg_count = pts.len() - 1;
    let lengths: HashMap<String, f64> =
        (0..seg_count).map(|i| (i.to_string(), dist3(pts[i], pts[i + 1]))).collect();
    let mut worst: Option<(f64, [f64; 3])> = None;
    for i in 0..(seg_count - 1) {
        let (Some(u), Some(v)) =
            (vec_norm(vec_sub(pts[i + 1], pts[i])), vec_norm(vec_sub(pts[i + 2], pts[i + 1])))
        else {
            continue;
        };
        let alpha = vec_dot(u, v).clamp(-1.0, 1.0).acos();
        if alpha.to_degrees() < 2.0 {
            continue;
        }
        let r = if !auto_fillet || target_radius <= 0.1 || alpha.to_degrees() > 178.0 {
            0.0
        } else {
            let safe = compute_safe_corner_radius(
                i, seg_count, &i.to_string(), &(i + 1).to_string(),
                target_radius, auto_clamp, &lengths, Some(alpha),
            );
            if safe < 0.5 { 0.0 } else { safe }
        };
        if worst.map(|(w, _)| r < w).unwrap_or(true) {
            worst = Some((r, pts[i + 1]));
        }
    }
    worst
}

/// 경로 종류에 맞는 최소 굽힘 반경: 꺾은선은 적용 필렛, 스플라인은 곡선 곡률을 사용합니다.
pub(crate) fn min_bend_radius_for_route(
    pts: &[[f64; 3]],
    route_kind: &str,
    fillet_target_mm: f64,
) -> Option<(f64, [f64; 3])> {
    if route_kind == "polyline_fillet" {
        min_polyline_corner_radius(pts, fillet_target_mm, true, true)
    } else {
        let (samples, _) = sample_centerline_for_kind(pts, route_kind);
        compute_min_curvature_radius(&samples)
    }
}

/// DRC가 꺾은선 코너 반경을 재현할 수 있도록 저장하는 필렛 적용 정보.
/// `mode`: `auto`(자동 필렛) / `none`(필렛 없음) / `body_edges`(바디 모서리를 그대로 추종, 곡률 미상)
pub(crate) fn corner_fillet_info(mode: &str, target_r_mm: f64, auto_clamp: bool) -> Value {
    json!({ "mode": mode, "target_r_mm": target_r_mm, "auto_clamp": auto_clamp })
}

fn apply_bend_fillets(
    path_sketch: &Value,
    curves: &[String],
    target_radius: f64,
    auto_clamp: bool,
    curve_lengths: &HashMap<String, f64>,
    curve_info: &HashMap<String, SketchCurveInfo>,
) -> (Vec<String>, usize) {
    if curves.len() < 2 || target_radius <= 0.1 {
        return (curves.to_vec(), 0);
    }

    let mut corner_plan: Vec<Option<f64>> = Vec::with_capacity(curves.len() - 1);
    let mut clamped_warnings: usize = 0;

    for i in 0..(curves.len() - 1) {
        let a = &curves[i];
        let b = &curves[i + 1];

        let info_a = curve_info.get(a);
        let info_b = curve_info.get(b);

        // sketch.inspect 정보가 있으면 정확한 타입으로 직선 여부 및 2D/3D 일치 여부를 판별합니다.
        let both_filletable_lines = match (info_a, info_b) {
            (Some(ia), Some(ib)) => {
                ia.is_straight_line
                    && ib.is_straight_line
                    && !ia.is_linked
                    && !ib.is_linked
                    && ia.is_3d == ib.is_3d
            }
            _ => !is_non_line_curve_id_heuristic(a) && !is_non_line_curve_id_heuristic(b),
        };
        if !both_filletable_lines {
            corner_plan.push(None);
            continue;
        }

        // 두 선분의 끝점이 실제로 맞닿아 있는지와 꺾임 각도를 검사합니다.
        let turn_angle = match (
            info_a.and_then(|ia| ia.start.zip(ia.end)),
            info_b.and_then(|ib| ib.start.zip(ib.end)),
        ) {
            (Some(ep_a), Some(ep_b)) => match shared_corner_turn_angle(ep_a, ep_b) {
                Some(alpha) => {
                    let deg = alpha.to_degrees();
                    if deg < 2.0 || deg > 178.0 {
                        log_msg(
                            Level::Info,
                            &format!(
                                "[Harness] {}번 코너({a}-{b}) 필렛 생략: 직선 연속 또는 180° 접힘(각도={deg:.1}°)",
                                i + 1
                            ),
                        );
                        corner_plan.push(None);
                        continue;
                    }
                    Some(alpha)
                }
                None => {
                    log_msg(
                        Level::Warn,
                        &format!(
                            "[Harness] {}번 코너({a}-{b}) 필렛 생략: 인접 선분이 끝점에서 만나지 않습니다.",
                            i + 1
                        ),
                    );
                    corner_plan.push(None);
                    continue;
                }
            },
            _ => None,
        };

        let safe_r = compute_safe_corner_radius(
            i,
            curves.len(),
            a,
            b,
            target_radius,
            auto_clamp,
            curve_lengths,
            turn_angle,
        );
        if safe_r < 0.5 {
            clamped_warnings += 1;
            log_msg(
                Level::Warn,
                &format!(
                    "[Harness] {}번 코너({a}-{b}) 필렛 생략: 선분이 너무 짧거나 예각임(안전 최대 R={safe_r:.1}mm < 0.5mm)",
                    i + 1
                ),
            );
            corner_plan.push(None);
        } else {
            if safe_r + 0.05 < target_radius {
                clamped_warnings += 1;
                log_msg(
                    Level::Warn,
                    &format!(
                        "[Harness] {}번 코너({a}-{b}) 반경 자동 축소: 권장 R_min={target_radius:.1}mm -> 적용 R={safe_r:.1}mm (최소 굽힘 반경 미달)",
                        i + 1
                    ),
                );
            }
            corner_plan.push(Some(safe_r));
        }
    }

    if !corner_plan.iter().any(|x| x.is_some()) {
        return (curves.to_vec(), clamped_warnings);
    }

    if let Err(e) = run_cmd("sketch.edit", json!({ "sketch": path_sketch })) {
        log_msg(
            Level::Warn,
            &format!("[Harness] sketch.edit 실패({e:?}), 필렛 없이 진행합니다."),
        );
        return (curves.to_vec(), clamped_warnings);
    }

    let mut out: Vec<String> = Vec::with_capacity(curves.len() * 2);
    let mut removed_lines: HashSet<String> = HashSet::new();

    for i in 0..curves.len() {
        out.push(curves[i].clone());
        if i + 1 < curves.len() {
            if let Some(r) = corner_plan[i] {
                let a = &curves[i];
                let b = &curves[i + 1];
                if removed_lines.contains(a) || removed_lines.contains(b) {
                    continue;
                }
                match run_cmd(
                    "sketch.fillet",
                    json!({ "a": a, "b": b, "radius": mm_expr(r) }),
                ) {
                    Ok(res) => {
                        log_msg(
                            Level::Info,
                            &format!("[Harness] {}번 코너 필렛 적용({a}-{b}, R={r:.1}mm)", i + 1),
                        );
                        for gone in extract_used_up_lines(&res) {
                            removed_lines.insert(gone);
                        }
                        if let Some(arc_id) = extract_fillet_arc_id(&res) {
                            out.push(arc_id);
                        }
                    }
                    Err(e) => {
                        log_msg(
                            Level::Warn,
                            &format!("[Harness] {}번 코너 필렛({a}-{b}, R={r:.1}mm) 실패: {e:?}", i + 1),
                        );
                    }
                }
            }
        }
    }

    if !removed_lines.is_empty() {
        out.retain(|cid| !removed_lines.contains(cid));
    }

    if let Err(e) = run_cmd("sketch.finish", json!({})) {
        log_msg(Level::Warn, &format!("[Harness] sketch.finish 경고: {e:?}"));
    }

    (out, clamped_warnings)
}

fn route_harness(p: &HarnessParams) -> Result<String, PluginError> {
    let route_input = classify_route_selection(&p.path_selection)?;
    let in_preview = is_preview_mode();

    let spec_key = if p.custom_wire_spec_id.trim().is_empty() { p.wire_spec.as_str() } else { p.custom_wire_spec_id.trim() };
    let has_military_route = crate::specs::is_military_connector_finish(&p.terminal_finish)
        || crate::specs::is_military_connector_finish(resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish));
    let (tag, bundle_od, single_core_od) = resolve_strip_specs(
        &p.sizing_mode,
        spec_key,
        p.wire_count,
        p.custom_od_mm,
        p.strip_jacket || has_military_route,
        p.jacket_wall_mm,
    )?;
    if has_military_route && !p.strip_jacket {
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Military] 방산용 연결기 감지 → 외피 강제 적용(Ø{bundle_od:.2}mm) 및 외피 OD 기준 곡률반경 산정"
            ),
        );
    }
    let min_bend_r = bundle_od * p.bend_factor.max(1.0);
    let mut ctx = ResolveContext::default();
    let area_sq = estimate_area_sq(spec_key, single_core_od);
    let (eff_strip_s, eff_strip_e) = resolve_eff_strip_lens(
        p.strip_jacket,
        p.auto_strip_length,
        p.strip_start_mm,
        p.strip_end_mm,
        area_sq,
        single_core_od,
        &p.terminal_finish,
        &p.terminal_end_finish,
        &p.ring_bolt_size,
    );
    let twin_bare_route = p.twin_polarized_no_jacket
        && !has_military_route
        && (crate::specs::is_twin_power_connector_finish(&p.terminal_finish)
            || crate::specs::is_twin_power_connector_finish(resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish)));
    let do_strip = !twin_bare_route && p.strip_jacket && (eff_strip_s > 0.2 || eff_strip_e > 0.2);

    match route_input {
        RoutePathInput::BodyEdges { body, edge_items } => {
            if p.auto_bend_radius && edge_items.len() >= 2 {
                log_msg(
                    Level::Info,
                    "[Harness] 바디 모서리 경로는 스케치 필렛을 생략하고 모서리 경로 그대로 케이블을 생성합니다.",
                );
            }

            let mut edge_points: Vec<[f64; 3]> = Vec::with_capacity(edge_items.len());
            let mut seg_endpoints: Vec<([f64; 3], [f64; 3])> = Vec::new();
            let mut measured_len = 0.0;
            let mut measured_ok = 0usize;

            for (idx_opt, click_pt, raw_item) in &edge_items {
                let matched_edge = {
                    let edges = ctx.get_body_edges(&body);
                    find_body_edge(edges, *idx_opt, *click_pt).cloned()
                };
                if let Some(ref e) = matched_edge {
                    if let (Some(a), Some(b)) = (e.start, e.end) {
                        seg_endpoints.push((a, b));
                    }
                }
                let pick_pt = matched_edge
                    .as_ref()
                    .map(|e| e.mid)
                    .or(*click_pt)
                    .ok_or_else(|| {
                        invalid_input(
                            "path_selection",
                            "선택한 바디 모서리의 3D 좌표를 찾을 수 없습니다.",
                        )
                    })?;
                edge_points.push(pick_pt);

                let meas_len = run_cmd("inspect.measure", json!({ "items": [raw_item] }))
                    .ok()
                    .and_then(|res| extract_length_mm(&res).map(|(_, l)| l))
                    .or_else(|| matched_edge.as_ref().map(|e| e.length).filter(|&l| l > 0.0));
                if let Some(l) = meas_len {
                    measured_len += l;
                    measured_ok += 1;
                }
            }

            let ordered_poly = chain_segments_to_polyline(&seg_endpoints);
            let cut_len = measured_len + 2.0 * p.end_slack_mm.max(0.0);
            let run_id = next_harness_run_id();
            let req_body = format!("Harness_R{run_id}_{tag}_Edge");
            let hid = format!("H_R{run_id}");
            let route_disp = if p.custom_name.trim().is_empty() { hid.clone() } else { p.custom_name.trim().to_string() };
            let _comp_scope = ComponentScope::enter(p.own_component, &format!("{route_disp} · {tag}"), in_preview);
            let _route_state_guard = ActiveBuildStateGuard::enter(
                &p.start_conn_gender,
                &p.end_conn_gender,
                p.start_term_angle_deg,
                p.end_term_angle_deg,
                p.twin_polarized_no_jacket && !has_military_route,
            );
            let term_opts = TerminalOptions {
                start_finish: &p.terminal_finish,
                end_finish: &p.terminal_end_finish,
                length_mm: p.terminal_length_mm,
                area_sq,
                bolt_size: &p.ring_bolt_size,
                orient: &p.terminal_orient,
                anchor: &p.terminal_anchor,
                start_face_normal: None,
                end_face_normal: None,
                start_exit_dir: None,
                end_exit_dir: None,
                multi_core_mode: "per_core",
                start_core_finishes: &[],
                end_core_finishes: &[],
                start_core_targets: &[],
                end_core_targets: &[],
                straight_margin_mm: None,
            };

            let built = if do_strip && ordered_poly.len() >= 2 {
                build_stripped_from_points(
                    &ordered_poly,
                    true,
                    p.auto_bend_radius,
                    min_bend_r,
                    p.auto_clamp_radius,
                    run_id,
                    &tag,
                    bundle_od,
                    single_core_od,
                    p.wire_count,
                    &p.harness_style,
                    p.tube_wall_mm,
                    eff_strip_s,
                    eff_strip_e,
                    p.strip_spread_mm,
                    p.assign_colors,
                    term_opts,
                    p.add_marker_sleeves,
                    p.add_clamps,
                    &p.clamp_mode,
                    p.clamp_width_mm,
                    p.clamp_thickness_mm,
                )?
            } else {
                build_nonstripped_cable_with_terminals(
                    Some(PipePath::BodyEdges {
                        body: &body,
                        edge_points: &edge_points,
                    }),
                    &ordered_poly,
                    true,
                    p.auto_bend_radius,
                    min_bend_r,
                    p.auto_clamp_radius,
                    &req_body,
                    run_id,
                    &tag,
                    bundle_od,
                    single_core_od,
                    &p.harness_style,
                    p.tube_wall_mm,
                    p.add_clamps,
                    &p.clamp_mode,
                    p.clamp_width_mm,
                    p.clamp_thickness_mm,
                    p.strip_jacket,
                    p.assign_colors,
                    ordered_poly.len() >= 2,
                    term_opts,
                )?
            };

            if p.hide_helper_sketches {
                hide_sketches_in_browser(&built.owned_sketches);
            }

            let actual_body = built.primary_body.clone();
            let hollowed = built.hollowed;
            let clamps_created = built.clamps.clone();
            let body_group = if p.group_bodies {
                group_harness_bodies(&format!("{hid} · {tag}"), &built.all_bodies, in_preview)
            } else {
                None
            };
            let timeline_group = if p.group_timeline {
                group_harness_timeline(&format!("{hid} · {tag}"), &built.owned_features, in_preview)
            } else {
                None
            };

            if ordered_poly.len() >= 2 {
                save_harness_record_inner(
                    &hid,
                    json!({
                        "harness_id": hid,
                        "route_kind": "polyline_fillet",
                        "corner_fillet": corner_fillet_info(
                            if built.jacket_sketch.is_none() {
                                "body_edges"
                            } else if p.auto_bend_radius {
                                "auto"
                            } else {
                                "none"
                            },
                            min_bend_r,
                            p.auto_clamp_radius,
                        ),
                        "cable_points": built.cable_curve_pts.as_ref().unwrap_or(&ordered_poly),
                        "cable_route_kind": "polyline_fillet",
                        "owns_primary_sketch": false,
                        "base_waypoints": ordered_poly,
                        "spline_points": ordered_poly,
                        "sketch": built.jacket_sketch,
                        "jacket_sketch": built.jacket_sketch,
                        "cores_sketch": built.cores_sketch,
                        "owned_sketches": built.owned_sketches,
                        "owned_features": built.owned_features,
                        "body_group": body_group,
        "timeline_group": timeline_group,
                        "body": actual_body,
                        "jacket_body": built.jacket_body,
                        "start_core_bodies": built.start_core_bodies,
                        "end_core_bodies": built.end_core_bodies,
                        "terminal_bodies": built.terminal_bodies,
                        "clamps": clamps_created,
                        "all_bodies": built.all_bodies,
                        "sizing_mode": p.sizing_mode,
                        "display_name": p.custom_name.trim(),
                        "start_conn_gender": p.start_conn_gender,
                        "end_conn_gender": p.end_conn_gender,
                        "twin_polarized_no_jacket": p.twin_polarized_no_jacket,
                        "twin_polarized_built": built.jacket_body.is_none() && built.all_bodies.iter().any(|b| b.ends_with("_Pos_Red")),
                        "jacket_color": p.jacket_color,
                        "start_term_angle_deg": p.start_term_angle_deg,
                        "end_term_angle_deg": p.end_term_angle_deg,
                        "mil_start_part": crate::specs::format_military_part_code(&p.terminal_finish, &p.start_conn_gender, bundle_od, p.wire_count),
                        "mil_end_part": crate::specs::format_military_part_code(resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish), &p.end_conn_gender, bundle_od, p.wire_count),
                        "wire_spec": p.wire_spec,
                        "custom_wire_spec_id": p.custom_wire_spec_id.trim(),
                        "wire_count": p.wire_count,
                        "custom_od_mm": p.custom_od_mm,
                        "bundle_od_mm": bundle_od,
                        "single_core_od_mm": single_core_od,
                        "harness_style": p.harness_style,
                        "tube_wall_mm": p.tube_wall_mm,
                        "routing_duty": "fixed",
                        "bend_factor": p.bend_factor,
                        "add_clamps": p.add_clamps,
                        "clamp_mode": p.clamp_mode,
                        "clamp_width_mm": p.clamp_width_mm,
                        "clamp_thickness_mm": p.clamp_thickness_mm,
                        "strip_jacket": p.strip_jacket,
                        "auto_strip_length": p.auto_strip_length,
                        "strip_start_mm": eff_strip_s,
                        "strip_end_mm": eff_strip_e,
                        "jacket_wall_mm": p.jacket_wall_mm,
                        "strip_spread_mm": p.strip_spread_mm,
                        "assign_colors": p.assign_colors,
                        "terminal_finish": p.terminal_finish,
                        "terminal_end_finish": p.terminal_end_finish,
                        "ring_bolt_size": p.ring_bolt_size,
                        "terminal_orient": p.terminal_orient,
                        "terminal_anchor": p.terminal_anchor,
                        "terminal_length_mm": p.terminal_length_mm,
                        "hide_helper_sketches": p.hide_helper_sketches,
                        "group_bodies": p.group_bodies,
                        "group_timeline": p.group_timeline,
                        "mid_bulge_mode": "keep",
                        "sag_dir_mode": "nz",
                        "end_slack_mm": p.end_slack_mm,
                        "measured_length_mm": measured_len,
                        "estimated_cut_length_mm": cut_len,
                        "overall_status": "PASS"
                    }),
                    in_preview,
                );
            }

            log_msg(
                Level::Info,
                &format!(
                    "[Harness] 완료(바디 모서리, {hid}): {actual_body} | 외피OD={bundle_od:.2}mm, 심선={}×Ø{single_core_od:.2}mm | 탈피={:.1}/{:.1}mm | 측정={measured_len:.1}mm({measured_ok}/{}구간) | 예상 절단={cut_len:.1}mm | 칼라 {}개",
                    p.wire_count,
                    if do_strip { eff_strip_s } else { 0.0 },
                    if do_strip { eff_strip_e } else { 0.0 },
                    edge_points.len(),
                    clamps_created.len()
                ),
            );

            Ok(json!({
                "status": "ok",
                "mode": "body_edge_route",
                "harness_id": hid,
                "source_body": body,
                "body": actual_body,
                "jacket_body": built.jacket_body,
                "start_core_bodies": built.start_core_bodies,
                "end_core_bodies": built.end_core_bodies,
                "terminal_bodies": built.terminal_bodies,
                "clamps": built.clamps,
                "all_bodies": built.all_bodies,
                "bundle_od_mm": bundle_od,
                "single_core_od_mm": single_core_od,
                "min_bend_r_mm": min_bend_r,
                "clamped_corners": built.clamped_corners,
                "measured_length_mm": measured_len,
                "estimated_cut_length_mm": cut_len,
                "hollowed": hollowed,
                "clamps": clamps_created
            })
            .to_string())
        }
        RoutePathInput::Sketch {
            sketch: path_sketch,
            curves: raw_curves,
        } => {
            let sk_data = ctx.get_sketch_data(&path_sketch);
            let curve_info: HashMap<String, SketchCurveInfo> = sk_data
                .as_ref()
                .and_then(|d| {
                    d.raw_inspect
                        .as_ref()
                        .map(|raw| collect_sketch_curve_map(raw, d.plane.as_ref()))
                })
                .unwrap_or_default();

            let mut measured_len = 0.0;
            let mut measured_ok = 0usize;
            let mut curve_lengths: HashMap<String, f64> = HashMap::new();

            for (idx, item) in p.path_selection.iter().enumerate() {
                let fallback_id = extract_item_curve_id(item);
                let meas_len = run_cmd("inspect.measure", json!({ "items": [item] }))
                    .ok()
                    .and_then(|res| extract_length_mm(&res));

                if let Some((resp_id, len)) = meas_len {
                    measured_len += len;
                    measured_ok += 1;
                    if let Some(cid) = resp_id.or(fallback_id) {
                        curve_lengths.insert(cid, len);
                    }
                } else if let Some(cid) = fallback_id {
                    if let Some(approx) = curve_info.get(&cid).and_then(|ci| ci.approx_length) {
                        measured_len += approx;
                        measured_ok += 1;
                        curve_lengths.insert(cid, approx);
                    } else {
                        log_msg(
                            Level::Warn,
                            &format!("[Harness] 길이 측정 건너뜀(#{idx}, {cid})"),
                        );
                    }
                }
            }

            let cut_len = measured_len + 2.0 * p.end_slack_mm.max(0.0);

            // 원본 선택 곡선의 순서대로 3D 정점/원호 체인 추출 (기필렛 원호 정밀 보존)
            let all_straight = !raw_curves.is_empty()
                && raw_curves
                    .iter()
                    .all(|cid| curve_info.get(cid).map(|ci| ci.is_straight_line).unwrap_or(false));
            let ordered_poly = chain_sketch_curves_with_arcs(&raw_curves, &curve_info);

            let sk_label = value_to_label(&path_sketch);
            let run_id = next_harness_run_id();
            let req_body = format!("Harness_R{run_id}_{tag}_Sk{sk_label}");
            let hid = format!("H_R{run_id}");
            let route_disp = if p.custom_name.trim().is_empty() { hid.clone() } else { p.custom_name.trim().to_string() };
            let _comp_scope = ComponentScope::enter(p.own_component, &format!("{route_disp} · {tag}"), in_preview);
            let _route_state_guard = ActiveBuildStateGuard::enter(
                &p.start_conn_gender,
                &p.end_conn_gender,
                p.start_term_angle_deg,
                p.end_term_angle_deg,
                p.twin_polarized_no_jacket && !has_military_route,
            );
            let term_opts = TerminalOptions {
                start_finish: &p.terminal_finish,
                end_finish: &p.terminal_end_finish,
                length_mm: p.terminal_length_mm,
                area_sq,
                bolt_size: &p.ring_bolt_size,
                orient: &p.terminal_orient,
                anchor: &p.terminal_anchor,
                start_face_normal: None,
                end_face_normal: None,
                start_exit_dir: None,
                end_exit_dir: None,
                multi_core_mode: "per_core",
                start_core_finishes: &[],
                end_core_finishes: &[],
                start_core_targets: &[],
                end_core_targets: &[],
                straight_margin_mm: None,
            };

            let built = if do_strip && ordered_poly.len() >= 2 {
                build_stripped_from_points(
                    &ordered_poly,
                    all_straight,
                    p.auto_bend_radius,
                    min_bend_r,
                    p.auto_clamp_radius,
                    run_id,
                    &tag,
                    bundle_od,
                    single_core_od,
                    p.wire_count,
                    &p.harness_style,
                    p.tube_wall_mm,
                    eff_strip_s,
                    eff_strip_e,
                    p.strip_spread_mm,
                    p.assign_colors,
                    term_opts,
                    p.add_marker_sleeves,
                    p.add_clamps,
                    &p.clamp_mode,
                    p.clamp_width_mm,
                    p.clamp_thickness_mm,
                )?
            } else {
                let (curves, clamped_corners) = if p.auto_bend_radius && raw_curves.len() >= 2 {
                    apply_bend_fillets(
                        &path_sketch,
                        &raw_curves,
                        min_bend_r,
                        p.auto_clamp_radius,
                        &curve_lengths,
                        &curve_info,
                    )
                } else {
                    (raw_curves.clone(), 0)
                };

                let mut b = build_nonstripped_cable_with_terminals(
                    Some(PipePath::Sketch {
                        sketch: &path_sketch,
                        curves: &curves,
                    }),
                    &ordered_poly,
                    all_straight,
                    p.auto_bend_radius,
                    min_bend_r,
                    p.auto_clamp_radius,
                    &req_body,
                    run_id,
                    &tag,
                    bundle_od,
                    single_core_od,
                    &p.harness_style,
                    p.tube_wall_mm,
                    p.add_clamps,
                    &p.clamp_mode,
                    p.clamp_width_mm,
                    p.clamp_thickness_mm,
                    p.strip_jacket,
                    p.assign_colors,
                    ordered_poly.len() >= 2,
                    term_opts,
                )?;
                if b.clamped_corners == 0 {
                    b.clamped_corners = clamped_corners;
                }
                b
            };

            let mut sketches_to_hide: Vec<Value> = Vec::new();
            if p.hide_helper_sketches {
                for sk in &built.owned_sketches {
                    push_unique_val(&mut sketches_to_hide, sk);
                }
            }
            if p.hide_source_sketch {
                push_unique_val(&mut sketches_to_hide, &path_sketch);
            }
            if !sketches_to_hide.is_empty() {
                hide_sketches_in_browser(&sketches_to_hide);
            }

            let actual_body = built.primary_body.clone();
            let hollowed = built.hollowed;
            let clamps_created = built.clamps.clone();
            let clamped_corners = built.clamped_corners;
            let body_group = if p.group_bodies {
                group_harness_bodies(&format!("{hid} · {tag}"), &built.all_bodies, in_preview)
            } else {
                None
            };
            let timeline_group = if p.group_timeline {
                group_harness_timeline(&format!("{hid} · {tag}"), &built.owned_features, in_preview)
            } else {
                None
            };

            if ordered_poly.len() >= 2 {
                save_harness_record_inner(
                    &hid,
                    json!({
                        "harness_id": hid,
                        "route_kind": if all_straight { "polyline_fillet" } else { "sketch_route" },
                        "corner_fillet": if all_straight {
                            corner_fillet_info(
                                if p.auto_bend_radius { "auto" } else { "none" },
                                min_bend_r,
                                p.auto_clamp_radius,
                            )
                        } else {
                            Value::Null
                        },
                        "cable_points": if all_straight {
                            json!(built.cable_curve_pts.as_ref().unwrap_or(&ordered_poly))
                        } else {
                            Value::Null
                        },
                        "cable_route_kind": if all_straight { json!("polyline_fillet") } else { Value::Null },
                        "owns_primary_sketch": false,
                        "base_waypoints": ordered_poly,
                        "spline_points": ordered_poly,
                        "sketch": path_sketch,
                        "jacket_sketch": built.jacket_sketch,
                        "cores_sketch": built.cores_sketch,
                        "owned_sketches": built.owned_sketches,
                        "owned_features": built.owned_features,
                        "body_group": body_group,
        "timeline_group": timeline_group,
                        "body": actual_body,
                        "jacket_body": built.jacket_body,
                        "start_core_bodies": built.start_core_bodies,
                        "end_core_bodies": built.end_core_bodies,
                        "terminal_bodies": built.terminal_bodies,
                        "clamps": clamps_created,
                        "all_bodies": built.all_bodies,
                        "sizing_mode": p.sizing_mode,
                        "display_name": p.custom_name.trim(),
                        "start_conn_gender": p.start_conn_gender,
                        "end_conn_gender": p.end_conn_gender,
                        "twin_polarized_no_jacket": p.twin_polarized_no_jacket,
                        "twin_polarized_built": built.jacket_body.is_none() && built.all_bodies.iter().any(|b| b.ends_with("_Pos_Red")),
                        "jacket_color": p.jacket_color,
                        "start_term_angle_deg": p.start_term_angle_deg,
                        "end_term_angle_deg": p.end_term_angle_deg,
                        "mil_start_part": crate::specs::format_military_part_code(&p.terminal_finish, &p.start_conn_gender, bundle_od, p.wire_count),
                        "mil_end_part": crate::specs::format_military_part_code(resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish), &p.end_conn_gender, bundle_od, p.wire_count),
                        "wire_spec": p.wire_spec,
                        "custom_wire_spec_id": p.custom_wire_spec_id.trim(),
                        "wire_count": p.wire_count,
                        "custom_od_mm": p.custom_od_mm,
                        "bundle_od_mm": bundle_od,
                        "single_core_od_mm": single_core_od,
                        "harness_style": p.harness_style,
                        "tube_wall_mm": p.tube_wall_mm,
                        "routing_duty": "fixed",
                        "bend_factor": p.bend_factor,
                        "add_clamps": p.add_clamps,
                        "clamp_mode": p.clamp_mode,
                        "clamp_width_mm": p.clamp_width_mm,
                        "clamp_thickness_mm": p.clamp_thickness_mm,
                        "strip_jacket": p.strip_jacket,
                        "auto_strip_length": p.auto_strip_length,
                        "strip_start_mm": eff_strip_s,
                        "strip_end_mm": eff_strip_e,
                        "jacket_wall_mm": p.jacket_wall_mm,
                        "strip_spread_mm": p.strip_spread_mm,
                        "assign_colors": p.assign_colors,
                        "terminal_finish": p.terminal_finish,
                        "terminal_end_finish": p.terminal_end_finish,
                        "ring_bolt_size": p.ring_bolt_size,
                        "terminal_orient": p.terminal_orient,
                        "terminal_anchor": p.terminal_anchor,
                        "terminal_length_mm": p.terminal_length_mm,
                        "hide_helper_sketches": p.hide_helper_sketches,
                        "group_bodies": p.group_bodies,
                        "group_timeline": p.group_timeline,
                        "mid_bulge_mode": "keep",
                        "sag_dir_mode": "nz",
                        "end_slack_mm": p.end_slack_mm,
                        "measured_length_mm": measured_len,
                        "estimated_cut_length_mm": cut_len,
                        "overall_status": "PASS"
                    }),
                    in_preview,
                );
            }

            log_msg(
                Level::Info,
                &format!(
                    "[Harness] 완료({hid}): {actual_body} | 외피OD={bundle_od:.2}mm, 심선={}×Ø{single_core_od:.2}mm | 탈피={:.1}/{:.1}mm(시작 {}심, 끝 {}심) | 권장 R_min={min_bend_r:.1}mm (축소/생략 {clamped_corners}곳) | 측정={measured_len:.1}mm({measured_ok}/{}구간) | 예상 절단={cut_len:.1}mm | 칼라 {}개",
                    p.wire_count,
                    if do_strip { eff_strip_s } else { 0.0 },
                    if do_strip { eff_strip_e } else { 0.0 },
                    built.start_core_bodies.len(),
                    built.end_core_bodies.len(),
                    raw_curves.len(),
                    clamps_created.len()
                ),
            );

            Ok(json!({
                "status": "ok",
                "mode": "sketch_route",
                "harness_id": hid,
                "body": actual_body,
                "jacket_body": built.jacket_body,
                "start_core_bodies": built.start_core_bodies,
                "end_core_bodies": built.end_core_bodies,
                "terminal_bodies": built.terminal_bodies,
                "clamps": built.clamps,
                "all_bodies": built.all_bodies,
                "bundle_od_mm": bundle_od,
                "single_core_od_mm": single_core_od,
                "min_bend_r_mm": min_bend_r,
                "clamped_corners": clamped_corners,
                "measured_length_mm": measured_len,
                "estimated_cut_length_mm": cut_len,
                "hollowed": hollowed,
                "clamps": clamps_created
            })
            .to_string())
        }
    }
}

// ============================================================================
// 엔트리 3: 점·꼭짓점 연결 3D 선 생성 (connect-points)
// ============================================================================

fn parse_extra_coords(text: &str) -> Result<Vec<[f64; 3]>, String> {
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return Ok(Vec::new());
    }
    let normalized = trimmed
        .replace("],[", ";")
        .replace("], [", ";")
        .replace("]\n[", ";")
        .replace('[', " ")
        .replace(']', " ");
    let mut out: Vec<[f64; 3]> = Vec::new();
    for (idx, chunk) in normalized.split(|c| c == ';' || c == '\n' || c == '\r').enumerate() {
        let s = chunk.trim();
        if s.is_empty() {
            continue;
        }
        let nums: Vec<&str> = s
            .split(|c: char| c == ',' || c.is_whitespace())
            .filter(|t| !t.is_empty())
            .collect();
        if nums.len() != 3 {
            return Err(format!(
                "{}번째 직접 좌표(`{s}`)에 X, Y, Z 숫자 3개가 필요합니다 (예: 0,0,0; 50,0,20).",
                idx + 1
            ));
        }
        let x = nums[0]
            .parse::<f64>()
            .map_err(|_| format!("{}번째 좌표 X 숫자 오류: `{}`", idx + 1, nums[0]))?;
        let y = nums[1]
            .parse::<f64>()
            .map_err(|_| format!("{}번째 좌표 Y 숫자 오류: `{}`", idx + 1, nums[1]))?;
        let z = nums[2]
            .parse::<f64>()
            .map_err(|_| format!("{}번째 좌표 Z 숫자 오류: `{}`", idx + 1, nums[2]))?;
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(format!("{}번째 좌표에 유효하지 않은 숫자가 있습니다.", idx + 1));
        }
        out.push([x, y, z]);
    }
    Ok(out)
}

fn order_waypoint_candidates(
    candidates: Vec<([f64; 3], String)>,
    use_nearest_chain: bool,
) -> (Vec<[f64; 3]>, Vec<String>) {
    if !use_nearest_chain || candidates.len() <= 2 {
        let mut pts: Vec<[f64; 3]> = Vec::with_capacity(candidates.len());
        let mut labels: Vec<String> = Vec::with_capacity(candidates.len());
        for (pt, lbl) in candidates {
            let dup = pts.last().map(|&prev| dist3(prev, pt) < 0.5).unwrap_or(false);
            if dup {
                log_msg(
                    Level::Warn,
                    &format!("[Harness-Line] {lbl} 생략: 직전 지점과 0.5mm 미만 중복입니다."),
                );
            } else {
                pts.push(pt);
                labels.push(lbl);
            }
        }
        return (pts, labels);
    }

    let n = candidates.len();
    let mut visited = vec![false; n];
    let mut pts: Vec<[f64; 3]> = Vec::with_capacity(n);
    let mut labels: Vec<String> = Vec::with_capacity(n);

    visited[0] = true;
    pts.push(candidates[0].0);
    labels.push(candidates[0].1.clone());

    for _ in 1..n {
        let cur = *pts.last().unwrap();
        let mut best_idx: Option<usize> = None;
        let mut best_d = f64::INFINITY;
        for j in 0..n {
            if visited[j] {
                continue;
            }
            let d = dist3(cur, candidates[j].0);
            if d < best_d {
                best_d = d;
                best_idx = Some(j);
            }
        }
        if let Some(j) = best_idx {
            visited[j] = true;
            if best_d < 0.5 {
                log_msg(
                    Level::Warn,
                    &format!(
                        "[Harness-Line] {} 생략: 가까운 직전 지점과 0.5mm 미만 중복입니다.",
                        candidates[j].1
                    ),
                );
            } else {
                pts.push(candidates[j].0);
                labels.push(candidates[j].1.clone());
            }
        }
    }

    (pts, labels)
}

fn collect_waypoints_from_list(
    items: &[Value],
    tag_prefix: &str,
    face_pick_mode: &str,
    edge_snap_mode: &str,
    ctx: &mut ResolveContext,
) -> Vec<([f64; 3], String)> {
    let mut out: Vec<([f64; 3], String)> = Vec::with_capacity(items.len());
    for (idx, item) in items.iter().enumerate() {
        match resolve_waypoint(item, idx, face_pick_mode, edge_snap_mode, ctx) {
            Some(wp) => {
                let kind_suffix = wp
                    .label
                    .split_once('(')
                    .map(|(_, rest)| format!("({rest}"))
                    .unwrap_or_default();
                let lbl = format!("{tag_prefix}{}{kind_suffix}", idx + 1);
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Line] {lbl}: ({:.2}, {:.2}, {:.2})",
                        wp.point[0], wp.point[1], wp.point[2]
                    ),
                );
                out.push((wp.point, lbl));
            }
            None => {
                log_msg(
                    Level::Warn,
                    &format!(
                        "[Harness-Line] {tag_prefix}{} 선택 항목에서 3D 좌표를 추출할 수 없어 건너뜁니다: {item}",
                        idx + 1
                    ),
                );
            }
        }
    }
    out
}

fn connect_points_line(p: &ConnectPointsParams) -> Result<String, PluginError> {
    let in_preview = is_preview_mode();
    let is_points_only = p.line_mode == "points_only";
    let want_point3d = p.create_point3d || is_points_only;
    let mut ctx = ResolveContext::default();

    let mode = p.pick_source_mode.as_str();
    let use_points = mode == "points_and_edges" || mode == "sketch_points_only";
    let use_edges = mode == "points_and_edges" || mode == "edges_only";
    let use_mixed = mode == "mixed_single";

    let sk_pts = if use_points && !p.points_selection.is_empty() {
        collect_waypoints_from_list(
            &p.points_selection,
            "P",
            &p.face_pick_mode,
            &p.edge_snap_mode,
            &mut ctx,
        )
    } else {
        Vec::new()
    };

    let ed_pts = if use_edges && !p.edges_selection.is_empty() {
        collect_waypoints_from_list(
            &p.edges_selection,
            "E",
            &p.face_pick_mode,
            &p.edge_snap_mode,
            &mut ctx,
        )
    } else {
        Vec::new()
    };

    let mx_pts = if use_mixed && !p.mixed_selection.is_empty() {
        collect_waypoints_from_list(
            &p.mixed_selection,
            "M",
            &p.face_pick_mode,
            &p.edge_snap_mode,
            &mut ctx,
        )
    } else {
        Vec::new()
    };

    let sk_count = sk_pts.len();
    let ed_count = ed_pts.len();
    let mx_count = mx_pts.len();

    let mut combined: Vec<([f64; 3], String)> = Vec::new();
    let use_nearest_chain = mode == "points_and_edges" && p.combine_order == "nearest_chain";

    if use_mixed {
        combined.extend(mx_pts);
    } else if mode == "points_and_edges" && p.combine_order == "edges_then_points" {
        combined.extend(ed_pts);
        combined.extend(sk_pts);
    } else {
        combined.extend(sk_pts);
        combined.extend(ed_pts);
    }

    let extra_pts = parse_extra_coords(&p.extra_coords)
        .map_err(|msg| invalid_input("extra_coords", msg))?;
    let extra_count = extra_pts.len();
    for (ei, ep) in extra_pts.into_iter().enumerate() {
        let lbl = format!("C{}(좌표)", ei + 1);
        log_msg(
            Level::Info,
            &format!("[Harness-Line] {lbl}: ({:.2}, {:.2}, {:.2})", ep[0], ep[1], ep[2]),
        );
        combined.push((ep, lbl));
    }

    let (pts, labels) = order_waypoint_candidates(combined, use_nearest_chain);
    let allow_single = is_points_only || (in_preview && p.preview_markers);

    if pts.is_empty() || (pts.len() < 2 && !allow_single) {
        let err_field = match mode {
            "edges_only" => "edges_selection",
            "mixed_single" => "mixed_selection",
            _ => "points_selection",
        };
        return Err(invalid_input(
            err_field,
            "서로 0.5mm 이상 떨어진 지점을 2개 이상 선택(꼭짓점·스케치 점·모서리 조합 가능)하거나 직접 좌표를 입력해 주세요.",
        ));
    }

    // 1) 고유 3D 스케치 생성 (단, 1점 Preview 전용·create_point3d=false일 때는 불필요한 빈 스케치 생략)
    let run_id = next_harness_run_id();
    let is_single_preview_only = pts.len() == 1 && !is_points_only;
    let need_sketch = !is_single_preview_only || want_point3d;
    let sk_name = if is_points_only {
        format!("Points3D_R{run_id}")
    } else {
        format!("Line3D_R{run_id}")
    };

    let close_it = !is_points_only && p.closed_loop && pts.len() >= 3 && dist3(pts[pts.len() - 1], pts[0]) >= 0.5;
    if !is_points_only && p.closed_loop && pts.len() < 3 && pts.len() >= 2 {
        log_msg(
            Level::Warn,
            "[Harness-Line] 닫힌 선은 3점 이상일 때만 적용됩니다 (현재 2점 직선 연결).",
        );
    }

    let mut path_sketch: Value = Value::Null;
    let mut curves: Vec<String> = Vec::new();
    let mut created_points: Vec<String> = Vec::new();
    let mut total_len = 0.0_f64;

    if need_sketch {
        let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));

        let draw_result = (|| -> Result<(Vec<String>, Vec<String>, f64), PluginError> {
            let mut local_curves = Vec::new();
            let mut local_len = 0.0_f64;
            if !is_points_only && pts.len() >= 2 {
                let mut draw_pts = pts.clone();
                if close_it {
                    draw_pts.push(pts[0]);
                }
                let pts_json: Vec<Value> = draw_pts
                    .iter()
                    .map(|pt| json!([pt[0], pt[1], pt[2]]))
                    .collect();

                if p.line_mode == "polyline_3d" {
                    let seg_res = run_cmd("sketch.line3d", json!({ "points": pts_json }))?;
                    local_curves = extract_created_curves_3d(&seg_res);
                    local_len = draw_pts.windows(2).map(|w| dist3(w[0], w[1])).sum();
                } else {
                    let use_control = p.line_mode == "spline_control" && draw_pts.len() >= 3;
                    if p.line_mode == "spline_control" && !use_control {
                        log_msg(
                            Level::Info,
                            "[Harness-Line] 제어점 스플라인은 3점 이상 필요하므로 2점 통과 스플라인(sketch.spline3d)으로 생성합니다.",
                        );
                    }
                    let spline_cmd = if use_control {
                        "sketch.spline3d.control_point"
                    } else {
                        "sketch.spline3d"
                    };
                    let sp_res = run_cmd(spline_cmd, json!({ "points": pts_json }))?;
                    local_curves = extract_created_curves_3d(&sp_res);
                    local_len = estimate_spline3d_length(&draw_pts);
                }
            }
            let local_pts = if want_point3d {
                emit_sketch_points3d(&pts, "Harness-Line")?
            } else {
                Vec::new()
            };
            Ok((local_curves, local_pts, local_len))
        })();

        let fin_res = run_cmd("sketch.finish", json!({}));
        let (lc, lp, ll) = draw_result?;
        let fin_val = fin_res?;
        if sk_ref.is_string() {
            if let Some(fin_id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                sk_ref = fin_id;
            }
        }
        path_sketch = sk_ref;
        curves = lc;
        created_points = lp;
        total_len = ll;
    }

    let marker_bodies = if in_preview && p.preview_markers {
        spawn_preview_markers(&pts, p.marker_radius_mm, run_id, "WH_PreviewPt")?
    } else {
        Vec::new()
    };

    if is_single_preview_only {
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Line] 미리보기: 1번 지점 마커 표시 ({}) — 2번째 지점을 선택하면 선이 연결됩니다.",
                labels.join(", ")
            ),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "preview_single_point",
            "preview": true,
            "line_mode": p.line_mode,
            "sketch": path_sketch,
            "created_points": created_points,
            "marker_bodies": marker_bodies,
            "point_count": pts.len()
        })
        .to_string());
    }

    let mut actual_body: Option<String> = None;
    let mut all_bodies: Vec<String> = Vec::new();
    let mut start_core_bodies: Vec<String> = Vec::new();
    let mut end_core_bodies: Vec<String> = Vec::new();
    let mut hollowed = false;
    let mut saved_hid: Option<String> = None;
    if p.create_pipe && !is_points_only {
        if curves.is_empty() {
            return Err(PluginError::CommandFailed(CommandFailure {
                command: "sketch.line3d".to_string(),
                reason: "생성된 3D 곡선 ID를 찾을 수 없어 케이블을 생성할 수 없습니다.".to_string(),
            }));
        }
        let spec_key = if p.custom_wire_spec_id.trim().is_empty() { p.wire_spec.as_str() } else { p.custom_wire_spec_id.trim() };
        let (tag, bundle_od, single_core_od) = resolve_strip_specs(
            &p.sizing_mode,
            spec_key,
            p.wire_count,
            p.custom_od_mm,
            p.strip_jacket,
            p.jacket_wall_mm,
        )?;
        let is_poly = p.line_mode == "polyline_3d";
        let area_sq = estimate_area_sq(spec_key, single_core_od);
        let (eff_strip_s, eff_strip_e) = resolve_eff_strip_lens(
            p.strip_jacket && !close_it,
            p.auto_strip_length,
            p.strip_start_mm,
            p.strip_end_mm,
            area_sq,
            single_core_od,
            &p.terminal_finish,
            &p.terminal_end_finish,
            &p.ring_bolt_size,
        );
        let do_strip = p.strip_jacket && !close_it && (eff_strip_s > 0.2 || eff_strip_e > 0.2);
        let sk_label = value_to_label(&path_sketch);
        let req_body = format!("Harness_R{run_id}_{tag}_Sk{sk_label}");
        let hid = format!("H_R{run_id}");
        let term_opts = TerminalOptions {
            start_finish: &p.terminal_finish,
            end_finish: &p.terminal_end_finish,
            length_mm: p.terminal_length_mm,
            area_sq,
            bolt_size: &p.ring_bolt_size,
            orient: &p.terminal_orient,
            anchor: &p.terminal_anchor,
            start_face_normal: None,
            end_face_normal: None,
            start_exit_dir: None,
            end_exit_dir: None,
            multi_core_mode: "per_core",
            start_core_finishes: &[],
            end_core_finishes: &[],
            start_core_targets: &[],
            end_core_targets: &[],
            straight_margin_mm: None,
        };

        let mut built = if do_strip {
            build_stripped_from_points(
                &pts,
                is_poly,
                is_poly,
                bundle_od * 4.0,
                true,
                run_id,
                &tag,
                bundle_od,
                single_core_od,
                p.wire_count,
                &p.harness_style,
                p.tube_wall_mm,
                eff_strip_s,
                eff_strip_e,
                p.strip_spread_mm,
                p.assign_colors,
                term_opts,
                p.add_marker_sleeves,
                false,
                "ends",
                8.0,
                2.5,
            )?
        } else {
            if is_poly && pts.len() >= 3 {
                log_msg(
                    Level::Warn,
                    "[Harness-Line] 다중 직선 폴리라인의 급격한 코너는 SMLib solid.pipe가 실패할 수 있습니다. 실패 시 선만 만든 뒤 '하네스 라우팅'으로 필렛·생성하세요.",
                );
            }
            build_nonstripped_cable_with_terminals(
                Some(PipePath::Sketch {
                    sketch: &path_sketch,
                    curves: &curves,
                }),
                &pts,
                is_poly,
                is_poly,
                bundle_od * 4.0,
                true,
                &req_body,
                run_id,
                &tag,
                bundle_od,
                single_core_od,
                &p.harness_style,
                p.tube_wall_mm,
                false,
                "ends",
                8.0,
                2.5,
                p.strip_jacket,
                p.assign_colors,
                !close_it,
                term_opts,
            )?
        };

        if let Some(sk_id) = path_sketch.as_u64() {
            push_unique_u64(&mut built.owned_features, sk_id);
        }
        push_unique_val(&mut built.owned_sketches, &path_sketch);
        if p.hide_helper_sketches {
            hide_sketches_in_browser(&built.owned_sketches);
        }

        actual_body = Some(built.primary_body.clone());
        all_bodies = built.all_bodies.clone();
        start_core_bodies = built.start_core_bodies.clone();
        end_core_bodies = built.end_core_bodies.clone();
        hollowed = built.hollowed;
        saved_hid = Some(hid.clone());
        let body_group = if p.group_bodies {
            group_harness_bodies(&format!("{hid} · {tag}"), &built.all_bodies, in_preview)
        } else {
            None
        };
        let timeline_group = if p.group_timeline {
            group_harness_timeline(&format!("{hid} · {tag}"), &built.owned_features, in_preview)
        } else {
            None
        };

        save_harness_record_inner(
            &hid,
            json!({
                "harness_id": hid,
                "route_kind": if is_poly { "polyline_fillet" } else { "auto_spline_3d" },
                "corner_fillet": if is_poly {
                    corner_fillet_info(
                        if built.jacket_sketch.is_some() { "auto" } else { "none" },
                        bundle_od * 4.0,
                        true,
                    )
                } else {
                    Value::Null
                },
                "owns_primary_sketch": true,
                "base_waypoints": pts,
                "spline_points": pts,
                "sketch": path_sketch,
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
                "clamps": built.clamps,
                "all_bodies": built.all_bodies,
                "sizing_mode": p.sizing_mode,
                "wire_spec": p.wire_spec,
                "custom_wire_spec_id": p.custom_wire_spec_id.trim(),
                "wire_count": p.wire_count,
                "custom_od_mm": p.custom_od_mm,
                "bundle_od_mm": bundle_od,
                "single_core_od_mm": single_core_od,
                "harness_style": p.harness_style,
                "tube_wall_mm": p.tube_wall_mm,
                "routing_duty": "fixed",
                "bend_factor": 4.0,
                "strip_jacket": p.strip_jacket,
                "auto_strip_length": p.auto_strip_length,
                "strip_start_mm": eff_strip_s,
                "strip_end_mm": eff_strip_e,
                "jacket_wall_mm": p.jacket_wall_mm,
                "strip_spread_mm": p.strip_spread_mm,
                "assign_colors": p.assign_colors,
                "terminal_finish": p.terminal_finish,
                "terminal_end_finish": p.terminal_end_finish,
                "ring_bolt_size": p.ring_bolt_size,
                "terminal_orient": p.terminal_orient,
                "terminal_anchor": p.terminal_anchor,
                "terminal_length_mm": p.terminal_length_mm,
                "hide_helper_sketches": p.hide_helper_sketches,
                "group_bodies": p.group_bodies,
                "group_timeline": p.group_timeline,
                "mid_bulge_mode": "keep",
                "sag_dir_mode": "nz",
                "end_slack_mm": 50.0,
                "measured_length_mm": total_len,
                "estimated_cut_length_mm": total_len + 100.0,
                "overall_status": "PASS"
            }),
            in_preview,
        );
    }

    let pt_summary = labels.join(" -> ");
    log_msg(
        Level::Info,
        &format!(
            "[Harness-Line] 완료: {sk_name}(ID={}) | 방식={mode}/순서={} | 점={sk_count}, 모서리={ed_count}, 혼합={mx_count}, 좌표={extra_count} | 총 {}점({pt_summary}) | 3D점={}개 | 마커={}개 | 곡선 {}개 | 총 길이={total_len:.1}mm | 닫힘={close_it} | 케이블={}",
            value_to_label(&path_sketch),
            p.combine_order,
            pts.len(),
            created_points.len(),
            marker_bodies.len(),
            curves.len(),
            actual_body.as_deref().unwrap_or("미생성")
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": "connect_points",
        "harness_id": saved_hid,
        "preview": in_preview,
        "pick_source_mode": mode,
        "combine_order": p.combine_order,
        "line_mode": p.line_mode,
        "sketch": path_sketch,
        "curves": curves,
        "created_points": created_points,
        "marker_bodies": marker_bodies,
        "sketch_point_count": sk_count,
        "edge_pick_count": ed_count,
        "mixed_pick_count": mx_count,
        "extra_coord_count": extra_count,
        "point_count": pts.len(),
        "closed_loop": close_it,
        "total_length_mm": total_len,
        "body": actual_body,
        "start_core_bodies": start_core_bodies,
        "end_core_bodies": end_core_bodies,
        "all_bodies": all_bodies,
        "hollowed": hollowed
    })
    .to_string())
}

// ============================================================================
// 엔트리 4: 경로 점 이동 (move-path-point, X·Y·Z / 절대 좌표)
// ============================================================================

#[derive(Debug, Clone)]
struct SelectedSketchPoint {
    sketch_ref: Value,
    sketch_key: String,
    point_id: String,
    world_pos: [f64; 3],
    is_3d_sketch: bool,
}

fn infer_is_3d_sketch(sk_data: Option<&CachedSketchData>) -> bool {
    let Some(data) = sk_data else {
        return true;
    };
    let Some(raw) = data.raw_inspect.as_ref() else {
        return data.plane.is_none();
    };
    if raw.get("wires").is_some() {
        return true;
    }
    if let Some(flag) = raw.get("is_3d").or_else(|| raw.get("is3d")).and_then(|v| v.as_bool()) {
        return flag;
    }
    if let Some(kind) = raw.get("kind").or_else(|| raw.get("type")).and_then(|v| v.as_str()) {
        let low = kind.to_ascii_lowercase();
        if low.contains("3d") {
            return true;
        }
        if low.contains("2d") || low.contains("planar") {
            return false;
        }
    }
    data.plane.is_none()
}

fn resolve_sketch_point_for_move(
    raw_item: &Value,
    idx: usize,
    ctx: &mut ResolveContext,
) -> Result<SelectedSketchPoint, String> {
    let sel_type = raw_item
        .get("type")
        .and_then(|t| t.as_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if sel_type == "vertex" || sel_type == "edge" || sel_type == "face" || sel_type == "body" {
        return Err(format!(
            "{}번 항목은 `{sel_type}`입니다. 바디 형상이 아닌 3D 스케치 경로 위의 점(`sketch_point`)을 선택해 주세요.",
            idx + 1
        ));
    }

    let raw_point_id = raw_item
        .get("id")
        .or_else(|| raw_item.get("point_id"))
        .or_else(|| raw_item.get("entity"))
        .or_else(|| raw_item.get("point").filter(|v| v.is_string() || v.is_number()))
        .map(value_to_label)
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| format!("{}번 선택 항목에서 스케치 점 ID를 읽을 수 없습니다: {raw_item}", idx + 1))?;

    let (prefix_sk, local_id) = split_qualified_point_id(&raw_point_id);
    let sketch_ref = raw_item
        .get("sketch")
        .or_else(|| raw_item.get("sketch_id"))
        .or_else(|| raw_item.get("sketch_name"))
        .cloned()
        .or_else(|| prefix_sk.map(|id| json!(id)))
        .ok_or_else(|| format!("{}번 선택 점(`{raw_point_id}`)의 소속 스케치 ID를 찾을 수 없습니다.", idx + 1))?;

    let sketch_key = value_to_label(&sketch_ref);
    if sketch_key.is_empty() {
        return Err(format!("{}번 선택 점(`{raw_point_id}`)의 스케치 참조가 비어 있습니다.", idx + 1));
    }

    let sk_data = ctx.get_sketch_data(&sketch_ref);
    let sk_plane = sk_data.as_ref().and_then(|d| d.plane.as_ref());
    let is_3d_sketch = infer_is_3d_sketch(sk_data.as_ref());

    let mut world_pos = if sel_type == "placed_sketch_point" {
        None
    } else {
        sk_data
            .as_ref()
            .and_then(|d| d.raw_inspect.as_ref())
            .and_then(|raw_sk| lookup_sketch_point_world_3d(raw_sk, &raw_point_id, sk_plane))
    };

    if world_pos.is_none() {
        if let Ok(res) = run_cmd("inspect.measure", json!({ "items": [raw_item] })) {
            world_pos = extract_vec3_any(
                &res,
                &["position", "point", "pos", "center", "center_mm", "origin", "vertex", "coords"],
                0,
            )
            .or_else(|| extract_bbox_midpoint(&res));
        }
    }
    if world_pos.is_none() {
        world_pos = raw_item
            .get("point")
            .or_else(|| raw_item.get("position"))
            .and_then(parse_vec3);
    }

    let world_pos = world_pos.ok_or_else(|| {
        format!(
            "{}번 선택 점(스케치 {sketch_key}, `{local_id}`)의 현재 3D 좌표를 확인할 수 없습니다.",
            idx + 1
        )
    })?;

    Ok(SelectedSketchPoint {
        sketch_ref,
        sketch_key,
        point_id: local_id.to_string(),
        world_pos,
        is_3d_sketch,
    })
}

fn compute_moved_target(old_pos: [f64; 3], p: &MovePathPointParams) -> Result<[f64; 3], PluginError> {
    let check_num = |val: f64, field: &str| -> Result<f64, PluginError> {
        if val.is_finite() {
            Ok(val)
        } else {
            Err(invalid_input(field, "유효한 숫자를 입력해 주세요."))
        }
    };

    let target = if p.move_mode == "absolute" {
        match p.axis_mode.as_str() {
            "x" => [check_num(p.target_x_mm, "target_x_mm")?, old_pos[1], old_pos[2]],
            "y" => [old_pos[0], check_num(p.target_y_mm, "target_y_mm")?, old_pos[2]],
            "z" => [old_pos[0], old_pos[1], check_num(p.target_z_mm, "target_z_mm")?],
            "xyz" => [
                check_num(p.target_x_mm, "target_x_mm")?,
                check_num(p.target_y_mm, "target_y_mm")?,
                check_num(p.target_z_mm, "target_z_mm")?,
            ],
            other => return Err(invalid_input("axis_mode", format!("지원하지 않는 이동 축 모드: {other}"))),
        }
    } else {
        match p.axis_mode.as_str() {
            "x" => [old_pos[0] + check_num(p.move_distance_mm, "move_distance_mm")?, old_pos[1], old_pos[2]],
            "y" => [old_pos[0], old_pos[1] + check_num(p.move_distance_mm, "move_distance_mm")?, old_pos[2]],
            "z" => [old_pos[0], old_pos[1], old_pos[2] + check_num(p.move_distance_mm, "move_distance_mm")?],
            "xyz" => [
                old_pos[0] + check_num(p.dx_mm, "dx_mm")?,
                old_pos[1] + check_num(p.dy_mm, "dy_mm")?,
                old_pos[2] + check_num(p.dz_mm, "dz_mm")?,
            ],
            other => return Err(invalid_input("axis_mode", format!("지원하지 않는 이동 축 모드: {other}"))),
        }
    };

    let round4 = |v: f64| (v * 10000.0).round() / 10000.0;
    Ok([round4(target[0]), round4(target[1]), round4(target[2])])
}

fn move_path_points(p: &MovePathPointParams) -> Result<String, PluginError> {
    if p.points_selection.is_empty() {
        return Err(invalid_input(
            "points_selection",
            "이동할 3D 스케치 점을 1개 이상 선택해 주세요.",
        ));
    }

    let in_preview = is_preview_mode();
    let mut ctx = ResolveContext::default();
    let mut selected: Vec<SelectedSketchPoint> = Vec::with_capacity(p.points_selection.len());
    let mut seen_ids: HashSet<(String, String)> = HashSet::new();

    for (idx, raw) in p.points_selection.iter().enumerate() {
        let pt = resolve_sketch_point_for_move(raw, idx, &mut ctx)
            .map_err(|msg| invalid_input("points_selection", msg))?;
        let key = (pt.sketch_key.clone(), pt.point_id.clone());
        if seen_ids.insert(key) {
            selected.push(pt);
        } else {
            log_msg(
                Level::Info,
                &format!("[Harness-Move] 중복 선택된 점 생략: 스케치 {} `{}`", pt.sketch_key, pt.point_id),
            );
        }
    }

    if selected.is_empty() {
        return Err(invalid_input(
            "points_selection",
            "유효한 스케치 점을 찾지 못했습니다.",
        ));
    }

    let first_sk_key = selected[0].sketch_key.clone();
    let first_sk_ref = selected[0].sketch_ref.clone();
    let all_3d = selected.iter().all(|pt| pt.is_3d_sketch);

    if selected.iter().any(|pt| pt.sketch_key != first_sk_key) {
        return Err(invalid_input(
            "points_selection",
            "서로 다른 스케치의 점이 섞여 있습니다. 같은 3D 스케치의 점만 선택해 주세요.",
        ));
    }

    if p.move_mode == "absolute" && p.axis_mode == "xyz" && selected.len() > 1 {
        return Err(invalid_input(
            "points_selection",
            "절대 XYZ 동시 지정은 점이 한 곳에 겹치는 것을 막기 위해 1개만 선택해 주세요. 여러 점의 특정 축만 정렬하려면 X/Y/Z 축 모드를 선택하거나 상대 이동을 사용하세요.",
        ));
    }

    let mut moves: Vec<(&SelectedSketchPoint, [f64; 3], [f64; 3])> = Vec::with_capacity(selected.len());
    let mut max_disp = 0.0_f64;
    for pt in &selected {
        let target = compute_moved_target(pt.world_pos, p)?;
        let delta = vec_sub(target, pt.world_pos);
        let d = vec_len(delta);
        if d > max_disp {
            max_disp = d;
        }
        moves.push((pt, target, delta));
    }

    if !all_3d {
        log_msg(
            Level::Warn,
            &format!(
                "[Harness-Move] 스케치 {first_sk_key}가 평면(2D) 스케치로 감지되었습니다. 평면 밖 축으로 이동하면 sketch.move3d가 실패하거나 평면으로 투영될 수 있습니다."
            ),
        );
    }

    let run_id = next_harness_run_id();
    let old_pts: Vec<[f64; 3]> = moves.iter().map(|(pt, _, _)| pt.world_pos).collect();
    let new_pts: Vec<[f64; 3]> = moves.iter().map(|(_, tgt, _)| *tgt).collect();

    // 이동량이 사실상 0 mm이면 스케치를 수정하지 않고, Preview 모드에서만 현재 선택 위치 마커를 표시합니다.
    if max_disp < 1e-4 {
        let marker_bodies = if in_preview && p.preview_markers {
            spawn_preview_markers(&old_pts, p.marker_radius_mm, run_id, "WH_PreviewMoveTo")?
        } else {
            Vec::new()
        };
        for (pt, _, _) in &moves {
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Move] 선택됨: 스케치 {first_sk_key} `{}` 현재=({:.2}, {:.2}, {:.2}) — 이동 거리·좌표를 입력하세요.",
                    pt.point_id, pt.world_pos[0], pt.world_pos[1], pt.world_pos[2]
                ),
            );
        }
        return Ok(json!({
            "status": "noop",
            "mode": "move_path_point",
            "preview": in_preview,
            "sketch": first_sk_ref,
            "moved_count": 0,
            "marker_bodies": marker_bodies,
            "points": moves.iter().map(|(pt, tgt, d)| json!({
                "id": pt.point_id,
                "from": pt.world_pos,
                "to": tgt,
                "delta": d
            })).collect::<Vec<Value>>()
        })
        .to_string());
    }

    // 1) 스케치 편집 진입 -> 각 점 단일 sketch.move3d 호출 -> 항상 sketch.finish 실행
    //    (거부된 호출 1회로 트랜잭션이 오염되므로 폴백 재시도 루프 없이 단일 스키마만 호출합니다.)
    run_cmd("sketch.edit", json!({ "sketch": first_sk_ref }))?;
    let move_result = (|| -> Result<usize, PluginError> {
        let mut count = 0usize;
        for (i, (pt, tgt, delta)) in moves.iter().enumerate() {
            let args = json!({
                "point": pt.point_id,
                "to": [tgt[0], tgt[1], tgt[2]]
            });
            let res = run_cmd("sketch.move3d", args)?;
            if i == 0 {
                log_msg(
                    Level::Info,
                    &format!("[Harness-Move] sketch.move3d 응답 예시: {res}"),
                );
            }
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Move] 스케치 {first_sk_key} `{}`: ({:.2}, {:.2}, {:.2}) -> ({:.2}, {:.2}, {:.2}) (Δ={:+.2}, {:+.2}, {:+.2} mm)",
                    pt.point_id,
                    pt.world_pos[0], pt.world_pos[1], pt.world_pos[2],
                    tgt[0], tgt[1], tgt[2],
                    delta[0], delta[1], delta[2]
                ),
            );
            count += 1;
        }
        Ok(count)
    })();
    let finish_res = run_cmd("sketch.finish", json!({}));
    let moved_count = move_result?;
    finish_res?;

    // 2) 미리보기 중에는 목표 위치 마커(+ 선택 시 이동 전 위치 비교 마커) 표시
    let mut marker_bodies: Vec<String> = Vec::new();
    let mut origin_marker_bodies: Vec<String> = Vec::new();
    if in_preview && p.preview_markers {
        marker_bodies = spawn_preview_markers(&new_pts, p.marker_radius_mm, run_id, "WH_PreviewMoveTo")?;
        if p.preview_origin_marker {
            let orig_r = (p.marker_radius_mm * 0.55).max(0.2);
            origin_marker_bodies = spawn_preview_markers(&old_pts, orig_r, run_id, "WH_PreviewMoveFrom")?;
        }
    }

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Move] 완료: 스케치 {first_sk_key} | 방식={}/축={} | 이동 {moved_count}점 | 마커={}개(원점 {}개)",
            p.move_mode,
            p.axis_mode,
            marker_bodies.len(),
            origin_marker_bodies.len()
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": "move_path_point",
        "preview": in_preview,
        "sketch": first_sk_ref,
        "move_mode": p.move_mode,
        "axis_mode": p.axis_mode,
        "moved_count": moved_count,
        "marker_bodies": marker_bodies,
        "origin_marker_bodies": origin_marker_bodies,
        "points": moves.iter().map(|(pt, tgt, d)| json!({
            "id": pt.point_id,
            "from": pt.world_pos,
            "to": tgt,
            "delta": d
        })).collect::<Vec<Value>>()
    })
    .to_string())
}

// ============================================================================
// 디자인 내 메타데이터 저장소 (storage@0.1) & 사후 수정/조회
// ============================================================================

pub(crate) fn load_harness_records() -> serde_json::Map<String, Value> {
    let Ok(res) = run_cmd("storage.get", json!({})) else {
        return serde_json::Map::new();
    };
    res.get("document")
        .and_then(|d| d.get("harnesses"))
        .and_then(|h| h.as_object())
        .cloned()
        .unwrap_or_default()
}

pub(crate) fn load_polarity_records() -> serde_json::Map<String, Value> {
    let Ok(res) = run_cmd("storage.get", json!({})) else {
        return serde_json::Map::new();
    };
    res.get("document")
        .and_then(|d| d.get("polarity_harnesses"))
        .and_then(|h| h.as_object())
        .cloned()
        .unwrap_or_default()
}

pub(crate) fn save_harness_record_inner(harness_id: &str, record: Value, in_preview: bool) {
    if let Err(e) = save_harness_record_checked(harness_id, record, in_preview) {
        log_msg(
            Level::Warn,
            &format!("[Harness-Storage] storage.patch 경고({harness_id}): {e:?}"),
        );
    }
}

pub(crate) fn save_harness_record_checked(
    harness_id: &str,
    record: Value,
    in_preview: bool,
) -> Result<(), PluginError> {
    if in_preview {
        return Ok(());
    }
    let mut patch = json!({ "harnesses": { (harness_id): record } });
    if let Some(c_patch) = build_builtin_connector_ports_patch(harness_id, &record) {
        patch["connectors"] = Value::Object(c_patch);
    }
    run_cmd("storage.patch", json!({ "patch": patch })).map(|_| ())
}

fn extract_harness_end_pose(record: &Value, is_start: bool) -> Option<([f64; 3], [f64; 3])> {
    let mut pts: Vec<[f64; 3]> = Vec::new();
    for key in [
        "cable_points",
        "spline_points",
        "base_waypoints",
        "raw_guide_waypoints",
        "centerline_pts",
        "waypoints",
        "points",
    ] {
        if let Some(arr) = record.get(key).and_then(|v| v.as_array()) {
            for item in arr {
                if let Some(p) = parse_vec3(item).or_else(|| item.get("point").and_then(parse_vec3)) {
                    pts.push(p);
                }
            }
            if pts.len() >= 2 {
                break;
            }
            pts.clear();
        }
    }
    if pts.len() < 2 {
        return None;
    }
    let (p_tip, p_adj) = if is_start {
        (pts[0], pts[1])
    } else {
        (pts[pts.len() - 1], pts[pts.len() - 2])
    };
    let nf_key = if is_start { "start_face_normal" } else { "end_face_normal" };
    let exit_key = if is_start { "start_exit_dir" } else { "end_exit_dir" };
    // resolve_terminal_axis 규약과 동일: face_normal / exit_dir 모두 전선 진출 방향(+nf)이므로 결합 방향 t_out = -nf
    let t_out = record
        .get(nf_key)
        .and_then(parse_vec3)
        .and_then(vec_norm)
        .map(|nf| vec_scale(nf, -1.0))
        .or_else(|| {
            record
                .get(exit_key)
                .and_then(parse_vec3)
                .and_then(vec_norm)
                .map(|ed| vec_scale(ed, -1.0))
        })
        .or_else(|| vec_norm(vec_sub(p_tip, p_adj)))
        .unwrap_or([0.0, 0.0, 1.0]);
    Some((p_tip, t_out))
}

fn collect_builtin_end_bodies(record: &Value, is_start: bool) -> Vec<String> {
    let tag = if is_start { "_S_" } else { "_E_" };
    let mut out: Vec<String> = Vec::new();
    if let Some(arr) = record.get("terminal_bodies").and_then(|v| v.as_array()) {
        for item in arr.iter().filter_map(|v| v.as_str()) {
            if item.contains(tag) && !item.starts_with("VG95234_") && !out.iter().any(|x| x == item) {
                out.push(item.to_string());
            }
        }
    }
    out
}

fn build_builtin_port_record(
    port_id: &str,
    harness_id: &str,
    is_start: bool,
    finish: &str,
    raw_gender: &str,
    term_angle_deg: f64,
    bodies: Vec<String>,
    p_tip: [f64; 3],
    t_out: [f64; 3],
    prev_mated_to: Value,
) -> Value {
    let (front_mm, _rear_mm) = crate::specs::builtin_connector_profile_mm(finish);
    let eff_gender = crate::strip_engine::effective_conn_gender(finish, raw_gender);
    let mate_xyz = vec_add(p_tip, vec_scale(t_out, front_mm));
    let port_dir = vec_scale(t_out, -1.0);
    let x_axis = crate::strip_engine::xt_wide_axis_deg(t_out, term_angle_deg);
    let primary_body = bodies
        .iter()
        .find(|b| b.contains("_Body") || b.contains("_Shell") || b.contains("_Hsg") || b.contains("_Hood"))
        .or_else(|| bodies.first())
        .cloned()
        .unwrap_or_else(|| port_id.to_string());
    json!({
        "connector_id": port_id,
        "harness_id": harness_id,
        "harness_end": if is_start { "start" } else { "end" },
        "connector_family": finish,
        "body_name": primary_body,
        "all_bodies": bodies,
        "shell_size": finish,
        "style": "harness_builtin",
        "gender": eff_gender,
        "term_angle_deg": term_angle_deg,
        "x_axis": x_axis,
        "mate_anchor": { "xyz_mm": mate_xyz, "dir_xyz": t_out },
        "cable_port": { "xyz_mm": p_tip, "dir_xyz": port_dir },
        "default_stub_mm": 20.0,
        "insert_depth_mm": crate::specs::builtin_connector_insert_depth_mm(finish),
        "mated_to": prev_mated_to
    })
}

/// 하네스 저장/수정 시 내장 커넥터(`XT30/60/90`, `M12`, `Molex`, `JST`, `D-Sub`, `Anderson`, `Superseal`, `MIL-DTL`, `Micro-D`)
/// 끝단을 `document.connectors`에 동일 `storage.patch`로 원자적 자동 등록합니다 (host_call 0회 추가!).
fn build_builtin_connector_ports_patch(
    harness_id: &str,
    record: &Value,
) -> Option<serde_json::Map<String, Value>> {
    let s_fin = record.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let e_fin_raw = record.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
    let e_fin = if e_fin_raw == "same" { s_fin } else { e_fin_raw };
    if !crate::specs::is_builtin_connector_finish(s_fin) && !crate::specs::is_builtin_connector_finish(e_fin) {
        return None;
    }
    let s_gender = record.get("start_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
    let e_gender = record.get("end_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
    let s_ang = record.get("start_term_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let e_ang = record.get("end_term_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let existing = crate::vg95234_mod::load_ports_pub();

    let mut c_patch = serde_json::Map::new();
    for (is_start, suffix, fin, raw_g, ang) in [
        (true, "S", s_fin, s_gender, s_ang),
        (false, "E", e_fin, e_gender, e_ang),
    ] {
        let port_id = format!("{harness_id}_{suffix}");
        if crate::specs::is_builtin_connector_finish(fin) {
            let bodies = collect_builtin_end_bodies(record, is_start);
            if !bodies.is_empty() {
                if let Some((p_tip, t_out)) = extract_harness_end_pose(record, is_start) {
                    let prev_mated = existing
                        .get(&port_id)
                        .and_then(|r| r.get("mated_to"))
                        .cloned()
                        .unwrap_or(Value::Null);
                    let port_rec = build_builtin_port_record(
                        &port_id, harness_id, is_start, fin, raw_g, ang, bodies, p_tip, t_out, prev_mated,
                    );
                    c_patch.insert(port_id, port_rec);
                    continue;
                }
            }
        }
        if existing.contains_key(&port_id) {
            c_patch.insert(port_id, Value::Null);
        }
    }
    if c_patch.is_empty() {
        None
    } else {
        Some(c_patch)
    }
}

/// 이전 버전(`<= v1.39.5`)에서 생성되어 `document.connectors`에 미등록된 `Harness_R{n}_S_*` / `_E_*` 바디를
/// `document.harnesses`에서 찾아 즉시 포트 레코드로 복원합니다.
pub(crate) fn resolve_legacy_harness_port_from_body(body_name: &str) -> Option<(String, Value)> {
    let hid = extract_harness_run_id_from_body_name(body_name)?;
    let is_start = if body_name.contains("_S_") {
        true
    } else if body_name.contains("_E_") {
        false
    } else {
        return None;
    };
    let hmap = load_harness_records();
    let rec = hmap.get(&hid)?;
    let s_fin = rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let e_fin_raw = rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
    let fin = if is_start { s_fin } else if e_fin_raw == "same" { s_fin } else { e_fin_raw };
    if !crate::specs::is_builtin_connector_finish(fin) {
        return None;
    }
    let raw_g = if is_start {
        rec.get("start_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto")
    } else {
        rec.get("end_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto")
    };
    let ang = if is_start {
        rec.get("start_term_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0)
    } else {
        rec.get("end_term_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0)
    };
    let bodies = collect_builtin_end_bodies(rec, is_start);
    if bodies.is_empty() {
        return None;
    }
    let (p_tip, t_out) = extract_harness_end_pose(rec, is_start)?;
    let port_id = format!("{hid}_{}", if is_start { "S" } else { "E" });
    let port_rec = build_builtin_port_record(
        &port_id, &hid, is_start, fin, raw_g, ang, bodies, p_tip, t_out, Value::Null,
    );
    Some((port_id, port_rec))
}

/// 하네스의 저장된 실측 길이(mm)를 반환합니다.
pub(crate) fn get_harness_measured_length(harness_id: &str) -> Option<f64> {
    let hmap = load_harness_records();
    hmap.get(harness_id)
        .and_then(|r| r.get("measured_length_mm"))
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite() && *v > 0.1)
}

/// 하네스 전체(본선·2선·슬리브·양단 커넥터·클램프)를 원본 형상·길이 변형 없이 강체 변환(`p' = target + R*(p - pivot)`)합니다.
pub(crate) fn rigid_transform_harness(
    harness_id: &str,
    r: [[f64; 3]; 3],
    pivot: [f64; 3],
    target: [f64; 3],
) -> Result<usize, PluginError> {
    let hmap = load_harness_records();
    let old_rec = hmap
        .get(harness_id)
        .ok_or_else(|| invalid_input("harness_id", format!("하네스 레코드를 찾을 수 없습니다: {harness_id}")))?;
    let bodies: Vec<String> = old_rec
        .get("all_bodies")
        .and_then(|v| v.as_array())
        .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
        .unwrap_or_default();
    if bodies.is_empty() {
        return Err(invalid_input("harness_id", format!("이동할 하네스 바디가 없습니다: {harness_id}")));
    }

    let mut mat = Vec::with_capacity(16);
    for row in 0..3 {
        let rp = r[row][0] * pivot[0] + r[row][1] * pivot[1] + r[row][2] * pivot[2];
        mat.push(r[row][0]);
        mat.push(r[row][1]);
        mat.push(r[row][2]);
        mat.push(target[row] - rp);
    }
    mat.extend_from_slice(&[0.0, 0.0, 0.0, 1.0]);
    run_cmd("solid.move", json!({ "bodies": bodies, "matrix": mat }))?;

    let xf_pt = |p: [f64; 3]| -> [f64; 3] {
        let d = [p[0] - pivot[0], p[1] - pivot[1], p[2] - pivot[2]];
        [
            target[0] + r[0][0] * d[0] + r[0][1] * d[1] + r[0][2] * d[2],
            target[1] + r[1][0] * d[0] + r[1][1] * d[1] + r[1][2] * d[2],
            target[2] + r[2][0] * d[0] + r[2][1] * d[1] + r[2][2] * d[2],
        ]
    };
    let xf_dir = |v: [f64; 3]| -> [f64; 3] {
        vec_norm([
            r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
            r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
            r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
        ])
        .unwrap_or(v)
    };

    let mut rec = old_rec.clone();
    for key in [
        "base_waypoints",
        "raw_guide_waypoints",
        "spline_points",
        "cable_points",
        "centerline_pts",
        "waypoints",
        "points",
    ] {
        if let Some(arr) = rec.get(key).and_then(|v| v.as_array()).cloned() {
            let new_arr: Vec<Value> = arr
                .into_iter()
                .map(|item| {
                    if let Some(p) = parse_vec3(&item) {
                        json!(xf_pt(p))
                    } else if let Some(p) = item.get("point").and_then(parse_vec3) {
                        let mut obj = item.clone();
                        obj["point"] = json!(xf_pt(p));
                        obj
                    } else {
                        item
                    }
                })
                .collect();
            rec[key] = json!(new_arr);
        }
    }
    for pk in ["start_mount_point", "end_mount_point"] {
        if let Some(p) = rec.get(pk).and_then(parse_vec3) {
            rec[pk] = json!(xf_pt(p));
        }
    }
    for dk in ["start_exit_dir", "end_exit_dir", "start_face_normal", "end_face_normal"] {
        if let Some(v) = rec.get(dk).and_then(parse_vec3) {
            rec[dk] = json!(xf_dir(v));
        }
    }
    // 양단 극성/넓이축(x_axis)도 회전 행렬 R을 통과시켜 회전각 동기화
    for (is_s, ang_key) in [(true, "start_term_angle_deg"), (false, "end_term_angle_deg")] {
        if let Some((_, old_t_out)) = extract_harness_end_pose(old_rec, is_s) {
            let old_ang = old_rec.get(ang_key).and_then(|v| v.as_f64()).unwrap_or(0.0);
            let old_x = crate::strip_engine::xt_wide_axis_deg(old_t_out, old_ang);
            let new_t_out = xf_dir(old_t_out);
            let new_x = xf_dir(old_x);
            let new_ang = crate::strip_engine::solve_xt_wide_angle_deg(new_t_out, new_x);
            rec[ang_key] = json!(new_ang);
        }
    }

    save_harness_record_checked(harness_id, rec, false)?;
    Ok(bodies.len())
}

/// 하네스의 반대쪽(이동하지 않는) 끝단 좌표·방향·권장 굽힘 반경(`req_r_mm`)·이동단/고정단 후단 길이(`rear_mm`, `fixed_rear_mm`)·원본 경유점을 반환합니다.
pub(crate) fn get_harness_bend_context(
    harness_id: &str,
    moving_is_start: bool,
) -> Option<([f64; 3], [f64; 3], f64, f64, f64, Vec<[f64; 3]>)> {
    let hmap = load_harness_records();
    let rec = hmap.get(harness_id)?;
    let mut pts: Vec<[f64; 3]> = Vec::new();
    for key in [
        "base_waypoints",
        "raw_guide_waypoints",
        "spline_points",
        "cable_points",
        "centerline_pts",
        "waypoints",
        "points",
    ] {
        if let Some(arr) = rec.get(key).and_then(|v| v.as_array()) {
            for item in arr {
                if let Some(p) = parse_vec3(item).or_else(|| item.get("point").and_then(parse_vec3)) {
                    pts.push(p);
                }
            }
            if pts.len() >= 2 {
                break;
            }
            pts.clear();
        }
    }
    if pts.len() < 2 {
        return None;
    }
    let other_is_start = !moving_is_start;
    let (other_pt, other_dir) = extract_harness_end_pose(rec, other_is_start)
        .unwrap_or_else(|| (if other_is_start { pts[0] } else { *pts.last().unwrap() }, [0.0, 0.0, 1.0]));
    let req_r = rec
        .get("req_r_mm")
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite() && *v > 1.0)
        .unwrap_or(10.0);
    let s_fin = rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let e_fin_raw = rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
    let e_fin = if e_fin_raw == "same" { s_fin } else { e_fin_raw };
    let (mov_fin, fix_fin) = if moving_is_start { (s_fin, e_fin) } else { (e_fin, s_fin) };
    let (_, rear_mm) = crate::specs::builtin_connector_profile_mm(mov_fin);
    let (_, fixed_rear_mm) = crate::specs::builtin_connector_profile_mm(fix_fin);
    Some((other_pt, other_dir, req_r, rear_mm, fixed_rear_mm, pts))
}

/// 커넥터 결합(Mate) 시 이동된 끝단 커넥터의 정확한 위치·결합 방향(`t_out`)·극성 회전각(`angle_deg`)으로
/// 연결된 하네스를 원본 속성 100% 보존 상태로 재스윕합니다.
pub(crate) fn resweep_harness_endpoint_to_pose(
    harness_id: &str,
    is_start: bool,
    new_p_tip: [f64; 3],
    new_t_out: [f64; 3],
    new_angle_deg: Option<f64>,
    override_waypoints: Option<Vec<[f64; 3]>>,
) -> Result<(), PluginError> {
    let hmap = load_harness_records();
    let old_rec = hmap
        .get(harness_id)
        .ok_or_else(|| invalid_input("harness_id", format!("하네스 레코드를 찾을 수 없습니다: {harness_id}")))?;
    let mut pts: Vec<[f64; 3]> = if let Some(ov) = override_waypoints {
        ov
    } else {
        let mut loaded: Vec<[f64; 3]> = Vec::new();
        for key in [
            "base_waypoints",
            "raw_guide_waypoints",
            "spline_points",
            "cable_points",
            "centerline_pts",
            "waypoints",
            "points",
        ] {
            if let Some(arr) = old_rec.get(key).and_then(|v| v.as_array()) {
                for item in arr {
                    if let Some(p) = parse_vec3(item).or_else(|| item.get("point").and_then(parse_vec3)) {
                        loaded.push(p);
                    }
                }
                if loaded.len() >= 2 {
                    break;
                }
                loaded.clear();
            }
        }
        loaded
    };
    if pts.len() < 2 {
        return Err(invalid_input("harness_id", format!("재스윕할 경로 좌표가 부족합니다: {harness_id}")));
    }
    let idx = if is_start { 0 } else { pts.len() - 1 };
    pts[idx] = new_p_tip;

    let mut patched_old = old_rec.clone();
    let u_t = vec_norm(new_t_out).unwrap_or([0.0, 0.0, -1.0]);
    // resolve_terminal_axis 규약: face_normal / exit_dir = -t_out (전선이 빠져나오는 방향)
    let exit_dir = vec_scale(u_t, -1.0);
    if is_start {
        patched_old["start_exit_dir"] = json!(exit_dir);
        patched_old["start_face_normal"] = json!(exit_dir);
        patched_old["start_mount_point"] = json!(new_p_tip);
        if let Some(ang) = new_angle_deg {
            patched_old["start_term_angle_deg"] = json!(ang);
        }
    } else {
        patched_old["end_exit_dir"] = json!(exit_dir);
        patched_old["end_face_normal"] = json!(exit_dir);
        patched_old["end_mount_point"] = json!(new_p_tip);
        if let Some(ang) = new_angle_deg {
            patched_old["end_term_angle_deg"] = json!(ang);
        }
    }

    let rkind = if pts.len() >= 3 {
        "control_spline_3d"
    } else {
        patched_old
            .get("route_kind")
            .and_then(|v| v.as_str())
            .unwrap_or("spline")
    };
    let run_id = next_harness_run_id();
    let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
    let rebuilt = crate::route_edit_mod::rebuild_single_harness_route_for_mate(
        harness_id,
        &patched_old,
        &pts,
        rkind,
        &hmap,
        run_id,
        doc_snap.as_ref(),
        false,
    )?;
    save_harness_record_checked(harness_id, rebuilt.new_rec, false)?;
    Ok(())
}

/// 커넥터 분리(Unmate) 시 기존 방향·회전각을 유지한 채 `delta`만큼 이동·재스윕합니다.
pub(crate) fn resweep_harness_endpoint_by_delta(
    harness_id: &str,
    is_start: bool,
    delta: [f64; 3],
) -> Result<(), PluginError> {
    let hmap = load_harness_records();
    let old_rec = hmap
        .get(harness_id)
        .ok_or_else(|| invalid_input("harness_id", format!("하네스 레코드를 찾을 수 없습니다: {harness_id}")))?;
    let (p_tip, t_out) = extract_harness_end_pose(old_rec, is_start)
        .ok_or_else(|| invalid_input("harness_id", format!("재스윕할 경로 좌표가 부족합니다: {harness_id}")))?;
    resweep_harness_endpoint_to_pose(harness_id, is_start, vec_add(p_tip, delta), t_out, None, None)
}

fn extract_harness_run_id_from_body_name(body_name: &str) -> Option<String> {
    let idx = body_name.find("_R")?;
    let rest = &body_name[idx + 2..];
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        None
    } else {
        Some(format!("H_R{digits}"))
    }
}

/// 뷰포트에서 클릭한 바디/면/모서리/스케치 선(`target_harness`) 또는 직접 입력한 `harness_id`로
/// `storage@0.1`에 저장된 하네스 레코드를 찾습니다.
pub(crate) fn resolve_harness_selection(
    target_harness: &[Value],
    manual_id: &str,
    map: &serde_json::Map<String, Value>,
) -> Option<(String, Value)> {
    if let Some(item) = target_harness.first() {
        let sel_body = item
            .get("body")
            .or_else(|| item.get("name"))
            .and_then(|v| v.as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty());
        let sel_sketch = item
            .get("sketch")
            .or_else(|| item.get("sketch_id"))
            .map(value_to_label)
            .filter(|s| !s.trim().is_empty());

        if let Some(raw_bname) = sel_body {
            let base_no_face = raw_bname
                .split(" · ")
                .next()
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .unwrap_or(raw_bname);
            let mut candidates: Vec<&str> = Vec::with_capacity(4);
            candidates.push(raw_bname);
            if base_no_face != raw_bname {
                candidates.push(base_no_face);
            }
            if let Some(tail) = base_no_face
                .rsplit(['/', ':'])
                .next()
                .map(str::trim)
                .filter(|s| !s.is_empty())
            {
                if !candidates.contains(&tail) {
                    candidates.push(tail);
                }
            }

            // 1) body / jacket_body / all_bodies / sleeves 바디 완전 일치
            for &bname in &candidates {
                for (hid, rec) in map {
                    if rec.get("body").and_then(|v| v.as_str()) == Some(bname)
                        || rec.get("jacket_body").and_then(|v| v.as_str()) == Some(bname)
                    {
                        return Some((hid.clone(), rec.clone()));
                    }
                    if let Some(arr) = rec.get("all_bodies").and_then(|v| v.as_array()) {
                        if arr.iter().any(|v| v.as_str() == Some(bname)) {
                            return Some((hid.clone(), rec.clone()));
                        }
                    }
                    if let Some(slv_arr) = rec.get("sleeves").and_then(|v| v.as_array()) {
                        for slv in slv_arr {
                            if slv.get("body").and_then(|v| v.as_str()) == Some(bname) {
                                return Some((hid.clone(), rec.clone()));
                            }
                            if let Some(sbs) = slv.get("bodies").and_then(|v| v.as_array()) {
                                if sbs.iter().any(|v| v.as_str() == Some(bname)) {
                                    return Some((hid.clone(), rec.clone()));
                                }
                            }
                        }
                    }
                }
            }
            // 2) 바디 이름 패턴(Harness_R{N}_...) -> H_R{N} 매칭
            for &bname in &candidates {
                if let Some(guessed_id) = extract_harness_run_id_from_body_name(bname) {
                    if let Some(rec) = map.get(&guessed_id) {
                        return Some((guessed_id, rec.clone()));
                    }
                }
            }
        }

        if let Some(ref sk_lbl) = sel_sketch {
            for (hid, rec) in map {
                let sk_match = rec
                    .get("sketch")
                    .map(value_to_label)
                    .as_deref()
                    == Some(sk_lbl.as_str());
                let jsk_match = rec
                    .get("jacket_sketch")
                    .map(value_to_label)
                    .as_deref()
                    == Some(sk_lbl.as_str());
                let csk_match = rec
                    .get("cores_sketch")
                    .map(value_to_label)
                    .as_deref()
                    == Some(sk_lbl.as_str());
                let owned_sk_match = rec
                    .get("owned_sketches")
                    .and_then(|v| v.as_array())
                    .map(|arr| arr.iter().any(|s| value_to_label(s) == sk_lbl.as_str()))
                    .unwrap_or(false);
                if sk_match || jsk_match || csk_match || owned_sk_match {
                    return Some((hid.clone(), rec.clone()));
                }
            }
        }
    }

    let id_trim = manual_id.trim();
    if !id_trim.is_empty() {
        if let Some(rec) = map.get(id_trim) {
            return Some((id_trim.to_string(), rec.clone()));
        }
        let lower = id_trim.to_ascii_lowercase();
        for (hid, rec) in map {
            if hid.to_ascii_lowercase() == lower {
                return Some((hid.clone(), rec.clone()));
            }
        }
    }

    None
}

/// 뷰포트에서 여러 개의 하네스(메인 트렁크 + 소묶음 등)를 동시에 선택한 경우 중복 없이 모두 찾아 반환합니다.
pub(crate) fn resolve_multiple_harnesses(
    target_harness: &[Value],
    manual_id: &str,
    map: &serde_json::Map<String, Value>,
) -> Vec<(String, Value)> {
    let mut out: Vec<(String, Value)> = Vec::new();
    let mut seen: HashSet<String> = HashSet::new();
    for item in target_harness {
        if let Some((hid, rec)) = resolve_harness_selection(std::slice::from_ref(item), "", map) {
            if seen.insert(hid.clone()) {
                out.push((hid, rec));
            }
        }
    }
    if out.is_empty() {
        for tok in manual_id.split([',', ';', ' ']) {
            let t = tok.trim();
            if t.is_empty() {
                continue;
            }
            if let Some((hid, rec)) = resolve_harness_selection(&[], t, map) {
                if seen.insert(hid.clone()) {
                    out.push((hid, rec));
                }
            }
        }
    }
    out
}

/// 시작점→끝점 구간 회랑 내에 위치한 등록 클립/덕트/케이블글랜드 가이드를 진행 순서대로 반환합니다.
pub(crate) fn collect_corridor_clip_guides(
    p_start: [f64; 3],
    p_end: [f64; 3],
    max_lateral_mm: f64,
) -> Vec<(String, [f64; 3])> {
    let guides = crate::vg95234_mod::load_clip_guides_pub();
    if guides.is_empty() {
        return Vec::new();
    }
    let chord = vec_sub(p_end, p_start);
    let span = vec_len(chord);
    if span < 10.0 {
        return Vec::new();
    }
    let dir = [chord[0] / span, chord[1] / span, chord[2] / span];
    let mut cands: Vec<(f64, String, [f64; 3])> = Vec::new();
    for (gid, rec) in guides {
        let Some(pt) = rec.get("xyz_mm").and_then(parse_vec3) else { continue };
        let rel = vec_sub(pt, p_start);
        let proj = vec_dot(rel, dir);
        let t = proj / span;
        if !(0.05..=0.95).contains(&t) {
            continue;
        }
        let foot = vec_add(p_start, vec_scale(dir, proj));
        let lat = dist3(pt, foot);
        if lat <= max_lateral_mm && dist3(pt, p_start) >= 8.0 && dist3(pt, p_end) >= 8.0 {
            cands.push((t, gid, pt));
        }
    }
    cands.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    let mut out: Vec<(String, [f64; 3])> = Vec::new();
    for (_, gid, pt) in cands {
        if out.last().map(|(_, prev)| dist3(*prev, pt) >= 8.0).unwrap_or(true) {
            out.push((gid, pt));
        }
    }
    out
}

/// 표준 하네스(`harnesses`) 및 극성 분리 하네스(`polarity_harnesses`) 모두에서 선택 대상을 찾습니다.
/// 반환: `Some((harness_id, record, is_polarity))`
pub(crate) fn resolve_any_harness_selection(
    target_harness: &[Value],
    manual_id: &str,
) -> Option<(String, Value, bool)> {
    let hmap = load_harness_records();
    if let Some((hid, rec)) = resolve_harness_selection(target_harness, manual_id, &hmap) {
        return Some((hid, rec, false));
    }
    let pmap = load_polarity_records();
    if let Some((hid, rec)) = resolve_harness_selection(target_harness, manual_id, &pmap) {
        return Some((hid, rec, true));
    }
    if let Some(item) = target_harness.first() {
        let sel_body = item
            .get("body")
            .or_else(|| item.get("name"))
            .and_then(|v| v.as_str())
            .map(str::trim)
            .filter(|s| !s.is_empty());
        if let Some(bname) = sel_body {
            for (hid, rec) in &pmap {
                let plus_b = rec.get("plus").and_then(|p| p.get("body")).and_then(|v| v.as_str());
                let minus_b = rec.get("minus").and_then(|p| p.get("body")).and_then(|v| v.as_str());
                let jacket_b = rec.get("jacket_body").and_then(|v| v.as_str());
                let br_match = rec
                    .get("branches")
                    .and_then(|v| v.as_array())
                    .map(|arr| arr.iter().any(|b| b.get("body").and_then(|v| v.as_str()) == Some(bname)))
                    .unwrap_or(false);
                if plus_b == Some(bname) || minus_b == Some(bname) || jacket_b == Some(bname) || br_match {
                    return Some((hid.clone(), rec.clone(), true));
                }
            }
        }
    }
    None
}

pub(crate) fn sanitize_dialog_text(s: &str, max_chars: usize) -> String {
    let cleaned: String = s
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect();
    if cleaned.chars().count() <= max_chars {
        cleaned
    } else {
        let mut out: String = cleaned.chars().take(max_chars.saturating_sub(1)).collect();
        out.push('…');
        out
    }
}

pub(crate) fn normalize_vg_kind(raw: &str) -> Option<&'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "plug" => Some("plug"),
        "receptacle_wall" | "receptacle" => Some("receptacle_wall"),
        "mated_pair" => Some("mated_pair"),
        _ => None,
    }
}

pub(crate) fn infer_saved_vg_conn_kind(rec: &Value) -> &'static str {
    if let Some(k) = rec
        .get("vg_conn_kind")
        .or_else(|| rec.get("vg95234_start_kind"))
        .or_else(|| rec.get("vg95234_end_kind"))
        .and_then(|v| v.as_str())
    {
        match k {
            "receptacle_wall" | "receptacle" => return "receptacle_wall",
            "mated_pair" => return "mated_pair",
            "plug" => return "plug",
            _ => {}
        }
    }
    let mut has_flange = false;
    let mut has_coupling = false;
    for key in ["vg_start_bodies", "vg_end_bodies", "all_bodies"] {
        if let Some(arr) = rec.get(key).and_then(|v| v.as_array()) {
            for b in arr.iter().filter_map(|v| v.as_str()) {
                if b.starts_with("VG95234_") && b.contains("_Flange") {
                    has_flange = true;
                }
                if b.starts_with("VG95234_") && b.contains("_Coupling") {
                    has_coupling = true;
                }
            }
        }
    }
    if has_flange && has_coupling {
        "mated_pair"
    } else if has_flange {
        "receptacle_wall"
    } else {
        "plug"
    }
}

pub(crate) fn format_harness_summary(hid: &str, rec: &Value) -> String {
    let spec = rec.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("custom");
    let spec_lbl = find_wire_resolved(spec).map(|w| w.label).unwrap_or_else(|| spec.to_string());
    let cnt = rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1);
    let od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let len = rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let cut = rec.get("estimated_cut_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let strip_on = rec.get("strip_jacket").and_then(|v| v.as_bool()).unwrap_or(false);
    let ss = rec.get("strip_start_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let se = rec.get("strip_end_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let tf = rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let te = rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
    let bolt = rec.get("ring_bolt_size").and_then(|v| v.as_str()).unwrap_or("auto");
    let core_od = rec.get("single_core_od_mm").and_then(|v| v.as_f64()).unwrap_or(od);
    let area = estimate_area_sq(spec, core_od);
    let eff_end = resolve_effective_end_finish(tf, te);
    let tf_lbl = if tf == "none" && eff_end == "none" {
        String::new()
    } else if tf == eff_end {
        format!("+{}", format_terminal_label(tf, area, core_od, bolt))
    } else {
        format!(
            "+{}/{}",
            format_terminal_label(tf, area, core_od, bolt),
            format_terminal_label(eff_end, area, core_od, bolt)
        )
    };
    let strip_str = if strip_on {
        format!("탈피 {ss:.0}/{se:.0}mm{tf_lbl}")
    } else if !tf_lbl.is_empty() {
        format!("직결단자{tf_lbl}")
    } else {
        "탈피 꺼짐".to_string()
    };
    let sleeve_str = rec
        .get("sleeves")
        .and_then(|v| v.as_array())
        .filter(|a| !a.is_empty())
        .map(|a| {
            let labels: Vec<&str> = a
                .iter()
                .filter_map(|s| {
                    s.get("label")
                        .or_else(|| s.get("kind"))
                        .and_then(|v| v.as_str())
                        .filter(|t| !t.is_empty())
                })
                .take(2)
                .collect();
            if labels.is_empty() {
                format!(" | 피복 {}개", a.len())
            } else if a.len() > 2 {
                format!(" | 피복 {}개({}, …)", a.len(), labels.join(", "))
            } else {
                format!(" | 피복 {}개({})", a.len(), labels.join(", "))
            }
        })
        .unwrap_or_default();
    sanitize_dialog_text(
        &format!("선택됨: {hid} | {spec_lbl} × {cnt}심 (외피 Ø{od:.1}mm) | {strip_str}{sleeve_str} | 길이 {len:.1}mm (절단 {cut:.1}mm)"),
        260,
    )
}

fn format_polarity_summary(hid: &str, rec: &Value) -> String {
    let plus_len = rec.get("plus").and_then(|p| p.get("length_mm")).and_then(|v| v.as_f64()).unwrap_or(0.0);
    let minus_len = rec.get("minus").and_then(|p| p.get("length_mm")).and_then(|v| v.as_f64()).unwrap_or(0.0);
    let br_cnt = rec.get("branches").and_then(|v| v.as_array()).map(|a| a.len()).unwrap_or(0);
    let ss = rec.get("strip_start_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let se = rec.get("strip_end_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    sanitize_dialog_text(
        &format!("선택됨(극성): {hid} | +{plus_len:.1}mm / -{minus_len:.1}mm | 추가가닥 {br_cnt}개 | 탈피 {ss:.0}/{se:.0}mm"),
        260,
    )
}

fn natural_id_sort_key(id: &str) -> (u64, String) {
    if let Some(pos) = id.rfind("_R") {
        let digits: String = id[pos + 2..].chars().take_while(|c| c.is_ascii_digit()).collect();
        if let Ok(n) = digits.parse::<u64>() {
            return (n, id.to_string());
        }
    }
    let trailing: String = id.chars().rev().take_while(|c| c.is_ascii_digit()).collect::<String>().chars().rev().collect();
    if let Ok(n) = trailing.parse::<u64>() {
        return (n, id.to_string());
    }
    (u64::MAX, id.to_string())
}

/// v1.2.0 (`x-solidcraft-choices: "hook"`): 저장된 하네스 목록을 동적 드롭다운 항목으로 변환합니다.
/// 저장된 항목이 없고 수동 ID도 비어 있으면 빈 배열(`[]`)을 반환해 텍스트 상자로 유지합니다.
pub(crate) fn build_harness_dropdown_choices(
    map: &serde_json::Map<String, Value>,
    extra: Option<&serde_json::Map<String, Value>>,
    manual_id: &str,
    max_const_len: usize,
) -> Vec<Value> {
    let mut keys: Vec<(String, &Value)> = Vec::new();
    let mut seen_keys: HashSet<String> = HashSet::new();
    for (k, v) in map {
        if k.chars().count() <= max_const_len && seen_keys.insert(k.clone()) {
            keys.push((k.clone(), v));
        }
    }
    if let Some(ex) = extra {
        for (k, v) in ex {
            if k.chars().count() <= max_const_len && seen_keys.insert(k.clone()) {
                keys.push((k.clone(), v));
            }
        }
    }
    let manual = manual_id.trim();
    if keys.is_empty() && (manual.is_empty() || manual.chars().count() > max_const_len) {
        return Vec::new();
    }
    keys.sort_by(|a, b| natural_id_sort_key(&a.0).cmp(&natural_id_sort_key(&b.0)));

    let mut out: Vec<Value> = Vec::with_capacity(keys.len().min(254) + 2);
    out.push(json!({ "const": "", "title": "(뷰포트 클릭 / 자동 선택)" }));
    let mut seen_consts: HashSet<String> = HashSet::new();
    seen_consts.insert(String::new());

    for (hid, rec) in keys {
        if out.len() >= 254 {
            break;
        }
        let spec = rec
            .get("wire_spec")
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("custom");
        let wc = rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1);
        let len = rec
            .get("measured_length_mm")
            .or_else(|| rec.get("total_length_mm"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let parent_tag = rec
            .get("parent_harness_id")
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .map(|p| format!(" ↳{p}"))
            .unwrap_or_default();
        let disp = harness_display_label(&hid, rec);
        let id_hdr = if disp != *hid {
            format!("{disp} ({hid})")
        } else {
            hid.clone()
        };
        let raw_title = if len > 0.1 {
            format!("{id_hdr}{parent_tag} · {spec}×{wc} · {len:.0}mm")
        } else {
            format!("{id_hdr}{parent_tag} · {spec}×{wc}")
        };
        let title = sanitize_dialog_text(&raw_title, 120);
        if seen_consts.insert(hid.clone()) {
            out.push(json!({ "const": hid, "title": title }));
        }
    }
    if !manual.is_empty()
        && manual.chars().count() <= max_const_len
        && !seen_consts.contains(manual)
        && out.len() < 256
    {
        let title = sanitize_dialog_text(&format!("{manual} (직접 지정)"), 120);
        out.push(json!({ "const": manual, "title": title }));
    }
    out
}

/// v1.2.0 (`x-solidcraft-choices: "hook"`): 저장된 커넥터 포트(및 선택적 클립 가이드)를 드롭다운으로 변환합니다.
pub(crate) fn build_port_dropdown_choices(
    ports: &serde_json::Map<String, Value>,
    guides: Option<&serde_json::Map<String, Value>>,
    manual_id: &str,
    max_const_len: usize,
) -> Vec<Value> {
    let mut items: Vec<(String, String)> = Vec::new();
    let mut seen_keys: HashSet<String> = HashSet::new();
    for (k, v) in ports {
        if k.chars().count() <= max_const_len && seen_keys.insert(k.clone()) {
            let fam = v
                .get("hardware_family")
                .or_else(|| v.get("shell_size"))
                .and_then(|x| x.as_str())
                .unwrap_or("port");
            let body = v.get("body_name").and_then(|x| x.as_str()).unwrap_or("");
            let mated = v
                .get("mated_to")
                .and_then(|x| x.as_str())
                .map(|m| format!(" ↔{m}"))
                .unwrap_or_default();
            let raw = if body.is_empty() {
                format!("{k} · {fam}{mated}")
            } else {
                format!("{k} · {fam} ({body}){mated}")
            };
            items.push((k.clone(), sanitize_dialog_text(&raw, 120)));
        }
    }
    if let Some(gs) = guides {
        for (k, v) in gs {
            if k.chars().count() <= max_const_len && seen_keys.insert(k.clone()) {
                let body = v.get("body_name").and_then(|x| x.as_str()).unwrap_or("");
                let raw = if body.is_empty() {
                    format!("{k} · 클립 가이드")
                } else {
                    format!("{k} · 클립 ({body})")
                };
                items.push((k.clone(), sanitize_dialog_text(&raw, 120)));
            }
        }
    }
    let manual = manual_id.trim();
    if items.is_empty() && (manual.is_empty() || manual.chars().count() > max_const_len) {
        return Vec::new();
    }
    items.sort_by(|a, b| natural_id_sort_key(&a.0).cmp(&natural_id_sort_key(&b.0)));

    let mut out: Vec<Value> = Vec::with_capacity(items.len().min(254) + 2);
    out.push(json!({ "const": "", "title": "(뷰포트 클릭 / 자동 선택)" }));
    let mut seen_consts: HashSet<String> = HashSet::new();
    seen_consts.insert(String::new());

    for (cid, title) in items {
        if out.len() >= 254 {
            break;
        }
        if seen_consts.insert(cid.clone()) {
            out.push(json!({ "const": cid, "title": title }));
        }
    }
    if !manual.is_empty()
        && manual.chars().count() <= max_const_len
        && !seen_consts.contains(manual)
        && out.len() < 256
    {
        let title = sanitize_dialog_text(&format!("{manual} (직접 지정)"), 120);
        out.push(json!({ "const": manual, "title": title }));
    }
    out
}

/// 기존 필드 패치(`value`/`default`/`visible`)를 보존하면서 `choices` 배열을 안전하게 병합합니다.
/// SolidCraft 0.76 규칙상 `choices`가 비어 있지 않을 때 `value`/`default`도 반드시 `choices`에 포함되도록 보장합니다.
pub(crate) fn merge_field_choices(
    patch: &mut serde_json::Map<String, Value>,
    field: &str,
    mut choices: Vec<Value>,
    max_const_len: usize,
) {
    if !choices.is_empty() {
        let mut needed: Vec<String> = Vec::new();
        if let Some(obj) = patch.get(field).and_then(|v| v.as_object()) {
            for k in ["value", "default"] {
                if let Some(s) = obj.get(k).and_then(|v| v.as_str()) {
                    if s.chars().count() <= max_const_len {
                        needed.push(s.to_string());
                    }
                }
            }
        }
        for s in needed {
            let exists = choices
                .iter()
                .any(|c| c.get("const").and_then(|v| v.as_str()) == Some(s.as_str()));
            if !exists && choices.len() < 256 {
                let title = if s.is_empty() {
                    "(뷰포트 클릭 / 자동 선택)".to_string()
                } else {
                    sanitize_dialog_text(&format!("{s} (선택됨)"), 120)
                };
                choices.push(json!({ "const": s, "title": title }));
            }
        }
    }
    if let Some(obj) = patch.get_mut(field).and_then(|v| v.as_object_mut()) {
        for k in ["value", "default"] {
            let keep = obj
                .get(k)
                .and_then(|v| v.as_str())
                .map(|s| {
                    s.chars().count() <= max_const_len
                        && (choices.is_empty()
                            || choices
                                .iter()
                                .any(|c| c.get("const").and_then(|v| v.as_str()) == Some(s)))
                })
                .unwrap_or(false);
            if obj.contains_key(k) && !keep {
                obj.remove(k);
            }
        }
        obj.insert("choices".to_string(), Value::Array(choices));
    } else {
        patch.insert(field.to_string(), json!({ "choices": choices }));
    }
}

/// `dialog@0.1` 다이얼로그 실시간 훅:
/// - `auto-spline-harness` / `route-harness` / `connect-points`: 2단계 `전선 종류(wire_family)` → `선 굵기(wire_spec)` 동적 선택
/// - `edit-harness` / `inspect-harness` / `delete-harness`: 뷰포트 클릭 하네스 자동 불러오기 + 2단계 전선 선택
pub(crate) fn update_harness_dialog_fields(
    entry: &str,
    values_str: &str,
) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));

    if matches!(entry, "auto-spline-harness" | "route-harness" | "connect-points") {
        let mut patch = serde_json::Map::new();
        let (conn_conflict, conn_fallback) =
            crate::specs::apply_wire_family_dialog_patch_with_connectors(&mut patch, &vals, None, false);
        let s_fin_hk = vals.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
        let e_fin_hk = vals.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
        let eff_e_fin_hk = resolve_effective_end_finish(s_fin_hk, e_fin_hk);
        let eff_spec_hk = patch
            .get("wire_spec")
            .and_then(|v| v.get("value").or_else(|| v.get("default")))
            .and_then(|v| v.as_str())
            .or_else(|| vals.get("wire_spec").and_then(|v| v.as_str()))
            .unwrap_or("kiv_1.5sq")
            .to_string();
        let eff_core_od_hk = find_wire_resolved(&eff_spec_hk).map(|w| w.od_mm).unwrap_or(2.8);
        let eff_area_hk = estimate_area_sq(&eff_spec_hk, eff_core_od_hk);
        let cur_bolt_hk = vals.get("ring_bolt_size").and_then(|v| v.as_str()).unwrap_or("auto");
        let s_gender_hk = vals.get("start_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
        let e_gender_hk = vals.get("end_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
        let mut eff_wc_hk = vals.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1) as u32;
        if matches!(entry, "auto-spline-harness" | "route-harness" | "connect-points") {
            if entry != "connect-points" {
                if let Some((_, _, _, Some(fc), _)) =
                    crate::specs::effective_connector_wire_range(s_fin_hk, e_fin_hk)
                {
                    if eff_wc_hk != fc {
                        patch.insert("wire_count".to_string(), json!({ "value": fc }));
                        eff_wc_hk = fc;
                    }
                }
            }
            crate::specs::apply_terminal_bolt_dialog_patch(
                &mut patch,
                &vals,
                eff_area_hk,
                eff_core_od_hk,
                s_fin_hk,
                e_fin_hk,
            );
        }
        let vg_sh_hk = vals.get("vg_shell_size").and_then(|v| v.as_str()).unwrap_or("auto");
        let sh_bounds_hk = crate::specs::effective_military_shell_od_bounds(s_fin_hk, eff_e_fin_hk, vg_sh_hk);
        let eff_bundle_od_hk = {
            let has_mil = crate::specs::is_military_connector_finish(s_fin_hk)
                || crate::specs::is_military_connector_finish(eff_e_fin_hk);
            let strip_on = vals.get("strip_jacket").and_then(|v| v.as_bool()).unwrap_or(false);
            let wall_mm = vals.get("jacket_wall_mm").and_then(|v| v.as_f64()).unwrap_or(0.8).clamp(0.2, 15.0);
            let base = calc_bundle_od(eff_core_od_hk, eff_wc_hk.max(1));
            let od0 = if strip_on || has_mil { base + 2.0 * wall_mm } else { base };
            if let Some((smin, _)) = sh_bounds_hk { od0.max(smin) } else { od0 }
        };
        let sh_note_hk = match sh_bounds_hk {
            Some((_smin, Some(smax))) if eff_bundle_od_hk > smax + 0.1 => {
                format!(" | ⚠쉘최대초과(Ø{eff_bundle_od_hk:.1}>Ø{smax:.1})")
            }
            Some((smin, Some(smax))) => format!(" | 쉘Ø{smin:.1}~{smax:.1}"),
            Some((smin, None)) => format!(" | 쉘최소Ø{smin:.1}"),
            None => String::new(),
        };
        let (bend_ref_od_hk, bend_is_jacket_hk) = {
            let has_mil = crate::specs::is_military_connector_finish(s_fin_hk)
                || crate::specs::is_military_connector_finish(eff_e_fin_hk);
            let strip_on = vals.get("strip_jacket").and_then(|v| v.as_bool()).unwrap_or(false);
            let wall_mm = vals.get("jacket_wall_mm").and_then(|v| v.as_f64()).unwrap_or(0.8).clamp(0.2, 15.0);
            let twin_pref = vals.get("twin_polarized_no_jacket").and_then(|v| v.as_bool()).unwrap_or(true);
            let twin_bare = twin_pref
                && !has_mil
                && (crate::specs::is_twin_power_connector_finish(s_fin_hk)
                    || crate::specs::is_twin_power_connector_finish(eff_e_fin_hk));
            resolve_bend_reference_od(
                eff_bundle_od_hk,
                eff_core_od_hk,
                eff_wc_hk.max(1),
                strip_on,
                has_mil,
                twin_bare,
                wall_mm,
            )
        };
        let duty_hk = vals.get("routing_duty").and_then(|v| v.as_str()).unwrap_or("fixed");
        let bmo_hk = vals.get("bend_mult_override").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let brm_hk = vals.get("bend_radius_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let smode_hk = vals.get("sizing_mode").and_then(|v| v.as_str()).unwrap_or("wire");
        let (mut req_r_hk, eff_m_hk) = resolve_effective_bend_radius_ex(smode_hk, &eff_spec_hk, bend_ref_od_hk, duty_hk, bmo_hk, brm_hk, 4.0);
        if (crate::specs::is_military_connector_finish(s_fin_hk)
            || crate::specs::is_military_connector_finish(eff_e_fin_hk))
            && duty_hk == "fixed"
            && eff_m_hk < 5.0
        {
            req_r_hk = (bend_ref_od_hk * 5.0).max(req_r_hk);
        }
        let bend_tag_hk = if bend_is_jacket_hk {
            format!("R={req_r_hk:.1}(외피Ø{bend_ref_od_hk:.1})")
        } else {
            format!("R={req_r_hk:.1}(심선Ø{bend_ref_od_hk:.1})")
        };
        if entry == "auto-spline-harness" {
            let tgt_len = vals.get("target_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let slack = vals.get("end_slack_mm").and_then(|v| v.as_f64()).unwrap_or(50.0).max(0.0);
            let wp_pts: Vec<[f64; 3]> = vals
                .get("waypoints")
                .and_then(|v| v.as_array())
                .map(|arr| {
                    arr.iter()
                        .filter_map(|item| {
                            item.get("point")
                                .or_else(|| item.get("position"))
                                .or_else(|| item.get("xyz"))
                                .and_then(parse_vec3)
                                .or_else(|| parse_vec3(item))
                        })
                        .collect()
                })
                .unwrap_or_default();
            let len_info = if wp_pts.len() >= 2 {
                let raw_sum: f64 = wp_pts.windows(2).map(|w| dist3(w[0], w[1])).sum();
                if tgt_len > 0.5 {
                    let cut = tgt_len + 2.0 * slack;
                    if tgt_len + 0.5 < raw_sum {
                        format!("직선합 {raw_sum:.1}mm | 목표 {tgt_len:.1}mm (직선보다 짧음!)")
                    } else {
                        format!("직선합 {raw_sum:.1}mm → 목표 {tgt_len:.1}mm 맞춤 (절단 ~{cut:.1}mm)")
                    }
                } else {
                    let cut = raw_sum + 2.0 * slack;
                    format!("직선합 {raw_sum:.1}mm · 절단 ~{cut:.1}mm")
                }
            } else if tgt_len > 0.5 {
                format!("목표 {tgt_len:.1}mm 지정됨")
            } else {
                "지점 2개+ 선택 시 길이 표시".to_string()
            };
            let sizing_info = crate::specs::build_smart_sizing_summary(
                &eff_spec_hk,
                eff_wc_hk,
                eff_bundle_od_hk,
                eff_core_od_hk,
                s_fin_hk,
                e_fin_hk,
                cur_bolt_hk,
                s_gender_hk,
                e_gender_hk,
            );
            let vg_desc_hk = if is_vg95234_finish(s_fin_hk) || is_vg95234_finish(eff_e_fin_hk) {
                let fallback_k = vals.get("vg_conn_kind").and_then(|v| v.as_str()).unwrap_or("plug");
                let sk_hk = vals
                    .get("start_vg_conn_kind")
                    .and_then(|v| v.as_str())
                    .and_then(normalize_vg_kind)
                    .unwrap_or_else(|| normalize_vg_kind(fallback_k).unwrap_or("plug"));
                let ek_hk = vals
                    .get("end_vg_conn_kind")
                    .and_then(|v| v.as_str())
                    .and_then(normalize_vg_kind)
                    .unwrap_or_else(|| normalize_vg_kind(fallback_k).unwrap_or("plug"));
                let kind_lbl = |k: &str| match k {
                    "receptacle_wall" | "receptacle" => "리셉터클",
                    "mated_pair" => "결합세트",
                    _ => "플러그",
                };
                let cg_lbl = |k: &str, g: &str| {
                    if k == "mated_pair" {
                        if resolve_vg95234_is_male_pins("plug", g) {
                            "P수핀/J암소켓"
                        } else {
                            "P암소켓/J수핀"
                        }
                    } else if resolve_vg95234_is_male_pins(k, g) {
                        "수핀P"
                    } else {
                        "암소켓S"
                    }
                };
                if is_vg95234_finish(s_fin_hk) && is_vg95234_finish(eff_e_fin_hk) {
                    if sk_hk == ek_hk && s_gender_hk == e_gender_hk {
                        format!(" | VG {}({})", kind_lbl(sk_hk), cg_lbl(sk_hk, s_gender_hk))
                    } else {
                        format!(
                            " | VG S:{}({}) / E:{}({})",
                            kind_lbl(sk_hk),
                            cg_lbl(sk_hk, s_gender_hk),
                            kind_lbl(ek_hk),
                            cg_lbl(ek_hk, e_gender_hk)
                        )
                    }
                } else if is_vg95234_finish(s_fin_hk) {
                    format!(" | VG {}({})", kind_lbl(sk_hk), cg_lbl(sk_hk, s_gender_hk))
                } else {
                    format!(" | VG {}({})", kind_lbl(ek_hk), cg_lbl(ek_hk, e_gender_hk))
                }
            } else {
                String::new()
            };
            let fb_note = if conn_fallback { " | ⚠이 전선종류에 허용굵기 없음(전체표시·KIV/AWG권장)" } else { "" };
            let combined = match sizing_info {
                Some(si) if conn_conflict => format!("{si}{vg_desc_hk} | {bend_tag_hk}{sh_note_hk}{fb_note} | {len_info}"),
                Some(si) => format!("{len_info} | {bend_tag_hk}{sh_note_hk}{vg_desc_hk} | {si}{fb_note}"),
                None if conn_fallback => format!("{len_info} | {bend_tag_hk}{sh_note_hk}{vg_desc_hk}{fb_note}"),
                None => format!("{len_info} | {bend_tag_hk}{sh_note_hk}{vg_desc_hk}"),
            };
            patch.insert(
                "preview_length_info".to_string(),
                json!({ "value": sanitize_dialog_text(&combined, 220) }),
            );
            // v1.39.0: 군용 5종 커넥터 선택 시 쉘별 표준 핀수/배열 드롭다운(`mil_pin_choice`) 동적 필터링 + `wire_count` 양방향 동기화
            if entry == "auto-spline-harness" {
                let mil_fam_opt = crate::specs::active_military_family(s_fin_hk, eff_e_fin_hk);
                if let Some(mil_fam) = mil_fam_opt {
                    let sh_hk = if matches!(mil_fam, "vg95234" | "vg95234_straight" | "vg95234_angle90") {
                        vals.get("vg_shell_size").and_then(|v| v.as_str()).unwrap_or("auto")
                    } else {
                        "auto"
                    };
                    let choices = crate::specs::military_pin_choices_for(mil_fam, sh_hk);
                    let cur_choice = vals.get("mil_pin_choice").and_then(|v| v.as_str()).unwrap_or("");
                    let cur_wc = vals.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1).max(1) as u32;
                    let target_n = crate::specs::parse_mil_pin_choice(cur_choice).unwrap_or(cur_wc);
                    let mut val_s = target_n.to_string();
                    if !choices.is_empty()
                        && !choices.iter().any(|c| c.get("const").and_then(|x| x.as_str()) == Some(val_s.as_str()))
                    {
                        if let Some(first_c) = choices.first().and_then(|c| c.get("const")).and_then(|x| x.as_str()) {
                            val_s = first_c.to_string();
                        }
                    }
                    if let Ok(vn) = val_s.parse::<u32>() {
                        if vn != cur_wc {
                            let e = patch.entry("wire_count".to_string()).or_insert_with(|| json!({}));
                            if let Some(o) = e.as_object_mut() {
                                o.insert("value".to_string(), json!(vn));
                                o.insert("visible".to_string(), json!(false));
                            }
                        } else {
                            let e = patch.entry("wire_count".to_string()).or_insert_with(|| json!({}));
                            if let Some(o) = e.as_object_mut() {
                                o.insert("visible".to_string(), json!(false));
                            }
                        }
                    } else {
                        let e = patch.entry("wire_count".to_string()).or_insert_with(|| json!({}));
                        if let Some(o) = e.as_object_mut() {
                            o.insert("visible".to_string(), json!(false));
                        }
                    }
                    patch.insert("mil_pin_choice".to_string(), json!({ "visible": true, "value": val_s }));
                    merge_field_choices(&mut patch, "mil_pin_choice", choices, 32);
                } else {
                    patch.insert("mil_pin_choice".to_string(), json!({ "visible": false }));
                    let e = patch.entry("wire_count".to_string()).or_insert_with(|| json!({}));
                    if let Some(o) = e.as_object_mut() {
                        o.insert("visible".to_string(), json!(true));
                    }
                }
            }
        }
        return Ok(Value::Object(patch).to_string());
    }

    let target_harness: Vec<Value> = vals
        .get("target_harness")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let manual_id = vals.get("harness_id").and_then(|v| v.as_str()).unwrap_or("");

    let map = load_harness_records();
    let pmap = if entry == "delete-harness" || entry == "inspect-harness" {
        load_polarity_records()
    } else {
        serde_json::Map::new()
    };
    let mut ids: Vec<String> = map.keys().cloned().collect();
    for k in pmap.keys() {
        if !ids.contains(k) {
            ids.push(k.clone());
        }
    }
    ids.sort();

    let mut patch = serde_json::Map::new();
    let resolved_std = resolve_harness_selection(&target_harness, manual_id, &map);
    let resolved_pol = if resolved_std.is_none() && (entry == "delete-harness" || entry == "inspect-harness") {
        resolve_any_harness_selection(&target_harness, manual_id).and_then(|(hid, rec, is_pol)| {
            if is_pol { Some((hid, rec)) } else { None }
        })
    } else {
        None
    };

    let mut resolved_rec_wire_spec: Option<String> = None;
    let mut should_force_load_edit_values = false;
    if let Some((hid, rec)) = resolved_std {
        let summary = format_harness_summary(&hid, &rec);
        patch.insert("selected_info".to_string(), json!({ "value": summary }));
        if hid.chars().count() <= 120 {
            patch.insert("harness_id".to_string(), json!({ "value": hid }));
        }

        if entry == "edit-harness" {
            // v1.6.0: SolidCraft 0.77.0 fresh-sandbox 대응을 위해 `selected_info` 접두사 기반의
            // 무상태(stateless) 초기/전환 감지를 우선 사용하고, 단위 테스트 등 `selected_info` 부재 시에만
            // `LAST_EDIT_HID` 인프로세스 폴백을 사용합니다.
            thread_local! {
                static LAST_EDIT_HID: std::cell::RefCell<String> = const { std::cell::RefCell::new(String::new()) };
            }
            let sel_info = vals.get("selected_info").and_then(|v| v.as_str()).map(str::trim);
            let expected_prefix = format!("선택됨: {hid} ");
            let switched_hid = LAST_EDIT_HID.with(|cell| {
                let mut cur = cell.borrow_mut();
                let prev_same = *cur == hid;
                *cur = hid.clone();
                match sel_info {
                    Some(si) => !si.starts_with(&expected_prefix),
                    None => !prev_same,
                }
            });
            should_force_load_edit_values = switched_hid || vals.get("wire_family").is_none();
            let set_saved = |p: &mut serde_json::Map<String, Value>, k: &str, v: Value| {
                if should_force_load_edit_values {
                    p.insert(k.to_string(), json!({ "default": v, "value": v }));
                } else {
                    p.insert(k.to_string(), json!({ "default": v }));
                }
            };

            if let Some(sm) = rec.get("sizing_mode").and_then(|v| v.as_str()) {
                if matches!(sm, "wire" | "custom") {
                    set_saved(&mut patch, "sizing_mode", json!(sm));
                }
            }
            if let Some(ws) = rec.get("wire_spec").and_then(|v| v.as_str()) {
                if let Some(rw) = crate::specs::find_wire_resolved(ws) {
                    resolved_rec_wire_spec = Some(rw.id);
                }
            }
            if let Some(cws) = rec.get("custom_wire_spec_id").and_then(|v| v.as_str()).map(str::trim) {
                if !cws.is_empty() && cws.chars().count() <= 48 && !cws.chars().any(|c| c.is_control()) {
                    set_saved(&mut patch, "custom_wire_spec_id", json!(cws));
                }
            }
            if let Some(wc) = rec.get("wire_count").and_then(|v| v.as_u64()) {
                let wc_c = wc.clamp(1, 200);
                set_saved(&mut patch, "wire_count", json!(wc_c));
            }
            if let Some(cod) = rec.get("custom_od_mm").and_then(|v| v.as_f64()) {
                if cod.is_finite() {
                    set_saved(&mut patch, "custom_od_mm", json!(cod.clamp(0.5, 200.0)));
                }
            }
            if let Some(duty) = rec.get("routing_duty").and_then(|v| v.as_str()) {
                if matches!(duty, "fixed" | "flexible" | "radius_mm" | "custom") {
                    set_saved(&mut patch, "routing_duty", json!(duty));
                }
            }
            if let Some(bmo) = rec.get("bend_mult_override").and_then(|v| v.as_f64()) {
                if bmo.is_finite() && bmo >= 1.0 {
                    set_saved(&mut patch, "bend_mult_override", json!(bmo.clamp(1.0, 30.0)));
                }
            }
            if let Some(brm) = rec.get("bend_radius_mm").and_then(|v| v.as_f64()) {
                if brm.is_finite() && brm >= 2.0 {
                    set_saved(&mut patch, "bend_radius_mm", json!(brm.clamp(2.0, 500.0)));
                }
            }
            if let Some(hs) = rec.get("harness_style").and_then(|v| v.as_str()) {
                if matches!(hs, "solid" | "tube") {
                    set_saved(&mut patch, "harness_style", json!(hs));
                }
            }
            if let Some(tw) = rec.get("tube_wall_mm").and_then(|v| v.as_f64()) {
                if tw.is_finite() {
                    set_saved(&mut patch, "tube_wall_mm", json!(tw.clamp(0.2, 20.0)));
                }
            }
            if let Some(sj) = rec.get("strip_jacket").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "strip_jacket", json!(sj));
            }
            if let Some(asl) = rec.get("auto_strip_length").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "auto_strip_length", json!(asl));
            }
            if let Some(ss) = rec.get("strip_start_mm").and_then(|v| v.as_f64()) {
                if ss.is_finite() {
                    set_saved(&mut patch, "strip_start_mm", json!(ss.clamp(0.0, 500.0)));
                }
            }
            if let Some(se) = rec.get("strip_end_mm").and_then(|v| v.as_f64()) {
                if se.is_finite() {
                    set_saved(&mut patch, "strip_end_mm", json!(se.clamp(0.0, 500.0)));
                }
            }
            if let Some(jw) = rec.get("jacket_wall_mm").and_then(|v| v.as_f64()) {
                if jw.is_finite() {
                    set_saved(&mut patch, "jacket_wall_mm", json!(jw.clamp(0.2, 15.0)));
                }
            }
            if let Some(sp) = rec.get("strip_spread_mm").and_then(|v| v.as_f64()) {
                if sp.is_finite() {
                    set_saved(&mut patch, "strip_spread_mm", json!(sp.clamp(0.0, 50.0)));
                }
            }
            if let Some(jc) = rec.get("jacket_color").and_then(|v| v.as_str()) {
                if let Some(norm_jc) = normalize_swatch_color(jc) {
                    set_saved(&mut patch, "jacket_color", json!(norm_jc));
                }
            }
            if let Some(ac) = rec.get("assign_colors").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "assign_colors", json!(ac));
            }
            if let Some(tf) = rec.get("terminal_finish").and_then(|v| v.as_str()) {
                if matches!(
                    tf,
                    "none" | "ferrule" | "pin_terminal" | "ring_terminal" | "fork_terminal" | "bare_copper" | "crimp_sleeve" | "vg95234_straight" | "vg95234_angle90"
                    | "conn_m12" | "conn_molex" | "conn_jst" | "conn_xt30" | "conn_xt60" | "conn_xt90" | "conn_dsub" | "conn_anderson" | "conn_superseal"
                    | "conn_mil38999" | "conn_mil26482" | "conn_mil5015" | "conn_microd"
                ) {
                    set_saved(&mut patch, "terminal_finish", json!(tf));
                }
            }
            if let Some(te) = rec.get("terminal_end_finish").and_then(|v| v.as_str()) {
                if matches!(
                    te,
                    "same" | "none" | "ferrule" | "pin_terminal" | "ring_terminal" | "fork_terminal" | "bare_copper" | "crimp_sleeve" | "vg95234_straight" | "vg95234_angle90"
                    | "conn_m12" | "conn_molex" | "conn_jst" | "conn_xt30" | "conn_xt60" | "conn_xt90" | "conn_dsub" | "conn_anderson" | "conn_superseal"
                    | "conn_mil38999" | "conn_mil26482" | "conn_mil5015" | "conn_microd"
                ) {
                    set_saved(&mut patch, "terminal_end_finish", json!(te));
                }
            }
            if let Some(bs) = rec.get("ring_bolt_size").and_then(|v| v.as_str()) {
                if matches!(bs, "auto" | "M3" | "M4" | "M5" | "M6" | "M8" | "M10" | "M12" | "M16") {
                    set_saved(&mut patch, "ring_bolt_size", json!(bs));
                }
            }
            if let Some(to) = rec.get("terminal_orient").and_then(|v| v.as_str()) {
                if matches!(to, "auto" | "rotate90") {
                    set_saved(&mut patch, "terminal_orient", json!(to));
                }
            }
            if let Some(ta) = rec.get("terminal_anchor").and_then(|v| v.as_str()) {
                if matches!(ta, "bolt_center" | "wire_tip") {
                    set_saved(&mut patch, "terminal_anchor", json!(ta));
                }
            }
            if let Some(tl) = rec.get("terminal_length_mm").and_then(|v| v.as_f64()) {
                if tl.is_finite() {
                    set_saved(&mut patch, "terminal_length_mm", json!(tl.clamp(2.0, 50.0)));
                }
            }
            if let Some(ts) = rec.get("terminal_straight_mm").and_then(|v| v.as_f64()) {
                if ts.is_finite() {
                    set_saved(&mut patch, "terminal_straight_mm", json!(ts.clamp(0.0, 50.0)));
                }
            }
            if let Some(es) = rec.get("end_slack_mm").and_then(|v| v.as_f64()) {
                if es.is_finite() {
                    set_saved(&mut patch, "end_slack_mm", json!(es.clamp(0.0, 500.0)));
                }
            }
            if let Some(tl_tgt) = rec.get("target_length_mm").and_then(|v| v.as_f64()) {
                if tl_tgt.is_finite() && tl_tgt >= 1.0 {
                    set_saved(&mut patch, "target_length_mm", json!(tl_tgt.clamp(1.0, 10000.0)));
                }
            }
            if let Some(cl) = rec.get("add_clamps").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "add_clamps", json!(cl));
            }
            if let Some(cm) = rec.get("clamp_mode").and_then(|v| v.as_str()) {
                if matches!(cm, "ends" | "ends_and_mid" | "pitch") {
                    set_saved(&mut patch, "clamp_mode", json!(cm));
                }
            }
            if let Some(cw) = rec.get("clamp_width_mm").and_then(|v| v.as_f64()) {
                if cw.is_finite() {
                    set_saved(&mut patch, "clamp_width_mm", json!(cw.clamp(2.0, 100.0)));
                }
            }
            if let Some(ct) = rec.get("clamp_thickness_mm").and_then(|v| v.as_f64()) {
                if ct.is_finite() {
                    set_saved(&mut patch, "clamp_thickness_mm", json!(ct.clamp(0.5, 30.0)));
                }
            }
            if let Some(sd) = rec.get("sag_dir_mode").and_then(|v| v.as_str()) {
                if matches!(
                    sd,
                    "nz" | "pz" | "px" | "nx" | "py" | "ny" | "ref_pick" | "ref_pick_flip"
                ) {
                    set_saved(&mut patch, "sag_dir_mode", json!(sd));
                }
            }
            if let Some(oc_flag) = rec.get("own_component").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "own_component", json!(oc_flag));
            }
            if let Some(hh) = rec.get("hide_helper_sketches").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "hide_helper_sketches", json!(hh));
            }
            if let Some(gb) = rec.get("group_bodies").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "group_bodies", json!(gb));
            }
            if let Some(gt) = rec.get("group_timeline").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "group_timeline", json!(gt));
            }
            if let Some(ms) = rec.get("add_marker_sleeves").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "add_marker_sleeves", json!(ms));
            }
            if let Some(ao) = rec.get("avoid_obstacles").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "avoid_obstacles", json!(ao));
            }
            if let Some(om) = rec.get("obstacle_mode").and_then(|v| v.as_str()) {
                if matches!(om, "gravity_flush" | "avoid_only" | "ignore_gravity") {
                    set_saved(&mut patch, "obstacle_mode", json!(om));
                }
            }
            if let Some(gd) = rec.get("gravity_dir").and_then(|v| v.as_str()) {
                if matches!(gd, "nz" | "pz" | "ny" | "py" | "nx" | "px") {
                    set_saved(&mut patch, "gravity_dir", json!(gd));
                }
            }
            if let Some(oc) = rec.get("obstacle_clearance_mm").and_then(|v| v.as_f64()) {
                if oc.is_finite() {
                    set_saved(&mut patch, "obstacle_clearance_mm", json!(oc.clamp(0.0, 30.0)));
                }
            }
            if let Some(so) = rec.get("start_term_offset_mm").and_then(|v| v.as_f64()) {
                if so.is_finite() {
                    set_saved(&mut patch, "start_term_offset_mm", json!(so.clamp(-2000.0, 2000.0)));
                }
            }
            if let Some(eo) = rec.get("end_term_offset_mm").and_then(|v| v.as_f64()) {
                if eo.is_finite() {
                    set_saved(&mut patch, "end_term_offset_mm", json!(eo.clamp(-2000.0, 2000.0)));
                }
            }
            if let Some(s) = rec.get("start_term_orient").and_then(|v| v.as_str()).filter(|s| !s.is_empty()) {
                set_saved(&mut patch, "start_term_orient", json!(s));
            }
            if let Some(a) = rec.get("start_term_angle_deg").and_then(|v| v.as_f64()).filter(|v| v.is_finite()) {
                set_saved(&mut patch, "start_term_angle_deg", json!(a));
            }
            if let Some(fl) = rec.get("start_flip_face").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "start_flip_face", json!(fl));
            }
            if let Some(s) = rec.get("end_term_orient").and_then(|v| v.as_str()).filter(|s| !s.is_empty()) {
                set_saved(&mut patch, "end_term_orient", json!(s));
            }
            if let Some(a) = rec.get("end_term_angle_deg").and_then(|v| v.as_f64()).filter(|v| v.is_finite()) {
                set_saved(&mut patch, "end_term_angle_deg", json!(a));
            }
            if let Some(fl) = rec.get("end_flip_face").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "end_flip_face", json!(fl));
            }
            if let Some(ab) = rec.get("auto_bend_radius").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "auto_bend_radius", json!(ab));
            }
            if let Some(g) = rec.get("start_conn_gender").and_then(|v| v.as_str()).filter(|s| matches!(*s, "auto" | "male" | "female")) {
                set_saved(&mut patch, "start_conn_gender", json!(g));
            }
            if let Some(g) = rec.get("end_conn_gender").and_then(|v| v.as_str()).filter(|s| matches!(*s, "auto" | "male" | "female")) {
                set_saved(&mut patch, "end_conn_gender", json!(g));
            }
            if let Some(tp) = rec.get("twin_polarized_no_jacket").and_then(|v| v.as_bool()) {
                set_saved(&mut patch, "twin_polarized_no_jacket", json!(tp));
            }
            if let Some(dn) = rec.get("display_name").and_then(|v| v.as_str()).filter(|s| !s.is_empty()) {
                set_saved(&mut patch, "custom_name", json!(dn));
            }
            let saved_vg_kind = infer_saved_vg_conn_kind(&rec);
            let saved_s_vg_kind = rec
                .get("start_vg_conn_kind")
                .or_else(|| rec.get("vg95234_start_kind"))
                .and_then(|v| v.as_str())
                .and_then(normalize_vg_kind)
                .unwrap_or(saved_vg_kind);
            let saved_e_vg_kind = rec
                .get("end_vg_conn_kind")
                .or_else(|| rec.get("vg95234_end_kind"))
                .and_then(|v| v.as_str())
                .and_then(normalize_vg_kind)
                .unwrap_or(saved_vg_kind);
            set_saved(&mut patch, "start_vg_conn_kind", json!(saved_s_vg_kind));
            set_saved(&mut patch, "end_vg_conn_kind", json!(saved_e_vg_kind));
            if let Some(sh) = rec
                .get("vg_shell_size")
                .or_else(|| rec.get("vg95234_start_shell"))
                .or_else(|| rec.get("vg95234_end_shell"))
                .and_then(|v| v.as_str())
                .filter(|s| !s.is_empty())
            {
                set_saved(&mut patch, "vg_shell_size", json!(sh));
            }
            if let Some(wc) = rec.get("wire_count").and_then(|v| v.as_u64()) {
                set_saved(&mut patch, "mil_pin_choice", json!(wc.max(1).to_string()));
            }
        }
    } else if let Some((hid, rec)) = resolved_pol {
        let summary = format_polarity_summary(&hid, &rec);
        patch.insert("selected_info".to_string(), json!({ "value": summary }));
        if hid.chars().count() <= 120 {
            patch.insert("harness_id".to_string(), json!({ "value": hid }));
        }
    } else if !target_harness.is_empty() {
        let clicked = target_harness[0]
            .get("body")
            .or_else(|| target_harness[0].get("name"))
            .and_then(|v| v.as_str())
            .unwrap_or("(선택항목)");
        let list_hint = if ids.is_empty() {
            "저장된 하네스 없음".to_string()
        } else {
            format!("저장됨: {}", ids.join(", "))
        };
        patch.insert(
            "selected_info".to_string(),
            json!({ "value": sanitize_dialog_text(&format!("'{clicked}'는 저장된 하네스가 아닙니다 ({list_hint})"), 260) }),
        );
    } else {
        let msg = if ids.is_empty() {
            "저장된 하네스가 없습니다. 먼저 하네스를 생성해 주세요.".to_string()
        } else {
            format!("뷰포트에서 하네스를 클릭해 선택하세요 | 저장됨 ({}개): {}", ids.len(), ids.join(", "))
        };
        patch.insert(
            "selected_info".to_string(),
            json!({ "value": sanitize_dialog_text(&msg, 260) }),
        );
    }

    let extra_map = if entry == "delete-harness" || entry == "inspect-harness" {
        Some(&pmap)
    } else {
        None
    };
    let choices = build_harness_dropdown_choices(&map, extra_map, manual_id, 120);
    merge_field_choices(&mut patch, "harness_id", choices, 120);
    if entry == "edit-harness" {
        let _ = crate::specs::apply_wire_family_dialog_patch_with_connectors(
            &mut patch,
            &vals,
            resolved_rec_wire_spec.as_deref(),
            should_force_load_edit_values,
        );
        let s_fin_ed = patch
            .get("terminal_finish")
            .and_then(|v| v.get("value").or_else(|| v.get("default")))
            .and_then(|v| v.as_str())
            .or_else(|| vals.get("terminal_finish").and_then(|v| v.as_str()))
            .unwrap_or("none")
            .to_string();
        let e_fin_ed = patch
            .get("terminal_end_finish")
            .and_then(|v| v.get("value").or_else(|| v.get("default")))
            .and_then(|v| v.as_str())
            .or_else(|| vals.get("terminal_end_finish").and_then(|v| v.as_str()))
            .unwrap_or("same")
            .to_string();
        let spec_ed = patch
            .get("wire_spec")
            .and_then(|v| v.get("value").or_else(|| v.get("default")))
            .and_then(|v| v.as_str())
            .or_else(|| resolved_rec_wire_spec.as_deref())
            .or_else(|| vals.get("wire_spec").and_then(|v| v.as_str()))
            .unwrap_or("kiv_1.5sq")
            .to_string();
        let core_od_ed = find_wire_resolved(&spec_ed).map(|w| w.od_mm).unwrap_or(2.8);
        let area_ed = estimate_area_sq(&spec_ed, core_od_ed);
        crate::specs::apply_terminal_bolt_dialog_patch(
            &mut patch,
            &vals,
            area_ed,
            core_od_ed,
            &s_fin_ed,
            &e_fin_ed,
        );
        // v1.39.0: edit-harness 군용 5종 커넥터 쉘별 핀수/배열 드롭다운(`mil_pin_choice`) 동적 필터링 + `wire_count` 동기화
        let eff_e_fin_ed = resolve_effective_end_finish(&s_fin_ed, &e_fin_ed);
        if let Some(mil_fam_ed) = crate::specs::active_military_family(&s_fin_ed, eff_e_fin_ed) {
            let sh_ed = if matches!(mil_fam_ed, "vg95234" | "vg95234_straight" | "vg95234_angle90") {
                patch
                    .get("vg_shell_size")
                    .and_then(|v| v.get("value").or_else(|| v.get("default")))
                    .and_then(|v| v.as_str())
                    .or_else(|| vals.get("vg_shell_size").and_then(|v| v.as_str()))
                    .unwrap_or("auto")
                    .to_string()
            } else {
                "auto".to_string()
            };
            let choices = crate::specs::military_pin_choices_for(mil_fam_ed, &sh_ed);
            let cur_choice = if should_force_load_edit_values {
                patch
                    .get("mil_pin_choice")
                    .and_then(|v| v.get("value").or_else(|| v.get("default")))
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string()
            } else {
                vals.get("mil_pin_choice").and_then(|v| v.as_str()).unwrap_or("").to_string()
            };
            let cur_wc = patch
                .get("wire_count")
                .and_then(|v| v.get("value").or_else(|| v.get("default")))
                .and_then(|v| v.as_u64())
                .or_else(|| vals.get("wire_count").and_then(|v| v.as_u64()))
                .unwrap_or(1)
                .max(1) as u32;
            let target_n = crate::specs::parse_mil_pin_choice(&cur_choice).unwrap_or(cur_wc);
            let mut val_s = target_n.to_string();
            if !choices.is_empty()
                && !choices.iter().any(|c| c.get("const").and_then(|x| x.as_str()) == Some(val_s.as_str()))
            {
                if let Some(first_c) = choices.first().and_then(|c| c.get("const")).and_then(|x| x.as_str()) {
                    val_s = first_c.to_string();
                }
            }
            if let Ok(vn) = val_s.parse::<u32>() {
                if vn != cur_wc {
                    let e = patch.entry("wire_count".to_string()).or_insert_with(|| json!({}));
                    if let Some(o) = e.as_object_mut() {
                        o.insert("value".to_string(), json!(vn));
                        o.insert("visible".to_string(), json!(false));
                    }
                } else {
                    let e = patch.entry("wire_count".to_string()).or_insert_with(|| json!({}));
                    if let Some(o) = e.as_object_mut() {
                        o.insert("visible".to_string(), json!(false));
                    }
                }
            } else {
                let e = patch.entry("wire_count".to_string()).or_insert_with(|| json!({}));
                if let Some(o) = e.as_object_mut() {
                    o.insert("visible".to_string(), json!(false));
                }
            }
            patch.insert("mil_pin_choice".to_string(), json!({ "visible": true, "value": val_s }));
            merge_field_choices(&mut patch, "mil_pin_choice", choices, 32);
        } else {
            patch.insert("mil_pin_choice".to_string(), json!({ "visible": false }));
            let e = patch.entry("wire_count".to_string()).or_insert_with(|| json!({}));
            if let Some(o) = e.as_object_mut() {
                o.insert("visible".to_string(), json!(true));
            }
        }
    }

    Ok(Value::Object(patch).to_string())
}

fn build_inspect_card(hid: &str, rec: &Value, is_pol: bool) -> Value {
    let summary = if is_pol {
        format_polarity_summary(hid, rec)
    } else {
        format_harness_summary(hid, rec)
    };
    let spec = if is_pol {
        rec.get("wire_spec")
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("polarity_split")
    } else {
        rec.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("custom")
    };
    let spec_lbl = if is_pol {
        let j_od = rec.get("jacket_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let c_od = rec.get("core_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        if rec.get("plus").is_some() || rec.get("minus").is_some() {
            format!("극성분리(+/-) Ø{j_od:.1}/Ø{c_od:.1}")
        } else {
            format!("분기심선 Ø{c_od:.1}")
        }
    } else {
        find_wire_resolved(spec)
            .map(|w| w.label)
            .unwrap_or_else(|| spec.to_string())
    };
    let cnt = if is_pol {
        if rec.get("plus").is_some() && rec.get("minus").is_some() { 2 } else { 1 }
    } else {
        rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1)
    };
    let od = if is_pol {
        rec.get("jacket_od_mm")
            .or_else(|| rec.get("core_od_mm"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0)
    } else {
        rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0)
    };
    let len = if is_pol {
        let p_len = rec.pointer("/plus/length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let m_len = rec.pointer("/minus/length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let direct = rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        if p_len + m_len > 0.0 { p_len.max(m_len) } else { direct }
    } else {
        rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0)
    };
    let cut = if is_pol {
        let p_len = rec.pointer("/plus/length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let m_len = rec.pointer("/minus/length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let direct = rec.get("estimated_cut_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        if p_len + m_len > 0.0 { p_len + m_len } else if direct > 0.0 { direct } else { len }
    } else {
        rec.get("estimated_cut_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0)
    };
    let strip_on = rec.get("strip_jacket").and_then(|v| v.as_bool()).unwrap_or(false);
    let strip_txt = if strip_on {
        let ss = rec.get("strip_start_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let se = rec.get("strip_end_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        format!("{ss:.0}mm / {se:.0}mm")
    } else {
        "없음".to_string()
    };
    let tf = rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let te = rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
    let bolt = rec.get("ring_bolt_size").and_then(|v| v.as_str()).unwrap_or("auto");
    let core_od = rec.get("single_core_od_mm").and_then(|v| v.as_f64()).unwrap_or(od);
    let area = estimate_area_sq(spec, core_od);
    let eff_end = resolve_effective_end_finish(tf, te);
    let term_txt = if tf == "none" && eff_end == "none" {
        "없음".to_string()
    } else if tf == eff_end {
        format_terminal_label(tf, area, core_od, bolt)
    } else {
        format!(
            "{} / {}",
            format_terminal_label(tf, area, core_od, bolt),
            format_terminal_label(eff_end, area, core_od, bolt)
        )
    };
    let sleeves_txt = rec
        .get("sleeves")
        .and_then(|v| v.as_array())
        .filter(|a| !a.is_empty())
        .map(|a| {
            let names: Vec<String> = a
                .iter()
                .map(|s| {
                    let lbl = s.get("label").and_then(|v| v.as_str()).unwrap_or("피복");
                    let s0 = s.get("start_pct").and_then(|v| v.as_f64()).unwrap_or(0.0);
                    let s1 = s.get("end_pct").and_then(|v| v.as_f64()).unwrap_or(100.0);
                    format!("{lbl}({s0:.0}~{s1:.0}%)")
                })
                .collect();
            format!("{}개 [{}]", a.len(), names.join(", "))
        })
        .unwrap_or_else(|| "없음".to_string());
    let status = rec.get("overall_status").and_then(|v| v.as_str()).unwrap_or("PASS");

    json!({
        "하네스": hid,
        "구분": if is_pol { "극성 배선" } else { "표준 하네스" },
        "규격": format!("{spec_lbl} × {cnt}심"),
        "외경": format!("Ø{od:.2} mm"),
        "실측길이": format!("{len:.1} mm"),
        "예상절단": format!("{cut:.1} mm"),
        "탈피": strip_txt,
        "단자": term_txt,
        "보호피복": sleeves_txt,
        "판정": status,
        "요약": summary
    })
}

fn inspect_harness_entry(p: &InspectHarnessParams) -> Result<String, PluginError> {
    if let Some((hid, rec, is_pol)) = resolve_any_harness_selection(&p.target_harness, &p.harness_id) {
        let card = build_inspect_card(&hid, &rec, is_pol);
        let summary = card["요약"].as_str().unwrap_or("").to_string();
        log_msg(Level::Info, &format!("[Harness-Inspect] {summary}"));
        return Ok(card.to_string());
    }
    let id_trim = p.harness_id.trim();
    if !id_trim.is_empty() {
        return Err(invalid_input(
            "harness_id",
            format!("저장된 하네스 ID를 찾을 수 없습니다: {id_trim}"),
        ));
    }
    let map = load_harness_records();
    let pmap = load_polarity_records();
    let mut ids: Vec<String> = map.keys().cloned().collect();
    for k in pmap.keys() {
        if !ids.contains(k) {
            ids.push(k.clone());
        }
    }
    ids.sort();
    let cards: Vec<Value> = ids
        .iter()
        .filter_map(|hid| {
            if let Some(rec) = map.get(hid) {
                Some(build_inspect_card(hid, rec, false))
            } else {
                pmap.get(hid).map(|rec| build_inspect_card(hid, rec, true))
            }
        })
        .collect();
    log_msg(
        Level::Info,
        &format!(
            "[Harness-Inspect] 총 {}개 하네스 (표준 {}, 극성 {}): {}",
            ids.len(),
            map.len(),
            pmap.len(),
            ids.join(", ")
        ),
    );
    Ok(json!({
        "총개수": ids.len(),
        "목록": cards,
        "안내": "특정 케이블을 클릭하거나 ID를 선택하면 해당 케이블 요약 카드만 표시됩니다."
    })
    .to_string())
}

/// v1.3.7: 특정 하네스의 DRC 마커 구체(`DRC_{hid}_*`)를 타임라인/바디에서 정리합니다.
pub(crate) fn cleanup_drc_markers_for_harness(
    hid: &str,
    saved_bodies: &[String],
    saved_features: &[u64],
    doc_snap: Option<&Value>,
) -> (usize, Vec<String>) {
    let mut del_feats: Vec<u64> = Vec::new();
    let mut del_bodies: Vec<String> = Vec::new();
    for &f in saved_features {
        push_unique_u64(&mut del_feats, f);
    }
    for b in saved_bodies {
        if !b.is_empty() && !del_bodies.contains(b) {
            del_bodies.push(b.clone());
        }
    }
    let pfx = format!("DRC_{hid}_");
    let own_doc;
    let doc_ref = match doc_snap {
        Some(d) => Some(d),
        None => {
            own_doc = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
            own_doc.as_ref()
        }
    };
    if let Some(doc) = doc_ref {
        if let Some(tl) = doc.get("timeline").and_then(|v| v.as_array()) {
            for item in tl {
                let Some(fid) = item.get("id").or_else(|| item.get("feature")).and_then(|v| v.as_u64()) else {
                    continue;
                };
                let nm = item.get("name").and_then(|v| v.as_str()).unwrap_or("");
                let cb_hit = item
                    .get("created_bodies")
                    .and_then(|v| v.as_array())
                    .is_some_and(|arr| arr.iter().filter_map(|x| x.as_str()).any(|b| b.starts_with(&pfx)));
                if nm.starts_with(&pfx) || cb_hit {
                    push_unique_u64(&mut del_feats, fid);
                }
            }
        }
        if let Some(bs) = doc.get("bodies").and_then(|v| v.as_array()) {
            for b in bs {
                if let Some(bn) = b.as_str().or_else(|| b.get("name").and_then(|n| n.as_str())) {
                    if bn.starts_with(&pfx) && !del_bodies.iter().any(|x| x == bn) {
                        del_bodies.push(bn.to_string());
                    }
                }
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
    let mut removed_bodies: Vec<String> = Vec::new();
    if !del_bodies.is_empty() {
        // timeline.delete / 선행 cleanup_old_harness_ex로 이미 사라진 바디는 solid.remove 재호출 생략
        let live_set: Option<HashSet<String>> = run_cmd(
            "document.inspect",
            json!({ "bodies": "names" }),
        )
        .ok()
        .and_then(|d| {
            d.get("bodies").and_then(|v| v.as_array()).map(|arr| {
                arr.iter()
                    .filter_map(|x| x.as_str().or_else(|| x.get("name").and_then(|n| n.as_str())).map(String::from))
                    .collect()
            })
        });
        let survivors: Vec<String> = match live_set {
            Some(ref live) => del_bodies.iter().filter(|b| live.contains(b.as_str())).cloned().collect(),
            None if feats_deleted == 0 => del_bodies.clone(),
            None => Vec::new(),
        };
        if !survivors.is_empty() && run_cmd("solid.remove", json!({ "bodies": survivors })).is_ok() {
            removed_bodies = survivors;
        }
    }
    (feats_deleted, removed_bodies)
}

/// v1.3.7: 삭제된 하네스의 DRC 마커 구체(`DRC_{hid}_*`) 및 고아 마커 구체(`WH_Preview*`, `WH_EditPt*`, `WH_DelPt`, 미소속 `DRC_*`)를 일괄 정리합니다.
fn cleanup_orphan_marker_spheres(
    deleted_ids: &[String],
    remaining_ids: &HashSet<String>,
    saved_marker_bodies: &[String],
    saved_marker_features: &[u64],
    sweep_temp_markers: bool,
    doc_snap: Option<&Value>,
) -> (usize, Vec<String>) {
    cleanup_orphan_marker_spheres_ex(
        deleted_ids,
        remaining_ids,
        saved_marker_bodies,
        saved_marker_features,
        sweep_temp_markers,
        sweep_temp_markers,
        doc_snap,
    )
}

fn cleanup_orphan_marker_spheres_ex(
    deleted_ids: &[String],
    remaining_ids: &HashSet<String>,
    saved_marker_bodies: &[String],
    saved_marker_features: &[u64],
    sweep_temp_markers: bool,
    sweep_harness_prefixes: bool,
    doc_snap: Option<&Value>,
) -> (usize, Vec<String>) {
    let mut del_feats: Vec<u64> = Vec::new();
    let mut del_bodies: Vec<String> = Vec::new();
    for &f in saved_marker_features {
        push_unique_u64(&mut del_feats, f);
    }
    for b in saved_marker_bodies {
        if !b.is_empty() && !del_bodies.contains(b) {
            del_bodies.push(b.clone());
        }
    }
    let is_numbered_plugin_prefix = |nm: &str, pfx: &str| -> bool {
        if let Some(rest) = nm.strip_prefix(pfx) {
            let digits = rest.chars().take_while(|c| c.is_ascii_digit()).count();
            digits > 0 && rest.as_bytes().get(digits) == Some(&b'_')
        } else {
            false
        }
    };
    let is_target_marker_name = |nm: &str| -> bool {
        if nm.starts_with("DRC_") {
            // 삭제 대상 하네스 소속이거나, 남아있는 하네스 목록 어디에도 속하지 않는 고아 DRC 구체는 삭제
            if deleted_ids.iter().any(|id| nm.starts_with(&format!("DRC_{id}_"))) {
                return true;
            }
            if remaining_ids.is_empty() {
                return true;
            }
            return !remaining_ids.iter().any(|id| nm.starts_with(&format!("DRC_{id}_")));
        }
        // 특정 삭제 하네스 ID로 생성된 잔여 피복/타이/리브 스케치·바디 정리 (예: H_R1_CableTie_R2_1_HeadSk)
        if deleted_ids.iter().any(|id| nm.starts_with(&format!("{id}_"))) {
            return true;
        }
        // 미소속 잔여 H_R<숫자>_* 스케치·바디도 정리 (다른 살아 있는 하네스 소속은 보호)
        if is_numbered_plugin_prefix(nm, "H_R") {
            let belongs_to_live = remaining_ids.iter().any(|id| nm.starts_with(&format!("{id}_")));
            if !belongs_to_live {
                return true;
            }
        }
        if sweep_temp_markers {
            return nm.starts_with("WH_PreviewPt")
                || nm.starts_with("WH_PreviewMove")
                || nm.starts_with("WH_EditPt")
                || nm == "WH_DelPt"
                || nm.starts_with("WH_DelPt_")
                || (sweep_harness_prefixes
                    && (is_numbered_plugin_prefix(nm, "Harness3D_R")
                        || is_numbered_plugin_prefix(nm, "Harness_R")))
                || nm.contains("_TermMk")
                || nm.contains("_GuideMk")
                || nm.contains("_MateMk")
                || nm.contains("_PortMk");
        }
        false
    };
    let own_doc;
    let doc_ref = match doc_snap {
        Some(d) => Some(d),
        None => {
            own_doc = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
            own_doc.as_ref()
        }
    };
    if let Some(doc) = doc_ref {
        if let Some(tl) = doc.get("timeline").and_then(|v| v.as_array()) {
            for item in tl {
                let Some(fid) = item.get("id").or_else(|| item.get("feature")).and_then(|v| v.as_u64()) else {
                    continue;
                };
                let nm = item.get("name").and_then(|v| v.as_str()).unwrap_or("");
                let cb_hit = item
                    .get("created_bodies")
                    .and_then(|v| v.as_array())
                    .is_some_and(|arr| arr.iter().filter_map(|x| x.as_str()).any(is_target_marker_name));
                if is_target_marker_name(nm) || cb_hit {
                    push_unique_u64(&mut del_feats, fid);
                }
            }
        }
        if let Some(sks) = doc.get("sketches").and_then(|v| v.as_array()) {
            for sk in sks {
                if let Some(sid) = sk.get("id").and_then(|v| v.as_u64()) {
                    let nm = sk.get("name").and_then(|v| v.as_str()).unwrap_or("");
                    if is_target_marker_name(nm) {
                        push_unique_u64(&mut del_feats, sid);
                    }
                }
            }
        }
        if let Some(bs) = doc.get("bodies").and_then(|v| v.as_array()) {
            for b in bs {
                if let Some(bn) = b.as_str().or_else(|| b.get("name").and_then(|n| n.as_str())) {
                    if is_target_marker_name(bn) && !del_bodies.iter().any(|x| x == bn) {
                        del_bodies.push(bn.to_string());
                    }
                }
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
    let mut removed_bodies: Vec<String> = Vec::new();
    if !del_bodies.is_empty() {
        // timeline.delete / 선행 cleanup_old_harness_ex로 이미 사라진 바디는 solid.remove 재호출 생략
        let live_set: Option<HashSet<String>> = run_cmd(
            "document.inspect",
            json!({ "bodies": "names" }),
        )
        .ok()
        .and_then(|d| {
            d.get("bodies").and_then(|v| v.as_array()).map(|arr| {
                arr.iter()
                    .filter_map(|x| x.as_str().or_else(|| x.get("name").and_then(|n| n.as_str())).map(String::from))
                    .collect()
            })
        });
        let survivors: Vec<String> = match live_set {
            Some(ref live) => del_bodies.iter().filter(|b| live.contains(b.as_str())).cloned().collect(),
            None if feats_deleted == 0 => del_bodies.clone(),
            None => Vec::new(),
        };
        if !survivors.is_empty() && run_cmd("solid.remove", json!({ "bodies": survivors })).is_ok() {
            removed_bodies = survivors;
        }
    }
    (feats_deleted, removed_bodies)
}

fn delete_harness_entry(p: &DeleteHarnessParams) -> Result<String, PluginError> {
    let in_preview = is_preview_mode();
    let empty_bodies: HashSet<&str> = HashSet::new();
    let empty_feats: HashSet<u64> = HashSet::new();

    if p.delete_all_harnesses {
        let hmap = load_harness_records();
        let pmap = load_polarity_records();
        let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
        let mut deleted_ids: Vec<String> = Vec::new();
        let mut total_feats = 0usize;
        let mut total_fallback_bodies: Vec<String> = Vec::new();
        let mut saved_mb: Vec<String> = Vec::new();
        let mut saved_mf: Vec<u64> = Vec::new();
        let mut h_patch = serde_json::Map::new();
        let mut p_patch = serde_json::Map::new();

        for (hid, rec) in &hmap {
            if let Some(arr) = rec.get("drc_marker_bodies").and_then(|v| v.as_array()) {
                for b in arr.iter().filter_map(|x| x.as_str()) { saved_mb.push(b.to_string()); }
            }
            if let Some(arr) = rec.get("drc_marker_features").and_then(|v| v.as_array()) {
                for f in arr.iter().filter_map(|x| x.as_u64()) { saved_mf.push(f); }
            }
            let (_, fcnt, rb) = cleanup_old_harness_ex(
                rec,
                u64::MAX,
                &empty_bodies,
                &empty_feats,
                p.delete_source_sketch,
                doc_snap.as_ref(),
            );
            total_feats += fcnt;
            total_fallback_bodies.extend(rb);
            deleted_ids.push(hid.clone());
            h_patch.insert(hid.clone(), Value::Null);
        }
        for (hid, rec) in &pmap {
            if let Some(arr) = rec.get("drc_marker_bodies").and_then(|v| v.as_array()) {
                for b in arr.iter().filter_map(|x| x.as_str()) { saved_mb.push(b.to_string()); }
            }
            if let Some(arr) = rec.get("drc_marker_features").and_then(|v| v.as_array()) {
                for f in arr.iter().filter_map(|x| x.as_u64()) { saved_mf.push(f); }
            }
            let (_, fcnt, rb) = cleanup_old_harness_ex(
                rec,
                u64::MAX,
                &empty_bodies,
                &empty_feats,
                p.delete_source_sketch,
                doc_snap.as_ref(),
            );
            total_feats += fcnt;
            total_fallback_bodies.extend(rb);
            deleted_ids.push(hid.clone());
            p_patch.insert(hid.clone(), Value::Null);
        }
        let empty_rem: HashSet<String> = HashSet::new();
        let (mk_feats, mk_bodies) = cleanup_orphan_marker_spheres(
            &deleted_ids,
            &empty_rem,
            &saved_mb,
            &saved_mf,
            true,
            None,
        );
        total_feats += mk_feats;
        for b in mk_bodies {
            if !total_fallback_bodies.contains(&b) {
                total_fallback_bodies.push(b);
            }
        }
        if hmap.is_empty() && pmap.is_empty() && mk_feats == 0 && total_fallback_bodies.is_empty() {
            return Err(invalid_input(
                "delete_all_harnesses",
                "삭제할 저장된 하네스나 잔여 마커 구체가 없습니다.",
            ));
        }
        deleted_ids.sort();
        if !in_preview {
            let mut root = serde_json::Map::new();
            if !h_patch.is_empty() {
                root.insert("harnesses".to_string(), Value::Object(h_patch));
            }
            if !p_patch.is_empty() {
                root.insert("polarity_harnesses".to_string(), Value::Object(p_patch));
            }
            let mut c_patch = serde_json::Map::new();
            for did in &deleted_ids {
                c_patch.insert(format!("{did}_S"), Value::Null);
                c_patch.insert(format!("{did}_E"), Value::Null);
            }
            if !c_patch.is_empty() {
                root.insert("connectors".to_string(), Value::Object(c_patch));
            }
            if !root.is_empty() {
                let _ = run_cmd("storage.patch", json!({ "patch": Value::Object(root) }));
            }
        }
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Delete] 전체 삭제 완료 ({}개): {} | 타임라인 삭제 {}개, 폴백 바디 삭제 {}개",
                deleted_ids.len(),
                deleted_ids.join(", "),
                total_feats,
                total_fallback_bodies.len()
            ),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "delete_all_harnesses",
            "deleted_ids": deleted_ids,
            "deleted_features_count": total_feats,
            "removed_bodies": total_fallback_bodies
        })
        .to_string());
    }

    let (hid, rec, is_pol) = resolve_any_harness_selection(&p.target_harness, &p.harness_id)
        .ok_or_else(|| {
            let hmap = load_harness_records();
            let pmap = load_polarity_records();
            let mut ids: Vec<String> = hmap.keys().chain(pmap.keys()).cloned().collect();
            ids.sort();
            ids.dedup();
            let hint = if ids.is_empty() {
                "저장된 하네스가 없습니다.".to_string()
            } else {
                format!("저장된 하네스: {}", ids.join(", "))
            };
            invalid_input(
                "target_harness",
                format!("삭제할 하네스를 뷰포트에서 클릭하거나 하네스 ID를 입력해 주세요. ({hint})"),
            )
        })?;

    let hmap_before = load_harness_records();
    let mut ids_to_delete: Vec<String> = vec![hid.clone()];
    if !is_pol && p.delete_children {
        // BFS로 모든 하위 소묶음·개별 심선 수집
        let mut cursor = 0usize;
        while cursor < ids_to_delete.len() {
            let cur = ids_to_delete[cursor].clone();
            cursor += 1;
            for (cid, crec) in &hmap_before {
                if crec.get("parent_harness_id").and_then(|v| v.as_str()) == Some(cur.as_str())
                    && !ids_to_delete.contains(cid)
                {
                    ids_to_delete.push(cid.clone());
                }
            }
        }
    }

    let mut deleted_any = false;
    let mut feat_cnt = 0usize;
    let mut removed_bodies: Vec<String> = Vec::new();
    let mut saved_mb: Vec<String> = Vec::new();
    let mut saved_mf: Vec<u64> = Vec::new();
    let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();

    if is_pol {
        if let Some(arr) = rec.get("drc_marker_bodies").and_then(|v| v.as_array()) {
            for b in arr.iter().filter_map(|x| x.as_str()) { saved_mb.push(b.to_string()); }
        }
        if let Some(arr) = rec.get("drc_marker_features").and_then(|v| v.as_array()) {
            for f in arr.iter().filter_map(|x| x.as_u64()) { saved_mf.push(f); }
        }
        let (da, fc, rb) = cleanup_old_harness_ex(
            &rec,
            u64::MAX,
            &empty_bodies,
            &empty_feats,
            p.delete_source_sketch,
            doc_snap.as_ref(),
        );
        deleted_any = da;
        feat_cnt = fc;
        removed_bodies = rb;
    } else {
        for did in &ids_to_delete {
            if let Some(drec) = hmap_before.get(did) {
                if let Some(arr) = drec.get("drc_marker_bodies").and_then(|v| v.as_array()) {
                    for b in arr.iter().filter_map(|x| x.as_str()) { saved_mb.push(b.to_string()); }
                }
                if let Some(arr) = drec.get("drc_marker_features").and_then(|v| v.as_array()) {
                    for f in arr.iter().filter_map(|x| x.as_u64()) { saved_mf.push(f); }
                }
                let del_sketch_safe = if p.delete_source_sketch {
                    let sk_id = drec.get("sketch").and_then(|v| v.as_u64());
                    let shared = sk_id.is_some_and(|sid| {
                        hmap_before.iter().any(|(oid, orec)| {
                            !ids_to_delete.contains(oid)
                                && (orec.get("sketch").and_then(|v| v.as_u64()) == Some(sid)
                                    || orec
                                        .get("owned_sketches")
                                        .and_then(|a| a.as_array())
                                        .is_some_and(|a| a.iter().any(|x| x.as_u64() == Some(sid))))
                        })
                    });
                    !shared
                } else {
                    false
                };
                let (da, fc, rb) = cleanup_old_harness_ex(
                    drec,
                    u64::MAX,
                    &empty_bodies,
                    &empty_feats,
                    del_sketch_safe,
                    doc_snap.as_ref(),
                );
                deleted_any |= da;
                feat_cnt += fc;
                removed_bodies.extend(rb);
            }
        }
    }
    let pmap_before = load_polarity_records();
    // 표준 하네스에 `add-branch-core`로 덧붙인 가닥도 함께 삭제합니다.
    let mut added_core_ids: Vec<&String> = Vec::new();
    if !is_pol {
        for did in &ids_to_delete {
            let Some(arec) = pmap_before.get(did).filter(|r| r.get("plus").is_none() && r.get("minus").is_none()) else {
                continue;
            };
            let (da, fc, rb) = cleanup_old_harness_ex(
                arec,
                u64::MAX,
                &empty_bodies,
                &empty_feats,
                p.delete_source_sketch,
                doc_snap.as_ref(),
            );
            deleted_any |= da;
            feat_cnt += fc;
            removed_bodies.extend(rb);
            added_core_ids.push(did);
        }
    }
    let del_set_mk: HashSet<&str> = ids_to_delete.iter().map(String::as_str).collect();
    let remaining_ids: HashSet<String> = hmap_before
        .keys()
        .chain(pmap_before.keys())
        .filter(|id| !del_set_mk.contains(id.as_str()))
        .cloned()
        .collect();
    let (mk_feats, mk_bodies) = cleanup_orphan_marker_spheres_ex(
        &ids_to_delete,
        &remaining_ids,
        &saved_mb,
        &saved_mf,
        remaining_ids.is_empty(),
        remaining_ids.is_empty() && p.delete_source_sketch,
        None,
    );
    feat_cnt += mk_feats;
    for b in mk_bodies {
        if !removed_bodies.contains(&b) {
            removed_bodies.push(b);
        }
    }

    let mut unlinked_children: Vec<String> = Vec::new();
    if !in_preview {
        if is_pol {
            let patch = json!({ "polarity_harnesses": { (hid.as_str()): null } });
            let _ = run_cmd("storage.patch", json!({ "patch": patch }));
        } else {
            // 삭제 대상에 속한 독립 컴포넌트(own_component)가 더 이상 다른 하네스에서 쓰이지 않으면 함께 정리
            let del_set_cmp: HashSet<&str> = ids_to_delete.iter().map(String::as_str).collect();
            let mut comps_to_del: Vec<String> = Vec::new();
            for did in &ids_to_delete {
                if let Some(cid) = hmap_before
                    .get(did)
                    .and_then(|r| r.get("component_id"))
                    .and_then(|v| v.as_str())
                    .filter(|s| !s.is_empty())
                {
                    let still_used = hmap_before.iter().any(|(oid, orec)| {
                        !del_set_cmp.contains(oid.as_str())
                            && orec.get("component_id").and_then(|v| v.as_str()) == Some(cid)
                    });
                    if !still_used && !comps_to_del.iter().any(|x| x == cid) {
                        comps_to_del.push(cid.to_string());
                    }
                }
            }
            for cid in comps_to_del {
                let _ = run_cmd("component.delete", json!({ "component": cid }));
            }
            let del_set: HashSet<&str> = ids_to_delete.iter().map(String::as_str).collect();
            let mut h_patch = serde_json::Map::new();
            for did in &ids_to_delete {
                h_patch.insert(did.clone(), Value::Null);
            }
            // 부모 레코드의 `branches` 목록에서 삭제된 자식 제거 (잔여 심수·폼보드 정합성 유지)
            for (pid, prec) in &hmap_before {
                if del_set.contains(pid.as_str()) {
                    continue;
                }
                if let Some(arr) = prec.get("branches").and_then(|v| v.as_array()) {
                    let filtered: Vec<Value> = arr
                        .iter()
                        .filter(|b| {
                            b.get("branch_id")
                                .and_then(|v| v.as_str())
                                .map(|bid| !del_set.contains(bid))
                                .unwrap_or(true)
                        })
                        .cloned()
                        .collect();
                    if filtered.len() != arr.len() {
                        let mut updated = prec.clone();
                        updated["branches"] = json!(filtered);
                        h_patch.insert(pid.clone(), updated);
                    }
                }
                // 자식을 함께 삭제하지 않은 경우, 삭제된 부모를 참조하는 고아 자식 링크 정리
                if !p.delete_children {
                    if let Some(parent_ref) = prec.get("parent_harness_id").and_then(|v| v.as_str()) {
                        if del_set.contains(parent_ref) {
                            let mut updated = h_patch.get(pid).cloned().unwrap_or_else(|| prec.clone());
                            updated["parent_harness_id"] = Value::Null;
                            h_patch.insert(pid.clone(), updated);
                            unlinked_children.push(pid.clone());
                        }
                    }
                }
            }
            let mut patch = json!({ "harnesses": Value::Object(h_patch) });
            for id in &added_core_ids {
                patch["polarity_harnesses"][id.as_str()] = Value::Null;
            }
            for did in &ids_to_delete {
                patch["connectors"][format!("{did}_S")] = Value::Null;
                patch["connectors"][format!("{did}_E")] = Value::Null;
            }
            let _ = run_cmd("storage.patch", json!({ "patch": patch }));
        }
    }

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Delete] {} 완전 삭제 완료 ({}개) | 타임라인 피처/스케치 {}개 삭제, 폴백 바디 {}개 삭제{}",
            hid,
            ids_to_delete.len(),
            feat_cnt,
            removed_bodies.len(),
            if unlinked_children.is_empty() {
                String::new()
            } else {
                format!(" | 독립 전환된 하위 배선: {}", unlinked_children.join(", "))
            }
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": "delete_harness",
        "harness_id": hid,
        "deleted_ids": ids_to_delete,
        "unlinked_children": unlinked_children,
        "category": if is_pol { "polarity" } else { "standard" },
        "deleted": deleted_any,
        "deleted_features_count": feat_cnt,
        "removed_bodies": removed_bodies
    })
    .to_string())
}

fn normalize_swatch_color(raw: &str) -> Option<&'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "auto" => Some("auto"),
        "black" | "bk" | "#232830" | "#000000" => Some("black"),
        "gray" | "grey" | "gy" | "#7a828c" | "#808080" => Some("gray"),
        "white" | "wh" | "#f1f3f4" | "#ffffff" => Some("white"),
        "red" | "rd" | "#d93025" | "#ff0000" => Some("red"),
        "orange" | "og" | "#f97316" => Some("orange"),
        "yellow" | "yl" | "#f4b400" | "#ffff00" => Some("yellow"),
        "green" | "gn" | "#1e8e3e" | "#008000" | "#00ff00" => Some("green"),
        "blue" | "bl" | "#1a73e8" | "#0000ff" => Some("blue"),
        "purple" | "violet" | "pu" | "#8430ce" | "#800080" => Some("purple"),
        "brown" | "br" | "#795548" => Some("brown"),
        "pink" | "pk" | "#e91e63" => Some("pink"),
        "sky" | "sb" | "#03a9f4" => Some("sky"),
        _ => None,
    }
}

fn sag_dir_vector(mode: &str) -> [f64; 3] {
    match mode {
        "pz" => [0.0, 0.0, 1.0],
        "px" => [1.0, 0.0, 0.0],
        "nx" => [-1.0, 0.0, 0.0],
        "py" => [0.0, 1.0, 0.0],
        "ny" => [0.0, -1.0, 0.0],
        _ => [0.0, 0.0, -1.0],
    }
}

fn edit_harness_entry(p: &EditHarnessParams) -> Result<String, PluginError> {
    let in_preview = is_preview_mode();
    let map = load_harness_records();
    let (hid, old_rec) = resolve_harness_selection(&p.target_harness, &p.harness_id, &map)
        .ok_or_else(|| {
            let mut ids: Vec<String> = map.keys().cloned().collect();
            ids.sort();
            let hint = if ids.is_empty() {
                "먼저 하네스를 생성해 주세요.".to_string()
            } else {
                format!("저장된 하네스: {}", ids.join(", "))
            };
            invalid_input(
                "target_harness",
                format!("수정할 하네스를 뷰포트에서 클릭하거나 하네스 ID를 입력해 주세요. ({hint})"),
            )
        })?;

    let mut base_pts: Vec<[f64; 3]> = old_rec
        .get("raw_guide_waypoints")
        .or_else(|| old_rec.get("base_waypoints"))
        .or_else(|| old_rec.get("spline_points"))
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(parse_vec3).collect())
        .unwrap_or_default();
    let prev_routed_pts: Vec<[f64; 3]> = old_rec
        .get("spline_points")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().filter_map(parse_vec3).collect())
        .unwrap_or_else(|| base_pts.clone());
    if base_pts.len() < 2 {
        return Err(invalid_input(
            "target_harness",
            format!("하네스 `{hid}`에 재계산 가능한 기준 좌표가 없습니다."),
        ));
    }

    let spec_key = if p.custom_wire_spec_id.trim().is_empty() { p.wire_spec.as_str() } else { p.custom_wire_spec_id.trim() };
    let has_military_edit = crate::specs::is_military_connector_finish(&p.terminal_finish)
        || crate::specs::is_military_connector_finish(resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish));
    let (tag, mut bundle_od, single_core_od) = resolve_strip_specs(
        &p.sizing_mode,
        spec_key,
        p.wire_count,
        p.custom_od_mm,
        p.strip_jacket || has_military_edit,
        p.jacket_wall_mm,
    )?;
    if let Some((sh_min_od, sh_max_opt)) = crate::specs::effective_military_shell_od_bounds(
        &p.terminal_finish,
        resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish),
        &p.vg_shell_size,
    ) {
        let raw_b_od = bundle_od;
        if bundle_od < sh_min_od {
            bundle_od = sh_min_od;
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Military] 수정: 쉘 최소 외피 OD 보정 Ø{raw_b_od:.2} → Ø{bundle_od:.2}mm (쉘={})",
                    p.vg_shell_size
                ),
            );
        } else if let Some(sh_max) = sh_max_opt {
            if raw_b_od > sh_max + 0.1 {
                log_msg(
                    Level::Warn,
                    &format!(
                        "[Harness-Military] 수정 주의: 외피 Ø{raw_b_od:.2}mm가 쉘({}) 최대 허용 Ø{sh_max:.1}mm 초과",
                        p.vg_shell_size
                    ),
                );
            }
        }
    }
    if has_military_edit && !p.strip_jacket {
        log_msg(
            Level::Info,
            &format!(
                "[Harness-Military] 수정: 방산용 연결기 감지 → 외피 강제 적용(Ø{bundle_od:.2}mm) 및 외피 OD 기준 곡률반경 산정"
            ),
        );
    }

    // v1.3.4: 선 굵기·단자 변경 시 링/Y/핀/페룰 단자가 부착면에 0.000mm 밀착되도록
    // 부착면 기준점(p_mount)을 (1) 신규 선택 부착면 → (2) 저장된 mount_point → (3) 이전 규격 역산 순으로 복원 후
    // 새 규격 배럴 반지름(+nf * barrel_od/2) 또는 핀 삽입 깊이(-nf * pin_len_f)로 양단 전선 앵커를 자동 재계산!
    let mut edit_ctx = ResolveContext::default();
    let recompute_end_mount = |old_pt: [f64; 3],
                               saved_mp: Option<[f64; 3]>,
                               saved_nf: Option<[f64; 3]>,
                               saved_exit_dir: Option<[f64; 3]>,
                               new_face_pick: &[Value],
                               old_off_mm: f64,
                               new_off_mm: f64,
                               old_fin: &str,
                               new_fin: &str,
                               old_term_od: f64,
                               old_area_sq: f64,
                               old_bolt: &str,
                               old_term_len: f64,
                               new_term_od: f64,
                               new_area_sq: f64,
                               ctx: &mut ResolveContext|
     -> ([f64; 3], Option<[f64; 3]>, Option<[f64; 3]>) {
        let picked_wp = new_face_pick
            .first()
            .and_then(|raw| resolve_waypoint(raw, 0, "center", "click", ctx));
        let picked_nf = picked_wp
            .as_ref()
            .and_then(|wp| wp.normal.or(wp.edge_tangent))
            .and_then(vec_norm);
        // 부착면 법선이 없으면(구멍 원형 모서리·직선 진출 끝단 등) 저장된 직선 진출 축(exit_dir)을 오프셋 축으로 사용
        let eff_nf = picked_nf
            .or_else(|| saved_nf.and_then(vec_norm))
            .or_else(|| saved_exit_dir.and_then(vec_norm));

        let p_mount_base_opt: Option<[f64; 3]> = if let (Some(fwp), Some(nf)) = (&picked_wp, eff_nf) {
            if fwp.is_planar_face {
                let d_pl = vec_dot(vec_sub(fwp.point, old_pt), nf);
                Some(vec_add(old_pt, vec_scale(nf, d_pl)))
            } else {
                Some(fwp.point)
            }
        } else if let Some(mp) = saved_mp {
            if let Some(nf) = eff_nf {
                Some(vec_sub(mp, vec_scale(nf, old_off_mm)))
            } else {
                Some(mp)
            }
        } else if let Some(nf) = eff_nf {
            let unoffset_pt = vec_sub(old_pt, vec_scale(nf, old_off_mm));
            match old_fin {
                "ring_terminal" | "fork_terminal" => {
                    let old_s = resolve_jor_ring_spec(old_area_sq, old_term_od, old_bolt, old_fin == "fork_terminal");
                    Some(vec_sub(unoffset_pt, vec_scale(nf, old_s.barrel_od_mm * 0.5)))
                }
                "pin_terminal" => {
                    let old_s = resolve_jop_pin_spec(old_area_sq, old_term_od);
                    Some(vec_add(unoffset_pt, vec_scale(nf, old_s.pin_len_f_mm)))
                }
                "ferrule" => Some(vec_add(unoffset_pt, vec_scale(nf, old_term_len.clamp(2.0, 50.0)))),
                f if crate::specs::is_builtin_connector_finish(f) => {
                    let (front_mm, _) = crate::specs::builtin_connector_profile_mm(f);
                    Some(vec_sub(unoffset_pt, vec_scale(nf, front_mm)))
                }
                _ => Some(unoffset_pt),
            }
        } else {
            None
        };
        let p_mount_opt = match (p_mount_base_opt, eff_nf) {
            (Some(base_pm), Some(nf)) => Some(vec_add(base_pm, vec_scale(nf, new_off_mm))),
            (other, _) => other,
        };

        let new_anchor = match (p_mount_opt, eff_nf) {
            (Some(pm), Some(nf)) if !is_vg95234_finish(new_fin) => match new_fin {
                "ring_terminal" | "fork_terminal" => {
                    let new_s = resolve_jor_ring_spec(new_area_sq, new_term_od, &p.ring_bolt_size, new_fin == "fork_terminal");
                    vec_add(pm, vec_scale(nf, new_s.barrel_od_mm * 0.5))
                }
                "pin_terminal" => {
                    let new_s = resolve_jop_pin_spec(new_area_sq, new_term_od);
                    vec_sub(pm, vec_scale(nf, new_s.pin_len_f_mm))
                }
                "ferrule" => vec_sub(pm, vec_scale(nf, p.terminal_length_mm.clamp(2.0, 50.0))),
                f if crate::specs::is_builtin_connector_finish(f) => {
                    let (front_mm, _) = crate::specs::builtin_connector_profile_mm(f);
                    vec_add(pm, vec_scale(nf, front_mm))
                }
                _ => pm,
            },
            _ => old_pt,
        };
        (new_anchor, p_mount_opt, eff_nf)
    };

    let old_sizing_mode = old_rec.get("sizing_mode").and_then(|v| v.as_str()).unwrap_or("wire");
    let old_ws_key = old_rec.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("kiv_1.5sq");
    let old_wc = old_rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1) as u32;
    let old_cod = old_rec.get("custom_od_mm").and_then(|v| v.as_f64()).unwrap_or(8.0);
    let old_sj = old_rec.get("strip_jacket").and_then(|v| v.as_bool()).unwrap_or(false);
    let old_jw = old_rec.get("jacket_wall_mm").and_then(|v| v.as_f64()).unwrap_or(0.8);
    let old_s_fin_pre = old_rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let old_e_fin_pre = resolve_effective_end_finish(old_s_fin_pre, old_rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same"));
    let old_has_military = crate::specs::is_military_connector_finish(old_s_fin_pre)
        || crate::specs::is_military_connector_finish(old_e_fin_pre);
    let (_, old_bundle_od, old_single_od) = resolve_strip_specs(old_sizing_mode, old_ws_key, old_wc, old_cod, old_sj || old_has_military, old_jw)
        .unwrap_or_else(|_| ("OLD".to_string(), bundle_od, single_core_od));
    let old_term_od = if old_sj { old_single_od } else { old_bundle_od.max(old_single_od) };
    let old_area_sq = estimate_area_sq(old_ws_key, old_single_od);
    let old_bolt_sz = old_rec.get("ring_bolt_size").and_then(|v| v.as_str()).unwrap_or("auto");
    let old_term_len_val = old_rec.get("terminal_length_mm").and_then(|v| v.as_f64()).unwrap_or(8.0);
    let old_s_fin_raw = old_rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let old_e_fin_raw = old_rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
    let old_e_fin_eff = resolve_effective_end_finish(old_s_fin_raw, old_e_fin_raw);
    let new_e_fin_eff = resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish);
    let new_term_od = if p.strip_jacket && !has_military_edit { single_core_od } else { bundle_od.max(single_core_od) };
    let new_area_sq = estimate_area_sq(spec_key, single_core_od);

    let old_s_off_mm = old_rec
        .get("start_term_offset_mm")
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite())
        .unwrap_or(0.0)
        .clamp(-2000.0, 2000.0);
    let old_e_off_mm = old_rec
        .get("end_term_offset_mm")
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite())
        .unwrap_or(0.0)
        .clamp(-2000.0, 2000.0);
    let new_s_off_mm = if p.start_term_offset_mm.is_finite() {
        p.start_term_offset_mm.clamp(-2000.0, 2000.0)
    } else {
        old_s_off_mm
    };
    let new_e_off_mm = if p.end_term_offset_mm.is_finite() {
        p.end_term_offset_mm.clamp(-2000.0, 2000.0)
    } else {
        old_e_off_mm
    };

    let old_s_angle_deg = old_rec.get("start_term_angle_deg").and_then(|v| v.as_f64()).filter(|v| v.is_finite()).unwrap_or(0.0);
    let old_e_angle_deg = old_rec.get("end_term_angle_deg").and_then(|v| v.as_f64()).filter(|v| v.is_finite()).unwrap_or(0.0);
    let old_s_flip = old_rec.get("start_flip_face").and_then(|v| v.as_bool()).unwrap_or(false);
    let old_e_flip = old_rec.get("end_flip_face").and_then(|v| v.as_bool()).unwrap_or(false);
    let old_s_orient = old_rec.get("start_term_orient").and_then(|v| v.as_str()).unwrap_or("auto");
    let old_e_orient = old_rec.get("end_term_orient").and_then(|v| v.as_str()).unwrap_or("auto");
    // v1.30.0: 현재 각도 기준 시계(음수)/반시계(양수) 상대 회전 드롭다운(±5/15/30/45/90°) 지원!
    let rel_s_deg: f64 = p.start_term_rel_step.trim().parse::<f64>().unwrap_or(0.0);
    let rel_e_deg: f64 = p.end_term_rel_step.trim().parse::<f64>().unwrap_or(0.0);
    let eff_s_angle_deg: f64 = if rel_s_deg.abs() > 0.1 {
        ((p.start_term_angle_deg + rel_s_deg).rem_euclid(360.0) * 10.0).round() / 10.0
    } else {
        p.start_term_angle_deg
    };
    let eff_e_angle_deg: f64 = if rel_e_deg.abs() > 0.1 {
        ((p.end_term_angle_deg + rel_e_deg).rem_euclid(360.0) * 10.0).round() / 10.0
    } else {
        p.end_term_angle_deg
    };
    // v1.27.3: auto_adjust_terminal_angle_away_from_obstacles보다 먼저 custom 승격 판정!
    let eff_s_orient_vg: &str = if rel_s_deg.abs() > 0.1
        || ((eff_s_angle_deg - old_s_angle_deg).abs() > 0.1 && p.start_term_orient == old_s_orient)
    {
        "custom"
    } else {
        p.start_term_orient.as_str()
    };
    let eff_e_orient_vg: &str = if rel_e_deg.abs() > 0.1
        || ((eff_e_angle_deg - old_e_angle_deg).abs() > 0.1 && p.end_term_orient == old_e_orient)
    {
        "custom"
    } else {
        p.end_term_orient.as_str()
    };
    let mut saved_start_exit_pre = old_rec.get("start_exit_dir").and_then(parse_vec3).and_then(vec_norm);
    let mut saved_end_exit_pre = old_rec.get("end_exit_dir").and_then(parse_vec3).and_then(vec_norm);
    // v1.29.1: JOR/JOY 단자에서도 배치·부트방향 프리셋("0"/"45"/"90"/.../"270"/"315") 및 "custom" 회전각을 모두 즉시 반영!
    let resolve_orient_target_deg = |orient: &str, custom_deg: f64| -> Option<f64> {
        let t = orient.trim();
        if t.eq_ignore_ascii_case("custom") {
            Some(custom_deg.rem_euclid(360.0))
        } else if t.eq_ignore_ascii_case("auto") || t.is_empty() {
            None
        } else {
            t.parse::<f64>().ok().map(|d| d.rem_euclid(360.0))
        }
    };
    let abs_dir_from_deg = |nf_raw: [f64; 3], deg: f64| -> Option<[f64; 3]> {
        let nf = vec_norm(nf_raw)?;
        let axis = if nf[2].abs() >= 0.85 && nf[2] < 0.0 {
            vec_scale(nf, -1.0)
        } else {
            nf
        };
        let u0 = if axis[2].abs() >= 0.85 {
            vec_norm(vec_sub([1.0, 0.0, 0.0], vec_scale(axis, axis[0]))).unwrap_or([1.0, 0.0, 0.0])
        } else {
            vec_norm(vec_cross(axis, [0.0, 0.0, 1.0])).unwrap_or([1.0, 0.0, 0.0])
        };
        let v0 = vec_norm(vec_cross(axis, u0)).unwrap_or([0.0, 1.0, 0.0]);
        let rad = deg.to_radians();
        vec_norm(vec_add(vec_scale(u0, rad.cos()), vec_scale(v0, rad.sin())))
    };
    let old_s_tgt = resolve_orient_target_deg(old_s_orient, old_s_angle_deg);
    let new_s_tgt = resolve_orient_target_deg(eff_s_orient_vg, eff_s_angle_deg);
    if rel_s_deg.abs() > 0.1 {
        let nf = old_rec.get("start_face_normal").and_then(parse_vec3).and_then(vec_norm).unwrap_or([0.0, 0.0, 1.0]);
        let spin_ax = if nf[2].abs() >= 0.85 && nf[2] < 0.0 { vec_scale(nf, -1.0) } else { nf };
        if let Some(ex) = saved_start_exit_pre.or_else(|| abs_dir_from_deg(nf, p.start_term_angle_deg)) {
            saved_start_exit_pre = vec_norm(rotate_vec_around_unit_axis(ex, spin_ax, rel_s_deg));
        }
    } else if let Some(nd) = new_s_tgt {
        let changed = old_s_tgt.map(|od| (od - nd).abs() > 0.05).unwrap_or(true)
            || eff_s_orient_vg != old_s_orient;
        if changed {
            let nf = old_rec
                .get("start_face_normal")
                .and_then(parse_vec3)
                .unwrap_or([0.0, 0.0, 1.0]);
            if let Some(d) = abs_dir_from_deg(nf, nd) {
                saved_start_exit_pre = Some(d);
            }
        }
    }
    let old_e_tgt = resolve_orient_target_deg(old_e_orient, old_e_angle_deg);
    let new_e_tgt = resolve_orient_target_deg(eff_e_orient_vg, eff_e_angle_deg);
    if rel_e_deg.abs() > 0.1 {
        let nf = old_rec.get("end_face_normal").and_then(parse_vec3).and_then(vec_norm).unwrap_or([0.0, 0.0, 1.0]);
        let s_nf_ref = old_rec.get("start_face_normal").and_then(parse_vec3).and_then(vec_norm).unwrap_or([0.0, 0.0, 1.0]);
        let spin_ax = if (nf[2].abs() >= 0.85 && nf[2] < 0.0) || vec_dot(nf, s_nf_ref) < -0.1 {
            vec_scale(nf, -1.0)
        } else {
            nf
        };
        if let Some(ex) = saved_end_exit_pre.or_else(|| abs_dir_from_deg(nf, p.end_term_angle_deg)) {
            saved_end_exit_pre = vec_norm(rotate_vec_around_unit_axis(ex, spin_ax, rel_e_deg));
        }
    } else if let Some(nd) = new_e_tgt {
        let changed = old_e_tgt.map(|od| (od - nd).abs() > 0.05).unwrap_or(true)
            || eff_e_orient_vg != old_e_orient;
        if changed {
            let nf = old_rec
                .get("end_face_normal")
                .and_then(parse_vec3)
                .unwrap_or([0.0, 0.0, 1.0]);
            if let Some(d) = abs_dir_from_deg(nf, nd) {
                saved_end_exit_pre = Some(d);
            }
        }
    }

    let (new_s_anchor, resolved_s_mount_pt, resolved_s_nf) = recompute_end_mount(
        base_pts[0],
        old_rec.get("start_mount_point").and_then(parse_vec3),
        old_rec.get("start_face_normal").and_then(parse_vec3),
        saved_start_exit_pre,
        &p.start_mount_face,
        old_s_off_mm,
        new_s_off_mm,
        old_s_fin_raw,
        &p.terminal_finish,
        old_term_od,
        old_area_sq,
        old_bolt_sz,
        old_term_len_val,
        new_term_od,
        new_area_sq,
        &mut edit_ctx,
    );
    let last_bp_idx = base_pts.len() - 1;
    let (new_e_anchor, resolved_e_mount_pt, resolved_e_nf) = recompute_end_mount(
        base_pts[last_bp_idx],
        old_rec.get("end_mount_point").and_then(parse_vec3),
        old_rec.get("end_face_normal").and_then(parse_vec3),
        saved_end_exit_pre,
        &p.end_mount_face,
        old_e_off_mm,
        new_e_off_mm,
        old_e_fin_eff,
        new_e_fin_eff,
        old_term_od,
        old_area_sq,
        old_bolt_sz,
        old_term_len_val,
        new_term_od,
        new_area_sq,
        &mut edit_ctx,
    );
    let resolved_s_nf = if p.start_flip_face != old_s_flip {
        resolved_s_nf.map(|n| vec_scale(n, -1.0))
    } else {
        resolved_s_nf
    };
    let resolved_e_nf = if p.end_flip_face != old_e_flip {
        resolved_e_nf.map(|n| vec_scale(n, -1.0))
    } else {
        resolved_e_nf
    };
    // v1.11.0: 핀단자·압축페룰·내장 7종 커넥터로 변경 시 이전 수평 방향을 버리고 부착면 법선(+nf)으로 수직 직립!
    if matches!(p.terminal_finish.as_str(), "pin_terminal" | "ferrule")
        || crate::specs::is_builtin_connector_finish(&p.terminal_finish)
    {
        if let Some(nf) = resolved_s_nf.and_then(vec_norm) {
            saved_start_exit_pre = Some(nf);
        }
    }
    if matches!(new_e_fin_eff, "pin_terminal" | "ferrule")
        || crate::specs::is_builtin_connector_finish(new_e_fin_eff)
    {
        if let Some(nf) = resolved_e_nf.and_then(vec_norm) {
            saved_end_exit_pre = Some(nf);
        }
    }
    // v1.9.3: 수정 창에서 단자를 추가/변경하거나 각도를 수정할 때도 보스·장애물 방향이면 자동 외측 회전!
    if p.obstacle_mode != "ignore_gravity" && base_pts.len() >= 2 {
        let obs_sel_early = extract_obstacle_body_names(&p.obstacle_targets, &HashSet::new());
        let mut probe_bodies: Vec<String> = Vec::new();
        if !obs_sel_early.is_empty() {
            probe_bodies = obs_sel_early;
        } else if p.avoid_obstacles {
            if let Ok(doc_b) = run_cmd("document.inspect", json!({ "bodies": "names" })) {
                if let Some(arr) = doc_b.get("bodies").and_then(|v| v.as_array()) {
                    for item in arr {
                        let bname = item.as_str().or_else(|| item.get("name").and_then(|v| v.as_str()));
                        if let Some(bn) = bname.filter(|s| !s.is_empty() && !is_harness_or_helper_body_name(s)) {
                            if !probe_bodies.iter().any(|x| x == bn) {
                                probe_bodies.push(bn.to_string());
                                if probe_bodies.len() >= 8 {
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        }
        if !probe_bodies.is_empty() {
            let last_i = base_pts.len() - 1;
            let p_len = (bundle_od * 4.5).clamp(14.0, 26.0);
            if matches!(p.terminal_finish.as_str(), "ring_terminal" | "fork_terminal" | "pin_terminal" | "ferrule") {
                if let Some(nf) = resolved_s_nf.and_then(vec_norm) {
                    let peer_s = if base_pts.len() >= 3 { base_pts[1] } else { base_pts[last_i] };
                    let cur_dir_ref = saved_start_exit_pre
                        .map(|d| vec_add(new_s_anchor, vec_scale(d, p_len)))
                        .unwrap_or(peer_s);
                    let (_, d_opt) = auto_adjust_terminal_angle_away_from_obstacles(
                        new_s_anchor,
                        Some(nf),
                        cur_dir_ref,
                        0.0,
                        eff_s_orient_vg,
                        p_len,
                        bundle_od,
                        &probe_bodies,
                        p.obstacle_clearance_mm,
                    );
                    if let Some(d_deg) = d_opt {
                        let base_d = saved_start_exit_pre.or_else(|| {
                            let v = vec_sub(peer_s, new_s_anchor);
                            vec_norm(vec_sub(v, vec_scale(nf, vec_dot(v, nf))))
                        });
                        if let Some(bd) = base_d {
                            saved_start_exit_pre = vec_norm(rotate_vec_around_unit_axis(bd, nf, d_deg));
                            log_msg(
                                Level::Info,
                                &format!("[Harness-Edit-TermAngle] 시작단 단자 각도 자동 보정: {d_deg:+.0}° (보스·장애물 회피)"),
                            );
                        }
                    }
                }
            }
            if matches!(new_e_fin_eff, "ring_terminal" | "fork_terminal" | "pin_terminal" | "ferrule") {
                if let Some(nf) = resolved_e_nf.and_then(vec_norm) {
                    let peer_e = if base_pts.len() >= 3 { base_pts[last_i - 1] } else { base_pts[0] };
                    let cur_dir_ref = saved_end_exit_pre
                        .map(|d| vec_add(new_e_anchor, vec_scale(d, p_len)))
                        .unwrap_or(peer_e);
                    let (_, d_opt) = auto_adjust_terminal_angle_away_from_obstacles(
                        new_e_anchor,
                        Some(nf),
                        cur_dir_ref,
                        0.0,
                        eff_e_orient_vg,
                        p_len,
                        bundle_od,
                        &probe_bodies,
                        p.obstacle_clearance_mm,
                    );
                    if let Some(d_deg) = d_opt {
                        let base_d = saved_end_exit_pre.or_else(|| {
                            let v = vec_sub(peer_e, new_e_anchor);
                            vec_norm(vec_sub(v, vec_scale(nf, vec_dot(v, nf))))
                        });
                        if let Some(bd) = base_d {
                            saved_end_exit_pre = vec_norm(rotate_vec_around_unit_axis(bd, nf, d_deg));
                            log_msg(
                                Level::Info,
                                &format!("[Harness-Edit-TermAngle] 끝단 단자 각도 자동 보정: {d_deg:+.0}° (보스·장애물 회피)"),
                            );
                        }
                    }
                }
            }
        }
    }
    // v1.11.0: VG95234 → 비-VG(내장 7종 커넥터·핀단자·페룰·링단자) 전환 시,
    // 높은 vg.port_pt 대신 실제 장착면(resolved_mount_pt) 기준으로 앵커를 재정렬해 공중 루프 원천 차단!
    let mut base_s_pt = new_s_anchor;
    let mut base_e_pt = new_e_anchor;
    if is_vg95234_finish(old_s_fin_raw) && !is_vg95234_finish(&p.terminal_finish) {
        if let (Some(pm), Some(nf)) = (resolved_s_mount_pt, resolved_s_nf.and_then(vec_norm)) {
            base_s_pt = if crate::specs::is_builtin_connector_finish(&p.terminal_finish) {
                let (front_mm, _) = crate::specs::builtin_connector_profile_mm(&p.terminal_finish);
                vec_add(pm, vec_scale(nf, front_mm))
            } else if p.terminal_finish == "pin_terminal" {
                let sp = resolve_jop_pin_spec(new_area_sq, new_term_od);
                vec_sub(pm, vec_scale(nf, sp.pin_len_f_mm))
            } else if p.terminal_finish == "ferrule" {
                vec_sub(pm, vec_scale(nf, p.terminal_length_mm.clamp(2.0, 50.0)))
            } else {
                pm
            };
        }
    }
    if is_vg95234_finish(old_e_fin_eff) && !is_vg95234_finish(new_e_fin_eff) {
        if let (Some(pm), Some(nf)) = (resolved_e_mount_pt, resolved_e_nf.and_then(vec_norm)) {
            base_e_pt = if crate::specs::is_builtin_connector_finish(new_e_fin_eff) {
                let (front_mm, _) = crate::specs::builtin_connector_profile_mm(new_e_fin_eff);
                vec_add(pm, vec_scale(nf, front_mm))
            } else if new_e_fin_eff == "pin_terminal" {
                let sp = resolve_jop_pin_spec(new_area_sq, new_term_od);
                vec_sub(pm, vec_scale(nf, sp.pin_len_f_mm))
            } else if new_e_fin_eff == "ferrule" {
                vec_sub(pm, vec_scale(nf, p.terminal_length_mm.clamp(2.0, 50.0)))
            } else {
                pm
            };
        }
    }
    let mount_anchor_changed = dist3(base_pts[0], base_s_pt) > 0.02
        || dist3(base_pts[last_bp_idx], base_e_pt) > 0.02;
    base_pts[0] = base_s_pt;
    base_pts[last_bp_idx] = base_e_pt;

    // v1.10.3 / v1.36.0: 수정 창(edit-harness)에서 VG95234 하우징 구성·쉘·내부 접점·부트 방향·각도·면반전을
    // 바꾸면 새 설정으로 커넥터를 재생성하고, Create-Then-Delete로 기존 커넥터를 안전하게 교체!
    let old_s_gender = old_rec.get("start_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
    let old_e_gender = old_rec.get("end_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
    let old_vg_kind = infer_saved_vg_conn_kind(&old_rec);
    let old_s_kind = old_rec
        .get("vg95234_start_kind")
        .or_else(|| old_rec.get("start_vg_conn_kind"))
        .and_then(|v| v.as_str())
        .and_then(normalize_vg_kind)
        .unwrap_or(old_vg_kind);
    let old_e_kind = old_rec
        .get("vg95234_end_kind")
        .or_else(|| old_rec.get("end_vg_conn_kind"))
        .and_then(|v| v.as_str())
        .and_then(normalize_vg_kind)
        .unwrap_or(old_vg_kind);
    let eff_vg_kind_fallback = normalize_vg_kind(&p.vg_conn_kind).unwrap_or(old_vg_kind);
    let eff_vg_kind_s_edit = normalize_vg_kind(&p.start_vg_conn_kind)
        .or_else(|| normalize_vg_kind(&p.vg_conn_kind))
        .unwrap_or(old_s_kind);
    let eff_vg_kind_e_edit = normalize_vg_kind(&p.end_vg_conn_kind)
        .or_else(|| normalize_vg_kind(&p.vg_conn_kind))
        .unwrap_or(old_e_kind);
    let old_vg_shell_cfg = old_rec.get("vg_shell_size").and_then(|v| v.as_str()).unwrap_or("auto");
    let old_s_shell = old_rec.get("vg95234_start_shell").and_then(|v| v.as_str()).unwrap_or("auto");
    let old_e_shell = old_rec.get("vg95234_end_shell").and_then(|v| v.as_str()).unwrap_or("auto");
    let req_shell_s = if p.vg_shell_size != "auto" && !p.vg_shell_size.trim().is_empty() {
        p.vg_shell_size.as_str()
    } else if p.vg_shell_size == "auto" && old_vg_shell_cfg != "auto" {
        "auto"
    } else {
        old_s_shell
    };
    let req_shell_e = if p.vg_shell_size != "auto" && !p.vg_shell_size.trim().is_empty() {
        p.vg_shell_size.as_str()
    } else if p.vg_shell_size == "auto" && old_vg_shell_cfg != "auto" {
        "auto"
    } else {
        old_e_shell
    };
    let auto_shell_old = crate::specs::auto_vg95234_shell_for_od(old_bundle_od);
    let auto_shell_new = crate::specs::auto_vg95234_shell_for_od(bundle_od);
    let wire_count_changed = old_wc != p.wire_count;
    let shell_changed_s = (p.vg_shell_size != "auto" && p.vg_shell_size != old_s_shell)
        || (p.vg_shell_size == "auto" && old_vg_shell_cfg != "auto")
        || (req_shell_s == "auto" && auto_shell_old != auto_shell_new);
    let shell_changed_e = (p.vg_shell_size != "auto" && p.vg_shell_size != old_e_shell)
        || (p.vg_shell_size == "auto" && old_vg_shell_cfg != "auto")
        || (req_shell_e == "auto" && auto_shell_old != auto_shell_new);
    let need_vg_rebuild_s = is_vg95234_finish(&p.terminal_finish)
        && (old_s_fin_raw != p.terminal_finish
            || old_s_orient != p.start_term_orient
            || old_s_gender != p.start_conn_gender
            || old_s_kind != eff_vg_kind_s_edit
            || shell_changed_s
            || wire_count_changed
            || (eff_s_angle_deg - old_s_angle_deg).abs() > 0.1
            || rel_s_deg.abs() > 0.1
            || p.start_flip_face != old_s_flip);
    let need_vg_rebuild_e = is_vg95234_finish(new_e_fin_eff)
        && (old_e_fin_eff != new_e_fin_eff
            || old_e_orient != p.end_term_orient
            || old_e_gender != p.end_conn_gender
            || old_e_kind != eff_vg_kind_e_edit
            || shell_changed_e
            || wire_count_changed
            || (eff_e_angle_deg - old_e_angle_deg).abs() > 0.1
            || rel_e_deg.abs() > 0.1
            || p.end_flip_face != old_e_flip);
    let mut rebuilt_vg_s: Option<HarnessEndVgOutput> = None;
    let mut rebuilt_vg_e: Option<HarnessEndVgOutput> = None;
    let vg_rebuild_run_id = if need_vg_rebuild_s || need_vg_rebuild_e {
        next_harness_run_id()
    } else {
        0
    };
    if need_vg_rebuild_s {
        if let (Some(pm), Some(nf)) = (resolved_s_mount_pt, resolved_s_nf.and_then(vec_norm)) {
            let s_shell = req_shell_s;
            let vg = build_vg95234_for_harness_end_ex(
                "S",
                vg_rebuild_run_id,
                pm,
                nf,
                base_pts[last_bp_idx],
                p.terminal_finish == "vg95234_angle90",
                eff_vg_kind_s_edit,
                s_shell,
                &p.start_conn_gender,
                bundle_od,
                p.wire_count,
                eff_s_orient_vg,
                eff_s_angle_deg,
                90.0,
                p.hide_helper_sketches,
                in_preview,
            )?;
            base_pts[0] = vg.port_pt;
            saved_start_exit_pre = Some(vg.port_dir);
            rebuilt_vg_s = Some(vg);
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Edit] 시작단 VG95234 재생성: 하우징={eff_vg_kind_s_edit}, 접점={}, 쉘={s_shell}, orient={}, angle={:+.0}°",
                    p.start_conn_gender, eff_s_orient_vg, eff_s_angle_deg
                ),
            );
        }
    }
    if need_vg_rebuild_e {
        if let (Some(pm), Some(nf)) = (resolved_e_mount_pt, resolved_e_nf.and_then(vec_norm)) {
            let e_shell = req_shell_e;
            let vg = build_vg95234_for_harness_end_ex(
                "E",
                vg_rebuild_run_id,
                pm,
                nf,
                base_pts[0],
                new_e_fin_eff == "vg95234_angle90",
                eff_vg_kind_e_edit,
                e_shell,
                &p.end_conn_gender,
                bundle_od,
                p.wire_count,
                eff_e_orient_vg,
                eff_e_angle_deg,
                90.0,
                p.hide_helper_sketches,
                in_preview,
            )?;
            base_pts[last_bp_idx] = vg.port_pt;
            saved_end_exit_pre = Some(vg.port_dir);
            rebuilt_vg_e = Some(vg);
            log_msg(
                Level::Info,
                &format!(
                    "[Harness-Edit] 끝단 VG95234 재생성: 하우징={eff_vg_kind_e_edit}, 접점={}, 쉘={e_shell}, orient={}, angle={:+.0}°",
                    p.end_conn_gender, eff_e_orient_vg, eff_e_angle_deg
                ),
            );
        }
    }
    let mount_anchor_changed = mount_anchor_changed || rebuilt_vg_s.is_some() || rebuilt_vg_e.is_some();

    let old_route_kind = old_rec
        .get("route_kind")
        .and_then(|v| v.as_str())
        .unwrap_or("auto_spline_3d");
    let bend_factor = p.bend_factor.clamp(1.0, 20.0);
    let twin_bare_edit = p.twin_polarized_no_jacket
        && !has_military_edit
        && (crate::specs::is_twin_power_connector_finish(&p.terminal_finish)
            || crate::specs::is_twin_power_connector_finish(new_e_fin_eff));
    let (bend_ref_od_edit, _bend_edit_is_jacket) = resolve_bend_reference_od(
        bundle_od,
        single_core_od,
        p.wire_count,
        p.strip_jacket,
        has_military_edit,
        twin_bare_edit,
        p.jacket_wall_mm,
    );
    let (req_r_mm, eff_bend_mult) = resolve_effective_bend_radius_ex(
        &p.sizing_mode,
        spec_key,
        bend_ref_od_edit,
        &p.routing_duty,
        p.bend_mult_override,
        p.bend_radius_mm,
        if has_military_edit { 5.0 } else { bend_factor },
    );
    let (req_r_mm, eff_bend_mult) = if has_military_edit
        && p.routing_duty == "fixed"
        && eff_bend_mult < 5.0
    {
        let r5 = (bend_ref_od_edit * 5.0).max(req_r_mm);
        (r5, 5.0)
    } else {
        (req_r_mm, eff_bend_mult)
    };

    let is_polyline_route = p.mid_bulge_mode == "keep" && old_route_kind == "polyline_fillet";
    let old_req_r_mm = old_rec.get("req_r_mm").and_then(|v| v.as_f64());
    let old_duty = old_rec.get("routing_duty").and_then(|v| v.as_str()).unwrap_or("fixed");
    let old_bmo = old_rec.get("bend_mult_override").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let old_brm = old_rec.get("bend_radius_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
    let old_term_s = old_rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let old_term_e = old_rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
    let old_term_st = old_rec.get("terminal_straight_mm").and_then(|v| v.as_f64()).unwrap_or(2.0);
    let old_obs_mode = old_rec.get("obstacle_mode").and_then(|v| v.as_str()).unwrap_or("avoid_only");
    let old_grav_dir = old_rec.get("gravity_dir").and_then(|v| v.as_str()).unwrap_or("nz");
    let old_obs_clear = old_rec.get("obstacle_clearance_mm").and_then(|v| v.as_f64()).unwrap_or(2.5);
    let obstacle_mode_changed = old_obs_mode != p.obstacle_mode
        || (p.obstacle_mode == "gravity_flush" && old_grav_dir != p.gravity_dir)
        || (old_obs_clear - p.obstacle_clearance_mm).abs() > 0.05;
    let bend_changed = mount_anchor_changed
        || obstacle_mode_changed
        || old_req_r_mm
        .map(|r| (r - req_r_mm).abs() > 0.25)
        .unwrap_or(true)
        || old_duty != p.routing_duty
        || (p.routing_duty == "custom" && (old_bmo - p.bend_mult_override).abs() > 0.05)
        || (p.routing_duty == "radius_mm" && (old_brm - p.bend_radius_mm).abs() > 0.1)
        || old_term_s != p.terminal_finish
        || old_term_e != p.terminal_end_finish
        || (old_term_st - p.terminal_straight_mm).abs() > 0.1;

    let saved_start_stub_mm = old_rec.get("start_stub_mm").and_then(|v| v.as_f64()).unwrap_or(15.0).max(0.0);
    let saved_end_stub_mm = old_rec.get("end_stub_mm").and_then(|v| v.as_f64()).unwrap_or(15.0).max(0.0);
    let saved_start_min_stub = old_rec.get("start_min_stub_mm").and_then(|v| v.as_f64()).unwrap_or(0.0).max(0.0);
    let saved_end_min_stub = old_rec.get("end_min_stub_mm").and_then(|v| v.as_f64()).unwrap_or(0.0).max(0.0);
    let saved_auto_bend = old_rec.get("auto_bend_radius").and_then(|v| v.as_bool()).unwrap_or(true);

    // v1.2.1: 2점 및 다점 배선 모두에서 곡률반경·규격·단자 변경 시 단자 진출 원호 + 내부 코너 원호를 완전 재계산
    let mut rerounded_for_bend = false;
    let mut pts = if p.mid_bulge_mode == "keep" && !is_polyline_route && bend_changed && base_pts.len() >= 2 {
        let n_bp = base_pts.len();
        let pipe_r_edit = bundle_od * 0.5;
        let area_edit = estimate_area_sq(spec_key, single_core_od);
        // 기존(v1.2.0 이하) 레코드에 start/end_exit_dir가 없더라도 prev_routed_pts에서 직선 진출 방향을 자동 추론
        let eff_s_dir = saved_start_exit_pre.or_else(|| {
            if prev_routed_pts.len() > n_bp && dist3(prev_routed_pts[0], base_pts[0]) < 1.5 {
                let d_prev = vec_norm(vec_sub(prev_routed_pts[1], prev_routed_pts[0]))?;
                let d_base = vec_norm(vec_sub(base_pts[1], base_pts[0]))?;
                if vec_dot(d_prev, d_base).clamp(-1.0, 1.0).acos().to_degrees() > 14.0 {
                    Some(d_prev)
                } else {
                    None
                }
            } else {
                None
            }
        });
        let eff_e_dir = saved_end_exit_pre.or_else(|| {
            let np = prev_routed_pts.len();
            if np > n_bp && dist3(prev_routed_pts[np - 1], base_pts[n_bp - 1]) < 1.5 {
                let d_prev = vec_norm(vec_sub(prev_routed_pts[np - 2], prev_routed_pts[np - 1]))?;
                let d_base = vec_norm(vec_sub(base_pts[n_bp - 2], base_pts[n_bp - 1]))?;
                if vec_dot(d_prev, d_base).clamp(-1.0, 1.0).acos().to_degrees() > 14.0 {
                    Some(d_prev)
                } else {
                    None
                }
            } else {
                None
            }
        });

        let eff_end_fin_name = resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish);
        let s_lead_edit = terminal_end_lead_spec_ex(&p.terminal_finish, area_edit, bundle_od.max(single_core_od), &p.ring_bolt_size, &p.terminal_anchor, p.terminal_length_mm, Some(p.terminal_straight_mm));
        let e_lead_edit = terminal_end_lead_spec_ex(eff_end_fin_name, area_edit, bundle_od.max(single_core_od), &p.ring_bolt_size, &p.terminal_anchor, p.terminal_length_mm, Some(p.terminal_straight_mm));
        let s_min = if s_lead_edit.active {
            terminal_lead_q3_mm(s_lead_edit).max(s_lead_edit.collar_back_mm + 1.0)
        } else {
            saved_start_min_stub
        };
        let e_min = if e_lead_edit.active {
            terminal_lead_q3_mm(e_lead_edit).max(e_lead_edit.collar_back_mm + 1.0)
        } else {
            saved_end_min_stub
        };
        let s_forced = s_min > 0.5;
        let e_forced = e_min > 0.5;

        let (s_aim, e_aim, br_r) = if n_bp == 2 {
            if let (Some(sd), Some(ed)) = (eff_s_dir, eff_e_dir) {
                let span2 = dist3(base_pts[0], base_pts[1]);
                let es = if s_forced { s_min.max(saved_start_stub_mm.min(s_min * 1.15)) } else { saved_start_stub_mm };
                let ee = if e_forced { e_min.max(saved_end_stub_mm.min(e_min * 1.15)) } else { saved_end_stub_mm };
                let s_fwd = vec_norm(vec_sub(base_pts[1], base_pts[0])).map(|u| vec_dot(sd, u)).unwrap_or(0.0);
                let e_fwd = vec_norm(vec_sub(base_pts[0], base_pts[1])).map(|u| vec_dot(ed, u)).unwrap_or(0.0);
                let es = if !s_forced || s_fwd > 0.35 { es.min((span2 * 0.44).max(s_min.min(span2 * 0.48))) } else { es };
                let ee = if !e_forced || e_fwd > 0.35 { ee.min((span2 * 0.44).max(e_min.min(span2 * 0.48))) } else { ee };
                let t1_s = vec_add(base_pts[0], vec_scale(sd, es));
                let t1_e = vec_add(base_pts[1], vec_scale(ed, ee));
                let d_t1 = dist3(t1_s, t1_e);
                if vec_dot(sd, ed) > 0.25 && d_t1 > 4.0 {
                    let r_br = req_r_mm.min(d_t1 * 0.44).max(pipe_r_edit * 1.15);
                    (vec_add(t1_e, vec_scale(ed, r_br)), vec_add(t1_s, vec_scale(sd, r_br)), r_br)
                } else {
                    (t1_e, t1_s, req_r_mm.min(d_t1 * 0.44).max(pipe_r_edit * 1.15))
                }
            } else {
                (base_pts[1], base_pts[0], req_r_mm)
            }
        } else {
            (base_pts[1], base_pts[n_bp - 2], req_r_mm)
        };

        let (s_lead_pts, s_arc) = if let Some(sd) = eff_s_dir {
            build_bend_aware_lead_points(
                base_pts[0], sd, s_aim, base_pts[1], saved_start_stub_mm, s_min, s_forced, true, saved_auto_bend, br_r, pipe_r_edit, "시작단(수정)",
            )
        } else {
            (Vec::new(), false)
        };
        let (e_lead_pts, e_arc) = if let Some(ed) = eff_e_dir {
            build_bend_aware_lead_points(
                base_pts[n_bp - 1], ed, e_aim, base_pts[n_bp - 2], saved_end_stub_mm, e_min, e_forced, true, saved_auto_bend, br_r, pipe_r_edit, "끝단(수정)",
            )
        } else {
            (Vec::new(), false)
        };

        let mut assembled: Vec<[f64; 3]> = Vec::with_capacity(n_bp + s_lead_pts.len() + e_lead_pts.len());
        assembled.push(base_pts[0]);
        assembled.extend(s_lead_pts.iter().copied());
        for pt in &base_pts[1..(n_bp - 1)] {
            assembled.push(*pt);
        }
        for pt in e_lead_pts.iter().rev() {
            assembled.push(*pt);
        }
        assembled.push(base_pts[n_bp - 1]);
        assembled = dedup_preserve_endpoints(&assembled, 0.5);

        let mut prot: HashSet<usize> = HashSet::new();
        if s_arc {
            for k in 1..=s_lead_pts.len().min(assembled.len().saturating_sub(2)) {
                prot.insert(k);
            }
        }
        if e_arc {
            let na = assembled.len();
            for k in 1..=e_lead_pts.len().min(na.saturating_sub(2)) {
                prot.insert(na - 1 - k);
            }
        }
        let (rpts, rcnt, _) = if saved_auto_bend && assembled.len() >= 3 && req_r_mm > 0.5 {
            round_interior_corners_for_bend_radius(&assembled, req_r_mm, &prot)
        } else {
            (assembled.clone(), 0, None)
        };
        if s_arc || e_arc || rcnt > 0 {
            rerounded_for_bend = true;
            dedup_preserve_endpoints(&rpts, 0.5)
        } else if prev_routed_pts.len() >= 2 {
            prev_routed_pts.clone()
        } else {
            base_pts.clone()
        }
    } else if p.mid_bulge_mode == "keep" && prev_routed_pts.len() >= 2 {
        prev_routed_pts.clone()
    } else {
        base_pts.clone()
    };

    let span = dist3(pts[0], *pts.last().unwrap());
    let mut target_total: Option<f64> = None;
    let mut est_min_r: Option<f64> = None;

    match p.mid_bulge_mode.as_str() {
        "keep" => {}
        "fixed_mm" => {
            if pts.len() >= 2 && p.mid_bulge_mm > 0.0 {
                let mid = [
                    0.5 * (pts[0][0] + pts.last().unwrap()[0]),
                    0.5 * (pts[0][1] + pts.last().unwrap()[1]),
                    0.5 * (pts[0][2] + pts.last().unwrap()[2]),
                ];
                let d = sag_dir_vector(&p.sag_dir_mode);
                let bulge_pt = vec_add(mid, vec_scale(d, p.mid_bulge_mm));
                let insert_at = pts.len() / 2;
                pts.insert(insert_at, bulge_pt);
            }
        }
        "catenary_extra_mm" => {
            if span > 1.0 && p.extra_length_mm > 0.0 {
                let total = span + p.extra_length_mm;
                target_total = Some(total);
                let (cat_pts, min_r) = build_catenary_points(
                    pts[0],
                    *pts.last().unwrap(),
                    total,
                    sag_dir_vector(&p.sag_dir_mode),
                    6,
                );
                if cat_pts.len() >= 2 {
                    pts = cat_pts;
                    est_min_r = min_r;
                }
            }
        }
        "catenary_target" => {
            if span > 1.0 {
                let total = p.target_length_mm.max(span);
                target_total = Some(total);
                let (cat_pts, min_r) = build_catenary_points(
                    pts[0],
                    *pts.last().unwrap(),
                    total,
                    sag_dir_vector(&p.sag_dir_mode),
                    6,
                );
                if cat_pts.len() >= 2 {
                    pts = cat_pts;
                    est_min_r = min_r;
                }
            }
        }
        _ => {}
    }

    let mut is_control_spline = rerounded_for_bend || (p.mid_bulge_mode == "keep" && old_route_kind == "control_spline_3d");

    // v1.2.4: 수정 단계에서도 선택한 장애물(`obstacle_targets`) 또는 자동 회피(`avoid_obstacles`) 지원
    let mut self_body_exclude: HashSet<&str> = HashSet::new();
    if let Some(b) = old_rec.get("body").and_then(|v| v.as_str()) {
        self_body_exclude.insert(b);
    }
    if let Some(jb) = old_rec.get("jacket_body").and_then(|v| v.as_str()) {
        self_body_exclude.insert(jb);
    }
    if let Some(arr) = old_rec.get("all_bodies").and_then(|v| v.as_array()) {
        for b in arr.iter().filter_map(|v| v.as_str()) {
            self_body_exclude.insert(b);
        }
    }
    let mut edit_selected_obstacles = extract_obstacle_body_names(&p.obstacle_targets, &self_body_exclude);
    if edit_selected_obstacles.is_empty() && p.avoid_obstacles {
        if let Some(arr) = old_rec.get("obstacle_bodies").and_then(|v| v.as_array()) {
            for bn in arr.iter().filter_map(|v| v.as_str()) {
                if !bn.is_empty() && !self_body_exclude.contains(bn) && !edit_selected_obstacles.iter().any(|x| x == bn) {
                    edit_selected_obstacles.push(bn.to_string());
                }
            }
        }
    }
    let edit_obstacle_active =
        p.obstacle_mode != "ignore_gravity" && (!edit_selected_obstacles.is_empty() || p.avoid_obstacles);
    if p.obstacle_mode == "ignore_gravity" && old_obs_mode != "ignore_gravity" && !rerounded_for_bend {
        pts = base_pts.clone();
        is_control_spline = pts.len() >= 3;
    }
    if p.obstacle_mode == "ignore_gravity" && !is_polyline_route {
        log_msg(
            Level::Info,
            "[Harness-Route] 중력·회피 무시 모드: 입력된 원본 라인/경유점 그대로 갱신합니다.",
        );
    }
    let mut edit_obstacles_checked = 0usize;
    let mut edit_obstacles_avoided = 0usize;
    let mut edit_obstacle_bodies_used = edit_selected_obstacles.clone();
    if edit_obstacle_active && !is_polyline_route && pts.len() >= 2 {
        let draped_edit = if p.obstacle_mode == "gravity_flush" {
            // v1.11.1: 수정 모드에서도 새 단자/커넥터(XT60/XT90/VG95234/핀단자)의 실제 부트 직선 길이를 반영해 급꺾임 원천 차단!
            let min_s_for_new = if crate::specs::is_builtin_connector_finish(&p.terminal_finish) {
                let (_, rear_mm) = crate::specs::builtin_connector_profile_mm(&p.terminal_finish);
                rear_mm + p.terminal_straight_mm.max(6.0)
            } else if is_vg95234_finish(&p.terminal_finish) {
                20.0 + p.terminal_straight_mm.max(6.0)
            } else if p.terminal_finish == "pin_terminal" {
                14.0 + p.terminal_straight_mm.max(5.0)
            } else {
                saved_start_min_stub
            };
            let min_e_for_new = if crate::specs::is_builtin_connector_finish(new_e_fin_eff) {
                let (_, rear_mm) = crate::specs::builtin_connector_profile_mm(new_e_fin_eff);
                rear_mm + p.terminal_straight_mm.max(6.0)
            } else if is_vg95234_finish(new_e_fin_eff) {
                20.0 + p.terminal_straight_mm.max(6.0)
            } else if new_e_fin_eff == "pin_terminal" {
                14.0 + p.terminal_straight_mm.max(5.0)
            } else {
                saved_end_min_stub
            };
            let s_stem = if min_s_for_new > 0.5 { min_s_for_new.clamp(4.0, 45.0) } else { 0.0 };
            let e_stem = if min_e_for_new > 0.5 { min_e_for_new.clamp(4.0, 45.0) } else { 0.0 };
            // v1.7.7: 기존 주름관/두꺼운 피복의 외경·곡률반경을 반영해 하네스 수정 시에도 바닥 밀착 높이·곡률 유지
            let mut eff_drape_od = bundle_od;
            let mut eff_drape_req_r = req_r_mm;
            if let Some(sl_arr) = old_rec.get("sleeves").and_then(|v| v.as_array()) {
                for sl in sl_arr {
                    let auto_lift = sl
                        .get("auto_adjust_floor_height")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(true);
                    if auto_lift {
                        if let Some(sod) = sl
                            .get("sleeve_od_mm")
                            .or_else(|| sl.get("od_mm"))
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite())
                        {
                            eff_drape_od = eff_drape_od.max(sod);
                        }
                    }
                    let apply_r = sl
                        .get("apply_sleeve_bend_radius")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(false);
                    if apply_r {
                        if let Some(sr) = sl
                            .get("sleeve_req_r_mm")
                            .and_then(|v| v.as_f64())
                            .filter(|v| v.is_finite() && *v > 0.0)
                        {
                            eff_drape_req_r = eff_drape_req_r.max(sr);
                        }
                    }
                }
            }
            if eff_drape_od > bundle_od + 0.1 || eff_drape_req_r > req_r_mm + 0.1 {
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Edit] 기존 피복 외경·곡률반경 반영(Ø{eff_drape_od:.1}mm, R_min={eff_drape_req_r:.1}mm)으로 중력 안착·곡률 유지"
                    ),
                );
            }
            drape_cable_with_gravity(
                &base_pts,
                saved_start_exit_pre,
                s_stem,
                saved_end_exit_pre,
                e_stem,
                eff_drape_od,
                eff_drape_req_r,
                &edit_selected_obstacles,
                &self_body_exclude,
                p.obstacle_clearance_mm,
                &p.gravity_dir,
            )
        } else {
            None
        };

        if let Some((draped_pts, checked, hits, bodies_used)) = draped_edit {
            pts = draped_pts;
            is_control_spline = pts.len() >= 3;
            edit_obstacles_checked = checked;
            edit_obstacles_avoided = hits;
            if !edit_selected_obstacles.is_empty() {
                edit_obstacle_bodies_used = bodies_used;
            }
            // v1.30.0: 중력 안착/보스 우회 후에도 최소 곡률 반경(req_r_mm)을 재라운딩해 급꺾임 제거!
            if p.auto_bend_radius && req_r_mm > 0.5 && pts.len() >= 5 {
                let mut prot: HashSet<usize> = HashSet::new();
                prot.insert(0);
                prot.insert(1);
                let pn = pts.len();
                prot.insert(pn - 1);
                prot.insert(pn - 2);
                let (rpts, rcnt, _) = round_interior_corners_for_bend_radius(&pts, req_r_mm, &prot);
                if rcnt > 0 {
                    pts = dedup_preserve_endpoints(&rpts, 0.5);
                    is_control_spline = pts.len() >= 3;
                }
            }
        } else {
            // v1.3.0: 단순 우회(avoid_only) 모드에서 기존 중력 밀착 잔재가 남지 않도록 원본 핵심 경유점에서 재계산!
            if old_obs_mode == "gravity_flush" && p.obstacle_mode == "avoid_only" && !rerounded_for_bend {
                pts = base_pts.clone();
            }
            let eff_avoid_clear = if p.obstacle_mode == "avoid_only" && p.obstacle_clearance_mm <= 0.01 {
                log_msg(
                    Level::Info,
                    "[Harness-Avoid] 단순 우회 모드: 이격 여유가 0.0mm이므로 바닥 밀착과 구분하기 위해 기본 2.5mm 이격을 자동 적용합니다.",
                );
                2.5
            } else {
                p.obstacle_clearance_mm
            };
            let prot_s = if saved_start_min_stub > 0.5 && pts.len() >= 3 { 2 } else { 1 };
            let prot_e = if saved_end_min_stub > 0.5 && pts.len() >= 3 { 2 } else { 1 };
            let exempt_s = if saved_start_min_stub > 0.5 { saved_start_min_stub.clamp(4.0, 28.0) } else { 3.5 };
            let exempt_e = if saved_end_min_stub > 0.5 { saved_end_min_stub.clamp(4.0, 28.0) } else { 3.5 };
            let (checked, hits, bodies_used) = avoid_scene_obstacles(
                &mut pts,
                is_control_spline,
                bundle_od,
                &edit_selected_obstacles,
                &self_body_exclude,
                eff_avoid_clear,
                prot_s,
                prot_e,
                exempt_s,
                exempt_e,
            );
            edit_obstacles_checked = checked;
            edit_obstacles_avoided = hits;
            if !edit_selected_obstacles.is_empty() {
                edit_obstacle_bodies_used = bodies_used;
            }
            if hits > 0 && pts.len() >= 3 {
                is_control_spline = true;
                if p.auto_bend_radius && req_r_mm > 0.5 {
                    let empty_prot: HashSet<usize> = HashSet::new();
                    let (rpts, rcnt, _) = round_interior_corners_for_bend_radius(&pts, req_r_mm, &empty_prot);
                    if rcnt > 0 {
                        pts = dedup_preserve_endpoints(&rpts, 0.5);
                        let (_, rehits, _) = avoid_scene_obstacles(
                            &mut pts,
                            true,
                            bundle_od,
                            &edit_selected_obstacles,
                            &self_body_exclude,
                            eff_avoid_clear,
                            prot_s,
                            prot_e,
                            exempt_s,
                            exempt_e,
                        );
                        edit_obstacles_avoided += rehits;
                    }
                }
            }
            let other_h = collect_other_harness_body_names(&self_body_exclude);
            if !other_h.is_empty() && pts.len() >= 3 {
                let up_v = vec_scale(sag_dir_vector(&p.gravity_dir), -1.0);
                let lifted = lift_over_existing_harnesses(
                    &mut pts,
                    &other_h,
                    up_v,
                    bundle_od * 0.5,
                    eff_avoid_clear,
                    prot_s,
                    prot_e,
                );
                if lifted > 0 {
                    edit_obstacles_avoided += lifted;
                    is_control_spline = true;
                    log_msg(
                        Level::Info,
                        &format!("[Harness-Cross] 기존 하네스 {}개 교차 → 위로 넘어가기 {}곳 보정", other_h.len(), lifted),
                    );
                }
            }
        }
    }

    let edit_route_kind_for_sample = if is_polyline_route {
        "polyline_fillet"
    } else if is_control_spline {
        "control_spline_3d"
    } else {
        "auto_spline_3d"
    };
    let (sample_pts, sample_cum_s) = sample_centerline_for_kind(&pts, edit_route_kind_for_sample);
    let measured_len = if is_polyline_route {
        pts.windows(2).map(|w| dist3(w[0], w[1])).sum()
    } else if is_control_spline {
        sample_cum_s.last().copied().unwrap_or_else(|| estimate_spline3d_length(&pts))
    } else {
        estimate_spline3d_length(&pts)
    };
    let cut_len = measured_len + 2.0 * p.end_slack_mm.max(0.0);
    if est_min_r.is_none() {
        est_min_r = if is_polyline_route {
            min_bend_radius_for_route(&pts, edit_route_kind_for_sample, req_r_mm).map(|(r, _)| r)
        } else {
            compute_min_curvature_radius(&sample_pts).map(|(r, _)| r)
        };
    }
    let (length_status, bend_status, overall_status) = evaluate_feasibility(
        target_total.unwrap_or(measured_len),
        span,
        est_min_r,
        bundle_od,
        req_r_mm,
    );

    let mut run_id = next_harness_run_id();
    for rec in map.values() {
        if let Some(arr) = rec.get("all_bodies").and_then(|v| v.as_array()) {
            for b in arr.iter().filter_map(|v| v.as_str()) {
                if let Some(idx) = b.find("_R") {
                    let digits: String = b[idx + 2..].chars().take_while(|c| c.is_ascii_digit()).collect();
                    if let Ok(n) = digits.parse::<u64>() {
                        if n >= run_id {
                            run_id = n + 1;
                        }
                    }
                }
            }
        }
    }
    let area_sq = estimate_area_sq(spec_key, single_core_od);
    let (eff_strip_s, eff_strip_e) = resolve_eff_strip_lens(
        p.strip_jacket,
        p.auto_strip_length,
        p.strip_start_mm,
        p.strip_end_mm,
        area_sq,
        single_core_od,
        &p.terminal_finish,
        &p.terminal_end_finish,
        &p.ring_bolt_size,
    );
    let do_strip = !twin_bare_edit && p.strip_jacket && (eff_strip_s > 0.2 || eff_strip_e > 0.2);
    let mut path_sketch: Value = json!(null);
    let saved_start_nf = resolved_s_nf;
    let saved_end_nf = resolved_e_nf;
    let saved_start_exit = saved_start_exit_pre;
    let saved_end_exit = saved_end_exit_pre;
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
    let eff_start_fin_for_build = if is_vg95234_finish(&p.terminal_finish) {
        "none"
    } else {
        p.terminal_finish.as_str()
    };
    let eff_end_fin_for_build = if is_vg95234_finish(&p.terminal_end_finish) {
        "none"
    } else {
        p.terminal_end_finish.as_str()
    };
    let term_opts = TerminalOptions {
        start_finish: eff_start_fin_for_build,
        end_finish: eff_end_fin_for_build,
        length_mm: p.terminal_length_mm,
        area_sq,
        bolt_size: &p.ring_bolt_size,
        orient: &p.terminal_orient,
        anchor: &p.terminal_anchor,
        start_face_normal: saved_start_nf,
        end_face_normal: saved_end_nf,
        start_exit_dir: saved_start_exit,
        end_exit_dir: saved_end_exit,
        multi_core_mode: &saved_multi_mode,
        start_core_finishes: &saved_s_fins,
        end_core_finishes: &saved_e_fins,
        start_core_targets: &[],
        end_core_targets: &[],
        straight_margin_mm: Some(p.terminal_straight_mm),
    };
    let _core_color_guard = crate::strip_engine::CoreColorGuard::enter(old_rec.get("core_assignments"));
    let _edit_state_guard = ActiveBuildStateGuard::enter(
        &p.start_conn_gender,
        &p.end_conn_gender,
        eff_s_angle_deg,
        eff_e_angle_deg,
        p.twin_polarized_no_jacket && !has_military_edit,
    );

    let mut built = if do_strip {
        let kind = if is_polyline_route {
            "polyline_fillet"
        } else if is_control_spline {
            "control_spline_3d"
        } else {
            "auto_spline_3d"
        };
        build_stripped_from_points_kind(
            &pts,
            kind,
            is_polyline_route,
            req_r_mm,
            true,
            run_id,
            &tag,
            bundle_od,
            single_core_od,
            p.wire_count,
            &p.harness_style,
            p.tube_wall_mm,
            eff_strip_s,
            eff_strip_e,
            p.strip_spread_mm,
            p.assign_colors,
            term_opts,
            p.add_marker_sleeves,
            p.add_clamps,
            &p.clamp_mode,
            p.clamp_width_mm,
            p.clamp_thickness_mm,
        )?
    } else if is_polyline_route {
        let req_body = format!("Harness_R{run_id}_{tag}_Edit");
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
            &p.harness_style,
            p.tube_wall_mm,
            p.add_clamps,
            &p.clamp_mode,
            p.clamp_width_mm,
            p.clamp_thickness_mm,
            p.strip_jacket,
            p.assign_colors,
            true,
            term_opts,
        )?;
        if let Some(ref jsk) = b.jacket_sketch {
            path_sketch = jsk.clone();
        }
        b
    } else {
        let sk_name = format!("Harness3D_R{run_id}_{tag}_Edit");
        let sk_res = run_cmd("sketch.create3d", json!({ "name": sk_name }))?;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let pts_json: Vec<Value> = pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
        let sp_res = if pts.len() == 2 {
            run_cmd("sketch.line3d", json!({ "points": pts_json }))?
        } else if is_control_spline && pts.len() >= 3 {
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
        path_sketch = sk_ref.clone();
        let sk_label = value_to_label(&sk_ref);
        let req_body = format!("Harness_R{run_id}_{tag}_Sk{sk_label}");
        let first_try = build_nonstripped_cable_with_terminals_kind(
            Some(PipePath::Sketch {
                sketch: &sk_ref,
                curves: &curves,
            }),
            &pts,
            edit_route_kind_for_sample,
            false,
            false,
            if saved_auto_bend { req_r_mm } else { 0.0 },
            true,
            &req_body,
            run_id,
            &tag,
            bundle_od,
            single_core_od,
            &p.harness_style,
            p.tube_wall_mm,
            p.add_clamps,
            &p.clamp_mode,
            p.clamp_width_mm,
            p.clamp_thickness_mm,
            p.strip_jacket,
            p.assign_colors,
            true,
            term_opts.clone(),
        );
        let mut b = match first_try {
            Ok(built_ok) => built_ok,
            Err(e) if {
                let msg = format!("{e:?}");
                pts.len() >= 4
                    && (msg.contains("NonMonotonic")
                        || msg.contains("CurveCusp")
                        || msg.contains("SMLib sweep"))
            } => {
                // v1.10.4: 수직 커넥터(Molex/M12/VG95234 등) 직후 급반전(145°+)으로 SMLib 실패 시
                // 내부 제어점을 부드럽게 3패스 완화 후 자동 재시도!
                // v1.10.6: 실패한 시도에서 남은 임시 스케치 + CableSk 잔여 피처까지 모두 정리
                let mut stale_ids: Vec<u64> = Vec::new();
                if let Some(old_sk_id) = sk_ref.as_u64() {
                    stale_ids.push(old_sk_id);
                }
                let stale_prefix = format!("Harness3D_R{run_id}_{tag}_");
                if let Ok(doc_st) = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": false })) {
                    if let Some(tl) = doc_st.get("timeline").and_then(|v| v.as_array()) {
                        for row in tl {
                            let rname = row.get("name").and_then(|v| v.as_str()).unwrap_or("");
                            if rname.starts_with(&stale_prefix) {
                                if let Some(fid) = row.get("id").and_then(|v| v.as_u64()) {
                                    if !stale_ids.contains(&fid) {
                                        stale_ids.push(fid);
                                    }
                                }
                            }
                        }
                    }
                }
                if !stale_ids.is_empty() {
                    stale_ids.sort_unstable();
                    stale_ids.reverse();
                    let _ = run_cmd("timeline.delete", json!({ "features": stale_ids }));
                }
                let mut smooth_pts = pts.clone();
                let n = smooth_pts.len();
                // v1.10.6: VG95234·내장 7종 커넥터·핀단자의 수직 진출 제어점은 보호하고 중간 구간만 완화!
                let pin_s = if saved_start_min_stub > 0.5
                    || is_vg95234_finish(&p.terminal_finish)
                    || crate::specs::is_builtin_connector_finish(&p.terminal_finish)
                {
                    3.min(n / 3).max(1)
                } else {
                    1
                };
                let pin_e = if saved_end_min_stub > 0.5
                    || is_vg95234_finish(new_e_fin_eff)
                    || crate::specs::is_builtin_connector_finish(new_e_fin_eff)
                {
                    3.min(n / 3).max(1)
                } else {
                    1
                };
                if n > pin_s + pin_e + 1 {
                    for _ in 0..3 {
                        let prev = smooth_pts.clone();
                        for i in pin_s..(n - pin_e) {
                            for k in 0..3 {
                                smooth_pts[i][k] =
                                    prev[i][k] * 0.50 + (prev[i - 1][k] + prev[i + 1][k]) * 0.25;
                            }
                        }
                    }
                }
                sanitize_control_points_for_smlib_pipe(&mut smooth_pts, bundle_od * 0.5, pin_s, pin_e);
                pts = smooth_pts;
                log_msg(
                    Level::Warn,
                    "[Harness-Edit] SMLib 자가교차/꺾임 감지 → 제어점 부드럽게 완화 후 자동 재시도합니다.",
                );
                let retry_run_id = next_harness_run_id();
                run_id = retry_run_id;
                let sk_name2 = format!("Harness3D_R{retry_run_id}_{tag}_EditFix");
                let sk_res2 = run_cmd("sketch.create3d", json!({ "name": sk_name2 }))?;
                let mut sk_ref2 = extract_scalar_sketch_ref(&sk_res2).unwrap_or_else(|| json!(sk_name2));
                let pts_json2: Vec<Value> = pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
                let sp_res2 = run_cmd("sketch.spline3d.control_point", json!({ "points": pts_json2 }))?;
                let curves2 = extract_created_curves_3d(&sp_res2);
                let fin_res2 = run_cmd("sketch.finish", json!({}))?;
                if sk_ref2.is_string() {
                    if let Some(fin_id) = extract_scalar_sketch_ref(&fin_res2).filter(|v| v.is_number()) {
                        sk_ref2 = fin_id;
                    }
                }
                sk_ref = sk_ref2.clone();
                path_sketch = sk_ref2.clone();
                let sk_label2 = value_to_label(&sk_ref2);
                let req_body2 = format!("Harness_R{retry_run_id}_{tag}_Sk{sk_label2}");
                build_nonstripped_cable_with_terminals_kind(
                    Some(PipePath::Sketch {
                        sketch: &sk_ref2,
                        curves: &curves2,
                    }),
                    &pts,
                    "control_spline_3d",
                    false,
                    false,
                    if saved_auto_bend { req_r_mm } else { 0.0 },
                    true,
                    &req_body2,
                    retry_run_id,
                    &tag,
                    bundle_od,
                    single_core_od,
                    &p.harness_style,
                    p.tube_wall_mm,
                    p.add_clamps,
                    &p.clamp_mode,
                    p.clamp_width_mm,
                    p.clamp_thickness_mm,
                    p.strip_jacket,
                    p.assign_colors,
                    true,
                    term_opts,
                )?
            }
            Err(e) => return Err(e),
        };
        let is_twin_built_edit = b.jacket_body.is_none()
            && b.all_bodies.iter().any(|bn| bn.ends_with("_Pos_Red"));
        if is_twin_built_edit {
            // v1.16.0: 수정 후에도 XT30/60/90 적·흑 2선 사이 기준 중심선 스케치가 남지 않도록 즉시 삭제
            if let Some(sk_id) = sk_ref.as_u64() {
                let _ = run_cmd("timeline.delete", json!({ "features": [sk_id] }));
            }
            path_sketch = b.jacket_sketch.clone().unwrap_or(Value::Null);
        } else {
            if let Some(sk_id) = sk_ref.as_u64() {
                push_unique_u64(&mut b.owned_features, sk_id);
            }
            push_unique_val(&mut b.owned_sketches, &sk_ref);
            if b.jacket_sketch.is_none() {
                b.jacket_sketch = Some(sk_ref);
            }
        }
        b
    };

    // 단심 인출선 고유 색상 및 사용자 지정 외피 색상(`jacket_color`) 적용
    if p.wire_count == 1 && p.assign_colors {
        if let Some(hex) = old_rec.get("core_color_hex").and_then(|v| v.as_str()).filter(|s| !s.is_empty()) {
            let _ = run_cmd("appearance.assign", json!({ "bodies": [&built.primary_body], "color": hex }));
        }
    }
    let eff_jacket_color = if p.jacket_color != "auto" {
        p.jacket_color.as_str()
    } else {
        old_rec.get("jacket_color").and_then(|v| v.as_str()).unwrap_or("auto")
    };
    let eff_jhex_opt = crate::specs::resolve_swatch_color_hex(eff_jacket_color).or_else(|| {
        if has_military_edit && eff_jacket_color == "auto" {
            Some("#1f2937")
        } else {
            None
        }
    });
    let is_twin_edit_color = built.jacket_body.is_none()
        && built.all_bodies.iter().any(|bn| bn.ends_with("_Pos_Red"));
    if !is_twin_edit_color {
        if let Some(jhex) = eff_jhex_opt {
            let tgt_b = built
                .jacket_body
                .as_deref()
                .unwrap_or(built.primary_body.as_str());
            let _ = run_cmd("appearance.assign", json!({ "bodies": [tgt_b], "color": jhex }));
        }
    }

    // 기존 보호 피복/슬리브가 있었다면 새 규격(외경)·경로에 맞춰 자동 재생성 (기존 삭제 시 피복 유실 방지)
    let old_sleeves: Vec<Value> = old_rec
        .get("sleeves")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let old_total_len = old_rec
        .get("measured_length_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(measured_len);
    let is_twin_final_edit = built.jacket_body.is_none()
        && built.all_bodies.iter().any(|bn| bn.ends_with("_Pos_Red"));
    let new_sleeves = if !old_sleeves.is_empty() && p.delete_old_body {
        let sl_pts = built.cable_curve_pts.as_deref().unwrap_or(&pts);
        let sl_kind = built
            .cable_curve_kind
            .as_deref()
            .unwrap_or(edit_route_kind_for_sample);
        let sl_bundle_od = if is_twin_final_edit {
            crate::specs::effective_twin_sleeve_base_od(single_core_od, bundle_od)
        } else {
            bundle_od
        };
        let (uslv, sbodies, sfeats, ssks) = crate::branch_sleeve_mod::rebuild_sleeves_on_path(
            &hid,
            &old_sleeves,
            old_total_len,
            sl_pts,
            sl_kind,
            sl_bundle_od,
            run_id,
        );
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
        old_sleeves
    };

    // VG95234 커넥터 바디·피처 보호 (규격 변경 시 유지, 부트 각도/방향 변경 시 새 커넥터로 교체)
    let doc_snap = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
    let vg_keep = collect_protected_vg_assets(&old_rec, doc_snap.as_ref());
    let (final_vg_s_bodies, final_vg_s_feats, final_vg_s_sks, final_vg_s_shell) = match &rebuilt_vg_s {
        Some(vg) => (
            vg.all_bodies.clone(),
            vg.owned_features.clone(),
            vg.owned_sketches.clone(),
            json!(vg.shell_size),
        ),
        None if is_vg95234_finish(&p.terminal_finish) => (
            vg_keep.start_bodies.clone(),
            vg_keep.start_features.clone(),
            vg_keep.start_sketches.clone(),
            old_rec.get("vg95234_start_shell").cloned().unwrap_or(Value::Null),
        ),
        None => (Vec::new(), Vec::new(), Vec::new(), Value::Null),
    };
    let (final_vg_e_bodies, final_vg_e_feats, final_vg_e_sks, final_vg_e_shell) = match &rebuilt_vg_e {
        Some(vg) => (
            vg.all_bodies.clone(),
            vg.owned_features.clone(),
            vg.owned_sketches.clone(),
            json!(vg.shell_size),
        ),
        None if is_vg95234_finish(new_e_fin_eff) => (
            vg_keep.end_bodies.clone(),
            vg_keep.end_features.clone(),
            vg_keep.end_sketches.clone(),
            old_rec.get("vg95234_end_shell").cloned().unwrap_or(Value::Null),
        ),
        None => (Vec::new(), Vec::new(), Vec::new(), Value::Null),
    };
    for vb in final_vg_s_bodies.iter().chain(final_vg_e_bodies.iter()) {
        if !built.all_bodies.contains(vb) {
            built.all_bodies.push(vb.clone());
        }
        if !built.terminal_bodies.contains(vb) {
            built.terminal_bodies.push(vb.clone());
        }
    }
    for vf in final_vg_s_feats.iter().chain(final_vg_e_feats.iter()) {
        push_unique_u64(&mut built.owned_features, *vf);
    }
    for vs in final_vg_s_sks.iter().chain(final_vg_e_sks.iter()) {
        push_unique_val(&mut built.owned_sketches, vs);
    }

    if path_sketch.is_null() {
        if let Some(ref jsk) = built.jacket_sketch {
            path_sketch = jsk.clone();
        }
    }

    if p.hide_helper_sketches {
        hide_sketches_in_browser(&built.owned_sketches);
    }

    let actual_body = built.primary_body.clone();
    let hollowed = built.hollowed;

    // Create-Then-Delete: 새 바디 생성 성공 후 이전 경로(스케치+종속 파이프+바디+빈 그룹) 완전 삭제 (VG95234 제외)
    let new_body_set: HashSet<&str> = built.all_bodies.iter().map(String::as_str).collect();
    let new_feature_set: HashSet<u64> = built.owned_features.iter().copied().collect();
    let old_body = old_rec.get("body").and_then(|v| v.as_str()).unwrap_or("").to_string();
    let (old_body_deleted, old_features_deleted, old_bodies_removed) = if p.delete_old_body {
        cleanup_old_harness_with_doc(
            &old_rec,
            run_id,
            &new_body_set,
            &new_feature_set,
            false,
            doc_snap.as_ref(),
        )
    } else {
        (false, 0, Vec::new())
    };

    let edit_custom_disp = if !p.custom_name.trim().is_empty() {
        p.custom_name.trim().to_string()
    } else {
        old_rec.get("display_name").and_then(|v| v.as_str()).unwrap_or("").trim().to_string()
    };
    let edit_eff_label = if edit_custom_disp.is_empty() { hid.clone() } else { edit_custom_disp.clone() };
    let body_group = if p.group_bodies {
        group_harness_bodies(&format!("{edit_eff_label} · {tag}"), &built.all_bodies, in_preview)
    } else {
        None
    };
    let timeline_group = if p.group_timeline {
        group_harness_timeline(&format!("{edit_eff_label} · {tag}"), &built.owned_features, in_preview)
    } else {
        None
    };

    let new_route_kind = if is_polyline_route {
        "polyline_fillet"
    } else if is_control_spline {
        "control_spline_3d"
    } else {
        "auto_spline_3d"
    };

    let new_rec = json!({
        "harness_id": hid,
        "display_name": edit_custom_disp,
        "route_kind": new_route_kind,
        "corner_fillet": if is_polyline_route { corner_fillet_info("auto", req_r_mm, true) } else { Value::Null },
        "owns_primary_sketch": true,
        "raw_guide_waypoints": base_pts,
        "base_waypoints": base_pts,
        "spline_points": pts,
        "cable_points": built.cable_curve_pts.as_ref().unwrap_or(&pts),
        "cable_route_kind": built.cable_curve_kind.as_deref().unwrap_or(new_route_kind),
        "sketch": path_sketch,
        "jacket_sketch": built.jacket_sketch,
        "cores_sketch": built.cores_sketch,
        "owned_sketches": built.owned_sketches,
        "owned_features": built.owned_features,
        "body_group": body_group,
        "timeline_group": timeline_group,
        "body": actual_body,
        "jacket_body": built.jacket_body,
        "start_core_bodies": built.start_core_bodies,
        "end_core_bodies": built.end_core_bodies,
        "terminal_bodies": built.terminal_bodies,
        "clamps": built.clamps,
        "all_bodies": built.all_bodies,
        "sizing_mode": p.sizing_mode,
        "wire_spec": p.wire_spec,
        "custom_wire_spec_id": p.custom_wire_spec_id.trim(),
        "wire_count": p.wire_count,
        "custom_od_mm": p.custom_od_mm,
        "bundle_od_mm": bundle_od,
        "single_core_od_mm": single_core_od,
        "harness_style": p.harness_style,
        "tube_wall_mm": p.tube_wall_mm,
        "routing_duty": p.routing_duty,
        "bend_mult_override": p.bend_mult_override,
        "bend_radius_mm": p.bend_radius_mm,
        "start_stub_mm": saved_start_stub_mm,
        "end_stub_mm": saved_end_stub_mm,
        "auto_bend_radius": saved_auto_bend,
        "start_min_stub_mm": saved_start_min_stub,
        "end_min_stub_mm": saved_end_min_stub,
        "bend_mult_effective": eff_bend_mult,
        "req_r_mm": req_r_mm,
        "bend_factor": eff_bend_mult,
        "add_clamps": p.add_clamps,
        "clamp_mode": p.clamp_mode,
        "clamp_width_mm": p.clamp_width_mm,
        "clamp_thickness_mm": p.clamp_thickness_mm,
        "strip_jacket": p.strip_jacket,
        "auto_strip_length": p.auto_strip_length,
        "strip_start_mm": eff_strip_s,
        "strip_end_mm": eff_strip_e,
        "jacket_wall_mm": p.jacket_wall_mm,
        "strip_spread_mm": p.strip_spread_mm,
        "assign_colors": p.assign_colors,
        "jacket_color": eff_jacket_color,
        "avoid_obstacles": edit_obstacle_active,
        "obstacle_mode": p.obstacle_mode,
        "gravity_dir": p.gravity_dir,
        "obstacle_bodies": edit_obstacle_bodies_used,
        "obstacle_clearance_mm": p.obstacle_clearance_mm,
        "obstacles_checked": edit_obstacles_checked,
        "obstacles_avoided": edit_obstacles_avoided,
        "own_component": p.own_component || old_rec.get("own_component").and_then(|v| v.as_bool()).unwrap_or(false),
        "component_id": old_rec.get("component_id").cloned().unwrap_or(Value::Null),
        "terminal_finish": p.terminal_finish,
        "terminal_end_finish": p.terminal_end_finish,
        "multi_core_end_mode": saved_multi_mode,
        "start_core_finishes": saved_s_fins,
        "end_core_finishes": saved_e_fins,
        "ring_bolt_size": p.ring_bolt_size,
        "terminal_orient": p.terminal_orient,
        "terminal_anchor": p.terminal_anchor,
        "terminal_length_mm": p.terminal_length_mm,
        "terminal_straight_mm": p.terminal_straight_mm,
        "start_face_normal": saved_start_nf,
        "end_face_normal": saved_end_nf,
        "start_mount_point": resolved_s_mount_pt,
        "end_mount_point": resolved_e_mount_pt,
        "start_term_offset_mm": new_s_off_mm,
        "end_term_offset_mm": new_e_off_mm,
        "start_exit_dir": saved_start_exit,
        "end_exit_dir": saved_end_exit,
        "start_term_orient": eff_s_orient_vg,
        "end_term_orient": eff_e_orient_vg,
        "cross_layer": old_rec.get("cross_layer").and_then(|v| v.as_i64()).unwrap_or(0).clamp(-10, 10),
        "start_conn_gender": p.start_conn_gender,
        "end_conn_gender": p.end_conn_gender,
        "twin_polarized_no_jacket": p.twin_polarized_no_jacket,
        "mil_start_part": crate::specs::format_military_part_code(&p.terminal_finish, &p.start_conn_gender, bundle_od, p.wire_count),
        "mil_end_part": crate::specs::format_military_part_code(new_e_fin_eff, &p.end_conn_gender, bundle_od, p.wire_count),
        "twin_polarized_built": is_twin_final_edit,
        "start_term_angle_deg": eff_s_angle_deg,
        "end_term_angle_deg": eff_e_angle_deg,
        "start_flip_face": p.start_flip_face,
        "end_flip_face": p.end_flip_face,
        "vg95234_start_shell": final_vg_s_shell,
        "vg95234_end_shell": final_vg_e_shell,
        "vg95234_start_kind": rebuilt_vg_s.as_ref().map(|v| json!(v.conn_kind)).unwrap_or_else(|| if is_vg95234_finish(&p.terminal_finish) { old_rec.get("vg95234_start_kind").cloned().unwrap_or_else(|| json!(eff_vg_kind_s_edit)) } else { Value::Null }),
        "vg95234_end_kind": rebuilt_vg_e.as_ref().map(|v| json!(v.conn_kind)).unwrap_or_else(|| if is_vg95234_finish(new_e_fin_eff) { old_rec.get("vg95234_end_kind").cloned().unwrap_or_else(|| json!(eff_vg_kind_e_edit)) } else { Value::Null }),
        "vg95234_start_contact": rebuilt_vg_s.as_ref().map(|v| json!(v.contact_gender)).unwrap_or_else(|| if is_vg95234_finish(&p.terminal_finish) { old_rec.get("vg95234_start_contact").cloned().unwrap_or_else(|| json!(if resolve_vg95234_is_male_pins(eff_vg_kind_s_edit, &p.start_conn_gender) { "pin" } else { "socket" })) } else { Value::Null }),
        "vg95234_end_contact": rebuilt_vg_e.as_ref().map(|v| json!(v.contact_gender)).unwrap_or_else(|| if is_vg95234_finish(new_e_fin_eff) { old_rec.get("vg95234_end_contact").cloned().unwrap_or_else(|| json!(if resolve_vg95234_is_male_pins(eff_vg_kind_e_edit, &p.end_conn_gender) { "pin" } else { "socket" })) } else { Value::Null }),
        "vg95234_start_contact_size": rebuilt_vg_s.as_ref().map(|v| json!(v.contact_size)).unwrap_or_else(|| if is_vg95234_finish(&p.terminal_finish) { old_rec.get("vg95234_start_contact_size").cloned().unwrap_or(Value::Null) } else { Value::Null }),
        "vg95234_end_contact_size": rebuilt_vg_e.as_ref().map(|v| json!(v.contact_size)).unwrap_or_else(|| if is_vg95234_finish(new_e_fin_eff) { old_rec.get("vg95234_end_contact_size").cloned().unwrap_or(Value::Null) } else { Value::Null }),
        "vg_conn_kind": eff_vg_kind_fallback,
        "start_vg_conn_kind": eff_vg_kind_s_edit,
        "end_vg_conn_kind": eff_vg_kind_e_edit,
        "vg_shell_size": p.vg_shell_size,
        "vg_start_bodies": final_vg_s_bodies,
        "vg_start_features": final_vg_s_feats,
        "vg_start_sketches": final_vg_s_sks,
        "vg_end_bodies": final_vg_e_bodies,
        "vg_end_features": final_vg_e_feats,
        "vg_end_sketches": final_vg_e_sks,
        "parent_harness_id": old_rec.get("parent_harness_id").cloned().unwrap_or(Value::Null),
        "attach_mode": old_rec.get("attach_mode").cloned().unwrap_or(Value::Null),
        "core_index": old_rec.get("core_index").cloned().unwrap_or(Value::Null),
        "core_color": old_rec.get("core_color").cloned().unwrap_or(Value::Null),
        "core_color_hex": old_rec.get("core_color_hex").cloned().unwrap_or(Value::Null),
        "core_assignments": old_rec.get("core_assignments").cloned().unwrap_or(Value::Null),
        "load_current_a": old_rec.get("load_current_a").cloned().unwrap_or(Value::Null),
        "breakout_mm": old_rec.get("breakout_mm").cloned().unwrap_or(Value::Null),
        "breakout_pct": old_rec.get("breakout_pct").cloned().unwrap_or(Value::Null),
        "add_y_boot": old_rec.get("add_y_boot").cloned().unwrap_or(Value::Null),
        "add_marker_sleeves": p.add_marker_sleeves,
        "hide_helper_sketches": p.hide_helper_sketches,
        "group_bodies": p.group_bodies,
        "group_timeline": p.group_timeline,
        "mid_bulge_mode": p.mid_bulge_mode,
        "sag_dir_mode": p.sag_dir_mode,
        "mid_bulge_mm": p.mid_bulge_mm,
        "extra_length_mm": p.extra_length_mm,
        "target_length_mm": p.target_length_mm,
        "end_slack_mm": p.end_slack_mm,
        "from_port": old_rec.get("from_port").cloned().unwrap_or(Value::Null),
        "to_port": old_rec.get("to_port").cloned().unwrap_or(Value::Null),
        "signal_name": old_rec.get("signal_name").cloned().unwrap_or(Value::Null),
        "branches": old_rec.get("branches").cloned().unwrap_or_else(|| json!([])),
        "sleeves": new_sleeves,
        "is_splice": old_rec.get("is_splice").cloned().unwrap_or(Value::Null),
        "splice_label": old_rec.get("splice_label").cloned().unwrap_or(Value::Null),
        "y_boot_body": old_rec.get("y_boot_body").cloned().unwrap_or(Value::Null),
        "merged_from": old_rec.get("merged_from").cloned().unwrap_or(Value::Null),
        "start_core_targets": old_rec.get("start_core_targets").cloned().unwrap_or(Value::Null),
        "end_core_targets": old_rec.get("end_core_targets").cloned().unwrap_or(Value::Null),
        "drc_marker_bodies": old_rec.get("drc_marker_bodies").cloned().unwrap_or(Value::Null),
        "drc_marker_features": old_rec.get("drc_marker_features").cloned().unwrap_or(Value::Null),
        "drc_tinted_body": if eff_jacket_color != old_rec.get("jacket_color").and_then(|v| v.as_str()).unwrap_or("auto") {
            json!("")
        } else {
            old_rec.get("drc_tinted_body").cloned().unwrap_or(Value::Null)
        },
        "measured_length_mm": measured_len,
        "estimated_cut_length_mm": cut_len,
        "overall_status": overall_status
    });
    save_harness_record_inner(&hid, new_rec, in_preview);

    let final_est_min_r = built
        .cable_curve_pts
        .as_deref()
        .and_then(|cpts| {
            let ck = built.cable_curve_kind.as_deref().unwrap_or(new_route_kind);
            min_bend_radius_for_route(cpts, ck, req_r_mm).map(|(r, _)| r)
        })
        .or(est_min_r);
    let r_edit_str = final_est_min_r
        .map(|r| format!("{r:.1}mm"))
        .unwrap_or_else(|| "직선".to_string());

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Edit] {hid} 갱신 완료: {actual_body} | 규격={} × {}심(외피 Ø{bundle_od:.2}mm) | 굽힘R={req_r_mm:.1}mm(실측={r_edit_str}) | 탈피={:.1}/{:.1}mm | 길이={measured_len:.1}mm(절단 {cut_len:.1}mm) | 이전경로/피처삭제={}개, 폴백바디삭제={}개 | 판정={overall_status}",
            p.wire_spec,
            p.wire_count,
            if do_strip { eff_strip_s } else { 0.0 },
            if do_strip { eff_strip_e } else { 0.0 },
            old_features_deleted,
            old_bodies_removed.len()
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": "edit_harness",
        "harness_id": hid,
        "display_name": edit_custom_disp,
        "sketch": path_sketch,
        "jacket_sketch": built.jacket_sketch,
        "cores_sketch": built.cores_sketch,
        "body_group": body_group,
        "timeline_group": timeline_group,
        "body": actual_body,
        "jacket_body": built.jacket_body,
        "start_core_bodies": built.start_core_bodies,
        "end_core_bodies": built.end_core_bodies,
        "terminal_bodies": built.terminal_bodies,
        "clamps": built.clamps,
        "all_bodies": built.all_bodies,
        "clamps": built.clamps,
        "old_body": old_body,
        "old_features_deleted": old_features_deleted,
        "old_bodies_removed": old_bodies_removed,
        "old_body_deleted": old_body_deleted,
        "bundle_od_mm": bundle_od,
        "single_core_od_mm": single_core_od,
        "req_r_mm": req_r_mm,
        "est_min_r_mm": final_est_min_r,
        "measured_length_mm": measured_len,
        "target_length_mm": p.target_length_mm,
        "estimated_cut_length_mm": cut_len,
        "length_status": length_status,
        "bend_status": bend_status,
        "overall_status": overall_status,
        "avoid_obstacles": edit_obstacle_active,
        "obstacle_mode": p.obstacle_mode,
        "gravity_dir": p.gravity_dir,
        "obstacle_bodies": edit_obstacle_bodies_used,
        "obstacle_clearance_mm": p.obstacle_clearance_mm,
        "obstacles_checked": edit_obstacles_checked,
        "obstacles_avoided": edit_obstacles_avoided,
        "hollowed": hollowed
    })
    .to_string())
}

// ============================================================================
// 엔트리 디스패치
// ============================================================================

pub(crate) fn execute_harness_entry(entry: &str, params: &str) -> Result<String, PluginError> {
    match entry {
        "connect-points" => {
            let p: ConnectPointsParams = serde_json::from_str(params)
                .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
            connect_points_line(&p)
        }
        "auto-spline-harness" => {
            let mut p: AutoSplineParams = serde_json::from_str(params)
                .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
            let eff_e = resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish);
            if crate::specs::active_military_family(&p.terminal_finish, eff_e).is_some() {
                if let Some(n) = crate::specs::parse_mil_pin_choice(&p.mil_pin_choice) {
                    p.wire_count = n.clamp(1, 200);
                }
            }
            auto_spline_harness(&p)
        }
        "route-harness" => {
            let p: HarnessParams = serde_json::from_str(params)
                .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
            route_harness(&p)
        }
        "move-path-point" => {
            let p: MovePathPointParams = serde_json::from_str(params)
                .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
            move_path_points(&p)
        }
        "edit-harness" => {
            let mut p: EditHarnessParams = serde_json::from_str(params)
                .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
            let eff_e = resolve_effective_end_finish(&p.terminal_finish, &p.terminal_end_finish);
            if crate::specs::active_military_family(&p.terminal_finish, eff_e).is_some() {
                if let Some(n) = crate::specs::parse_mil_pin_choice(&p.mil_pin_choice) {
                    p.wire_count = n.clamp(1, 200);
                }
            }
            edit_harness_entry(&p)
        }
        "inspect-harness" => {
            let p: InspectHarnessParams = serde_json::from_str(params)
                .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
            inspect_harness_entry(&p)
        }
        "delete-harness" => {
            let p: DeleteHarnessParams = serde_json::from_str(params)
                .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
            delete_harness_entry(&p)
        }
        other => Err(invalid_input("entry", format!("알 수 없는 엔트리: {other}"))),
    }
}

// ============================================================================
// 단위 및 통합 테스트 (네이티브 타겟)
// ============================================================================

