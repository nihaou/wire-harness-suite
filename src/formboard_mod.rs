//! 전체 하네스 펼침 전개도(2D/3D 평면 펼침 · 1:1 DXF · 인터랙티브 HTML · 1:1 SVG, `create-formboard`) 및
//! From-To 와이어 넷리스트 CSV 임포트·자동 배선(`import-wire-netlist`) 모듈 (v0.9.0)

use std::collections::{BTreeMap, HashSet};
use serde::Deserialize;
use serde_json::{json, Value};

use crate::branch_sleeve_mod::{
    attach_cable_tie_on_frame_tracked, build_panel_grommet_group, build_sleeve_signature_details,
    build_spiral_end_rings, build_spot_tape_band_group, discard_orphan_sketch, is_pipe_sleeve_kind,
    load_connector_ports, recommended_sleeve_wall_mm, resolve_corrugated_dims,
    resolve_effective_od_at_pct, resolve_tie_dims, resolve_tie_fracs, route_between_ports_core,
    sleeve_style,
};
use crate::harness_mod::{
    attach_collar_on_frame_tracked, build_nonstripped_cable_with_terminals_kind,
    build_stripped_from_points_kind, extract_created_curves_3d, extract_scalar_sketch_ref,
    group_harness_bodies, hide_sketches_in_browser, invalid_input, is_preview_mode,
    load_harness_records, log_msg, mm_expr, next_harness_run_id, push_unique_u64, push_unique_val,
    resolve_eff_strip_lens, resolve_harness_selection, run_cmd, sanitize_dialog_text, vec_norm,
    vec_sub, ComponentScope,
};
use crate::host::{self, Level, PluginError};
use crate::specs::{
    estimate_area_sq, estimate_harness_weight_g, find_wire_resolved, format_terminal_label,
    is_vg95234_finish, resolve_effective_end_finish, resolve_swatch_color_hex,
};
use crate::strip_engine::{
    compute_bishop_frames, eval_curve_frame, sample_centerline_for_kind, TerminalOptions,
    CORE_PALETTE,
};
use crate::vg95234_builder::build_vg95234_visual_only;

// ============================================================================
// 1. 전체 하네스 펼침 전개도 (다단계 트리 · 1:1 DXF · 인터랙티브 HTML · SVG · 3D 평면 펼침)
// ============================================================================

#[derive(Debug, Deserialize)]
struct FormboardParams {
    #[serde(default = "default_fb_action")]
    action: String,
    #[serde(default = "default_true")]
    replace_existing: bool,
    #[serde(default)]
    target_harness: Vec<Value>,
    #[serde(default)]
    harness_id: String,
    #[serde(default)]
    include_all: bool,
    #[serde(default = "default_true")]
    include_children: bool,
    #[serde(default = "default_scale")]
    scale_factor: f64,
    /// 전개 생성 대상: "3d_only" | "2d_only" | "both" (빈 값이면 레거시 create_cad_sketch/create_3d_flat 사용)
    #[serde(default)]
    unfold_mode: String,
    #[serde(default)]
    create_cad_sketch: bool,
    #[serde(default = "default_true")]
    create_3d_flat: bool,
    #[serde(default = "default_detail_3d_mode")]
    detail_3d_mode: String,
    /// 3D 펼침을 SolidCraft 네이티브 `.sc` 새 파일로 추출 (`component.extract`)
    #[serde(default = "default_true")]
    export_sc_file: bool,
    /// 저장 위치 방식: "source_subfolder" (원본 하위 unfolded/ 자동) | "custom_dir" (지정 폴더 1회 입력·기억)
    #[serde(default = "default_sc_save_loc")]
    sc_save_location: String,
    /// 지정 폴더 경로 (예: D:\bom). 1회 입력 시 user-storage에 자동 기억
    #[serde(default)]
    sc_output_dir: String,
    #[serde(default)]
    keep_in_source_doc: bool,
    #[serde(default = "default_flat_offset_y")]
    flat_offset_y_mm: f64,
    #[serde(default)]
    z_offset_mm: f64,
    #[serde(default = "default_true")]
    include_sketch_text: bool,
    #[serde(default = "default_fb_output_mode")]
    output_mode: String,
    #[serde(default = "default_fb_prefix")]
    file_prefix: String,
}

fn default_fb_action() -> String { "create".to_string() }
fn default_true() -> bool { true }
fn default_detail_3d_mode() -> String { "full".to_string() }
fn default_scale() -> f64 { 1.0 }
fn default_flat_offset_y() -> f64 { -180.0 }
fn default_sc_save_loc() -> String { "source_subfolder".to_string() }
fn default_fb_output_mode() -> String { "write_all".to_string() }
fn default_fb_prefix() -> String { "harness_unfolded".to_string() }

const SC_DIR_KEY: &str = "sc_output_dir_v1";
const LEGACY_STEP_DIR_KEY: &str = "step_output_dir_v1";

fn normalize_abs_dir(raw: &str) -> String {
    let trimmed = raw
        .trim()
        .trim_matches('"')
        .trim_matches('\'')
        .trim();
    if trimmed.is_empty() || trimmed.chars().any(|c| c.is_control()) || trimmed.contains("..") {
        return String::new();
    }
    let stripped = if trimmed.len() > 3 && (trimmed.ends_with('\\') || trimmed.ends_with('/')) {
        trimmed.trim_end_matches(['\\', '/'])
    } else {
        trimmed
    };
    let bytes = stripped.as_bytes();
    let is_win_abs = bytes.len() >= 2 && bytes[0].is_ascii_alphabetic() && bytes[1] == b':';
    let is_unc = stripped.starts_with("\\\\");
    let is_unix_abs = stripped.starts_with('/');
    if is_win_abs || is_unc || is_unix_abs {
        stripped.to_string()
    } else {
        String::new()
    }
}

fn load_saved_sc_dir() -> String {
    for key in [SC_DIR_KEY, LEGACY_STEP_DIR_KEY] {
        if let Ok(Some(raw)) = host::user_storage_get(key) {
            let parsed = serde_json::from_str::<Value>(&raw)
                .ok()
                .and_then(|v| v.as_str().map(String::from))
                .unwrap_or(raw);
            let norm = normalize_abs_dir(&parsed);
            if !norm.is_empty() {
                return norm;
            }
        }
    }
    String::new()
}

fn join_os_path(dir: &str, name: &str) -> String {
    let clean_dir = dir.trim_end_matches(['\\', '/']);
    let sep = if dir.contains('\\') || (dir.len() >= 2 && dir.as_bytes()[1] == b':') {
        '\\'
    } else {
        '/'
    };
    format!("{clean_dir}{sep}{name}")
}

fn parent_dir_of_file(file_path: &str) -> Option<String> {
    let s = file_path.trim();
    if s.is_empty() {
        return None;
    }
    let idx = s.rfind(['\\', '/'])?;
    let parent = if idx == 2 && s.as_bytes().get(1) == Some(&b':') {
        &s[..3]
    } else if idx == 0 {
        &s[..1]
    } else {
        &s[..idx]
    };
    let norm = normalize_abs_dir(parent);
    if norm.is_empty() { None } else { Some(norm) }
}

fn inspect_active_doc_parent_dir() -> Option<String> {
    let doc = run_cmd("document.inspect", json!({ "timeline": "none", "bodies": "none" })).ok()?;
    let nested = doc.get("document");
    let raw_path = doc
        .get("path")
        .or_else(|| doc.get("file_path"))
        .or_else(|| doc.get("file"))
        .or_else(|| nested.and_then(|d| d.get("path")))
        .or_else(|| nested.and_then(|d| d.get("file_path")))
        .or_else(|| nested.and_then(|d| d.get("file")))
        .and_then(|v| v.as_str())?;
    parent_dir_of_file(raw_path)
}

#[derive(Debug, Clone)]
struct FormboardSleeve {
    label: String,
    start_mm: f64,
    end_mm: f64,
}

#[derive(Debug, Clone)]
struct FormboardNode {
    harness_id: String,
    attach_mode: String, // "" | "end_continue" | "start_continue" | "mid_branch"
    breakout_mm: f64,
    from_port: String,
    to_port: String,
    signal_name: String,
    wire_spec_label: String,
    wire_count: u32,
    bundle_od_mm: f64,
    measured_len_mm: f64,
    cut_len_mm: f64,
    strip_start_mm: f64,
    strip_end_mm: f64,
    start_finish: String,
    end_finish: String,
    terminal_finish: String,
    vg_start_shell: Option<String>,
    vg_end_shell: Option<String>,
    core_color_tag: Option<String>,
    core_color_hex: Option<String>,
    has_boot: bool,
    is_splice: bool,
    est_weight_g: f64,
    status: String,
    sleeves: Vec<FormboardSleeve>,
    raw_record: Value,
    children: Vec<FormboardNode>,
}

/// 1:1 평면 좌표계(단위: mm × scale, +X 오른쪽, +Y 위쪽)로 전개 배치된 단일 하네스 세그먼트
#[derive(Debug, Clone)]
struct LaidSegment {
    node: FormboardNode,
    /// 세그먼트 중심선 2D 폴리라인 (실제 길이 == measured_len_mm * scale)
    polyline: Vec<[f64; 2]>,
    depth: usize,
    /// 루트 시작점으로부터 이 세그먼트 끝단까지의 누적 길이 (mm)
    cum_end_mm: f64,
    /// 부모 접속점 (분기/전환 부트 표시용)
    junction_pt: Option<[f64; 2]>,
}

fn sanitize_prefix(raw: &str, fallback: &str) -> String {
    let clean: String = raw
        .trim()
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '-')
        .take(64)
        .collect();
    if clean.is_empty() {
        fallback.to_string()
    } else {
        clean
    }
}

/// SolidCraft 기본 내장 스케치 폰트 및 R12 DXF가 안전하게 렌더링할 수 있는 순수 ASCII 라벨로 정규화합니다.
fn to_ascii_label(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        if c.is_ascii_graphic() || c == ' ' {
            out.push(c);
        } else if c == '→' {
            out.push_str("->");
        } else if c == 'Ø' {
            out.push_str("OD");
        } else if c == '×' {
            out.push('x');
        }
    }
    let trimmed = out.trim();
    if trimmed.is_empty() {
        "HARNESS".to_string()
    } else {
        trimmed.chars().take(72).collect()
    }
}

pub(crate) fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

fn resolve_core_hex(tag: Option<&str>, stored_hex: Option<&str>) -> Option<String> {
    if let Some(h) = stored_hex.filter(|s| s.starts_with('#') && s.len() >= 4) {
        return Some(h.to_string());
    }
    let t = tag?;
    CORE_PALETTE
        .iter()
        .find(|(k, _)| k.eq_ignore_ascii_case(t))
        .map(|(_, h)| (*h).to_string())
}

fn build_node_from_record(hid: &str, rec: &Value) -> FormboardNode {
    let wire_spec = rec.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("custom");
    let wire_count = rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1).max(1) as u32;
    let bundle_od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(6.0);
    let core_od = rec
        .get("single_core_od_mm")
        .and_then(|v| v.as_f64())
        .or_else(|| find_wire_resolved(wire_spec).map(|w| w.od_mm))
        .unwrap_or(bundle_od);
    let spec_label = find_wire_resolved(wire_spec)
        .map(|w| w.label)
        .unwrap_or_else(|| format!("OD{bundle_od:.1}mm"));
    let measured = rec
        .get("measured_length_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(100.0)
        .max(10.0);
    let end_slack = rec.get("end_slack_mm").and_then(|v| v.as_f64()).unwrap_or(50.0);
    let cut = rec
        .get("estimated_cut_length_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(measured + 2.0 * end_slack);
    let strip_on = rec.get("strip_jacket").and_then(|v| v.as_bool()).unwrap_or(false);
    let strip_s = if strip_on {
        rec.get("strip_start_mm").and_then(|v| v.as_f64()).unwrap_or(0.0)
    } else {
        0.0
    };
    let strip_e = if strip_on {
        rec.get("strip_end_mm").and_then(|v| v.as_f64()).unwrap_or(0.0)
    } else {
        0.0
    };
    let start_t = rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
    let end_t = resolve_effective_end_finish(
        start_t,
        rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same"),
    );
    let bolt_sz = rec.get("ring_bolt_size").and_then(|v| v.as_str()).unwrap_or("auto");
    let area_sq = estimate_area_sq(wire_spec, core_od);
    let vg_s = rec
        .get("vg95234_start_shell")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .map(String::from);
    let vg_e = rec
        .get("vg95234_end_shell")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .map(String::from);

    let fmt_end = |fin: &str, vg: &Option<String>| -> String {
        if let Some(sh) = vg {
            let kind = if fin == "vg95234_angle90" { "90°" } else { "STR" };
            return format!("VG95234 {sh}({kind})");
        }
        format_terminal_label(fin, area_sq, core_od, bolt_sz)
    };
    let term = if start_t == "none" && end_t == "none" && vg_s.is_none() && vg_e.is_none() {
        "없음".to_string()
    } else if start_t == end_t && vg_s == vg_e {
        fmt_end(start_t, &vg_s)
    } else {
        format!("{} / {}", fmt_end(start_t, &vg_s), fmt_end(end_t, &vg_e))
    };

    let (_, est_weight_g) = estimate_harness_weight_g(
        wire_spec,
        wire_count,
        bundle_od,
        core_od,
        cut,
        strip_on || wire_count > 1,
    );
    let from_port = rec
        .get("from_port")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("END_A")
        .to_string();
    let to_port = rec
        .get("to_port")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("END_B")
        .to_string();
    let signal_name = rec
        .get("signal_name")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_string();
    let status = rec
        .get("overall_status")
        .and_then(|v| v.as_str())
        .unwrap_or("PASS")
        .to_string();
    let parent_id = rec
        .get("parent_harness_id")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .map(String::from);
    let attach_mode = rec
        .get("attach_mode")
        .and_then(|v| v.as_str())
        .unwrap_or(if parent_id.is_some() { "mid_branch" } else { "" })
        .to_string();
    let breakout_mm = rec
        .get("breakout_mm")
        .and_then(|v| v.as_f64())
        .unwrap_or(if attach_mode == "start_continue" { 0.0 } else { measured });
    let core_color_tag = rec
        .get("core_color")
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
        .map(String::from);
    let core_color_hex = resolve_core_hex(
        core_color_tag.as_deref(),
        rec.get("core_color_hex").and_then(|v| v.as_str()),
    );
    let has_boot = rec.get("y_boot_body").is_some_and(|v| !v.is_null())
        || (parent_id.is_some()
            && rec.get("add_y_boot").and_then(|v| v.as_bool()).unwrap_or(false)
            && (wire_count > 1 || attach_mode == "mid_branch"));
    let is_splice = rec.get("is_splice").and_then(|v| v.as_bool()).unwrap_or(false)
        || attach_mode == "splice_1_to_n";

    let mut sleeves = Vec::new();
    if let Some(arr) = rec.get("sleeves").and_then(|v| v.as_array()) {
        for s in arr {
            let lbl = s.get("label").and_then(|v| v.as_str()).unwrap_or("Sleeve").to_string();
            let s0 = s.get("start_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let s1 = s.get("end_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            if s1 > s0 + 0.5 {
                sleeves.push(FormboardSleeve { label: lbl, start_mm: s0, end_mm: s1 });
            }
        }
    }

    FormboardNode {
        harness_id: crate::harness_mod::harness_display_label(hid, rec),
        attach_mode,
        breakout_mm,
        from_port,
        to_port,
        signal_name,
        wire_spec_label: spec_label,
        wire_count,
        bundle_od_mm: bundle_od,
        measured_len_mm: measured,
        cut_len_mm: cut,
        strip_start_mm: strip_s,
        strip_end_mm: strip_e,
        start_finish: start_t.to_string(),
        end_finish: end_t.to_string(),
        terminal_finish: term,
        vg_start_shell: vg_s,
        vg_end_shell: vg_e,
        core_color_tag,
        core_color_hex,
        has_boot,
        is_splice,
        est_weight_g,
        status,
        sleeves,
        raw_record: rec.clone(),
        children: Vec::new(),
    }
}

/// 저장된 전체 하네스 맵에서 다단계 트리(메인 트렁크 → 소묶음 → 개별 심선)를 재귀적으로 조립합니다.
fn collect_formboard_trees_ex(
    map: &serde_json::Map<String, Value>,
    filter_id: Option<&str>,
    include_children: bool,
) -> Vec<FormboardNode> {
    let mut children_by_parent: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut synthetic_children: BTreeMap<String, Vec<FormboardNode>> = BTreeMap::new();
    let mut child_ids: HashSet<String> = HashSet::new();

    // 1) 명시적 parent_harness_id 기반 트리 연결
    let mut all_ids: Vec<String> = map.keys().cloned().collect();
    all_ids.sort();
    for hid in &all_ids {
        let Some(rec) = map.get(hid) else { continue };
        if let Some(pid) = rec.get("parent_harness_id").and_then(|v| v.as_str()) {
            if map.contains_key(pid) && pid != hid {
                children_by_parent.entry(pid.to_string()).or_default().push(hid.clone());
                child_ids.insert(hid.clone());
            }
        }
    }

    // 2) 레거시 branches[] 기록 보완 (자식 레코드가 map에 있으면 연결, 없으면 요약 노드 생성)
    for pid in &all_ids {
        let Some(rec) = map.get(pid) else { continue };
        let parent_len = rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(100.0);
        let parent_spec = rec.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("kiv_1.5sq");
        if let Some(arr) = rec.get("branches").and_then(|v| v.as_array()) {
            for b in arr {
                let bid = b.get("branch_id").and_then(|v| v.as_str()).unwrap_or("BR").to_string();
                if map.contains_key(&bid) && bid != *pid {
                    let list = children_by_parent.entry(pid.clone()).or_default();
                    if !list.contains(&bid) {
                        list.push(bid.clone());
                    }
                    child_ids.insert(bid);
                } else if !bid.is_empty() {
                    let amode = b
                        .get("attach_mode")
                        .and_then(|v| v.as_str())
                        .unwrap_or("mid_branch")
                        .to_string();
                    let br_mm = b.get("breakout_mm").and_then(|v| v.as_f64()).unwrap_or(parent_len * 0.5);
                    let blen = b.get("length_mm").and_then(|v| v.as_f64()).unwrap_or(40.0).max(10.0);
                    let bspec = b.get("wire_spec").and_then(|v| v.as_str()).unwrap_or(parent_spec);
                    let bcnt = b.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(2) as u32;
                    let bto = b.get("to_port").and_then(|v| v.as_str()).unwrap_or("END_B").to_string();
                    let bcol = b.get("core_color").and_then(|v| v.as_str()).map(String::from);
                    let bhex = resolve_core_hex(bcol.as_deref(), None);
                    let spec_lbl = find_wire_resolved(bspec)
                        .map(|w| w.label)
                        .unwrap_or_else(|| bspec.to_string());
                    let od = find_wire_resolved(bspec).map(|w| w.od_mm).unwrap_or(3.0);
                    synthetic_children.entry(pid.clone()).or_default().push(FormboardNode {
                        harness_id: bid,
                        attach_mode: amode.clone(),
                        breakout_mm: br_mm.clamp(0.0, parent_len),
                        from_port: pid.clone(),
                        to_port: if bto.is_empty() { "END_B".to_string() } else { bto },
                        signal_name: String::new(),
                        wire_spec_label: spec_lbl,
                        wire_count: bcnt,
                        bundle_od_mm: od * (bcnt as f64).sqrt().max(1.0),
                        measured_len_mm: blen,
                        cut_len_mm: blen + 100.0,
                        strip_start_mm: 0.0,
                        strip_end_mm: 0.0,
                        start_finish: "none".to_string(),
                        end_finish: "none".to_string(),
                        terminal_finish: "없음".to_string(),
                        vg_start_shell: None,
                        vg_end_shell: None,
                        core_color_tag: bcol,
                        core_color_hex: bhex,
                        has_boot: bcnt > 1,
                        is_splice: amode == "splice_1_to_n",
                        est_weight_g: 0.0,
                        status: "PASS".to_string(),
                        sleeves: Vec::new(),
                        raw_record: Value::Null,
                        children: Vec::new(),
                    });
                }
            }
        }
    }

    fn build_subtree(
        hid: &str,
        map: &serde_json::Map<String, Value>,
        children_by_parent: &BTreeMap<String, Vec<String>>,
        synthetic_children: &BTreeMap<String, Vec<FormboardNode>>,
        visited: &mut HashSet<String>,
        include_children: bool,
    ) -> Option<FormboardNode> {
        if !visited.insert(hid.to_string()) {
            return None;
        }
        let rec = map.get(hid)?;
        let mut node = build_node_from_record(hid, rec);
        if !include_children {
            return Some(node);
        }
        if let Some(cids) = children_by_parent.get(hid) {
            for cid in cids {
                if let Some(mut cnode) = build_subtree(
                    cid,
                    map,
                    children_by_parent,
                    synthetic_children,
                    visited,
                    true,
                ) {
                    if cnode.attach_mode == "end_continue" {
                        cnode.breakout_mm = node.measured_len_mm;
                    } else if cnode.attach_mode == "start_continue" {
                        cnode.breakout_mm = 0.0;
                    } else {
                        cnode.breakout_mm = cnode.breakout_mm.clamp(0.0, node.measured_len_mm);
                    }
                    node.children.push(cnode);
                }
            }
        }
        if let Some(syns) = synthetic_children.get(hid) {
            for sn in syns {
                if !node.children.iter().any(|c| c.harness_id == sn.harness_id) {
                    node.children.push(sn.clone());
                }
            }
        }
        // 분기 위치 → ID 순으로 정렬
        node.children.sort_by(|a, b| {
            a.breakout_mm
                .partial_cmp(&b.breakout_mm)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.harness_id.cmp(&b.harness_id))
        });
        Some(node)
    }

    let mut roots = Vec::new();
    let mut visited = HashSet::new();
    for hid in &all_ids {
        if let Some(fid) = filter_id {
            if !hid.eq_ignore_ascii_case(fid) {
                continue;
            }
        } else if child_ids.contains(hid) {
            continue;
        }
        if let Some(tree) = build_subtree(
            hid,
            map,
            &children_by_parent,
            &synthetic_children,
            &mut visited,
            include_children,
        ) {
            roots.push(tree);
        }
    }
    roots
}

fn count_tree_nodes(node: &FormboardNode) -> usize {
    1 + node.children.iter().map(count_tree_nodes).sum::<usize>()
}

/// 서브트리가 수직(Y) 방향으로 차지할 최소 높이(mm × scale)를 재귀 계산해 겹침 없는 전개도를 만듭니다.
fn estimate_subtree_band_mm(node: &FormboardNode, scale: f64) -> f64 {
    let base_h = (node.bundle_od_mm * scale + 26.0).max(28.0);
    let end_children: Vec<&FormboardNode> = node
        .children
        .iter()
        .filter(|c| c.attach_mode == "end_continue")
        .collect();
    let mid_children: Vec<&FormboardNode> = node
        .children
        .iter()
        .filter(|c| c.attach_mode != "end_continue" && c.attach_mode != "start_continue")
        .collect();
    let start_children: Vec<&FormboardNode> = node
        .children
        .iter()
        .filter(|c| c.attach_mode == "start_continue")
        .collect();

    let end_sum: f64 = if end_children.is_empty() {
        0.0
    } else {
        end_children
            .iter()
            .map(|c| estimate_subtree_band_mm(c, scale))
            .sum::<f64>()
            + 8.0 * (end_children.len().saturating_sub(1) as f64)
    };
    let start_sum: f64 = if start_children.is_empty() {
        0.0
    } else {
        start_children
            .iter()
            .map(|c| estimate_subtree_band_mm(c, scale))
            .sum::<f64>()
            + 8.0 * (start_children.len().saturating_sub(1) as f64)
    };
    let mut mid_up = 0.0_f64;
    let mut mid_dn = 0.0_f64;
    for (i, mc) in mid_children.iter().enumerate() {
        let mh = estimate_subtree_band_mm(mc, scale) + 18.0;
        if i % 2 == 0 {
            mid_up += mh;
        } else {
            mid_dn += mh;
        }
    }
    base_h.max(end_sum).max(start_sum).max(base_h + mid_up + mid_dn)
}

/// 트리를 실제 1:1 mm 평면 좌표(+X 오른쪽, +Y 위쪽)로 재귀 전개합니다.
/// 모든 가지의 폴리라인 실길이가 `measured_len_mm * scale`과 정확히 일치하도록 사선 어깨 + 수평 구간을 배치합니다.
fn layout_node_recursive(
    node: &FormboardNode,
    origin: [f64; 2],
    dir_x: f64, // +1.0 (오른쪽) 또는 -1.0 (왼쪽, start_continue)
    scale: f64,
    depth: usize,
    parent_cum_mm: f64,
    junction_pt: Option<[f64; 2]>,
    out: &mut Vec<LaidSegment>,
) {
    let total_s = (node.measured_len_mm * scale).max(6.0);
    let end_pt = [origin[0] + dir_x * total_s, origin[1]];
    let poly = vec![origin, end_pt];
    let cum_end = parent_cum_mm + node.measured_len_mm;

    out.push(LaidSegment {
        node: node.clone(),
        polyline: poly,
        depth,
        cum_end_mm: cum_end,
        junction_pt,
    });

    // 1) 끝단 연장(end_continue): 팬아웃(부채꼴)으로 겹침 없이 정밀 전개
    let end_children: Vec<&FormboardNode> = node
        .children
        .iter()
        .filter(|c| c.attach_mode == "end_continue")
        .collect();
    layout_fanout_group(&end_children, end_pt, dir_x, scale, depth + 1, cum_end, out);

    // 2) 시작단 연장(start_continue): 반대 방향 팬아웃
    let start_children: Vec<&FormboardNode> = node
        .children
        .iter()
        .filter(|c| c.attach_mode == "start_continue")
        .collect();
    layout_fanout_group(&start_children, origin, -dir_x, scale, depth + 1, parent_cum_mm, out);

    // 3) 중간 분기(mid_branch): 정확한 breakout_mm 지점에서 상/하 번갈아 45° 어깨 + 수평선 전개
    let mid_children: Vec<&FormboardNode> = node
        .children
        .iter()
        .filter(|c| c.attach_mode != "end_continue" && c.attach_mode != "start_continue")
        .collect();
    let mut up_cursor = (node.bundle_od_mm * scale * 0.5 + 24.0).max(26.0);
    let mut dn_cursor = (node.bundle_od_mm * scale * 0.5 + 24.0).max(26.0);
    for (bi, ch) in mid_children.iter().enumerate() {
        let br_s = (ch.breakout_mm * scale).clamp(0.0, total_s);
        let jpt = [origin[0] + dir_x * br_s, origin[1]];
        let sign = if bi % 2 == 0 { 1.0 } else { -1.0 };
        let band = estimate_subtree_band_mm(ch, scale);
        let dy_offset = if sign > 0.0 {
            let v = up_cursor + band * 0.32;
            up_cursor += band + 10.0;
            v
        } else {
            let v = -(dn_cursor + band * 0.32);
            dn_cursor += band + 10.0;
            v
        };
        layout_angled_branch(
            ch,
            jpt,
            dy_offset,
            dir_x,
            scale,
            depth + 1,
            parent_cum_mm + ch.breakout_mm,
            out,
        );
    }
}

fn layout_fanout_group(
    children: &[&FormboardNode],
    junction: [f64; 2],
    dir_x: f64,
    scale: f64,
    depth: usize,
    parent_cum_mm: f64,
    out: &mut Vec<LaidSegment>,
) {
    if children.is_empty() {
        return;
    }
    if children.len() == 1 {
        layout_node_recursive(
            children[0],
            junction,
            dir_x,
            scale,
            depth,
            parent_cum_mm,
            Some(junction),
            out,
        );
        return;
    }

    let bands: Vec<f64> = children
        .iter()
        .map(|c| estimate_subtree_band_mm(c, scale))
        .collect();
    let gap = 8.0;
    let total_h: f64 = bands.iter().sum::<f64>() + gap * ((children.len() - 1) as f64);
    let mut cur_y = junction[1] + total_h * 0.5;

    for (ch, band) in children.iter().zip(bands.iter()) {
        let target_y = cur_y - band * 0.5;
        cur_y -= band + gap;
        let dy = target_y - junction[1];
        layout_angled_branch(ch, junction, dy, dir_x, scale, depth, parent_cum_mm, out);
    }
}

/// 접속점 `junction`에서 Y축 `dy`만큼 사선 전개한 뒤 남은 길이를 수평으로 펼쳐,
/// 총 폴리라인 길이가 `node.measured_len_mm * scale`과 정확히 일치하도록 배치합니다.
#[allow(clippy::too_many_arguments)]
fn layout_angled_branch(
    node: &FormboardNode,
    junction: [f64; 2],
    dy_raw: f64,
    dir_x: f64,
    scale: f64,
    depth: usize,
    parent_cum_mm: f64,
    out: &mut Vec<LaidSegment>,
) {
    let total_s = (node.measured_len_mm * scale).max(6.0);
    let abs_dy = dy_raw.abs();
    let (poly, end_pt) = if abs_dy < 1.0 {
        let ep = [junction[0] + dir_x * total_s, junction[1]];
        (vec![junction, ep], ep)
    } else if abs_dy >= total_s * 0.85 {
        // 짧은 가지는 45~65° 직선 가지로 실제 길이 100% 보존
        let clamped_dy = dy_raw.signum() * (total_s * 0.78);
        let dx = (total_s * total_s - clamped_dy * clamped_dy).max(1.0).sqrt();
        let ep = [junction[0] + dir_x * dx, junction[1] + clamped_dy];
        (vec![junction, ep], ep)
    } else {
        // 사선 어깨(dx = max(14, abs_dy*0.9)) + 남은 길이 수평 직선
        let max_diag = total_s * 0.85;
        let diag_dx = (abs_dy * 0.95).clamp(12.0 * scale, 48.0 * scale);
        let mut diag_len = (diag_dx * diag_dx + abs_dy * abs_dy).sqrt();
        let (sx, sy) = if diag_len > max_diag {
            let ratio = max_diag / diag_len;
            diag_len = max_diag;
            (diag_dx * ratio, dy_raw * ratio)
        } else {
            (diag_dx, dy_raw)
        };
        let shoulder = [junction[0] + dir_x * sx, junction[1] + sy];
        let rem = (total_s - diag_len).max(0.0);
        if rem < 1.0 {
            (vec![junction, shoulder], shoulder)
        } else {
            let ep = [shoulder[0] + dir_x * rem, shoulder[1]];
            (vec![junction, shoulder, ep], ep)
        }
    };

    let cum_end = parent_cum_mm + node.measured_len_mm;
    out.push(LaidSegment {
        node: node.clone(),
        polyline: poly.clone(),
        depth,
        cum_end_mm: cum_end,
        junction_pt: Some(junction),
    });

    // 재귀적으로 하위 소묶음/개별 심선도 계속 전개!
    let end_children: Vec<&FormboardNode> = node
        .children
        .iter()
        .filter(|c| c.attach_mode == "end_continue")
        .collect();
    layout_fanout_group(&end_children, end_pt, dir_x, scale, depth + 1, cum_end, out);

    let mid_children: Vec<&FormboardNode> = node
        .children
        .iter()
        .filter(|c| c.attach_mode != "end_continue" && c.attach_mode != "start_continue")
        .collect();
    let mut sub_off = 26.0;
    for (bi, ch) in mid_children.iter().enumerate() {
        let br_s = (ch.breakout_mm * scale).clamp(0.0, total_s);
        let jpt = eval_polyline_2d(&poly, br_s);
        let sign = if bi % 2 == 0 {
            if dy_raw >= 0.0 { 1.0 } else { -1.0 }
        } else if dy_raw >= 0.0 {
            -1.0
        } else {
            1.0
        };
        layout_angled_branch(
            ch,
            jpt,
            sign * sub_off,
            dir_x,
            scale,
            depth + 1,
            parent_cum_mm + ch.breakout_mm,
            out,
        );
        sub_off += estimate_subtree_band_mm(ch, scale) * 0.6 + 14.0;
    }
}

fn eval_polyline_2d(poly: &[[f64; 2]], s_target: f64) -> [f64; 2] {
    if poly.is_empty() {
        return [0.0, 0.0];
    }
    if poly.len() == 1 || s_target <= 0.0 {
        return poly[0];
    }
    let mut acc = 0.0_f64;
    for w in poly.windows(2) {
        let dx = w[1][0] - w[0][0];
        let dy = w[1][1] - w[0][1];
        let seg = (dx * dx + dy * dy).sqrt();
        if acc + seg >= s_target && seg > 1e-6 {
            let t = (s_target - acc) / seg;
            return [w[0][0] + dx * t, w[0][1] + dy * t];
        }
        acc += seg;
    }
    *poly.last().unwrap()
}

fn seg_dir_2d(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let l = (dx * dx + dy * dy).sqrt();
    if l > 1e-6 {
        [dx / l, dy / l]
    } else {
        [1.0, 0.0]
    }
}

/// 모든 루트 하네스 트리를 겹치지 않게 수직 배치하고 좌표 정규화(`min_x = 0`, `max_y = 0`)된 세그먼트 목록과 바운딩박스를 반환합니다.
fn layout_all_trees(trees: &[FormboardNode], scale: f64) -> (Vec<LaidSegment>, f64, f64) {
    let mut segs: Vec<LaidSegment> = Vec::new();
    let mut cur_y = 0.0_f64;
    for root in trees {
        let band = estimate_subtree_band_mm(root, scale);
        let y_center = cur_y - band * 0.5;
        layout_node_recursive(root, [0.0, y_center], 1.0, scale, 0, 0.0, None, &mut segs);
        cur_y -= band + 34.0;
    }
    if segs.is_empty() {
        return (segs, 200.0, 120.0);
    }
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for s in &segs {
        for p in &s.polyline {
            min_x = min_x.min(p[0]);
            max_x = max_x.max(p[0]);
            min_y = min_y.min(p[1]);
            max_y = max_y.max(p[1]);
        }
    }
    let shift_x = -min_x;
    let shift_y = -max_y;
    for s in &mut segs {
        for p in &mut s.polyline {
            p[0] += shift_x;
            p[1] += shift_y;
        }
        if let Some(ref mut j) = s.junction_pt {
            j[0] += shift_x;
            j[1] += shift_y;
        }
    }
    let width = (max_x - min_x).max(120.0);
    let height = (max_y - min_y).max(60.0);
    (segs, width, height)
}

fn load_stored_formboard() -> Option<Value> {
    let res = run_cmd("storage.get", json!({})).ok()?;
    let fb = res.get("document").and_then(|d| d.get("formboard"))?;
    if fb.is_object() {
        Some(fb.clone())
    } else {
        None
    }
}

fn save_stored_formboard(rec: Value, in_preview: bool) {
    if in_preview {
        return;
    }
    let _ = run_cmd("storage.patch", json!({ "patch": { "formboard": rec } }));
}

/// 전개도(2D 스케치 / 3D 평면 펼침 / 독립 컴포넌트 / 전개 VG95234)에서 생성된 이름인지 판별합니다.
/// 사용자 일반 모델(`Flange`, `Flat_Plate`)이나 원본 라이브 하네스(`Harness_R1_KIV`, `VG95234_P1_Body`)는 절대 매칭하지 않습니다.
fn is_unfolded_artifact_name(nm: &str) -> bool {
    if nm.starts_with("Formboard_2D_R")
        || nm.starts_with("Formboard_3D_Flat_R")
        || nm.starts_with("Flat3D_R")
        || nm.starts_with("Unfolded_")
        || nm.starts_with("VG95234_Flat_")
        || nm.starts_with("VG_Flat_")
        || nm.starts_with("Flat_H_R")
        || nm.contains("_Flat_H_R")
    {
        return true;
    }
    if (nm.starts_with("Harness_R") || nm.starts_with("Harness3D_R")) && nm.contains("_Flat_") {
        return true;
    }
    if let Some(rest) = nm.strip_prefix("Flat_") {
        let first_is_digit = rest.as_bytes().first().is_some_and(|b| b.is_ascii_digit());
        if first_is_digit && rest.contains('_') {
            return true;
        }
    }
    false
}

/// 기존에 생성된 2D 펼침 스케치(`Formboard_2D_R*`) 및 3D 평면 펼침 솔리드·전개 컴포넌트·VG95234를
/// 타임라인·스케치·컴포넌트·바디·그룹에서 깔끔하게 삭제합니다 (2D 스케치 영역 직접 삭제 시 발생하는 `selection.delete` 오류 회피).
fn cleanup_existing_formboard(in_preview: bool) -> (usize, Vec<String>, bool) {
    let stored = load_stored_formboard();
    let mut del_feats: Vec<u64> = Vec::new();
    let mut del_bodies: Vec<String> = Vec::new();
    let mut del_comps: Vec<Value> = Vec::new();
    let mut group_ids: Vec<u64> = Vec::new();

    if let Some(ref fb) = stored {
        if let Some(gid) = fb.get("flat_3d_group").and_then(|v| v.as_u64()) {
            push_unique_u64(&mut group_ids, gid);
        }
        if let Some(arr) = fb.get("flat_3d_groups").and_then(|v| v.as_array()) {
            for g in arr.iter().filter_map(|x| x.as_u64()) {
                push_unique_u64(&mut group_ids, g);
            }
        }
        if let Some(sid) = fb.get("sketch").and_then(|v| v.as_u64()) {
            push_unique_u64(&mut del_feats, sid);
        }
        if let Some(arr) = fb.get("extra_sketches").and_then(|v| v.as_array()) {
            for s in arr.iter().filter_map(|x| x.as_u64()) {
                push_unique_u64(&mut del_feats, s);
            }
        }
        if let Some(arr) = fb.get("flat_3d_features").and_then(|v| v.as_array()) {
            for f in arr.iter().filter_map(|x| x.as_u64()) {
                push_unique_u64(&mut del_feats, f);
            }
        }
        if let Some(arr) = fb.get("flat_3d_sketches").and_then(|v| v.as_array()) {
            for s in arr.iter().filter_map(|x| x.as_u64()) {
                push_unique_u64(&mut del_feats, s);
            }
        }
        if let Some(arr) = fb.get("flat_3d_bodies").and_then(|v| v.as_array()) {
            for b in arr.iter().filter_map(|x| x.as_str()) {
                if !del_bodies.iter().any(|x| x == b) {
                    del_bodies.push(b.to_string());
                }
            }
        }
    }

    // 레거시 및 v1.4.3+ 전개도(컴포넌트·VG95234_Flat_·*_Flat_H_R*·Flat_<n>_*)까지 함께 정리
    let doc_opt = run_cmd("document.inspect", json!({ "timeline": "summary", "bodies": "names" })).ok();
    if let Some(ref doc) = doc_opt {
        if let Some(bs) = doc.get("bodies").and_then(|v| v.as_array()) {
            for b in bs {
                if let Some(bn) = b.as_str().or_else(|| b.get("name").and_then(|n| n.as_str())) {
                    if is_unfolded_artifact_name(bn) && !del_bodies.iter().any(|x| x == bn) {
                        del_bodies.push(bn.to_string());
                    }
                }
            }
        }
        let known_bodies: HashSet<String> = del_bodies.iter().cloned().collect();
        if let Some(tl) = doc.get("timeline").and_then(|v| v.as_array()) {
            for item in tl {
                let nm = item.get("name").and_then(|v| v.as_str()).unwrap_or("");
                let mut hit = is_unfolded_artifact_name(nm);
                let cb_list: Vec<&str> = item
                    .get("created_bodies")
                    .and_then(|v| v.as_array())
                    .map(|arr| arr.iter().filter_map(|x| x.as_str()).collect())
                    .unwrap_or_default();
                if !hit
                    && cb_list
                        .iter()
                        .any(|b| is_unfolded_artifact_name(b) || known_bodies.contains(*b))
                {
                    hit = true;
                }
                if hit {
                    for b in cb_list {
                        if !del_bodies.iter().any(|x| x == b) {
                            del_bodies.push(b.to_string());
                        }
                    }
                    if let Some(fid) = item.get("id").or_else(|| item.get("feature")).and_then(|v| v.as_u64()) {
                        push_unique_u64(&mut del_feats, fid);
                    }
                }
            }
        }
        if let Some(sks) = doc.get("sketches").and_then(|v| v.as_array()) {
            for sk in sks {
                let nm = sk.get("name").and_then(|v| v.as_str()).unwrap_or("");
                if is_unfolded_artifact_name(nm) {
                    if let Some(sid) = sk.get("id").or_else(|| sk.get("sketch")).and_then(|v| v.as_u64()) {
                        push_unique_u64(&mut del_feats, sid);
                    }
                }
            }
        }
        if let Some(comps) = doc.get("components").and_then(|v| v.as_array()) {
            for comp in comps {
                let nm = comp.get("name").and_then(|v| v.as_str()).unwrap_or("");
                if is_unfolded_artifact_name(nm) {
                    if let Some(fid) = comp.get("feature").and_then(|v| v.as_u64()) {
                        push_unique_u64(&mut del_feats, fid);
                    } else if let Some(cid) = comp.get("component").or_else(|| comp.get("id")) {
                        push_unique_val(&mut del_comps, cid);
                    }
                }
            }
        }
    }

    let had_any = stored.is_some()
        || !del_feats.is_empty()
        || !del_bodies.is_empty()
        || !del_comps.is_empty();
    if !had_any {
        return (0, Vec::new(), false);
    }

    for gid in group_ids {
        let _ = run_cmd("browser.ungroup", json!({ "group": gid }));
    }

    let mut feats_deleted = 0usize;
    for cid in &del_comps {
        match run_cmd("component.delete", json!({ "component": cid })) {
            Ok(_) => feats_deleted += 1,
            Err(e) => log_msg(
                Level::Warn,
                &format!("[Harness-Formboard] 전개 컴포넌트 삭제 경고({cid}): {e:?}"),
            ),
        }
    }
    if !del_feats.is_empty() {
        del_feats.sort_unstable();
        del_feats.reverse();
        match run_cmd("timeline.delete", json!({ "features": del_feats })) {
            Ok(_) => feats_deleted += del_feats.len(),
            Err(e) => log_msg(
                Level::Warn,
                &format!("[Harness-Formboard] 전개 타임라인 삭제 경고({}개): {e:?}", del_feats.len()),
            ),
        }
    }

    let mut removed_bodies: Vec<String> = Vec::new();
    if !del_bodies.is_empty() {
        let live_set: Option<HashSet<String>> = run_cmd("document.inspect", json!({ "bodies": "names" }))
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
        let survivors: Vec<String> = match live_set {
            Some(ref live) => del_bodies.iter().filter(|b| live.contains(b.as_str())).cloned().collect(),
            None if feats_deleted == 0 => del_bodies.clone(),
            None => Vec::new(),
        };
        if !survivors.is_empty() {
            match run_cmd("solid.remove", json!({ "bodies": survivors })) {
                Ok(_) => removed_bodies = survivors,
                Err(e) => log_msg(
                    Level::Warn,
                    &format!("[Harness-Formboard] 전개 잔여 바디 삭제 경고({}개): {e:?}", survivors.len()),
                ),
            }
        }
    }

    if !in_preview {
        let _ = run_cmd("storage.patch", json!({ "patch": { "formboard": Value::Null } }));
    }

    (feats_deleted, if removed_bodies.is_empty() { del_bodies } else { removed_bodies }, true)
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

pub(crate) fn update_formboard_dialog_fields(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let action = vals.get("action").and_then(|v| v.as_str()).unwrap_or("create");
    let target_harness: Vec<Value> = vals
        .get("target_harness")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let manual_id = vals.get("harness_id").and_then(|v| v.as_str()).unwrap_or("");
    let include_all = vals.get("include_all").and_then(|v| v.as_bool()).unwrap_or(false);
    let include_children = vals.get("include_children").and_then(|v| v.as_bool()).unwrap_or(true);
    let unfold_mode = vals.get("unfold_mode").and_then(|v| v.as_str()).unwrap_or("3d_only");
    let detail_3d_mode = vals.get("detail_3d_mode").and_then(|v| v.as_str()).unwrap_or("full");
    let export_sc = vals.get("export_sc_file").and_then(|v| v.as_bool()).unwrap_or(true);
    let sc_save_loc = vals.get("sc_save_location").and_then(|v| v.as_str()).unwrap_or("source_subfolder");
    let sc_dir_in = vals.get("sc_output_dir").and_then(|v| v.as_str()).unwrap_or("");
    let keep_in_source = vals.get("keep_in_source_doc").and_then(|v| v.as_bool()).unwrap_or(false);
    let map = load_harness_records();

    let mut patch = serde_json::Map::new();
    if action == "delete" {
        for fk in [
            "replace_existing", "include_all", "include_children", "target_harness", "harness_id",
            "scale_factor", "unfold_mode", "detail_3d_mode", "export_sc_file", "sc_save_location",
            "sc_output_dir", "keep_in_source_doc", "flat_offset_y_mm", "z_offset_mm",
            "include_sketch_text", "output_mode", "file_prefix",
        ] {
            patch.insert(fk.to_string(), json!({ "visible": false }));
        }
        let msg = if let Some(fb) = load_stored_formboard() {
            let bcnt = fb.get("flat_3d_bodies").and_then(|v| v.as_array()).map(|a| a.len()).unwrap_or(0);
            let has_sk = fb.get("sketch").is_some_and(|v| !v.is_null());
            format!(
                "생성된 전개도 삭제 준비 (2D 스케치={}, 3D 평면 펼침={}바디) → [확인] 클릭 시 깔끔히 제거",
                if has_sk { "있음" } else { "없음" },
                bcnt
            )
        } else {
            "문서 내 2D 전개도 스케치(Formboard_2D) 및 3D 평면 펼침 바디(Flat3D)를 찾아 삭제합니다 → [확인]".to_string()
        };
        patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&msg, 260) }));
        return Ok(Value::Object(patch).to_string());
    }

    let saved_sc_dir = load_saved_sc_dir();
    let eff_custom_dir = if !sc_dir_in.trim().is_empty() {
        normalize_abs_dir(sc_dir_in)
    } else {
        if !saved_sc_dir.is_empty() && saved_sc_dir.chars().count() <= 260 {
            patch.insert(
                "sc_output_dir".to_string(),
                json!({ "default": saved_sc_dir.clone(), "value": saved_sc_dir }),
            );
        }
        saved_sc_dir.clone()
    };
    let doc_parent_dir = if sc_save_loc == "source_subfolder" {
        inspect_active_doc_parent_dir()
    } else {
        None
    };

    let filter_id = if !include_all {
        if let Some((hid, _)) = resolve_harness_selection(&target_harness, manual_id, &map) {
            if hid.chars().count() <= 120 {
                patch.insert("harness_id".to_string(), json!({ "value": hid }));
            }
            Some(hid)
        } else if !manual_id.trim().is_empty() {
            Some(manual_id.trim().to_string())
        } else {
            None
        }
    } else {
        None
    };

    let h_choices = crate::harness_mod::build_harness_dropdown_choices(&map, None, manual_id, 120);
    crate::harness_mod::merge_field_choices(&mut patch, "harness_id", h_choices, 120);
    enforce_choices_and_value_bounds(&mut patch, "harness_id", 120);

    let trees = collect_formboard_trees_ex(&map, filter_id.as_deref(), include_children);
    let summary = if map.is_empty() {
        "펼칠 저장된 하네스가 없습니다. 먼저 하네스를 생성해 주세요.".to_string()
    } else if !include_all && filter_id.is_none() {
        format!("전개할 케이블을 뷰포트에서 클릭하거나 드롭다운에서 선택하세요 (저장됨 {}개)", map.len())
    } else if trees.is_empty() {
        "선택한 하네스를 찾지 못했습니다. ID를 확인해 주세요.".to_string()
    } else {
        let total_segs: usize = trees.iter().map(count_tree_nodes).sum();
        let total_len: f64 = {
            let (segs, _, _) = layout_all_trees(&trees, 1.0);
            segs.iter().map(|s| s.node.measured_len_mm).sum()
        };
        let want_3d_ui = matches!(unfold_mode, "3d_only" | "both");
        let mode_lbl = match unfold_mode {
            "2d_only" => "2D만",
            "both" => if detail_3d_mode == "light" { "2D+경량 3D" } else { "2D+풀 3D" },
            _ => if detail_3d_mode == "light" { "경량 3D만" } else { "풀 3D만" },
        };
        let dest_lbl = if !want_3d_ui {
            "CAD 2D 스케치".to_string()
        } else if !export_sc {
            "원본 컴포넌트 유지".to_string()
        } else if sc_save_loc == "source_subfolder" {
            if let Some(ref pd) = doc_parent_dir {
                let sub = join_os_path(pd, "unfolded");
                if keep_in_source {
                    format!(".sc({sub}) + 링크 유지")
                } else {
                    format!(".sc({sub}) · 원본 정리")
                }
            } else {
                "⚠ 원본 미저장 → 먼저 저장하거나 '지정 폴더' 선택".to_string()
            }
        } else if eff_custom_dir.is_empty() {
            "⚠ 저장 폴더 미입력(예: D:\\bom) → 원본 유지".to_string()
        } else if keep_in_source {
            format!(".sc({eff_custom_dir}) + 링크 유지")
        } else {
            format!(".sc({eff_custom_dir}) · 원본 정리")
        };
        format!(
            "대상: 루트 {}개 (총 {}구간, {:.1}mm) | {mode_lbl} · {dest_lbl} + HTML·DXF·SVG",
            trees.len(),
            total_segs,
            total_len
        )
    };
    patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&summary, 260) }));
    Ok(Value::Object(patch).to_string())
}

/// SVG 끝단 커넥터·단자 심볼(VG95234 / 전오 링단자 / 핀단자 / 페룰)을 실제 형상으로 렌더링합니다.
fn render_svg_terminal_symbol(
    svg: &mut String,
    pt: [f64; 2],
    out_dir: [f64; 2],
    finish: &str,
    vg_shell: Option<&str>,
    bundle_od: f64,
    scale: f64,
) {
    let ux = out_dir[0];
    let uy = out_dir[1];
    let nx = -uy;
    let ny = ux;
    let base = (bundle_od * scale * 0.5).clamp(2.2, 10.0);

    if vg_shell.is_some() || is_vg95234_finish(finish) {
        let w = (base * 2.2).clamp(9.0, 22.0);
        let h = (base * 1.65).clamp(6.5, 16.0);
        let p0 = [pt[0] - nx * h * 0.5, pt[1] - ny * h * 0.5];
        let p1 = [pt[0] + ux * w - nx * h * 0.5, pt[1] + uy * w - ny * h * 0.5];
        let p2 = [pt[0] + ux * w + nx * h * 0.5, pt[1] + uy * w + ny * h * 0.5];
        let p3 = [pt[0] + nx * h * 0.5, pt[1] + ny * h * 0.5];
        let ring_x0 = pt[0] + ux * (w * 0.62) - nx * (h * 0.62);
        let ring_y0 = pt[1] + uy * (w * 0.62) - ny * (h * 0.62);
        let ring_x1 = pt[0] + ux * (w * 0.62) + nx * (h * 0.62);
        let ring_y1 = pt[1] + uy * (w * 0.62) + ny * (h * 0.62);
        let lbl = vg_shell.map(|s| format!("VG {s}")).unwrap_or_else(|| "VG95234".to_string());
        let is_90 = finish == "vg95234_angle90";
        svg.push_str(&format!(
            "<polygon points=\"{:.1},{:.1} {:.1},{:.1} {:.1},{:.1} {:.1},{:.1}\" fill=\"#4b5320\" stroke=\"#1f2937\" stroke-width=\"0.7\"/>\n\
             <line x1=\"{ring_x0:.1}\" y1=\"{ring_y0:.1}\" x2=\"{ring_x1:.1}\" y2=\"{ring_y1:.1}\" stroke=\"#111827\" stroke-width=\"1.4\"/>\n\
             <text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"vg\">{}{}</text>\n",
            p0[0], p0[1], p1[0], p1[1], p2[0], p2[1], p3[0], p3[1],
            pt[0] + ux * (w * 0.5),
            pt[1] + uy * (w * 0.5) - h * 0.72,
            xml_escape(&lbl),
            if is_90 { " 90°" } else { "" }
        ));
    } else if matches!(finish, "ring_terminal" | "fork_terminal") {
        let barrel = (base * 1.1).clamp(3.0, 7.0);
        let ring_r = (base * 0.95).clamp(2.8, 6.5);
        let cx = pt[0] + ux * (barrel + ring_r * 0.6);
        let cy = pt[1] + uy * (barrel + ring_r * 0.6);
        svg.push_str(&format!(
            "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"#94a3b8\" stroke-width=\"2.2\"/>\n\
             <circle cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"{ring_r:.1}\" fill=\"#e2e8f0\" stroke=\"#334155\" stroke-width=\"0.9\"/>\n\
             <circle cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"{:.1}\" fill=\"#ffffff\" stroke=\"#475569\" stroke-width=\"0.6\"/>\n",
            pt[0], pt[1], pt[0] + ux * barrel, pt[1] + uy * barrel, ring_r * 0.48
        ));
    } else if matches!(finish, "pin_terminal" | "ferrule" | "bare_copper" | "crimp_sleeve") {
        let pin_len = (base * 2.0).clamp(5.0, 12.0);
        let col = if finish == "bare_copper" { "#c87533" } else { "#cbd5e1" };
        svg.push_str(&format!(
            "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"#475569\" stroke-width=\"2.4\"/>\n\
             <line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{col}\" stroke-width=\"1.4\" stroke-linecap=\"round\"/>\n",
            pt[0], pt[1], pt[0] + ux * (pin_len * 0.4), pt[1] + uy * (pin_len * 0.4),
            pt[0] + ux * (pin_len * 0.4), pt[1] + uy * (pin_len * 0.4),
            pt[0] + ux * pin_len, pt[1] + uy * pin_len
        ));
    } else {
        svg.push_str(&format!(
            "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"2.6\" fill=\"#ffffff\" stroke=\"#b91c1c\" stroke-width=\"0.8\"/>\n",
            pt[0], pt[1]
        ));
    }
}

/// 1:1 mm 벡터 전개도 SVG를 생성합니다 (다단계 트리 · 심선 색상 · VG95234/링/핀 단자 · 전환부트 · 치수선 포함).
fn render_formboard_svg(segs: &[LaidSegment], width_mm: f64, height_mm: f64, scale: f64) -> String {
    let margin_x = 46.0;
    let margin_top = 42.0;
    let margin_bot = 36.0;
    let svg_w = (width_mm + margin_x * 2.0 + 40.0).max(280.0);
    let svg_h = (height_mm + margin_top + margin_bot + 24.0).max(160.0);

    // CAD 좌표(+Y 위쪽, y <= 0) -> SVG 좌표(+Y 아래쪽) 변환
    let to_svg = |p: [f64; 2]| -> [f64; 2] { [margin_x + p[0], margin_top - p[1]] };

    let mut svg = String::new();
    svg.push_str(&format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
         <svg id=\"harness-svg\" xmlns=\"http://www.w3.org/2000/svg\" width=\"{svg_w:.1}mm\" height=\"{svg_h:.1}mm\" viewBox=\"0 0 {svg_w:.1} {svg_h:.1}\">\n\
         <style>\n\
         text {{ font-family: Arial, 'Malgun Gothic', sans-serif; user-select: none; }}\n\
         .title {{ font-size: 7.5px; font-weight: bold; fill: #0f172a; }}\n\
         .lbl {{ font-size: 4.3px; font-weight: 600; fill: #1e293b; }}\n\
         .dim {{ font-size: 3.9px; fill: #0369a1; }}\n\
         .port {{ font-size: 4.0px; font-weight: bold; fill: #b91c1c; }}\n\
         .vg {{ font-size: 3.8px; font-weight: bold; fill: #365314; }}\n\
         .seg-group {{ cursor: pointer; }}\n\
         .seg-group:hover .cable-main {{ stroke-opacity: 0.78; }}\n\
         .seg-group.active .cable-main {{ filter: drop-shadow(0 0 2.5px #f97316); }}\n\
         </style>\n\
         <rect x=\"0\" y=\"0\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\" fill=\"#ffffff\"/>\n\
         <rect x=\"6\" y=\"6\" width=\"{:.1}\" height=\"{:.1}\" fill=\"none\" stroke=\"#1e293b\" stroke-width=\"0.6\"/>\n\
         <text x=\"12\" y=\"15\" class=\"title\">SOLIDCRAFT WIRE HARNESS 2D FORMBOARD / UNFOLDED LAYOUT (SCALE {scale:.2}:1, UNIT: mm)</text>\n\
         <line x1=\"6\" y1=\"19\" x2=\"{:.1}\" y2=\"19\" stroke=\"#94a3b8\" stroke-width=\"0.4\"/>\n",
        svg_w - 12.0,
        svg_h - 12.0,
        svg_w - 6.0
    ));

    // 배경 25mm 모눈 격자 (HTML에서 토글 가능)
    svg.push_str("<g id=\"grid-layer\">\n");
    let mut gx = 25.0;
    while gx < svg_w - 8.0 {
        svg.push_str(&format!(
            "<line x1=\"{gx:.1}\" y1=\"19\" x2=\"{gx:.1}\" y2=\"{:.1}\" stroke=\"#f1f5f9\" stroke-width=\"0.3\"/>\n",
            svg_h - 6.0
        ));
        gx += 25.0;
    }
    let mut gy = 40.0;
    while gy < svg_h - 8.0 {
        svg.push_str(&format!(
            "<line x1=\"6\" y1=\"{gy:.1}\" x2=\"{:.1}\" y2=\"{gy:.1}\" stroke=\"#f1f5f9\" stroke-width=\"0.3\"/>\n",
            svg_w - 6.0
        ));
        gy += 25.0;
    }
    svg.push_str("</g>\n");

    let mut dim_layer = String::new();
    let core_colors = ["#d93025", "#1c2026", "#2e7d32", "#f4b400", "#1a73e8", "#ef6c00", "#8e24aa"];

    for seg in segs {
        let it = &seg.node;
        let pts_svg: Vec<[f64; 2]> = seg.polyline.iter().map(|&p| to_svg(p)).collect();
        if pts_svg.len() < 2 {
            continue;
        }
        let p_first = pts_svg[0];
        let p_last = *pts_svg.last().unwrap();
        let stroke_w = (it.bundle_od_mm * scale * 0.42).clamp(1.1, 6.2);
        let main_col = if it.wire_count <= 1 {
            it.core_color_hex.as_deref().unwrap_or("#1e293b")
        } else if seg.depth == 0 {
            "#111827"
        } else {
            "#1e3a5f"
        };

        let pts_attr: String = pts_svg
            .iter()
            .map(|p| format!("{:.1},{:.1}", p[0], p[1]))
            .collect::<Vec<_>>()
            .join(" ");

        svg.push_str(&format!(
            "<g class=\"seg-group\" data-hid=\"{}\" data-spec=\"{} x {}C\" data-od=\"{:.1}\" data-len=\"{:.1}\" data-cum=\"{:.1}\" data-cut=\"{:.1}\" data-strip=\"{:.0}/{:.0}\" data-term=\"{}\" data-from=\"{}\" data-to=\"{}\" data-weight=\"{:.1}\">\n",
            xml_escape(&it.harness_id),
            xml_escape(&it.wire_spec_label),
            it.wire_count,
            it.bundle_od_mm,
            it.measured_len_mm,
            seg.cum_end_mm,
            it.cut_len_mm,
            it.strip_start_mm,
            it.strip_end_mm,
            xml_escape(&it.terminal_finish),
            xml_escape(&it.from_port),
            xml_escape(&it.to_port),
            it.est_weight_g
        ));

        // 보호 피복/슬리브 하이라이트
        for sl in &it.sleeves {
            let sp0 = to_svg(eval_polyline_2d(&seg.polyline, sl.start_mm * scale));
            let sp1 = to_svg(eval_polyline_2d(&seg.polyline, sl.end_mm * scale));
            svg.push_str(&format!(
                "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"#64748b\" stroke-width=\"{:.2}\" stroke-dasharray=\"3.5,1.5\" opacity=\"0.7\"/>\n",
                sp0[0], sp0[1], sp1[0], sp1[1], stroke_w + 2.6
            ));
        }

        // 케이블 본체 폴리라인
        svg.push_str(&format!(
            "<polyline class=\"cable-main\" points=\"{pts_attr}\" fill=\"none\" stroke=\"{main_col}\" stroke-width=\"{stroke_w:.2}\" stroke-linecap=\"round\" stroke-linejoin=\"round\"/>\n"
        ));

        // 양단 탈피 심선 표현 (다심 외피 탈피 구간)
        let len_s = it.measured_len_mm * scale;
        let ss = (it.strip_start_mm * scale).min(len_s * 0.3);
        let se = (it.strip_end_mm * scale).min(len_s * 0.3);
        let show_cores = (it.wire_count as usize).clamp(1, 6);
        if ss > 0.8 && it.wire_count > 1 {
            let cut_pt = to_svg(eval_polyline_2d(&seg.polyline, ss));
            for ci in 0..show_cores {
                let dy = ((ci as f64) - 0.5 * ((show_cores - 1) as f64)) * 2.0;
                let col = it.raw_record["core_assignments"][ci]["color_hex"]
                    .as_str()
                    .unwrap_or(core_colors[ci % core_colors.len()]);
                svg.push_str(&format!(
                    "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{col}\" stroke-width=\"0.85\"/>\n",
                    cut_pt[0], cut_pt[1], p_first[0], p_first[1] + dy
                ));
            }
        }
        if se > 0.8 && it.wire_count > 1 {
            let cut_pt = to_svg(eval_polyline_2d(&seg.polyline, (len_s - se).max(0.0)));
            for ci in 0..show_cores {
                let dy = ((ci as f64) - 0.5 * ((show_cores - 1) as f64)) * 2.0;
                let col = it.raw_record["core_assignments"][ci]["color_hex"]
                    .as_str()
                    .unwrap_or(core_colors[ci % core_colors.len()]);
                svg.push_str(&format!(
                    "<line x1=\"{:.1}\" y1=\"{:.1}\" x2=\"{:.1}\" y2=\"{:.1}\" stroke=\"{col}\" stroke-width=\"0.85\"/>\n",
                    cut_pt[0], cut_pt[1], p_last[0], p_last[1] + dy
                ));
            }
        }

        // 접속부 전환 부트 / 중간 스플라이스(SP) / 분기 점
        if let Some(j_cad) = seg.junction_pt {
            let jp = to_svg(j_cad);
            if it.is_splice {
                let bw = (stroke_w * 1.45).clamp(3.6, 8.0);
                svg.push_str(&format!(
                    "<polygon points=\"{:.1},{:.1} {:.1},{:.1} {:.1},{:.1} {:.1},{:.1}\" fill=\"#c87533\" stroke=\"#111827\" stroke-width=\"0.7\"/>\n\
                     <text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"port\">SP</text>\n",
                    jp[0] - bw, jp[1], jp[0], jp[1] - bw * 0.75, jp[0] + bw, jp[1], jp[0], jp[1] + bw * 0.75,
                    jp[0], jp[1] - bw - 1.5
                ));
            } else if it.has_boot {
                let bw = (stroke_w * 1.4).clamp(3.2, 7.5);
                svg.push_str(&format!(
                    "<polygon points=\"{:.1},{:.1} {:.1},{:.1} {:.1},{:.1} {:.1},{:.1}\" fill=\"#1f2937\" stroke=\"#0f172a\" stroke-width=\"0.5\"/>\n",
                    jp[0] - bw, jp[1], jp[0], jp[1] - bw * 0.7, jp[0] + bw, jp[1], jp[0], jp[1] + bw * 0.7
                ));
            } else {
                svg.push_str(&format!(
                    "<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"2.1\" fill=\"#0f172a\"/>\n",
                    jp[0], jp[1]
                ));
            }
        }

        // 시작/끝 단자·커넥터 형상
        if seg.depth == 0 {
            let d_start = seg_dir_2d(pts_svg[1], pts_svg[0]);
            render_svg_terminal_symbol(
                &mut svg,
                p_first,
                d_start,
                &it.start_finish,
                it.vg_start_shell.as_deref(),
                it.bundle_od_mm,
                scale,
            );
            svg.push_str(&format!(
                "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\" class=\"port\">{}</text>\n",
                p_first[0] - 4.0,
                p_first[1] + 9.0,
                xml_escape(&it.from_port)
            ));
        }
        // 자식이 끝단에 이어지지 않은 말단(leaf)이면 도착 단자/커넥터 표시
        let has_end_child = it.children.iter().any(|c| c.attach_mode == "end_continue");
        if !has_end_child {
            let d_end = seg_dir_2d(pts_svg[pts_svg.len() - 2], p_last);
            render_svg_terminal_symbol(
                &mut svg,
                p_last,
                d_end,
                &it.end_finish,
                it.vg_end_shell.as_deref(),
                it.bundle_od_mm,
                scale,
            );
            svg.push_str(&format!(
                "<text x=\"{:.1}\" y=\"{:.1}\" class=\"port\">{}</text>\n",
                p_last[0] + 5.0,
                p_last[1] + 8.0,
                xml_escape(&it.to_port)
            ));
        }

        // 구간 라벨 (세그먼트 중앙 상단)
        let mid_pt = to_svg(eval_polyline_2d(&seg.polyline, len_s * 0.5));
        let col_tag = it
            .core_color_tag
            .as_deref()
            .map(|c| format!(" [{c}]"))
            .unwrap_or_default();
        svg.push_str(&format!(
            "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"lbl\">{} · {}×{}C{col_tag} (OD {:.1})</text>\n",
            mid_pt[0],
            mid_pt[1] - (stroke_w * 0.5 + 3.2),
            xml_escape(&it.harness_id),
            xml_escape(&it.wire_spec_label),
            it.wire_count,
            it.bundle_od_mm
        ));

        // 치수선 레이어 (세그먼트 하단: 실측 길이 + 절단 길이)
        let dim_y = mid_pt[1] + (stroke_w * 0.5 + 6.8);
        let seg_x0 = pts_svg[pts_svg.len() - 2][0].min(p_last[0]);
        let seg_x1 = pts_svg[pts_svg.len() - 2][0].max(p_last[0]);
        if seg_x1 - seg_x0 >= 12.0 {
            dim_layer.push_str(&format!(
                "<line x1=\"{seg_x0:.1}\" y1=\"{dim_y:.1}\" x2=\"{seg_x1:.1}\" y2=\"{dim_y:.1}\" stroke=\"#0369a1\" stroke-width=\"0.35\"/>\n\
                 <line x1=\"{seg_x0:.1}\" y1=\"{:.1}\" x2=\"{seg_x0:.1}\" y2=\"{:.1}\" stroke=\"#0369a1\" stroke-width=\"0.35\"/>\n\
                 <line x1=\"{seg_x1:.1}\" y1=\"{:.1}\" x2=\"{seg_x1:.1}\" y2=\"{:.1}\" stroke=\"#0369a1\" stroke-width=\"0.35\"/>\n",
                dim_y - 1.8, dim_y + 1.8, dim_y - 1.8, dim_y + 1.8
            ));
        }
        let strip_txt = if it.strip_start_mm > 0.1 || it.strip_end_mm > 0.1 {
            format!(" | Strip {:.0}/{:.0}", it.strip_start_mm, it.strip_end_mm)
        } else {
            String::new()
        };
        dim_layer.push_str(&format!(
            "<text x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\" class=\"dim\">L={:.1}mm (Cut {:.1}mm{strip_txt})</text>\n",
            mid_pt[0],
            dim_y + 3.6,
            it.measured_len_mm,
            it.cut_len_mm
        ));

        svg.push_str("</g>\n");
    }

    svg.push_str("<g id=\"dim-layer\">\n");
    svg.push_str(&dim_layer);
    svg.push_str("</g>\n");
    svg.push_str("</svg>\n");
    svg
}

fn dxf_line(d: &mut String, layer: &str, color: i32, x0: f64, y0: f64, x1: f64, y1: f64) {
    d.push_str(&format!(
        "0\nLINE\n8\n{layer}\n62\n{color}\n10\n{x0:.3}\n20\n{y0:.3}\n30\n0.0\n11\n{x1:.3}\n21\n{y1:.3}\n31\n0.0\n"
    ));
}

fn dxf_circle(d: &mut String, layer: &str, color: i32, cx: f64, cy: f64, r: f64) {
    d.push_str(&format!(
        "0\nCIRCLE\n8\n{layer}\n62\n{color}\n10\n{cx:.3}\n20\n{cy:.3}\n30\n0.0\n40\n{r:.3}\n"
    ));
}

fn dxf_text(d: &mut String, layer: &str, color: i32, x: f64, y: f64, h: f64, txt: &str) {
    let safe = to_ascii_label(txt);
    d.push_str(&format!(
        "0\nTEXT\n8\n{layer}\n62\n{color}\n10\n{x:.3}\n20\n{y:.3}\n30\n0.0\n40\n{h:.2}\n1\n{safe}\n"
    ));
}

fn dxf_draw_term(
    d: &mut String,
    pt: [f64; 2],
    dir: [f64; 2],
    half_w: f64,
    fin: &str,
    vg: Option<&str>,
) {
    let nx = -dir[1];
    let ny = dir[0];
    if vg.is_some() || is_vg95234_finish(fin) {
        let w = (half_w * 3.0).clamp(10.0, 24.0);
        let h = (half_w * 1.4).clamp(4.0, 11.0);
        let c0 = [pt[0] - nx * h, pt[1] - ny * h];
        let c1 = [pt[0] + dir[0] * w - nx * h, pt[1] + dir[1] * w - ny * h];
        let c2 = [pt[0] + dir[0] * w + nx * h, pt[1] + dir[1] * w + ny * h];
        let c3 = [pt[0] + nx * h, pt[1] + ny * h];
        dxf_line(d, "TERMINALS", 3, c0[0], c0[1], c1[0], c1[1]);
        dxf_line(d, "TERMINALS", 3, c1[0], c1[1], c2[0], c2[1]);
        dxf_line(d, "TERMINALS", 3, c2[0], c2[1], c3[0], c3[1]);
        dxf_line(d, "TERMINALS", 3, c3[0], c3[1], c0[0], c0[1]);
    } else if matches!(fin, "ring_terminal" | "fork_terminal") {
        let r = (half_w * 1.2).clamp(3.0, 7.0);
        let cx = pt[0] + dir[0] * (r * 1.8);
        let cy = pt[1] + dir[1] * (r * 1.8);
        dxf_line(d, "TERMINALS", 6, pt[0], pt[1], pt[0] + dir[0] * r, pt[1] + dir[1] * r);
        dxf_circle(d, "TERMINALS", 6, cx, cy, r);
        dxf_circle(d, "TERMINALS", 6, cx, cy, r * 0.48);
    } else if matches!(fin, "pin_terminal" | "ferrule" | "bare_copper" | "crimp_sleeve") {
        let l = (half_w * 2.5).clamp(6.0, 14.0);
        dxf_line(d, "TERMINALS", 6, pt[0], pt[1], pt[0] + dir[0] * l, pt[1] + dir[1] * l);
        dxf_circle(d, "TERMINALS", 6, pt[0], pt[1], half_w.max(1.5));
    } else {
        dxf_circle(d, "TERMINALS", 1, pt[0], pt[1], (half_w + 1.5).clamp(2.0, 8.0));
    }
}

#[derive(Debug, Clone)]
struct CavityRow {
    /// 넷리스트에 적힌 실제 결선이면 true, 심수만 보고 채운 추정 행이면 false
    from_netlist: bool,
    pin: String,
    wire_id: String,
    spec: String,
    color_tag: String,
    color_hex: String,
    signal: String,
    dest: String,
    is_plug: bool,
}

#[derive(Debug, Clone)]
struct ConnectorCavityTable {
    connector_name: String,
    shell_or_type: String,
    total_pins: usize,
    rows: Vec<CavityRow>,
}

const MIL_PIN_LETTERS: &[&str] = &[
    "A", "B", "C", "D", "E", "F", "G", "H", "J", "K", "L", "M",
    "N", "P", "R", "S", "T", "U", "V", "W", "X", "Y", "Z",
    "a", "b", "c", "d", "e", "f", "g", "h", "j", "k", "m", "n", "p", "q",
];

fn pin_label_for_connector(is_vg: bool, idx: usize) -> String {
    if is_vg {
        MIL_PIN_LETTERS
            .get(idx)
            .map(|s| (*s).to_string())
            .unwrap_or_else(|| format!("{}", idx + 1))
    } else {
        format!("{}", idx + 1)
    }
}

fn port_pin_label(port: &str, pin: &str) -> String {
    if pin.is_empty() { port.to_string() } else { format!("{port}-{pin}") }
}

/// 넷리스트 결선 한 줄을 핀 표에 넣습니다. 같은 핀의 추정 행은 지우고, 같은 전선은 한 번만 넣습니다.
/// 서로 다른 전선이 한 핀을 쓰면 잘못된 결선을 볼 수 있도록 두 줄 모두 남깁니다.
fn push_netlist_cavity(
    tbl: &mut ConnectorCavityTable,
    pin: &str,
    wire_id: &str,
    spec: &str,
    (color_tag, color_hex): (&str, &str),
    signal: &str,
    dest: &str,
) {
    tbl.rows.retain(|r| r.from_netlist || r.pin != pin);
    if tbl.rows.iter().any(|r| r.pin == pin && r.wire_id == wire_id) {
        return;
    }
    tbl.rows.push(CavityRow {
        from_netlist: true,
        pin: pin.to_string(),
        wire_id: if wire_id.is_empty() { "W".to_string() } else { wire_id.to_string() },
        spec: spec.to_string(),
        color_tag: color_tag.to_string(),
        color_hex: color_hex.to_string(),
        signal: if signal.is_empty() { "-".to_string() } else { signal.to_string() },
        dest: dest.to_string(),
        is_plug: false,
    });
    tbl.total_pins = tbl.total_pins.max(tbl.rows.len());
}

/// 전개 대상 하네스·하위 개별심선·등록 커넥터·넷리스트를 통합해 커넥터별 핀배열(Cavity / Pinout Table)을 자동 생성합니다.
fn build_connector_cavity_tables(
    segs: &[LaidSegment],
    ports: &serde_json::Map<String, Value>,
    netlist: &[Value],
) -> Vec<ConnectorCavityTable> {
    let mut tables: BTreeMap<String, ConnectorCavityTable> = BTreeMap::new();

    // 1) 전개 세그먼트에서 커넥터/VG95234/포트 양단 수집
    for seg in segs {
        let it = &seg.node;
        let is_vg_s = it.vg_start_shell.is_some() || is_vg95234_finish(&it.start_finish);
        let is_vg_e = it.vg_end_shell.is_some() || is_vg95234_finish(&it.end_finish);

        let mut register_end = |port_name: &str, is_vg: bool, shell: Option<&str>, other_port: &str, pin_keys: [&str; 2]| {
            if port_name.is_empty() || port_name == "END_A" || port_name == "END_B" || port_name.contains('@') {
                return;
            }
            let base_key = port_name.split(' ').next().unwrap_or(port_name).to_string();
            let port_rec = ports.get(&base_key);
            let declared_pins = port_rec
                .and_then(|r| r.get("pin_count"))
                .and_then(|v| v.as_u64())
                .map(|n| n as usize)
                .unwrap_or(it.wire_count as usize)
                .max(it.wire_count as usize)
                .clamp(1, 37);
            let shell_txt = shell
                .map(|s| format!("VG95234 Shell {s}"))
                .or_else(|| port_rec.and_then(|r| r.get("shell_size")).and_then(|v| v.as_str()).map(String::from))
                .unwrap_or_else(|| if is_vg { "VG95234".to_string() } else { "Connector/Port".to_string() });

            let entry = tables.entry(base_key.clone()).or_insert_with(|| ConnectorCavityTable {
                connector_name: base_key.clone(),
                shell_or_type: shell_txt,
                total_pins: declared_pins,
                rows: Vec::new(),
            });
            entry.total_pins = entry.total_pins.max(declared_pins);

            // 넷리스트로 배선한 하네스는 실제 핀·전선 번호·색으로 채웁니다.
            let cores = it.raw_record.get("core_assignments").and_then(|v| v.as_array());
            if let Some(cores) = cores.filter(|c| c.iter().any(|x| x[pin_keys[0]].as_str().is_some_and(|p| !p.is_empty()))) {
                for c in cores {
                    let text = |key: &str| c.get(key).and_then(|v| v.as_str()).unwrap_or("");
                    // 넷리스트를 다시 가져와 핀이 바뀌었으면 아래 2)단계의 최신 내용만 표시합니다.
                    let in_netlist = netlist.iter().any(|w| w["wire_id"].as_str() == Some(text("wire_id")));
                    if text(pin_keys[0]).is_empty() || in_netlist {
                        continue;
                    }
                    push_netlist_cavity(
                        entry,
                        text(pin_keys[0]),
                        text("wire_id"),
                        &it.wire_spec_label,
                        (text("color_tag"), text("color_hex")),
                        text("signal"),
                        &port_pin_label(other_port, text(pin_keys[1])),
                    );
                }
                return;
            }

            // 자식 개별 심선이 있으면 자식 기준으로 매핑, 아니면 세그먼트 심수만큼 표준 색상 배정
            let single_children: Vec<&FormboardNode> = it
                .children
                .iter()
                .flat_map(|c| {
                    if c.wire_count <= 1 {
                        vec![c]
                    } else {
                        c.children.iter().filter(|gc| gc.wire_count <= 1).collect()
                    }
                })
                .collect();

            if !single_children.is_empty() && entry.rows.is_empty() {
                for (ci, ch) in single_children.iter().enumerate() {
                    let (ctag, chex) = (
                        ch.core_color_tag.clone().unwrap_or_else(|| CORE_PALETTE[ci % CORE_PALETTE.len()].0.to_string()),
                        ch.core_color_hex.clone().unwrap_or_else(|| CORE_PALETTE[ci % CORE_PALETTE.len()].1.to_string()),
                    );
                    entry.rows.push(CavityRow {
                        from_netlist: false,
                        pin: pin_label_for_connector(is_vg, ci),
                        wire_id: ch.harness_id.clone(),
                        spec: ch.wire_spec_label.clone(),
                        color_tag: ctag,
                        color_hex: chex,
                        signal: if ch.signal_name.is_empty() { "-".to_string() } else { ch.signal_name.clone() },
                        dest: format!("{} ({})", ch.to_port, ch.terminal_finish),
                        is_plug: false,
                    });
                }
            } else if entry.rows.is_empty() {
                let n_show = (it.wire_count as usize).min(24);
                for ci in 0..n_show {
                    let (ctag, chex) = if it.wire_count <= 1 {
                        (
                            it.core_color_tag.clone().unwrap_or_else(|| CORE_PALETTE[0].0.to_string()),
                            it.core_color_hex.clone().unwrap_or_else(|| CORE_PALETTE[0].1.to_string()),
                        )
                    } else {
                        (
                            CORE_PALETTE[ci % CORE_PALETTE.len()].0.to_string(),
                            CORE_PALETTE[ci % CORE_PALETTE.len()].1.to_string(),
                        )
                    };
                    entry.rows.push(CavityRow {
                        from_netlist: false,
                        pin: pin_label_for_connector(is_vg, ci),
                        wire_id: if it.wire_count <= 1 { it.harness_id.clone() } else { format!("{}#{}", it.harness_id, ci + 1) },
                        spec: it.wire_spec_label.clone(),
                        color_tag: ctag,
                        color_hex: chex,
                        signal: if it.signal_name.is_empty() { "-".to_string() } else { it.signal_name.clone() },
                        dest: other_port.to_string(),
                        is_plug: false,
                    });
                }
            }
        };

        if seg.depth == 0 && (is_vg_s || ports.contains_key(it.from_port.split(' ').next().unwrap_or(""))) {
            register_end(&it.from_port, is_vg_s, it.vg_start_shell.as_deref(), &it.to_port, ["from_pin", "to_pin"]);
        }
        if is_vg_e || ports.contains_key(it.to_port.split(' ').next().unwrap_or("")) {
            register_end(&it.to_port, is_vg_e, it.vg_end_shell.as_deref(), &it.from_port, ["to_pin", "from_pin"]);
        }
    }

    // 2) 임포트된 From-To 넷리스트 핀 정보로 추정 행을 덮어쓰고 양쪽 커넥터를 보강
    for nw in netlist {
        let text = |key: &str| nw.get(key).and_then(|v| v.as_str()).unwrap_or("");
        let (tag, hex) = match text("color") {
            "" => ("-".to_string(), crate::strip_engine::UNKNOWN_CORE_HEX),
            raw => crate::strip_engine::resolve_wire_color(raw)
                .unwrap_or_else(|| (raw.to_string(), crate::strip_engine::UNKNOWN_CORE_HEX)),
        };
        let spec = find_wire_resolved(text("wire_spec")).map(|w| w.label).unwrap_or_else(|| text("wire_spec").to_string());
        for (port, pin, other, other_pin) in [
            (text("from_port"), text("from_pin"), text("to_port"), text("to_pin")),
            (text("to_port"), text("to_pin"), text("from_port"), text("from_pin")),
        ] {
            if port.is_empty() || pin.is_empty() {
                continue;
            }
            let tbl = tables.entry(port.to_string()).or_insert_with(|| ConnectorCavityTable {
                connector_name: port.to_string(),
                shell_or_type: "Netlist Connector".to_string(),
                total_pins: 1,
                rows: Vec::new(),
            });
            push_netlist_cavity(tbl, pin, text("wire_id"), &spec, (&tag, hex), text("signal"), &port_pin_label(other, other_pin));
        }
    }

    // 3) 미사용 핀에 방수 마개(Sealing Plug) 행 자동 보완
    let mut result = Vec::new();
    for (_, mut tbl) in tables {
        let is_vg = tbl.shell_or_type.contains("VG95234");
        let cap = tbl.total_pins.min(24);
        for ci in 0..tbl.total_pins {
            if tbl.rows.len() >= cap {
                break;
            }
            let pin = pin_label_for_connector(is_vg, ci);
            if tbl.rows.iter().any(|r| r.pin == pin) {
                continue;
            }
            tbl.rows.push(CavityRow {
                from_netlist: false,
                pin,
                wire_id: "-".to_string(),
                spec: "-".to_string(),
                color_tag: "PLUG".to_string(),
                color_hex: "#94a3b8".to_string(),
                signal: "미사용".to_string(),
                dest: "Sealing Plug (방수 마개)".to_string(),
                is_plug: true,
            });
        }
        result.push(tbl);
    }
    result
}

/// 실제 1:1 mm 치수의 표준 AutoCAD R12(`AC1009`) ASCII DXF 도면 파일을 생성합니다.
/// SolidCraft · AutoCAD · DraftSight · LibreCAD 등에서 즉시 열어 1:1 치수 측정·편집이 가능합니다.
fn render_formboard_dxf(
    segs: &[LaidSegment],
    cavities: &[ConnectorCavityTable],
    width_mm: f64,
    height_mm: f64,
    scale: f64,
) -> String {
    let mut d = String::with_capacity(8192);

    // DXF HEADER ($INSUNITS = 4 -> millimeters)
    d.push_str("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n");
    // TABLES (레이어 정의)
    d.push_str("0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n7\n");
    for (lname, aci) in [
        ("HARNESS_JACKET", 7),
        ("HARNESS_CORES", 1),
        ("TERMINALS", 6),
        ("BOOTS_SLEEVES", 30),
        ("DIMENSIONS", 4),
        ("LABELS", 7),
        ("FRAME", 8),
    ] {
        d.push_str(&format!("0\nLAYER\n2\n{lname}\n70\n0\n62\n{aci}\n6\nCONTINUOUS\n"));
    }
    d.push_str("0\nENDTAB\n0\nENDSEC\n");

    // ENTITIES
    d.push_str("0\nSECTION\n2\nENTITIES\n");

    let pad_l = 35.0;
    let pad_r = 45.0;
    let pad_t = 32.0;
    let pad_b = 30.0;
    let fx0 = -pad_l;
    let fx1 = width_mm + pad_r;
    let fy1 = pad_t;
    let fy0 = -(height_mm + pad_b);

    // 외곽 프레임 & 타이틀 블록
    dxf_line(&mut d, "FRAME", 8, fx0, fy1, fx1, fy1);
    dxf_line(&mut d, "FRAME", 8, fx1, fy1, fx1, fy0);
    dxf_line(&mut d, "FRAME", 8, fx1, fy0, fx0, fy0);
    dxf_line(&mut d, "FRAME", 8, fx0, fy0, fx0, fy1);
    dxf_line(&mut d, "FRAME", 8, fx0, fy1 - 12.0, fx1, fy1 - 12.0);
    dxf_text(
        &mut d,
        "LABELS",
        7,
        fx0 + 5.0,
        fy1 - 8.5,
        4.5,
        &format!("SOLIDCRAFT WIRE HARNESS UNFOLDED LAYOUT (SCALE {scale:.2}:1, 1:1 mm)"),
    );

    for seg in segs {
        let it = &seg.node;
        if seg.polyline.len() < 2 {
            continue;
        }
        let aci_cable = if it.wire_count <= 1 {
            match it.core_color_tag.as_deref().unwrap_or("") {
                "RED" => 1,
                "YEL" | "AMB" => 2,
                "GRN" | "LME" => 3,
                "CYN" | "TEL" => 4,
                "BLU" | "IND" => 5,
                "VIO" | "PNK" => 6,
                _ => 7,
            }
        } else {
            7
        };
        let layer_main = if it.wire_count <= 1 {
            "HARNESS_CORES"
        } else {
            "HARNESS_JACKET"
        };
        let half_w = (it.bundle_od_mm * scale * 0.5).max(0.5);

        // 중심선 + 실제 외경(OD) 상/하 외곽선
        for w in seg.polyline.windows(2) {
            let a = w[0];
            let b = w[1];
            dxf_line(&mut d, layer_main, aci_cable, a[0], a[1], b[0], b[1]);
            let dvec = seg_dir_2d(a, b);
            let nx = -dvec[1] * half_w;
            let ny = dvec[0] * half_w;
            dxf_line(&mut d, layer_main, 8, a[0] + nx, a[1] + ny, b[0] + nx, b[1] + ny);
            dxf_line(&mut d, layer_main, 8, a[0] - nx, a[1] - ny, b[0] - nx, b[1] - ny);
        }

        // 보호 피복 구간 눈금
        for sl in &it.sleeves {
            let p0 = eval_polyline_2d(&seg.polyline, sl.start_mm * scale);
            let p1 = eval_polyline_2d(&seg.polyline, sl.end_mm * scale);
            let tk = half_w + 3.0;
            dxf_line(&mut d, "BOOTS_SLEEVES", 30, p0[0], p0[1] - tk, p0[0], p0[1] + tk);
            dxf_line(&mut d, "BOOTS_SLEEVES", 30, p1[0], p1[1] - tk, p1[0], p1[1] + tk);
            dxf_line(&mut d, "BOOTS_SLEEVES", 30, p0[0], p0[1] + tk, p1[0], p1[1] + tk);
            dxf_line(&mut d, "BOOTS_SLEEVES", 30, p0[0], p0[1] - tk, p1[0], p1[1] - tk);
        }

        // 접속부 부트 / 분기 원
        if let Some(jp) = seg.junction_pt {
            let r = (half_w + 2.0).clamp(2.0, 9.0);
            dxf_circle(&mut d, "BOOTS_SLEEVES", 30, jp[0], jp[1], r);
        }

        // 시작/끝 단자·커넥터 심볼
        let p_first = seg.polyline[0];
        let p_last = *seg.polyline.last().unwrap();
        if seg.depth == 0 {
            let ds = seg_dir_2d(seg.polyline[1], p_first);
            dxf_draw_term(&mut d, p_first, ds, half_w, &it.start_finish, it.vg_start_shell.as_deref());
        }
        if !it.children.iter().any(|c| c.attach_mode == "end_continue") {
            let de = seg_dir_2d(seg.polyline[seg.polyline.len() - 2], p_last);
            dxf_draw_term(&mut d, p_last, de, half_w, &it.end_finish, it.vg_end_shell.as_deref());
        }

        // 치수선 및 라벨 텍스트
        let mid = eval_polyline_2d(&seg.polyline, it.measured_len_mm * scale * 0.5);
        dxf_text(
            &mut d,
            "LABELS",
            7,
            mid[0] - 18.0,
            mid[1] + half_w + 3.5,
            3.2,
            &format!("{} {}x{}C OD{:.1}", it.harness_id, it.wire_spec_label, it.wire_count, it.bundle_od_mm),
        );
        let dim_y = mid[1] - half_w - 6.5;
        let x_a = seg.polyline[seg.polyline.len() - 2][0].min(p_last[0]);
        let x_b = seg.polyline[seg.polyline.len() - 2][0].max(p_last[0]);
        if x_b - x_a >= 10.0 {
            dxf_line(&mut d, "DIMENSIONS", 4, x_a, dim_y, x_b, dim_y);
            dxf_line(&mut d, "DIMENSIONS", 4, x_a, dim_y - 2.0, x_a, dim_y + 2.0);
            dxf_line(&mut d, "DIMENSIONS", 4, x_b, dim_y - 2.0, x_b, dim_y + 2.0);
        }
        dxf_text(
            &mut d,
            "DIMENSIONS",
            4,
            mid[0] - 20.0,
            dim_y - 4.2,
            2.8,
            &format!("L={:.1}mm CUT={:.1}mm", it.measured_len_mm, it.cut_len_mm),
        );
    }

    // 커넥터 핀배열(Cavity / Pinout Table) 블록을 전개도 하단에 1:1 텍스트 표로 추가
    if !cavities.is_empty() {
        let mut cy = fy0 - 12.0;
        for tbl in cavities {
            dxf_text(
                &mut d,
                "LABELS",
                6,
                fx0 + 4.0,
                cy,
                3.6,
                &format!("[PINOUT] {} ({}, {}P)", tbl.connector_name, tbl.shell_or_type, tbl.total_pins),
            );
            cy -= 6.0;
            for r in &tbl.rows {
                let line_txt = if r.is_plug {
                    format!("  PIN {}: UNUSED - SEALING PLUG", r.pin)
                } else {
                    format!(
                        "  PIN {}: {} | {} | {} | SIG={} -> {}",
                        r.pin, r.wire_id, r.color_tag, r.spec, r.signal, r.dest
                    )
                };
                dxf_text(&mut d, "LABELS", if r.is_plug { 8 } else { 7 }, fx0 + 6.0, cy, 2.8, &line_txt);
                cy -= 4.8;
            }
            cy -= 5.0;
        }
    }

    d.push_str("0\nENDSEC\n0\nEOF\n");
    d
}

/// 브라우저에서 더블클릭만으로 열어 줌/드래그/클릭 상세검사/핀맵/인쇄가 가능한 인터랙티브 전개도 HTML을 생성합니다.
fn render_formboard_html(
    segs: &[LaidSegment],
    cavities: &[ConnectorCavityTable],
    svg: &str,
    scale: f64,
) -> String {
    let mut rows_html = String::new();
    let mut sum_meas = 0.0_f64;
    let mut sum_cut = 0.0_f64;
    let mut sum_wt = 0.0_f64;

    for seg in segs {
        let it = &seg.node;
        sum_meas += it.measured_len_mm;
        sum_cut += it.cut_len_mm;
        sum_wt += it.est_weight_g;
        let indent = if seg.depth == 0 {
            String::new()
        } else {
            format!("{}└─ ", "&nbsp;&nbsp;".repeat(seg.depth))
        };
        let color_badge = if let Some(ref tag) = it.core_color_tag {
            let hex = xml_escape(it.core_color_hex.as_deref().unwrap_or("#64748b"));
            format!(
                "<span class=\"swatch\" style=\"background:{hex}\"></span>{}",
                xml_escape(tag)
            )
        } else {
            "-".to_string()
        };
        let sl_desc = if it.sleeves.is_empty() {
            "-".to_string()
        } else {
            it.sleeves
                .iter()
                .map(|s| format!("{} ({:.0}~{:.0}mm)", xml_escape(&s.label), s.start_mm, s.end_mm))
                .collect::<Vec<_>>()
                .join("<br/>")
        };
        let sig_txt = if it.signal_name.is_empty() { "-" } else { it.signal_name.as_str() };
        rows_html.push_str(&format!(
            "<tr data-hid=\"{}\"><td>{indent}<b>{}</b></td><td>{} → {}</td><td>{}</td><td>{}</td><td>{}</td><td>{color_badge}</td><td>{:.1}</td><td><b>{:.1}</b></td><td>{:.1}</td><td>{:.1}</td><td>{:.0}/{:.0}</td><td>{}</td><td>{:.1}g</td><td>{}</td><td>{}</td></tr>\n",
            xml_escape(&it.harness_id),
            xml_escape(&it.harness_id),
            xml_escape(&it.from_port),
            xml_escape(&it.to_port),
            xml_escape(sig_txt),
            xml_escape(&it.wire_spec_label),
            it.wire_count,
            it.bundle_od_mm,
            it.measured_len_mm,
            seg.cum_end_mm,
            it.cut_len_mm,
            it.strip_start_mm,
            it.strip_end_mm,
            xml_escape(&it.terminal_finish),
            it.est_weight_g,
            sl_desc,
            xml_escape(&it.status)
        ));
    }

    let mut cavity_html = String::new();
    if !cavities.is_empty() {
        cavity_html.push_str("<h2 style=\"font-size:15px;margin:16px 0 8px;\">커넥터 핀맵 (Cavity / Pinout Table)</h2><div style=\"display:grid;grid-template-columns:repeat(auto-fit,minmax(340px,1fr));gap:12px;\">");
        for tbl in cavities {
            cavity_html.push_str(&format!(
                "<div style=\"background:#fff;border:1px solid #cbd5e1;border-radius:8px;padding:10px;\"><div style=\"font-weight:bold;color:#0f172a;margin-bottom:6px;\">{} <span style=\"color:#0369a1;font-weight:normal;\">({})</span></div><table style=\"margin-top:0;font-size:11px;\"><thead><tr><th>Pin</th><th>와이어</th><th>심선색</th><th>규격</th><th>신호</th><th>연결 대상 / 비고</th></tr></thead><tbody>",
                xml_escape(&tbl.connector_name),
                xml_escape(&tbl.shell_or_type)
            ));
            for r in &tbl.rows {
                let row_style = if r.is_plug { " style=\"color:#64748b;background:#f8fafc;\"" } else { "" };
                cavity_html.push_str(&format!(
                    "<tr{row_style}><td><b>{}</b></td><td>{}</td><td><span class=\"swatch\" style=\"background:{}\"></span>{}</td><td>{}</td><td>{}</td><td>{}</td></tr>",
                    xml_escape(&r.pin),
                    xml_escape(&r.wire_id),
                    xml_escape(&r.color_hex),
                    xml_escape(&r.color_tag),
                    xml_escape(&r.spec),
                    xml_escape(&r.signal),
                    xml_escape(&r.dest)
                ));
            }
            cavity_html.push_str("</tbody></table></div>");
        }
        cavity_html.push_str("</div>");
    }

    format!(
        "<!DOCTYPE html>\n<html lang=\"ko\">\n<head>\n<meta charset=\"utf-8\"/>\n\
         <title>SolidCraft 와이어 하네스 전체 펼침 전개도</title>\n\
         <style>\n\
         * {{ box-sizing: border-box; }}\n\
         body {{ font-family: 'Malgun Gothic', Arial, sans-serif; margin: 0; background: #f8fafc; color: #0f172a; }}\n\
         header {{ background: #0f172a; color: #fff; padding: 12px 20px; display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 10px; }}\n\
         header h1 {{ font-size: 17px; margin: 0; }}\n\
         .toolbar {{ display: flex; flex-wrap: wrap; gap: 6px; }}\n\
         .toolbar button {{ background: #1e293b; color: #f8fafc; border: 1px solid #475569; border-radius: 6px; padding: 5px 10px; cursor: pointer; font-size: 12px; }}\n\
         .toolbar button:hover {{ background: #334155; }}\n\
         .main {{ padding: 14px 20px; }}\n\
         .stats {{ display: flex; flex-wrap: wrap; gap: 12px; margin-bottom: 12px; }}\n\
         .card {{ background: #fff; border: 1px solid #cbd5e1; border-radius: 8px; padding: 8px 14px; font-size: 13px; }}\n\
         .card b {{ color: #0369a1; font-size: 15px; }}\n\
         .viewer-wrap {{ position: relative; border: 1px solid #cbd5e1; border-radius: 8px; background: #fff; height: 56vh; min-height: 360px; overflow: hidden; cursor: grab; }}\n\
         .viewer-wrap:active {{ cursor: grabbing; }}\n\
         #svg-stage {{ width: 100%; height: 100%; transform-origin: 0 0; }}\n\
         #svg-stage svg {{ width: 100%; height: 100%; }}\n\
         #inspector {{ position: absolute; right: 12px; top: 12px; background: rgba(15,23,42,0.92); color: #f8fafc; padding: 10px 14px; border-radius: 8px; font-size: 12px; min-width: 230px; display: none; line-height: 1.55; }}\n\
         table {{ width: 100%; border-collapse: collapse; margin-top: 14px; font-size: 12px; background: #fff; }}\n\
         th, td {{ border: 1px solid #cbd5e1; padding: 6px 8px; text-align: left; }}\n\
         th {{ background: #e2e8f0; }}\n\
         tr.active-row {{ background: #fff7ed; }}\n\
         .swatch {{ display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 4px; vertical-align: middle; border: 1px solid #334155; }}\n\
         @media print {{ header .toolbar, #inspector {{ display: none !important; }} .viewer-wrap {{ height: auto; overflow: visible; border: none; }} }}\n\
         </style>\n</head>\n<body>\n\
         <header>\n\
           <h1>SolidCraft 와이어 하네스 전체 펼침 전개도 · 제조 절단표 (축척 {scale:.2}:1)</h1>\n\
           <div class=\"toolbar\">\n\
             <button onclick=\"zoomBy(1.25)\">확대 (+)</button>\n\
             <button onclick=\"zoomBy(0.8)\">축소 (-)</button>\n\
             <button onclick=\"resetView()\">화면 맞춤</button>\n\
             <button onclick=\"toggleLayer('dim-layer')\">치수선 토글</button>\n\
             <button onclick=\"toggleLayer('grid-layer')\">격자 토글</button>\n\
             <button onclick=\"window.print()\">인쇄 / PDF 저장</button>\n\
           </div>\n\
         </header>\n\
         <div class=\"main\">\n\
           <div class=\"stats\">\n\
             <div class=\"card\">총 구간 수: <b>{}개</b></div>\n\
             <div class=\"card\">총 실측 길이 합: <b>{sum_meas:.1} mm</b></div>\n\
             <div class=\"card\">총 절단 길이 합: <b>{sum_cut:.1} mm</b></div>\n\
             <div class=\"card\">예상 총 중량: <b>{sum_wt:.1} g</b></div>\n\
             <div class=\"card\">조작: <b>마우스 휠 확대/축소 · 드래그 이동 · 케이블 클릭 상세보기</b></div>\n\
           </div>\n\
           <div class=\"viewer-wrap\" id=\"viewer\">\n\
             <div id=\"svg-stage\">\n{svg}\n</div>\n\
             <div id=\"inspector\"></div>\n\
           </div>\n\
           {cavity_html}\n\
           <table>\n<thead><tr><th>하네스 트리 ID</th><th>From → To</th><th>신호</th><th>규격</th><th>심수</th><th>심선색</th><th>OD(mm)</th><th>실측(mm)</th><th>누적(mm)</th><th>절단(mm)</th><th>탈피 S/E</th><th>양단 단자/커넥터</th><th>중량</th><th>보호피복</th><th>DRC</th></tr></thead>\n\
           <tbody>\n{rows_html}</tbody>\n</table>\n\
         </div>\n\
         <script>\n\
         let z = 1, tx = 0, ty = 0, drag = false, sx = 0, sy = 0;\n\
         const stage = document.getElementById('svg-stage');\n\
         const viewer = document.getElementById('viewer');\n\
         const insp = document.getElementById('inspector');\n\
         function applyT() {{ stage.style.transform = `translate(${{tx}}px, ${{ty}}px) scale(${{z}})`; }}\n\
         function zoomBy(f) {{ z = Math.min(12, Math.max(0.25, z * f)); applyT(); }}\n\
         function resetView() {{ z = 1; tx = 0; ty = 0; applyT(); }}\n\
         function toggleLayer(id) {{ const el = document.getElementById(id); if (el) el.style.display = el.style.display === 'none' ? '' : 'none'; }}\n\
         viewer.addEventListener('wheel', e => {{ e.preventDefault(); zoomBy(e.deltaY < 0 ? 1.15 : 0.87); }}, {{ passive: false }});\n\
         viewer.addEventListener('mousedown', e => {{ drag = true; sx = e.clientX - tx; sy = e.clientY - ty; }});\n\
         window.addEventListener('mouseup', () => {{ drag = false; }});\n\
         window.addEventListener('mousemove', e => {{ if (!drag) return; tx = e.clientX - sx; ty = e.clientY - sy; applyT(); }});\n\
         function escH(s) {{ return String(s ?? '').replace(/[&<>\"']/g, c => ({{'&':'&amp;','<':'&lt;','>':'&gt;','\"':'&quot;',\"'\":'&#39;'}}[c])); }}\n\
         function selectHid(hid) {{\n\
           document.querySelectorAll('.seg-group').forEach(g => g.classList.toggle('active', g.dataset.hid === hid));\n\
           document.querySelectorAll('tbody tr').forEach(r => r.classList.toggle('active-row', r.dataset.hid === hid));\n\
           const g = Array.from(document.querySelectorAll('.seg-group')).find(el => el.dataset.hid === hid);\n\
           if (!g) return;\n\
           insp.style.display = 'block';\n\
           insp.innerHTML = `<b>${{escH(g.dataset.hid)}}</b> (${{escH(g.dataset.spec)}})<br/>From→To: ${{escH(g.dataset.from)}} → ${{escH(g.dataset.to)}}<br/>실측: <b>${{escH(g.dataset.len)}} mm</b> / 누적: ${{escH(g.dataset.cum)}} mm<br/>절단: <b>${{escH(g.dataset.cut)}} mm</b> (탈피 ${{escH(g.dataset.strip)}})<br/>외경: Ø${{escH(g.dataset.od)}} mm · 중량: ${{escH(g.dataset.weight)}}g<br/>단자: ${{escH(g.dataset.term)}}`;\n\
         }}\n\
         document.querySelectorAll('.seg-group').forEach(g => g.addEventListener('click', e => {{ e.stopPropagation(); selectHid(g.dataset.hid); }}));\n\
         document.querySelectorAll('tbody tr').forEach(r => r.addEventListener('click', () => selectHid(r.dataset.hid)));\n\
         </script>\n</body>\n</html>\n",
        segs.len()
    )
}

/// 전개된 평면 중심선 `pts3` 위에 저장된 보호피복(열수축/편조/주름관/절연테이프/마커/스파이럴랩/그로밋/타이/스팟테이프)을
/// 실제 3D 형상(`full`) 또는 기본 형상(`light`)으로 반영합니다.
#[allow(clippy::too_many_arguments)]
fn build_unfolded_sleeves_on_curve(
    raw_rec: &Value,
    pts3: &[[f64; 3]],
    route_kind: &str,
    bundle_od: f64,
    scale: f64,
    detail_full: bool,
    run_id: u64,
    hid: &str,
    calls_used: &mut usize,
    max_calls: usize,
) -> (Vec<String>, Vec<u64>, Vec<Value>) {
    let mut out_bodies = Vec::new();
    let mut out_feats = Vec::new();
    let mut out_sks = Vec::new();
    let Some(sleeves) = raw_rec.get("sleeves").and_then(|v| v.as_array()) else {
        return (out_bodies, out_feats, out_sks);
    };
    if sleeves.is_empty() || pts3.len() < 2 {
        return (out_bodies, out_feats, out_sks);
    }

    let (samples, cum_s) = sample_centerline_for_kind(pts3, route_kind);
    let frames = compute_bishop_frames(&samples);
    let total_len = cum_s.last().copied().unwrap_or(0.0);
    if total_len < 3.0 || samples.len() < 2 {
        return (out_bodies, out_feats, out_sks);
    }

    for (si, sl) in sleeves.iter().enumerate() {
        if *calls_used + 6 > max_calls {
            break;
        }
        let kind = sl.get("kind").and_then(|v| v.as_str()).unwrap_or("heat_shrink");
        if kind.starts_with("shared_") {
            continue;
        }
        let (tag, default_hex, _lbl) = sleeve_style(kind);
        let saved_color = sl.get("color").and_then(|v| v.as_str()).unwrap_or("auto");
        let color_hex = resolve_swatch_color_hex(saved_color).unwrap_or(default_hex);
        let lo_pct = sl.get("start_pct").and_then(|v| v.as_f64()).unwrap_or(10.0).clamp(0.0, 99.0);
        let hi_pct = sl.get("end_pct").and_then(|v| v.as_f64()).unwrap_or(90.0).clamp(lo_pct + 1.0, 100.0);
        let s0 = total_len * (lo_pct / 100.0);
        let s1 = total_len * (hi_pct / 100.0);
        if s1 - s0 < 1.5 {
            continue;
        }

        let (p0, _, _, _) = eval_curve_frame(&samples, &cum_s, &frames, s0);
        let (p1, _, _, _) = eval_curve_frame(&samples, &cum_s, &frames, s1);
        let span_pts: Vec<[f64; 3]> = if pts3.len() == 2 {
            vec![p0, p1]
        } else {
            let mut sub = vec![p0];
            for k in 1..6 {
                let s = s0 + (s1 - s0) * (k as f64 / 6.0);
                let (pt, _, _, _) = eval_curve_frame(&samples, &cum_s, &frames, s);
                sub.push(pt);
            }
            sub.push(p1);
            sub
        };
        let (span_samples, span_cum_s) = sample_centerline_for_kind(&span_pts, "auto_spline_3d");
        let span_frames = compute_bishop_frames(&span_samples);
        let span_total = span_cum_s.last().copied().unwrap_or(0.0);
        let base_label = format!("Flat3D_R{run_id}_{hid}_{tag}_S{}", si + 1);

        let wall = sl
            .get("wall_thickness_mm")
            .or_else(|| sl.get("wall_mm"))
            .and_then(|v| v.as_f64())
            .unwrap_or_else(|| recommended_sleeve_wall_mm(kind))
            .clamp(0.1, 10.0)
            * scale;
        let tie_layout_mode = sl.get("tie_layout_mode").and_then(|v| v.as_str()).unwrap_or("pitch");
        let saved_pitch_mm = sl.get("add_ties_pitch_mm").and_then(|v| v.as_f64()).unwrap_or(0.0) * scale;
        let saved_tie_count = sl.get("tie_count").and_then(|v| v.as_u64()).unwrap_or(0) as u32;
        let saved_tie_w = sl.get("tie_width_mm").and_then(|v| v.as_f64()).unwrap_or(0.0) * scale;
        let saved_tie_t = sl.get("tie_thickness_mm").and_then(|v| v.as_f64()).unwrap_or(0.0) * scale;
        let saved_add_head = sl.get("add_tie_head").and_then(|v| v.as_bool()).unwrap_or(true);
        let saved_head_ang = sl.get("tie_head_angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let saved_inc_ties = sl
            .get("include_ties_on_sleeve")
            .and_then(|v| v.as_bool())
            .unwrap_or_else(|| {
                is_pipe_sleeve_kind(kind)
                    && (saved_pitch_mm >= 5.0 || (tie_layout_mode == "count" && saved_tie_count > 0))
            });

        if kind == "spiral_wrap" {
            let sp_pitch = sl
                .get("pitch_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or_else(|| (bundle_od * 1.15).clamp(8.0, 22.0))
                * scale;
            if let Ok((sb, sf, ssk)) = crate::route_edit_mod::build_helical_spiral_wrap_body(
                &span_pts,
                bundle_od,
                sp_pitch,
                color_hex,
                &base_label,
                &format!("{base_label}_Sk"),
            ) {
                *calls_used += 5;
                out_bodies.push(sb);
                for f in sf { push_unique_u64(&mut out_feats, f); }
                for s in ssk { push_unique_val(&mut out_sks, &s); }
                if detail_full && *calls_used + 10 <= max_calls {
                    let (rbs, rfs, rsks) = build_spiral_end_rings(&span_pts, bundle_od, color_hex, &base_label);
                    *calls_used += 10;
                    out_bodies.extend(rbs);
                    for f in rfs { push_unique_u64(&mut out_feats, f); }
                    for s in rsks { push_unique_val(&mut out_sks, &s); }
                }
            }
            continue;
        }

        if kind == "panel_grommet" {
            if detail_full && *calls_used + 22 <= max_calls {
                let (gbs, gfs, gsks) = build_panel_grommet_group(
                    &span_samples, &span_cum_s, &span_frames, span_total, bundle_od, wall, color_hex, &base_label,
                );
                *calls_used += gbs.len() * 4 + 1;
                out_bodies.extend(gbs);
                for f in gfs { push_unique_u64(&mut out_feats, f); }
                for s in gsks { push_unique_val(&mut out_sks, &s); }
            } else if span_samples.len() >= 2 && *calls_used + 5 <= max_calls {
                let (origin, _t, u, v) = eval_curve_frame(&span_samples, &span_cum_s, &span_frames, span_total * 0.5);
                if let Ok((cb, cf, cs)) = attach_collar_on_frame_tracked(origin, u, v, bundle_od, 10.0 * scale, wall.max(2.6 * scale), &base_label) {
                    let _ = run_cmd("appearance.assign", json!({ "bodies": [&cb], "color": color_hex }));
                    *calls_used += 5;
                    out_bodies.push(cb);
                    for f in cf { push_unique_u64(&mut out_feats, f); }
                    for s in cs { push_unique_val(&mut out_sks, &s); }
                }
            }
            continue;
        }

        if matches!(kind, "spot_tape_pitch" | "ties_only") {
            let is_tape = kind == "spot_tape_pitch";
            let (band_w, band_th) = resolve_tie_dims(kind, saved_tie_w, saved_tie_t);
            let fracs = resolve_tie_fracs(
                (s1 - s0).max(0.0),
                tie_layout_mode,
                saved_pitch_mm,
                saved_tie_count,
                Some(80.0 * scale),
            );
            for (bi, frac) in fracs.iter().copied().enumerate() {
                let est = if !detail_full { 5 } else if is_tape { 9 } else if saved_add_head { 13 } else { 5 };
                if *calls_used + est > max_calls || span_samples.len() < 2 {
                    break;
                }
                let (origin, _t, u, v) = eval_curve_frame(&span_samples, &span_cum_s, &span_frames, span_total * frac);
                let gpct = lo_pct + (hi_pct - lo_pct) * frac;
                let eff_od = resolve_effective_od_at_pct(sleeves, bundle_od, gpct, Some(si));
                let b_nm = format!("{base_label}_{}", bi + 1);
                if is_tape && detail_full {
                    let (tbs, tfs, tsks) = build_spot_tape_band_group(origin, u, v, eff_od, band_w, band_th, color_hex, &b_nm);
                    *calls_used += est;
                    out_bodies.extend(tbs);
                    for f in tfs { push_unique_u64(&mut out_feats, f); }
                    for s in tsks { push_unique_val(&mut out_sks, &s); }
                } else if !is_tape {
                    if let Ok((tbs, tfs, tsks)) = attach_cable_tie_on_frame_tracked(
                        origin, u, v, eff_od, band_w, band_th, detail_full && saved_add_head, saved_head_ang, color_hex, &b_nm,
                    ) {
                        *calls_used += est;
                        out_bodies.extend(tbs);
                        for f in tfs { push_unique_u64(&mut out_feats, f); }
                        for s in tsks { push_unique_val(&mut out_sks, &s); }
                    }
                } else if let Ok((cb, cf, cs)) = attach_collar_on_frame_tracked(origin, u, v, eff_od, band_w, band_th, &b_nm) {
                    let _ = run_cmd("appearance.assign", json!({ "bodies": [&cb], "color": color_hex }));
                    *calls_used += 5;
                    out_bodies.push(cb);
                    for f in cf { push_unique_u64(&mut out_feats, f); }
                    for s in cs { push_unique_val(&mut out_sks, &s); }
                }
            }
            continue;
        }

        // 파이프형 피복 (heat_shrink / braided_mesh / corrugated_loom / tape_wrap / marker_*)
        let mut eff_wall = wall;
        let mut sleeve_od = bundle_od + 2.0 * eff_wall;
        let mut pipe_od = sleeve_od;
        let mut corr_pitch_eff = 0.0_f64;
        if kind == "corrugated_loom" {
            let cs = sl.get("corrugated_spec").and_then(|v| v.as_str()).unwrap_or("auto");
            let cod = sl.get("corrugated_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0) * scale;
            let cp = sl.get("corrugated_pitch_mm").and_then(|v| v.as_f64()).unwrap_or(0.0) * scale;
            let (_cl, _cid, cod_eff, valley_od, cwall, cp_eff, _cw) =
                resolve_corrugated_dims(cs, cod, cp, bundle_od, eff_wall);
            sleeve_od = cod_eff;
            pipe_od = valley_od;
            eff_wall = cwall;
            corr_pitch_eff = cp_eff;
        }

        let sk_name = format!("{base_label}_Sk");
        let Ok(sk_res) = run_cmd("sketch.create3d", json!({ "name": sk_name })) else { continue };
        *calls_used += 1;
        let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let pts_json: Vec<Value> = span_pts.iter().map(|pt| json!([pt[0], pt[1], pt[2]])).collect();
        let draw_r = if span_pts.len() == 2 {
            run_cmd("sketch.line3d", json!({ "points": pts_json }))
        } else {
            run_cmd("sketch.spline3d", json!({ "points": pts_json }))
        };
        *calls_used += 1;
        let fin_r = run_cmd("sketch.finish", json!({}));
        *calls_used += 1;
        if sk_ref.is_string() {
            if let Ok(ref fin) = fin_r {
                if let Some(id) = extract_scalar_sketch_ref(fin).filter(|v| v.is_number()) {
                    sk_ref = id;
                }
            }
        }
        let (Ok(crv), Ok(_fin)) = (draw_r, fin_r) else {
            discard_orphan_sketch(&sk_ref);
            continue;
        };
        let curves = extract_created_curves_3d(&crv);
        if curves.is_empty() {
            discard_orphan_sketch(&sk_ref);
            continue;
        }
        let Ok(pr) = run_cmd(
            "solid.pipe",
            json!({
                "path_sketch": sk_ref,
                "path": curves,
                "diameter": mm_expr(pipe_od),
                "wall": mm_expr(eff_wall),
                "operation": "new",
                "name": format!("{base_label} Pipe"),
                "body_name": base_label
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
                    "name": format!("{base_label} Pipe"),
                    "body_name": base_label
                }),
            )
        }) else {
            discard_orphan_sketch(&sk_ref);
            continue;
        };
        *calls_used += 1;
        let sb = pr
            .get("created_bodies")
            .and_then(|v| v.as_array())
            .and_then(|a| a.first())
            .and_then(|v| v.as_str())
            .unwrap_or(&base_label)
            .to_string();
        let _ = run_cmd("appearance.assign", json!({ "bodies": [&sb], "color": color_hex }));
        *calls_used += 1;
        if let Some(sid) = sk_ref.as_u64() { push_unique_u64(&mut out_feats, sid); }
        if let Some(fid) = pr.get("feature").and_then(|v| v.as_u64()) { push_unique_u64(&mut out_feats, fid); }
        push_unique_val(&mut out_sks, &sk_ref);
        out_bodies.push(sb.clone());

        if detail_full {
            let rem = max_calls.saturating_sub(*calls_used);
            let need = match kind {
                "corrugated_loom" => 16,
                "braided_mesh" => 22,
                _ => 10,
            };
            if rem >= need {
                // 주름관은 남은 예산에 맞춰 리브 피치를 자동 완화해 host_calls 256 초과를 원천 차단
                let safe_corr_pitch = if kind == "corrugated_loom" {
                    let max_ribs_budget = ((rem.saturating_sub(8)) / 4).clamp(1, 18) as f64;
                    corr_pitch_eff.max(span_total / max_ribs_budget)
                } else {
                    corr_pitch_eff
                };
                let (sbs, sfs, ssks, _rc) = build_sleeve_signature_details(
                    kind,
                    &span_pts,
                    &span_samples,
                    &span_cum_s,
                    &span_frames,
                    span_total,
                    pipe_od,
                    sleeve_od,
                    safe_corr_pitch,
                    color_hex,
                    &sb,
                );
                *calls_used += sbs.len() * 4 + 1;
                out_bodies.extend(sbs);
                for f in sfs { push_unique_u64(&mut out_feats, f); }
                for s in ssks { push_unique_val(&mut out_sks, &s); }
            }
            if saved_inc_ties && span_samples.len() >= 2 {
                let fracs = resolve_tie_fracs(
                    (s1 - s0).max(0.0),
                    tie_layout_mode,
                    saved_pitch_mm,
                    saved_tie_count,
                    None,
                );
                let (tw, tt) = resolve_tie_dims("ties_only", saved_tie_w, saved_tie_t);
                let est = if saved_add_head { 13 } else { 5 };
                for (bi, frac) in fracs.iter().copied().enumerate() {
                    if *calls_used + est > max_calls {
                        break;
                    }
                    let (origin, _t, u, v) = eval_curve_frame(&span_samples, &span_cum_s, &span_frames, span_total * frac);
                    if let Ok((tbs, tfs, tsks)) = attach_cable_tie_on_frame_tracked(
                        origin, u, v, sleeve_od, tw, tt, saved_add_head, saved_head_ang, "#1a1c1e",
                        &format!("{sb}_Tie{}", bi + 1),
                    ) {
                        *calls_used += est;
                        out_bodies.extend(tbs);
                        for f in tfs { push_unique_u64(&mut out_feats, f); }
                        for s in tsks { push_unique_val(&mut out_sks, &s); }
                    }
                }
            }
        }
    }
    (out_bodies, out_feats, out_sks)
}

/// 3D 평면 펼침 솔리드 생성: 바닥 XY 평면(`Z = z_height`, `Y += offset_y`)에
/// 선택/전체 하네스를 실제 3D 형상(외피·탈피 심선·실제 링/핀/페룰/VG95234 단자·보호피복·타이·부트)으로 전개합니다.
/// - `detail_full == true`: 풀 3D (탈피·단자·보호피복 디테일·타이·전환부트), `false`: 경량 3D
#[allow(clippy::too_many_arguments)]
fn build_3d_flat_unfolded_solids(
    segs: &[LaidSegment],
    scale: f64,
    offset_y: f64,
    z_height: f64,
    run_id: u64,
    detail_full: bool,
    in_preview: bool,
    max_calls: usize,
    use_group: bool,
) -> (Vec<String>, Vec<Value>, Vec<u64>, Option<u64>, usize) {
    let mut created_bodies: Vec<String> = Vec::new();
    let mut created_sketches: Vec<Value> = Vec::new();
    let mut created_features: Vec<u64> = Vec::new();
    let mut calls_used = 0usize;
    let mut skipped_count = 0usize;

    let to_3d = |p: [f64; 2]| -> [f64; 3] { [p[0], p[1] + offset_y, z_height] };

    for (idx, seg) in segs.iter().enumerate() {
        if calls_used + 8 > max_calls {
            skipped_count = segs.len() - idx;
            break;
        }
        if seg.polyline.len() < 2 {
            continue;
        }
        let it = &seg.node;
        let pts3: Vec<[f64; 3]> = seg.polyline.iter().map(|&p| to_3d(p)).collect();
        let raw = &it.raw_record;
        let has_real_record = raw.is_object();
        let od = (it.bundle_od_mm * scale).clamp(1.0, 60.0);
        let route_kind = if pts3.len() == 2 { "auto_spline_3d" } else { "polyline_fillet" };
        let has_end_child = it.children.iter().any(|c| c.attach_mode == "end_continue");

        // 1) 실제 레코드 기반 풀 3D 전개 (외피 + 탈피 심선 + 실제 단자/VG95234 + 보호피복)
        let mut built_real = false;
        if has_real_record && calls_used + 16 <= max_calls {
            let mut cable_pts = pts3.clone();
            let mut vg_s_built = false;
            let mut vg_e_built = false;

            // 시작/끝 VG95234 실제 바요넷 커넥터 외형 생성 (포트 저장 부작용 없음!)
            if seg.depth == 0
                && (it.vg_start_shell.is_some() || is_vg95234_finish(&it.start_finish))
                && it.measured_len_mm * scale > 65.0
                && calls_used + 28 <= max_calls
            {
                let d_s = vec_norm(vec_sub(pts3[1], pts3[0])).unwrap_or([1.0, 0.0, 0.0]);
                let shell = it.vg_start_shell.as_deref().unwrap_or("auto");
                if let Ok(vg) = build_vg95234_visual_only(
                    &format!("Flat_{run_id}_{}_S", it.harness_id),
                    pts3[0],
                    d_s,
                    false,
                    shell,
                    od,
                    it.wire_count,
                    0,
                ) {
                    calls_used += vg.all_bodies.len() * 4 + 2;
                    for b in vg.all_bodies { created_bodies.push(b); }
                    for f in vg.owned_features { push_unique_u64(&mut created_features, f); }
                    for s in vg.owned_sketches { push_unique_val(&mut created_sketches, &s); }
                    cable_pts[0] = vg.port_pt;
                    vg_s_built = true;
                }
            }
            if !has_end_child
                && (it.vg_end_shell.is_some() || is_vg95234_finish(&it.end_finish))
                && it.measured_len_mm * scale > 65.0
                && calls_used + 28 <= max_calls
            {
                let n = pts3.len();
                let d_e = vec_norm(vec_sub(pts3[n - 2], pts3[n - 1])).unwrap_or([-1.0, 0.0, 0.0]);
                let shell = it.vg_end_shell.as_deref().unwrap_or("auto");
                if let Ok(vg) = build_vg95234_visual_only(
                    &format!("Flat_{run_id}_{}_E", it.harness_id),
                    pts3[n - 1],
                    d_e,
                    false,
                    shell,
                    od,
                    it.wire_count,
                    0,
                ) {
                    calls_used += vg.all_bodies.len() * 4 + 2;
                    for b in vg.all_bodies { created_bodies.push(b); }
                    for f in vg.owned_features { push_unique_u64(&mut created_features, f); }
                    for s in vg.owned_sketches { push_unique_val(&mut created_sketches, &s); }
                    cable_pts[n - 1] = vg.port_pt;
                    vg_e_built = true;
                }
            }

            let wire_spec = raw.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("custom");
            let single_core_od = (raw
                .get("single_core_od_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(it.bundle_od_mm)
                * scale)
                .clamp(0.5, od);
            let strip_jacket = raw.get("strip_jacket").and_then(|v| v.as_bool()).unwrap_or(false);
            let auto_strip = raw.get("auto_strip_length").and_then(|v| v.as_bool()).unwrap_or(false);
            let harness_style = raw.get("harness_style").and_then(|v| v.as_str()).unwrap_or("solid");
            let tube_wall = raw.get("tube_wall_mm").and_then(|v| v.as_f64()).unwrap_or(1.0) * scale;
            let spread = raw.get("strip_spread_mm").and_then(|v| v.as_f64()).unwrap_or(1.5) * scale;
            let assign_colors = raw.get("assign_colors").and_then(|v| v.as_bool()).unwrap_or(true);
            let add_markers = raw.get("add_marker_sleeves").and_then(|v| v.as_bool()).unwrap_or(false);
            let bolt_size = raw.get("ring_bolt_size").and_then(|v| v.as_str()).unwrap_or("auto");
            let term_len = raw.get("terminal_length_mm").and_then(|v| v.as_f64()).unwrap_or(8.0) * scale;
            let multi_core_mode = raw.get("multi_core_end_mode").and_then(|v| v.as_str()).unwrap_or("per_core");
            let area_sq = estimate_area_sq(wire_spec, single_core_od);

            let start_f_eff = if vg_s_built || seg.depth > 0 { "none" } else { it.start_finish.as_str() };
            let end_f_eff = if vg_e_built || has_end_child { "none" } else { it.end_finish.as_str() };
            let (eff_ss, eff_se) = resolve_eff_strip_lens(
                strip_jacket,
                auto_strip,
                it.strip_start_mm * scale,
                it.strip_end_mm * scale,
                area_sq,
                single_core_od,
                start_f_eff,
                end_f_eff,
                bolt_size,
            );
            let s_face = if matches!(start_f_eff, "ring_terminal" | "fork_terminal") {
                Some([0.0, 0.0, 1.0])
            } else {
                None
            };
            let e_face = if matches!(end_f_eff, "ring_terminal" | "fork_terminal") {
                Some([0.0, 0.0, 1.0])
            } else {
                None
            };
            let term_opts = TerminalOptions {
                start_finish: start_f_eff,
                end_finish: end_f_eff,
                length_mm: term_len,
                area_sq,
                bolt_size,
                orient: "auto",
                anchor: "bolt_center",
                start_face_normal: s_face,
                end_face_normal: e_face,
                start_exit_dir: None,
                end_exit_dir: None,
                multi_core_mode,
                start_core_finishes: &[],
                end_core_finishes: &[],
                start_core_targets: &[],
                end_core_targets: &[],
                straight_margin_mm: Some(2.0 * scale),
            };
            let req_tag = format!("Flat_{}", it.harness_id);
            let req_body = format!("Flat3D_R{run_id}_{}", it.harness_id);
            let _core_color_guard = crate::strip_engine::CoreColorGuard::enter(raw.get("core_assignments"));
            let build_res = if strip_jacket && (eff_ss > 0.2 || eff_se > 0.2 || it.wire_count > 1) {
                build_stripped_from_points_kind(
                    &cable_pts,
                    route_kind,
                    false,
                    (od * 2.5).max(4.0),
                    false,
                    run_id,
                    &req_tag,
                    od,
                    single_core_od,
                    it.wire_count,
                    harness_style,
                    tube_wall,
                    if seg.depth > 0 { 0.0 } else { eff_ss },
                    if has_end_child { 0.0 } else { eff_se },
                    spread,
                    assign_colors,
                    term_opts,
                    add_markers && detail_full,
                    false,
                    "ends",
                    8.0,
                    2.5,
                )
            } else {
                let attach_t = (start_f_eff != "none") || (end_f_eff != "none");
                build_nonstripped_cable_with_terminals_kind(
                    None,
                    &cable_pts,
                    route_kind,
                    pts3.len() >= 3,
                    false,
                    (od * 2.5).max(4.0),
                    false,
                    &req_body,
                    run_id,
                    &req_tag,
                    od,
                    single_core_od,
                    harness_style,
                    tube_wall,
                    false,
                    "ends",
                    8.0,
                    2.5,
                    it.wire_count > 1,
                    assign_colors,
                    attach_t,
                    term_opts,
                )
            };

            if let Ok(built) = build_res {
                calls_used += (built.all_bodies.len() * 4 + 4).max(6);
                if it.wire_count <= 1 {
                    if let Some(ref hex) = it.core_color_hex {
                        if let Some(ref jb) = built.jacket_body {
                            let _ = run_cmd("appearance.assign", json!({ "bodies": [jb], "color": hex }));
                            calls_used += 1;
                        }
                    }
                }
                for b in built.all_bodies { created_bodies.push(b); }
                for f in built.owned_features { push_unique_u64(&mut created_features, f); }
                for s in built.owned_sketches { push_unique_val(&mut created_sketches, &s); }
                built_real = true;

                // 저장된 보호피복/슬리브/주름관/편조/타이/스파이럴랩 전개 반영
                let (sl_bs, sl_fs, sl_sks) = build_unfolded_sleeves_on_curve(
                    raw,
                    &cable_pts,
                    route_kind,
                    od,
                    scale,
                    detail_full,
                    run_id,
                    &it.harness_id,
                    &mut calls_used,
                    max_calls,
                );
                created_bodies.extend(sl_bs);
                for f in sl_fs { push_unique_u64(&mut created_features, f); }
                for s in sl_sks { push_unique_val(&mut created_sketches, &s); }
            }
        }

        // 2) 폴백: 레거시 요약 노드이거나 풀 3D 빌드가 실패/예산 부족한 경우 기본 3D 파이프 전개
        if !built_real {
            let pts_json: Vec<Value> = pts3.iter().map(|q| json!([q[0], q[1], q[2]])).collect();
            let sk_name = format!("Flat3D_R{run_id}_{}", it.harness_id);
            let Ok(sk_res) = run_cmd("sketch.create3d", json!({ "name": sk_name })) else { continue };
            calls_used += 1;
            let mut sk_ref = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
            let draw_res = run_cmd("sketch.line3d", json!({ "points": pts_json }));
            calls_used += 1;
            let fin_res = run_cmd("sketch.finish", json!({}));
            calls_used += 1;
            if sk_ref.is_string() {
                if let Ok(ref fin) = fin_res {
                    if let Some(id) = extract_scalar_sketch_ref(fin).filter(|v| v.is_number()) {
                        sk_ref = id;
                    }
                }
            }
            let (Ok(crv), Ok(_fin)) = (draw_res, fin_res) else {
                discard_orphan_sketch(&sk_ref);
                continue;
            };
            let curves = extract_created_curves_3d(&crv);
            if curves.is_empty() {
                discard_orphan_sketch(&sk_ref);
                continue;
            }
            let req_body = format!("Flat3D_R{run_id}_{}", it.harness_id);
            if let Ok(pr) = run_cmd(
                "solid.pipe",
                json!({
                    "path_sketch": sk_ref,
                    "path": curves,
                    "diameter": mm_expr(od),
                    "operation": "new",
                    "name": format!("{req_body} Pipe"),
                    "body_name": req_body
                }),
            ) {
                calls_used += 1;
                if let Some(sid) = sk_ref.as_u64() {
                    push_unique_u64(&mut created_features, sid);
                }
                push_unique_val(&mut created_sketches, &sk_ref);
                if let Some(fid) = pr.get("feature").and_then(|v| v.as_u64()) {
                    push_unique_u64(&mut created_features, fid);
                }
                let actual = pr
                    .get("created_bodies")
                    .and_then(|v| v.as_array())
                    .and_then(|a| a.first())
                    .and_then(|v| v.as_str())
                    .unwrap_or(&req_body)
                    .to_string();
                let col = if it.wire_count <= 1 {
                    it.core_color_hex.as_deref().unwrap_or("#d93025")
                } else {
                    "#2b3038"
                };
                let _ = run_cmd("appearance.assign", json!({ "bodies": [&actual], "color": col }));
                calls_used += 1;
                created_bodies.push(actual);
            } else {
                discard_orphan_sketch(&sk_ref);
            }
        }

        // 3) 분기 전환 부트: 구체(sphere) 대신 실제 접선 방향 부트 칼라 생성
        if calls_used + 5 <= max_calls && it.has_boot {
            if let Some(jp) = seg.junction_pt {
                let (samples, cum_s) = sample_centerline_for_kind(&pts3, route_kind);
                let frames = compute_bishop_frames(&samples);
                if samples.len() >= 2 && cum_s.last().copied().unwrap_or(0.0) > 1.0 {
                    let (_o, _t, u, v) = eval_curve_frame(&samples, &cum_s, &frames, 1.5 * scale);
                    let q = to_3d(jp);
                    let bname = format!("Flat3D_R{run_id}_{}_Boot", it.harness_id);
                    if let Ok((bb, bf, bs)) = attach_collar_on_frame_tracked(
                        q, u, v, od, (od * 1.4).clamp(6.0, 18.0), (od * 0.35).clamp(1.2, 4.0), &bname,
                    ) {
                        let _ = run_cmd("appearance.assign", json!({ "bodies": [&bb], "color": "#1a1d21" }));
                        calls_used += 5;
                        created_bodies.push(bb);
                        for f in bf { push_unique_u64(&mut created_features, f); }
                        for s in bs { push_unique_val(&mut created_sketches, &s); }
                    }
                }
            }
        }
    }

    if !created_sketches.is_empty() {
        hide_sketches_in_browser(&created_sketches);
    }
    let flat_group = if use_group && !created_bodies.is_empty() {
        group_harness_bodies(&format!("Formboard_3D_Flat_R{run_id}"), &created_bodies, in_preview)
    } else {
        None
    };
    (created_bodies, created_sketches, created_features, flat_group, skipped_count)
}

fn delete_temp_unfolded_items(del_feats: &[u64], del_bodies: &[String]) {
    if !del_feats.is_empty() {
        let mut sorted = del_feats.to_vec();
        sorted.sort_unstable();
        sorted.reverse();
        if let Err(e) = run_cmd("timeline.delete", json!({ "features": sorted })) {
            log_msg(
                Level::Warn,
                &format!("[Harness-Formboard] 임시 전개 피처 삭제 경고({}개): {e:?}", sorted.len()),
            );
        }
    }
    if !del_bodies.is_empty() {
        let live_set: Option<HashSet<String>> =
            run_cmd("document.inspect", json!({ "bodies": "names" }))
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
        let survivors: Vec<String> = match live_set {
            Some(ref live) => del_bodies
                .iter()
                .filter(|b| live.contains(b.as_str()))
                .cloned()
                .collect(),
            None if del_feats.is_empty() => del_bodies.to_vec(),
            None => Vec::new(),
        };
        if !survivors.is_empty() {
            if let Err(e) = run_cmd("solid.remove", json!({ "bodies": survivors })) {
                log_msg(
                    Level::Warn,
                    &format!("[Harness-Formboard] 임시 전개 바디 삭제 경고({}개): {e:?}", survivors.len()),
                );
            }
        }
    }
}

pub(crate) fn execute_formboard(params: &str) -> Result<String, PluginError> {
    let p: FormboardParams = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;

    let in_preview = is_preview_mode();
    if p.action == "delete" {
        let (fdel, bdel, had) = cleanup_existing_formboard(in_preview);
        if !had {
            return Err(invalid_input("action", "삭제할 전개도 스케치나 3D 펼침 바디가 없습니다."));
        }
        let ext_note = "이전에 저장된 외부 2D 파일(harness_unfolded.svg/html/dxf)은 전개도를 다시 생성하면 최신 피복·타이 상태로 갱신됩니다.";
        log_msg(
            Level::Info,
            &format!("[Harness-Formboard] 전개도 완전 삭제 완료 ({fdel}피처/스케치, {}바디 정리) | {ext_note}", bdel.len()),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "delete_formboard",
            "deleted_features_count": fdel,
            "removed_bodies": bdel,
            "note": ext_note
        })
        .to_string());
    }

    let map = load_harness_records();
    let filter_id = if !p.include_all {
        resolve_harness_selection(&p.target_harness, &p.harness_id, &map)
            .map(|(hid, _)| hid)
            .or_else(|| {
                let t = p.harness_id.trim();
                if t.is_empty() { None } else { Some(t.to_string()) }
            })
    } else {
        None
    };

    let trees = collect_formboard_trees_ex(&map, filter_id.as_deref(), p.include_children);
    if trees.is_empty() {
        return Err(invalid_input(
            "harness_id",
            if p.include_all {
                "펼침 전개도로 생성할 저장된 하네스가 없습니다. 먼저 하네스를 생성해 주세요."
            } else {
                "전개할 케이블을 뷰포트에서 클릭하거나 하네스 ID를 선택해 주세요."
            },
        ));
    }

    let mut replaced_old = false;
    if p.replace_existing && !in_preview {
        let (_, _, had) = cleanup_existing_formboard(in_preview);
        replaced_old = had;
    }

    let (want_2d, want_3d) = match p.unfold_mode.as_str() {
        "2d_only" => (true, false),
        "3d_only" => (false, true),
        "both" => (true, true),
        _ => (p.create_cad_sketch, p.create_3d_flat),
    };

    let scale = p.scale_factor.clamp(0.1, 2.0);
    let (segs, width_mm, height_mm) = layout_all_trees(&trees, scale);
    let run_id = next_harness_run_id();
    let mut sketch_ref: Option<Value> = None;
    let mut sketch_calls_used = 0usize;

    // 1) SolidCraft 네이티브 2D CAD 펼침 스케치 (다단계 트리 전체 반영)
    if want_2d {
        let sk_name = format!("Formboard_2D_R{run_id}");
        let create_args = if p.z_offset_mm.abs() > 1e-6 {
            json!({
                "plane": {
                    "origin": [0.0, 0.0, p.z_offset_mm],
                    "x_dir": [1.0, 0.0, 0.0],
                    "y_dir": [0.0, 1.0, 0.0]
                },
                "name": sk_name
            })
        } else {
            json!({ "plane": "XY", "name": sk_name })
        };
        let sk_res = run_cmd("sketch.create", create_args)?;
        sketch_calls_used += 1;
        let mut sk_val = extract_scalar_sketch_ref(&sk_res).unwrap_or_else(|| json!(sk_name));
        let max_sk_calls = if want_3d { 95 } else { 200 };

        let draw_res = (|| -> Result<(), PluginError> {
            for seg in &segs {
                if sketch_calls_used + 6 > max_sk_calls {
                    break;
                }
                let it = &seg.node;
                if seg.polyline.len() < 2 {
                    continue;
                }
                let pts_2d: Vec<Value> = seg.polyline.iter().map(|pt| json!([pt[0], pt[1]])).collect();
                run_cmd("sketch.line", json!({ "points": pts_2d }))?;
                sketch_calls_used += 1;

                let pin_r = ((it.bundle_od_mm * 0.5 + 1.8) * scale).clamp(1.8, 12.0);
                if seg.depth == 0 {
                    run_cmd(
                        "sketch.circle.center",
                        json!({ "center": [seg.polyline[0][0], seg.polyline[0][1]], "radius": pin_r }),
                    )?;
                    sketch_calls_used += 1;
                }
                if !it.children.iter().any(|c| c.attach_mode == "end_continue") {
                    let ep = *seg.polyline.last().unwrap();
                    run_cmd(
                        "sketch.circle.center",
                        json!({ "center": [ep[0], ep[1]], "radius": (pin_r * 0.85).max(1.6) }),
                    )?;
                    sketch_calls_used += 1;
                }
                if let Some(jp) = seg.junction_pt {
                    run_cmd(
                        "sketch.circle.center",
                        json!({ "center": [jp[0], jp[1]], "radius": (pin_r * 0.65).max(1.4) }),
                    )?;
                    sketch_calls_used += 1;
                }
                if p.include_sketch_text && sketch_calls_used + 2 <= max_sk_calls {
                    let mid = eval_polyline_2d(&seg.polyline, it.measured_len_mm * scale * 0.5);
                    let lbl = to_ascii_label(&format!(
                        "{} L={:.0}mm CUT={:.0}mm {}C {}",
                        it.harness_id, it.measured_len_mm, it.cut_len_mm, it.wire_count, it.wire_spec_label
                    ));
                    run_cmd(
                        "sketch.text",
                        json!({ "text": lbl, "at": [mid[0] - 12.0, mid[1] + pin_r + 3.0], "height": 3.8 }),
                    )?;
                    sketch_calls_used += 1;
                }
            }
            // 외곽 테두리 프레임
            run_cmd(
                "sketch.line",
                json!({
                    "points": [
                        [-24.0, 24.0],
                        [width_mm + 30.0, 24.0],
                        [width_mm + 30.0, -(height_mm + 24.0)],
                        [-24.0, -(height_mm + 24.0)],
                        [-24.0, 24.0]
                    ]
                }),
            )?;
            sketch_calls_used += 1;
            Ok(())
        })();

        let fin_res = run_cmd("sketch.finish", json!({}));
        sketch_calls_used += 1;
        draw_res?;
        let fin_val = fin_res?;
        if sk_val.is_string() {
            if let Some(id) = extract_scalar_sketch_ref(&fin_val).filter(|v| v.is_number()) {
                sk_val = id;
            }
        }
        sketch_ref = Some(sk_val);
    }

    // 2) 선택: 3D 평면 펼침 솔리드 생성 + SolidCraft 네이티브 `.sc` 새 파일 추출(`component.extract`) + 원본 정리
    let prefix = sanitize_prefix(&p.file_prefix, "harness_unfolded");
    let sc_filename = if !p.include_all && trees.len() == 1 {
        format!("{prefix}_{}.sc", sanitize_prefix(&trees[0].harness_id, "cable"))
    } else {
        format!("{prefix}.sc")
    };
    let detail_full = p.detail_3d_mode != "light";
    let mut flat_3d_bodies: Vec<String> = Vec::new();
    let mut flat_3d_sketches: Vec<Value> = Vec::new();
    let mut flat_3d_features: Vec<u64> = Vec::new();
    let mut flat_3d_group: Option<u64> = None;
    let mut flat_3d_skipped = 0usize;
    let mut sc_exported = false;
    let mut sc_output_path = String::new();
    let mut kept_in_source_doc = false;
    let mut written_files = Vec::new();

    let norm_in_dir = normalize_abs_dir(&p.sc_output_dir);
    let eff_custom_dir = if !norm_in_dir.is_empty() {
        if !in_preview {
            let _ = host::user_storage_set(SC_DIR_KEY, &json!(norm_in_dir).to_string());
        }
        norm_in_dir
    } else {
        load_saved_sc_dir()
    };
    let (target_dir_primary, target_dir_fallback): (Option<String>, Option<String>) = if p.export_sc_file {
        if p.sc_save_location == "source_subfolder" {
            if let Some(pd) = inspect_active_doc_parent_dir() {
                (Some(join_os_path(&pd, "unfolded")), Some(pd))
            } else if !eff_custom_dir.is_empty() {
                (Some(eff_custom_dir), None)
            } else {
                (None, None)
            }
        } else if !eff_custom_dir.is_empty() {
            (Some(eff_custom_dir), None)
        } else {
            (None, None)
        }
    } else {
        (None, None)
    };

    if want_3d {
        let budget_3d = 195usize.saturating_sub(sketch_calls_used);
        let export_ready = p.export_sc_file && target_dir_primary.is_some();
        let export_only = export_ready && !p.keep_in_source_doc;
        // 별도 .sc 파일 전용 추출 시 원점(0,0,0) 기준으로 깔끔하게 펼쳐 새 파일에서 바로 중앙 정렬
        let eff_offset_y = if export_only { 0.0 } else { p.flat_offset_y_mm };
        let eff_z = if export_only { 0.0 } else { p.z_offset_mm };
        let comp_name = if !p.include_all && trees.len() == 1 {
            format!("Unfolded_{}_R{run_id}", trees[0].harness_id)
        } else {
            format!("Unfolded_All_R{run_id}")
        };

        let (comp_id_opt, comp_feat_opt, fb, fsk, ff, fg, skipped) = {
            let scope = ComponentScope::enter(true, &comp_name, in_preview);
            let res = build_3d_flat_unfolded_solids(
                &segs,
                scale,
                eff_offset_y,
                eff_z,
                run_id,
                detail_full,
                in_preview,
                budget_3d,
                p.keep_in_source_doc && scope.component_id.is_none(),
            );
            let cid = scope.component_id.clone();
            let cfid = scope.feature_id;
            drop(scope);
            (cid, cfid, res.0, res.1, res.2, res.3, res.4)
        };
        flat_3d_bodies = fb;
        flat_3d_sketches = fsk;
        flat_3d_features = ff;
        if let Some(cfid) = comp_feat_opt {
            push_unique_u64(&mut flat_3d_features, cfid);
        }
        flat_3d_group = fg;
        flat_3d_skipped = skipped;

        if p.export_sc_file && !in_preview && !flat_3d_bodies.is_empty() {
            match (comp_id_opt.as_ref(), target_dir_primary.as_deref()) {
                (Some(cid), Some(dir1)) => {
                    let path1 = join_os_path(dir1, &sc_filename);
                    let mut chosen_path = path1.clone();
                    let extract_res = run_cmd(
                        "component.extract",
                        json!({
                            "component": cid,
                            "path": path1
                        }),
                    )
                    .or_else(|e| match (e, target_dir_fallback.as_deref()) {
                        (PluginError::CommandFailed(_), Some(dir_fb)) => {
                            let path_fb = join_os_path(dir_fb, &sc_filename);
                            chosen_path = path_fb.clone();
                            run_cmd(
                                "component.extract",
                                json!({
                                    "component": cid,
                                    "path": path_fb
                                }),
                            )
                        }
                        (other, _) => Err(other),
                    });
                    match extract_res {
                        Ok(_) => {
                            sc_exported = true;
                            sc_output_path = chosen_path.clone();
                            written_files.push(chosen_path);
                        }
                        Err(e) => {
                            log_msg(
                                Level::Warn,
                                &format!("[Harness-Formboard] 새 .sc 파일 추출 실패({chosen_path}): {e:?} -> 원본 문서에 {comp_name} 컴포넌트를 유지합니다."),
                            );
                        }
                    }
                }
                (_, None) => {
                    let reason = if p.sc_save_location == "source_subfolder" {
                        "원본 문서가 아직 저장되지 않았거나 문서 경로(path)가 없어"
                    } else {
                        "지정 저장 폴더(sc_output_dir)가 비어 있어"
                    };
                    log_msg(
                        Level::Warn,
                        &format!("[Harness-Formboard] {reason} .sc 추출을 건너뛰고 원본 문서에 전개 컴포넌트를 유지합니다(파일 저장 후 재실행하거나 우클릭 → 파일로 추출 가능)."),
                    );
                }
                (None, _) => {
                    log_msg(
                        Level::Warn,
                        "[Harness-Formboard] 독립 컴포넌트를 만들지 못해 .sc 추출을 건너뛰고 원본 문서에 전개 형상을 유지합니다.",
                    );
                }
            }
        }

        if sc_exported && !p.keep_in_source_doc && !in_preview {
            let mut removed_comp = false;
            if let Some(ref cid) = comp_id_opt {
                if run_cmd("component.delete", json!({ "component": cid })).is_ok() {
                    removed_comp = true;
                }
            }
            if !removed_comp {
                delete_temp_unfolded_items(&flat_3d_features, &flat_3d_bodies);
            }
            kept_in_source_doc = false;
        } else if !flat_3d_bodies.is_empty() {
            kept_in_source_doc = true;
            // ComponentScope로 독립 컴포넌트를 만든 경우(comp_id_opt.is_some()),
            // 바디는 component 0이 아닌 해당 컴포넌트 내부에 있으므로 루트 browser.group을 호출하지 않습니다.
            if !p.keep_in_source_doc && comp_id_opt.is_none() && flat_3d_group.is_none() {
                flat_3d_group = group_harness_bodies(&comp_name, &flat_3d_bodies, in_preview);
            }
        }
    }

    // 생성된 전개도 메타데이터 저장 (replace_existing=false 시 이전 기록을 병합해 누락·고아 ID 방지)
    if !in_preview && (sketch_ref.is_some() || (kept_in_source_doc && !flat_3d_bodies.is_empty())) {
        let mut eff_sketch = sketch_ref.clone();
        let mut extra_sketches: Vec<Value> = Vec::new();
        let mut merged_bodies = if kept_in_source_doc { flat_3d_bodies.clone() } else { Vec::new() };
        let mut merged_sketches = if kept_in_source_doc { flat_3d_sketches.clone() } else { Vec::new() };
        let mut merged_features = if kept_in_source_doc { flat_3d_features.clone() } else { Vec::new() };
        let mut merged_groups: Vec<u64> = flat_3d_group.into_iter().collect();

        if !p.replace_existing {
            if let Some(prev) = load_stored_formboard() {
                if let Some(prev_sk) = prev.get("sketch").filter(|v| !v.is_null()) {
                    if eff_sketch.is_none() {
                        eff_sketch = Some(prev_sk.clone());
                    } else if eff_sketch.as_ref() != Some(prev_sk) {
                        push_unique_val(&mut extra_sketches, prev_sk);
                    }
                }
                if let Some(arr) = prev.get("extra_sketches").and_then(|v| v.as_array()) {
                    for s in arr {
                        push_unique_val(&mut extra_sketches, s);
                    }
                }
                if let Some(arr) = prev.get("flat_3d_bodies").and_then(|v| v.as_array()) {
                    for b in arr.iter().filter_map(|x| x.as_str()) {
                        if !merged_bodies.iter().any(|x| x == b) {
                            merged_bodies.push(b.to_string());
                        }
                    }
                }
                if let Some(arr) = prev.get("flat_3d_sketches").and_then(|v| v.as_array()) {
                    for s in arr {
                        push_unique_val(&mut merged_sketches, s);
                    }
                }
                if let Some(arr) = prev.get("flat_3d_features").and_then(|v| v.as_array()) {
                    for f in arr.iter().filter_map(|x| x.as_u64()) {
                        push_unique_u64(&mut merged_features, f);
                    }
                }
                if let Some(pg) = prev.get("flat_3d_group").and_then(|v| v.as_u64()) {
                    push_unique_u64(&mut merged_groups, pg);
                }
                if let Some(arr) = prev.get("flat_3d_groups").and_then(|v| v.as_array()) {
                    for g in arr.iter().filter_map(|x| x.as_u64()) {
                        push_unique_u64(&mut merged_groups, g);
                    }
                }
            }
        }

        save_stored_formboard(
            json!({
                "run_id": run_id,
                "sketch": eff_sketch,
                "extra_sketches": extra_sketches,
                "flat_3d_bodies": merged_bodies,
                "flat_3d_sketches": merged_sketches,
                "flat_3d_features": merged_features,
                "flat_3d_group": merged_groups.first().copied(),
                "flat_3d_groups": merged_groups,
                "segment_count": segs.len()
            }),
            in_preview,
        );
    }

    // 3) 외부 파일 생성: 1:1 SVG + 인터랙티브 HTML(핀맵 포함) + 1:1 mm 표준 DXF(핀맵 포함)
    let ports = load_connector_ports();
    let netlist = load_stored_netlist();
    let cavities = build_connector_cavity_tables(&segs, &ports, &netlist);
    let svg_text = render_formboard_svg(&segs, width_mm, height_mm, scale);
    let html_text = render_formboard_html(&segs, &cavities, &svg_text, scale);
    let dxf_text = render_formboard_dxf(&segs, &cavities, width_mm, height_mm, scale);
    let mut saved_blobs = Vec::new();

    if !in_preview {
        let svg_name = format!("{prefix}.svg");
        let html_name = format!("{prefix}.html");
        let dxf_name = format!("{prefix}.dxf");
        if host::put_blob(&svg_name, svg_text.as_bytes(), false, false).is_ok() {
            saved_blobs.push(svg_name.clone());
        }
        if host::put_blob(&html_name, html_text.as_bytes(), false, false).is_ok() {
            saved_blobs.push(html_name.clone());
        }
        if host::put_blob(&dxf_name, dxf_text.as_bytes(), false, false).is_ok() {
            saved_blobs.push(dxf_name.clone());
        }

        let want_svg = matches!(p.output_mode.as_str(), "write_svg" | "write_both" | "write_all");
        let want_html = matches!(p.output_mode.as_str(), "write_html" | "write_both" | "write_all");
        let want_dxf = matches!(p.output_mode.as_str(), "write_dxf" | "write_all");
        if want_svg {
            host::write_file("bom-export", &svg_name, svg_text.as_bytes())?;
            written_files.push(svg_name);
        }
        if want_html {
            host::write_file("bom-export", &html_name, html_text.as_bytes())?;
            written_files.push(html_name);
        }
        if want_dxf {
            host::write_file("bom-export", &dxf_name, dxf_text.as_bytes())?;
            written_files.push(dxf_name);
        }
    }

    let flat_note = if want_3d {
        format!(
            " | 3D평면펼침={}바디({}{}{})",
            flat_3d_bodies.len(),
            if detail_full { "풀3D" } else { "경량3D" },
            if sc_exported {
                if kept_in_source_doc { ", .sc저장+링크유지" } else { ", .sc저장(원본정리)" }
            } else {
                ", 원본유지"
            },
            if flat_3d_skipped > 0 {
                format!(", 호출한도로 {flat_3d_skipped}구간 생략")
            } else {
                String::new()
            }
        )
    } else {
        String::new()
    };

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Formboard] 전개도 완료: 루트 {}개 / 총 {}구간 (축척 {scale:.2}:1) | 2D스케치={:?}{flat_note} | 파일저장={}",
            trees.len(),
            segs.len(),
            sketch_ref,
            if written_files.is_empty() {
                "디자인내부(blob)".to_string()
            } else {
                written_files.join(", ")
            }
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": "create_formboard",
        "preview": in_preview,
        "replaced_existing": replaced_old,
        "harness_count": trees.len(),
        "segment_count": segs.len(),
        "cavity_table_count": cavities.len(),
        "scale_factor": scale,
        "unfold_mode": if p.unfold_mode.is_empty() {
            match (want_2d, want_3d) {
                (true, true) => "both",
                (true, false) => "2d_only",
                _ => "3d_only",
            }
        } else {
            p.unfold_mode.as_str()
        },
        "detail_3d_mode": p.detail_3d_mode,
        "sc_exported": sc_exported,
        "sc_file": if sc_exported { json!(sc_output_path) } else { Value::Null },
        "sc_output_dir": target_dir_primary,
        "kept_in_source_doc": kept_in_source_doc,
        "sketch": sketch_ref,
        "flat_3d_bodies": flat_3d_bodies,
        "flat_3d_group": flat_3d_group,
        "flat_3d_skipped": flat_3d_skipped,
        "saved_blobs": saved_blobs,
        "written_files": written_files,
        "svg_bytes": svg_text.len(),
        "html_bytes": html_text.len(),
        "dxf_bytes": dxf_text.len()
    })
    .to_string())
}

// ============================================================================
// 2. From-To 와이어 넷리스트 CSV 임포트 & 포트 자동 배선 (`import-wire-netlist`)
// ============================================================================

#[derive(Debug, Deserialize)]
struct ImportNetlistParams {
    #[serde(default = "default_netlist_src")]
    source_mode: String,
    #[serde(default)]
    netlist_text: String,
    #[serde(default = "default_netlist_file")]
    csv_filename: String,
    #[serde(default = "default_true")]
    replace_existing: bool,
    #[serde(default)]
    auto_route_matched: bool,
    #[serde(default = "default_true")]
    strip_jacket: bool,
    #[serde(default = "default_strip_len")]
    strip_length_mm: f64,
    #[serde(default = "default_ferrule")]
    terminal_finish: String,
    #[serde(default)]
    add_marker_sleeves: bool,
    #[serde(default)]
    hide_helper_sketches: bool,
    #[serde(default)]
    group_bodies: bool,
    #[serde(default)]
    group_timeline: bool,
}

fn default_netlist_src() -> String { "paste_csv".to_string() }
fn default_netlist_file() -> String { "wire_netlist.csv".to_string() }
fn default_strip_len() -> f64 { 15.0 }
fn default_ferrule() -> String { "ferrule".to_string() }

#[derive(Debug, Clone)]
pub(crate) struct NetlistWire {
    pub wire_id: String,
    pub from_port: String,
    pub from_pin: String,
    pub to_port: String,
    pub to_pin: String,
    pub signal: String,
    pub wire_spec: String,
    pub color: String,
    pub length_hint_mm: Option<f64>,
    pub current_a: Option<f64>,
}

fn parse_csv_line(line: &str) -> Vec<String> {
    let mut fields = Vec::new();
    let mut cur = String::new();
    let mut in_quotes = false;
    let mut chars = line.chars().peekable();
    while let Some(c) = chars.next() {
        if in_quotes {
            if c == '"' {
                if chars.peek() == Some(&'"') {
                    chars.next();
                    cur.push('"');
                } else {
                    in_quotes = false;
                }
            } else {
                cur.push(c);
            }
        } else if c == '"' {
            in_quotes = true;
        } else if c == ',' {
            fields.push(cur.trim().to_string());
            cur.clear();
        } else {
            cur.push(c);
        }
    }
    fields.push(cur.trim().to_string());
    fields
}

/// CSV 파일을 읽습니다. UTF-8이 아니면 한글 엑셀의 기본 형식인 CP949(윈도우 확장 완성형)로 해석합니다.
pub(crate) fn decode_csv_bytes(bytes: &[u8]) -> Option<String> {
    if bytes.starts_with(&[0xFF, 0xFE]) || bytes.starts_with(&[0xFE, 0xFF]) || bytes.contains(&0) {
        return None; // UTF-16이나 엑셀 통합 문서(.xlsx)는 CSV가 아닙니다.
    }
    if let Ok(text) = std::str::from_utf8(bytes) {
        return Some(text.to_string());
    }
    encoding_rs::EUC_KR
        .decode_without_bom_handling_and_without_replacement(bytes)
        .map(|text| text.into_owned())
}

/// 저장하기 전에 잘못 결선될 수 있는 행을 찾습니다. 막지는 않고 알려 주기만 합니다.
pub(crate) fn netlist_warnings(wires: &[Value]) -> Vec<String> {
    let text = |w: &Value, key: &str| w.get(key).and_then(|v| v.as_str()).unwrap_or("").trim().to_string();
    let mut pins: BTreeMap<(String, String), Vec<String>> = BTreeMap::new();
    let mut ids: BTreeMap<String, usize> = BTreeMap::new();
    let mut bad_specs: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut bad_colors: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for w in wires {
        let id = text(w, "wire_id");
        *ids.entry(id.clone()).or_default() += 1;
        for (port, pin) in [("from_port", "from_pin"), ("to_port", "to_pin")] {
            let pin = text(w, pin);
            if !pin.is_empty() {
                pins.entry((text(w, port), pin)).or_default().push(id.clone());
            }
        }
        let spec = text(w, "wire_spec");
        if find_wire_resolved(&spec).is_none() {
            bad_specs.entry(spec).or_default().push(id.clone());
        }
        let color = text(w, "color");
        if !color.is_empty() && crate::strip_engine::resolve_wire_color(&color).is_none() {
            bad_colors.entry(color).or_default().push(id);
        }
    }
    let mut out = Vec::new();
    for ((port, pin), users) in pins.iter().filter(|(_, u)| u.len() > 1) {
        out.push(format!("핀 중복: {port}-{pin}을(를) {}개 전선이 함께 사용 ({})", users.len(), users.join(", ")));
    }
    for (spec, users) in &bad_specs {
        out.push(format!("등록되지 않은 규격 '{spec}': {}", users.join(", ")));
    }
    for (id, n) in ids.iter().filter(|(_, n)| **n > 1) {
        out.push(format!("전선 번호 중복: {id} ({n}줄)"));
    }
    for (color, users) in &bad_colors {
        out.push(format!("알 수 없는 색 '{color}' (3D에서는 회색으로 표시): {}", users.join(", ")));
    }
    out
}

/// 붙여넣은 CSV 또는 bom-export 폴더의 CSV 파일 내용을 읽습니다.
pub(crate) fn read_netlist_source(source_mode: &str, csv_filename: &str, netlist_text: &str) -> Result<String, PluginError> {
    if source_mode != "file_csv" {
        return Ok(netlist_text.to_string());
    }
    let fname = csv_filename.trim();
    if fname.is_empty() || fname.contains("..") || fname.contains('/') || fname.contains('\\') {
        return Err(invalid_input("csv_filename", "올바른 CSV 파일명을 입력해 주세요 (예: wire_netlist.csv)."));
    }
    decode_csv_bytes(&host::read_file("bom-export", fname)?).ok_or_else(|| {
        invalid_input(
            "csv_filename",
            "CSV 파일의 글자 형식을 알 수 없습니다. 엑셀에서 'CSV UTF-8' 또는 'CSV(쉼표로 분리)'로 저장해 주세요.",
        )
    })
}

/// CSV 내용을 저장된 넷리스트와 같은 형식으로 바꿉니다.
pub(crate) fn parse_netlist_json(raw: &str) -> Vec<Value> {
    parse_netlist_csv(raw).iter().map(netlist_wire_json).collect()
}

fn netlist_wire_json(w: &NetlistWire) -> Value {
    json!({
        "wire_id": w.wire_id,
        "from_port": w.from_port,
        "from_pin": w.from_pin,
        "to_port": w.to_port,
        "to_pin": w.to_pin,
        "signal": w.signal,
        "wire_spec": w.wire_spec,
        "color": w.color,
        "length_hint_mm": w.length_hint_mm,
        "current_a": w.current_a
    })
}

/// 하네스 기록에 남길 심선별 배정표. 색을 비워 두면 기본 심선 색 순서를 따릅니다.
fn core_assignment(ci: usize, w: &NetlistWire) -> Value {
    let (tag, hex) = if w.color.trim().is_empty() {
        let (tag, hex) = CORE_PALETTE[ci % CORE_PALETTE.len()];
        (tag.to_string(), hex)
    } else {
        crate::strip_engine::resolve_wire_color(&w.color)
            .unwrap_or_else(|| (w.color.trim().to_string(), crate::strip_engine::UNKNOWN_CORE_HEX))
    };
    json!({
        "wire_id": w.wire_id,
        "from_pin": w.from_pin,
        "to_pin": w.to_pin,
        "signal": w.signal,
        "color_tag": tag,
        "color_hex": hex
    })
}

/// 넷리스트 머리글 행 판별(영문·한글). 첫 칸이 전선 번호 제목이거나, 열 제목이 2칸 이상이면 머리글로 봅니다.
fn is_netlist_header(cols: &[String]) -> bool {
    const ID_TITLES: &[&str] = &[
        "id", "no", "wire", "wireid", "wireno", "wirename", "wirenumber", "전선", "전선번호", "전선id", "전선명",
        "와이어", "와이어번호", "와이어id", "배선번호", "선번", "선번호", "번호", "순번",
    ];
    const OTHER_TITLES: &[&str] = &[
        "from", "to", "fromport", "toport", "frompin", "topin", "signal", "signalname", "spec", "wirespec", "color",
        "colour", "current", "currenta", "전류", "전류a", "length", "lengthhint", "lengthmm", "lengthhintmm", "출발", "도착", "출발포트", "도착포트", "출발핀",
        "도착핀", "시작", "끝", "시작포트", "끝포트", "종료포트", "시작핀", "끝핀", "종료핀", "신호", "신호명", "규격",
        "전선규격", "색", "색상", "길이", "예상길이", "길이mm",
    ];
    let norm = |s: &str| -> String { s.chars().filter(|c| c.is_alphanumeric()).collect::<String>().to_lowercase() };
    ID_TITLES.contains(&norm(&cols[0]).as_str())
        || cols[1..].iter().filter(|c| OTHER_TITLES.contains(&norm(c).as_str())).count() >= 2
}

pub(crate) fn parse_netlist_csv(raw: &str) -> Vec<NetlistWire> {
    let cleaned = raw.trim_start_matches('\u{feff}');
    // 단일 행 입력창 대응: 줄바꿈이 없으면 ';'도 행 구분자로 허용
    let normalized = if !cleaned.contains('\n') && cleaned.contains(';') {
        cleaned.replace(';', "\n")
    } else {
        cleaned.to_string()
    };

    let mut out = Vec::new();
    let mut may_be_header = true;
    for line in normalized.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let cols = parse_csv_line(trimmed);
        if cols.len() < 3 {
            continue;
        }
        // 주석·빈 줄을 뺀 첫 행이 머리글이면 건너뜁니다.
        if std::mem::take(&mut may_be_header) && is_netlist_header(&cols) {
            continue;
        }
        // 3~5열 축약형(Wire_ID, From_Port, To_Port[, Spec[, Signal]]) 또는 6+열 표준형(Wire_ID, From_Port, From_Pin, To_Port, To_Pin, Signal, Spec, Color, Length_Hint, Current_A)
        let (wire_id, from_port, from_pin, to_port, to_pin, signal, spec_raw, color, len_hint, current_a) =
            if cols.len() >= 6 {
                (
                    cols[0].clone(),
                    cols[1].clone(),
                    cols[2].clone(),
                    cols[3].clone(),
                    cols[4].clone(),
                    cols[5].clone(),
                    cols.get(6).cloned().unwrap_or_default(),
                    cols.get(7).cloned().unwrap_or_default(),
                    cols.get(8).and_then(|s| s.parse::<f64>().ok()),
                    cols.get(9)
                        .and_then(|s| s.trim_end_matches(['A', 'a']).trim().parse::<f64>().ok())
                        .filter(|a| a.is_finite() && *a > 0.0),
                )
            } else {
                (
                    cols[0].clone(),
                    cols[1].clone(),
                    String::new(),
                    cols[2].clone(),
                    String::new(),
                    cols.get(4).cloned().unwrap_or_default(),
                    cols.get(3).cloned().unwrap_or_default(),
                    String::new(),
                    None,
                    None,
                )
            };

        if from_port.is_empty() || to_port.is_empty() {
            continue;
        }
        let wire_spec = if spec_raw.is_empty() {
            "kiv_1.5sq".to_string()
        } else {
            find_wire_resolved(&spec_raw)
                .map(|w| w.id)
                .unwrap_or(spec_raw)
        };
        out.push(NetlistWire {
            wire_id: if wire_id.is_empty() { format!("W{}", out.len() + 1) } else { wire_id },
            from_port,
            from_pin,
            to_port,
            to_pin,
            signal,
            wire_spec,
            // 엑셀에서 빈 칸 대신 적는 "-"는 색을 비워 둔 것으로 봅니다.
            color: if color.chars().any(char::is_alphanumeric) { color } else { String::new() },
            length_hint_mm: len_hint,
            current_a,
        });
    }
    out
}

pub(crate) fn load_stored_netlist() -> Vec<Value> {
    let Ok(res) = run_cmd("storage.get", json!({})) else {
        return Vec::new();
    };
    res.get("document")
        .and_then(|d| d.get("netlist"))
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default()
}

pub(crate) fn update_netlist_dialog_fields(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    if vals.get("netlist_mode").and_then(|v| v.as_str()) == Some("compare") {
        let cmp_raw = crate::netlist_check_mod::update_compare_dialog_fields(values_str)?;
        let cmp_val: Value = serde_json::from_str(&cmp_raw).unwrap_or_else(|_| json!({}));
        let msg = cmp_val
            .pointer("/compare_summary/value")
            .and_then(|v| v.as_str())
            .unwrap_or("비교 대기...");
        return Ok(json!({ "netlist_summary": { "value": msg } }).to_string());
    }
    let text = vals.get("netlist_text").and_then(|v| v.as_str()).unwrap_or("");
    let src_mode = vals.get("source_mode").and_then(|v| v.as_str()).unwrap_or("paste_csv");
    let stored = load_stored_netlist();
    let ports = load_connector_ports();

    let summary = if src_mode == "file_csv" {
        let fname = vals.get("csv_filename").and_then(|v| v.as_str()).unwrap_or("wire_netlist.csv");
        format!(
            "파일 임포트 모드: bom-export/{fname} | 기존 저장 넷리스트 {}줄 | 등록 포트 {}개",
            stored.len(),
            ports.len()
        )
    } else {
        let parsed = parse_netlist_csv(text);
        if parsed.is_empty() {
            format!(
                "예시: W1,J1,1,J2,1,24V,kiv_1.5sq,Red; W2,J1,2,J2,2,GND,kiv_1.5sq,Black | 기존 저장 {}줄 | 등록 포트 {}개",
                stored.len(),
                ports.len()
            )
        } else {
            let mut pairs: HashSet<(String, String)> = HashSet::new();
            let mut matched_pairs: HashSet<(String, String)> = HashSet::new();
            for w in &parsed {
                let key = (w.from_port.clone(), w.to_port.clone());
                pairs.insert(key.clone());
                if ports.contains_key(&w.from_port) && ports.contains_key(&w.to_port) {
                    matched_pairs.insert(key);
                }
            }
            let warnings = netlist_warnings(&parse_netlist_json(text));
            let warn = match warnings.first() {
                Some(first) => format!(" | ⚠ 경고 {}건: {first}", warnings.len()),
                None => String::new(),
            };
            format!(
                "파싱됨: 와이어 {}줄 ({}개 포트 쌍, 등록 포트 매칭 {}쌍){warn}",
                parsed.len(),
                pairs.len(),
                matched_pairs.len()
            )
        }
    };

    Ok(json!({ "netlist_summary": { "value": sanitize_dialog_text(&summary, 280) } }).to_string())
}

/// 같은 포트 쌍에 여러 하네스를 배선할 때 경로 중앙부를 옆으로 `offset_mm`만큼 띄우는 경유점을 만듭니다.
/// 스플라인이 중앙에서 충분히 나란하도록 현의 35% · 65% 지점 2점을 사용합니다.
fn netlist_lane_mid_points(from_rec: &Value, to_rec: &Value, offset_mm: f64) -> Vec<[f64; 3]> {
    if offset_mm <= 0.0 {
        return Vec::new();
    }
    let port_vec = |rec: &Value, key: &str| {
        rec.get("cable_port").and_then(|c| c.get(key)).and_then(crate::harness_mod::parse_vec3)
    };
    let (Some(a), Some(b)) = (port_vec(from_rec, "xyz_mm"), port_vec(to_rec, "xyz_mm")) else {
        return Vec::new();
    };
    let chord = vec_sub(b, a);
    let Some(axis) = vec_norm(chord) else { return Vec::new() };
    let out_dir = port_vec(from_rec, "dir_xyz").unwrap_or([0.0, 0.0, 1.0]);
    let side = [out_dir, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]]
        .into_iter()
        .map(|d| crate::harness_mod::vec_cross(axis, d))
        .find(|c| crate::harness_mod::vec_len(*c) > 0.1)
        .and_then(vec_norm)
        .unwrap_or([0.0, 1.0, 0.0]);
    [0.35, 0.65]
        .into_iter()
        .map(|t| {
            [
                a[0] + chord[0] * t + side[0] * offset_mm,
                a[1] + chord[1] * t + side[1] * offset_mm,
                a[2] + chord[2] * t + side[2] * offset_mm,
            ]
        })
        .collect()
}

pub(crate) fn execute_import_netlist(params: &str) -> Result<String, PluginError> {
    let pv: Value = serde_json::from_str(params).unwrap_or(Value::Null);
    if pv.get("netlist_mode").and_then(|v| v.as_str()) == Some("compare") {
        let mut cmp_obj = pv.clone();
        if let Some(obj) = cmp_obj.as_object_mut() {
            if !obj.contains_key("source_mode") {
                obj.insert("source_mode".to_string(), json!("stored"));
            }
        }
        return crate::netlist_check_mod::execute_compare_netlist(&cmp_obj.to_string());
    }
    let p: ImportNetlistParams = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
    if p.source_mode == "stored" {
        return Err(invalid_input(
            "source_mode",
            "'저장된 넷리스트'는 작업 선택을 '넷리스트·3D 대조표 비교'로 바꿨을 때 사용할 수 있습니다.",
        ));
    }

    let in_preview = is_preview_mode();
    let raw_csv = read_netlist_source(&p.source_mode, &p.csv_filename, &p.netlist_text)?;

    let parsed = parse_netlist_csv(&raw_csv);
    if parsed.is_empty() {
        return Err(invalid_input(
            "netlist_text",
            "유효한 From-To 와이어 행이 없습니다. 형식: Wire_ID,From_Port,From_Pin,To_Port,To_Pin,Signal,Spec,Color[,Length_mm,Current_A]",
        ));
    }

    let mut combined: Vec<Value> = if p.replace_existing {
        Vec::new()
    } else {
        load_stored_netlist()
    };
    for w in &parsed {
        combined.push(netlist_wire_json(w));
    }

    let warnings = netlist_warnings(&combined);
    for w in &warnings {
        log_msg(Level::Warn, &format!("[Harness-Netlist] ⚠ {w}"));
    }

    if !in_preview {
        let _ = run_cmd("storage.patch", json!({ "set": { "netlist": combined } }));
    }

    // 선택: 등록된 VG95234 포트 쌍에 대해 자동 3D 하네스 묶음 배선 수행
    let mut routed: Vec<Value> = Vec::new();
    let mut unmatched_pairs: Vec<String> = Vec::new();
    let mut split_pairs: Vec<Value> = Vec::new();
    let mut skipped_wires: Vec<String> = Vec::new();

    if p.auto_route_matched {
        let ports = load_connector_ports();
        // (from_port, to_port) 기준으로 심선들을 번들링
        let mut bundles: BTreeMap<(String, String), Vec<&NetlistWire>> = BTreeMap::new();
        for w in &parsed {
            bundles
                .entry((w.from_port.clone(), w.to_port.clone()))
                .or_default()
                .push(w);
        }
        for ((from_id, to_id), wires) in bundles {
            if from_id == to_id {
                continue;
            }
            let (Some(frec), Some(trec)) = (ports.get(&from_id), ports.get(&to_id)) else {
                unmatched_pairs.push(format!("{from_id}→{to_id}"));
                continue;
            };
            // 같은 포트 쌍이라도 규격(굵기)이 다르면 별도 하네스로 배선해 전선 규격·BOM·허용 전류를 보존합니다.
            let mut by_spec: Vec<(String, Vec<&NetlistWire>)> = Vec::new();
            for w in wires {
                let key = find_wire_resolved(&w.wire_spec)
                    .map(|r| r.id)
                    .unwrap_or_else(|| w.wire_spec.trim().to_string());
                match by_spec.iter_mut().find(|(k, _)| k.eq_ignore_ascii_case(&key)) {
                    Some((_, group)) => group.push(w),
                    None => by_spec.push((key, vec![w])),
                }
            }
            if by_spec.len() > 1 {
                log_msg(
                    Level::Info,
                    &format!(
                        "[Harness-Netlist] {from_id}→{to_id}: 규격이 {}종이라 하네스를 규격별로 나누어 배선합니다 ({}). 포트 접속부에서는 서로 겹칠 수 있습니다.",
                        by_spec.len(),
                        by_spec.iter().map(|(k, g)| format!("{k}×{}", g.len())).collect::<Vec<_>>().join(", ")
                    ),
                );
                split_pairs.push(json!({
                    "from_port": from_id,
                    "to_port": to_id,
                    "specs": by_spec.iter().map(|(k, g)| json!({ "wire_spec": k, "wire_count": g.len() })).collect::<Vec<_>>()
                }));
            }
            let mut lane_offset_mm = 0.0_f64;
            let mut prev_od_mm: Option<f64> = None;
            for (rep_spec, wires) in &by_spec {
                if find_wire_resolved(rep_spec).is_none() {
                    // 규격 오타 하나 때문에 나머지 배선까지 멈추지 않도록 해당 전선만 건너뜁니다.
                    skipped_wires.extend(wires.iter().map(|w| w.wire_id.clone()));
                    continue;
                }
                let (_, lane_od_mm, _) = crate::strip_engine::resolve_strip_specs(
                    "wire", rep_spec, wires.len() as u32, 8.0, p.strip_jacket, 0.8,
                )?;
                // 두 번째 규격부터는 경로 중앙을 옆으로 띄워 앞 하네스와 겹치지 않게 합니다.
                if let Some(prev) = prev_od_mm {
                    lane_offset_mm += 0.5 * (prev + lane_od_mm) + 2.0;
                }
                prev_od_mm = Some(lane_od_mm);
                let mid_pts = netlist_lane_mid_points(frec, trec, lane_offset_mm);
                let sig_summary: String = wires
                    .iter()
                    .filter(|w| !w.signal.is_empty())
                    .map(|w| w.signal.as_str())
                    .take(4)
                    .collect::<Vec<_>>()
                    .join("/");
                let res = route_between_ports_core(
                    &from_id,
                    frec,
                    &to_id,
                    trec,
                    &mid_pts,
                    &sig_summary,
                    rep_spec,
                    wires.len() as u32,
                    p.strip_jacket,
                    false,
                    p.strip_length_mm,
                    p.strip_length_mm,
                    0.8,
                    1.5,
                    &p.terminal_finish,
                    "same",
                    "auto",
                    "auto",
                    "bolt_center",
                    8.0,
                    p.add_marker_sleeves,
                    true,
                    0.0,
                    50.0,
                    p.hide_helper_sketches,
                    p.group_bodies,
                    p.group_timeline,
                    wires.iter().enumerate().map(|(ci, w)| core_assignment(ci, w)).collect(),
                    wires.iter().filter_map(|w| w.current_a).reduce(f64::max),
                )?;
                routed.push(res);
            }
        }
    }

    log_msg(
        Level::Info,
        &format!(
            "[Harness-Netlist] 와이어 {}줄 임포트 완료 (총 저장 {}줄) | 자동배선 {}건, 미매칭 포트쌍 {}건, 규격 오류로 건너뜀 {}건, 경고 {}건",
            parsed.len(),
            combined.len(),
            routed.len(),
            unmatched_pairs.len(),
            skipped_wires.len(),
            warnings.len()
        ),
    );

    Ok(json!({
        "status": "ok",
        "mode": "import_wire_netlist",
        "preview": in_preview,
        "imported_wires": parsed.len(),
        "total_stored_wires": combined.len(),
        "routed_harnesses": routed,
        "unmatched_pairs": unmatched_pairs,
        "split_by_spec": split_pairs,
        "skipped_wires": skipped_wires,
        "warnings": warnings
    })
    .to_string())
}
