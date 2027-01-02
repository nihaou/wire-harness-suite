//! SolidCraft VG95234 커넥터 포트 레지스트리 & 결합/분리 플러그인 (v0.4.1)
//! - 뷰포트 클릭으로 커넥터 바디·결합면·케이블 인입면의 좌표와 법선을 자동 추출하며,
//!   다중 바디 VG95234 3D 어셈블리(`all_bodies`)도 결합/분리 시 일체로 이동합니다.

use serde::Deserialize;
use serde_json::{json, Value};
use crate::harness_mod::{resolve_waypoint, sanitize_dialog_text, ResolveContext};
use crate::host::{self, CommandFailure, FieldFailure, Level, PluginError};

#[derive(Debug, Deserialize)]
struct RegisterPortParams {
    #[serde(default = "default_reg_action")]
    action: String,
    #[serde(default = "default_port_kind")]
    port_kind: String,
    #[serde(default)]
    connector_body: Vec<Value>,
    #[serde(default)]
    mate_face: Vec<Value>,
    #[serde(default)]
    port_face: Vec<Value>,
    #[serde(default)]
    connector_id: String,
    #[serde(default)]
    body_name: String,
    #[serde(default = "default_straight")]
    style: String,
    #[serde(default = "default_shell_size")]
    shell_size: String,
    #[serde(default = "default_plug")]
    gender: String,
    #[serde(default)]
    mate_x: f64,
    #[serde(default)]
    mate_y: f64,
    #[serde(default)]
    mate_z: f64,
    #[serde(default)]
    mate_dir_x: f64,
    #[serde(default)]
    mate_dir_y: f64,
    #[serde(default = "default_neg_one")]
    mate_dir_z: f64,
    #[serde(default)]
    port_x: f64,
    #[serde(default)]
    port_y: f64,
    #[serde(default = "default_port_z")]
    port_z: f64,
    #[serde(default)]
    port_dir_x: f64,
    #[serde(default)]
    port_dir_y: f64,
    #[serde(default = "default_one")]
    port_dir_z: f64,
    #[serde(default = "default_stub")]
    default_stub_mm: f64,
    #[serde(default = "default_insert")]
    insert_depth_mm: f64,
}

#[derive(Debug, Deserialize)]
struct MateParams {
    #[serde(default)]
    plug_target: Vec<Value>,
    #[serde(default)]
    receptacle_target: Vec<Value>,
    #[serde(default)]
    plug_id: String,
    #[serde(default)]
    receptacle_id: String,
    #[serde(default)]
    mate_gap_mm: f64,
}

#[derive(Debug, Deserialize)]
struct UnmateParams {
    #[serde(default)]
    plug_target: Vec<Value>,
    #[serde(default)]
    plug_id: String,
    #[serde(default = "default_sep")]
    separate_mm: f64,
}

#[derive(Debug, Deserialize)]
struct ListPortsParams {
    #[serde(default)]
    connector_id: String,
}

fn default_reg_action() -> String { "register".to_string() }
fn default_port_kind() -> String { "connector".to_string() }
fn default_straight() -> String { "straight".to_string() }
fn default_shell_size() -> String { "18".to_string() }
fn default_plug() -> String { "plug".to_string() }
fn default_neg_one() -> f64 { -1.0 }
fn default_one() -> f64 { 1.0 }
fn default_port_z() -> f64 { 42.0 }
fn default_stub() -> f64 { 25.0 }
fn default_insert() -> f64 { 12.0 }
fn default_sep() -> f64 { 40.0 }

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

fn vec_norm(v: [f64; 3]) -> [f64; 3] {
    if !v[0].is_finite() || !v[1].is_finite() || !v[2].is_finite() {
        return [0.0, 0.0, 1.0];
    }
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if !len.is_finite() || len < 1e-9 { [0.0, 0.0, 1.0] } else { [v[0] / len, v[1] / len, v[2] / len] }
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn parse_vec3(v: Option<&Value>) -> Option<[f64; 3]> {
    let arr = v?.as_array()?;
    if arr.len() < 3 { return None; }
    Some([arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?])
}

fn extract_body_from_pick(items: &[Value]) -> Option<String> {
    items
        .first()
        .and_then(|it| it.get("body").or_else(|| it.get("name")))
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(String::from)
}

fn resolve_pick_point_and_normal(items: &[Value]) -> Option<([f64; 3], Option<[f64; 3]>)> {
    let raw = items.first()?;
    let mut ctx = ResolveContext::default();
    let wp = resolve_waypoint(raw, 0, "center", "nearest_end", &mut ctx)?;
    Some((wp.point, wp.normal))
}

pub(crate) fn load_ports_pub() -> serde_json::Map<String, Value> {
    load_ports()
}

pub(crate) fn save_port_pub(cid: &str, rec: Value) {
    save_port(cid, rec);
}

pub(crate) fn load_clip_guides_pub() -> serde_json::Map<String, Value> {
    let Ok(res) = run_cmd("storage.get", json!({})) else {
        return serde_json::Map::new();
    };
    res.get("document")
        .and_then(|d| d.get("clip_guides"))
        .and_then(|c| c.as_object())
        .cloned()
        .unwrap_or_default()
}

pub(crate) fn save_clip_guide_pub(gid: &str, rec: Value) {
    if is_preview_mode() {
        return;
    }
    let patch = json!({ "clip_guides": { (gid): rec } });
    let _ = run_cmd("storage.patch", json!({ "patch": patch }));
}

pub(crate) fn delete_port_pub(cid: &str) {
    if is_preview_mode() {
        return;
    }
    let patch = json!({ "connectors": { (cid): Value::Null } });
    let _ = run_cmd("storage.patch", json!({ "patch": patch }));
}

pub(crate) fn delete_clip_guide_pub(gid: &str) {
    if is_preview_mode() {
        return;
    }
    let patch = json!({ "clip_guides": { (gid): Value::Null } });
    let _ = run_cmd("storage.patch", json!({ "patch": patch }));
}

fn load_ports() -> serde_json::Map<String, Value> {
    let Ok(res) = run_cmd("storage.get", json!({})) else {
        return serde_json::Map::new();
    };
    res.get("document")
        .and_then(|d| d.get("connectors"))
        .and_then(|c| c.as_object())
        .cloned()
        .unwrap_or_default()
}

fn connector_body_matches(rec: &Value, bname: &str) -> bool {
    if rec.get("body_name").and_then(|v| v.as_str()) == Some(bname) {
        return true;
    }
    rec.get("all_bodies")
        .and_then(|v| v.as_array())
        .map(|arr| arr.iter().any(|x| x.as_str() == Some(bname)))
        .unwrap_or(false)
}

fn connector_bodies_to_move(rec: &Value) -> Vec<String> {
    let mut out: Vec<String> = rec
        .get("all_bodies")
        .and_then(|v| v.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|x| x.as_str().map(String::from))
                .filter(|s| !s.is_empty())
                .collect()
        })
        .unwrap_or_default();
    if out.is_empty() {
        if let Some(b) = rec.get("body_name").and_then(|v| v.as_str()).filter(|s| !s.is_empty()) {
            out.push(b.to_string());
        }
    }
    out
}

fn resolve_port_id_from_pick(
    target: &[Value],
    manual_id: &str,
    ports: &serde_json::Map<String, Value>,
) -> Option<String> {
    if let Some(bname) = extract_body_from_pick(target) {
        for (cid, rec) in ports {
            if connector_body_matches(rec, bname.as_str()) {
                return Some(cid.clone());
            }
        }
        if let Some((lid, _)) = crate::harness_mod::resolve_legacy_harness_port_from_body(bname.as_str()) {
            return Some(lid);
        }
    }
    let id = manual_id.trim();
    if !id.is_empty() {
        if ports.contains_key(id) {
            return Some(id.to_string());
        }
        for k in ports.keys() {
            if k.eq_ignore_ascii_case(id) {
                return Some(k.clone());
            }
        }
    }
    None
}

fn save_port(cid: &str, rec: Value) {
    if is_preview_mode() { return; }
    let patch = json!({ "connectors": { (cid): rec } });
    let _ = run_cmd("storage.patch", json!({ "patch": patch }));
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

/// `dialog@0.1` 실시간 훅: VG95234 커넥터 등록·결합·분리·조회 시 뷰포트 클릭 정보를 자동 반영합니다.
pub(crate) fn update_vg95234_dialog_fields(
    entry: &str,
    values_str: &str,
) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let mut patch = serde_json::Map::new();
    let ports = load_ports();

    match entry {
        "register-port" => {
            let action = vals.get("action").and_then(|v| v.as_str()).unwrap_or("register");
            let port_kind = vals.get("port_kind").and_then(|v| v.as_str()).unwrap_or("connector");
            let body_pick = vals.get("connector_body").and_then(|v| v.as_array()).cloned().unwrap_or_default();
            let mate_pick = vals.get("mate_face").and_then(|v| v.as_array()).cloned().unwrap_or_default();
            let port_pick = vals.get("port_face").and_then(|v| v.as_array()).cloned().unwrap_or_default();
            let manual_id = vals.get("connector_id").and_then(|v| v.as_str()).unwrap_or("");
            let guides = load_clip_guides_pub();

            if action == "delete" || action == "clear_all" {
                for fk in [
                    "mate_face", "port_face", "body_name", "shell_size", "style", "gender",
                    "mate_x", "mate_y", "mate_z", "mate_dir_x", "mate_dir_y", "mate_dir_z",
                    "port_x", "port_y", "port_z", "port_dir_x", "port_dir_y", "port_dir_z",
                    "default_stub_mm", "insert_depth_mm",
                ] {
                    patch.insert(fk.to_string(), json!({ "visible": false }));
                }
                if action == "clear_all" {
                    patch.insert("connector_body".to_string(), json!({ "visible": false }));
                    patch.insert("connector_id".to_string(), json!({ "visible": false }));
                }
                let mut p_ids: Vec<String> = ports.keys().cloned().collect();
                p_ids.sort();
                let mut g_ids: Vec<String> = guides.keys().cloned().collect();
                g_ids.sort();
                let picked_id = if port_kind == "clip_guide" {
                    resolve_port_id_from_pick(&body_pick, manual_id, &guides)
                        .or_else(|| resolve_port_id_from_pick(&port_pick, manual_id, &guides))
                        .or_else(|| resolve_port_id_from_pick(&body_pick, manual_id, &ports))
                } else {
                    resolve_port_id_from_pick(&body_pick, manual_id, &ports)
                        .or_else(|| resolve_port_id_from_pick(&body_pick, manual_id, &guides))
                };
                if let Some(ref id) = picked_id {
                    if id.chars().count() <= 64 {
                        if let Some(obj) = patch.get_mut("connector_id").and_then(|v| v.as_object_mut()) {
                            obj.insert("value".to_string(), json!(id));
                        } else {
                            patch.insert("connector_id".to_string(), json!({ "value": id }));
                        }
                    }
                }
                let summary = if action == "clear_all" {
                    if port_kind == "clip_guide" {
                        format!("등록된 클립/덕트 가이드 {}개 전체 해제 준비 (3D 바디는 유지)", g_ids.len())
                    } else {
                        format!("등록된 커넥터 포트 {}개 전체 해제 준비 (3D 바디는 유지)", p_ids.len())
                    }
                } else if let Some(id) = picked_id {
                    format!("등록 해제 대상: {id} → [확인] 클릭 시 목록에서 삭제 (3D 바디는 유지)")
                } else if port_kind == "clip_guide" {
                    format!("삭제할 클립 바디 클릭 또는 ID 입력 | 클립({}개): {}", g_ids.len(), g_ids.join(", "))
                } else {
                    format!("삭제할 커넥터 바디 클릭 또는 ID 입력 | 포트({}개): {}", p_ids.len(), p_ids.join(", "))
                };
                patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&summary, 260) }));
                if action == "delete" {
                    let p_choices = crate::harness_mod::build_port_dropdown_choices(&ports, Some(&guides), manual_id, 64);
                    crate::harness_mod::merge_field_choices(&mut patch, "connector_id", p_choices, 64);
                    enforce_choices_and_value_bounds(&mut patch, "connector_id", 64);
                }
            } else if action == "auto_discover_terminals" {
                for fk in [
                    "port_kind", "mate_face", "port_face", "shell_size", "style", "gender",
                    "mate_x", "mate_y", "mate_z", "mate_dir_x", "mate_dir_y", "mate_dir_z",
                    "port_x", "port_y", "port_z", "port_dir_x", "port_dir_y", "port_dir_z",
                    "insert_depth_mm",
                ] {
                    patch.insert(fk.to_string(), json!({ "visible": false }));
                }
                crate::harness_mod::merge_field_choices(&mut patch, "connector_id", Vec::new(), 64);
                let picked_body = extract_body_from_pick(&body_pick)
                    .or_else(|| extract_body_from_pick(&mate_pick))
                    .or_else(|| extract_body_from_pick(&port_pick));
                let summary = if let Some(bname) = picked_body {
                    patch.insert("body_name".to_string(), json!({ "value": sanitize_dialog_text(&bname, 120) }));
                    format!("단자 자동 탐색 준비: '{bname}' (소켓·핀·단자면 일괄 검출 → 포트 자동 등록, ID 미입력 시 바디명 접두사 사용)")
                } else {
                    "STEP 임포트 커넥터·단자대 바디를 클릭하세요 → inspect.terminals로 소켓·핀·단자면을 자동 검출해 포트로 일괄 등록합니다.".to_string()
                };
                patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&summary, 260) }));
            } else {
                crate::harness_mod::merge_field_choices(&mut patch, "connector_id", Vec::new(), 64);
                let mut info_parts: Vec<String> = Vec::new();
                let picked_body = extract_body_from_pick(&body_pick)
                    .or_else(|| extract_body_from_pick(&mate_pick))
                    .or_else(|| extract_body_from_pick(&port_pick));
                if let Some(bname) = picked_body {
                    patch.insert("body_name".to_string(), json!({ "value": sanitize_dialog_text(&bname, 120) }));
                    info_parts.push(format!("바디={bname}"));
                }
                if let Some((pt, nrm)) = resolve_pick_point_and_normal(&mate_pick) {
                    patch.insert("mate_x".to_string(), json!({ "value": round3(pt[0]) }));
                    patch.insert("mate_y".to_string(), json!({ "value": round3(pt[1]) }));
                    patch.insert("mate_z".to_string(), json!({ "value": round3(pt[2]) }));
                    if let Some(n) = nrm {
                        patch.insert("mate_dir_x".to_string(), json!({ "value": round3(n[0]) }));
                        patch.insert("mate_dir_y".to_string(), json!({ "value": round3(n[1]) }));
                        patch.insert("mate_dir_z".to_string(), json!({ "value": round3(n[2]) }));
                    }
                    info_parts.push(format!("결합점=({:.1},{:.1},{:.1})", pt[0], pt[1], pt[2]));
                }
                if let Some((pt, nrm)) = resolve_pick_point_and_normal(&port_pick) {
                    patch.insert("port_x".to_string(), json!({ "value": round3(pt[0]) }));
                    patch.insert("port_y".to_string(), json!({ "value": round3(pt[1]) }));
                    patch.insert("port_z".to_string(), json!({ "value": round3(pt[2]) }));
                    if let Some(n) = nrm {
                        patch.insert("port_dir_x".to_string(), json!({ "value": round3(n[0]) }));
                        patch.insert("port_dir_y".to_string(), json!({ "value": round3(n[1]) }));
                        patch.insert("port_dir_z".to_string(), json!({ "value": round3(n[2]) }));
                    }
                    info_parts.push(format!("인입점=({:.1},{:.1},{:.1})", pt[0], pt[1], pt[2]));
                }
                let summary = if info_parts.is_empty() {
                    format!("뷰포트에서 바디·결합면·인입면을 클릭하면 자동 인식됩니다 (포트 {}개, 클립 {}개)", ports.len(), guides.len())
                } else {
                    format!("자동 인식: {}", info_parts.join(" | "))
                };
                patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&summary, 260) }));
            }
        }
        "mate-connectors" => {
            let p_pick = vals.get("plug_target").and_then(|v| v.as_array()).cloned().unwrap_or_default();
            let r_pick = vals.get("receptacle_target").and_then(|v| v.as_array()).cloned().unwrap_or_default();
            let p_man = vals.get("plug_id").and_then(|v| v.as_str()).unwrap_or("");
            let r_man = vals.get("receptacle_id").and_then(|v| v.as_str()).unwrap_or("");

            let p_id = resolve_port_id_from_pick(&p_pick, p_man, &ports);
            let r_id = resolve_port_id_from_pick(&r_pick, r_man, &ports);
            if let Some(ref id) = p_id {
                if id.chars().count() <= 64 {
                    patch.insert("plug_id".to_string(), json!({ "value": id }));
                }
            }
            if let Some(ref id) = r_id {
                if id.chars().count() <= 64 {
                    patch.insert("receptacle_id".to_string(), json!({ "value": id }));
                }
            }
            let mut ids: Vec<String> = ports.keys().cloned().collect();
            ids.sort();
            let summary = match (p_id, r_id) {
                (Some(p), Some(r)) => format!("결합 준비: {p} → {r}"),
                _ if ids.is_empty() => "등록된 커넥터 포트가 없습니다. 먼저 '커넥터 포트 등록'을 실행해 주세요.".to_string(),
                _ => format!("뷰포트에서 플러그·리셉터클을 클릭하세요 | 등록됨 ({}개): {}", ids.len(), ids.join(", ")),
            };
            patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&summary, 260) }));
            let p_choices = crate::harness_mod::build_port_dropdown_choices(&ports, None, p_man, 64);
            let r_choices = crate::harness_mod::build_port_dropdown_choices(&ports, None, r_man, 64);
            crate::harness_mod::merge_field_choices(&mut patch, "plug_id", p_choices, 64);
            crate::harness_mod::merge_field_choices(&mut patch, "receptacle_id", r_choices, 64);
            enforce_choices_and_value_bounds(&mut patch, "plug_id", 64);
            enforce_choices_and_value_bounds(&mut patch, "receptacle_id", 64);
        }
        "unmate-connectors" => {
            let p_pick = vals.get("plug_target").and_then(|v| v.as_array()).cloned().unwrap_or_default();
            let p_man = vals.get("plug_id").and_then(|v| v.as_str()).unwrap_or("");
            let p_id = resolve_port_id_from_pick(&p_pick, p_man, &ports);
            if let Some(ref id) = p_id {
                if id.chars().count() <= 64 {
                    patch.insert("plug_id".to_string(), json!({ "value": id }));
                }
            }
            let mut ids: Vec<String> = ports.keys().cloned().collect();
            ids.sort();
            let summary = if let Some(p) = p_id {
                let mated = ports
                    .get(&p)
                    .and_then(|rec| rec.get("mated_to"))
                    .and_then(|v| v.as_str())
                    .unwrap_or("미결합");
                format!("선택됨: {p} (현재 결합 대상: {mated})")
            } else if ids.is_empty() {
                "등록된 커넥터 포트가 없습니다.".to_string()
            } else {
                format!("분리할 플러그를 클릭하세요 | 등록됨 ({}개): {}", ids.len(), ids.join(", "))
            };
            patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&summary, 260) }));
            let p_choices = crate::harness_mod::build_port_dropdown_choices(&ports, None, p_man, 64);
            crate::harness_mod::merge_field_choices(&mut patch, "plug_id", p_choices, 64);
            enforce_choices_and_value_bounds(&mut patch, "plug_id", 64);
        }
        "list-ports" => {
            let mut entries_desc: Vec<String> = Vec::new();
            let mut ids: Vec<String> = ports.keys().cloned().collect();
            ids.sort();
            for id in &ids {
                if let Some(rec) = ports.get(id) {
                    let sh = rec.get("shell_size").and_then(|v| v.as_str()).unwrap_or("-");
                    let b = rec.get("body_name").and_then(|v| v.as_str()).unwrap_or("-");
                    let m = rec.get("mated_to").and_then(|v| v.as_str()).map(|x| format!("↔{x}")).unwrap_or_default();
                    entries_desc.push(format!("{id}[{sh}:{b}{m}]"));
                }
            }
            let guides = load_clip_guides_pub();
            let mut g_ids: Vec<String> = guides.keys().cloned().collect();
            g_ids.sort();
            let summary = if entries_desc.is_empty() && g_ids.is_empty() {
                "등록된 커넥터 포트나 클립 가이드가 없습니다.".to_string()
            } else if g_ids.is_empty() {
                format!("등록 포트 ({}개): {}", entries_desc.len(), entries_desc.join(", "))
            } else if entries_desc.is_empty() {
                format!("등록 클립·덕트 ({}개): {}", g_ids.len(), g_ids.join(", "))
            } else {
                format!(
                    "포트({}개): {} | 클립({}개): {}",
                    entries_desc.len(),
                    entries_desc.join(", "),
                    g_ids.len(),
                    g_ids.join(", ")
                )
            };
            patch.insert("selected_info".to_string(), json!({ "value": sanitize_dialog_text(&summary, 280) }));
        }
        _ => {}
    }

    Ok(Value::Object(patch).to_string())
}

fn register_port(p: &RegisterPortParams) -> Result<String, PluginError> {
    // 0) 등록 해제 (`delete` / `clear_all`)
    if p.action == "clear_all" {
        if p.port_kind == "clip_guide" {
            let guides = load_clip_guides_pub();
            if guides.is_empty() {
                return Err(invalid_input("action", "삭제할 등록된 클립/덕트 가이드가 없습니다."));
            }
            let mut ids: Vec<String> = guides.keys().cloned().collect();
            ids.sort();
            if !is_preview_mode() {
                let mut g_patch = serde_json::Map::new();
                for k in &ids {
                    g_patch.insert(k.clone(), Value::Null);
                }
                let _ = run_cmd("storage.patch", json!({ "patch": { "clip_guides": Value::Object(g_patch) } }));
            }
            log_msg(Level::Info, &format!("[Clip-Guide] 등록 클립 가이드 전체 삭제 완료 ({}개): {}", ids.len(), ids.join(", ")));
            return Ok(json!({ "status": "ok", "mode": "clear_clip_guides", "deleted_ids": ids }).to_string());
        } else {
            let ports = load_ports();
            if ports.is_empty() {
                return Err(invalid_input("action", "삭제할 등록된 커넥터 포트가 없습니다."));
            }
            let mut ids: Vec<String> = ports.keys().cloned().collect();
            ids.sort();
            if !is_preview_mode() {
                let mut c_patch = serde_json::Map::new();
                for k in &ids {
                    c_patch.insert(k.clone(), Value::Null);
                }
                let _ = run_cmd("storage.patch", json!({ "patch": { "connectors": Value::Object(c_patch) } }));
            }
            log_msg(Level::Info, &format!("[VG95234] 등록 커넥터 포트 전체 해제 완료 ({}개): {}", ids.len(), ids.join(", ")));
            return Ok(json!({ "status": "ok", "mode": "clear_ports", "deleted_ids": ids }).to_string());
        }
    }
    if p.action == "delete" {
        let ports = load_ports();
        let guides = load_clip_guides_pub();
        let try_guide = || {
            resolve_port_id_from_pick(&p.connector_body, &p.connector_id, &guides)
                .or_else(|| resolve_port_id_from_pick(&p.port_face, &p.connector_id, &guides))
                .or_else(|| resolve_port_id_from_pick(&p.mate_face, &p.connector_id, &guides))
        };
        let try_port = || {
            resolve_port_id_from_pick(&p.connector_body, &p.connector_id, &ports)
                .or_else(|| resolve_port_id_from_pick(&p.port_face, &p.connector_id, &ports))
                .or_else(|| resolve_port_id_from_pick(&p.mate_face, &p.connector_id, &ports))
        };
        let (is_guide, del_id) = if p.port_kind == "clip_guide" {
            if let Some(id) = try_guide() {
                (true, id)
            } else if let Some(id) = try_port() {
                (false, id)
            } else {
                return Err(invalid_input("connector_id", "삭제할 클립/덕트 가이드를 뷰포트에서 클릭하거나 ID를 입력해 주세요."));
            }
        } else if let Some(id) = try_port() {
            (false, id)
        } else if let Some(id) = try_guide() {
            (true, id)
        } else {
            return Err(invalid_input("connector_id", "삭제할 커넥터 포트를 뷰포트에서 클릭하거나 ID를 입력해 주세요."));
        };

        if is_guide {
            delete_clip_guide_pub(&del_id);
            log_msg(Level::Info, &format!("[Clip-Guide] 배선 클립/덕트 가이드 등록 해제 완료: {del_id}"));
            return Ok(json!({ "status": "ok", "mode": "delete_clip_guide", "deleted_id": del_id }).to_string());
        } else {
            delete_port_pub(&del_id);
            log_msg(Level::Info, &format!("[VG95234] 커넥터 포트 등록 해제 완료: {del_id} (3D 바디 삭제는 '3D 커넥터·글랜드·단자대' 삭제 이용)"));
            return Ok(json!({ "status": "ok", "mode": "delete_port", "deleted_id": del_id }).to_string());
        }
    }

    // 0-B) SolidCraft 0.76.0+ `inspect.terminals` 기반 임포트 커넥터·단자대 소켓/핀/단자면 일괄 자동 탐색 & 포트 등록
    if p.action == "auto_discover_terminals" {
        let picked_body = extract_body_from_pick(&p.connector_body)
            .or_else(|| extract_body_from_pick(&p.port_face))
            .or_else(|| extract_body_from_pick(&p.mate_face));
        let body_name = if !p.body_name.trim().is_empty() {
            p.body_name.trim().to_string()
        } else if let Some(b) = picked_body {
            b
        } else {
            return Err(invalid_input(
                "connector_body",
                "단자를 탐색할 임포트 커넥터·단자대 바디를 뷰포트에서 클릭하거나 바디 이름을 입력해 주세요.",
            ));
        };

        let term_res = run_cmd(
            "inspect.terminals",
            json!({
                "bodies": [body_name],
                "max_area": 60.0,
                "max_diameter": 16.0
            }),
        )?;

        let body_entry = term_res
            .get("bodies")
            .and_then(|v| v.as_array())
            .and_then(|arr| {
                arr.iter()
                    .find(|b| b.get("body").and_then(|n| n.as_str()) == Some(body_name.as_str()))
                    .or_else(|| arr.first())
            });

        // (kind, point, dir, radius_or_area_hint)
        let mut raw_cands: Vec<(&'static str, [f64; 3], [f64; 3], f64)> = Vec::new();
        if let Some(be) = body_entry {
            for (arr_key, kind_tag) in [("sockets", "socket"), ("pins", "pin")] {
                if let Some(items) = be.get(arr_key).and_then(|v| v.as_array()) {
                    for it in items {
                        let Some(orig) = parse_vec3(it.get("origin")) else { continue; };
                        let axis = vec_norm(parse_vec3(it.get("axis")).unwrap_or([0.0, 0.0, 1.0]));
                        let len = it.get("length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0).max(0.0);
                        let rad = it.get("radius_mm").and_then(|v| v.as_f64()).unwrap_or(1.5).max(0.2);
                        let tip = [
                            orig[0] + axis[0] * len,
                            orig[1] + axis[1] * len,
                            orig[2] + axis[2] * len,
                        ];
                        raw_cands.push((kind_tag, tip, axis, rad));
                    }
                }
            }
            for (arr_key, kind_tag) in [("tips", "tip"), ("floors", "floor")] {
                if let Some(items) = be.get(arr_key).and_then(|v| v.as_array()) {
                    for it in items {
                        let Some(pt) = parse_vec3(it.get("center")).or_else(|| parse_vec3(it.get("point_inside"))) else {
                            continue;
                        };
                        let nrm = vec_norm(parse_vec3(it.get("normal")).unwrap_or([0.0, 0.0, 1.0]));
                        let area = it.get("area_mm2").and_then(|v| v.as_f64()).unwrap_or(4.0).max(0.1);
                        raw_cands.push((kind_tag, pt, nrm, (area / std::f64::consts::PI).sqrt()));
                    }
                }
            }
        }

        // 1.0mm 이내 중복 단자 통합 후 공간 좌표 순(X→Y→Z)으로 안정 정렬 (최대 24개)
        let mut dedup: Vec<(&'static str, [f64; 3], [f64; 3], f64)> = Vec::new();
        for c in raw_cands {
            let near = dedup.iter().any(|e| {
                let dx = e.1[0] - c.1[0];
                let dy = e.1[1] - c.1[1];
                let dz = e.1[2] - c.1[2];
                (dx * dx + dy * dy + dz * dz).sqrt() < 1.0
            });
            if !near {
                dedup.push(c);
            }
        }
        dedup.sort_by(|a, b| {
            let ka = ((a.1[0] * 2.0).round() as i64, (a.1[1] * 2.0).round() as i64, (a.1[2] * 2.0).round() as i64);
            let kb = ((b.1[0] * 2.0).round() as i64, (b.1[1] * 2.0).round() as i64, (b.1[2] * 2.0).round() as i64);
            ka.cmp(&kb)
        });
        dedup.truncate(24);

        if dedup.is_empty() {
            return Err(invalid_input(
                "connector_body",
                format!("'{body_name}'에서 자동 검출 가능한 소켓·핀·단자면을 찾지 못했습니다. 수동 '등록/갱신' 모드를 사용해 주세요."),
            ));
        }

        let prefix: String = if !p.connector_id.trim().is_empty() {
            p.connector_id.trim().chars().take(32).collect()
        } else {
            let clean: String = body_name
                .chars()
                .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '-')
                .take(24)
                .collect();
            if clean.is_empty() { "TERM".to_string() } else { clean }
        };

        let mut created_ids: Vec<String> = Vec::with_capacity(dedup.len());
        let mut patch_map = serde_json::Map::new();
        let stub_mm = p.default_stub_mm.clamp(5.0, 120.0);

        for (i, (kind, pt, dir, rad)) in dedup.iter().enumerate() {
            let pid = format!("{prefix}_P{}", i + 1);
            let pt_r = [round3(pt[0]), round3(pt[1]), round3(pt[2])];
            let dir_r = [round3(dir[0]), round3(dir[1]), round3(dir[2])];
            let gender = if *kind == "socket" || *kind == "floor" { "receptacle" } else { "plug" };
            let rec = json!({
                "connector_id": pid,
                "body_name": body_name,
                "hardware_family": "imported_terminal",
                "shell_size": format!("{kind}(r{:.1})", rad),
                "style": "discovered",
                "gender": gender,
                "mate_anchor": { "xyz_mm": pt_r, "dir_xyz": dir_r },
                "cable_port": { "xyz_mm": pt_r, "dir_xyz": dir_r },
                "default_stub_mm": stub_mm,
                "insert_depth_mm": 0.0,
                "mated_to": null
            });
            if is_preview_mode() {
                let _ = run_cmd(
                    "solid.sphere",
                    json!({ "radius": rad.clamp(0.8, 3.0), "center": pt_r, "operation": "new", "body_name": format!("{pid}_TermMk") }),
                );
            } else {
                patch_map.insert(pid.clone(), rec);
            }
            created_ids.push(pid);
        }

        if !is_preview_mode() && !patch_map.is_empty() {
            let _ = run_cmd(
                "storage.patch",
                json!({ "patch": { "connectors": Value::Object(patch_map) } }),
            );
        }

        log_msg(
            Level::Info,
            &format!(
                "[Terminals] '{body_name}' 단자 자동 탐색 완료: {}개 포트 등록 ({})",
                created_ids.len(),
                created_ids.join(", ")
            ),
        );
        return Ok(json!({
            "status": "ok",
            "mode": "auto_discover_terminals",
            "body_name": body_name,
            "count": created_ids.len(),
            "registered_ids": created_ids
        })
        .to_string());
    }

    // 배선 클립/덕트 통과 가이드 등록 모드 (`port_kind == "clip_guide"`)
    if p.port_kind == "clip_guide" {
        let guides = load_clip_guides_pub();
        let gid = if !p.connector_id.trim().is_empty() {
            p.connector_id.trim().to_string()
        } else {
            format!("CLIP_{}", guides.len() + 1)
        };
        let picked_body = extract_body_from_pick(&p.port_face)
            .or_else(|| extract_body_from_pick(&p.mate_face))
            .or_else(|| extract_body_from_pick(&p.connector_body))
            .unwrap_or_else(|| p.body_name.trim().to_string());
        let (pt, nrm) = resolve_pick_point_and_normal(&p.port_face)
            .or_else(|| resolve_pick_point_and_normal(&p.mate_face))
            .or_else(|| resolve_pick_point_and_normal(&p.connector_body))
            .unwrap_or(([p.port_x, p.port_y, p.port_z], Some([p.port_dir_x, p.port_dir_y, p.port_dir_z])));
        let dir = vec_norm(nrm.unwrap_or([p.port_dir_x, p.port_dir_y, p.port_dir_z]));
        let rec = json!({
            "guide_id": gid,
            "kind": "clip_guide",
            "body_name": picked_body,
            "xyz_mm": pt,
            "dir_xyz": dir,
            "bore_mm": p.default_stub_mm.clamp(3.0, 80.0)
        });
        if is_preview_mode() {
            let _ = run_cmd("solid.sphere", json!({ "radius": 2.5, "center": pt, "operation": "new", "body_name": format!("{gid}_GuideMk") }));
        } else {
            save_clip_guide_pub(&gid, rec.clone());
        }
        log_msg(
            Level::Info,
            &format!("[Clip-Guide] 배선 클립/덕트 가이드 등록 완료: {gid} ({:.1},{:.1},{:.1})", pt[0], pt[1], pt[2]),
        );
        return Ok(json!({ "status": "ok", "mode": "register_clip_guide", "guide": rec }).to_string());
    }

    let picked_body = extract_body_from_pick(&p.connector_body)
        .or_else(|| extract_body_from_pick(&p.mate_face))
        .or_else(|| extract_body_from_pick(&p.port_face));
    let body_name = if !p.body_name.trim().is_empty() {
        p.body_name.trim().to_string()
    } else if let Some(b) = picked_body {
        b
    } else {
        return Err(invalid_input(
            "body_name",
            "뷰포트에서 커넥터 바디/면을 클릭하거나 대상 바디 이름을 입력해 주세요.",
        ));
    };

    let cid = if !p.connector_id.trim().is_empty() {
        p.connector_id.trim().to_string()
    } else {
        let ports = load_ports();
        let pfx = if p.gender == "receptacle" { "J" } else { "P" };
        format!("{pfx}{}", ports.len() + 1)
    };

    let (mate_pt, mate_dir_raw) = if let Some((pt, nrm)) = resolve_pick_point_and_normal(&p.mate_face) {
        (pt, nrm.unwrap_or([p.mate_dir_x, p.mate_dir_y, p.mate_dir_z]))
    } else {
        ([p.mate_x, p.mate_y, p.mate_z], [p.mate_dir_x, p.mate_dir_y, p.mate_dir_z])
    };
    let (port_pt, port_dir_raw) = if let Some((pt, nrm)) = resolve_pick_point_and_normal(&p.port_face) {
        (pt, nrm.unwrap_or([p.port_dir_x, p.port_dir_y, p.port_dir_z]))
    } else {
        ([p.port_x, p.port_y, p.port_z], [p.port_dir_x, p.port_dir_y, p.port_dir_z])
    };

    let mate_dir = vec_norm(mate_dir_raw);
    let port_dir = vec_norm(port_dir_raw);
    let rec = json!({
        "connector_id": cid,
        "body_name": body_name,
        "shell_size": p.shell_size,
        "style": p.style,
        "gender": p.gender,
        "mate_anchor": { "xyz_mm": mate_pt, "dir_xyz": mate_dir },
        "cable_port": { "xyz_mm": port_pt, "dir_xyz": port_dir },
        "default_stub_mm": p.default_stub_mm,
        "insert_depth_mm": p.insert_depth_mm,
        "mated_to": null
    });
    if is_preview_mode() {
        let _ = run_cmd("solid.sphere", json!({ "radius": 2.0, "center": mate_pt, "operation": "new", "body_name": format!("{cid}_MateMk") }));
        let _ = run_cmd("solid.sphere", json!({ "radius": 1.6, "center": port_pt, "operation": "new", "body_name": format!("{cid}_PortMk") }));
    } else {
        save_port(&cid, rec.clone());
    }
    log_msg(Level::Info, &format!("[VG95234] 포트 등록 완료: {cid} [Shell {}] ({body_name})", p.shell_size));
    Ok(json!({ "status": "ok", "connector": rec }).to_string())
}

fn ensure_port_with_legacy(
    target: &[Value],
    manual_id: &str,
    ports: &mut serde_json::Map<String, Value>,
) -> Option<String> {
    if let Some(id) = resolve_port_id_from_pick(target, manual_id, ports) {
        if !ports.contains_key(&id) {
            if let Some(bname) = extract_body_from_pick(target) {
                if let Some((lid, rec)) = crate::harness_mod::resolve_legacy_harness_port_from_body(bname.as_str()) {
                    if !is_preview_mode() {
                        save_port(&lid, rec.clone());
                    }
                    ports.insert(lid.clone(), rec);
                    return Some(lid);
                }
            }
            return None;
        }
        return Some(id);
    }
    None
}

fn mate_connectors(p: &MateParams) -> Result<String, PluginError> {
    let mut ports = load_ports();
    let plug_id = ensure_port_with_legacy(&p.plug_target, &p.plug_id, &mut ports)
        .ok_or_else(|| invalid_input("plug_id", "등록된 플러그를 뷰포트에서 클릭하거나 ID를 입력해 주세요."))?;
    let recp_id = ensure_port_with_legacy(&p.receptacle_target, &p.receptacle_id, &mut ports)
        .ok_or_else(|| invalid_input("receptacle_id", "등록된 리셉터클을 뷰포트에서 클릭하거나 ID를 입력해 주세요."))?;
    if plug_id == recp_id {
        return Err(invalid_input("receptacle_id", "같은 커넥터(또는 같은 끝단의 하위 바디)끼리는 결합할 수 없습니다."));
    }

    let plug = ports[&plug_id].clone();
    let recp = ports[&recp_id].clone();

    let plug_bodies = connector_bodies_to_move(&plug);
    let plug_mate = parse_vec3(plug.get("mate_anchor").and_then(|a| a.get("xyz_mm"))).unwrap_or([0.0, 0.0, 0.0]);
    let recp_mate = parse_vec3(recp.get("mate_anchor").and_then(|a| a.get("xyz_mm"))).unwrap_or([0.0, 0.0, 0.0]);
    let recp_dir = vec_norm(parse_vec3(recp.get("mate_anchor").and_then(|a| a.get("dir_xyz"))).unwrap_or([0.0, 0.0, 1.0]));

    let target = [
        recp_mate[0] + recp_dir[0] * p.mate_gap_mm,
        recp_mate[1] + recp_dir[1] * p.mate_gap_mm,
        recp_mate[2] + recp_dir[2] * p.mate_gap_mm,
    ];
    let delta = [target[0] - plug_mate[0], target[1] - plug_mate[1], target[2] - plug_mate[2]];

    let harness_ref = plug
        .get("harness_id")
        .and_then(|v| v.as_str())
        .zip(plug.get("harness_end").and_then(|v| v.as_str()));

    let mut reswept = false;
    if !is_preview_mode() {
        if let Some((hid, hend)) = harness_ref {
            if crate::harness_mod::resweep_harness_endpoint_by_delta(hid, hend == "start", delta).is_ok() {
                reswept = true;
            }
        }
    }
    if !reswept {
        run_cmd("solid.move", json!({ "bodies": plug_bodies, "translate": delta }))?;
    }

    if !is_preview_mode() {
        let mut updated = if reswept {
            load_ports().get(&plug_id).cloned().unwrap_or_else(|| plug.clone())
        } else {
            plug.clone()
        };
        if !reswept {
            let plug_port = parse_vec3(plug.get("cable_port").and_then(|a| a.get("xyz_mm"))).unwrap_or([0.0, 0.0, 0.0]);
            updated["mate_anchor"]["xyz_mm"] = json!(target);
            updated["cable_port"]["xyz_mm"] = json!([plug_port[0] + delta[0], plug_port[1] + delta[1], plug_port[2] + delta[2]]);
        }
        updated["mated_to"] = json!(recp_id);
        save_port(&plug_id, updated);

        let mut updated_recp = recp.clone();
        updated_recp["mated_to"] = json!(plug_id);
        save_port(&recp_id, updated_recp);
    }

    log_msg(Level::Info, &format!("[VG95234] 결합 완료: {plug_id} -> {recp_id} (Δ={delta:?}, 재스윕={reswept})"));
    Ok(json!({ "status": "ok", "plug_id": plug_id, "receptacle_id": recp_id, "delta_mm": delta, "reswept": reswept }).to_string())
}

fn unmate_connectors(p: &UnmateParams) -> Result<String, PluginError> {
    let mut ports = load_ports();
    let plug_id = ensure_port_with_legacy(&p.plug_target, &p.plug_id, &mut ports)
        .ok_or_else(|| invalid_input("plug_id", "분리할 플러그를 뷰포트에서 클릭하거나 ID를 입력해 주세요."))?;
    let plug = ports[&plug_id].clone();
    let plug_bodies = connector_bodies_to_move(&plug);
    let plug_mate = parse_vec3(plug.get("mate_anchor").and_then(|a| a.get("xyz_mm"))).unwrap_or([0.0, 0.0, 0.0]);
    let plug_dir = vec_norm(parse_vec3(plug.get("mate_anchor").and_then(|a| a.get("dir_xyz"))).unwrap_or([0.0, 0.0, -1.0]));

    let delta = [-plug_dir[0] * p.separate_mm, -plug_dir[1] * p.separate_mm, -plug_dir[2] * p.separate_mm];
    let harness_ref = plug
        .get("harness_id")
        .and_then(|v| v.as_str())
        .zip(plug.get("harness_end").and_then(|v| v.as_str()));

    let mut reswept = false;
    if !is_preview_mode() {
        if let Some((hid, hend)) = harness_ref {
            if crate::harness_mod::resweep_harness_endpoint_by_delta(hid, hend == "start", delta).is_ok() {
                reswept = true;
            }
        }
    }
    if !reswept {
        run_cmd("solid.move", json!({ "bodies": plug_bodies, "translate": delta }))?;
    }

    if !is_preview_mode() {
        let prev_mate = plug.get("mated_to").and_then(|v| v.as_str()).map(String::from);
        let mut updated = if reswept {
            load_ports().get(&plug_id).cloned().unwrap_or_else(|| plug.clone())
        } else {
            plug.clone()
        };
        if !reswept {
            let plug_port = parse_vec3(plug.get("cable_port").and_then(|a| a.get("xyz_mm"))).unwrap_or([0.0, 0.0, 0.0]);
            updated["mate_anchor"]["xyz_mm"] = json!([plug_mate[0] + delta[0], plug_mate[1] + delta[1], plug_mate[2] + delta[2]]);
            updated["cable_port"]["xyz_mm"] = json!([plug_port[0] + delta[0], plug_port[1] + delta[1], plug_port[2] + delta[2]]);
        }
        updated["mated_to"] = Value::Null;
        save_port(&plug_id, updated);

        if let Some(rid) = prev_mate {
            if let Some(rrec) = ports.get(&rid) {
                if rrec.get("mated_to").and_then(|v| v.as_str()) == Some(plug_id.as_str()) {
                    let mut ur = rrec.clone();
                    ur["mated_to"] = Value::Null;
                    save_port(&rid, ur);
                }
            }
        }
    }

    log_msg(Level::Info, &format!("[VG95234] 분리 완료: {plug_id} (거리={}mm)", p.separate_mm));
    Ok(json!({ "status": "ok", "plug_id": plug_id, "delta_mm": delta }).to_string())
}

fn list_ports(p: &ListPortsParams) -> Result<String, PluginError> {
    let ports = load_ports();
    let guides = load_clip_guides_pub();
    let id = p.connector_id.trim();
    if !id.is_empty() {
        if let Some(rec) = ports.get(id).cloned() {
            return Ok(json!({ "status": "ok", "connector": rec }).to_string());
        }
        if let Some(grec) = guides.get(id).cloned() {
            return Ok(json!({ "status": "ok", "clip_guide": grec }).to_string());
        }
        return Err(invalid_input("connector_id", "등록된 커넥터 또는 클립 가이드 ID를 찾을 수 없습니다."));
    }
    let mut ids: Vec<String> = ports.keys().cloned().collect();
    ids.sort();
    let mut g_ids: Vec<String> = guides.keys().cloned().collect();
    g_ids.sort();
    Ok(json!({
        "status": "ok",
        "count": ids.len(),
        "ids": ids,
        "connectors": ports,
        "clip_guide_count": g_ids.len(),
        "clip_guide_ids": g_ids,
        "clip_guides": guides
    })
    .to_string())
}

pub(crate) fn execute_vg95234_entry(entry: &str, params: &str) -> Result<String, PluginError> {
    match entry {
        "register-port" => {
            let p: RegisterPortParams = serde_json::from_str(params).map_err(|e| invalid_input("params", e.to_string()))?;
            register_port(&p)
        }
        "mate-connectors" => {
            let p: MateParams = serde_json::from_str(params).map_err(|e| invalid_input("params", e.to_string()))?;
            mate_connectors(&p)
        }
        "unmate-connectors" => {
            let p: UnmateParams = serde_json::from_str(params).map_err(|e| invalid_input("params", e.to_string()))?;
            unmate_connectors(&p)
        }
        "list-ports" => {
            let p: ListPortsParams = serde_json::from_str(params).map_err(|e| invalid_input("params", e.to_string()))?;
            list_ports(&p)
        }
        other => Err(invalid_input("entry", format!("알 수 없는 엔트리: {other}"))),
    }
}
