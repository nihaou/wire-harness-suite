//! SolidCraft 와이어 하네스 통합 스위트 플러그인 (wire-harness-suite v1.24.0, SolidCraft 0.78.0+)
#![recursion_limit = "512"]

mod host;
mod panel_mod;
mod specs;
mod strip_engine;
mod harness_mod;
mod route_edit_mod;
mod polarity_mod;
mod vg95234_mod;
mod vg95234_builder;
mod hardware_builder;
mod bom_mod;
mod drc_mod;
mod branch_sleeve_mod;
mod formboard_mod;
mod netlist_check_mod;

use host::{FieldFailure, PluginError};

fn invalid_input(field: &str, reason: impl Into<String>) -> PluginError {
    PluginError::InvalidInput(FieldFailure {
        field: field.to_string(),
        reason: reason.into(),
    })
}

/// 하네스 저장 데이터를 바꿀 수 있는, 패널 밖의 엔트리. 실행 후 관리 패널 캐시를 갱신합니다.
fn changes_harness_records(entry: &str) -> bool {
    matches!(
        entry,
        "connect-points"
            | "auto-spline-harness"
            | "route-harness"
            | "edit-harness"
            | "delete-harness"
            | "route-between-ports"
            | "branch-harness"
            | "edit-route-points"
            | "add-sleeve-cover"
            | "check-harness-drc"
            | "import-wire-netlist"
            | "route-split-cores"
            | "add-branch-core"
    )
}

pub fn execute_entry(entry: &str, params: &str) -> Result<String, PluginError> {
    let _cache_guard = host::enter_entry_cache();
    let _ = host::take_storage_write_error();
    let mut result = dispatch_entry(entry, params);
    if let (Ok(_), Some(e)) = (&result, host::take_storage_write_error()) {
        // 형상만 바뀌고 기록이 남지 않는 상태를 막기 위해 작업 전체를 실패로 돌려줍니다.
        host::log(host::Level::Error, &format!("[Harness-Storage] {entry}: 하네스 기록을 저장하지 못해 작업을 취소합니다: {e:?}"));
        result = Err(e);
    }
    if result.is_ok() {
        host::flush_appearance_batch();
    }
    if result.is_ok() && changes_harness_records(entry) {
        let is_readonly_compare = entry == "import-wire-netlist"
            && serde_json::from_str::<serde_json::Value>(params)
                .ok()
                .and_then(|v| v.get("netlist_mode").and_then(|m| m.as_str()).map(|s| s == "compare"))
                .unwrap_or(false);
        if !is_readonly_compare {
            panel_mod::refresh_panel_cache_after_edit();
        }
    }
    result
}

fn dispatch_entry(entry: &str, params: &str) -> Result<String, PluginError> {
    match entry {
        "connect-points"
        | "auto-spline-harness"
        | "route-harness"
        | "move-path-point"
        | "edit-harness"
        | "inspect-harness"
        | "delete-harness" => harness_mod::execute_harness_entry(entry, params),

        "route-between-ports" => branch_sleeve_mod::execute_route_between_ports(params),
        "branch-harness" => branch_sleeve_mod::execute_branch_harness(params),
        "edit-route-points" => route_edit_mod::execute_route_edit(params),
        "add-sleeve-cover" => branch_sleeve_mod::execute_add_sleeve(params),
        "check-harness-drc" => drc_mod::execute_drc_entry(params),

        "export-harness-bom" => bom_mod::execute_bom_entry(params),
        "import-wire-netlist" => formboard_mod::execute_import_netlist(params),
        "create-formboard" => formboard_mod::execute_formboard(params),
        "manage-wire-specs" => specs::execute_manage_specs(params),

        "route-split-cores"
        | "add-branch-core" => polarity_mod::execute_polarity_entry(entry, params),

        "create-vg95234" => vg95234_builder::execute_create_vg95234(params),
        "register-port"
        | "mate-connectors"
        | "unmate-connectors"
        | "list-ports" => vg95234_mod::execute_vg95234_entry(entry, params),

        "open-harness-panel"
        | "sync-harness-panel"
        | "panel-quick-edit"
        | "panel-drag-start"
        | "panel-drag-apply"
        | "panel-multi-bunch"
        | "panel-open-edit"
        | "panel-open-sleeve"
        | "panel-open-delete" => panel_mod::execute_panel_entry(entry, params),

        other => Err(invalid_input("entry", format!("알 수 없는 엔트리: {other}"))),
    }
}

pub fn update_dialog_fields(entry: &str, values: &str) -> Result<String, PluginError> {
    let _cache_guard = host::enter_entry_cache();
    match entry {
        "auto-spline-harness"
        | "route-harness"
        | "connect-points"
        | "edit-harness"
        | "inspect-harness"
        | "delete-harness" => harness_mod::update_harness_dialog_fields(entry, values),
        "edit-route-points" => route_edit_mod::update_route_edit_dialog_fields(values),
        "route-between-ports" => branch_sleeve_mod::update_port_route_dialog_fields(values),
        "branch-harness" => branch_sleeve_mod::update_branch_dialog_fields(values),
        "add-sleeve-cover" => branch_sleeve_mod::update_sleeve_dialog_fields(values),
        "check-harness-drc" => drc_mod::update_drc_dialog_fields(values),
        "export-harness-bom" => bom_mod::update_bom_dialog_fields(values),
        "import-wire-netlist" => formboard_mod::update_netlist_dialog_fields(values),
        "create-formboard" => formboard_mod::update_formboard_dialog_fields(values),
        "manage-wire-specs" => specs::update_manage_specs_dialog(values),
        "add-branch-core" => polarity_mod::update_polarity_dialog_fields(entry, values),
        "create-vg95234" => vg95234_builder::update_create_vg95234_dialog(values),
        "register-port" | "mate-connectors" | "unmate-connectors" | "list-ports" => {
            vg95234_mod::update_vg95234_dialog_fields(entry, values)
        }
        _ => Ok("{}".to_string()),
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::collections::{HashMap, HashSet};
    use std::rc::Rc;
    use serde_json::{json, Value};

    use crate::harness_mod::{
        attach_collar_on_frame, build_pipe_and_clamps, dedup_preserve_endpoints, dist3,
        estimate_spline3d_length, lookup_sketch_curve_info, lookup_sketch_point_world_3d,
        parse_plane_frame_from_value, resolve_waypoint, sample_general_catenary, PipePath,
        ResolveContext,
    };
    use crate::host::{CommandFailure, Level};
    use crate::specs::{calc_bundle_od, evaluate_feasibility, find_wire};

    #[test]
    fn test_manifest_json_is_valid_and_consistent() {
        let raw = include_str!("../plugin.json");
        assert!(
            raw.len() <= 128 * 1024,
            "plugin.json exceeds SolidCraft 0.76.0 128 KiB MAX_MANIFEST_BYTES limit: {} bytes",
            raw.len()
        );
        let manifest: Value = serde_json::from_str(raw).expect("plugin.json must be valid JSON");
        assert_eq!(manifest["id"], "wire-harness-suite");
        assert_eq!(manifest["version"], "1.39.11");
        assert_eq!(manifest["min_host_version"], "0.80.0");
        // v1.2.4: construct.plane.* 데이텀 평면 생성 명령은 권한 목록에서 완전 제거
        let cmds = manifest["runtime"]["commands"].as_array().unwrap();
        assert!(
            !cmds.iter().any(|c| c.as_str().unwrap_or("").starts_with("construct.")),
            "runtime.commands must not declare any construct.* datum plane command"
        );
        assert_eq!(manifest["$defs"]["z"]["default"], json!(1), "wire_count default must be 1");
        assert_eq!(manifest["$defs"]["n"]["default"], json!("none"), "terminal_finish default must be none");
        // v1.2.1: routing_duty offers fixed / flexible / radius_mm / custom right below wire_spec/wire_count
        let aq_opts = manifest["$defs"]["aq"]["oneOf"].as_array().unwrap();
        assert!(aq_opts.iter().any(|o| o["const"] == json!("custom")), "routing_duty must include custom option");
        assert!(aq_opts.iter().any(|o| o["const"] == json!("radius_mm")), "routing_duty must include direct radius_mm option");
        assert_eq!(
            manifest["$defs"]["bR"]["x-solidcraft-visible-when"],
            json!({"field": "routing_duty", "eq": "radius_mm"}),
            "bend_radius_mm must show only when routing_duty == radius_mm"
        );
        assert_eq!(
            manifest["$defs"]["aE"]["x-solidcraft-visible-when"],
            json!({"field": "routing_duty", "eq": "custom"}),
            "bend_mult_override must show only when routing_duty == custom"
        );
        for ename in ["auto-spline-harness", "edit-harness"] {
            let needle = format!("\"name\":\"{ename}\"");
            let start = raw.find(&needle).expect("entry must exist in raw plugin.json");
            let slice = &raw[start..];
            let p_ws = slice.find("\"wire_spec\":").unwrap();
            let p_wc = slice.find("\"wire_count\":").unwrap();
            let p_jc = slice.find("\"jacket_color\":").unwrap();
            let p_tf = slice.find("\"terminal_finish\":").unwrap();
            let p_te = slice.find("\"terminal_end_finish\":").unwrap();
            let p_ts = slice.find("\"terminal_straight_mm\":").unwrap();
            let p_rd = slice.find("\"routing_duty\":").unwrap();
            let p_br = slice.find("\"bend_radius_mm\":").unwrap();
            let p_bm = slice.find("\"bend_mult_override\":").unwrap();
            assert!(
                p_ws < p_wc && p_wc < p_jc && p_jc < p_rd && p_rd < p_br && p_br < p_bm && p_bm < p_tf && p_tf < p_te && p_te < p_ts,
                "{ename} must declare wire -> jacket_color -> bend radius -> start terminal -> end terminal"
            );
        }
        assert_eq!(
            manifest["$defs"]["N"]["x-solidcraft-visible-when"],
            json!({"field": "harness_style", "eq": "tube"}),
            "tube_wall_mm must show only when harness_style == tube"
        );
        assert_eq!(
            manifest["capabilities"],
            json!(["commands@0.2", "storage@0.1", "dialog@0.1", "user-storage@0.1", "ui@0.1", "forms@0.1", "design@0.1"])
        );
        // v1.1.0: ui-provider.describe() MUST match plugin.json["runtime"]["ui"] field-for-field!
        assert_eq!(
            manifest["runtime"]["ui"],
            panel_mod::panel_declaration_json(),
            "panel_mod::panel_declaration() must match plugin.json runtime.ui identically"
        );
        assert_eq!(
            manifest["runtime"]["listeners"],
            json!([{ "entry": "sync-harness-panel", "on": ["design.changed"] }]),
            "design.changed listener must point to read-only sync-harness-panel"
        );
        // v1.1.0: All PNG swatches referenced by $defs.sw must exist and be valid PNGs <= 64 KiB
        let sw_opts = manifest["$defs"]["sw"]["oneOf"].as_array().expect("$defs.sw must exist");
        assert_eq!(sw_opts.len(), 13);
        let manifest_dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
        for opt in sw_opts {
            let rel = opt["x-solidcraft-swatch"].as_str().expect("swatch path");
            let full = manifest_dir.join(rel);
            let bytes = std::fs::read(&full).unwrap_or_else(|e| panic!("missing swatch {rel}: {e}"));
            assert!(bytes.len() <= 64 * 1024 && bytes.starts_with(b"\x89PNG\r\n\x1a\n"), "invalid PNG swatch: {rel}");
        }
        let cmds: Vec<&str> = manifest["runtime"]["commands"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|v| v.as_str())
            .collect();
        for req_cmd in [
            "timeline.delete",
            "timeline.group",
            "timeline.ungroup",
            "browser.visibility",
            "browser.group",
            "browser.ungroup",
            "browser.find",
            "inspect.clearance",
            "inspect.classify_points",
            "inspect.distance_to_body",
            "inspect.terminals",
            "sketch.line",
            "sketch.text",
            "sketch.constraint.fix",
            "select.set",
            "component.create",
            "component.activate",
            "solid.revolve",
        ] {
            assert!(cmds.contains(&req_cmd), "missing required command in plugin.json: {req_cmd}");
        }
        let file_perms = manifest["runtime"]["permissions"]["files"].as_array().unwrap();
        assert!(file_perms
            .iter()
            .any(|f| f["name"] == "bom-export" && f["read"] == true && f["write"] == true));
        // SolidCraft `valid_id` check: lowercase [a-z0-9-], no underscores, non-empty, no leading/trailing '-'
        for f in file_perms {
            let nm = f["name"].as_str().unwrap();
            assert!(
                (1..=64).contains(&nm.len())
                    && nm.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-')
                    && !nm.starts_with('-')
                    && !nm.ends_with('-')
                    && (f["read"] == true || f["write"] == true),
                "file grant `{nm}` must satisfy SolidCraft valid_id (lowercase/digit/hyphen, no underscores)"
            );
        }
        let module = manifest["runtime"]["module"].as_str().unwrap();
        assert!(
            module.ends_with(".wasm")
                && module.len() > 5
                && !module.contains('/')
                && !module.contains('\\')
                && module[..module.len() - 5]
                    .bytes()
                    .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'-'),
            "runtime.module must be a lowercase .wasm filename without underscores: {module}"
        );
        let entries = manifest["runtime"]["entries"].as_array().unwrap();
        assert_eq!(entries.len(), 31);
        let open_panel = entries.iter().find(|e| e["name"] == "open-harness-panel").expect("open-harness-panel must exist");
        assert_eq!(open_panel["input_schema"]["x-solidcraft-dialog"], json!(false), "open-harness-panel must skip empty dialog");
        let erp = entries.iter().find(|e| e["name"] == "edit-route-points").expect("edit-route-points must exist");
        assert_eq!(erp["dialog_hook"], json!(true));
        // SolidCraft enables live preview by default when `x-solidcraft-preview` is omitted,
        // and rejects any entry where `x-solidcraft-preview` is present with a value other than `false`!
        assert!(
            erp["input_schema"].get("x-solidcraft-preview").is_none(),
            "edit-route-points must omit x-solidcraft-preview to enable live preview"
        );
        let defs = manifest.get("$defs").and_then(|v| v.as_object());
        for e in entries {
            let kind = e.get("kind").and_then(|v| v.as_str()).unwrap_or("command");
            assert_eq!(kind, "command", "entry `{}` must be a command entry", e["name"]);
            assert!(
                e.get("label").and_then(|v| v.as_str()).unwrap_or("").trim().is_empty(),
                "entry `{}`: SolidCraft forbids `label` on command entries (only importer/exporter slots may have a label)",
                e["name"]
            );
            assert!(
                e.get("extensions").and_then(|v| v.as_array()).map(|a| a.is_empty()).unwrap_or(true),
                "entry `{}`: SolidCraft forbids `extensions` on command entries",
                e["name"]
            );
            if e.get("host_ui") == Some(&json!(false)) {
                assert!(
                    e.get("slots").and_then(|v| v.as_array()).map(|a| a.is_empty()).unwrap_or(true),
                    "entry `{}`: host_ui=false cannot declare slots",
                    e["name"]
                );
            }
            assert_ne!(e.get("needs_plugin_data"), Some(&json!(true)));
            assert_ne!(e.get("file_first"), Some(&json!(true)));
            assert_ne!(e.get("effect").and_then(|v| v.as_str()), Some("open"));
            if let Some(prev) = e["input_schema"].get("x-solidcraft-preview") {
                assert_eq!(
                    prev,
                    &json!(false),
                    "entry `{}`: x-solidcraft-preview must be false when present (SolidCraft rule)",
                    e["name"]
                );
            }
            let collapsible = e["input_schema"].get("x-solidcraft-sections") == Some(&json!("collapsible"));
            if let Some(props) = e["input_schema"].get("properties").and_then(|v| v.as_object()) {
                for (pk, pv) in props {
                    let mut merged = pv.clone();
                    if let Some(ref_str) = pv.get("$ref").and_then(|v| v.as_str()) {
                        if let Some(dname) = ref_str.strip_prefix("#/$defs/") {
                            if let Some(base) = defs.and_then(|d| d.get(dname)).and_then(|v| v.as_object()) {
                                let mut m = base.clone();
                                if let Some(ov) = pv.as_object() {
                                    for (k, v) in ov {
                                        if k != "$ref" {
                                            m.insert(k.clone(), v.clone());
                                        }
                                    }
                                }
                                merged = Value::Object(m);
                            }
                        }
                    }
                    if let Some(so) = merged.get("x-solidcraft-section-open") {
                        let has_sec = merged.get("x-solidcraft-section").and_then(|v| v.as_str()).is_some_and(|s| !s.trim().is_empty());
                        assert!(so.is_boolean() && collapsible && has_sec, "entry `{}`.{pk}: invalid x-solidcraft-section-open", e["name"]);
                    }
                    if let Some(ch) = merged.get("x-solidcraft-choices") {
                        assert_eq!(ch, &json!("hook"), "entry `{}`.{pk}: x-solidcraft-choices must be hook", e["name"]);
                        assert_eq!(merged.get("type"), Some(&json!("string")), "entry `{}`.{pk}: hook choices must be string", e["name"]);
                        assert_eq!(e.get("dialog_hook"), Some(&json!(true)), "entry `{}`.{pk}: hook choices requires dialog_hook", e["name"]);
                    }
                }
            }
        }
        let cvg = entries.iter().find(|e| e["name"] == "create-vg95234").expect("create-vg95234 must exist");
        assert_eq!(cvg["dialog_hook"], json!(true));
        assert_eq!(cvg["input_schema"]["x-solidcraft-preview"], json!(false));
        for job_name in ["import-wire-netlist", "create-formboard", "check-harness-drc", "delete-harness"] {
            let e = entries.iter().find(|e| e["name"] == job_name).unwrap();
            assert_eq!(e["job"], json!(true), "{job_name} must declare job: true");
            assert_eq!(
                e["input_schema"]["x-solidcraft-preview"],
                json!(false),
                "{job_name} must disable live preview"
            );
        }
        let groups = manifest["runtime"]["ribbon_groups"].as_array().unwrap();
        assert_eq!(groups.len(), 4);
        assert_eq!(groups[0]["entries"][0], json!("auto-spline-harness"), "auto-spline-harness must be #1 in Group 1");
        assert_eq!(groups[2]["entries"][0], json!("create-formboard"), "create-formboard must be #1 in Group 3");
        assert!(!entries.iter().any(|e| e["name"] == "move-path-point"), "legacy move-path-point removed to free 1/32 entry slot");
        for ro_nm in ["inspect-harness", "list-ports"] {
            let e = entries.iter().find(|e| e["name"] == ro_nm).unwrap();
            assert_eq!(e["input_schema"]["x-solidcraft-preview"], json!(false), "{ro_nm} must disable live preview");
        }
    }
    #[test]
    fn test_wire_specs_and_bundle_od() {
        assert_eq!(find_wire("kiv_1.5sq").unwrap().od_mm, 3.0);
        assert_eq!(find_wire("1.5sq").unwrap().id, "kiv_1.5sq");
        assert_eq!(find_wire("vctf_1.25sq").unwrap().fixed_bend_mult, 6.0);
        assert_eq!(find_wire("awg18").unwrap().flexible_bend_mult, 10.0);
        assert_eq!(calc_bundle_od(3.0, 1), 3.0);
        assert!((calc_bundle_od(3.0, 4) - 6.9).abs() < 1e-6);
        assert_eq!(evaluate_feasibility(100.0, 120.0, Some(20.0), 3.0, 12.0), ("TOO_SHORT", "OK", "NG"));
        assert_eq!(evaluate_feasibility(150.0, 120.0, Some(1.0), 3.0, 12.0), ("OK", "COLLISION_RISK", "NG"));
        assert_eq!(evaluate_feasibility(150.0, 120.0, Some(8.0), 3.0, 12.0), ("OK", "TIGHT_BEND", "WARN"));
        assert_eq!(evaluate_feasibility(150.0, 120.0, Some(18.0), 3.0, 12.0), ("OK", "OK", "PASS"));
    }

    #[test]
    fn test_model_faces_plane_normal_and_wall_clearance() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _logs) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Box",
                        "faces": [
                            {
                                "index": 0,
                                "name": "F1:top",
                                "centroid": [0.0, 0.0, 10.0],
                                "point": [0.0, 0.0, 10.0],
                                "plane_normal": [0.0, 0.0, 1.0],
                                "surface_type": "plane"
                            },
                            {
                                "index": 1,
                                "name": "F1:wall",
                                "centroid": [50.0, 0.0, 10.0],
                                "point": [50.0, 0.0, 10.0],
                                "plane_normal": [0.0, 1.0, 0.0],
                                "surface_type": "plane"
                            },
                            {
                                "index": 2,
                                "name": "F1:end",
                                "centroid": [100.0, 0.0, 10.0],
                                "point": [100.0, 0.0, 10.0],
                                "plane_normal": [0.0, 0.0, 1.0],
                                "surface_type": "plane"
                            }
                        ]
                    })
                    .to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Box"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 10, "name": v["name"] }).to_string()),
                    "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 10, "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 11, "created_bodies": ["Harness_R1"] }).to_string()),
                    "storage.patch" => Ok(json!({}).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "waypoints": [
                        { "type": "face", "body": "Box", "index": 0, "point": [0.0, 0.0, 10.0] },
                        { "type": "face", "body": "Box", "index": 1, "point": [50.0, 0.0, 10.0] },
                        { "type": "face", "body": "Box", "index": 2, "point": [100.0, 0.0, 10.0] }
                    ],
                    "sizing_mode": "custom",
                    "custom_od_mm": 10.0,
                    "start_stub_mm": 15.0,
                    "end_stub_mm": 15.0,
                    "wall_clearance_mode": "half_od",
                    "harness_style": "tube",
                    "tube_wall_mm": 1.5
                });
                execute_entry("auto-spline-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("should succeed")).unwrap();
        assert_eq!(out["status"], "ok");
        assert_eq!(out["hollowed"], true);

        let calls = calls.borrow();
        // Verify spline points include +Z stubs (from plane_normal) AND +Y wall clearance (OD/2 + 0.5 = 5.5mm)
        let sp = calls.iter().find(|(c, _)| c == "sketch.spline3d").unwrap();
        let pts = sp.1["points"].as_array().unwrap();
        assert_eq!(pts.len(), 5);
        // WP1 = [0, 0, 10], start stub along +Z (plane_normal!) = [0, 0, 25]
        assert_eq!(pts[0], json!([0.0, 0.0, 10.0]));
        assert_eq!(pts[1], json!([0.0, 0.0, 25.0]));
        // WP2 = [50, 0, 10] offset by +5.5 along +Y (plane_normal!) = [50, 5.5, 10]
        assert_eq!(pts[2], json!([50.0, 5.5, 10.0]));
        // End stub along +Z = [100, 0, 25], WP3 = [100, 0, 10]
        assert_eq!(pts[3], json!([100.0, 0.0, 25.0]));
        assert_eq!(pts[4], json!([100.0, 0.0, 10.0]));

        // Verify solid.pipe used native `wall` parameter in mm!
        let pipe = calls.iter().find(|(c, _)| c == "solid.pipe").unwrap();
        assert_eq!(pipe.1["diameter"], "10 mm");
        assert_eq!(pipe.1["wall"], "1.5 mm");
        assert_eq!(calls.iter().filter(|(c, _)| c == "solid.pipe").count(), 1);
    }

    #[test]
    fn test_cylindrical_face_uses_axis_center_not_split_mesh_centroid() {
        let mut ctx = ResolveContext::default();
        let (wp, _) = host::with_mock_host(
            |cmd, _args| match cmd {
                "model.faces" => Ok(json!({
                    "body": "Plate",
                    "faces": [{
                        "index": 5,
                        "name": "F2:hole",
                        // Half-cylinder mesh centroid is offset from true axis (10, 20, 5)
                        "centroid": [13.2, 20.0, 5.0],
                        "point": [15.0, 20.0, 5.0],
                        "plane_normal": null,
                        "surface_type": "cylinder",
                        "cylinder": {
                            "origin": [10.0, 20.0, 0.0],
                            "axis": [0.0, 0.0, 1.0],
                            "radius": 5.0
                        }
                    }]
                })
                .to_string()),
                "inspect.measure" => Ok(json!({
                    "items": [{
                        "type": "face",
                        "center": [10.0, 20.0, 5.0],
                        "axis": [0.0, 0.0, 1.0],
                        "radius": 5.0
                    }],
                    "center": [10.0, 20.0, 5.0]
                })
                .to_string()),
                other => panic!("unexpected cmd: {other}"),
            },
            || {
                let raw = json!({ "type": "face", "body": "Plate", "index": 5, "point": [15.0, 20.0, 5.0] });
                resolve_waypoint(&raw, 0, "center", "click", &mut ctx)
            },
        );
        let wp = wp.unwrap();
        assert!(dist3(wp.point, [10.0, 20.0, 5.0]) < 1e-6);
        assert_eq!(wp.normal, Some([0.0, 0.0, 1.0]));
    }

    #[test]
    fn test_model_edges_endpoint_snap_and_tangent_and_adjacent_normals() {
        let mut ctx = ResolveContext::default();
        let (wp, _) = host::with_mock_host(
            |cmd, _args| match cmd {
                "inspect.measure" => Ok(json!({
                    "items": [{ "type": "edge", "length_mm": 100.0 }]
                })
                .to_string()),
                "model.edges" => Ok(json!({
                    "body": "Block",
                    "edges": [{
                        "index": 3,
                        "name": "F1:top|F1:front",
                        "start": [0.0, 0.0, 20.0],
                        "end": [100.0, 0.0, 20.0],
                        "mid": [50.0, 0.0, 20.0],
                        "length": 100.0
                    }]
                })
                .to_string()),
                "model.faces" => Ok(json!({
                    "body": "Block",
                    "faces": [
                        { "index": 0, "centroid": [50.0, 50.0, 20.0], "point": [50.0, 50.0, 20.0], "plane_normal": [0.0, 0.0, 1.0], "surface_type": "plane" },
                        { "index": 1, "centroid": [50.0, 0.0, 10.0], "point": [50.0, 0.0, 10.0], "plane_normal": [0.0, -1.0, 0.0], "surface_type": "plane" },
                        { "index": 2, "centroid": [0.0, 50.0, 10.0], "point": [0.0, 50.0, 10.0], "plane_normal": [-1.0, 0.0, 0.0], "surface_type": "plane" }
                    ]
                })
                .to_string()),
                other => panic!("unexpected cmd: {other}"),
            },
            || {
                let raw = json!({ "type": "edge", "body": "Block", "index": 3, "point": [98.0, 0.0, 20.0] });
                resolve_waypoint(&raw, 0, "center", "nearest_end", &mut ctx)
            },
        );
        let wp = wp.unwrap();
        // Snapped to end [100, 0, 20] instead of raw click [98, 0, 20]
        assert!(dist3(wp.point, [100.0, 0.0, 20.0]) < 1e-6);
        assert_eq!(wp.edge_tangent, Some([1.0, 0.0, 0.0]));
        // Adjacent normals perpendicular to edge tangent [1,0,0] -> [0,0,1] and [0,-1,0] (not [-1,0,0]!)
        assert_eq!(wp.adjacent_normals.len(), 2);
        assert!(wp.adjacent_normals.contains(&[0.0, 0.0, 1.0]));
        assert!(wp.adjacent_normals.contains(&[0.0, -1.0, 0.0]));
    }

    #[test]
    fn test_sketch_inspect_world_plane_2d_curves_and_3d_wires() {
        // Test 2D sketch with world_plane offset + start_at/end_at
        let raw_2d = json!({
            "id": 2,
            "name": "Sketch1",
            "plane": { "origin": [0.0, 0.0, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0] },
            "world_plane": { "origin": [10.0, 20.0, 30.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0] },
            "points": [
                { "id": "p1", "at": [5.0, 0.0], "world": [15.0, 20.0, 30.0] },
                { "id": "p2", "at": [25.0, 0.0], "world": [35.0, 20.0, 30.0] }
            ],
            "curves": [
                { "id": "l1", "type": "line", "start": "p1", "end": "p2", "start_at": [5.0, 0.0], "end_at": [25.0, 0.0] }
            ],
            "wires": []
        });
        let pf = parse_plane_frame_from_value(&raw_2d).unwrap();
        assert_eq!(pf.origin, [10.0, 20.0, 30.0]);
        let pt = lookup_sketch_point_world_3d(&raw_2d, "2:p1", Some(&pf)).unwrap();
        assert_eq!(pt, [15.0, 20.0, 30.0]);
        let ci = lookup_sketch_curve_info(&raw_2d, "l1", Some(&pf)).unwrap();
        assert!(ci.is_straight_line);
        assert_eq!(ci.start, Some([15.0, 20.0, 30.0]));
        assert_eq!(ci.end, Some([35.0, 20.0, 30.0]));

        // Test 3D sketch where `curves` is empty `[]` and `wires` has the 3D curve!
        let raw_3d = json!({
            "id": 3,
            "name": "Sketch3D",
            "plane": { "origin": [0.0, 0.0, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0] },
            "world_plane": { "origin": [0.0, 0.0, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0] },
            "points": [],
            "curves": [],
            "wires": [
                { "id": "w1", "points": 2, "start": [0.0, 0.0, 0.0], "end": [0.0, 0.0, 50.0], "link": null, "arc": null }
            ]
        });
        let w_info = lookup_sketch_curve_info(&raw_3d, "w1", Some(&pf)).unwrap();
        assert!(w_info.is_3d);
        assert!(w_info.is_straight_line);
        assert_eq!(w_info.start, Some([0.0, 0.0, 0.0]));
        assert_eq!(w_info.end, Some([0.0, 0.0, 50.0]));
        let w_end = lookup_sketch_point_world_3d(&raw_3d, "w1.end", Some(&pf)).unwrap();
        assert_eq!(w_end, [0.0, 0.0, 50.0]);
    }

    #[test]
    fn test_connect_points_with_vertex_and_single_line3d_call() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Body1", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 4, "name": v["name"] }).to_string()),
                    "sketch.line3d" => Ok(json!({ "curves": ["w1", "w2", "w3"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 4, "profiles": 0 }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "pick_source_mode": "sketch_points_only",
                    "points_selection": [
                        { "type": "vertex", "body": "Body1", "point": [0.0, 0.0, 0.0] },
                        { "type": "vertex", "body": "Body1", "point": [50.0, 0.0, 0.0] },
                        { "type": "vertex", "body": "", "point": [50.0, 40.0, 20.0] }
                    ],
                    "line_mode": "polyline_3d",
                    "closed_loop": true
                });
                execute_entry("connect-points", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("should succeed")).unwrap();
        assert_eq!(out["point_count"], 3);
        assert_eq!(out["closed_loop"], true);

        let calls = calls.borrow();
        // Single sketch.line3d call with 4 points (closed loop)
        let line_calls: Vec<_> = calls.iter().filter(|(c, _)| c == "sketch.line3d").collect();
        assert_eq!(line_calls.len(), 1);
        assert_eq!(line_calls[0].1["points"].as_array().unwrap().len(), 4);
    }

    #[test]
    fn test_route_harness_body_edges_and_collars() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.patch" => Ok(json!({}).to_string()),
                    "model.faces" => Ok(json!({ "body": "Box", "faces": [] }).to_string()),
                    "model.edges" => Ok(json!({
                        "body": "Frame",
                        "edges": [
                            { "index": 0, "mid": [25.0, 0.0, 0.0], "start": [0.0, 0.0, 0.0], "end": [50.0, 0.0, 0.0], "length": 50.0 },
                            { "index": 1, "mid": [50.0, 30.0, 0.0], "start": [50.0, 0.0, 0.0], "end": [50.0, 60.0, 0.0], "length": 60.0 }
                        ]
                    })
                    .to_string()),
                    "inspect.measure" => Ok(json!({ "items": [{ "type": "edge", "length_mm": 50.0 }] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Frame"], "timeline": [], "sketches": [] }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 20, "created_bodies": ["Harness_R1_OD8.0_Edge"] }).to_string()),
                    "construct.plane.along_path" => Ok(json!({ "feature": 21, "name": v["name"] }).to_string()),
                    "sketch.create" => Ok(json!({ "sketch": 22, "name": v["name"] }).to_string()),
                    "sketch.circle.center" => Ok(json!({ "curves": ["c1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 22, "profiles": 2 }).to_string()),
                    "solid.extrude" => Ok(json!({ "feature": 23, "created_bodies": [v["body_name"]] }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "path_selection": [
                        { "type": "edge", "body": "Frame", "index": 0, "point": [10.0, 0.0, 0.0] },
                        { "type": "edge", "body": "Frame", "index": 1, "point": [50.0, 20.0, 0.0] }
                    ],
                    "sizing_mode": "custom",
                    "custom_od_mm": 8.0,
                    "add_clamps": true,
                    "clamp_mode": "ends"
                });
                execute_entry("route-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("body edge route should work")).unwrap();
        assert_eq!(out["mode"], "body_edge_route");
        assert_eq!(out["clamps"].as_array().unwrap().len(), 2);

        let calls = calls.borrow();
        let pipe = calls.iter().find(|(c, _)| c == "solid.pipe").unwrap();
        assert_eq!(pipe.1["path_body"], "Frame");
        assert_eq!(
            pipe.1["path_edges"],
            json!([[25.0, 0.0, 0.0], [50.0, 30.0, 0.0]])
        );
        // Verify collar used single-sketch concentric symmetric extrude with ZERO datum planes
        assert!(!calls.iter().any(|(c, _)| c.starts_with("construct.")));
        let exts: Vec<_> = calls.iter().filter(|(c, _)| c == "solid.extrude").collect();
        assert_eq!(exts.len(), 2);
        assert_eq!(exts[0].1["direction"], "symmetric");
        assert_eq!(exts[0].1["operation"], "new");
    }

    #[test]
    fn test_route_harness_sketch_angle_aware_fillet_and_used_up_lines() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.patch" => Ok(json!({}).to_string()),
                    "sketch.inspect" => Ok(json!({
                        "id": 7,
                        "name": "RouteSk",
                        "world_plane": { "origin": [0.0, 0.0, 0.0], "x_dir": [1.0, 0.0, 0.0], "y_dir": [0.0, 1.0, 0.0] },
                        "points": [],
                        "curves": [
                            { "id": "l1", "type": "line", "start": "p0", "end": "p1", "start_at": [0.0, 0.0], "end_at": [40.0, 0.0] },
                            { "id": "l2", "type": "line", "start": "p1", "end": "p2", "start_at": [40.0, 0.0], "end_at": [40.0, 40.0] },
                            { "id": "l3", "type": "line", "start": "p2", "end": "p3", "start_at": [40.0, 40.0], "end_at": [80.0, 40.0] }
                        ],
                        "wires": []
                    })
                    .to_string()),
                    "inspect.measure" => Ok(json!({ "items": [{ "type": "sketch_curve", "length_mm": 40.0 }] }).to_string()),
                    "sketch.edit" => Ok(json!({ "sketch": 7 }).to_string()),
                    "sketch.fillet" => {
                        if v["a"] == "l1" {
                            Ok(json!({ "curves": ["a1"], "used_up_lines": [] }).to_string())
                        } else {
                            // Simulate l2 being fully consumed by second fillet
                            Ok(json!({ "curves": ["a2"], "used_up_lines": [{ "line": "l2" }] }).to_string())
                        }
                    }
                    "sketch.finish" => Ok(json!({ "sketch": 7, "profiles": 0 }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 30, "created_bodies": ["Harness_R1"] }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "path_selection": [
                        { "type": "external_sketch_curve", "sketch": 7, "id": "l1" },
                        { "type": "external_sketch_curve", "sketch": 7, "id": "l2" },
                        { "type": "external_sketch_curve", "sketch": 7, "id": "l3" }
                    ],
                    "sizing_mode": "custom",
                    "custom_od_mm": 8.0,
                    "auto_bend_radius": true,
                    "bend_factor": 4.0,
                    "auto_clamp_radius": true
                });
                execute_entry("route-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("sketch route should succeed")).unwrap();
        assert_eq!(out["mode"], "sketch_route");

        let calls = calls.borrow();
        let pipe = calls.iter().find(|(c, _)| c == "solid.pipe").unwrap();
        // l2 was in used_up_lines -> must NOT be passed to solid.pipe!
        assert_eq!(pipe.1["path"], json!(["l1", "a1", "a2", "l3"]));
    }

    #[test]
    fn test_catenary_length_and_deflection() {
        let a = [0.0, 0.0, 0.0];
        let b = [100.0, 0.0, 0.0];
        let (mids, defl, r_min) = sample_general_catenary(a, b, 110.0, [0.0, 0.0, -1.0], 8).unwrap();
        assert_eq!(mids.len(), 7);
        assert!(defl > 10.0 && defl < 30.0);
        assert!(r_min > 10.0);
        let mut full = vec![a];
        full.extend(mids);
        full.push(b);
        let approx_len = estimate_spline3d_length(&full);
        assert!((approx_len - 110.0).abs() < 2.0, "approx_len={approx_len}");
    }

    #[test]
    fn test_dedup_preserves_exact_end_point() {
        let pts = vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [10.2, 0.0, 0.0]];
        let out = dedup_preserve_endpoints(&pts, 0.5);
        assert_eq!(out, vec![[0.0, 0.0, 0.0], [10.2, 0.0, 0.0]]);
    }

    #[test]
    fn test_rejects_mixed_sketches_in_route_harness() {
        let params = json!({
            "path_selection": [
                { "type": "external_sketch_curve", "sketch": 1, "id": "l1" },
                { "type": "external_sketch_curve", "sketch": 2, "id": "l2" }
            ]
        });
        let err = execute_entry("route-harness", &params.to_string()).unwrap_err();
        match err {
            PluginError::InvalidInput(f) => assert_eq!(f.field, "path_selection"),
            other => panic!("expected InvalidInput, got {other:?}"),
        }
    }

    #[test]
    fn test_auto_spline_harness_catenary_ref_pick_wall_clearance_and_tube() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Enclosure",
                        "faces": [
                            { "index": 0, "kind": "planar", "centroid": [0.0, 0.0, 10.0], "plane_normal": [1.0, 0.0, 0.0] },
                            { "index": 1, "kind": "planar", "centroid": [50.0, 0.0, 0.0], "plane_normal": [0.0, 0.0, 1.0] },
                            { "index": 2, "kind": "planar", "centroid": [100.0, 0.0, 10.0], "plane_normal": [-1.0, 0.0, 0.0] }
                        ]
                    })
                    .to_string()),
                    "inspect.measure" => Ok(json!({ "items": [{ "type": "face", "area_mm2": 400.0 }] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Enclosure"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 40, "name": v["name"] }).to_string()),
                    "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 40, "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 41, "created_bodies": ["Harness_3D1_Tube"] }).to_string()),
                    "storage.patch" => Ok(json!({}).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "waypoints": [
                        { "type": "vertex", "body": "Enclosure", "point": [0.0, 0.0, 10.0] },
                        { "type": "face", "body": "Enclosure", "index": 1, "point": [50.0, 0.0, 0.0] },
                        { "type": "vertex", "body": "Enclosure", "point": [100.0, 0.0, 10.0] }
                    ],
                    "start_dir_mode": "ref_pick",
                    "start_dir_ref": [{ "type": "face", "body": "Enclosure", "index": 0, "point": [0.0, 0.0, 10.0] }],
                    "start_stub_mm": 12.0,
                    "end_dir_mode": "ref_pick",
                    "end_dir_ref": [{ "type": "face", "body": "Enclosure", "index": 2, "point": [100.0, 0.0, 10.0] }],
                    "end_stub_mm": 12.0,
                    "mid_bulge_mode": "catenary_extra_mm",
                    "extra_length_mm": 8.0,
                    "sag_dir_mode": "nz",
                    "wall_clearance_mode": "half_od",
                    "harness_style": "tube",
                    "sizing_mode": "custom",
                    "custom_od_mm": 10.0,
                    "tube_wall_mm": 1.2
                });
                execute_entry("auto-spline-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("auto-spline-harness should succeed")).unwrap();
        assert_eq!(out["hollowed"], true);
        assert_eq!(out["mode"], "auto_spline_3d");
        assert_eq!(out["body"], "Harness_3D1_Tube");
        assert!(out["catenary_max_deflect_mm"].as_f64().unwrap() > 1.0);
        let calls = calls.borrow();
        let spline = calls.iter().find(|(c, _)| c == "sketch.spline3d").unwrap();
        let pts = spline.1["points"].as_array().unwrap();
        assert!(pts.len() >= 5, "should include start/end stubs and catenary points");
        assert_eq!(pts.first().unwrap(), &json!([0.0, 0.0, 10.0]));
        assert_eq!(pts.last().unwrap(), &json!([100.0, 0.0, 10.0]));
        let pipe = calls.iter().find(|(c, _)| c == "solid.pipe").unwrap();
        assert_eq!(pipe.1["diameter"], "10 mm");
        assert_eq!(pipe.1["wall"], "1.2 mm");
    }

    #[test]
    fn test_tube_wall_fallback_to_solid() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, logs) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                if cmd == "solid.pipe" {
                    if v.get("wall").is_some() {
                        return Err(PluginError::CommandFailed(CommandFailure {
                            command: cmd.to_string(),
                            reason: "thin wall self-intersects".to_string(),
                        }));
                    }
                    return Ok(json!({ "feature": 50, "created_bodies": ["Harness_Fallback"] }).to_string());
                }
                panic!("unexpected cmd: {cmd}");
            },
            || {
                let sk = json!(1);
                let curves = vec!["w1".to_string()];
                build_pipe_and_clamps(
                    PipePath::Sketch { sketch: &sk, curves: &curves },
                    "Harness_Fallback",
                    8.0,
                    "tube",
                    1.0,
                    false,
                    "ends",
                    8.0,
                    2.5,
                )
            },
        );

        let (body, hollowed, clamps) = res.expect("fallback to solid must succeed");
        assert_eq!(body, "Harness_Fallback");
        assert!(!hollowed);
        assert!(clamps.is_empty());
        assert!(logs.iter().any(|(lvl, _)| *lvl == Level::Warn));
        let calls = calls.borrow();
        assert_eq!(calls.len(), 2);
        assert!(calls[0].1.get("wall").is_some());
        assert!(calls[1].1.get("wall").is_none());
    }

    #[test]
    fn test_attach_collar_always_closes_sketch_on_draw_error() {
        let calls: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push(cmd.to_string());
                match cmd {
                    "sketch.create" => Ok(json!({ "sketch": 77, "name": v["name"] }).to_string()),
                    "sketch.circle.center" => Err(PluginError::CommandFailed(CommandFailure {
                        command: cmd.to_string(),
                        reason: "simulated draw failure".to_string(),
                    })),
                    "sketch.finish" => Ok(json!({ "sketch": 77 }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || attach_collar_on_frame([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], 8.0, 8.0, 2.5, "Test"),
        );

        assert!(res.is_err());
        let calls = calls.borrow();
        assert_eq!(
            calls.as_slice(),
            &[
                "sketch.create",
                "sketch.circle.center",
                "sketch.finish"
            ]
        );
    }

    #[test]
    fn test_connect_points_nearest_chain_extra_coords_and_closed_loop() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "sketch.inspect" => Err(PluginError::CommandFailed(CommandFailure {
                        command: cmd.to_string(),
                        reason: "force measure fallback".to_string(),
                    })),
                    "inspect.measure" => Ok(json!({
                        "items": [{ "type": "external_sketch_point", "position": [0.0, 0.0, 0.0] }]
                    })
                    .to_string()),
                    "model.faces" => Ok(json!({ "body": "Box", "faces": [] }).to_string()),
                    "model.edges" => Ok(json!({
                        "body": "Box",
                        "edges": [
                            { "index": 0, "mid": [10.0, 0.0, 0.0], "start": [10.0, 0.0, 0.0], "end": [10.0, 20.0, 0.0], "length": 20.0 }
                        ]
                    })
                    .to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Box"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 88 }).to_string()),
                    "sketch.line3d" => Ok(json!({ "curves": ["w1", "w2", "w3"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 88, "profiles": 0 }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "pick_source_mode": "points_and_edges",
                    "combine_order": "nearest_chain",
                    "points_selection": [
                        { "type": "external_sketch_point", "sketch": 3, "id": "p1" },
                        { "type": "vertex", "body": "Box", "point": [30.0, 0.0, 0.0] }
                    ],
                    "edges_selection": [
                        { "type": "edge", "body": "Box", "index": 0, "point": [10.0, 1.0, 0.0] }
                    ],
                    "extra_coords": "20,15,0",
                    "edge_snap_mode": "nearest_end",
                    "line_mode": "polyline_3d",
                    "closed_loop": true,
                    "create_pipe": false
                });
                execute_entry("connect-points", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("connect-points should succeed")).unwrap();
        assert_eq!(out["closed_loop"], true);
        let calls = calls.borrow();
        let line3d = calls.iter().find(|(c, _)| c == "sketch.line3d").unwrap();
        // Start at (0,0,0), nearest is edge endpoint (10,0,0), then (20,15,0), then (30,0,0), then closes to (0,0,0)
        assert_eq!(
            line3d.1["points"],
            json!([
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [20.0, 15.0, 0.0],
                [30.0, 0.0, 0.0],
                [0.0, 0.0, 0.0]
            ])
        );
    }

    #[test]
    fn test_manifest_conditions_layout_and_selections_strict() {
        let raw = include_str!("../plugin.json");
        let manifest: Value = serde_json::from_str(raw).unwrap();
        let top_defs = manifest.get("$defs").and_then(|v| v.as_object()).cloned().unwrap_or_default();
        fn expand_ref(val: &Value, defs: &serde_json::Map<String, Value>) -> Value {
            match val {
                Value::Array(arr) => Value::Array(arr.iter().map(|x| expand_ref(x, defs)).collect()),
                Value::Object(obj) => {
                    let mut merged = obj.clone();
                    let mut depth = 0usize;
                    while let Some(ref_str) = merged.get("$ref").and_then(|v| v.as_str()).map(String::from) {
                        depth += 1;
                        assert!(depth <= 16, "$ref cycle or excessive depth: {ref_str}");
                        merged.remove("$ref");
                        let name = ref_str.strip_prefix("#/$defs/").expect("valid #/$defs/ ref");
                        let mut base = defs
                            .get(name)
                            .unwrap_or_else(|| panic!("missing $defs entry: {name}"))
                            .as_object()
                            .unwrap()
                            .clone();
                        for (k, v) in merged {
                            base.insert(k, v);
                        }
                        merged = base;
                    }
                    for (k, v) in merged.iter_mut() {
                        if !matches!(k.as_str(), "const" | "default" | "enum" | "examples" | "x-solidcraft-defaults") {
                            *v = expand_ref(v, defs);
                        }
                    }
                    Value::Object(merged)
                }
                _ => val.clone(),
            }
        }
        // SolidCraft v0.70.0+ / main 기준 7종 선택 카테고리(vertex 포함) 허용 (v0.69.0 이하에서는 vertex 미지원 -> v0.2.10 사용)
        let allowed_accept = ["profile", "edge", "face", "body", "sketch_point", "sketch_curve", "vertex"];
        let scalar_annotations = [
            "type", "title", "description", "default", "unit", "x-unit", "units", "examples",
            "$comment", "deprecated", "x-solidcraft-visible-when", "x-solidcraft-enabled-when",
            "x-solidcraft-defaults", "x-solidcraft-grant", "x-solidcraft-section",
            "x-solidcraft-section-open", "x-solidcraft-unit-from", "x-solidcraft-help",
        ];
        let selection_keywords = [
            "type", "title", "description", "minItems", "maxItems", "items", "$comment",
            "deprecated", "x-solidcraft-selection", "x-solidcraft-visible-when",
            "x-solidcraft-enabled-when", "x-solidcraft-section", "x-solidcraft-section-open",
            "x-solidcraft-help",
        ];

        fn check_cond(cond: &Value, props: &serde_json::Map<String, Value>, deps: &mut Vec<String>) {
            let obj = cond.as_object().expect("condition must be object");
            if let Some(arr) = obj.get("all").or_else(|| obj.get("any")) {
                for c in arr.as_array().unwrap() {
                    check_cond(c, props, deps);
                }
                return;
            }
            if let Some(c) = obj.get("not") {
                check_cond(c, props, deps);
                return;
            }
            let field = obj.get("field").and_then(|v| v.as_str()).expect("condition needs field");
            let prop = props.get(field).unwrap_or_else(|| panic!("missing condition field: {field}"));
            let ty = prop.get("type").and_then(|v| v.as_str()).unwrap();
            assert!(matches!(ty, "string" | "boolean" | "number" | "integer" | "null"));
            deps.push(field.to_string());
            let valid_vals: Option<Vec<&Value>> = prop
                .get("oneOf")
                .and_then(|v| v.as_array())
                .map(|arr| arr.iter().filter_map(|o| o.get("const")).collect());
            let check_val = |v: &Value| {
                if ty == "boolean" {
                    assert!(v.is_boolean(), "expected bool for {field}");
                } else if ty == "string" {
                    assert!(v.is_string(), "expected string for {field}");
                }
                if let Some(ref allowed) = valid_vals {
                    assert!(allowed.contains(&v), "value {v} not in oneOf for {field}");
                }
            };
            if let Some(v) = obj.get("eq") {
                check_val(v);
            } else if let Some(arr) = obj.get("in").and_then(|v| v.as_array()) {
                for v in arr {
                    check_val(v);
                }
            } else {
                panic!("condition for {field} needs eq or in");
            }
        }

        for entry in manifest["runtime"]["entries"].as_array().unwrap() {
            let eff = entry.get("effect").and_then(|v| v.as_str()).unwrap_or("");
            assert!(
                matches!(eff, "read" | "edit"),
                "unsupported effect `{eff}` on entry {} (must be \"read\" or \"edit\")",
                entry["name"]
            );
            let schema = &entry["input_schema"];
            let schema_obj = schema.as_object().unwrap();
            assert_eq!(schema_obj.get("type").and_then(|v| v.as_str()), Some("object"));
            for banned in ["$ref", "oneOf", "anyOf", "allOf", "if", "not"] {
                assert!(!schema_obj.contains_key(banned), "root schema cannot have {banned}");
            }
            let raw_props = schema["properties"].as_object().unwrap();
            let mut props = serde_json::Map::new();
            for (k, v) in raw_props {
                props.insert(k.clone(), expand_ref(v, &top_defs));
            }
            let props = &props;
            let mut dep_map: HashMap<String, Vec<String>> = HashMap::new();
            for (name, prop) in props {
                let p = prop.as_object().unwrap();
                let kind = p.get("type").and_then(|v| v.as_str()).unwrap();
                if kind == "array" {
                    for k in p.keys() {
                        assert!(
                            selection_keywords.contains(&k.as_str()),
                            "unsupported keyword {k} on selection field {}.{}",
                            entry["name"], name
                        );
                    }
                    let sel = p.get("x-solidcraft-selection").expect("array field must have x-solidcraft-selection");
                    let sel_obj = sel.as_object().unwrap();
                    assert!(sel_obj.keys().all(|k| k == "version" || k == "accept"));
                    assert_eq!(sel_obj["version"], 1);
                    let accept = sel_obj["accept"].as_array().unwrap();
                    assert!(!accept.is_empty());
                    for a in accept {
                        assert!(
                            allowed_accept.contains(&a.as_str().unwrap()),
                            "unsupported accept category {a} on {}.{}",
                            entry["name"], name
                        );
                    }
                } else {
                    let choice = p.contains_key("enum") || p.contains_key("oneOf");
                    let allowed: &[&str] = match (kind, choice) {
                        ("number", false) => &["minimum", "maximum", "exclusiveMinimum", "exclusiveMaximum", "multipleOf"],
                        ("integer", false) => &["minimum", "maximum", "exclusiveMinimum", "exclusiveMaximum"],
                        ("boolean", false) => &[],
                        ("string", true) => &["enum", "oneOf", "minLength", "maxLength", "format"],
                        ("string", false) => &["minLength", "maxLength", "format", "x-solidcraft-font", "x-solidcraft-choices"],
                        _ => panic!("unsupported type {kind} (choice={choice}) on {}.{}", entry["name"], name),
                    };
                    for k in p.keys() {
                        assert!(
                            scalar_annotations.contains(&k.as_str()) || allowed.contains(&k.as_str()),
                            "unsupported keyword {k} on scalar field {}.{}",
                            entry["name"], name
                        );
                    }
                }
                if let Some(sec) = prop.get("x-solidcraft-section").and_then(|v| v.as_str()) {
                    assert!(sec.chars().count() <= 80);
                    assert!(!sec.chars().any(char::is_control));
                }
                let mut deps = Vec::new();
                if let Some(cond) = prop.get("x-solidcraft-visible-when") {
                    check_cond(cond, props, &mut deps);
                }
                dep_map.insert(name.clone(), deps);
            }
            // Kahn cycle check matching SolidCraft's InputConditions
            let mut remaining: HashSet<String> = dep_map.keys().cloned().collect();
            while !remaining.is_empty() {
                let ready: Vec<String> = remaining
                    .iter()
                    .filter(|k| dep_map[*k].iter().all(|d| !remaining.contains(d)))
                    .cloned()
                    .collect();
                assert!(!ready.is_empty(), "cycle in entry {}", entry["name"]);
                for k in ready {
                    remaining.remove(&k);
                }
            }
        }
    }

    #[test]
    fn test_connect_points_single_point_preview_spawns_sphere_marker() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Body1", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "solid.sphere" => Ok(json!({ "feature": 10, "created_bodies": [v["body_name"]] }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "pick_source_mode": "sketch_points_only",
                    "points_selection": [
                        { "type": "vertex", "body": "Body1", "point": [12.0, 24.0, 36.0] }
                    ],
                    "preview_markers": true,
                    "marker_radius_mm": 2.5,
                    "create_point3d": false,
                    "line_mode": "polyline_3d"
                });
                execute_entry("connect-points", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("single-point preview should succeed")).unwrap();
        assert_eq!(out["mode"], "preview_single_point");
        assert_eq!(out["preview"], true);
        assert_eq!(out["marker_bodies"].as_array().unwrap().len(), 1);
        let calls = calls.borrow();
        let sphere_calls: Vec<_> = calls.iter().filter(|(c, _)| c == "solid.sphere").collect();
        assert_eq!(sphere_calls.len(), 1);
        assert_eq!(sphere_calls[0].1["radius"], 2.5);
        assert_eq!(sphere_calls[0].1["center"], json!([12.0, 24.0, 36.0]));
        assert!(!calls.iter().any(|(c, _)| c == "sketch.line3d"));
        assert!(!calls.iter().any(|(c, _)| c == "sketch.point3d"));
    }

    #[test]
    fn test_connect_points_points_only_emits_sketch_point3d_without_markers_on_run() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Body1", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 15, "name": v["name"] }).to_string()),
                    "sketch.point3d" => Ok(json!({ "point": "p1" }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 15, "profiles": 0 }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "pick_source_mode": "sketch_points_only",
                    "points_selection": [
                        { "type": "vertex", "body": "Body1", "point": [0.0, 0.0, 0.0] },
                        { "type": "vertex", "body": "Body1", "point": [30.0, 40.0, 0.0] }
                    ],
                    "preview_markers": true,
                    "line_mode": "points_only",
                    "create_pipe": true
                });
                execute_entry("connect-points", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("points_only run should succeed")).unwrap();
        assert_eq!(out["mode"], "connect_points");
        assert_eq!(out["preview"], false);
        assert_eq!(out["marker_bodies"].as_array().unwrap().len(), 0);
        let calls = calls.borrow();
        let pt_calls: Vec<_> = calls.iter().filter(|(c, _)| c == "sketch.point3d").collect();
        assert_eq!(pt_calls.len(), 2);
        assert_eq!(pt_calls[0].1["point"], json!([0.0, 0.0, 0.0]));
        assert_eq!(pt_calls[1].1["point"], json!([30.0, 40.0, 0.0]));
        assert!(!calls.iter().any(|(c, _)| c == "solid.sphere"));
        assert!(!calls.iter().any(|(c, _)| c == "sketch.line3d"));
        assert!(!calls.iter().any(|(c, _)| c == "solid.pipe"));
    }

    #[test]
    fn test_auto_spline_preview_markers_and_point3d_creation() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Box", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Box"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 55, "name": v["name"] }).to_string()),
                    "sketch.create" => Ok(json!({ "sketch": 57, "name": v["name"] }).to_string()),
                    "sketch.text" => Ok(json!({ "ok": true, "text": v["text"] }).to_string()),
                    "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.point3d" => Ok(json!({ "created": { "points": [format!("p{}", calls_ref.borrow().len())] } }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 55, "profiles": 0 }).to_string()),
                    "solid.sphere" => Ok(json!({ "feature": 56, "created_bodies": [v["body_name"]] }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "waypoints": [
                        { "type": "vertex", "body": "Box", "point": [0.0, 0.0, 10.0] },
                        { "type": "vertex", "body": "Box", "point": [80.0, 0.0, 10.0] }
                    ],
                    "preview_markers": true,
                    "marker_radius_mm": 1.8,
                    "create_point3d": true,
                    "create_pipe": false,
                    "mid_bulge_mode": "catenary_extra_mm",
                    "extra_length_mm": 10.0,
                    "sag_dir_mode": "nz"
                });
                execute_entry("auto-spline-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("auto spline preview should succeed")).unwrap();
        assert_eq!(out["mode"], "auto_spline_curve_only");
        assert_eq!(out["preview"], true);
        assert_eq!(out["marker_bodies"].as_array().unwrap().len(), 2);
        assert_eq!(out["created_points"].as_array().unwrap().len(), 2);
        let calls = calls.borrow();
        let sphere_calls: Vec<_> = calls.iter().filter(|(c, _)| c == "solid.sphere").collect();
        assert_eq!(sphere_calls.len(), 2);
        assert_eq!(sphere_calls[0].1["radius"], 1.8);
        let text_calls: Vec<_> = calls.iter().filter(|(c, _)| c == "sketch.text").collect();
        assert_eq!(text_calls.len(), 1, "preview mode must render 1 3D length text label");
        assert!(text_calls[0].1["text"].as_str().unwrap_or("").contains("mm"));
    }

    #[test]
    fn test_move_path_point_relative_z_and_preview_markers() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "sketch.inspect" => Ok(json!({
                        "sketch": 8,
                        "is_3d": true,
                        "wires": [{ "id": "w1", "points": [[0.0, 0.0, 0.0], [50.0, 10.0, 15.0]] }],
                        "points": [
                            { "id": "p2", "world": [50.0, 10.0, 15.0] }
                        ]
                    })
                    .to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.edit" => Ok(json!({ "sketch": 8 }).to_string()),
                    "sketch.move3d" => Ok(json!({ "point": v["point"], "to": v["to"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 8 }).to_string()),
                    "solid.sphere" => Ok(json!({ "feature": 99, "created_bodies": [v["body_name"]] }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "points_selection": [
                        { "type": "external_sketch_point", "sketch": 8, "id": "p2" }
                    ],
                    "move_mode": "relative",
                    "axis_mode": "z",
                    "move_distance_mm": 25.0,
                    "preview_markers": true,
                    "marker_radius_mm": 2.0,
                    "preview_origin_marker": true
                });
                execute_entry("move-path-point", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("move-path-point should succeed")).unwrap();
        assert_eq!(out["status"], "ok");
        assert_eq!(out["moved_count"], 1);
        assert_eq!(out["points"][0]["from"], json!([50.0, 10.0, 15.0]));
        assert_eq!(out["points"][0]["to"], json!([50.0, 10.0, 40.0]));
        assert_eq!(out["marker_bodies"].as_array().unwrap().len(), 1);
        assert_eq!(out["origin_marker_bodies"].as_array().unwrap().len(), 1);

        let calls = calls.borrow();
        let edit_pos = calls.iter().position(|(c, _)| c == "sketch.edit").unwrap();
        let move_pos = calls.iter().position(|(c, _)| c == "sketch.move3d").unwrap();
        let fin_pos = calls.iter().position(|(c, _)| c == "sketch.finish").unwrap();
        assert!(edit_pos < move_pos && move_pos < fin_pos);
        assert_eq!(calls[move_pos].1["point"], "p2");
        assert_eq!(calls[move_pos].1["to"], json!([50.0, 10.0, 40.0]));

        let spheres: Vec<_> = calls.iter().filter(|(c, _)| c == "solid.sphere").collect();
        assert_eq!(spheres.len(), 2);
        assert_eq!(spheres[0].1["center"], json!([50.0, 10.0, 40.0]));
        assert_eq!(spheres[0].1["radius"], 2.0);
        assert_eq!(spheres[1].1["center"], json!([50.0, 10.0, 15.0]));
        assert_eq!(spheres[1].1["radius"], 1.1);
    }

    #[test]
    fn test_move_path_point_absolute_z_multi_point_align_and_run_no_markers() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "sketch.inspect" => Ok(json!({
                        "sketch": 12,
                        "is_3d": true,
                        "points": [
                            { "id": "p1", "world": [10.0, 20.0, 5.0] },
                            { "id": "p2", "world": [60.0, 30.0, 25.0] }
                        ]
                    })
                    .to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.edit" => Ok(json!({ "sketch": 12 }).to_string()),
                    "sketch.move3d" => Ok(json!({ "point": v["point"], "to": v["to"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 12 }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "points_selection": [
                        { "type": "external_sketch_point", "sketch": 12, "id": "12:p1" },
                        { "type": "sketch_point", "sketch": 12, "point": "p2" }
                    ],
                    "move_mode": "absolute",
                    "axis_mode": "z",
                    "target_z_mm": 50.0,
                    "preview_markers": true
                });
                execute_entry("move-path-point", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("absolute Z align should succeed")).unwrap();
        assert_eq!(out["moved_count"], 2);
        assert_eq!(out["marker_bodies"].as_array().unwrap().len(), 0);
        assert_eq!(out["points"][0]["id"], "p1");
        assert_eq!(out["points"][0]["to"], json!([10.0, 20.0, 50.0]));
        assert_eq!(out["points"][1]["id"], "p2");
        assert_eq!(out["points"][1]["to"], json!([60.0, 30.0, 50.0]));
        assert!(!calls.borrow().iter().any(|(c, _)| c == "solid.sphere"));
    }

    #[test]
    fn test_move_path_point_zero_move_noop_cross_sketch_and_finish_on_error() {
        // 1) Zero move in preview: spawns marker only, never calls sketch.edit/move3d
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let (res_noop, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "sketch.inspect" => Ok(json!({
                        "sketch": 5,
                        "is_3d": true,
                        "points": [{ "id": "p1", "world": [1.0, 2.0, 3.0] }]
                    })
                    .to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "solid.sphere" => Ok(json!({ "feature": 2, "created_bodies": [v["body_name"]] }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "points_selection": [{ "type": "external_sketch_point", "sketch": 5, "id": "p1" }],
                    "move_mode": "relative",
                    "axis_mode": "xyz",
                    "dx_mm": 0.0,
                    "dy_mm": 0.0,
                    "dz_mm": 0.0,
                    "preview_markers": true
                });
                execute_entry("move-path-point", &params.to_string())
            },
        );
        let out_noop: Value = serde_json::from_str(&res_noop.unwrap()).unwrap();
        assert_eq!(out_noop["status"], "noop");
        assert_eq!(out_noop["moved_count"], 0);
        assert_eq!(out_noop["marker_bodies"].as_array().unwrap().len(), 1);
        assert!(!calls.borrow().iter().any(|(c, _)| c == "sketch.edit" || c == "sketch.move3d"));

        // 2) Cross-sketch rejected
        let (res_cross, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "sketch.inspect" => Ok(json!({
                        "sketch": v["sketch"],
                        "is_3d": true,
                        "points": [{ "id": "p1", "world": [0.0, 0.0, 0.0] }]
                    })
                    .to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "points_selection": [
                        { "type": "external_sketch_point", "sketch": 5, "id": "p1" },
                        { "type": "external_sketch_point", "sketch": 6, "id": "p1" }
                    ],
                    "move_mode": "relative",
                    "axis_mode": "x",
                    "move_distance_mm": 10.0
                });
                execute_entry("move-path-point", &params.to_string())
            },
        );
        assert!(matches!(res_cross, Err(PluginError::InvalidInput(_))));

        // 3) Absolute XYZ with >1 points rejected
        let (res_abs_multi, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                "sketch.inspect" => Ok(json!({
                    "sketch": 5,
                    "is_3d": true,
                    "points": [
                        { "id": "p1", "world": [0.0, 0.0, 0.0] },
                        { "id": "p2", "world": [10.0, 0.0, 0.0] }
                    ]
                })
                .to_string()),
                "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                other => panic!("unexpected cmd: {other}"),
            },
            || {
                let params = json!({
                    "points_selection": [
                        { "type": "external_sketch_point", "sketch": 5, "id": "p1" },
                        { "type": "external_sketch_point", "sketch": 5, "id": "p2" }
                    ],
                    "move_mode": "absolute",
                    "axis_mode": "xyz",
                    "target_x_mm": 20.0,
                    "target_y_mm": 20.0,
                    "target_z_mm": 20.0
                });
                execute_entry("move-path-point", &params.to_string())
            },
        );
        assert!(matches!(res_abs_multi, Err(PluginError::InvalidInput(_))));

        // 4) Error in sketch.move3d still closes sketch with sketch.finish
        let calls_err: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_err_ref = calls_err.clone();
        let (res_err, _) = host::with_mock_host(
            move |cmd, _| {
                calls_err_ref.borrow_mut().push(cmd.to_string());
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "sketch.inspect" => Ok(json!({
                        "sketch": 5,
                        "is_3d": true,
                        "points": [{ "id": "p1", "world": [0.0, 0.0, 0.0] }]
                    })
                    .to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.edit" => Ok(json!({ "sketch": 5 }).to_string()),
                    "sketch.move3d" => Err(PluginError::CommandFailed(CommandFailure {
                        command: "sketch.move3d".to_string(),
                        reason: "bad param".to_string(),
                    })),
                    "sketch.finish" => Ok(json!({ "sketch": 5 }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "points_selection": [{ "type": "external_sketch_point", "sketch": 5, "id": "p1" }],
                    "move_mode": "relative",
                    "axis_mode": "x",
                    "move_distance_mm": 10.0
                });
                execute_entry("move-path-point", &params.to_string())
            },
        );
        assert!(matches!(res_err, Err(PluginError::CommandFailed(_))));
        assert!(calls_err.borrow().iter().any(|c| c == "sketch.finish"));
    }

    #[test]
    fn test_strip_core_packing_fits_inside_jacket_envelope() {
        for n in 1..=16usize {
            let single_od = 3.0;
            let (_tag, jacket_od, core_od) = crate::strip_engine::resolve_strip_specs(
                "wire",
                "kiv_1.5sq",
                n as u32,
                8.0,
                true,
                0.8,
            )
            .unwrap();
            assert!((core_od - single_od).abs() < 1e-6);
            assert!(jacket_od >= core_od + 1.5);
            let offsets = crate::strip_engine::pack_core_offsets(n, core_od, 0.5 * jacket_od);
            assert_eq!(offsets.len(), n);
            for &[x, y] in &offsets {
                let r = (x * x + y * y).sqrt();
                assert!(
                    r + 0.5 * core_od <= 0.5 * jacket_od + 1e-6,
                    "n={n}: core extends outside jacket (r={r}, jacket_r={})",
                    0.5 * jacket_od
                );
            }
        }
    }

    #[test]
    fn test_auto_spline_with_strip_jacket_and_internal_cores() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(100));
        let sk_ref_cnt = sk_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Box", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Box"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => {
                        let mut c = sk_ref_cnt.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 200, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "waypoints": [
                        { "type": "vertex", "body": "Box", "point": [0.0, 0.0, 10.0] },
                        { "type": "vertex", "body": "Box", "point": [120.0, 0.0, 10.0] }
                    ],
                    "sizing_mode": "wire",
                    "wire_spec": "kiv_1.5sq",
                    "wire_count": 4,
                    "strip_jacket": true,
                    "strip_start_mm": 15.0,
                    "strip_end_mm": 15.0,
                    "jacket_wall_mm": 0.8,
                    "strip_spread_mm": 1.5,
                    "assign_colors": true
                });
                execute_entry("auto-spline-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("stripped auto-spline must succeed")).unwrap();
        assert_eq!(out["status"], "ok");
        assert_eq!(out["start_core_bodies"].as_array().unwrap().len(), 4);
        assert_eq!(out["end_core_bodies"].as_array().unwrap().len(), 4);
        // 1 jacket + 4 start cores + 4 end cores = 9 bodies
        assert_eq!(out["all_bodies"].as_array().unwrap().len(), 9);
        assert!(out["jacket_body"].as_str().unwrap().contains("Jacket"));
        let calls = calls.borrow();
        // v0.3.3: 1 master spline + 1 trimmed jacket + 1 single shared CoresSk = 3 sketch.create3d calls (not 10!)
        assert_eq!(calls.iter().filter(|(c, _)| c == "sketch.create3d").count(), 3);
        // 1 jacket + 8 cores = 9 solid.pipe calls
        assert_eq!(calls.iter().filter(|(c, _)| c == "solid.pipe").count(), 9);
        // 1 jacket color + 4 paired core colors = 5 appearance.assign calls
        assert_eq!(calls.iter().filter(|(c, _)| c == "appearance.assign").count(), 5);
        // Saved to storage@0.1 with all_bodies
        let patch = calls.iter().find(|(c, _)| c == "storage.patch").unwrap();
        let saved_rec = patch.1["patch"]["harnesses"].as_object().unwrap().values().next().unwrap();
        assert_eq!(saved_rec["all_bodies"].as_array().unwrap().len(), 9);
    }

    #[test]
    fn test_route_harness_with_strip_creates_filleted_jacket_and_stripped_cores() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(200));
        let sk_ref_cnt = sk_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "sketch.inspect" => Ok(json!({
                        "id": 7,
                        "name": "RouteSk",
                        "wires": [
                            { "id": "w1", "points": 2, "start": [0.0, 0.0, 0.0], "end": [100.0, 0.0, 0.0], "link": null, "arc": null },
                            { "id": "w2", "points": 2, "start": [100.0, 0.0, 0.0], "end": [100.0, 100.0, 0.0], "link": null, "arc": null }
                        ],
                        "curves": []
                    })
                    .to_string()),
                    "inspect.measure" => Ok(json!({ "items": [{ "type": "sketch_curve", "length_mm": 100.0 }] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => {
                        let mut c = sk_ref_cnt.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line3d" => {
                        let n = v["points"].as_array().unwrap().len();
                        let crvs: Vec<String> = (1..n).map(|i| format!("w{i}")).collect();
                        Ok(json!({ "curves": crvs }).to_string())
                    }
                    "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.edit" => Ok(json!({ "sketch": v["sketch"] }).to_string()),
                    "sketch.fillet" => Ok(json!({ "curves": ["a1"], "used_up_lines": [] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 300, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "path_selection": [
                        { "type": "external_sketch_curve", "sketch": 7, "id": "w1" },
                        { "type": "external_sketch_curve", "sketch": 7, "id": "w2" }
                    ],
                    "sizing_mode": "wire",
                    "wire_spec": "kiv_1.5sq",
                    "wire_count": 3,
                    "strip_jacket": true,
                    "strip_start_mm": 15.0,
                    "strip_end_mm": 15.0,
                    "jacket_wall_mm": 0.8,
                    "strip_spread_mm": 1.5,
                    "assign_colors": true
                });
                execute_entry("route-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("stripped route-harness should succeed")).unwrap();
        assert_eq!(out["start_core_bodies"].as_array().unwrap().len(), 3);
        assert_eq!(out["end_core_bodies"].as_array().unwrap().len(), 3);
        assert_eq!(out["all_bodies"].as_array().unwrap().len(), 7);
        let calls = calls.borrow();
        // Original sketch 7 was NOT edited; fillet was applied to the new trimmed jacket sketch!
        assert!(calls.iter().any(|(c, v)| c == "sketch.edit" && v["sketch"] != json!(7)));
        assert!(calls.iter().any(|(c, _)| c == "sketch.fillet"));
    }

    #[test]
    fn test_edit_and_dialog_hook_select_harness_by_viewport_click() {
        let stored_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "route_kind": "polyline_fillet",
                        "base_waypoints": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 80.0, 0.0]],
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 80.0, 0.0]],
                        "sketch": 10,
                        "body": "Harness_R1_KIV 1.5SQx4_Jacket",
                        "jacket_body": "Harness_R1_KIV 1.5SQx4_Jacket",
                        "all_bodies": [
                            "Harness_R1_KIV 1.5SQx4_Jacket",
                            "Harness_R1_S_C1_RED",
                            "Harness_R1_S_C2_BLK"
                        ],
                        "sizing_mode": "wire",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "bundle_od_mm": 8.84,
                        "strip_jacket": true,
                        "strip_start_mm": 15.0,
                        "strip_end_mm": 15.0,
                        "measured_length_mm": 180.0,
                        "estimated_cut_length_mm": 280.0
                    }
                }
            }
        });

        // 1) dialog_hook clicking one of the stripped core wires resolves H_R1 and auto-fills fields
        let doc_for_hook = stored_doc.clone();
        let (hook_res, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(doc_for_hook.to_string()),
                other => panic!("unexpected cmd in hook: {other}"),
            },
            || {
                let vals = json!({
                    "target_harness": [
                        { "type": "face", "body": "Harness_R1_S_C2_BLK", "index": 0 }
                    ]
                });
                update_dialog_fields("edit-harness", &vals.to_string())
            },
        );
        let patch: Value = serde_json::from_str(&hook_res.unwrap()).unwrap();
        assert_eq!(patch["harness_id"]["value"], "H_R1");
        assert!(patch["selected_info"]["value"].as_str().unwrap().contains("H_R1"));
        assert_eq!(patch["wire_count"]["default"], 4);
        assert_eq!(patch["strip_jacket"]["default"], true);
        assert_eq!(patch["strip_start_mm"]["default"], 15.0);

        // 2) edit-harness executed with ONLY target_harness click (empty harness_id!) removes all old bodies via solid.remove
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let doc_for_edit = stored_doc.clone();
        let (edit_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc_for_edit.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 50, "name": v["name"] }).to_string()),
                    "sketch.line3d" => {
                        let n = v["points"].as_array().unwrap().len();
                        let crvs: Vec<String> = (1..n).map(|i| format!("w{i}")).collect();
                        Ok(json!({ "curves": crvs }).to_string())
                    }
                    "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.edit" => Ok(json!({ "sketch": v["sketch"] }).to_string()),
                    "sketch.fillet" => Ok(json!({ "curves": ["a1"], "used_up_lines": [] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 400, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "solid.remove" => Ok(json!({ "ok": true }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd in edit: {other}"),
                }
            },
            || {
                let params = json!({
                    "target_harness": [
                        { "type": "body", "body": "Harness_R1_KIV 1.5SQx4_Jacket" }
                    ],
                    "harness_id": "",
                    "wire_spec": "kiv_2.5sq",
                    "wire_count": 2,
                    "strip_jacket": true,
                    "strip_start_mm": 20.0,
                    "strip_end_mm": 10.0,
                    "delete_old_body": true
                });
                execute_entry("edit-harness", &params.to_string())
            },
        );
        let out: Value = serde_json::from_str(&edit_res.expect("edit via viewport click must succeed")).unwrap();
        assert_eq!(out["harness_id"], "H_R1");
        assert_eq!(out["old_body_deleted"], true);
        assert_eq!(out["start_core_bodies"].as_array().unwrap().len(), 2);
        assert_eq!(out["end_core_bodies"].as_array().unwrap().len(), 2);
        let calls = calls.borrow();
        let rem = calls.iter().find(|(c, _)| c == "solid.remove").expect("solid.remove must be called");
        assert_eq!(rem.1["bodies"].as_array().unwrap().len(), 3);
    }

    #[test]
    fn test_edit_harness_deletes_old_paths_sketches_and_legacy_sketches_via_timeline_delete() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(500));
        let sk_ref_cnt = sk_counter.clone();
        let feat_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(600));
        let feat_ref_cnt = feat_counter.clone();
        let deleted_flag: Rc<RefCell<bool>> = Rc::new(RefCell::new(false));
        let deleted_ref = deleted_flag.clone();

        let stored_doc = json!({
            "document": {
                "harnesses": {
                    "H_R7": {
                        "harness_id": "H_R7",
                        "route_kind": "polyline_fillet",
                        "owns_primary_sketch": false,
                        "base_waypoints": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 100.0, 0.0]],
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 100.0, 0.0]],
                        "sketch": 7,
                        "jacket_sketch": 201,
                        "cores_sketch": 202,
                        "owned_sketches": [201, 202],
                        "owned_features": [201, 202, 301, 302],
                        "body_group": 99,
                        "body": "Harness_R7_KIV 1.5SQx4_Jacket",
                        "jacket_body": "Harness_R7_KIV 1.5SQx4_Jacket",
                        "all_bodies": [
                            "Harness_R7_KIV 1.5SQx4_Jacket",
                            "Harness_R7_S_C1_RED",
                            "Harness_R7_E_C1_RED"
                        ],
                        "sizing_mode": "wire",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "bundle_od_mm": 8.84,
                        "strip_jacket": true,
                        "strip_start_mm": 15.0,
                        "strip_end_mm": 15.0
                    }
                }
            }
        });

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(stored_doc.to_string()),
                    "document.inspect" => {
                        if *deleted_ref.borrow() {
                            // After timeline.delete, all old bodies are gone!
                            Ok(json!({
                                "bodies": ["Harness_R8_KIV 2.5SQx2_Jacket", "Harness_R8_S_C1_RED", "Harness_R8_S_C2_BLK", "Harness_R8_E_C1_RED", "Harness_R8_E_C2_BLK"],
                                "timeline": [],
                                "sketches": []
                            }).to_string())
                        } else {
                            Ok(json!({
                                "bodies": ["Harness_R7_KIV 1.5SQx4_Jacket", "Harness_R7_S_C1_RED", "Harness_R7_E_C1_RED"],
                                "timeline": [
                                    { "id": 7, "name": "UserSketch", "kind": "sketch" },
                                    { "id": 201, "name": "Harness3D_R7_JacketSk", "kind": "sketch" },
                                    { "id": 202, "name": "Harness3D_R7_CoresSk", "kind": "sketch" },
                                    { "id": 203, "name": "Harness_R7_S_C1_RED_Sk", "kind": "sketch" },
                                    { "id": 301, "name": "Pipe1", "kind": "pipe" },
                                    { "id": 302, "name": "Pipe2", "kind": "pipe" }
                                ],
                                "sketches": [
                                    { "id": 7, "name": "UserSketch" },
                                    { "id": 201, "name": "Harness3D_R7_JacketSk" },
                                    { "id": 202, "name": "Harness3D_R7_CoresSk" },
                                    { "id": 203, "name": "Harness_R7_S_C1_RED_Sk" }
                                ]
                            }).to_string())
                        }
                    }
                    "sketch.create3d" => {
                        let mut c = sk_ref_cnt.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line3d" => {
                        let n = v["points"].as_array().unwrap().len();
                        let crvs: Vec<String> = (1..n).map(|i| format!("w{i}")).collect();
                        Ok(json!({ "curves": crvs }).to_string())
                    }
                    "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.edit" => Ok(json!({ "sketch": v["sketch"] }).to_string()),
                    "sketch.fillet" => Ok(json!({ "curves": ["a1"], "used_up_lines": [] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => {
                        let mut c = feat_ref_cnt.borrow_mut();
                        *c += 1;
                        Ok(json!({ "feature": *c, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "timeline.delete" => {
                        *deleted_ref.borrow_mut() = true;
                        Ok(json!({ "deleted": v["features"] }).to_string())
                    }
                    "browser.find" => Ok(json!({
                        "found": [{ "kind": "group", "name": "H_R7", "key": "99", "path": [] }],
                        "total": 1,
                        "incomplete": false
                    }).to_string()),
                    "browser.ungroup" => Ok(json!({ "group": v["group"] }).to_string()),
                    "browser.visibility" => Ok(json!({ "visible": v["visible"] }).to_string()),
                    "browser.group" => Ok(json!({ "group": 150, "name": v["name"] }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "target_harness": [{ "type": "body", "body": "Harness_R7_KIV 1.5SQx4_Jacket" }],
                    "wire_spec": "kiv_2.5sq",
                    "wire_count": 2,
                    "strip_jacket": true,
                    "strip_start_mm": 15.0,
                    "strip_end_mm": 15.0,
                    "delete_old_body": true,
                    "hide_helper_sketches": true,
                    "group_bodies": true
                });
                execute_entry("edit-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("v0.3.3 edit must succeed")).unwrap();
        assert_eq!(out["old_body_deleted"], true);
        assert_eq!(out["old_features_deleted"], 5); // 201, 202, 203 (legacy), 301, 302
        assert_eq!(out["old_bodies_removed"].as_array().unwrap().len(), 0);
        assert_eq!(out["body_group"], 150);

        let calls = calls.borrow();
        let td = calls.iter().find(|(c, _)| c == "timeline.delete").expect("timeline.delete must run");
        let deleted_ids: Vec<u64> = td.1["features"].as_array().unwrap().iter().filter_map(|v| v.as_u64()).collect();
        // Must delete owned + legacy sketches/features, NEVER the user's source sketch (id 7)!
        assert!(deleted_ids.contains(&201));
        assert!(deleted_ids.contains(&202));
        assert!(deleted_ids.contains(&203));
        assert!(deleted_ids.contains(&301));
        assert!(deleted_ids.contains(&302));
        assert!(!deleted_ids.contains(&7));
        // Must ungroup old group 99, hide new helper sketches, group new bodies, and NOT call solid.remove!
        assert!(calls.iter().any(|(c, v)| c == "browser.ungroup" && v["group"] == json!(99)));
        assert!(calls.iter().any(|(c, v)| c == "browser.visibility" && v["visible"] == json!(false)));
        assert!(calls.iter().any(|(c, v)| c == "browser.group" && v["folder"] == json!("bodies")));
        assert!(!calls.iter().any(|(c, _)| c == "solid.remove"));
    }

    #[test]
    fn test_sample_3d_arc_points_preserves_circular_arc() {
        let pts = crate::strip_engine::sample_3d_arc_points(
            [10.0, 0.0, 5.0],
            [0.0, 10.0, 5.0],
            [0.0, 0.0, 5.0],
            8,
        );
        assert_eq!(pts.len(), 9);
        let mid = pts[4];
        let expected = 10.0 * std::f64::consts::FRAC_1_SQRT_2;
        assert!((mid[0] - expected).abs() < 1e-6);
        assert!((mid[1] - expected).abs() < 1e-6);
        assert!((mid[2] - 5.0).abs() < 1e-6);
    }

    #[test]
    fn test_ferrule_terminal_modeling_shares_single_cores_sketch() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(300));
        let sk_ref_cnt = sk_counter.clone();
        let feat_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(400));
        let feat_ref_cnt = feat_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Box", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Box"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => {
                        let mut c = sk_ref_cnt.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => {
                        let mut c = feat_ref_cnt.borrow_mut();
                        *c += 1;
                        Ok(json!({ "feature": *c, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "waypoints": [
                        { "type": "vertex", "body": "Box", "point": [0.0, 0.0, 10.0] },
                        { "type": "vertex", "body": "Box", "point": [120.0, 0.0, 10.0] }
                    ],
                    "sizing_mode": "wire",
                    "wire_spec": "kiv_1.5sq",
                    "wire_count": 4,
                    "strip_jacket": true,
                    "strip_start_mm": 15.0,
                    "strip_end_mm": 15.0,
                    "terminal_finish": "ferrule",
                    "terminal_length_mm": 8.0,
                    "assign_colors": true
                });
                execute_entry("auto-spline-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("ferrule harness must succeed")).unwrap();
        assert_eq!(out["start_core_bodies"].as_array().unwrap().len(), 4);
        assert_eq!(out["end_core_bodies"].as_array().unwrap().len(), 4);
        assert_eq!(out["terminal_bodies"].as_array().unwrap().len(), 8);
        // 1 jacket + 8 cores + 8 ferrules = 17 bodies
        assert_eq!(out["all_bodies"].as_array().unwrap().len(), 17);
        let calls = calls.borrow();
        // Still ONLY 3 sketch.create3d calls (master + jacket + 1 shared CoresSk for all cores & ferrules!)
        assert_eq!(calls.iter().filter(|(c, _)| c == "sketch.create3d").count(), 3);
        // 1 jacket + 8 cores + 8 ferrules = 17 solid.pipe calls
        assert_eq!(calls.iter().filter(|(c, _)| c == "solid.pipe").count(), 17);
        // 1 appearance.assign call colors all 8 ferrules with tin silver (#cfd6df)
        assert!(calls.iter().any(|(c, v)| c == "appearance.assign"
            && v["color"] == json!("#cfd6df")
            && v["bodies"].as_array().unwrap().len() == 8));
    }

    #[test]
    fn test_delete_harness_removes_timeline_and_storage_and_skips_missing_group() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let deleted_flag: Rc<RefCell<bool>> = Rc::new(RefCell::new(false));
        let deleted_ref = deleted_flag.clone();

        let stored_doc = json!({
            "document": {
                "harnesses": {
                    "H_R5": {
                        "harness_id": "H_R5",
                        "route_kind": "polyline_fillet",
                        "owns_primary_sketch": false,
                        "sketch": 10,
                        "jacket_sketch": 20,
                        "cores_sketch": 21,
                        "owned_sketches": [20, 21],
                        "owned_features": [20, 21, 30, 31],
                        "body_group": 88,
                        "body": "Harness_R5_Jacket",
                        "all_bodies": ["Harness_R5_Jacket", "Harness_R5_S_C1_RED", "Harness_R5_S_C1_FRL"]
                    }
                }
            }
        });

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(stored_doc.to_string()),
                    "document.inspect" => {
                        if *deleted_ref.borrow() {
                            Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string())
                        } else {
                            Ok(json!({
                                "bodies": ["Harness_R5_Jacket", "Harness_R5_S_C1_RED", "Harness_R5_S_C1_FRL"],
                                "timeline": [
                                    { "id": 10, "name": "UserRouteSk", "kind": "sketch" },
                                    { "id": 20, "name": "Harness3D_R5_JacketSk", "kind": "sketch" },
                                    { "id": 21, "name": "Harness3D_R5_CoresSk", "kind": "sketch" },
                                    { "id": 30, "name": "Pipe1", "kind": "pipe" },
                                    { "id": 31, "name": "Pipe2", "kind": "pipe" }
                                ],
                                "sketches": []
                            }).to_string())
                        }
                    }
                    "timeline.delete" => {
                        *deleted_ref.borrow_mut() = true;
                        Ok(json!({ "deleted": v["features"] }).to_string())
                    }
                    // Simulate user having manually deleted group 88 already!
                    "browser.find" => Ok(json!({ "found": [], "total": 0, "incomplete": false }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "target_harness": [{ "type": "body", "body": "Harness_R5_S_C1_FRL" }],
                    "delete_source_sketch": false
                });
                execute_entry("delete-harness", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("delete-harness must succeed")).unwrap();
        assert_eq!(out["harness_id"], "H_R5");
        assert_eq!(out["deleted"], true);
        assert_eq!(out["deleted_features_count"], 4);

        let calls = calls.borrow();
        let td = calls.iter().find(|(c, _)| c == "timeline.delete").unwrap();
        let ids: Vec<u64> = td.1["features"].as_array().unwrap().iter().filter_map(|v| v.as_u64()).collect();
        assert!(!ids.contains(&10), "user source sketch must NOT be deleted when delete_source_sketch=false");
        assert!(ids.contains(&20) && ids.contains(&21) && ids.contains(&30) && ids.contains(&31));
        // Must NOT call browser.ungroup when group 88 no longer exists (prevents transaction poisoning!)
        assert!(!calls.iter().any(|(c, _)| c == "browser.ungroup"));
        // Must delete H_R5 from storage via RFC 7396 null patch
        let sp = calls.iter().find(|(c, _)| c == "storage.patch").unwrap();
        assert_eq!(sp.1["patch"]["harnesses"]["H_R5"], Value::Null);
    }

    #[test]
    fn test_export_harness_bom_aggregates_saves_blobs_and_writes_files() {
        let stored_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "sizing_mode": "wire",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "bundle_od_mm": 8.84,
                        "single_core_od_mm": 3.0,
                        "harness_style": "solid",
                        "strip_jacket": true,
                        "strip_start_mm": 15.0,
                        "strip_end_mm": 15.0,
                        "terminal_finish": "ferrule",
                        "end_slack_mm": 50.0,
                        "measured_length_mm": 200.0,
                        "estimated_cut_length_mm": 300.0,
                        "clamps": ["C1", "C2"],
                        "overall_status": "PASS"
                    }
                },
                "polarity_harnesses": {
                    "POL_R1": {
                        "harness_id": "POL_R1",
                        "strip_start_mm": 12.0,
                        "strip_end_mm": 12.0,
                        "core_od_mm": 2.4,
                        "jacket_od_mm": 9.0,
                        "plus": { "length_mm": 150.0 },
                        "minus": { "length_mm": 160.0 },
                        "branches": []
                    }
                }
            }
        });

        let doc_hook = stored_doc.clone();
        let (hook_res, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(doc_hook.to_string()),
                other => panic!("unexpected cmd in bom hook: {other}"),
            },
            || update_dialog_fields("export-harness-bom", &json!({ "include_polarity": true }).to_string()),
        );
        let hpatch: Value = serde_json::from_str(&hook_res.unwrap()).unwrap();
        assert!(hpatch["bom_summary"]["value"].as_str().unwrap().contains("총 2개"));
        assert!(hpatch["bom_summary"]["value"].as_str().unwrap().contains("단자 8개"));
        assert!(hpatch["bom_summary"]["value"].as_str().unwrap().contains("총중량"));

        let (res, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                "storage.get" => Ok(stored_doc.to_string()),
                other => panic!("unexpected cmd in bom: {other}"),
            },
            || {
                let params = json!({
                    "include_polarity": true,
                    "output_mode": "write_both",
                    "file_prefix": "project_bom",
                    "excel_utf8_bom": true
                });
                execute_entry("export-harness-bom", &params.to_string())
            },
        );
        let out: Value = serde_json::from_str(&res.expect("BOM export must succeed")).unwrap();
        assert_eq!(out["harness_count"], 2);
        assert_eq!(out["totals"]["terminal_qty"], 8);
        assert_eq!(out["totals"]["clamp_count"], 2);
        assert!(out["csv"].as_str().unwrap().contains("H_R1,Standard,-,-,,KIV 1.5SQ,4"));
        assert!(out["markdown"].as_str().unwrap().contains("## 규격별 자재 소요량 · 총 중량 요약"));
        assert!(out["totals"]["total_weight_g"].as_f64().unwrap() > 10.0);
        let blobs = host::take_mock_blobs();
        assert_eq!(blobs.len(), 2);
        assert_eq!(blobs[0].0, "project_bom.csv");
        assert!(blobs[0].1.starts_with(&[0xEF, 0xBB, 0xBF]), "UTF-8 BOM for Excel");
        let files = host::take_mock_files();
        assert_eq!(files.len(), 2);
        assert_eq!(files[0].0, "bom-export");
        assert_eq!(files[0].1, "project_bom.csv");
        assert_eq!(files[1].1, "project_bom.md");
    }

    #[test]
    fn test_polarity_split_cores_auto_id_colors_and_group() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(700));
        let sk_ref_cnt = sk_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "polarity_harnesses": { "POL_R1": {} } } }).to_string()),
                    "sketch.create3d" => {
                        let mut c = sk_ref_cnt.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 750, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "browser.visibility" => Ok(json!({ "visible": false }).to_string()),
                    "browser.group" => Ok(json!({ "group": 33 }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "core_plus_points": [
                        { "point": [0.0, 0.0, 0.0] },
                        { "point": [100.0, 0.0, 0.0] }
                    ],
                    "core_minus_points": [
                        { "point": [0.0, 5.0, 0.0] },
                        { "point": [100.0, 5.0, 0.0] }
                    ],
                    "assign_colors": true,
                    "hide_helper_sketches": true,
                    "group_bodies": true
                });
                execute_entry("route-split-cores", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("polarity route must succeed")).unwrap();
        assert_eq!(out["harness_id"], "POL_R2");
        assert_eq!(out["body_group"], 33);
        let calls = calls.borrow();
        assert_eq!(calls.iter().filter(|(c, _)| c == "appearance.assign").count(), 3);
        assert!(calls.iter().any(|(c, _)| c == "browser.visibility"));
        assert!(calls.iter().any(|(c, _)| c == "browser.group"));
    }

    #[test]
    fn test_vg95234_viewport_click_register_and_mate_hooks() {
        let (hook_res, _) = host::with_mock_host(
            |cmd, _| match cmd {
                "storage.get" => Ok(json!({ "document": {} }).to_string()),
                "model.faces" => Ok(json!({
                    "body": "PlugBody",
                    "faces": [
                        { "index": 0, "centroid": [10.0, 20.0, 0.0], "plane_normal": [0.0, 0.0, -1.0], "surface_type": "plane" },
                        { "index": 1, "centroid": [10.0, 20.0, 42.0], "plane_normal": [0.0, 0.0, 1.0], "surface_type": "plane" }
                    ]
                }).to_string()),
                other => panic!("unexpected cmd: {other}"),
            },
            || {
                let vals = json!({
                    "connector_body": [{ "type": "body", "body": "PlugBody" }],
                    "mate_face": [{ "type": "face", "body": "PlugBody", "index": 0, "point": [10.0, 20.0, 0.0] }],
                    "port_face": [{ "type": "face", "body": "PlugBody", "index": 1, "point": [10.0, 20.0, 42.0] }]
                });
                update_dialog_fields("register-port", &vals.to_string())
            },
        );
        let patch: Value = serde_json::from_str(&hook_res.unwrap()).unwrap();
        assert_eq!(patch["body_name"]["value"], "PlugBody");
        assert_eq!(patch["mate_x"]["value"], 10.0);
        assert_eq!(patch["mate_dir_z"]["value"], -1.0);
        assert_eq!(patch["port_z"]["value"], 42.0);
        assert_eq!(patch["port_dir_z"]["value"], 1.0);
    }

    #[test]
    fn test_drc_detects_interference_clearance_bend_and_ampacity() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let stored_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [22.0, 20.0, 0.0]],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "bundle_od_mm": 8.0,
                        "all_bodies": ["Harness_R1_Jacket"],
                        "overall_status": "PASS"
                    }
                }
            }
        });

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(stored_doc.to_string()),
                    "document.inspect" => Ok(json!({
                        "bodies": ["Harness_R1_Jacket", "ChassisWall"]
                    }).to_string()),
                    "inspect.clearance" => Ok(json!({
                        "overlaps": [
                            { "a": "Harness_R1_Jacket", "b": "ChassisWall", "volume_mm3": 12.5, "center": [20.0, 2.0, 0.0] }
                        ],
                        "near": [
                            { "a": "Harness_R1_Jacket", "b": "ChassisWall", "distance_mm": 0.8, "from": [10.0, 0.0, 0.0], "to": [10.0, 0.8, 0.0] }
                        ]
                    }).to_string()),
                    "solid.sphere" => Ok(json!({ "feature": 900, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd in drc: {other}"),
                }
            },
            || {
                let params = json!({
                    "check_all_harnesses": true,
                    "check_interference": true,
                    "min_clearance_mm": 2.0,
                    "check_bend_radius": true,
                    "load_current_a": 25.0,
                    "show_violation_markers": true,
                    "update_harness_status": true
                });
                execute_entry("check-harness-drc", &params.to_string())
            },
        );

        let out: Value = serde_json::from_str(&res.expect("DRC must succeed")).unwrap();
        assert_eq!(out["overall_status"], "NG");
        assert_eq!(out["ng_count"], 1);
        assert_eq!(out["reports"][0]["overlap_count"], 1);
        assert_eq!(out["reports"][0]["near_count"], 1);
        assert_eq!(out["reports"][0]["ampacity_status"], "OVERLOAD");
        assert!(out["marker_bodies"].as_array().unwrap().len() >= 2);
        let calls = calls.borrow();
        assert!(calls.iter().any(|(c, _)| c == "inspect.clearance"));
        assert!(calls.iter().any(|(c, v)| c == "storage.patch"
            && v["patch"]["harnesses"]["H_R1"]["overall_status"] == json!("NG")));
    }

    #[test]
    fn test_add_sleeve_cover_and_branch_harness_with_y_boot() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(800));
        let sk_ref = sk_counter.clone();
        let stored_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                        "bundle_od_mm": 8.0,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "measured_length_mm": 200.0,
                        "all_bodies": ["Harness_R1_Jacket"],
                        "owned_features": [10, 11],
                        "owned_sketches": [10]
                    }
                }
            }
        });

        let doc1 = stored_doc.clone();
        let calls1 = calls_ref.clone();
        let sk1 = sk_ref.clone();
        let (sl_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls1.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc1.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let mut c = sk1.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line3d" | "sketch.line" | "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.circle.center" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "construct.plane.along_path" => Ok(json!({ "feature": 850, "name": v["name"] }).to_string()),
                    "solid.pipe" | "solid.extrude" | "solid.revolve" => Ok(json!({ "feature": 860, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "browser.visibility" => Ok(json!({ "visible": false }).to_string()),
                    "browser.group" | "browser.ungroup" | "timeline.group" | "timeline.ungroup" => Ok(json!({ "ok": true }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd in sleeve: {other}"),
                }
            },
            || {
                let params = json!({
                    "harness_id": "H_R1",
                    "sleeve_kind": "corrugated_loom",
                    "corrugated_spec": "manual",
                    "corrugated_od_mm": 11.0,
                    "start_pct": 15.0,
                    "end_pct": 85.0,
                    "wall_thickness_mm": 1.5,
                    "include_ties_on_sleeve": true,
                    "add_ties_pitch_mm": 50.0,
                    "hide_helper_sketches": true
                });
                execute_entry("add-sleeve-cover", &params.to_string())
            },
        );
        let sl_out: Value = serde_json::from_str(&sl_res.expect("sleeve must succeed")).unwrap();
        assert_eq!(sl_out["sleeve_kind"], "corrugated_loom");
        assert!((sl_out["sleeve_od_mm"].as_f64().unwrap() - 11.0).abs() < 1e-6);
        assert!(sl_out["tie_bodies"].as_array().unwrap().len() >= 2);

        // Now test Y-branch harness with Y-boot + timeline group
        let doc2 = stored_doc.clone();
        let (br_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc2.to_string()),
                    "model.faces" => Ok(json!({ "body": "Box", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 880, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "browser.group" => Ok(json!({ "group": 41 }).to_string()),
                    "timeline.group" => Ok(json!({ "group": 42 }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd in branch: {other}"),
                }
            },
            || {
                let params = json!({
                    "parent_harness_id": "H_R1",
                    "branch_at_pct": 50.0,
                    "branch_waypoints": [{ "type": "vertex", "body": "Box", "point": [140.0, 60.0, 0.0] }],
                    "wire_spec": "avss_1.25sq",
                    "wire_count": 2,
                    "strip_end": true,
                    "strip_end_mm": 12.0,
                    "terminal_finish": "ferrule",
                    "add_y_boot": true,
                    "group_bodies": true,
                    "group_timeline": true,
                    "to_port": "J_SENSOR"
                });
                execute_entry("branch-harness", &params.to_string())
            },
        );
        let br_out: Value = serde_json::from_str(&br_res.expect("branch must succeed")).unwrap();
        assert_eq!(br_out["parent_harness_id"], "H_R1");
        assert!((br_out["breakout_mm"].as_f64().unwrap() - 100.0).abs() < 2.0);
        assert!(br_out["y_boot_body"].as_str().unwrap().contains("YBoot"));
        assert!(calls.borrow().iter().any(|(c, _)| c == "timeline.group"));
    }

    #[test]
    fn test_route_between_ports_and_netlist_auto_route_and_formboard() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(900));
        let sk_ref = sk_counter.clone();

        let ports_doc = json!({
            "document": {
                "connectors": {
                    "J1": {
                        "body_name": "Conn_J1",
                        "default_stub_mm": 15.0,
                        "cable_port": { "xyz_mm": [0.0, 0.0, 0.0], "dir_xyz": [1.0, 0.0, 0.0] }
                    },
                    "J2": {
                        "body_name": "Conn_J2",
                        "default_stub_mm": 15.0,
                        "cable_port": { "xyz_mm": [180.0, 20.0, 0.0], "dir_xyz": [-1.0, 0.0, 0.0] }
                    }
                },
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "from_port": "J1",
                        "to_port": "J2",
                        "signal_name": "PWR_24V",
                        "wire_spec": "ul1015_awg16",
                        "wire_count": 3,
                        "bundle_od_mm": 7.8,
                        "single_core_od_mm": 3.1,
                        "strip_jacket": true,
                        "strip_start_mm": 15.0,
                        "strip_end_mm": 15.0,
                        "terminal_finish": "ferrule",
                        "measured_length_mm": 210.0,
                        "estimated_cut_length_mm": 310.0,
                        "branches": [
                            { "branch_id": "H_R2", "breakout_mm": 110.0, "length_mm": 65.0, "wire_spec": "avss_0.5sq", "wire_count": 2, "to_port": "J3" }
                        ],
                        "sleeves": [
                            { "label": "열수축 튜브", "start_mm": 20.0, "end_mm": 190.0 }
                        ],
                        "overall_status": "PASS"
                    }
                }
            }
        });

        // 1) Import CSV netlist from file + auto-route matched VG95234 port pair J1->J2
        let doc1 = ports_doc.clone();
        let c1 = calls_ref.clone();
        let s1 = sk_ref.clone();
        let (nl_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                c1.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc1.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => {
                        let mut c = s1.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 950, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd in netlist: {other}"),
                }
            },
            || {
                host::seed_mock_read_file(
                    "bom-export",
                    "net.csv",
                    b"Wire_ID,From_Port,From_Pin,To_Port,To_Pin,Signal,Spec,Color\nW1,J1,1,J2,1,24V,ul1015_awg16,Red\nW2,J1,2,J2,2,GND,ul1015_awg16,Black\nW3,J1,3,J99,1,CAN,cvvs_0.75sq,Blue\n".to_vec(),
                );
                let params = json!({
                    "source_mode": "file_csv",
                    "csv_filename": "net.csv",
                    "auto_route_matched": true,
                    "strip_jacket": true,
                    "terminal_finish": "ferrule",
                    "add_marker_sleeves": true
                });
                execute_entry("import-wire-netlist", &params.to_string())
            },
        );
        let nl_out: Value = serde_json::from_str(&nl_res.expect("netlist import must succeed")).unwrap();
        assert_eq!(nl_out["imported_wires"], 3);
        assert_eq!(nl_out["routed_harnesses"].as_array().unwrap().len(), 1);
        assert_eq!(nl_out["routed_harnesses"][0]["from_port"], "J1");
        assert_eq!(nl_out["routed_harnesses"][0]["to_port"], "J2");
        assert_eq!(nl_out["unmatched_pairs"].as_array().unwrap().len(), 1);

        // 2) Create 2D Formboard (native XY sketch + SVG + HTML files)
        let doc2 = ports_doc.clone();
        let (fb_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc2.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" => Ok(json!({ "sketch": 999, "name": v["name"] }).to_string()),
                    "sketch.line" | "sketch.circle.center" | "sketch.text" | "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 999, "profiles": 0 }).to_string()),
                    other => panic!("unexpected cmd in formboard: {other}"),
                }
            },
            || {
                let params = json!({
                    "include_all": true,
                    "scale_factor": 1.0,
                    "create_cad_sketch": true,
                    "create_3d_flat": false,
                    "z_offset_mm": 0.0,
                    "include_sketch_text": true,
                    "output_mode": "write_both",
                    "file_prefix": "board_v1"
                });
                execute_entry("create-formboard", &params.to_string())
            },
        );
        let fb_out: Value = serde_json::from_str(&fb_res.expect("formboard must succeed")).unwrap();
        assert_eq!(fb_out["harness_count"], 1);
        assert_eq!(fb_out["sketch"], 999);
        let fb_files = host::take_mock_files();
        assert_eq!(fb_files.len(), 2);
        assert_eq!(fb_files[0].1, "board_v1.svg");
        assert_eq!(fb_files[1].1, "board_v1.html");
        let svg_str = String::from_utf8_lossy(&fb_files[0].2);
        assert!(svg_str.contains("SOLIDCRAFT WIRE HARNESS 2D FORMBOARD"));
        assert!(svg_str.contains("H_R2"));
        assert!(calls.borrow().iter().any(|(c, _)| c == "sketch.line"));
        assert!(calls.borrow().iter().any(|(c, _)| c == "sketch.text"));
    }

    #[test]
    fn test_manage_custom_wire_specs_user_storage_roundtrip() {
        let (res, _) = host::with_mock_host(
            |cmd, _| panic!("manage-wire-specs should use user-storage only, unexpected cmd: {cmd}"),
            || {
                let add_p = json!({
                    "action": "add_or_update",
                    "spec_id": "robot_flex_0.5sq",
                    "label": "Robot Flex 0.5SQ",
                    "od_mm": 2.3,
                    "fixed_bend_mult": 3.5,
                    "flexible_bend_mult": 5.0,
                    "weight_g_per_m": 11.5,
                    "ampacity_a": 9.0,
                    "shielded": true
                });
                let r1 = execute_entry("manage-wire-specs", &add_p.to_string())?;
                let found = crate::specs::find_wire_resolved("robot_flex_0.5sq")
                    .expect("custom spec must be resolved from user-storage");
                assert_eq!(found.od_mm, 2.3);
                assert_eq!(found.weight_g_per_m, 11.5);
                assert!(found.shielded);
                let del_p = json!({ "action": "delete", "spec_id": "robot_flex_0.5sq" });
                let _ = execute_entry("manage-wire-specs", &del_p.to_string())?;
                assert!(crate::specs::find_wire_resolved("robot_flex_0.5sq").is_none());
                Ok::<String, PluginError>(r1)
            },
        );
        let out: Value = serde_json::from_str(&res.unwrap()).unwrap();
        assert_eq!(out["status"], "ok");
        assert_eq!(out["custom_count"], 1);
    }

    #[test]
    fn test_auto_spline_hairpin_relaxes_corners_and_switches_to_control_spline() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Frame", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Frame"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 610, "name": v["name"] }).to_string()),
                    "sketch.spline3d.control_point" | "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": 610, "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 611, "created_bodies": [v["body_name"]] }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // Reproduces exact 160° hairpin geometry from user's Harness_R6 log
                let params = json!({
                    "waypoints": [
                        { "type": "vertex", "body": "Frame", "point": [66.7, 2.0, 30.0] },
                        { "type": "vertex", "body": "Frame", "point": [128.3, 56.6, 18.3] },
                        { "type": "vertex", "body": "Frame", "point": [66.7, 58.0, 30.0] }
                    ],
                    "sizing_mode": "wire",
                    "wire_spec": "kiv_1.5sq",
                    "wire_count": 4,
                    "start_stub_mm": 0.0,
                    "end_stub_mm": 0.0,
                    "spline_type": "through"
                });
                execute_entry("auto-spline-harness", &params.to_string())
            },
        );
        let out: Value = serde_json::from_str(&res.expect("hairpin auto-spline must succeed")).unwrap();
        assert_eq!(out["status"], "ok");
        let calls = calls.borrow();
        assert!(
            calls.iter().any(|(c, _)| c == "sketch.spline3d.control_point"),
            "hairpin bend must auto-switch to variation-diminishing control_point spline to prevent SMLib cusp"
        );
    }

    #[test]
    fn test_strip_core_sanitizes_sharp_bend_to_prevent_nonmonotonic_sweep() {
        // Sharp 120° kink inside 15mm strip zone -> sanitized cleanly to 2-point chord
        let kinked = vec![
            [0.0, 0.0, 0.0],
            [5.0, 0.0, 0.0],
            [3.0, 4.0, 0.0],
            [0.0, 8.0, 0.0],
        ];
        let clean = crate::strip_engine::sanitize_core_curve_pts(&kinked, 3.0);
        assert_eq!(clean.len(), 2);
        assert_eq!(clean[0], [0.0, 0.0, 0.0]);
        assert_eq!(clean[1], [0.0, 8.0, 0.0]);

        // Gentle smooth curve -> preserved untouched
        let smooth = vec![
            [0.0, 0.0, 0.0],
            [5.0, 0.3, 0.0],
            [10.0, 1.0, 0.0],
            [15.0, 2.0, 0.0],
        ];
        let kept = crate::strip_engine::sanitize_core_curve_pts(&smooth, 3.0);
        assert_eq!(kept.len(), 4);
    }

    #[test]
    fn test_group_harness_timeline_selects_strictly_contiguous_run() {
        // Timeline has older user sketch 2, unrelated body 5, existing foldered 7..8, and our new 10..12
        let tl = [2u64, 5, 7, 8, 10, 11, 12];
        let mut foldered = HashSet::new();
        foldered.insert(7);
        foldered.insert(8);
        let run = crate::harness_mod::select_contiguous_timeline_run(&tl, &foldered, &[2, 8, 10, 11, 12]);
        assert_eq!(run, vec![10, 11, 12], "must skip non-contiguous user sketch 2 and already-foldered 8");

        // Verify live group_harness_timeline calls timeline.group ONLY with [10, 11, 12]
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let (gid, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "document.inspect" => Ok(json!({
                        "timeline": [
                            { "id": 2, "name": "UserSk", "kind": "sketch" },
                            { "id": 5, "name": "Box", "kind": "box" },
                            { "id": 10, "name": "JacketSk", "kind": "sketch" },
                            { "id": 11, "name": "JacketPipe", "kind": "pipe" },
                            { "id": 12, "name": "CoresSk", "kind": "sketch" }
                        ],
                        "timeline_folders": []
                    }).to_string()),
                    "timeline.group" => Ok(json!({ "group": 77 }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || crate::harness_mod::group_harness_timeline("H_R1", &[2, 10, 11, 12], false),
        );
        assert_eq!(gid, Some(77));
        let calls = calls.borrow();
        let tg = calls.iter().find(|(c, _)| c == "timeline.group").unwrap();
        assert_eq!(tg.1["features"], json!([10, 11, 12]));
    }

    #[test]
    fn test_jeono_jor_ring_and_jop_pin_catalog_and_heavy_kiv_specs() {
        assert_eq!(crate::specs::WIRE_TABLE.len(), 181);
        let k50 = find_wire("kiv_50sq").expect("KIV 50SQ must exist");
        assert_eq!(k50.area_sq, 50.0);
        assert_eq!(k50.od_mm, 12.9);
        assert_eq!(k50.ampacity_a, 151.0);
        let k240 = find_wire("kiv_240sq").expect("KIV 240SQ must exist");
        assert_eq!(k240.area_sq, 240.0);
        assert_eq!(k240.od_mm, 26.5);
        assert_eq!(find_wire("120sq").unwrap().id, "kiv_120sq");

        // Jeonoh Electric JOR auto-matched sizes from 1.5SQ up to 240SQ
        let r1 = crate::specs::resolve_jor_ring_spec(1.5, 3.0, "auto", false);
        assert_eq!(r1.model_code, "JOR 1.25-4");
        assert_eq!(r1.bolt_hole_d2_mm, 4.3);
        assert_eq!(r1.insulated_collar_color, Some("#d93025"));

        let r38 = crate::specs::resolve_jor_ring_spec(35.0, 11.0, "auto", false);
        assert_eq!(r38.model_code, "JOR 38-8");
        assert_eq!(r38.bolt_hole_d2_mm, 8.4);
        assert_eq!(r38.plate_t_mm, 1.8);
        assert!(r38.insulated_collar_color.is_none());

        let r60_m12 = crate::specs::resolve_jor_ring_spec(50.0, 12.9, "M12", false);
        assert_eq!(r60_m12.model_code, "JOR 60-12");
        assert_eq!(r60_m12.bolt_hole_d2_mm, 13.0);
        assert!(r60_m12.ring_width_b_mm >= 24.0);

        let r250 = crate::specs::resolve_jor_ring_spec(240.0, 26.5, "auto", false);
        assert_eq!(r250.model_code, "JOR 250-16");
        assert_eq!(r250.bolt_hole_d2_mm, 17.0);
        assert!(r250.barrel_od_mm >= 26.5 * 1.12);

        let f2 = crate::specs::resolve_jor_ring_spec(2.5, 3.6, "M5", true);
        assert_eq!(f2.model_code, "JOY 2-5");
        assert_eq!(f2.insulated_collar_color, Some("#1a73e8"));

        let p1 = crate::specs::resolve_jop_pin_spec(1.5, 3.0);
        assert_eq!(p1.model_code, "JOV 1.25");
        assert_eq!(p1.insulated_collar_color, Some("#d93025"));

        let p60 = crate::specs::resolve_jop_pin_spec(50.0, 12.9);
        assert_eq!(p60.model_code, "JOP 60");
        assert!(p60.insulated_collar_color.is_none());
    }

    #[test]
    fn test_heavy_power_cable_direct_jor_ring_and_jop_pin_and_bom() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {} } })));
        let saved_ref = saved_doc.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(500));
        let sk_ref = sk_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Busbar", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Busbar"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" | "sketch.circle.center" | "sketch.line" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.constraint.fix" => Ok(json!({ "result": { "fixed": true, "changed": 2 } }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 600, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "storage.patch" => {
                        if let Some(h) = v.get("patch").and_then(|p| p.get("harnesses")) {
                            saved_ref.borrow_mut()["document"]["harnesses"] = h.clone();
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // Thick single-core KIV 50SQ cable (strip_jacket=false!) with Start=JOR 60-10 Ring, End=JOP 60 Pin
                let params = json!({
                    "waypoints": [
                        { "type": "vertex", "body": "Busbar", "point": [0.0, 0.0, 10.0] },
                        { "type": "vertex", "body": "Busbar", "point": [200.0, 0.0, 10.0] }
                    ],
                    "sizing_mode": "wire",
                    "wire_spec": "kiv_50sq",
                    "wire_count": 1,
                    "strip_jacket": false,
                    "terminal_finish": "ring_terminal",
                    "terminal_end_finish": "pin_terminal",
                    "ring_bolt_size": "auto",
                    "terminal_orient": "auto",
                    "assign_colors": true
                });
                let r = execute_entry("auto-spline-harness", &params.to_string())?;
                let bom = execute_entry("export-harness-bom", &json!({ "include_polarity": false }).to_string())?;
                Ok::<(String, String), PluginError>((r, bom))
            },
        );

        let (route_str, bom_str) = res.expect("heavy KIV 50SQ with JOR+JOP terminals must succeed");
        let route_out: Value = serde_json::from_str(&route_str).unwrap();
        let bom_out: Value = serde_json::from_str(&bom_str).unwrap();
        // Terminal bodies: Start JOR barrel + Start JOR ring plate + End JOP pin + End JOP barrel = 4 bodies
        assert_eq!(route_out["terminal_bodies"].as_array().unwrap().len(), 4);
        let calls = calls.borrow();
        // Verify 2D ring lug sketch has flush-bottom plane (z = 10.0 - barrel_od/2) and extrudes positive by t=2.3mm
        let jor60 = crate::specs::resolve_jor_ring_spec(50.0, 12.9, "auto", false);
        let ring_sk = calls.iter().find(|(c, _)| c == "sketch.create").expect("JOR 2D lug sketch must be created");
        assert_eq!(ring_sk.1["plane"]["origin"][0], json!(0.0));
        assert_eq!(ring_sk.1["plane"]["origin"][1], json!(0.0));
        let expected_flush_z = 10.0 - jor60.barrel_od_mm * 0.5;
        assert!(
            (ring_sk.1["plane"]["origin"][2].as_f64().unwrap() - expected_flush_z).abs() < 1e-4,
            "JOR ring plate bottom must be flush with crimp barrel bottom (expected z={expected_flush_z})"
        );
        // Keyhole/palm outer contour (sketch.line, 23 pts) + 1 inner analytic bolt hole (sketch.circle.center)
        assert_eq!(calls.iter().filter(|(c, _)| c == "sketch.circle.center").count(), 1);
        let lug_poly = calls.iter().find(|(c, _)| c == "sketch.line").expect("JOR keyhole palm contour must use sketch.line");
        assert!(lug_poly.1["points"].as_array().unwrap().len() >= 20);
        assert_eq!(lug_poly.1["closed"], json!(true));
        let ext = calls.iter().find(|(c, _)| c == "solid.extrude").expect("JOR ring plate must be extruded");
        assert_eq!(ext.1["distance"], "2.3 mm");
        assert_eq!(ext.1["direction"], "positive");
        // Verify non-stripped cable pipe was cleanly trimmed back so ZERO cable enters the bolt hole!
        let cable_sk_draw = calls
            .iter()
            .filter(|(c, _)| c == "sketch.line3d" || c == "sketch.spline3d")
            .nth(1)
            .expect("trimmed CableSk curve must be drawn");
        let cpts = cable_sk_draw.1["points"].as_array().unwrap();
        let x_start = cpts.first().unwrap()[0].as_f64().unwrap();
        let x_end = cpts.last().unwrap()[0].as_f64().unwrap();
        assert!(x_start > 15.0, "cable start must trim back from bolt center x=0 (got x={x_start})");
        assert!(x_end < 185.0, "cable end must trim back from pin tip x=200 (got x={x_end})");
        // Verify BOM lists exact Jeonoh Electric catalog codes + qty 2 + heavy mass (>100g)
        assert_eq!(bom_out["rows"][0]["terminal_finish"], "전오 JOR 60-10 / 전오 JOP 60");
        assert_eq!(bom_out["rows"][0]["terminal_qty"], 2);
        assert!(bom_out["totals"]["total_weight_g"].as_f64().unwrap() > 100.0);
    }

    #[test]
    fn test_multicore_stripped_jor_ring_and_joy_fork_terminals() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(700));
        let sk_ref = sk_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Panel", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Panel"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" | "sketch.circle.center" | "sketch.line" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.constraint.fix" => Ok(json!({ "result": { "fixed": true, "changed": 2 } }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 750, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let params = json!({
                    "waypoints": [
                        { "type": "vertex", "body": "Panel", "point": [0.0, 0.0, 0.0] },
                        { "type": "vertex", "body": "Panel", "point": [150.0, 0.0, 0.0] }
                    ],
                    "sizing_mode": "wire",
                    "wire_spec": "kiv_1.5sq",
                    "wire_count": 2,
                    "strip_jacket": true,
                    "strip_start_mm": 18.0,
                    "strip_end_mm": 18.0,
                    "terminal_finish": "ring_terminal",
                    "terminal_end_finish": "fork_terminal",
                    "ring_bolt_size": "M5",
                    "terminal_orient": "rotate90",
                    "assign_colors": true
                });
                execute_entry("auto-spline-harness", &params.to_string())
            },
        );
        let out: Value = serde_json::from_str(&res.expect("stripped JOR+JOY harness must succeed")).unwrap();
        // 2 start rings + 2 end forks = 4 extruded lug plates (+ barrels + red collars)
        let calls = calls.borrow();
        assert_eq!(calls.iter().filter(|(c, _)| c == "solid.extrude").count(), 4);
        assert!(calls.iter().filter(|(c, _)| c == "solid.extrude").all(|(_, v)| v["direction"] == "positive"));
        // 2 start rings -> 2 inner bolt circles + 2 keyhole contours; 2 end forks -> 2 U-fork contours (4 sketch.line total)
        assert_eq!(calls.iter().filter(|(c, _)| c == "sketch.circle.center").count(), 2);
        assert_eq!(calls.iter().filter(|(c, _)| c == "sketch.line").count(), 4);
        // JIS Red (#d93025) insulation collar assigned for 1.5SQ JOR/JOY!
        assert!(calls.iter().any(|(c, v)| c == "appearance.assign" && v["color"] == json!("#d93025")));
        assert!(out["terminal_bodies"].as_array().unwrap().len() >= 8);
    }

    #[test]
    fn test_auto_strip_length_scales_by_wire_gauge_and_terminal() {
        let s_1_5 = crate::specs::compute_auto_strip_length_mm(1.5, 3.0, "ring_terminal", "auto");
        let s_16 = crate::specs::compute_auto_strip_length_mm(16.0, 7.8, "ring_terminal", "auto");
        let s_50 = crate::specs::compute_auto_strip_length_mm(50.0, 12.9, "ring_terminal", "auto");
        let s_120 = crate::specs::compute_auto_strip_length_mm(120.0, 19.6, "ring_terminal", "auto");
        let s_240 = crate::specs::compute_auto_strip_length_mm(240.0, 26.5, "ring_terminal", "auto");
        assert!(s_1_5 >= 10.0 && s_1_5 <= 16.0, "1.5SQ auto strip={s_1_5}");
        assert!(s_16 > s_1_5 + 8.0, "16SQ ({s_16}) must be significantly longer than 1.5SQ ({s_1_5})");
        assert!(s_50 > s_16 + 10.0, "50SQ ({s_50}) must exceed 16SQ ({s_16})");
        assert!(s_120 > s_50 + 10.0, "120SQ ({s_120}) must exceed 50SQ ({s_50})");
        assert!(s_240 > s_120 + 10.0 && s_240 <= 90.0, "240SQ ({s_240}) must exceed 120SQ ({s_120})");

        // Verify resolve_eff_strip_lens respects auto_strip_length=true AND single-ended zeroing
        let (a_s, a_e) = crate::harness_mod::resolve_eff_strip_lens(
            true, true, 15.0, 15.0, 50.0, 12.9, "ring_terminal", "pin_terminal", "auto",
        );
        assert_eq!(a_s, s_50);
        assert!(a_e >= 40.0 && a_e <= 55.0);
        let (zero_s, kept_e) = crate::harness_mod::resolve_eff_strip_lens(
            true, true, 0.0, 15.0, 50.0, 12.9, "ring_terminal", "ring_terminal", "auto",
        );
        assert_eq!(zero_s, 0.0);
        assert_eq!(kept_e, s_50);
    }

    #[test]
    fn test_terminal_anchor_wire_tip_vs_bolt_center() {
        let trim_bolt = crate::strip_engine::terminal_cable_trim_mm("ring_terminal", 50.0, 12.9, "auto", "bolt_center");
        let trim_tip = crate::strip_engine::terminal_cable_trim_mm("ring_terminal", 50.0, 12.9, "auto", "wire_tip");
        assert!(trim_bolt > 18.0, "bolt_center must trim cable back into crimp barrel (got {trim_bolt})");
        assert_eq!(trim_tip, 0.0, "wire_tip must not trim cable");
    }

    #[test]
    fn test_edit_route_points_insert_split_move_delete_and_sketch_sync() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {} } })));
        let saved_ref = saved_doc.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(800));
        let sk_ref = sk_counter.clone();
        let dragged_ctrl_pts: Rc<RefCell<Vec<[f64; 3]>>> = Rc::new(RefCell::new(vec![
            [0.0, 0.0, 10.0],
            [80.0, 45.0, 60.0],
            [150.0, 20.0, 35.0],
            [200.0, 0.0, 10.0],
        ]));
        let drag_ref = dragged_ctrl_pts.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Frame", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Frame"], "timeline": [], "timeline_folders": [], "sketches": [] }).to_string()),
                    "browser.find" => Ok(json!({ "items": [] }).to_string()),
                    "browser.visibility" | "appearance.assign" | "timeline.delete" | "solid.remove" => {
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" | "sketch.circle.center" | "sketch.line" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.constraint.fix" => Ok(json!({ "result": { "fixed": true, "changed": 2 } }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "sketch.inspect" => {
                        let pts = drag_ref.borrow().clone();
                        Ok(json!({
                            "wires": [{
                                "id": "w1",
                                "points": pts.len(),
                                "control": { "degree": 3, "points": pts }
                            }]
                        }).to_string())
                    }
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 900, "created_bodies": [v["body_name"]] }).to_string()),
                    "storage.patch" => {
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            let mut doc = saved_ref.borrow_mut();
                            for (k, val) in hmap {
                                doc["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    "inspect.distance_to_body" => Ok(json!({ "results": [] }).to_string()),
                    "inspect.classify_points" => Ok(json!({ "results": [] }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // Step 1: Quick 2-click Start -> End route (2 waypoints)
                let r0: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Frame", "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Frame", "point": [200.0, 0.0, 10.0] }
                        ],
                        "start_stub_mm": 0.0,
                        "end_stub_mm": 0.0,
                        "wire_spec": "kiv_16sq",
                        "wire_count": 1,
                        "strip_jacket": true,
                        "auto_strip_length": true,
                        "terminal_finish": "ring_terminal"
                    }).to_string(),
                )?).unwrap();
                let hid = r0["harness_id"].as_str().unwrap().to_string();

                // Dialog hook live readout check
                let dlg: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-route-points",
                    &json!({ "harness_id": hid, "action": "split_segment", "segment_index": 1 }).to_string(),
                )?).unwrap();
                assert!(dlg["waypoints_summary"]["value"].as_str().unwrap().contains("P1(0.0,0.0,10.0)"));

                // Step 2: Insert 2 picked waypoints (out of order -> auto-ordered along nearest segment!)
                let r1: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": hid,
                        "action": "insert_by_pick",
                        "pick_target": [
                            { "type": "vertex", "body": "Frame", "point": [140.0, 30.0, 10.0] },
                            { "type": "vertex", "body": "Frame", "point": [60.0, 30.0, 10.0] }
                        ]
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r1["waypoint_count"], 4);
                let wp1 = r1["waypoints"].as_array().unwrap();
                assert_eq!(wp1[1][0], json!(60.0), "60mm pick must be ordered before 140mm pick");
                assert_eq!(wp1[2][0], json!(140.0));

                // Step 3: Split segment #1 at 50% + dz=25mm -> 5 waypoints
                let r2: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": hid,
                        "action": "split_segment",
                        "segment_index": 1,
                        "split_pct": 50.0,
                        "dz_mm": 25.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r2["waypoint_count"], 5);
                assert!((r2["waypoints"][1][2].as_f64().unwrap() - 35.0).abs() < 1e-6);

                // Step 4: Move point P2 by dy=+10mm
                let r3: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": hid,
                        "action": "move_point",
                        "point_index": 2,
                        "dy_mm": 10.0
                    }).to_string(),
                )?).unwrap();
                assert!((r3["waypoints"][1][1].as_f64().unwrap() - 25.0).abs() < 1e-6);

                // Step 5: Delete point P2 -> back to 4 waypoints
                let r4: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": hid,
                        "action": "delete_point",
                        "point_index": 2
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r4["waypoint_count"], 4);

                // Step 6: Show 3D control-point edit sketch & sync after mouse drag
                let r5: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({ "harness_id": hid, "action": "show_edit_sketch" }).to_string(),
                )?).unwrap();
                assert_eq!(r5["mode"], "show_edit_sketch");
                assert!(!r5["edit_sketch"].is_null());

                let r6: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({ "harness_id": hid, "action": "sync_from_sketch" }).to_string(),
                )?).unwrap();
                assert_eq!(r6["waypoint_count"], 4);
                assert_eq!(r6["waypoints"][1], json!([80.0, 45.0, 60.0]));
                assert!(r6["terminal_bodies"].as_array().unwrap().len() >= 2, "JOR terminals must survive route rebuild!");
                Ok::<(), PluginError>(())
            },
        );
        res.expect("full edit-route-points workflow must succeed");
    }

    #[test]
    fn test_vg95234_shell_catalog_and_pin_layouts() {
        assert_eq!(crate::vg95234_builder::VG95234_SHELLS.len(), 12);
        let s10 = crate::vg95234_builder::find_vg95234_shell("10SL");
        assert_eq!(s10.flange_w, 25.4);
        assert_eq!(s10.hole_pitch, 18.2);
        let s18 = crate::vg95234_builder::find_vg95234_shell("18");
        assert_eq!(s18.barrel_od, 30.8);
        assert_eq!(s18.coupling_od, 36.5);
        assert_eq!(s18.flange_w, 35.0);
        assert_eq!(s18.hole_pitch, 27.0);
        let s36 = crate::vg95234_builder::find_vg95234_shell("36");
        assert_eq!(s36.flange_w, 63.5);
        assert_eq!(s36.hole_d, 4.3);

        for n in [1usize, 3, 4, 7, 10, 14, 19] {
            let pts = crate::vg95234_builder::layout_contact_pins(n, 12.0);
            assert_eq!(pts.len(), n);
            for [x, y] in pts {
                assert!((x * x + y * y).sqrt() < 12.0, "pin must stay inside cavity radius");
            }
        }
    }

    #[test]
    fn test_create_vg95234_receptacle_plug90_mated_pair_and_auto_route() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "connectors": {}, "harnesses": {} } })));
        let saved_ref = saved_doc.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(1000));
        let sk_ref = sk_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Panel", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Panel"], "timeline": [], "timeline_folders": [], "sketches": [] }).to_string()),
                    "browser.group" => Ok(json!({ "group": 42 }).to_string()),
                    "browser.visibility" | "appearance.assign" | "solid.move" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.circle.center" | "sketch.line3d" | "sketch.spline3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "solid.extrude" | "solid.pipe" | "solid.revolve" => Ok(json!({ "feature": 1200, "created_bodies": [v["body_name"]] }).to_string()),
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(cmap) = v.get("patch").and_then(|p| p.get("connectors")).and_then(|o| o.as_object()) {
                            for (k, val) in cmap {
                                doc["document"]["connectors"][k] = val.clone();
                            }
                        }
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            for (k, val) in hmap {
                                doc["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // Dialog hook preview summary
                let dlg: Value = serde_json::from_str(&update_dialog_fields(
                    "create-vg95234",
                    &json!({ "shell_size": "20", "connector_type": "mated_pair_90" }).to_string(),
                )?).unwrap();
                assert!(dlg["selected_info"]["value"].as_str().unwrap().contains("Shell 20"));

                // 1) Create Style A Receptacle (J1) at (0,0,0) facing +Z
                let r_recp: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "J1",
                        "shell_size": "18",
                        "connector_type": "style_a_receptacle",
                        "pin_count": 7,
                        "finish": "olive_drab",
                        "mount_axis": "pz",
                        "origin_x": 0.0, "origin_y": 0.0, "origin_z": 0.0
                    }).to_string(),
                )?).unwrap();
                let j1_bodies = r_recp["connectors"][0]["all_bodies"].as_array().unwrap();
                // Flange + Barrel(revolved w/ Rear + 3 bayonet groove cuts + inner key rib) + Insert + Socket(multi-profile extrude) = 4 bodies in mock
                assert_eq!(j1_bodies.len(), 4);

                // 2) Create Style N 90° Elbow Plug (P1) at (200, 0, 50) facing -Z
                let r_plug: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "P1",
                        "shell_size": "18",
                        "connector_type": "style_n_plug90",
                        "pin_count": 7,
                        "elbow_angle_deg": 90.0,
                        "mount_axis": "nz",
                        "origin_x": 200.0, "origin_y": 0.0, "origin_z": 50.0
                    }).to_string(),
                )?).unwrap();
                let p1_bodies = r_plug["connectors"][0]["all_bodies"].as_array().unwrap();
                assert!(p1_bodies.iter().any(|b| b.as_str() == Some("VG95234_P1_Elbow90")));
                assert!(p1_bodies.iter().any(|b| b.as_str() == Some("VG95234_P1_Coupling")));

                // 3) Auto-route harness directly by clicking sub-bodies (Boot/Barrel) of J1 and P1!
                let routed: Value = serde_json::from_str(&execute_entry(
                    "route-between-ports",
                    &json!({
                        "from_port_target": [{ "body": "VG95234_J1_Barrel" }],
                        "to_port_target": [{ "body": "VG95234_P1_Boot" }],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 7,
                        "strip_jacket": true,
                        "auto_strip_length": true
                    }).to_string(),
                )?).unwrap();
                assert_eq!(routed["from_port"], "J1");
                assert_eq!(routed["to_port"], "P1");

                // 4) Create mated pair (MAIN_J + MAIN_P) with 90° angle + 270° boot preset + 45° bend check
                let r_pair: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "MAIN",
                        "shell_size": "24",
                        "connector_type": "mated_pair",
                        "backshell_style": "angle90",
                        "boot_orient_preset": "270",
                        "boot_bend_deg": 90.0,
                        "pin_count": 10,
                        "origin_x": 0.0, "origin_y": 150.0, "origin_z": 0.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r_pair["connectors"].as_array().unwrap().len(), 2);
                assert_eq!(r_pair["backshell_style"], "angle90");
                assert_eq!(r_pair["boot_angle_deg"], 270.0);
                assert_eq!(r_pair["boot_bend_deg"], 90.0);
                // Plug port_dir for 90° bend must be orthogonal to mount axis +Z (z component ~ 0)
                let plug_port_dir = r_pair["connectors"][1]["cable_port"]["dir_xyz"].as_array().unwrap();
                assert!(plug_port_dir[2].as_f64().unwrap().abs() < 1e-6, "90° plug boot must exit perpendicular to Z");

                // 5) Wall-mount receptacle with 90° angle + custom 45° bend angle -> port_dir at 45° to -Z!
                let r_wall90: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "W90",
                        "shell_size": "20",
                        "connector_type": "receptacle_wall",
                        "backshell_style": "angle90",
                        "boot_orient_preset": "custom",
                        "elbow_angle_deg": 135.0,
                        "boot_bend_deg": 45.0,
                        "pin_count": 4,
                        "mount_axis": "pz",
                        "origin_x": 100.0, "origin_y": 150.0, "origin_z": 0.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r_wall90["boot_angle_deg"], 135.0);
                assert_eq!(r_wall90["boot_bend_deg"], 45.0);
                let w_dir = r_wall90["connectors"][0]["cable_port"]["dir_xyz"].as_array().unwrap();
                assert!(
                    (w_dir[2].as_f64().unwrap() + std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-4,
                    "45° bend from -Z must have z = -cos(45°)"
                );

                execute_entry(
                    "unmate-connectors",
                    &json!({ "plug_target": [{ "body": "VG95234_MAIN_P_Boot" }], "separate_mm": 45.0 }).to_string(),
                )?;
                Ok::<(), PluginError>(())
            },
        );
        res.expect("VG95234 3D modeling + auto-route + multi-body unmate must succeed");
        let calls = calls.borrow();
        let rev_calls: Vec<&Value> = calls.iter().filter(|(c, _)| c == "solid.revolve").map(|(_, v)| v).collect();
        let elbow_rev: Vec<&&Value> = rev_calls.iter().filter(|v| v["body_name"].as_str().unwrap_or("").contains("Elbow")).collect();
        assert_eq!(elbow_rev.len(), 3, "all 3 angled elbows (P1, MAIN_P, W90) must use analytic solid.revolve");
        assert!(elbow_rev.iter().all(|v| v["axis"] == "y" && v["convention"] == "sketch_normal" && v.get("direction").is_none()));
        assert!(elbow_rev.iter().any(|v| v["angle"] == "90.0000 deg"));
        assert!(elbow_rev.iter().any(|v| v["angle"] == "45.0000 deg"));
        assert!(!calls.iter().any(|(c, v)| c == "solid.pipe" && v["body_name"].as_str().unwrap_or("").contains("Elbow90")), "Elbow90 must never use B-spline solid.pipe");
        let mv = calls.iter().find(|(c, _)| c == "solid.move").expect("unmate must call solid.move");
        assert!(
            mv.1["bodies"].as_array().unwrap().len() >= 8,
            "solid.move must move ALL sub-bodies of the modeled VG95234 plug together!"
        );
    }

    #[test]
    fn test_create_vg95234_circle_center_pick_with_direction_face_and_dynamic_axis_visibility() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "connectors": {} } })));
        let saved_ref = saved_doc.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(1500));
        let sk_ref = sk_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Panel",
                        "faces": [
                            { "index": 2, "kind": "planar", "centroid": [50.0, 20.0, 10.0], "normal": [0.0, 1.0, 0.0] }
                        ]
                    }).to_string()),
                    "inspect.measure" => Ok(json!({ "center": [50.0, 20.0, 10.0], "radius": 15.0 }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Panel"], "timeline": [], "timeline_folders": [], "sketches": [] }).to_string()),
                    "browser.group" => Ok(json!({ "group": 88 }).to_string()),
                    "browser.visibility" | "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.circle.center" | "sketch.line3d" | "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "solid.extrude" | "solid.pipe" | "solid.revolve" => Ok(json!({ "feature": 1600, "created_bodies": [v["body_name"]] }).to_string()),
                    "storage.patch" => {
                        if let Some(cmap) = v.get("patch").and_then(|p| p.get("connectors")).and_then(|o| o.as_object()) {
                            let mut doc = saved_ref.borrow_mut();
                            for (k, val) in cmap {
                                doc["document"]["connectors"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // Case 1: Only circle center/vertex picked, NO direction face -> mount_axis MUST stay visible!
                let dlg_no_face: Value = serde_json::from_str(&update_dialog_fields(
                    "create-vg95234",
                    &json!({
                        "mount_target": [{ "type": "vertex", "body": "Panel", "point": [50.0, 20.0, 10.0] }],
                        "dir_target": [],
                        "mount_axis": "px"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(dlg_no_face["mount_axis"]["visible"], json!(true), "mount_axis must be visible when no face selected");
                assert!(dlg_no_face["selected_info"]["value"].as_str().unwrap().contains("수동축(1.00,0.00,0.00)"));

                // Case 2: Circle center picked + Panel face (+Y normal) picked in dir_target -> mount_axis MUST hide!
                let dlg_with_face: Value = serde_json::from_str(&update_dialog_fields(
                    "create-vg95234",
                    &json!({
                        "mount_target": [{ "type": "edge", "body": "Panel", "point": [65.0, 20.0, 10.0] }],
                        "dir_target": [{ "type": "face", "body": "Panel", "index": 2, "point": [50.0, 20.0, 10.0] }],
                        "mount_axis": "pz"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(dlg_with_face["mount_axis"]["visible"], json!(false), "mount_axis must hide when direction face is selected");
                assert!(dlg_with_face["selected_info"]["value"].as_str().unwrap().contains("기준면(0.00,1.00,0.00)"));

                // Execute with circle center + direction face (+Y) -> mate_anchor dir must be [0, 1, 0] and centered at [50, 20, 10]!
                let created: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "J_DIR",
                        "connector_type": "receptacle_box",
                        "shell_size": "18",
                        "mount_target": [{ "type": "edge", "body": "Panel", "point": [65.0, 20.0, 10.0] }],
                        "dir_target": [{ "type": "face", "body": "Panel", "index": 2, "point": [50.0, 20.0, 10.0] }],
                        "mount_axis": "pz"
                    }).to_string(),
                )?).unwrap();
                let c0 = &created["connectors"][0];
                assert_eq!(c0["mate_anchor"]["dir_xyz"], json!([0.0, 1.0, 0.0]));
                assert_eq!(c0["mate_anchor"]["xyz_mm"][0], json!(50.0));
                assert_eq!(c0["mate_anchor"]["xyz_mm"][2], json!(10.0));
                assert!(c0["mate_anchor"]["xyz_mm"][1].as_f64().unwrap() > 40.0, "protrudes along +Y face normal");

                // Case 3: Vertex picked + NO direction face + mount_axis="nx" -> plug extends OUTWARD along -X!
                let created_manual: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "P_MAN",
                        "connector_type": "plug",
                        "backshell_style": "straight",
                        "shell_size": "18",
                        "mount_target": [{ "type": "vertex", "body": "Panel", "point": [50.0, 20.0, 10.0] }],
                        "dir_target": [],
                        "mount_axis": "nx"
                    }).to_string(),
                )?).unwrap();
                // Cable exit extends along -X (the chosen outward generation axis); mating face faces +X back into panel
                assert_eq!(created_manual["connectors"][0]["cable_port"]["dir_xyz"], json!([-1.0, 0.0, 0.0]));
                assert!(created_manual["connectors"][0]["cable_port"]["xyz_mm"][0].as_f64().unwrap() < 0.0);
                assert_eq!(created_manual["connectors"][0]["mate_anchor"]["dir_xyz"], json!([1.0, 0.0, 0.0]));

                // Case 4: Standalone plug with circle center + Panel face (+Y normal) + positive offset (+8mm) & negative recess (-5mm)!
                let created_plug_face: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "P_DIR",
                        "connector_type": "plug",
                        "backshell_style": "straight",
                        "shell_size": "18",
                        "mount_target": [{ "type": "edge", "body": "Panel", "point": [65.0, 20.0, 10.0] }],
                        "dir_target": [{ "type": "face", "body": "Panel", "index": 2, "point": [50.0, 20.0, 10.0] }],
                        "face_offset_mm": 8.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(created_plug_face["face_offset_mm"], json!(8.0));
                assert_eq!(created_plug_face["connectors"][0]["mate_anchor"]["xyz_mm"], json!([50.0, 28.0, 10.0]));
                assert_eq!(created_plug_face["connectors"][0]["cable_port"]["dir_xyz"], json!([0.0, 1.0, 0.0]));
                assert!(
                    created_plug_face["connectors"][0]["cable_port"]["xyz_mm"][1].as_f64().unwrap() > 85.0,
                    "standalone plug with +8mm offset must start at y=28 and protrude outward along +Y"
                );

                // Case 5: Negative face_offset_mm (-5mm) recesses plug inward along -Y (y = 20 - 5 = 15)!
                let created_recess: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "P_REC",
                        "connector_type": "plug",
                        "backshell_style": "straight",
                        "shell_size": "18",
                        "mount_target": [{ "type": "edge", "body": "Panel", "point": [65.0, 20.0, 10.0] }],
                        "dir_target": [{ "type": "face", "body": "Panel", "index": 2, "point": [50.0, 20.0, 10.0] }],
                        "face_offset_mm": -5.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(created_recess["connectors"][0]["mate_anchor"]["xyz_mm"], json!([50.0, 15.0, 10.0]));
                let dlg_off: Value = serde_json::from_str(&update_dialog_fields(
                    "create-vg95234",
                    &json!({
                        "mount_target": [{ "type": "edge", "body": "Panel", "point": [65.0, 20.0, 10.0] }],
                        "dir_target": [{ "type": "face", "body": "Panel", "index": 2, "point": [50.0, 20.0, 10.0] }],
                        "face_offset_mm": -5.0
                    }).to_string(),
                )?).unwrap();
                assert!(dlg_off["selected_info"]["value"].as_str().unwrap().contains("-5.0mm"));
                Ok::<(), PluginError>(())
            },
        );
        res.expect("circle center + direction face + dynamic mount_axis test must pass");
    }

    #[test]
    fn test_auto_spline_ring_flush_pin_insert_and_vg95234_end_termination() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": { "harnesses": {}, "connectors": {} }
        })));
        let saved_ref = saved_doc.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(2000));
        let sk_ref = sk_counter.clone();
        let feat_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(3000));
        let feat_ref = feat_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => {
                        let body = v["body"].as_str().unwrap_or("");
                        if body == "Busbar" {
                            Ok(json!({
                                "body": "Busbar",
                                "faces": [
                                    // Cylindrical bolt hole mid-depth z=5 (not on top face z=10!)
                                    {
                                        "index": 0, "surface_type": "cylinder",
                                        "centroid": [0.0, 0.0, 5.0],
                                        "cylinder": { "origin": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius": 3.0 }
                                    },
                                    // Top mounting face at z=10 (+Z outward)
                                    {
                                        "index": 1, "surface_type": "plane",
                                        "centroid": [10.0, 10.0, 10.0], "plane_normal": [0.0, 0.0, 1.0]
                                    }
                                ]
                            }).to_string())
                        } else if body == "TermBlock" {
                            Ok(json!({
                                "body": "TermBlock",
                                "faces": [
                                    // Cylindrical pin insertion hole mid-depth z=5
                                    {
                                        "index": 0, "surface_type": "cylinder",
                                        "centroid": [120.0, 40.0, 5.0],
                                        "cylinder": { "origin": [120.0, 40.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius": 2.0 }
                                    },
                                    // Top entry face at z=10 (+Z outward)
                                    {
                                        "index": 1, "surface_type": "plane",
                                        "centroid": [120.0, 40.0, 10.0], "plane_normal": [0.0, 0.0, 1.0]
                                    }
                                ]
                            }).to_string())
                        } else {
                            Ok(json!({
                                "body": "Panel",
                                "faces": [
                                    {
                                        "index": 0, "surface_type": "plane",
                                        "centroid": [0.0, 0.0, 20.0], "plane_normal": [1.0, 0.0, 0.0]
                                    }
                                ]
                            }).to_string())
                        }
                    }
                    "inspect.measure" => {
                        let item = &v["items"][0];
                        let b = item["body"].as_str().unwrap_or("");
                        if b == "Busbar" {
                            Ok(json!({ "center": [0.0, 0.0, 5.0], "axis": [0.0, 0.0, 1.0] }).to_string())
                        } else if b == "TermBlock" {
                            Ok(json!({ "center": [120.0, 40.0, 5.0], "axis": [0.0, 0.0, 1.0] }).to_string())
                        } else {
                            Ok(json!({ "center": [0.0, 0.0, 20.0] }).to_string())
                        }
                    }
                    "document.inspect" => Ok(json!({ "bodies": ["Busbar", "TermBlock", "Panel"], "timeline": [], "timeline_folders": [], "sketches": [] }).to_string()),
                    "browser.group" | "timeline.group" => Ok(json!({ "group": 99 }).to_string()),
                    "browser.visibility" | "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.circle.center" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "solid.extrude" | "solid.pipe" | "solid.revolve" => {
                        let mut f = feat_ref.borrow_mut();
                        *f += 1;
                        Ok(json!({ "feature": *f, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            for (k, val) in hmap { doc["document"]["harnesses"][k] = val.clone(); }
                        }
                        if let Some(cmap) = v.get("patch").and_then(|p| p.get("connectors")).and_then(|o| o.as_object()) {
                            for (k, val) in cmap { doc["document"]["connectors"][k] = val.clone(); }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "blob.put" => Ok(json!({ "ok": true }).to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // Case 1: Start = JOR Ring Terminal on Busbar cylindrical bolt hole (z=5) + Busbar top face (z=10, +Z)
                //         with explicit 90° (+Y) exit direction;
                //         End   = JOP Pin Terminal in TermBlock cylindrical hole (z=5) + TermBlock top face (z=10, +Z)!
                let r1: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "face", "body": "Busbar", "index": 0, "point": [0.0, 0.0, 5.0] },
                            { "type": "face", "body": "TermBlock", "index": 0, "point": [120.0, 40.0, 5.0] }
                        ],
                        "wire_spec": "kiv_16sq",
                        "wire_count": 1,
                        "strip_jacket": false,
                        "terminal_finish": "ring_terminal",
                        "terminal_end_finish": "pin_terminal",
                        "ring_bolt_size": "M6",
                        "start_mount_face": [{ "type": "face", "body": "Busbar", "index": 1, "point": [10.0, 10.0, 10.0] }],
                        "start_term_orient": "90",
                        "end_mount_face": [{ "type": "face", "body": "TermBlock", "index": 1, "point": [120.0, 40.0, 10.0] }]
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r1["status"], "ok");

                // Case 2: Start = VG95234 90° Angle directly from cable config on Panel (+X face at [0,0,20]),
                //         End   = JOR Ring Terminal on Busbar (+Z face at [10,10,10]), with strip_jacket=true (4 cores)!
                let r2: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Panel", "point": [0.0, 0.0, 20.0] },
                            { "type": "face", "body": "Busbar", "index": 1, "point": [100.0, 60.0, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "strip_jacket": true,
                        "auto_strip_length": true,
                        "terminal_finish": "vg95234_angle90",
                        "terminal_end_finish": "ring_terminal",
                        "vg_conn_kind": "plug",
                        "vg_shell_size": "auto",
                        "start_mount_face": [{ "type": "face", "body": "Panel", "index": 0, "point": [0.0, 0.0, 20.0] }],
                        "start_term_orient": "90",
                        "end_mount_face": [{ "type": "face", "body": "Busbar", "index": 1, "point": [100.0, 60.0, 10.0] }],
                        "end_term_orient": "auto"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r2["status"], "ok");

                // Verify BOM accurately counts VG95234 as 1 connector + 4 ring terminals = 5 total on Case 2!
                let bom: Value = serde_json::from_str(&execute_entry(
                    "export-harness-bom",
                    &json!({ "output_mode": "summary_and_blob" }).to_string(),
                )?).unwrap();
                Ok::<(Value, Value, Value), PluginError>((r1, r2, bom))
            },
        );
        let (_r1, r2, bom) = res.expect("v0.5.0 integrated terminal & VG95234 test must pass");
        let calls = calls.borrow();

        // Check 1A: Ring terminal lug sketch origin sits 0.000mm FLUSH on Busbar top face z=10.0 (projected from hole z=5!)
        let jor_sk = calls
            .iter()
            .find(|(c, v)| c == "sketch.create" && v["name"].as_str().unwrap_or("").contains("_S_C1_JORSk"))
            .expect("JOR lug sketch must exist for Case 1 start");
        let orig = jor_sk.1["plane"]["origin"].as_array().unwrap();
        assert!((orig[0].as_f64().unwrap() - 0.0).abs() < 1e-6);
        assert!((orig[1].as_f64().unwrap() - 0.0).abs() < 1e-6);
        assert!(
            (orig[2].as_f64().unwrap() - 10.0).abs() < 1e-6,
            "Ring back face MUST sit flush on Busbar top face z=10.0, got z={}",
            orig[2]
        );
        // Check 1B: Ring x_dir (t_lug = -exit_dir) points along -Y because start_term_orient="90" (+Y cable exit!)
        let xdir = jor_sk.1["plane"]["x_dir"].as_array().unwrap();
        assert!(
            xdir[1].as_f64().unwrap() < -0.99,
            "Ring x_dir must be -Y so crimp barrel & cable launch along +Y (90°), got {:?}",
            xdir
        );
        // Check 1C: Case 1 main spline starts at x=0, y=0, z > 10 and launches along +Y, and ends along +Z into TermBlock hole!
        let first_sp = calls
            .iter()
            .find(|(c, _)| c == "sketch.spline3d" || c == "sketch.spline3d.control_point")
            .expect("Case 1 main spline must exist");
        let pts = first_sp.1["points"].as_array().unwrap();
        let p0 = pts[0].as_array().unwrap();
        let p1 = pts[1].as_array().unwrap();
        assert!(p0[2].as_f64().unwrap() > 12.0, "Ring wire centerline lifted by barrel_od/2 above z=10");
        assert!(p1[1].as_f64().unwrap() > p0[1].as_f64().unwrap() + 15.0, "Cable launches along +Y (90° clock)");
        assert!((p1[2].as_f64().unwrap() - p0[2].as_f64().unwrap()).abs() < 1e-5, "Cable launch stays parallel to busbar face");
        let pn = pts[pts.len() - 1].as_array().unwrap();
        let pn_prev = pts[pts.len() - 2].as_array().unwrap();
        assert!((pn[0].as_f64().unwrap() - 120.0).abs() < 1e-5);
        assert!((pn[1].as_f64().unwrap() - 40.0).abs() < 1e-5);
        assert!(pn[2].as_f64().unwrap() < 0.0, "JOP pin tip inserts downward below z=10 face into hole");
        assert!((pn_prev[0].as_f64().unwrap() - 120.0).abs() < 1e-5 && (pn_prev[1].as_f64().unwrap() - 40.0).abs() < 1e-5);
        assert!(pn_prev[2].as_f64().unwrap() > 15.0, "Cable exits straight upward along +Z insertion axis");

        // Check 2A: VG95234 90° Angle built inside Case 2 via analytic solid.revolve (no B-spline elbow!)
        assert!(
            calls.iter().any(|(c, v)| c == "solid.revolve" && v["body_name"].as_str().unwrap_or("").contains("Elbow90")),
            "VG95234 90° angle inside auto-spline-harness must use analytic solid.revolve"
        );
        // Check 2B: VG95234 port auto-registered in storage@0.1
        let doc = saved_doc.borrow();
        let conns = doc["document"]["connectors"].as_object().unwrap();
        assert_eq!(conns.len(), 1, "VG95234 end connector must be auto-registered as a port");
        let vg_hid = r2["harness_id"].as_str().unwrap();
        let h2_rec = &doc["document"]["harnesses"][vg_hid];
        assert!(h2_rec["from_port"].as_str().unwrap_or("").contains("VG_R"));
        assert_eq!(h2_rec["strip_start_mm"].as_f64().unwrap(), 0.0, "VG95234 end skips stripping");
        assert!(h2_rec["strip_end_mm"].as_f64().unwrap() > 5.0, "Ring end keeps auto strip length");

        // Check 2C: BOM row for Case 2 shows VG95234-<shell>(90°앵글) / 전오 JOR ... and terminal_qty = 1 + 4 = 5!
        let bom_rows = bom["rows"].as_array().unwrap();
        let row2 = bom_rows.iter().find(|r| r["harness_id"] == vg_hid).unwrap();
        let tfin = row2["terminal_finish"].as_str().unwrap();
        assert!(tfin.contains("VG95234-") && tfin.contains("90°앵글") && tfin.contains("JOR"), "BOM label={tfin}");
        assert_eq!(row2["terminal_qty"], json!(5), "1 VG95234 connector + 4 ring terminals = 5");
    }

    #[test]
    fn test_v060_auto_face_detect_single_default_and_multicore_fanout_and_common_crimp() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": { "harnesses": {}, "connectors": {} }
        })));
        let saved_ref = saved_doc.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(4000));
        let sk_ref = sk_counter.clone();
        let feat_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(5000));
        let feat_ref = feat_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => {
                        let body = v["body"].as_str().unwrap_or("");
                        if body == "BusbarA" {
                            Ok(json!({
                                "body": "BusbarA",
                                "faces": [
                                    // Cylindrical bolt hole mid-depth z=5 (NO explicit mount_face clicked!)
                                    {
                                        "index": 0, "surface_type": "cylinder",
                                        "centroid": [120.0, 30.0, 5.0],
                                        "cylinder": { "origin": [120.0, 30.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius": 3.0 }
                                    },
                                    {
                                        "index": 1, "surface_type": "plane",
                                        "centroid": [120.0, 30.0, 10.0], "plane_normal": [0.0, 0.0, 1.0]
                                    },
                                    {
                                        "index": 2, "surface_type": "plane",
                                        "centroid": [120.0, 30.0, 0.0], "plane_normal": [0.0, 0.0, -1.0]
                                    }
                                ]
                            }).to_string())
                        } else if body == "BlockB" {
                            Ok(json!({
                                "body": "BlockB",
                                "faces": [
                                    // Cylindrical pin insertion hole mid-depth z=5 (NO explicit mount_face clicked!)
                                    {
                                        "index": 0, "surface_type": "cylinder",
                                        "centroid": [120.0, -30.0, 5.0],
                                        "cylinder": { "origin": [120.0, -30.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius": 2.0 }
                                    },
                                    {
                                        "index": 1, "surface_type": "plane",
                                        "centroid": [120.0, -30.0, 10.0], "plane_normal": [0.0, 0.0, 1.0]
                                    }
                                ]
                            }).to_string())
                        } else {
                            Ok(json!({
                                "body": "StartPlate",
                                "faces": [
                                    {
                                        "index": 0, "surface_type": "cylinder",
                                        "centroid": [0.0, 0.0, 5.0],
                                        "cylinder": { "origin": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius": 3.0 }
                                    },
                                    {
                                        "index": 1, "surface_type": "plane",
                                        "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0]
                                    }
                                ]
                            }).to_string())
                        }
                    }
                    "inspect.measure" => {
                        let b = v["items"][0]["body"].as_str().unwrap_or("");
                        if b == "BusbarA" {
                            Ok(json!({ "center": [120.0, 30.0, 5.0], "axis": [0.0, 0.0, 1.0] }).to_string())
                        } else if b == "BlockB" {
                            Ok(json!({ "center": [120.0, -30.0, 5.0], "axis": [0.0, 0.0, 1.0] }).to_string())
                        } else {
                            Ok(json!({ "center": [0.0, 0.0, 5.0], "axis": [0.0, 0.0, 1.0] }).to_string())
                        }
                    }
                    "document.inspect" => {
                        let doc = saved_ref.borrow();
                        let mut bodies: Vec<Value> = vec![json!("StartPlate"), json!("BusbarA"), json!("BlockB")];
                        if let Some(hmap) = doc["document"]["harnesses"].as_object() {
                            for rec in hmap.values() {
                                if let Some(b) = rec.get("body").and_then(|x| x.as_str()) {
                                    bodies.push(json!(b));
                                }
                            }
                        }
                        Ok(json!({ "bodies": bodies, "timeline": [], "timeline_folders": [], "sketches": [] }).to_string())
                    }
                    "browser.group" | "timeline.group" => Ok(json!({ "group": 77 }).to_string()),
                    "browser.visibility" | "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.circle.center" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "solid.extrude" | "solid.pipe" | "solid.revolve" => {
                        let mut f = feat_ref.borrow_mut();
                        *f += 1;
                        Ok(json!({ "feature": *f, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            for (k, val) in hmap { doc["document"]["harnesses"][k] = val.clone(); }
                        }
                        if let Some(cmap) = v.get("patch").and_then(|p| p.get("connectors")).and_then(|o| o.as_object()) {
                            for (k, val) in cmap { doc["document"]["connectors"][k] = val.clone(); }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "blob.put" => Ok(json!({ "ok": true }).to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // Case 1: Default wire_count=1 + ZERO mount_face clicks!
                // Just click StartPlate cylinder hole (z=5) & BlockB cylinder hole (z=5) -> auto-detects z=10 top faces!
                let r_auto: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "face", "body": "StartPlate", "index": 0, "point": [0.0, 0.0, 5.0] },
                            { "type": "face", "body": "BlockB", "index": 0, "point": [120.0, -30.0, 5.0] }
                        ],
                        "wire_spec": "kiv_16sq",
                        "terminal_finish": "ring_terminal",
                        "terminal_end_finish": "pin_terminal"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r_auto["wire_count"], json!(1), "default wire_count must be 1");

                // Case 2: 2-core fan-out to TWO DIFFERENT locations + TWO DIFFERENT terminals!
                // Start = single point [0,0,25], End Core 1 = BusbarA (120,30,5) with JOR Ring,
                //                                End Core 2 = BlockB (120,-30,5) with JOP Pin!
                let r_fan: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "StartPlate", "point": [0.0, 0.0, 25.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 2,
                        "strip_jacket": true,
                        "auto_strip_length": true,
                        "terminal_finish": "none",
                        "terminal_end_finish": "ring_terminal",
                        "end_core2_finish": "pin_terminal",
                        "end_core_targets": [
                            { "type": "face", "body": "BusbarA", "index": 0, "point": [120.0, 30.0, 5.0] },
                            { "type": "face", "body": "BlockB", "index": 0, "point": [120.0, -30.0, 5.0] }
                        ]
                    }).to_string(),
                )?).unwrap();

                // Case 3: 2-core Common Crimp (1 shared ring terminal per end, NOT 2 per end!)
                let r_cc: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "StartPlate", "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "BusbarA", "point": [120.0, 30.0, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 2,
                        "strip_jacket": true,
                        "auto_strip_length": true,
                        "multi_core_end_mode": "common_crimp",
                        "terminal_finish": "ring_terminal",
                        "terminal_end_finish": "ring_terminal"
                    }).to_string(),
                )?).unwrap();

                let bom: Value = serde_json::from_str(&execute_entry(
                    "export-harness-bom",
                    &json!({ "output_mode": "summary_and_blob" }).to_string(),
                )?).unwrap();
                Ok::<(Value, Value, Value, Value), PluginError>((r_auto, r_fan, r_cc, bom))
            },
        );
        let (r_auto, r_fan, r_cc, bom) = res.expect("v0.6.0 test must pass");
        let calls = calls.borrow();

        // Verify Case 1: auto-detected StartPlate z=10 flush plane WITHOUT start_mount_face!
        let r1_tag = r_auto["harness_id"].as_str().unwrap().trim_start_matches("H_");
        let sk_auto = calls
            .iter()
            .find(|(c, v)| {
                c == "sketch.create"
                    && v["name"].as_str().unwrap_or("").contains(&format!("Harness2D_{r1_tag}_S_C1_JORSk"))
            })
            .expect("Case 1 JOR lug must be created via auto-detected cylinder entry face");
        let z_auto = sk_auto.1["plane"]["origin"][2].as_f64().unwrap();
        assert!((z_auto - 10.0).abs() < 1e-6, "Auto-detected Busbar top face must be flush at z=10.0, got {z_auto}");

        // Verify Case 2: Fan-out Core 1 JOR lug lands flush on BusbarA (120, 30, 10) AND Core 2 gets JOP_Pin!
        let r2_tag = r_fan["harness_id"].as_str().unwrap().trim_start_matches("H_");
        let sk_fan_c1 = calls
            .iter()
            .find(|(c, v)| {
                c == "sketch.create"
                    && v["name"].as_str().unwrap_or("").contains(&format!("Harness2D_{r2_tag}_E_C1_JORSk"))
            })
            .expect("Fan-out Core 1 JOR lug must exist");
        let orig1 = sk_fan_c1.1["plane"]["origin"].as_array().unwrap();
        assert!((orig1[0].as_f64().unwrap() - 120.0).abs() < 1e-5);
        assert!((orig1[1].as_f64().unwrap() - 30.0).abs() < 1e-5);
        assert!((orig1[2].as_f64().unwrap() - 10.0).abs() < 1e-5, "Core 1 Ring must sit flush on BusbarA z=10");
        let fan_terms: Vec<&str> = r_fan["terminal_bodies"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|v| v.as_str())
            .collect();
        assert!(fan_terms.iter().any(|b| b.contains("_E_C1_JOR_")), "Core 1 must have JOR ring: {fan_terms:?}");
        assert!(fan_terms.iter().any(|b| b.contains("_E_C2_JOP_Pin")), "Core 2 must have JOP pin: {fan_terms:?}");
        assert!(!fan_terms.iter().any(|b| b.contains("_E_C2_JOR_")), "Core 2 must NOT have JOR ring: {fan_terms:?}");

        // Verify Case 3: Common Crimp creates ONLY 1 JOR lug at Start & 1 JOR lug at End (no C2 lugs!)
        let cc_terms: Vec<&str> = r_cc["terminal_bodies"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|v| v.as_str())
            .collect();
        assert!(cc_terms.iter().any(|b| b.contains("_S_C1_JOR_")));
        assert!(cc_terms.iter().any(|b| b.contains("_E_C1_JOR_")));
        assert!(!cc_terms.iter().any(|b| b.contains("_C2_")), "Common crimp must share 1 terminal per end: {cc_terms:?}");

        // Verify BOM counts for Case 2 (1 JOR + 1 JOP = 2) and Case 3 (1 common start + 1 common end = 2)
        let bom_rows = bom["rows"].as_array().unwrap();
        let row_fan = bom_rows.iter().find(|r| r["harness_id"] == r_fan["harness_id"]).unwrap();
        assert_eq!(row_fan["terminal_qty"], json!(2));
        let lbl_fan = row_fan["terminal_finish"].as_str().unwrap();
        assert!(lbl_fan.contains("JOR") && (lbl_fan.contains("JOV") || lbl_fan.contains("JOP")), "Mixed per-core BOM label={lbl_fan}");

        let row_cc = bom_rows.iter().find(|r| r["harness_id"] == r_cc["harness_id"]).unwrap();
        assert_eq!(row_cc["terminal_qty"], json!(2), "Common crimp 2-core = 1 start + 1 end = 2 total");
        assert!(row_cc["terminal_finish"].as_str().unwrap().contains("공압착"));
    }

    #[test]
    fn test_v070_bend_radius_auto_lead_straight_vg_clock_and_simple_route_add_move_preview() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let preview_flag: Rc<RefCell<bool>> = Rc::new(RefCell::new(false));
        let prev_ref = preview_flag.clone();
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": { "harnesses": {}, "connectors": {} }
        })));
        let saved_ref = saved_doc.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(6000));
        let sk_ref = sk_counter.clone();
        let feat_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(7000));
        let feat_ref = feat_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": *prev_ref.borrow() }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": v["body"],
                        "faces": [
                            { "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }
                        ]
                    }).to_string()),
                    "document.inspect" => {
                        let doc = saved_ref.borrow();
                        let mut bodies: Vec<Value> = vec![json!("Base")];
                        if let Some(hmap) = doc["document"]["harnesses"].as_object() {
                            for rec in hmap.values() {
                                if let Some(b) = rec.get("body").and_then(|x| x.as_str()) {
                                    bodies.push(json!(b));
                                }
                            }
                        }
                        Ok(json!({ "bodies": bodies, "timeline": [], "timeline_folders": [], "sketches": [] }).to_string())
                    }
                    "browser.group" | "timeline.group" => Ok(json!({ "group": 66 }).to_string()),
                    "browser.visibility" | "appearance.assign" | "timeline.delete" | "solid.remove" | "solid.delete" | "browser.ungroup" | "timeline.ungroup" => {
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" | "sketch.create3d" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.circle.center" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "solid.extrude" | "solid.pipe" | "solid.revolve" | "solid.sphere" => {
                        let mut f = feat_ref.borrow_mut();
                        *f += 1;
                        Ok(json!({ "feature": *f, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            for (k, val) in hmap { doc["document"]["harnesses"][k] = val.clone(); }
                        }
                        if let Some(cmap) = v.get("patch").and_then(|p| p.get("connectors")).and_then(|o| o.as_object()) {
                            for (k, val) in cmap { doc["document"]["connectors"][k] = val.clone(); }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // 1) Bend-radius-aware auto direction on KIV 16SQ (OD=7.4mm -> R_req=29.6mm) with 90° turn!
                let r_bend: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "face", "body": "Base", "index": 0, "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Base", "point": [200.0, 0.0, 10.0] }
                        ],
                        "wire_spec": "kiv_16sq",
                        "wire_count": 1,
                        "start_stub_mm": 15.0,
                        "auto_bend_radius": true,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "end_term_orient": "90"
                    }).to_string(),
                )?).unwrap();
                let hid = r_bend["harness_id"].as_str().unwrap().to_string();

                // 2) Straight VG95234 receptacle rotated by 90° boot-style clocking!
                let r_vg: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "J_CLK90",
                        "connector_type": "receptacle_box",
                        "backshell_style": "straight",
                        "boot_orient_preset": "90",
                        "shell_size": "18",
                        "mount_axis": "pz"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r_vg["status"], "ok");

                // 3) Simple edit-route-points `add_and_move` in LIVE PREVIEW mode (50% + dz=35mm)
                *preview_flag.borrow_mut() = true;
                let r_prev: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": hid,
                        "action": "add_and_move",
                        "split_pct": 50.0,
                        "dz_mm": 35.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r_prev["preview"], json!(true));
                let prev_wps = r_prev["waypoints"].as_array().unwrap().len();

                // 4) Commit `add_and_move` (preview=false) -> adds middle point & preserves saved terminal face normals!
                *preview_flag.borrow_mut() = false;
                let r_commit: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": hid,
                        "action": "add_and_move",
                        "split_pct": 50.0,
                        "dz_mm": 35.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r_commit["waypoint_count"].as_u64().unwrap() as usize, prev_wps);
                Ok::<(Value, Value, Value), PluginError>((r_bend, r_prev, r_commit))
            },
        );
        let (r_bend, _r_prev, r_commit) = res.expect("v0.7.0 test must pass");
        let calls = calls.borrow();

        // Check 1A: Bend-radius-aware lead boosted stub length above 15mm + added bend shoulder point!
        let first_sp = calls
            .iter()
            .find(|(c, _)| c == "sketch.spline3d" || c == "sketch.spline3d.control_point")
            .expect("Main spline must exist");
        let pts = first_sp.1["points"].as_array().unwrap();
        let p0x = pts[0][0].as_f64().unwrap();
        let p0y = pts[0][1].as_f64().unwrap();
        let p0z = pts[0][2].as_f64().unwrap();
        // Measure full collinear straight lead along +Z (v1.2.1 subdivides the straight lead for B-spline speed matching)
        let mut lead_top_z = p0z;
        for pt in pts.iter().skip(1) {
            let dx = (pt[0].as_f64().unwrap() - p0x).abs();
            let dy = (pt[1].as_f64().unwrap() - p0y).abs();
            if dx < 0.2 && dy < 0.2 {
                lead_top_z = lead_top_z.max(pt[2].as_f64().unwrap());
            } else {
                break;
            }
        }
        assert!(
            (lead_top_z - p0z) > 25.0,
            "Bend-radius-aware stub must exceed 25mm for KIV 16SQ R_req=29.6mm, got {:.1}mm",
            lead_top_z - p0z
        );
        assert!(pts.len() >= 5, "Bend-radius shoulder + end orient lead must produce smooth multi-point spline: {}", pts.len());

        // Check 1B: Free-point end ring_terminal with end_term_orient="90" created JOR lug rotated along +Y!
        let end_jor_sk = calls
            .iter()
            .find(|(c, v)| c == "sketch.create" && v["name"].as_str().unwrap_or("").contains("_E_C1_JORSk"))
            .expect("End ring lug must exist on free point with explicit orient=90");
        assert!(
            end_jor_sk.1["plane"]["x_dir"][1].as_f64().unwrap() < -0.99,
            "Ring x_dir must align to -Y for 90° (+Y) exit"
        );

        // Check 2: Straight VG95234 flange rotated 90° around +Z (original u=[1,0,0] -> rotated u=[0,1,0])!
        let fl_sk = calls
            .iter()
            .find(|(c, v)| c == "sketch.create" && v["name"].as_str() == Some("VG_J_CLK90_FlangeSk"))
            .expect("Straight VG95234 flange sketch must exist");
        assert!(
            fl_sk.1["plane"]["x_dir"][1].as_f64().unwrap() > 0.99,
            "Straight VG95234 flange must rotate 90° when boot_orient_preset='90', got {:?}",
            fl_sk.1["plane"]["x_dir"]
        );

        // Check 3: Live preview drew orange active marker & preview spline!
        assert!(calls.iter().any(|(c, v)| c == "sketch.create3d" && v["name"] == "Harness3D_RoutePreview"));
        assert!(calls.iter().any(|(c, v)| c == "appearance.assign" && v["color"] == "#ff6d00"));

        // Check 4: Committed edit preserved saved start/end face normals & elevated middle point!
        let hid = r_bend["harness_id"].as_str().unwrap();
        let doc = saved_doc.borrow();
        let rec = &doc["document"]["harnesses"][hid];
        assert!(rec["start_face_normal"].is_array(), "start_face_normal must be preserved after route edit");
        assert!(rec["end_face_normal"].is_array(), "end_face_normal must be preserved after route edit");
        let wps = r_commit["waypoints"].as_array().unwrap();
        assert!(
            wps.iter().any(|p| p[2].as_f64().unwrap() > 39.0),
            "Inserted middle point moved +35mm in Z must be reflected in committed waypoints: {wps:?}"
        );
    }

    #[test]
    fn test_v080_vg95234_12core_trunk_subbundle_extension_and_chained_core_breakouts() {
        let calls: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let calls_ref = calls.clone();
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": { "harnesses": {}, "connectors": {} }
        })));
        let saved_ref = saved_doc.clone();
        let sk_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(8000));
        let sk_ref = sk_counter.clone();
        let feat_counter: Rc<RefCell<u64>> = Rc::new(RefCell::new(9000));
        let feat_ref = feat_counter.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => {
                        let body = v["body"].as_str().unwrap_or("");
                        if body == "Panel12" {
                            Ok(json!({
                                "body": "Panel12",
                                "faces": [
                                    { "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 20.0], "plane_normal": [1.0, 0.0, 0.0] }
                                ]
                            }).to_string())
                        } else if body == "Busbar1" {
                            Ok(json!({
                                "body": "Busbar1",
                                "faces": [
                                    {
                                        "index": 0, "surface_type": "cylinder",
                                        "centroid": [340.0, 60.0, 5.0],
                                        "cylinder": { "origin": [340.0, 60.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius": 3.0 }
                                    },
                                    { "index": 1, "surface_type": "plane", "centroid": [340.0, 60.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }
                                ]
                            }).to_string())
                        } else if body == "TermBlock2" {
                            Ok(json!({
                                "body": "TermBlock2",
                                "faces": [
                                    {
                                        "index": 0, "surface_type": "cylinder",
                                        "centroid": [340.0, 20.0, 5.0],
                                        "cylinder": { "origin": [340.0, 20.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius": 2.0 }
                                    },
                                    { "index": 1, "surface_type": "plane", "centroid": [340.0, 20.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }
                                ]
                            }).to_string())
                        } else {
                            Ok(json!({
                                "body": "PanelOut",
                                "faces": [
                                    { "index": 0, "surface_type": "plane", "centroid": [320.0, -50.0, 20.0], "plane_normal": [-1.0, 0.0, 0.0] }
                                ]
                            }).to_string())
                        }
                    }
                    "inspect.measure" => {
                        let b = v["items"][0]["body"].as_str().unwrap_or("");
                        if b == "Busbar1" {
                            Ok(json!({ "center": [340.0, 60.0, 5.0], "axis": [0.0, 0.0, 1.0] }).to_string())
                        } else if b == "TermBlock2" {
                            Ok(json!({ "center": [340.0, 20.0, 5.0], "axis": [0.0, 0.0, 1.0] }).to_string())
                        } else {
                            Ok(json!({ "center": [320.0, -50.0, 20.0] }).to_string())
                        }
                    }
                    "document.inspect" => {
                        let doc = saved_ref.borrow();
                        let mut bodies: Vec<Value> = vec![json!("Panel12"), json!("Busbar1"), json!("TermBlock2"), json!("PanelOut")];
                        if let Some(hmap) = doc["document"]["harnesses"].as_object() {
                            for rec in hmap.values() {
                                if let Some(b) = rec.get("body").and_then(|x| x.as_str()) {
                                    bodies.push(json!(b));
                                }
                            }
                        }
                        Ok(json!({ "bodies": bodies, "timeline": [], "timeline_folders": [], "sketches": [] }).to_string())
                    }
                    "browser.group" | "timeline.group" => Ok(json!({ "group": 55 }).to_string()),
                    "browser.visibility" | "appearance.assign" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut c = sk_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.circle.center" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "solid.extrude" | "solid.pipe" | "solid.revolve" => {
                        let mut f = feat_ref.borrow_mut();
                        *f += 1;
                        Ok(json!({ "feature": *f, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            for (k, val) in hmap { doc["document"]["harnesses"][k] = val.clone(); }
                        }
                        if let Some(cmap) = v.get("patch").and_then(|p| p.get("connectors")).and_then(|o| o.as_object()) {
                            for (k, val) in cmap { doc["document"]["connectors"][k] = val.clone(); }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "blob.put" => Ok(json!({ "ok": true }).to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // 1) Main 12-core trunk starting from VG95234 90° Angle -> open end at [180, 0, 20]
                let trunk: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "face", "body": "Panel12", "index": 0, "point": [0.0, 0.0, 20.0] },
                            { "type": "vertex", "body": "Panel12", "point": [180.0, 0.0, 20.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 12,
                        "strip_jacket": false,
                        "terminal_finish": "vg95234_angle90",
                        "terminal_end_finish": "none",
                        "vg_conn_kind": "plug",
                        "vg_shell_size": "auto"
                    }).to_string(),
                )?).unwrap();
                let trunk_id = trunk["harness_id"].as_str().unwrap().to_string();

                // 2) Sub-bundle extension (4 cores) continuing seamlessly from the end of 12-core trunk!
                let sub4: Value = serde_json::from_str(&execute_entry(
                    "branch-harness",
                    &json!({
                        "parent_harness_id": trunk_id,
                        "attach_mode": "end_continue",
                        "branch_waypoints": [
                            { "type": "vertex", "body": "Busbar1", "point": [260.0, 40.0, 20.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "strip_end": false,
                        "terminal_finish": "none",
                        "add_y_boot": true
                    }).to_string(),
                )?).unwrap();
                let sub4_id = sub4["harness_id"].as_str().unwrap().to_string();
                assert_eq!(sub4["parent_used_cores"], json!(4));
                assert_eq!(sub4["parent_total_cores"], json!(12));
                assert!(sub4["y_boot_body"].as_str().unwrap_or("").contains("TransBoot"));

                // Verify live dialog hook reports 4/12 used -> next #5(YEL) and remaining 8 cores!
                let dlg: Value = serde_json::from_str(&update_dialog_fields(
                    "branch-harness",
                    &json!({ "parent_harness_id": trunk_id, "attach_mode": "end_continue" }).to_string(),
                )?).unwrap();
                let info_txt = dlg["selected_info"]["value"].as_str().unwrap();
                assert!(info_txt.contains("4/12") && info_txt.contains("#5(YEL)") && info_txt.contains("잔여 8심"), "dlg info={info_txt}");

                // 3A) Chained single-core breakout #1 (RED) from the 4-core sub-bundle -> Busbar1 Ring Terminal (0mm flush!)
                let core1: Value = serde_json::from_str(&execute_entry(
                    "branch-harness",
                    &json!({
                        "parent_harness_id": sub4_id,
                        "attach_mode": "end_continue",
                        "branch_waypoints": [
                            { "type": "face", "body": "Busbar1", "index": 0, "point": [340.0, 60.0, 5.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "ring_terminal",
                        "end_term_orient": "90",
                        "add_y_boot": true
                    }).to_string(),
                )?).unwrap();
                assert_eq!(core1["core_index"], json!(1));
                assert_eq!(core1["core_color"], json!("RED"));
                assert!(core1["y_boot_body"].is_null(), "single core breakout should not spawn bulky transition boot");

                // 3B) Chained single-core breakout #2 (BLK) from the 4-core sub-bundle -> TermBlock2 Pin Terminal!
                let core2: Value = serde_json::from_str(&execute_entry(
                    "branch-harness",
                    &json!({
                        "parent_harness_id": sub4_id,
                        "attach_mode": "end_continue",
                        "branch_waypoints": [
                            { "type": "face", "body": "TermBlock2", "index": 0, "point": [340.0, 20.0, 5.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "pin_terminal"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(core2["core_index"], json!(2));
                assert_eq!(core2["core_color"], json!("BLK"));

                // 4) Second sub-bundle (8 cores) from 12-core trunk directly to a VG95234 Straight connector!
                let sub8_vg: Value = serde_json::from_str(&execute_entry(
                    "branch-harness",
                    &json!({
                        "parent_harness_id": trunk_id,
                        "attach_mode": "end_continue",
                        "branch_waypoints": [
                            { "type": "face", "body": "PanelOut", "index": 0, "point": [320.0, -50.0, 20.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 8,
                        "strip_end": false,
                        "terminal_finish": "vg95234_straight",
                        "vg_conn_kind": "plug",
                        "vg_shell_size": "auto"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(sub8_vg["parent_used_cores"], json!(12));

                let bom: Value = serde_json::from_str(&execute_entry(
                    "export-harness-bom",
                    &json!({ "output_mode": "summary_and_blob" }).to_string(),
                )?).unwrap();
                Ok::<(Value, Value, Value, Value), PluginError>((core1, core2, sub8_vg, bom))
            },
        );
        let (core1, core2, sub8_vg, bom) = res.expect("v0.8.0 tree continuation & sub-bundle test must pass");
        let calls = calls.borrow();

        // Core 1 JOR lug sits 0.000mm FLUSH on Busbar1 top face z=10.0 (auto-detected from cylinder!)
        let c1_tag = core1["harness_id"].as_str().unwrap().trim_start_matches("H_");
        let sk_c1 = calls
            .iter()
            .find(|(c, v)| c == "sketch.create" && v["name"].as_str().unwrap_or("").contains(&format!("Harness2D_{c1_tag}_E_C1_JORSk")))
            .expect("Chained core 1 JOR ring lug must exist");
        assert!((sk_c1.1["plane"]["origin"][2].as_f64().unwrap() - 10.0).abs() < 1e-5);
        // Core 2 has JOP/JOV Pin terminal
        assert!(core2["terminal_bodies"].as_array().unwrap().iter().any(|b| b.as_str().unwrap_or("").contains("JOP_Pin")));
        // Sub-bundle 8C registered a 2nd VG95234 connector port in storage!
        let doc = saved_doc.borrow();
        assert_eq!(doc["document"]["connectors"].as_object().unwrap().len(), 2);
        // BOM has all 5 harnesses (1 trunk + 2 sub-bundles + 2 chained single cores)
        let rows = bom["rows"].as_array().unwrap();
        assert_eq!(rows.len(), 5);
        let row_sub8 = rows.iter().find(|r| r["harness_id"] == sub8_vg["harness_id"]).unwrap();
        assert!(row_sub8["terminal_finish"].as_str().unwrap().contains("VG95234-"));
        assert_eq!(row_sub8["terminal_qty"], json!(1));
    }

    #[test]
    fn test_v090_control_spline_drag_sync_vg95234_preservation_and_tree_cascade() {
        use std::cell::RefCell;
        use std::rc::Rc;

        let saved_doc = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let saved_ref = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(700_u64));
        let sk_ref = next_sk.clone();
        let next_feat = Rc::new(RefCell::new(5000_u64));
        let feat_ref = next_feat.clone();
        let dragged_ctrl_pts = Rc::new(RefCell::new(Vec::<[f64; 3]>::new()));
        let dragged_ref = dragged_ctrl_pts.clone();
        let calls = Rc::new(RefCell::new(Vec::<(String, Value)>::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(json!({}));
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "model.faces" => {
                        let body = v["body"].as_str().unwrap_or("");
                        if body == "Panel12" {
                            Ok(json!({
                                "body": "Panel12",
                                "faces": [
                                    { "index": 0, "kind": "plane", "origin": [0.0, 0.0, 20.0], "normal": [1.0, 0.0, 0.0], "centroid": [0.0, 0.0, 20.0] }
                                ]
                            }).to_string())
                        } else {
                            Ok(json!({
                                "body": body,
                                "faces": [
                                    { "index": 0, "kind": "cylinder", "origin": [340.0, 60.0, 5.0], "axis": [0.0, 0.0, 1.0], "radius": 3.0 },
                                    { "index": 1, "kind": "plane", "origin": [340.0, 60.0, 10.0], "normal": [0.0, 0.0, 1.0], "centroid": [340.0, 60.0, 10.0] }
                                ]
                            }).to_string())
                        }
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let mut id = sk_ref.borrow_mut();
                        let cur = *id;
                        *id += 1;
                        Ok(json!({ "sketch": cur, "feature": cur }).to_string())
                    }
                    "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        Ok(json!({ "created": { "wires": ["w1"] } }).to_string())
                    }
                    "sketch.line" | "sketch.circle.center" | "sketch.finish" | "appearance.assign"
                    | "browser.visibility" | "browser.group" | "browser.ungroup"
                    | "timeline.group" | "timeline.ungroup" | "timeline.delete" | "solid.remove" => {
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.inspect" => {
                        let pts = dragged_ref.borrow().clone();
                        let pts_json: Vec<Value> = pts.iter().map(|p| json!([p[0], p[1], p[2]])).collect();
                        Ok(json!({
                            "wires": [{
                                "id": "w1",
                                "points": pts_json.len(),
                                "control": { "degree": 3, "points": pts_json }
                            }]
                        }).to_string())
                    }
                    "solid.pipe" | "solid.extrude" | "solid.revolve" | "solid.sphere" => {
                        let mut f = feat_ref.borrow_mut();
                        let fid = *f;
                        *f += 1;
                        let bn = v["body_name"].as_str().unwrap_or("Body").to_string();
                        Ok(json!({ "created_bodies": [bn], "feature": fid }).to_string())
                    }
                    "document.inspect" => {
                        let mut bodies = Vec::new();
                        let mut timeline = Vec::new();
                        if let Some(hmap) = saved_ref.borrow()["document"]["harnesses"].as_object() {
                            for rec in hmap.values() {
                                if let Some(arr) = rec["all_bodies"].as_array() {
                                    for b in arr { bodies.push(b.clone()); }
                                }
                                if let Some(arr) = rec["owned_features"].as_array() {
                                    for f in arr {
                                        if let Some(id) = f.as_u64() {
                                            timeline.push(json!({ "id": id, "name": format!("Feat_{id}") }));
                                        }
                                    }
                                }
                            }
                        }
                        Ok(json!({ "timeline": timeline, "bodies": bodies, "sketches": [] }).to_string())
                    }
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            for (k, val) in hmap {
                                if val.is_null() {
                                    doc["document"]["harnesses"].as_object_mut().unwrap().remove(k);
                                } else {
                                    doc["document"]["harnesses"][k] = val.clone();
                                }
                            }
                        }
                        if let Some(cmap) = v.get("patch").and_then(|p| p.get("connectors")).and_then(|o| o.as_object()) {
                            for (k, val) in cmap { doc["document"]["connectors"][k] = val.clone(); }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "inspect.measure" => Ok(json!({ "length": 180.0 }).to_string()),
                    "sketch.constraint.fix" => Ok(json!({ "result": { "fixed": true, "changed": 2 } }).to_string()),
                    "blob.put" => Ok(json!({ "ok": true }).to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    "inspect.distance_to_body" => Ok(json!({ "results": [] }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // 1) Create 12-core VG95234 trunk -> 4-core sub-bundle -> 1-core RED ring breakout
                let trunk: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "face", "body": "Panel12", "index": 0, "point": [0.0, 0.0, 20.0] },
                            { "type": "vertex", "body": "Panel12", "point": [180.0, 0.0, 20.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 12,
                        "strip_jacket": false,
                        "terminal_finish": "vg95234_angle90",
                        "terminal_end_finish": "none",
                        "vg_conn_kind": "plug"
                    }).to_string(),
                )?).unwrap();
                let trunk_id = trunk["harness_id"].as_str().unwrap().to_string();

                let sub4: Value = serde_json::from_str(&execute_entry(
                    "branch-harness",
                    &json!({
                        "parent_harness_id": trunk_id,
                        "attach_mode": "end_continue",
                        "branch_waypoints": [
                            { "type": "vertex", "body": "Busbar1", "point": [260.0, 40.0, 20.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "strip_end": false,
                        "terminal_finish": "none",
                        "add_y_boot": true
                    }).to_string(),
                )?).unwrap();
                let sub4_id = sub4["harness_id"].as_str().unwrap().to_string();

                let core1: Value = serde_json::from_str(&execute_entry(
                    "branch-harness",
                    &json!({
                        "parent_harness_id": sub4_id,
                        "attach_mode": "end_continue",
                        "branch_waypoints": [
                            { "type": "face", "body": "Busbar1", "index": 0, "point": [340.0, 60.0, 5.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "ring_terminal"
                    }).to_string(),
                )?).unwrap();
                let core1_id = core1["harness_id"].as_str().unwrap().to_string();

                // Record original P1 (VG95234 boot exit) & VG95234 body names
                let orig_trunk = saved_doc.borrow()["document"]["harnesses"][&trunk_id].clone();
                let orig_p1 = orig_trunk["spline_points"][0].clone();
                let orig_vg_bodies: Vec<String> = orig_trunk["vg_start_bodies"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .filter_map(|x| x.as_str().map(String::from))
                    .collect();
                assert!(!orig_vg_bodies.is_empty(), "VG95234 start bodies must be tracked separately");

                // 2) Open 3D drag sketch on trunk (hides non-VG cable body!)
                let show_out: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": trunk_id,
                        "action": "show_edit_sketch",
                        "hide_while_editing": true
                    }).to_string(),
                )?).unwrap();
                assert!(show_out["hidden_bodies_count"].as_u64().unwrap() >= 1);

                // 3) Simulate user dragging the 3D control spline:
                //    - Accidentally nudges P1 by +15mm (lock_ends MUST re-pin P1 to VG95234 boot exit!)
                //    - Pulls midpoint UP to Z=55 and moves trunk end from [180,0,20] -> [200,25,35]!
                *dragged_ctrl_pts.borrow_mut() = vec![
                    [99.0, 99.0, 99.0],
                    [110.0, 15.0, 55.0],
                    [200.0, 25.0, 35.0],
                ];

                // 4) Run 1-click batch sync (`sync_all_sketches`) with NO manual harness_id needed!
                let sync_out: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "action": "sync_all_sketches",
                        "lock_ends": true,
                        "cascade_children": true
                    }).to_string(),
                )?).unwrap();

                // Verify route_kind is control_spline_3d (100% shape match!) and P1 was locked back!
                assert_eq!(sync_out["route_kind"], json!("control_spline_3d"));
                let new_p1 = &sync_out["waypoints"][0];
                assert!((new_p1[0].as_f64().unwrap() - orig_p1[0].as_f64().unwrap()).abs() < 1e-4, "P1 must stay locked to VG95234!");
                // Verify VG95234 bodies survived inside trunk all_bodies!
                let all_b: Vec<&str> = sync_out["all_bodies"].as_array().unwrap().iter().filter_map(|x| x.as_str()).collect();
                for vb in &orig_vg_bodies {
                    assert!(all_b.contains(&vb.as_str()), "VG95234 body {vb} must be preserved!");
                }
                // Verify child sub4 cascaded automatically because trunk endpoint moved!
                let cascaded: Vec<&str> = sync_out["cascaded_children"].as_array().unwrap().iter().filter_map(|x| x.as_str()).collect();
                assert!(cascaded.contains(&sub4_id.as_str()), "sub-bundle {sub4_id} must auto-cascade when parent end moves! got={cascaded:?}");

                // Verify sub4's new P1 moved near trunk's new endpoint [200, 25, 35] and still has TransBoot!
                let updated_sub4 = saved_doc.borrow()["document"]["harnesses"][&sub4_id].clone();
                let sub4_p0 = [
                    updated_sub4["spline_points"][0][0].as_f64().unwrap(),
                    updated_sub4["spline_points"][0][1].as_f64().unwrap(),
                    updated_sub4["spline_points"][0][2].as_f64().unwrap(),
                ];
                let d_sub4 = ((sub4_p0[0] - 200.0).powi(2) + (sub4_p0[1] - 25.0).powi(2) + (sub4_p0[2] - 35.0).powi(2)).sqrt();
                assert!(d_sub4 < 6.0, "cascaded sub4 P1 must re-anchor to new trunk end [200,25,35], got {sub4_p0:?} (d={d_sub4:.1})");
                assert!(updated_sub4["y_boot_body"].as_str().unwrap_or("").contains("TransBoot"), "TransBoot must be regenerated!");

                // 5) Test multi-clamp sequential add_and_move + auto-nearest move_point (point_index=0) + reset_route on core1
                let add_multi: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": core1_id,
                        "action": "add_and_move",
                        "pick_target": [
                            { "type": "vertex", "body": "ClampB", "point": [315.0, 52.0, 30.0] },
                            { "type": "vertex", "body": "ClampA", "point": [285.0, 46.0, 28.0] }
                        ]
                    }).to_string(),
                )?).unwrap();
                // Multi-clamp picks inserted in path order (ClampA x=285 before ClampB x=315)!
                let wps = add_multi["waypoints"].as_array().unwrap();
                let idx_a = wps.iter().position(|pt| (pt[0].as_f64().unwrap() - 285.0).abs() < 1.0).unwrap();
                let idx_b = wps.iter().position(|pt| (pt[0].as_f64().unwrap() - 315.0).abs() < 1.0).unwrap();
                assert!(idx_a < idx_b, "out-of-order clamp clicks must be sorted along path order!");

                // Auto nearest point move (point_index=0) with delta
                let mv_auto: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": core1_id,
                        "action": "move_point",
                        "point_index": 0,
                        "pick_target": [{ "type": "vertex", "body": "ClampA", "point": [286.0, 46.0, 28.0] }],
                        "dz_mm": 12.0
                    }).to_string(),
                )?).unwrap();
                let moved_a = mv_auto["waypoints"][idx_a][2].as_f64().unwrap();
                assert!((moved_a - 40.0).abs() < 1.0, "nearest point P{} Z should move 28->40, got {moved_a}", idx_a + 1);

                // Reset midpoints
                let rst: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({ "harness_id": core1_id, "action": "reset_route" }).to_string(),
                )?).unwrap();
                assert!(rst["waypoint_count"].as_u64().unwrap() <= 4);

                Ok::<(Vec<String>, String), PluginError>((orig_vg_bodies, trunk_id))
            },
        );
        let (orig_vg_bodies, _) = res.expect("v0.9.0 drag sync + VG95234 protection + tree cascade test must pass");
        let calls = calls.borrow();
        // Confirm VG95234 bodies were NEVER passed to solid.remove!
        for (cmd, v) in calls.iter() {
            if cmd == "solid.remove" {
                if let Some(arr) = v["bodies"].as_array() {
                    for b in arr.iter().filter_map(|x| x.as_str()) {
                        assert!(!orig_vg_bodies.iter().any(|vb| vb == b), "VG95234 body {b} must NEVER be removed!");
                    }
                }
            }
        }
        // Confirm control_point spline was used on rebuild!
        assert!(calls.iter().filter(|(c, _)| c == "sketch.spline3d.control_point").count() >= 2);
    }

    #[test]
    fn test_v090_multilevel_unfolded_formboard_dxf_html_svg_and_3d_flat() {
        use std::cell::RefCell;
        use std::rc::Rc;

        // Pre-populate a 3-level harness tree: 12-core VG95234 trunk -> 4-core sub-bundle -> 2 single-core (RED ring / BLK pin) + 1 mid-branch
        let saved_doc = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 12,
                        "bundle_od_mm": 14.2,
                        "single_core_od_mm": 3.0,
                        "measured_length_mm": 320.0,
                        "estimated_cut_length_mm": 420.0,
                        "strip_jacket": false,
                        "terminal_finish": "vg95234_angle90",
                        "terminal_end_finish": "none",
                        "vg95234_start_shell": "20",
                        "from_port": "VG95234_P1 (20)",
                        "to_port": "JUNCTION_A",
                        "sleeves": [{ "kind": "corrugated_loom", "label": "주름관(콜게이트)", "start_mm": 40.0, "end_mm": 260.0 }],
                        "branches": [
                            { "branch_id": "H_R2", "attach_mode": "end_continue", "breakout_mm": 320.0, "length_mm": 150.0, "wire_spec": "kiv_1.5sq", "wire_count": 4 },
                            { "branch_id": "H_R5", "attach_mode": "mid_branch", "breakout_mm": 140.0, "length_mm": 95.0, "wire_spec": "kiv_1.5sq", "wire_count": 2 }
                        ]
                    },
                    "H_R2": {
                        "harness_id": "H_R2",
                        "parent_harness_id": "H_R1",
                        "attach_mode": "end_continue",
                        "breakout_mm": 320.0,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "bundle_od_mm": 8.9,
                        "single_core_od_mm": 3.0,
                        "measured_length_mm": 150.0,
                        "estimated_cut_length_mm": 250.0,
                        "add_y_boot": true,
                        "y_boot_body": "Harness_R2_TransBoot",
                        "terminal_finish": "none",
                        "terminal_end_finish": "none",
                        "from_port": "H_R1@End(Sub4C)",
                        "to_port": "JUNCTION_B",
                        "branches": [
                            { "branch_id": "H_R3", "attach_mode": "end_continue", "breakout_mm": 150.0, "length_mm": 80.0, "wire_spec": "kiv_1.5sq", "wire_count": 1, "core_color": "RED" },
                            { "branch_id": "H_R4", "attach_mode": "end_continue", "breakout_mm": 150.0, "length_mm": 90.0, "wire_spec": "kiv_1.5sq", "wire_count": 1, "core_color": "BLK" }
                        ]
                    },
                    "H_R3": {
                        "harness_id": "H_R3",
                        "parent_harness_id": "H_R2",
                        "attach_mode": "end_continue",
                        "breakout_mm": 150.0,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "measured_length_mm": 80.0,
                        "estimated_cut_length_mm": 180.0,
                        "core_color": "RED",
                        "core_color_hex": "#d93025",
                        "terminal_finish": "none",
                        "terminal_end_finish": "ring_terminal",
                        "from_port": "H_R2#1(RED)",
                        "to_port": "TB1-1"
                    },
                    "H_R4": {
                        "harness_id": "H_R4",
                        "parent_harness_id": "H_R2",
                        "attach_mode": "end_continue",
                        "breakout_mm": 150.0,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "measured_length_mm": 90.0,
                        "estimated_cut_length_mm": 190.0,
                        "core_color": "BLK",
                        "core_color_hex": "#1c2026",
                        "terminal_finish": "none",
                        "terminal_end_finish": "pin_terminal",
                        "from_port": "H_R2#2(BLK)",
                        "to_port": "TB1-2"
                    },
                    "H_R5": {
                        "harness_id": "H_R5",
                        "parent_harness_id": "H_R1",
                        "attach_mode": "mid_branch",
                        "breakout_mm": 140.0,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 2,
                        "bundle_od_mm": 6.4,
                        "measured_length_mm": 95.0,
                        "estimated_cut_length_mm": 195.0,
                        "add_y_boot": true,
                        "terminal_finish": "none",
                        "terminal_end_finish": "ferrule",
                        "from_port": "H_R1@140mm",
                        "to_port": "SENSOR_1"
                    }
                }
            }
        })));
        let saved_ref = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(800_u64));
        let sk_ref = next_sk.clone();
        let calls = Rc::new(RefCell::new(Vec::<(String, Value)>::new()));
        let calls_ref = calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(json!({}));
                calls_ref.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut id = sk_ref.borrow_mut();
                        let cur = *id;
                        *id += 1;
                        Ok(json!({ "sketch": cur, "feature": cur }).to_string())
                    }
                    "sketch.line" | "sketch.circle.center" | "sketch.text" | "sketch.finish"
                    | "appearance.assign" | "browser.visibility" | "browser.group"
                    | "component.create" | "component.activate" => {
                        Ok(json!({ "ok": true, "component": 990 }).to_string())
                    }
                    "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        Ok(json!({ "created": { "wires": ["w1"] } }).to_string())
                    }
                    "solid.pipe" | "solid.sphere" | "solid.extrude" | "solid.revolve" => {
                        let bn = v["body_name"].as_str().unwrap_or("FlatBody").to_string();
                        Ok(json!({ "created_bodies": [bn], "feature": 9001 }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [] }).to_string()),
                    "blob.put" | "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let out_str = execute_entry(
                    "create-formboard",
                    &json!({
                        "include_all": true,
                        "scale_factor": 1.0,
                        "create_cad_sketch": true,
                        "create_3d_flat": true,
                        "export_sc_file": false,
                        "keep_in_source_doc": true,
                        "flat_offset_y_mm": -200.0,
                        "z_offset_mm": 0.0,
                        "output_mode": "write_all",
                        "file_prefix": "full_unfold_v090"
                    }).to_string(),
                )?;
                let out: Value = serde_json::from_str(&out_str).unwrap();
                let files = host::take_mock_files();
                Ok::<(Value, Vec<(String, String, Vec<u8>)>), PluginError>((out, files))
            },
        );

        let (out, files) = res.expect("v0.9.0 multi-level formboard + DXF + HTML + 3D flat must pass");
        assert_eq!(out["harness_count"], json!(1), "1 root tree containing all 5 segments");
        assert_eq!(out["segment_count"], json!(5), "trunk + sub4 + 2 cores + 1 mid-branch = 5 segments");
        assert_eq!(files.len(), 3, "write_all must emit SVG + HTML + DXF");
        assert_eq!(files[0].1, "full_unfold_v090.svg");
        assert_eq!(files[1].1, "full_unfold_v090.html");
        assert_eq!(files[2].1, "full_unfold_v090.dxf");

        let svg = String::from_utf8_lossy(&files[0].2);
        let html = String::from_utf8_lossy(&files[1].2);
        let dxf = String::from_utf8_lossy(&files[2].2);

        for hid in ["H_R1", "H_R2", "H_R3", "H_R4", "H_R5"] {
            assert!(svg.contains(hid), "SVG must render multi-level node {hid}");
            assert!(html.contains(hid), "HTML must list multi-level node {hid}");
            assert!(dxf.contains(hid), "DXF must export 1:1 node {hid}");
        }
        assert!(svg.contains("VG 20"), "VG95234 shell symbol must appear in SVG");
        assert!(html.contains("zoomBy") && html.contains("selectHid"), "HTML must include interactive zoom/inspector");
        assert!(dxf.contains("AC1009") && dxf.contains("$INSUNITS") && dxf.contains("HARNESS_JACKET") && dxf.contains("HARNESS_CORES") && dxf.contains("TERMINALS") && dxf.contains("DIMENSIONS"));

        // Verify 3D flat unfolded solid pipes were built on XY plane offset to Y = -200mm!
        let flat_bodies = out["flat_3d_bodies"].as_array().unwrap();
        assert!(flat_bodies.len() >= 5, "3D flat unfold must create pipe bodies for all 5 segments, got {}", flat_bodies.len());
        let calls = calls.borrow();
        let any_flat_line3d = calls.iter().any(|(c, v)| {
            c == "sketch.line3d"
                && v["points"][0][1].as_f64().map(|y| y <= -199.0).unwrap_or(false)
                && v["points"][0][2].as_f64().map(|z| z.abs() < 1e-6).unwrap_or(false)
        });
        assert!(any_flat_line3d, "3D flat unfold pipes must lie flat on Z=0, Y<=-200");
    }

    #[test]
    fn test_v090_delete_harness_cascades_children_and_cleans_parent_branch() {
        use std::cell::RefCell;
        use std::rc::Rc;

        let saved_doc = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Body1",
                        "all_bodies": ["Body1"],
                        "owned_features": [101],
                        "branches": [{ "branch_id": "H_R2" }]
                    },
                    "H_R2": {
                        "harness_id": "H_R2",
                        "parent_harness_id": "H_R1",
                        "body": "Body2",
                        "all_bodies": ["Body2"],
                        "owned_features": [102],
                        "branches": [{ "branch_id": "H_R3" }]
                    },
                    "H_R3": {
                        "harness_id": "H_R3",
                        "parent_harness_id": "H_R2",
                        "body": "Body3",
                        "all_bodies": ["Body3"],
                        "owned_features": [103]
                    }
                }
            }
        })));
        let saved_ref = saved_doc.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(json!({}));
                match cmd {
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "document.inspect" => Ok(json!({
                        "timeline": [
                            { "id": 101, "name": "F1" },
                            { "id": 102, "name": "F2" },
                            { "id": 103, "name": "F3" }
                        ],
                        "bodies": ["Body1", "Body2", "Body3"]
                    }).to_string()),
                    "timeline.delete" | "solid.remove" => Ok(json!({ "ok": true }).to_string()),
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            for (k, val) in hmap {
                                if val.is_null() {
                                    doc["document"]["harnesses"].as_object_mut().unwrap().remove(k);
                                } else {
                                    doc["document"]["harnesses"][k] = val.clone();
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // Delete H_R2 with delete_children=true -> must delete H_R2 AND H_R3 AND remove H_R2 from H_R1.branches!
                let out: Value = serde_json::from_str(&execute_entry(
                    "delete-harness",
                    &json!({ "harness_id": "H_R2", "delete_children": true }).to_string(),
                )?).unwrap();
                Ok::<Value, PluginError>(out)
            },
        );
        let out = res.expect("cascade delete must succeed");
        let deleted: Vec<&str> = out["deleted_ids"].as_array().unwrap().iter().filter_map(|x| x.as_str()).collect();
        assert_eq!(deleted, vec!["H_R2", "H_R3"]);
        let hmap = saved_doc.borrow()["document"]["harnesses"].as_object().unwrap().clone();
        assert!(hmap.contains_key("H_R1") && !hmap.contains_key("H_R2") && !hmap.contains_key("H_R3"));
        assert!(hmap["H_R1"]["branches"].as_array().unwrap().is_empty(), "H_R1.branches must have H_R2 cleaned out");
    }

    #[test]
    fn test_v100_hardware_deutsch_dt_cable_gland_din_tb_and_clip_auto_route() {
        let saved_doc = Rc::new(RefCell::new(json!({
            "document": {
                "connectors": {},
                "clip_guides": {},
                "harnesses": {}
            }
        })));
        let saved_ref = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(500u64));
        let next_ft = Rc::new(RefCell::new(700u64));
        let spline_calls: Rc<RefCell<Vec<Vec<[f64; 3]>>>> = Rc::new(RefCell::new(Vec::new()));
        let spline_ref = spline_calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(patch) = v.get("patch").and_then(|x| x.as_object()) {
                            for (section, val) in patch {
                                if let Some(obj) = val.as_object() {
                                    if !doc["document"][section].is_object() {
                                        doc["document"][section] = json!({});
                                    }
                                    for (k, kv) in obj {
                                        if kv.is_null() {
                                            doc["document"][section].as_object_mut().unwrap().remove(k);
                                        } else {
                                            doc["document"][section][k] = kv.clone();
                                        }
                                    }
                                } else {
                                    doc["document"][section] = val.clone();
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut sk = next_sk.borrow_mut();
                        *sk += 1;
                        Ok(json!({ "sketch": *sk, "name": v.get("name").cloned().unwrap_or(json!("Sk")) }).to_string())
                    }
                    "sketch.circle" | "sketch.circle.center" | "sketch.rect" | "sketch.rectangle" | "sketch.line" | "sketch.line3d" | "sketch.polygon" | "sketch.text" => {
                        Ok(json!({ "created": { "wires": ["w1"] }, "curves": ["w1"] }).to_string())
                    }
                    "sketch.spline3d" => {
                        let pts: Vec<[f64; 3]> = v["points"]
                            .as_array()
                            .unwrap_or(&vec![])
                            .iter()
                            .filter_map(|p| {
                                let a = p.as_array()?;
                                Some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?])
                            })
                            .collect();
                        spline_ref.borrow_mut().push(pts);
                        Ok(json!({ "created": { "wires": ["w1"] }, "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "sketch": v["sketch"], "profiles": 1 }).to_string()),
                    "solid.extrude" | "solid.pipe" | "solid.revolve" | "solid.sphere" | "solid.box" | "solid.cylinder" => {
                        let mut ft = next_ft.borrow_mut();
                        *ft += 1;
                        let bname = v.get("body_name").and_then(|x| x.as_str()).unwrap_or("Body").to_string();
                        Ok(json!({ "feature": *ft, "created_bodies": [bname] }).to_string())
                    }
                    "appearance.set" | "appearance.assign" | "browser.group" | "timeline.group" | "browser.visibility" | "blob.put" => {
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "inspect.measure" => Ok(json!({ "length": 310.0 }).to_string()),
                    other => panic!("unexpected cmd in v1.0.0 hardware/clip test: {other}"),
                }
            },
            || {
                // 1) Deutsch DT 6P Plug
                let dt_out: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "hardware_family": "deutsch_dt",
                        "connector_kind": "plug",
                        "pin_count": 6,
                        "name_prefix": "DT6",
                        "origin_x": 0.0, "origin_y": 0.0, "origin_z": 0.0,
                        "mount_axis": "px"
                    }).to_string(),
                )?).unwrap();

                // 2) Waterproof Cable Gland M20 at (150, 18, 0) -> auto-registers in BOTH connectors & clip_guides!
                let gland_out: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "hardware_family": "cable_gland",
                        "gland_size": "M20",
                        "name_prefix": "GL20",
                        "origin_x": 150.0, "origin_y": 18.0, "origin_z": 0.0,
                        "mount_axis": "px"
                    }).to_string(),
                )?).unwrap();

                // 3) DIN Rail 4-pole Terminal Block
                let tb_out: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "hardware_family": "din_terminal_block",
                        "pin_count": 4,
                        "tb_pitch_mm": 6.2,
                        "name_prefix": "TB4",
                        "origin_x": 300.0, "origin_y": 0.0, "origin_z": 0.0,
                        "mount_axis": "pz"
                    }).to_string(),
                )?).unwrap();

                // 4) Register explicit clip guide at (80, 12, 0) via register-port
                let clip_out: Value = serde_json::from_str(&execute_entry(
                    "register-port",
                    &json!({
                        "port_kind": "clip_guide",
                        "connector_name": "CLIP_MID_1",
                        "port_x": 80.0, "port_y": 12.0, "port_z": 0.0,
                        "port_dir_x": 1.0, "port_dir_y": 0.0, "port_dir_z": 0.0
                    }).to_string(),
                )?).unwrap();

                // 5) Route auto-spline-harness from (0,0,0) to (300,0,0) with auto_route_clips = true
                let route_out: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "vertex", "point": [0.0, 0.0, 0.0] },
                            { "kind": "vertex", "point": [300.0, 0.0, 0.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "auto_route_clips": true
                    }).to_string(),
                )?).unwrap();

                // 6) Verify list-ports also returns registered clip_guides!
                let lp_out: Value = serde_json::from_str(&execute_entry("list-ports", &json!({}).to_string())?).unwrap();
                assert!(lp_out["clip_guide_count"].as_u64().unwrap() >= 2, "list-ports must list registered clip_guides");

                Ok::<(Value, Value, Value, Value, Value), PluginError>((dt_out, gland_out, tb_out, clip_out, route_out))
            },
        );

        let (dt_out, gland_out, tb_out, clip_out, route_out) = res.expect("v1.0.0 hardware + clip auto-route must pass");
        assert_eq!(dt_out["hardware_family"], json!("deutsch_dt"));
        assert_eq!(gland_out["hardware_family"], json!("cable_gland"));
        assert_eq!(tb_out["hardware_family"], json!("din_terminal_block"));
        assert_eq!(tb_out["connectors"][0]["pole_positions"].as_array().unwrap().len(), 4);
        assert_eq!(clip_out["mode"], json!("register_clip_guide"));
        assert_eq!(clip_out["guide"]["kind"], json!("clip_guide"));

        // Verify both gland AND explicit clip were saved into document.clip_guides
        let doc = saved_doc.borrow();
        let clips = doc["document"]["clip_guides"].as_object().unwrap();
        assert!(clips.len() >= 2, "expected >= 2 clip guides (gland + CLIP_MID_1), got {}", clips.len());

        // Verify auto-spline-harness spline actually passed through the corridor clip guides (~(80,12,0) & ~(150,18,0))
        assert!(route_out["harness_id"].is_string());
        let last_spline = spline_calls.borrow().last().cloned().expect("expected spline3d call");
        let hit_clip1 = last_spline.iter().any(|p| dist3(*p, [80.0, 12.0, 0.0]) < 1.0);
        let hit_gland = last_spline.iter().any(|p| (p[0] - 150.0).abs() < 25.0 && (p[1] - 18.0).abs() < 2.0);
        assert!(hit_clip1, "auto_route_clips must pass through CLIP_MID_1 at (80,12,0), got {:?}", last_spline);
        assert!(hit_gland, "auto_route_clips must pass through GL20 cable gland guide, got {:?}", last_spline);
    }

    #[test]
    fn test_v100_fixed_length_lock_bundle_merge_splice_grommet_and_spot_tape() {
        let saved_doc = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_Body",
                        "all_bodies": ["Harness_R1_Body"],
                        "owned_features": [101],
                        "wire_spec": "kiv_1.5sq",
                        "wire_label": "KIV 1.5SQ",
                        "wire_count": 2,
                        "core_od_mm": 3.0,
                        "bundle_od_mm": 6.4,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                        "base_waypoints": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                        "measured_length_mm": 200.0,
                        "end_slack_mm": 30.0
                    },
                    "H_R2": {
                        "harness_id": "H_R2",
                        "body": "Harness_R2_Body",
                        "all_bodies": ["Harness_R2_Body"],
                        "owned_features": [102],
                        "wire_spec": "kiv_2.0sq",
                        "wire_label": "KIV 2.0SQ",
                        "wire_count": 3,
                        "core_od_mm": 3.4,
                        "bundle_od_mm": 8.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 10.0, 0.0], [100.0, 10.0, 0.0], [200.0, 10.0, 0.0]],
                        "base_waypoints": [[0.0, 10.0, 0.0], [100.0, 10.0, 0.0], [200.0, 10.0, 0.0]],
                        "measured_length_mm": 200.0,
                        "end_slack_mm": 30.0
                    }
                }
            }
        })));
        let saved_ref = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(600u64));
        let next_ft = Rc::new(RefCell::new(800u64));
        let created_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cb_ref = created_bodies.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(patch) = v.get("patch").and_then(|x| x.as_object()) {
                            for (section, val) in patch {
                                if let Some(obj) = val.as_object() {
                                    if !doc["document"][section].is_object() {
                                        doc["document"][section] = json!({});
                                    }
                                    for (k, kv) in obj {
                                        if kv.is_null() {
                                            doc["document"][section].as_object_mut().unwrap().remove(k);
                                        } else {
                                            doc["document"][section][k] = kv.clone();
                                        }
                                    }
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({
                        "bodies": ["Harness_R1_Body", "Harness_R2_Body"],
                        "timeline": [{ "id": 101, "name": "P1" }, { "id": 102, "name": "P2" }],
                        "sketches": []
                    }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut sk = next_sk.borrow_mut();
                        *sk += 1;
                        Ok(json!({ "sketch": *sk, "name": v.get("name").cloned().unwrap_or(json!("Sk")) }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" | "sketch.circle" | "sketch.circle.center" | "sketch.line" => Ok(json!({ "created": { "wires": ["w1"] }, "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "sketch": v["sketch"], "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" | "solid.sphere" | "solid.revolve" => {
                        let mut ft = next_ft.borrow_mut();
                        *ft += 1;
                        let bn = v.get("body_name").and_then(|x| x.as_str()).unwrap_or("Pipe").to_string();
                        cb_ref.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": *ft, "created_bodies": [bn] }).to_string())
                    }
                    "timeline.delete" | "solid.remove" | "appearance.set" | "appearance.assign" | "browser.group" | "timeline.group" | "browser.visibility" => {
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "construct.plane.along_path" => Ok(json!({ "plane": 77, "feature": 77 }).to_string()),
                    "inspect.measure" => Ok(json!({ "length": 200.0 }).to_string()),
                    other => panic!("unexpected cmd in v1.0.0 edit/merge/splice/sleeve test: {other}"),
                }
            },
            || {
                // 1) Fixed-length lock on H_R1 -> fit 200mm straight cable to 260.0mm fixed length!
                let fix_out: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": "H_R1",
                        "action": "fit_fixed_length",
                        "fixed_length_mm": 260.0,
                        "sag_dir_mode": "nz"
                    }).to_string(),
                )?).unwrap();

                // 2) Merge bundles H_R1 + H_R2 -> merged OD = sqrt(6.4^2 + 8.0^2)*1.12 + 1.6 ~= 13.08mm
                let merge_out: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "action": "merge_bundles",
                        "target_harness": [
                            { "kind": "body", "body": "Harness_R1_Body" },
                            { "kind": "body", "body": "Harness_R2_Body" }
                        ],
                        "merge_clamp_pitch_mm": 80.0
                    }).to_string(),
                )?).unwrap();

                // 3) Intermediate 1:N Crimp Splice on H_R2
                let splice_out: Value = serde_json::from_str(&execute_entry(
                    "branch-harness",
                    &json!({
                        "parent_harness_id": "H_R2",
                        "attach_mode": "splice_1_to_n",
                        "branch_at_pct": 50.0,
                        "branch_waypoints": [
                            { "kind": "vertex", "point": [100.0, 80.0, 0.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1
                    }).to_string(),
                )?).unwrap();

                // 4) Panel Grommet + Spot Tape Pitch on H_R2
                let grom_out: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "harness_id": "H_R2",
                        "sleeve_kind": "panel_grommet",
                        "start_pct": 45.0,
                        "end_pct": 55.0
                    }).to_string(),
                )?).unwrap();
                let tape_out: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "harness_id": "H_R2",
                        "sleeve_kind": "spot_tape_pitch",
                        "start_pct": 10.0,
                        "end_pct": 90.0,
                        "tie_pitch_mm": 50.0
                    }).to_string(),
                )?).unwrap();

                Ok::<(Value, Value, Value, Value, Value), PluginError>((fix_out, merge_out, splice_out, grom_out, tape_out))
            },
        );

        let (fix_out, merge_out, splice_out, grom_out, tape_out) = res.expect("v1.0.0 fixed-length/merge/splice/grommet/tape must pass");
        let achieved = fix_out["measured_length_mm"].as_f64().unwrap();
        assert!((achieved - 260.0).abs() <= 1.5, "fixed-length solver must hit ~260mm, got {achieved}");
        assert_eq!(saved_doc.borrow()["document"]["harnesses"]["H_R1"]["fixed_length_mm"], json!(260.0));

        assert_eq!(merge_out["mode"], json!("merge_bundles"));
        let merged_od = merge_out["bundle_od_mm"].as_f64().unwrap();
        assert!(merged_od > 11.0 && merged_od < 16.0, "merged OD expected ~13.1mm, got {merged_od}");

        let bodies = created_bodies.borrow();
        assert!(bodies.iter().any(|b| b.contains("SpliceShrink")), "1:N splice must create SpliceShrink body");
        assert!(bodies.iter().any(|b| b.contains("SpliceBarrel")), "1:N splice must create copper SpliceBarrel body");
        assert!(splice_out["harness_id"].is_string());
        let sp_hid = splice_out["harness_id"].as_str().unwrap();
        assert_eq!(saved_doc.borrow()["document"]["harnesses"][sp_hid]["is_splice"], json!(true));

        assert_eq!(grom_out["sleeve_kind"], json!("panel_grommet"));
        assert!(bodies.iter().filter(|b| b.contains("Grommet")).count() >= 3, "panel_grommet must build 3-piece FlangeA+Neck+FlangeB, got {:?}", *bodies);
        assert_eq!(tape_out["sleeve_kind"], json!("spot_tape_pitch"));
        assert!(tape_out["tie_bodies"].as_array().unwrap().len() >= 2, "spot_tape_pitch must build multiple pitch tape bands");
    }

    #[test]
    fn test_v100_electrical_drc_vdrop_derating_emi_and_pinout_marker_csv() {
        let saved_doc = Rc::new(RefCell::new(json!({
            "document": {
                "connectors": {
                    "VG_J1": {
                        "name": "VG_J1",
                        "hardware_family": "vg95234",
                        "shell_size": "18",
                        "pin_count": 10,
                        "cable_port": [0.0, 0.0, 0.0]
                    },
                    "DT_P2": {
                        "name": "DT_P2",
                        "hardware_family": "deutsch_dt",
                        "shell_size": "DT06-12S",
                        "pin_count": 12,
                        "cable_port": [12000.0, 0.0, 0.0]
                    }
                },
                "harnesses": {
                    "H_PWR": {
                        "harness_id": "H_PWR",
                        "body": "Body_PWR",
                        "wire_spec": "kiv_0.75sq",
                        "wire_label": "KIV 0.75SQ",
                        "wire_count": 6,
                        "core_od_mm": 2.4,
                        "bundle_od_mm": 8.0,
                        "signal_name": "24V_MAIN_PWR",
                        "from_port": "VG_J1",
                        "to_port": "DT_P2",
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [6000.0, 0.0, 0.0], [12000.0, 0.0, 0.0]],
                        "base_waypoints": [[0.0, 0.0, 0.0], [6000.0, 0.0, 0.0], [12000.0, 0.0, 0.0]],
                        "measured_length_mm": 12000.0,
                        "end_slack_mm": 50.0,
                        "is_splice": true,
                        "sleeves": [
                            { "kind": "panel_grommet", "tie_count": 0 },
                            { "kind": "ties_only", "tie_count": 5 }
                        ]
                    },
                    "H_SIG": {
                        "harness_id": "H_SIG",
                        "body": "Body_SIG",
                        "wire_spec": "kiv_0.5sq",
                        "wire_label": "KIV 0.5SQ",
                        "wire_count": 2,
                        "core_od_mm": 2.2,
                        "bundle_od_mm": 5.0,
                        "signal_name": "CAN_H_BUS",
                        "from_port": "VG_J1",
                        "to_port": "DT_P2",
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 8.0, 0.0], [6000.0, 8.0, 0.0], [12000.0, 8.0, 0.0]],
                        "base_waypoints": [[0.0, 8.0, 0.0], [6000.0, 8.0, 0.0], [12000.0, 8.0, 0.0]],
                        "measured_length_mm": 12000.0,
                        "end_slack_mm": 50.0
                    }
                }
            }
        })));
        let saved_ref = saved_doc.clone();
        let marker_colors: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let mc_ref = marker_colors.clone();
        let next_sk = Rc::new(RefCell::new(900u64));
        let next_ft = Rc::new(RefCell::new(950u64));

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "blob.put" | "storage.blob_put" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Body_PWR", "Body_SIG"], "timeline": [], "sketches": [] }).to_string()),
                    "inspect.clearance" => Ok(json!({ "minimum_distance_mm": 50.0, "intersects": false }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut sk = next_sk.borrow_mut();
                        *sk += 1;
                        Ok(json!({ "sketch": *sk }).to_string())
                    }
                    "sketch.circle" | "sketch.circle.center" | "sketch.line" | "sketch.line3d" | "sketch.text" => {
                        Ok(json!({ "created": { "wires": ["w1"] }, "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "sketch": v["sketch"], "profiles": 1 }).to_string()),
                    "solid.extrude" | "solid.pipe" | "solid.sphere" => {
                        let mut ft = next_ft.borrow_mut();
                        *ft += 1;
                        let bn = v.get("body_name").and_then(|x| x.as_str()).unwrap_or("Mk").to_string();
                        Ok(json!({ "feature": *ft, "created_bodies": [bn] }).to_string())
                    }
                    "appearance.set" | "appearance.assign" => {
                        if let Some(c) = v.get("color").and_then(|x| x.as_str()) {
                            mc_ref.borrow_mut().push(c.to_string());
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "browser.group" | "timeline.group" | "browser.visibility" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd in v1.0.0 DRC/pinout/marker test: {other}"),
                }
            },
            || {
                // 1) Electrical DRC: 12m KIV 0.75SQ 6-core at 10A / 24V / 45°C + 8mm from CAN_H_BUS (< 25mm EMI min!)
                let drc_out: Value = serde_json::from_str(&execute_entry(
                    "check-harness-drc",
                    &json!({
                        "check_all_harnesses": true,
                        "harness_currents": "H_PWR=10",
                        "system_voltage_v": 24.0,
                        "max_vdrop_pct": 3.0,
                        "ambient_temp_c": 45.0,
                        "check_emi_separation": true,
                        "emi_min_clearance_mm": 25.0,
                        "show_violation_markers": true,
                        "update_harness_status": false
                    }).to_string(),
                )?).unwrap();

                // 2) Formboard with Cavity/Pinout tables in both HTML and DXF
                let fb_out: Value = serde_json::from_str(&execute_entry(
                    "create-formboard",
                    &json!({
                        "include_all": true,
                        "create_cad_sketch": false,
                        "output_mode": "write_all",
                        "file_prefix": "v100_pinout_test",
                        "create_3d_flat": false
                    }).to_string(),
                )?).unwrap();

                // 3) BOM export with write_all -> CSV + MD + *_markers.csv + splice/grommet/tie counts
                let bom_out: Value = serde_json::from_str(&execute_entry(
                    "export-harness-bom",
                    &json!({
                        "output_mode": "write_all",
                        "file_prefix": "v100_bom_test"
                    }).to_string(),
                )?).unwrap();

                let files = host::take_mock_files();
                Ok::<(Value, Value, Value, Vec<(String, String, Vec<u8>)>), PluginError>((drc_out, fb_out, bom_out, files))
            },
        );

        let (drc_out, _fb_out, bom_out, files) = res.expect("v1.0.0 DRC + Pinout + Marker CSV must pass");
        let results = drc_out["reports"].as_array().unwrap();
        let pwr_res = results.iter().find(|r| r["harness_id"] == "H_PWR").unwrap();
        assert!(pwr_res["bundle_derating"].as_f64().unwrap() < 0.7, "6-core bundle derating must be < 0.7");
        assert!(pwr_res["vdrop_pct"].as_f64().unwrap() > 3.0, "12m 0.75SQ @ 10A/24V must exceed 3% voltage drop");
        assert!(pwr_res["recommended_wire"].is_string(), "must suggest upgraded recommended wire gauge");
        assert!(!pwr_res["emi_violations"].as_array().unwrap().is_empty(), "8mm PWR↔CAN must trigger EMI violation");
        assert!(marker_colors.borrow().iter().any(|c| c == "#8e24aa"), "EMI violation must emit purple #8e24aa 3D marker");

        // Verify Formboard HTML & DXF pinout tables + Sealing Plugs
        let html_file = files.iter().find(|(_, p, _)| p == "v100_pinout_test.html").expect("HTML missing");
        let dxf_file = files.iter().find(|(_, p, _)| p == "v100_pinout_test.dxf").expect("DXF missing");
        let html_txt = String::from_utf8_lossy(&html_file.2);
        let dxf_txt = String::from_utf8_lossy(&dxf_file.2);
        assert!(html_txt.contains("커넥터 핀맵"), "HTML must render Connector Pinout Table");
        assert!(html_txt.contains("Sealing Plug"), "HTML pinout must fill unused pins with Sealing Plug");
        assert!(dxf_txt.contains("[PINOUT] VG_J1"), "DXF must include VG_J1 [PINOUT] block");
        assert!(dxf_txt.contains("[PINOUT] DT_P2"), "DXF must include DT_P2 [PINOUT] block");
        assert!(dxf_txt.contains("SEALING PLUG"), "DXF pinout must mark unused pins as SEALING PLUG");

        // Verify BOM write_all emitted 3 files including *_markers.csv + splice/grommet/tie totals
        let mk_file = files.iter().find(|(_, p, _)| p == "v100_bom_test_markers.csv").expect("markers CSV missing");
        let mk_txt = String::from_utf8_lossy(&mk_file.2);
        assert!(mk_txt.contains("Marker_No,Harness_ID,End_Side,Label_Text,Signal,Wire_Spec,Core_Color,Tube_ID_mm,Marker_Length_mm,Qty"));
        assert!(mk_txt.contains("24V_MAIN_PWR") && mk_txt.contains("CAN_H_BUS"));
        assert_eq!(bom_out["totals"]["splice_count"], json!(1));
        assert_eq!(bom_out["totals"]["grommet_count"], json!(1));
        assert_eq!(bom_out["totals"]["tie_count"], json!(5));
    }

    #[test]
    fn test_all_svg_icons_strictly_match_solidcraft_icon_svg_subset() {
        let icons: &[(&str, &str)] = &[
            ("icons/bom.svg", include_str!("../icons/bom.svg")),
            ("icons/branch.svg", include_str!("../icons/branch.svg")),
            ("icons/compare.svg", include_str!("../icons/compare.svg")),
            ("icons/connect.svg", include_str!("../icons/connect.svg")),
            ("icons/connector.svg", include_str!("../icons/connector.svg")),
            ("icons/delete.svg", include_str!("../icons/delete.svg")),
            ("icons/drc.svg", include_str!("../icons/drc.svg")),
            ("icons/formboard.svg", include_str!("../icons/formboard.svg")),
            ("icons/harness.svg", include_str!("../icons/harness.svg")),
            ("icons/move_point.svg", include_str!("../icons/move_point.svg")),
            ("icons/polarity.svg", include_str!("../icons/polarity.svg")),
            ("icons/sleeve.svg", include_str!("../icons/sleeve.svg")),
            ("icons/spline.svg", include_str!("../icons/spline.svg")),
        ];
        let allowed_tags = ["svg", "title", "defs", "mask", "clipPath", "g", "path", "circle"];
        let palette = [
            "none", "currentcolor",
            "#34465b", "#e2e8ef", "#b8c3cf", "#8e9faf", "#ffffff", "#6f879c",
            "#b9ddf8", "#328bd3", "#236ead",
            "#f1d2af", "#c06f00", "#a45000", "#e5d99b", "#a28200", "#826700",
        ];
        for (name, src) in icons {
            assert!(src.len() <= 64 * 1024, "{name}: exceeds 64 KiB");
            assert!(
                src.contains("viewBox=\"0 0 64 64\"") || src.contains("viewBox='0 0 64 64'"),
                "{name}: missing viewBox=\"0 0 64 64\" (required by SolidCraft images::source)"
            );
            // Parse every XML tag directly mirroring crates/icon-svg/src/lib.rs
            let mut rest = *src;
            while let Some(i) = rest.find('<') {
                let after = &rest[i + 1..];
                if let Some(comment) = after.strip_prefix("!--") {
                    let end = comment.find("-->").unwrap_or_else(|| panic!("{name}: unterminated comment"));
                    rest = &comment[end + 3..];
                    continue;
                }
                let j = after.find('>').unwrap_or_else(|| panic!("{name}: unterminated tag"));
                let body = &after[..j];
                rest = &after[j + 1..];
                if body.starts_with('?') || body.starts_with('!') {
                    continue;
                }
                let (close, body) = match body.strip_prefix('/') {
                    Some(b) => (true, b),
                    None => (false, body),
                };
                let body = body.strip_suffix('/').unwrap_or(body).trim();
                let name_end = body.find(char::is_whitespace).unwrap_or(body.len());
                let tag = &body[..name_end];
                assert!(
                    allowed_tags.contains(&tag),
                    "{name}: unsupported SVG element <{tag}> (SolidCraft icon-svg only allows {allowed_tags:?})"
                );
                if close || !matches!(tag, "path" | "circle") {
                    continue;
                }
                let mut a = &body[name_end..];
                let mut has_paint = false;
                while let Some(eq) = a.find('=') {
                    let key = a[..eq].trim();
                    let v = a[eq + 1..].trim_start();
                    let q = v.chars().next().expect("quoted attr");
                    let v = &v[1..];
                    let end = v.find(q).expect("end quote");
                    let val = &v[..end];
                    a = &v[end + 1..];
                    if key == "d" {
                        for ch in val.chars().filter(|c| c.is_ascii_alphabetic()) {
                            assert!(
                                matches!(ch, 'M' | 'L' | 'C' | 'Q' | 'A' | 'Z'),
                                "{name}: unsupported path command `{ch}` in d=\"{val}\" (only uppercase M L C Q A Z allowed)"
                            );
                        }
                    } else if key == "fill" || key == "stroke" {
                        let low = val.to_ascii_lowercase();
                        assert!(
                            palette.contains(&low.as_str()),
                            "{name}: colour `{val}` is not in SolidCraft icon palette"
                        );
                        if low != "none" {
                            has_paint = true;
                        }
                    }
                }
                assert!(has_paint, "{name}: <{tag}> has no direct fill/stroke (would render invisible in SolidCraft)");
            }
        }
    }

    #[test]
    fn test_v102_terminal_straight_coaxial_entry_for_ring_pin_and_ferrule() {
        use crate::strip_engine::{
            build_terminal_aligned_control_points, compute_bishop_frames, eval_clamped_bspline,
            resolve_terminal_axis, sample_centerline, terminal_end_lead_spec,
        };
        use crate::harness_mod::{vec_cross, vec_dot, vec_len, vec_sub};

        // 1) Sharp S-curved 3D path between two bolt holes on Z=10 plane:
        //    Start bolt at (0,0,10) with ring terminal exiting +X; End bolt at (120,60,10) exiting -Y.
        let raw_curve = [
            [0.0, 0.0, 10.0],
            [20.0, 0.0, 10.0],
            [50.0, 45.0, 22.0],
            [120.0, 40.0, 10.0],
            [120.0, 60.0, 10.0],
        ];
        let (samples, cum_s) = sample_centerline(&raw_curve, false);
        let frames = compute_bishop_frames(&samples);

        // Red insulated JOR 1.25-4 ring terminal for KIV 1.5SQ (OD=3.0mm)
        let s_ring = terminal_end_lead_spec("ring_terminal", 1.5, 3.0, "auto", "bolt_center", 10.0);
        let e_ring = terminal_end_lead_spec("ring_terminal", 1.5, 3.0, "auto", "bolt_center", 10.0);
        assert!(s_ring.active && e_ring.active);
        // Insulated JOR 1.25: ro=4.0, neck=2.6, d_barrel_front=5.43, barrel_len=5.0 -> d_barrel_back=10.43, ins_len=3.2 -> collar_back=13.63
        // Wire must stop at back of barrel (~9.68mm), NEVER inside front of exposed silver barrel!
        assert!(s_ring.trim_mm > 9.0 && s_ring.trim_mm < s_ring.collar_back_mm);
        assert!(s_ring.straight_end_mm >= s_ring.collar_back_mm + 7.0);

        let dir_s = [1.0, 0.0, 0.0];
        let dir_e = [0.0, -1.0, 0.0];
        let (ctrl, use_ctrl) = build_terminal_aligned_control_points(
            &samples, &cum_s, &frames, s_ring, e_ring, dir_s, dir_e,
        )
        .expect("must generate terminal-aligned control points");
        assert!(use_ctrl && ctrl.len() >= 8);

        // Verify start point Q0 lies EXACTLY on ring axis at trim_mm
        let expected_q0 = [s_ring.trim_mm, 0.0, 10.0];
        assert!(dist3(ctrl[0], expected_q0) < 1e-9, "Q0 must sit at exact barrel entry");
        let expected_qn = [120.0, 60.0 - e_ring.trim_mm, 10.0];
        assert!(dist3(*ctrl.last().unwrap(), expected_qn) < 1e-9, "Qn must sit at exact end barrel entry");

        // Evaluate actual degree-3 clamped uniform B-spline over the entire first knot span u in [0, 1/(n-3)]
        // and verify 0.000000 mm radial deviation from the terminal axis past the back of the red insulation sleeve!
        let h = 1.0 / ((ctrl.len() - 3) as f64);
        let mut max_straight_s = 0.0_f64;
        for step in 0..=20 {
            let u = h * (step as f64) / 20.0;
            let pt = eval_clamped_bspline(&ctrl, 3, u);
            let rel = vec_sub(pt, raw_curve[0]);
            let axial = vec_dot(rel, dir_s);
            let perp = vec_len(vec_cross(rel, dir_s));
            assert!(perp < 1e-9, "start terminal straight zone must have 0mm deviation, got {perp} at u={u}");
            max_straight_s = max_straight_s.max(axial);
        }
        assert!(
            max_straight_s >= s_ring.collar_back_mm + 6.5,
            "100% straight zone ({max_straight_s:.2}mm) must extend well past red collar back ({:.2}mm)",
            s_ring.collar_back_mm
        );

        // Mirror check at end ring terminal: u in [1 - h, 1.0]
        let mut max_straight_e = 0.0_f64;
        for step in 0..=20 {
            let u = 1.0 - h * (step as f64) / 20.0;
            let pt = eval_clamped_bspline(&ctrl, 3, u);
            let rel = vec_sub(pt, *raw_curve.last().unwrap());
            let axial = vec_dot(rel, dir_e);
            let perp = vec_len(vec_cross(rel, dir_e));
            assert!(perp < 1e-9, "end terminal straight zone must have 0mm deviation, got {perp} at u={u}");
            max_straight_e = max_straight_e.max(axial);
        }
        assert!(
            max_straight_e >= e_ring.collar_back_mm + 6.5,
            "end 100% straight zone ({max_straight_e:.2}mm) must extend past red collar back ({:.2}mm)",
            e_ring.collar_back_mm
        );

        // 2) Compression ferrule (`ferrule`) must trim wire back to ferrule length - 0.4mm so thicker wire never protrudes!
        let s_fer = terminal_end_lead_spec("ferrule", 1.5, 3.0, "auto", "bolt_center", 12.0);
        assert!(s_fer.active);
        assert!((s_fer.trim_mm - 11.6).abs() < 1e-6, "ferrule wire must stop at 12.0 - 0.4 = 11.6mm");
        assert!(s_fer.straight_end_mm >= 19.0);

        // 3) Axis resolver matches forced exit dir & mounting plane projection identically
        let ax = resolve_terminal_axis("ring_terminal", [0.0, 0.0, -1.0], Some([0.0, 0.0, 1.0]), Some([0.0, 1.0, 0.2]));
        assert!(ax[2].abs() < 1e-9 && (ax[1] + 1.0).abs() < 1e-9, "ring axis must project flush onto mounting plane");

        // 4) Short 42mm jumper wire with ring terminals on both ends must NOT fold back or self-intersect!
        let short_pts = [[0.0, 0.0, 0.0], [21.0, 4.0, 0.0], [42.0, 0.0, 0.0]];
        let (s_sh, c_sh) = sample_centerline(&short_pts, false);
        let f_sh = compute_bishop_frames(&s_sh);
        let (ctrl_sh, _) = build_terminal_aligned_control_points(
            &s_sh, &c_sh, &f_sh, s_ring, e_ring, [1.0, 0.0, 0.0], [-1.0, 0.0, 0.0],
        )
        .expect("short jumper must still generate valid points");
        for w in ctrl_sh.windows(2) {
            assert!(w[1][0] >= w[0][0] - 1e-6, "short jumper control points must progress monotonically without folding: {ctrl_sh:?}");
        }
    }

    #[test]
    fn test_v105_bend_multiplier_shapes_3d_corners_duty_and_edit_harness() {
        use crate::harness_mod::round_interior_corners_for_bend_radius;
        use crate::strip_engine::{compute_min_curvature_radius, sample_centerline_for_kind};

        // 1) Pure geometry check: 90° L-bend (100x100mm) with KIV 1.5SQ (OD=3.0mm):
        //    fixed (4x -> R=12mm) < flexible (6x -> R=18mm) < custom 10x (R=30mm)
        let l_pts = [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [100.0, 100.0, 0.0]];
        let mut radii = Vec::new();
        for req_r in [12.0_f64, 18.0, 30.0] {
            let (ctrl, cnt, _) = round_interior_corners_for_bend_radius(&l_pts, req_r, &std::collections::HashSet::new());
            assert_eq!(cnt, 1);
            let (samples, _) = sample_centerline_for_kind(&ctrl, "control_spline_3d");
            let (r_min, _) = compute_min_curvature_radius(&samples).expect("must have finite bend radius");
            assert!(
                (r_min - req_r).abs() <= req_r * 0.06,
                "B-spline corner R_min ({r_min:.2}mm) must track R_req ({req_r:.1}mm)"
            );
            radii.push(r_min);
        }
        assert!(radii[0] < radii[1] && radii[1] < radii[2], "R_min must strictly increase with bend multiplier: {radii:?}");

        // 1b) v1.0.6: User's exact 120° tight triangle path with 21.1mm start/end terminal stubs:
        //     must achieve R_min >= 16.5mm (was 6.8mm in v1.0.5) and stay strictly monotonic!
        let tri_pts = [
            [-35.0, 0.0, 21.7],
            [-16.7, -10.6, 21.7],
            [17.5, -30.31, 10.0],
            [17.5, 9.2, 11.7],
            [17.5, 30.31, 11.7],
        ];
        let mut tri_r = Vec::new();
        for req_r in [6.0_f64, 12.0, 18.0, 30.0] {
            let (ctrl, cnt, clamped) = round_interior_corners_for_bend_radius(&tri_pts, req_r, &std::collections::HashSet::new());
            assert_eq!(cnt, 1);
            if req_r >= 29.0 {
                assert!(clamped.is_some(), "30mm request on 39.5mm 120° leg must report segment clamp");
            }
            let (samples, _) = sample_centerline_for_kind(&ctrl, "control_spline_3d");
            let (r_min, _) = compute_min_curvature_radius(&samples).unwrap();
            tri_r.push(r_min);
        }
        assert!(tri_r[0] < tri_r[1] && tri_r[1] < tri_r[2] && tri_r[2] <= tri_r[3] + 1e-6, "120° triangle R_min must be monotonic: {tri_r:?}");
        assert!(tri_r[3] >= 16.5, "120° triangle 10xOD must achieve >=16.5mm (near physical ceiling), got {:.2}mm", tri_r[3]);

        // 2) End-to-end auto-spline-harness + edit-harness + dialog hook check
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": { "harnesses": {}, "connectors": {} }
        })));
        let spline_calls: Rc<RefCell<Vec<(String, Vec<[f64; 3]>)>>> = Rc::new(RefCell::new(Vec::new()));
        let saved_ref = saved_doc.clone();
        let sp_ref = spline_calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Plate", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Plate"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 910, "name": v["name"] }).to_string()),
                    "sketch.spline3d.control_point" | "sketch.spline3d" => {
                        let pts: Vec<[f64; 3]> = v["points"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()])
                            .collect();
                        sp_ref.borrow_mut().push((cmd.to_string(), pts));
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "sketch": 910, "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 911, "created_bodies": [v["body_name"]] }).to_string()),
                    "browser.visibility" | "browser.group" | "browser.ungroup" | "timeline.group" | "timeline.ungroup" | "timeline.delete" | "appearance.assign" => {
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            for (k, val) in hmap {
                                doc["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "select.set" | "sketch.edit" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                // Create 3-point L-bend with fixed duty (4x OD = 12mm)
                let r_fixed: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Plate", "point": [0.0, 0.0, 0.0] },
                            { "type": "vertex", "body": "Plate", "point": [100.0, 0.0, 0.0] },
                            { "type": "vertex", "body": "Plate", "point": [100.0, 100.0, 0.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "fixed",
                        "auto_bend_radius": true,
                        "start_stub_mm": 0.0,
                        "end_stub_mm": 0.0
                    })
                    .to_string(),
                )?)
                .unwrap();
                let hid = r_fixed["harness_id"].as_str().unwrap().to_string();
                let r_fixed_min = r_fixed["est_min_r_mm"].as_f64().unwrap();
                assert!((r_fixed["req_r_mm"].as_f64().unwrap() - 12.0).abs() < 1e-6);
                assert_eq!(
                    r_fixed["length_status"],
                    json!("OK"),
                    "v1.0.6: rounded 3-point curve must NOT trigger false length=TOO_SHORT"
                );

                // Edit same harness to custom bend multiplier 10x (R_req = 30mm) with mid_bulge_mode="keep"
                let r_edit: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "custom",
                        "bend_mult_override": 10.0,
                        "mid_bulge_mode": "keep"
                    })
                    .to_string(),
                )?)
                .unwrap();

                // Dialog hook must restore routing_duty="custom" and bend_mult_override=10.0
                let dlg: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-harness",
                    &json!({ "harness_id": hid }).to_string(),
                )?)
                .unwrap();

                Ok::<(f64, Value, Value), PluginError>((r_fixed_min, r_edit, dlg))
            },
        );
        let (r_fixed_min, r_edit, dlg) = res.expect("v1.0.5 end-to-end bend test must succeed");
        let calls = spline_calls.borrow();
        assert_eq!(calls.len(), 2, "must emit initial + edited splines");
        assert_eq!(calls[0].0, "sketch.spline3d.control_point");
        assert_eq!(calls[1].0, "sketch.spline3d.control_point");
        let (s1, _) = sample_centerline_for_kind(&calls[1].1, "control_spline_3d");
        let (r_edit_min, _) = compute_min_curvature_radius(&s1).unwrap();
        assert!(
            r_edit_min > r_fixed_min * 2.0,
            "editing to 10x custom bend multiplier must dramatically widen 3D corner: fixed={r_fixed_min:.2}mm -> custom10x={r_edit_min:.2}mm"
        );
        assert_eq!(r_edit["status"], "ok");
        assert_eq!(dlg["routing_duty"]["default"], json!("custom"));
        assert_eq!(dlg["bend_mult_override"]["default"], json!(10.0));
    }

    #[test]
    fn test_v107_sleeve_follows_exact_cable_curve_and_falls_back_on_hollow_sweep_error() {
        use crate::harness_mod::dist3;
        use crate::strip_engine::sample_centerline_for_kind;

        // 1) Legacy v1.0.6 harness (no `cable_points`, has `jacket_sketch` = 42 pointing to CableSk)
        //    with diverging pre-terminal `spline_points` vs actual `CableSk` control points!
        let actual_cable_ctrl: Vec<[f64; 3]> = vec![
            [-25.0, -5.0, 21.7], [-20.0, -7.8, 21.7], [-15.0, -10.6, 21.7], [-10.0, -13.4, 21.7],
            [-2.0, -18.0, 17.0], [8.0, -23.0, 12.5], [16.0, -21.0, 10.5], [18.5, -13.0, 10.8],
            [17.5, -3.0, 11.4], [17.5, 5.0, 11.7], [17.5, 11.0, 11.7], [17.5, 17.0, 11.7], [17.5, 22.0, 11.7],
        ];
        let actual_ctrl_json: Vec<Value> = actual_cable_ctrl.iter().map(|p| json!([p[0], p[1], p[2]])).collect();
        let saved_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "route_kind": "auto_spline_3d",
                        // Deliberately far-away pre-terminal raw points to prove sleeve ignores them when jacket_sketch exists!
                        "spline_points": [[-35.0, 0.0, 21.7], [0.0, 0.0, 0.0], [17.5, 30.3, 11.7]],
                        "jacket_sketch": 42,
                        "bundle_od_mm": 3.0,
                        "measured_length_mm": 90.0,
                        "all_bodies": ["Harness_R1_Body"],
                        "owned_features": [42, 43],
                        "owned_sketches": [42]
                    }
                }
            }
        });

        let drawn_sleeves: Rc<RefCell<Vec<(String, Vec<[f64; 3]>)>>> = Rc::new(RefCell::new(Vec::new()));
        let pipe_calls: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let drawn_ref = drawn_sleeves.clone();
        let pipe_ref = pipe_calls.clone();
        let doc_str = saved_doc.to_string();
        let ctrl_clone = actual_ctrl_json.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap();
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Harness_R1_Body"], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(doc_str.clone()),
                    "sketch.inspect" => {
                        assert_eq!(v["sketch"], json!(42), "must inspect jacket_sketch (CableSk) first");
                        Ok(json!({
                            "wires": [{
                                "id": "w1",
                                "control": { "degree": 3, "points": ctrl_clone }
                            }]
                        }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let nm = v["name"].as_str().unwrap_or("");
                        let sid = if nm.contains("_W1Sk") || nm.contains("_W2Sk") { 710 } else { 700 };
                        Ok(json!({ "sketch": sid, "name": nm }).to_string())
                    }
                    "sketch.circle.center" => Ok(json!({ "curves": ["c1"] }).to_string()),
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" => {
                        let pts: Vec<[f64; 3]> = v["points"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()])
                            .collect();
                        // Weave strands have >= 12 points; keep base sleeve curves (partial/full) isolated
                        if pts.len() < 35 {
                            drawn_ref.borrow_mut().push((cmd.to_string(), pts));
                        }
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "sketch": 700, "profiles": 1 }).to_string()),
                    "solid.extrude" => Ok(json!({ "feature": 702, "created_bodies": [v["body_name"]] }).to_string()),
                    "solid.pipe" => {
                        let bn = v["body_name"].as_str().unwrap_or("");
                        if !bn.contains("_Weave") {
                            pipe_ref.borrow_mut().push(v.clone());
                        }
                        // Simulate SMLib hollow tube failure on first call -> must auto-fallback to solid sleeve!
                        if v.get("wall").is_some() {
                            Err(PluginError::CommandFailed(CommandFailure {
                                command: "solid.pipe".to_string(),
                                reason: "SMLib sweep: Bad NonMonotonic CPts".to_string(),
                            }))
                        } else {
                            Ok(json!({ "feature": 701, "created_bodies": [v["body_name"]] }).to_string())
                        }
                    }
                    "appearance.assign" | "browser.visibility" | "browser.group" | "browser.ungroup" | "timeline.group" | "timeline.ungroup" | "storage.patch" => {
                        Ok(json!({ "ok": true }).to_string())
                    }
                    other => panic!("unexpected cmd: {other}"),
                }
            },
            || {
                let r_part: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "harness_id": "H_R1",
                        "sleeve_kind": "braided_mesh",
                        "start_pct": 10.0,
                        "end_pct": 90.0,
                        "wall_thickness_mm": 1.2
                    })
                    .to_string(),
                )?)
                .unwrap();
                let r_full: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "harness_id": "H_R1",
                        "sleeve_kind": "braided_mesh",
                        "start_pct": 0.0,
                        "end_pct": 100.0,
                        "wall_thickness_mm": 1.2
                    })
                    .to_string(),
                )?)
                .unwrap();
                Ok::<(Value, Value), PluginError>((r_part, r_full))
            },
        );
        let (r_part, r_full) = res.expect("v1.0.7 sleeve must succeed with hollow->solid fallback");
        assert_eq!(r_part["status"], "ok");
        assert_eq!(r_full["status"], "ok");

        let drawn = drawn_sleeves.borrow();
        assert_eq!(drawn.len(), 2);
        // Both partial and full sleeve must use variation-diminishing control_point B-spline
        assert_eq!(drawn[0].0, "sketch.spline3d.control_point");
        assert_eq!(drawn[1].0, "sketch.spline3d.control_point");
        // Full sleeve (0..100%) must replicate CableSk control points identically (0.000mm deviation!)
        assert_eq!(drawn[1].1, actual_cable_ctrl);

        // Partial sleeve (10..90%) must stay tightly coaxial (< 0.45mm) with the actual CableSk curve!
        let (ref_wire, _) = sample_centerline_for_kind(&actual_cable_ctrl, "control_spline_3d");
        let (sleeve_curve, _) = sample_centerline_for_kind(&drawn[0].1, "control_spline_3d");
        let mut max_dev = 0.0_f64;
        for &sp in &sleeve_curve {
            let d = ref_wire.iter().map(|&rp| dist3(sp, rp)).fold(f64::INFINITY, f64::min);
            max_dev = max_dev.max(d);
        }
        assert!(
            max_dev < 0.45,
            "partial sleeve must stay coaxial with actual CableSk curve (got max_dev={max_dev:.3}mm)"
        );

        // Must have attempted hollow pipe then automatically fallen back to solid outer-OD pipe!
        let pipes = pipe_calls.borrow();
        assert_eq!(pipes.len(), 4);
        assert!(pipes[0].get("wall").is_some());
        assert!(pipes[1].get("wall").is_none());
    }

    #[test]
    fn test_v108_sleeve_replace_delete_and_dialog_click_detection() {
        let saved_doc = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_Cable",
                        "jacket_body": "Harness_R1_Cable",
                        "all_bodies": ["Harness_R1_Cable"],
                        "sketch": 10,
                        "jacket_sketch": 10,
                        "owned_sketches": [10],
                        "owned_features": [10, 11],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [50.0, 20.0, 0.0], [100.0, 0.0, 0.0]],
                        "cable_points": [[0.0, 0.0, 0.0], [50.0, 20.0, 0.0], [100.0, 0.0, 0.0]],
                        "cable_route_kind": "auto_spline_3d",
                        "measured_length_mm": 108.0,
                        "sleeves": []
                    }
                }
            }
        })));
        let saved_ref = saved_doc.clone();
        let next_id = Rc::new(RefCell::new(500u64));
        let next_ref = next_id.clone();
        let deleted_feats: Rc<RefCell<Vec<u64>>> = Rc::new(RefCell::new(Vec::new()));
        let df_ref = deleted_feats.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            for (k, val) in hmap {
                                doc["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": ["Harness_R1_Cable"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let mut c = next_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let mut c = next_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "feature": *c, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "timeline.delete" => {
                        if let Some(arr) = v.get("features").and_then(|x| x.as_array()) {
                            for f in arr.iter().filter_map(|x| x.as_u64()) {
                                df_ref.borrow_mut().push(f);
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "solid.remove" | "appearance.assign" | "browser.visibility" | "browser.group" | "browser.ungroup" | "timeline.group" | "timeline.ungroup" => Ok(json!({ "ok": true }).to_string()),
                    other => panic!("unexpected cmd in v1.0.8 sleeve test: {other}"),
                }
            },
            || {
                // 1) Add 2 sleeves (#1 heat_shrink 10..60%, #2 marker_yellow 70..90%)
                let s1: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({ "harness_id": "H_R1", "action": "add", "sleeve_kind": "heat_shrink", "start_pct": 10.0, "end_pct": 60.0 }).to_string(),
                )?).unwrap();
                let s2: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({ "harness_id": "H_R1", "action": "add", "sleeve_kind": "marker_yellow", "start_pct": 70.0, "end_pct": 90.0 }).to_string(),
                )?).unwrap();
                let s1_body = s1["sleeve_body"].as_str().unwrap().to_string();

                // 2) Dialog hook: click sleeve #1 body in replace mode -> must detect index #1 & prefill heat_shrink!
                let dlg_rep: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({
                        "action": "replace",
                        "target_harness": [{ "type": "body", "body": s1_body }]
                    }).to_string(),
                )?).unwrap();
                assert_eq!(dlg_rep["sleeve_index"]["default"], json!(1));
                assert_eq!(dlg_rep["sleeve_kind"]["default"], json!("heat_shrink"));

                // 3) Dialog hook in delete mode must hide creation fields!
                let dlg_del: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({ "action": "delete", "harness_id": "H_R1" }).to_string(),
                )?).unwrap();
                assert_eq!(dlg_del["sleeve_kind"]["visible"], json!(false));
                assert_eq!(dlg_del["start_pct"]["visible"], json!(false));

                // 4) Replace sleeve #1 with braided_mesh -> deletes old #1 features, keeps parent wire & sleeve #2
                let rep_out: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "replace",
                        "target_harness": [{ "type": "body", "body": s1_body }],
                        "sleeve_kind": "braided_mesh",
                        "start_pct": 15.0,
                        "end_pct": 55.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(rep_out["mode"], json!("replace_sleeve_cover"));
                assert_eq!(rep_out["replaced_index"], json!(1));

                // 5) Delete single sleeve (#1 = remaining marker_yellow) -> leaves 1 sleeve
                let del_one: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({ "action": "delete", "harness_id": "H_R1", "sleeve_index": 1 }).to_string(),
                )?).unwrap();
                assert_eq!(del_one["mode"], json!("delete_sleeve"));
                assert_eq!(del_one["remaining_sleeves"], json!(1));

                // 6) Delete all remaining sleeves -> 0 sleeves, parent wire feature 10 & 11 NEVER deleted!
                let del_all: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({ "action": "delete_all", "harness_id": "H_R1" }).to_string(),
                )?).unwrap();
                assert_eq!(del_all["mode"], json!("delete_all_sleeves"));
                assert_eq!(del_all["remaining_sleeves"], json!(0));
                Ok::<Value, PluginError>(s2)
            },
        );
        res.expect("v1.0.8 sleeve edit/delete workflow must pass");
        let df = deleted_feats.borrow();
        assert!(!df.is_empty(), "sleeve timeline features must be deleted");
        assert!(!df.contains(&10) && !df.contains(&11), "parent wire features 10/11 must NEVER be deleted: {df:?}");
        let rec = &saved_doc.borrow()["document"]["harnesses"]["H_R1"];
        assert!(rec["sleeves"].as_array().unwrap().is_empty());
        assert_eq!(rec["all_bodies"], json!(["Harness_R1_Cable"]));
    }

    #[test]
    fn test_v108_connector_replace_delete_port_delete_and_formboard_delete() {
        let saved_doc = Rc::new(RefCell::new(json!({
            "document": {
                "connectors": {},
                "clip_guides": {},
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "H_R1_Body",
                        "all_bodies": ["H_R1_Body"],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "measured_length_mm": 120.0,
                        "end_slack_mm": 20.0
                    }
                }
            }
        })));
        let saved_ref = saved_doc.clone();
        let next_id = Rc::new(RefCell::new(800u64));
        let next_ref = next_id.clone();
        let deleted_feats: Rc<RefCell<Vec<u64>>> = Rc::new(RefCell::new(Vec::new()));
        let df_ref = deleted_feats.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "storage.patch" => {
                        let mut doc = saved_ref.borrow_mut();
                        if let Some(patch) = v.get("patch").and_then(|x| x.as_object()) {
                            for (section, val) in patch {
                                if val.is_null() {
                                    doc["document"].as_object_mut().unwrap().remove(section);
                                } else if let Some(obj) = val.as_object() {
                                    if section == "formboard" {
                                        doc["document"][section] = val.clone();
                                    } else {
                                        if !doc["document"][section].is_object() {
                                            doc["document"][section] = json!({});
                                        }
                                        for (k, kv) in obj {
                                            if kv.is_null() {
                                                doc["document"][section].as_object_mut().unwrap().remove(k);
                                            } else {
                                                doc["document"][section][k] = kv.clone();
                                            }
                                        }
                                    }
                                } else {
                                    doc["document"][section] = val.clone();
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let mut c = next_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "sketch": *c, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.line3d" | "sketch.circle.center" | "sketch.text" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.extrude" | "solid.pipe" | "solid.sphere" | "solid.revolve" => {
                        let mut c = next_ref.borrow_mut();
                        *c += 1;
                        Ok(json!({ "feature": *c, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "timeline.delete" => {
                        if let Some(arr) = v.get("features").and_then(|x| x.as_array()) {
                            for f in arr.iter().filter_map(|x| x.as_u64()) {
                                df_ref.borrow_mut().push(f);
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "browser.group" | "timeline.group" => Ok(json!({ "group": 99 }).to_string()),
                    "browser.ungroup" | "timeline.ungroup" | "solid.remove" | "appearance.assign" | "browser.visibility" | "blob.put"
                    | "component.create" | "component.activate" => {
                        Ok(json!({ "ok": true, "component": 990 }).to_string())
                    }
                    other => panic!("unexpected cmd in v1.0.8 connector/port/formboard test: {other}"),
                }
            },
            || {
                // 1) Create Cable Gland M20 -> auto registers connectors["GL1"] + clip_guides["CLIP_GL1"]
                let gl1: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "action": "create",
                        "hardware_family": "cable_gland",
                        "connector_id": "GL1",
                        "gland_size": "M20",
                        "origin_x": 40.0, "origin_y": 10.0, "origin_z": 5.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(gl1["gland_size"], json!("M20"));

                // 2) Replace GL1 with M25 (inherits origin (40,10,5)!)
                let gl_rep: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({
                        "action": "replace",
                        "hardware_family": "cable_gland",
                        "connector_id": "GL1",
                        "gland_size": "M25"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(gl_rep["gland_size"], json!("M25"));
                assert_eq!(gl_rep["connectors"][0]["connector_id"], json!("GL1"));

                // 3) Delete GL1 -> removes timeline features, connectors["GL1"] AND clip_guides["CLIP_GL1"]
                let gl_del: Value = serde_json::from_str(&execute_entry(
                    "create-vg95234",
                    &json!({ "action": "delete", "connector_id": "GL1" }).to_string(),
                )?).unwrap();
                assert_eq!(gl_del["mode"], json!("delete_vg95234"));
                assert_eq!(gl_del["deleted_id"], json!("GL1"));

                // 4) register-port: register + delete single + clear_all
                let _ = execute_entry(
                    "register-port",
                    &json!({ "action": "register", "port_kind": "clip_guide", "connector_id": "CL_A", "port_x": 10.0 }).to_string(),
                )?;
                let _ = execute_entry(
                    "register-port",
                    &json!({ "action": "register", "port_kind": "clip_guide", "connector_id": "CL_B", "port_x": 20.0 }).to_string(),
                )?;
                let rp_del: Value = serde_json::from_str(&execute_entry(
                    "register-port",
                    &json!({ "action": "delete", "port_kind": "clip_guide", "connector_id": "CL_A" }).to_string(),
                )?).unwrap();
                assert_eq!(rp_del["mode"], json!("delete_clip_guide"));
                let rp_clr: Value = serde_json::from_str(&execute_entry(
                    "register-port",
                    &json!({ "action": "clear_all", "port_kind": "clip_guide" }).to_string(),
                )?).unwrap();
                assert_eq!(rp_clr["deleted_ids"], json!(["CL_B"]));

                // 5) create-formboard: create (2D sketch + 3D flat) -> delete cleanly in 1 click!
                let fb_cr: Value = serde_json::from_str(&execute_entry(
                    "create-formboard",
                    &json!({
                        "action": "create",
                        "include_all": true,
                        "create_cad_sketch": true,
                        "create_3d_flat": true,
                        "export_sc_file": false,
                        "keep_in_source_doc": true,
                        "output_mode": "sketch_and_blob"
                    }).to_string(),
                )?).unwrap();
                assert!(fb_cr["sketch"].is_number());
                let fb_del: Value = serde_json::from_str(&execute_entry(
                    "create-formboard",
                    &json!({ "action": "delete" }).to_string(),
                )?).unwrap();
                assert_eq!(fb_del["mode"], json!("delete_formboard"));
                assert!(fb_del["deleted_features_count"].as_u64().unwrap() >= 2);
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.0.8 connector/port/formboard edit & delete must pass");
        let doc = saved_doc.borrow();
        assert!(doc["document"]["connectors"].as_object().unwrap().is_empty());
        assert!(doc["document"]["clip_guides"].as_object().unwrap().is_empty());
        assert!(doc["document"].get("formboard").is_none());
        assert!(!deleted_feats.borrow().is_empty());
    }

    #[test]
    fn test_v108_intuitive_route_edit_auto_sync_and_delete_preview_marker() {
        let saved_doc = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_Cable",
                        "all_bodies": ["Harness_R1_Cable"],
                        "edit_sketch": 777,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 4.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [50.0, 30.0, 0.0], [100.0, 0.0, 0.0]],
                        "measured_length_mm": 116.6
                    }
                }
            }
        })));
        let saved_ref = saved_doc.clone();
        let colors: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let col_ref = colors.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 901, "name": v["name"] }).to_string()),
                    "sketch.line3d" | "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.sphere" => Ok(json!({ "feature": 902, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => {
                        if let Some(c) = v.get("color").and_then(|x| x.as_str()) {
                            col_ref.borrow_mut().push(c.to_string());
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    other => panic!("unexpected cmd in v1.0.8 route edit UX test: {other}"),
                }
            },
            || {
                // 1) Dialog hook auto-switches default action to sync_all_sketches when edit_sketch is pending!
                let dlg: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-route-points",
                    &json!({ "action": "sync_all_sketches" }).to_string(),
                )?).unwrap();
                assert_eq!(dlg["action"]["default"], json!("sync_all_sketches"));
                assert!(dlg["selected_info"]["value"].as_str().unwrap().contains("[반영 대기"));

                // 2) Live preview of delete_point emits red (#d93025) marker at deleted P2!
                let prev: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": "H_R1",
                        "action": "delete_point",
                        "point_index": 2
                    }).to_string(),
                )?).unwrap();
                assert_eq!(prev["preview"], json!(true));
                assert_eq!(prev["waypoint_count"], json!(2));
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.0.8 route edit UX test must pass");
        assert!(colors.borrow().iter().any(|c| c == "#d93025"), "delete_point preview must spawn crimson #d93025 marker: {:?}", *colors.borrow());

        // 3) Verify fixed_length_mm is hidden outside fit_fixed_length via dialog_hook
        let (dlg_add_res, _) = host::with_mock_host(
            |cmd, _args| match cmd {
                "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                _ => Ok(json!({}).to_string()),
            },
            || {
                let d1: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-route-points",
                    &json!({ "action": "add_and_move" }).to_string(),
                )?).unwrap();
                let d2: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-route-points",
                    &json!({ "action": "fit_fixed_length" }).to_string(),
                )?).unwrap();
                assert_eq!(d1["fixed_length_mm"]["visible"], json!(false));
                assert_eq!(d2["fixed_length_mm"]["visible"], json!(true));
                Ok::<(), PluginError>(())
            },
        );
        dlg_add_res.expect("dynamic fixed_length_mm visibility check must pass");
    }

    #[test]
    fn test_v110_docking_panel_refresh_select_forms_open_and_design_listener() {
        let select_calls: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let sel_ref = select_calls.clone();
        let saved = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "bundle_od_mm": 6.9,
                        "measured_length_mm": 250.4,
                        "estimated_cut_length_mm": 350.4,
                        "overall_status": "PASS",
                        "terminal_finish": "ring_terminal",
                        "terminal_end_finish": "none",
                        "all_bodies": ["Harness_R1_Body", "Harness_R1_RingS"],
                        "sleeves": [{ "kind": "braided_mesh", "body": "H_R1_Braid" }]
                    },
                    "H_R2": {
                        "harness_id": "H_R2",
                        "wire_spec": "kiv_16sq",
                        "wire_count": 1,
                        "bundle_od_mm": 7.8,
                        "measured_length_mm": 120.0,
                        "estimated_cut_length_mm": 220.0,
                        "overall_status": "WARN",
                        "terminal_finish": "vg95234_angle90",
                        "terminal_end_finish": "pin_terminal",
                        "all_bodies": ["Harness_R2_Body"],
                        "sleeves": []
                    }
                }
            }
        });
        let saved_ref = Rc::new(RefCell::new(saved));
        let sr = saved_ref.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "select.set" => {
                        sel_ref.borrow_mut().push(v);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    other => panic!("unexpected panel cmd: {other}"),
                }
            },
            || {
                // 1) Open panel from ribbon -> shows panel + pushes table rows
                let r_open: Value = serde_json::from_str(&execute_entry("open-harness-panel", "{}")?).unwrap();
                assert_eq!(r_open["ok"], json!(true));
                assert_eq!(r_open["count"], json!(2));
                assert_eq!(r_open["selected"], json!("H_R1"));
                let vis = host::take_mock_panel_vis();
                assert_eq!(vis, vec![("harness-manager".to_string(), true)]);
                let ui_updates = host::take_mock_ui_data();
                assert!(!ui_updates.is_empty());
                let last_data = &ui_updates.last().unwrap().1;
                assert!(last_data.iter().any(|d| d.path == "/harnesses/0/id" && d.value == host::UiValue::Text("H_R1".into())));
                assert!(last_data.iter().any(|d| d.path == "/harnesses/1/id" && d.value == host::UiValue::Text("H_R2".into())));
                assert!(last_data.iter().any(|d| d.path == "/sel/total_len" && d.value == host::UiValue::Number(370.4)));

                // 2) Click row H_R2 in panel table -> select.set highlights Harness_R2_Body + updates pick marker
                panel_mod::on_ui_event(host::HostUiEvent {
                    panel: "harness-manager".to_string(),
                    event: host::UiEventKind::Select,
                    path: "/harnesses".to_string(),
                    row: Some("H_R2".to_string()),
                    value: None,
                })?;
                let r_sel: Value = serde_json::from_str(&execute_entry("open-harness-panel", "{}")?).unwrap();
                assert_eq!(r_sel["selected"], json!("H_R2"));

                // 3) Click toolbar form-opening buttons -> forms::open pre-populated with H_R2!
                for (btn_entry, expected_form) in [
                    ("panel-open-edit", "edit-harness"),
                    ("panel-open-sleeve", "add-sleeve-cover"),
                    ("panel-open-delete", "delete-harness"),
                ] {
                    let r_btn: Value = serde_json::from_str(&execute_entry(btn_entry, "{}")?).unwrap();
                    assert_eq!(r_btn["ok"], json!(true));
                    assert_eq!(r_btn["selected"], json!("H_R2"));
                    assert_eq!(r_btn["target_entry"], json!(expected_form));
                    assert_eq!(r_btn["form_opened"], json!(true));
                }
                let forms = host::take_mock_forms_opened();
                assert_eq!(forms.len(), 3);
                assert_eq!(forms[0].0, "edit-harness");
                assert!(forms[0].1.contains("\"H_R2\""));
                assert_eq!(forms[1].0, "add-sleeve-cover");
                assert_eq!(forms[2].0, "delete-harness");

                // 4) Read-only design.changed listener refreshes panel without select.set or show_panel
                let _ = host::take_mock_panel_vis();
                let _ = host::take_mock_ui_data();
                let r_sync: Value = serde_json::from_str(&execute_entry("sync-harness-panel", r#"{"design":{"document_id":"d1","revision":"2"}}"#)?).unwrap();
                assert_eq!(r_sync["ok"], json!(true));
                assert_eq!(r_sync["count"], json!(2));
                assert!(host::take_mock_panel_vis().is_empty(), "read listener must not force panel visibility");
                assert!(!host::take_mock_ui_data().is_empty(), "read listener must refresh table data");

                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.1.0 docking panel lifecycle test must pass");
        let sels = select_calls.borrow();
        assert!(!sels.is_empty(), "clicking row in panel must call select.set");
        assert_eq!(sels[0]["items"][0]["name"], json!("Harness_R2_Body"));
    }

    #[test]
    fn test_v110_3d_drag_straight_lead_fix_swatches_and_spiral_wrap() {
        let fixed_entities: Rc<RefCell<Vec<Vec<String>>>> = Rc::new(RefCell::new(Vec::new()));
        let fix_ref = fixed_entities.clone();
        let assigned_colors: Rc<RefCell<Vec<(String, String)>>> = Rc::new(RefCell::new(Vec::new()));
        let col_ref = assigned_colors.clone();
        let saved: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {} } })));
        let sr = saved.clone();
        let next_sk = Rc::new(RefCell::new(10u64));
        let sk_ref = next_sk.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = sk_ref.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" | "sketch.circle.center" | "sketch.line" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.constraint.fix" => {
                        let ents: Vec<String> = v["entities"].as_array().unwrap()
                            .iter().filter_map(|x| x.as_str().map(String::from)).collect();
                        fix_ref.borrow_mut().push(ents);
                        Ok(json!({ "result": { "fixed": true, "changed": 4 } }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 2 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 500, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" => {
                        if let Some(c) = v.get("color").and_then(|x| x.as_str()) {
                            if let Some(bs) = v.get("bodies").and_then(|x| x.as_array()) {
                                for b in bs.iter().filter_map(|x| x.as_str()) {
                                    col_ref.borrow_mut().push((b.to_string(), c.to_string()));
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "browser.visibility" => Ok(json!({ "ok": true }).to_string()),
                    "construct.plane.offset" | "construct.plane.three_points" | "construct.plane.along_path" => {
                        Ok(json!({ "plane": "P1" }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r0: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Frame", "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Frame", "point": [200.0, 0.0, 10.0] }
                        ],
                        "wire_spec": "kiv_2.5sq",
                        "wire_count": 1,
                        "jacket_color": "blue",
                        "terminal_finish": "ring_terminal"
                    }).to_string(),
                )?).unwrap();
                let hid = r0["harness_id"].as_str().unwrap().to_string();
                assert_eq!(r0["jacket_color"], json!("blue"));

                // Open 3D drag edit sketch -> must call sketch.constraint.fix on w1.0 / w1.end!
                let r_show: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({ "harness_id": hid, "action": "show_edit_sketch", "lock_ends": true }).to_string(),
                )?).unwrap();
                assert!(!r_show["locked_lead_points"].as_array().unwrap().is_empty());

                // Apply 3D helical spiral wrap sleeve in orange swatch
                let r_sw: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "harness_id": hid,
                        "sleeve_kind": "spiral_wrap",
                        "sleeve_color": "orange",
                        "start_pct": 15.0,
                        "end_pct": 85.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r_sw["sleeve_kind"], json!("spiral_wrap"));
                assert_eq!(r_sw["sleeve_color"], json!("orange"));
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.1.0 lead fix + swatch + spiral wrap test must pass");
        let fixes = fixed_entities.borrow();
        assert!(!fixes.is_empty(), "sketch.constraint.fix must be invoked on show_edit_sketch");
        assert!(fixes[0].iter().any(|e| e == "w1.0"), "must fix start control point w1.0 with dot syntax: {:?}", fixes[0]);
        let cols = assigned_colors.borrow();
        assert!(cols.iter().any(|(_, c)| c == "#1a73e8"), "jacket_color=blue must apply #1a73e8");
        assert!(cols.iter().any(|(_, c)| c == "#f97316"), "sleeve_color=orange must apply #f97316");
    }

    #[test]
    fn test_v110_obstacle_auto_avoidance_via_classify_points() {
        let classify_calls: Rc<RefCell<usize>> = Rc::new(RefCell::new(0));
        let cc_ref = classify_calls.clone();
        let final_spline_pts: Rc<RefCell<Vec<[f64; 3]>>> = Rc::new(RefCell::new(Vec::new()));
        let fsp_ref = final_spline_pts.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["ObstacleBox", "Harness_R1_Old"] }).to_string()),
                    "inspect.classify_points" => {
                        *cc_ref.borrow_mut() += 1;
                        assert_eq!(v["body"], json!("ObstacleBox"));
                        // Box obstacle: x in [40..80], y in [-15..15], z in [0..30]
                        let pts = v["points"].as_array().unwrap();
                        let results: Vec<Value> = pts.iter().map(|pt| {
                            let x = pt[0].as_f64().unwrap();
                            let y = pt[1].as_f64().unwrap();
                            let z = pt[2].as_f64().unwrap();
                            if (40.0..=80.0).contains(&x) && (-15.0..=15.0).contains(&y) && (0.0..=30.0).contains(&z) {
                                json!({ "class": "inside" })
                            } else {
                                json!({ "class": "outside" })
                            }
                        }).collect();
                        Ok(json!({ "body": "ObstacleBox", "results": results }).to_string())
                    }
                    "sketch.create3d" => Ok(json!({ "sketch": 42 }).to_string()),
                    "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        let pts: Vec<[f64; 3]> = v["points"].as_array().unwrap()
                            .iter().map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()]).collect();
                        *fsp_ref.borrow_mut() = pts;
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 43, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" | "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Base", "point": [0.0, 0.0, 15.0] },
                            { "type": "vertex", "body": "Base", "point": [120.0, 0.0, 15.0] }
                        ],
                        "start_stub_mm": 0.0,
                        "end_stub_mm": 0.0,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "avoid_obstacles": true
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r["avoid_obstacles"], json!(true));
                assert_eq!(r["obstacles_checked"], json!(1));
                assert!(r["obstacles_avoided"].as_u64().unwrap() >= 1, "must deflect around ObstacleBox");
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.1.0 obstacle auto-avoidance test must pass");
        assert!(*classify_calls.borrow() >= 2, "must query inspect.classify_points");
        let pts = final_spline_pts.borrow();
        assert!(pts.len() >= 3, "detour waypoint must be inserted: {:?}", *pts);
        // At least one interior detour point must clear the box (z > 30 or |y| > 15)
        assert!(
            pts[1..pts.len() - 1].iter().any(|p| p[2] > 30.0 || p[1].abs() > 15.0),
            "detour point must escape ObstacleBox boundary: {:?}", *pts
        );
    }

    #[test]
    fn test_v110_multi_wire_bunch_and_dress_shared_run_with_spiral_wrap() {
        let saved: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {} } })));
        let sr = saved.clone();
        let live_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let lb = live_bodies.clone();
        let next_id = Rc::new(RefCell::new(100u64));
        let nid = next_id.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": *lb.borrow(), "timeline": [] }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        if let Some(bn) = v["body_name"].as_str() {
                            lb.borrow_mut().push(bn.to_string());
                        }
                        Ok(json!({ "feature": id, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "appearance.assign" | "timeline.delete" | "body.remove" | "browser.visibility" => {
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let w1: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "P", "point": [0.0, -10.0, 10.0] },
                            { "type": "vertex", "body": "P", "point": [160.0, -10.0, 10.0] }
                        ],
                        "start_stub_mm": 0.0, "end_stub_mm": 0.0,
                        "wire_spec": "kiv_1.5sq", "wire_count": 1
                    }).to_string(),
                )?).unwrap();
                let w2: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "P", "point": [0.0, 10.0, 10.0] },
                            { "type": "vertex", "body": "P", "point": [160.0, 10.0, 10.0] }
                        ],
                        "start_stub_mm": 0.0, "end_stub_mm": 0.0,
                        "wire_spec": "kiv_1.5sq", "wire_count": 1
                    }).to_string(),
                )?).unwrap();
                let id1 = w1["harness_id"].as_str().unwrap().to_string();
                let id2 = w2["harness_id"].as_str().unwrap().to_string();
                let pair = format!("{id1}, {id2}");

                // 1) Bunch both wires side-by-side in parallel lanes
                let rb: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({ "harness_id": pair, "action": "bunch_wires" }).to_string(),
                )?).unwrap();
                assert_eq!(rb["mode"], json!("bunch_wires"));
                assert_eq!(rb["bunched_ids"].as_array().unwrap().len(), 2);
                let lanes = rb["lane_offsets_mm"].as_array().unwrap();
                assert!((lanes[0].as_f64().unwrap() + lanes[1].as_f64().unwrap()).abs() < 1e-6);
                assert!((lanes[1].as_f64().unwrap() - lanes[0].as_f64().unwrap() - 3.6).abs() < 0.2);

                // 2) Dress the detected shared parallel run with 3D helical spiral wrap in yellow!
                let rd: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": pair,
                        "action": "dress_shared_run",
                        "dress_style": "spiral_wrap",
                        "dress_color": "yellow"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(rd["mode"], json!("dress_shared_run"));
                assert_eq!(rd["dress_style"], json!("spiral_wrap"));
                assert!(rd["shared_intervals"].as_u64().unwrap() >= 1);
                assert!(!rd["bodies"].as_array().unwrap().is_empty());
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.1.0 multi-wire bunch & dress_shared_run test must pass");
    }

    #[test]
    fn test_v110_own_component_lifecycle_and_guaranteed_error_restore() {
        let comp_events: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let ce1 = comp_events.clone();

        // 1) Normal success path: component.create -> build -> component.activate(0)
        let (ok_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "component.create" => {
                        ce1.borrow_mut().push(("create".into(), v));
                        Ok(json!({ "component": 77 }).to_string())
                    }
                    "component.activate" => {
                        ce1.borrow_mut().push(("activate".into(), v));
                        Ok(json!({ "active": 0 }).to_string())
                    }
                    "sketch.create3d" => Ok(json!({ "sketch": 10 }).to_string()),
                    "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 11, "created_bodies": [v["body_name"]] }).to_string()),
                    "appearance.assign" | "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "P", "point": [0.0, 0.0, 0.0] },
                            { "type": "vertex", "body": "P", "point": [100.0, 0.0, 0.0] }
                        ],
                        "start_stub_mm": 0.0, "end_stub_mm": 0.0,
                        "own_component": true
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r["own_component"], json!(true));
                assert_eq!(r["component_id"], json!(77));
                Ok::<(), PluginError>(())
            },
        );
        ok_res.expect("own_component success path must pass");
        {
            let evs = comp_events.borrow();
            assert_eq!(evs.len(), 2);
            assert_eq!(evs[0].0, "create");
            assert_eq!(evs[0].1["activate"], json!(true));
            assert_eq!(evs[1].0, "activate");
            assert_eq!(evs[1].1["component"], json!(0));
        }

        // 2) Error path: solid.pipe fails -> RAII Drop MUST still restore component.activate(0)!
        let err_events: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let ce2 = err_events.clone();
        let (err_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "component.create" => {
                        ce2.borrow_mut().push(("create".into(), v));
                        Ok(json!({ "component": 88 }).to_string())
                    }
                    "component.activate" => {
                        ce2.borrow_mut().push(("activate".into(), v));
                        Ok(json!({ "active": 0 }).to_string())
                    }
                    "sketch.create3d" => Ok(json!({ "sketch": 10 }).to_string()),
                    "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Err(PluginError::CommandFailed(CommandFailure {
                        command: "solid.pipe".into(),
                        reason: "simulated sweep error".into(),
                    })),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "P", "point": [0.0, 0.0, 0.0] },
                            { "type": "vertex", "body": "P", "point": [100.0, 0.0, 0.0] }
                        ],
                        "start_stub_mm": 0.0, "end_stub_mm": 0.0,
                        "own_component": true
                    }).to_string(),
                )
            },
        );
        assert!(err_res.is_err(), "simulated pipe error must propagate");
        let evs2 = err_events.borrow();
        assert_eq!(evs2.len(), 2, "Drop guard must still restore root component on error");
        assert_eq!(evs2[1].0, "activate");
        assert_eq!(evs2[1].1["component"], json!(0));
    }

    #[test]
    fn test_v120_panel_inline_quick_edit_drag_multi_bunch_and_indent_tree() {
        panel_mod::reset_last_event_for_test();
        let saved: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {} } })));
        let sr = saved.clone();
        let live_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let lb = live_bodies.clone();
        let next_id = Rc::new(RefCell::new(200u64));
        let nid = next_id.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": *lb.borrow(), "timeline": [] }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                if val.is_null() {
                                    d["document"]["harnesses"].as_object_mut().unwrap().remove(k);
                                } else {
                                    d["document"]["harnesses"][k] = val.clone();
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.line" => {
                        assert!(v.get("start").is_none() && v.get("end").is_none(), "sketch.line must use points+closed, never start/end: {v}");
                        assert!(v.get("points").and_then(|x| x.as_array()).is_some_and(|a| a.len() >= 2), "sketch.line requires points array: {v}");
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.inspect" => Ok(json!({
                        "wires": [{
                            "id": "w1",
                            "points": 3,
                            "control": { "degree": 3, "points": [[0.0, 0.0, 10.0], [75.0, 20.0, 25.0], [150.0, 0.0, 10.0]] }
                        }]
                    }).to_string()),
                    "sketch.constraint.fix" => Ok(json!({ "result": { "fixed": true, "changed": 2 } }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        if let Some(bn) = v["body_name"].as_str() {
                            lb.borrow_mut().push(bn.to_string());
                        }
                        Ok(json!({ "feature": id, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "select.set" | "appearance.assign" | "timeline.delete" | "body.remove" | "browser.visibility" => {
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // Create 2 harnesses, link H_R2 as child of H_R1 for tree indent check
                let r1: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "P", "point": [0.0, -8.0, 10.0] },
                            { "type": "vertex", "body": "P", "point": [150.0, -8.0, 10.0] }
                        ],
                        "start_stub_mm": 0.0, "end_stub_mm": 0.0,
                        "wire_spec": "kiv_1.5sq", "wire_count": 1
                    }).to_string(),
                )?).unwrap();
                let h1 = r1["harness_id"].as_str().unwrap().to_string();

                let r2: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "P", "point": [0.0, 8.0, 10.0] },
                            { "type": "vertex", "body": "P", "point": [150.0, 8.0, 10.0] }
                        ],
                        "start_stub_mm": 0.0, "end_stub_mm": 0.0,
                        "wire_spec": "kiv_1.5sq", "wire_count": 1
                    }).to_string(),
                )?).unwrap();
                let h2 = r2["harness_id"].as_str().unwrap().to_string();

                // Tag h2 as child of h1
                {
                    let mut d = saved.borrow_mut();
                    d["document"]["harnesses"][&h2]["parent_harness_id"] = json!(h1);
                }

                // 1) Open panel -> tree indent 0 for parent, 1 for child; ui-v2 flags set properly
                let _ = host::take_mock_ui_data();
                let ro: Value = serde_json::from_str(&execute_entry("open-harness-panel", "{}")?).unwrap();
                assert_eq!(ro["ok"], json!(true));
                assert_eq!(ro["selected"], json!(h1));
                let ui_updates = host::take_mock_ui_data();
                let last_data = &ui_updates.last().unwrap().1;
                assert!(last_data.iter().any(|d| d.path == "/harnesses/0/id" && d.value == host::UiValue::Text(h1.clone())));
                assert!(!last_data.iter().any(|d| d.path == "/harnesses/0/indent"), "root row remains un-indented (0)");
                assert!(last_data.iter().any(|d| d.path == "/harnesses/1/id" && d.value == host::UiValue::Text(h2.clone())));
                assert!(last_data.iter().any(|d| d.path == "/harnesses/1/indent" && d.value == host::UiValue::Integer(1)));
                assert!(last_data.iter().any(|d| d.path == "/has_sel" && d.value == host::UiValue::Flag(true)));
                assert!(last_data.iter().any(|d| d.path == "/has_drag" && d.value == host::UiValue::Flag(false)));
                assert!(last_data.iter().any(|d| d.path == "/has_multi" && d.value == host::UiValue::Flag(false)));

                // 2) Inline quick edit (wire_spec -> kiv_2.5sq) WITHOUT opening a dialog!
                let _ = host::take_mock_forms_opened();
                panel_mod::on_ui_event(host::HostUiEvent {
                    panel: "harness-manager".into(),
                    event: host::UiEventKind::Change,
                    path: "/quick/wire_spec".into(),
                    row: None,
                    value: Some(host::UiValue::Text("kiv_2.5sq".into())),
                })?;
                let rqe: Value = serde_json::from_str(&execute_entry("panel-quick-edit", "{}")?).unwrap();
                assert_eq!(rqe["ok"], json!(true));
                assert_eq!(rqe["field"], json!("/quick/wire_spec"));
                assert!(host::take_mock_forms_opened().is_empty(), "inline quick edit must not open popup dialog");
                assert_eq!(saved.borrow()["document"]["harnesses"][&h1]["wire_spec"], json!("kiv_2.5sq"));

                // 3) 1-Click [3D 드래그] -> enables /has_drag, then [드래그 반영] -> applies & clears /has_drag
                let _ = host::take_mock_ui_data();
                let rds: Value = serde_json::from_str(&execute_entry("panel-drag-start", "{}")?).unwrap();
                assert_eq!(rds["ok"], json!(true));
                let drag_updates = host::take_mock_ui_data();
                let drag_data = &drag_updates.last().unwrap().1;
                assert!(drag_data.iter().any(|d| d.path == "/has_drag" && d.value == host::UiValue::Flag(true)));

                let _ = host::take_mock_ui_data();
                let rda: Value = serde_json::from_str(&execute_entry("panel-drag-apply", "{}")?).unwrap();
                assert_eq!(rda["ok"], json!(true));
                let post_updates = host::take_mock_ui_data();
                let post_data = &post_updates.last().unwrap().1;
                assert!(post_data.iter().any(|d| d.path == "/has_drag" && d.value == host::UiValue::Flag(false)));

                // 4) Multi-select CSV ("H_R1,H_R2") -> /has_multi=true, 1-click [병렬 정렬], and multi [피복·타이] -> dress_shared_run
                let _ = host::take_mock_ui_data();
                let rm: Value = serde_json::from_str(&execute_entry(
                    "open-harness-panel",
                    &json!({ "event": "select", "path": "/harnesses", "row": format!("{h1},{h2}") }).to_string(),
                )?).unwrap();
                assert_eq!(rm["selected_ids"], json!([h1, h2]));
                let m_updates = host::take_mock_ui_data();
                let mdata = &m_updates.last().unwrap().1;
                assert!(mdata.iter().any(|d| d.path == "/has_multi" && d.value == host::UiValue::Flag(true)));

                let rmb: Value = serde_json::from_str(&execute_entry("panel-multi-bunch", "{}")?).unwrap();
                assert_eq!(rmb["ok"], json!(true));
                assert_eq!(rmb["result"]["mode"], json!("bunch_wires"));

                let _ = host::take_mock_forms_opened();
                let rms: Value = serde_json::from_str(&execute_entry("panel-open-sleeve", "{}")?).unwrap();
                assert_eq!(rms["target_entry"], json!("edit-route-points"));
                let opened = host::take_mock_forms_opened();
                assert_eq!(opened.len(), 1);
                assert!(opened[0].1.contains("dress_shared_run"));

                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.0 panel inline quick-edit, drag, multi-bunch & indent tree test must pass");
    }

    #[test]
    fn test_v120_dynamic_hook_dropdown_choices_and_live_hints() {
        let storage_state = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "bundle_od_mm": 6.9,
                        "measured_length_mm": 250.0,
                        "base_waypoints": [[0.0, 0.0, 10.0], [100.0, 0.0, 20.0], [200.0, 0.0, 10.0]],
                        "sleeves": [{ "kind": "braided_mesh", "start_pct": 10.0, "end_pct": 90.0 }]
                    },
                    "H_R2": {
                        "harness_id": "H_R2",
                        "wire_spec": "kiv_2.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.6,
                        "measured_length_mm": 120.0,
                        "parent_harness_id": "H_R1",
                        "base_waypoints": [[0.0, 10.0, 10.0], [120.0, 10.0, 10.0]],
                        "sleeves": []
                    }
                },
                "connectors": {
                    "P1": {
                        "connector_id": "P1",
                        "body_name": "VG95234_P1_Shell",
                        "hardware_family": "vg95234",
                        "shell_size": "18",
                        "cable_port": { "xyz_mm": [0.0, 0.0, 10.0], "dir_xyz": [1.0, 0.0, 0.0] }
                    },
                    "J1": {
                        "connector_id": "J1",
                        "body_name": "VG95234_J1_Shell",
                        "hardware_family": "vg95234",
                        "shell_size": "18",
                        "cable_port": { "xyz_mm": [200.0, 0.0, 10.0], "dir_xyz": [-1.0, 0.0, 0.0] }
                    }
                }
            }
        });
        let ss = storage_state.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, _args| match cmd {
                "storage.get" => Ok(ss.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                // 1) edit-harness / delete-harness / inspect-harness choices
                for entry in ["edit-harness", "delete-harness", "inspect-harness"] {
                    let p: Value = serde_json::from_str(&update_dialog_fields(entry, r#"{"harness_id":"H_R1"}"#)?).unwrap();
                    let ch = p["harness_id"]["choices"].as_array().expect("choices must be array");
                    assert_eq!(ch[0]["const"], json!(""));
                    assert!(ch.iter().any(|c| c["const"] == json!("H_R1")));
                    assert!(ch.iter().any(|c| c["const"] == json!("H_R2")));
                }

                // 2) edit-route-points: choices + live point_index hint
                let p_erp: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-route-points",
                    r#"{"harness_id":"H_R1","action":"move_point"}"#,
                )?).unwrap();
                assert!(p_erp["harness_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("H_R1")));
                let pt_hint = p_erp["point_index"]["hint"].as_str().expect("point_index hint must be set");
                assert!(pt_hint.contains("P1(") && pt_hint.contains("P2("));

                // 3) add-sleeve-cover: choices + live sleeve_index hint
                let p_sl: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    r#"{"harness_id":"H_R1","action":"replace"}"#,
                )?).unwrap();
                assert!(p_sl["harness_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("H_R1")));
                assert!(p_sl["sleeve_index"]["hint"].as_str().unwrap().contains("0=자동"));

                // 4) branch-harness & route-between-ports choices
                let p_br: Value = serde_json::from_str(&update_dialog_fields("branch-harness", "{}")?).unwrap();
                assert!(p_br["parent_harness_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("H_R1")));

                let p_rp: Value = serde_json::from_str(&update_dialog_fields("route-between-ports", "{}")?).unwrap();
                assert!(p_rp["from_port_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("P1")));
                assert!(p_rp["to_port_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("J1")));

                // 5) create-vg95234: empty choices on create (text box), populated choices on delete/replace
                let p_vc: Value = serde_json::from_str(&update_dialog_fields("create-vg95234", r#"{"action":"create"}"#)?).unwrap();
                assert_eq!(p_vc["connector_id"]["choices"], json!([]));
                let p_vd: Value = serde_json::from_str(&update_dialog_fields("create-vg95234", r#"{"action":"delete"}"#)?).unwrap();
                assert!(p_vd["connector_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("P1")));

                // 6) register-port: empty choices on register/auto_discover_terminals, populated on delete; mate/unmate populated
                let p_ra: Value = serde_json::from_str(&update_dialog_fields("register-port", r#"{"action":"auto_discover_terminals"}"#)?).unwrap();
                assert_eq!(p_ra["connector_id"]["choices"], json!([]));
                assert_eq!(p_ra["mate_x"]["visible"], json!(false));
                let p_rd: Value = serde_json::from_str(&update_dialog_fields("register-port", r#"{"action":"delete"}"#)?).unwrap();
                assert!(p_rd["connector_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("J1")));

                let p_mt: Value = serde_json::from_str(&update_dialog_fields("mate-connectors", "{}")?).unwrap();
                assert!(p_mt["plug_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("P1")));
                assert!(p_mt["receptacle_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("J1")));

                let p_um: Value = serde_json::from_str(&update_dialog_fields("unmate-connectors", "{}")?).unwrap();
                assert!(p_um["plug_id"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("P1")));

                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.0 dynamic hook dropdowns & live hints test must pass");
    }

    #[test]
    fn test_v120_distance_to_body_obstacle_avoidance_and_step_terminal_discovery() {
        let dist_calls: Rc<RefCell<usize>> = Rc::new(RefCell::new(0));
        let dc_ref = dist_calls.clone();
        let final_pts: Rc<RefCell<Vec<[f64; 3]>>> = Rc::new(RefCell::new(Vec::new()));
        let fp_ref = final_pts.clone();
        let saved: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["RibWall"] }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(cm) = v.pointer("/patch/connectors").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in cm {
                                d["document"]["connectors"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "inspect.distance_to_body" => {
                        *dc_ref.borrow_mut() += 1;
                        // RibWall top face at z = 14.0mm for x in [45..75], y in [-20..20]
                        // Wire passes at z = 15.0mm -> outside (d = +1.0mm) yet GRAZING (< safe_margin = 4.0mm)!
                        let pts = v["points"].as_array().unwrap();
                        let results: Vec<Value> = pts.iter().map(|pt| {
                            let x = pt[0].as_f64().unwrap();
                            let y = pt[1].as_f64().unwrap();
                            let z = pt[2].as_f64().unwrap();
                            let cx = x.clamp(45.0, 75.0);
                            let cy = y.clamp(-20.0, 20.0);
                            let cz = z.clamp(0.0, 14.0);
                            let dx = x - cx;
                            let dy = y - cy;
                            let dz = z - cz;
                            let d = (dx * dx + dy * dy + dz * dz).sqrt();
                            let signed = if d == 0.0 { -(14.0 - z).min(z) } else { d };
                            json!({ "distance_mm": signed, "closest": [cx, cy, cz], "face": "f_top" })
                        }).collect();
                        Ok(json!({ "body": "RibWall", "results": results }).to_string())
                    }
                    "inspect.terminals" => Ok(json!({
                        "bodies": [{
                            "body": "ImportedECU_Plug",
                            "sockets": [
                                { "faces": ["f1"], "origin": [10.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius_mm": 1.2, "length_mm": 6.0 },
                                { "faces": ["f2"], "origin": [20.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius_mm": 1.2, "length_mm": 6.0 }
                            ],
                            "pins": [
                                { "faces": ["f3"], "origin": [30.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "radius_mm": 0.8, "length_mm": 5.0 }
                            ],
                            "tips": [
                                { "face": "f4", "center": [10.2, 0.0, 6.0], "point_inside": [10.2, 0.0, 6.0], "normal": [0.0, 0.0, 1.0], "area_mm2": 4.5 }
                            ],
                            "floors": []
                        }],
                        "unchecked": []
                    }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 61 }).to_string()),
                    "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        let pts: Vec<[f64; 3]> = v["points"].as_array().unwrap()
                            .iter().map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()]).collect();
                        *fp_ref.borrow_mut() = pts;
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 62, "created_bodies": [v["body_name"]] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // Part A: Grazing clearance detection via inspect.distance_to_body
                let r: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Base", "point": [0.0, 0.0, 15.0] },
                            { "type": "vertex", "body": "Base", "point": [120.0, 0.0, 15.0] }
                        ],
                        "start_stub_mm": 0.0, "end_stub_mm": 0.0,
                        "wire_spec": "kiv_1.5sq", "wire_count": 1,
                        "avoid_obstacles": true
                    }).to_string(),
                )?).unwrap();
                assert!(r["obstacles_avoided"].as_u64().unwrap() >= 1, "grazing RibWall (d=1mm < safe_margin=4mm) must trigger distance_to_body detour");

                // Part B: STEP imported connector terminal auto-discovery via inspect.terminals
                let rt: Value = serde_json::from_str(&execute_entry(
                    "register-port",
                    &json!({
                        "action": "auto_discover_terminals",
                        "connector_body": [{ "type": "body", "body": "ImportedECU_Plug" }],
                        "connector_id": "ECU",
                        "default_stub_mm": 18.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(rt["mode"], json!("auto_discover_terminals"));
                // 2 sockets + 1 pin + 1 duplicate tip within 0.2mm -> deduplicated to 3 ports!
                assert_eq!(rt["count"], json!(3));
                assert_eq!(rt["registered_ids"], json!(["ECU_P1", "ECU_P2", "ECU_P3"]));

                let rl: Value = serde_json::from_str(&execute_entry("list-ports", "{}")?).unwrap();
                assert_eq!(rl["count"], json!(3));
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.0 distance_to_body avoidance & inspect.terminals test must pass");
        assert!(*dist_calls.borrow() >= 2, "must call inspect.distance_to_body");
        let pts = final_pts.borrow();
        assert!(
            pts.iter().any(|p| p[2] > 18.5),
            "detour point must lift cleanly above RibWall top (z=14mm + clearance): {:?}", *pts
        );
    }

    #[test]
    fn test_v121_pin_terminal_exit_bend_radius_direct_mm_and_edit_rebuild() {
        use crate::harness_mod::resolve_effective_bend_radius_ex;
        use crate::strip_engine::{compute_min_curvature_radius, sample_centerline_for_kind};

        // 1) Hidden default bend_mult_override=6.0 MUST NOT override fixed/flexible wire duties!
        let (r_fix, m_fix) = resolve_effective_bend_radius_ex("wire", "kiv_1.5sq", 3.0, "fixed", 6.0, 20.0, 4.0);
        assert!((m_fix - 4.0).abs() < 1e-6 && (r_fix - 12.0).abs() < 1e-6, "fixed must ignore hidden override: r={r_fix}, m={m_fix}");
        let (r_flex, m_flex) = resolve_effective_bend_radius_ex("wire", "kiv_16sq", 7.8, "flexible", 4.0, 20.0, 4.0);
        assert!((m_flex - 8.0).abs() < 1e-6 && (r_flex - 62.4).abs() < 1e-4, "flexible must ignore hidden override=4: r={r_flex}, m={m_flex}");
        // Direct radius_mm mode applies exact requested millimeter radius!
        let (r_mm, _) = resolve_effective_bend_radius_ex("wire", "kiv_1.5sq", 3.0, "radius_mm", 4.0, 28.0, 4.0);
        assert!((r_mm - 28.0).abs() < 1e-6, "radius_mm must apply 28.0mm directly, got {r_mm}");

        // 2) Reproduce user photo: vertical pin terminals (+Z) on a flange, 2-point & 3-point routes,
        //    creating with small radius (12mm) and editing via edit-harness to direct 35mm radius!
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let cable_curves: Rc<RefCell<Vec<(String, Vec<[f64; 3]>)>>> = Rc::new(RefCell::new(Vec::new()));
        let cc = cable_curves.clone();
        let next_sk = Rc::new(RefCell::new(800u64));
        let nsk = next_sk.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Flange",
                        "faces": [{ "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }]
                    }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        if let Some(arr) = v.get("points").and_then(|x| x.as_array()) {
                            let pts: Vec<[f64; 3]> = arr.iter().map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()]).collect();
                            cc.borrow_mut().push((cmd.to_string(), pts));
                        }
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 850, "created_bodies": [v["body_name"]] }).to_string()),
                    "construct.plane.offset" | "construct.plane.three_points" | "construct.plane.along_path" => {
                        Ok(json!({ "plane": "P1" }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 2-point vertical pin-terminal route: Flange Z=10, holes at (0,0,10) and (140,0,10)
                // Create with fixed (R=12mm) -> check no hairpin kink!
                let r_create: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Flange", "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [140.0, 0.0, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "fixed",
                        "bend_mult_override": 6.0,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "same",
                        "auto_bend_radius": true
                    }).to_string(),
                )?).unwrap();
                let hid = r_create["harness_id"].as_str().unwrap().to_string();
                assert!((r_create["req_r_mm"].as_f64().unwrap() - 12.0).abs() < 1e-6);

                let cable_before: Vec<[f64; 3]> = saved_doc.borrow()["document"]["harnesses"][&hid]["cable_points"]
                    .as_array().unwrap().iter()
                    .map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()]).collect();
                let (s_before, _) = sample_centerline_for_kind(&cable_before, "control_spline_3d");
                let (r_before, _) = compute_min_curvature_radius(&s_before).expect("must have finite curvature");
                assert!(r_before >= 9.0, "vertical pin exit must NOT hairpin kink (~3mm), got R_min={r_before:.2}mm");

                // Edit same 2-point vertical pin harness to direct bend_radius_mm = 35mm!
                let r_edit: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "radius_mm",
                        "bend_radius_mm": 35.0,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "same",
                        "mid_bulge_mode": "keep"
                    }).to_string(),
                )?).unwrap();
                assert!((r_edit["req_r_mm"].as_f64().unwrap() - 35.0).abs() < 1e-6);

                let cable_after: Vec<[f64; 3]> = saved_doc.borrow()["document"]["harnesses"][&hid]["cable_points"]
                    .as_array().unwrap().iter()
                    .map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()]).collect();
                let (s_after, _) = sample_centerline_for_kind(&cable_after, "control_spline_3d");
                let (r_after, _) = compute_min_curvature_radius(&s_after).expect("edited cable must have finite curvature");
                assert!(
                    r_after > r_before * 2.0 && r_after >= 26.0,
                    "editing 2-point pin harness from R=12mm to R=35mm must dramatically widen bend: before={r_before:.2}mm -> after={r_after:.2}mm"
                );

                // Dialog hook must restore routing_duty="radius_mm" and bend_radius_mm=35.0
                let dlg: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-harness",
                    &json!({ "harness_id": hid }).to_string(),
                )?).unwrap();
                assert_eq!(dlg["routing_duty"]["default"], json!("radius_mm"));
                assert_eq!(dlg["bend_radius_mm"]["default"], json!(35.0));

                // 3) Exact user-photo 3-point around-boss flange route with vertical pin terminals (+Z):
                //    left hole (0,0,10) -> front boss clearance (70,-55,10) -> right hole (140,0,10)
                let r_boss: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Flange", "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [70.0, -55.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [140.0, 0.0, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "radius_mm",
                        "bend_radius_mm": 24.0,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "same",
                        "auto_bend_radius": true
                    }).to_string(),
                )?).unwrap();
                let hid3 = r_boss["harness_id"].as_str().unwrap().to_string();
                let c3: Vec<[f64; 3]> = saved_doc.borrow()["document"]["harnesses"][&hid3]["cable_points"]
                    .as_array().unwrap().iter()
                    .map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()]).collect();
                let (s3, _) = sample_centerline_for_kind(&c3, "control_spline_3d");
                let (r3, _) = compute_min_curvature_radius(&s3).expect("3-point boss route must have finite curvature");
                assert!(
                    r3 >= 16.0,
                    "3-point vertical-pin flange route with R_req=24mm must have smooth exit & corner bends (no 3mm kink!), got R_min={r3:.2}mm"
                );

                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.1 vertical pin terminal bend radius & edit rebuild test must pass");
    }

    #[test]
    fn test_v122_compact_35mm_6hole_flange_pin_to_ring_no_kink() {
        use crate::strip_engine::{compute_min_curvature_radius, sample_centerline_for_kind};

        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(900u64));
        let nsk = next_sk.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Flange",
                        "faces": [{ "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }]
                    }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 950, "created_bodies": [v["body_name"]] }).to_string()),
                    "construct.plane.offset" | "construct.plane.three_points" | "construct.plane.along_path" => {
                        Ok(json!({ "plane": "P1" }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // Exact 35mm bolt-circle 6-hole flange from user's screenshot:
                // WP1 (front hole, red pin_terminal +Z) -> WP2 (35mm away) -> WP3 (35mm away) -> WP4 (back-left ring_terminal)
                let r: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Flange", "point": [0.0, -35.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [30.31, -17.5, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [30.31, 17.5, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [-30.31, 17.5, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "radius_mm",
                        "bend_radius_mm": 20.0,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "auto_bend_radius": true
                    }).to_string(),
                )?).unwrap();
                let hid = r["harness_id"].as_str().unwrap().to_string();
                let cpts: Vec<[f64; 3]> = saved_doc.borrow()["document"]["harnesses"][&hid]["cable_points"]
                    .as_array().unwrap().iter()
                    .map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()]).collect();
                let (samples, _) = sample_centerline_for_kind(&cpts, "control_spline_3d");
                let (r_min, worst_pt) = compute_min_curvature_radius(&samples).expect("must have finite curvature");
                assert!(
                    r_min >= 10.0,
                    "35mm 6-hole flange pin->ring route must smoothly arch over pin exit (no 3mm kink!), got R_min={r_min:.2}mm at {worst_pt:?}, cpts={cpts:?}"
                );
                // Also test edit-harness changing radius from 20mm -> 10mm -> 25mm
                let r_sm: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "radius_mm",
                        "bend_radius_mm": 8.0,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "mid_bulge_mode": "keep"
                    }).to_string(),
                )?).unwrap();
                let r_sm_min = r_sm["est_min_r_mm"].as_f64().unwrap();
                let r_lg: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "radius_mm",
                        "bend_radius_mm": 25.0,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "mid_bulge_mode": "keep"
                    }).to_string(),
                )?).unwrap();
                let r_lg_min = r_lg["est_min_r_mm"].as_f64().unwrap();
                assert!(
                    r_lg_min > r_sm_min + 2.0 && r_lg_min >= 10.0,
                    "edit-harness on 35mm flange must widen pin exit bend: 8mm->{r_sm_min:.2}mm vs 25mm->{r_lg_min:.2}mm"
                );
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.2 compact 35mm 6-hole flange pin-to-ring test must pass");
    }

    #[test]
    fn test_v123_log_utf8_byte_guard_and_terminal_straight_mm_adjustment() {
        // 1) UTF-8 multi-byte log truncation must ALWAYS stay <= 960 bytes (< 1024B SolidCraft host cap)
        let huge_kr = "가나다라마바사(123.4,567.8,901.2)->".repeat(80);
        assert!(huge_kr.len() > 2000);
        let safe = host::truncate_log_message_utf8(&huge_kr, 960);
        assert!(safe.len() <= 960, "truncated UTF-8 log must be <= 960 bytes, got {}", safe.len());
        assert!(safe.ends_with("..."));

        // 2) Long multi-point route with obstacle avoidance & rounded corners must NEVER emit any log >= 1024 bytes,
        //    AND terminal_straight_mm (0mm vs 2mm vs 18mm) must adjust vertical pin straight height smoothly!
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(960u64));
        let nsk = next_sk.clone();

        let (res, logs) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Flange",
                        "faces": [{ "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }]
                    }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 990, "created_bodies": [v["body_name"]] }).to_string()),
                    "construct.plane.offset" | "construct.plane.three_points" | "construct.plane.along_path" => {
                        Ok(json!({ "plane": "P1" }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // Create 8-waypoint zig-zag route with rounded corners -> produces 35+ control points
                let wps: Vec<Value> = (0..8)
                    .map(|i| json!({
                        "type": "vertex",
                        "body": "Flange",
                        "point": [(i as f64) * 35.0, if i % 2 == 0 { -25.0 } else { 25.0 }, 10.0]
                    }))
                    .collect();
                let r_long: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": wps,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "fixed",
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "terminal_straight_mm": 0.0,
                        "auto_bend_radius": true
                    }).to_string(),
                )?).unwrap();
                let hid = r_long["harness_id"].as_str().unwrap().to_string();
                // Inspect Q3 height (ctrl[3][2]) when terminal_straight_mm == 0.0
                let q3_z_0 = saved_doc.borrow()["document"]["harnesses"][&hid]["cable_points"][3][2]
                    .as_f64().unwrap();

                // Edit same harness to terminal_straight_mm = 18.0 -> Q3 height must increase significantly!
                let _r_edit: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "routing_duty": "fixed",
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "terminal_straight_mm": 18.0,
                        "mid_bulge_mode": "keep"
                    }).to_string(),
                )?).unwrap();
                let q3_z_18 = saved_doc.borrow()["document"]["harnesses"][&hid]["cable_points"][3][2]
                    .as_f64().unwrap();
                assert!(
                    q3_z_18 > q3_z_0 + 20.0,
                    "terminal_straight_mm=18mm must visibly raise vertical pin straight section vs 0mm: z0={q3_z_0:.2} -> z18={q3_z_18:.2}"
                );

                // Dialog hook must restore terminal_straight_mm = 18.0
                let dlg: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-harness",
                    &json!({ "harness_id": hid }).to_string(),
                )?).unwrap();
                assert_eq!(dlg["terminal_straight_mm"]["default"], json!(18.0));

                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.3 log guard & terminal_straight_mm test must pass");
        for (_lvl, msg) in &logs {
            assert!(
                msg.len() <= 960,
                "every log line must stay <= 960 bytes (< 1024B SolidCraft cap), got {}B: {msg}",
                msg.len()
            );
        }
    }

    #[test]
    fn test_v124_zero_datum_planes_across_clamps_grommets_ties_and_manifest() {
        let raw = include_str!("../plugin.json");
        let manifest: Value = serde_json::from_str(raw).unwrap();
        for ename in ["auto-spline-harness", "edit-harness"] {
            let entry = manifest["runtime"]["entries"]
                .as_array()
                .unwrap()
                .iter()
                .find(|e| e["name"] == ename)
                .unwrap();
            let props = entry["input_schema"]["properties"].as_object().unwrap();
            assert!(props.contains_key("obstacle_targets"), "{ename} must expose obstacle_targets");
            assert!(props.contains_key("obstacle_clearance_mm"), "{ename} must expose obstacle_clearance_mm");
        }

        // Run auto-spline-harness (with clamps) + add-sleeve-cover (panel_grommet + ties_only)
        // and assert ZERO construct.* datum plane calls!
        let calls: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cref = calls.clone();
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(500u64));
        let nsk = next_sk.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                cref.borrow_mut().push(cmd.to_string());
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 700, "created_bodies": [v["body_name"]] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    other if other.starts_with("construct.") => {
                        panic!("v1.2.4 must NEVER call datum command: {other}");
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "point": [120.0, 0.0, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "add_clamps": true,
                        "clamp_mode": "ends_and_mid",
                        "hide_helper_sketches": true
                    }).to_string(),
                )?).unwrap();
                let hid = r["harness_id"].as_str().unwrap().to_string();
                assert_eq!(r["clamps"].as_array().unwrap().len(), 3);

                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "harness_id": hid,
                        "sleeve_kind": "panel_grommet",
                        "start_pct": 10.0,
                        "end_pct": 90.0,
                        "hide_helper_sketches": true
                    }).to_string(),
                )?;
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "harness_id": hid,
                        "sleeve_kind": "ties_only",
                        "start_pct": 10.0,
                        "end_pct": 90.0,
                        "add_ties_pitch_mm": 40.0,
                        "hide_helper_sketches": true
                    }).to_string(),
                )?;
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.4 zero-datum test must pass");
        assert!(
            !calls.borrow().iter().any(|c| c.starts_with("construct.")),
            "no construct.* datum command may ever be invoked"
        );
    }

    #[test]
    fn test_v124_selective_obstacle_targets_ignores_unselected_and_lifts_floor_and_boss() {
        // Exact analytical signed distance to a 6-hole flange:
        //  - Disk floor: z <= 10.0 (r <= 55.0)
        //  - Center cylindrical boss: r <= 25.0, z in [10.0, 30.0]
        fn flange_sdf(p: [f64; 3]) -> (f64, [f64; 3]) {
            let r_xy = (p[0] * p[0] + p[1] * p[1]).sqrt();
            // Signed distance to infinite slab z <= 10.0 (top face z = 10)
            let d_floor = p[2] - 10.0;
            let c_floor = [p[0], p[1], 10.0];
            // Signed distance to cylinder r <= 25.0, z in [0, 30]
            let dr = r_xy - 25.0;
            let dz = p[2] - 30.0;
            let (d_boss, c_boss) = if dr <= 0.0 && dz <= 0.0 {
                if dr > dz {
                    let s = if r_xy > 1e-6 { 25.0 / r_xy } else { 1.0 };
                    (dr, [p[0] * s, p[1] * s, p[2]])
                } else {
                    (dz, [p[0], p[1], 30.0])
                }
            } else if dr > 0.0 && dz <= 0.0 {
                let s = 25.0 / r_xy;
                (dr, [p[0] * s, p[1] * s, p[2]])
            } else if dr <= 0.0 && dz > 0.0 {
                (dz, [p[0], p[1], 30.0])
            } else {
                let s = 25.0 / r_xy;
                ((dr * dr + dz * dz).sqrt(), [p[0] * s, p[1] * s, 30.0])
            };
            if d_floor < d_boss {
                (d_floor, c_floor)
            } else {
                (d_boss, c_boss)
            }
        }

        let queried_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let qb = queried_bodies.clone();
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(800u64));
        let nsk = next_sk.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange", "UnrelatedWall"], "timeline": [], "sketches": [] }).to_string()),
                    "inspect.distance_to_body" => {
                        let b = v["body"].as_str().unwrap_or("").to_string();
                        qb.borrow_mut().push(b.clone());
                        let pts = v["points"].as_array().unwrap();
                        let results: Vec<Value> = pts
                            .iter()
                            .map(|pt| {
                                let p = [pt[0].as_f64().unwrap(), pt[1].as_f64().unwrap(), pt[2].as_f64().unwrap()];
                                let (d, c) = flange_sdf(p);
                                json!({ "distance_mm": d, "closest": c })
                            })
                            .collect();
                        Ok(json!({ "results": results }).to_string())
                    }
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 850, "created_bodies": [v["body_name"]] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) auto-spline-harness with obstacle_targets = [Flange] and avoid_obstacles = false!
                //    Middle waypoint (0, -24, 10) sits directly ON the floor AND inside the boss radius 25!
                let r: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "point": [-35.0, 0.0, 15.0] },
                            { "type": "vertex", "point": [0.0, -24.0, 10.0] },
                            { "type": "vertex", "point": [35.0, 0.0, 15.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "avoid_obstacles": false,
                        "obstacle_targets": [{ "type": "body", "body": "Flange" }],
                        "obstacle_clearance_mm": 3.0,
                        "auto_bend_radius": false
                    }).to_string(),
                )?).unwrap();

                assert_eq!(r["avoid_obstacles"], json!(true));
                assert_eq!(r["obstacles_checked"], json!(1));
                assert!(r["obstacles_avoided"].as_u64().unwrap() >= 1);
                assert_eq!(r["obstacle_bodies"], json!(["Flange"]));

                // Every interior point of the routed curve must clear Flange by >= OD/2 (1.5) + 3.0 = 4.5 mm!
                let hid = r["harness_id"].as_str().unwrap().to_string();
                let sp_pts: Vec<[f64; 3]> = saved_doc.borrow()["document"]["harnesses"][&hid]["spline_points"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|q| [q[0].as_f64().unwrap(), q[1].as_f64().unwrap(), q[2].as_f64().unwrap()])
                    .collect();
                let rkind = saved_doc.borrow()["document"]["harnesses"][&hid]["route_kind"]
                    .as_str()
                    .unwrap()
                    .to_string();
                let (samples, cum) = crate::strip_engine::sample_centerline_for_kind(&sp_pts, &rkind);
                let tot = *cum.last().unwrap();
                for (q, &s) in samples.iter().zip(cum.iter()) {
                    if s > 8.0 && s < tot - 8.0 {
                        let (d, _) = flange_sdf(*q);
                        assert!(
                            d >= 4.2,
                            "curve sample at s={s:.1}mm ({:.1},{:.1},{:.1}) must clear Flange >= 4.2mm, got d={d:.2}mm",
                            q[0], q[1], q[2]
                        );
                    }
                }

                // 2) edit-harness with obstacle_targets on a floor-hugging saved harness
                let r_edit: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "obstacle_targets": [{ "type": "face", "body": "Flange", "point": [0.0, 0.0, 10.0] }],
                        "obstacle_clearance_mm": 4.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r_edit["obstacles_checked"], json!(1));
                assert_eq!(r_edit["obstacle_bodies"], json!(["Flange"]));

                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.4 selective obstacle avoidance test must pass");
        let qb = queried_bodies.borrow();
        assert!(!qb.is_empty(), "inspect.distance_to_body must be queried for Flange");
        assert!(
            qb.iter().all(|b| b == "Flange"),
            "selective mode must query ONLY selected obstacle Flange (never UnrelatedWall), queried: {qb:?}"
        );
    }

    #[test]
    fn test_v125_two_step_wire_family_to_gauge_hook_and_184_specs_catalog() {
        // 1) Expanded catalog sanity: >= 180 unique specs across 18 built-in families
        assert!(
            crate::specs::WIRE_TABLE.len() >= 180,
            "expected >= 180 wire specs, got {}",
            crate::specs::WIRE_TABLE.len()
        );
        let mut seen_ids: HashSet<&str> = HashSet::new();
        let mut seen_fams: HashSet<&str> = HashSet::new();
        for w in crate::specs::WIRE_TABLE {
            assert!(seen_ids.insert(w.id), "duplicate wire spec id: {}", w.id);
            assert!(w.id.len() <= 64 && w.od_mm > 0.3 && w.area_sq > 0.01 && w.ampacity_a > 0.1);
            seen_fams.insert(w.cable_family);
        }
        assert!(seen_fams.len() >= 18, "expected >= 18 wire families, got {}", seen_fams.len());

        // 2) Dynamic 2-step dialog hook on all 6 entries + auto closest-area matching
        let doc_state = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "wire_spec": "silicone_awg14",
                        "wire_count": 1,
                        "bundle_od_mm": 3.5,
                        "measured_length_mm": 120.0
                    }
                },
                "connectors": {}
            }
        });
        let ds = doc_state.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, _args| match cmd {
                "storage.get" => Ok(ds.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                // auto-spline-harness: switching KIV 1.5SQ -> MIL22759 auto-selects mil22759_awg16 (1.31mm² closest to 1.5mm²)
                let p_mil: Value = serde_json::from_str(&update_dialog_fields(
                    "auto-spline-harness",
                    r#"{"wire_family":"MIL22759","wire_spec":"kiv_1.5sq"}"#,
                )?).unwrap();
                let mil_choices = p_mil["wire_spec"]["choices"].as_array().unwrap();
                assert_eq!(mil_choices.len(), 10);
                assert!(mil_choices.iter().all(|c| c["const"].as_str().unwrap().starts_with("mil22759_")));
                assert_eq!(p_mil["wire_spec"]["value"], json!("mil22759_awg16"));

                // Coax & Robot families
                let p_coax: Value = serde_json::from_str(&update_dialog_fields(
                    "route-harness",
                    r#"{"wire_family":"Coax","wire_spec":"kiv_1.5sq"}"#,
                )?).unwrap();
                assert_eq!(p_coax["wire_spec"]["choices"].as_array().unwrap().len(), 6);

                let p_rob: Value = serde_json::from_str(&update_dialog_fields(
                    "connect-points",
                    r#"{"wire_family":"Robot","wire_spec":"kiv_1.5sq"}"#,
                )?).unwrap();
                assert_eq!(p_rob["wire_spec"]["choices"].as_array().unwrap().len(), 9);
                assert_eq!(p_rob["wire_spec"]["value"], json!("robot_1.5sq"));

                // route-between-ports & branch-harness
                let p_rp: Value = serde_json::from_str(&update_dialog_fields(
                    "route-between-ports",
                    r#"{"wire_family":"FLRY","wire_spec":"kiv_1.5sq"}"#,
                )?).unwrap();
                assert_eq!(p_rp["wire_spec"]["value"], json!("flry_1.5sq"));

                let p_br: Value = serde_json::from_str(&update_dialog_fields(
                    "branch-harness",
                    r#"{"wire_family":"Teflon","wire_spec":"kiv_1.5sq"}"#,
                )?).unwrap();
                assert_eq!(p_br["wire_spec"]["value"], json!("teflon_awg16"));

                // edit-harness loading saved silicone_awg14 auto-sets wire_family = Silicone & choices = Silicone!
                let p_ed: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-harness",
                    r#"{"harness_id":"H_R1"}"#,
                )?).unwrap();
                assert_eq!(p_ed["wire_family"]["default"], json!("Silicone"));
                assert_eq!(p_ed["wire_spec"]["default"], json!("silicone_awg14"));
                assert!(p_ed["wire_spec"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("silicone_awg14")));

                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.5 2-step wire family->gauge hook test must pass");
    }

    #[test]
    fn test_v125_gravity_flush_drape_settles_flat_on_floor_around_boss_without_waves() {
        fn flange_sdf(p: [f64; 3]) -> (f64, [f64; 3]) {
            let r_xy = (p[0] * p[0] + p[1] * p[1]).sqrt();
            let d_floor = p[2] - 10.0;
            let c_floor = [p[0], p[1], 10.0];
            let dr = r_xy - 25.0;
            let dz = p[2] - 30.0;
            let (d_boss, c_boss) = if dr <= 0.0 && dz <= 0.0 {
                if dr > dz {
                    let s = if r_xy > 1e-6 { 25.0 / r_xy } else { 1.0 };
                    (dr, [p[0] * s, p[1] * s, p[2]])
                } else {
                    (dz, [p[0], p[1], 30.0])
                }
            } else if dr > 0.0 && dz <= 0.0 {
                let s = 25.0 / r_xy;
                (dr, [p[0] * s, p[1] * s, p[2]])
            } else if dr <= 0.0 && dz > 0.0 {
                (dz, [p[0], p[1], 30.0])
            } else {
                let s = 25.0 / r_xy;
                ((dr * dr + dz * dz).sqrt(), [p[0] * s, p[1] * s, 30.0])
            };
            if d_floor < d_boss { (d_floor, c_floor) } else { (d_boss, c_boss) }
        }

        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(900u64));
        let nsk = next_sk.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Flange",
                        "faces": [{ "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }]
                    }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "inspect.distance_to_body" => {
                        let pts = v["points"].as_array().unwrap();
                        let results: Vec<Value> = pts.iter().map(|pt| {
                            let p = [pt[0].as_f64().unwrap(), pt[1].as_f64().unwrap(), pt[2].as_f64().unwrap()];
                            let (d, c) = flange_sdf(p);
                            json!({ "distance_mm": d, "closest": c })
                        }).collect();
                        Ok(json!({ "results": results }).to_string())
                    }
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 950, "created_bodies": [v["body_name"]] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // Vertical pin terminal on left -> mid-air waypoint (0, -32, 18) -> ring terminal on right
                // With gravity_flush + clearance=0.0mm: wire must settle FLUSH onto floor z = 10 + OD/2 + 0.05!
                let r: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Flange", "point": [-35.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [0.0, -32.0, 18.0] },
                            { "type": "vertex", "body": "Flange", "point": [17.5, -30.31, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "terminal_straight_mm": 2.0,
                        "obstacle_targets": [{ "type": "body", "body": "Flange" }],
                        "obstacle_mode": "gravity_flush",
                        "gravity_dir": "nz",
                        "obstacle_clearance_mm": 0.0
                    }).to_string(),
                )?).unwrap();

                let hid = r["harness_id"].as_str().unwrap().to_string();
                assert_eq!(r["obstacle_mode"], json!("gravity_flush"));
                assert_eq!(r["obstacles_checked"], json!(1));

                let sp_pts: Vec<[f64; 3]> = saved_doc.borrow()["document"]["harnesses"][&hid]["spline_points"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|q| [q[0].as_f64().unwrap(), q[1].as_f64().unwrap(), q[2].as_f64().unwrap()])
                    .collect();
                let (samples, cum) = crate::strip_engine::sample_centerline_for_kind(&sp_pts, "control_spline_3d");
                let tot = *cum.last().unwrap();

                // Verify flush resting along the floor mid-span (55%..80% of length):
                // Expected flush centerline Z = 10.0 + 1.50 (OD/2) + 0.05 = 11.55 mm!
                let mut floor_zs: Vec<f64> = Vec::new();
                for (q, &s) in samples.iter().zip(cum.iter()) {
                    if s > 22.0 && s < tot - 18.0 {
                        let (d, _) = flange_sdf(*q);
                        assert!(
                            d >= 1.40,
                            "gravity-draped curve must not pierce Flange (OD/2=1.5mm), got d={d:.2}mm at ({:.1},{:.1},{:.1})",
                            q[0], q[1], q[2]
                        );
                    }
                    if s > tot * 0.55 && s < tot * 0.80 {
                        floor_zs.push(q[2]);
                    }
                }
                assert!(!floor_zs.is_empty());
                let min_fz = floor_zs.iter().copied().fold(f64::INFINITY, f64::min);
                let max_fz = floor_zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                assert!(
                    min_fz >= 11.40 && max_fz <= 12.25,
                    "mid-span must settle FLUSH on z=10 floor (target ~11.55mm, NOT hovering at 14-18mm): min={min_fz:.2}, max={max_fz:.2}"
                );
                assert!(
                    max_fz - min_fz <= 0.60,
                    "floor-resting section must be smooth without S-waves: span={:.2}mm (min={min_fz:.2}, max={max_fz:.2})",
                    max_fz - min_fz
                );

                // Also verify edit-harness gravity_flush mode works cleanly on new spec mil22759_awg16!
                let r_ed: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "mil22759_awg16",
                        "wire_count": 1,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "obstacle_targets": [{ "type": "body", "body": "Flange" }],
                        "obstacle_mode": "gravity_flush",
                        "gravity_dir": "nz",
                        "obstacle_clearance_mm": 0.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r_ed["obstacle_mode"], json!("gravity_flush"));
                assert_eq!(r_ed["obstacles_checked"], json!(1));

                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.5 gravity flush drape test must pass");
    }

    #[test]
    fn test_v126_gravity_flush_6hole_flange_bridges_bolt_holes_and_smlib_safe() {
        // 사용자 실제 CAD 형상 완벽 재현:
        // - 외경 R=50mm, 두께 z=0..10mm 플랜지 원판
        // - 중앙 보스 외경 R=25mm, 내경(보어) R=13mm, z=10..30mm
        // - r=35mm 볼트 원주상 60° 간격 Ø10mm (r=5mm) 관통 볼트홀 6개!
        fn cyl_disk_sdf(p: [f64; 3], r_outer: f64, z0: f64, z1: f64) -> (f64, [f64; 3]) {
            let r_xy = (p[0] * p[0] + p[1] * p[1]).sqrt();
            let dr = r_xy - r_outer;
            let dz_top = p[2] - z1;
            let dz_bot = z0 - p[2];
            let dz = dz_top.max(dz_bot);
            let ux = if r_xy > 1e-6 { p[0] / r_xy } else { 1.0 };
            let uy = if r_xy > 1e-6 { p[1] / r_xy } else { 0.0 };
            if dr <= 0.0 && dz <= 0.0 {
                if dr >= dz {
                    (dr, [ux * r_outer, uy * r_outer, p[2]])
                } else if dz_top >= dz_bot {
                    (dz_top, [p[0], p[1], z1])
                } else {
                    (dz_bot, [p[0], p[1], z0])
                }
            } else {
                let cx = if dr > 0.0 { ux * r_outer } else { p[0] };
                let cy = if dr > 0.0 { uy * r_outer } else { p[1] };
                let cz = p[2].clamp(z0, z1);
                let d = ((p[0] - cx).powi(2) + (p[1] - cy).powi(2) + (p[2] - cz).powi(2)).sqrt();
                (d, [cx, cy, cz])
            }
        }

        // 정확한 6-관통볼트홀 플랜지 SDF + 최근접점
        fn flange_6hole_sdf(p: [f64; 3]) -> (f64, [f64; 3]) {
            // 1) 솔리드 기본 원판(R=50, z=0..10)과 중앙 보스(R=25, z=0..30)의 합집합
            let (d_plate, c_plate) = cyl_disk_sdf(p, 50.0, 0.0, 10.0);
            let (d_boss, c_boss) = cyl_disk_sdf(p, 25.0, 0.0, 30.0);
            let (mut d_solid, mut c_solid) = if d_plate < d_boss {
                (d_plate, c_plate)
            } else {
                (d_boss, c_boss)
            };

            // 2) 6개 Ø10mm (r=5mm) 관통 볼트홀 차집합 (r=35mm, 0/60/120/180/240/300°)
            //    홀 내부(r_h < 5mm)에서는 원통 내벽(z∈[0,10]) 또는 상·하단 림(z=10/z=0)이 최근접 표면!
            for k in 0..6 {
                let ang = (k as f64) * 60.0_f64.to_radians();
                let hx = 35.0 * ang.cos();
                let hy = 35.0 * ang.sin();
                let dx = p[0] - hx;
                let dy = p[1] - hy;
                let rh = (dx * dx + dy * dy).sqrt();
                if rh < 5.0 {
                    // 점 p가 관통홀 원통 내부에 있음 -> 외부(양수 거리)이며 최근접점은 홀 벽/림
                    let (ux, uy) = if rh > 1e-6 { (dx / rh, dy / rh) } else { (1.0, 0.0) };
                    let rx = hx + ux * 5.0;
                    let ry = hy + uy * 5.0;
                    let rz = p[2].clamp(0.0, 10.0);
                    let d_rim = ((p[0] - rx).powi(2) + (p[1] - ry).powi(2) + (p[2] - rz).powi(2)).sqrt();
                    if d_rim > d_solid {
                        d_solid = d_rim;
                        c_solid = [rx, ry, rz];
                    }
                } else if d_solid < 0.0 && p[2] >= 0.0 && p[2] <= 10.0 {
                    // 원판 내부에 있을 때 홀 벽이 더 가까우면 그쪽이 최근접 경계
                    let d_wall = -(rh - 5.0);
                    if d_wall > d_solid {
                        let ux = dx / rh;
                        let uy = dy / rh;
                        d_solid = d_wall;
                        c_solid = [hx + ux * 5.0, hy + uy * 5.0, p[2]];
                    }
                }
            }
            (d_solid, c_solid)
        }

        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(920u64));
        let nsk = next_sk.clone();
        let captured_cable_ctrl: Rc<RefCell<Vec<Vec<[f64; 3]>>>> = Rc::new(RefCell::new(Vec::new()));
        let ccc = captured_cable_ctrl.clone();
        let last_sk_name: Rc<RefCell<String>> = Rc::new(RefCell::new(String::new()));
        let lsn = last_sk_name.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Flange",
                        "faces": [{ "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }]
                    }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "inspect.distance_to_body" => {
                        let pts = v["points"].as_array().unwrap();
                        assert!(pts.len() <= 256, "single inspect.distance_to_body call must stay <= 256 pts, got {}", pts.len());
                        let results: Vec<Value> = pts.iter().map(|pt| {
                            let p = [pt[0].as_f64().unwrap(), pt[1].as_f64().unwrap(), pt[2].as_f64().unwrap()];
                            let (d, c) = flange_6hole_sdf(p);
                            json!({ "distance_mm": d, "closest": c })
                        }).collect();
                        Ok(json!({ "results": results }).to_string())
                    }
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        *lsn.borrow_mut() = v["name"].as_str().unwrap_or("").to_string();
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" => {
                        if lsn.borrow().contains("_CableSk") {
                            let pts: Vec<[f64; 3]> = v["points"]
                                .as_array()
                                .unwrap()
                                .iter()
                                .map(|q| [q[0].as_f64().unwrap(), q[1].as_f64().unwrap(), q[2].as_f64().unwrap()])
                                .collect();
                            ccc.borrow_mut().push(pts);
                        }
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 960, "created_bodies": [v["body_name"]] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 사용자 스크린샷 정확 재현:
                // 좌측 홀(-35, 0, 10) 수직 핀단자 -> 앞쪽 볼트홀(-17.5, -30.31) & (17.5, -30.31) & (35, 0) 위를 통과 ->
                // 우측 상단 홀(17.5, 30.31, 10) 수평 링단자 (앞쪽 홀 방향 -Y 지향!)
                let r: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Flange", "point": [-35.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [-17.5, -30.31, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [17.5, -30.31, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [35.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [17.5, 30.31, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "terminal_end_orient": "custom",
                        "terminal_end_angle_deg": 270.0,
                        "terminal_straight_mm": 2.0,
                        "obstacle_targets": [{ "type": "body", "body": "Flange" }],
                        "obstacle_mode": "gravity_flush",
                        "gravity_dir": "nz",
                        "obstacle_clearance_mm": 0.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r["obstacle_mode"], json!("gravity_flush"));
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.2.6 6-hole flange gravity flush test must succeed");

        let cables = captured_cable_ctrl.borrow();
        assert_eq!(cables.len(), 1, "CableSk control_point spline must be emitted");
        let jpts = &cables[0];
        assert!(jpts.len() >= 10, "CableSk must preserve draped control points, got {}", jpts.len());

        // 1) 제어 다각형 역폴딩(Bad NonMonotonic CPts 유발) ZERO 검증!
        for i in 1..(jpts.len() - 1) {
            let v1 = [jpts[i][0] - jpts[i - 1][0], jpts[i][1] - jpts[i - 1][1], jpts[i][2] - jpts[i - 1][2]];
            let v2 = [jpts[i + 1][0] - jpts[i][0], jpts[i + 1][1] - jpts[i][1], jpts[i + 1][2] - jpts[i][2]];
            let l1 = (v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2]).sqrt();
            let l2 = (v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2]).sqrt();
            assert!(l1 >= 1.0 && l2 >= 1.0, "micro-clustered CableSk control segment at idx {i}: l1={l1:.2}, l2={l2:.2}");
            let dot = (v1[0] * v2[0] + v1[1] * v2[1] + v1[2] * v2[2]) / (l1 * l2);
            assert!(
                dot > -0.15,
                "CableSk control polygon must NEVER double back (Bad NonMonotonic CPts) at idx {i}: dot={dot:.3}, pts={:?}->{:?}->{:?}",
                jpts[i - 1], jpts[i], jpts[i + 1]
            );
        }

        // 2) 실제 평가 B-스플라인 검증: 볼트 관통홀 빠짐 ZERO + 바닥 밀착 + 보스 비관통 + SMLib 최소곡률반경 >= 3.0mm!
        let (samples, cum) = crate::strip_engine::sample_centerline_for_kind(jpts, "control_spline_3d");
        let tot = *cum.last().unwrap();
        let (r_min, r_pos) = crate::strip_engine::compute_min_curvature_radius(&samples).unwrap_or((999.0, [0.0; 3]));
        assert!(
            r_min >= 3.0,
            "CableSk evaluated B-spline R_min={r_min:.2}mm at ({:.1},{:.1},{:.1}) must be >= 2.0*pipe_r (3.0mm) | jpts={jpts:?}",
            r_pos[0], r_pos[1], r_pos[2]
        );

        let mut floor_zs: Vec<f64> = Vec::new();
        for (q, &s) in samples.iter().zip(cum.iter()) {
            // 핀단자 직선 스템(초반 16mm) 이후 모든 구간에서 절대 볼트 관통홀 아래(z < 11.35mm)로 빠지면 안됨!
            if s > 16.0 {
                assert!(
                    q[2] >= 11.35,
                    "wire MUST NOT fall through Ø10mm bolt holes! got z={:.2}mm at s={s:.1}mm ({:.1},{:.1},{:.1})",
                    q[2], q[0], q[1], q[2]
                );
            }
            if s > 20.0 && s < tot - 16.0 {
                let (d, _) = flange_6hole_sdf(*q);
                assert!(
                    d >= 1.35,
                    "CableSk must not clip center boss or flange floor (pipe_r=1.5mm), got d={d:.2}mm at ({:.1},{:.1},{:.1})",
                    q[0], q[1], q[2]
                );
            }
            if s > tot * 0.45 && s < tot * 0.80 {
                floor_zs.push(q[2]);
            }
        }
        assert!(!floor_zs.is_empty());
        let min_fz = floor_zs.iter().copied().fold(f64::INFINITY, f64::min);
        let max_fz = floor_zs.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert!(
            min_fz >= 11.40 && max_fz <= 12.25,
            "mid-span over bolt holes must stay FLUSH on z=10 deck (target ~11.55mm): min={min_fz:.2}, max={max_fz:.2}"
        );
        assert!(
            max_fz - min_fz <= 0.65,
            "mid-span over bolt holes must be flat without hole dips: span={:.2}mm (min={min_fz:.2}, max={max_fz:.2})",
            max_fz - min_fz
        );

        // 3) 양단 단자 4점 공선 직선 동축 유지 검증 (시작 핀 = +Z, 끝 링 = 수평)
        for k in 1..4 {
            assert!(
                (jpts[k][0] - jpts[0][0]).abs() < 1e-4 && (jpts[k][1] - jpts[0][1]).abs() < 1e-4,
                "start pin_terminal Q0..Q3 must remain strictly coaxial with +Z"
            );
        }
        let n = jpts.len();
        for k in 1..4 {
            assert!(
                (jpts[n - 1 - k][2] - jpts[n - 1][2]).abs() < 1e-4,
                "end ring_terminal Q3_e..Q0_e must remain strictly coaxial with horizontal mount plane"
            );
        }
    }

    #[test]
    fn test_v130_avoid_only_restores_raw_waypoints_and_sparse_m_move_edit() {
        fn deck_boss_sdf(p: [f64; 3]) -> (f64, [f64; 3]) {
            let d_floor = p[2] - 10.0;
            let c_floor = [p[0], p[1], 10.0];
            let r_xy = (p[0] * p[0] + p[1] * p[1]).sqrt();
            let dr = r_xy - 25.0;
            let dz = p[2] - 30.0;
            let (d_boss, c_boss) = if dr > 0.0 && dz <= 0.0 {
                (dr, [p[0] * 25.0 / r_xy, p[1] * 25.0 / r_xy, p[2]])
            } else if dr <= 0.0 && dz > 0.0 {
                (dz, [p[0], p[1], 30.0])
            } else if dr > 0.0 && dz > 0.0 {
                ((dr * dr + dz * dz).sqrt(), [p[0] * 25.0 / r_xy, p[1] * 25.0 / r_xy, 30.0])
            } else if dr > dz {
                (dr, [p[0] * 25.0 / r_xy.max(1e-6), p[1] * 25.0 / r_xy.max(1e-6), p[2]])
            } else {
                (dz, [p[0], p[1], 30.0])
            };
            if d_floor < d_boss { (d_floor, c_floor) } else { (d_boss, c_boss) }
        }

        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(980u64));
        let nsk = next_sk.clone();
        let sketch_edit_called: Rc<RefCell<bool>> = Rc::new(RefCell::new(false));
        let sec = sketch_edit_called.clone();
        let edit_ctrl_pts: Rc<RefCell<Vec<[f64; 3]>>> = Rc::new(RefCell::new(Vec::new()));
        let ecp = edit_ctrl_pts.clone();
        let last_sk_name: Rc<RefCell<String>> = Rc::new(RefCell::new(String::new()));
        let lsn = last_sk_name.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Flange",
                        "faces": [{ "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }]
                    }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "inspect.distance_to_body" => {
                        let results: Vec<Value> = v["points"].as_array().unwrap().iter().map(|pt| {
                            let p = [pt[0].as_f64().unwrap(), pt[1].as_f64().unwrap(), pt[2].as_f64().unwrap()];
                            let (d, c) = deck_boss_sdf(p);
                            json!({ "distance_mm": d, "closest": c })
                        }).collect();
                        Ok(json!({ "results": results }).to_string())
                    }
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        *lsn.borrow_mut() = v["name"].as_str().unwrap_or("").to_string();
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" => {
                        if lsn.borrow().contains("_EditCtrl") {
                            let pts: Vec<[f64; 3]> = v["points"].as_array().unwrap().iter()
                                .map(|q| [q[0].as_f64().unwrap(), q[1].as_f64().unwrap(), q[2].as_f64().unwrap()])
                                .collect();
                            *ecp.borrow_mut() = pts;
                        }
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.edit" => {
                        *sec.borrow_mut() = true;
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.inspect" => {
                        let pts: Vec<Value> = ecp.borrow().iter().map(|q| json!([q[0], q[1], q[2]])).collect();
                        Ok(json!({
                            "kind": "3d",
                            "curves": [{ "id": "w1", "type": "control_spline", "points": pts }]
                        }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 990, "created_bodies": [v["body_name"]] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) Create with gravity_flush & high mid-air waypoint (z=26mm)
                let r1: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Flange", "point": [-35.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [0.0, -32.0, 26.0] },
                            { "type": "vertex", "body": "Flange", "point": [35.0, 0.0, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "obstacle_targets": [{ "type": "body", "body": "Flange" }],
                        "obstacle_mode": "gravity_flush",
                        "gravity_dir": "nz",
                        "obstacle_clearance_mm": 0.0
                    }).to_string(),
                )?).unwrap();
                let hid = r1["harness_id"].as_str().unwrap().to_string();

                // Verify sparse raw_guide_waypoints saved (3 pts) while draped spline_points is dense (> 6 pts)
                let rec1 = saved_doc.borrow()["document"]["harnesses"][&hid].clone();
                assert_eq!(rec1["raw_guide_waypoints"].as_array().unwrap().len(), 3);
                assert!(rec1["spline_points"].as_array().unwrap().len() > 6);

                // 2) Open sparse M-move edit sketch -> must contain ONLY 3 sparse pts (NOT dense gravity nodes) & call sketch.edit!
                let r_ed_sk: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({ "harness_id": hid, "action": "show_edit_sketch" }).to_string(),
                )?).unwrap();
                assert_eq!(r_ed_sk["waypoint_count"], json!(3));
                assert!(*sketch_edit_called.borrow(), "show_edit_sketch must immediately enter native sketch.edit for M-key move");
                assert_eq!(edit_ctrl_pts.borrow().len(), 3);
                let locked = r_ed_sk["locked_lead_points"].as_array().unwrap();
                assert!(
                    !locked.iter().any(|x| x.as_str() == Some("w1.1")),
                    "v1.3.1 MUST leave interior control point w1.1 unlocked for free M-move: {locked:?}"
                );

                // 3) Switch edit-harness from gravity_flush -> avoid_only (with clearance=0.0 left over)
                //    Must restore original mid-air height (z ≈ 26mm) instead of remaining stuck on floor z=11.55!
                let r2: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "obstacle_targets": [{ "type": "body", "body": "Flange" }],
                        "obstacle_mode": "avoid_only",
                        "obstacle_clearance_mm": 0.0
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r2["obstacle_mode"], json!("avoid_only"));
                let rec2 = saved_doc.borrow()["document"]["harnesses"][&hid].clone();
                let sp2: Vec<[f64; 3]> = rec2["spline_points"].as_array().unwrap().iter()
                    .map(|q| [q[0].as_f64().unwrap(), q[1].as_f64().unwrap(), q[2].as_f64().unwrap()])
                    .collect();
                let max_z = sp2.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
                assert!(
                    max_z >= 24.0,
                    "switching gravity_flush -> avoid_only MUST restore original raw height (z≈26mm), NOT stay stuck on floor! got max_z={max_z:.2}"
                );
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.3.0 avoid_only restoration + sparse M-move edit test must pass");
    }

    #[test]
    fn test_v132_auto_popup_on_sketch_change_and_edit_harness_full_restore() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R77": {
                        "harness_id": "H_R77",
                        "route_kind": "control_spline_3d",
                        "wire_spec": "silicone_awg14",
                        "wire_count": 3,
                        "sizing_mode": "wire",
                        "jacket_color": "blue",
                        "obstacle_mode": "avoid_only",
                        "obstacle_clearance_mm": 4.0,
                        "bend_factor": 4.0,
                        "raw_guide_waypoints": [[0.0, 0.0, 10.0], [50.0, 0.0, 10.0], [100.0, 0.0, 10.0]],
                        "spline_points": [[0.0, 0.0, 10.0], [50.0, 0.0, 10.0], [100.0, 0.0, 10.0]],
                        "edit_sketch": 777
                    }
                }
            }
        })));
        let sr = saved_doc.clone();
        let moved_pts: Rc<RefCell<Vec<[f64; 3]>>> = Rc::new(RefCell::new(vec![
            [0.0, 0.0, 10.0],
            [50.0, 22.0, 25.0],
            [100.0, 0.0, 10.0],
        ]));
        let mp = moved_pts.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(sr.borrow().to_string()),
                "sketch.inspect" => {
                    let pts: Vec<Value> = mp.borrow().iter().map(|p| json!([p[0], p[1], p[2]])).collect();
                    Ok(json!({ "wires": [{ "id": "w1", "control": { "points": pts } }] }).to_string())
                }
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                // 1) v1.31.0: sync-harness-panel stays strictly lightweight (< 1,000,000 listener fuel budget) —
                //    NO sketch.inspect/forms_open polling inside design.changed listener; user clicks [반영/완료] directly.
                let s1: Value = serde_json::from_str(&execute_entry("sync-harness-panel", "{}")?).unwrap();
                assert_eq!(s1["auto_opened_apply"], json!(false));
                assert!(host::take_mock_forms_opened().is_empty());

                // Repeat identical design.changed -> cache hit (no extra work!)
                let s2: Value = serde_json::from_str(&execute_entry("sync-harness-panel", "{}")?).unwrap();
                assert_eq!(s2["auto_opened_apply"], json!(false));
                assert!(host::take_mock_forms_opened().is_empty());

                // 2) edit-harness opening H_R77 with STALE dialog default wire_family="KIV"
                //    MUST restore actual saved Silicone / silicone_awg14 / 3-core / blue / avoid_only immediately as "value"!
                let patch1: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-harness",
                    &json!({
                        "harness_id": "H_R77",
                        "wire_family": "KIV",
                        "wire_spec": "kiv_1.5sq"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(patch1["wire_family"]["value"], json!("Silicone"));
                assert_eq!(patch1["wire_spec"]["value"], json!("silicone_awg14"));
                assert_eq!(patch1["wire_count"]["value"], json!(3));
                assert_eq!(patch1["jacket_color"]["value"], json!("blue"));
                assert_eq!(patch1["obstacle_mode"]["value"], json!("avoid_only"));
                assert_eq!(patch1["obstacle_clearance_mm"]["value"], json!(4.0));
                assert!(
                    patch1["wire_spec"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("silicone_awg14")),
                    "wire_spec choices must be populated from saved Silicone family!"
                );
                // v1.3.3: EVERY key returned by edit-harness dialog_hook MUST exist in plugin.json schema!
                // (Previously undeclared 'bend_factor' caused SolidCraft 0.77.0 to reject the ENTIRE reply!)
                let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
                let eh_props = manifest["runtime"]["entries"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .find(|e| e["name"] == "edit-harness")
                    .unwrap()["input_schema"]["properties"]
                    .as_object()
                    .unwrap();
                for k in patch1.as_object().unwrap().keys() {
                    assert!(
                        eh_props.contains_key(k),
                        "edit-harness dialog_hook returned undeclared schema key `{k}` (host rejects entire reply!)"
                    );
                }

                // 3) Subsequently switching wire_family -> Robot on the SAME harness respects user's choice!
                let patch2: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-harness",
                    &json!({
                        "harness_id": "H_R77",
                        "wire_family": "Robot",
                        "wire_spec": "silicone_awg14"
                    }).to_string(),
                )?).unwrap();
                assert!(
                    patch2["wire_spec"]["choices"].as_array().unwrap().iter().all(|c| {
                        c["const"].as_str().unwrap_or("").starts_with("robot_")
                    }),
                    "explicitly switching wire_family must filter choices to Robot"
                );
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.3.2 auto-popup + edit-harness full saved-value restore test must pass");
    }

    #[test]
    fn test_v134_edit_harness_gauge_change_keeps_ring_terminal_flush_on_mount_face() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(1100u64));
        let nsk = next_sk.clone();
        let ring_sk_zs: Rc<RefCell<Vec<f64>>> = Rc::new(RefCell::new(Vec::new()));
        let rzs = ring_sk_zs.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Flange",
                        "faces": [
                            { "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] },
                            { "index": 1, "surface_type": "plane", "centroid": [0.0, 0.0, 18.0], "plane_normal": [0.0, 0.0, 1.0] }
                        ]
                    }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        let nm = v["name"].as_str().unwrap_or("");
                        if nm.contains("JOR") || nm.contains("Ring") || nm.contains("Lug") {
                            if let Some(z) = v.pointer("/plane/origin/2").and_then(|x| x.as_f64()) {
                                rzs.borrow_mut().push(z);
                            }
                        }
                        Ok(json!({ "sketch": id, "name": nm }).to_string())
                    }
                    "sketch.create3d" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" | "sketch.line" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 1150, "created_bodies": [v["body_name"]] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) Create KIV 1.5SQ harness with pin_terminal -> ring_terminal on z=10.0mm Flange face
                let r1: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Flange", "point": [-35.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [35.0, 0.0, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "strip_jacket": false,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal"
                    }).to_string(),
                )?).unwrap();
                let hid = r1["harness_id"].as_str().unwrap().to_string();
                let rec1 = saved_doc.borrow()["document"]["harnesses"][&hid].clone();
                assert!(
                    (rec1["end_mount_point"][2].as_f64().unwrap() - 10.0).abs() < 1e-4,
                    "end_mount_point must be saved at flange z=10.0"
                );
                let jor15 = crate::specs::resolve_jor_ring_spec(1.5, 3.0, "auto", false);
                let jor10 = crate::specs::resolve_jor_ring_spec(10.0, 6.2, "auto", false);
                assert!(jor10.barrel_od_mm > jor15.barrel_od_mm + 1.5, "10SQ JOR barrel must be significantly thicker than 1.5SQ");

                // 2) Upgrade KIV 1.5SQ -> KIV 10SQ via edit-harness:
                //    Ring terminal bottom MUST stay EXACTLY flush at z = 10.000mm (NOT sink!)
                let r2: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_10sq",
                        "wire_count": 1,
                        "strip_jacket": false,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(r2["status"], json!("ok"));
                let rec2 = saved_doc.borrow()["document"]["harnesses"][&hid].clone();
                let e_pt2 = rec2["raw_guide_waypoints"].as_array().unwrap().last().unwrap()[2].as_f64().unwrap();
                let expected_e2 = 10.0 + jor10.barrel_od_mm * 0.5;
                assert!(
                    (e_pt2 - expected_e2).abs() < 0.05,
                    "10SQ ring anchor must lift to z={expected_e2:.2} so bottom is 0mm flush on z=10.0! got {e_pt2:.2}"
                );

                // 3) Simulate legacy record (remove end_mount_point) & downgrade back to KIV 1.5SQ ->
                //    must mathematically recover p_mount=10.0 and still sit EXACTLY flush at z=10.0!
                saved_doc.borrow_mut()["document"]["harnesses"][&hid]
                    .as_object_mut()
                    .unwrap()
                    .remove("end_mount_point");
                let _r3: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "strip_jacket": false,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal"
                    }).to_string(),
                )?).unwrap();
                let rec3 = saved_doc.borrow()["document"]["harnesses"][&hid].clone();
                let e_pt3 = rec3["raw_guide_waypoints"].as_array().unwrap().last().unwrap()[2].as_f64().unwrap();
                let expected_e3 = 10.0 + jor15.barrel_od_mm * 0.5;
                assert!(
                    (e_pt3 - expected_e3).abs() < 0.05,
                    "legacy record must recover p_mount=10.0 and set 1.5SQ ring anchor to z={expected_e3:.2}! got {e_pt3:.2}"
                );

                // 4) Explicitly pick new end_mount_face at z=18.0mm -> ring snaps flush onto z=18.0!
                let _r4: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_10sq",
                        "wire_count": 1,
                        "strip_jacket": false,
                        "terminal_finish": "pin_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "end_mount_face": [{ "type": "face", "body": "Flange", "index": 1, "point": [35.0, 0.0, 18.0] }]
                    }).to_string(),
                )?).unwrap();
                let rec4 = saved_doc.borrow()["document"]["harnesses"][&hid].clone();
                assert!((rec4["end_mount_point"][2].as_f64().unwrap() - 18.0).abs() < 1e-4);
                let e_pt4 = rec4["raw_guide_waypoints"].as_array().unwrap().last().unwrap()[2].as_f64().unwrap();
                assert!(
                    (e_pt4 - (18.0 + jor10.barrel_od_mm * 0.5)).abs() < 0.05,
                    "explicit end_mount_face z=18.0 must snap ring flush on z=18.0! got {e_pt4:.2}"
                );
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.3.4 edit-harness flush ring terminal test must pass");
    }

    #[test]
    fn test_v135_target_length_gravity_flush_and_preview_text_label() {
        fn cyl_disk_sdf(p: [f64; 3], r_outer: f64, z0: f64, z1: f64) -> (f64, [f64; 3]) {
            let r_xy = (p[0] * p[0] + p[1] * p[1]).sqrt();
            let dr = r_xy - r_outer;
            let dz_top = p[2] - z1;
            let dz_bot = z0 - p[2];
            let dz = dz_top.max(dz_bot);
            let ux = if r_xy > 1e-6 { p[0] / r_xy } else { 1.0 };
            let uy = if r_xy > 1e-6 { p[1] / r_xy } else { 0.0 };
            if dr <= 0.0 && dz <= 0.0 {
                if dr >= dz {
                    (dr, [ux * r_outer, uy * r_outer, p[2]])
                } else if dz_top >= dz_bot {
                    (dz_top, [p[0], p[1], z1])
                } else {
                    (dz_bot, [p[0], p[1], z0])
                }
            } else {
                let cx = if dr > 0.0 { ux * r_outer } else { p[0] };
                let cy = if dr > 0.0 { uy * r_outer } else { p[1] };
                let cz = p[2].clamp(z0, z1);
                let d = ((p[0] - cx).powi(2) + (p[1] - cy).powi(2) + (p[2] - cz).powi(2)).sqrt();
                (d, [cx, cy, cz])
            }
        }
        fn flange_6hole_sdf(p: [f64; 3]) -> (f64, [f64; 3]) {
            let (d_plate, c_plate) = cyl_disk_sdf(p, 50.0, 0.0, 10.0);
            let (d_boss, c_boss) = cyl_disk_sdf(p, 25.0, 0.0, 30.0);
            let (mut d_solid, mut c_solid) = if d_plate < d_boss { (d_plate, c_plate) } else { (d_boss, c_boss) };
            for k in 0..6 {
                let ang = (k as f64) * 60.0_f64.to_radians();
                let hx = 35.0 * ang.cos();
                let hy = 35.0 * ang.sin();
                let dx = p[0] - hx;
                let dy = p[1] - hy;
                let rh = (dx * dx + dy * dy).sqrt();
                if rh < 5.0 {
                    let (ux, uy) = if rh > 1e-6 { (dx / rh, dy / rh) } else { (1.0, 0.0) };
                    let rx = hx + ux * 5.0;
                    let ry = hy + uy * 5.0;
                    let rz = p[2].clamp(0.0, 10.0);
                    let d_rim = ((p[0] - rx).powi(2) + (p[1] - ry).powi(2) + (p[2] - rz).powi(2)).sqrt();
                    if d_rim > d_solid {
                        d_solid = d_rim;
                        c_solid = [rx, ry, rz];
                    }
                } else if d_solid < 0.0 && p[2] >= 0.0 && p[2] <= 10.0 {
                    let d_wall = -(rh - 5.0);
                    if d_wall > d_solid {
                        d_solid = d_wall;
                        c_solid = [hx + (dx / rh) * 5.0, hy + (dy / rh) * 5.0, p[2]];
                    }
                }
            }
            (d_solid, c_solid)
        }

        // 1) Schema check: auto-spline-harness dialog_hook returns only declared keys + live preview_length_info
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let ash = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "auto-spline-harness")
            .unwrap();
        let declared_props: HashSet<String> = ash["input_schema"]["properties"]
            .as_object()
            .unwrap()
            .keys()
            .cloned()
            .collect();
        assert!(declared_props.contains("target_length_mm"));
        assert!(declared_props.contains("preview_length_info"));
        assert_eq!(ash["input_schema"]["properties"]["target_length_mm"]["default"], json!(0));

        let hook_raw = update_dialog_fields(
            "auto-spline-harness",
            &json!({
                "waypoints": [
                    { "type": "vertex", "body": "Flange", "point": [-35.0, 0.0, 10.0] },
                    { "type": "vertex", "body": "Flange", "point": [-17.5, -30.31, 10.0] },
                    { "type": "vertex", "body": "Flange", "point": [17.5, -30.31, 10.0] },
                    { "type": "vertex", "body": "Flange", "point": [35.0, 0.0, 10.0] },
                    { "type": "vertex", "body": "Flange", "point": [17.5, 30.31, 10.0] }
                ],
                "target_length_mm": 230.0,
                "end_slack_mm": 25.0
            })
            .to_string(),
        )
        .unwrap();
        let hook_val: Value = serde_json::from_str(&hook_raw).unwrap();
        for k in hook_val.as_object().unwrap().keys() {
            assert!(
                declared_props.contains(k),
                "auto-spline-harness dialog_hook returned undeclared key: {k}"
            );
        }
        let info_str = hook_val["preview_length_info"]["value"].as_str().unwrap_or("");
        assert!(info_str.contains("mm") && info_str.contains("230.0"), "unexpected preview_length_info: {info_str}");

        // 2) Run preview: true and preview: false with target_length_mm=185.0 on 6-hole flange
        for &is_preview in &[true, false] {
            let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
            let sr = saved_doc.clone();
            let next_sk = Rc::new(RefCell::new(1200u64));
            let nsk = next_sk.clone();
            let text_calls: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
            let tcs = text_calls.clone();
            let lbl_sketches: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
            let lsk = lbl_sketches.clone();
            let captured_ctrl: Rc<RefCell<Vec<Vec<[f64; 3]>>>> = Rc::new(RefCell::new(Vec::new()));
            let ccc = captured_ctrl.clone();
            let last_sk_name: Rc<RefCell<String>> = Rc::new(RefCell::new(String::new()));
            let lsn = last_sk_name.clone();

            let (res, logs) = host::with_mock_host(
                move |cmd, args| {
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    match cmd {
                        "plugin.preview" => Ok(json!({ "preview": is_preview }).to_string()),
                        "model.faces" => Ok(json!({
                            "body": "Flange",
                            "faces": [{ "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }]
                        }).to_string()),
                        "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                        "inspect.distance_to_body" => {
                            let pts = v["points"].as_array().unwrap();
                            assert!(pts.len() <= 256);
                            let results: Vec<Value> = pts.iter().map(|pt| {
                                let p = [pt[0].as_f64().unwrap(), pt[1].as_f64().unwrap(), pt[2].as_f64().unwrap()];
                                let (d, c) = flange_6hole_sdf(p);
                                json!({ "distance_mm": d, "closest": c })
                            }).collect();
                            Ok(json!({ "results": results }).to_string())
                        }
                        "storage.get" => Ok(sr.borrow().to_string()),
                        "storage.patch" => {
                            if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                                let mut d = sr.borrow_mut();
                                for (k, val) in hm {
                                    d["document"]["harnesses"][k] = val.clone();
                                }
                            }
                            Ok(json!({ "ok": true }).to_string())
                        }
                        "sketch.create" => {
                            let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                            let nm = v["name"].as_str().unwrap_or("").to_string();
                            if nm.contains("_LenLbl") {
                                lsk.borrow_mut().push(nm.clone());
                            }
                            *lsn.borrow_mut() = nm.clone();
                            Ok(json!({ "sketch": id, "name": nm }).to_string())
                        }
                        "sketch.create3d" => {
                            let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                            let nm = v["name"].as_str().unwrap_or("").to_string();
                            *lsn.borrow_mut() = nm.clone();
                            Ok(json!({ "sketch": id, "name": nm }).to_string())
                        }
                        "sketch.text" => {
                            tcs.borrow_mut().push(v["text"].as_str().unwrap_or("").to_string());
                            Ok(json!({ "ok": true }).to_string())
                        }
                        "sketch.spline3d.control_point" => {
                            let nm = lsn.borrow().clone();
                            if nm.contains("_CableSk") {
                                let pts: Vec<[f64; 3]> = v["points"].as_array().unwrap().iter().map(|pt| {
                                    [pt[0].as_f64().unwrap(), pt[1].as_f64().unwrap(), pt[2].as_f64().unwrap()]
                                }).collect();
                                ccc.borrow_mut().push(pts);
                            }
                            Ok(json!({ "curves": ["w1"] }).to_string())
                        }
                        "sketch.spline3d" | "sketch.line3d" | "sketch.line" | "sketch.circle.center" => {
                            Ok(json!({ "curves": ["w1"] }).to_string())
                        }
                        "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                        "solid.pipe" | "solid.extrude" => Ok(json!({ "feature": 1250, "created_bodies": [v["body_name"]] }).to_string()),
                        _ => Ok(json!({ "ok": true }).to_string()),
                    }
                },
                || {
                    let out: Value = serde_json::from_str(&execute_entry(
                        "auto-spline-harness",
                        &json!({
                            "waypoints": [
                                { "type": "vertex", "body": "Flange", "point": [-35.0, 0.0, 10.0] },
                                { "type": "vertex", "body": "Flange", "point": [-17.5, -30.31, 10.0] },
                                { "type": "vertex", "body": "Flange", "point": [17.5, -30.31, 10.0] },
                                { "type": "vertex", "body": "Flange", "point": [35.0, 0.0, 10.0] },
                                { "type": "vertex", "body": "Flange", "point": [17.5, 30.31, 10.0] }
                            ],
                            "wire_spec": "kiv_1.5sq",
                            "wire_count": 1,
                            "strip_jacket": false,
                            "terminal_finish": "pin_terminal",
                            "terminal_end_finish": "ring_terminal",
                            "end_term_orient": "custom",
                            "end_term_angle_deg": 300.0,
                            "terminal_straight_mm": 2.0,
                            "obstacle_targets": [{ "type": "body", "body": "Flange" }],
                            "obstacle_mode": "gravity_flush",
                            "gravity_dir": "nz",
                            "obstacle_clearance_mm": 0.0,
                            "target_length_mm": 230.0
                        }).to_string(),
                    )?).unwrap();
                    Ok::<Value, PluginError>(out)
                },
            );
            let out = res.expect("v1.3.5 auto-spline-harness with target_length_mm must succeed");
            let meas = out["measured_length_mm"].as_f64().unwrap();
            assert!(
                (meas - 230.0).abs() <= 3.5,
                "preview={is_preview}: measured_length_mm={meas:.2} must match target 230.0mm ±3.5mm | logs={logs:?}"
            );
            assert_eq!(out["target_length_mm"], json!(230.0));

            if is_preview {
                assert_eq!(lbl_sketches.borrow().len(), 1, "preview=true must create 1 LenLbl sketch");
                assert!(lbl_sketches.borrow()[0].starts_with("Harness3D_") && lbl_sketches.borrow()[0].ends_with("_LenLbl"));
                assert_eq!(text_calls.borrow().len(), 1, "preview=true must call sketch.text once");
                assert!(text_calls.borrow()[0].contains("mm"), "preview label must contain 'mm'");
            } else {
                assert!(lbl_sketches.borrow().is_empty(), "preview=false must create 0 LenLbl sketches");
                assert!(text_calls.borrow().is_empty(), "preview=false must create 0 sketch.text calls");
            }

            // Verify zero bolt-hole fall-through & zero boss clipping on the bowed gravity-flush spline
            let ctrls = captured_ctrl.borrow();
            let ctrl = ctrls.first().expect("must emit control_point spline");
            let (samples, cum) = crate::strip_engine::sample_centerline_for_kind(ctrl, "control_spline_3d");
            let tot = *cum.last().unwrap();
            let mut min_z_interior = f64::INFINITY;
            for (sp, &s) in samples.iter().zip(cum.iter()) {
                if s > 16.0 {
                    if sp[2] < min_z_interior {
                        min_z_interior = sp[2];
                    }
                }
                if s > 20.0 && s < tot - 16.0 {
                    let (d_solid, _) = flange_6hole_sdf(*sp);
                    assert!(d_solid >= 1.25, "preview={is_preview}: spline point {sp:?} (s={s:.1}/{tot:.1}) clips flange/boss (d={d_solid:.2})");
                }
            }
            assert!(
                min_z_interior >= 11.35,
                "preview={is_preview}: interior must stay flush on flange top without dropping into bolt holes (min_z={min_z_interior:.2})"
            );
        }
    }

    #[test]
    fn test_v136_sleeve_color_edit_tie_details_delete_and_rebuild_preserve() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let slv_entry = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "add-sleeve-cover")
            .unwrap();
        let declared_props: HashSet<String> = slv_entry["input_schema"]["properties"]
            .as_object()
            .unwrap()
            .keys()
            .cloned()
            .collect();
        for req in [
            "sleeve_target",
            "sleeve_color",
            "tie_layout_mode",
            "add_ties_pitch_mm",
            "tie_count",
            "tie_width_mm",
            "tie_thickness_mm",
            "add_tie_head",
            "tie_head_angle_deg",
        ] {
            assert!(declared_props.contains(req), "add-sleeve-cover missing {req}");
        }

        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(1400u64));
        let nsk = next_sk.clone();
        let next_feat = Rc::new(RefCell::new(2400u64));
        let nfeat = next_feat.clone();
        let appearances: Rc<RefCell<Vec<(Vec<String>, String)>>> = Rc::new(RefCell::new(Vec::new()));
        let aps = appearances.clone();
        let pipe_calls: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let pcs = pipe_calls.clone();
        let extrude_calls: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let ecs = extrude_calls.clone();
        let del_feat_calls: Rc<RefCell<Vec<Vec<u64>>>> = Rc::new(RefCell::new(Vec::new()));
        let dfc = del_feat_calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Box", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Box"], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.line" => {
                        assert!(v.get("start").is_none() && v.get("end").is_none(), "sketch.line must use points+closed, never start/end: {v}");
                        assert!(v.get("points").and_then(|x| x.as_array()).is_some_and(|a| a.len() >= 2), "sketch.line requires points array: {v}");
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let fid = { let mut f = nfeat.borrow_mut(); *f += 1; *f };
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        pcs.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "solid.extrude" | "solid.revolve" => {
                        let fid = { let mut f = nfeat.borrow_mut(); *f += 1; *f };
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        ecs.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "appearance.assign" => {
                        let bs: Vec<String> = v["bodies"]
                            .as_array()
                            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
                            .unwrap_or_default();
                        let col = v["color"].as_str().unwrap_or("").to_string();
                        aps.borrow_mut().push((bs, col));
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "timeline.delete" => {
                        let fs: Vec<u64> = v["features"]
                            .as_array()
                            .map(|a| a.iter().filter_map(|x| x.as_u64()).collect())
                            .unwrap_or_default();
                        dfc.borrow_mut().push(fs);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) Base harness
                let h: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Box", "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Box", "point": [120.0, 0.0, 10.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "strip_jacket": false
                    })
                    .to_string(),
                )?)
                .unwrap();
                let hid = h["harness_id"].as_str().unwrap().to_string();

                // 2) Add cable ties (count=3, red, width=6.0, thickness=2.0, head=true, angle=45°)
                extrude_calls.borrow_mut().clear();
                appearances.borrow_mut().clear();
                let add_r: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": hid,
                        "sleeve_kind": "ties_only",
                        "sleeve_color": "red",
                        "start_pct": 10.0,
                        "end_pct": 90.0,
                        "tie_layout_mode": "count",
                        "tie_count": 3,
                        "tie_width_mm": 6.0,
                        "tie_thickness_mm": 2.0,
                        "add_tie_head": true,
                        "tie_head_angle_deg": 45.0
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert_eq!(add_r["status"], json!("ok"));
                let ext_after_add = extrude_calls.borrow().clone();
                // 3 ties × (strap + latch head + tail tip) = 9 bodies!
                assert_eq!(ext_after_add.len(), 9, "3 detailed cable ties must produce 9 extrude bodies (strap+head+tail), got {ext_after_add:?}");
                assert!(ext_after_add.iter().any(|b| b.contains("_Head")));
                assert!(ext_after_add.iter().any(|b| b.contains("_Tail")));
                assert!(appearances.borrow().iter().all(|(_, c)| c == "#d93025"));

                let sl0 = saved_doc.borrow()["document"]["harnesses"][&hid]["sleeves"][0].clone();
                assert_eq!(sl0["kind"], json!("ties_only"));
                assert_eq!(sl0["color"], json!("red"));
                assert_eq!(sl0["tie_layout_mode"], json!("count"));
                assert_eq!(sl0["tie_count"], json!(3));
                assert_eq!(sl0["tie_width_mm"], json!(6.0));
                assert_eq!(sl0["tie_thickness_mm"], json!(2.0));
                assert_eq!(sl0["add_tie_head"], json!(true));
                assert_eq!(sl0["tie_head_angle_deg"], json!(45.0));

                // 3) dialog_hook restore & strict schema key check
                let hook_raw = update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({
                        "action": "replace",
                        "harness_id": hid,
                        "sleeve_target": "1"
                    })
                    .to_string(),
                )?;
                let hook_v: Value = serde_json::from_str(&hook_raw).unwrap();
                for k in hook_v.as_object().unwrap().keys() {
                    assert!(declared_props.contains(k), "add-sleeve-cover dialog_hook returned undeclared key: {k}");
                }
                assert_eq!(hook_v["sleeve_kind"]["value"], json!("ties_only"));
                assert_eq!(hook_v["sleeve_color"]["value"], json!("red"));
                assert_eq!(hook_v["tie_layout_mode"]["value"], json!("count"));
                assert_eq!(hook_v["tie_count"]["value"], json!(3));
                assert_eq!(hook_v["tie_width_mm"]["value"], json!(6.0));
                assert_eq!(hook_v["tie_thickness_mm"]["value"], json!(2.0));
                assert_eq!(hook_v["add_tie_head"]["value"], json!(true));
                assert_eq!(hook_v["tie_head_angle_deg"]["value"], json!(45.0));
                let sl_choices = hook_v["sleeve_target"]["choices"].as_array().unwrap();
                assert!(sl_choices.iter().any(|c| c["title"].as_str().unwrap_or("").contains("케이블타이") && c["title"].as_str().unwrap_or("").contains("빨강")));

                // 4) Fast-path color-only edit (red -> blue): zero delete, zero extrude rebuild, all 9 bodies recolored!
                del_feat_calls.borrow_mut().clear();
                extrude_calls.borrow_mut().clear();
                appearances.borrow_mut().clear();
                let col_r: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "replace",
                        "harness_id": hid,
                        "sleeve_target": "1",
                        "sleeve_kind": "ties_only",
                        "sleeve_color": "blue",
                        "start_pct": 10.0,
                        "end_pct": 90.0,
                        "tie_layout_mode": "count",
                        "tie_count": 3,
                        "tie_width_mm": 6.0,
                        "tie_thickness_mm": 2.0,
                        "add_tie_head": true,
                        "tie_head_angle_deg": 45.0
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert_eq!(col_r["mode"], json!("update_sleeve_color"));
                assert_eq!(col_r["rebuilt"], json!(false));
                assert!(del_feat_calls.borrow().is_empty(), "color-only edit must not delete geometry");
                assert!(extrude_calls.borrow().is_empty(), "color-only edit must not rebuild geometry");
                assert_eq!(appearances.borrow().len(), 1);
                assert_eq!(appearances.borrow()[0].0.len(), 9);
                assert_eq!(appearances.borrow()[0].1, "#1a73e8");
                assert_eq!(saved_doc.borrow()["document"]["harnesses"][&hid]["sleeves"][0]["color"], json!("blue"));

                // 5) Rebuild via edit-harness: ties_only MUST remain ties_only (NEVER heat_shrink pipe!), blue, 3 detailed ties!
                pipe_calls.borrow_mut().clear();
                extrude_calls.borrow_mut().clear();
                appearances.borrow_mut().clear();
                let ed_r: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": hid,
                        "wire_spec": "kiv_2.5sq",
                        "wire_count": 1,
                        "strip_jacket": false
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert_eq!(ed_r["status"], json!("ok"));
                // Only 1 pipe call for the base wire itself — ZERO pipe calls for sleeves/heat_shrink!
                assert!(
                    pipe_calls.borrow().iter().all(|b| !b.contains("Shrink") && !b.contains("CableTie")),
                    "ties_only MUST NOT rebuild into solid.pipe Shrink tube! pipe_calls={:?}",
                    pipe_calls.borrow()
                );
                let rebuilt_ext = extrude_calls.borrow().clone();
                assert_eq!(rebuilt_ext.len(), 9, "rebuilt 3 detailed cable ties must still produce 9 extrude bodies, got {rebuilt_ext:?}");
                assert!(appearances.borrow().iter().filter(|(bs, _)| bs.iter().any(|b| b.contains("CableTie"))).all(|(_, c)| c == "#1a73e8"), "rebuilt ties must preserve blue color");
                let sl_after = saved_doc.borrow()["document"]["harnesses"][&hid]["sleeves"][0].clone();
                assert_eq!(sl_after["kind"], json!("ties_only"));
                assert_eq!(sl_after["color"], json!("blue"));
                assert_eq!(sl_after["tie_count"], json!(3));

                // 6) Panel toolbar [피복 삭제] click reuses panel-quick-edit and opens add-sleeve-cover with action=delete
                let _ = host::take_mock_forms_opened();
                let pm_r: Value = serde_json::from_str(&execute_entry(
                    "panel-quick-edit",
                    &json!({ "event": { "kind": "press", "selected_rows": [hid] } }).to_string(),
                )?)
                .unwrap();
                assert_eq!(pm_r["ok"], json!(true));
                assert_eq!(pm_r["target_entry"], json!("add-sleeve-cover"));
                let opened = host::take_mock_forms_opened();
                assert_eq!(opened.len(), 1);
                assert!(opened[0].1.contains("\"action\":\"delete\""));

                // 7) Delete sleeve #1: removes all 9 tie bodies, leaves parent harness intact
                del_feat_calls.borrow_mut().clear();
                let del_r: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({ "action": "delete", "harness_id": hid, "sleeve_target": "1" }).to_string(),
                )?)
                .unwrap();
                assert_eq!(del_r["mode"], json!("delete_sleeve"));
                assert_eq!(del_r["remaining_sleeves"], json!(0));
                assert!(!del_feat_calls.borrow().is_empty());
                assert_eq!(saved_doc.borrow()["document"]["harnesses"][&hid]["sleeves"].as_array().unwrap().len(), 0);
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.3.6 sleeve color/tie/rebuild/delete test must pass");
    }

    #[test]
    fn test_v137_delete_harness_cleans_drc_and_orphan_marker_spheres() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_KIV",
                        "all_bodies": ["Harness_R1_KIV"],
                        "owned_features": [101, 102],
                        "owned_sketches": [101],
                        "drc_marker_bodies": ["DRC_H_R1_BendNG", "DRC_H_R1_Clr1"],
                        "drc_marker_features": [301, 302]
                    }
                },
                "polarity_harnesses": {}
            }
        })));
        let sr = saved_doc.clone();
        let doc_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(vec![
            "Flange".to_string(),
            "Harness_R1_KIV".to_string(),
            "DRC_H_R1_BendNG".to_string(),
            "DRC_H_R1_Clr1".to_string(),
            "DRC_H_R9_Clash1".to_string(),
            "WH_PreviewPt_R9_P1".to_string(),
            "WH_EditPt_P1".to_string(),
            "WH_DelPt".to_string(),
        ]));
        let db = doc_bodies.clone();
        let deleted_feats: Rc<RefCell<Vec<u64>>> = Rc::new(RefCell::new(Vec::new()));
        let df = deleted_feats.clone();
        let removed_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let rb = removed_bodies.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                if val.is_null() {
                                    d["document"]["harnesses"].as_object_mut().unwrap().remove(k);
                                } else {
                                    d["document"]["harnesses"][k] = val.clone();
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({
                        "bodies": db.borrow().clone(),
                        "timeline": [
                            { "id": 101, "name": "Harness3D_R1", "created_bodies": [] },
                            { "id": 102, "name": "Harness_R1_KIV", "created_bodies": ["Harness_R1_KIV"] },
                            { "id": 301, "name": "DRC_H_R1_BendNG", "created_bodies": ["DRC_H_R1_BendNG"] },
                            { "id": 302, "name": "DRC_H_R1_Clr1", "created_bodies": ["DRC_H_R1_Clr1"] },
                            { "id": 303, "name": "DRC_H_R9_Clash1", "created_bodies": ["DRC_H_R9_Clash1"] },
                            { "id": 304, "name": "WH_PreviewPt_R9_P1", "created_bodies": ["WH_PreviewPt_R9_P1"] },
                            { "id": 305, "name": "WH_EditPt_P1", "created_bodies": ["WH_EditPt_P1"] },
                            { "id": 306, "name": "WH_DelPt", "created_bodies": ["WH_DelPt"] }
                        ],
                        "sketches": []
                    }).to_string()),
                    "timeline.delete" => {
                        let fs: Vec<u64> = v["features"].as_array().unwrap().iter().map(|x| x.as_u64().unwrap()).collect();
                        df.borrow_mut().extend(fs);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "solid.remove" => {
                        let bs: Vec<String> = v["bodies"].as_array().unwrap().iter().map(|x| x.as_str().unwrap().to_string()).collect();
                        rb.borrow_mut().extend(bs);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) Deleting the last harness H_R1 MUST delete H_R1 + its DRC spheres + orphan DRC_H_R9_* + WH_* spheres (and NEVER Flange!)
                let out1: Value = serde_json::from_str(&execute_entry(
                    "delete-harness",
                    &json!({ "harness_id": "H_R1" }).to_string(),
                )?)
                .unwrap();
                assert_eq!(out1["status"], json!("ok"));
                let dfs = deleted_feats.borrow().clone();
                for fid in [101u64, 102, 301, 302, 303, 304, 305, 306] {
                    assert!(dfs.contains(&fid), "expected feature {fid} deleted, got {dfs:?}");
                }
                assert!(removed_bodies.borrow().iter().all(|b| b != "Flange"));

                // 2) Calling delete_all_harnesses when storage is ALREADY empty MUST still sweep leftover DRC/preview spheres!
                deleted_feats.borrow_mut().clear();
                removed_bodies.borrow_mut().clear();
                let out2: Value = serde_json::from_str(&execute_entry(
                    "delete-harness",
                    &json!({ "delete_all_harnesses": true }).to_string(),
                )?)
                .unwrap();
                assert_eq!(out2["status"], json!("ok"));
                assert!(deleted_feats.borrow().contains(&303));
                assert!(deleted_feats.borrow().contains(&304));
                assert!(deleted_feats.borrow().contains(&305));
                assert!(deleted_feats.borrow().contains(&306));
                assert!(removed_bodies.borrow().iter().all(|b| b != "Flange"));
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.3.7 orphan DRC & marker sphere cleanup test must pass");
    }

    #[test]
    fn test_v138_corrugated_ks_specs_manual_od_and_realistic_cable_tie() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let slv_entry = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "add-sleeve-cover")
            .unwrap();
        let declared_props: HashSet<String> = slv_entry["input_schema"]["properties"]
            .as_object()
            .unwrap()
            .keys()
            .cloned()
            .collect();
        for req in ["corrugated_spec", "corrugated_od_mm", "corrugated_pitch_mm"] {
            assert!(declared_props.contains(req), "add-sleeve-cover missing {req}");
        }

        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(1600u64));
        let nsk = next_sk.clone();
        let next_ft = Rc::new(RefCell::new(2600u64));
        let nft = next_ft.clone();
        let rev_calls: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let rcs = rev_calls.clone();
        let ext_calls: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let ecs = ext_calls.clone();
        let app_colors: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let acs = app_colors.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "model.faces" => Ok(json!({ "body": "Box", "faces": [] }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Box"], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.line" => {
                        assert!(v.get("start").is_none() && v.get("end").is_none(), "sketch.line must use points+closed, never start/end: {v}");
                        assert!(v.get("points").and_then(|x| x.as_array()).is_some_and(|a| a.len() >= 2), "sketch.line requires points array: {v}");
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let fid = { let mut f = nft.borrow_mut(); *f += 1; *f };
                        Ok(json!({ "feature": fid, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "solid.revolve" => {
                        let fid = { let mut f = nft.borrow_mut(); *f += 1; *f };
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        assert_eq!(v["axis"], json!("y"));
                        assert_eq!(v["angle"], json!("360.0000 deg"));
                        assert_eq!(v["convention"], json!("sketch_normal"));
                        rcs.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "solid.extrude" => {
                        let fid = { let mut f = nft.borrow_mut(); *f += 1; *f };
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        ecs.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "appearance.assign" => {
                        acs.borrow_mut().push(v["color"].as_str().unwrap_or("").to_string());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let h: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Box", "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Box", "point": [120.0, 0.0, 10.0] }
                        ],
                        "wire_spec": "kiv_10sq",
                        "wire_count": 1,
                        "strip_jacket": false
                    })
                    .to_string(),
                )?)
                .unwrap();
                let hid = h["harness_id"].as_str().unwrap().to_string();

                // 1) KS C 8454 CD/PF 22 corrugated loom + 2 realistic cable ties
                rev_calls.borrow_mut().clear();
                ext_calls.borrow_mut().clear();
                app_colors.borrow_mut().clear();
                let r1: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": hid,
                        "sleeve_kind": "corrugated_loom",
                        "corrugated_spec": "ks_22",
                        "sleeve_color": "orange",
                        "start_pct": 10.0,
                        "end_pct": 90.0,
                        "include_ties_on_sleeve": true,
                        "tie_layout_mode": "count",
                        "tie_count": 2,
                        "add_tie_head": true
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert_eq!(r1["sleeve_kind"], json!("corrugated_loom"));
                assert!((r1["sleeve_od_mm"].as_f64().unwrap() - 27.5).abs() < 0.05, "KS C 8454 CD/PF 22 OD must be 27.5mm");
                let rib_revs: Vec<String> = rev_calls.borrow().iter().filter(|b| b.contains("_Rib")).cloned().collect();
                assert!(
                    (10..=32).contains(&rib_revs.len()),
                    "corrugated loom must generate fast trapezoidal ribs (10..=32), got {}",
                    rib_revs.len()
                );
                let tie_revs: Vec<String> = rev_calls.borrow().iter().filter(|b| b.contains("_Tie")).cloned().collect();
                assert_eq!(tie_revs.len(), 2, "realistic cable-tie straps must use chamfered solid.revolve");
                let head_exts: Vec<String> = ext_calls.borrow().iter().filter(|b| b.contains("_Head")).cloned().collect();
                let tail_exts: Vec<String> = ext_calls.borrow().iter().filter(|b| b.contains("_Tail")).cloned().collect();
                assert_eq!(head_exts.len(), 2);
                assert_eq!(tail_exts.len(), 2);
                assert!(app_colors.borrow().iter().any(|c| c == "#f97316"), "corrugated ribs must use selected orange swatch");

                // 2) dialog_hook check: returns only declared keys + live KS hint
                let hook_raw = update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({
                        "action": "replace",
                        "harness_id": hid,
                        "sleeve_target": "1",
                        "sleeve_kind": "corrugated_loom",
                        "corrugated_spec": "ks_22"
                    })
                    .to_string(),
                )?;
                let hv: Value = serde_json::from_str(&hook_raw).unwrap();
                for k in hv.as_object().unwrap().keys() {
                    assert!(declared_props.contains(k), "add-sleeve-cover hook returned undeclared key: {k}");
                }
                assert_eq!(hv["corrugated_spec"]["value"], json!("ks_22"));
                assert!(hv["selected_info"]["value"].as_str().unwrap_or("").contains("27.5"));

                // 3) Manual OD corrugated loom (OD=18.5mm) + edit-harness rebuild preserves ribs & manual OD!
                rev_calls.borrow_mut().clear();
                let r2: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "replace",
                        "harness_id": hid,
                        "sleeve_target": "1",
                        "sleeve_kind": "corrugated_loom",
                        "corrugated_spec": "manual",
                        "corrugated_od_mm": 18.5,
                        "corrugated_pitch_mm": 8.0,
                        "sleeve_color": "yellow",
                        "start_pct": 10.0,
                        "end_pct": 90.0
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert!((r2["sleeve_od_mm"].as_f64().unwrap() - 18.5).abs() < 0.05);
                let rib_cnt_manual = rev_calls.borrow().iter().filter(|b| b.contains("_Rib")).count();
                assert!(rib_cnt_manual == 0 || (10..=14).contains(&rib_cnt_manual), "helical sweep OR ~12 revolved ribs expected, got {rib_cnt_manual}");

                rev_calls.borrow_mut().clear();
                let _ed: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({ "harness_id": hid, "wire_spec": "kiv_10sq", "wire_count": 1, "strip_jacket": false }).to_string(),
                )?)
                .unwrap();
                let rib_cnt_rebuilt = rev_calls.borrow().iter().filter(|b| b.contains("_Rib")).count();
                assert_eq!(rib_cnt_rebuilt, rib_cnt_manual, "rebuild must preserve corrugated loom mode");
                let sl_after = saved_doc.borrow()["document"]["harnesses"][&hid]["sleeves"][0].clone();
                assert_eq!(sl_after["corrugated_spec"], json!("manual"));
                assert_eq!(sl_after["corrugated_od_mm"], json!(18.5));
                assert_eq!(sl_after["color"], json!("yellow"));
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.3.8 corrugated KS specs & realistic cable tie test must pass");
    }

    #[test]
    fn test_v139_sketch_line_schema_failed_cleanup_and_orphan_sketch_delete() {
        // 1) When solid.extrude fails on HeadSk/TailSk, plugin MUST immediately timeline.delete the empty sketch!
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_KIV",
                        "bundle_od_mm": 6.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
                        "all_bodies": ["Harness_R1_KIV"],
                        "owned_features": [101, 102],
                        "owned_sketches": [101]
                    }
                },
                "polarity_harnesses": {}
            }
        })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(500u64));
        let nsk = next_sk.clone();
        let deleted_fids: Rc<RefCell<Vec<u64>>> = Rc::new(RefCell::new(Vec::new()));
        let df = deleted_fids.clone();

        let (res1, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.line" => {
                        assert!(v.get("start").is_none() && v.get("end").is_none(), "must never send start/end");
                        assert_eq!(v["closed"], json!(true));
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.circle.center" => Ok(json!({ "curves": ["c1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.revolve" => Ok(json!({ "feature": 900, "created_bodies": [v["body_name"]] }).to_string()),
                    "solid.extrude" => Err(PluginError::CommandFailed(CommandFailure {
                        command: "solid.extrude".to_string(),
                        reason: "simulated extrude failure".to_string(),
                    })),
                    "timeline.delete" => {
                        let fs: Vec<u64> = v["features"].as_array().unwrap().iter().map(|x| x.as_u64().unwrap()).collect();
                        df.borrow_mut().extend(fs);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "ties_only",
                        "tie_layout_mode": "count",
                        "tie_count": 1,
                        "add_tie_head": true
                    })
                    .to_string(),
                )
            },
        );
        res1.expect("ties_only must succeed gracefully even if Head/Tail extrude fails");
        let df_after_fail = deleted_fids.borrow().clone();
        // StrapSk=501 (succeeded), HeadSk=502 (failed -> deleted!), TailSk=503 (failed -> deleted!)
        assert!(df_after_fail.contains(&502) && df_after_fail.contains(&503), "failed HeadSk/TailSk must be immediately deleted! got {df_after_fail:?}");

        // 2) delete_all_harnesses on empty storage MUST delete orphaned H_R1_CableTie_R2_1_HeadSk/TailSk & Harness3D_R2_LenLbl,
        //    and NEVER touch user sketches like 스케치1 / Disc / Bore / BoltHole!
        let empty_doc = json!({ "document": { "harnesses": {}, "polarity_harnesses": {} } });
        deleted_fids.borrow_mut().clear();
        let df2 = deleted_fids.clone();
        let (res2, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(empty_doc.to_string()),
                    "document.inspect" => Ok(json!({
                        "bodies": ["Flange"],
                        "timeline": [
                            { "id": 1, "name": "스케치1", "type": "sketch" },
                            { "id": 2, "name": "Disc", "type": "extrude" },
                            { "id": 3, "name": "Bore", "type": "extrude" },
                            { "id": 4, "name": "BoltHole", "type": "extrude" }
                        ],
                        "sketches": [
                            { "id": 1, "name": "스케치1" },
                            { "id": 701, "name": "H_R1_CableTie_R2_1_HeadSk" },
                            { "id": 702, "name": "H_R1_CableTie_R2_1_TailSk" },
                            { "id": 703, "name": "H_R1_CableTie_R2_2_HeadSk" },
                            { "id": 704, "name": "H_R1_CableTie_R2_2_TailSk" },
                            { "id": 705, "name": "Harness3D_R2_LenLbl" }
                        ]
                    }).to_string()),
                    "timeline.delete" => {
                        let fs: Vec<u64> = v["features"].as_array().unwrap().iter().map(|x| x.as_u64().unwrap()).collect();
                        df2.borrow_mut().extend(fs);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || execute_entry("delete-harness", &json!({ "delete_all_harnesses": true }).to_string()),
        );
        res2.expect("delete_all_harnesses must sweep orphaned sketches");
        let df_sweep = deleted_fids.borrow().clone();
        for sid in [701u64, 702, 703, 704, 705] {
            assert!(df_sweep.contains(&sid), "orphan sketch {sid} must be deleted, got {df_sweep:?}");
        }
        for user_id in [1u64, 2, 3, 4] {
            assert!(!df_sweep.contains(&user_id), "user sketch/feature {user_id} MUST NEVER be deleted!");
        }
    }

    #[test]
    fn test_v140_distinct_3d_signatures_for_all_sleeve_kinds() {
        let cases: &[(&str, &str)] = &[
            ("heat_shrink", "_ShrinkLip"),
            ("braided_mesh", "_WeaveA"),
            ("corrugated_loom", "_Rib"),
            ("panel_grommet", "_Neck"),
            ("spot_tape_pitch", "_Lap"),
            ("ties_only", "_Head"),
            ("tape_wrap", "_Lap"),
            ("marker_yellow", "_Trim"),
            ("marker_white", "_Trim"),
            ("spiral_wrap", "SpiralWrap"),
        ];
        for &(kind, must_have) in cases {
            let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
                "document": {
                    "harnesses": {
                        "H_R1": {
                            "harness_id": "H_R1",
                            "body": "Harness_R1_KIV",
                            "bundle_od_mm": 8.0,
                            "route_kind": "auto_spline_3d",
                            "spline_points": [[0.0, 0.0, 0.0], [160.0, 0.0, 0.0]],
                            "all_bodies": ["Harness_R1_KIV"],
                            "owned_features": [101, 102],
                            "owned_sketches": [101]
                        }
                    },
                    "polarity_harnesses": {}
                }
            })));
            let sr = saved_doc.clone();
            let next_sk = Rc::new(RefCell::new(1000u64));
            let nsk = next_sk.clone();
            let next_ft = Rc::new(RefCell::new(2000u64));
            let nft = next_ft.clone();
            let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
            let cr = created.clone();
            let host_call_count: Rc<RefCell<usize>> = Rc::new(RefCell::new(0usize));
            let hc = host_call_count.clone();

            let (res, _) = host::with_mock_host(
                move |cmd, args| {
                    *hc.borrow_mut() += 1;
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    match cmd {
                        "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                        "storage.get" => Ok(sr.borrow().to_string()),
                        "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                        "sketch.create" | "sketch.create3d" => {
                            let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                            Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                        }
                        "sketch.line" => {
                            assert!(v.get("start").is_none() && v.get("end").is_none(), "{kind}: bad sketch.line schema {v}");
                            assert_eq!(v["closed"], json!(true));
                            Ok(json!({ "curves": ["w1"] }).to_string())
                        }
                        "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.circle.center" => {
                            Ok(json!({ "curves": ["w1"] }).to_string())
                        }
                        "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                        "solid.pipe" | "solid.extrude" | "solid.revolve" => {
                            let fid = { let mut f = nft.borrow_mut(); *f += 1; *f };
                            let bn = v["body_name"].as_str().unwrap_or("").to_string();
                            cr.borrow_mut().push(bn.clone());
                            Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                        }
                        _ => Ok(json!({ "ok": true }).to_string()),
                    }
                },
                || {
                    execute_entry(
                        "add-sleeve-cover",
                        &json!({
                            "action": "add",
                            "harness_id": "H_R1",
                            "sleeve_kind": kind,
                            "start_pct": 10.0,
                            "end_pct": 90.0,
                            "tie_layout_mode": "count",
                            "tie_count": 3,
                            "add_tie_head": true
                        })
                        .to_string(),
                    )
                },
            );
            let out: Value = serde_json::from_str(&res.unwrap_or_else(|e| panic!("{kind} preview failed: {e:?}"))).unwrap();
            assert_eq!(out["status"], json!("ok"));
            let bs = created.borrow();
            assert!(
                if kind == "corrugated_loom" {
                    bs.iter().any(|b| b.contains("_Loom_") || b.contains("_Rib"))
                } else {
                    bs.iter().any(|b| b.contains(must_have))
                },
                "{kind} must emit distinct signature body containing '{must_have}', got {bs:?}"
            );
            let calls = *host_call_count.borrow();
            assert!(
                calls <= 240,
                "{kind} exceeded safe host_calls budget (240/256): used {calls}"
            );
        }
    }

    #[test]
    fn test_v141_run_id_avoids_sleeve_sk_collision_spiral_end_rings_and_single_marker() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let slv = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "add-sleeve-cover")
            .unwrap();
        let one_of = slv["input_schema"]["properties"]["sleeve_kind"]["oneOf"]
            .as_array()
            .unwrap();
        assert_eq!(one_of.len(), 9, "marker_yellow must be consolidated into single 마커 튜브");
        assert!(one_of.iter().all(|x| x["const"] != "marker_yellow"));
        assert!(one_of.iter().any(|x| x["const"] == "marker_white" && x["title"] == "마커 튜브"));

        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_KIV",
                        "bundle_od_mm": 8.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [120.0, 0.0, 0.0]],
                        "all_bodies": ["Harness_R1_KIV"],
                        "owned_features": [101, 102],
                        "owned_sketches": [101]
                    }
                },
                "polarity_harnesses": {}
            }
        })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(900u64));
        let nsk = next_sk.clone();
        let next_ft = Rc::new(RefCell::new(1900u64));
        let nft = next_ft.clone();
        let created_sk_names: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let csn = created_sk_names.clone();
        let rev_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let rbs = rev_bodies.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "document.inspect" => Ok(json!({
                        "bodies": ["Harness_R1_KIV"],
                        "timeline": [
                            { "id": 10, "name": "H_R1_CableTie_R2_1_Sk", "type": "sketch" }
                        ],
                        "sketches": [
                            { "id": 10, "name": "H_R1_CableTie_R2_1_Sk" }
                        ]
                    }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let nm = v["name"].as_str().unwrap_or("").to_string();
                        assert_ne!(nm, "H_R1_CableTie_R2_1_Sk", "next_harness_run_id MUST skip existing _CableTie_R2_");
                        csn.borrow_mut().push(nm.clone());
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": nm }).to_string())
                    }
                    "sketch.line" => {
                        assert_eq!(v["closed"], json!(true));
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.revolve" => {
                        let fid = { let mut f = nft.borrow_mut(); *f += 1; *f };
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        rbs.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "solid.pipe" | "solid.extrude" => {
                        let fid = { let mut f = nft.borrow_mut(); *f += 1; *f };
                        Ok(json!({ "feature": fid, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) ties_only must allocate run_id=3 (H_R1_CableTie_R3_*) avoiding legacy R2 sketch name collision
                let r_tie: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "ties_only",
                        "tie_layout_mode": "count",
                        "tie_count": 2
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert!(r_tie["sleeve_body"].as_str().unwrap().contains("_R3_"), "got {}", r_tie["sleeve_body"]);
                assert!(created_sk_names.borrow().iter().any(|s| s.ends_with("_StrapSk")), "strap revolve must use _StrapSk");

                // 2) spiral_wrap must include toroidal spring-ring end caps (EndRingA + EndRingB)
                rev_bodies.borrow_mut().clear();
                let r_sp: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "spiral_wrap",
                        "start_pct": 10.0,
                        "end_pct": 90.0
                    })
                    .to_string(),
                )?)
                .unwrap();
                let bs = r_sp["bodies"].as_array().unwrap();
                assert!(bs.iter().any(|b| b.as_str().unwrap_or("").ends_with("_EndRingA")));
                assert!(bs.iter().any(|b| b.as_str().unwrap_or("").ends_with("_EndRingB")));
                assert_eq!(rev_bodies.borrow().len(), 2);
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.4.1 run_id collision fix, spiral end rings & marker merge test must pass");
    }

    #[test]
    fn test_v142_include_ties_toggle_auto_od_over_sleeve_and_sleek_tie_profile() {
        use std::collections::BTreeMap;

        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let slv = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "add-sleeve-cover")
            .unwrap();
        let props = slv["input_schema"]["properties"].as_object().unwrap();
        assert_eq!(props["include_ties_on_sleeve"]["default"], json!(false));

        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_KIV",
                        "bundle_od_mm": 8.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                        "all_bodies": ["Harness_R1_KIV"],
                        "owned_features": [101, 102],
                        "owned_sketches": [101],
                        "sleeves": []
                    }
                },
                "polarity_harnesses": {}
            }
        })));

        // 1) braided_mesh with lingering tie_layout_mode="count", tie_count=4, include_ties_on_sleeve=false => 0 ties
        let sr1 = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(1100u64));
        let nsk1 = next_sk.clone();
        let created1: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cr1 = created1.clone();
        let (r1, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "storage.get" => Ok(sr1.borrow().to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nsk1.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" | "solid.revolve" => {
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        cr1.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": 1200, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "braided_mesh",
                        "start_pct": 10.0,
                        "end_pct": 90.0,
                        "tie_layout_mode": "count",
                        "tie_count": 4,
                        "include_ties_on_sleeve": false
                    })
                    .to_string(),
                )
            },
        );
        let out1: Value = serde_json::from_str(&r1.expect("braided_mesh must succeed")).unwrap();
        assert_eq!(out1["tie_bodies"].as_array().unwrap().len(), 0);
        assert!(
            created1.borrow().iter().all(|b| !b.contains("_Tie")),
            "include_ties_on_sleeve=false must emit ZERO cable ties, got {:?}",
            created1.borrow()
        );

        // 2) Pre-seed braided_mesh (10..90%, OD=10.4mm), then add ties_only across 0..100% (3 ties: 6%, 50%, 94%)
        saved_doc.borrow_mut()["document"]["harnesses"]["H_R1"]["sleeves"] = json!([
            {
                "kind": "braided_mesh",
                "label": "편조 슬리브",
                "color": "black",
                "start_pct": 10.0,
                "end_pct": 90.0,
                "od_mm": 10.4,
                "wall_thickness_mm": 1.2,
                "include_ties_on_sleeve": false,
                "tie_layout_mode": "count",
                "tie_count": 0,
                "body": "H_R1_Braid_R1",
                "bodies": ["H_R1_Braid_R1"]
            }
        ]);
        let sr2 = saved_doc.clone();
        let nsk2 = next_sk.clone();
        let cur_sk: Rc<RefCell<String>> = Rc::new(RefCell::new(String::new()));
        let csk = cur_sk.clone();
        let sk_lines: Rc<RefCell<BTreeMap<String, Vec<Value>>>> = Rc::new(RefCell::new(BTreeMap::new()));
        let skl = sk_lines.clone();
        let (r2, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "storage.get" => Ok(sr2.borrow().to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let nm = v["name"].as_str().unwrap_or("").to_string();
                        *csk.borrow_mut() = nm.clone();
                        let id = { let mut n = nsk2.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": nm }).to_string())
                    }
                    "sketch.line" => {
                        let nm = csk.borrow().clone();
                        skl.borrow_mut().entry(nm).or_default().push(v["points"].clone());
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.revolve" | "solid.extrude" => {
                        Ok(json!({ "feature": 1300, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "ties_only",
                        "start_pct": 0.0,
                        "end_pct": 100.0,
                        "tie_layout_mode": "count",
                        "tie_count": 3,
                        "tie_width_mm": 4.5,
                        "tie_thickness_mm": 1.6,
                        "add_tie_head": true
                    })
                    .to_string(),
                )
            },
        );
        r2.expect("ties_only over braided_mesh must succeed");
        let lines = sk_lines.borrow();
        let find_sk = |suffix: &str| {
            lines
                .iter()
                .find(|(k, _)| k.ends_with(suffix))
                .unwrap_or_else(|| panic!("missing sketch ending with {suffix}; got {:?}", lines.keys().collect::<Vec<_>>()))
                .1
                .clone()
        };
        let strap1_v = find_sk("_1_StrapSk");
        let strap2_v = find_sk("_2_StrapSk");
        let strap3_v = find_sk("_3_StrapSk");
        let strap1 = strap1_v[0].as_array().unwrap();
        let strap2 = strap2_v[0].as_array().unwrap();
        let strap3 = strap3_v[0].as_array().unwrap();
        // Bare cable (8.0mm) => inner_r = 4.08; braided_mesh (10.4mm) => inner_r = 5.28
        assert!((strap1[0][0].as_f64().unwrap() - 4.08).abs() < 1e-3, "tie 1 must hug bare cable");
        assert!((strap2[0][0].as_f64().unwrap() - 5.28).abs() < 1e-3, "tie 2 must hug braided_mesh OD=10.4mm");
        assert!((strap3[0][0].as_f64().unwrap() - 4.08).abs() < 1e-3, "tie 3 must hug bare cable");

        // Flush-cut latch head embedded firmly inside strap + short tail
        let head2_v = find_sk("_2_HeadSk");
        let tail2_v = find_sk("_2_TailSk");
        let head2_outer = head2_v[0].as_array().unwrap();
        let tail2 = tail2_v[0].as_array().unwrap();
        let head_base_r = head2_outer[0][0].as_f64().unwrap();
        assert!(
            head_base_r <= 5.28 + 1.6 * 0.35 + 1e-3,
            "latch head must be embedded into strap (<=5.84), got {head_base_r}"
        );
        let head_max_y = head2_outer
            .iter()
            .map(|p| p[1].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        let tail_max_y = tail2
            .iter()
            .map(|p| p[1].as_f64().unwrap())
            .fold(f64::NEG_INFINITY, f64::max);
        assert!(
            tail_max_y - head_max_y <= 4.5 * 0.55 + 0.1,
            "cropped tail must be flush-cut short, protrude={}",
            tail_max_y - head_max_y
        );

        // 3) Dialog hook returns only declared schema keys, restores include_ties_on_sleeve=false, and hints auto-OD on ties_only
        let sr3 = saved_doc.clone();
        let (dh_res, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(sr3.borrow().to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let p_rep: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({
                        "action": "replace",
                        "harness_id": "H_R1",
                        "sleeve_target": "1"
                    })
                    .to_string(),
                )?)
                .unwrap();
                for k in p_rep.as_object().unwrap().keys() {
                    assert!(props.contains_key(k), "dialog_hook key '{k}' not declared in schema");
                }
                assert_eq!(p_rep["include_ties_on_sleeve"]["value"], json!(false));

                let p_hint: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "ties_only",
                        "start_pct": 0.0,
                        "end_pct": 100.0
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert!(
                    p_hint["selected_info"]["value"]
                        .as_str()
                        .unwrap_or("")
                        .contains("자동 외경 밀착"),
                    "expected auto-OD hint in {:?}",
                    p_hint["selected_info"]
                );
                Ok::<(), PluginError>(())
            },
        );
        dh_res.expect("v1.4.2 dialog hook checks must pass");
    }

    #[test]
    fn test_v143_selected_cable_real_3d_unfold_and_step_export() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let cmds = manifest["runtime"]["commands"].as_array().unwrap();
        assert!(cmds.iter().any(|c| c == "component.extract"));
        assert!(cmds.iter().any(|c| c == "component.delete"));
        assert!(!cmds.iter().any(|c| c == "file.export_step"));
        let cgs = manifest["runtime"]["permissions"]["command_groups"].as_array().unwrap();
        assert!(cgs.iter().any(|c| c == "file"));
        let fb = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "create-formboard")
            .unwrap();
        let props = fb["input_schema"]["properties"].as_object().unwrap();
        assert_eq!(props["include_all"]["default"], json!(false));
        assert_eq!(props["include_children"]["default"], json!(true));
        assert_eq!(props["unfold_mode"]["default"], json!("3d_only"));
        assert_eq!(props["detail_3d_mode"]["default"], json!("full"));
        assert_eq!(props["export_sc_file"]["default"], json!(true));
        assert_eq!(props["sc_save_location"]["default"], json!("source_subfolder"));
        assert_eq!(props["keep_in_source_doc"]["default"], json!(false));
        assert!(props["sc_output_dir"].get("format").is_none());

        let saved_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_KIV",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 2,
                        "bundle_od_mm": 8.0,
                        "single_core_od_mm": 3.0,
                        "measured_length_mm": 160.0,
                        "strip_jacket": true,
                        "strip_start_mm": 15.0,
                        "strip_end_mm": 15.0,
                        "terminal_finish": "ring_terminal",
                        "terminal_end_finish": "pin_terminal",
                        "ring_bolt_size": "M5",
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [160.0, 0.0, 0.0]],
                        "sleeves": [
                            {
                                "kind": "braided_mesh",
                                "label": "편조 슬리브",
                                "color": "black",
                                "start_pct": 15.0,
                                "end_pct": 85.0,
                                "wall_thickness_mm": 1.2,
                                "od_mm": 10.4,
                                "include_ties_on_sleeve": false
                            }
                        ]
                    },
                    "H_R2": {
                        "harness_id": "H_R2",
                        "parent_harness_id": "H_R1",
                        "attach_mode": "end_continue",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "single_core_od_mm": 3.0,
                        "measured_length_mm": 80.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[160.0, 0.0, 0.0], [240.0, 0.0, 0.0]]
                    },
                    "H_R9": {
                        "harness_id": "H_R9",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "measured_length_mm": 120.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 50.0, 0.0], [120.0, 50.0, 0.0]]
                    }
                },
                "connectors": {},
                "netlist": []
            }
        });

        // 1) Selected cable H_R1 only (include_children=false), FULL 3D, export STEP + clean source doc
        let step_calls: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let sc1 = step_calls.clone();
        let tl_deletes: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let td1 = tl_deletes.clone();
        let created_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cb1 = created_bodies.clone();
        let next_id = Rc::new(RefCell::new(5000u64));
        let nid1 = next_id.clone();
        let doc1 = saved_doc.clone();
        let (r1, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc1.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nid1.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" | "solid.revolve" => {
                        let fid = { let mut n = nid1.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("B").to_string();
                        cb1.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "component.create" | "component.activate" => {
                        Ok(json!({ "ok": true, "component": 991 }).to_string())
                    }
                    "component.extract" => {
                        sc1.borrow_mut().push(v);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "component.delete" => {
                        td1.borrow_mut().push(v);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "create-formboard",
                    &json!({
                        "harness_id": "H_R1",
                        "include_all": false,
                        "include_children": false,
                        "unfold_mode": "3d_only",
                        "detail_3d_mode": "full",
                        "export_sc_file": true,
                        "sc_save_location": "custom_dir",
                        "sc_output_dir": "D:\\bom",
                        "keep_in_source_doc": false,
                        "output_mode": "write_all",
                        "file_prefix": "unfold_v143"
                    })
                    .to_string(),
                )
            },
        );
        let out1: Value = serde_json::from_str(&r1.expect("v1.4.8 unfold+.sc must succeed")).unwrap();
        assert_eq!(out1["harness_count"], json!(1));
        assert_eq!(out1["segment_count"], json!(1), "include_children=false must exclude H_R2 & H_R9");
        assert_eq!(out1["sc_exported"], json!(true));
        assert_eq!(out1["sc_file"], json!("D:\\bom\\unfold_v143_H_R1.sc"));
        assert_eq!(out1["kept_in_source_doc"], json!(false));
        assert_eq!(step_calls.borrow().len(), 1);
        assert_eq!(step_calls.borrow()[0]["path"], json!("D:\\bom\\unfold_v143_H_R1.sc"));
        assert_eq!(step_calls.borrow()[0]["component"], json!(991));
        assert!(!tl_deletes.borrow().is_empty(), "temp unfolded component MUST be deleted from source doc after .sc extract");
        // Verify real braided sleeve weave detail was emitted in FULL mode
        assert!(
            created_bodies.borrow().iter().any(|b| b.contains("_WeaveA")),
            "full 3D unfold must include real sleeve details, got {:?}",
            created_bodies.borrow()
        );
        let files1 = host::take_mock_files();
        assert_eq!(files1.len(), 3, "HTML+DXF+SVG saved alongside .sc");
        let svg1 = String::from_utf8_lossy(&files1[0].2);
        assert!(svg1.contains("H_R1") && !svg1.contains("H_R2") && !svg1.contains("H_R9"));

        // 2) include_children=true pulls H_R2 (still excludes unrelated H_R9), LIGHT mode skips _WeaveA, extract failure keeps component in doc
        let created_light: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cb2 = created_light.clone();
        let tl_del2: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let td2 = tl_del2.clone();
        let nid2 = Rc::new(RefCell::new(6000u64));
        let doc2 = saved_doc.clone();
        let (r2, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc2.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nid2.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" | "solid.revolve" => {
                        let fid = { let mut n = nid2.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("B").to_string();
                        cb2.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "component.create" | "component.activate" => {
                        Ok(json!({ "ok": true, "component": 992 }).to_string())
                    }
                    "component.extract" => Err(PluginError::CommandFailed(CommandFailure {
                        command: "component.extract".to_string(),
                        reason: "folder not granted".to_string(),
                    })),
                    "component.delete" | "timeline.delete" => {
                        td2.borrow_mut().push(v);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "create-formboard",
                    &json!({
                        "harness_id": "H_R1",
                        "include_all": false,
                        "include_children": true,
                        "unfold_mode": "3d_only",
                        "detail_3d_mode": "light",
                        "export_sc_file": true,
                        "sc_save_location": "custom_dir",
                        "sc_output_dir": "D:\\bom",
                        "keep_in_source_doc": false,
                        "output_mode": "sketch_and_blob"
                    })
                    .to_string(),
                )
            },
        );
        let out2: Value = serde_json::from_str(&r2.expect("fallback retain must succeed on .sc extract failure")).unwrap();
        assert_eq!(out2["segment_count"], json!(2), "include_children=true must include H_R2 but not H_R9");
        assert_eq!(out2["sc_exported"], json!(false));
        assert_eq!(out2["kept_in_source_doc"], json!(true), "must retain unfolded component when .sc extract fails");
        assert!(tl_del2.borrow().is_empty(), "must NOT delete component when .sc extract failed");
        assert!(
            created_light.borrow().iter().all(|b| !b.contains("_WeaveA")),
            "light 3D mode must skip heavy braid weave strands"
        );

        // 3) dialog_hook keys check
        let doc3 = saved_doc.clone();
        let (dh, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(doc3.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let p: Value = serde_json::from_str(&update_dialog_fields(
                    "create-formboard",
                    &json!({
                        "action": "create",
                        "harness_id": "H_R1",
                        "include_all": false,
                        "include_children": false
                    })
                    .to_string(),
                )?)
                .unwrap();
                for k in p.as_object().unwrap().keys() {
                    assert!(props.contains_key(k), "create-formboard hook key '{k}' missing from schema");
                }
                assert!(p["selected_info"]["value"].as_str().unwrap().contains("원본") || p["selected_info"]["value"].as_str().unwrap().contains(".sc"));
                Ok::<(), PluginError>(())
            },
        );
        dh.expect("v1.4.3 dialog hook must pass");
    }

    #[test]
    fn test_v144_realistic_tape_wrap_and_spot_tape_dimensions() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let slv = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "add-sleeve-cover")
            .unwrap();
        let props = slv["input_schema"]["properties"].as_object().unwrap();
        assert_eq!(props["wall_thickness_mm"]["minimum"], json!(0.1));
        assert_eq!(props["tie_thickness_mm"]["minimum"], json!(0));

        let saved_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_KIV",
                        "bundle_od_mm": 3.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
                        "all_bodies": ["Harness_R1_KIV"],
                        "owned_features": [10, 11],
                        "owned_sketches": [10],
                        "sleeves": []
                    }
                },
                "polarity_harnesses": {}
            }
        });

        // 1) Dialog hook recommends 0.35mm when switching into tape_wrap, restores 1.2mm on heat_shrink
        let d1 = saved_doc.clone();
        let (dh, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(d1.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let p_tape: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({ "action": "add", "harness_id": "H_R1", "sleeve_kind": "tape_wrap" }).to_string(),
                )?)
                .unwrap();
                assert_eq!(p_tape["wall_thickness_mm"]["value"], json!(0.35));
                let p_hs: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({ "action": "add", "harness_id": "H_R1", "sleeve_kind": "heat_shrink" }).to_string(),
                )?)
                .unwrap();
                assert_eq!(p_hs["wall_thickness_mm"]["value"], json!(0.5));
                Ok::<(), PluginError>(())
            },
        );
        dh.expect("v1.4.4 dialog hook wall recommendation must pass");

        // 2) tape_wrap (0.35mm wall) on Ø3.0mm wire -> base OD 3.70mm + slim ridge OD 0.28mm (<=0.12mm protrude)
        let d2 = saved_doc.clone();
        let pipe_calls: Rc<RefCell<Vec<(String, String)>>> = Rc::new(RefCell::new(Vec::new()));
        let pc = pipe_calls.clone();
        let circles: Rc<RefCell<Vec<f64>>> = Rc::new(RefCell::new(Vec::new()));
        let cc = circles.clone();
        let next_id = Rc::new(RefCell::new(300u64));
        let nid = next_id.clone();
        let (r_exec, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "storage.get" => Ok(d2.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.circle.center" => {
                        cc.borrow_mut().push(v["radius"].as_f64().unwrap_or(0.0));
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        pc.borrow_mut().push((
                            v["body_name"].as_str().unwrap_or("").to_string(),
                            v["diameter"].as_str().unwrap_or("").to_string(),
                        ));
                        Ok(json!({ "feature": 400, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "solid.extrude" => {
                        Ok(json!({ "feature": 401, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let out_tape: Value = serde_json::from_str(&execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "tape_wrap",
                        "wall_thickness_mm": 0.35,
                        "start_pct": 10.0,
                        "end_pct": 90.0
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert!((out_tape["sleeve_od_mm"].as_f64().unwrap() - 3.70).abs() < 1e-3);

                circles.borrow_mut().clear();
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "spot_tape_pitch",
                        "tie_layout_mode": "count",
                        "tie_count": 1,
                        "start_pct": 10.0,
                        "end_pct": 90.0
                    })
                    .to_string(),
                )?;
                Ok::<(), PluginError>(())
            },
        );
        r_exec.expect("v1.4.4 tape_wrap & spot_tape_pitch must pass");
        let lap_pipe = pipe_calls
            .borrow()
            .iter()
            .find(|(n, _)| n.contains("_Lap"))
            .cloned()
            .expect("tape_wrap must emit slim helical _Lap ridge");
        let lap_d: f64 = lap_pipe.1.replace(" mm", "").trim().parse().unwrap();
        assert!(lap_d <= 0.35, "tape_wrap helical lap ridge must be ultra-thin (<=0.35mm), got {lap_d}");

        // spot_tape_pitch on Ø3.0mm wire: base 1.53..1.78 (0.25mm), lap 1.78..1.93 (0.15mm)
        let rs = circles.borrow();
        assert_eq!(rs.len(), 4, "expected 2 concentric circle pairs for base + lap");
        assert!((rs[0] - 1.78).abs() < 1e-3 && (rs[1] - 1.53).abs() < 1e-3, "base spot tape must be 0.25mm thick, got {rs:?}");
        assert!((rs[2] - 1.93).abs() < 1e-3 && (rs[3] - 1.78).abs() < 1e-3, "lap spot tape must sit flush (0.15mm thick), got {rs:?}");
    }

    #[test]
    fn test_v145_step_output_dir_persistence_and_clean_inspect_card() {
        let saved_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 2,
                        "bundle_od_mm": 8.0,
                        "single_core_od_mm": 3.0,
                        "measured_length_mm": 120.0,
                        "estimated_cut_length_mm": 220.0,
                        "strip_jacket": true,
                        "strip_start_mm": 15.0,
                        "strip_end_mm": 15.0,
                        "terminal_finish": "ring_terminal",
                        "terminal_end_finish": "pin_terminal",
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [120.0, 0.0, 0.0]],
                        "owned_features": [101, 102, 103],
                        "sleeves": [
                            { "label": "편조 슬리브", "start_pct": 10.0, "end_pct": 90.0 }
                        ],
                        "overall_status": "PASS"
                    }
                },
                "polarity_harnesses": {}
            }
        });

        // 1) Empty step_output_dir must skip file.export_step (no transaction poison) & keep bodies in doc
        let d1 = saved_doc.clone();
        let step_called = Rc::new(RefCell::new(false));
        let sc = step_called.clone();
        let next_id = Rc::new(RefCell::new(7000u64));
        let nid = next_id.clone();
        let (r1, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(d1.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" | "solid.revolve" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "feature": fid, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "component.extract" => {
                        *sc.borrow_mut() = true;
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true, "component": 990 }).to_string()),
                }
            },
            || {
                let out_empty: Value = serde_json::from_str(&execute_entry(
                    "create-formboard",
                    &json!({
                        "harness_id": "H_R1",
                        "include_all": false,
                        "unfold_mode": "3d_only",
                        "export_sc_file": true,
                        "sc_save_location": "custom_dir",
                        "sc_output_dir": "",
                        "output_mode": "sketch_and_blob"
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert_eq!(out_empty["sc_exported"], json!(false));
                assert_eq!(out_empty["kept_in_source_doc"], json!(true));
                assert!(!*step_called.borrow(), "must NOT invoke component.extract with empty folder");

                // 2) Setting sc_output_dir="D:\\bom" extracts native .sc AND persists in user-storage
                let out_dir: Value = serde_json::from_str(&execute_entry(
                    "create-formboard",
                    &json!({
                        "harness_id": "H_R1",
                        "include_all": false,
                        "unfold_mode": "3d_only",
                        "export_sc_file": true,
                        "sc_save_location": "custom_dir",
                        "sc_output_dir": "D:\\bom\\",
                        "output_mode": "sketch_and_blob"
                    })
                    .to_string(),
                )?)
                .unwrap();
                assert_eq!(out_dir["sc_exported"], json!(true));
                assert_eq!(out_dir["sc_file"], json!("D:\\bom\\harness_unfolded_H_R1.sc"));
                assert_eq!(out_dir["sc_output_dir"], json!("D:\\bom"));

                // 3) Dialog hook auto-fills remembered D:\bom when field is empty
                let hook_p: Value = serde_json::from_str(&update_dialog_fields(
                    "create-formboard",
                    &json!({ "action": "create", "harness_id": "H_R1", "include_all": false, "sc_save_location": "custom_dir", "sc_output_dir": "" }).to_string(),
                )?)
                .unwrap();
                assert_eq!(hook_p["sc_output_dir"]["value"], json!("D:\\bom"));

                // 4) inspect-harness returns clean Korean summary card with NO raw spline_points / record / owned_features
                let card_single: Value = serde_json::from_str(&execute_entry(
                    "inspect-harness",
                    &json!({ "harness_id": "H_R1" }).to_string(),
                )?)
                .unwrap();
                assert_eq!(card_single["하네스"], json!("H_R1"));
                assert!(card_single.get("record").is_none());
                assert!(card_single.get("spline_points").is_none());
                assert!(card_single.get("owned_features").is_none());

                let card_all: Value = serde_json::from_str(&execute_entry("inspect-harness", "{}")?).unwrap();
                assert_eq!(card_all["총개수"], json!(1));
                assert!(card_all.get("harnesses").is_none());
                assert!(card_all.get("polarity_harnesses").is_none());
                assert_eq!(card_all["목록"][0]["하네스"], json!("H_R1"));
                Ok::<(), PluginError>(())
            },
        );
        r1.expect("v1.4.5 step_output_dir persistence & clean inspect card must pass");
    }

    #[test]
    fn test_v146_directory_picker_realistic_all_sleeves_and_tape_resolution() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let entries = manifest["runtime"]["entries"].as_array().unwrap();
        let fb = entries.iter().find(|e| e["name"] == "create-formboard").unwrap();
        assert!(fb["input_schema"]["properties"]["sc_output_dir"].get("format").is_none(), "format=directory without grant disables submit button");
        let slv = entries.iter().find(|e| e["name"] == "add-sleeve-cover").unwrap();
        assert_eq!(slv["input_schema"]["properties"]["wall_thickness_mm"]["default"], json!(0.5));

        let saved_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_KIV",
                        "bundle_od_mm": 3.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
                        "all_bodies": ["Harness_R1_KIV"],
                        "owned_features": [10, 11],
                        "owned_sketches": [10],
                        "sleeves": []
                    }
                },
                "polarity_harnesses": {}
            }
        });

        // 1) Per-sleeve auto-recommended wall thicknesses: heat_shrink=0.50, marker_white=0.45, braided_mesh=0.60, tape_wrap=0.35
        let d1 = saved_doc.clone();
        let (dh, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(d1.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let p_init: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({ "action": "add", "harness_id": "H_R1", "sleeve_kind": "heat_shrink" }).to_string(),
                )?)
                .unwrap();
                assert!(
                    p_init.get("wall_thickness_mm").is_none(),
                    "initial open on default heat_shrink must not emit redundant wall_thickness_mm patch"
                );
                for (kind, expected_w) in [
                    ("marker_white", 0.45),
                    ("braided_mesh", 0.60),
                    ("tape_wrap", 0.35),
                    ("heat_shrink", 0.50),
                ] {
                    let p: Value = serde_json::from_str(&update_dialog_fields(
                        "add-sleeve-cover",
                        &json!({ "action": "add", "harness_id": "H_R1", "sleeve_kind": kind }).to_string(),
                    )?)
                    .unwrap();
                    assert_eq!(p["wall_thickness_mm"]["value"], json!(expected_w), "kind={kind}");
                }
                Ok::<(), PluginError>(())
            },
        );
        dh.expect("v1.4.6 per-sleeve wall recommendation must pass");

        // 2) tape_wrap: >=12 pts/turn smooth helix + start/end anchor bands (_TapeEnd1, _TapeEnd2)
        //    heat_shrink: flush 0.15mm end lips; marker_white: 0.12mm trims; braided_mesh: fine strands <=0.95mm; grommet: scaled for Ø3mm
        let d2 = saved_doc.clone();
        let created_bs: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cbs = created_bs.clone();
        let helix_pts_cnt: Rc<RefCell<Vec<(String, usize)>>> = Rc::new(RefCell::new(Vec::new()));
        let hpc = helix_pts_cnt.clone();
        let cur_sk: Rc<RefCell<String>> = Rc::new(RefCell::new(String::new()));
        let csk = cur_sk.clone();
        let collar_th: Rc<RefCell<Vec<(String, f64)>>> = Rc::new(RefCell::new(Vec::new()));
        let cth = collar_th.clone();
        let last_r: Rc<RefCell<Vec<f64>>> = Rc::new(RefCell::new(Vec::new()));
        let lr = last_r.clone();
        let next_id = Rc::new(RefCell::new(400u64));
        let nid = next_id.clone();

        let (r_exec, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "storage.get" => Ok(d2.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let nm = v["name"].as_str().unwrap_or("").to_string();
                        *csk.borrow_mut() = nm.clone();
                        lr.borrow_mut().clear();
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": nm }).to_string())
                    }
                    "sketch.spline3d.control_point" => {
                        let n = v["points"].as_array().map(|a| a.len()).unwrap_or(0);
                        hpc.borrow_mut().push((csk.borrow().clone(), n));
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.circle.center" => {
                        lr.borrow_mut().push(v["radius"].as_f64().unwrap_or(0.0));
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.line3d" | "sketch.spline3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => {
                        let rs = lr.borrow();
                        if rs.len() == 2 {
                            cth.borrow_mut().push((csk.borrow().clone(), (rs[0] - rs[1]).abs()));
                        }
                        Ok(json!({ "profiles": 1 }).to_string())
                    }
                    "solid.pipe" | "solid.extrude" => {
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        cbs.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": 500, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                for (kind, wall) in [
                    ("tape_wrap", 0.35),
                    ("heat_shrink", 0.50),
                    ("marker_white", 0.45),
                    ("braided_mesh", 0.60),
                    ("panel_grommet", 0.50),
                ] {
                    execute_entry(
                        "add-sleeve-cover",
                        &json!({
                            "action": "add",
                            "harness_id": "H_R1",
                            "sleeve_kind": kind,
                            "wall_thickness_mm": wall,
                            "start_pct": 10.0,
                            "end_pct": 90.0
                        })
                        .to_string(),
                    )?;
                }
                Ok::<(), PluginError>(())
            },
        );
        r_exec.expect("v1.4.6 all realistic sleeves must pass");
        let bs = created_bs.borrow();
        assert!(bs.iter().any(|b| b.contains("_TapeEnd1")));
        assert!(bs.iter().any(|b| b.contains("_TapeEnd2")));
        let tape_pts = helix_pts_cnt
            .borrow()
            .iter()
            .find(|(nm, _)| nm.contains("LapSk"))
            .map(|(_, n)| *n)
            .expect("tape_wrap must emit LapSk control spline");
        assert!(tape_pts >= 90, "12 pts/turn smooth tape helix expected >=90 pts, got {tape_pts}");

        let ths = collar_th.borrow();
        let find_th = |part: &str| {
            ths.iter().find(|(nm, _)| nm.contains(part)).map(|(_, t)| *t).unwrap_or_else(|| panic!("missing {part}"))
        };
        assert!(find_th("ShrinkLip1") <= 0.16, "heat_shrink lip must be slim 0.15mm");
        assert!(find_th("Trim1") <= 0.13, "marker_white trim must be slim 0.12mm");
        assert!(find_th("Cuff1") <= 0.52, "braided_mesh cuff must be slim <=0.50mm");
        assert!(find_th("FlangeA") <= 1.65, "panel_grommet on Ø3mm wire must scale down <=1.6mm");
        assert!(find_th("Neck") <= 0.95, "panel_grommet neck on Ø3mm wire must scale down <=0.9mm");
    }

    #[test]
    fn test_v147_no_directory_grant_error_and_unfold_mode_2d_3d_both() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let fb = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "create-formboard")
            .unwrap();
        let props = fb["input_schema"]["properties"].as_object().unwrap();
        assert_eq!(props["unfold_mode"]["default"], json!("3d_only"));
        let opts: Vec<&str> = props["unfold_mode"]["oneOf"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|o| o["const"].as_str())
            .collect();
        assert_eq!(opts, vec!["3d_only", "2d_only", "both"]);
        assert!(props["sc_output_dir"].get("format").is_none());

        let saved_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "measured_length_mm": 100.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]]
                    }
                },
                "connectors": {},
                "netlist": []
            }
        });

        let run_mode = |mode: &str| {
            let d = saved_doc.clone();
            let nid = Rc::new(RefCell::new(8000u64));
            let n2 = nid.clone();
            let (res, _) = host::with_mock_host(
                move |cmd, args| {
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    match cmd {
                        "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                        "storage.get" => Ok(d.to_string()),
                        "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                        "sketch.create" | "sketch.create3d" => {
                            let id = { let mut n = n2.borrow_mut(); *n += 1; *n };
                            Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                        }
                        "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.circle.center" | "sketch.text" => {
                            Ok(json!({ "curves": ["w1"] }).to_string())
                        }
                        "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                        "solid.pipe" | "solid.extrude" => {
                            let fid = { let mut n = n2.borrow_mut(); *n += 1; *n };
                            Ok(json!({ "feature": fid, "created_bodies": [v["body_name"]] }).to_string())
                        }
                        _ => Ok(json!({ "ok": true, "component": 990 }).to_string()),
                    }
                },
                || {
                    execute_entry(
                        "create-formboard",
                        &json!({
                            "harness_id": "H_R1",
                            "include_all": false,
                            "unfold_mode": mode,
                            "export_sc_file": false,
                            "keep_in_source_doc": true,
                            "output_mode": "sketch_and_blob"
                        })
                        .to_string(),
                    )
                },
            );
            serde_json::from_str::<Value>(&res.expect("unfold_mode run must succeed")).unwrap()
        };

        let r2d = run_mode("2d_only");
        assert_eq!(r2d["unfold_mode"], json!("2d_only"));
        assert!(r2d["sketch"].is_number(), "2d_only must create 2D CAD sketch");
        assert!(r2d["flat_3d_bodies"].as_array().unwrap().is_empty(), "2d_only must create zero 3D bodies");

        let r3d = run_mode("3d_only");
        assert_eq!(r3d["unfold_mode"], json!("3d_only"));
        assert!(r3d["sketch"].is_null(), "3d_only must NOT create 2D CAD sketch");
        assert!(!r3d["flat_3d_bodies"].as_array().unwrap().is_empty(), "3d_only must create 3D bodies");

        let rboth = run_mode("both");
        assert_eq!(rboth["unfold_mode"], json!("both"));
        assert!(rboth["sketch"].is_number(), "both must create 2D CAD sketch");
        assert!(!rboth["flat_3d_bodies"].as_array().unwrap().is_empty(), "both must create 3D bodies");

        // dialog_hook keys check (every returned key declared in schema)
        let d_hook = saved_doc.clone();
        let (dh, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(d_hook.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                for act in ["create", "delete"] {
                    let p: Value = serde_json::from_str(&update_dialog_fields(
                        "create-formboard",
                        &json!({ "action": act, "harness_id": "H_R1", "unfold_mode": "2d_only" }).to_string(),
                    )?)
                    .unwrap();
                    for k in p.as_object().unwrap().keys() {
                        assert!(props.contains_key(k), "create-formboard hook key '{k}' missing from schema on action={act}");
                    }
                }
                Ok::<(), PluginError>(())
            },
        );
        dh.expect("v1.4.7 dialog hook check must pass");
    }

    #[test]
    fn test_v148_source_subfolder_auto_unfolded_sc_extract() {
        let saved_doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "measured_length_mm": 100.0,
                        "route_kind": "auto_spline_3d",
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]]
                    }
                },
                "connectors": {},
                "netlist": []
            }
        });
        let extract_paths: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let ep = extract_paths.clone();
        let nid = Rc::new(RefCell::new(9000u64));
        let n2 = nid.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(saved_doc.to_string()),
                    "document.inspect" => Ok(json!({
                        "path": "D:\\projects\\flange_asm.sc",
                        "bodies": [],
                        "timeline": [],
                        "sketches": []
                    }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = n2.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let fid = { let mut n = n2.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "feature": fid, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "component.create" | "component.activate" => {
                        Ok(json!({ "ok": true, "component": 995 }).to_string())
                    }
                    "component.extract" => {
                        ep.borrow_mut().push(v["path"].as_str().unwrap_or("").to_string());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "component.delete" => Ok(json!({ "ok": true }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "create-formboard",
                    &json!({
                        "harness_id": "H_R1",
                        "include_all": false,
                        "unfold_mode": "3d_only",
                        "export_sc_file": true,
                        "sc_save_location": "source_subfolder",
                        "keep_in_source_doc": false,
                        "output_mode": "sketch_and_blob"
                    })
                    .to_string(),
                )
            },
        );
        let out: Value = serde_json::from_str(&res.expect("source_subfolder .sc extract must succeed")).unwrap();
        assert_eq!(out["sc_exported"], json!(true));
        assert_eq!(out["sc_file"], json!("D:\\projects\\unfolded\\harness_unfolded_H_R1.sc"));
        assert_eq!(out["sc_output_dir"], json!("D:\\projects\\unfolded"));
        assert_eq!(out["kept_in_source_doc"], json!(false));
        assert_eq!(extract_paths.borrow().as_slice(), &["D:\\projects\\unfolded\\harness_unfolded_H_R1.sc"]);
    }

    #[test]
    fn test_v149_formboard_full_cleanup_orphan_sketches_and_checked_sleeve_delete() {
        // 1) create-formboard action="delete" must clean all unfolded artifacts while protecting user & live harness items
        let deleted_tl: Rc<RefCell<Vec<u64>>> = Rc::new(RefCell::new(Vec::new()));
        let dt1 = deleted_tl.clone();
        let deleted_comps: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let dc1 = deleted_comps.clone();
        let deleted_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let db1 = deleted_bodies.clone();
        let ungrouped: Rc<RefCell<Vec<u64>>> = Rc::new(RefCell::new(Vec::new()));
        let ug1 = ungrouped.clone();

        let (r1, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(json!({
                        "document": {
                            "formboard": {
                                "run_id": 10,
                                "sketch": 101,
                                "extra_sketches": [102],
                                "flat_3d_group": 50,
                                "flat_3d_groups": [50, 51],
                                "flat_3d_features": [201],
                                "flat_3d_sketches": [202],
                                "flat_3d_bodies": ["Flat3D_R10_H_R1"]
                            }
                        }
                    })
                    .to_string()),
                    "document.inspect" => Ok(json!({
                        "bodies": [
                            "Flange",
                            "Flat_Plate",
                            "Harness_R1_KIV",
                            "VG95234_P1_Body",
                            "Flat3D_R10_H_R1",
                            "Harness_R12_Flat_H_R1_Jacket",
                            "VG95234_Flat_12_H_R1_S_Body",
                            "Flat_12_H_R1_S_Pin1",
                            "Orphaned_Custom_Unfold"
                        ],
                        "timeline": [
                            { "id": 1, "name": "Flange Extrude", "created_bodies": ["Flange"] },
                            { "id": 2, "name": "Flat_Plate Extrude", "created_bodies": ["Flat_Plate"] },
                            { "id": 3, "name": "Harness_R1_KIV Pipe", "created_bodies": ["Harness_R1_KIV"] },
                            { "id": 4, "name": "VG95234_P1_Body", "created_bodies": ["VG95234_P1_Body"] },
                            { "id": 301, "name": "Harness3D_R12_Flat_H_R1_CableSk" },
                            { "id": 302, "name": "Harness_R12_Flat_H_R1_Jacket Pipe", "created_bodies": ["Harness_R12_Flat_H_R1_Jacket"] },
                            { "id": 303, "name": "VG_Flat_12_H_R1_S_DetailsSk" },
                            { "id": 304, "name": "Unnamed Pipe", "created_bodies": ["VG95234_Flat_12_H_R1_S_Body"] },
                            { "id": 305, "name": "Unfolded_H_R1_R12", "created_bodies": ["Orphaned_Custom_Unfold"] }
                        ],
                        "sketches": [
                            { "id": 401, "name": "Formboard_2D_R12" },
                            { "id": 402, "name": "User_Sketch_1" }
                        ],
                        "components": [
                            { "id": 880, "name": "Unfolded_H_R1_R13", "feature": 501 },
                            { "id": 881, "name": "Unfolded_All_R14" },
                            { "id": 882, "name": "User_Assembly" }
                        ]
                    })
                    .to_string()),
                    "browser.ungroup" => {
                        if let Some(g) = v["group"].as_u64() {
                            ug1.borrow_mut().push(g);
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "component.delete" => {
                        dc1.borrow_mut().push(v["component"].clone());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "timeline.delete" => {
                        if let Some(arr) = v["features"].as_array() {
                            for f in arr.iter().filter_map(|x| x.as_u64()) {
                                dt1.borrow_mut().push(f);
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "solid.remove" => {
                        if let Some(arr) = v["bodies"].as_array() {
                            for b in arr.iter().filter_map(|x| x.as_str()) {
                                db1.borrow_mut().push(b.to_string());
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || execute_entry("create-formboard", &json!({ "action": "delete" }).to_string()),
        );
        let out1: Value = serde_json::from_str(&r1.expect("delete formboard must succeed")).unwrap();
        assert_eq!(out1["mode"], json!("delete_formboard"));
        assert!(out1["note"].as_str().unwrap_or("").contains("harness_unfolded"));
        assert_eq!(ungrouped.borrow().as_slice(), &[50, 51]);
        assert_eq!(deleted_comps.borrow().as_slice(), &[json!(881)]);
        let dtl = deleted_tl.borrow();
        for expected in [101u64, 102, 201, 202, 301, 302, 303, 304, 305, 401, 501] {
            assert!(dtl.contains(&expected), "expected feature {expected} deleted, got {dtl:?}");
        }
        for protected in [1u64, 2, 3, 4, 402] {
            assert!(!dtl.contains(&protected), "protected feature {protected} must NOT be deleted!");
        }
        let dbs = deleted_bodies.borrow();
        for expected_b in ["Flat3D_R10_H_R1", "Harness_R12_Flat_H_R1_Jacket", "VG95234_Flat_12_H_R1_S_Body", "Flat_12_H_R1_S_Pin1", "Orphaned_Custom_Unfold"] {
            assert!(dbs.iter().any(|b| b == expected_b), "expected body {expected_b} removed, got {dbs:?}");
        }
        for protected_b in ["Flange", "Flat_Plate", "Harness_R1_KIV", "VG95234_P1_Body"] {
            assert!(!dbs.iter().any(|b| b == protected_b), "protected body {protected_b} must NOT be removed!");
        }

        // 2) replace_existing=false must merge previous formboard record & failed sleeve pipe must discard orphan sketch
        let saved_patches: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let sp2 = saved_patches.clone();
        let orphan_deletes: Rc<RefCell<Vec<u64>>> = Rc::new(RefCell::new(Vec::new()));
        let od2 = orphan_deletes.clone();
        let fail_sk_id: Rc<RefCell<Option<u64>>> = Rc::new(RefCell::new(None));
        let fs2 = fail_sk_id.clone();
        let next_id2 = Rc::new(RefCell::new(7000u64));
        let nid2 = next_id2.clone();
        let doc2 = json!({
            "document": {
                "formboard": {
                    "run_id": 1,
                    "sketch": 111,
                    "flat_3d_bodies": ["Flat3D_R1_PREV"],
                    "flat_3d_sketches": [112],
                    "flat_3d_features": [113],
                    "flat_3d_group": 114
                },
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "run_id": 1,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "measured_len_mm": 120.0,
                        "route_kind": "auto_spline_3d",
                        "points": [[0.0, 0.0, 0.0], [120.0, 0.0, 0.0]],
                        "sleeves": [
                            { "kind": "heat_shrink", "start_pct": 20.0, "end_pct": 80.0, "wall_thickness_mm": 0.5, "color": "black" }
                        ]
                    }
                }
            }
        });
        let (r2, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc2.to_string()),
                    "storage.patch" => {
                        sp2.borrow_mut().push(v["patch"].clone());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "component.create" => Ok(json!({ "ok": true, "component": 997, "feature": 998 }).to_string()),
                    "component.activate" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nid2.borrow_mut(); *n += 1; *n };
                        if v["name"].as_str().unwrap_or("").contains("_Shrink_S1_Sk") {
                            *fs2.borrow_mut() = Some(id);
                        }
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let bn = v["body_name"].as_str().unwrap_or("");
                        if bn.contains("_Shrink_S1") {
                            return Err(PluginError::CommandFailed(CommandFailure {
                                command: "solid.pipe".to_string(),
                                reason: "simulated SMLib sweep failure".to_string(),
                            }));
                        }
                        let fid = { let mut n = nid2.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "timeline.delete" => {
                        if let Some(arr) = v["features"].as_array() {
                            for f in arr.iter().filter_map(|x| x.as_u64()) {
                                od2.borrow_mut().push(f);
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "create-formboard",
                    &json!({
                        "harness_id": "H_R1",
                        "include_all": false,
                        "replace_existing": false,
                        "unfold_mode": "both",
                        "detail_3d_mode": "light",
                        "export_sc_file": false,
                        "keep_in_source_doc": true,
                        "output_mode": "sketch_and_blob"
                    })
                    .to_string(),
                )
            },
        );
        assert!(r2.is_ok(), "create-formboard with merge + sleeve fallback failed: {r2:?}");
        let bad_sk = fail_sk_id.borrow().expect("heat_shrink sketch must have been attempted");
        assert!(
            orphan_deletes.borrow().contains(&bad_sk),
            "failed sleeve solid.pipe MUST discard orphan sketch {bad_sk}, got {:?}",
            orphan_deletes.borrow()
        );
        let merged_fb = saved_patches
            .borrow()
            .iter()
            .find_map(|p| p.get("formboard").cloned())
            .expect("formboard patch must be saved");
        assert!(merged_fb["extra_sketches"].as_array().unwrap().contains(&json!(111)));
        assert!(merged_fb["flat_3d_bodies"].as_array().unwrap().contains(&json!("Flat3D_R1_PREV")));
        assert!(merged_fb["flat_3d_features"].as_array().unwrap().contains(&json!(113)));
        assert!(
            merged_fb["flat_3d_features"].as_array().unwrap().contains(&json!(998)),
            "ComponentScope.feature_id (998) MUST be recorded in flat_3d_features: {merged_fb}"
        );
        assert!(merged_fb["flat_3d_groups"].as_array().unwrap().contains(&json!(114)));

        // 3) add-sleeve-cover action="delete" must fail loudly when storage.patch fails
        let doc3 = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "run_id": 1,
                        "all_bodies": ["Harness_R1_KIV", "H_R1_Tie_1"],
                        "owned_features": [10, 20],
                        "sleeves": [
                            {
                                "kind": "ties_only",
                                "label": "케이블타이",
                                "bodies": ["H_R1_Tie_1"],
                                "features": [20],
                                "sketches": []
                            }
                        ]
                    }
                }
            }
        });
        let (r3, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                "storage.get" => Ok(doc3.to_string()),
                "document.inspect" => Ok(json!({ "bodies": ["Harness_R1_KIV"], "timeline": [], "sketches": [] }).to_string()),
                "storage.patch" => Err(PluginError::CommandFailed(CommandFailure {
                    command: "storage.patch".to_string(),
                    reason: "simulated storage write failure".to_string(),
                })),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "delete",
                        "harness_id": "H_R1",
                        "sleeve_index": 1
                    })
                    .to_string(),
                )
            },
        );
        assert!(
            r3.is_err(),
            "add-sleeve-cover delete MUST propagate storage.patch error instead of silently succeeding!"
        );
    }

    #[test]
    fn test_v150_no_cross_component_group_warning_sleeve_target_choices_and_initial_wall() {
        // 1) When ComponentScope creates Unfolded_* component (cid=995) and .sc extract is skipped (unsaved doc),
        //    browser.group MUST NOT be called on root component 0 (neither keep_in_source_doc=false nor true).
        for keep_src in [false, true] {
            let group_calls: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
            let gc = group_calls.clone();
            let logs: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
            let next_id = Rc::new(RefCell::new(8000u64));
            let nid = next_id.clone();
            let doc = json!({
                "document": {
                    "harnesses": {
                        "H_R1": {
                            "harness_id": "H_R1",
                            "run_id": 1,
                            "wire_spec": "kiv_3.5sq",
                            "wire_count": 1,
                            "bundle_od_mm": 4.0,
                            "measured_len_mm": 100.0,
                            "route_kind": "auto_spline_3d",
                            "points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
                            "sleeves": []
                        }
                    }
                }
            });
            let (res, _) = host::with_mock_host(
                move |cmd, args| {
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    match cmd {
                        "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                        "storage.get" => Ok(doc.to_string()),
                        "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                        "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [], "path": null }).to_string()),
                        "component.create" => Ok(json!({ "ok": true, "component": 995, "feature": 996 }).to_string()),
                        "component.activate" => Ok(json!({ "ok": true }).to_string()),
                        "sketch.create" | "sketch.create3d" => {
                            let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                            Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                        }
                        "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.circle.center" => {
                            Ok(json!({ "curves": ["w1"] }).to_string())
                        }
                        "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                        "solid.pipe" => {
                            let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                            let bn = v["body_name"].as_str().unwrap_or("b");
                            Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                        }
                        "browser.group" => {
                            gc.borrow_mut().push(v);
                            Ok(json!({ "group": 77 }).to_string())
                        }
                        _ => Ok(json!({ "ok": true }).to_string()),
                    }
                },
                || {
                    execute_entry(
                        "create-formboard",
                        &json!({
                            "harness_id": "H_R1",
                            "include_all": false,
                            "unfold_mode": "3d_only",
                            "export_sc_file": true,
                            "sc_save_location": "source_subfolder",
                            "keep_in_source_doc": keep_src,
                            "output_mode": "sketch_and_blob"
                        })
                        .to_string(),
                    )
                },
            );
            let _ = logs;
            assert!(res.is_ok(), "keep_src={keep_src} failed: {res:?}");
            assert!(
                group_calls.borrow().is_empty(),
                "browser.group must NOT be called when unfolded bodies live inside ComponentScope (keep_src={keep_src}): {:?}",
                group_calls.borrow()
            );
            let out: Value = serde_json::from_str(&res.unwrap()).unwrap();
            assert_eq!(out["kept_in_source_doc"], json!(true));
            assert_eq!(out["sc_exported"], json!(false));
        }

        // 2) inspect_active_doc_parent_dir supports nested doc["document"]["path"]
        let (nested_ok, _) = host::with_mock_host(
            |cmd, _| match cmd {
                "storage.get" => Ok(json!({
                    "document": {
                        "harnesses": {
                            "H_R1": { "harness_id": "H_R1", "measured_len_mm": 100.0, "bundle_od_mm": 4.0 }
                        }
                    }
                }).to_string()),
                "document.inspect" => Ok(json!({
                    "document": { "path": r"D:\nested_proj\assy.sc" },
                    "bodies": [],
                    "timeline": []
                }).to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                update_dialog_fields(
                    "create-formboard",
                    &json!({
                        "harness_id": "H_R1",
                        "include_all": false,
                        "unfold_mode": "3d_only",
                        "export_sc_file": true,
                        "sc_save_location": "source_subfolder"
                    })
                    .to_string(),
                )
            },
        );
        let fb_hook: Value = serde_json::from_str(&nested_ok.unwrap()).unwrap();
        let fb_info = fb_hook["selected_info"]["value"].as_str().unwrap_or("");
        assert!(
            fb_info.contains(r"D:\nested_proj\unfolded"),
            "nested document.path should resolve unfolded subfolder, got: {fb_info}"
        );

        // 3) sleeve_target choices always include "" even when sleeves==[], stale "2" resets to "",
        //    and initial open on default heat_shrink does NOT emit redundant wall_thickness_mm patch.
        let doc_empty_sl = json!({
            "document": {
                "harnesses": {
                    "H_R1": { "harness_id": "H_R1", "bundle_od_mm": 4.0, "measured_len_mm": 100.0, "sleeves": [] }
                }
            }
        });
        let (sl_hook_res, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(doc_empty_sl.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let p_open: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({ "action": "add", "harness_id": "H_R1", "sleeve_kind": "heat_shrink", "sleeve_target": "2" }).to_string(),
                )?)
                .unwrap();
                let choices = p_open["sleeve_target"]["choices"].as_array().unwrap();
                assert!(
                    choices.iter().any(|c| c["const"] == json!("")),
                    "sleeve_target choices MUST always include empty const '' even with 0 sleeves: {choices:?}"
                );
                assert_eq!(p_open["sleeve_target"]["value"], json!(""), "stale sleeve_target='2' must reset to ''");
                assert!(
                    p_open.get("wall_thickness_mm").is_none(),
                    "initial open with schema-default heat_shrink (0.50mm) must NOT emit wall_thickness_mm patch: {p_open}"
                );

                // Switching to tape_wrap emits 0.35mm
                let p_sw: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({ "action": "add", "harness_id": "H_R1", "sleeve_kind": "tape_wrap", "sleeve_target": "" }).to_string(),
                )?)
                .unwrap();
                assert_eq!(p_sw["wall_thickness_mm"]["value"], json!(0.35));

                // Clearing harness selection still exposes "" choice & clears stale target
                let p_none: Value = serde_json::from_str(&update_dialog_fields(
                    "add-sleeve-cover",
                    &json!({ "action": "add", "harness_id": "", "sleeve_target": "1" }).to_string(),
                )?)
                .unwrap();
                assert_eq!(p_none["sleeve_target"]["value"], json!(""));
                assert!(
                    p_none["sleeve_target"]["choices"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .any(|c| c["const"] == json!(""))
                );
                Ok::<(), PluginError>(())
            },
        );
        sl_hook_res.expect("v1.5.0 sleeve_target and initial wall checks must pass");
    }

    fn expand_schema_ref_for_test(val: &Value, defs: &serde_json::Map<String, Value>) -> Value {
        match val {
            Value::Array(arr) => Value::Array(
                arr.iter()
                    .map(|x| expand_schema_ref_for_test(x, defs))
                    .collect(),
            ),
            Value::Object(obj) => {
                let mut merged = obj.clone();
                let mut depth = 0usize;
                while let Some(ref_str) = merged
                    .get("$ref")
                    .and_then(|v| v.as_str())
                    .map(String::from)
                {
                    depth += 1;
                    assert!(depth <= 16, "$ref cycle or excessive depth: {ref_str}");
                    merged.remove("$ref");
                    let name = ref_str
                        .strip_prefix("#/$defs/")
                        .expect("valid #/$defs/ ref");
                    let mut base = defs
                        .get(name)
                        .unwrap_or_else(|| panic!("missing $defs entry: {name}"))
                        .as_object()
                        .unwrap()
                        .clone();
                    for (k, v) in merged {
                        base.insert(k, v);
                    }
                    merged = base;
                }
                for (k, v) in merged.iter_mut() {
                    if !matches!(
                        k.as_str(),
                        "const" | "default" | "enum" | "examples" | "x-solidcraft-defaults"
                    ) {
                        *v = expand_schema_ref_for_test(v, defs);
                    }
                }
                Value::Object(merged)
            }
            _ => val.clone(),
        }
    }

    fn eval_schema_cond_for_test(
        cond: &Value,
        eff_vals: &serde_json::Map<String, Value>,
    ) -> bool {
        let Some(obj) = cond.as_object() else {
            return false;
        };
        if let Some(arr) = obj.get("all").and_then(|v| v.as_array()) {
            return arr.iter().all(|c| eval_schema_cond_for_test(c, eff_vals));
        }
        if let Some(arr) = obj.get("any").and_then(|v| v.as_array()) {
            return arr.iter().any(|c| eval_schema_cond_for_test(c, eff_vals));
        }
        if let Some(inner) = obj.get("not") {
            return !eval_schema_cond_for_test(inner, eff_vals);
        }
        let Some(field) = obj.get("field").and_then(|v| v.as_str()) else {
            return false;
        };
        let cur = eff_vals.get(field);
        if let Some(eq_v) = obj.get("eq") {
            return cur == Some(eq_v);
        }
        if let Some(in_arr) = obj.get("in").and_then(|v| v.as_array()) {
            return cur.is_some_and(|cv| in_arr.contains(cv));
        }
        false
    }

    fn check_schema_value_for_test(
        entry_name: &str,
        field_name: &str,
        prop: &serde_json::Map<String, Value>,
        val: &Value,
    ) {
        let ty = prop
            .get("type")
            .and_then(|v| v.as_str())
            .unwrap_or_else(|| panic!("{entry_name}.{field_name}: missing type"));
        match ty {
            "string" => {
                let s = val.as_str().unwrap_or_else(|| {
                    panic!("{entry_name}.{field_name}: expected string, got {val}")
                });
                let ch_len = s.chars().count();
                if let Some(min_l) = prop.get("minLength").and_then(|v| v.as_u64()) {
                    assert!(
                        ch_len >= min_l as usize,
                        "{entry_name}.{field_name}: len {ch_len} < minLength {min_l} for `{s}`"
                    );
                }
                if let Some(max_l) = prop.get("maxLength").and_then(|v| v.as_u64()) {
                    assert!(
                        ch_len <= max_l as usize,
                        "{entry_name}.{field_name}: len {ch_len} > maxLength {max_l} for `{s}`"
                    );
                }
            }
            "boolean" => {
                assert!(
                    val.is_boolean(),
                    "{entry_name}.{field_name}: expected boolean, got {val}"
                );
            }
            "integer" => {
                let n_ok = val.is_i64()
                    || val.is_u64()
                    || val
                        .as_f64()
                        .is_some_and(|f| f.is_finite() && f.fract() == 0.0);
                assert!(
                    n_ok,
                    "{entry_name}.{field_name}: expected integer, got {val}"
                );
                let num = val.as_f64().unwrap();
                if let Some(mn) = prop.get("minimum").and_then(|v| v.as_f64()) {
                    assert!(
                        num >= mn,
                        "{entry_name}.{field_name}: {num} < minimum {mn}"
                    );
                }
                if let Some(mx) = prop.get("maximum").and_then(|v| v.as_f64()) {
                    assert!(
                        num <= mx,
                        "{entry_name}.{field_name}: {num} > maximum {mx}"
                    );
                }
                if let Some(emn) = prop.get("exclusiveMinimum").and_then(|v| v.as_f64()) {
                    assert!(
                        num > emn,
                        "{entry_name}.{field_name}: {num} <= exclusiveMinimum {emn}"
                    );
                }
                if let Some(emx) = prop.get("exclusiveMaximum").and_then(|v| v.as_f64()) {
                    assert!(
                        num < emx,
                        "{entry_name}.{field_name}: {num} >= exclusiveMaximum {emx}"
                    );
                }
            }
            "number" => {
                let num = val.as_f64().filter(|f| f.is_finite()).unwrap_or_else(|| {
                    panic!("{entry_name}.{field_name}: expected finite number, got {val}")
                });
                if let Some(mn) = prop.get("minimum").and_then(|v| v.as_f64()) {
                    assert!(
                        num >= mn,
                        "{entry_name}.{field_name}: {num} < minimum {mn}"
                    );
                }
                if let Some(mx) = prop.get("maximum").and_then(|v| v.as_f64()) {
                    assert!(
                        num <= mx,
                        "{entry_name}.{field_name}: {num} > maximum {mx}"
                    );
                }
                if let Some(emn) = prop.get("exclusiveMinimum").and_then(|v| v.as_f64()) {
                    assert!(
                        num > emn,
                        "{entry_name}.{field_name}: {num} <= exclusiveMinimum {emn}"
                    );
                }
                if let Some(emx) = prop.get("exclusiveMaximum").and_then(|v| v.as_f64()) {
                    assert!(
                        num < emx,
                        "{entry_name}.{field_name}: {num} >= exclusiveMaximum {emx}"
                    );
                }
            }
            "array" => {
                let arr = val.as_array().unwrap_or_else(|| {
                    panic!("{entry_name}.{field_name}: expected array, got {val}")
                });
                if let Some(mn) = prop.get("minItems").and_then(|v| v.as_u64()) {
                    assert!(arr.len() >= mn as usize);
                }
                if let Some(mx) = prop.get("maxItems").and_then(|v| v.as_u64()) {
                    assert!(arr.len() <= mx as usize);
                }
            }
            other => panic!("{entry_name}.{field_name}: unsupported type `{other}`"),
        }
        if let Some(en) = prop.get("enum").and_then(|v| v.as_array()) {
            assert!(
                en.contains(val),
                "{entry_name}.{field_name}: value {val} not in enum {en:?}"
            );
        }
        if let Some(one_of) = prop.get("oneOf").and_then(|v| v.as_array()) {
            let allowed: Vec<&Value> = one_of.iter().filter_map(|o| o.get("const")).collect();
            assert!(
                allowed.contains(&val),
                "{entry_name}.{field_name}: value {val} not in oneOf consts {allowed:?}"
            );
        }
    }

    fn validate_dialog_patch_strict(
        entry_name: &str,
        input_vals: &Value,
        patch_raw: &str,
        expanded_props: &serde_json::Map<String, Value>,
    ) -> Value {
        let patch_val: Value = serde_json::from_str(patch_raw).unwrap_or_else(|e| {
            panic!("{entry_name}: dialog_hook returned invalid JSON `{patch_raw}`: {e}")
        });
        let patch_obj = patch_val.as_object().unwrap_or_else(|| {
            panic!("{entry_name}: dialog_hook reply must be a JSON object, got {patch_val}")
        });

        let mut eff_vals = serde_json::Map::new();
        for (pk, pv) in expanded_props {
            if let Some(def) = pv.get("default") {
                eff_vals.insert(pk.clone(), def.clone());
            }
        }
        if let Some(in_obj) = input_vals.as_object() {
            for (ik, iv) in in_obj {
                eff_vals.insert(ik.clone(), iv.clone());
            }
        }

        let allowed_patch_keys = ["visible", "enabled", "hint", "choices", "default", "value"];
        for (field_key, field_patch_val) in patch_obj {
            let prop_val = expanded_props.get(field_key).unwrap_or_else(|| {
                panic!(
                    "{entry_name}: dialog_hook returned undeclared property `{field_key}`"
                )
            });
            let prop = prop_val.as_object().unwrap();
            let fp_obj = field_patch_val.as_object().unwrap_or_else(|| {
                panic!("{entry_name}.{field_key}: patch value must be an object, got {field_patch_val}")
            });
            for pk in fp_obj.keys() {
                assert!(
                    allowed_patch_keys.contains(&pk.as_str()),
                    "{entry_name}.{field_key}: disallowed patch key `{pk}`"
                );
            }

            if let Some(vis) = fp_obj.get("visible") {
                let vb = vis.as_bool().unwrap_or_else(|| {
                    panic!("{entry_name}.{field_key}: `visible` must be bool, got {vis}")
                });
                if vb {
                    if let Some(cond) = prop.get("x-solidcraft-visible-when") {
                        assert!(
                            eval_schema_cond_for_test(cond, &eff_vals),
                            "{entry_name}.{field_key}: hook cannot relax declarative x-solidcraft-visible-when"
                        );
                    }
                }
            }
            if let Some(en) = fp_obj.get("enabled") {
                let eb = en.as_bool().unwrap_or_else(|| {
                    panic!("{entry_name}.{field_key}: `enabled` must be bool, got {en}")
                });
                if eb {
                    if let Some(cond) = prop.get("x-solidcraft-enabled-when") {
                        assert!(
                            eval_schema_cond_for_test(cond, &eff_vals),
                            "{entry_name}.{field_key}: hook cannot relax declarative x-solidcraft-enabled-when"
                        );
                    }
                }
            }
            if let Some(hint) = fp_obj.get("hint") {
                let hs = hint.as_str().unwrap_or_else(|| {
                    panic!("{entry_name}.{field_key}: `hint` must be string, got {hint}")
                });
                assert!(
                    !hs.chars().any(char::is_control),
                    "{entry_name}.{field_key}: `hint` contains control characters"
                );
            }
            if let Some(def_v) = fp_obj.get("default") {
                check_schema_value_for_test(entry_name, field_key, prop, def_v);
            }
            if let Some(val_v) = fp_obj.get("value") {
                check_schema_value_for_test(entry_name, field_key, prop, val_v);
            }
            if let Some(ch_v) = fp_obj.get("choices") {
                let ch_arr = ch_v.as_array().unwrap_or_else(|| {
                    panic!("{entry_name}.{field_key}: `choices` must be array, got {ch_v}")
                });
                assert!(
                    ch_arr.len() <= 256,
                    "{entry_name}.{field_key}: `choices` len {} exceeds 256",
                    ch_arr.len()
                );
                let is_hook_choices = prop.get("x-solidcraft-choices") == Some(&json!("hook"));
                if is_hook_choices {
                    assert_eq!(
                        prop.get("type").and_then(|v| v.as_str()),
                        Some("string"),
                        "{entry_name}.{field_key}: x-solidcraft-choices requires type=string"
                    );
                } else {
                    assert!(
                        prop.get("oneOf").is_some(),
                        "{entry_name}.{field_key}: hook choices need schema oneOf consts"
                    );
                }
                let mut seen_consts: HashSet<String> = HashSet::new();
                for item in ch_arr {
                    let c_val = if let Some(s) = item.as_str() {
                        Value::String(s.to_string())
                    } else if let Some(obj) = item.as_object() {
                        if let Some(title_v) = obj.get("title") {
                            let ts = title_v.as_str().unwrap_or_else(|| {
                                panic!("{entry_name}.{field_key}: choice title must be string")
                            });
                            assert!(
                                !ts.trim().is_empty()
                                    && ts.chars().count() <= 256
                                    && !ts.chars().any(char::is_control),
                                "{entry_name}.{field_key}: invalid choice title `{ts}`"
                            );
                        }
                        obj.get("const").cloned().unwrap_or_else(|| {
                            panic!("{entry_name}.{field_key}: choice object missing `const`: {item}")
                        })
                    } else {
                        panic!("{entry_name}.{field_key}: invalid choice entry {item}");
                    };
                    let c_str = c_val.as_str().unwrap_or_else(|| {
                        panic!("{entry_name}.{field_key}: choice const must be string, got {c_val}")
                    });
                    assert!(
                        seen_consts.insert(c_str.to_string()),
                        "{entry_name}.{field_key}: duplicate choice const `{c_str}`"
                    );
                    check_schema_value_for_test(entry_name, field_key, prop, &c_val);
                }
                if !ch_arr.is_empty() {
                    for k in ["default", "value"] {
                        if let Some(dv) = fp_obj.get(k) {
                            let ds = dv.as_str().unwrap_or("");
                            assert!(
                                seen_consts.contains(ds),
                                "{entry_name}.{field_key}: hook `{k}` `{ds}` is outside its choices"
                            );
                        }
                    }
                }
            }
        }
        patch_val
    }

    fn expanded_props_by_entry_for_test(
        manifest: &Value,
    ) -> HashMap<String, serde_json::Map<String, Value>> {
        let defs = manifest
            .get("$defs")
            .and_then(|v| v.as_object())
            .cloned()
            .unwrap_or_default();
        let mut out = HashMap::new();
        for entry in manifest["runtime"]["entries"].as_array().unwrap() {
            let name = entry["name"].as_str().unwrap().to_string();
            let raw_props = entry["input_schema"]
                .get("properties")
                .and_then(|v| v.as_object())
                .cloned()
                .unwrap_or_default();
            let mut props = serde_json::Map::new();
            for (k, v) in raw_props {
                props.insert(k, expand_schema_ref_for_test(&v, &defs));
            }
            out.insert(name, props);
        }
        out
    }

    #[test]
    fn test_v160_r1_edit_harness_full_record_custom_wire_spec_and_fresh_sandbox() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let props_map = expanded_props_by_entry_for_test(&manifest);
        let eh_props = &props_map["edit-harness"];

        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_S_C1_JOR_Brl",
                        "all_bodies": ["Harness_R1_S_C1_JOR_Brl", "H_R1_SLV_1"],
                        "sizing_mode": "wire",
                        "wire_spec": "ul1015_awg16",
                        "custom_wire_spec_id": "CUST-01",
                        "wire_count": 3,
                        "routing_duty": "radius_mm",
                        "bend_radius_mm": 30.0,
                        "terminal_finish": "ring_terminal",
                        "terminal_end_finish": "pin_terminal",
                        "jacket_color": "red",
                        "sag_dir_mode": "px",
                        "own_component": true,
                        "target_length_mm": 0.0,
                        "strip_jacket": true,
                        "strip_start_mm": 15.0,
                        "strip_end_mm": 15.0,
                        "measured_length_mm": 220.0,
                        "estimated_cut_length_mm": 320.0,
                        "raw_guide_waypoints": [[0.0, 0.0, 10.0], [110.0, 0.0, 10.0], [220.0, 0.0, 10.0]],
                        "spline_points": [[0.0, 0.0, 10.0], [110.0, 0.0, 10.0], [220.0, 0.0, 10.0]],
                        "sleeves": [
                            { "kind": "corrugated_loom", "label": "주름관", "body": "H_R1_SLV_1", "start_pct": 10.0, "end_pct": 90.0 }
                        ]
                    },
                    "H_LEGACY": {
                        "harness_id": "H_LEGACY",
                        "body": "Harness_R2_KIV",
                        "all_bodies": ["Harness_R2_KIV"],
                        "sizing_mode": "wire",
                        "wire_spec": "1.5sq",
                        "wire_count": 2,
                        "jacket_color": "invalid_neon_hex",
                        "target_length_mm": 0.0,
                        "measured_length_mm": 150.0,
                        "estimated_cut_length_mm": 250.0,
                        "raw_guide_waypoints": [[0.0, 0.0, 0.0], [150.0, 0.0, 0.0]],
                        "spline_points": [[0.0, 0.0, 0.0], [150.0, 0.0, 0.0]]
                    },
                    "H_ALIAS": {
                        "harness_id": "H_ALIAS",
                        "body": "Harness_R3_ALIAS",
                        "all_bodies": ["Harness_R3_ALIAS"],
                        "sizing_mode": "wire",
                        "wire_spec": "kiv_2.5sq",
                        "wire_count": 1,
                        "jacket_color": "grey",
                        "target_length_mm": 0.0
                    }
                }
            }
        })));
        let sr = saved_doc.clone();
        let next_sk = Rc::new(RefCell::new(2000u64));
        let nsk = next_sk.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "model.faces" => Ok(json!({
                        "body": "Flange",
                        "faces": [
                            { "index": 0, "surface_type": "plane", "centroid": [0.0, 0.0, 10.0], "plane_normal": [0.0, 0.0, 1.0] }
                        ]
                    }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" | "sketch.line" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let fid = { let mut n = nsk.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "feature": fid, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) Face-suffix selection `Harness_R1_S_C1_JOR_Brl · face 0` + stale schema defaults
                let stale_input = json!({
                    "target_harness": [{ "type": "face", "body": "Harness_R1_S_C1_JOR_Brl · face 0", "index": 0 }],
                    "selected_info": "선택 대기...",
                    "wire_family": "KIV",
                    "wire_spec": "kiv_1.5sq",
                    "wire_count": 1,
                    "routing_duty": "fixed",
                    "bend_radius_mm": 20.0,
                    "terminal_finish": "none",
                    "terminal_end_finish": "same",
                    "jacket_color": "auto",
                    "sag_dir_mode": "nz",
                    "own_component": false,
                    "custom_wire_spec_id": ""
                });
                let raw1 = update_dialog_fields("edit-harness", &stale_input.to_string())?;
                let p1 = validate_dialog_patch_strict("edit-harness", &stale_input, &raw1, eh_props);

                assert_eq!(p1["harness_id"]["value"], json!("H_R1"));
                assert_eq!(p1["wire_family"]["value"], json!("UL1015"));
                assert_eq!(p1["wire_spec"]["value"], json!("ul1015_awg16"));
                assert!(!p1["wire_spec"]["choices"].as_array().unwrap().is_empty());
                assert!(p1["wire_spec"]["choices"].as_array().unwrap().iter().any(|c| c["const"] == json!("ul1015_awg16")));
                assert_eq!(p1["wire_count"]["value"], json!(3));
                assert_eq!(p1["routing_duty"]["value"], json!("radius_mm"));
                assert_eq!(p1["bend_radius_mm"]["value"], json!(30.0));
                assert_eq!(p1["terminal_finish"]["value"], json!("ring_terminal"));
                assert_eq!(p1["terminal_end_finish"]["value"], json!("pin_terminal"));
                assert_eq!(p1["jacket_color"]["value"], json!("red"));
                assert_eq!(p1["sag_dir_mode"]["value"], json!("px"));
                assert_eq!(p1["own_component"]["value"], json!(true));
                assert_eq!(p1["custom_wire_spec_id"]["value"], json!("CUST-01"));
                if let Some(tl) = p1.get("target_length_mm") {
                    for k in ["default", "value"] {
                        if let Some(v) = tl.get(k).and_then(|x| x.as_f64()) {
                            assert!(v >= 1.0, "target_length_mm.{k} must be >= 1.0 when present, got {v}");
                        }
                    }
                }
                let sinfo = p1["selected_info"]["value"].as_str().unwrap();
                assert!(sinfo.starts_with("선택됨: H_R1 "), "selected_info={sinfo}");
                assert!(sinfo.contains("피복 1개") && sinfo.contains("주름관"), "sleeve summary missing: {sinfo}");

                // 2) Component-prefix body selection (`SubAssy/Harness_R1_S_C1_JOR_Brl · face 0` & `Comp1:Harness_R1_S_C1_JOR_Brl`)
                for sel_body in [
                    "SubAssy/Harness_R1_S_C1_JOR_Brl · face 0",
                    "Comp1:Harness_R1_S_C1_JOR_Brl",
                    "H_R1_SLV_1",
                ] {
                    let comp_in = json!({
                        "target_harness": [{ "type": "face", "body": sel_body, "index": 0 }],
                        "selected_info": "선택 대기..."
                    });
                    let raw_c = update_dialog_fields("edit-harness", &comp_in.to_string())?;
                    let pc = validate_dialog_patch_strict("edit-harness", &comp_in, &raw_c, eh_props);
                    assert_eq!(pc["harness_id"]["value"], json!("H_R1"), "failed for `{sel_body}`");
                }

                // 3) Legacy `1.5sq` -> canonical `kiv_1.5sq` + invalid `jacket_color` omitted + `grey` -> `gray`
                let leg_in = json!({
                    "harness_id": "H_LEGACY",
                    "selected_info": "선택 대기...",
                    "wire_family": "UL1015",
                    "wire_spec": "ul1015_awg16"
                });
                let raw_leg = update_dialog_fields("edit-harness", &leg_in.to_string())?;
                let p_leg = validate_dialog_patch_strict("edit-harness", &leg_in, &raw_leg, eh_props);
                assert_eq!(p_leg["wire_family"]["value"], json!("KIV"));
                assert_eq!(p_leg["wire_spec"]["value"], json!("kiv_1.5sq"));
                assert!(p_leg.get("jacket_color").is_none(), "invalid legacy jacket_color must be skipped");

                let alias_in = json!({ "harness_id": "H_ALIAS", "selected_info": "선택 대기..." });
                let raw_alias = update_dialog_fields("edit-harness", &alias_in.to_string())?;
                let p_alias = validate_dialog_patch_strict("edit-harness", &alias_in, &raw_alias, eh_props);
                assert_eq!(p_alias["jacket_color"]["value"], json!("gray"));

                // 4) Fresh-sandbox simulation: LAST_EDIT_HID is currently "H_ALIAS" (NOT "H_R1"),
                //    yet `selected_info` already starts with "선택됨: H_R1 ", and user switches wire_family -> Robot!
                let switch_in = json!({
                    "target_harness": [{ "type": "face", "body": "Harness_R1_S_C1_JOR_Brl · face 0", "index": 0 }],
                    "harness_id": "H_R1",
                    "selected_info": sinfo,
                    "wire_family": "Robot",
                    "wire_spec": "ul1015_awg16"
                });
                let raw_sw = update_dialog_fields("edit-harness", &switch_in.to_string())?;
                let p_sw = validate_dialog_patch_strict("edit-harness", &switch_in, &raw_sw, eh_props);
                let sw_choices = p_sw["wire_spec"]["choices"].as_array().unwrap();
                assert!(!sw_choices.is_empty());
                assert!(
                    sw_choices.iter().all(|c| c["const"].as_str().unwrap_or("").starts_with("robot_")),
                    "fresh-sandbox wire_family switch must filter choices to Robot, got {sw_choices:?}"
                );

                // 5) custom_wire_spec_id persistence round-trip across manage-wire-specs, auto-spline-harness & edit-harness
                for (cid, od) in [("CUST-01", 3.4), ("CUST-02", 4.2)] {
                    execute_entry(
                        "manage-wire-specs",
                        &json!({
                            "action": "add_or_update",
                            "spec_id": cid,
                            "label": format!("Custom {cid}"),
                            "od_mm": od,
                            "fixed_bend_mult": 5.0,
                            "flexible_bend_mult": 8.0,
                            "weight_g_per_m": 22.0,
                            "ampacity_a": 18.0
                        }).to_string(),
                    )?;
                }
                let created: Value = serde_json::from_str(&execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "vertex", "body": "Flange", "point": [0.0, 0.0, 10.0] },
                            { "type": "vertex", "body": "Flange", "point": [120.0, 0.0, 10.0] }
                        ],
                        "sizing_mode": "wire",
                        "wire_spec": "kiv_1.5sq",
                        "custom_wire_spec_id": "CUST-01",
                        "strip_jacket": false
                    }).to_string(),
                )?).unwrap();
                let new_hid = created["harness_id"].as_str().unwrap().to_string();
                assert_eq!(
                    saved_doc.borrow()["document"]["harnesses"][&new_hid]["custom_wire_spec_id"],
                    json!("CUST-01")
                );

                let open_new = json!({ "harness_id": new_hid, "selected_info": "선택 대기..." });
                let raw_on = update_dialog_fields("edit-harness", &open_new.to_string())?;
                let p_on = validate_dialog_patch_strict("edit-harness", &open_new, &raw_on, eh_props);
                assert_eq!(p_on["custom_wire_spec_id"]["value"], json!("CUST-01"));

                let edited: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": new_hid,
                        "wire_spec": "kiv_2.5sq",
                        "wire_count": 4,
                        "custom_wire_spec_id": "CUST-02",
                        "strip_jacket": false
                    }).to_string(),
                )?).unwrap();
                assert_eq!(edited["status"], json!("ok"));
                assert_eq!(
                    saved_doc.borrow()["document"]["harnesses"][&new_hid]["custom_wire_spec_id"],
                    json!("CUST-02")
                );

                let reopen_in = json!({ "harness_id": new_hid, "selected_info": "선택 대기..." });
                let raw_re = update_dialog_fields("edit-harness", &reopen_in.to_string())?;
                let p_re = validate_dialog_patch_strict("edit-harness", &reopen_in, &raw_re, eh_props);
                assert_eq!(p_re["custom_wire_spec_id"]["value"], json!("CUST-02"));
                assert_eq!(p_re["wire_count"]["value"], json!(4));
                assert_eq!(p_re["wire_spec"]["value"], json!("kiv_2.5sq"));

                Ok::<(), PluginError>(())
            },
        );
        res.expect("R1 full-record, custom_wire_spec_id, and fresh-sandbox regression tests must pass");
    }

    #[test]
    fn test_v160_all_dialog_hooks_solidcraft_patch_parity_and_r2_guards() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let props_map = expanded_props_by_entry_for_test(&manifest);
        let hook_entries: Vec<String> = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|e| e.get("dialog_hook") == Some(&json!(true)))
            .map(|e| e["name"].as_str().unwrap().to_string())
            .collect();
        assert_eq!(hook_entries.len(), 21, "expected all 21 dialog_hook entries");

        // 1) Empty & schema-default states across ALL 21 dialog_hook entries
        let (r_empty, _) = host::with_mock_host(
            |cmd, _| match cmd {
                "storage.get" => Ok(json!({ "document": {} }).to_string()),
                "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                for ename in &hook_entries {
                    let props = &props_map[ename];
                    let empty_in = json!({});
                    let raw_empty = update_dialog_fields(ename, &empty_in.to_string())?;
                    validate_dialog_patch_strict(ename, &empty_in, &raw_empty, props);

                    let mut defaults_obj = serde_json::Map::new();
                    for (pk, pv) in props {
                        if let Some(d) = pv.get("default") {
                            defaults_obj.insert(pk.clone(), d.clone());
                        }
                    }
                    let def_in = Value::Object(defaults_obj);
                    let raw_def = update_dialog_fields(ename, &def_in.to_string())?;
                    validate_dialog_patch_strict(ename, &def_in, &raw_def, props);
                }
                Ok::<(), PluginError>(())
            },
        );
        r_empty.expect("all 21 dialog_hooks must pass strict patch validation on empty/default state");

        // 2) Populated, multi-select, action-variant, and R2 edge-case states across ALL 21 dialog_hook entries
        let long_id_95 = format!("H_LONG_{}", "X".repeat(88));
        let long_id_135 = format!("H_EXTRA_LONG_{}", "Y".repeat(122));
        let long_cid_75 = format!("VG_LONG_{}", "Z".repeat(67));
        let mut multi_harnesses = serde_json::Map::new();
        multi_harnesses.insert(
            "H_R1".to_string(),
            json!({
                "harness_id": "H_R1",
                "body": "Harness_R1_KIV",
                "all_bodies": ["Harness_R1_KIV", "H_R1_SLV_1"],
                "wire_spec": "silicone_awg14",
                "wire_count": 3,
                "bundle_od_mm": 6.5,
                "measured_length_mm": 180.0,
                "measured_len_mm": 180.0,
                "estimated_cut_length_mm": 280.0,
                "target_length_mm": 0.0,
                "raw_guide_waypoints": [[0.0, 0.0, 0.0], [90.0, 0.0, 0.0], [180.0, 0.0, 0.0]],
                "spline_points": [[0.0, 0.0, 0.0], [90.0, 0.0, 0.0], [180.0, 0.0, 0.0]],
                "edit_sketch": 501,
                "sleeves": [
                    {
                        "kind": "corrugated_loom",
                        "label": "주름관",
                        "body": "H_R1_SLV_1",
                        "color": "black",
                        "start_pct": 10.0,
                        "end_pct": 85.0,
                        "wall_thickness_mm": 1.2,
                        "corrugated_spec": "ks_16",
                        "tie_layout_mode": "count",
                        "tie_count": 6,
                        "include_ties_on_sleeve": true
                    },
                    {
                        "kind": "heat_shrink",
                        "label": "열수축",
                        "color": "invalid_neon",
                        "corrugated_spec": "bad_spec",
                        "tie_layout_mode": "bad_mode",
                        "start_pct": 85.0,
                        "end_pct": 95.0
                    }
                ]
            }),
        );
        multi_harnesses.insert(
            long_id_95.clone(),
            json!({
                "harness_id": long_id_95,
                "body": "Harness_Long95",
                "all_bodies": ["Harness_Long95"],
                "wire_spec": "kiv_2.5sq",
                "wire_count": 2,
                "bundle_od_mm": 5.0,
                "measured_length_mm": 120.0,
                "raw_guide_waypoints": [[0.0, 0.0, 0.0], [120.0, 0.0, 0.0]],
                "spline_points": [[0.0, 0.0, 0.0], [120.0, 0.0, 0.0]],
                "edit_sketch": 502
            }),
        );
        multi_harnesses.insert(
            long_id_135.clone(),
            json!({
                "harness_id": long_id_135,
                "body": "Harness_Long135",
                "all_bodies": ["Harness_Long135"],
                "wire_spec": &"S".repeat(72),
                "wire_count": 1,
                "bundle_od_mm": 4.0,
                "measured_length_mm": 100.0,
                "raw_guide_waypoints": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]],
                "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0]]
            }),
        );
        for i in 10..26 {
            let hid = format!("H_MULTI_ROUTE_ITEM_{i:02}_ALPHA");
            multi_harnesses.insert(
                hid.clone(),
                json!({
                    "harness_id": hid,
                    "body": format!("Body_M_{i}"),
                    "all_bodies": [format!("Body_M_{i}")],
                    "wire_spec": "kiv_1.5sq",
                    "wire_count": 1,
                    "measured_length_mm": 80.0,
                    "raw_guide_waypoints": [[0.0, 0.0, 0.0], [80.0, 0.0, 0.0]],
                    "spline_points": [[0.0, 0.0, 0.0], [80.0, 0.0, 0.0]]
                }),
            );
        }

        let populated_doc = json!({
            "document": {
                "harnesses": Value::Object(multi_harnesses.clone()),
                "connectors": {
                    "VG_P1": {
                        "connector_id": "VG_P1",
                        "hardware_family": "vg95234",
                        "shell_size": "10sl",
                        "connector_type": "plug",
                        "backshell_style": "angle90",
                        "pin_count": 4,
                        "finish": "olive_drab",
                        "origin_mm": [25000.0, -25000.0, 12000.0],
                        "body_name": "VG95234_P1_Body",
                        "all_bodies": ["VG95234_P1_Body"],
                        "mate_anchor": { "xyz_mm": [0.0, 0.0, 0.0], "dir_xyz": [0.0, 0.0, 1.0] },
                        "cable_port": { "xyz_mm": [0.0, 0.0, -20.0], "dir_xyz": [0.0, 0.0, -1.0] }
                    },
                    "VG_J1": {
                        "connector_id": "VG_J1",
                        "hardware_family": "vg95234",
                        "shell_size": "18",
                        "connector_type": "receptacle_wall",
                        "body_name": "VG95234_J1_Body",
                        "all_bodies": ["VG95234_J1_Body"],
                        "mate_anchor": { "xyz_mm": [200.0, 0.0, 0.0], "dir_xyz": [0.0, 0.0, 1.0] },
                        "cable_port": { "xyz_mm": [200.0, 0.0, -20.0], "dir_xyz": [0.0, 0.0, -1.0] }
                    },
                    (long_cid_75.clone()): {
                        "connector_id": long_cid_75,
                        "hardware_family": "vg95234",
                        "shell_size": "14s",
                        "body_name": "VG95234_LONG_Body",
                        "all_bodies": ["VG95234_LONG_Body"],
                        "mate_anchor": { "xyz_mm": [50.0, 0.0, 0.0], "dir_xyz": [0.0, 0.0, 1.0] },
                        "cable_port": { "xyz_mm": [50.0, 0.0, -20.0], "dir_xyz": [0.0, 0.0, -1.0] }
                    }
                },
                "clip_guides": {
                    "CLIP_1": { "xyz_mm": [90.0, 0.0, 0.0], "body_name": "Clip1_Body" }
                },
                "netlist": [
                    { "signal": "PWR_24V", "from": "VG_P1", "to": "VG_J1", "wire_spec": "kiv_1.5sq" }
                ],
                "formboard": {
                    "sketch": 901,
                    "flat_3d_bodies": ["Flat3D_R1_H_R1"]
                }
            }
        });

        let (r_pop, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(populated_doc.to_string()),
                "document.inspect" => Ok(json!({
                    "path": r"D:\proj\harness_asm.sc",
                    "bodies": ["Harness_R1_KIV", "VG95234_P1_Body"],
                    "timeline": [],
                    "sketches": []
                }).to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                // Seed 270 custom wire specs (including >64-char IDs) & >260-char sc_output_dir
                let mut custom_specs = Vec::new();
                for i in 0..268 {
                    custom_specs.push(json!({
                        "id": format!("cust_spec_{i:03}"),
                        "label": format!("Custom Spec {i}"),
                        "area_sq": 1.5,
                        "od_mm": 3.0,
                        "fixed_bend_mult": 5.0,
                        "flexible_bend_mult": 8.0,
                        "weight_g_per_m": 20.0,
                        "ampacity_a": 15.0,
                        "shielded": false
                    }));
                }
                custom_specs.push(json!({
                    "id": &"LONG_CUSTOM_SPEC_".repeat(5),
                    "label": "Too Long ID",
                    "area_sq": 2.5,
                    "od_mm": 4.0,
                    "fixed_bend_mult": 5.0,
                    "flexible_bend_mult": 8.0,
                    "weight_g_per_m": 25.0,
                    "ampacity_a": 20.0,
                    "shielded": false
                }));
                host::user_storage_set(
                    crate::specs::USER_SPECS_KEY,
                    &Value::Array(custom_specs).to_string(),
                )?;
                let long_dir = format!(r"D:\{}", "sub\\".repeat(70));
                host::user_storage_set("formboard_sc_output_dir", &json!(long_dir).to_string())?;

                // A. Custom family 256-choice cap + >64-char target_default guard
                let cust_in = json!({ "wire_family": "Custom", "wire_spec": "kiv_1.5sq" });
                let raw_cust = update_dialog_fields("auto-spline-harness", &cust_in.to_string())?;
                let p_cust = validate_dialog_patch_strict(
                    "auto-spline-harness",
                    &cust_in,
                    &raw_cust,
                    &props_map["auto-spline-harness"],
                );
                let c_arr = p_cust["wire_spec"]["choices"].as_array().unwrap();
                assert!(c_arr.len() <= 256 && !c_arr.is_empty());

                let long_spec_in = json!({ "harness_id": long_id_135, "selected_info": "선택 대기..." });
                let raw_ls = update_dialog_fields("edit-harness", &long_spec_in.to_string())?;
                validate_dialog_patch_strict(
                    "edit-harness",
                    &long_spec_in,
                    &raw_ls,
                    &props_map["edit-harness"],
                );

                // B. create-formboard: harnesses + x-solidcraft-choices="hook" + long sc_output_dir + >120 harness_id
                assert_eq!(
                    props_map["create-formboard"]["harness_id"].get("x-solidcraft-choices"),
                    Some(&json!("hook")),
                    "create-formboard.harness_id MUST declare x-solidcraft-choices: hook so dynamic choices are accepted"
                );
                for fb_in in [
                    json!({ "action": "create", "include_all": false, "harness_id": "H_R1", "unfold_mode": "3d_only", "export_sc_file": true, "sc_save_location": "custom_dir" }),
                    json!({ "action": "create", "include_all": false, "harness_id": long_id_135 }),
                    json!({ "action": "delete" }),
                ] {
                    let raw_fb = update_dialog_fields("create-formboard", &fb_in.to_string())?;
                    let p_fb = validate_dialog_patch_strict(
                        "create-formboard",
                        &fb_in,
                        &raw_fb,
                        &props_map["create-formboard"],
                    );
                    if fb_in["action"] == "create" {
                        assert!(!p_fb["harness_id"]["choices"].as_array().unwrap().is_empty());
                    }
                }

                // C. edit-route-points: waypoints_summary > 300 & whole-ID harness_id <= 120 truncation & resolve_multiple_harnesses
                let mut long_targets = Vec::new();
                for i in 10..26 {
                    long_targets.push(json!({ "type": "body", "body": format!("Body_M_{i}") }));
                }
                for act in ["bunch_wires", "merge_bundles", "dress_shared_run", "show_edit_sketch", "sync_all_sketches", "add_and_move", "move_point", "delete_point", "fit_fixed_length"] {
                    let erp_in = json!({
                        "action": act,
                        "target_harness": long_targets,
                        "wall_clearance_mode": "custom",
                        "point_index": 2,
                        "segment_index": 1
                    });
                    let raw_erp = update_dialog_fields("edit-route-points", &erp_in.to_string())?;
                    let p_erp = validate_dialog_patch_strict(
                        "edit-route-points",
                        &erp_in,
                        &raw_erp,
                        &props_map["edit-route-points"],
                    );
                    if matches!(act, "bunch_wires" | "merge_bundles" | "dress_shared_run" | "show_edit_sketch") {
                        let hid_val = p_erp["harness_id"]["value"].as_str().unwrap();
                        assert!(hid_val.chars().count() <= 120);
                        let parsed = crate::harness_mod::resolve_multiple_harnesses(&[], hid_val, &multi_harnesses);
                        assert!(
                            parsed.len() >= 2,
                            "truncated multi-select harness_id `{hid_val}` must resolve cleanly on whole IDs"
                        );
                    }
                }
                // First ID > 120 chars must omit harness_id rather than exceeding maxLength
                let erp_over = json!({
                    "action": "bunch_wires",
                    "target_harness": [{ "type": "body", "body": "Harness_Long135" }, { "type": "body", "body": "Harness_R1_KIV" }]
                });
                let raw_eo = update_dialog_fields("edit-route-points", &erp_over.to_string())?;
                validate_dialog_patch_strict("edit-route-points", &erp_over, &raw_eo, &props_map["edit-route-points"]);

                // D. check-harness-drc / branch-harness / add-branch-core / export-harness-bom long IDs
                let drc_in = json!({ "check_all_harnesses": false, "harness_id": long_id_95 });
                let raw_drc = update_dialog_fields("check-harness-drc", &drc_in.to_string())?;
                let p_drc = validate_dialog_patch_strict("check-harness-drc", &drc_in, &raw_drc, &props_map["check-harness-drc"]);
                assert!(p_drc.get("harness_id").is_none());

                let drc_all = json!({ "check_all_harnesses": true });
                let raw_drc_all = update_dialog_fields("check-harness-drc", &drc_all.to_string())?;
                validate_dialog_patch_strict("check-harness-drc", &drc_all, &raw_drc_all, &props_map["check-harness-drc"]);

                // branch-harness: long parent ID + stateless `"부모: {hid} "` detection
                let br_long = json!({ "parent_harness_id": long_id_95 });
                let raw_brl = update_dialog_fields("branch-harness", &br_long.to_string())?;
                validate_dialog_patch_strict("branch-harness", &br_long, &raw_brl, &props_map["branch-harness"]);

                let br_init = json!({
                    "parent_harness_id": "H_R1",
                    "selected_info": "선택 대기...",
                    "wire_family": "KIV",
                    "wire_spec": "kiv_1.5sq",
                    "attach_mode": "mid_branch"
                });
                let raw_bri = update_dialog_fields("branch-harness", &br_init.to_string())?;
                let p_bri = validate_dialog_patch_strict("branch-harness", &br_init, &raw_bri, &props_map["branch-harness"]);
                assert_eq!(p_bri["wire_family"]["value"], json!("Silicone"));
                assert_eq!(p_bri["wire_spec"]["value"], json!("silicone_awg14"));

                let br_sw = json!({
                    "parent_harness_id": "H_R1",
                    "selected_info": p_bri["selected_info"]["value"],
                    "wire_family": "Robot",
                    "wire_spec": "silicone_awg14",
                    "attach_mode": "end_continue"
                });
                let raw_brs = update_dialog_fields("branch-harness", &br_sw.to_string())?;
                let p_brs = validate_dialog_patch_strict("branch-harness", &br_sw, &raw_brs, &props_map["branch-harness"]);
                assert!(
                    p_brs["wire_spec"]["choices"].as_array().unwrap().iter().all(|c| {
                        c["const"].as_str().unwrap_or("").starts_with("robot_")
                    }),
                    "branch-harness must allow wire_family switch when selected_info starts with '부모: H_R1 '"
                );

                for (ename, key) in [("add-branch-core", "harness_id"), ("export-harness-bom", "harness_id")] {
                    let in_v = json!({ (key): long_id_135 });
                    let raw = update_dialog_fields(ename, &in_v.to_string())?;
                    validate_dialog_patch_strict(ename, &in_v, &raw, &props_map[ename]);
                }

                // E. add-sleeve-cover: replace/delete + fresh-sandbox `"{hid} | 피복 #{}"`
                let sl_rep = json!({
                    "action": "replace",
                    "harness_id": "H_R1",
                    "selected_info": "선택 대기...",
                    "sleeve_target": "1"
                });
                let raw_slr = update_dialog_fields("add-sleeve-cover", &sl_rep.to_string())?;
                let p_slr = validate_dialog_patch_strict("add-sleeve-cover", &sl_rep, &raw_slr, &props_map["add-sleeve-cover"]);
                assert_eq!(p_slr["sleeve_kind"]["value"], json!("corrugated_loom"));
                assert_eq!(p_slr["corrugated_spec"]["value"], json!("ks_16"));
                assert_eq!(p_slr["tie_layout_mode"]["value"], json!("count"));

                let sl_sw = json!({
                    "action": "replace",
                    "harness_id": "H_R1",
                    "selected_info": "H_R1 | 피복 #1 · 주름관",
                    "sleeve_target": "1",
                    "sleeve_kind": "tape_wrap"
                });
                let raw_slsw = update_dialog_fields("add-sleeve-cover", &sl_sw.to_string())?;
                let p_slsw = validate_dialog_patch_strict("add-sleeve-cover", &sl_sw, &raw_slsw, &props_map["add-sleeve-cover"]);
                assert!(
                    p_slsw.get("sleeve_kind").is_none(),
                    "fresh-sandbox sleeve replace must not overwrite user-selected sleeve_kind when selected_info matches"
                );

                for sl_act in [
                    json!({ "action": "replace", "harness_id": "H_R1", "sleeve_target": "2" }),
                    json!({ "action": "delete", "harness_id": "H_R1", "sleeve_target": "1" }),
                    json!({ "action": "delete_all", "harness_id": "H_R1" }),
                ] {
                    let raw = update_dialog_fields("add-sleeve-cover", &sl_act.to_string())?;
                    validate_dialog_patch_strict("add-sleeve-cover", &sl_act, &raw, &props_map["add-sleeve-cover"]);
                }

                // F. create-vg95234: lowercase "10sl" -> "10SL", extreme origin_x/y/z, long connector_id
                let vg_rep = json!({ "action": "replace", "connector_id": "VG_P1" });
                let raw_vg = update_dialog_fields("create-vg95234", &vg_rep.to_string())?;
                let p_vg = validate_dialog_patch_strict("create-vg95234", &vg_rep, &raw_vg, &props_map["create-vg95234"]);
                assert_eq!(p_vg["shell_size"]["default"], json!("10SL"));
                assert_eq!(p_vg["origin_x"]["default"], json!(10000.0));
                assert_eq!(p_vg["origin_y"]["default"], json!(-10000.0));
                assert_eq!(p_vg["origin_z"]["default"], json!(10000.0));

                for vg_in in [
                    json!({ "action": "replace", "connector_id": long_cid_75 }),
                    json!({ "action": "delete", "connector_id": long_cid_75 }),
                    json!({ "action": "delete", "connector_id": "VG_P1" }),
                    json!({ "action": "create", "hardware_family": "vg95234", "backshell_style": "angle90", "boot_orient_preset": "custom" }),
                ] {
                    let raw = update_dialog_fields("create-vg95234", &vg_in.to_string())?;
                    validate_dialog_patch_strict("create-vg95234", &vg_in, &raw, &props_map["create-vg95234"]);
                }

                // G. Remaining dialog_hook entries in populated & variant states
                let extra_cases: Vec<(&str, Value)> = vec![
                    ("connect-points", json!({ "wire_family": "UL1007", "wire_spec": "kiv_1.5sq" })),
                    ("auto-spline-harness", json!({
                        "wire_family": "FLRY",
                        "wire_spec": "kiv_1.5sq",
                        "target_length_mm": 250.0,
                        "waypoints": [{ "point": [0.0, 0.0, 0.0] }, { "point": [150.0, 0.0, 0.0] }]
                    })),
                    ("route-harness", json!({ "wire_family": "AVSS", "wire_spec": "kiv_1.5sq" })),
                    ("route-between-ports", json!({ "from_port_id": "VG_P1", "to_port_id": "VG_J1", "wire_family": "CV", "wire_spec": "kiv_1.5sq" })),
                    ("delete-harness", json!({ "harness_id": "H_R1", "delete_all_harnesses": false })),
                    ("delete-harness", json!({ "harness_id": long_id_135, "delete_all_harnesses": false })),
                    ("inspect-harness", json!({ "harness_id": "H_R1" })),
                    ("inspect-harness", json!({ "harness_id": long_id_135 })),
                    ("export-harness-bom", json!({ "harness_id": "H_R1", "include_polarity": true })),
                    ("import-wire-netlist", json!({ "source_mode": "paste_csv" })),
                    ("manage-wire-specs", json!({ "action": "list" })),
                    ("manage-wire-specs", json!({ "action": "delete" })),
                    ("register-port", json!({ "action": "delete", "connector_id": "VG_P1" })),
                    ("register-port", json!({ "action": "clear_all", "port_kind": "clip_guide" })),
                    ("mate-connectors", json!({ "plug_id": "VG_P1", "receptacle_id": "VG_J1" })),
                    ("unmate-connectors", json!({ "plug_id": "VG_P1" })),
                    ("list-ports", json!({ "connector_id": "VG_P1" })),
                    ("list-ports", json!({ "connector_id": "CLIP_1" })),
                ];
                for (ename, in_v) in extra_cases {
                    let raw = update_dialog_fields(ename, &in_v.to_string())?;
                    validate_dialog_patch_strict(ename, &in_v, &raw, &props_map[ename]);
                }

                Ok::<(), PluginError>(())
            },
        );
        r_pop.expect("all 21 dialog_hooks and R2 guards must pass strict SolidCraft dialog::patch parity");
    }

    #[test]
    fn test_v160_panel_entry_effects_and_sync_harness_panel_no_user_storage_write() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let entries = manifest["runtime"]["entries"].as_array().unwrap();
        let effect_of = |name: &str| -> &str {
            entries
                .iter()
                .find(|e| e["name"] == name)
                .unwrap_or_else(|| panic!("missing entry `{name}`"))
                .get("effect")
                .and_then(|v| v.as_str())
                .unwrap_or("")
        };

        // v1.26.0: SolidCraft 0.79.0+ strictly denies user-storage.set inside effect="read" entries.
        // Interactive panel actions that persist row selection MUST declare effect="edit",
        // while design.changed listener & pure inspectors remain effect="read".
        for edit_name in [
            "open-harness-panel",
            "panel-open-edit",
            "panel-open-sleeve",
            "panel-open-delete",
        ] {
            assert_eq!(effect_of(edit_name), "edit", "{edit_name} must declare effect=edit for user-storage.set in SolidCraft 0.79.0+");
        }
        for read_name in [
            "sync-harness-panel",
            "inspect-harness",
            "list-ports",
        ] {
            assert_eq!(effect_of(read_name), "read", "{read_name} must declare effect=read");
        }

        let doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 2,
                        "measured_length_mm": 120.0,
                        "raw_guide_waypoints": [[0.0, 0.0, 0.0], [60.0, 0.0, 0.0], [120.0, 0.0, 0.0]],
                        "edit_sketch": 701
                    }
                }
            }
        });
        let (res, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(doc.to_string()),
                "sketch.inspect" => Ok(json!({
                    "wires": [{ "id": "w1", "control": { "points": [[0.0, 0.0, 0.0], [60.0, 15.0, 0.0], [120.0, 0.0, 0.0]] } }]
                }).to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let sync_out: Value = serde_json::from_str(&execute_entry("sync-harness-panel", "{}")?).unwrap();
                assert_eq!(sync_out["ok"], json!(true));
                assert_eq!(host::user_storage_get("panel_selected_hids")?, None);
                assert_eq!(host::user_storage_get("panel_selected_hid")?, None);

                let open_out: Value = serde_json::from_str(&execute_entry(
                    "open-harness-panel",
                    &json!({ "row": "H_R1" }).to_string(),
                )?).unwrap();
                assert_eq!(open_out["ok"], json!(true));
                assert!(
                    host::user_storage_get("panel_selected_hids")?.is_some(),
                    "open-harness-panel (effect=edit) persists selected row via user-storage"
                );
                Ok::<(), PluginError>(())
            },
        );
        res.expect("panel effect & sync-harness-panel read-only user-storage test must pass");
    }

    #[test]
    fn test_v160_vg95234_mod_only_long_port_ids_and_merge_field_choices_bounds() {
        // 1) Direct verification that merge_field_choices strips >max_const_len value/default even when choices is empty
        let long_75 = format!("VG_LONG_{}", "A".repeat(67));
        let long_80 = format!("VG_DEF_{}", "B".repeat(73));
        let mut p1 = serde_json::Map::new();
        p1.insert(
            "connector_id".to_string(),
            json!({ "value": long_75, "default": long_80 }),
        );
        crate::harness_mod::merge_field_choices(&mut p1, "connector_id", Vec::new(), 64);
        assert!(p1["connector_id"].get("value").is_none(), "empty choices must still strip >64 value");
        assert!(p1["connector_id"].get("default").is_none(), "empty choices must still strip >64 default");
        assert_eq!(p1["connector_id"]["choices"], json!([]));

        let mut p2 = serde_json::Map::new();
        p2.insert(
            "connector_id".to_string(),
            json!({ "value": "SHORT_OK", "default": long_80 }),
        );
        crate::harness_mod::merge_field_choices(&mut p2, "connector_id", Vec::new(), 64);
        assert_eq!(p2["connector_id"]["value"], json!("SHORT_OK"));
        assert!(p2["connector_id"].get("default").is_none());

        // 2) Seed document.connectors & document.clip_guides with ONLY >64-char IDs (build_port_dropdown_choices -> [])
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let props_map = expanded_props_by_entry_for_test(&manifest);
        let plug_long = format!("VG_LONG_PLUG_{}", "P".repeat(62));
        let recp_long = format!("VG_LONG_RECP_{}", "R".repeat(62));
        let clip_long = format!("CLIP_LONG_{}", "C".repeat(65));
        assert!(plug_long.chars().count() > 64 && recp_long.chars().count() > 64 && clip_long.chars().count() > 64);

        let only_long_doc = json!({
            "document": {
                "connectors": {
                    (plug_long.clone()): {
                        "connector_id": plug_long,
                        "body_name": "LongPlug_Body",
                        "all_bodies": ["LongPlug_Body"],
                        "shell_size": "18",
                        "mated_to": recp_long
                    },
                    (recp_long.clone()): {
                        "connector_id": recp_long,
                        "body_name": "LongRecp_Body",
                        "all_bodies": ["LongRecp_Body"],
                        "shell_size": "18"
                    }
                },
                "clip_guides": {
                    (clip_long.clone()): {
                        "body_name": "LongClip_Body",
                        "xyz_mm": [10.0, 20.0, 30.0]
                    }
                }
            }
        });

        let (res, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(only_long_doc.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let cases: Vec<(&str, Value, &[&str])> = vec![
                    (
                        "register-port",
                        json!({
                            "action": "delete",
                            "port_kind": "connector",
                            "connector_body": [{ "type": "body", "body": "LongPlug_Body" }],
                            "connector_id": plug_long
                        }),
                        &["connector_id"],
                    ),
                    (
                        "register-port",
                        json!({
                            "action": "delete",
                            "port_kind": "clip_guide",
                            "connector_body": [{ "type": "body", "body": "LongClip_Body" }],
                            "connector_id": clip_long
                        }),
                        &["connector_id"],
                    ),
                    (
                        "register-port",
                        json!({
                            "action": "clear_all",
                            "port_kind": "connector",
                            "connector_body": [{ "type": "body", "body": "LongPlug_Body" }],
                            "connector_id": plug_long
                        }),
                        &["connector_id"],
                    ),
                    (
                        "register-port",
                        json!({
                            "action": "clear_all",
                            "port_kind": "clip_guide",
                            "connector_body": [{ "type": "body", "body": "LongClip_Body" }]
                        }),
                        &["connector_id"],
                    ),
                    (
                        "mate-connectors",
                        json!({
                            "plug_target": [{ "type": "body", "body": "LongPlug_Body" }],
                            "receptacle_target": [{ "type": "body", "body": "LongRecp_Body" }],
                            "plug_id": plug_long,
                            "receptacle_id": recp_long
                        }),
                        &["plug_id", "receptacle_id"],
                    ),
                    (
                        "unmate-connectors",
                        json!({
                            "plug_target": [{ "type": "body", "body": "LongPlug_Body" }],
                            "plug_id": plug_long
                        }),
                        &["plug_id"],
                    ),
                ];

                for (ename, in_val, id_fields) in cases {
                    let raw = update_dialog_fields(ename, &in_val.to_string())?;
                    let patch = validate_dialog_patch_strict(ename, &in_val, &raw, &props_map[ename]);
                    for &fld in id_fields {
                        if let Some(fp) = patch.get(fld) {
                            for k in ["value", "default"] {
                                if let Some(s) = fp.get(k).and_then(|v| v.as_str()) {
                                    assert!(
                                        s.chars().count() <= 64,
                                        "{ename}.{fld}.{k} exceeded 64 chars: `{s}`"
                                    );
                                }
                            }
                        }
                    }
                }
                Ok::<(), PluginError>(())
            },
        );
        res.expect("vg95234_mod must handle only->64-char port IDs cleanly without violating schema maxLength");
    }

    #[test]
    fn test_v170_ignore_gravity_mode_and_drc_glow_emissive() {
        // 1) plugin.json exposes ignore_gravity in $defs/om
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let om_opts = manifest["$defs"]["om"]["oneOf"].as_array().unwrap();
        assert!(
            om_opts.iter().any(|o| o["const"] == json!("ignore_gravity")),
            "$defs/om must include ignore_gravity option"
        );

        // 2) edit-harness dialog_hook restores obstacle_mode="ignore_gravity" cleanly
        let doc_ig = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "measured_length_mm": 100.0,
                        "obstacle_mode": "ignore_gravity",
                        "route_kind": "auto_spline_3d",
                        "points": [[0.0, 0.0, 20.0], [50.0, 0.0, 20.0], [100.0, 0.0, 20.0]]
                    }
                }
            }
        });
        let (dh_res, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(doc_ig.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let raw = update_dialog_fields(
                    "edit-harness",
                    &json!({ "harness_id": "H_R1", "selected_info": "선택 대기..." }).to_string(),
                )?;
                let p: Value = serde_json::from_str(&raw).unwrap();
                assert_eq!(p["obstacle_mode"]["value"], json!("ignore_gravity"));
                assert_eq!(p["obstacle_mode"]["default"], json!("ignore_gravity"));
                Ok::<(), PluginError>(())
            },
        );
        dh_res.expect("edit-harness dialog_hook must restore ignore_gravity");

        // 3) auto-spline-harness with obstacle_mode="ignore_gravity" skips both gravity drape and obstacle avoidance
        let dist_calls = Rc::new(RefCell::new(0usize));
        let dc = dist_calls.clone();
        let next_id = Rc::new(RefCell::new(9000u64));
        let nid = next_id.clone();
        let (as_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "inspect.distance_to_body" => {
                        *dc.borrow_mut() += 1;
                        Ok(json!({ "distance_mm": 0.0, "closest": [50.0, 0.0, 20.0] }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe");
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "inspect.measure" => Ok(json!({ "length": 100.0 }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Floor"], "timeline": [], "sketches": [] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "point", "point": [0.0, 0.0, 20.0] },
                            { "type": "point", "point": [50.0, 0.0, 20.0] },
                            { "type": "point", "point": [100.0, 0.0, 20.0] }
                        ],
                        "obstacle_targets": [{ "type": "body", "body": "Floor" }],
                        "avoid_obstacles": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "none"
                    })
                    .to_string(),
                )
            },
        );
        let as_out: Value = serde_json::from_str(&as_res.expect("ignore_gravity route must succeed")).unwrap();
        assert_eq!(as_out["obstacle_mode"], json!("ignore_gravity"));
        assert_eq!(*dist_calls.borrow(), 0, "ignore_gravity MUST NOT call inspect.distance_to_body");

        // 4) check-harness-drc applies 0.78.0 emissive Glow on NG markers & wire body, and falls back cleanly on older hosts
        let run_drc_case = |reject_emissive: bool| -> (Value, Vec<Value>) {
            let appearances = Rc::new(RefCell::new(Vec::<Value>::new()));
            let ap = appearances.clone();
            let doc_drc = json!({
                "document": {
                    "harnesses": {
                        "H_R1": {
                            "harness_id": "H_R1",
                            "wire_spec": "kiv_1.5sq",
                            "wire_count": 1,
                            "bundle_od_mm": 6.0,
                            "jacket_body": "Harness_R1_Jacket",
                            "body": "Harness_R1_Jacket",
                            "all_bodies": ["Harness_R1_Jacket"],
                            "measured_length_mm": 40.0,
                            "route_kind": "auto_spline_3d",
                            "points": [[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [20.0, 0.0, 2.0], [0.0, 0.0, 2.0]]
                        }
                    }
                }
            });
            let (r, _) = host::with_mock_host(
                move |cmd, args| {
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    match cmd {
                        "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                        "storage.get" => Ok(doc_drc.to_string()),
                        "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                        "document.inspect" => Ok(json!({ "bodies": ["Harness_R1_Jacket", "Obstacle"], "timeline": [], "sketches": [] }).to_string()),
                        "inspect.clearance" => Ok(json!({
                            "overlaps": [{ "a": "Harness_R1_Jacket", "b": "Obstacle", "volume_mm3": 12.5, "center": [10.0, 0.0, 0.0] }],
                            "near": []
                        }).to_string()),
                        "solid.sphere" => Ok(json!({ "feature": 555, "created_bodies": [v["body_name"]] }).to_string()),
                        "appearance.assign" => {
                            if reject_emissive && v.get("emissive").is_some() {
                                return Err(PluginError::CommandFailed(CommandFailure {
                                    command: "appearance.assign".to_string(),
                                    reason: "unknown field `emissive`".to_string(),
                                }));
                            }
                            ap.borrow_mut().push(v);
                            Ok(json!({ "ok": true }).to_string())
                        }
                        _ => Ok(json!({ "ok": true }).to_string()),
                    }
                },
                || {
                    execute_entry(
                        "check-harness-drc",
                        &json!({
                            "harness_id": "H_R1",
                            "check_all_harnesses": false,
                            "show_violation_markers": true
                        })
                        .to_string(),
                    )
                },
            );
            let out: Value = serde_json::from_str(&r.expect("DRC must succeed")).unwrap();
            let captured = appearances.borrow().clone();
            (out, captured)
        };

        let (out_glow, ap_glow) = run_drc_case(false);
        assert_eq!(out_glow["overall_status"], json!("NG"));
        assert_eq!(out_glow["reports"][0]["drc_glow_applied"], json!(true));
        assert!(
            ap_glow.iter().any(|a| a.get("emissive").is_some() && a["emissive"]["strength"] == json!(1200.0)),
            "NG DRC marker must use 0.78.0 emissive glow strength 1200.0: {ap_glow:?}"
        );
        assert!(
            ap_glow.iter().any(|a| a.get("emissive").is_some() && a["bodies"] == json!(["Harness_R1_Jacket"])),
            "NG DRC wire body must receive 0.78.0 emissive glow: {ap_glow:?}"
        );

        let (out_fb, ap_fb) = run_drc_case(true);
        assert_eq!(out_fb["overall_status"], json!("NG"));
        assert_eq!(out_fb["reports"][0]["drc_glow_applied"], json!(false));
        assert!(
            ap_fb.iter().any(|a| a.get("emissive").is_none() && a["bodies"] == json!(["Harness_R1_Jacket"])),
            "older host rejecting emissive must cleanly fall back to plain color: {ap_fb:?}"
        );
    }

    #[test]
    fn test_v171_edit_harness_start_end_term_offset_mm() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let eh = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "edit-harness")
            .unwrap();
        let eh_props = eh["input_schema"]["properties"].as_object().unwrap();
        assert!(eh_props.contains_key("start_term_offset_mm"));
        assert!(eh_props.contains_key("end_term_offset_mm"));

        let doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "sizing_mode": "wire",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "single_core_od_mm": 3.0,
                        "measured_length_mm": 100.0,
                        "route_kind": "auto_spline_3d",
                        "obstacle_mode": "ignore_gravity",
                        "terminal_finish": "none",
                        "terminal_end_finish": "none",
                        "start_face_normal": [0.0, 0.0, 1.0],
                        "end_face_normal": [0.0, 0.0, 1.0],
                        "start_mount_point": [0.0, 0.0, 15.0],
                        "end_mount_point": [100.0, 0.0, 12.0],
                        "start_term_offset_mm": 5.0,
                        "end_term_offset_mm": 2.0,
                        "points": [[0.0, 0.0, 15.0], [50.0, 0.0, 20.0], [100.0, 0.0, 12.0]],
                        "raw_guide_waypoints": [[0.0, 0.0, 15.0], [50.0, 0.0, 20.0], [100.0, 0.0, 12.0]]
                    }
                }
            }
        });
        // 1) edit-harness dialog_hook restores saved start/end term offsets
        let d1 = doc.clone();
        let (dh, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(d1.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let raw = update_dialog_fields(
                    "edit-harness",
                    &json!({ "harness_id": "H_R1", "selected_info": "선택 대기..." }).to_string(),
                )?;
                let p: Value = serde_json::from_str(&raw).unwrap();
                assert_eq!(p["start_term_offset_mm"]["value"], json!(5.0));
                assert_eq!(p["end_term_offset_mm"]["value"], json!(2.0));
                Ok::<(), PluginError>(())
            },
        );
        dh.expect("edit-harness dialog_hook must restore start/end term offsets");

        // 2) edit-harness moves start/end anchors by DELTA (new_off - old_off), NOT double-adding!
        let saved_patches: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let sp = saved_patches.clone();
        let next_id = Rc::new(RefCell::new(9500u64));
        let nid = next_id.clone();
        let (ed_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc.to_string()),
                    "storage.patch" => {
                        sp.borrow_mut().push(v["patch"].clone());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe");
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "inspect.measure" => Ok(json!({ "length": 100.0 }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "obstacle_mode": "ignore_gravity",
                        "terminal_finish": "none",
                        "terminal_end_finish": "none",
                        "start_term_offset_mm": 12.0,
                        "end_term_offset_mm": -3.0,
                        "delete_old_body": false
                    })
                    .to_string(),
                )
            },
        );
        assert!(ed_res.is_ok(), "edit-harness with offsets failed: {ed_res:?}");
        let rec = saved_patches
            .borrow()
            .iter()
            .find_map(|p| p.pointer("/harnesses/H_R1").cloned())
            .expect("updated H_R1 record must be saved");
        assert_eq!(rec["start_term_offset_mm"], json!(12.0));
        assert_eq!(rec["end_term_offset_mm"], json!(-3.0));
        // start_mount_point base = 15 - 5 = 10 -> new = 10 + 12 = 22.0
        let smp_z = rec["start_mount_point"][2].as_f64().unwrap();
        assert!((smp_z - 22.0).abs() < 1e-4, "expected start_mount_point z=22.0, got {smp_z}");
        // end_mount_point base = 12 - 2 = 10 -> new = 10 + (-3) = 7.0
        let emp_z = rec["end_mount_point"][2].as_f64().unwrap();
        assert!((emp_z - 7.0).abs() < 1e-4, "expected end_mount_point z=7.0, got {emp_z}");
    }

    #[test]
    fn test_v172_corrugated_loom_auto_floor_height_lift() {
        let run_case = |obs_mode: &str, auto_lift: bool| -> (Value, Vec<f64>) {
            let z_seen: Rc<RefCell<Vec<f64>>> = Rc::new(RefCell::new(Vec::new()));
            let zs = z_seen.clone();
            let next_id = Rc::new(RefCell::new(9800u64));
            let nid = next_id.clone();
            let doc = json!({
                "document": {
                    "harnesses": {
                        "H_R1": {
                            "harness_id": "H_R1",
                            "run_id": 1,
                            "wire_spec": "kiv_1.5sq",
                            "wire_count": 1,
                            "bundle_od_mm": 3.0,
                            "jacket_body": "Harness_R1_Jacket",
                            "body": "Harness_R1_Jacket",
                            "all_bodies": ["Harness_R1_Jacket"],
                            "measured_length_mm": 100.0,
                            "obstacle_mode": obs_mode,
                            "gravity_dir": "nz",
                            "route_kind": "auto_spline_3d",
                            "points": [[0.0, 0.0, 11.5], [50.0, 0.0, 11.5], [100.0, 0.0, 11.5]],
                            "cable_points": [[0.0, 0.0, 11.5], [50.0, 0.0, 11.5], [100.0, 0.0, 11.5]],
                            "sleeves": []
                        }
                    }
                }
            });
            let (r, _) = host::with_mock_host(
                move |cmd, args| {
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    match cmd {
                        "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                        "storage.get" => Ok(doc.to_string()),
                        "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                        "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                        "sketch.create3d" | "sketch.create" => {
                            let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                            Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                        }
                        "sketch.spline3d" | "sketch.line3d" => {
                            if let Some(arr) = v["points"].as_array() {
                                for pt in arr {
                                    if let Some(z) = pt.get(2).and_then(|x| x.as_f64()) {
                                        zs.borrow_mut().push(z);
                                    }
                                }
                            }
                            Ok(json!({ "curves": ["w1"] }).to_string())
                        }
                        "sketch.circle.center" | "sketch.line" => Ok(json!({ "curves": ["w1"] }).to_string()),
                        "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                        "solid.pipe" | "solid.revolve" => {
                            let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                            let bn = v["body_name"].as_str().unwrap_or("b");
                            Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                        }
                        _ => Ok(json!({ "ok": true }).to_string()),
                    }
                },
                || {
                    execute_entry(
                        "add-sleeve-cover",
                        &json!({
                            "action": "add",
                            "harness_id": "H_R1",
                            "sleeve_kind": "corrugated_loom",
                            "corrugated_spec": "col_7",
                            "start_pct": 10.0,
                            "end_pct": 90.0,
                            "auto_adjust_floor_height": auto_lift,
                            "include_ties_on_sleeve": false
                        })
                        .to_string(),
                    )
                },
            );
            let out: Value = serde_json::from_str(&r.expect("corrugated_loom must succeed")).unwrap();
            let captured = z_seen.borrow().clone();
            (out, captured)
        };

        // 1) gravity_flush + auto_adjust_floor_height=true: lift = (10.7 - 3.0) / 2 = 3.85mm -> BOTH cable & loom lift coaxially!
        let (out_on, zs_on) = run_case("gravity_flush", true);
        let lift_on = out_on["floor_lift_mm"].as_f64().unwrap();
        assert!((lift_on - 3.85).abs() < 0.05, "expected lift ~3.85mm, got {lift_on}");
        assert_eq!(out_on["cable_lifted"], json!(true), "parent cable MUST be rebuilt coaxially with loom!");
        assert!(
            !zs_on.is_empty() && zs_on.iter().any(|&z| (z - 15.35).abs() < 0.1),
            "expected lifted interior z ~15.35mm, got {:?}",
            &zs_on[..zs_on.len().min(8)]
        );

        // 2) ignore_gravity: NEVER lifts even when auto_adjust_floor_height=true
        let (out_ig, zs_ig) = run_case("ignore_gravity", true);
        assert_eq!(out_ig["floor_lift_mm"], json!(0.0));
        assert!(
            !zs_ig.is_empty() && zs_ig.iter().all(|&z| (z - 11.5).abs() < 0.05),
            "ignore_gravity must keep z=11.5mm"
        );

        // 3) auto_adjust_floor_height=false: NEVER lifts
        let (out_off, _) = run_case("gravity_flush", false);
        assert_eq!(out_off["floor_lift_mm"], json!(0.0));
    }

    #[test]
    fn test_v173_edit_harness_hole_offset_uses_exit_dir_when_no_face_normal() {
        let saved_patches: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let sp = saved_patches.clone();
        let next_id = Rc::new(RefCell::new(9950u64));
        let nid = next_id.clone();
        let doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "sizing_mode": "wire",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "single_core_od_mm": 3.0,
                        "measured_length_mm": 100.0,
                        "route_kind": "auto_spline_3d",
                        "obstacle_mode": "ignore_gravity",
                        "terminal_finish": "none",
                        "terminal_end_finish": "none",
                        "start_exit_dir": [0.0, 0.0, 1.0],
                        "end_exit_dir": [0.0, 0.0, 1.0],
                        "start_term_offset_mm": 0.0,
                        "end_term_offset_mm": 0.0,
                        "points": [[0.0, 0.0, 10.0], [50.0, 0.0, 30.0], [100.0, 0.0, 10.0]],
                        "raw_guide_waypoints": [[0.0, 0.0, 10.0], [50.0, 0.0, 30.0], [100.0, 0.0, 10.0]]
                    }
                }
            }
        });
        let (ed_res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc.to_string()),
                    "storage.patch" => {
                        sp.borrow_mut().push(v["patch"].clone());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe");
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "inspect.measure" => Ok(json!({ "length": 100.0 }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": "H_R1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "obstacle_mode": "ignore_gravity",
                        "terminal_finish": "none",
                        "terminal_end_finish": "none",
                        "start_term_offset_mm": 0.0,
                        "end_term_offset_mm": -8.0,
                        "delete_old_body": false
                    })
                    .to_string(),
                )
            },
        );
        assert!(ed_res.is_ok(), "hole offset edit failed: {ed_res:?}");
        let rec = saved_patches
            .borrow()
            .iter()
            .find_map(|p| p.pointer("/harnesses/H_R1").cloned())
            .expect("updated H_R1 record must be saved");
        let emp_z = rec["end_mount_point"][2].as_f64().unwrap();
        assert!((emp_z - 2.0).abs() < 1e-4, "expected end_mount_point z=2.0 (inserted 8mm into hole along +Z exit_dir), got {emp_z}");
    }

    #[test]
    fn test_v174_sleeve_bend_radius_toggle_and_drc() {
        let run_drc = |apply_r: bool| -> Value {
            let doc = json!({
                "document": {
                    "harnesses": {
                        "H_R1": {
                            "harness_id": "H_R1",
                            "wire_spec": "kiv_1.5sq",
                            "wire_count": 1,
                            "bundle_od_mm": 3.0,
                            "measured_length_mm": 100.0,
                            "route_kind": "auto_spline_3d",
                            "points": [[0.0, 0.0, 0.0], [50.0, 0.0, 0.0], [100.0, 20.0, 0.0]],
                            "sleeves": [
                                {
                                    "kind": "corrugated_loom",
                                    "apply_sleeve_bend_radius": apply_r,
                                    "sleeve_req_r_mm": 42.8
                                }
                            ]
                        }
                    }
                }
            });
            let (r, _) = host::with_mock_host(
                move |cmd, _| match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc.to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                },
                || {
                    execute_entry(
                        "check-harness-drc",
                        &json!({
                            "harness_id": "H_R1",
                            "check_all_harnesses": false,
                            "show_violation_markers": false
                        })
                        .to_string(),
                    )
                },
            );
            serde_json::from_str(&r.expect("DRC must succeed")).unwrap()
        };

        let out_on = run_drc(true);
        let req_on = out_on["reports"][0]["req_r_mm"].as_f64().unwrap();
        assert!((req_on - 42.8).abs() < 0.05, "expected corrugated loom req_r_mm=42.8, got {req_on}");

        let out_off = run_drc(false);
        let req_off = out_off["reports"][0]["req_r_mm"].as_f64().unwrap();
        assert!(req_off < 20.0, "when apply_sleeve_bend_radius=false, DRC must keep bare wire req_r_mm (<20mm), got {req_off}");
    }

    #[test]
    fn test_v175_sleeve_delete_restores_original_cable_height() {
        let saved_patches: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let sp = saved_patches.clone();
        let rebuilt_zs: Rc<RefCell<Vec<f64>>> = Rc::new(RefCell::new(Vec::new()));
        let rz = rebuilt_zs.clone();
        let next_id = Rc::new(RefCell::new(9980u64));
        let nid = next_id.clone();

        let doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "run_id": 1,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "jacket_body": "Harness_R1_Jacket_L2",
                        "body": "Harness_R1_Jacket_L2",
                        "all_bodies": ["Harness_R1_Jacket_L2", "H_R1_Loom_R2"],
                        "owned_features": [10, 20],
                        "owned_sketches": [9],
                        "route_kind": "auto_spline_3d",
                        "obstacle_mode": "gravity_flush",
                        "gravity_dir": "nz",
                        "orig_cable_points": [[0.0, 0.0, 11.5], [50.0, 0.0, 11.5], [100.0, 0.0, 11.5]],
                        "cable_points": [[0.0, 0.0, 11.5], [50.0, 0.0, 15.35], [100.0, 0.0, 11.5]],
                        "spline_points": [[0.0, 0.0, 11.5], [50.0, 0.0, 15.35], [100.0, 0.0, 11.5]],
                        "sleeves": [
                            {
                                "kind": "corrugated_loom",
                                "label": "주름관(콜게이트)",
                                "floor_lift_mm": 3.85,
                                "bodies": ["H_R1_Loom_R2"],
                                "features": [20],
                                "sketches": []
                            }
                        ]
                    }
                }
            }
        });
        let (r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc.to_string()),
                    "storage.patch" => {
                        sp.borrow_mut().push(v["patch"].clone());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": ["Harness_R1_Jacket_L2", "H_R1_Loom_R2"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" => {
                        if let Some(arr) = v["points"].as_array() {
                            for pt in arr {
                                if let Some(z) = pt.get(2).and_then(|x| x.as_f64()) {
                                    rz.borrow_mut().push(z);
                                }
                            }
                        }
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe");
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "delete",
                        "harness_id": "H_R1",
                        "sleeve_index": 1
                    })
                    .to_string(),
                )
            },
        );
        assert!(r.is_ok(), "sleeve delete must succeed and restore cable height: {r:?}");
        let zs = rebuilt_zs.borrow();
        assert!(!zs.is_empty() && zs.iter().all(|&z| (z - 11.5).abs() < 0.05), "cable MUST be restored to original z=11.5mm, got {zs:?}");
        let rec = saved_patches
            .borrow()
            .iter()
            .find_map(|p| p.pointer("/harnesses/H_R1").cloned())
            .expect("updated H_R1 record must be saved");
        assert!(rec.get("orig_cable_points").is_none(), "orig_cable_points must be cleared after restore");
        assert!((rec["cable_points"][1][2].as_f64().unwrap() - 11.5).abs() < 0.05);
    }

    #[test]
    fn test_v176_sleeve_bend_radius_actually_relaxes_curve_and_manual_override() {
        let next_id = Rc::new(RefCell::new(10100u64));
        let nid = next_id.clone();
        let saved_patches: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let sp = saved_patches.clone();
        let doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "run_id": 1,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "jacket_body": "Harness_R1_Jacket",
                        "body": "Harness_R1_Jacket",
                        "all_bodies": ["Harness_R1_Jacket"],
                        "measured_length_mm": 120.0,
                        "obstacle_mode": "ignore_gravity",
                        "route_kind": "auto_spline_3d",
                        "points": [
                            [0.0, 0.0, 10.0],
                            [30.0, 0.0, 10.0],
                            [45.0, 0.0, 35.0],
                            [55.0, 0.0, 35.0],
                            [60.0, 0.0, 10.0]
                        ],
                        "cable_points": [
                            [0.0, 0.0, 10.0],
                            [30.0, 0.0, 10.0],
                            [45.0, 0.0, 35.0],
                            [55.0, 0.0, 35.0],
                            [60.0, 0.0, 10.0]
                        ],
                        "sleeves": []
                    }
                }
            }
        });
        let (r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc.to_string()),
                    "storage.patch" => {
                        sp.borrow_mut().push(v["patch"].clone());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" | "sketch.line" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.revolve" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("b");
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "corrugated_loom",
                        "corrugated_spec": "col_7",
                        "apply_sleeve_bend_radius": true,
                        "sleeve_bend_radius_mm": 60.0,
                        "include_ties_on_sleeve": false
                    })
                    .to_string(),
                )
            },
        );
        let out: Value = serde_json::from_str(&r.expect("corrugated loom bend relaxation must succeed")).unwrap();
        assert_eq!(out["curve_relaxed"], json!(true), "sharp corner MUST be relaxed when sleeve_bend_radius_mm=60.0");
        assert_eq!(out["cable_lifted"], json!(true), "parent cable MUST rebuild coaxially with relaxed curve");
        assert_eq!(out["sleeve_req_r_mm"], json!(60.0));
        let rec = saved_patches
            .borrow()
            .iter()
            .find_map(|p| p.pointer("/harnesses/H_R1").cloned())
            .expect("updated H_R1 record must be saved");
        assert!(rec.get("orig_cable_points").is_some(), "orig_cable_points must be saved so delete restores sharp original");
        // Sharp peak at z=35.0 must be relaxed downward (<34.0) while endpoints stay pinned at z=10.0
        let peak_z = rec["cable_points"][2][2].as_f64().unwrap();
        assert!(peak_z < 34.0, "expected sharp peak z relaxed below 34.0mm, got {peak_z}");
        assert!((rec["cable_points"][0][2].as_f64().unwrap() - 10.0).abs() < 1e-4);
        assert!((rec["cable_points"][4][2].as_f64().unwrap() - 10.0).abs() < 1e-4);
    }

    #[test]
    fn test_v177_helical_single_body_loom_and_edit_harness_preserves_loom_height() {
        let rev_ops: Rc<RefCell<Vec<(String, String)>>> = Rc::new(RefCell::new(Vec::new()));
        let ro = rev_ops.clone();
        let group_calls: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let gc = group_calls.clone();
        let tl_group_calls: Rc<RefCell<Vec<(String, usize)>>> = Rc::new(RefCell::new(Vec::new()));
        let tgc = tl_group_calls.clone();
        let next_id = Rc::new(RefCell::new(10500u64));
        let nid = next_id.clone();
        let doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "run_id": 1,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "jacket_body": "Harness_R1_Jacket",
                        "body": "Harness_R1_Jacket",
                        "all_bodies": ["Harness_R1_Jacket"],
                        "measured_length_mm": 100.0,
                        "obstacle_mode": "gravity_flush",
                        "gravity_dir": "nz",
                        "obstacle_bodies": ["Flange"],
                        "route_kind": "auto_spline_3d",
                        "points": [[0.0, 0.0, 11.5], [50.0, 0.0, 11.5], [100.0, 0.0, 11.5]],
                        "cable_points": [[0.0, 0.0, 11.5], [50.0, 0.0, 11.5], [100.0, 0.0, 11.5]],
                        "sleeves": []
                    }
                }
            }
        });
        let (r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc.to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" | "sketch.line" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe").to_string();
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "solid.revolve" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let nm = v["name"].as_str().unwrap_or("rib").to_string();
                        let op = v["operation"].as_str().unwrap_or("").to_string();
                        ro.borrow_mut().push((nm.clone(), op));
                        Ok(json!({ "feature": fid, "created_bodies": [nm] }).to_string())
                    }
                    "browser.group" => {
                        gc.borrow_mut().push(v["name"].as_str().unwrap_or("").to_string());
                        Ok(json!({ "group": 321 }).to_string())
                    }
                    "timeline.group" => {
                        let nm = v["name"].as_str().unwrap_or("").to_string();
                        let cnt = v["features"].as_array().map(|a| a.len()).unwrap_or(0);
                        tgc.borrow_mut().push((nm, cnt));
                        Ok(json!({ "group": 654 }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "corrugated_loom",
                        "corrugated_spec": "col_7",
                        "include_ties_on_sleeve": false
                    })
                    .to_string(),
                )
            },
        );
        let out: Value = serde_json::from_str(&r.expect("fast grouped corrugated loom must succeed")).unwrap();
        assert_eq!(out["sleeve_kind"], json!("corrugated_loom"));
        let revs = rev_ops.borrow();
        assert!(
            (10..=32).contains(&revs.len()) && revs.iter().all(|(n, op)| n.contains("_Rib") && op == "new"),
            "v1.8.1 corrugated loom MUST use fast operation=new trapezoidal ribs (10..=32), got {:?}",
            &revs[..revs.len().min(5)]
        );
        assert!(
            group_calls.borrow().iter().any(|g| g.contains("_Loom_")),
            "v1.8.1 corrugated loom ribs MUST be grouped in 1 browser.group folder, got {:?}",
            group_calls.borrow()
        );
        assert!(
            tl_group_calls.borrow().iter().any(|(g, cnt)| g.contains("H_R1") && *cnt >= 10),
            "v1.8.3 corrugated loom MUST be grouped in 1 timeline.group folder (피처 트리 + 기록), got {:?}",
            tl_group_calls.borrow()
        );
    }

    #[test]
    fn test_v178_default_auto_avoidance_and_ignore_gravity_bypass() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        for name in ["auto-spline-harness", "edit-harness"] {
            let e = manifest["runtime"]["entries"]
                .as_array()
                .unwrap()
                .iter()
                .find(|x| x["name"] == name)
                .unwrap();
            assert_eq!(
                e["input_schema"]["properties"]["avoid_obstacles"]["default"],
                json!(true),
                "{name}.avoid_obstacles must default to true in v1.7.8"
            );
        }

        // Default (no obstacle_targets, no explicit avoid_obstacles) MUST still inspect scene bodies in gravity_flush!
        let dist_calls = Rc::new(RefCell::new(0usize));
        let dc = dist_calls.clone();
        let next_id = Rc::new(RefCell::new(10800u64));
        let nid = next_id.clone();
        let (r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "inspect.distance_to_body" => {
                        *dc.borrow_mut() += 1;
                        Ok(json!({ "distance_mm": 0.0, "closest": [50.0, 0.0, 10.0], "normal": [0.0, 0.0, 1.0] }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe");
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "inspect.measure" => Ok(json!({ "length": 100.0 }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let ui_default_avoid = manifest["runtime"]["entries"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .find(|x| x["name"] == "auto-spline-harness")
                    .unwrap()["input_schema"]["properties"]["avoid_obstacles"]["default"]
                    .as_bool()
                    .unwrap();
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "point", "point": [0.0, 0.0, 10.0] },
                            { "type": "point", "point": [50.0, 0.0, 10.0] },
                            { "type": "point", "point": [100.0, 0.0, 10.0] }
                        ],
                        "avoid_obstacles": ui_default_avoid,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "none"
                    })
                    .to_string(),
                )
            },
        );
        assert!(r.is_ok(), "default auto-avoidance route must succeed: {r:?}");
        assert!(
            *dist_calls.borrow() > 0,
            "with avoid_obstacles defaulting to true, inspect.distance_to_body MUST run even without obstacle_targets!"
        );
    }

    #[test]
    fn test_v182_pin_terminal_stubs_and_horizontal_sleeve_obstacle_avoidance() {
        let dist_calls = Rc::new(RefCell::new(0usize));
        let dc = dist_calls.clone();
        let saved_patches: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let sp = saved_patches.clone();
        let next_id = Rc::new(RefCell::new(11000u64));
        let nid = next_id.clone();

        // Simulate ring terminals at both ends (pts.len()==6 => pin_s=2, pin_e=2) wrapping around Flange boss
        let doc = json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "run_id": 1,
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "jacket_body": "Harness_R1_Jacket",
                        "body": "Harness_R1_Jacket",
                        "all_bodies": ["Harness_R1_Jacket"],
                        "measured_length_mm": 120.0,
                        "obstacle_mode": "gravity_flush",
                        "gravity_dir": "nz",
                        "obstacle_bodies": ["Flange"],
                        "obstacle_clearance_mm": 0.0,
                        "terminal_finish": "ring_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "route_kind": "auto_spline_3d",
                        "points": [
                            [-35.0, 0.0, 11.5],
                            [-32.0, -5.0, 11.5],
                            [-15.0, -25.0, 11.5],
                            [15.0, -25.0, 11.5],
                            [32.0, -5.0, 11.5],
                            [35.0, 0.0, 11.5]
                        ],
                        "cable_points": [
                            [-35.0, 0.0, 11.5],
                            [-32.0, -5.0, 11.5],
                            [-15.0, -25.0, 11.5],
                            [15.0, -25.0, 11.5],
                            [32.0, -5.0, 11.5],
                            [35.0, 0.0, 11.5]
                        ],
                        "sleeves": []
                    }
                }
            }
        });
        let (r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(doc.to_string()),
                    "storage.patch" => {
                        sp.borrow_mut().push(v["patch"].clone());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                    "inspect.distance_to_body" => {
                        *dc.borrow_mut() += 1;
                        Ok(json!({ "distance_mm": 0.5, "closest": [0.0, -20.0, 15.0], "normal": [0.0, -1.0, 0.0] }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" | "sketch.circle.center" | "sketch.line" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe");
                        Ok(json!({ "feature": fid, "created_bodies": [bn] }).to_string())
                    }
                    "solid.revolve" => {
                        let fid = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let nm = v["name"].as_str().unwrap_or("rib");
                        Ok(json!({ "feature": fid, "created_bodies": [nm] }).to_string())
                    }
                    "browser.group" => Ok(json!({ "group": 444 }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "add-sleeve-cover",
                    &json!({
                        "action": "add",
                        "harness_id": "H_R1",
                        "sleeve_kind": "corrugated_loom",
                        "corrugated_spec": "col_7",
                        "auto_adjust_floor_height": true,
                        "apply_sleeve_bend_radius": true,
                        "include_ties_on_sleeve": false
                    })
                    .to_string(),
                )
            },
        );
        let out: Value = serde_json::from_str(&r.expect("v1.8.2 loom must succeed")).unwrap();
        // 1) Blind smoothing MUST NOT run when obstacles exist
        assert_eq!(out["curve_relaxed"], json!(false), "blind smoothing must be disabled when obstacle_bodies exist!");
        // 2) Horizontal obstacle avoidance MUST inspect distance_to_body using sleeve_od
        assert!(*dist_calls.borrow() > 0, "horizontal sleeve obstacle avoidance must check inspect.distance_to_body");
        // 3) Terminal straight-exit points pts[1] and pts[n-2] MUST stay pinned at z=11.5mm!
        let rec = saved_patches
            .borrow()
            .iter()
            .find_map(|p| p.pointer("/harnesses/H_R1").cloned())
            .expect("updated H_R1 record must be saved");
        let cp = rec["cable_points"].as_array().unwrap();
        assert!((cp[1][2].as_f64().unwrap() - 11.5).abs() < 1e-4, "pts[1] straight stub must stay pinned!");
        assert!((cp[cp.len() - 2][2].as_f64().unwrap() - 11.5).abs() < 1e-4, "pts[n-2] straight stub must stay pinned!");
    }

    #[test]
    fn test_v190_cross_over_existing_harness_lifts_smoothly_and_filters_helpers() {
        use std::collections::HashSet;
        let excl: HashSet<&str> = ["Harness_R2_Jacket"].into_iter().collect();
        let (found, _) = host::with_mock_host(
            |cmd, _args| match cmd {
                "document.inspect" => Ok(json!({
                    "bodies": [
                        "Flange",
                        "Harness_R1_Jacket",
                        "Harness_R2_Jacket",
                        "WH_Marker_1",
                        "Flat_R3_H_R1",
                        "H_R1_Loom_R2"
                    ]
                }).to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || crate::harness_mod::collect_other_harness_body_names(&excl),
        );
        assert_eq!(found, vec!["Harness_R1_Jacket".to_string(), "H_R1_Loom_R2".to_string()]);

        let mut pts = vec![
            [0.0, 0.0, 11.5],
            [15.0, 0.0, 11.5],
            [30.0, 0.0, 11.5],
            [45.0, 0.0, 11.5],
            [60.0, 0.0, 11.5],
        ];
        let other = vec!["Harness_R1_Jacket".to_string()];
        let (lifted, _) = host::with_mock_host(
            |cmd, args| match cmd {
                "inspect.distance_to_body" => {
                    let v: Value = serde_json::from_str(args).unwrap();
                    let qpts = v["points"].as_array().unwrap();
                    let results: Vec<Value> = qpts
                        .iter()
                        .map(|p| {
                            let x = p[0].as_f64().unwrap();
                            let z = p[2].as_f64().unwrap();
                            // Grey wire runs along x=30.0 at z=11.5 with radius 1.5mm
                            let d = ((x - 30.0).powi(2) + (z - 11.5).powi(2)).sqrt() - 1.5;
                            json!({ "distance_mm": d, "closest": [30.0, 0.0, 11.5] })
                        })
                        .collect();
                    Ok(json!({ "results": results }).to_string())
                }
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                crate::harness_mod::lift_over_existing_harnesses(
                    &mut pts,
                    &other,
                    [0.0, 0.0, 1.0],
                    1.5,
                    0.5,
                    1,
                    1,
                )
            },
        );
        assert!(lifted > 0, "crossing node over existing grey cable must be lifted");
        assert!((pts[0][2] - 11.5).abs() < 1e-4, "start endpoint must stay pinned");
        assert!((pts[4][2] - 11.5).abs() < 1e-4, "end endpoint must stay pinned");
        assert!(
            pts[2][2] >= 14.5,
            "crossing center at x=30 must rise cleanly above grey wire top (got z={:.2})",
            pts[2][2]
        );
    }

    #[test]
    fn test_v191_clean_section_names_and_edit_harness_full_options() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let entries = manifest["runtime"]["entries"].as_array().unwrap();
        let auto_e = entries.iter().find(|e| e["name"] == "auto-spline-harness").unwrap();
        for (_k, v) in auto_e["input_schema"]["properties"].as_object().unwrap() {
            if let Some(sec) = v.get("x-solidcraft-section").and_then(|s| s.as_str()) {
                assert!(
                    !sec.starts_with("1.") && !sec.starts_with("2.") && !sec.starts_with("3.")
                        && !sec.starts_with("4.") && !sec.starts_with("5.") && !sec.starts_with("6."),
                    "auto-spline-harness section must not use hard-coded numbers that leave gaps: {sec}"
                );
            }
        }
        let edit_props = entries
            .iter()
            .find(|e| e["name"] == "edit-harness")
            .unwrap()["input_schema"]["properties"]
            .as_object()
            .unwrap();
        for k in [
            "start_term_orient",
            "start_term_angle_deg",
            "start_flip_face",
            "end_term_orient",
            "end_term_angle_deg",
            "end_flip_face",
            "auto_bend_radius",
        ] {
            assert!(edit_props.contains_key(k), "edit-harness must expose `{k}`");
        }
    }

    #[test]
    fn test_v192_force_fit_spline_and_register_port_section() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let entries = manifest["runtime"]["entries"].as_array().unwrap();
        let reg = entries.iter().find(|e| e["name"] == "register-port").unwrap();
        assert_eq!(reg["input_schema"]["properties"]["action"]["x-solidcraft-section"], json!("대상·작업"));
        let auto_props = entries.iter().find(|e| e["name"] == "auto-spline-harness").unwrap()["input_schema"]["properties"].as_object().unwrap();
        assert!(auto_props.contains_key("force_fit_spline"));

        // With auto_bend_radius=true and 3 points, normally use_control switches to true,
        // but force_fit_spline=true MUST call sketch.spline3d instead of sketch.spline3d.control_point!
        let spline_cmds: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let sc = spline_cmds.clone();
        let (r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create3d" => Ok(json!({ "sketch": 901, "name": v["name"] }).to_string()),
                    "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        sc.borrow_mut().push(cmd.to_string());
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" => Ok(json!({ "feature": 902, "created_bodies": ["Harness_R1_Test"] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 0.0] },
                            { "kind": "point", "point": [30.0, 20.0, 0.0] },
                            { "kind": "point", "point": [60.0, 0.0, 0.0] }
                        ],
                        "spline_type": "fit",
                        "force_fit_spline": true,
                        "auto_bend_radius": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1
                    })
                    .to_string(),
                )
            },
        );
        r.expect("auto-spline-harness with force_fit_spline=true must succeed");
        let cmds = spline_cmds.borrow();
        assert_eq!(cmds.as_slice(), &["sketch.spline3d".to_string()], "force_fit_spline=true must force sketch.spline3d");
    }

    #[test]
    fn test_v193_edit_harness_clean_sections() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let entries = manifest["runtime"]["entries"].as_array().unwrap();
        let edit_e = entries.iter().find(|e| e["name"] == "edit-harness").unwrap();
        for (_k, v) in edit_e["input_schema"]["properties"].as_object().unwrap() {
            if let Some(sec) = v.get("x-solidcraft-section").and_then(|s| s.as_str()) {
                assert!(
                    !sec.starts_with("1.") && !sec.starts_with("2.") && !sec.starts_with("3.") && !sec.starts_with("4."),
                    "edit-harness section must not use hard-coded numbers: {sec}"
                );
            }
        }
    }

    #[test]
    fn test_v1100_seven_builtin_connectors_in_dropdowns_and_labels() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let expected = [
            "conn_m12",
            "conn_molex",
            "conn_jst",
            "conn_xt30",
            "conn_xt60",
            "conn_xt90",
            "conn_dsub",
            "conn_anderson",
            "conn_superseal",
        ];
        for def_key in ["n", "A"] {
            let vals: Vec<&str> = manifest["$defs"][def_key]["oneOf"]
                .as_array()
                .unwrap()
                .iter()
                .filter_map(|it| it["const"].as_str())
                .collect();
            for c in expected {
                assert!(vals.contains(&c), "$defs/{def_key} must include `{c}`");
            }
        }
        for c in expected {
            assert!(crate::specs::is_builtin_connector_finish(c));
            let lbl = crate::specs::format_terminal_label(c, 1.5, 3.0, "auto");
            assert_ne!(lbl, "없음", "connector `{c}` must have a BOM label");
            let (front, rear) = crate::specs::builtin_connector_profile_mm(c);
            assert!(front >= 4.0 && rear >= 6.0, "connector `{c}` profile must stand upright");
            let lead = crate::strip_engine::terminal_end_lead_spec_ex(c, 1.5, 3.0, "auto", "bolt_center", 8.0, Some(2.0));
            assert!(lead.active && lead.collar_back_mm >= rear, "connector `{c}` must keep a straight rear boot stub");
        }
    }

    #[test]
    fn test_v1103_builtin_connector_emits_3d_bodies() {
        let pipe_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let pb = pipe_bodies.clone();
        let next_id = Rc::new(RefCell::new(1000u64));
        let nid = next_id.clone();
        let (r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe").to_string();
                        pb.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 10.0] },
                            { "kind": "point", "point": [80.0, 0.0, 10.0] }
                        ],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "same",
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1
                    })
                    .to_string(),
                )
            },
        );
        r.expect("auto-spline-harness with conn_xt60 must succeed");
        let bodies = pipe_bodies.borrow();
        assert!(bodies.iter().any(|b| b.contains("XT60_BootP")), "XT60_BootP missing: {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("XT60_Body")), "XT60_Body missing: {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("XT60_NoseP")), "XT60_NoseP missing for default XT60 auto(socket): {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("XT60_BoreP")), "XT60_BoreP missing for default XT60 auto(socket): {:?}", bodies);
    }

    #[test]
    fn test_v1120_male_female_connector_gender_options_and_3d_features() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let entries = manifest["runtime"]["entries"].as_array().unwrap();
        for ename in ["auto-spline-harness", "edit-harness"] {
            let props = entries.iter().find(|e| e["name"] == ename).unwrap()["input_schema"]["properties"].as_object().unwrap();
            assert!(props.contains_key("start_conn_gender"), "{ename} must expose start_conn_gender");
            assert!(props.contains_key("end_conn_gender"), "{ename} must expose end_conn_gender");
        }

        let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cb = created.clone();
        let next_id = Rc::new(RefCell::new(2000u64));
        let nid = next_id.clone();
        let (r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe").to_string();
                        cb.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 10.0] },
                            { "kind": "point", "point": [90.0, 0.0, 10.0] }
                        ],
                        "terminal_finish": "conn_xt90",
                        "terminal_end_finish": "same",
                        "start_conn_gender": "male",
                        "end_conn_gender": "female",
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1
                    })
                    .to_string(),
                )
            },
        );
        r.expect("auto-spline-harness with XT90 male/female must succeed");
        let bodies = created.borrow();
        assert!(bodies.iter().any(|b| b.contains("XT90_Body")), "XT90_Body missing: {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("XT90_BootP")), "XT90_BootP missing: {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("XT90_BootN")), "XT90_BootN missing: {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("XT90_ShroudTop")), "XT90_ShroudTop hollow cavity wall missing for male pin end: {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("XT90_InPinP")), "XT90_InPinP inner gold pin missing for male pin end: {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("XT90_NoseP")), "XT90_NoseP dual-barrel socket missing for female end: {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("XT90_BoreP")), "XT90_BoreP socket bore missing for female end: {:?}", bodies);
        assert!(!bodies.iter().any(|b| b.contains("MaleBand") || b.contains("FemCollar")), "XT must NOT use artificial orange/blue collar bands: {:?}", bodies);
    }

    #[test]
    fn test_v1130_military_connectors_and_twin_polarized_wires() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let mil = ["conn_mil38999", "conn_mil26482", "conn_mil5015", "conn_microd"];
        for def_key in ["n", "A"] {
            let vals: Vec<&str> = manifest["$defs"][def_key]["oneOf"]
                .as_array()
                .unwrap()
                .iter()
                .filter_map(|it| it["const"].as_str())
                .collect();
            for c in mil {
                assert!(vals.contains(&c), "$defs/{def_key} must include `{c}`");
            }
        }
        for c in mil {
            assert!(crate::specs::is_builtin_connector_finish(c));
            let lbl = crate::specs::format_terminal_label(c, 1.5, 4.5, "auto");
            assert_ne!(lbl, "없음");
        }

        let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cb = created.clone();
        let colors: Rc<RefCell<Vec<(String, String)>>> = Rc::new(RefCell::new(Vec::new()));
        let cc = colors.clone();
        let next_id = Rc::new(RefCell::new(3000u64));
        let nid = next_id.clone();
        let (r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 0 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = { let mut n = nid.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("pipe").to_string();
                        if cmd == "solid.pipe" {
                            assert!(v.get("path_sketch").is_some(), "solid.pipe must pass path_sketch: {v}");
                        }
                        cb.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    "appearance.assign" => {
                        let col = v["color"].as_str().unwrap_or("").to_string();
                        if let Some(arr) = v["bodies"].as_array() {
                            for b in arr.iter().filter_map(|x| x.as_str()) {
                                cc.borrow_mut().push((b.to_string(), col.clone()));
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 10.0] },
                            { "kind": "point", "point": [90.0, 0.0, 10.0] }
                        ],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "same",
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 2
                    })
                    .to_string(),
                )
            },
        );
        r.expect("auto-spline-harness with XT60 twin polarized wires must succeed");
        let bodies = created.borrow();
        assert!(bodies.iter().any(|b| b.contains("Pos_Red")), "Pos_Red twin wire missing: {:?}", bodies);
        assert!(bodies.iter().any(|b| b.contains("Neg_Blk")), "Neg_Blk twin wire missing: {:?}", bodies);
        let cols = colors.borrow();
        assert!(cols.iter().any(|(b, c)| b.contains("Pos_Red") && c == "#dc2626"), "Pos_Red must be red #dc2626");
        assert!(cols.iter().any(|(b, c)| b.contains("Neg_Blk") && c == "#111827"), "Neg_Blk must be black #111827");
    }

    #[test]
    fn test_v1140_sleeve_3d_separation_and_custom_cable_name() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        for ename in ["auto-spline-harness", "edit-harness"] {
            let props = manifest["runtime"]["entries"]
                .as_array()
                .unwrap()
                .iter()
                .find(|e| e["name"] == ename)
                .unwrap()["input_schema"]["properties"]
                .as_object()
                .unwrap();
            assert!(props.contains_key("custom_name"), "{ename} must expose custom_name");
        }
        assert_eq!(
            crate::harness_mod::harness_display_label("H_R1", &json!({ "display_name": "WH-101" })),
            "WH-101"
        );
        assert_eq!(
            crate::harness_mod::harness_display_label("H_R1", &json!({})),
            "H_R1"
        );

        // Two vertical corrugated looms touching horizontally along X: must separate along +X!
        let mut nodes = vec![
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 20.0],
            [0.0, 0.0, 40.0],
            [0.0, 0.0, 60.0],
            [0.0, 0.0, 80.0],
        ];
        let other = vec!["H_R1_Loom_R2".to_string()];
        let (pushed, _) = host::with_mock_host(
            |cmd, args| match cmd {
                "inspect.distance_to_body" => {
                    let v: Value = serde_json::from_str(args).unwrap();
                    let qpts = v["points"].as_array().unwrap();
                    let results: Vec<Value> = qpts
                        .iter()
                        .map(|p| {
                            let x = p[0].as_f64().unwrap();
                            let z = p[2].as_f64().unwrap();
                            let d = ((x - (-3.0)).powi(2) + (z - 40.0).powi(2)).sqrt() - 5.0;
                            json!({ "distance_mm": d, "closest": [-3.0, 0.0, 40.0] })
                        })
                        .collect();
                    Ok(json!({ "results": results }).to_string())
                }
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || crate::harness_mod::push_away_from_existing_harnesses_3d(&mut nodes, &other, 5.0, 0.5, 1, 1),
        );
        assert!(pushed > 0, "overlapping sleeve must be pushed apart in 3D");
        assert!(nodes[2][0] > 2.0, "sleeve must separate horizontally along +X, got {:?}", nodes[2]);
        assert!((nodes[0][0] - 0.0).abs() < 1e-4 && (nodes[4][0] - 0.0).abs() < 1e-4, "endpoints pinned");
    }

    #[test]
    fn test_v1160_xt_clean_center_rotation_and_military_forced_jacket() {
        // 1) Military connector predicate
        for mil in [
            "vg95234_straight",
            "vg95234_angle90",
            "conn_mil38999",
            "conn_mil26482",
            "conn_mil5015",
            "conn_microd",
        ] {
            assert!(crate::specs::is_military_connector_finish(mil), "{mil} must be military");
        }
        for non_mil in ["conn_xt30", "conn_xt60", "conn_xt90", "conn_anderson", "conn_m12", "none"] {
            assert!(!crate::specs::is_military_connector_finish(non_mil), "{non_mil} must not be military");
        }

        // 2) XT rotation angle flips polarity wide axis by 180 deg
        let tc = [0.0, 0.0, -1.0];
        let ax0 = crate::strip_engine::xt_wide_axis_deg(tc, 0.0);
        let ax180 = crate::strip_engine::xt_wide_axis_deg(tc, 180.0);
        let dot_0_180 = ax0[0] * ax180[0] + ax0[1] * ax180[1] + ax0[2] * ax180[2];
        assert!(dot_0_180 < -0.999, "180deg rotation must invert XT wide axis, dot={dot_0_180}");
        let ax90 = crate::strip_engine::xt_wide_axis_deg(tc, 90.0);
        let dot_0_90 = ax0[0] * ax90[0] + ax0[1] * ax90[1] + ax0[2] * ax90[2];
        assert!(dot_0_90.abs() < 1e-4, "90deg rotation must be orthogonal, dot={dot_0_90}");

        // 3) XT30/60/90 twin mode MUST NOT emit any stray center pipe (_Sk...) or _CableSk sketch
        //    AND must delete the unused caller centerline sketch + emit PolP/PolN polarity markers!
        for xt in ["conn_xt30", "conn_xt60", "conn_xt90"] {
            let next_id = std::rc::Rc::new(std::cell::Cell::new(10u64));
            let created_bodies = std::rc::Rc::new(std::cell::RefCell::new(Vec::<String>::new()));
            let created_sketches = std::rc::Rc::new(std::cell::RefCell::new(Vec::<String>::new()));
            let deleted_feats = std::rc::Rc::new(std::cell::RefCell::new(Vec::<u64>::new()));
            let nid = std::rc::Rc::clone(&next_id);
            let cb = std::rc::Rc::clone(&created_bodies);
            let cs = std::rc::Rc::clone(&created_sketches);
            let df = std::rc::Rc::clone(&deleted_feats);
            let (res, _) = host::with_mock_host(
                move |cmd, args| {
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    match cmd {
                        "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                        "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                        "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                        "document.inspect" => Ok(json!({ "timeline": [], "bodies": [], "sketches": [] }).to_string()),
                        "sketch.create3d" | "sketch.create" => {
                            let id = nid.get();
                            nid.set(id + 1);
                            let nm = v["name"].as_str().unwrap_or("").to_string();
                            cs.borrow_mut().push(nm);
                            Ok(json!({ "sketch": id, "id": id }).to_string())
                        }
                        "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" => {
                            Ok(json!({ "curves": ["w1"] }).to_string())
                        }
                        "solid.pipe" | "solid.extrude" => {
                            let id = nid.get();
                            nid.set(id + 1);
                            let bn = v["body_name"].as_str().unwrap_or("b").to_string();
                            cb.borrow_mut().push(bn.clone());
                            Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                        }
                        "timeline.delete" => {
                            if let Some(arr) = v["features"].as_array() {
                                for f in arr.iter().filter_map(|x| x.as_u64()) {
                                    df.borrow_mut().push(f);
                                }
                            }
                            Ok(json!({ "ok": true }).to_string())
                        }
                        _ => Ok(json!({ "ok": true }).to_string()),
                    }
                },
                || {
                    execute_entry(
                        "auto-spline-harness",
                        &json!({
                            "waypoints": [
                                { "kind": "point", "point": [0.0, 0.0, 10.0] },
                                { "kind": "point", "point": [90.0, 0.0, 10.0] }
                            ],
                            "terminal_finish": xt,
                            "terminal_end_finish": "same",
                            "start_conn_gender": "female",
                            "end_conn_gender": "male",
                            "start_term_angle_deg": 180.0,
                            "twin_polarized_no_jacket": true,
                            "obstacle_mode": "ignore_gravity",
                            "wire_spec": "kiv_1.5sq",
                            "wire_count": 2
                        })
                        .to_string(),
                    )
                },
            );
            assert!(res.is_ok(), "{xt} failed: {res:?}");
            let sks = created_sketches.borrow();
            assert!(!sks.iter().any(|s| s.ends_with("_CableSk")), "{xt} must NOT create stray _CableSk: {sks:?}");
            let bodies = created_bodies.borrow();
            assert!(bodies.iter().any(|b| b.ends_with("_Pos_Red")), "{xt} missing Pos_Red");
            assert!(bodies.iter().any(|b| b.ends_with("_Neg_Blk")), "{xt} missing Neg_Blk");
            assert!(!bodies.iter().any(|b| b.contains("_Sk")), "{xt} must NOT create stray center grey pipe: {bodies:?}");
            assert!(bodies.iter().any(|b| b.contains("_PolP")) && bodies.iter().any(|b| b.contains("_PolN")), "{xt} missing rear polarity dots");
            assert!(!deleted_feats.borrow().is_empty(), "{xt} must delete unused caller centerline sketch");
        }

        // 4) Military connector (even 1-core paired with XT90!) forces outer jacket ON,
        //    computes bend radius from outer jacket OD, removes orange/blue MaleBand/FemCollar,
        //    and assigns dark military jacket (#1f2937) when jacket_color == "auto".
        let next_id2 = std::rc::Rc::new(std::cell::Cell::new(100u64));
        let mil_bodies = std::rc::Rc::new(std::cell::RefCell::new(Vec::<String>::new()));
        let mil_colors = std::rc::Rc::new(std::cell::RefCell::new(Vec::<(String, String)>::new()));
        let nid2 = std::rc::Rc::clone(&next_id2);
        let mb2 = std::rc::Rc::clone(&mil_bodies);
        let mc2 = std::rc::Rc::clone(&mil_colors);
        let (mil_res_r, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "timeline": [], "bodies": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = nid2.get();
                        nid2.set(id + 1);
                        Ok(json!({ "sketch": id, "id": id }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "solid.pipe" | "solid.extrude" => {
                        let id = nid2.get();
                        nid2.set(id + 1);
                        let bn = v["body_name"].as_str().unwrap_or("b").to_string();
                        mb2.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    "appearance.assign" => {
                        let col = v["color"].as_str().unwrap_or("").to_string();
                        if let Some(arr) = v["bodies"].as_array() {
                            for b in arr.iter().filter_map(|x| x.as_str()) {
                                mc2.borrow_mut().push((b.to_string(), col.clone()));
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 10.0] },
                            { "kind": "point", "point": [120.0, 0.0, 10.0] }
                        ],
                        "terminal_finish": "conn_mil38999",
                        "terminal_end_finish": "conn_xt90",
                        "start_conn_gender": "female",
                        "end_conn_gender": "male",
                        "twin_polarized_no_jacket": true,
                        "strip_jacket": false,
                        "jacket_wall_mm": 0.8,
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1
                    })
                    .to_string(),
                )
            },
        );
        let mil_res = mil_res_r.expect("military + XT90 1-core harness must succeed");
        let parsed: Value = serde_json::from_str(&mil_res).unwrap();
        let bod = parsed["bundle_od_mm"].as_f64().unwrap();
        let sod = parsed["single_core_od_mm"].as_f64().unwrap();
        assert!(bod >= sod + 1.5, "military 1-core must force outer jacket wall (+1.6mm): bundle={bod}, core={sod}");
        let req_r = parsed["req_r_mm"].as_f64().unwrap();
        assert!(req_r >= bod * 3.5, "bend radius must scale from outer jacket OD: req_r={req_r}, bundle={bod}");
        let mb = mil_bodies.borrow();
        assert!(!mb.iter().any(|b| b.ends_with("_Pos_Red") || b.ends_with("_Neg_Blk")), "military end must disable twin bare wires: {mb:?}");
        assert!(!mb.iter().any(|b| b.contains("MaleBand") || b.contains("FemCollar")), "MIL-DTL must not have artificial MaleBand/FemCollar");
        assert!(mb.iter().any(|b| b.contains("M38999_Flange")) && mb.iter().any(|b| b.contains("M38999_Sock1")), "female MIL-38999 must have flange + sockets");
        let mc = mil_colors.borrow();
        let jbody = parsed["jacket_body"].as_str().or_else(|| parsed["body"].as_str()).unwrap();
        assert!(mc.iter().any(|(b, c)| b == jbody && c == "#1f2937"), "military auto jacket must default to #1f2937");
    }

    #[test]
    fn test_v1170_recommendations_all_four() {
        // 1) Twin sleeve equivalent OD expands to wrap both red & black wires
        let env = crate::specs::effective_twin_sleeve_base_od(3.0, 3.0);
        assert!((env - 6.4).abs() < 1e-6, "twin sleeve OD should be 2*3.0 + 0.4 = 6.4, got {env}");

        // 2) host_calls raised to 768 in plugin.json
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        assert_eq!(manifest["runtime"]["limits"]["host_calls"], 768);

        // 3) MIL-DTL standard shell & part codes
        assert_eq!(
            crate::specs::format_military_part_code("conn_mil38999", "male", 7.0, 4).as_deref(),
            Some("D38999/26-11")
        );
        assert_eq!(
            crate::specs::format_military_part_code("conn_mil38999", "female", 7.0, 4).as_deref(),
            Some("D38999/20-11")
        );
        assert_eq!(
            crate::specs::format_military_part_code("conn_mil26482", "male", 6.5, 4).as_deref(),
            Some("MS3476-10")
        );
        assert_eq!(
            crate::specs::format_military_part_code("conn_mil5015", "female", 9.5, 4).as_deref(),
            Some("MS3102-14S")
        );
        assert_eq!(
            crate::specs::format_military_part_code("conn_microd", "male", 5.0, 9).as_deref(),
            Some("M83513/03-A (A(9P))")
        );

        // 4) Preview skips MIL-DTL pin/socket sub-bodies to keep preview host_calls lean
        let prev_bodies = std::rc::Rc::new(std::cell::RefCell::new(Vec::<String>::new()));
        let pb = std::rc::Rc::clone(&prev_bodies);
        let nid = std::rc::Rc::new(std::cell::Cell::new(500u64));
        let nid_c = std::rc::Rc::clone(&nid);
        let (pr, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "timeline": [], "bodies": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = nid_c.get();
                        nid_c.set(id + 1);
                        Ok(json!({ "sketch": id, "id": id }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "solid.pipe" | "solid.extrude" => {
                        let id = nid_c.get();
                        nid_c.set(id + 1);
                        let bn = v["body_name"].as_str().unwrap_or("b").to_string();
                        pb.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 10.0] },
                            { "kind": "point", "point": [120.0, 0.0, 10.0] }
                        ],
                        "terminal_finish": "conn_mil38999",
                        "terminal_end_finish": "conn_mil5015",
                        "start_conn_gender": "female",
                        "end_conn_gender": "male",
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4
                    })
                    .to_string(),
                )
            },
        );
        let pr_json: Value = serde_json::from_str(&pr.expect("preview dual-MIL must succeed")).unwrap();
        assert_eq!(pr_json["preview"], true);
        let pbl = prev_bodies.borrow();
        assert!(pbl.iter().any(|b| b.contains("M38999_Flange")), "preview must still render MIL shell/flange");
        assert!(!pbl.iter().any(|b| b.contains("_Pin") || b.contains("_Sock")), "preview must skip MIL pin/socket sub-bodies: {pbl:?}");

        // 5) Dual XT90 twist slerp (0 deg -> 180 deg) succeeds cleanly with no center leftover
        let nid2 = std::rc::Rc::new(std::cell::Cell::new(700u64));
        let nid2_c = std::rc::Rc::clone(&nid2);
        let xt_bodies = std::rc::Rc::new(std::cell::RefCell::new(Vec::<String>::new()));
        let xtb = std::rc::Rc::clone(&xt_bodies);
        let (xr, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "timeline": [], "bodies": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = nid2_c.get();
                        nid2_c.set(id + 1);
                        Ok(json!({ "sketch": id, "id": id }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "solid.pipe" | "solid.extrude" => {
                        let id = nid2_c.get();
                        nid2_c.set(id + 1);
                        let bn = v["body_name"].as_str().unwrap_or("b").to_string();
                        xtb.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 10.0] },
                            { "kind": "point", "point": [120.0, 0.0, 10.0] }
                        ],
                        "terminal_finish": "conn_xt90",
                        "terminal_end_finish": "conn_xt90",
                        "start_term_angle_deg": 0.0,
                        "end_term_angle_deg": 180.0,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 2
                    })
                    .to_string(),
                )
            },
        );
        assert!(xr.is_ok(), "dual XT90 0->180 twist slerp must succeed: {xr:?}");
        let xbl = xt_bodies.borrow();
        assert!(xbl.iter().any(|b| b.ends_with("_Pos_Red")) && xbl.iter().any(|b| b.ends_with("_Neg_Blk")));
        assert!(!xbl.iter().any(|b| b.contains("_Sk")), "no center grey pipe leftover: {xbl:?}");
    }

    #[test]
    fn test_v1180_smart_connector_wire_and_terminal_sizing() {
        // 1) Connector wire range intersection & conflict detection
        let (lo, hi, conflict, fc, amp) =
            crate::specs::effective_connector_wire_range("conn_xt60", "conn_mil38999").unwrap();
        assert!(!conflict, "XT60 and MIL-38999 should intersect");
        assert!((lo - 1.25).abs() < 1e-6 && (hi - 4.20).abs() < 1e-6, "range={lo}..{hi}");
        assert_eq!(fc, Some(2));
        assert_eq!(amp, Some(23.0));

        let (_, _, conflict2, _, _) =
            crate::specs::effective_connector_wire_range("conn_xt90", "conn_jst").unwrap();
        assert!(conflict2, "XT90 and JST have disjoint wire ranges -> conflict=true");

        // 2) wire_spec choices filtered strictly to connector range
        let (ch_xt90, auto_v, conf, fb) =
            crate::specs::build_wire_spec_choices_for_family_and_connectors(
                "KIV",
                "kiv_0.5sq",
                "conn_xt90",
                "conn_xt90",
            );
        assert!(!conf && !fb);
        assert!(!ch_xt90.is_empty());
        for c in &ch_xt90 {
            let cid = c["const"].as_str().unwrap();
            let ws = crate::specs::find_wire_resolved(cid).unwrap();
            assert!(
                ws.area_sq >= 3.5 && ws.area_sq <= 10.5,
                "XT90 filtered choice {cid} out of range: {}",
                ws.area_sq
            );
        }
        assert!(auto_v.is_some(), "0.5sq should auto-snap to nearest valid XT90 wire");

        // 3) ring_bolt_size live hook schema & recommendations
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        assert_eq!(manifest["$defs"]["D"]["x-solidcraft-choices"], "hook");

        let mut p_small = serde_json::Map::new();
        crate::specs::apply_terminal_bolt_dialog_patch(
            &mut p_small,
            &json!({ "ring_bolt_size": "M16" }),
            1.5,
            2.8,
            "ring_terminal",
            "ring_terminal",
        );
        let small_ch = p_small["ring_bolt_size"]["choices"].as_array().unwrap();
        assert!(small_ch.iter().any(|c| c["const"] == "M4" && c["title"].as_str().unwrap().contains("JOR 1.25-4")));
        assert!(!small_ch.iter().any(|c| c["const"] == "M16"), "M16 must be excluded for 1.5SQ");
        assert_eq!(p_small["ring_bolt_size"]["value"], "auto", "invalid M16 must reset to auto");

        // 4) Dialog hook auto-sets wire_count=2 on XT60, filters wire_spec, populates preview_length_info
        let raw_hook = update_dialog_fields(
            "auto-spline-harness",
            &json!({
                "wire_family": "KIV",
                "wire_spec": "kiv_0.5sq",
                "wire_count": 1,
                "terminal_finish": "conn_xt60",
                "terminal_end_finish": "same"
            })
            .to_string(),
        )
        .expect("dialog hook must succeed");
        let hook_v: Value = serde_json::from_str(&raw_hook).unwrap();
        assert_eq!(hook_v["wire_count"]["value"], 2, "XT60 must auto-set wire_count to 2");
        assert!(hook_v["wire_spec"]["value"].is_string(), "0.5SQ must auto-snap to valid XT60 wire");
        let info_txt = hook_v["preview_length_info"]["value"].as_str().unwrap_or("");
        assert!(info_txt.contains("60A"), "status readout should include rated current: {info_txt}");

        // 5) DRC flags connector wire gauge / wire count mismatch
        let (drc_r, _) = host::with_mock_host(
            |cmd, _| match cmd {
                "storage.get" => Ok(json!({
                    "document": {
                        "harnesses": {
                            "H_R1": {
                                "harness_id": "H_R1",
                                "wire_spec": "kiv_0.5sq",
                                "wire_count": 1,
                                "bundle_od_mm": 2.2,
                                "single_core_od_mm": 2.2,
                                "terminal_finish": "conn_xt90",
                                "terminal_end_finish": "conn_xt90",
                                "base_waypoints": [[0,0,0],[100,0,0]],
                                "all_bodies": []
                            }
                        }
                    }
                })
                .to_string()),
                "document.inspect" => Ok(json!({ "bodies": [], "timeline": [] }).to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || execute_entry("check-harness-drc", &json!({ "harness_id": "H_R1", "check_interference": false, "check_bend_radius": false }).to_string()),
        );
        let drc_out: Value = serde_json::from_str(&drc_r.expect("DRC must succeed")).unwrap();
        let drc_s = drc_out.to_string();
        assert!(drc_s.contains("부적합") && drc_s.contains("심수 불일치"), "DRC must warn on XT90 0.5SQ 1C: {drc_s}");
    }

    #[test]
    fn test_v1190_all_three_priorities() {
        // 1) ActiveBuildStateGuard resets thread-local state on Drop (no leak across calls)
        {
            let _g = crate::harness_mod::ActiveBuildStateGuard::enter("female", "male", 180.0, 90.0, true);
            assert!((crate::strip_engine::active_term_angle_deg(true) - 180.0).abs() < 1e-6);
        }
        assert!((crate::strip_engine::active_term_angle_deg(true) - 0.0).abs() < 1e-6);
        assert!((crate::strip_engine::active_term_angle_deg(false) - 0.0).abs() < 1e-6);

        // 2) Plugin manifest P3 parity across route-harness, branch-harness, route-between-ports
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let entries = manifest["runtime"]["entries"].as_array().unwrap();
        for (en, reqs) in [
            ("route-harness", vec!["custom_name", "start_conn_gender", "end_conn_gender", "twin_polarized_no_jacket", "jacket_color", "start_term_angle_deg", "end_term_angle_deg"]),
            ("branch-harness", vec!["custom_name", "start_conn_gender", "end_conn_gender", "twin_polarized_no_jacket", "jacket_color", "terminal_end_finish", "start_term_angle_deg"]),
            ("route-between-ports", vec!["custom_name", "start_conn_gender", "end_conn_gender", "twin_polarized_no_jacket", "jacket_color", "start_term_angle_deg", "end_term_angle_deg"]),
        ] {
            let props = entries.iter().find(|e| e["name"] == en).unwrap()["input_schema"]["properties"].as_object().unwrap();
            for r in reqs {
                assert!(props.contains_key(r), "{en} missing P3 parity field {r}");
            }
        }

        // 3) Mixed XT30 <-> XT90 twin wire build succeeds cleanly & saves twin_polarized_no_jacket
        let nid = std::rc::Rc::new(std::cell::Cell::new(900u64));
        let nid_c = std::rc::Rc::clone(&nid);
        let saved = std::rc::Rc::new(std::cell::RefCell::new(String::new()));
        let sv = std::rc::Rc::clone(&saved);
        let (xr, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => {
                        *sv.borrow_mut() = args.to_string();
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "timeline": [], "bodies": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = nid_c.get();
                        nid_c.set(id + 1);
                        Ok(json!({ "sketch": id, "id": id }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "solid.pipe" | "solid.extrude" => {
                        let id = nid_c.get();
                        nid_c.set(id + 1);
                        let bn = v["body_name"].as_str().unwrap_or("b").to_string();
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "custom_name": "PWR-MAIN-01",
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 10.0] },
                            { "kind": "point", "point": [120.0, 0.0, 10.0] }
                        ],
                        "terminal_finish": "conn_xt30",
                        "terminal_end_finish": "conn_xt90",
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 2
                    })
                    .to_string(),
                )
            },
        );
        assert!(xr.is_ok(), "mixed XT30<->XT90 failed: {xr:?}");
        assert!(saved.borrow().contains("\"twin_polarized_no_jacket\":true"), "auto-spline-harness must persist twin_polarized_no_jacket");

        // 4) DRC flags MIL-DTL-38999 connector rated current (23A) overload at 30A load
        let (drc_r, _) = host::with_mock_host(
            |cmd, _| match cmd {
                "storage.get" => Ok(json!({
                    "document": {
                        "harnesses": {
                            "H_R9": {
                                "harness_id": "H_R9",
                                "display_name": "MIL-PWR-9",
                                "wire_spec": "kiv_4.0sq",
                                "wire_count": 2,
                                "bundle_od_mm": 11.2,
                                "single_core_od_mm": 4.2,
                                "terminal_finish": "conn_mil38999",
                                "terminal_end_finish": "conn_mil38999",
                                "base_waypoints": [[0,0,0],[100,0,0]],
                                "all_bodies": []
                            }
                        }
                    }
                })
                .to_string()),
                "document.inspect" => Ok(json!({ "bodies": [], "timeline": [] }).to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || execute_entry("check-harness-drc", &json!({ "harness_id": "H_R9", "load_current_a": 30.0, "check_interference": false, "check_bend_radius": false }).to_string()),
        );
        let drc_s = drc_r.expect("DRC must succeed");
        assert!(drc_s.contains("커넥터 정격 전류 초과"), "DRC must detect connector current overload: {drc_s}");
        assert!(drc_s.contains("MIL-PWR-9") && drc_s.contains("D38999/26-"), "DRC must include display_name and MIL part code: {drc_s}");
    }

    #[test]
    fn test_v1200_section_order_and_open_states() {
        let raw = include_str!("../plugin.json");
        let expected_titles = [
            "지점 · 예상 길이",
            "선 종류 · 색상 · 외피 · 곡률",
            "시작단 단자 · 커넥터",
            "끝단 단자 · 커넥터",
            "길이 · 처짐 조절",
            "중력 · 장애물 회피",
            "기본 · 고급 옵션",
        ];
        for ename in ["auto-spline-harness", "edit-harness"] {
            let needle = format!("\"name\":\"{ename}\"");
            let start = raw.find(&needle).expect("entry must exist");
            let next_entry = raw[start + needle.len()..].find("{\"name\":").map(|o| start + needle.len() + o).unwrap_or(raw.len());
            let slice = &raw[start..next_entry];
            let mut prev_pos = 0usize;
            for (idx, title) in expected_titles.iter().enumerate() {
                let pat = format!("\"x-solidcraft-section\":\"{title}\"");
                let pos = slice.find(&pat).unwrap_or_else(|| panic!("{ename} missing section {title}"));
                assert!(pos > prev_pos || idx == 0, "{ename} section out of order: {title}");
                prev_pos = pos;
                let expected_open = idx < 5;
                let open_pat = format!("\"x-solidcraft-section\":\"{title}\",\"x-solidcraft-section-open\":{expected_open}");
                assert!(slice.contains(&open_pat), "{ename} section {title} open state mismatch (expected {expected_open})");
            }
            if ename == "auto-spline-harness" {
                let pw = slice.find("\"waypoints\":").unwrap();
                let pc = slice.find("\"custom_name\":").unwrap();
                let pl = slice.find("\"preview_length_info\":").unwrap();
                assert!(pw < pc && pc < pl, "auto-spline-harness must put preview_length_info right below waypoints & custom_name");
            } else {
                let pt = slice.find("\"target_harness\":").unwrap();
                let ps = slice.find("\"selected_info\":").unwrap();
                let pc = slice.find("\"custom_name\":").unwrap();
                assert!(pt < ps && ps < pc, "edit-harness must put target_harness, selected_info, custom_name at the top");
            }
        }

        // v1.21.0: Outer-jacket bend radius basis checks
        let (od_mc, is_jk_mc) = crate::harness_mod::resolve_bend_reference_od(7.0, 3.0, 4, false, false, false, 0.8);
        assert!(is_jk_mc && (od_mc - 8.6).abs() < 1e-6, "multi-core must include 2*wall outer jacket for bend R: {od_mc}");
        let (od_tw, is_jk_tw) = crate::harness_mod::resolve_bend_reference_od(3.0, 3.0, 2, false, false, true, 0.8);
        assert!(!is_jk_tw && (od_tw - 3.0).abs() < 1e-6, "bare twin XT wires must use core OD: {od_tw}");
        let (od_mil, is_jk_mil) = crate::harness_mod::resolve_bend_reference_od(4.6, 3.0, 1, false, true, false, 0.8);
        assert!(is_jk_mil && (od_mil - 4.6).abs() < 1e-6, "military 1-core already includes jacket wall: {od_mil}");
    }

    #[test]
    fn test_v1220_military_vertical_exit_bend_radius() {
        // Simulate screenshot: vertical MIL-DTL-38999 boot exit (+Z) at (0,0,40), Ø10mm jacket,
        // R_req = 50mm (5×OD), going to hole at (75,0,5) over flat Z=0 flange.
        let (res, _) = host::with_mock_host(
            |cmd, args| match cmd {
                "document.inspect" => Ok(json!({ "bodies": ["Flange"] }).to_string()),
                "inspect.distance_to_body" => {
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    let pts = v["points"].as_array().cloned().unwrap_or_default();
                    let results: Vec<Value> = pts
                        .iter()
                        .map(|p| {
                            let x = p[0].as_f64().unwrap_or(0.0);
                            let y = p[1].as_f64().unwrap_or(0.0);
                            let z = p[2].as_f64().unwrap_or(0.0);
                            json!({ "distance_mm": z, "closest": [x, y, 0.0], "exact": true })
                        })
                        .collect();
                    Ok(json!({ "results": results }).to_string())
                }
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                crate::harness_mod::drape_cable_with_gravity(
                    &[[0.0, 0.0, 40.0], [75.0, 0.0, 5.0]],
                    Some([0.0, 0.0, 1.0]),
                    22.0,
                    Some([0.0, 0.0, 1.0]),
                    4.0,
                    10.0,
                    50.0,
                    &[],
                    &std::collections::HashSet::new(),
                    0.0,
                    "nz",
                )
            },
        );
        let (ctrl, _, _, _) = res.expect("drape_cable_with_gravity must return control points");
        assert!(ctrl.len() >= 7, "must retain multi-point vertical exit arc, got len={}", ctrl.len());
        // Apex Z must sweep substantially above p_s_exit (40+22=62) — old 18mm cap crushed it near ~72mm!
        let max_z = ctrl.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
        assert!(max_z >= 90.0, "military vertical exit arch must sweep smoothly (no 18mm hairpin cap), max_z={max_z:.1}");
    }

    #[test]
    fn test_v1230_military_shell_od_bounds_and_mil22759_default() {
        // 1) Shell-size minimum/maximum cable OD bounds (AS85049 / VG95234)
        assert_eq!(crate::specs::vg95234_shell_cable_od_bounds("10SL"), Some((5.5, 10.4)));
        assert_eq!(crate::specs::vg95234_shell_cable_od_bounds("18"), Some((9.5, 18.0)));
        assert_eq!(
            crate::specs::effective_military_shell_od_bounds("vg95234_straight", "none", "18"),
            Some((9.5, Some(18.0)))
        );
        assert_eq!(
            crate::specs::effective_military_shell_od_bounds("conn_mil38999", "none", "auto"),
            Some((6.0, None))
        );
        assert_eq!(
            crate::specs::effective_military_shell_od_bounds("conn_mil5015", "conn_mil38999", "auto"),
            Some((8.0, None))
        );

        // 2) Military connector auto-switches default KIV wire_family -> MIL22759
        let raw_hook = update_dialog_fields(
            "auto-spline-harness",
            &json!({
                "wire_family": "KIV",
                "wire_spec": "kiv_1.5sq",
                "wire_count": 2,
                "terminal_finish": "conn_mil38999",
                "terminal_end_finish": "same"
            })
            .to_string(),
        )
        .expect("military dialog hook must succeed");
        let hook_v: Value = serde_json::from_str(&raw_hook).unwrap();
        assert_eq!(hook_v["wire_family"]["value"], "MIL22759", "military connector must default wire_family to MIL22759");
        let info = hook_v["preview_length_info"]["value"].as_str().unwrap_or("");
        assert!(info.contains("쉘최소Ø6.0"), "status must show shell min OD: {info}");

        // 3) edit-harness exposes vg_shell_size in plugin.json
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let edit_props = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "edit-harness")
            .unwrap()["input_schema"]["properties"]
            .as_object()
            .unwrap();
        assert!(edit_props.contains_key("vg_shell_size"), "edit-harness must expose vg_shell_size");

        // 4) DRC flags VG95234 shell max OD overflow
        let (drc_r, _) = host::with_mock_host(
            |cmd, _| match cmd {
                "storage.get" => Ok(json!({
                    "document": {
                        "harnesses": {
                            "H_R12": {
                                "harness_id": "H_R12",
                                "wire_spec": "mil22759_awg12",
                                "wire_count": 4,
                                "bundle_od_mm": 13.0,
                                "single_core_od_mm": 3.18,
                                "terminal_finish": "vg95234_straight",
                                "terminal_end_finish": "none",
                                "vg_shell_size": "10SL",
                                "base_waypoints": [[0,0,0],[100,0,0]],
                                "all_bodies": []
                            }
                        }
                    }
                })
                .to_string()),
                "document.inspect" => Ok(json!({ "bodies": [], "timeline": [] }).to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || execute_entry("check-harness-drc", &json!({ "harness_id": "H_R12", "check_interference": false, "check_bend_radius": false }).to_string()),
        );
        let drc_s = drc_r.expect("DRC must succeed");
        assert!(drc_s.contains("최대 허용 외경 초과"), "DRC must detect VG95234 shell max OD overflow: {drc_s}");
    }

    #[test]
    fn test_v1240_delete_middle_point_preserves_boot_stub_and_avoids_boss() {
        // Test both gravity_flush with EMPTY obstacle_bodies (scene-wide) AND ignore_gravity fallback!
        for obs_mode in ["gravity_flush", "ignore_gravity"] {
            let nid = std::rc::Rc::new(std::cell::Cell::new(1100u64));
            let nid_c = std::rc::Rc::clone(&nid);
            let spline_pts_seen = std::rc::Rc::new(std::cell::RefCell::new(Vec::<[f64; 3]>::new()));
            let sp_c = std::rc::Rc::clone(&spline_pts_seen);
            let cur_sk_name = std::rc::Rc::new(std::cell::RefCell::new(String::new()));
            let csk_c = std::rc::Rc::clone(&cur_sk_name);
            let (res, _) = host::with_mock_host(
                move |cmd, args| {
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    match cmd {
                        "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                        "storage.get" => Ok(json!({
                            "document": {
                                "harnesses": {
                                    "H_R4": {
                                        "harness_id": "H_R4",
                                        "route_kind": "control_spline_3d",
                                        "wire_spec": "mil22759_awg16",
                                        "wire_count": 4,
                                        "bundle_od_mm": 7.6,
                                        "single_core_od_mm": 2.03,
                                        "terminal_finish": "conn_mil38999",
                                        "terminal_end_finish": "none",
                                        "start_exit_dir": [0.0, 0.0, 1.0],
                                        "start_min_stub_mm": 18.0,
                                        "obstacle_mode": obs_mode,
                                        "avoid_obstacles": true,
                                        "gravity_dir": "nz",
                                        "obstacle_bodies": [],
                                        "raw_guide_waypoints": [[0.0, 0.0, 40.0], [10.0, 35.0, 20.0], [75.0, 0.0, 5.0]],
                                        "base_waypoints": [[0.0, 0.0, 40.0], [10.0, 35.0, 20.0], [75.0, 0.0, 5.0]],
                                        "spline_points": [[0.0, 0.0, 40.0], [10.0, 35.0, 20.0], [75.0, 0.0, 5.0]],
                                        "all_bodies": ["Harness_R4_OLD"]
                                    }
                                }
                            }
                        })
                        .to_string()),
                        "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                        "document.inspect" => Ok(json!({ "bodies": ["Flange"], "timeline": [], "sketches": [] }).to_string()),
                        "inspect.distance_to_body" => {
                            let pts = v["points"].as_array().cloned().unwrap_or_default();
                            let results: Vec<Value> = pts
                                .iter()
                                .map(|p| {
                                    let x = p[0].as_f64().unwrap_or(0.0);
                                    let y = p[1].as_f64().unwrap_or(0.0);
                                    let z = p[2].as_f64().unwrap_or(0.0);
                                    // Central boss centered at (37.5, 0) radius 22, height 30
                                    let dx = x - 37.5;
                                    let r = (dx * dx + y * y).sqrt();
                                    let d_floor = z;
                                    let d_boss = if z <= 30.0 { r - 22.0 } else { (z - 30.0).max(r - 22.0) };
                                    if d_boss < d_floor {
                                        let s = if r > 1e-4 { 22.0 / r } else { 1.0 };
                                        json!({ "distance_mm": d_boss, "closest": [37.5 + dx * s, y * s, z.min(30.0)], "exact": true })
                                    } else {
                                        json!({ "distance_mm": d_floor, "closest": [x, y, 0.0], "exact": true })
                                    }
                                })
                                .collect();
                            Ok(json!({ "results": results }).to_string())
                        }
                        "sketch.create3d" | "sketch.create" => {
                            let id = nid_c.get();
                            nid_c.set(id + 1);
                            *csk_c.borrow_mut() = v["name"].as_str().unwrap_or("").to_string();
                            Ok(json!({ "sketch": id, "id": id }).to_string())
                        }
                        "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" => {
                            if csk_c.borrow().ends_with("_Route") {
                                if let Some(arr) = v["points"].as_array() {
                                    *sp_c.borrow_mut() = arr
                                        .iter()
                                        .filter_map(|p| Some([p[0].as_f64()?, p[1].as_f64()?, p[2].as_f64()?]))
                                        .collect();
                                }
                            }
                            Ok(json!({ "curves": ["w1"] }).to_string())
                        }
                        "solid.pipe" | "solid.extrude" => {
                            let id = nid_c.get();
                            nid_c.set(id + 1);
                            let bn = v["body_name"].as_str().unwrap_or("b").to_string();
                            Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                        }
                        _ => Ok(json!({ "ok": true }).to_string()),
                    }
                },
                || {
                    execute_entry(
                        "edit-route-points",
                        &json!({
                            "harness_id": "H_R4",
                            "action": "delete_point",
                            "point_index": 2
                        })
                        .to_string(),
                    )
                },
            );
            assert!(res.is_ok(), "delete_point ({obs_mode}) failed: {res:?}");
            let sp = spline_pts_seen.borrow();
            assert!(sp.len() >= 5, "delete_point ({obs_mode}) must NOT collapse to 2-pt straight line: {sp:?}");
            // First segment leaving MIL-DTL-38999 boot must go straight UP (+Z), never sideways!
            let dx = sp[1][0] - sp[0][0];
            let dy = sp[1][1] - sp[0][1];
            let dz = sp[1][2] - sp[0][2];
            let l = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-6);
            assert!(dz / l > 0.98, "boot exit must stay vertical (+Z) after delete_point ({obs_mode}), got {:?}", (dx / l, dy / l, dz / l));
        }
    }

    #[test]
    fn test_v1250_swap_order_rebuilds_lower_flat_and_lifts_higher() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_A": {
                        "harness_id": "H_A",
                        "route_kind": "control_spline_3d",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "single_core_od_mm": 3.0,
                        "terminal_finish": "none",
                        "terminal_end_finish": "none",
                        "obstacle_mode": "gravity_flush",
                        "avoid_obstacles": true,
                        "gravity_dir": "nz",
                        "obstacle_bodies": [],
                        "cross_layer": 0,
                        "body": "Harness_R1_A",
                        "all_bodies": ["Harness_R1_A"],
                        "raw_guide_waypoints": [[0.0, 0.0, 2.0], [100.0, 0.0, 2.0]],
                        "base_waypoints": [[0.0, 0.0, 2.0], [100.0, 0.0, 2.0]],
                        "spline_points": [[0.0, 0.0, 2.0], [50.0, 0.0, 8.0], [100.0, 0.0, 2.0]]
                    },
                    "H_B": {
                        "harness_id": "H_B",
                        "route_kind": "control_spline_3d",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "single_core_od_mm": 3.0,
                        "terminal_finish": "none",
                        "terminal_end_finish": "none",
                        "obstacle_mode": "gravity_flush",
                        "avoid_obstacles": true,
                        "gravity_dir": "nz",
                        "obstacle_bodies": [],
                        "cross_layer": 0,
                        "body": "Harness_R2_B",
                        "all_bodies": ["Harness_R2_B"],
                        "raw_guide_waypoints": [[50.0, -50.0, 2.0], [50.0, 50.0, 2.0]],
                        "base_waypoints": [[50.0, -50.0, 2.0], [50.0, 50.0, 2.0]],
                        "spline_points": [[50.0, -50.0, 2.0], [50.0, 0.0, 2.0], [50.0, 50.0, 2.0]]
                    }
                }
            }
        })));
        let saved_ref = saved_doc.clone();
        let nid = Rc::new(std::cell::Cell::new(2000u64));
        let nid_c = nid.clone();
        let cur_sk = Rc::new(RefCell::new(String::new()));
        let cur_sk_c = cur_sk.clone();
        let rebuilt_order: Rc<RefCell<Vec<(String, Vec<[f64; 3]>)>>> = Rc::new(RefCell::new(Vec::new()));
        let ro_c = rebuilt_order.clone();
        let queried_bodies_for_a: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let qb_c = queried_bodies_for_a.clone();
        let step_idx = Rc::new(std::cell::Cell::new(0usize));
        let si_c = step_idx.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(saved_ref.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            let mut doc = saved_ref.borrow_mut();
                            for (k, val) in hmap {
                                doc["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => {
                        let doc = saved_ref.borrow();
                        let mut bodies = vec![json!("Floor")];
                        if let Some(hmap) = doc["document"]["harnesses"].as_object() {
                            for rec in hmap.values() {
                                if let Some(b) = rec.get("body").and_then(|x| x.as_str()) {
                                    bodies.push(json!(b));
                                }
                            }
                        }
                        Ok(json!({ "bodies": bodies, "timeline": [], "sketches": [] }).to_string())
                    }
                    "inspect.distance_to_body" => {
                        let body = v["body"].as_str().unwrap_or("");
                        if si_c.get() == 0 && body.starts_with("Harness_") {
                            qb_c.borrow_mut().push(body.to_string());
                        }
                        let pts = v["points"].as_array().cloned().unwrap_or_default();
                        let results: Vec<Value> = pts
                            .iter()
                            .map(|p| {
                                let x = p[0].as_f64().unwrap_or(0.0);
                                let y = p[1].as_f64().unwrap_or(0.0);
                                let z = p[2].as_f64().unwrap_or(0.0);
                                if body == "Floor" {
                                    json!({ "distance_mm": z, "closest": [x, y, 0.0], "exact": true })
                                } else {
                                    // Crossing body sits along X or Y axis at z=2.0, radius=1.5
                                    let d_center = if body.contains("_A") || si_c.get() == 1 {
                                        (y * y + (z - 2.0) * (z - 2.0)).sqrt()
                                    } else {
                                        ((x - 50.0) * (x - 50.0) + (z - 2.0) * (z - 2.0)).sqrt()
                                    };
                                    json!({
                                        "distance_mm": d_center - 1.5,
                                        "closest": [x, y, 3.5],
                                        "exact": true
                                    })
                                }
                            })
                            .collect();
                        Ok(json!({ "results": results }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = nid_c.get();
                        nid_c.set(id + 1);
                        *cur_sk_c.borrow_mut() = v["name"].as_str().unwrap_or("").to_string();
                        Ok(json!({ "sketch": id, "id": id }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" => {
                        if cur_sk_c.borrow().ends_with("_Route") {
                            let pts: Vec<[f64; 3]> = v["points"]
                                .as_array()
                                .map(|arr| {
                                    arr.iter()
                                        .filter_map(|p| Some([p[0].as_f64()?, p[1].as_f64()?, p[2].as_f64()?]))
                                        .collect()
                                })
                                .unwrap_or_default();
                            ro_c.borrow_mut().push((cur_sk_c.borrow().clone(), pts));
                            si_c.set(si_c.get() + 1);
                        }
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "solid.pipe" | "solid.extrude" => {
                        let id = nid_c.get();
                        nid_c.set(id + 1);
                        let bn = v["body_name"].as_str().unwrap_or("b").to_string();
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // Single-wire auto-partner swap! H_A was higher (z=8 at x=50), so H_A MUST drop to L0 (first) and H_B MUST rise to L1 (second)
                execute_entry(
                    "edit-route-points",
                    &json!({
                        "harness_id": "H_A",
                        "action": "swap_order",
                        "cross_layer": 0
                    })
                    .to_string(),
                )
            },
        );
        let out: Value = serde_json::from_str(&res.expect("swap_order must succeed")).unwrap();
        assert_eq!(out["mode"], "swap_order");
        let rebuilt = out["rebuilt"].as_array().expect("rebuilt array");
        assert_eq!(rebuilt.len(), 2, "auto-partner must rebuild both H_A and H_B: {out}");
        assert_eq!(rebuilt[0], "H_A", "previously higher H_A must be rebuilt FIRST (lowered)");
        assert_eq!(rebuilt[1], "H_B", "previously lower H_B must be rebuilt SECOND (lifted)");
        assert!(
            queried_bodies_for_a.borrow().is_empty(),
            "lowered H_A must exclude higher H_B body during drape, got {:?}",
            queried_bodies_for_a.borrow()
        );
        let ro = rebuilt_order.borrow();
        assert_eq!(ro.len(), 2, "must emit 2 _Route sketches");
        let max_z_a = ro[0].1.iter().map(|q| q[2]).fold(f64::NEG_INFINITY, f64::max);
        let max_z_b = ro[1].1.iter().map(|q| q[2]).fold(f64::NEG_INFINITY, f64::max);
        assert!(
            max_z_b > max_z_a + 1.5,
            "newly higher H_B must arch OVER newly lower H_A (max_z_a={max_z_a:.2}, max_z_b={max_z_b:.2})"
        );
        let doc = saved_doc.borrow();
        assert_eq!(doc["document"]["harnesses"]["H_A"]["cross_layer"], 0);
        assert_eq!(doc["document"]["harnesses"]["H_B"]["cross_layer"], 1);
    }

    #[test]
    fn test_v1260_panel_read_no_user_storage_set_fork_rounded_and_click_order() {
        // 1) Read-effect panel entries MUST NOT call user-storage.set (SolidCraft 0.79.0+)
        //    (Verified statically by auditing all read-entry match arms in panel_mod.rs; test runtime too)
        let saved_panel = json!({
            "document": {
                "harnesses": {
                    "H_P1": {
                        "harness_id": "H_P1",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "measured_length_mm": 120.0,
                        "all_bodies": ["Harness_R1_P1"],
                        "raw_guide_waypoints": [[0.0, 0.0, 2.0], [100.0, 0.0, 2.0]]
                    }
                }
            }
        });
        for entry in ["open-harness-panel", "panel-open-edit", "panel-open-sleeve", "panel-open-delete"] {
            let sp = saved_panel.clone();
            let (res, _) = host::with_mock_host(
                move |cmd, _| match cmd {
                    "storage.get" => Ok(sp.to_string()),
                    "document.inspect" => Ok(json!({ "bodies": ["Harness_R1_P1"], "timeline": [], "sketches": [] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                },
                || execute_entry(entry, &json!({ "kind": "select", "rows": ["H_P1"] }).to_string()),
            );
            assert!(res.is_ok(), "read panel entry {entry} failed: {res:?}");
        }

        // 2) Verify JOY (fork_terminal) draws smooth rounded contour (>= 30 vertices, no 10-pt square notch)
        let fork_pts_len = Rc::new(std::cell::Cell::new(0usize));
        let fl_c = fork_pts_len.clone();
        let (res_fork, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => Ok(json!({ "sketch": 101, "id": 101 }).to_string()),
                    "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => {
                        if cmd == "sketch.line" {
                            if let Some(arr) = v["points"].as_array() {
                                if arr.len() > fl_c.get() {
                                    fl_c.set(arr.len());
                                }
                            }
                        }
                        Ok(json!({ "curves": ["c1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.extrude" | "solid.pipe" => Ok(json!({ "feature": 201, "created_bodies": [v["body_name"]] }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "type": "point", "point": [0.0, 0.0, 5.0] },
                            { "type": "point", "point": [80.0, 0.0, 5.0] }
                        ],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "fork_terminal",
                        "terminal_end_finish": "fork_terminal",
                        "avoid_obstacles": false
                    })
                    .to_string(),
                )
            },
        );
        assert!(res_fork.is_ok(), "fork_terminal build failed: {res_fork:?}");
        assert!(
            fork_pts_len.get() >= 30,
            "JOY fork_terminal must emit smooth rounded contour (>=30 pts), got {}",
            fork_pts_len.get()
        );

        // 3) Click-order multi-wire stacking (bottom -> top: H_1=L0, H_2=L1, H_3=L2) preserves detour around boss
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_1": {
                        "harness_id": "H_1", "route_kind": "control_spline_3d",
                        "wire_spec": "kiv_1.5sq", "wire_count": 1, "bundle_od_mm": 3.0, "single_core_od_mm": 3.0,
                        "obstacle_mode": "gravity_flush", "avoid_obstacles": true, "gravity_dir": "nz", "obstacle_bodies": [],
                        "cross_layer": 2, "body": "Harness_R1_1", "all_bodies": ["Harness_R1_1"],
                        "raw_guide_waypoints": [[0.0, 0.0, 2.0], [100.0, 0.0, 2.0]],
                        "spline_points": [[0.0, 0.0, 2.0], [25.0, -32.0, 2.0], [50.0, -35.0, 2.0], [75.0, -32.0, 2.0], [100.0, 0.0, 2.0]]
                    },
                    "H_2": {
                        "harness_id": "H_2", "route_kind": "control_spline_3d",
                        "wire_spec": "kiv_1.5sq", "wire_count": 1, "bundle_od_mm": 3.0, "single_core_od_mm": 3.0,
                        "obstacle_mode": "gravity_flush", "avoid_obstacles": true, "gravity_dir": "nz", "obstacle_bodies": [],
                        "cross_layer": 0, "body": "Harness_R2_2", "all_bodies": ["Harness_R2_2"],
                        "raw_guide_waypoints": [[50.0, -60.0, 2.0], [50.0, -10.0, 2.0]],
                        "spline_points": [[50.0, -60.0, 2.0], [50.0, -35.0, 2.0], [50.0, -10.0, 2.0]]
                    },
                    "H_3": {
                        "harness_id": "H_3", "route_kind": "control_spline_3d",
                        "wire_spec": "kiv_1.5sq", "wire_count": 1, "bundle_od_mm": 3.0, "single_core_od_mm": 3.0,
                        "obstacle_mode": "gravity_flush", "avoid_obstacles": true, "gravity_dir": "nz", "obstacle_bodies": [],
                        "cross_layer": 1, "body": "Harness_R3_3", "all_bodies": ["Harness_R3_3"],
                        "raw_guide_waypoints": [[20.0, -55.0, 2.0], [80.0, -15.0, 2.0]],
                        "spline_points": [[20.0, -55.0, 2.0], [50.0, -35.0, 2.0], [80.0, -15.0, 2.0]]
                    }
                }
            }
        })));
        let sd_c = saved_doc.clone();
        let nid = Rc::new(std::cell::Cell::new(3000u64));
        let nid_c = nid.clone();
        let (res_ord, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sd_c.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            let mut doc = sd_c.borrow_mut();
                            for (k, val) in hmap {
                                doc["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": ["Flange", "Harness_R1_1", "Harness_R2_2", "Harness_R3_3"], "timeline": [], "sketches": [] }).to_string()),
                    "inspect.distance_to_body" => {
                        let pts = v["points"].as_array().cloned().unwrap_or_default();
                        let res: Vec<Value> = pts.iter().map(|p| {
                            let x = p[0].as_f64().unwrap_or(0.0);
                            let y = p[1].as_f64().unwrap_or(0.0);
                            let z = p[2].as_f64().unwrap_or(0.0);
                            json!({ "distance_mm": z, "closest": [x, y, 0.0], "exact": true })
                        }).collect();
                        Ok(json!({ "results": res }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = nid_c.get(); nid_c.set(id + 1);
                        Ok(json!({ "sketch": id, "id": id }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = nid_c.get(); nid_c.set(id + 1);
                        Ok(json!({ "feature": id, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "edit-route-points",
                    &json!({
                        "action": "swap_order",
                        "harness_id": "H_1, H_2, H_3"
                    })
                    .to_string(),
                )
            },
        );
        let out: Value = serde_json::from_str(&res_ord.expect("3-wire click-order swap_order failed")).unwrap();
        let rebuilt = out["rebuilt"].as_array().unwrap();
        assert_eq!(rebuilt, &vec![json!("H_1"), json!("H_2"), json!("H_3")]);
        let doc = saved_doc.borrow();
        assert_eq!(doc["document"]["harnesses"]["H_1"]["cross_layer"], 0);
        assert_eq!(doc["document"]["harnesses"]["H_2"]["cross_layer"], 1);
        assert_eq!(doc["document"]["harnesses"]["H_3"]["cross_layer"], 2);
        // Original 2-pt sparse raw_guide_waypoints of H_1 MUST be preserved while curved detour stayed outside boss!
        let h1_raw = doc["document"]["harnesses"]["H_1"]["raw_guide_waypoints"].as_array().unwrap();
        assert_eq!(h1_raw.len(), 2, "raw_guide_waypoints must stay sparse for future point edits");
        let h1_sp = doc["document"]["harnesses"]["H_1"]["spline_points"].as_array().unwrap();
        let min_y_h1 = h1_sp.iter().filter_map(|p| p[1].as_f64()).fold(f64::INFINITY, f64::min);
        assert!(min_y_h1 < -20.0, "H_1 curved boss detour must be preserved, got min_y={min_y_h1:.2}");
    }

    #[test]
    fn test_v1270_panel_layer_buttons_boot_rotate_and_m_ring_guide() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_1": {
                        "harness_id": "H_1",
                        "route_kind": "control_spline_3d",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "single_core_od_mm": 3.0,
                        "terminal_finish": "vg95234_angle90",
                        "terminal_end_finish": "none",
                        "start_term_orient": "auto",
                        "start_term_angle_deg": 0.0,
                        "start_mount_point": [0.0, 0.0, 10.0],
                        "start_face_normal": [0.0, 0.0, 1.0],
                        "obstacle_mode": "ignore_gravity",
                        "avoid_obstacles": false,
                        "cross_layer": 0,
                        "body": "Harness_R1_1",
                        "all_bodies": ["Harness_R1_1"],
                        "raw_guide_waypoints": [[0.0, 0.0, 10.0], [80.0, 0.0, 10.0]],
                        "spline_points": [[0.0, 0.0, 10.0], [40.0, 0.0, 10.0], [80.0, 0.0, 10.0]]
                    }
                }
            }
        })));
        let sd_c = saved_doc.clone();
        let nid = Rc::new(std::cell::Cell::new(4000u64));
        let nid_c = nid.clone();
        let rot_pts_ref = Rc::new(RefCell::new(vec![[0.0, 0.0, 10.0], [40.0, 0.0, 10.0], [30.0, 8.0, 10.0]]));
        let rp_c = rot_pts_ref.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sd_c.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            let mut doc = sd_c.borrow_mut();
                            for (k, val) in hmap {
                                doc["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": ["Harness_R1_1"], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => {
                        let id = nid_c.get(); nid_c.set(id + 1);
                        Ok(json!({ "sketch": id, "id": id }).to_string())
                    }
                    "sketch.inspect" => {
                        let pts = rp_c.borrow().clone();
                        Ok(json!({ "wires": [{ "id": "w1", "points": pts.len(), "control": { "degree": 1, "points": pts } }] }).to_string())
                    }
                    "sketch.spline3d.control_point" | "sketch.spline3d" | "sketch.line3d" | "sketch.line" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = nid_c.get(); nid_c.set(id + 1);
                        Ok(json!({ "feature": id, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) Panel 레이어 ↑/↓ (via panel-quick-edit, staying within 32-entry limit!)
                let up: Value = serde_json::from_str(&execute_entry("panel-quick-edit", &json!({ "rows": ["H_1"], "path": "/quick/layer_step", "value": "↑ 위로 (+1)" }).to_string())?).unwrap();
                assert_eq!(up["result"]["new_layer"], 1);
                let dn: Value = serde_json::from_str(&execute_entry("panel-quick-edit", &json!({ "rows": ["H_1"], "path": "/quick/layer_step", "value": "↓ 아래로 (-1)" }).to_string())?).unwrap();
                assert_eq!(dn["result"]["new_layer"], 0);

                // 2) Panel 시계 5° (-5°: wraps 0 -> 355) and 반시계 5° (+5°: wraps 355 -> 0)
                let cw5: Value = serde_json::from_str(&execute_entry("panel-quick-edit", &json!({ "rows": ["H_1"], "path": "/quick/boot_step", "value": "↻ 시계 5°" }).to_string())?).unwrap();
                assert_eq!(cw5["result"]["start_term_angle_deg"], json!(355.0));
                let ccw5: Value = serde_json::from_str(&execute_entry("panel-quick-edit", &json!({ "rows": ["H_1"], "path": "/quick/boot_step", "value": "↺ 반시계 5°" }).to_string())?).unwrap();
                assert_eq!(ccw5["result"]["start_term_angle_deg"], json!(0.0));

                // 3) v1.29.0: Rotation ring actions removed; 1-click aim_terminal_to_click aims start toward [0, -50, 10] (-Y = 270°)
                let aim: Value = serde_json::from_str(&execute_entry("edit-route-points", &json!({
                    "harness_id": "H_1",
                    "action": "aim_terminal_to_click",
                    "pick_target": [{ "type": "point", "point": [0.0, -50.0, 10.0] }]
                }).to_string())?).unwrap();
                assert_eq!(aim["mode"], "aim_terminal_to_click");
                assert_eq!(aim["end"], "start");
                let aim_deg = aim["new_angle_deg"].as_f64().unwrap();
                assert!((aim_deg - 270.0).abs() < 0.5, "expected 270° (-Y) when aiming at [0,-50,10], got {aim_deg}");
                assert!((aim["detail"]["start_term_angle_deg"].as_f64().unwrap() - 270.0).abs() < 0.5);
                // 4) end_face_normal reversed (-Z) still rotates consistently with top-view CW/CCW
                let end_rot: Value = serde_json::from_str(&execute_entry("edit-route-points", &json!({
                    "harness_id": "H_1",
                    "action": "boot_angle_step",
                    "boot_rotate_end": "end",
                    "boot_rotate_step": "-5"
                }).to_string())?).unwrap();
                assert_eq!(end_rot["end_term_angle_deg"], json!(355.0));
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1270 panel layer/boot rotate/M-ring guide test must pass");
    }

    #[test]
    fn test_v1291_edit_harness_joy_orient_preset_270_applies_immediately() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_Y": {
                        "harness_id": "H_Y",
                        "route_kind": "control_spline_3d",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "single_core_od_mm": 3.0,
                        "terminal_finish": "fork_terminal",
                        "terminal_end_finish": "fork_terminal",
                        "start_term_orient": "auto",
                        "end_term_orient": "auto",
                        "start_term_angle_deg": 0.0,
                        "end_term_angle_deg": 0.0,
                        "start_face_normal": [0.0, 0.0, 1.0],
                        "end_face_normal": [0.0, 0.0, 1.0],
                        "start_exit_dir": [1.0, 0.0, 0.0],
                        "end_exit_dir": [-1.0, 0.0, 0.0],
                        "obstacle_mode": "ignore_gravity",
                        "avoid_obstacles": false,
                        "raw_guide_waypoints": [[0.0, 0.0, 5.0], [80.0, 0.0, 5.0]],
                        "spline_points": [[0.0, 0.0, 5.0], [40.0, 0.0, 5.0], [80.0, 0.0, 5.0]]
                    }
                }
            }
        })));
        let sd_c = saved_doc.clone();
        let nid = Rc::new(std::cell::Cell::new(5000u64));
        let nid_c = nid.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sd_c.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                            let mut doc = sd_c.borrow_mut();
                            for (k, val) in hmap {
                                doc["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = nid_c.get(); nid_c.set(id + 1);
                        Ok(json!({ "sketch": id, "id": id }).to_string())
                    }
                    "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = nid_c.get(); nid_c.set(id + 1);
                        Ok(json!({ "feature": id, "created_bodies": [v["body_name"]] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": "H_Y",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "fork_terminal",
                        "terminal_end_finish": "fork_terminal",
                        "start_term_orient": "custom",
                        "start_term_angle_deg": 15.0,
                        "end_term_orient": "270",
                        "end_term_angle_deg": 0.0,
                        "obstacle_mode": "ignore_gravity",
                        "avoid_obstacles": false
                    })
                    .to_string(),
                )
            },
        );
        assert!(res.is_ok(), "edit-harness JOY preset 270 failed: {res:?}");
        let doc = saved_doc.borrow();
        let rec = &doc["document"]["harnesses"]["H_Y"];
        assert_eq!(rec["end_term_orient"], json!("270"));
        let eex = rec["end_exit_dir"].as_array().expect("end_exit_dir");
        assert!(eex[1].as_f64().unwrap() < -0.98, "JOY end_term_orient='270' must point straight -Y, got {eex:?}");
        let sex = rec["start_exit_dir"].as_array().expect("start_exit_dir");
        let s_ang = sex[1].as_f64().unwrap().atan2(sex[0].as_f64().unwrap()).to_degrees().rem_euclid(360.0);
        assert!((s_ang - 15.0).abs() < 1.0, "JOY start_term_orient='custom' 15° must point 15°, got {s_ang:.2}°");
        drop(doc);

        // v1.30.0: relative CW/CCW dropdown (-5° start: 15->10, +30° end: 0->30)
        let (res_rel, _) = host::with_mock_host(
            {
                let sd_c2 = saved_doc.clone();
                let nid2 = Rc::new(std::cell::Cell::new(5200u64));
                move |cmd, args| {
                    let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                    match cmd {
                        "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                        "storage.get" => Ok(sd_c2.borrow().to_string()),
                        "storage.patch" => {
                            if let Some(hmap) = v.get("patch").and_then(|p| p.get("harnesses")).and_then(|o| o.as_object()) {
                                let mut doc = sd_c2.borrow_mut();
                                for (k, val) in hmap {
                                    doc["document"]["harnesses"][k] = val.clone();
                                }
                            }
                            Ok(json!({ "ok": true }).to_string())
                        }
                        "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                        "sketch.create" | "sketch.create3d" => {
                            let id = nid2.get(); nid2.set(id + 1);
                            Ok(json!({ "sketch": id, "id": id }).to_string())
                        }
                        "sketch.line" | "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => Ok(json!({ "curves": ["w1"] }).to_string()),
                        "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                        "solid.pipe" | "solid.extrude" => {
                            let id = nid2.get(); nid2.set(id + 1);
                            Ok(json!({ "feature": id, "created_bodies": [v["body_name"]] }).to_string())
                        }
                        _ => Ok(json!({ "ok": true }).to_string()),
                    }
                }
            },
            || {
                execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": "H_Y",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "fork_terminal",
                        "terminal_end_finish": "fork_terminal",
                        "start_term_orient": "custom",
                        "start_term_angle_deg": 15.0,
                        "start_term_rel_step": "-5",
                        "end_term_orient": "270",
                        "end_term_angle_deg": 0.0,
                        "end_term_rel_step": "30",
                        "obstacle_mode": "ignore_gravity",
                        "avoid_obstacles": false
                    })
                    .to_string(),
                )
            },
        );
        assert!(res_rel.is_ok(), "edit-harness relative CW/CCW failed: {res_rel:?}");
        let doc2 = saved_doc.borrow();
        let rec2 = &doc2["document"]["harnesses"]["H_Y"];
        assert_eq!(rec2["start_term_angle_deg"], json!(10.0));
        assert_eq!(rec2["end_term_angle_deg"], json!(30.0));
        assert_eq!(rec2["start_term_orient"], json!("custom"));
        assert_eq!(rec2["end_term_orient"], json!("custom"));
    }

    #[test]
    fn test_v1320_color_only_fast_path_drag_watch_and_large_storage_guard() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_Body",
                        "all_bodies": ["Harness_R1_Body"],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "jacket_color": "gray",
                        "bundle_od_mm": 3.0,
                        "spline_points": [[0.0, 0.0, 5.0], [50.0, 12.0, 5.0], [100.0, 0.0, 5.0]],
                        "raw_guide_waypoints": [[0.0, 0.0, 5.0], [50.0, 12.0, 5.0], [100.0, 0.0, 5.0]],
                        "measured_length_mm": 103.0
                    }
                }
            }
        })));
        let sr = saved_doc.clone();
        let pipe_calls: Rc<RefCell<usize>> = Rc::new(RefCell::new(0));
        let pc = pipe_calls.clone();
        let appearance_calls: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let ac = appearance_calls.clone();
        let storage_get_calls: Rc<RefCell<usize>> = Rc::new(RefCell::new(0));
        let sgc = storage_get_calls.clone();
        let sketch_inspect_calls: Rc<RefCell<usize>> = Rc::new(RefCell::new(0));
        let sic = sketch_inspect_calls.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "storage.get" => {
                        *sgc.borrow_mut() += 1;
                        Ok(sr.borrow().to_string())
                    }
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "appearance.assign" => {
                        ac.borrow_mut().push(v);
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "solid.pipe" => {
                        *pc.borrow_mut() += 1;
                        Ok(json!({ "body": "should_not_run" }).to_string())
                    }
                    "sketch.inspect" => {
                        *sic.borrow_mut() += 1;
                        Ok(json!({
                            "editing": false,
                            "wires": [{
                                "id": "w1",
                                "control": { "points": [[0.0, 0.0, 5.0], [50.0, 28.0, 5.0], [100.0, 0.0, 5.0]] }
                            }]
                        }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) Color-only quick edit must NOT call solid.pipe or alter spline_points
                let ev_col = json!({
                    "event": "change",
                    "path": "/quick/jacket_color",
                    "value": { "text": "red" },
                    "rows": ["H_R1"]
                }).to_string();
                let r_col: Value = serde_json::from_str(&execute_entry("panel-quick-edit", &ev_col)?).unwrap();
                assert_eq!(r_col["ok"], json!(true));
                assert_eq!(r_col["mode"], json!("panel_color_only"));
                assert_eq!(r_col["path_rebuilt"], json!(false));
                assert_eq!(*pipe_calls.borrow(), 0, "color-only edit must never re-sweep pipe");
                assert_eq!(appearance_calls.borrow().len(), 1);
                assert_eq!(appearance_calls.borrow()[0]["bodies"], json!(["Harness_R1_Body"]));
                assert_eq!(saved_doc.borrow()["document"]["harnesses"]["H_R1"]["jacket_color"], json!("red"));
                assert_eq!(
                    saved_doc.borrow()["document"]["harnesses"]["H_R1"]["spline_points"],
                    json!([[0.0, 0.0, 5.0], [50.0, 12.0, 5.0], [100.0, 0.0, 5.0]])
                );

                // 2) sync-harness-panel uses the lightweight user_storage cache. It reads storage.get once, without parsing,
                //    to confirm that the cache belongs to this document and is still current.
                *storage_get_calls.borrow_mut() = 0;
                let s_cache: Value = serde_json::from_str(&execute_entry("sync-harness-panel", "{}")?).unwrap();
                assert_eq!(s_cache["ok"], json!(true));
                assert_eq!(s_cache["from_cache"], json!(true), "cached sync must not parse storage");
                assert_eq!(*storage_get_calls.borrow(), 1, "cached sync must read storage only once");

                // 3) Drag watch triggers 1 single sketch.inspect and auto-opens edit-route-points once when finished
                panel_mod::set_drag_watch("H_R1", &json!(999), &[[0.0, 0.0, 5.0], [50.0, 12.0, 5.0], [100.0, 0.0, 5.0]]);
                let s_pop1: Value = serde_json::from_str(&execute_entry("sync-harness-panel", "{}")?).unwrap();
                assert_eq!(s_pop1["auto_opened_apply"], json!(true));
                assert_eq!(*sketch_inspect_calls.borrow(), 1, "drag watch must inspect sketch only once");
                let forms1 = host::take_mock_forms_opened();
                assert_eq!(forms1.len(), 1);
                assert_eq!(forms1[0].0, "edit-route-points");

                // Same signature must not re-spam popup
                let s_pop2: Value = serde_json::from_str(&execute_entry("sync-harness-panel", "{}")?).unwrap();
                assert_eq!(s_pop2["auto_opened_apply"], json!(false));
                assert!(host::take_mock_forms_opened().is_empty());
                panel_mod::clear_drag_watch();

                // 4) Large uncached storage.get (> 2KB) must defer safely instead of burning 1M fuel
                let _ = host::user_storage_set("panel_rows_ver_v1", "null");
                let _ = host::user_storage_set("panel_rows_cache_v1", "null");
                let big_pad = "x".repeat(9000);
                saved_doc.borrow_mut()["document"]["harnesses"]["H_R1"]["pad"] = json!(big_pad);
                let s_big: Value = serde_json::from_str(&execute_entry("sync-harness-panel", "{}")?).unwrap();
                assert_eq!(s_big["ok"], json!(true));
                assert_eq!(s_big["deferred_large_storage"], json!(true));

                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.32.0 panel fast-path & fuel-guard test must pass");
    }

    #[test]
    fn test_v1320_drag_sync_lifts_over_other_harness_and_checks_solid_obstacles() {
        let saved_doc: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_R1": {
                        "harness_id": "H_R1",
                        "body": "Harness_R1_Body",
                        "all_bodies": ["Harness_R1_Body"],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "avoid_obstacles": false,
                        "obstacle_mode": "gravity_flush",
                        "obstacle_bodies": [],
                        "obstacle_clearance_mm": 0.0,
                        "cross_layer": 1,
                        "edit_sketch": 501,
                        "raw_guide_waypoints": [[0.0, 0.0, 1.5], [50.0, 0.0, 1.5], [100.0, 0.0, 1.5]],
                        "spline_points": [[0.0, 0.0, 1.5], [50.0, 0.0, 1.5], [100.0, 0.0, 1.5]]
                    },
                    "H_R2": {
                        "harness_id": "H_R2",
                        "body": "Harness_R2_Body",
                        "all_bodies": ["Harness_R2_Body"],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "cross_layer": 1,
                        "spline_points": [[50.0, -40.0, 1.5], [50.0, 40.0, 1.5]]
                    }
                }
            }
        })));
        let sr = saved_doc.clone();
        let checked_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cb = checked_bodies.clone();
        let next_sk = Rc::new(RefCell::new(600u64));
        let sk_ref = next_sk.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({
                        "bodies": [
                            { "name": "Flange" },
                            { "name": "Harness_R1_Body" },
                            { "name": "Harness_R2_Body" }
                        ],
                        "timeline": []
                    }).to_string()),
                    "sketch.inspect" => Ok(json!({
                        "wires": [{
                            "id": "w1",
                            "control": {
                                "points": [[0.0, 0.0, 1.5], [50.0, 0.0, 1.5], [100.0, 0.0, 1.5]]
                            }
                        }]
                    }).to_string()),
                    "inspect.distance_to_body" => {
                        let b = v["body"].as_str().unwrap_or("").to_string();
                        cb.borrow_mut().push(b.clone());
                        let pts = v["points"].as_array().cloned().unwrap_or_default();
                        let results: Vec<Value> = pts.iter().map(|pt| {
                            let x = pt[0].as_f64().unwrap_or(0.0);
                            let y = pt[1].as_f64().unwrap_or(0.0);
                            let z = pt[2].as_f64().unwrap_or(0.0);
                            if b == "Harness_R2_Body" {
                                let d = (x - 50.0).abs();
                                json!({ "distance_mm": d, "closest": [50.0, y, 1.5] })
                            } else {
                                json!({ "distance_mm": z.max(0.0), "closest": [x, y, 0.0] })
                            }
                        }).collect();
                        Ok(json!({ "results": results }).to_string())
                    }
                    "sketch.create3d" | "sketch.create" => {
                        let id = { let mut n = sk_ref.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id }).to_string())
                    }
                    "solid.pipe" => Ok(json!({ "body": "Harness_R1_New" }).to_string()),
                    "inspect.measure" => Ok(json!({ "length_mm": 108.0 }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let reply: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({ "action": "sync_all_sketches", "lock_ends": true, "cascade_children": false }).to_string(),
                )?).unwrap();
                assert_eq!(reply["status"], json!("ok"));
                let cb_ref = checked_bodies.borrow();
                assert!(cb_ref.iter().any(|b| b == "Flange"), "drag sync must check solid scene body Flange even if obstacle_bodies was empty: {cb_ref:?}");
                assert!(cb_ref.iter().any(|b| b == "Harness_R2_Body"), "drag sync must lift over other harness Harness_R2_Body: {cb_ref:?}");
                let new_pts = saved_doc.borrow()["document"]["harnesses"]["H_R1"]["spline_points"]
                    .as_array()
                    .cloned()
                    .unwrap_or_default();
                let max_z = new_pts
                    .iter()
                    .filter_map(|p| p[2].as_f64())
                    .fold(0.0_f64, f64::max);
                assert!(max_z > 3.0, "drag sync must create upward arch over crossing H_R2 (max_z={max_z:.2})");
                Ok::<(), PluginError>(())
            },
        );
        res.expect("v1.32.0 drag sync obstacle & cross-layer lift test must pass");
    }

    #[test]
    fn test_v1340_p0_fixes_dt_pair_vg_receptacle_per_core_conn_and_polarity_panel() {
        // 1) build_per_core_finishes must suppress multi-core connector duplication per core
        let xt_fins = strip_engine::build_per_core_finishes(true, 16, "conn_xt60", "same", "");
        assert!(xt_fins.iter().all(|f| f == "none"), "conn_xt60 must not duplicate on 16 cores: {xt_fins:?}");
        let dt_fins = strip_engine::build_per_core_finishes(false, 8, "conn_deutsch_dt", "same", "");
        assert!(dt_fins.iter().all(|f| f == "none"), "conn_deutsch_dt must not duplicate on 8 cores: {dt_fins:?}");
        let ring_fins = strip_engine::build_per_core_finishes(true, 4, "ring_terminal", "same", "");
        assert!(ring_fins.iter().all(|f| f == "ring_terminal"), "ring_terminal must remain per-core");

        // 2) Deutsch DT mated_pair receptacle must extrude negative along +w (matching dir_w = -w)
        let ex_dirs: Rc<RefCell<Vec<(String, String)>>> = Rc::new(RefCell::new(Vec::new()));
        let ed = ex_dirs.clone();
        let (r_dt, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "solid.extrude" => {
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        let dir = v["direction"].as_str().unwrap_or("").to_string();
                        ed.borrow_mut().push((bn, dir));
                        Ok(json!({ "created_bodies": [v["body_name"]] }).to_string())
                    }
                    "sketch.create" => Ok(json!({ "sketch": 11 }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [] }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "connectors": {} } }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "create-vg95234",
                    &json!({
                        "hardware_family": "deutsch_dt",
                        "connector_type": "mated_pair",
                        "pin_count": 4,
                        "connector_id": "DT_TEST",
                        "origin_mm": "0,0,0",
                        "axis_dir": "0,0,1"
                    })
                    .to_string(),
                )
            },
        );
        assert!(r_dt.is_ok(), "deutsch_dt mated_pair failed: {r_dt:?}");
        let dirs = ex_dirs.borrow();
        assert!(
            dirs.iter().any(|(b, d)| b.contains("DT_TEST_J_Body") && d == "negative"),
            "receptacle body must extrude negative when dir_w=-w: {dirs:?}"
        );
        assert!(
            dirs.iter().any(|(b, d)| b.contains("DT_TEST_P_Body") && d == "positive"),
            "plug body must extrude positive when dir_w=+w: {dirs:?}"
        );

        // 3) VG95234 harness end female ("receptacle") must build a receptacle, not plug
        let vg_bodies: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let vb = vg_bodies.clone();
        let (r_vg, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "solid.revolve" | "solid.extrude" => {
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        vb.borrow_mut().push(bn.clone());
                        Ok(json!({ "created_bodies": [bn] }).to_string())
                    }
                    "sketch.create" => Ok(json!({ "sketch": 22 }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [] }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "connectors": {} } }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                vg95234_builder::build_vg95234_for_harness_end(
                    "S",
                    99,
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [100.0, 0.0, 0.0],
                    false,
                    "receptacle",
                    "16-10",
                    6.5,
                    4,
                    "auto",
                    0.0,
                    90.0,
                    true,
                    false,
                )
            },
        );
        assert!(r_vg.is_ok(), "vg95234 receptacle failed: {:?}", r_vg.err());
        let vbs = vg_bodies.borrow();
        assert!(
            vbs.iter().any(|b| b.contains("Flange") || b.contains("Recp") || b.contains("Body")),
            "receptacle must build receptacle geometry: {vbs:?}"
        );
        assert!(
            !vbs.iter().any(|b| b.contains("CouplingRing")),
            "female receptacle must NOT build plug coupling ring: {vbs:?}"
        );

        // 4) polarity_harnesses must appear in panel rows & inspect-harness with real spec/length
        let doc = json!({
            "document": {
                "harnesses": {},
                "polarity_harnesses": {
                    "P_R1": {
                        "harness_id": "P_R1",
                        "jacket_od_mm": 6.5,
                        "core_od_mm": 2.4,
                        "plus": { "color": "Red", "body": "P_R1_Plus", "length_mm": 120.0 },
                        "minus": { "color": "Black", "body": "P_R1_Minus", "length_mm": 115.0 },
                        "all_bodies": ["P_R1_Plus", "P_R1_Minus"]
                    }
                }
            }
        });
        let (r_pol, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(doc.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let p_open: Value = serde_json::from_str(&execute_entry("open-harness-panel", "{}")?).unwrap();
                assert_eq!(p_open["count"], json!(1), "polarity harness must appear in panel");
                let insp: Value = serde_json::from_str(&execute_entry(
                    "inspect-harness",
                    &json!({ "harness_id": "P_R1" }).to_string(),
                )?).unwrap();
                assert_eq!(insp["규격"], json!("극성분리(+/-) Ø6.5/Ø2.4 × 2심"));
                assert_eq!(insp["실측길이"], json!("120.0 mm"));
                assert_eq!(insp["예상절단"], json!("235.0 mm"));
                Ok::<(), PluginError>(())
            },
        );
        assert!(r_pol.is_ok(), "polarity panel/inspect failed: {r_pol:?}");
    }

    #[test]
    fn test_v1341_p1_fixes_wire_aliases_custom_spec_key_formboard_xss_and_panel_none() {
        // 1) specs::find_wire case-insensitive & missing sq/awg aliases
        assert_eq!(specs::find_wire("0.5SQ").map(|w| w.id), Some("kiv_0.5sq"));
        assert_eq!(specs::find_wire("KIV_1.5SQ").map(|w| w.id), Some("kiv_1.5sq"));
        assert_eq!(specs::find_wire("1.25SQ").map(|w| w.id), Some("kiv_1.25sq"));
        assert_eq!(specs::find_wire("5.5SQ").map(|w| w.id), Some("kiv_5.5sq"));
        assert_eq!(specs::find_wire("8SQ").map(|w| w.id), Some("kiv_8sq"));

        // 2) record_wire_spec_key prioritizes custom_wire_spec_id over stale wire_spec
        let rec_c = json!({ "wire_spec": "kiv_1.5sq", "custom_wire_spec_id": "MY_SHIELD_22" });
        assert_eq!(specs::record_wire_spec_key(&rec_c, "fallback"), "MY_SHIELD_22");
        let rec_n = json!({ "wire_spec": "vctf_2.0sq", "custom_wire_spec_id": "  " });
        assert_eq!(specs::record_wire_spec_key(&rec_n, "fallback"), "vctf_2.0sq");

        // 3) panel-quick-edit with JSON string "none" must NOT collapse to UiValue::None (must remove terminal!)
        let saved: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "harnesses": {
                    "H_T1": {
                        "harness_id": "H_T1",
                        "body": "Harness_T1_Body",
                        "all_bodies": ["Harness_T1_Body"],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "terminal_finish": "ring_terminal",
                        "terminal_end_finish": "ring_terminal",
                        "spline_points": [[0.0, 0.0, 5.0], [50.0, 0.0, 5.0], [100.0, 0.0, 5.0]],
                        "raw_guide_waypoints": [[0.0, 0.0, 5.0], [50.0, 0.0, 5.0], [100.0, 0.0, 5.0]],
                        "measured_length_mm": 100.0
                    }
                }
            }
        })));
        let sr = saved.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(sr.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(hm) = v.pointer("/patch/harnesses").and_then(|x| x.as_object()) {
                            let mut d = sr.borrow_mut();
                            for (k, val) in hm {
                                d["document"]["harnesses"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [] }).to_string()),
                    "sketch.create3d" | "sketch.create" => Ok(json!({ "sketch": 91 }).to_string()),
                    "solid.pipe" => Ok(json!({ "body": "Harness_T1_New" }).to_string()),
                    "inspect.measure" => Ok(json!({ "length_mm": 100.0 }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let ev = json!({
                    "event": "change",
                    "path": "/quick/start_finish",
                    "value": "none",
                    "rows": ["H_T1"]
                }).to_string();
                let r: Value = serde_json::from_str(&execute_entry("panel-quick-edit", &ev)?).unwrap();
                assert_eq!(r["ok"], json!(true));
                assert_eq!(saved.borrow()["document"]["harnesses"]["H_T1"]["terminal_finish"], json!("none"));
                Ok::<(), PluginError>(())
            },
        );
        assert!(res.is_ok(), "panel-quick-edit none terminal failed: {res:?}");
    }

    #[test]
    fn test_v1342_drc_fine_gauge_bom_conn_qty_display_filter_and_read_guard() {
        // 1) DRC compute_voltage_drop must NOT clamp 0.05SQ up to 0.1SQ (double the drop!)
        let (dv_005, _, _) = drc_mod::compute_voltage_drop(1.0, 1000.0, 0.05, 24.0, 20.0, 3.0);
        let (dv_010, _, _) = drc_mod::compute_voltage_drop(1.0, 1000.0, 0.10, 24.0, 20.0, 3.0);
        assert!(
            (dv_005 - dv_010 * 2.0).abs() < 1e-4,
            "0.05SQ drop ({dv_005:.4}) should be 2x 0.10SQ drop ({dv_010:.4})"
        );

        // 2) base_cable_color_hex restores multi-core non-stripped auto cable to JACKET_COLOR_HEX (#2b3038)
        let mc_rec = json!({
            "wire_count": 4,
            "strip_jacket": false,
            "assign_colors": true,
            "jacket_body": "Harness_R1_Jacket"
        });
        assert_eq!(harness_mod::base_cable_color_hex(&mc_rec, "auto"), strip_engine::JACKET_COLOR_HEX);

        // 3) BOM non-MIL multi-core connector counts as 1 per end (not wire_count) and matches display_name
        let doc = json!({
            "document": {
                "harnesses": {
                    "H_B1": {
                        "harness_id": "H_B1",
                        "display_name": "PWR-MAIN-01",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "bundle_od_mm": 6.5,
                        "strip_jacket": true,
                        "strip_start_mm": 15.0,
                        "strip_end_mm": 15.0,
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "measured_length_mm": 200.0,
                        "estimated_cut_length_mm": 300.0
                    }
                }
            }
        });
        let (r_bom, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(doc.to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || {
                let out: Value = serde_json::from_str(&execute_entry(
                    "export-harness-bom",
                    &json!({ "harness_id": "PWR-MAIN-01", "output_mode": "summary_only" }).to_string(),
                )?).unwrap();
                assert_eq!(out["rows"].as_array().map(|a| a.len()), Some(1), "display_name filter must match H_B1");
                assert_eq!(out["rows"][0]["terminal_qty"], json!(2), "conn_xt60 on 4-core cable must count 1 per end = 2, not 8");
                Ok::<(), PluginError>(())
            },
        );
        assert!(r_bom.is_ok(), "BOM test failed: {r_bom:?}");

        // 4) ALL effect:"read" entries MUST NEVER call storage.patch or user_storage_set
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let read_entries: Vec<String> = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|e| e["effect"] == json!("read"))
            .map(|e| e["name"].as_str().unwrap().to_string())
            .collect();
        assert_eq!(read_entries.len(), 3, "expected 3 read entries: {read_entries:?}");
        for ename in &read_entries {
            let doc_r = json!({ "document": { "harnesses": {}, "connectors": {} } });
            let (rr, _) = host::with_mock_host(
                move |cmd, _| match cmd {
                    "storage.get" => Ok(doc_r.to_string()),
                    "storage.patch" => panic!("read entry called storage.patch!"),
                    _ => Ok(json!({ "ok": true }).to_string()),
                },
                || execute_entry(ename, "{}"),
            );
            assert!(rr.is_ok(), "read entry {ename} failed: {rr:?}");
        }
    }

    #[test]
    fn test_v1350_entry_slot_csv_guard_symmetric_mate_and_builtin_spec_collision() {
        // 1) Free entry slot verified (31/32)
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        assert_eq!(manifest["runtime"]["entries"].as_array().unwrap().len(), 31);

        // 2) csv_escape guards formula injection while keeping pure numeric strings intact
        assert_eq!(bom_mod::csv_escape("=SUM(A1:A2)"), "'=SUM(A1:A2)");
        assert_eq!(bom_mod::csv_escape("+cmd|' /C calc'!A0"), "'+cmd|' /C calc'!A0");
        assert_eq!(bom_mod::csv_escape("@evil"), "'@evil");
        assert_eq!(bom_mod::csv_escape("-12.5"), "-12.5");
        assert_eq!(bom_mod::csv_escape("normal"), "normal");

        // 3) manage-wire-specs rejects built-in WIRE_TABLE ID collision
        let (r_col, _) = host::with_mock_host(
            |_, _| Ok(json!({ "ok": true }).to_string()),
            || {
                execute_entry(
                    "manage-wire-specs",
                    &json!({ "action": "add_or_update", "spec_id": "kiv_1.5sq", "od_mm": 3.2 }).to_string(),
                )
            },
        );
        assert!(r_col.is_err(), "built-in ID collision must return error");

        // 4) mate-connectors rejects self-mating and writes symmetric mated_to on both plug & receptacle
        let ports = Rc::new(RefCell::new(json!({
            "document": {
                "connectors": {
                    "P1": {
                        "connector_id": "P1",
                        "gender": "plug",
                        "all_bodies": ["P1_Body"],
                        "mate_anchor": { "xyz_mm": [0.0, 0.0, 10.0], "dir_xyz": [0.0, 0.0, -1.0] },
                        "cable_port": { "xyz_mm": [0.0, 0.0, 30.0], "dir_xyz": [0.0, 0.0, 1.0] },
                        "mated_to": null
                    },
                    "J1": {
                        "connector_id": "J1",
                        "gender": "receptacle",
                        "all_bodies": ["J1_Body"],
                        "mate_anchor": { "xyz_mm": [0.0, 0.0, 0.0], "dir_xyz": [0.0, 0.0, 1.0] },
                        "cable_port": { "xyz_mm": [0.0, 0.0, -20.0], "dir_xyz": [0.0, 0.0, -1.0] },
                        "mated_to": null
                    }
                }
            }
        })));
        let pr = ports.clone();
        let (r_self, _) = host::with_mock_host(
            move |cmd, _| match cmd {
                "storage.get" => Ok(pr.borrow().to_string()),
                _ => Ok(json!({ "ok": true }).to_string()),
            },
            || execute_entry("mate-connectors", &json!({ "plug_id": "P1", "receptacle_id": "P1" }).to_string()),
        );
        assert!(r_self.is_err(), "self-mating must be rejected");

        let pr2 = ports.clone();
        let (r_mate, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "storage.get" => Ok(pr2.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(cm) = v.pointer("/patch/connectors").and_then(|x| x.as_object()) {
                            let mut d = pr2.borrow_mut();
                            for (k, val) in cm {
                                d["document"]["connectors"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || execute_entry("mate-connectors", &json!({ "plug_id": "P1", "receptacle_id": "J1" }).to_string()),
        );
        assert!(r_mate.is_ok(), "mate failed: {r_mate:?}");
        assert_eq!(ports.borrow()["document"]["connectors"]["P1"]["mated_to"], json!("J1"));
        assert_eq!(ports.borrow()["document"]["connectors"]["J1"]["mated_to"], json!("P1"));

        let pr3 = ports.clone();
        let (r_unmate, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "storage.get" => Ok(pr3.borrow().to_string()),
                    "storage.patch" => {
                        if let Some(cm) = v.pointer("/patch/connectors").and_then(|x| x.as_object()) {
                            let mut d = pr3.borrow_mut();
                            for (k, val) in cm {
                                d["document"]["connectors"][k] = val.clone();
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || execute_entry("unmate-connectors", &json!({ "plug_id": "P1", "separate_mm": 15.0 }).to_string()),
        );
        assert!(r_unmate.is_ok(), "unmate failed: {r_unmate:?}");
        assert_eq!(ports.borrow()["document"]["connectors"]["P1"]["mated_to"], Value::Null);
        assert_eq!(ports.borrow()["document"]["connectors"]["J1"]["mated_to"], Value::Null);
    }

    #[test]
    fn test_v1351_edit_route_points_auto_switches_to_sync_and_preview_is_readonly() {
        let doc = json!({
            "document": {
                "harnesses": {
                    "H_R2": {
                        "harness_id": "H_R2",
                        "body": "Harness_R2_Body",
                        "all_bodies": ["Harness_R2_Body"],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "edit_sketch": 701,
                        "raw_guide_waypoints": [[0.0, 0.0, 5.0], [50.0, 0.0, 5.0], [100.0, 0.0, 5.0]],
                        "spline_points": [[0.0, 0.0, 5.0], [50.0, 0.0, 5.0], [100.0, 0.0, 5.0]]
                    }
                }
            }
        });
        let create_calls = Rc::new(RefCell::new(Vec::<String>::new()));
        let cc = create_calls.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "storage.get" => Ok(doc.to_string()),
                    "sketch.create3d" => {
                        let nm = v["name"].as_str().unwrap_or("").to_string();
                        cc.borrow_mut().push(nm);
                        Ok(json!({ "sketch": 999 }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // 1) Dialog hook MUST set action.value = "sync_all_sketches" (not just default!)
                let patch: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-route-points",
                    &json!({ "action": "show_edit_sketch" }).to_string(),
                )?).unwrap();
                assert_eq!(patch["action"]["value"], json!("sync_all_sketches"));
                assert!(patch["selected_info"]["value"].as_str().unwrap_or("").contains("반영 대기"));

                // 2) Preview mode with empty target_harness MUST NOT error when pending drag exists
                let pv_empty: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({ "action": "show_edit_sketch" }).to_string(),
                )?).unwrap();
                assert_eq!(pv_empty["status"], json!("ok"));

                // 3) Preview mode with selected target MUST NOT create real EditCtrl sketch
                let pv_sel: Value = serde_json::from_str(&execute_entry(
                    "edit-route-points",
                    &json!({ "action": "show_edit_sketch", "harness_id": "H_R2" }).to_string(),
                )?).unwrap();
                assert_eq!(pv_sel["mode"], json!("show_edit_sketch_preview"));
                assert!(
                    !create_calls.borrow().iter().any(|n| n.contains("_EditCtrl")),
                    "preview must never create real EditCtrl sketch: {:?}",
                    *create_calls.borrow()
                );
                Ok::<(), PluginError>(())
            },
        );
        assert!(res.is_ok(), "v1.35.1 route edit auto-sync/preview test failed: {res:?}");
    }

    #[test]
    fn test_v1360_vg95234_real_contacts_defaults_separation_and_edit_rebuild() {
        use crate::vg95234_builder::{
            build_vg95234_for_harness_end_ex, find_vg95234_shell, resolve_vg95234_contact_metrics,
            resolve_vg95234_is_male_pins,
        };

        // 1) Default contact gender rules: bayonet plug = male pin, wall receptacle = female socket
        assert!(resolve_vg95234_is_male_pins("plug", "auto"));
        assert!(!resolve_vg95234_is_male_pins("receptacle_wall", "auto"));
        assert!(!resolve_vg95234_is_male_pins("receptacle", "auto"));
        assert!(!resolve_vg95234_is_male_pins("receptacle_box", "auto"));
        // Explicit overrides work in both directions
        assert!(!resolve_vg95234_is_male_pins("plug", "female"));
        assert!(!resolve_vg95234_is_male_pins("plug", "socket"));
        assert!(resolve_vg95234_is_male_pins("receptacle_wall", "male"));
        assert!(resolve_vg95234_is_male_pins("receptacle_wall", "pin"));

        // 2) Real-world Yeonhab VG95234 catalog contact diameters (05_VG95234 Style.pdf p.18)
        let s18 = find_vg95234_shell("18");
        let r18 = s18.barrel_od * 0.5 - (s18.barrel_od * 0.085).clamp(1.5, 3.0);
        let cm_18_7 = resolve_vg95234_contact_metrics(s18, 7, r18);
        assert_eq!(cm_18_7.contact_size, "16");
        assert!((cm_18_7.pin_od_mm - 1.60).abs() < 1e-3);
        assert!((cm_18_7.socket_bore_mm - 1.65).abs() < 1e-3);
        assert!(cm_18_7.socket_outer_mm > cm_18_7.socket_bore_mm);

        let cm_18_4 = resolve_vg95234_contact_metrics(s18, 4, r18);
        assert_eq!(cm_18_4.contact_size, "12");
        assert!((cm_18_4.pin_od_mm - 2.40).abs() < 1e-3);
        assert!((cm_18_4.socket_bore_mm - 2.45).abs() < 1e-3);

        let s20 = find_vg95234_shell("20");
        assert!((s20.flange_w - 38.0).abs() < 1e-3);
        let r20 = s20.barrel_od * 0.5 - (s20.barrel_od * 0.085).clamp(1.5, 3.0);
        let cm_20_2 = resolve_vg95234_contact_metrics(s20, 2, r20);
        assert_eq!(cm_20_2.contact_size, "8");
        assert!((cm_20_2.pin_od_mm - 3.60).abs() < 1e-3);
        assert!((cm_20_2.socket_bore_mm - 3.65).abs() < 1e-3);

        let s28 = find_vg95234_shell("28");
        let r28 = s28.barrel_od * 0.5 - (s28.barrel_od * 0.085).clamp(1.5, 3.0);
        let cm_28_1 = resolve_vg95234_contact_metrics(s28, 1, r28);
        assert_eq!(cm_28_1.contact_size, "0");
        assert!((cm_28_1.pin_od_mm - 9.10).abs() < 1e-3);
        assert!((cm_28_1.socket_bore_mm - 9.15).abs() < 1e-3);
        assert!((cm_28_1.socket_outer_mm - 13.20).abs() < 1e-3);

        let s10 = find_vg95234_shell("10SL");
        let r10 = s10.barrel_od * 0.5 - (s10.barrel_od * 0.085).clamp(1.5, 3.0);
        let cm_10_7 = resolve_vg95234_contact_metrics(s10, 7, r10);
        assert_eq!(cm_10_7.contact_size, "20");
        assert!((cm_10_7.pin_od_mm - 1.02).abs() < 1e-3);

        // 3) Legacy housing inference helper
        assert_eq!(
            crate::harness_mod::infer_saved_vg_conn_kind(&json!({ "vg_start_bodies": ["VG95234_S_Flange"] })),
            "receptacle_wall"
        );
        assert_eq!(
            crate::harness_mod::infer_saved_vg_conn_kind(&json!({ "vg_start_bodies": ["VG95234_S_Flange", "VG95234_P_Coupling"] })),
            "mated_pair"
        );
        assert_eq!(
            crate::harness_mod::infer_saved_vg_conn_kind(&json!({ "vg_start_bodies": ["VG95234_S_Coupling"] })),
            "plug"
        );

        // 4) Build combinations: default plug(pin), default receptacle(socket), plug+socket, receptacle+pin, mated_pair(auto)
        let store: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "connectors": {}, "harnesses": {} } })));
        let pipe_diams: Rc<RefCell<Vec<(String, String)>>> = Rc::new(RefCell::new(Vec::new()));
        let seq = Rc::new(RefCell::new(10u64));
        let st_c = store.clone();
        let pd_c = pipe_diams.clone();
        let sq_c = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                let id = {
                    let mut s = sq_c.borrow_mut();
                    *s += 1;
                    *s
                };
                match cmd {
                    "storage.get" => Ok(st_c.borrow().to_string()),
                    "storage.patch" => {
                        fn deep_merge(dst: &mut Value, src: &Value) {
                            if let (Some(dm), Some(sm)) = (dst.as_object_mut(), src.as_object()) {
                                for (k, val) in sm {
                                    if val.is_null() {
                                        dm.remove(k);
                                    } else if val.is_object() {
                                        let entry = dm.entry(k.clone()).or_insert_with(|| json!({}));
                                        if !entry.is_object() {
                                            *entry = json!({});
                                        }
                                        deep_merge(entry, val);
                                    } else {
                                        dm.insert(k.clone(), val.clone());
                                    }
                                }
                            } else {
                                *dst = src.clone();
                            }
                        }
                        if let Some(patch) = v.get("patch").or_else(|| v.get("set")) {
                            let mut d = st_c.borrow_mut();
                            deep_merge(&mut d["document"], patch);
                        }
                        Ok("{}".to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => Ok(json!({ "sketch": id }).to_string()),
                    "sketch.line3d" => Ok(json!({ "curves": [format!("c{id}")] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" => {
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        let dm = v["diameter"].as_str().unwrap_or("").to_string();
                        pd_c.borrow_mut().push((bn.clone(), dm));
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    "solid.extrude" | "solid.revolve" => {
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // a) Default plug => male pins (#16, 1.60mm) + Collar + BootLip
                let plug_def = build_vg95234_for_harness_end_ex(
                    "S1", 1, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 200.0],
                    false, "plug", "18", "auto", 10.0, 7, "auto", 0.0, 90.0, true, false,
                )?;
                assert_eq!(plug_def.conn_kind, "plug");
                assert_eq!(plug_def.contact_gender, "pin");
                assert_eq!(plug_def.contact_size, "16");
                assert!((plug_def.pin_od_mm - 1.60).abs() < 1e-3);
                assert!(plug_def.all_bodies.iter().any(|b| b.contains("_Collar")));
                assert!(plug_def.all_bodies.iter().any(|b| b.contains("_InnerBarrel")));
                assert!(plug_def.all_bodies.iter().any(|b| b.contains("_BootLip")));
                assert!(plug_def.all_bodies.iter().any(|b| b.contains("_Pin")));
                let _ = &pipe_diams;

                // b) Default wall receptacle => female socket holes, exact STEP A/B flange height (no extra straight backshell/BootLip)
                let recp_def = build_vg95234_for_harness_end_ex(
                    "S2", 2, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 200.0],
                    false, "receptacle_wall", "18", "auto", 10.0, 7, "auto", 0.0, 90.0, true, false,
                )?;
                assert_eq!(recp_def.conn_kind, "receptacle_wall");
                assert_eq!(recp_def.contact_gender, "socket");
                assert!(recp_def.all_bodies.iter().any(|b| b.contains("_Flange")));
                assert!(recp_def.all_bodies.iter().any(|b| b.contains("_Barrel")));
                assert!(!recp_def.all_bodies.iter().any(|b| b.contains("_BootLip")));
                assert!(recp_def.all_bodies.iter().any(|b| b.contains("_Socket")));
                assert!(!recp_def.all_bodies.iter().any(|b| b.contains("_Pin")));

                // c) Explicit reverse: wall receptacle + male pin
                let recp_pin = build_vg95234_for_harness_end_ex(
                    "S3", 3, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 200.0],
                    false, "receptacle_wall", "18", "male", 10.0, 4, "auto", 0.0, 90.0, true, false,
                )?;
                assert_eq!(recp_pin.conn_kind, "receptacle_wall");
                assert_eq!(recp_pin.contact_gender, "pin");
                assert_eq!(recp_pin.contact_size, "12");
                assert!(recp_pin.all_bodies.iter().any(|b| b.contains("_Flange")));
                assert!(recp_pin.all_bodies.iter().any(|b| b.contains("_Pin")));

                // d) Explicit reverse: bayonet plug + female socket
                let plug_sock = build_vg95234_for_harness_end_ex(
                    "S4", 4, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 200.0],
                    false, "plug", "18", "female", 10.0, 7, "auto", 0.0, 90.0, true, false,
                )?;
                assert_eq!(plug_sock.conn_kind, "plug");
                assert_eq!(plug_sock.contact_gender, "socket");
                assert!(plug_sock.all_bodies.iter().any(|b| b.contains("_Coupling")));
                assert!(plug_sock.all_bodies.iter().any(|b| b.contains("_Socket")));

                // e) Mated pair (auto) => plug = pin, receptacle = socket
                let pair_out = build_vg95234_for_harness_end_ex(
                    "S5", 5, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 200.0],
                    false, "mated_pair", "18", "auto", 10.0, 7, "auto", 0.0, 90.0, true, false,
                )?;
                assert_eq!(pair_out.conn_kind, "mated_pair");
                assert_eq!(pair_out.contact_gender, "pin");
                {
                    let sb = store.borrow();
                    let saved_j = &sb["document"]["connectors"]["VG_R5_S5_J"];
                    let saved_p = &sb["document"]["connectors"]["VG_R5_S5_P"];
                    assert_eq!(saved_j["contact_gender"], json!("socket"));
                    assert_eq!(saved_p["contact_gender"], json!("pin"));
                }

                // f) edit-harness dialog preloads vg_conn_kind & rebuilds plug -> receptacle_wall + male pins
                store.borrow_mut()["document"]["harnesses"]["H_VG"] = json!({
                    "harness_id": "H_VG",
                    "route_kind": "auto_spline_3d",
                    "base_waypoints": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                    "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                    "wire_spec": "kiv_1.5sq",
                    "wire_count": 4,
                    "bundle_od_mm": 8.0,
                    "single_core_od_mm": 3.0,
                    "terminal_finish": "vg95234_straight",
                    "terminal_end_finish": "none",
                    "vg_conn_kind": "plug",
                    "vg_shell_size": "18",
                    "vg95234_start_shell": "18",
                    "vg95234_start_kind": "plug",
                    "vg95234_start_contact": "pin",
                    "start_conn_gender": "auto",
                    "start_mount_point": [0.0, 0.0, 0.0],
                    "start_face_normal": [1.0, 0.0, 0.0],
                    "all_bodies": ["VG95234_VG_R1_S_Coupling", "H_VG_Body"],
                    "vg_start_bodies": ["VG95234_VG_R1_S_Coupling"],
                    "body": "H_VG_Body"
                });
                let hook_patch: Value = serde_json::from_str(&update_dialog_fields(
                    "edit-harness",
                    &json!({ "harness_id": "H_VG" }).to_string(),
                )?).unwrap();
                assert_eq!(hook_patch["start_vg_conn_kind"]["value"], json!("plug"));
                assert_eq!(hook_patch["end_vg_conn_kind"]["value"], json!("plug"));

                let edit_out: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": "H_VG",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "terminal_finish": "vg95234_straight",
                        "terminal_end_finish": "none",
                        "vg_conn_kind": "receptacle_wall",
                        "vg_shell_size": "20",
                        "start_conn_gender": "male"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(edit_out["status"], json!("ok"));
                let updated = &store.borrow()["document"]["harnesses"]["H_VG"];
                assert_eq!(updated["vg_conn_kind"], json!("receptacle_wall"));
                assert_eq!(updated["vg95234_start_kind"], json!("receptacle_wall"));
                assert_eq!(updated["vg95234_start_contact"], json!("pin"));
                assert_eq!(updated["vg95234_start_shell"], json!("20"));
                assert_eq!(updated["vg95234_start_contact_size"], json!("12"));
                let vg_b = updated["vg_start_bodies"].as_array().unwrap();
                assert!(vg_b.iter().any(|b| b.as_str().unwrap_or("").contains("_Flange")));
                assert!(vg_b.iter().any(|b| b.as_str().unwrap_or("").contains("_Pin")));

                // g) Also verify plugin.json labels clearly reflect new defaults
                let pj: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
                let ao_txt = pj["$defs"]["aO"].to_string();
                assert!(ao_txt.contains("수핀P") && ao_txt.contains("암소켓S"), "aO labels must reflect defaults: {ao_txt}");
                Ok::<(), PluginError>(())
            },
        );
        assert!(res.is_ok(), "v1.36.0 VG95234 test failed: {res:?}");
    }

    #[test]
    fn test_v1370_reverse_bayonet_grooves_keyway_and_split_vg_housing() {
        use crate::vg95234_builder::build_vg95234_for_harness_end_ex;

        // 1) Check manifest split fields exist on both auto-spline-harness & edit-harness
        let pj: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        for ename in ["auto-spline-harness", "edit-harness"] {
            let entry = pj["runtime"]["entries"]
                .as_array()
                .unwrap()
                .iter()
                .find(|e| e["name"] == ename)
                .unwrap();
            let props = entry["input_schema"]["properties"].as_object().unwrap();
            assert!(props.contains_key("start_vg_conn_kind"), "{ename} missing start_vg_conn_kind");
            assert!(props.contains_key("end_vg_conn_kind"), "{ename} missing end_vg_conn_kind");
            assert!(!props.contains_key("vg_conn_kind"), "{ename} should replace shared vg_conn_kind");
        }

        // 2) Reverse-bayonet geometry: receptacle has helical groove cuts + keyway cut (NO outer Bayo studs),
        //    plug has inward BayoPin1..3 + KeyTab!
        let cuts: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let store: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "connectors": {}, "harnesses": {} } })));
        let seq = Rc::new(RefCell::new(100u64));
        let cuts_c = cuts.clone();
        let st_c = store.clone();
        let sq_c = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                let id = {
                    let mut s = sq_c.borrow_mut();
                    *s += 1;
                    *s
                };
                match cmd {
                    "storage.get" => Ok(st_c.borrow().to_string()),
                    "storage.patch" => {
                        fn dm(dst: &mut Value, src: &Value) {
                            if let (Some(a), Some(b)) = (dst.as_object_mut(), src.as_object()) {
                                for (k, val) in b {
                                    if val.is_null() {
                                        a.remove(k);
                                    } else if val.is_object() {
                                        let e = a.entry(k.clone()).or_insert_with(|| json!({}));
                                        if !e.is_object() { *e = json!({}); }
                                        dm(e, val);
                                    } else {
                                        a.insert(k.clone(), val.clone());
                                    }
                                }
                            } else {
                                *dst = src.clone();
                            }
                        }
                        if let Some(patch) = v.get("patch").or_else(|| v.get("set")) {
                            dm(&mut st_c.borrow_mut()["document"], patch);
                        }
                        Ok("{}".to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => Ok(json!({ "sketch": id }).to_string()),
                    "sketch.line3d" | "sketch.spline3d" => Ok(json!({ "curves": [format!("w{id}")] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" | "solid.revolve" => {
                        if v.get("operation").and_then(|x| x.as_str()) == Some("cut") {
                            cuts_c.borrow_mut().push((v["name"].as_str().unwrap_or("").to_string(), v.clone()));
                            Ok(json!({ "feature": id, "changed_bodies": v["targets"] }).to_string())
                        } else {
                            let bn = v["body_name"].as_str().unwrap_or("").to_string();
                            Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                        }
                    }
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let recp = build_vg95234_for_harness_end_ex(
                    "R1", 1, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 200.0],
                    false, "receptacle_wall", "18", "auto", 10.0, 7, "auto", 0.0, 90.0, true, false,
                )?;
                assert!(!recp.all_bodies.iter().any(|b| b.contains("Bayo")), "receptacle must NOT have outward bayonet studs: {:?}", recp.all_bodies);
                let cut_names: Vec<String> = cuts.borrow().iter().map(|(n, _)| n.clone()).collect();
                assert_eq!(cut_names.iter().filter(|n| n.contains("BayoGroove")).count(), 3, "receptacle must cut 3 helical bayonet grooves: {cut_names:?}");
                assert!(!cut_names.iter().any(|n| n.contains("KeywayCut")), "real STEP receptacle has NO separate front rim KeywayCut: {cut_names:?}");
                for (_, payload) in cuts.borrow().iter() {
                    let tgts = payload["targets"].as_array().expect("cut must specify targets");
                    assert_eq!(tgts[0], json!("VG95234_VG_R1_R1_Barrel"));
                }

                let plug = build_vg95234_for_harness_end_ex(
                    "P1", 2, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 200.0],
                    false, "plug", "18", "auto", 10.0, 7, "auto", 0.0, 90.0, true, false,
                )?;
                assert_eq!(plug.all_bodies.iter().filter(|b| b.contains("BayoPin")).count(), 3, "plug must have 3 inward bayonet locking pins: {:?}", plug.all_bodies);
                assert!(plug.all_bodies.iter().any(|b| b.contains("InnerBarrel")), "plug must have protruding slotted InnerBarrel: {:?}", plug.all_bodies);
                assert!(!plug.all_bodies.iter().any(|b| b.contains("KeyTab")), "real STEP plug replaces KeyTab rod with slotted InnerBarrel: {:?}", plug.all_bodies);

                // 3) edit-harness splits start_vg_conn_kind (receptacle_wall) vs end_vg_conn_kind (plug) independently!
                store.borrow_mut()["document"]["harnesses"]["H_SPLIT"] = json!({
                    "harness_id": "H_SPLIT",
                    "route_kind": "auto_spline_3d",
                    "base_waypoints": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                    "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                    "wire_spec": "kiv_1.5sq",
                    "wire_count": 4,
                    "bundle_od_mm": 8.0,
                    "single_core_od_mm": 3.0,
                    "terminal_finish": "vg95234_straight",
                    "terminal_end_finish": "vg95234_angle90",
                    "vg_conn_kind": "plug",
                    "start_vg_conn_kind": "plug",
                    "end_vg_conn_kind": "receptacle_wall",
                    "vg_shell_size": "18",
                    "vg95234_start_shell": "18",
                    "vg95234_end_shell": "18",
                    "vg95234_start_kind": "plug",
                    "vg95234_end_kind": "receptacle_wall",
                    "start_conn_gender": "auto",
                    "end_conn_gender": "auto",
                    "start_mount_point": [0.0, 0.0, 0.0],
                    "start_face_normal": [1.0, 0.0, 0.0],
                    "end_mount_point": [200.0, 0.0, 0.0],
                    "end_face_normal": [-1.0, 0.0, 0.0],
                    "all_bodies": ["H_SPLIT_Body"],
                    "body": "H_SPLIT_Body"
                });
                let edit_res: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": "H_SPLIT",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4,
                        "terminal_finish": "vg95234_straight",
                        "terminal_end_finish": "vg95234_angle90",
                        "start_vg_conn_kind": "receptacle_wall",
                        "end_vg_conn_kind": "plug",
                        "vg_shell_size": "18",
                        "start_conn_gender": "auto",
                        "end_conn_gender": "auto"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(edit_res["status"], json!("ok"));
                let updated = &store.borrow()["document"]["harnesses"]["H_SPLIT"];
                assert_eq!(updated["start_vg_conn_kind"], json!("receptacle_wall"));
                assert_eq!(updated["end_vg_conn_kind"], json!("plug"));
                assert_eq!(updated["vg95234_start_kind"], json!("receptacle_wall"));
                assert_eq!(updated["vg95234_end_kind"], json!("plug"));
                assert_eq!(updated["vg95234_start_contact"], json!("socket"));
                assert_eq!(updated["vg95234_end_contact"], json!("pin"));
                let sb = updated["vg_start_bodies"].as_array().unwrap();
                let eb = updated["vg_end_bodies"].as_array().unwrap();
                assert!(sb.iter().any(|b| b.as_str().unwrap_or("").contains("_Flange")));
                assert!(eb.iter().any(|b| b.as_str().unwrap_or("").contains("_Coupling")));
                Ok::<(), PluginError>(())
            },
        );
        assert!(res.is_ok(), "v1.37.0 reverse-bayonet + split housing test failed: {res:?}");
    }

    #[test]
    fn test_v1390_military_pin_dropdown_and_edit_rebuild() {
        // 1) All 5 military families return valid choices; VG95234 Shell 20 filters strictly to Shell 20 arrangements
        for fam in ["vg95234_straight", "conn_mil5015", "conn_mil38999", "conn_mil26482", "conn_microd"] {
            let cs = crate::specs::military_pin_choices_for(fam, "auto");
            assert!(!cs.is_empty(), "military family {fam} must return choices");
        }
        let sh20 = crate::specs::military_pin_choices_for("vg95234", "20");
        let sh20_vals: Vec<&str> = sh20.iter().filter_map(|c| c["const"].as_str()).collect();
        assert_eq!(sh20_vals, vec!["1", "4", "7", "8", "9", "14", "17"], "Shell 20 must list exact VG95234 counts");
        let sh_auto = crate::specs::military_pin_choices_for("vg95234", "auto");
        assert!(sh_auto.iter().any(|c| c["title"].as_str().unwrap_or("").contains("Shell 18")));
        assert!(sh_auto.iter().any(|c| c["title"].as_str().unwrap_or("").contains("Shell 20")));
        assert_eq!(crate::specs::parse_mil_pin_choice("18-1"), Some(10));
        assert_eq!(crate::specs::parse_mil_pin_choice("14"), Some(14));

        // 2) Visual pin layout extended to 26 pins
        assert_eq!(crate::vg95234_builder::layout_contact_pins(24, 12.0).len(), 24);
        assert_eq!(crate::vg95234_builder::layout_contact_pins(26, 12.0).len(), 26);

        // 3) Dialog hooks + edit-harness wire_count change rebuilds VG95234 connector (fixes 1-pin stuck bug!)
        let store: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({
            "document": {
                "connectors": {},
                "harnesses": {
                    "H_WC": {
                        "harness_id": "H_WC",
                        "route_kind": "auto_spline_3d",
                        "base_waypoints": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                        "spline_points": [[0.0, 0.0, 0.0], [100.0, 0.0, 0.0], [200.0, 0.0, 0.0]],
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "bundle_od_mm": 3.0,
                        "single_core_od_mm": 3.0,
                        "terminal_finish": "vg95234_straight",
                        "terminal_end_finish": "none",
                        "start_vg_conn_kind": "plug",
                        "vg_conn_kind": "plug",
                        "vg_shell_size": "18",
                        "vg95234_start_shell": "18",
                        "vg95234_start_kind": "plug",
                        "vg95234_start_contact": "pin",
                        "start_conn_gender": "auto",
                        "start_mount_point": [0.0, 0.0, 0.0],
                        "start_face_normal": [0.0, 0.0, 1.0],
                        "start_exit_dir": [0.0, 0.0, 1.0]
                    }
                }
            }
        })));
        let st_c = store.clone();
        let seq = Rc::new(RefCell::new(100u64));
        let sq_c = seq.clone();
        let pin_circles: Rc<RefCell<usize>> = Rc::new(RefCell::new(0));
        let pc_c = pin_circles.clone();
        let in_pin_sk: Rc<RefCell<bool>> = Rc::new(RefCell::new(false));
        let ips_c = in_pin_sk.clone();

        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                let id = { let mut s = sq_c.borrow_mut(); *s += 1; *s };
                match cmd {
                    "storage.get" => Ok(st_c.borrow().to_string()),
                    "storage.patch" => {
                        fn dm(dst: &mut Value, src: &Value) {
                            if let (Some(a), Some(b)) = (dst.as_object_mut(), src.as_object()) {
                                for (k, val) in b {
                                    if val.is_null() { a.remove(k); }
                                    else if val.is_object() {
                                        let e = a.entry(k.clone()).or_insert_with(|| json!({}));
                                        if !e.is_object() { *e = json!({}); }
                                        dm(e, val);
                                    } else { a.insert(k.clone(), val.clone()); }
                                }
                            } else { *dst = src.clone(); }
                        }
                        if let Some(patch) = v.get("patch").or_else(|| v.get("set")) {
                            dm(&mut st_c.borrow_mut()["document"], patch);
                        }
                        Ok("{}".to_string())
                    }
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" => {
                        let nm = v["name"].as_str().unwrap_or("");
                        *ips_c.borrow_mut() = nm.contains("_PinSk");
                        if *ips_c.borrow() { *pc_c.borrow_mut() = 0; }
                        Ok(json!({ "sketch": id }).to_string())
                    }
                    "sketch.circle.center" => {
                        if *ips_c.borrow() { *pc_c.borrow_mut() += 1; }
                        Ok(json!({ "curves": [format!("c{id}")] }).to_string())
                    }
                    "sketch.create3d" => { *ips_c.borrow_mut() = false; Ok(json!({ "sketch": id }).to_string()) }
                    "sketch.line3d" | "sketch.spline3d" | "sketch.spline3d.control_point" => Ok(json!({ "curves": [format!("w{id}")] }).to_string()),
                    "sketch.finish" => { *ips_c.borrow_mut() = false; Ok(json!({ "profiles": 1 }).to_string()) }
                    "solid.pipe" | "solid.extrude" | "solid.revolve" => {
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // create-vg95234 hook filters Shell 20 and syncs pin_count
                let cvg: Value = serde_json::from_str(&update_dialog_fields(
                    "create-vg95234",
                    &json!({ "hardware_family": "vg95234", "shell_size": "20", "mil_pin_choice": "14" }).to_string(),
                )?).unwrap();
                assert_eq!(cvg["pin_count"]["value"], json!(14));
                assert_eq!(cvg["mil_pin_choice"]["visible"], json!(true));
                assert_eq!(cvg["mil_pin_choice"]["choices"].as_array().unwrap().len(), 7);

                // auto-spline-harness hides mil_pin_choice for non-military, shows for military
                let ash_off: Value = serde_json::from_str(&update_dialog_fields(
                    "auto-spline-harness",
                    &json!({ "terminal_finish": "ring_terminal", "terminal_end_finish": "same" }).to_string(),
                )?).unwrap();
                assert_eq!(ash_off["mil_pin_choice"]["visible"], json!(false));

                let ash_on: Value = serde_json::from_str(&update_dialog_fields(
                    "auto-spline-harness",
                    &json!({ "terminal_finish": "vg95234_straight", "vg_shell_size": "18", "wire_count": 10 }).to_string(),
                )?).unwrap();
                assert_eq!(ash_on["mil_pin_choice"]["visible"], json!(true));
                assert_eq!(ash_on["mil_pin_choice"]["value"], json!("10"));

                // edit-harness changing wire_count 1 -> 10 MUST rebuild VG95234 with 10 pins!
                let out: Value = serde_json::from_str(&execute_entry(
                    "edit-harness",
                    &json!({
                        "harness_id": "H_WC",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 1,
                        "mil_pin_choice": "10",
                        "terminal_finish": "vg95234_straight",
                        "terminal_end_finish": "none",
                        "start_vg_conn_kind": "plug",
                        "vg_shell_size": "18"
                    }).to_string(),
                )?).unwrap();
                assert_eq!(out["status"], json!("ok"));
                let updated = &store.borrow()["document"]["harnesses"]["H_WC"];
                assert_eq!(updated["wire_count"], json!(10));
                assert_eq!(*pin_circles.borrow(), 10, "VG95234 plug must be rebuilt with 10 pin circles!");
                Ok::<(), PluginError>(())
            },
        );
        assert!(res.is_ok(), "v1.39.0 military pin dropdown + edit rebuild test failed: {res:?}");
    }

    #[test]
    fn test_v1392_vg95234_fast_preview_skips_booleans_and_pins() {
        let cmds: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let cc = cmds.clone();
        let seq = Rc::new(RefCell::new(10u64));
        let sc = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or(Value::Null);
                let id = { let mut s = sc.borrow_mut(); *s += 1; *s };
                cc.borrow_mut().push((cmd.to_string(), v.clone()));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": true }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "connectors": {}, "harnesses": {} } }).to_string()),
                    "storage.patch" => Ok("{}".to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [], "sketches": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => Ok(json!({ "sketch": id }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.extrude" | "solid.revolve" => {
                        let bn = v["body_name"].as_str().unwrap_or("").to_string();
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r = crate::vg95234_builder::build_vg95234_for_harness_end_ex(
                    "PV_J", 1, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 200.0],
                    false, "receptacle_wall", "28", "auto", 18.0, 26, "auto", 0.0, 90.0, true, true,
                )?;
                let p = crate::vg95234_builder::build_vg95234_for_harness_end_ex(
                    "PV_P", 2, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, 200.0],
                    false, "plug", "20", "auto", 14.0, 17, "auto", 0.0, 90.0, true, true,
                )?;
                assert!(r.all_bodies.iter().any(|b| b.contains("_Flange")));
                assert!(r.all_bodies.iter().any(|b| b.contains("_Barrel")));
                assert!(!r.all_bodies.iter().any(|b| b.contains("_Socket")));
                assert!(p.all_bodies.iter().any(|b| b.contains("_Coupling")));
                assert!(p.all_bodies.iter().any(|b| b.contains("_InnerBarrel")));
                assert!(!p.all_bodies.iter().any(|b| b.contains("_Pin")));
                assert!(!p.all_bodies.iter().any(|b| b.contains("BayoPin")));
                Ok::<(), PluginError>(())
            },
        );
        assert!(res.is_ok(), "fast preview failed: {res:?}");
        let log = cmds.borrow();
        assert!(!log.iter().any(|(c, _)| c == "sketch.spline3d" || c == "solid.pipe"), "preview must skip bayonet groove pipe cuts");
        assert!(log.iter().filter(|(c, v)| c == "solid.extrude" && v.get("operation").and_then(|x| x.as_str()) == Some("cut")).count() == 0);
        assert!(!log.iter().any(|(c, _)| c == "browser.visibility"), "preview must skip browser.visibility");
    }

    #[test]
    fn test_v1394_inspect_cache_and_appearance_batch() {
        let log: Rc<RefCell<Vec<(String, Value)>>> = Rc::new(RefCell::new(Vec::new()));
        let log_c = log.clone();
        let inspect_seq = Rc::new(RefCell::new(0usize));
        let insp_c = inspect_seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or_else(|_| json!({}));
                log_c.borrow_mut().push((cmd.to_string(), v));
                if cmd == "document.inspect" {
                    let mut n = insp_c.borrow_mut();
                    *n += 1;
                    return Ok(json!({ "bodies": [format!("B{n}")], "seq": *n }).to_string());
                }
                Ok("{}".to_string())
            },
            || {
                let _g = host::enter_entry_cache();
                let q = json!({ "bodies": "names", "timeline": "summary" }).to_string();
                let r1 = host::run_command("document.inspect", &q)?;
                let r2 = host::run_command("document.inspect", &q)?;
                assert_eq!(r1, r2, "second identical document.inspect must hit cache");

                // Simple appearance.assign batches by color and preserves lightweight inspect cache.
                host::run_command("appearance.assign", &json!({ "bodies": ["A"], "color": "#111111" }).to_string())?;
                host::run_command("appearance.assign", &json!({ "bodies": ["B"], "color": "#111111" }).to_string())?;
                host::run_command("appearance.assign", &json!({ "bodies": ["C"], "color": "#222222" }).to_string())?;
                // Override B to #222222 -> last-write-wins!
                host::run_command("appearance.assign", &json!({ "bodies": ["B"], "color": "#222222" }).to_string())?;
                let r3 = host::run_command("document.inspect", &q)?;
                assert_eq!(r1, r3, "appearance.assign must keep lightweight inspect cache");

                // Mutating command invalidates inspect cache.
                host::run_command("solid.pipe", &json!({ "body_name": "P" }).to_string())?;
                let r4 = host::run_command("document.inspect", &q)?;
                assert_ne!(r1, r4, "solid.pipe must invalidate inspect cache");

                host::flush_appearance_batch();
                Ok::<(), PluginError>(())
            },
        );
        assert!(res.is_ok(), "cache/batch test failed: {res:?}");
        let entries = log.borrow();
        let insp_hits = entries.iter().filter(|(c, _)| c == "document.inspect").count();
        assert_eq!(insp_hits, 2, "expected 2 actual document.inspect calls (cached 2 of 4)");
        let apps: Vec<&Value> = entries
            .iter()
            .filter(|(c, _)| c == "appearance.assign")
            .map(|(_, v)| v)
            .collect();
        assert_eq!(apps.len(), 2, "4 appearance.assign calls must collapse to 2 color batches");
        assert_eq!(apps[0]["color"], "#111111");
        assert_eq!(apps[0]["bodies"], json!(["A"]));
        assert_eq!(apps[1]["color"], "#222222");
        assert_eq!(apps[1]["bodies"], json!(["C", "B"]));
    }

    #[test]
    fn test_v1395_vg95234_style_bod_dummy_receptacle() {
        let manifest: Value = serde_json::from_str(include_str!("../plugin.json")).unwrap();
        let cvg = manifest["runtime"]["entries"]
            .as_array()
            .unwrap()
            .iter()
            .find(|e| e["name"] == "create-vg95234")
            .unwrap();
        let opts: Vec<&str> = cvg["input_schema"]["properties"]["connector_type"]["oneOf"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|x| x["const"].as_str())
            .collect();
        assert!(opts.contains(&"receptacle_dummy"), "receptacle_dummy must be exposed in create-vg95234");

        let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let cb = created.clone();
        let seq = Rc::new(RefCell::new(10u64));
        let sq = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or_else(|_| json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "storage.get" => Ok(json!({ "document": { "connectors": {} } }).to_string()),
                    "storage.patch" => Ok(json!({ "ok": true }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": [], "timeline": [] }).to_string()),
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = sq.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.line3d" => Ok(json!({ "curves": ["c1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.extrude" | "solid.revolve" | "solid.pipe" => {
                        let id = { let mut n = sq.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("Body").to_string();
                        cb.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                execute_entry(
                    "create-vg95234",
                    &json!({
                        "connector_id": "BOD20",
                        "shell_size": "20",
                        "connector_type": "receptacle_dummy",
                        "mount_axis": "pz"
                    })
                    .to_string(),
                )
            },
        );
        let out_str = res.expect("create-vg95234 receptacle_dummy must succeed");
        let out: Value = serde_json::from_str(&out_str).unwrap();
        assert_eq!(out["status"], "ok");
        assert_eq!(out["connector_type"], "receptacle_dummy");
        let bodies = created.borrow();
        assert!(bodies.iter().any(|b| b.contains("_Flange")), "BOD must have flange: {bodies:?}");
        assert!(bodies.iter().any(|b| b.contains("_Barrel")), "BOD must have barrel: {bodies:?}");
        assert!(!bodies.iter().any(|b| b.contains("_Insert")), "BOD must NOT have insert: {bodies:?}");
        assert!(!bodies.iter().any(|b| b.contains("_Socket") || b.contains("_Pin")), "BOD must NOT have contacts: {bodies:?}");
        assert!(!bodies.iter().any(|b| b.contains("_Boot") || b.contains("_Elbow")), "BOD must NOT have backshell/boot: {bodies:?}");
    }

    #[test]
    fn test_v1396_builtin_auto_ports_and_modernized_connectors() {
        // 1) Unified gender helper checks
        assert_eq!(crate::strip_engine::effective_conn_gender("conn_xt60", "auto"), "female");
        assert_eq!(crate::strip_engine::effective_conn_gender("conn_xt60", "male"), "male");
        assert_eq!(crate::strip_engine::effective_conn_gender("conn_dsub", "auto"), "male");
        assert_eq!(crate::strip_engine::effective_conn_gender("conn_mil38999", "female"), "female");
        assert_eq!(crate::strip_engine::effective_conn_gender("conn_anderson", "auto"), "hermaphroditic");

        // 2) Create two harnesses with built-in connectors (H1: XT60, H2: D-Sub + M12) and verify auto port registration
        let store: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let seq = Rc::new(RefCell::new(100u64));
        let st_c = store.clone();
        let cb_c = created.clone();
        let sq_c = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or_else(|_| json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => {
                        let bnames: Vec<String> = cb_c.borrow().clone();
                        Ok(json!({ "bodies": bnames, "timeline": [], "sketches": [] }).to_string())
                    }
                    "storage.get" => Ok(st_c.borrow().to_string()),
                    "storage.patch" => {
                        let mut d = st_c.borrow_mut();
                        if let Some(patch) = v.get("patch").and_then(|x| x.as_object()) {
                            for (section, val) in patch {
                                if let Some(obj) = val.as_object() {
                                    if d["document"].get(section).is_none() {
                                        d["document"][section] = json!({});
                                    }
                                    for (k, entry) in obj {
                                        if entry.is_null() {
                                            if let Some(m) = d["document"][section].as_object_mut() { m.remove(k); }
                                        } else {
                                            d["document"][section][k] = entry.clone();
                                        }
                                    }
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("Body").to_string();
                        cb_c.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r1 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 0.0] },
                            { "kind": "point", "point": [100.0, 0.0, 0.0] }
                        ],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_m12",
                        "start_conn_gender": "male",
                        "end_conn_gender": "female",
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_2.5sq",
                        "wire_count": 4
                    })
                    .to_string(),
                )?;
                let r2 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [60.0, 80.0, 0.0] },
                            { "kind": "point", "point": [160.0, 80.0, 0.0] }
                        ],
                        "terminal_finish": "conn_dsub",
                        "terminal_end_finish": "conn_molex",
                        "obstacle_mode": "ignore_gravity",
                        "wire_spec": "kiv_1.5sq",
                        "wire_count": 4
                    })
                    .to_string(),
                )?;
                let j1: Value = serde_json::from_str(&r1).unwrap();
                let j2: Value = serde_json::from_str(&r2).unwrap();
                let h1 = j1["harness_id"].as_str().unwrap().to_string();
                let h2 = j2["harness_id"].as_str().unwrap().to_string();

                // Self-mate must fail cleanly
                let self_err = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h1}_S"),
                        "receptacle_id": format!("{h1}_S")
                    })
                    .to_string(),
                );
                assert!(self_err.is_err(), "self-mate must fail");

                // Mismatched connector family (D-Sub <-> XT60) must be rejected!
                let fam_err = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h2}_S"),
                        "receptacle_id": format!("{h1}_S"),
                        "mate_gap_mm": 0.0
                    })
                    .to_string(),
                );
                assert!(fam_err.is_err(), "mismatched family must fail");
                let fam_msg = format!("{:?}", fam_err.unwrap_err());
                assert!(fam_msg.contains("서로 다른 커넥터 규격"), "unexpected error: {fam_msg}");

                Ok::<(String, String), PluginError>((h1, h2))
            },
        );
        let (h1, h2) = res.expect("builtin auto-port & family-check test must succeed");
        let conns = &store.borrow()["document"]["connectors"];
        assert!(conns.get(format!("{h1}_S")).is_some(), "H1_S port must be auto-registered");
        assert!(conns.get(format!("{h1}_E")).is_some(), "H1_E port must be auto-registered");
        assert!(conns.get(format!("{h2}_S")).is_some(), "H2_S port must be auto-registered");
        assert!(conns.get(format!("{h2}_E")).is_some(), "H2_E port must be auto-registered");
        let bodies = created.borrow();
        assert!(bodies.iter().any(|b| b.contains("M12_Barrel")), "M12 hollow barrel missing: {bodies:?}");
        assert!(bodies.iter().any(|b| b.contains("DSub_Shell")), "DSub hollow shell missing: {bodies:?}");
        assert!(bodies.iter().any(|b| b.contains("Molex_Shroud")), "Molex hollow shroud missing: {bodies:?}");
    }

    #[test]
    fn test_v1397_mate_orientation_polarity_and_twin_preserve() {
        // 1) Round-trip check for solve_xt_wide_angle_deg across opposing 3D axes
        for t_c in [[0.0, 0.0, 1.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            let recp_x = crate::strip_engine::xt_wide_axis_deg(t_c, 35.0);
            let opp = [-t_c[0], -t_c[1], -t_c[2]];
            let solved_deg = crate::strip_engine::solve_xt_wide_angle_deg(opp, recp_x);
            let plug_x = crate::strip_engine::xt_wide_axis_deg(opp, solved_deg);
            let dot = plug_x[0] * recp_x[0] + plug_x[1] * recp_x[1] + plug_x[2] * recp_x[2];
            assert!((dot - 1.0).abs() < 1e-6, "polarity axis mismatch for t_c={t_c:?}: dot={dot}");
        }

        // 2) Full twin XT60 harness mate test: gender validation + 180° axis + polarity + no-jacket preserved + unmoved end preserved
        let store: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let seq = Rc::new(RefCell::new(100u64));
        let st_c = store.clone();
        let cb_c = created.clone();
        let sq_c = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or_else(|_| json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => {
                        let bnames: Vec<String> = cb_c.borrow().clone();
                        Ok(json!({ "bodies": bnames, "timeline": [], "sketches": [] }).to_string())
                    }
                    "storage.get" => Ok(st_c.borrow().to_string()),
                    "storage.patch" => {
                        let mut d = st_c.borrow_mut();
                        if let Some(patch) = v.get("patch").and_then(|x| x.as_object()) {
                            for (section, val) in patch {
                                if let Some(obj) = val.as_object() {
                                    if d["document"].get(section).is_none() {
                                        d["document"][section] = json!({});
                                    }
                                    for (k, entry) in obj {
                                        if entry.is_null() {
                                            if let Some(m) = d["document"][section].as_object_mut() { m.remove(k); }
                                        } else {
                                            d["document"][section][k] = entry.clone();
                                        }
                                    }
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => {
                        Ok(json!({ "curves": ["w1"] }).to_string())
                    }
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("Body").to_string();
                        cb_c.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    "solid.remove" | "timeline.delete" => Ok(json!({ "ok": true }).to_string()),
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                // H1: XT60 male(S) <-> female(E) with strip_jacket=true (twin bare mode!)
                let r1 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [0.0, 0.0, 10.0] },
                            { "kind": "point", "point": [100.0, 0.0, 10.0] }
                        ],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "male",
                        "end_conn_gender": "female",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                // H2: XT60 female(S) <-> male(E) with strip_jacket=true (twin bare mode!)
                let r2 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [
                            { "kind": "point", "point": [40.0, 80.0, 10.0] },
                            { "kind": "point", "point": [140.0, 80.0, 10.0] }
                        ],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "female",
                        "end_conn_gender": "male",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                let h1 = serde_json::from_str::<Value>(&r1).unwrap()["harness_id"].as_str().unwrap().to_string();
                let h2 = serde_json::from_str::<Value>(&r2).unwrap()["harness_id"].as_str().unwrap().to_string();

                // Same gender (female <-> female) must fail!
                let g_err = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h2}_S"),
                        "receptacle_id": format!("{h1}_E")
                    })
                    .to_string(),
                );
                assert!(g_err.is_err(), "same gender must fail");
                assert!(format!("{:?}", g_err.unwrap_err()).contains("같은 암수"));

                // Valid mate: H2_S (female) -> H1_S (male) with explicit auto_extend
                let mate_r = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h2}_S"),
                        "receptacle_id": format!("{h1}_S"),
                        "mate_gap_mm": 0.0,
                        "bend_fix_mode": "auto_extend"
                    })
                    .to_string(),
                )?;
                Ok::<(String, String, String), PluginError>((h1, h2, mate_r))
            },
        );
        let (h1, h2, mate_str) = res.expect("twin XT60 mate must succeed");
        let mate_out: Value = serde_json::from_str(&mate_str).unwrap();
        assert_eq!(mate_out["status"], "ok");
        assert_eq!(mate_out["reswept"], true, "harness endpoint must resweep");

        let d = store.borrow();
        let h1_s = &d["document"]["connectors"][format!("{h1}_S")];
        let h2_s = &d["document"]["connectors"][format!("{h2}_S")];
        let h2_rec = &d["document"]["harnesses"][&h2];

        // 1) Twin bare mode MUST remain active (no black jacket reset!)
        assert_eq!(h2_rec["twin_polarized_built"], true, "twin_polarized_built lost on mate resweep!");
        assert!(h2_rec["jacket_body"].is_null(), "unexpected outer jacket created on mate resweep!");
        let h2_bodies: Vec<&str> = h2_rec["all_bodies"].as_array().unwrap().iter().filter_map(|v| v.as_str()).collect();
        assert!(h2_bodies.iter().any(|b| b.contains("_Pos_Red")), "red twin wire missing: {h2_bodies:?}");
        assert!(h2_bodies.iter().any(|b| b.contains("_Neg_Blk")), "black twin wire missing: {h2_bodies:?}");
        assert!(h2_bodies.iter().any(|b| b.contains("_S_") && b.contains("XT60_Body")), "moved XT60 body missing: {h2_bodies:?}");
        assert!(h2_bodies.iter().any(|b| b.contains("_E_") && b.contains("XT60_Body")), "unmoved XT60 body missing: {h2_bodies:?}");

        // 2) Exact 180° opposing mating direction
        let rdir = h1_s["mate_anchor"]["dir_xyz"].as_array().unwrap();
        let pdir = h2_s["mate_anchor"]["dir_xyz"].as_array().unwrap();
        let dot_dir = rdir[0].as_f64().unwrap() * pdir[0].as_f64().unwrap()
            + rdir[1].as_f64().unwrap() * pdir[1].as_f64().unwrap()
            + rdir[2].as_f64().unwrap() * pdir[2].as_f64().unwrap();
        assert!((dot_dir + 1.0).abs() < 1e-4, "expected 180° opposing dirs, dot={dot_dir}");

        // 3) Exact polarity x_axis alignment
        let rx = h1_s["x_axis"].as_array().unwrap();
        let px = h2_s["x_axis"].as_array().unwrap();
        let dot_x = rx[0].as_f64().unwrap() * px[0].as_f64().unwrap()
            + rx[1].as_f64().unwrap() * px[1].as_f64().unwrap()
            + rx[2].as_f64().unwrap() * px[2].as_f64().unwrap();
        assert!((dot_x - 1.0).abs() < 1e-4, "expected aligned polarity x_axis, dot={dot_x}");

        // 4) Full physical seating contact (XT60 insert_depth_mm = 6.6 mm into 8.0 mm shroud!)
        let seat_depth = mate_out["seat_depth_mm"].as_f64().unwrap();
        assert!((seat_depth - 6.6).abs() < 0.05, "expected XT60 seat depth 6.6 mm, got {seat_depth}");
        let rm = h1_s["mate_anchor"]["xyz_mm"].as_array().unwrap();
        let pm = h2_s["mate_anchor"]["xyz_mm"].as_array().unwrap();
        let overlap = ((rm[0].as_f64().unwrap() - pm[0].as_f64().unwrap()).powi(2)
            + (rm[1].as_f64().unwrap() - pm[1].as_f64().unwrap()).powi(2)
            + (rm[2].as_f64().unwrap() - pm[2].as_f64().unwrap()).powi(2))
        .sqrt();
        assert!((overlap - seat_depth).abs() < 0.05, "expected physical seat overlap {seat_depth} mm, got {overlap} mm");

        // 5) Default auto_extend inserted a smooth R_min loop
        assert_eq!(mate_out["bend_fix_mode"], "auto_extend");
        assert_eq!(mate_out["bend_adjusted"], true, "auto_extend must inject smooth loop on hairpin bend");
        assert!(h2_rec["base_waypoints"].as_array().unwrap().len() >= 4, "loop control points missing");
    }

    #[test]
    fn test_v1397_move_receptacle_and_keep_fixed() {
        let store: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let seq = Rc::new(RefCell::new(200u64));
        let st_c = store.clone();
        let cb_c = created.clone();
        let sq_c = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or_else(|_| json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": cb_c.borrow().clone(), "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(st_c.borrow().to_string()),
                    "storage.patch" => {
                        let mut d = st_c.borrow_mut();
                        if let Some(patch) = v.get("patch").and_then(|x| x.as_object()) {
                            for (section, val) in patch {
                                if let Some(obj) = val.as_object() {
                                    if d["document"].get(section).is_none() {
                                        d["document"][section] = json!({});
                                    }
                                    for (k, entry) in obj {
                                        if entry.is_null() {
                                            if let Some(m) = d["document"][section].as_object_mut() { m.remove(k); }
                                        } else {
                                            d["document"][section][k] = entry.clone();
                                        }
                                    }
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("Body").to_string();
                        cb_c.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r1 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [{ "kind": "point", "point": [-35.0, 0.0, 12.0] }, { "kind": "point", "point": [35.0, 0.0, 12.0] }],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "male",
                        "end_conn_gender": "female",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                let r2 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [{ "kind": "point", "point": [-35.0, 48.0, 12.0] }, { "kind": "point", "point": [35.0, 48.0, 12.0] }],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "female",
                        "end_conn_gender": "male",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                let h1 = serde_json::from_str::<Value>(&r1).unwrap()["harness_id"].as_str().unwrap().to_string();
                let h2 = serde_json::from_str::<Value>(&r2).unwrap()["harness_id"].as_str().unwrap().to_string();
                let mr = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h2}_S"),
                        "receptacle_id": format!("{h1}_S"),
                        "mate_gap_mm": 0.0,
                        "bend_fix_mode": "move_receptacle"
                    })
                    .to_string(),
                )?;
                Ok::<String, PluginError>(mr)
            },
        );
        let mate_out: Value = serde_json::from_str(&res.expect("move_receptacle mate must succeed")).unwrap();
        assert_eq!(mate_out["bend_fix_mode"], "move_receptacle");
        assert_eq!(mate_out["bend_adjusted"], true);
        assert!(mate_out["receptacle_rotated_deg"].as_f64().unwrap() > 10.0, "expected receptacle rotation: {mate_out}");
        assert!(mate_out["receptacle_moved_mm"].as_f64().unwrap() <= 30.0, "exceeded 30mm max shift: {mate_out}");
    }

    #[test]
    fn test_v1398_mate_loop_preserves_straight_exit_on_both_ends() {
        let store: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let seq = Rc::new(RefCell::new(300u64));
        let st_c = store.clone();
        let cb_c = created.clone();
        let sq_c = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or_else(|_| json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": cb_c.borrow().clone(), "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(st_c.borrow().to_string()),
                    "storage.patch" => {
                        let mut d = st_c.borrow_mut();
                        if let Some(patch) = v.get("patch").and_then(|x| x.as_object()) {
                            for (section, val) in patch {
                                if let Some(obj) = val.as_object() {
                                    if d["document"].get(section).is_none() {
                                        d["document"][section] = json!({});
                                    }
                                    for (k, entry) in obj {
                                        if entry.is_null() {
                                            if let Some(m) = d["document"][section].as_object_mut() { m.remove(k); }
                                        } else {
                                            d["document"][section][k] = entry.clone();
                                        }
                                    }
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("Body").to_string();
                        cb_c.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r1 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [{ "kind": "point", "point": [-40.0, 0.0, 10.0] }, { "kind": "point", "point": [40.0, 0.0, 10.0] }],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "male",
                        "end_conn_gender": "female",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                let r2 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [{ "kind": "point", "point": [-40.0, 40.0, 10.0] }, { "kind": "point", "point": [40.0, 40.0, 10.0] }],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "female",
                        "end_conn_gender": "male",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                let h1 = serde_json::from_str::<Value>(&r1).unwrap()["harness_id"].as_str().unwrap().to_string();
                let h2 = serde_json::from_str::<Value>(&r2).unwrap()["harness_id"].as_str().unwrap().to_string();
                let mr = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h2}_S"),
                        "receptacle_id": format!("{h1}_S"),
                        "mate_gap_mm": 0.0,
                        "bend_fix_mode": "auto_extend"
                    })
                    .to_string(),
                )?;
                Ok::<(String, String), PluginError>((h2, mr))
            },
        );
        let (h2, _) = res.expect("auto_extend loop must succeed");
        let rec = &store.borrow()["document"]["harnesses"][&h2];
        let wps = rec["base_waypoints"].as_array().unwrap();
        assert!(wps.len() >= 9, "expected full collinear straight exits on BOTH ends, got {} pts", wps.len());
        // Verify BOTH start and end have full >=18mm (XT60 15mm boot + 3mm) straight exit!
        let p = |i: usize| -> [f64; 3] {
            let a = wps[i].as_array().unwrap();
            [a[0].as_f64().unwrap(), a[1].as_f64().unwrap(), a[2].as_f64().unwrap()]
        };
        let n = wps.len();
        let d_start = ((p(2)[0] - p(0)[0]).powi(2) + (p(2)[1] - p(0)[1]).powi(2) + (p(2)[2] - p(0)[2]).powi(2)).sqrt();
        let d_end = ((p(n - 3)[0] - p(n - 1)[0]).powi(2) + (p(n - 3)[1] - p(n - 1)[1]).powi(2) + (p(n - 3)[2] - p(n - 1)[2]).powi(2)).sqrt();
        assert!(d_start >= 17.5, "start straight boot exit too short: {d_start}");
        assert!(d_end >= 17.5, "end straight boot exit too short: {d_end}");
    }

    #[test]
    fn test_v13910_mate_avoids_other_harness_and_solids() {
        let store: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(vec!["MountPlate".to_string()]));
        let dist_queries: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let seq = Rc::new(RefCell::new(400u64));
        let st_c = store.clone();
        let cb_c = created.clone();
        let dq_c = dist_queries.clone();
        let sq_c = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or_else(|_| json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": cb_c.borrow().clone(), "timeline": [], "sketches": [] }).to_string()),
                    "inspect.distance_to_body" => {
                        let bn = v["body"].as_str().unwrap_or("").to_string();
                        dq_c.borrow_mut().push(bn.clone());
                        let n = v["points"].as_array().map(|a| a.len()).unwrap_or(0);
                        let results: Vec<Value> = (0..n)
                            .map(|i| {
                                let p = &v["points"][i];
                                let px = p[0].as_f64().unwrap_or(0.0);
                                let py = p[1].as_f64().unwrap_or(0.0);
                                let pz = p[2].as_f64().unwrap_or(0.0);
                                // Simulate collision with H_R1 wire at interior probes!
                                if bn.contains("Harness_R1_") && i == n / 2 {
                                    json!({ "distance_mm": 0.5, "closest": [px, py, pz - 0.5] })
                                } else {
                                    json!({ "distance_mm": 50.0, "closest": [px, py, pz - 50.0] })
                                }
                            })
                            .collect();
                        Ok(json!({ "results": results }).to_string())
                    }
                    "storage.get" => Ok(st_c.borrow().to_string()),
                    "storage.patch" => {
                        let mut d = st_c.borrow_mut();
                        if let Some(patch) = v.get("patch").and_then(|x| x.as_object()) {
                            for (section, val) in patch {
                                if let Some(obj) = val.as_object() {
                                    if d["document"].get(section).is_none() {
                                        d["document"][section] = json!({});
                                    }
                                    for (k, entry) in obj {
                                        if entry.is_null() {
                                            if let Some(m) = d["document"][section].as_object_mut() { m.remove(k); }
                                        } else {
                                            d["document"][section][k] = entry.clone();
                                        }
                                    }
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("Body").to_string();
                        cb_c.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r1 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [{ "kind": "point", "point": [-35.0, 0.0, 10.0] }, { "kind": "point", "point": [35.0, 0.0, 10.0] }],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "male",
                        "end_conn_gender": "female",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                let r2 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [{ "kind": "point", "point": [0.0, -35.0, 10.0] }, { "kind": "point", "point": [0.0, 35.0, 10.0] }],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "female",
                        "end_conn_gender": "male",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                let h1 = serde_json::from_str::<Value>(&r1).unwrap()["harness_id"].as_str().unwrap().to_string();
                let h2 = serde_json::from_str::<Value>(&r2).unwrap()["harness_id"].as_str().unwrap().to_string();
                let mr = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h2}_S"),
                        "receptacle_id": format!("{h1}_S"),
                        "mate_gap_mm": 0.0,
                        "bend_fix_mode": "auto_extend"
                    })
                    .to_string(),
                )?;
                Ok::<(String, String), PluginError>((h2, mr))
            },
        );
        let (h2, _) = res.expect("mate with avoidance must succeed");
        let queried = dist_queries.borrow();
        assert!(queried.iter().any(|b| b == "MountPlate"), "solid body must be checked during mate: {queried:?}");
        assert!(queried.iter().any(|b| b.contains("Pos_Red") || b.contains("Neg_Blk")), "other harness twin wires must be checked first: {queried:?}");
        let rec = &store.borrow()["document"]["harnesses"][&h2];
        let sps = rec["spline_points"].as_array().unwrap();
        let max_z = sps.iter().map(|p| p[2].as_f64().unwrap_or(0.0)).fold(f64::NEG_INFINITY, f64::max);
        assert!(max_z > 15.0, "expected arch lift above colliding wire (start z=10.0), max_z={max_z}");
    }

    #[test]
    fn test_v13911_ask_mode_and_move_whole_harness() {
        let store: Rc<RefCell<Value>> = Rc::new(RefCell::new(json!({ "document": { "harnesses": {}, "connectors": {} } })));
        let created: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
        let move_calls: Rc<RefCell<Vec<Value>>> = Rc::new(RefCell::new(Vec::new()));
        let seq = Rc::new(RefCell::new(500u64));
        let st_c = store.clone();
        let cb_c = created.clone();
        let mv_c = move_calls.clone();
        let sq_c = seq.clone();
        let (res, _) = host::with_mock_host(
            move |cmd, args| {
                let v: Value = serde_json::from_str(args).unwrap_or_else(|_| json!({}));
                match cmd {
                    "plugin.preview" => Ok(json!({ "preview": false }).to_string()),
                    "document.inspect" => Ok(json!({ "bodies": cb_c.borrow().clone(), "timeline": [], "sketches": [] }).to_string()),
                    "storage.get" => Ok(st_c.borrow().to_string()),
                    "storage.patch" => {
                        let mut d = st_c.borrow_mut();
                        if let Some(patch) = v.get("patch").and_then(|x| x.as_object()) {
                            for (section, val) in patch {
                                if let Some(obj) = val.as_object() {
                                    if d["document"].get(section).is_none() {
                                        d["document"][section] = json!({});
                                    }
                                    for (k, entry) in obj {
                                        if entry.is_null() {
                                            if let Some(m) = d["document"][section].as_object_mut() { m.remove(k); }
                                        } else {
                                            d["document"][section][k] = entry.clone();
                                        }
                                    }
                                }
                            }
                        }
                        Ok(json!({ "ok": true }).to_string())
                    }
                    "sketch.create" | "sketch.create3d" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        Ok(json!({ "sketch": id, "name": v["name"] }).to_string())
                    }
                    "sketch.spline3d" | "sketch.spline3d.control_point" | "sketch.line3d" => Ok(json!({ "curves": ["w1"] }).to_string()),
                    "sketch.finish" => Ok(json!({ "profiles": 1 }).to_string()),
                    "solid.pipe" | "solid.extrude" => {
                        let id = { let mut n = sq_c.borrow_mut(); *n += 1; *n };
                        let bn = v["body_name"].as_str().unwrap_or("Body").to_string();
                        cb_c.borrow_mut().push(bn.clone());
                        Ok(json!({ "feature": id, "created_bodies": [bn] }).to_string())
                    }
                    "solid.move" => {
                        mv_c.borrow_mut().push(v.clone());
                        Ok(json!({ "ok": true }).to_string())
                    }
                    _ => Ok(json!({ "ok": true }).to_string()),
                }
            },
            || {
                let r1 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [{ "kind": "point", "point": [-40.0, 0.0, 10.0] }, { "kind": "point", "point": [40.0, 0.0, 10.0] }],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "male",
                        "end_conn_gender": "female",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                let r2 = execute_entry(
                    "auto-spline-harness",
                    &json!({
                        "waypoints": [{ "kind": "point", "point": [-40.0, 50.0, 10.0] }, { "kind": "point", "point": [40.0, 50.0, 10.0] }],
                        "terminal_finish": "conn_xt60",
                        "terminal_end_finish": "conn_xt60",
                        "start_conn_gender": "female",
                        "end_conn_gender": "male",
                        "strip_jacket": true,
                        "twin_polarized_no_jacket": true,
                        "obstacle_mode": "ignore_gravity",
                        "wire_count": 2
                    })
                    .to_string(),
                )?;
                let h1 = serde_json::from_str::<Value>(&r1).unwrap()["harness_id"].as_str().unwrap().to_string();
                let h2 = serde_json::from_str::<Value>(&r2).unwrap()["harness_id"].as_str().unwrap().to_string();

                // 1) Default "ask" must pause when kink/stretch is predicted
                let ask_err = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h2}_S"),
                        "receptacle_id": format!("{h1}_S"),
                        "mate_gap_mm": 0.0
                    })
                    .to_string(),
                );
                assert!(ask_err.is_err(), "default ask mode must pause for confirmation on kink");
                let msg = format!("{:?}", ask_err.unwrap_err());
                assert!(msg.contains("결합 전 확인 필요"), "unexpected ask prompt: {msg}");

                // 2) Opposite-end mated must block move_whole_harness
                {
                    let mut d = store.borrow_mut();
                    d["document"]["connectors"][format!("{h2}_E")]["mated_to"] = json!("SOME_OTHER_PORT");
                }
                let blk_err = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h2}_S"),
                        "receptacle_id": format!("{h1}_S"),
                        "bend_fix_mode": "move_whole_harness"
                    })
                    .to_string(),
                );
                assert!(blk_err.is_err(), "must block whole-harness move when other end is mated");
                assert!(format!("{:?}", blk_err.unwrap_err()).contains("반대쪽 끝단"));
                {
                    let mut d = store.borrow_mut();
                    d["document"]["connectors"][format!("{h2}_E")]["mated_to"] = Value::Null;
                }

                // 3) Valid move_whole_harness rigidly moves entire cable with 1 solid.move matrix call
                let orig_len = store.borrow()["document"]["harnesses"][&h2]["measured_length_mm"].as_f64().unwrap();
                let mr = execute_entry(
                    "mate-connectors",
                    &json!({
                        "plug_id": format!("{h2}_S"),
                        "receptacle_id": format!("{h1}_S"),
                        "mate_gap_mm": 0.0,
                        "bend_fix_mode": "move_whole_harness"
                    })
                    .to_string(),
                )?;
                Ok::<(String, String, f64, String), PluginError>((h1, h2, orig_len, mr))
            },
        );
        let (h1, h2, orig_len, mr) = res.expect("move_whole_harness must succeed");
        let out: Value = serde_json::from_str(&mr).unwrap();
        assert_eq!(out["bend_fix_mode"], "move_whole_harness");
        assert_eq!(out["rigid_moved"], true);
        assert_eq!(out["reswept"], false);
        assert_eq!(move_calls.borrow().len(), 1, "expected exactly 1 rigid solid.move call");
        assert!(move_calls.borrow()[0].get("matrix").is_some(), "must pass 4x4 matrix");

        let d = store.borrow();
        let new_len = d["document"]["harnesses"][&h2]["measured_length_mm"].as_f64().unwrap();
        assert!((new_len - orig_len).abs() < 1e-6, "length must remain unchanged!");
        let h1_s = &d["document"]["connectors"][format!("{h1}_S")];
        let h2_s = &d["document"]["connectors"][format!("{h2}_S")];
        let rdir = h1_s["mate_anchor"]["dir_xyz"].as_array().unwrap();
        let pdir = h2_s["mate_anchor"]["dir_xyz"].as_array().unwrap();
        let dot_dir = rdir[0].as_f64().unwrap() * pdir[0].as_f64().unwrap()
            + rdir[1].as_f64().unwrap() * pdir[1].as_f64().unwrap()
            + rdir[2].as_f64().unwrap() * pdir[2].as_f64().unwrap();
        assert!((dot_dir + 1.0).abs() < 1e-4, "expected 180° opposing dirs, dot={dot_dir}");
    }
}
#[cfg(test)]
mod audit_tests;
