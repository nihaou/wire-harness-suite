//! v1.32.2~1.33.0 회귀 테스트: 빠른 편집 설정 유지, 규격별 네트리스트 배선, DRC 검사불가 표시,
//! 실제 형상 기준 굽힘 반경, 문서별 패널 캐시,
//! BOM 수량·마커, 추가 가닥, 넷리스트 머리글, DRC 색상 복원, 저장 실패, EMI 거리,
//! 넷리스트 색·핀·경고, 하네스별 전류, 온도 보정, CP949, 넷리스트 대조표.

use super::*;
use serde_json::{json, Value};
use std::{cell::RefCell, rc::Rc};

thread_local! {
    /// 모의 호스트가 받은 `appearance.assign` 인자
    static ASSIGNED: RefCell<Vec<Value>> = const { RefCell::new(Vec::new()) };
}

type Doc = Rc<RefCell<Value>>;

fn merge(target: &mut Value, patch: &Value) {
    let Some(obj) = patch.as_object() else {
        *target = patch.clone();
        return;
    };
    if !target.is_object() {
        *target = json!({});
    }
    for (k, v) in obj {
        if v.is_null() {
            target.as_object_mut().unwrap().remove(k);
        } else {
            merge(&mut target[k.as_str()], v);
        }
    }
}

/// 저장소와 생성된 바디 이름을 기억하는 모의 호스트. `fail` 명령은 항상 실패합니다.
fn run<R>(doc: &Doc, fail: &'static str, f: impl FnOnce() -> R) -> R {
    let doc = doc.clone();
    let next = RefCell::new(900u64);
    let bodies = RefCell::new(vec![json!("B1"), json!("Wall")]);
    host::with_mock_host(
        move |cmd, args| {
            let v: Value = serde_json::from_str(args).unwrap();
            if cmd == fail {
                return Err(PluginError::CommandFailed(host::CommandFailure {
                    command: cmd.into(),
                    reason: "injected".into(),
                }));
            }
            if cmd == "appearance.assign" {
                ASSIGNED.with(|a| a.borrow_mut().push(v.clone()));
            }
            *next.borrow_mut() += 1;
            let id = *next.borrow();
            Ok(match cmd {
                "storage.get" => doc.borrow().to_string(),
                "storage.patch" => {
                    merge(&mut doc.borrow_mut()["document"], v.get("patch").or(v.get("set")).unwrap());
                    "{}".into()
                }
                "document.inspect" => {
                    json!({ "bodies": *bodies.borrow(), "timeline": [], "sketches": [] }).to_string()
                }
                "inspect.clearance" => json!({ "overlaps": [], "near": [] }).to_string(),
                "plugin.preview" => json!({ "preview": false }).to_string(),
                "sketch.create3d" | "sketch.create" => json!({ "sketch": id, "name": v["name"] }).to_string(),
                "sketch.finish" => json!({ "profiles": 1 }).to_string(),
                c if c.starts_with("sketch.") => json!({ "curves": ["w1"], "point": "p1" }).to_string(),
                c if c.starts_with("solid.") => {
                    if v["body_name"].is_string() {
                        bodies.borrow_mut().push(v["body_name"].clone());
                    }
                    json!({ "feature": id, "created_bodies": [v["body_name"]] }).to_string()
                }
                _ => json!({ "ok": true }).to_string(),
            })
        },
        f,
    )
    .0
}

fn doc(harnesses: Value) -> Doc {
    Rc::new(RefCell::new(json!({ "document": { "harnesses": harnesses } })))
}

fn straight() -> Value {
    json!([[0.0, 0.0, 0.0], [500.0, 0.0, 0.0], [1000.0, 0.0, 0.0]])
}

fn rec(points: Value, extra: Value) -> Value {
    let mut r = json!({
        "route_kind": "auto_spline_3d", "spline_points": points, "raw_guide_waypoints": points,
        "wire_spec": "kiv_1.5sq", "wire_count": 1, "bundle_od_mm": 3.0, "single_core_od_mm": 3.0,
        "body": "B1", "all_bodies": ["B1"], "sizing_mode": "wire", "overall_status": "PASS",
        "measured_length_mm": 1000.0
    });
    merge(&mut r, &extra);
    r
}

fn call(entry: &str, params: Value) -> Value {
    let out = execute_entry(entry, &params.to_string()).unwrap_or_else(|e| panic!("{entry}: {e:?}"));
    serde_json::from_str(&out).unwrap()
}

fn drc(record: Value, extra: Value, fail: &'static str) -> Value {
    let mut p = json!({ "harness_id": "H1" });
    merge(&mut p, &extra);
    run(&doc(json!({ "H1": record })), fail, || call("check-harness-drc", p))
}

fn ui_dump() -> String {
    format!("{:?}", host::take_mock_ui_data())
}

// ── 1. 패널 빠른 편집 ─────────────────────────────────────────────

#[test]
fn quick_edit_keeps_every_other_setting() {
    let settings = json!({
        "start_conn_gender": "male", "end_conn_gender": "female",
        "start_term_angle_deg": 30.0, "end_term_angle_deg": 45.0,
        "start_term_offset_mm": 4.0, "start_flip_face": true,
        "twin_polarized_no_jacket": false, "vg_shell_size": "18",
        "obstacle_mode": "avoid_only", "obstacle_clearance_mm": 9.0, "avoid_obstacles": true,
        "auto_bend_radius": false, "bend_radius_mm": 33.0, "target_length_mm": 1100.0,
        "wire_count": 2
    });
    let d = doc(json!({ "H1": rec(straight(), settings.clone()) }));
    run(&d, "", || call("panel-quick-edit", json!({ "row": "H1", "path": "/quick/wire_spec", "value": "kiv_2.5sq" })));
    let after = d.borrow()["document"]["harnesses"]["H1"].clone();
    assert_eq!(after["wire_spec"], json!("kiv_2.5sq"));
    for (k, v) in settings.as_object().unwrap() {
        assert_eq!(&after[k], v, "빠른 편집이 {k} 설정을 바꾸면 안 됩니다");
    }
}

/// `EditHarnessParams`에 새 필드를 넣고 빠른 편집에서 빠뜨리면 실패합니다.
#[test]
fn quick_edit_payload_covers_every_edit_param() {
    // 비워 두면 edit-harness가 기존 기록을 그대로 쓰거나, 이번 편집에만 쓰는 값
    const TRANSIENT: &[&str] = &[
        "target_harness", "custom_name", "obstacle_targets", "clamp_pitch_mm",
        "start_mount_face", "end_mount_face", "start_term_rel_step", "end_term_rel_step",
    ];
    let src = include_str!("harness_mod.rs");
    let body = src.split_once("struct EditHarnessParams {").unwrap().1.split_once("\n}").unwrap().0;
    let fields: Vec<&str> = body
        .lines()
        .filter_map(|l| l.trim().strip_suffix(','))
        .filter(|l| !l.starts_with('#') && !l.starts_with('/'))
        .filter_map(|l| l.split_once(':').map(|(name, _)| name.trim()))
        .collect();
    assert!(fields.len() > 50, "필드 목록을 읽지 못했습니다: {fields:?}");
    let marker: serde_json::Map<String, Value> = fields.iter().map(|f| (f.to_string(), json!("x"))).collect();
    let payload = panel_mod::quick_edit_payload_for_test("H1", &Value::Object(marker));
    let missing: Vec<_> = fields.iter().filter(|f| payload.get(**f).is_none() && !TRANSIENT.contains(f)).collect();
    assert!(missing.is_empty(), "빠른 편집이 잃어버리는 설정: {missing:?}");
}

// ── 2. 네트리스트 ────────────────────────────────────────────────

#[test]
fn netlist_routes_each_wire_gauge_as_its_own_harness() {
    let port = |x: f64| json!({ "connector_id": "J", "port_origin": [x, 0.0, 0.0], "port_normal": [1.0, 0.0, 0.0] });
    let d: Doc = Rc::new(RefCell::new(json!({
        "document": { "harnesses": {}, "connectors": { "J1": port(0.0), "J2": port(300.0) } }
    })));
    let net = "W1,J1,1,J2,1,SIG,kiv_0.5sq,Red\nW2,J1,2,J2,2,PWR,kiv_16sq,Black\nW3,J1,3,J2,3,SIG2,KIV_0.5SQ,Blue";
    let r = run(&d, "", || call("import-wire-netlist", json!({ "netlist_text": net, "auto_route_matched": true })));
    assert_eq!(r["routed_harnesses"].as_array().unwrap().len(), 2);
    assert_eq!(r["split_by_spec"].as_array().unwrap().len(), 1);
    let saved = d.borrow()["document"]["harnesses"].clone();
    let mut got: Vec<(String, u64)> = saved
        .as_object()
        .unwrap()
        .values()
        .map(|h| (h["wire_spec"].as_str().unwrap().to_string(), h["wire_count"].as_u64().unwrap()))
        .collect();
    got.sort();
    assert_eq!(got, vec![("kiv_0.5sq".to_string(), 2), ("kiv_16sq".to_string(), 1)]);
}

// ── 3. DRC 검사불가 ───────────────────────────────────────────────

#[test]
fn drc_never_passes_a_check_it_could_not_run() {
    let ok = drc(rec(straight(), json!({})), json!({}), "");
    assert_eq!(ok["overall_status"], json!("PASS"), "{ok}");

    let clearance = drc(rec(straight(), json!({})), json!({}), "inspect.clearance");
    assert_eq!(clearance["overall_status"], json!("INCOMPLETE"), "{clearance}");

    let unknown = drc(rec(straight(), json!({ "wire_spec": "no_such_wire" })), json!({ "load_current_a": 500.0 }), "");
    assert_eq!(unknown["overall_status"], json!("INCOMPLETE"), "{unknown}");
    assert!(!unknown["reports"][0]["unchecked"].as_array().unwrap().is_empty());
}

#[test]
fn drc_real_violation_wins_over_unchecked() {
    let sharp = json!([[0, 0, 0], [20, 0, 0], [22, 20, 0]]);
    let r = drc(rec(sharp, json!({})), json!({}), "inspect.clearance");
    assert!(matches!(r["overall_status"].as_str(), Some("WARN" | "NG")), "{r}");
}

// ── 4. 굽힘 반경 ─────────────────────────────────────────────────

fn corner(od: f64, extra: Value) -> Value {
    let mut e = json!({ "route_kind": "polyline_fillet", "bundle_od_mm": od });
    merge(&mut e, &extra);
    rec(json!([[0, 0, 0], [300, 0, 0], [300, 300, 0]]), e)
}

fn min_r(r: &Value) -> f64 {
    r["reports"][0]["min_bend_r_mm"].as_f64().unwrap_or_else(|| panic!("{r}"))
}

#[test]
fn drc_polyline_uses_the_modelled_fillet_radius() {
    for od in [3.0, 8.0, 12.0] {
        let f = json!({ "corner_fillet": { "mode": "auto", "target_r_mm": od * 5.0, "auto_clamp": true } });
        let r = drc(corner(od, f), json!({}), "");
        assert!((min_r(&r) - od * 5.0).abs() < 0.1, "OD {od}: {r}");
        assert_eq!(r["overall_status"], json!("PASS"), "{r}");
    }
}

#[test]
fn drc_polyline_without_fillet_is_not_reported_as_rounded() {
    let r = drc(corner(8.0, json!({ "corner_fillet": { "mode": "none" } })), json!({}), "");
    assert_ne!(r["overall_status"], json!("PASS"), "{r}");
    let r = drc(corner(8.0, json!({ "corner_fillet": { "mode": "body_edges" } })), json!({}), "");
    assert_eq!(r["overall_status"], json!("INCOMPLETE"), "{r}");
}

#[test]
fn polyline_fillet_is_limited_by_short_segments() {
    let pts = [[0.0, 0.0, 0.0], [20.0, 0.0, 0.0], [20.0, 20.0, 0.0]];
    let r = harness_mod::min_polyline_corner_radius(&pts, 50.0, true, true).unwrap().0;
    assert!(r > 0.0 && r <= 20.0, "{r}");
}

#[test]
fn drc_measures_the_actual_cable_curve() {
    let sharp = json!({ "cable_points": [[0, 0, 0], [20, 0, 0], [22, 20, 0]], "cable_route_kind": "auto_spline_3d" });
    let r = drc(rec(straight(), sharp), json!({}), "");
    assert_ne!(r["overall_status"], json!("PASS"), "{r}");
    assert!(min_r(&r) < 12.0, "{r}");
}

// ── 5. 패널 캐시 ─────────────────────────────────────────────────

/// 리스너가 직접 파싱하기에는 큰 문서
fn big(id: &str) -> Value {
    json!({ id: rec(straight(), json!({ "note": "x".repeat(9000) })) })
}

#[test]
fn panel_never_shows_another_documents_rows() {
    for (a, b) in [
        (json!({ "DOC_A": rec(straight(), json!({})) }), json!({ "DOC_B": rec(straight(), json!({})) })),
        (big("DOC_A"), big("DOC_B")),
    ] {
        let d = doc(a);
        run(&d, "", || {
            call("open-harness-panel", json!({}));
            assert!(ui_dump().contains("DOC_A"));
            d.borrow_mut()["document"]["harnesses"] = b;
            let ev = json!({ "design": { "document_id": "other-document" } });
            call("sync-harness-panel", ev.clone());
            let ui = ui_dump();
            assert!(!ui.contains("DOC_A"), "{ui}");
            assert!(ui.contains("DOC_B") || ui.contains("새로고침"), "{ui}");
        });
    }
}

#[test]
fn panel_follows_ribbon_edits_and_flags_outside_changes() {
    let d = doc(big("H1"));
    run(&d, "", || {
        call("open-harness-panel", json!({}));
        // 리본(폼) 편집 뒤에는 저장된 목록이 새로 쓰여 큰 문서도 바로 최신으로 보입니다.
        call("edit-harness", json!({ "harness_id": "H1", "wire_spec": "kiv_2.5sq", "wire_count": 3 }));
        ui_dump();
        let r = call("sync-harness-panel", json!({}));
        assert_eq!(r["from_cache"], json!(true), "{r}");
        assert!(ui_dump().contains("×3"));
        // 플러그인 밖의 변경(실행 취소 등)은 최신이 아님을 알립니다.
        d.borrow_mut()["document"]["harnesses"]["H1"]["wire_count"] = json!(1);
        let r = call("sync-harness-panel", json!({}));
        assert_eq!(r["deferred_large_storage"], json!(true), "{r}");
        assert!(ui_dump().contains("새로고침"));
    });
}

#[test]
fn panel_cache_round_trip_matches_the_direct_view() {
    let d = doc(json!({
        "H1": rec(straight(), json!({ "display_name": "주전원 \"A\"", "cross_layer": 2 })),
        "H2": rec(straight(), json!({ "parent_harness_id": "H1", "sleeves": [{ "kind": "x" }] }))
    }));
    run(&d, "", || {
        call("open-harness-panel", json!({}));
        let direct = host::take_mock_ui_data().pop().unwrap();
        let r = call("sync-harness-panel", json!({}));
        assert_eq!(r["from_cache"], json!(true), "{r}");
        assert_eq!(host::take_mock_ui_data().pop().unwrap(), direct);
    });
}

/// 실제 wasm에서 50행 이상을 다시 그리면 리스너 한도 1,000,000 fuel을 넘었습니다.
#[test]
fn long_lists_are_not_redrawn_inside_the_listener() {
    let rows: serde_json::Map<String, Value> =
        (0..80).map(|i| (format!("H{i}"), rec(straight(), json!({})))).collect();
    let d = doc(Value::Object(rows));
    run(&d, "", || {
        call("open-harness-panel", json!({}));
        ui_dump();
        let r = call("sync-harness-panel", json!({}));
        assert_eq!(r["deferred_large_list"], json!(true), "{r}");
        assert_eq!(r["count"], json!(80));
        assert!(ui_dump().contains("새로고침"));
    });
}

// ── 6. BOM 수량과 마커 ────────────────────────────────────────────

#[test]
fn bom_counts_do_not_depend_on_the_display_name() {
    for name in ["", "주전원"] {
        let r = run(
            &doc(json!({ "H1": rec(straight(), json!({
                "display_name": name, "is_splice": true, "core_color": "RED",
                "sleeves": [{ "kind": "panel_grommet" }, { "kind": "cable_tie", "tie_count": 7 }]
            })) })),
            "",
            || call("export-harness-bom", json!({})),
        );
        let t = &r["totals"];
        assert_eq!((&t["splice_count"], &t["grommet_count"], &t["tie_count"]), (&json!(1), &json!(1), &json!(7)), "{name}");
        assert!(r["markers_csv"].as_str().unwrap().contains(",RED,"), "{name}: {}", r["markers_csv"]);
    }
}

#[test]
fn bom_makes_markers_for_every_core() {
    let r = run(&doc(json!({ "H1": rec(straight(), json!({ "wire_count": 30 })) })), "", || {
        call("export-harness-bom", json!({}))
    });
    let csv = r["markers_csv"].as_str().unwrap().to_string();
    assert_eq!(csv.lines().count() - 1, 60);
    assert!(csv.contains("H1#30["));
}

// ── 7. 추가 가닥 ─────────────────────────────────────────────────

fn add_core(id: &str) -> Result<String, PluginError> {
    let p = json!({ "harness_id": id, "core_od_mm": 3.1, "branch_points": [{ "point": [0, 0, 0] }, { "point": [100, 0, 0] }] });
    execute_entry("add-branch-core", &p.to_string())
}

#[test]
fn added_core_is_listed_as_one_real_core_and_deleted_with_its_harness() {
    let d = doc(json!({ "H1": rec(straight(), json!({})) }));
    run(&d, "", || {
        add_core("H1").unwrap();
        let bom = call("export-harness-bom", json!({}));
        let rows = bom["rows"].as_array().unwrap();
        assert_eq!(rows.len(), 2, "{rows:?}");
        let added = rows.iter().find(|r| r["category"] == json!("AddedCore")).unwrap();
        assert_eq!(added["wire_count"], json!(1));
        assert_eq!(added["core_od_mm"], json!(3.1));
        assert_eq!(added["measured_length_mm"], json!(100.0));
        call("delete-harness", json!({ "harness_id": "H1" }));
        let left = d.borrow()["document"].clone();
        assert!(left["polarity_harnesses"].get("H1").is_none() && left["harnesses"].get("H1").is_none(), "{left}");
    });
}

#[test]
fn split_core_harness_still_counts_its_own_cores() {
    let d = doc(json!({}));
    d.borrow_mut()["document"]["polarity_harnesses"] = json!({ "POL_R1": {
        "harness_id": "POL_R1", "core_od_mm": 2.4, "jacket_od_mm": 9.0,
        "plus": { "length_mm": 100.0 }, "minus": { "length_mm": 100.0 }, "branches": []
    } });
    run(&d, "", || {
        add_core("POL_R1").unwrap();
        let bom = call("export-harness-bom", json!({}));
        assert_eq!(bom["rows"].as_array().unwrap().len(), 1);
        assert_eq!(bom["rows"][0]["wire_count"], json!(3));
    });
}

#[test]
fn adding_a_core_to_an_unknown_harness_is_rejected() {
    let d = doc(json!({ "H1": rec(straight(), json!({})) }));
    assert!(run(&d, "", || add_core("NOPE")).is_err());
    assert!(d.borrow()["document"].get("polarity_harnesses").is_none());
}

// ── 8. 넷리스트 머리글 ────────────────────────────────────────────

#[test]
fn netlist_header_is_skipped_in_korean_and_after_comments() {
    let row = "W1,J1,1,J2,1,24V,kiv_1.5sq,Red";
    for head in [
        "# From_To_Wire_Netlist\r\nWire_ID,From_Port,From_Pin,To_Port,To_Pin,Signal,Wire_Spec,Color\r\n",
        "전선번호,출발포트,출발핀,도착포트,도착핀,신호,규격,색상\n",
        "\n# 메모\n\n번호,출발 포트,도착 포트\n",
        "이름,From Port,From Pin,To Port,To Pin,Signal\n",
        "",
    ] {
        let wires = formboard_mod::parse_netlist_csv(&format!("{head}{row}\nW2,J1,2,J2,2,GND,kiv_1.5sq,Black"));
        let ids: Vec<&str> = wires.iter().map(|w| w.wire_id.as_str()).collect();
        assert_eq!(ids, ["W1", "W2"], "{head:?}");
    }
}

#[test]
fn netlist_keeps_a_first_wire_that_only_looks_like_a_header() {
    for row in ["WIRE1,J1,1,J2,1,SIGNAL,kiv_1.5sq,Red", "전선1,J1,1,J2,1,신호,kiv_1.5sq,Red"] {
        assert_eq!(formboard_mod::parse_netlist_csv(&format!("{row}\n")).len(), 1, "{row}");
    }
}

// ── 9. DRC 색상과 저장 실패 ───────────────────────────────────────

#[test]
fn drc_restores_the_cable_color_after_the_problem_is_fixed() {
    let sharp = json!([[0, 0, 0], [20, 0, 0], [22, 20, 0]]);
    let d = doc(json!({ "H1": rec(sharp, json!({ "jacket_color": "blue" })) }));
    let check = || call("check-harness-drc", json!({ "harness_id": "H1" }));
    run(&d, "", check);
    assert_eq!(d.borrow()["document"]["harnesses"]["H1"]["drc_tinted_body"], json!("B1"));
    d.borrow_mut()["document"]["harnesses"]["H1"]["spline_points"] = straight();
    let blue = crate::specs::resolve_swatch_color_hex("blue").unwrap();
    for expected in [1, 0] {
        let before = ASSIGNED.with(|a| a.borrow().len());
        assert_eq!(run(&d, "", check)["overall_status"], json!("PASS"));
        let hits = ASSIGNED.with(|a| a.borrow()[before..].iter().filter(|v| v["bodies"] == json!(["B1"]) && v["color"] == json!(blue)).count());
        assert_eq!(hits, expected, "원래 색은 한 번만 되돌려야 합니다");
    }
}

#[test]
fn storage_failure_is_reported_as_an_error() {
    for (entry, p) in [
        ("delete-harness", json!({ "harness_id": "H1" })),
        ("edit-harness", json!({ "harness_id": "H1", "wire_spec": "kiv_2.5sq" })),
        ("add-branch-core", json!({ "harness_id": "H1", "branch_points": [{ "point": [0, 0, 0] }, { "point": [100, 0, 0] }] })),
    ] {
        let d = doc(json!({ "H1": rec(straight(), json!({})) }));
        assert!(run(&d, "storage.patch", || execute_entry(entry, &p.to_string())).is_err(), "{entry}");
        // 실패 기록이 다음 작업으로 넘어가면 안 됩니다.
        assert!(run(&d, "", || execute_entry(entry, &p.to_string())).is_ok(), "{entry}");
    }
}

// ── 10. EMI 이격 ─────────────────────────────────────────────────

fn emi(a: Value, b: Value, extra: Value) -> Value {
    let mut s = json!({ "signal_name": "CAN" });
    merge(&mut s, &extra);
    run(&doc(json!({ "P": rec(a, json!({ "signal_name": "PWR" })), "S": rec(b, s) })), "", || {
        call("check-harness-drc", json!({ "harness_id": "P" }))
    })
}

#[test]
fn emi_distance_is_exact_between_samples() {
    for cx in [1440.0, 1500.0, 1517.3] {
        let a = json!([[0.0, 0.0, 0.0], [1500.0, 0.0, 0.0], [3000.0, 0.0, 0.0]]);
        let b = json!([[cx, -1440.0, 10.0], [cx, 60.0, 10.0], [cx, 1560.0, 10.0]]);
        let r = emi(a, b, json!({}));
        let d = r["reports"][0]["emi_violations"][0]["surface_distance_mm"].as_f64().unwrap_or_else(|| panic!("{r}"));
        assert!((d - 7.0).abs() < 0.11, "cx {cx}: {d}");
    }
}

#[test]
fn emi_ignores_far_lines_and_uses_the_actual_cable_curve() {
    let far = |z: f64| json!([[0.0, 0.0, z], [500.0, 0.0, z], [1000.0, 0.0, z]]);
    assert_eq!(emi(straight(), far(40.0), json!({}))["reports"][0]["emi_violations"], json!([]));
    let r = emi(straight(), far(40.0), json!({ "cable_points": far(12.0), "cable_route_kind": "auto_spline_3d" }));
    assert_eq!(r["reports"][0]["emi_violations"][0]["surface_distance_mm"], json!(9.0), "{r}");
}

// ── 11. 넷리스트 색·전선 번호·핀 ──────────────────────────────────

fn two_ports() -> Doc {
    let port = |x: f64| json!({ "connector_id": "J", "port_origin": [x, 0.0, 0.0], "port_normal": [1.0, 0.0, 0.0] });
    Rc::new(RefCell::new(json!({
        "document": { "harnesses": {}, "connectors": { "J1": port(0.0), "J2": port(300.0) } }
    })))
}

fn route(d: &Doc, net: &str) -> Value {
    run(d, "", || call("import-wire-netlist", json!({ "netlist_text": net, "auto_route_matched": true })))
}

fn only_harness(d: &Doc) -> (String, Value) {
    let all = d.borrow()["document"]["harnesses"].as_object().unwrap().clone();
    assert_eq!(all.len(), 1);
    all.into_iter().next().unwrap()
}

fn painted() -> Vec<String> {
    ASSIGNED.with(|a| a.take()).iter().filter_map(|v| v["color"].as_str().map(String::from)).collect()
}

const COLOR_NET: &str = "W1,J1,A,J2,7,CAN_H,kiv_0.5sq,Blue\nW2,J1,B,J2,8,CAN_L,kiv_0.5sq,노란색\nW3,J1,C,J2,9,GND,kiv_0.5sq,Green/Yellow";

#[test]
fn netlist_colors_pins_and_wire_ids_reach_the_cores_and_markers() {
    let d = two_ports();
    painted();
    route(&d, COLOR_NET);
    let used = painted();
    for hex in ["#1a73e8", "#f4b400"] {
        assert!(used.iter().any(|c| c == hex), "{hex}: {used:?}");
    }
    assert!(!used.iter().any(|c| c == "#d93025"), "넷리스트에 없는 빨간 심선: {used:?}");

    let csv = run(&d, "", || call("export-harness-bom", json!({})))["markers_csv"].as_str().unwrap().to_string();
    assert!(csv.lines().next().unwrap().ends_with(",Qty,Wire_ID,From_Pin,To_Pin"));
    let w1: Vec<&str> = csv.lines().filter(|l| l.contains(",W1,A,7")).collect();
    assert_eq!(w1.len(), 2, "{csv}");
    assert!(w1[0].contains("W1[BLU] J1-A->J2-7") && w1[0].contains(",CAN_H,"), "{csv}");
    assert!(w1[1].contains("W1[BLU] J2-7<-J1-A"), "{csv}");
    assert!(csv.contains("W3[GRN/YEL]"), "{csv}");
}

#[test]
fn netlist_colors_survive_an_edit() {
    let d = two_ports();
    route(&d, &format!("{COLOR_NET},,4"));
    let (id, before) = only_harness(&d);
    assert_eq!(before["load_current_a"], json!(4.0));
    painted();
    run(&d, "", || call("panel-quick-edit", json!({ "row": id, "path": "/quick/wire_spec", "value": "kiv_0.75sq" })));
    let (_, after) = only_harness(&d);
    assert_eq!(after["wire_spec"], json!("kiv_0.75sq"));
    assert_eq!(after["core_assignments"], before["core_assignments"]);
    assert_eq!(after["load_current_a"], json!(4.0));
    let used = painted();
    assert!(used.iter().any(|c| c == "#1a73e8") && !used.iter().any(|c| c == "#d93025"), "{used:?}");
}

#[test]
fn single_wire_without_stripping_is_painted_in_its_own_color() {
    let d = two_ports();
    painted();
    run(&d, "", || {
        call("import-wire-netlist", json!({
            "netlist_text": "W1,J1,1,J2,1,SIG,kiv_0.5sq,Blue", "auto_route_matched": true, "strip_jacket": false
        }))
    });
    assert!(painted().iter().any(|c| c == "#1a73e8"));
    assert_eq!(only_harness(&d).1["core_color"], json!("BLU"));
}

#[test]
fn wire_color_names_are_resolved_without_guessing() {
    for (raw, tag) in [
        ("Red", "RED"), ("bu", "BLU"), ("BK", "BLK"), ("Grey", "GRY"), ("적색", "RED"), ("흑", "BLK"),
        ("갈색", "BRN"), ("파랑", "BLU"), ("GN-YE", "GRN/YEL"), ("LME", "LME"),
    ] {
        assert_eq!(strip_engine::resolve_wire_color(raw).map(|c| c.0).as_deref(), Some(tag), "{raw}");
    }
    for raw in ["", "-", "GR", "색", "Red/Zebra"] {
        assert_eq!(strip_engine::resolve_wire_color(raw), None, "{raw}");
    }
}

#[test]
fn formboard_pin_table_uses_the_netlist_and_keeps_duplicates() {
    let d = two_ports();
    route(&d, "W1,J1,1,J2,7,CAN_H,kiv_0.5sq,Blue\nW2,J1,1,J2,8,CAN_L,kiv_0.5sq,Yellow");
    let files = run(&d, "", || {
        call("create-formboard", json!({
            "include_all": true, "create_cad_sketch": false, "output_mode": "write_all", "file_prefix": "t", "create_3d_flat": false
        }));
        host::take_mock_files()
    });
    let html = String::from_utf8(files.iter().find(|f| f.1 == "t.html").unwrap().2.clone()).unwrap();
    for text in ["CAN_H", "CAN_L", "BLU", "YEL", "J2-7", "J2-8", "J1-1"] {
        assert!(html.contains(text), "{text}");
    }
    let dxf = String::from_utf8_lossy(&files.iter().find(|f| f.1 == "t.dxf").unwrap().2).to_string();
    let rows: Vec<&str> = dxf.lines().filter(|l| l.contains("CAN_")).collect();
    assert_eq!(rows.len(), 4, "전선마다 양쪽 커넥터에 한 줄씩: {rows:?}");
}

// ── 12. 넷리스트 경고 ─────────────────────────────────────────────

#[test]
fn netlist_warns_and_skips_only_the_bad_wires() {
    let d = two_ports();
    let r = route(&d, "W1,J1,1,J2,1,A,kiv_0.5sq,Red\nW2,J1,1,J2,2,B,kiv_0.5sq,Zebra\nW2,J1,3,J2,3,C,kiv_99sq,-");
    let w = r["warnings"].to_string();
    for text in ["핀 중복: J1-1", "W1, W2", "'kiv_99sq'", "전선 번호 중복: W2", "'Zebra'"] {
        assert!(w.contains(text), "{text}: {w}");
    }
    assert!(!w.contains("색 '-'"), "{w}");
    assert_eq!(r["skipped_wires"], json!(["W2"]));
    assert_eq!(only_harness(&d).1["wire_count"], json!(2));

    let clean = route(&two_ports(), COLOR_NET);
    assert_eq!(clean["warnings"], json!([]));
}

// ── 13. 하네스별 전류 ─────────────────────────────────────────────

fn two_gauges() -> Doc {
    doc(json!({
        "H_R1": rec(straight(), json!({ "wire_spec": "kiv_16sq", "display_name": "주전원" })),
        "H_R2": rec(straight(), json!({ "wire_spec": "kiv_0.5sq" }))
    }))
}

fn report<'a>(r: &'a Value, id: &str) -> &'a Value {
    r["reports"].as_array().unwrap().iter().find(|x| x["harness_id"] == id).unwrap()
}

#[test]
fn full_drc_never_spreads_one_current_over_every_harness() {
    let d = two_gauges();
    let all = json!({ "check_all_harnesses": true, "check_interference": false, "load_current_a": 40.0 });
    let r = run(&d, "", || call("check-harness-drc", all));
    assert_eq!(report(&r, "H_R2")["ampacity_status"], json!("SKIPPED"));
    assert_eq!(r["no_current_harnesses"], json!(["H_R1", "H_R2"]));
}

#[test]
fn drc_stores_and_reuses_the_current_of_each_harness() {
    let d = two_gauges();
    let check = |extra: Value| {
        let mut p = json!({ "check_all_harnesses": true, "check_interference": false, "system_voltage_v": 220.0 });
        merge(&mut p, &extra);
        run(&d, "", || call("check-harness-drc", p))
    };
    check(json!({ "harness_currents": "주전원=40A, h_r2 = 0.5" }));
    let r = check(json!({}));
    assert_eq!(report(&r, "H_R1")["load_current_a"], json!(40.0));
    assert_eq!(report(&r, "H_R2")["load_current_a"], json!(0.5));
    assert_eq!(report(&r, "H_R2")["ampacity_status"], json!("OK"));
    // 하나만 검사하며 넣은 값도 저장됩니다.
    check(json!({ "check_all_harnesses": false, "harness_id": "H_R2", "load_current_a": 30.0 }));
    let r = check(json!({}));
    assert_eq!(report(&r, "H_R2")["ampacity_status"], json!("OVERLOAD"));
    // 0은 지우기입니다.
    let r = check(json!({ "harness_currents": "H_R2=0" }));
    assert_eq!(r["no_current_harnesses"], json!(["H_R2"]));
}

#[test]
fn drc_rejects_unreadable_harness_currents() {
    for bad in ["H_R1", "H_R9=3", "H_R1=abc", "H_R1=-2"] {
        let p = json!({ "check_all_harnesses": true, "harness_currents": bad }).to_string();
        assert!(run(&two_gauges(), "", || execute_entry("check-harness-drc", &p)).is_err(), "{bad}");
    }
}

// ── 14. 온도 보정 ─────────────────────────────────────────────────

#[test]
fn temperature_derating_follows_the_insulation() {
    let f = drc_mod::temp_derating_factor;
    for t in [-10.0, 30.0, 45.0, 65.0] {
        let old = (((70.0 - t) / 40.0_f64).max(0.1)).sqrt().clamp(0.35, 1.22);
        assert!((f(t, 70.0) - old).abs() < 0.005, "70°C PVC는 이전과 같아야 합니다 ({t})");
    }
    assert!(f(60.0, 200.0) > 0.9 && f(60.0, 70.0) < 0.55);
    assert_eq!(f(90.0, 70.0), 0.0);
    for (id, max) in [("kiv_1.5sq", 70.0), ("coax_rg316", 200.0), ("coax_rg58", 70.0)] {
        if let Some(w) = specs::find_wire_resolved(id) {
            assert_eq!(w.max_temp_c, max, "{id}");
        }
    }
}

#[test]
fn drc_fails_a_wire_hotter_than_its_insulation_allows() {
    let hot = json!({ "ambient_temp_c": 90.0, "check_interference": false });
    let r = drc(rec(straight(), json!({})), hot.clone(), "");
    assert_eq!(r["reports"][0]["status"], json!("NG"), "{r}");
    let silicone = "silicone_awg16";
    let r = drc(rec(straight(), json!({ "wire_spec": silicone })), hot, "");
    assert_eq!(r["reports"][0]["status"], json!("PASS"), "{r}");
}

// ── 15. CP949 ────────────────────────────────────────────────────

#[test]
fn korean_excel_csv_files_are_readable() {
    let text = "전선번호,출발,핀,도착,핀,신호,규격,색\r\nW1,J1,1,J2,1,주전원 똠,kiv_0.5sq,빨강\r\n";
    let (cp949, _, bad) = encoding_rs::EUC_KR.encode(text);
    assert!(!bad && std::str::from_utf8(&cp949).is_err());
    let d = two_ports();
    let r = run(&d, "", || {
        host::seed_mock_read_file("bom-export", "a.csv", cp949.to_vec());
        call("import-wire-netlist", json!({ "source_mode": "file_csv", "csv_filename": "a.csv" }))
    });
    assert_eq!(r["warnings"], json!([]));
    assert_eq!(d.borrow()["document"]["netlist"][0]["signal"], json!("주전원 똠"));

    assert!(formboard_mod::decode_csv_bytes(b"PK\x03\x04\x00\x00").is_none());
    assert!(formboard_mod::decode_csv_bytes(&[0xFF, 0xFE, b'W', 0]).is_none());
    let bom = formboard_mod::decode_csv_bytes("\u{feff}전선번호,출발,도착\nW1,J1,J2".as_bytes()).unwrap();
    assert_eq!(formboard_mod::parse_netlist_csv(&bom).len(), 1);
}

// ── 16. 넷리스트와 3D 대조표 ──────────────────────────────────────

const CMP_NET: &str = "W1,J1,1,J2,1,A,kiv_0.5sq,Red\nW2,J1,2,J2,2,B,kiv_0.5sq,Blue\nW3,J1,3,J2,3,C,kiv_0.5sq,Green";

fn cmp(d: &Doc, params: Value) -> Value {
    let mut p = params;
    if let Some(obj) = p.as_object_mut() {
        obj.insert("netlist_mode".to_string(), json!("compare"));
    }
    run(d, "", || call("import-wire-netlist", p))
}

fn paste(net: &str) -> Value {
    json!({ "source_mode": "paste_csv", "netlist_text": net })
}

/// (판정, 전선, 내용)
fn rows(r: &Value) -> Vec<(String, String, String)> {
    let s = |v: &Value| v.as_str().unwrap().to_string();
    r["rows"].as_array().unwrap().iter().map(|x| (s(&x["status"]), s(&x["wire_id"]), s(&x["detail"]))).collect()
}

fn assert_row(r: &Value, status: &str, wire: &str, detail: &str) {
    assert!(rows(r).iter().any(|x| x.0 == status && x.1 == wire && x.2.contains(detail)), "{status} {wire} {detail}: {:#?}", rows(r));
}

fn plain(from: Value, to: Value, extra: Value) -> Value {
    let mut r = rec(straight(), json!({ "from_port": from, "to_port": to, "wire_spec": "kiv_0.5sq" }));
    merge(&mut r, &extra);
    r
}

fn manual(harnesses: Value) -> Doc {
    Rc::new(RefCell::new(json!({ "document": { "harnesses": harnesses, "connectors": { "J1": {}, "J2": {}, "J3": {} } } })))
}

#[test]
fn compare_matches_a_freshly_routed_netlist_and_changes_nothing() {
    let d = two_ports();
    route(&d, CMP_NET);
    let before = d.borrow().clone();
    let r = cmp(&d, json!({}));
    assert!(rows(&r).iter().all(|x| x.0 == "일치"), "{:#?}", rows(&r));
    assert_eq!(rows(&r).len(), 3);
    assert_eq!(*d.borrow(), before);
    // 포트 방향을 반대로 적어도 같은 연결입니다.
    let r = cmp(&d, paste("W1,J2,1,J1,1,A,0.5sq,빨강\nW2,J2,2,J1,2,B,kiv_0.5sq,BU\nW3,J2,3,J1,3,C,kiv_0.5sq,"));
    assert!(rows(&r).iter().all(|x| x.0 == "일치"), "{:#?}", rows(&r));
}

#[test]
fn compare_lists_every_kind_of_change() {
    let d = two_ports();
    route(&d, CMP_NET);
    let r = cmp(&d, paste(
        "W1,J1,1,J2,9,A,kiv_0.75sq,Black\nW2,J1,2,J2,2,B2,kiv_0.5sq,Blue\nW30,J1,3,J2,3,C,kiv_0.5sq,Green\nW4,J1,4,J2,4,D,kiv_0.5sq,Red\nW5,J1,5,J9,5,E,kiv_0.5sq,Red",
    ));
    for text in ["J2 핀이 다름: 3D는 1", "규격이 다름", "색이 다름: 3D는 RED"] {
        assert_row(&r, "차이", "W1", text);
    }
    assert_row(&r, "차이", "W2", "신호가 다름: 3D는 B");
    assert_row(&r, "차이", "W30", "전선 번호가 다름: 3D는 W3");
    assert_row(&r, "누락", "W4", "3D 배선 없음");
    assert_row(&r, "누락", "W5", "J9");
    assert_eq!(rows(&r).len(), 5, "{:#?}", rows(&r));
    assert_eq!(r["overall_status"], json!("MISMATCH"));

    let r = cmp(&d, paste("W1,J1,1,J2,1,A,kiv_0.5sq,Red\nW2,J1,2,J2,2,B,kiv_0.5sq,Blue"));
    assert_row(&r, "넷리스트에 없음", "W3", "지워진 전선");
}

#[test]
fn compare_finds_wires_routed_twice() {
    let d = two_ports();
    route(&d, CMP_NET);
    let (_, copy) = only_harness(&d);
    d.borrow_mut()["document"]["harnesses"]["H_R9999"] = copy;
    let r = cmp(&d, json!({}));
    assert_eq!((&r["counts"]["일치"], &r["counts"]["중복 배선"]), (&json!(3), &json!(3)), "{:#?}", rows(&r));
}

#[test]
fn compare_counts_cores_of_harnesses_without_wire_ids() {
    let d = manual(json!({
        "H1": plain(json!("J1"), json!("J2"), json!({ "wire_count": 2 })),
        "H2": plain(Value::Null, Value::Null, json!({}))
    }));
    let r = cmp(&d, paste(CMP_NET));
    assert_eq!((&r["counts"]["연결만 확인"], &r["counts"]["누락"]), (&json!(2), &json!(1)), "{:#?}", rows(&r));
    assert_row(&r, "넷리스트에 없음", "", "포트에 연결되지 않음");
    let r = cmp(&d, paste("W1,J1,1,J2,1,A,kiv_16sq,Red"));
    assert_row(&r, "차이", "W1", "규격이 다름");
    assert_row(&r, "넷리스트에 없음", "", "1심");
}

#[test]
fn compare_follows_a_branch_back_to_the_main_harness() {
    let d = manual(json!({
        "H1": plain(json!("J1"), Value::Null, json!({ "wire_count": 2 })),
        "H2": plain(json!("H1@End(Sub1C)"), json!("J2"), json!({ "parent_harness_id": "H1", "attach_mode": "end_continue" })),
        "H3": plain(json!("H1@End(Sub1C)"), json!("J3"), json!({ "parent_harness_id": "H1", "attach_mode": "end_continue" }))
    }));
    let r = cmp(&d, paste("W1,J1,1,J2,1,A,kiv_0.5sq,Red\nW2,J1,2,J3,1,B,kiv_0.5sq,Blue"));
    assert_eq!(r["counts"]["연결만 확인"], json!(2), "{:#?}", rows(&r));
    assert_eq!(rows(&r).len(), 2, "분기로 나간 메인 심선은 남는 전선이 아닙니다: {:#?}", rows(&r));
}

#[test]
fn compare_checks_lengths_ports_and_missing_bodies() {
    let d = manual(json!({
        "H1": plain(json!("J1"), json!("J2"), json!({ "body": "B1" })),
        "H2": plain(json!("J1"), json!("J3"), json!({ "body": "Gone", "all_bodies": ["Gone"] }))
    }));
    d.borrow_mut()["document"]["connectors"]["J2"] = json!({ "cable_port": { "xyz_mm": [1000.0, 40.0, 0.0] } });
    let net = |len: &str| paste(&format!("W1,J1,1,J2,1,A,kiv_0.5sq,Red,{len}\nW2,J1,2,J3,1,B,kiv_0.5sq,Blue"));
    let r = cmp(&d, net("1050"));
    assert_row(&r, "주의", "W1", "J2 포트에서 40mm");
    assert_row(&r, "주의", "W2", "기록만 남아");
    assert!(!r["rows"][0]["detail"].as_str().unwrap().contains("넷리스트보다"), "{r}");
    assert_row(&cmp(&d, net("2000")), "주의", "W1", "900mm 짧음");
    assert_row(&cmp(&d, net("500")), "주의", "W1", "500mm 긺");
    // 바디가 하나도 안 보이면 줄마다 경고하지 않고 따로 알립니다.
    d.borrow_mut()["document"]["harnesses"]["H1"]["body"] = json!("X");
    d.borrow_mut()["document"]["harnesses"]["H1"]["all_bodies"] = json!(["X"]);
    let r = cmp(&d, net(""));
    assert!(r["body_note"].as_str().unwrap().contains("기록만으로"));
    assert_row(&r, "연결만 확인", "W2", "기록이 없음");
}

#[test]
fn compare_skips_a_merged_cover_while_its_sources_exist() {
    let d = manual(json!({
        "H1": plain(json!("J1"), json!("J2"), json!({})),
        "H2": plain(json!("J1"), json!("J3"), json!({})),
        "H3": plain(json!("MERGE_S(H1+H2)"), json!("MERGE_E(H1+H2)"), json!({ "merged_from": ["H1", "H2"], "wire_count": 2 }))
    }));
    let r = cmp(&d, paste("W1,J1,1,J2,1,A,kiv_0.5sq,Red\nW2,J1,2,J3,1,B,kiv_0.5sq,Blue"));
    assert_eq!(rows(&r).len(), 2, "{:#?}", rows(&r));
}

#[test]
fn compare_writes_csv_and_escaped_html() {
    let d = two_ports();
    route(&d, CMP_NET);
    let files = run(&d, "", || {
        call("import-wire-netlist", {
            let mut v = paste("W1,J1,1,J2,1,\"<b>A,1\",kiv_0.5sq,Red\nW4,J1,4,J2,4,D,kiv_0.5sq,Red");
            v["netlist_mode"] = json!("compare");
            v
        });
        host::take_mock_files()
    });
    let get = |name: &str| String::from_utf8(files.iter().find(|f| f.1 == name).unwrap().2.clone()).unwrap();
    let csv = get("netlist_check.csv");
    assert!(csv.starts_with("\u{feff}판정,전선번호,") && csv.contains("\"<b>A,1\""), "{csv}");
    assert_eq!(csv.lines().count(), 1 + 4);
    let html = get("netlist_check.html");
    assert!(html.contains("&lt;b&gt;A,1") && !html.contains("<b>A,1"));
    assert!(html.find("누락</td>").unwrap() < html.find("차이</td>").unwrap());
}

#[test]
fn compare_dialog_shows_the_counts_and_needs_a_netlist() {
    let d = two_ports();
    let hook = |mut v: Value| {
        if let Some(obj) = v.as_object_mut() {
            obj.insert("netlist_mode".to_string(), json!("compare"));
        }
        run(&d, "", || update_dialog_fields("import-wire-netlist", &v.to_string()).unwrap())
    };
    assert!(hook(json!({})).contains("비교할 넷리스트가 없습니다"));
    assert!(run(&d, "", || execute_entry("import-wire-netlist", r#"{"netlist_mode":"compare"}"#)).is_err());
    route(&d, CMP_NET);
    assert!(hook(json!({})).contains("전선 3개: 일치 3"));
    assert!(hook(paste("W9,J1,7,J2,7,Z,kiv_0.5sq,Red")).contains("누락 1"));
}
