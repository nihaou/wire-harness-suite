//! 하네스 통합 관리 도킹 패널 (v1.1.0: ui@0.1 + forms@0.1 + design@0.1)
//!
//! - 실시간 하네스 목록 테이블(ID, 규격, 길이, 피복, 상태) + 선택 요약 폼 + 원클릭 툴바
//! - 행 클릭 시 3D 뷰포트에서 해당 하네스 바디 자동 강조(`select.set`)
//! - 툴바 버튼 또는 행 더블클릭 시 `forms.open`으로 규격 수정/경로 편집/피복 관리/삭제 다이얼로그 즉시 열기
//! - `design.changed` 리스너(`sync-harness-panel`, `effect: "read"`)로 설계 변경/Undo 시 자동 동기화

use std::cell::RefCell;
use std::collections::HashMap;
use serde::Serialize;
use serde_json::{json, Value};

use crate::host::{
    self, HostUiEvent, Level, PluginError, UiDatum, UiEventKind, UiValue,
};

pub const PANEL_ID: &str = "harness-manager";
const SELECTED_HID_KEY: &str = "panel_selected_hid";

thread_local! {
    static LAST_UI_EVENT: RefCell<Option<HostUiEvent>> = const { RefCell::new(None) };
}

#[cfg(all(test, not(target_arch = "wasm32")))]
pub fn reset_last_event_for_test() {
    LAST_UI_EVENT.with(|ev| *ev.borrow_mut() = None);
}

#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "lowercase")]
#[allow(dead_code)]
pub enum DockZone {
    Left,
    Right,
    Bottom,
}

#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "lowercase")]
#[allow(dead_code)]
pub enum PanelFieldKind {
    Number,
    Length,
    Angle,
    Text,
    Toggle,
    Choice,
    Selection,
}

#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "lowercase")]
#[allow(dead_code)]
pub enum PanelSelectionMode {
    None,
    Single,
    Multi,
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelButton {
    pub label: String,
    pub icon: Option<String>,
    pub entry: String,
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelField {
    pub key: String,
    pub label: String,
    pub kind: PanelFieldKind,
    pub choices: Vec<String>,
    pub on_change: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelForm {
    pub bind: String,
    pub fields: Vec<PanelField>,
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelColumn {
    pub key: String,
    pub label: String,
    pub unit: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelTable {
    pub bind: String,
    pub row_id: String,
    pub columns: Vec<PanelColumn>,
    pub select: PanelSelectionMode,
    pub on_select: Option<String>,
    pub on_edit: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "snake_case")]
#[allow(dead_code)]
pub enum PanelWidget {
    Group(Vec<u32>),
    Toolbar(Vec<PanelButton>),
    Form(PanelForm),
    Table(PanelTable),
    Text(String),
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelNode {
    pub widget: PanelWidget,
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelLayout {
    pub root: u32,
    pub nodes: Vec<PanelNode>,
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelSpecDecl {
    pub id: String,
    pub title: String,
    pub zones: Vec<DockZone>,
    pub layout: PanelLayout,
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelDeclarations {
    pub ui_version: u32,
    pub panels: Vec<PanelSpecDecl>,
    pub workspaces: Vec<Value>,
}

/// Returns the static panel declaration. Must match `plugin.json["runtime"]["ui"]` identically.
#[allow(dead_code)]
pub fn panel_declaration() -> PanelDeclarations {
    PanelDeclarations {
        ui_version: 1,
        panels: vec![PanelSpecDecl {
            id: PANEL_ID.to_string(),
            title: "하네스 관리".to_string(),
            zones: vec![DockZone::Right, DockZone::Left, DockZone::Bottom],
            layout: PanelLayout {
                root: 0,
                nodes: vec![
                    PanelNode {
                        widget: PanelWidget::Group(vec![1, 2, 3, 4]),
                    },
                    PanelNode {
                        widget: PanelWidget::Toolbar(vec![
                            PanelButton {
                                label: "규격·단자".to_string(),
                                icon: None,
                                entry: "panel-open-edit".to_string(),
                            },
                            PanelButton {
                                label: "경로 편집".to_string(),
                                icon: None,
                                entry: "panel-open-route".to_string(),
                            },
                            PanelButton {
                                label: "피복·타이".to_string(),
                                icon: None,
                                entry: "panel-open-sleeve".to_string(),
                            },
                            PanelButton {
                                label: "삭제".to_string(),
                                icon: None,
                                entry: "panel-open-delete".to_string(),
                            },
                            PanelButton {
                                label: "새로고침".to_string(),
                                icon: None,
                                entry: "open-harness-panel".to_string(),
                            },
                        ]),
                    },
                    PanelNode {
                        widget: PanelWidget::Form(PanelForm {
                            bind: "/sel".to_string(),
                            fields: vec![
                                PanelField {
                                    key: "selected".to_string(),
                                    label: "선택 하네스".to_string(),
                                    kind: PanelFieldKind::Text,
                                    choices: Vec::new(),
                                    on_change: None,
                                },
                                PanelField {
                                    key: "total_len".to_string(),
                                    label: "총 길이".to_string(),
                                    kind: PanelFieldKind::Length,
                                    choices: Vec::new(),
                                    on_change: None,
                                },
                                PanelField {
                                    key: "summary".to_string(),
                                    label: "요약".to_string(),
                                    kind: PanelFieldKind::Text,
                                    choices: Vec::new(),
                                    on_change: None,
                                },
                            ],
                        }),
                    },
                    PanelNode {
                        widget: PanelWidget::Table(PanelTable {
                            bind: "/harnesses".to_string(),
                            row_id: "id".to_string(),
                            columns: vec![
                                PanelColumn {
                                    key: "pick".to_string(),
                                    label: "선택".to_string(),
                                    unit: None,
                                },
                                PanelColumn {
                                    key: "id".to_string(),
                                    label: "ID".to_string(),
                                    unit: None,
                                },
                                PanelColumn {
                                    key: "spec".to_string(),
                                    label: "규격".to_string(),
                                    unit: None,
                                },
                                PanelColumn {
                                    key: "length".to_string(),
                                    label: "길이".to_string(),
                                    unit: Some("length".to_string()),
                                },
                                PanelColumn {
                                    key: "sleeves".to_string(),
                                    label: "피복".to_string(),
                                    unit: None,
                                },
                                PanelColumn {
                                    key: "status".to_string(),
                                    label: "상태".to_string(),
                                    unit: None,
                                },
                            ],
                            select: PanelSelectionMode::Single,
                            on_select: Some("open-harness-panel".to_string()),
                            on_edit: Some("panel-open-edit".to_string()),
                        }),
                    },
                    PanelNode {
                        widget: PanelWidget::Text(
                            "행을 클릭하면 3D에서 강조 선택됩니다. 상단 버튼 또는 더블클릭으로 규격·경로·피복을 바로 수정·삭제하세요."
                                .to_string(),
                        ),
                    },
                ],
            },
        }],
        workspaces: Vec::new(),
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
pub fn panel_declaration_json() -> Value {
    serde_json::to_value(panel_declaration()).unwrap_or(Value::Null)
}

#[allow(dead_code)]
pub fn on_ui_event(event: HostUiEvent) -> Result<(), PluginError> {
    LAST_UI_EVENT.with(|slot| *slot.borrow_mut() = Some(event));
    Ok(())
}

fn take_last_event() -> Option<HostUiEvent> {
    LAST_UI_EVENT.with(|slot| slot.borrow_mut().take())
}

fn load_selected_hid() -> Option<String> {
    let raw = host::user_storage_get(SELECTED_HID_KEY).ok().flatten()?;
    if let Ok(s) = serde_json::from_str::<String>(&raw) {
        let t = s.trim();
        if !t.is_empty() {
            return Some(t.to_string());
        }
    }
    let t = raw.trim().trim_matches('"');
    if t.is_empty() {
        None
    } else {
        Some(t.to_string())
    }
}

fn save_selected_hid(hid: &str) {
    if let Ok(encoded) = serde_json::to_string(hid) {
        let _ = host::user_storage_set(SELECTED_HID_KEY, &encoded);
    }
}

fn natural_sort_key(s: &str) -> (String, u64, String) {
    let mut prefix = String::new();
    let mut num = 0u64;
    let mut rest = String::new();
    let mut stage = 0u8;
    for ch in s.chars() {
        match stage {
            0 => {
                if ch.is_ascii_digit() {
                    stage = 1;
                    num = (ch as u8 - b'0') as u64;
                } else {
                    prefix.push(ch);
                }
            }
            1 => {
                if ch.is_ascii_digit() {
                    num = num.saturating_mul(10).saturating_add((ch as u8 - b'0') as u64);
                } else {
                    stage = 2;
                    rest.push(ch);
                }
            }
            _ => rest.push(ch),
        }
    }
    (prefix, num, rest)
}

#[derive(Debug, Clone)]
struct PanelRow {
    id: String,
    spec_label: String,
    length_mm: f64,
    cut_length_mm: f64,
    sleeve_count: usize,
    status: String,
    start_finish: String,
    end_finish: String,
    bodies: Vec<String>,
}

fn load_storage_doc() -> Value {
    let raw = match host::run_command("storage.get", "{}") {
        Ok(r) => r,
        Err(_) => return json!({}),
    };
    let parsed: Value = serde_json::from_str(&raw).unwrap_or(Value::Null);
    if let Some(d) = parsed.get("document").filter(|v| v.is_object()) {
        d.clone()
    } else if let Some(d) = parsed.get("data").filter(|v| v.is_object()) {
        d.clone()
    } else if let Some(d) = parsed.pointer("/result/document").filter(|v| v.is_object()) {
        d.clone()
    } else if let Some(d) = parsed.pointer("/result/data").filter(|v| v.is_object()) {
        d.clone()
    } else if parsed.is_object() {
        parsed
    } else {
        json!({})
    }
}

fn finish_short_kr(f: &str) -> &'static str {
    match f {
        "ring_terminal" => "링단자",
        "pin_terminal" => "핀단자",
        "ferrule" => "페룰",
        "fork_terminal" => "Y단자",
        "vg95234_straight" => "VG스트레이트",
        "vg95234_angle90" => "VG90°",
        "vg95234_receptacle" => "VG리셉터클",
        "heat_shrink" => "열수축",
        "bare_copper" => "나동선",
        _ => "없음",
    }
}

fn collect_panel_rows(doc: &Value) -> Vec<PanelRow> {
    let mut legacy_sleeve_counts: HashMap<String, usize> = HashMap::new();
    if let Some(sleeves) = doc.get("sleeves").and_then(|v| v.as_object()) {
        for (_sid, srec) in sleeves {
            if let Some(hid) = srec.get("harness_id").and_then(|v| v.as_str()) {
                *legacy_sleeve_counts.entry(hid.to_string()).or_insert(0) += 1;
            }
        }
    }

    let mut rows = Vec::new();
    if let Some(harnesses) = doc.get("harnesses").and_then(|v| v.as_object()) {
        for (hid, rec) in harnesses {
            let wire_spec = rec
                .get("wire_spec")
                .and_then(|v| v.as_str())
                .unwrap_or("custom");
            let wire_count = rec
                .get("wire_count")
                .and_then(|v| v.as_u64())
                .unwrap_or(1);
            let bundle_od = rec
                .get("bundle_od_mm")
                .or_else(|| rec.get("bundle_od"))
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let spec_short = crate::specs::find_wire_resolved(wire_spec)
                .map(|w| w.label)
                .unwrap_or_else(|| wire_spec.to_uppercase());
            let spec_label = if bundle_od > 0.1 {
                format!("{spec_short}×{wire_count} (Ø{bundle_od:.1})")
            } else {
                format!("{spec_short}×{wire_count}")
            };

            let length_mm = rec
                .get("measured_length_mm")
                .or_else(|| rec.get("measured_length"))
                .or_else(|| rec.get("estimated_length_mm"))
                .or_else(|| rec.get("estimated_length"))
                .and_then(|v| v.as_f64())
                .filter(|v| v.is_finite() && *v >= 0.0)
                .unwrap_or(0.0);
            let cut_length_mm = rec
                .get("estimated_cut_length_mm")
                .or_else(|| rec.get("cut_length"))
                .and_then(|v| v.as_f64())
                .filter(|v| v.is_finite() && *v >= 0.0)
                .unwrap_or(length_mm);

            let status = rec
                .get("overall_status")
                .and_then(|v| v.as_str())
                .or_else(|| rec.pointer("/feasibility/overall").and_then(|v| v.as_str()))
                .or_else(|| rec.get("status").and_then(|v| v.as_str()))
                .unwrap_or("OK")
                .to_string();

            let start_finish = rec
                .get("terminal_finish")
                .or_else(|| rec.get("start_finish"))
                .and_then(|v| v.as_str())
                .unwrap_or("none")
                .to_string();
            let raw_end = rec
                .get("terminal_end_finish")
                .or_else(|| rec.get("end_finish"))
                .and_then(|v| v.as_str())
                .unwrap_or("same");
            let end_finish = if raw_end == "same" {
                start_finish.clone()
            } else {
                raw_end.to_string()
            };

            let mut bodies: Vec<String> = Vec::new();
            if let Some(arr) = rec.get("all_bodies").and_then(|v| v.as_array()) {
                for b in arr {
                    if let Some(s) = b.as_str().filter(|s| !s.is_empty()) {
                        if !bodies.iter().any(|x| x == s) {
                            bodies.push(s.to_string());
                        }
                    }
                }
            }
            if bodies.is_empty() {
                if let Some(b) = rec
                    .get("body")
                    .or_else(|| rec.get("jacket_body"))
                    .or_else(|| rec.get("body_name"))
                    .and_then(|v| v.as_str())
                    .filter(|s| !s.is_empty())
                {
                    bodies.push(b.to_string());
                }
            }

            let embedded_sleeves = rec
                .get("sleeves")
                .and_then(|v| v.as_array())
                .map(|a| a.len())
                .unwrap_or(0);
            let sleeve_count = embedded_sleeves.max(legacy_sleeve_counts.get(hid).copied().unwrap_or(0));
            rows.push(PanelRow {
                id: hid.clone(),
                spec_label,
                length_mm,
                cut_length_mm,
                sleeve_count,
                status,
                start_finish,
                end_finish,
                bodies,
            });
        }
    }

    rows.sort_by(|a, b| natural_sort_key(&a.id).cmp(&natural_sort_key(&b.id)));
    rows
}

fn push_panel_data(rows: &[PanelRow], selected_hid: Option<&str>) -> Result<(), PluginError> {
    host::ui_clear_data(PANEL_ID)?;
    let total_len: f64 = rows.iter().map(|r| r.length_mm).sum();
    let active_row = selected_hid
        .and_then(|id| rows.iter().find(|r| r.id == id))
        .or_else(|| rows.first());

    let mut updates: Vec<UiDatum> = Vec::with_capacity(rows.len() * 6 + 4);
    match active_row {
        Some(sel) => {
            updates.push(UiDatum {
                path: "/sel/selected".to_string(),
                value: UiValue::Text(format!("{} ({})", sel.id, sel.spec_label)),
            });
            updates.push(UiDatum {
                path: "/sel/total_len".to_string(),
                value: UiValue::Number((total_len * 10.0).round() / 10.0),
            });
            updates.push(UiDatum {
                path: "/sel/summary".to_string(),
                value: UiValue::Text(format!(
                    "총 {}개 · 절단 {:.1}mm · 시작:{} / 끝:{}",
                    rows.len(),
                    sel.cut_length_mm,
                    finish_short_kr(&sel.start_finish),
                    finish_short_kr(&sel.end_finish),
                )),
            });
        }
        None => {
            updates.push(UiDatum {
                path: "/sel/selected".to_string(),
                value: UiValue::Text("(없음)".to_string()),
            });
            updates.push(UiDatum {
                path: "/sel/total_len".to_string(),
                value: UiValue::Number(0.0),
            });
            updates.push(UiDatum {
                path: "/sel/summary".to_string(),
                value: UiValue::Text(
                    "등록된 하네스 없음 — 원클릭 3D 스플라인 하네스로 생성하세요".to_string(),
                ),
            });
        }
    }

    for (idx, row) in rows.iter().enumerate() {
        let is_sel = active_row.is_some_and(|s| s.id == row.id);
        let base = format!("/harnesses/{idx}");
        updates.push(UiDatum {
            path: format!("{base}/pick"),
            value: UiValue::Text(if is_sel { "●".to_string() } else { String::new() }),
        });
        updates.push(UiDatum {
            path: format!("{base}/id"),
            value: UiValue::Text(row.id.clone()),
        });
        updates.push(UiDatum {
            path: format!("{base}/spec"),
            value: UiValue::Text(row.spec_label.clone()),
        });
        updates.push(UiDatum {
            path: format!("{base}/length"),
            value: UiValue::Number((row.length_mm * 10.0).round() / 10.0),
        });
        updates.push(UiDatum {
            path: format!("{base}/sleeves"),
            value: UiValue::Text(if row.sleeve_count > 0 {
                format!("{}개", row.sleeve_count)
            } else {
                "-".to_string()
            }),
        });
        updates.push(UiDatum {
            path: format!("{base}/status"),
            value: UiValue::Text(row.status.clone()),
        });
    }

    host::ui_set_data(PANEL_ID, &updates)
}

fn highlight_row_in_viewport(row: &PanelRow) {
    if row.bodies.is_empty() {
        return;
    }
    let items: Vec<Value> = row
        .bodies
        .iter()
        .map(|b| json!({"type": "body", "name": b}))
        .collect();
    let _ = host::run_command("select.set", &json!({"items": items}).to_string());
}

/// Quietly refresh the docking panel directly from an already-loaded storage document
/// (zero extra `storage.get` calls; safe to call after saving storage in any entry).
pub fn try_refresh_panel_from_doc(doc: &Value) {
    let rows = collect_panel_rows(doc);
    let sel = load_selected_hid();
    let _ = push_panel_data(&rows, sel.as_deref());
}

/// Quietly refresh the docking panel after any harness creation/edit/delete command.
#[allow(dead_code)]
pub fn try_refresh_panel_quietly() {
    let doc = load_storage_doc();
    try_refresh_panel_from_doc(&doc);
}

pub fn execute_panel_entry(entry: &str, _params: &str) -> Result<String, PluginError> {
    let event = take_last_event();
    let doc = load_storage_doc();
    let rows = collect_panel_rows(&doc);

    match entry {
        "sync-harness-panel" => {
            // Read-only design.changed listener: NEVER write user-storage or call edit commands.
            let sel = load_selected_hid();
            let _ = push_panel_data(&rows, sel.as_deref());
            Ok(json!({
                "ok": true,
                "panel": PANEL_ID,
                "count": rows.len(),
            })
            .to_string())
        }
        "open-harness-panel" => {
            let mut selected = load_selected_hid();
            let mut highlight_now = false;
            if let Some(ref ev) = event {
                if ev.event == UiEventKind::Select {
                    if let Some(ref row_id) = ev.row {
                        if rows.iter().any(|r| r.id == *row_id) {
                            selected = Some(row_id.clone());
                            save_selected_hid(row_id);
                            highlight_now = true;
                        }
                    }
                }
            }
            if selected
                .as_ref()
                .is_none_or(|id| !rows.iter().any(|r| r.id == *id))
            {
                selected = rows.first().map(|r| r.id.clone());
                if let Some(ref id) = selected {
                    save_selected_hid(id);
                }
            }

            if highlight_now {
                if let Some(sel_row) = selected.as_ref().and_then(|id| rows.iter().find(|r| r.id == *id)) {
                    highlight_row_in_viewport(sel_row);
                    host::log(
                        Level::Info,
                        &format!(
                            "[Harness-Panel] {} 선택됨 ({}, {:.1}mm)",
                            sel_row.id, sel_row.spec_label, sel_row.length_mm
                        ),
                    );
                }
            } else {
                let _ = host::ui_show_panel(PANEL_ID, true);
            }

            let _ = push_panel_data(&rows, selected.as_deref());
            Ok(json!({
                "ok": true,
                "panel": PANEL_ID,
                "selected": selected,
                "count": rows.len(),
            })
            .to_string())
        }
        "panel-open-edit"
        | "panel-open-route"
        | "panel-open-sleeve"
        | "panel-open-delete" => {
            let target_entry = match entry {
                "panel-open-edit" => "edit-harness",
                "panel-open-route" => "edit-route-points",
                "panel-open-sleeve" => "add-sleeve-cover",
                "panel-open-delete" => "delete-harness",
                _ => "edit-harness",
            };

            let mut selected = event
                .as_ref()
                .and_then(|ev| ev.row.clone())
                .filter(|id| rows.iter().any(|r| r.id == *id))
                .or_else(|| {
                    load_selected_hid().filter(|id| rows.iter().any(|r| r.id == *id))
                })
                .or_else(|| rows.first().map(|r| r.id.clone()));

            let Some(hid) = selected.take() else {
                let _ = push_panel_data(&rows, None);
                host::log(
                    Level::Warn,
                    "[Harness-Panel] 선택할 하네스가 없습니다. 먼저 하네스를 생성해 주세요.",
                );
                return Ok(json!({
                    "ok": false,
                    "reason": "no_harnesses",
                    "target_entry": target_entry,
                })
                .to_string());
            };

            save_selected_hid(&hid);
            if let Some(sel_row) = rows.iter().find(|r| r.id == hid) {
                highlight_row_in_viewport(sel_row);
            }
            let _ = push_panel_data(&rows, Some(&hid));

            let open_params = json!({"harness_id": hid}).to_string();
            let form_opened = match host::forms_open(target_entry, &open_params) {
                Ok(()) => true,
                Err(PluginError::Unsupported(_)) => {
                    host::log(
                        Level::Info,
                        &format!(
                            "[Harness-Panel] {} 대상으로 `{target_entry}` 폼 열기 요청 (비대화형 환경)",
                            hid
                        ),
                    );
                    false
                }
                Err(e) => return Err(e),
            };

            Ok(json!({
                "ok": true,
                "selected": hid,
                "target_entry": target_entry,
                "form_opened": form_opened,
            })
            .to_string())
        }
        other => Err(PluginError::InvalidInput(host::FieldFailure {
            field: "entry".to_string(),
            reason: format!("알 수 없는 패널 엔트리: {other}"),
        })),
    }
}
