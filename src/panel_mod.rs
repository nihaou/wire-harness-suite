//! 하네스 통합 관리 원스톱 도킹 패널 (v1.2.0 — SolidCraft 0.76.0 `ui-v2` + `forms@0.1` + `design@0.1`)
//!
//! - 리본 1-클릭 즉시 열기 (`x-solidcraft-dialog: false`)
//! - 부모 트렁크 → 소묶음 → 개별 심선 계층 트리 들여쓰기(`indent`) + 다중 행 선택(`select: "multi"`)
//! - 팝업 없는 **인라인 빠른 수정 폼(`on_change: "panel-quick-edit"`)**: 전선 규격·심수·외피 색상·시작/끝 단자·탈피 즉시 반영
//! - **원클릭 3D 마우스 드래그**: `[3D 드래그]` → 뷰포트 제어점 드래그 → 자동 점등된 `[드래그 반영]` 클릭으로 3단계 완료
//! - `ui-v2` 상태 연동 버튼(`enabled: {"bind": "/has_sel" | "/has_multi" | "/has_drag"}`)
//! - 다중 선택 시 1-클릭 `[병렬 정렬]`(`bunch_wires`) 및 `[피복·타이]`(공통구간 `dress_shared_run` 자동 연동)
//! - 읽기 전용 `design.changed` 리스너(`sync-harness-panel`)로 설계 변경·Undo/Redo 시 자동 동기화

use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use serde::Serialize;
use serde_json::{json, Value};

use crate::host::{
    self, HostUiEvent, Level, PluginError, UiDatum, UiEventKind, UiValue,
};

pub const PANEL_ID: &str = "harness-manager";
const SELECTED_HIDS_KEY: &str = "panel_selected_hids";
const LEGACY_SELECTED_HID_KEY: &str = "panel_selected_hid";

const QUICK_WIRE_SPECS: &[&str] = &[
    "kiv_0.5sq",
    "kiv_0.75sq",
    "kiv_1.5sq",
    "kiv_2.5sq",
    "kiv_4.0sq",
    "kiv_6sq",
    "kiv_10sq",
    "kiv_16sq",
    "kiv_25sq",
    "kiv_35sq",
    "kiv_50sq",
    "vctf_0.75sq",
    "vctf_1.25sq",
    "vctf_2.0sq",
    "awg22",
    "awg20",
    "awg18",
    "awg16",
    "ul1007_awg22",
    "ul1007_awg18",
];

const QUICK_COLORS: &[&str] = &[
    "auto", "black", "gray", "white", "red", "orange", "yellow", "green", "blue", "purple",
    "brown", "pink", "sky",
];

const QUICK_START_FINISHES: &[&str] = &[
    "none",
    "ring_terminal",
    "pin_terminal",
    "fork_terminal",
    "ferrule",
    "bare_copper",
    "crimp_sleeve",
];

const QUICK_END_FINISHES: &[&str] = &[
    "same",
    "none",
    "ring_terminal",
    "pin_terminal",
    "fork_terminal",
    "ferrule",
    "bare_copper",
    "crimp_sleeve",
];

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
#[serde(untagged)]
#[allow(dead_code)]
pub enum BindableBool {
    Literal(bool),
    Binding { bind: String },
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelButton {
    pub label: String,
    pub icon: Option<String>,
    pub entry: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub enabled: Option<BindableBool>,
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
    #[serde(skip_serializing_if = "Option::is_none")]
    pub default_height: Option<f32>,
    pub layout: PanelLayout,
}

#[derive(Debug, Clone, Serialize)]
#[allow(dead_code)]
pub struct PanelDeclarations {
    pub ui_version: u32,
    pub panels: Vec<PanelSpecDecl>,
    pub workspaces: Vec<Value>,
}

fn bind_flag(path: &str) -> Option<BindableBool> {
    Some(BindableBool::Binding {
        bind: path.to_string(),
    })
}

/// Returns the static `ui-v2` panel declaration. Must match `plugin.json["runtime"]["ui"]` identically.
#[allow(dead_code)]
pub fn panel_declaration() -> PanelDeclarations {
    let quick_edit = Some("panel-quick-edit".to_string());
    PanelDeclarations {
        ui_version: 1,
        panels: vec![PanelSpecDecl {
            id: PANEL_ID.to_string(),
            title: "하네스 관리".to_string(),
            zones: vec![DockZone::Right, DockZone::Left, DockZone::Bottom],
            default_height: Some(420.0),
            layout: PanelLayout {
                root: 0,
                nodes: vec![
                    PanelNode {
                        widget: PanelWidget::Group(vec![1, 2, 3, 4, 5]),
                    },
                    PanelNode {
                        widget: PanelWidget::Toolbar(vec![
                            PanelButton {
                                label: "경로 편집(M이동)".to_string(),
                                icon: None,
                                entry: "panel-drag-start".to_string(),
                                enabled: bind_flag("/has_sel"),
                            },
                            PanelButton {
                                label: "점 추가·삭제".to_string(),
                                icon: None,
                                entry: "edit-route-points".to_string(),
                                enabled: bind_flag("/has_sel"),
                            },
                            PanelButton {
                                label: "반영/완료".to_string(),
                                icon: None,
                                entry: "panel-drag-apply".to_string(),
                                enabled: bind_flag("/has_drag"),
                            },
                            PanelButton {
                                label: "병렬 정렬".to_string(),
                                icon: None,
                                entry: "panel-multi-bunch".to_string(),
                                enabled: bind_flag("/has_multi"),
                            },
                            PanelButton {
                                label: "피복·타이".to_string(),
                                icon: None,
                                entry: "panel-open-sleeve".to_string(),
                                enabled: bind_flag("/has_sel"),
                            },
                            PanelButton {
                                label: "피복 삭제".to_string(),
                                icon: None,
                                entry: "panel-quick-edit".to_string(),
                                enabled: bind_flag("/has_sel"),
                            },
                            PanelButton {
                                label: "상세 수정".to_string(),
                                icon: None,
                                entry: "panel-open-edit".to_string(),
                                enabled: bind_flag("/has_sel"),
                            },
                            PanelButton {
                                label: "삭제".to_string(),
                                icon: None,
                                entry: "panel-open-delete".to_string(),
                                enabled: bind_flag("/has_sel"),
                            },
                            PanelButton {
                                label: "새로고침".to_string(),
                                icon: None,
                                entry: "open-harness-panel".to_string(),
                                enabled: None,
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
                                    label: "상태 요약".to_string(),
                                    kind: PanelFieldKind::Text,
                                    choices: Vec::new(),
                                    on_change: None,
                                },
                            ],
                        }),
                    },
                    PanelNode {
                        widget: PanelWidget::Form(PanelForm {
                            bind: "/quick".to_string(),
                            fields: vec![
                                PanelField {
                                    key: "wire_spec".to_string(),
                                    label: "빠른 규격".to_string(),
                                    kind: PanelFieldKind::Choice,
                                    choices: QUICK_WIRE_SPECS.iter().map(|s| s.to_string()).collect(),
                                    on_change: quick_edit.clone(),
                                },
                                PanelField {
                                    key: "wire_count".to_string(),
                                    label: "심수".to_string(),
                                    kind: PanelFieldKind::Number,
                                    choices: Vec::new(),
                                    on_change: quick_edit.clone(),
                                },
                                PanelField {
                                    key: "jacket_color".to_string(),
                                    label: "외피 색상".to_string(),
                                    kind: PanelFieldKind::Choice,
                                    choices: QUICK_COLORS.iter().map(|s| s.to_string()).collect(),
                                    on_change: quick_edit.clone(),
                                },
                                PanelField {
                                    key: "start_finish".to_string(),
                                    label: "시작 단자".to_string(),
                                    kind: PanelFieldKind::Choice,
                                    choices: QUICK_START_FINISHES.iter().map(|s| s.to_string()).collect(),
                                    on_change: quick_edit.clone(),
                                },
                                PanelField {
                                    key: "end_finish".to_string(),
                                    label: "끝 단자".to_string(),
                                    kind: PanelFieldKind::Choice,
                                    choices: QUICK_END_FINISHES.iter().map(|s| s.to_string()).collect(),
                                    on_change: quick_edit.clone(),
                                },
                                PanelField {
                                    key: "strip_jacket".to_string(),
                                    label: "양단 탈피".to_string(),
                                    kind: PanelFieldKind::Toggle,
                                    choices: Vec::new(),
                                    on_change: quick_edit.clone(),
                                },
                                PanelField {
                                    key: "layer_step".to_string(),
                                    label: "레이어 ↑/↓".to_string(),
                                    kind: PanelFieldKind::Choice,
                                    choices: vec!["유지".to_string(), "↑ 위로 (+1)".to_string(), "↓ 아래로 (-1)".to_string()],
                                    on_change: quick_edit.clone(),
                                },
                                PanelField {
                                    key: "boot_end".to_string(),
                                    label: "회전 대상".to_string(),
                                    kind: PanelFieldKind::Choice,
                                    choices: vec!["시작단".to_string(), "끝단".to_string(), "양단".to_string()],
                                    on_change: quick_edit.clone(),
                                },
                                PanelField {
                                    key: "boot_step".to_string(),
                                    label: "시계/반시계 회전".to_string(),
                                    kind: PanelFieldKind::Choice,
                                    choices: vec![
                                        "유지".to_string(),
                                        "↻ 시계 5°".to_string(),
                                        "↺ 반시계 5°".to_string(),
                                        "↻ 시계 15°".to_string(),
                                        "↺ 반시계 15°".to_string(),
                                        "↻ 시계 45°".to_string(),
                                        "↺ 반시계 45°".to_string(),
                                        "↻ 시계 90°".to_string(),
                                        "↺ 반시계 90°".to_string(),
                                    ],
                                    on_change: quick_edit,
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
                                    key: "layer".to_string(),
                                    label: "레이어".to_string(),
                                    unit: None,
                                },
                                PanelColumn {
                                    key: "status".to_string(),
                                    label: "상태".to_string(),
                                    unit: None,
                                },
                            ],
                            select: PanelSelectionMode::Multi,
                            on_select: Some("open-harness-panel".to_string()),
                            on_edit: Some("panel-open-edit".to_string()),
                        }),
                    },
                    PanelNode {
                        widget: PanelWidget::Text(
                            "행 클릭(다중 선택 지원) → 위 '빠른 규격·심수·색상·단자'로 팝업 없이 즉시 수정하거나, [3D 드래그] → 점 이동 → [드래그 반영]으로 경로를 바로 편집하세요."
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

fn parse_row_csv(raw: &str) -> Vec<String> {
    let mut out = Vec::new();
    for tok in raw.split([',', ';']) {
        let t = tok.trim();
        if !t.is_empty() && !out.iter().any(|x| x == t) {
            out.push(t.to_string());
        }
    }
    out
}

fn parse_ui_value_from_json(v: &Value) -> Option<UiValue> {
    match v {
        Value::Null => None,
        Value::Bool(b) => Some(UiValue::Flag(*b)),
        Value::Number(n) => n
            .as_i64()
            .map(UiValue::Integer)
            .or_else(|| n.as_f64().map(UiValue::Number)),
        Value::String(s) if s == "none" => Some(UiValue::None),
        Value::String(s) => Some(UiValue::Text(s.clone())),
        Value::Object(map) => {
            if let Some(b) = map.get("flag").and_then(|x| x.as_bool()) {
                Some(UiValue::Flag(b))
            } else if let Some(i) = map.get("integer").and_then(|x| x.as_i64()) {
                Some(UiValue::Integer(i))
            } else if let Some(n) = map.get("number").and_then(|x| x.as_f64()) {
                Some(UiValue::Number(n))
            } else if let Some(s) = map.get("text").and_then(|x| x.as_str()) {
                Some(UiValue::Text(s.to_string()))
            } else if let Some(g) = map.get("geometry-ref").and_then(|x| x.as_str()) {
                Some(UiValue::GeometryRef(g.to_string()))
            } else {
                None
            }
        }
        _ => None,
    }
}

/// Extract the unified UI event info from `on_event` (when present) and/or `params` JSON
/// (SolidCraft 0.76.0 delivers `{panel, event, path, row, value}` in `params` too!).
fn resolve_event_context(params_str: &str) -> (Option<UiEventKind>, String, Vec<String>, Option<UiValue>) {
    let last = take_last_event();
    let pval: Value = serde_json::from_str(params_str).unwrap_or(Value::Null);

    let kind = last.as_ref().map(|e| e.event).or_else(|| {
        pval.get("event").and_then(|v| v.as_str()).and_then(|s| match s {
            "press" => Some(UiEventKind::Press),
            "select" => Some(UiEventKind::Select),
            "edit" => Some(UiEventKind::Edit),
            "change" => Some(UiEventKind::Change),
            "enter" => Some(UiEventKind::Enter),
            "exit" => Some(UiEventKind::Exit),
            _ => None,
        })
    });

    let path = last
        .as_ref()
        .map(|e| e.path.clone())
        .filter(|s| !s.is_empty())
        .or_else(|| pval.get("path").and_then(|v| v.as_str()).map(String::from))
        .unwrap_or_default();

    let rows = last
        .as_ref()
        .and_then(|e| e.row.as_deref())
        .map(parse_row_csv)
        .filter(|v| !v.is_empty())
        .or_else(|| {
            pval.get("row")
                .and_then(|v| v.as_str())
                .map(parse_row_csv)
                .filter(|v| !v.is_empty())
        })
        .unwrap_or_default();

    let value = last
        .and_then(|e| e.value)
        .or_else(|| pval.get("value").and_then(parse_ui_value_from_json));

    (kind, path, rows, value)
}

fn load_selected_hids() -> Vec<String> {
    if let Some(raw) = host::user_storage_get(SELECTED_HIDS_KEY).ok().flatten() {
        if let Ok(arr) = serde_json::from_str::<Vec<String>>(&raw) {
            let clean: Vec<String> = arr
                .into_iter()
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty())
                .collect();
            if !clean.is_empty() {
                return clean;
            }
        }
    }
    if let Some(raw) = host::user_storage_get(LEGACY_SELECTED_HID_KEY).ok().flatten() {
        if let Ok(s) = serde_json::from_str::<String>(&raw) {
            let t = s.trim();
            if !t.is_empty() {
                return vec![t.to_string()];
            }
        }
        let t = raw.trim().trim_matches('"');
        if !t.is_empty() {
            return vec![t.to_string()];
        }
    }
    Vec::new()
}

fn save_selected_hids(hids: &[String]) {
    if let Ok(encoded) = serde_json::to_string(hids) {
        let _ = host::user_storage_set(SELECTED_HIDS_KEY, &encoded);
    }
    if let Some(first) = hids.first() {
        if let Ok(encoded) = serde_json::to_string(first) {
            let _ = host::user_storage_set(LEGACY_SELECTED_HID_KEY, &encoded);
        }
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
    parent_id: Option<String>,
    indent: u32,
    wire_spec: String,
    wire_count: u64,
    jacket_color: String,
    strip_jacket: bool,
    spec_label: String,
    length_mm: f64,
    cut_length_mm: f64,
    sleeve_count: usize,
    cross_layer: i32,
    status: String,
    start_finish: String,
    raw_end_finish: String,
    end_finish: String,
    has_pending_drag: bool,
    bodies: Vec<String>,
    raw_rec: Value,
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
        "crimp_sleeve" => "슬리브",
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

    let mut raw_rows: Vec<PanelRow> = Vec::new();
    if let Some(harnesses) = doc.get("harnesses").and_then(|v| v.as_object()) {
        for (hid, rec) in harnesses {
            let wire_spec = rec
                .get("wire_spec")
                .and_then(|v| v.as_str())
                .unwrap_or("kiv_1.5sq")
                .to_string();
            let wire_count = rec
                .get("wire_count")
                .and_then(|v| v.as_u64())
                .unwrap_or(1)
                .max(1);
            let jacket_color = rec
                .get("jacket_color")
                .and_then(|v| v.as_str())
                .unwrap_or("auto")
                .to_string();
            let strip_jacket = rec
                .get("strip_jacket")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            let bundle_od = rec
                .get("bundle_od_mm")
                .or_else(|| rec.get("bundle_od"))
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let spec_short = crate::specs::find_wire_resolved(&wire_spec)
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

            let has_pending_drag = rec.get("edit_sketch").is_some_and(|v| !v.is_null())
                || rec
                    .get("needs_cascade_sync")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);

            let base_status = rec
                .get("overall_status")
                .and_then(|v| v.as_str())
                .or_else(|| rec.pointer("/feasibility/overall").and_then(|v| v.as_str()))
                .or_else(|| rec.get("status").and_then(|v| v.as_str()))
                .unwrap_or("OK");
            let status = if has_pending_drag {
                "드래그중".to_string()
            } else {
                base_status.to_string()
            };

            let start_finish = rec
                .get("terminal_finish")
                .or_else(|| rec.get("start_finish"))
                .and_then(|v| v.as_str())
                .unwrap_or("none")
                .to_string();
            let raw_end_finish = rec
                .get("terminal_end_finish")
                .or_else(|| rec.get("end_finish"))
                .and_then(|v| v.as_str())
                .unwrap_or("same")
                .to_string();
            let end_finish = if raw_end_finish == "same" {
                start_finish.clone()
            } else {
                raw_end_finish.clone()
            };

            let parent_id = rec
                .get("parent_harness_id")
                .and_then(|v| v.as_str())
                .map(str::trim)
                .filter(|s| !s.is_empty() && *s != hid.as_str())
                .map(String::from);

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

            let cross_layer = rec
                .get("cross_layer")
                .and_then(|v| v.as_i64())
                .unwrap_or(0)
                .clamp(-10, 10) as i32;
            raw_rows.push(PanelRow {
                id: hid.clone(),
                parent_id,
                indent: 0,
                wire_spec,
                wire_count,
                jacket_color,
                strip_jacket,
                spec_label,
                length_mm,
                cut_length_mm,
                sleeve_count,
                cross_layer,
                status,
                start_finish,
                raw_end_finish,
                end_finish,
                has_pending_drag,
                bodies,
                raw_rec: rec.clone(),
            });
        }
    }

    // Order into a clean hierarchical parent -> children tree with SolidCraft 0.76.0 `indent` (0..=8)
    raw_rows.sort_by(|a, b| natural_sort_key(&a.id).cmp(&natural_sort_key(&b.id)));
    let id_set: HashSet<String> = raw_rows.iter().map(|r| r.id.clone()).collect();
    let by_id: HashMap<String, PanelRow> = raw_rows.iter().cloned().map(|r| (r.id.clone(), r)).collect();
    let mut children_of: HashMap<String, Vec<String>> = HashMap::new();
    let mut roots: Vec<String> = Vec::new();
    for r in &raw_rows {
        if let Some(ref pid) = r.parent_id {
            if id_set.contains(pid) {
                children_of.entry(pid.clone()).or_default().push(r.id.clone());
                continue;
            }
        }
        roots.push(r.id.clone());
    }

    let mut ordered: Vec<PanelRow> = Vec::with_capacity(raw_rows.len());
    let mut visited: HashSet<String> = HashSet::new();
    fn visit(
        id: &str,
        depth: u32,
        by_id: &HashMap<String, PanelRow>,
        children_of: &HashMap<String, Vec<String>>,
        visited: &mut HashSet<String>,
        out: &mut Vec<PanelRow>,
    ) {
        if !visited.insert(id.to_string()) {
            return;
        }
        if let Some(mut row) = by_id.get(id).cloned() {
            row.indent = depth.min(8);
            out.push(row);
        }
        if let Some(kids) = children_of.get(id) {
            for k in kids {
                visit(k, depth + 1, by_id, children_of, visited, out);
            }
        }
    }
    for root in &roots {
        visit(root, 0, &by_id, &children_of, &mut visited, &mut ordered);
    }
    for r in &raw_rows {
        if !visited.contains(&r.id) {
            visit(&r.id, 0, &by_id, &children_of, &mut visited, &mut ordered);
        }
    }
    ordered
}

fn push_panel_data(rows: &[PanelRow], selected_hids: &[String]) -> Result<(), PluginError> {
    host::ui_clear_data(PANEL_ID)?;
    let total_len: f64 = rows.iter().map(|r| r.length_mm).sum();
    let valid_sel: Vec<&PanelRow> = selected_hids
        .iter()
        .filter_map(|id| rows.iter().find(|r| r.id == *id))
        .collect();
    let active_row = valid_sel.first().copied().or_else(|| rows.first());
    let sel_id_set: HashSet<&str> = if !valid_sel.is_empty() {
        valid_sel.iter().map(|r| r.id.as_str()).collect()
    } else {
        active_row.map(|r| r.id.as_str()).into_iter().collect()
    };
    let pending_drag_cnt = rows.iter().filter(|r| r.has_pending_drag).count();

    let mut updates: Vec<UiDatum> = Vec::with_capacity(rows.len() * 7 + 14);
    // ui-v2 bindable-bool flags for dynamic toolbar enable/disable
    updates.push(UiDatum {
        path: "/has_sel".to_string(),
        value: UiValue::Flag(active_row.is_some()),
    });
    updates.push(UiDatum {
        path: "/has_multi".to_string(),
        value: UiValue::Flag(sel_id_set.len() >= 2),
    });
    updates.push(UiDatum {
        path: "/has_drag".to_string(),
        value: UiValue::Flag(pending_drag_cnt > 0),
    });

    match active_row {
        Some(sel) => {
            let sel_label = if sel_id_set.len() >= 2 {
                let names: Vec<&str> = valid_sel.iter().map(|r| r.id.as_str()).collect();
                format!("{}개 선택 ({})", names.len(), names.join(", "))
            } else {
                format!("{} ({})", sel.id, sel.spec_label)
            };
            let drag_prefix = if pending_drag_cnt > 0 {
                format!("[수정 대기 {pending_drag_cnt}개 → '반영/완료' 클릭!] ")
            } else {
                String::new()
            };
            updates.push(UiDatum {
                path: "/sel/selected".to_string(),
                value: UiValue::Text(sel_label),
            });
            updates.push(UiDatum {
                path: "/sel/total_len".to_string(),
                value: UiValue::Number((total_len * 10.0).round() / 10.0),
            });
            updates.push(UiDatum {
                path: "/sel/summary".to_string(),
                value: UiValue::Text(format!(
                    "{drag_prefix}총 {}개 · 절단 {:.1}mm · 시작:{} / 끝:{}",
                    rows.len(),
                    sel.cut_length_mm,
                    finish_short_kr(&sel.start_finish),
                    finish_short_kr(&sel.end_finish),
                )),
            });

            // Live inline quick-edit form values (bound to /quick/*)
            let q_spec = if QUICK_WIRE_SPECS.contains(&sel.wire_spec.as_str()) {
                sel.wire_spec.as_str()
            } else {
                "kiv_1.5sq"
            };
            let q_color = if QUICK_COLORS.contains(&sel.jacket_color.as_str()) {
                sel.jacket_color.as_str()
            } else {
                "auto"
            };
            let q_sfin = if QUICK_START_FINISHES.contains(&sel.start_finish.as_str()) {
                sel.start_finish.as_str()
            } else {
                "none"
            };
            let q_efin = if QUICK_END_FINISHES.contains(&sel.raw_end_finish.as_str()) {
                sel.raw_end_finish.as_str()
            } else {
                "same"
            };
            updates.push(UiDatum {
                path: "/quick/wire_spec".to_string(),
                value: UiValue::Text(q_spec.to_string()),
            });
            updates.push(UiDatum {
                path: "/quick/wire_count".to_string(),
                value: UiValue::Number(sel.wire_count as f64),
            });
            updates.push(UiDatum {
                path: "/quick/jacket_color".to_string(),
                value: UiValue::Text(q_color.to_string()),
            });
            updates.push(UiDatum {
                path: "/quick/start_finish".to_string(),
                value: UiValue::Text(q_sfin.to_string()),
            });
            updates.push(UiDatum {
                path: "/quick/end_finish".to_string(),
                value: UiValue::Text(q_efin.to_string()),
            });
            updates.push(UiDatum {
                path: "/quick/strip_jacket".to_string(),
                value: UiValue::Flag(sel.strip_jacket),
            });
            updates.push(UiDatum {
                path: "/quick/layer_step".to_string(),
                value: UiValue::Text("유지".to_string()),
            });
            let saved_boot_end = host::user_storage_get("panel_boot_end")
                .ok()
                .flatten()
                .and_then(|raw| serde_json::from_str::<String>(&raw).ok())
                .filter(|s| matches!(s.as_str(), "시작단" | "끝단" | "양단"))
                .unwrap_or_else(|| "시작단".to_string());
            updates.push(UiDatum {
                path: "/quick/boot_end".to_string(),
                value: UiValue::Text(saved_boot_end),
            });
            updates.push(UiDatum {
                path: "/quick/boot_step".to_string(),
                value: UiValue::Text("유지".to_string()),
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
                    "등록된 하네스 없음 — 원클릭 3D 스플라인으로 배선을 생성하세요".to_string(),
                ),
            });
            updates.push(UiDatum {
                path: "/quick/wire_spec".to_string(),
                value: UiValue::Text("kiv_1.5sq".to_string()),
            });
            updates.push(UiDatum {
                path: "/quick/wire_count".to_string(),
                value: UiValue::Number(1.0),
            });
            updates.push(UiDatum {
                path: "/quick/jacket_color".to_string(),
                value: UiValue::Text("auto".to_string()),
            });
            updates.push(UiDatum {
                path: "/quick/start_finish".to_string(),
                value: UiValue::Text("none".to_string()),
            });
            updates.push(UiDatum {
                path: "/quick/end_finish".to_string(),
                value: UiValue::Text("same".to_string()),
            });
            updates.push(UiDatum {
                path: "/quick/strip_jacket".to_string(),
                value: UiValue::Flag(false),
            });
            updates.push(UiDatum {
                path: "/quick/layer_step".to_string(),
                value: UiValue::Text("유지".to_string()),
            });
            let saved_boot_end = host::user_storage_get("panel_boot_end")
                .ok()
                .flatten()
                .and_then(|raw| serde_json::from_str::<String>(&raw).ok())
                .filter(|s| matches!(s.as_str(), "시작단" | "끝단" | "양단"))
                .unwrap_or_else(|| "시작단".to_string());
            updates.push(UiDatum {
                path: "/quick/boot_end".to_string(),
                value: UiValue::Text(saved_boot_end),
            });
            updates.push(UiDatum {
                path: "/quick/boot_step".to_string(),
                value: UiValue::Text("유지".to_string()),
            });
        }
    }

    for (idx, row) in rows.iter().enumerate() {
        let is_sel = sel_id_set.contains(row.id.as_str());
        let base = format!("/harnesses/{idx}");
        if row.indent > 0 {
            updates.push(UiDatum {
                path: format!("{base}/indent"),
                value: UiValue::Integer(row.indent as i64),
            });
        }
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
            path: format!("{base}/layer"),
            value: UiValue::Text(format!("L{}", row.cross_layer)),
        });
        updates.push(UiDatum {
            path: format!("{base}/status"),
            value: UiValue::Text(row.status.clone()),
        });
    }

    host::ui_set_data(PANEL_ID, &updates)
}

fn highlight_rows_in_viewport(rows: &[&PanelRow]) {
    let mut items: Vec<Value> = Vec::new();
    let mut seen: HashSet<&str> = HashSet::new();
    for r in rows {
        for b in &r.bodies {
            if seen.insert(b.as_str()) {
                items.push(json!({"type": "body", "name": b}));
            }
        }
    }
    if !items.is_empty() {
        let _ = host::run_command("select.set", &json!({"items": items}).to_string());
    }
}

fn resolve_target_selection(ev_rows: &[String], all_rows: &[PanelRow]) -> Vec<String> {
    let valid_ev: Vec<String> = ev_rows
        .iter()
        .filter(|id| all_rows.iter().any(|r| r.id == **id))
        .cloned()
        .collect();
    if !valid_ev.is_empty() {
        return valid_ev;
    }
    let stored: Vec<String> = load_selected_hids()
        .into_iter()
        .filter(|id| all_rows.iter().any(|r| r.id == *id))
        .collect();
    if !stored.is_empty() {
        return stored;
    }
    all_rows.first().map(|r| vec![r.id.clone()]).unwrap_or_default()
}

fn build_inline_edit_payload(hid: &str, rec: &Value, field_path: &str, new_val: &UiValue) -> Result<Value, PluginError> {
    let mut payload = json!({
        "harness_id": hid,
        "sizing_mode": rec.get("sizing_mode").and_then(|v| v.as_str()).unwrap_or("wire"),
        "wire_spec": rec.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("kiv_1.5sq"),
        "wire_count": rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1).max(1),
        "custom_od_mm": rec.get("custom_od_mm").and_then(|v| v.as_f64()).unwrap_or(6.0),
        "routing_duty": rec.get("routing_duty").and_then(|v| v.as_str()).unwrap_or("fixed"),
        "bend_mult_override": rec.get("bend_mult_override").and_then(|v| v.as_f64()).unwrap_or(0.0),
        "bend_radius_mm": rec.get("bend_radius_mm").and_then(|v| v.as_f64()).unwrap_or(20.0),
        "harness_style": rec.get("harness_style").and_then(|v| v.as_str()).unwrap_or("solid"),
        "tube_wall_mm": rec.get("tube_wall_mm").and_then(|v| v.as_f64()).unwrap_or(1.0),
        "strip_jacket": rec.get("strip_jacket").and_then(|v| v.as_bool()).unwrap_or(false),
        "auto_strip_length": rec.get("auto_strip_length").and_then(|v| v.as_bool()).unwrap_or(false),
        "strip_start_mm": rec.get("strip_start_mm").and_then(|v| v.as_f64()).unwrap_or(15.0),
        "strip_end_mm": rec.get("strip_end_mm").and_then(|v| v.as_f64()).unwrap_or(15.0),
        "jacket_wall_mm": rec.get("jacket_wall_mm").and_then(|v| v.as_f64()).unwrap_or(1.2),
        "strip_spread_mm": rec.get("strip_spread_mm").and_then(|v| v.as_f64()).unwrap_or(2.0),
        "assign_colors": rec.get("assign_colors").and_then(|v| v.as_bool()).unwrap_or(true),
        "jacket_color": rec.get("jacket_color").and_then(|v| v.as_str()).unwrap_or("auto"),
        "terminal_finish": rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none"),
        "terminal_end_finish": rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same"),
        "ring_bolt_size": rec.get("ring_bolt_size").and_then(|v| v.as_str()).unwrap_or("auto"),
        "terminal_orient": rec.get("terminal_orient").and_then(|v| v.as_str()).unwrap_or("auto"),
        "terminal_anchor": rec.get("terminal_anchor").and_then(|v| v.as_str()).unwrap_or("bolt_center"),
        "terminal_length_mm": rec.get("terminal_length_mm").and_then(|v| v.as_f64()).unwrap_or(10.0),
        "terminal_straight_mm": rec.get("terminal_straight_mm").and_then(|v| v.as_f64()).unwrap_or(2.0),
        "add_marker_sleeves": rec.get("add_marker_sleeves").and_then(|v| v.as_bool()).unwrap_or(false),
        "add_clamps": rec.get("add_clamps").and_then(|v| v.as_bool()).unwrap_or(false),
        "clamp_mode": rec.get("clamp_mode").and_then(|v| v.as_str()).unwrap_or("ends"),
        "clamp_width_mm": rec.get("clamp_width_mm").and_then(|v| v.as_f64()).unwrap_or(8.0),
        "clamp_thickness_mm": rec.get("clamp_thickness_mm").and_then(|v| v.as_f64()).unwrap_or(2.5),
        "end_slack_mm": rec.get("end_slack_mm").and_then(|v| v.as_f64()).unwrap_or(50.0),
        "mid_bulge_mode": "keep",
        "delete_old_body": true,
        "own_component": rec.get("own_component").and_then(|v| v.as_bool()).unwrap_or(false),
        "hide_helper_sketches": rec.get("hide_helper_sketches").and_then(|v| v.as_bool()).unwrap_or(false),
        "group_bodies": rec.get("group_bodies").and_then(|v| v.as_bool()).unwrap_or(false),
        "group_timeline": rec.get("group_timeline").and_then(|v| v.as_bool()).unwrap_or(false)
    });

    match field_path {
        "/quick/wire_spec" => {
            if let UiValue::Text(s) = new_val {
                payload["sizing_mode"] = json!("wire");
                payload["wire_spec"] = json!(s);
            }
        }
        "/quick/wire_count" => {
            let wc = match new_val {
                UiValue::Integer(i) => (*i).clamp(1, 200) as u64,
                UiValue::Number(n) if n.is_finite() => (n.round() as i64).clamp(1, 200) as u64,
                UiValue::Text(s) => s.trim().parse::<i64>().unwrap_or(1).clamp(1, 200) as u64,
                _ => 1,
            };
            payload["wire_count"] = json!(wc);
        }
        "/quick/jacket_color" => {
            if let UiValue::Text(s) = new_val {
                payload["jacket_color"] = json!(s);
            }
        }
        "/quick/start_finish" => {
            if let UiValue::Text(s) = new_val {
                payload["terminal_finish"] = json!(s);
            }
        }
        "/quick/end_finish" => {
            if let UiValue::Text(s) = new_val {
                payload["terminal_end_finish"] = json!(s);
            }
        }
        "/quick/strip_jacket" => {
            let on = match new_val {
                UiValue::Flag(b) => *b,
                UiValue::Integer(i) => *i != 0,
                UiValue::Text(s) => matches!(s.trim().to_ascii_lowercase().as_str(), "true" | "1" | "on"),
                _ => false,
            };
            payload["strip_jacket"] = json!(on);
            if on
                && payload["strip_start_mm"].as_f64().unwrap_or(0.0) <= 0.1
                && payload["strip_end_mm"].as_f64().unwrap_or(0.0) <= 0.1
            {
                payload["auto_strip_length"] = json!(true);
                payload["strip_start_mm"] = json!(15.0);
                payload["strip_end_mm"] = json!(15.0);
            }
        }
        other => {
            return Err(PluginError::InvalidInput(host::FieldFailure {
                field: "path".to_string(),
                reason: format!("지원하지 않는 빠른 수정 필드입니다: {other}"),
            }));
        }
    }
    Ok(payload)
}

pub fn execute_panel_entry(entry: &str, params: &str) -> Result<String, PluginError> {
    let (ev_kind, ev_path, ev_rows, ev_val) = resolve_event_context(params);
    let doc = load_storage_doc();
    let rows = collect_panel_rows(&doc);

    match entry {
        "sync-harness-panel" => {
            // Read-only design.changed listener: NEVER write user-storage or call edit commands.
            let sel = resolve_target_selection(&[], &rows);
            let _ = push_panel_data(&rows, &sel);

            // v1.3.3: 편집 스케치 제어점 이동 감지 시 1회 자동 팝업
            // (forms_open이 성공했을 때만 디바운스 키를 저장해, 스케치 편집 중 일시 거부 시 완료 후 재시도!)
            thread_local! {
                static LAST_AUTO_POPUP_SIG: RefCell<String> = const { RefCell::new(String::new()) };
                static LAST_POPUP_REFUSED_SIG: RefCell<String> = const { RefCell::new(String::new()) };
            }
            let mut popup_candidate: Option<(String, String)> = None;
            let mut any_edit_sk = false;
            for r in &rows {
                let Some(sk) = r.raw_rec.get("edit_sketch").filter(|v| !v.is_null()) else {
                    continue;
                };
                any_edit_sk = true;
                if let Ok((cur_pts, _)) = crate::route_edit_mod::extract_sketch_3d_points_and_kind(sk) {
                    let base_pts: Vec<[f64; 3]> = r
                        .raw_rec
                        .get("raw_guide_waypoints")
                        .or_else(|| r.raw_rec.get("base_waypoints"))
                        .or_else(|| r.raw_rec.get("spline_points"))
                        .and_then(|v| v.as_array())
                        .map(|a| {
                            a.iter()
                                .filter_map(crate::harness_mod::parse_vec3)
                                .collect()
                        })
                        .unwrap_or_default();
                    let moved = cur_pts.len() != base_pts.len()
                        || cur_pts.iter().zip(base_pts.iter()).any(|(a, b)| {
                            crate::harness_mod::dist3(*a, *b) > 0.15
                        });
                    if moved {
                        let sig_parts: Vec<String> = cur_pts
                            .iter()
                            .map(|p| format!("{:.1},{:.1},{:.1}", p[0], p[1], p[2]))
                            .collect();
                        let sig = format!("{}:{}", r.id, sig_parts.join("|"));
                        popup_candidate = Some((r.id.clone(), sig));
                        break;
                    }
                }
            }
            let mut auto_opened = false;
            if !any_edit_sk {
                LAST_AUTO_POPUP_SIG.with(|c| c.borrow_mut().clear());
                LAST_POPUP_REFUSED_SIG.with(|c| c.borrow_mut().clear());
            } else if let Some((hid, sig)) = popup_candidate {
                let already_opened = LAST_AUTO_POPUP_SIG.with(|c| *c.borrow() == sig);
                if !already_opened {
                    let payload = json!({
                        "harness_id": hid,
                        "action": "sync_all_sketches"
                    })
                    .to_string();
                    match host::forms_open("edit-route-points", &payload) {
                        Ok(()) => {
                            LAST_AUTO_POPUP_SIG.with(|c| *c.borrow_mut() = sig);
                            auto_opened = true;
                        }
                        Err(_) => {
                            // 호스트가 백그라운드 리스너 팝업을 일시/정책상 제한한 경우:
                            // LAST_AUTO_POPUP_SIG는 비워 두어 이후 완료 시 재시도하고, 중복 없이 1회 안내 로그 출력
                            let should_log = LAST_POPUP_REFUSED_SIG.with(|c| {
                                let mut prev = c.borrow_mut();
                                if *prev != sig {
                                    *prev = sig;
                                    true
                                } else {
                                    false
                                }
                            });
                            if should_log {
                                host::log(
                                    Level::Info,
                                    &format!(
                                        "[Harness-Panel] {hid} 경로 변경 감지! [하네스 관리] 패널의 [반영/완료] 버튼을 1회 클릭하면 팝업 없이 바로 재생성됩니다."
                                    ),
                                );
                            }
                        }
                    }
                }
            }
            Ok(json!({
                "ok": true,
                "panel": PANEL_ID,
                "count": rows.len(),
                "auto_opened_apply": auto_opened,
            })
            .to_string())
        }
        "open-harness-panel" => {
            let is_select = ev_kind == Some(UiEventKind::Select);
            let selected = resolve_target_selection(&ev_rows, &rows);
            if !selected.is_empty() {
                save_selected_hids(&selected);
            }

            if is_select {
                let sel_rows: Vec<&PanelRow> = selected
                    .iter()
                    .filter_map(|id| rows.iter().find(|r| r.id == *id))
                    .collect();
                highlight_rows_in_viewport(&sel_rows);
                if let Some(first) = sel_rows.first() {
                    host::log(
                        Level::Info,
                        &format!(
                            "[Harness-Panel] {} 선택됨 ({}, {:.1}mm)",
                            selected.join(", "),
                            first.spec_label,
                            first.length_mm
                        ),
                    );
                }
            } else {
                let _ = host::ui_show_panel(PANEL_ID, true);
            }

            let _ = push_panel_data(&rows, &selected);
            Ok(json!({
                "ok": true,
                "panel": PANEL_ID,
                "selected": selected.first().cloned(),
                "selected_ids": selected,
                "count": rows.len(),
            })
            .to_string())
        }
        "panel-quick-edit" => {
            let selected = resolve_target_selection(&ev_rows, &rows);
            let Some(hid) = selected.first().cloned() else {
                let _ = push_panel_data(&rows, &[]);
                host::log(Level::Warn, "[Harness-Panel] 대상 하네스를 먼저 선택해 주세요.");
                return Ok(json!({ "ok": false, "reason": "no_harnesses" }).to_string());
            };
            let Some(row) = rows.iter().find(|r| r.id == hid) else {
                return Ok(json!({ "ok": false, "reason": "missing_harness" }).to_string());
            };
            // v1.3.6: 툴바 [피복 삭제] 버튼 클릭(ev_path 비어 있음) 시 기존 엔트리를 재사용해 피복 삭제 폼 즉시 열기
            if ev_path.is_empty() && (ev_kind == Some(UiEventKind::Press) || ev_val.is_none()) {
                save_selected_hids(&selected);
                if row.sleeve_count == 0 {
                    host::log(
                        Level::Warn,
                        &format!("[Harness-Panel] {hid}에 삭제할 보호 피복이 없습니다."),
                    );
                    return Ok(json!({
                        "ok": false,
                        "mode": "panel_open_sleeve_delete",
                        "reason": "no_sleeves",
                        "harness_id": hid,
                    })
                    .to_string());
                }
                let open_params = json!({ "harness_id": hid, "action": "delete" }).to_string();
                let form_opened = match host::forms_open("add-sleeve-cover", &open_params) {
                    Ok(()) => true,
                    Err(PluginError::Unsupported(_)) => {
                        host::log(
                            Level::Info,
                            &format!("[Harness-Panel] {hid} 대상으로 `add-sleeve-cover` 삭제 폼 열기 요청 (비대화형 환경)"),
                        );
                        false
                    }
                    Err(e) => return Err(e),
                };
                return Ok(json!({
                    "ok": true,
                    "mode": "panel_open_sleeve_delete",
                    "harness_id": hid,
                    "target_entry": "add-sleeve-cover",
                    "action": "delete",
                    "form_opened": form_opened,
                })
                .to_string());
            }
            let Some(ref new_val) = ev_val else {
                return Ok(json!({ "ok": false, "reason": "missing_value" }).to_string());
            };
            // v1.27.0: 런타임 32개 엔트리 한도 준수를 위해 패널 ↑/↓ 및 ↺/↻ 동작을 panel-quick-edit으로 통합!
            let path_tail = ev_path.rsplit('/').next().unwrap_or("");
            if path_tail == "layer_step" {
                let txt = match new_val { UiValue::Text(s) => s.as_str(), _ => "" };
                let delta = if txt.contains("↑") || txt == "up" { 1 } else if txt.contains("↓") || txt == "down" { -1 } else { 0 };
                if delta == 0 {
                    return Ok(json!({ "ok": true, "mode": "layer_step_noop" }).to_string());
                }
                save_selected_hids(&selected);
                let mut map = crate::harness_mod::load_harness_records();
                let res = crate::route_edit_mod::shift_harness_layer_and_reorder(&hid, delta, &mut map, false)?;
                let refreshed_doc = load_storage_doc();
                let refreshed_rows = collect_panel_rows(&refreshed_doc);
                let _ = push_panel_data(&refreshed_rows, &selected);
                return Ok(json!({ "ok": true, "mode": "panel_layer_step", "harness_id": hid, "delta": delta, "result": res }).to_string());
            }
            if path_tail == "boot_end" {
                let txt = match new_val { UiValue::Text(s) => s.as_str(), _ => "시작단" };
                let clean = match txt { "끝단" | "양단" => txt, _ => "시작단" };
                if let Ok(enc) = serde_json::to_string(clean) {
                    let _ = host::user_storage_set("panel_boot_end", &enc);
                }
                let _ = push_panel_data(&rows, &selected);
                return Ok(json!({ "ok": true, "mode": "panel_boot_end", "boot_end": clean }).to_string());
            }
            if path_tail == "boot_step" {
                let txt = match new_val { UiValue::Text(s) => s.as_str(), _ => "" };
                // 오른손 좌표계(+Z 위에서 봄): 시계(↻) = 음수(-), 반시계(↺) = 양수(+)!
                let mag: f64 = if txt.contains("90") { 90.0 }
                    else if txt.contains("45") { 45.0 }
                    else if txt.contains("15") { 15.0 }
                    else if txt.contains('5') { 5.0 }
                    else { 0.0 };
                let delta_deg: f64 = if txt.contains("시계") && !txt.contains("반시계") {
                    -mag
                } else if txt.contains("반시계") {
                    mag
                } else if txt.contains('-') {
                    -mag
                } else {
                    mag
                };
                if delta_deg.abs() < 0.5 {
                    return Ok(json!({ "ok": true, "mode": "boot_step_noop" }).to_string());
                }
                let end_mode = host::user_storage_get("panel_boot_end")
                    .ok()
                    .flatten()
                    .and_then(|raw| serde_json::from_str::<String>(&raw).ok())
                    .map(|s| match s.as_str() {
                        "끝단" => "end",
                        "양단" => "both",
                        _ => "start",
                    })
                    .unwrap_or("start");
                save_selected_hids(&selected);
                let mut map = crate::harness_mod::load_harness_records();
                let res = crate::route_edit_mod::rotate_harness_boot_angle(&hid, end_mode, delta_deg, &mut map, false)?;
                let refreshed_doc = load_storage_doc();
                let refreshed_rows = collect_panel_rows(&refreshed_doc);
                let _ = push_panel_data(&refreshed_rows, &selected);
                return Ok(json!({ "ok": true, "mode": "panel_boot_step", "harness_id": hid, "end_mode": end_mode, "delta_deg": delta_deg, "result": res }).to_string());
            }
            let edit_payload = build_inline_edit_payload(&hid, &row.raw_rec, &ev_path, new_val)?;
            let edit_reply = crate::harness_mod::execute_harness_entry("edit-harness", &edit_payload.to_string())?;
            save_selected_hids(&selected);
            let refreshed_doc = load_storage_doc();
            let refreshed_rows = collect_panel_rows(&refreshed_doc);
            let _ = push_panel_data(&refreshed_rows, &selected);
            host::log(
                Level::Info,
                &format!("[Harness-Panel] {hid} 인라인 빠른 수정 완료 ({ev_path})"),
            );
            Ok(json!({
                "ok": true,
                "mode": "panel_quick_edit",
                "harness_id": hid,
                "field": ev_path,
                "edit_result": serde_json::from_str::<Value>(&edit_reply).unwrap_or(Value::Null),
            })
            .to_string())
        }
        "panel-drag-start" => {
            let selected = resolve_target_selection(&ev_rows, &rows);
            if selected.is_empty() {
                host::log(Level::Warn, "[Harness-Panel] 3D 드래그할 하네스를 먼저 선택해 주세요.");
                return Ok(json!({ "ok": false, "reason": "no_harnesses" }).to_string());
            }
            save_selected_hids(&selected);
            let csv = selected.join(", ");
            let route_reply = crate::route_edit_mod::execute_route_edit(
                &json!({
                    "harness_id": csv,
                    "action": "show_edit_sketch",
                    "lock_ends": true,
                    "hide_while_editing": true
                })
                .to_string(),
            )?;
            let refreshed_doc = load_storage_doc();
            let refreshed_rows = collect_panel_rows(&refreshed_doc);
            let _ = push_panel_data(&refreshed_rows, &selected);
            Ok(json!({
                "ok": true,
                "mode": "panel_drag_start",
                "selected_ids": selected,
                "result": serde_json::from_str::<Value>(&route_reply).unwrap_or(Value::Null),
            })
            .to_string())
        }
        "panel-drag-apply" => {
            let selected = resolve_target_selection(&ev_rows, &rows);
            let route_reply = crate::route_edit_mod::execute_route_edit(
                &json!({
                    "action": "sync_all_sketches",
                    "lock_ends": true,
                    "cascade_children": true
                })
                .to_string(),
            )?;
            let refreshed_doc = load_storage_doc();
            let refreshed_rows = collect_panel_rows(&refreshed_doc);
            let _ = push_panel_data(&refreshed_rows, &selected);
            Ok(json!({
                "ok": true,
                "mode": "panel_drag_apply",
                "result": serde_json::from_str::<Value>(&route_reply).unwrap_or(Value::Null),
            })
            .to_string())
        }
        "panel-multi-bunch" => {
            let selected = resolve_target_selection(&ev_rows, &rows);
            if selected.len() < 2 {
                host::log(
                    Level::Warn,
                    "[Harness-Panel] 나란히 정렬(Bunch)하려면 테이블에서 2개 이상의 하네스를 선택해 주세요.",
                );
                return Ok(json!({ "ok": false, "reason": "need_at_least_two" }).to_string());
            }
            save_selected_hids(&selected);
            let csv = selected.join(", ");
            let route_reply = crate::route_edit_mod::execute_route_edit(
                &json!({
                    "harness_id": csv,
                    "action": "bunch_wires"
                })
                .to_string(),
            )?;
            let refreshed_doc = load_storage_doc();
            let refreshed_rows = collect_panel_rows(&refreshed_doc);
            let _ = push_panel_data(&refreshed_rows, &selected);
            Ok(json!({
                "ok": true,
                "mode": "panel_multi_bunch",
                "selected_ids": selected,
                "result": serde_json::from_str::<Value>(&route_reply).unwrap_or(Value::Null),
            })
            .to_string())
        }
        "panel-open-edit" | "panel-open-sleeve" | "panel-open-delete" => {
            let selected = resolve_target_selection(&ev_rows, &rows);
            let Some(hid) = selected.first().cloned() else {
                let _ = push_panel_data(&rows, &[]);
                host::log(
                    Level::Warn,
                    "[Harness-Panel] 선택할 하네스가 없습니다. 먼저 하네스를 생성해 주세요.",
                );
                return Ok(json!({
                    "ok": false,
                    "reason": "no_harnesses",
                    "target_entry": entry,
                })
                .to_string());
            };

            save_selected_hids(&selected);
            let sel_rows: Vec<&PanelRow> = selected
                .iter()
                .filter_map(|id| rows.iter().find(|r| r.id == *id))
                .collect();
            highlight_rows_in_viewport(&sel_rows);
            let _ = push_panel_data(&rows, &selected);

            let (target_entry, open_params) = if entry == "panel-open-sleeve" && selected.len() >= 2 {
                (
                    "edit-route-points",
                    json!({
                        "harness_id": selected.join(", "),
                        "action": "dress_shared_run"
                    })
                    .to_string(),
                )
            } else {
                let tgt = match entry {
                    "panel-open-edit" => "edit-harness",
                    "panel-open-sleeve" => "add-sleeve-cover",
                    "panel-open-delete" => "delete-harness",
                    _ => "edit-harness",
                };
                (tgt, json!({ "harness_id": hid }).to_string())
            };

            let form_opened = match host::forms_open(target_entry, &open_params) {
                Ok(()) => true,
                Err(PluginError::Unsupported(_)) => {
                    host::log(
                        Level::Info,
                        &format!(
                            "[Harness-Panel] {} 대상으로 `{target_entry}` 폼 열기 요청 (비대화형 환경)",
                            selected.join(", ")
                        ),
                    );
                    false
                }
                Err(e) => return Err(e),
            };

            Ok(json!({
                "ok": true,
                "selected": hid,
                "selected_ids": selected,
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
