//! 하네스 통합 관리 원스톱 도킹 패널 (v1.2.0 — SolidCraft 0.76.0 `ui-v2` + `forms@0.1` + `design@0.1`)
//!
//! - 리본 1-클릭 즉시 열기 (`x-solidcraft-dialog: false`)
//! - 부모 트렁크 → 소묶음 → 개별 심선 계층 트리 들여쓰기(`indent`) + 다중 행 선택(`select: "multi"`)
//! - 팝업 없는 **인라인 빠른 수정 폼(`on_change: "panel-quick-edit"`)**: 전선 규격·심수·외피 색상·시작/끝 단자·탈피 즉시 반영
//! - **원클릭 3D 마우스 드래그**: `[3D 드래그]` → 뷰포트 제어점 드래그 → 자동 점등된 `[드래그 반영]` 클릭으로 3단계 완료
//! - `ui-v2` 상태 연동 버튼(`enabled: {"bind": "/has_sel" | "/has_multi" | "/has_drag"}`)
//! - 다중 선택 시 1-클릭 `[병렬 정렬]`(`bunch_wires`) 및 `[피복·타이]`(공통구간 `dress_shared_run` 자동 연동)
//! - 읽기 전용 `design.changed` 리스너(`sync-harness-panel`)로 설계 변경·Undo/Redo 시 자동 동기화

use std::borrow::Cow;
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
const PANEL_CACHE_KEY: &str = "panel_rows_cache_v1";
const PANEL_CACHE_VER_KEY: &str = "panel_rows_ver_v1";
const PANEL_CACHE_SRC_KEY: &str = "panel_rows_src_v1";
const PANEL_DRAG_WATCH_KEY: &str = "panel_drag_watch_v1";
/// 지문 계산 상한. 이보다 크면 리스너 fuel 보호를 위해 캐시를 확인하지 않고 새로고침을 안내합니다.
const SYNC_MAX_HASH_BYTES: usize = 300_000;

/// 저장소 원문을 리스너 안에서 파싱할 수 있는지 판단합니다.
/// 실제 wasm에서 잰 값(기본 14만, 1바이트당 310, 행당 6.4만 fuel)에 여유를 둔 식입니다.
fn raw_storage_fits_sync_fuel(raw: &str) -> bool {
    let base = 160_000 + raw.len() * 320;
    base <= 850_000 && base + raw.matches("\"harness_id\"").count() * 65_000 <= 850_000
}

/// 저장된 목록을 리스너 안에서 다시 그릴 수 있는지 판단합니다.
/// 실제 wasm에서 잰 값(기본 약 9.5만, 저장소 1바이트당 1.6, 행당 1.5만 fuel)에 여유를 둔 식이며,
/// 한도 1,000,000 중 나머지는 경로 편집 감시에 남겨 둡니다.
fn cached_rows_fit_sync_fuel(raw_len: usize, rows: usize) -> bool {
    120_000 + raw_len * 17 / 10 + rows * 17_000 <= 850_000
}

pub(crate) fn set_drag_watch(hid: &str, sk: &Value, baseline_pts: &[[f64; 3]]) {
    let sig: String = baseline_pts
        .iter()
        .map(|p| format!("{:.1},{:.1},{:.1}", p[0], p[1], p[2]))
        .collect::<Vec<_>>()
        .join("|");
    let payload = json!({
        "id": hid,
        "sk": sk,
        "sig": sig,
    });
    if let Ok(enc) = serde_json::to_string(&payload) {
        let _ = host::user_storage_set(PANEL_DRAG_WATCH_KEY, &enc);
    }
}

pub(crate) fn clear_drag_watch() {
    let _ = host::user_storage_set(PANEL_DRAG_WATCH_KEY, "null");
}

fn cache_fnv1a(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in bytes {
        h ^= *b as u64;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// 저장소 원문(JSON) 지문. 리스너 fuel을 아끼려고 32바이트씩 네 갈래로 처리합니다.
/// 각 단계가 일대일 변환이라 한 곳만 바뀌어도 반드시 다른 값이 됩니다.
fn storage_fingerprint(raw: &str) -> u64 {
    const K: u64 = 0x9e37_79b9_7f4a_7c15;
    let step = |h: u64, w: u64| (h ^ w).wrapping_mul(K).rotate_left(29);
    let word = |c: &[u8]| u64::from_le_bytes([c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]]);
    let bytes = raw.as_bytes();
    let (mut a, mut b, mut c, mut d) = (1u64, 2u64, 3u64, 4u64);
    let mut chunks = bytes.chunks_exact(32);
    for k in &mut chunks {
        a = step(a, word(&k[0..8]));
        b = step(b, word(&k[8..16]));
        c = step(c, word(&k[16..24]));
        d = step(d, word(&k[24..32]));
    }
    let mut h = bytes.len() as u64;
    for v in [a, b, c, d] {
        h = step(h, v);
    }
    for v in chunks.remainder() {
        h = step(h, *v as u64);
    }
    h ^ (h >> 32)
}

/// 현재 문서 ID. 리스너 입력(`design.document_id`)을 우선하고, 없으면 `design@0.1` 토큰을 읽습니다.
fn current_document_id(params: &str) -> Option<String> {
    let from_params = serde_json::from_str::<Value>(params)
        .ok()
        .and_then(|v| v.pointer("/design/document_id").and_then(|d| d.as_str()).map(String::from));
    from_params
        .or_else(|| {
            let tok: Value = serde_json::from_str(&host::design_get_token().ok()?).ok()?;
            tok.get("document_id").and_then(|d| d.as_str()).map(String::from)
        })
        .filter(|s| !s.is_empty())
}

/// 캐시가 만들어진 문서와 저장소 상태. 다른 도면이나 변경된 데이터에 이전 목록을 쓰지 않도록 비교합니다.
fn read_cache_source() -> Option<(String, u64, usize)> {
    let raw = host::user_storage_get(PANEL_CACHE_SRC_KEY).ok().flatten()?;
    let v: Value = serde_json::from_str(&raw).ok()?;
    Some((
        v.get("doc")?.as_str()?.to_string(),
        v.get("hash")?.as_str()?.parse().ok()?,
        v.get("rows")?.as_u64()? as usize,
    ))
}

/// 패널 밖(리본·폼)에서 하네스를 바꾼 뒤 캐시를 새로 씁니다. 패널을 연 적이 없으면 아무 일도 하지 않습니다.
pub(crate) fn refresh_panel_cache_after_edit() {
    let has_cache = matches!(
        host::user_storage_get(PANEL_CACHE_VER_KEY),
        Ok(Some(ref s)) if !s.trim().is_empty() && s.trim() != "null"
    );
    if !has_cache || crate::harness_mod::is_preview_mode() {
        return;
    }
    let Ok(raw) = host::run_command("storage.get", "{}") else { return };
    let rows = collect_panel_rows(&parse_storage_doc(&raw));
    let selected: Vec<String> = load_selected_hids()
        .into_iter()
        .filter(|id| rows.iter().any(|r| r.id == *id))
        .collect();
    save_panel_cache_with_raw(&build_panel_updates(&rows, &selected), Some(&raw));
}

fn save_panel_cache(updates: &[UiDatum]) {
    save_panel_cache_with_raw(updates, None);
}

fn save_panel_cache_with_raw(updates: &[UiDatum], preloaded_raw: Option<&str>) {
    if let Ok(body) = encode_panel_cache(updates) {
        let ver = cache_fnv1a(body.as_bytes());
        let ver_json = json!(ver.to_string()).to_string();
        let owned_raw;
        let raw_opt = match preloaded_raw {
            Some(r) => Some(r),
            None => {
                owned_raw = host::run_command("storage.get", "{}").ok();
                owned_raw.as_deref()
            }
        };
        let src = raw_opt.map(|raw| {
            json!({
                "doc": current_document_id("").unwrap_or_default(),
                "hash": storage_fingerprint(raw).to_string(),
                "rows": updates.iter().filter(|d| d.path.starts_with("/harnesses/") && d.path.ends_with("/id")).count()
            })
            .to_string()
        });
        // user-storage는 전체 64 KiB 한도가 있어 본문 저장이 실패할 수 있습니다. 그때는 이전 캐시를 무효화합니다.
        let stored = src.is_some() && host::user_storage_set(PANEL_CACHE_KEY, &body).is_ok();
        if stored {
            let _ = host::user_storage_set(PANEL_CACHE_SRC_KEY, src.as_deref().unwrap_or("null"));
            let _ = host::user_storage_set(PANEL_CACHE_VER_KEY, &ver_json);
        } else {
            let _ = host::user_storage_set(PANEL_CACHE_SRC_KEY, "null");
            let _ = host::user_storage_set(PANEL_CACHE_VER_KEY, "null");
            let _ = host::user_storage_set(PANEL_CACHE_KEY, "null");
        }
    }
}

/// 표의 행 하나: (들여쓰기, 선택 표시, ID, 규격, 길이, 슬리브, 레이어, 판정)
type CachedRow<'a> = (
    i64,
    Cow<'a, str>,
    Cow<'a, str>,
    Cow<'a, str>,
    f64,
    Cow<'a, str>,
    Cow<'a, str>,
    Cow<'a, str>,
);

/// 캐시 본문. 행을 경로 없이 저장해 `sync-harness-panel`이 적은 fuel로 읽을 수 있게 합니다.
#[derive(serde::Serialize, serde::Deserialize)]
struct PanelCacheBody<'a> {
    /// (경로, 종류 한 글자 + 값)
    #[serde(borrow)]
    head: Vec<(Cow<'a, str>, Cow<'a, str>)>,
    #[serde(borrow)]
    rows: Vec<CachedRow<'a>>,
}

fn encode_panel_cache(updates: &[UiDatum]) -> Result<String, serde_json::Error> {
    let mut body = PanelCacheBody { head: Vec::new(), rows: Vec::new() };
    for d in updates {
        if let Some((idx, field)) = d.path.strip_prefix("/harnesses/").and_then(|p| p.split_once('/')) {
            let Ok(idx) = idx.parse::<usize>() else { continue };
            while body.rows.len() <= idx {
                body.rows.push(Default::default());
            }
            let row = &mut body.rows[idx];
            match (field, &d.value) {
                ("indent", UiValue::Integer(i)) => row.0 = *i,
                ("pick", UiValue::Text(s)) => row.1 = Cow::Borrowed(s),
                ("id", UiValue::Text(s)) => row.2 = Cow::Borrowed(s),
                ("spec", UiValue::Text(s)) => row.3 = Cow::Borrowed(s),
                ("length", UiValue::Number(n)) => row.4 = *n,
                ("sleeves", UiValue::Text(s)) => row.5 = Cow::Borrowed(s),
                ("layer", UiValue::Text(s)) => row.6 = Cow::Borrowed(s),
                ("status", UiValue::Text(s)) => row.7 = Cow::Borrowed(s),
                _ => debug_assert!(false, "캐시에 없는 행 항목: {}", d.path),
            }
            continue;
        }
        let value = match &d.value {
            UiValue::Flag(b) => format!("b{b}"),
            UiValue::Number(n) => format!("n{n}"),
            UiValue::Text(s) => format!("s{s}"),
            _ => {
                debug_assert!(false, "캐시에 없는 값 종류: {}", d.path);
                continue;
            }
        };
        body.head.push((Cow::Borrowed(d.path.as_str()), Cow::Owned(value)));
    }
    serde_json::to_string(&body)
}

fn decode_panel_cache(body: &str) -> Option<(Vec<UiDatum>, usize)> {
    let body: PanelCacheBody = serde_json::from_str(body).ok()?;
    let count = body.rows.len();
    let mut updates: Vec<UiDatum> = Vec::with_capacity(body.head.len() + count * 8);
    for (path, value) in body.head {
        let value = match value.as_bytes().first()? {
            b'b' => UiValue::Flag(&value[1..] == "true"),
            b'n' => UiValue::Number(value[1..].parse().ok()?),
            _ => UiValue::Text(value[1..].to_string()),
        };
        updates.push(UiDatum { path: path.into_owned(), value });
    }
    for (idx, r) in body.rows.into_iter().enumerate() {
        let base = format!("/harnesses/{idx}/");
        let mut put = |field: &str, value: UiValue| {
            let mut path = String::with_capacity(base.len() + field.len());
            path.push_str(&base);
            path.push_str(field);
            updates.push(UiDatum { path, value });
        };
        if r.0 > 0 {
            put("indent", UiValue::Integer(r.0));
        }
        put("pick", UiValue::Text(r.1.into_owned()));
        put("id", UiValue::Text(r.2.into_owned()));
        put("spec", UiValue::Text(r.3.into_owned()));
        put("length", UiValue::Number(r.4));
        put("sleeves", UiValue::Text(r.5.into_owned()));
        put("layer", UiValue::Text(r.6.into_owned()));
        put("status", UiValue::Text(r.7.into_owned()));
    }
    Some((updates, count))
}

fn apply_panel_cache_body(body: &str) -> Option<usize> {
    let (updates, count) = decode_panel_cache(body)?;
    let _ = host::ui_clear_data(PANEL_ID);
    let _ = host::ui_set_data_owned(PANEL_ID, updates);
    Some(count)
}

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
                                    on_change: quick_edit.clone(),
                                },
                                PanelField {
                                    key: "open_tool".to_string(),
                                    label: "경로 도구 열기".to_string(),
                                    kind: PanelFieldKind::Choice,
                                    choices: vec![
                                        "선택".to_string(),
                                        "점 추가·삭제".to_string(),
                                        "단자 1클릭 조준".to_string(),
                                        "겹침 순서(아래→위)".to_string(),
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

fn parse_storage_doc(raw: &str) -> Value {
    let parsed: Value = serde_json::from_str(raw).unwrap_or(Value::Null);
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

fn load_storage_doc() -> Value {
    let raw = match host::run_command("storage.get", "{}") {
        Ok(r) => r,
        Err(_) => return json!({}),
    };
    parse_storage_doc(&raw)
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
            } else if base_status == crate::drc_mod::STATUS_INCOMPLETE {
                "검사불가".to_string()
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

    // v1.34.0: polarity_harnesses(극성 분리 배선·추가 분기 가닥)도 관리 패널에 표시
    if let Some(pols) = doc.get("polarity_harnesses").and_then(|v| v.as_object()) {
        for (hid, rec) in pols {
            if raw_rows.iter().any(|r| r.id == *hid) {
                continue;
            }
            let is_split = rec.get("plus").is_some() || rec.get("minus").is_some();
            let j_od = rec.get("jacket_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let c_od = rec.get("core_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let od = if j_od > 0.05 { j_od } else { c_od };
            let spec_label = if is_split {
                format!("극성분리(+/-) (Ø{od:.1})")
            } else {
                format!("분기심선 (Ø{c_od:.1})")
            };
            let p_len = rec.pointer("/plus/length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let m_len = rec.pointer("/minus/length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let direct_len = rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let length_mm = if p_len + m_len > 0.0 { p_len.max(m_len) } else { direct_len };
            let cut_length_mm = if p_len + m_len > 0.0 { p_len + m_len } else { length_mm };
            let mut bodies: Vec<String> = Vec::new();
            if let Some(arr) = rec.get("all_bodies").and_then(|v| v.as_array()) {
                for b in arr.iter().filter_map(|v| v.as_str()).filter(|s| !s.is_empty()) {
                    if !bodies.iter().any(|x| x == b) {
                        bodies.push(b.to_string());
                    }
                }
            }
            let parent_id = rec
                .get("parent_harness_id")
                .and_then(|v| v.as_str())
                .map(str::trim)
                .filter(|s| !s.is_empty() && *s != hid.as_str())
                .map(String::from);
            raw_rows.push(PanelRow {
                id: hid.clone(),
                parent_id,
                indent: 0,
                wire_spec: "polarity_split".to_string(),
                wire_count: if is_split { 2 } else { 1 },
                jacket_color: "auto".to_string(),
                strip_jacket: is_split,
                spec_label,
                length_mm,
                cut_length_mm,
                sleeve_count: 0,
                cross_layer: 0,
                status: if is_split { "극성".to_string() } else { "추가심".to_string() },
                start_finish: "none".to_string(),
                raw_end_finish: "none".to_string(),
                end_finish: "none".to_string(),
                has_pending_drag: false,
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
    push_panel_data_ex(rows, selected_hids, true)
}

fn push_panel_data_ex(rows: &[PanelRow], selected_hids: &[String], write_cache: bool) -> Result<(), PluginError> {
    host::ui_clear_data(PANEL_ID)?;
    let updates = build_panel_updates(rows, selected_hids);
    if write_cache {
        save_panel_cache(&updates);
    }
    host::ui_set_data(PANEL_ID, &updates)
}

fn build_panel_updates(rows: &[PanelRow], selected_hids: &[String]) -> Vec<UiDatum> {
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
            updates.push(UiDatum {
                path: "/quick/open_tool".to_string(),
                value: UiValue::Text("선택".to_string()),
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
            updates.push(UiDatum {
                path: "/quick/open_tool".to_string(),
                value: UiValue::Text("선택".to_string()),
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
    updates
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

/// 빠른 수정 시 저장 레코드에서 그대로 이어받아야 하는 `edit-harness` 설정 키.
/// 여기에 없는 키는 `EditHarnessParams`의 기본값으로 초기화되므로, 저장되는 파라미터를 추가하면 함께 등록해야 합니다.
/// (`audit_tests::quick_edit_payload_covers_every_edit_param`가 누락을 검출합니다.)
const QUICK_EDIT_PRESERVED_KEYS: &[&str] = &[
    "custom_wire_spec_id",
    "sag_dir_mode",
    "mid_bulge_mm",
    "extra_length_mm",
    "target_length_mm",
    "bend_factor",
    "avoid_obstacles",
    "obstacle_mode",
    "gravity_dir",
    "obstacle_clearance_mm",
    "start_term_offset_mm",
    "start_term_orient",
    "start_conn_gender",
    "start_term_angle_deg",
    "start_flip_face",
    "end_term_offset_mm",
    "end_term_orient",
    "end_conn_gender",
    "end_term_angle_deg",
    "end_flip_face",
    "twin_polarized_no_jacket",
    "auto_bend_radius",
    "vg_conn_kind",
    "start_vg_conn_kind",
    "end_vg_conn_kind",
    "vg_shell_size",
    "mil_pin_choice",
];

#[cfg(test)]
pub(crate) fn quick_edit_payload_for_test(hid: &str, rec: &Value) -> Value {
    build_inline_edit_payload(hid, rec, "/quick/jacket_color", &UiValue::Text("auto".into())).unwrap()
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

    for key in QUICK_EDIT_PRESERVED_KEYS {
        if let Some(v) = rec.get(*key).filter(|v| !v.is_null()) {
            payload[*key] = v.clone();
        }
    }

    match field_path {
        "/quick/wire_spec" => {
            if let UiValue::Text(s) = new_val {
                // 커스텀 규격 ID가 `wire_spec`보다 우선하므로, 새 규격을 고르면 반드시 비워야 적용됩니다.
                payload["custom_wire_spec_id"] = json!("");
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
            payload["mil_pin_choice"] = json!(wc.to_string());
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
    // v1.32.0: sync-harness-panel은 SolidCraft 고정 1,000,000 fuel 제한 내에서 동작하도록
    // (1) 편집 중 스케치 1개만 watch 키로 가볍게 확인해 종료/이동 시 반영 팝업을 자동 오픈하고
    // (2) 전체 storage.get DOM 파싱 대신 초경량 user_storage 캐시(ver|json)만 읽어 오류를 원천 차단합니다.
    if entry == "sync-harness-panel" {
        thread_local! {
            static LAST_SHOWN: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
            static LAST_AUTO_POPUP_SIG: std::cell::RefCell<String> = const { std::cell::RefCell::new(String::new()) };
            static LAST_POPUP_REFUSED_SIG: std::cell::RefCell<String> = const { std::cell::RefCell::new(String::new()) };
        }

        // 1) 경로 편집(M이동) 감시 키가 있을 때만 단일 edit_sketch 조회 → 변경/종료 시 반영 팝업 1회 자동 오픈
        let mut auto_opened = false;
        if let Some(watch_raw) = host::user_storage_get(PANEL_DRAG_WATCH_KEY)
            .ok()
            .flatten()
            .filter(|s| {
                let t = s.trim();
                !t.is_empty() && t != "null"
            })
        {
            if let Ok(wv) = serde_json::from_str::<Value>(&watch_raw) {
                let wid = wv.get("id").and_then(|v| v.as_str()).unwrap_or("");
                let base_sig = wv.get("sig").and_then(|v| v.as_str()).unwrap_or("");
                if let Some(sk) = wv.get("sk").filter(|v| !v.is_null()) {
                    if !wid.is_empty() {
                        // 단일 sketch.inspect 호출로 제어점 시그니처와 편집 완료 여부를 동시에 확인 (fuel 절약)
                        if let Some(insp) = host::run_command(
                            "sketch.inspect",
                            &json!({ "sketch": sk }).to_string(),
                        )
                        .ok()
                        .and_then(|r| serde_json::from_str::<Value>(&r).ok())
                        {
                            let mut cur_pts: Vec<[f64; 3]> = Vec::new();
                            if let Some(wires) = insp.get("wires").and_then(|v| v.as_array()) {
                                for w in wires {
                                    if let Some(arr) = w
                                        .get("control")
                                        .and_then(|c| c.get("points"))
                                        .and_then(|p| p.as_array())
                                    {
                                        for item in arr {
                                            if let Some(pt) = crate::harness_mod::parse_vec3(item) {
                                                cur_pts.push(pt);
                                            }
                                        }
                                    }
                                }
                            }
                            let cur_sig: String = cur_pts
                                .iter()
                                .map(|p| format!("{:.1},{:.1},{:.1}", p[0], p[1], p[2]))
                                .collect::<Vec<_>>()
                                .join("|");
                            // 스케치 편집 중 여부 플래그가 제공되는 경우 종료 시점에만 팝업, 미제공 시 이동 감지로 팝업
                            let still_editing = insp
                                .get("editing")
                                .or_else(|| insp.get("active"))
                                .and_then(|b| b.as_bool())
                                .unwrap_or(false);
                            if !cur_sig.is_empty() && cur_sig != base_sig && !still_editing {
                                let full_sig = format!("{wid}:{base_sig}->{cur_sig}");
                                let already = LAST_AUTO_POPUP_SIG.with(|c| *c.borrow() == full_sig);
                                if !already {
                                    let payload = json!({
                                        "harness_id": wid,
                                        "action": "sync_all_sketches"
                                    })
                                    .to_string();
                                    if host::forms_open("edit-route-points", &payload).is_ok() {
                                        LAST_AUTO_POPUP_SIG.with(|c| *c.borrow_mut() = full_sig);
                                        auto_opened = true;
                                    } else {
                                        // 호스트가 일시적으로 팝업을 거절하면 LAST_AUTO_POPUP_SIG는 비워 두고
                                        // 중복 로그만 LAST_POPUP_REFUSED_SIG로 막아 이후 완료 시 재시도할 수 있게 합니다.
                                        let should_log = LAST_POPUP_REFUSED_SIG.with(|c| {
                                            let mut prev = c.borrow_mut();
                                            if *prev != full_sig {
                                                *prev = full_sig;
                                                true
                                            } else {
                                                false
                                            }
                                        });
                                        if should_log {
                                            host::log(
                                                Level::Info,
                                                &format!(
                                                    "[Harness-Panel] {wid} 경로 변경 감지! [반영/완료] 버튼으로 바로 적용할 수 있습니다."
                                                ),
                                            );
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        } else {
            LAST_AUTO_POPUP_SIG.with(|c| {
                if !c.borrow().is_empty() {
                    c.borrow_mut().clear();
                }
            });
            LAST_POPUP_REFUSED_SIG.with(|c| {
                if !c.borrow().is_empty() {
                    c.borrow_mut().clear();
                }
            });
        }

        // 2) 저장소 원문의 지문만 비교해(파싱 없음) 캐시가 이 도면의 현재 상태와 같은지 확인
        let raw = match host::run_command("storage.get", "{}") {
            Ok(r) => r,
            Err(_) => {
                return Ok(json!({
                    "ok": true,
                    "panel": PANEL_ID,
                    "skipped": true,
                    "auto_opened_apply": auto_opened,
                })
                .to_string());
            }
        };
        let doc_id = current_document_id(params).unwrap_or_default();
        let h = if raw.len() <= SYNC_MAX_HASH_BYTES { storage_fingerprint(&raw) } else { 0 };
        let base_key = if h != 0 {
            format!("{doc_id}:{h}")
        } else {
            format!("large:{doc_id}:{}", raw.len())
        };
        let shown = cache_fnv1a(base_key.as_bytes());
        let cached_ver = host::user_storage_get(PANEL_CACHE_VER_KEY)
            .ok()
            .flatten()
            .and_then(|s| serde_json::from_str::<String>(&s).ok())
            .and_then(|s| s.parse::<u64>().ok())
            .filter(|v| *v != 0);
        // 선택 변경처럼 저장소는 같고 캐시만 바뀐 경우도 다시 그리도록 캐시 버전을 함께 비교합니다.
        let shown = shown ^ cached_ver.unwrap_or(0);
        if LAST_SHOWN.with(|c| c.get()) == shown && shown != 0 {
            return Ok(json!({
                "ok": true,
                "panel": PANEL_ID,
                "cached": true,
                "auto_opened_apply": auto_opened,
            })
            .to_string());
        }
        let source = cached_ver.and_then(|_| read_cache_source());
        let cache_body = || {
            host::user_storage_get(PANEL_CACHE_KEY)
                .ok()
                .flatten()
                .filter(|s| !s.trim().is_empty() && s.trim() != "null")
        };
        let matched_rows = source.as_ref().filter(|(_, sh, _)| h != 0 && *sh == h).map(|(_, _, n)| *n);
        if let Some(n) = matched_rows.filter(|n| !cached_rows_fit_sync_fuel(raw.len(), *n)) {
            // 목록이 길면 다시 그리다가 fuel 한도를 넘으므로 안내만 표시합니다.
            if host::ui_set_data(
                PANEL_ID,
                &[UiDatum {
                    path: "/sel/summary".to_string(),
                    value: UiValue::Text(format!("총 {n}개 · 목록이 최신이 아니면 [새로고침]을 눌러 주세요")),
                }],
            )
            .is_ok()
            {
                LAST_SHOWN.with(|c| c.set(shown));
            }
            return Ok(json!({
                "ok": true,
                "panel": PANEL_ID,
                "count": n,
                "deferred_large_list": true,
                "auto_opened_apply": auto_opened,
            })
            .to_string());
        }
        if matched_rows.is_some() {
            if let Some(cnt) = cache_body().and_then(|b| apply_panel_cache_body(&b)) {
                LAST_SHOWN.with(|c| c.set(shown));
                return Ok(json!({
                    "ok": true,
                    "panel": PANEL_ID,
                    "count": cnt,
                    "from_cache": true,
                    "auto_opened_apply": auto_opened,
                })
                .to_string());
            }
        }

        // 3) 캐시가 없거나 맞지 않으면 fuel 한도 안에서 읽을 수 있는 작은 문서는 바로 파싱하고, 큰 문서는 새로고침을 안내
        if !raw_storage_fits_sync_fuel(&raw) {
            let same_doc = !doc_id.is_empty()
                && source.as_ref().map(|(d, _, _)| *d == doc_id).unwrap_or(false);
            if same_doc {
                // 같은 도면(실행 취소 등)이면 목록은 두고 최신이 아님을 표시
                let _ = host::ui_set_data(
                    PANEL_ID,
                    &[UiDatum {
                        path: "/sel/summary".to_string(),
                        value: UiValue::Text("⚠ 데이터가 바뀌었습니다 — [새로고침]을 눌러 주세요".to_string()),
                    }],
                );
            } else {
                // 다른 도면의 목록은 절대 남기지 않음
                let _ = host::ui_clear_data(PANEL_ID);
                let _ = host::ui_set_data(
                    PANEL_ID,
                    &[
                        UiDatum { path: "/has_sel".to_string(), value: UiValue::Flag(false) },
                        UiDatum { path: "/has_multi".to_string(), value: UiValue::Flag(false) },
                        UiDatum { path: "/has_drag".to_string(), value: UiValue::Flag(false) },
                        UiDatum {
                            path: "/sel/summary".to_string(),
                            value: UiValue::Text("이 도면의 목록을 보려면 [새로고침]을 눌러 주세요".to_string()),
                        },
                    ],
                );
            }
            LAST_SHOWN.with(|c| c.set(shown));
            return Ok(json!({
                "ok": true,
                "panel": PANEL_ID,
                "deferred_large_storage": true,
                "stale_notice": same_doc,
                "auto_opened_apply": auto_opened,
            })
            .to_string());
        }
        let doc = parse_storage_doc(&raw);
        let rows = collect_panel_rows(&doc);
        let sel = resolve_target_selection(&[], &rows);
        let _ = push_panel_data_ex(&rows, &sel, false);
        LAST_SHOWN.with(|c| c.set(shown));
        return Ok(json!({
            "ok": true,
            "panel": PANEL_ID,
            "count": rows.len(),
            "auto_opened_apply": auto_opened,
        })
        .to_string());
    }

    let (ev_kind, ev_path, ev_rows, ev_val) = resolve_event_context(params);
    let doc = load_storage_doc();
    let rows = collect_panel_rows(&doc);

    match entry {
        "sync-harness-panel" => {
            Ok(json!({ "ok": true, "panel": PANEL_ID, "count": rows.len() }).to_string())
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
            if path_tail == "open_tool" {
                let txt = match new_val { UiValue::Text(s) => s.as_str(), _ => "" };
                let action = if txt.contains("점 추가") {
                    "add_and_move"
                } else if txt.contains("조준") {
                    "aim_terminal_to_click"
                } else if txt.contains("겹침") {
                    "swap_order"
                } else {
                    return Ok(json!({ "ok": true, "mode": "open_tool_noop" }).to_string());
                };
                save_selected_hids(&selected);
                let csv = selected.join(", ");
                let open_params = json!({ "harness_id": csv, "action": action }).to_string();
                let _ = push_panel_data(&rows, &selected);
                let form_opened = match host::forms_open("edit-route-points", &open_params) {
                    Ok(()) => true,
                    Err(PluginError::Unsupported(_)) => false,
                    Err(e) => return Err(e),
                };
                return Ok(json!({
                    "ok": true,
                    "mode": "panel_open_route_tool",
                    "action": action,
                    "harness_id": csv,
                    "form_opened": form_opened
                })
                .to_string());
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
            // v1.32.0: 외피 색상만 변경할 때는 edit-harness 전체 재생성/경로 재계산 없이
            // 기존 바디에 appearance.assign + storage.patch만 즉시 적용해 경로를 100% 보존!
            if path_tail == "jacket_color" {
                let new_color = match new_val {
                    UiValue::Text(s) => s.trim().to_string(),
                    _ => "auto".to_string(),
                };
                let new_color = if new_color.is_empty() { "auto".to_string() } else { new_color };
                let is_bare_twin = row.raw_rec.get("jacket_body").and_then(|v| v.as_str()).filter(|s| !s.is_empty()).is_none()
                    && row.bodies.iter().any(|b| b.ends_with("_Pos_Red") || b.ends_with("_Neg_Blk"));
                let target_body = row
                    .raw_rec
                    .get("jacket_body")
                    .and_then(|v| v.as_str())
                    .filter(|s| !s.is_empty())
                    .or_else(|| row.raw_rec.get("body").and_then(|v| v.as_str()).filter(|s| !s.is_empty()))
                    .or_else(|| row.bodies.first().map(|s| s.as_str()))
                    .map(String::from);
                let assigned_hex = if is_bare_twin {
                    host::log(
                        Level::Info,
                        &format!("[Harness-Panel] {hid}: XT 무외피 극성 배선(+적/-흑)은 색상만 별도 변경하지 않고 극성 색상을 유지합니다."),
                    );
                    None
                } else {
                    let hex = crate::harness_mod::base_cable_color_hex(&row.raw_rec, &new_color);
                    if let Some(tgt) = target_body.as_deref() {
                        let _ = host::run_command(
                            "appearance.assign",
                            &json!({ "bodies": [tgt], "color": hex }).to_string(),
                        );
                        Some(hex)
                    } else {
                        None
                    }
                };
                let mut updated_rec = row.raw_rec.clone();
                updated_rec["jacket_color"] = json!(new_color);
                if assigned_hex.is_some() {
                    updated_rec["drc_tinted_body"] = json!("");
                }
                crate::harness_mod::save_harness_record_checked(&hid, updated_rec, false)?;
                save_selected_hids(&selected);
                let refreshed_doc = load_storage_doc();
                let refreshed_rows = collect_panel_rows(&refreshed_doc);
                let _ = push_panel_data(&refreshed_rows, &selected);
                host::log(
                    Level::Info,
                    &format!("[Harness-Panel] {hid} 외피 색상만 즉시 변경({new_color}) — 경로·형상 변경 없음"),
                );
                return Ok(json!({
                    "ok": true,
                    "mode": "panel_color_only",
                    "harness_id": hid,
                    "jacket_color": new_color,
                    "body": target_body,
                    "color_hex": assigned_hex,
                    "path_rebuilt": false,
                })
                .to_string());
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
