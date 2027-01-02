//! SolidCraft WIT host adapter (real WASM component bindings on wasm32 against v0.76.0 panel-dialog-plugin-v2, mockable host on native tests)

#[derive(Debug, Clone, PartialEq)]
#[allow(dead_code)]
pub enum UiValue {
    None,
    Flag(bool),
    Integer(i64),
    Number(f64),
    Text(String),
    GeometryRef(String),
}

#[derive(Debug, Clone, PartialEq)]
pub struct UiDatum {
    pub path: String,
    pub value: UiValue,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
pub enum UiEventKind {
    Press,
    Select,
    Edit,
    Change,
    Enter,
    Exit,
}

#[derive(Debug, Clone, PartialEq)]
#[allow(dead_code)]
pub struct HostUiEvent {
    pub panel: String,
    pub event: UiEventKind,
    pub path: String,
    pub row: Option<String>,
    pub value: Option<UiValue>,
}

#[cfg(target_arch = "wasm32")]
mod imp {
    use super::{HostUiEvent, UiDatum, UiEventKind, UiValue};

    wit_bindgen::generate!({
        world: "panel-dialog-plugin-v2",
        path: "wit/plugin.wit",
    });

    pub use craft::plugin::log::Level;
    pub use craft::plugin::types::{CommandFailure, FieldFailure, PluginError};

    fn to_wit_value(v: &UiValue) -> craft::plugin::types::Value {
        match v {
            UiValue::None => craft::plugin::types::Value::None,
            UiValue::Flag(b) => craft::plugin::types::Value::Flag(*b),
            UiValue::Integer(i) => craft::plugin::types::Value::Integer(*i),
            UiValue::Number(f) => craft::plugin::types::Value::Number(*f),
            UiValue::Text(s) => craft::plugin::types::Value::Text(s.clone()),
            UiValue::GeometryRef(g) => craft::plugin::types::Value::GeometryRef(g.clone()),
        }
    }

    fn from_wit_value(v: craft::plugin::types::Value) -> UiValue {
        match v {
            craft::plugin::types::Value::None => UiValue::None,
            craft::plugin::types::Value::Flag(b) => UiValue::Flag(b),
            craft::plugin::types::Value::Integer(i) => UiValue::Integer(i),
            craft::plugin::types::Value::Number(f) => UiValue::Number(f),
            craft::plugin::types::Value::Text(s) => UiValue::Text(s),
            craft::plugin::types::Value::GeometryRef(g) => UiValue::GeometryRef(g),
        }
    }

    pub fn run_command(cmd: &str, args: &str) -> Result<String, PluginError> {
        let args_str = args.to_string();
        craft::plugin::commands::run(cmd, &args_str)
    }

    pub fn log(level: Level, message: &str) {
        craft::plugin::log::log(level, message);
    }

    pub fn read_file(grant: &str, path: &str) -> Result<Vec<u8>, PluginError> {
        craft::plugin::files::read_file(grant, path)
    }

    pub fn write_file(grant: &str, path: &str, data: &[u8]) -> Result<(), PluginError> {
        craft::plugin::files::write_file(grant, path, data)
    }

    pub fn put_blob(name: &str, data: &[u8], cache: bool, append: bool) -> Result<u64, PluginError> {
        craft::plugin::storage::put_blob(name, data, cache, append)
    }

    pub fn user_storage_get(key: &str) -> Result<Option<String>, PluginError> {
        craft::plugin::user_storage::get(key)
    }

    pub fn user_storage_set(key: &str, value: &str) -> Result<(), PluginError> {
        let val_str = value.to_string();
        craft::plugin::user_storage::set(key, &val_str)
    }

    #[allow(dead_code)]
    pub fn user_storage_remove(key: &str) -> Result<bool, PluginError> {
        craft::plugin::user_storage::remove(key)
    }

    pub fn forms_open(entry: &str, params: &str) -> Result<(), PluginError> {
        let params_str = params.to_string();
        craft::plugin::forms::open(entry, &params_str)
    }

    pub fn design_get_token() -> Result<String, PluginError> {
        craft::plugin::design_state::get_token()
    }

    pub fn ui_set_data(panel: &str, updates: &[UiDatum]) -> Result<(), PluginError> {
        let wit_updates: Vec<craft::plugin::types::Datum> = updates
            .iter()
            .map(|d| craft::plugin::types::Datum {
                path: d.path.clone(),
                value: to_wit_value(&d.value),
            })
            .collect();
        craft::plugin::ui_v2::set_data(panel, &wit_updates)
    }

    /// 값을 복사하지 않고 넘깁니다. fuel이 적은 `sync-harness-panel` 리스너 전용입니다.
    pub fn ui_set_data_owned(panel: &str, updates: Vec<UiDatum>) -> Result<(), PluginError> {
        use craft::plugin::types as t;
        let wit_updates: Vec<t::Datum> = updates
            .into_iter()
            .map(|d| t::Datum {
                path: d.path,
                value: match d.value {
                    UiValue::Text(s) => t::Value::Text(s),
                    other => to_wit_value(&other),
                },
            })
            .collect();
        craft::plugin::ui_v2::set_data(panel, &wit_updates)
    }

    pub fn ui_clear_data(panel: &str) -> Result<(), PluginError> {
        craft::plugin::ui_v2::clear_data(panel)
    }

    pub fn ui_show_panel(panel: &str, visible: bool) -> Result<(), PluginError> {
        craft::plugin::ui_v2::show_panel(panel, visible)
    }

    fn build_wit_declarations() -> craft::plugin::ui_v2::Declarations {
        use craft::plugin::ui_v2 as w;
        let desc = crate::panel_mod::panel_declaration();
        let panels = desc
            .panels
            .into_iter()
            .map(|p| w::PanelSpec {
                id: p.id,
                title: p.title,
                zones: p
                    .zones
                    .into_iter()
                    .map(|z| match z {
                        crate::panel_mod::DockZone::Left => w::DockZone::Left,
                        crate::panel_mod::DockZone::Right => w::DockZone::Right,
                        crate::panel_mod::DockZone::Bottom => w::DockZone::Bottom,
                    })
                    .collect(),
                layout: w::Layout {
                    root: p.layout.root,
                    nodes: p
                        .layout
                        .nodes
                        .into_iter()
                        .map(|n| w::Node {
                            widget: match n.widget {
                                crate::panel_mod::PanelWidget::Group(children) => w::Widget::Group(children),
                                crate::panel_mod::PanelWidget::Toolbar(btns) => w::Widget::Toolbar(
                                    btns.into_iter()
                                        .map(|b| w::ButtonSpec {
                                            label: b.label,
                                            icon: b.icon,
                                            entry: b.entry,
                                            enabled: b.enabled.map(|e| match e {
                                                crate::panel_mod::BindableBool::Literal(v) => w::BindableBool::Literal(v),
                                                crate::panel_mod::BindableBool::Binding { bind } => w::BindableBool::Bind(bind),
                                            }),
                                        })
                                        .collect(),
                                ),
                                crate::panel_mod::PanelWidget::Form(f) => w::Widget::Form(w::FormSpec {
                                    bind: f.bind,
                                    fields: f
                                        .fields
                                        .into_iter()
                                        .map(|fld| w::Field {
                                            key: fld.key,
                                            label: fld.label,
                                            kind: match fld.kind {
                                                crate::panel_mod::PanelFieldKind::Number => w::FieldKind::Number,
                                                crate::panel_mod::PanelFieldKind::Length => w::FieldKind::Length,
                                                crate::panel_mod::PanelFieldKind::Angle => w::FieldKind::Angle,
                                                crate::panel_mod::PanelFieldKind::Text => w::FieldKind::Text,
                                                crate::panel_mod::PanelFieldKind::Toggle => w::FieldKind::Toggle,
                                                crate::panel_mod::PanelFieldKind::Choice => w::FieldKind::Choice,
                                                crate::panel_mod::PanelFieldKind::Selection => w::FieldKind::Selection,
                                            },
                                            choices: fld.choices,
                                            on_change: fld.on_change,
                                        })
                                        .collect(),
                                }),
                                crate::panel_mod::PanelWidget::Table(t) => w::Widget::Table(w::TableSpec {
                                    bind: t.bind,
                                    row_id: t.row_id,
                                    columns: t
                                        .columns
                                        .into_iter()
                                        .map(|c| w::Column {
                                            key: c.key,
                                            label: c.label,
                                            unit: c.unit,
                                        })
                                        .collect(),
                                    select: match t.select {
                                        crate::panel_mod::PanelSelectionMode::None => w::SelectionMode::None,
                                        crate::panel_mod::PanelSelectionMode::Single => w::SelectionMode::Single,
                                        crate::panel_mod::PanelSelectionMode::Multi => w::SelectionMode::Multi,
                                    },
                                    on_select: t.on_select,
                                    on_edit: t.on_edit,
                                }),
                                crate::panel_mod::PanelWidget::Text(s) => w::Widget::Text(s),
                            },
                        })
                        .collect(),
                },
            })
            .collect();
        w::Declarations {
            ui_version: desc.ui_version,
            panels,
            workspaces: Vec::new(),
        }
    }

    struct WasmHarnessPlugin;

    impl exports::craft::plugin::entry::Guest for WasmHarnessPlugin {
        fn execute(entry: String, params: String) -> Result<String, PluginError> {
            crate::execute_entry(&entry, &params)
        }
    }

    impl exports::craft::plugin::dialog_provider::Guest for WasmHarnessPlugin {
        fn update_fields(entry: String, values: String) -> Result<String, PluginError> {
            crate::update_dialog_fields(&entry, &values)
        }
    }

    impl exports::craft::plugin::ui_provider_v2::Guest for WasmHarnessPlugin {
        fn describe() -> craft::plugin::ui_v2::Declarations {
            build_wit_declarations()
        }

        fn on_event(event: craft::plugin::ui_v2::UiEvent) -> Result<(), PluginError> {
            use craft::plugin::ui_v2::EventKind as WK;
            let host_ev = HostUiEvent {
                panel: event.panel,
                event: match event.event {
                    WK::Press => UiEventKind::Press,
                    WK::Select => UiEventKind::Select,
                    WK::Edit => UiEventKind::Edit,
                    WK::Change => UiEventKind::Change,
                    WK::Enter => UiEventKind::Enter,
                    WK::Exit => UiEventKind::Exit,
                },
                path: event.path,
                row: event.row,
                value: event.value.map(from_wit_value),
            };
            crate::panel_mod::on_ui_event(host_ev)
        }

        fn on_enter(_workspace: String) -> Result<(), PluginError> {
            Ok(())
        }

        fn on_exit(_workspace: String) -> Result<(), PluginError> {
            Ok(())
        }
    }

    export!(WasmHarnessPlugin);
}

#[cfg(not(target_arch = "wasm32"))]
mod imp {
    use super::UiDatum;
    use std::cell::RefCell;
    use std::collections::HashMap;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    #[allow(dead_code)]
    pub enum Level {
        Debug,
        Info,
        Warn,
        Error,
    }

    #[derive(Debug, Clone, PartialEq, Eq)]
    pub struct CommandFailure {
        pub command: String,
        pub reason: String,
    }

    #[derive(Debug, Clone, PartialEq, Eq)]
    pub struct FieldFailure {
        pub field: String,
        pub reason: String,
    }

    #[derive(Debug, Clone, PartialEq, Eq)]
    #[allow(dead_code)]
    pub enum PluginError {
        PermissionDenied(String),
        CommandFailed(CommandFailure),
        LimitExceeded(String),
        InvalidManifest(FieldFailure),
        InvalidInput(FieldFailure),
        Trap(String),
        Cancelled,
        Unsupported(String),
    }

    type MockHandler = Box<dyn FnMut(&str, &str) -> Result<String, PluginError>>;

    thread_local! {
        static MOCK_HANDLER: RefCell<Option<MockHandler>> = RefCell::new(None);
        static MOCK_LOGS: RefCell<Vec<(Level, String)>> = const { RefCell::new(Vec::new()) };
        static MOCK_FILES: RefCell<Vec<(String, String, Vec<u8>)>> = const { RefCell::new(Vec::new()) };
        static MOCK_READ_FILES: RefCell<HashMap<(String, String), Vec<u8>>> = RefCell::new(HashMap::new());
        static MOCK_BLOBS: RefCell<Vec<(String, Vec<u8>)>> = const { RefCell::new(Vec::new()) };
        static MOCK_USER_STORE: RefCell<HashMap<String, String>> = RefCell::new(HashMap::new());
        static MOCK_FORMS: RefCell<Vec<(String, String)>> = const { RefCell::new(Vec::new()) };
        static MOCK_UI_DATA: RefCell<Vec<(String, Vec<UiDatum>)>> = const { RefCell::new(Vec::new()) };
        static MOCK_UI_CLEARS: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
        static MOCK_PANEL_VIS: RefCell<Vec<(String, bool)>> = const { RefCell::new(Vec::new()) };
    }

    #[cfg(test)]
    pub fn with_mock_host<F, R>(
        handler: impl FnMut(&str, &str) -> Result<String, PluginError> + 'static,
        f: F,
    ) -> (R, Vec<(Level, String)>)
    where
        F: FnOnce() -> R,
    {
        MOCK_LOGS.with(|logs| logs.borrow_mut().clear());
        MOCK_FILES.with(|files| files.borrow_mut().clear());
        MOCK_READ_FILES.with(|rf| rf.borrow_mut().clear());
        MOCK_BLOBS.with(|blobs| blobs.borrow_mut().clear());
        MOCK_USER_STORE.with(|us| us.borrow_mut().clear());
        MOCK_FORMS.with(|fm| fm.borrow_mut().clear());
        MOCK_UI_DATA.with(|ud| ud.borrow_mut().clear());
        MOCK_UI_CLEARS.with(|uc| uc.borrow_mut().clear());
        MOCK_PANEL_VIS.with(|pv| pv.borrow_mut().clear());
        crate::panel_mod::reset_last_event_for_test();
        super::reset_entry_cache_for_test();
        MOCK_HANDLER.with(|h| *h.borrow_mut() = Some(Box::new(handler)));
        let res = f();
        MOCK_HANDLER.with(|h| *h.borrow_mut() = None);
        super::reset_entry_cache_for_test();
        let logs = MOCK_LOGS.with(|logs| std::mem::take(&mut *logs.borrow_mut()));
        (res, logs)
    }

    #[cfg(test)]
    pub fn seed_mock_read_file(grant: &str, path: &str, bytes: Vec<u8>) {
        MOCK_READ_FILES.with(|rf| {
            rf.borrow_mut().insert((grant.to_string(), path.to_string()), bytes);
        });
    }

    #[cfg(test)]
    pub fn take_mock_files() -> Vec<(String, String, Vec<u8>)> {
        MOCK_FILES.with(|f| std::mem::take(&mut *f.borrow_mut()))
    }

    #[cfg(test)]
    pub fn take_mock_blobs() -> Vec<(String, Vec<u8>)> {
        MOCK_BLOBS.with(|b| std::mem::take(&mut *b.borrow_mut()))
    }

    #[cfg(test)]
    pub fn take_mock_forms_opened() -> Vec<(String, String)> {
        MOCK_FORMS.with(|f| std::mem::take(&mut *f.borrow_mut()))
    }

    #[cfg(test)]
    pub fn take_mock_ui_data() -> Vec<(String, Vec<UiDatum>)> {
        MOCK_UI_DATA.with(|d| std::mem::take(&mut *d.borrow_mut()))
    }

    #[cfg(test)]
    pub fn take_mock_panel_vis() -> Vec<(String, bool)> {
        MOCK_PANEL_VIS.with(|v| std::mem::take(&mut *v.borrow_mut()))
    }

    pub fn run_command(cmd: &str, args: &str) -> Result<String, PluginError> {
        MOCK_HANDLER.with(|h| {
            let mut borrow = h.borrow_mut();
            if let Some(ref mut f) = *borrow {
                f(cmd, args)
            } else {
                Err(PluginError::CommandFailed(CommandFailure {
                    command: cmd.to_string(),
                    reason: "mock host not configured".to_string(),
                }))
            }
        })
    }

    pub fn log(level: Level, message: &str) {
        MOCK_LOGS.with(|logs| logs.borrow_mut().push((level, message.to_string())));
    }

    pub fn read_file(grant: &str, path: &str) -> Result<Vec<u8>, PluginError> {
        MOCK_READ_FILES.with(|rf| {
            rf.borrow()
                .get(&(grant.to_string(), path.to_string()))
                .cloned()
                .ok_or_else(|| PluginError::PermissionDenied(format!("files.read:{grant}/{path}")))
        })
    }

    pub fn write_file(grant: &str, path: &str, data: &[u8]) -> Result<(), PluginError> {
        MOCK_FILES.with(|files| {
            files
                .borrow_mut()
                .push((grant.to_string(), path.to_string(), data.to_vec()));
        });
        Ok(())
    }

    pub fn put_blob(name: &str, data: &[u8], _cache: bool, _append: bool) -> Result<u64, PluginError> {
        let len = data.len() as u64;
        MOCK_BLOBS.with(|blobs| {
            blobs.borrow_mut().push((name.to_string(), data.to_vec()));
        });
        Ok(len)
    }

    pub fn user_storage_get(key: &str) -> Result<Option<String>, PluginError> {
        Ok(MOCK_USER_STORE.with(|us| us.borrow().get(key).cloned()))
    }

    pub fn user_storage_set(key: &str, value: &str) -> Result<(), PluginError> {
        serde_json::from_str::<serde_json::Value>(value).map_err(|e| {
            PluginError::InvalidInput(FieldFailure {
                field: format!("user_storage:{key}"),
                reason: format!("user_storage value must be valid JSON: {e}"),
            })
        })?;
        MOCK_USER_STORE.with(|us| {
            us.borrow_mut().insert(key.to_string(), value.to_string());
        });
        Ok(())
    }

    #[allow(dead_code)]
    pub fn user_storage_remove(key: &str) -> Result<bool, PluginError> {
        Ok(MOCK_USER_STORE.with(|us| us.borrow_mut().remove(key).is_some()))
    }

    pub fn forms_open(entry: &str, params: &str) -> Result<(), PluginError> {
        MOCK_FORMS.with(|fm| {
            fm.borrow_mut().push((entry.to_string(), params.to_string()));
        });
        Ok(())
    }

    pub fn design_get_token() -> Result<String, PluginError> {
        Ok(r#"{"document_id":"test-doc","revision":"1"}"#.to_string())
    }

    pub fn ui_set_data(panel: &str, updates: &[UiDatum]) -> Result<(), PluginError> {
        MOCK_UI_DATA.with(|ud| {
            ud.borrow_mut().push((panel.to_string(), updates.to_vec()));
        });
        Ok(())
    }

    pub fn ui_set_data_owned(panel: &str, updates: Vec<UiDatum>) -> Result<(), PluginError> {
        ui_set_data(panel, &updates)
    }

    pub fn ui_clear_data(panel: &str) -> Result<(), PluginError> {
        MOCK_UI_CLEARS.with(|uc| {
            uc.borrow_mut().push(panel.to_string());
        });
        Ok(())
    }

    pub fn ui_show_panel(panel: &str, visible: bool) -> Result<(), PluginError> {
        MOCK_PANEL_VIS.with(|pv| {
            pv.borrow_mut().push((panel.to_string(), visible));
        });
        Ok(())
    }
}

/// SolidCraft 호스트 단일 로그 메시지 상한(1,024 bytes) 초과를 원천 차단합니다.
/// UTF-8 멀티바이트 문자 경계를 안전하게 지키며 최대 `max_bytes` 이하로 자릅니다.
pub fn truncate_log_message_utf8(message: &str, max_bytes: usize) -> std::borrow::Cow<'_, str> {
    if message.len() <= max_bytes {
        return std::borrow::Cow::Borrowed(message);
    }
    let suffix = "...";
    let limit = max_bytes.saturating_sub(suffix.len());
    let mut end = limit.min(message.len());
    while end > 0 && !message.is_char_boundary(end) {
        end -= 1;
    }
    let mut out = String::with_capacity(end + suffix.len());
    out.push_str(&message[..end]);
    out.push_str(suffix);
    std::borrow::Cow::Owned(out)
}

thread_local! {
    static STORAGE_WRITE_ERROR: std::cell::RefCell<Option<PluginError>> = const { std::cell::RefCell::new(None) };
    static ENTRY_CACHE: std::cell::RefCell<EntryCacheState> = std::cell::RefCell::new(EntryCacheState::default());
}

#[derive(Default)]
struct EntryCacheState {
    depth: u32,
    inspect_cache: std::collections::HashMap<String, String>,
    /// Ordered `(color_hex, bodies)` buckets for deferred simple `appearance.assign` batching.
    pending_appearances: Vec<(String, Vec<String>)>,
}

/// RAII guard enabling scoped `document.inspect` caching and `appearance.assign` color batching
/// for the lifetime of a single top-level plugin entry call.
pub struct EntryCacheGuard;

impl Drop for EntryCacheGuard {
    fn drop(&mut self) {
        let should_clear = ENTRY_CACHE.with(|c| {
            let mut st = c.borrow_mut();
            if st.depth > 0 {
                st.depth -= 1;
            }
            if st.depth == 0 {
                st.inspect_cache.clear();
                st.pending_appearances.clear();
                true
            } else {
                false
            }
        });
        let _ = should_clear;
    }
}

pub fn enter_entry_cache() -> EntryCacheGuard {
    ENTRY_CACHE.with(|c| {
        let mut st = c.borrow_mut();
        st.depth += 1;
    });
    EntryCacheGuard
}

#[cfg(test)]
pub fn reset_entry_cache_for_test() {
    ENTRY_CACHE.with(|c| {
        let mut st = c.borrow_mut();
        st.depth = 0;
        st.inspect_cache.clear();
        st.pending_appearances.clear();
    });
}

fn inspect_args_lightweight(args_json: &str) -> bool {
    serde_json::from_str::<serde_json::Value>(args_json)
        .ok()
        .and_then(|v| v.get("bodies").cloned())
        .map(|b| matches!(b.as_str(), Some("names" | "none")) || b.as_bool() == Some(false))
        .unwrap_or(false)
}

fn is_readonly_cmd(cmd: &str) -> bool {
    matches!(
        cmd,
        "document.inspect"
            | "plugin.preview"
            | "storage.get"
            | "browser.find"
            | "measure.distance"
            | "measure.angle"
            | "measure.mass"
            | "measure.interference"
            | "measure.body_info"
            | "model.faces"
            | "model.edges"
    )
}

fn needs_appearance_flush_before(cmd: &str, args: &str) -> bool {
    if matches!(
        cmd,
        "solid.remove"
            | "solid.delete"
            | "solid.combine"
            | "solid.boolean"
            | "solid.join"
            | "solid.cut"
            | "solid.rename"
            | "timeline.delete"
            | "timeline.rollback"
            | "timeline.suppress"
            | "browser.delete"
            | "browser.rename"
            | "export.step"
            | "export.stl"
            | "export.obj"
            | "export.glb"
            | "file.save"
            | "document.save"
    ) {
        return true;
    }
    if cmd == "document.inspect" && !inspect_args_lightweight(args) {
        return true;
    }
    false
}

fn try_parse_simple_appearance(args: &str) -> Option<(Vec<String>, String)> {
    let val = serde_json::from_str::<serde_json::Value>(args).ok()?;
    let obj = val.as_object()?;
    if obj.len() != 2 {
        return None;
    }
    let color = obj.get("color")?.as_str()?.trim();
    if color.is_empty() {
        return None;
    }
    let bodies_val = obj.get("bodies")?;
    let bodies: Vec<String> = match bodies_val {
        serde_json::Value::String(s) => {
            if s.is_empty() { return None; }
            vec![s.clone()]
        }
        serde_json::Value::Array(arr) => {
            if arr.is_empty() { return None; }
            let mut out = Vec::with_capacity(arr.len());
            for item in arr {
                out.push(item.as_str()?.to_string());
            }
            out
        }
        _ => return None,
    };
    Some((bodies, color.to_string()))
}

/// Flushes all queued simple `appearance.assign` calls batched by color (1 host call per unique color).
pub fn flush_appearance_batch() {
    let batches: Vec<(String, Vec<String>)> = ENTRY_CACHE.with(|c| {
        let mut st = c.borrow_mut();
        std::mem::take(&mut st.pending_appearances)
    });
    for (color, bodies) in batches {
        if bodies.is_empty() {
            continue;
        }
        let payload = serde_json::json!({ "bodies": bodies, "color": color }).to_string();
        let _ = imp::run_command("appearance.assign", &payload);
    }
}

/// 호스트 명령을 실행합니다. `storage.patch` 실패는 호출한 쪽이 무시하더라도 기억해 두어,
/// `execute_entry`가 저장되지 않은 작업을 "ok"로 끝내지 않게 합니다.
pub fn run_command(cmd: &str, args: &str) -> Result<String, PluginError> {
    let cache_active = ENTRY_CACHE.with(|c| c.borrow().depth > 0);
    if cache_active {
        if cmd == "appearance.assign" {
            if let Some((bodies, color)) = try_parse_simple_appearance(args) {
                ENTRY_CACHE.with(|c| {
                    let mut st = c.borrow_mut();
                    // Keep lightweight document.inspect entries (names/none/false) valid across pure color edits.
                    st.inspect_cache.retain(|k, _| inspect_args_lightweight(k));
                    for body in &bodies {
                        for (_, list) in st.pending_appearances.iter_mut() {
                            list.retain(|b| b != body);
                        }
                    }
                    if let Some((_, list)) = st
                        .pending_appearances
                        .iter_mut()
                        .find(|(col, _)| col.eq_ignore_ascii_case(&color))
                    {
                        for body in bodies {
                            if !list.contains(&body) {
                                list.push(body);
                            }
                        }
                    } else {
                        st.pending_appearances.push((color, bodies));
                    }
                });
                return Ok(r#"{"bodies":[],"faces":[],"components":[],"appearance":null}"#.to_string());
            } else {
                // Non-simple appearance.assign (clear / pbr / emissive / faces / components): flush first so ordering holds.
                flush_appearance_batch();
            }
        } else if needs_appearance_flush_before(cmd, args) {
            flush_appearance_batch();
        }

        if cmd == "document.inspect" {
            if let Some(cached) = ENTRY_CACHE.with(|c| c.borrow().inspect_cache.get(args).cloned()) {
                return Ok(cached);
            }
        }
    }

    let result = imp::run_command(cmd, args);
    if let (Err(e), "storage.patch") = (&result, cmd) {
        STORAGE_WRITE_ERROR.with(|s| {
            s.borrow_mut().get_or_insert_with(|| e.clone());
        });
    }

    if cache_active {
        if cmd == "document.inspect" {
            if let Ok(ref raw) = result {
                ENTRY_CACHE.with(|c| {
                    c.borrow_mut()
                        .inspect_cache
                        .insert(args.to_string(), raw.clone());
                });
            }
        } else if !is_readonly_cmd(cmd) {
            ENTRY_CACHE.with(|c| {
                let mut st = c.borrow_mut();
                if cmd == "appearance.assign" {
                    st.inspect_cache.retain(|k, _| inspect_args_lightweight(k));
                } else {
                    st.inspect_cache.clear();
                }
            });
        }
    }

    result
}

/// 마지막 호출 이후 처음 발생한 저장 실패를 꺼냅니다.
pub fn take_storage_write_error() -> Option<PluginError> {
    STORAGE_WRITE_ERROR.with(|s| s.borrow_mut().take())
}

pub fn log(level: Level, message: &str) {
    let safe = truncate_log_message_utf8(message, 960);
    imp::log(level, &safe);
}

pub use imp::{
    design_get_token, forms_open, put_blob, read_file, ui_clear_data, ui_set_data, ui_set_data_owned, ui_show_panel,
    user_storage_get, user_storage_set, write_file, CommandFailure, FieldFailure, Level,
    PluginError,
};

#[cfg(all(test, not(target_arch = "wasm32")))]
pub use imp::{
    seed_mock_read_file, take_mock_blobs, take_mock_files, take_mock_forms_opened,
    take_mock_panel_vis, take_mock_ui_data, with_mock_host,
};
