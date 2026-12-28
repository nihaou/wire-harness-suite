//! SolidCraft WIT host adapter (real WASM component bindings on wasm32, mockable host on native tests)

#[cfg(target_arch = "wasm32")]
mod imp {
    wit_bindgen::generate!({
        world: "command-plugin",
        path: "wit/plugin.wit",
    });

    pub use craft::plugin::log::Level;
    pub use craft::plugin::types::{CommandFailure, FieldFailure, PluginError};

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

    export!(WasmHarnessPlugin);
}

#[cfg(not(target_arch = "wasm32"))]
mod imp {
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
        MOCK_HANDLER.with(|h| *h.borrow_mut() = Some(Box::new(handler)));
        let res = f();
        MOCK_HANDLER.with(|h| *h.borrow_mut() = None);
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
        MOCK_USER_STORE.with(|us| {
            us.borrow_mut().insert(key.to_string(), value.to_string());
        });
        Ok(())
    }

    #[allow(dead_code)]
    pub fn user_storage_remove(key: &str) -> Result<bool, PluginError> {
        Ok(MOCK_USER_STORE.with(|us| us.borrow_mut().remove(key).is_some()))
    }
}

pub use imp::{
    log, put_blob, read_file, run_command, user_storage_get, user_storage_set, write_file,
    CommandFailure, FieldFailure, Level, PluginError,
};

#[cfg(all(test, not(target_arch = "wasm32")))]
pub use imp::{seed_mock_read_file, take_mock_blobs, take_mock_files, with_mock_host};
