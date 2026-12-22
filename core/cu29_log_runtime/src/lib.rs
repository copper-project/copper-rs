#![cfg_attr(not(feature = "std"), no_std)]
#[cfg(not(feature = "std"))]
extern crate alloc;

mod sync_compat;

#[cfg(not(feature = "std"))]
use alloc::sync::Arc;
#[cfg(feature = "std")]
use std::sync::Arc;

use core::sync::atomic::{AtomicUsize, Ordering};
use cu29_clock::RobotClock;
use cu29_log::CuLogEntry;
#[allow(unused_imports)]
use cu29_log::CuLogLevel;
use cu29_traits::{CuError, CuResult, WriteStream};
use log::Log;
use sync_compat::{Mutex, OnceLock, get_or_init, lock as lock_mutex};

#[cfg(not(feature = "std"))]
mod imp {
    pub use alloc::boxed::Box;
    pub use alloc::vec::Vec;
}

#[cfg(feature = "std")]
mod imp {
    pub use bincode::config::Configuration;
    pub use bincode::enc::Encode;
    pub use bincode::enc::Encoder;
    pub use bincode::enc::EncoderImpl;
    pub use bincode::enc::write::Writer;
    pub use bincode::error::EncodeError;
    pub use std::fmt::{Debug, Formatter};
    pub use std::fs::File;
    pub use std::io::{BufWriter, Write};
    pub use std::path::PathBuf;

    #[cfg(debug_assertions)]
    pub use {std::collections::HashMap, strfmt::strfmt};
}

use imp::*;

/// Existing type-erased leaf boundary for structured-log consumers.
///
/// Generated code may place a statically composed semantic-output adapter here
/// without adding another layer of runtime dispatch.
type StructuredLogSink = Box<dyn WriteStream<CuLogEntry> + Send + 'static>;

/// Callback signature: receives the structured entry plus its format string and param names.
pub type LiveLogListener = Box<dyn Fn(&CuLogEntry, &str, &[&str]) + Send + Sync + 'static>;

pub type LiveLogListenerId = usize;

type SharedLiveLogListener = Arc<dyn Fn(&CuLogEntry, &str, &[&str]) + Send + Sync + 'static>;

#[derive(Clone)]
struct LiveLogRegistration {
    id: LiveLogListenerId,
    callback: SharedLiveLogListener,
    #[cfg(all(feature = "std", debug_assertions))]
    output: LiveLogOutput,
}

#[cfg(all(feature = "std", debug_assertions))]
#[derive(Clone, Copy, PartialEq, Eq)]
enum LiveLogOutput {
    Observer,
    Stdout,
    Monitor,
}

struct LiveLogListeners {
    next_id: LiveLogListenerId,
    listeners: Arc<Vec<LiveLogRegistration>>,
}

impl Default for LiveLogListeners {
    fn default() -> Self {
        Self {
            next_id: 1,
            listeners: Arc::new(Vec::new()),
        }
    }
}

impl LiveLogListeners {
    fn insert(&mut self, listener: LiveLogListener) -> LiveLogListenerId {
        let id = self.next_id;
        self.next_id = self.next_id.saturating_add(1).max(1);
        Arc::make_mut(&mut self.listeners).push(LiveLogRegistration {
            id,
            callback: Arc::from(listener),
            #[cfg(all(feature = "std", debug_assertions))]
            output: LiveLogOutput::Observer,
        });
        id
    }

    fn remove(&mut self, id: LiveLogListenerId) {
        Arc::make_mut(&mut self.listeners).retain(|listener| listener.id != id);
    }

    #[cfg(all(test, feature = "std", debug_assertions))]
    fn notify(&self, entry: &CuLogEntry, format_str: &str, param_names: &[&str]) {
        notify_listener_snapshot(&self.listeners, entry, format_str, param_names);
    }
}

fn notify_listener_snapshot(
    listeners: &[LiveLogRegistration],
    entry: &CuLogEntry,
    format_str: &str,
    param_names: &[&str],
) {
    #[cfg(all(feature = "std", debug_assertions))]
    let monitor_active = listeners
        .iter()
        .any(|listener| listener.output == LiveLogOutput::Monitor);
    #[cfg(all(feature = "std", debug_assertions))]
    let mut stdout_notified = false;
    for listener in listeners {
        #[cfg(all(feature = "std", debug_assertions))]
        if listener.output == LiveLogOutput::Stdout {
            if monitor_active || stdout_notified {
                continue;
            }
            stdout_notified = true;
        }
        (listener.callback)(entry, format_str, param_names);
    }
}

pub struct LiveLogListenerGuard {
    id: Option<LiveLogListenerId>,
}

impl Drop for LiveLogListenerGuard {
    fn drop(&mut self) {
        if let Some(id) = self.id.take() {
            unregister_live_log_listener_id(id);
        }
    }
}

#[cfg(all(feature = "std", debug_assertions))]
pub fn format_message_only(
    format_str: &str,
    params: &[String],
    named_params: &HashMap<String, String>,
) -> CuResult<String> {
    if format_str.contains("{}") {
        let mut formatted = format_str.to_string();
        for param in params.iter() {
            if !formatted.contains("{}") {
                break;
            }
            formatted = formatted.replacen("{}", param, 1);
        }
        if !named_params.is_empty() {
            let mut named = named_params.iter().collect::<Vec<_>>();
            named.sort_by(|a, b| a.0.cmp(b.0));
            for (name, value) in named {
                if formatted.contains("{}") {
                    formatted = formatted.replacen("{}", value, 1);
                }
                formatted = formatted.replace(&format!("{{{name}}}"), value);
            }
        }
        return Ok(formatted);
    }

    // Named replacement
    imp::strfmt(format_str, named_params).map_err(|e| {
        cu29_traits::CuError::new_with_cause(
            format!(
                "Failed to format log message: {format_str:?} with variables [{named_params:?}]"
            )
            .as_str(),
            e,
        )
    })
}

/// Only the owner can close the sink. A cloned callback context may outlive it.
struct LoggerState {
    sink: Mutex<Option<StructuredLogSink>>,
    clock: RobotClock,
    bytes: AtomicUsize,
    #[cfg(all(feature = "std", debug_assertions))]
    text: Option<SharedLiveLogListener>,
}

// Live observers intentionally see the process. They do not select a recording.
static LISTENERS: OnceLock<Mutex<LiveLogListeners>> = OnceLock::new();
// Compatibility for standalone calls without a context or an execution scope.
// Never choose between multiple recordings based on their initialization order.
static ACTIVE: Mutex<Vec<Arc<LoggerState>>> = Mutex::new(Vec::new());

#[cfg(feature = "std")]
enum Route {
    Unscoped,
    Preparing,
    Bound(Arc<LoggerState>),
}

#[cfg(feature = "std")]
std::thread_local! {
    static CURRENT: std::cell::RefCell<Route> = const { std::cell::RefCell::new(Route::Unscoped) };
}

#[doc(hidden)]
#[must_use]
pub struct LoggerScope {
    #[cfg(feature = "std")]
    previous: Route,
    _thread_bound: core::marker::PhantomData<*const ()>,
}

impl LoggerScope {
    fn bind(_state: &Arc<LoggerState>) -> Self {
        Self {
            #[cfg(feature = "std")]
            previous: CURRENT.replace(Route::Bound(_state.clone())),
            _thread_bound: core::marker::PhantomData,
        }
    }
}

impl Drop for LoggerScope {
    fn drop(&mut self) {
        #[cfg(feature = "std")]
        CURRENT.set(core::mem::replace(&mut self.previous, Route::Unscoped));
    }
}

/// A bound context never falls back to a different runtime, even after shutdown.
#[doc(hidden)]
#[derive(Clone, Default)]
pub struct LoggerHandle(Option<Arc<LoggerState>>);

impl core::fmt::Debug for LoggerHandle {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("LoggerHandle")
            .field("bound", &self.0.is_some())
            .finish()
    }
}

impl LoggerHandle {
    #[cfg(feature = "std")]
    pub fn enter(&self) -> Option<LoggerScope> {
        self.0.as_ref().map(LoggerScope::bind)
    }

    pub fn log(&self, entry: &mut CuLogEntry, format: &str, names: &[&str]) -> CuResult<()> {
        match &self.0 {
            Some(state) => state.write(entry, format, names),
            None => log_inner(entry, format, names),
        }
    }
}

impl LoggerState {
    fn write(&self, entry: &mut CuLogEntry, format: &str, names: &[&str]) -> CuResult<()> {
        entry.time = self.clock.now();
        {
            let mut guard = lock_mutex(&self.sink);
            let sink = guard
                .as_mut()
                .ok_or_else(|| CuError::from_static("Structured log runtime has stopped"))?;
            sink.log(entry)?;
            if let Some(bytes) = sink.last_log_bytes() {
                self.bytes.fetch_add(bytes, Ordering::Relaxed);
            }
        }
        #[cfg(all(feature = "std", debug_assertions))]
        if let Some(text) = &self.text {
            text(entry, format, names);
        }
        notify_live_listeners(entry, format, names);
        Ok(())
    }
}

pub struct NullLog;
impl Log for NullLog {
    fn enabled(&self, _metadata: &log::Metadata) -> bool {
        false
    }

    fn log(&self, _record: &log::Record) {}
    fn flush(&self) {}
}

/// Owns a single recording, its clock, and byte accounting.
///
/// Dropping this owner closes only its own sink. Contexts retained by background
/// work cannot extend the recording or redirect late writes to another owner.
pub struct LoggerRuntime {
    state: Arc<LoggerState>,
}

impl LoggerRuntime {
    /// `sink` consumes each semantic structured-log entry.
    ///
    /// The default generated sink writes the local binary stream; generated
    /// applications may instead supply a statically composed output adapter.
    /// `extra_text_logger` is the logger that will log the text logs in real time. This is slow and only for debug builds.
    pub fn init(
        clock: RobotClock,
        sink: impl WriteStream<CuLogEntry> + 'static,
        #[allow(unused_variables)] extra_text_logger: Option<impl Log + 'static>,
    ) -> Self {
        get_or_init(&LISTENERS, || Mutex::new(LiveLogListeners::default()));
        #[cfg(all(feature = "std", debug_assertions))]
        let text = extra_text_logger.map(|logger| -> SharedLiveLogListener {
            Arc::new(move |entry, format_str, param_names| {
                // Build a text line from structured data—no parsing.
                let params: Vec<String> = entry.params.iter().map(|v| v.to_string()).collect();
                let mut named_params = HashMap::new();
                let mut param_names_iter = param_names.iter();
                for (name_index, value) in entry.paramname_indexes.iter().zip(params.iter()) {
                    if *name_index != cu29_log::ANONYMOUS {
                        let Some(name) = param_names_iter.next() else {
                            continue;
                        };
                        named_params.insert(name.to_string(), value.clone());
                    }
                }
                if let Ok(line) = format_message_only(format_str, params.as_slice(), &named_params)
                {
                    logger.log(
                        &log::Record::builder()
                            .args(format_args!("{line}"))
                            .level(match entry.level {
                                CuLogLevel::Debug => log::Level::Debug,
                                CuLogLevel::Info => log::Level::Info,
                                CuLogLevel::Warning => log::Level::Warn,
                                CuLogLevel::Error => log::Level::Error,
                                CuLogLevel::Critical => log::Level::Error,
                            })
                            .target("cu29_log")
                            .module_path_static(Some("cu29_log"))
                            .file_static(Some("cu29_log"))
                            .line(Some(0))
                            .build(),
                    );
                }
            })
        });
        let state = Arc::new(LoggerState {
            sink: Mutex::new(Some(Box::new(sink))),
            clock,
            bytes: AtomicUsize::new(0),
            #[cfg(all(feature = "std", debug_assertions))]
            text,
        });
        lock_mutex(&ACTIVE).push(state.clone());
        Self { state }
    }

    #[doc(hidden)]
    pub fn handle(&self) -> LoggerHandle {
        LoggerHandle(Some(self.state.clone()))
    }

    /// Bind context-free calls for this callback, restoring the caller on unwind.
    #[doc(hidden)]
    pub fn enter(&self) -> LoggerScope {
        LoggerScope::bind(&self.state)
    }

    /// Setup runs before the new sink exists. Never write it into another app.
    #[doc(hidden)]
    pub fn preparing() -> LoggerScope {
        LoggerScope {
            #[cfg(feature = "std")]
            previous: CURRENT.replace(Route::Preparing),
            _thread_bound: core::marker::PhantomData,
        }
    }

    #[doc(hidden)]
    pub fn bytes_total(&self) -> u64 {
        self.state.bytes.load(Ordering::Relaxed) as u64
    }

    #[doc(hidden)]
    pub fn try_flush(&self) -> CuResult<()> {
        if let Some(sink) = lock_mutex(&self.state.sink).as_mut() {
            sink.flush()?;
        }
        Ok(())
    }

    pub fn flush(&self) {
        let _ = self.try_flush();
    }
}

impl Drop for LoggerRuntime {
    fn drop(&mut self) {
        // Flush and destroy outside locks. A sink can join workers that log on exit.
        let sink = lock_mutex(&self.state.sink).take();
        if let Some(mut sink) = sink {
            let _ = sink.flush();
        }
        lock_mutex(&ACTIVE).retain(|state| !Arc::ptr_eq(state, &self.state));
    }
}

fn current_logger() -> Option<Arc<LoggerState>> {
    #[cfg(feature = "std")]
    {
        CURRENT.with_borrow(|route| match route {
            Route::Unscoped => single_logger(),
            Route::Preparing => None,
            Route::Bound(state) => Some(state.clone()),
        })
    }
    #[cfg(not(feature = "std"))]
    single_logger()
}

fn single_logger() -> Option<Arc<LoggerState>> {
    match lock_mutex(&ACTIVE).as_slice() {
        [only] => Some(only.clone()),
        _ => None,
    }
}

fn log_inner(entry: &mut CuLogEntry, format: &str, names: &[&str]) -> CuResult<()> {
    if let Some(state) = current_logger() {
        return state.write(entry, format, names);
    }
    notify_live_listeners(entry, format, names);
    Err(CuError::from_static(
        "Structured logging requires a runtime context or a single active logger",
    ))
}

/// Record in the current execution scope or the only active standalone logger.
#[inline(always)]
pub fn log(entry: &mut CuLogEntry) -> CuResult<()> {
    log_inner(entry, "", &[])
}

/// Bytes written in the current scope, or zero when no unique logger exists.
pub fn structured_log_bytes_total() -> u64 {
    current_logger().map_or(0, |state| state.bytes.load(Ordering::Relaxed) as u64)
}

#[cfg(debug_assertions)]
pub fn log_debug_mode(entry: &mut CuLogEntry, format: &str, names: &[&str]) -> CuResult<()> {
    log_inner(entry, format, names)
}

/// Register a live log listener; subsequent logs invoke `cb`.
pub fn register_live_log_listener<F>(cb: F) -> Option<LiveLogListenerId>
where
    F: Fn(&CuLogEntry, &str, &[&str]) + Send + Sync + 'static,
{
    LISTENERS.get().map(|state| {
        let mut guard = lock_mutex(state);
        guard.insert(Box::new(cb))
    })
}

/// Register a scoped live log listener and remove it when the returned guard is dropped.
pub fn scoped_live_log_listener<F>(cb: F) -> LiveLogListenerGuard
where
    F: Fn(&CuLogEntry, &str, &[&str]) + Send + Sync + 'static,
{
    LiveLogListenerGuard {
        id: register_live_log_listener(cb),
    }
}

/// Register automatic console output, used only when no monitor log pane is active.
#[doc(hidden)]
#[cfg(all(feature = "std", debug_assertions))]
pub fn scoped_live_log_stdout_listener<F>(cb: F) -> LiveLogListenerGuard
where
    F: Fn(&CuLogEntry, &str, &[&str]) + Send + Sync + 'static,
{
    scoped_live_log_output_listener(cb, LiveLogOutput::Stdout)
}

/// Register a monitor log pane and suspend automatic console output until it closes.
#[doc(hidden)]
#[cfg(all(feature = "std", debug_assertions))]
pub fn scoped_live_log_monitor_listener<F>(cb: F) -> LiveLogListenerGuard
where
    F: Fn(&CuLogEntry, &str, &[&str]) + Send + Sync + 'static,
{
    scoped_live_log_output_listener(cb, LiveLogOutput::Monitor)
}

#[cfg(all(feature = "std", debug_assertions))]
fn scoped_live_log_output_listener<F>(cb: F, output: LiveLogOutput) -> LiveLogListenerGuard
where
    F: Fn(&CuLogEntry, &str, &[&str]) + Send + Sync + 'static,
{
    LiveLogListenerGuard {
        id: LISTENERS.get().map(|state| {
            let mut guard = lock_mutex(state);
            let id = guard.insert(Box::new(cb));
            if let Some(listener) = Arc::make_mut(&mut guard.listeners).last_mut() {
                listener.output = output;
            }
            id
        }),
    }
}

/// Remove a live log listener by id. No-op if runtime not initialized.
pub fn unregister_live_log_listener_id(id: LiveLogListenerId) {
    if let Some(state) = LISTENERS.get() {
        let mut guard = lock_mutex(state);
        guard.remove(id);
    }
}

/// Remove all registered live log listeners. No-op if runtime not initialized.
pub fn unregister_live_log_listener() {
    if let Some(state) = LISTENERS.get() {
        let mut guard = lock_mutex(state);
        Arc::make_mut(&mut guard.listeners).clear();
    }
}

/// Capture structured log entries emitted while `f` runs.
///
/// This is a scoped tee: existing live listeners still receive entries while
/// capture is active.
#[cfg(feature = "std")]
pub fn capture_live_logs<F, R>(f: F) -> (R, Vec<CuLogEntry>)
where
    F: FnOnce() -> R,
{
    let captured_logs = std::sync::Arc::new(std::sync::Mutex::new(Vec::<CuLogEntry>::new()));
    let listener_guard = LISTENERS.get().map(|_| {
        let captured_logs_for_listener = captured_logs.clone();
        scoped_live_log_listener(move |entry, _, _| {
            captured_logs_for_listener
                .lock()
                .expect("live log capture poisoned")
                .push(entry.clone());
        })
    });

    let result = f();
    drop(listener_guard);
    let logs = captured_logs
        .lock()
        .expect("live log capture poisoned")
        .clone();

    (result, logs)
}

/// Notify registered listener if any.
#[allow(clippy::collapsible_if)]
pub(crate) fn notify_live_listeners(entry: &CuLogEntry, format_str: &str, param_names: &[&str]) {
    if let Some(state) = LISTENERS.get() {
        let snapshot = {
            let guard = lock_mutex(state);
            Arc::clone(&guard.listeners)
        };
        notify_listener_snapshot(&snapshot, entry, format_str, param_names);
    }
}
// This is an adaptation of the Iowriter from bincode.

#[cfg(feature = "std")]
pub struct OwningIoWriter<W: Write> {
    writer: BufWriter<W>,
    bytes_written: usize,
}

#[cfg(feature = "std")]
impl<W: Write> OwningIoWriter<W> {
    pub fn new(writer: W) -> Self {
        Self {
            writer: BufWriter::new(writer),
            bytes_written: 0,
        }
    }

    pub fn bytes_written(&self) -> usize {
        self.bytes_written
    }

    pub fn flush(&mut self) -> Result<(), EncodeError> {
        self.writer.flush().map_err(|inner| EncodeError::Io {
            inner,
            index: self.bytes_written,
        })
    }
}

#[cfg(feature = "std")]
impl<W: Write> Writer for OwningIoWriter<W> {
    #[inline(always)]
    fn write(&mut self, bytes: &[u8]) -> Result<(), EncodeError> {
        self.writer
            .write_all(bytes)
            .map_err(|inner| EncodeError::Io {
                inner,
                index: self.bytes_written,
            })?;
        self.bytes_written += bytes.len();
        Ok(())
    }
}

/// This allows this crate to be used outside of Copper (ie. decoupling it from the unifiedlog.
#[cfg(feature = "std")]
pub struct SimpleFileWriter {
    path: PathBuf,
    encoder: EncoderImpl<OwningIoWriter<File>, Configuration>,
}

#[cfg(feature = "std")]
impl SimpleFileWriter {
    pub fn new(path: &PathBuf) -> CuResult<Self> {
        let file = std::fs::OpenOptions::new()
            .create(true)
            .truncate(true)
            .write(true)
            .open(path)
            .map_err(|e| format!("Failed to open file: {e:?}"))?;

        let writer = OwningIoWriter::new(file);
        let encoder = EncoderImpl::new(writer, bincode::config::standard());

        Ok(SimpleFileWriter {
            path: path.clone(),
            encoder,
        })
    }
}

#[cfg(feature = "std")]
impl Debug for SimpleFileWriter {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        write!(f, "SimpleFileWriter for path {:?}", self.path)
    }
}

#[cfg(feature = "std")]
impl WriteStream<CuLogEntry> for SimpleFileWriter {
    #[inline(always)]
    fn log(&mut self, obj: &CuLogEntry) -> CuResult<()> {
        obj.encode(&mut self.encoder)
            .map_err(|e| format!("Failed to write to file: {e:?}"))?;
        Ok(())
    }

    fn flush(&mut self) -> CuResult<()> {
        self.encoder
            .writer()
            .flush()
            .map_err(|e| format!("Failed to flush file: {e:?}"))?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use crate::CuLogEntry;
    use bincode::config::standard;
    use cu29_log::{CuLogLevel, CuLogOrigin};
    use cu29_value::Value;
    use smallvec::smallvec;

    #[cfg(not(feature = "std"))]
    use alloc::string::ToString;

    #[cfg(all(feature = "std", debug_assertions))]
    #[test]
    fn test_monitor_routes_logs_without_stdout_and_preserves_observers() {
        use crate::{LiveLogListeners, LiveLogOutput};
        use std::sync::{Arc, Mutex};

        let calls = Arc::new(Mutex::new(Vec::new()));
        let mut listeners = LiveLogListeners::default();
        let mut add = |name, output| {
            let calls = calls.clone();
            let id = listeners.insert(Box::new(move |_, _, _| {
                calls.lock().unwrap().push(name);
            }));
            Arc::make_mut(&mut listeners.listeners)
                .last_mut()
                .unwrap()
                .output = output;
            id
        };
        let stdout = add("stdout", LiveLogOutput::Stdout);
        add("other stdout", LiveLogOutput::Stdout);
        add("observer", LiveLogOutput::Observer);
        let monitor = add("monitor", LiveLogOutput::Monitor);
        let entry = CuLogEntry {
            time: 0.into(),
            level: CuLogLevel::Debug,
            origin: CuLogOrigin::default(),
            msg_index: 1,
            paramname_indexes: smallvec![],
            params: smallvec![],
        };

        // Both runtimes' automatic stdout listeners are suppressed while the pane is active.
        listeners.notify(&entry, "rc channels", &[]);
        assert_eq!(*calls.lock().unwrap(), ["observer", "monitor"]);

        // Closing the pane resumes headless output without removing the independent observer.
        listeners.remove(monitor);
        calls.lock().unwrap().clear();
        listeners.notify(&entry, "rc channels", &[]);
        assert_eq!(*calls.lock().unwrap(), ["stdout", "observer"]);

        // Removing one runtime's listener leaves the other runtime's fallback available.
        listeners.remove(stdout);
        calls.lock().unwrap().clear();
        listeners.notify(&entry, "rc channels", &[]);
        assert_eq!(*calls.lock().unwrap(), ["other stdout", "observer"]);
    }

    #[cfg(feature = "std")]
    #[test]
    fn listener_can_unregister_and_log_again_without_holding_logger_locks() {
        use super::{
            AtomicUsize, CuResult, LISTENERS, LoggerRuntime, NullLog, Ordering, log,
            register_live_log_listener, unregister_live_log_listener_id,
        };
        use cu29_clock::RobotClock;
        use cu29_traits::WriteStream;
        use std::sync::Arc;
        #[derive(Debug)]
        struct CountSink(Arc<AtomicUsize>);
        impl WriteStream<CuLogEntry> for CountSink {
            fn log(&mut self, _: &CuLogEntry) -> CuResult<()> {
                self.0.fetch_add(1, Ordering::Relaxed);
                Ok(())
            }
        }
        let logs = Arc::new(AtomicUsize::new(0));
        let runtime = LoggerRuntime::init(
            RobotClock::default(),
            CountSink(logs.clone()),
            None::<NullLog>,
        );
        let listener_id = Arc::new(AtomicUsize::new(0));
        let registered_id = listener_id.clone();
        let calls = Arc::new(AtomicUsize::new(0));
        let observed = calls.clone();
        let id = register_live_log_listener(move |entry, _, _| {
            assert!(LISTENERS.get().unwrap().try_lock().is_ok());
            unregister_live_log_listener_id(registered_id.load(Ordering::Relaxed));
            observed.fetch_add(1, Ordering::Relaxed);
            log(&mut entry.clone()).unwrap();
        })
        .unwrap();
        listener_id.store(id, Ordering::Relaxed);
        let mut entry = CuLogEntry {
            time: 0.into(),
            level: CuLogLevel::Info,
            origin: CuLogOrigin::default(),
            msg_index: 1,
            paramname_indexes: smallvec![],
            params: smallvec![],
        };
        log(&mut entry).unwrap();
        assert_eq!(logs.load(Ordering::Relaxed), 2);
        assert_eq!(calls.load(Ordering::Relaxed), 1);
        drop(runtime);
    }

    #[test]
    fn test_encode_decode_structured_log() {
        let log_entry = CuLogEntry {
            time: 0.into(),
            level: CuLogLevel::Info,
            origin: CuLogOrigin::default(),
            msg_index: 1,
            paramname_indexes: smallvec![2, 3],
            params: smallvec![Value::String("test".to_string())],
        };
        let encoded = bincode::encode_to_vec(&log_entry, standard()).unwrap();
        let decoded_tuple: (CuLogEntry, usize) =
            bincode::decode_from_slice(&encoded, standard()).unwrap();
        assert_eq!(log_entry, decoded_tuple.0);
    }

    #[cfg(all(feature = "std", debug_assertions))]
    #[test]
    fn test_format_message_only_mixes_named_and_positional_placeholders() {
        let params = vec!["event payload".to_string()];
        let mut named_params = std::collections::HashMap::new();
        named_params.insert("hash".to_string(), "0x000000000".to_string());
        named_params.insert("size".to_string(), "420".to_string());

        let formatted = crate::format_message_only(
            "File closed after hash was calculated Hash: {hash}, size: {size};\n{}",
            &params,
            &named_params,
        )
        .unwrap();

        assert_eq!(
            formatted,
            "File closed after hash was calculated Hash: 0x000000000, size: 420;\nevent payload"
        );
    }
}
