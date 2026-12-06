use cu29::prelude::*;
use gstreamer::prelude::*;

use bincode::de::{BorrowDecoder, Decoder};
use bincode::enc::Encoder;
use bincode::error::{DecodeError, EncodeError};
use bincode::{BorrowDecode, Decode, Encode};
use circular_buffer::FixedCircularBuffer;
use gstreamer::buffer::{BufferMap, Readable};
use gstreamer::{
    Buffer, BufferRef, Bus, Caps, ClockTime, FlowSuccess, MessageView, Pipeline, parse,
};
use gstreamer_app::{AppSink, AppSinkCallbacks};
use serde::{Deserialize, Serialize};
use std::any::Any;
use std::fmt::Debug;
use std::ops::Deref;
use std::str::FromStr;
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

#[derive(Debug, Clone, Reflect)]
#[reflect(opaque, from_reflect = false, no_field_bounds)]
pub enum CuGstBuffer {
    Live(Buffer),
    Replay(Arc<[u8]>),
}

pub enum CuGstBufferRead<'a> {
    Live(BufferMap<'a, Readable>),
    Replay(&'a [u8]),
}

impl<'a> CuGstBufferRead<'a> {
    pub fn as_slice(&self) -> &[u8] {
        match self {
            Self::Live(buffer) => buffer.as_slice(),
            Self::Replay(bytes) => bytes,
        }
    }
}

impl AsRef<[u8]> for CuGstBufferRead<'_> {
    fn as_ref(&self) -> &[u8] {
        self.as_slice()
    }
}

impl Deref for CuGstBufferRead<'_> {
    type Target = [u8];

    fn deref(&self) -> &Self::Target {
        self.as_slice()
    }
}

impl Default for CuGstBuffer {
    fn default() -> Self {
        Self::Replay(Vec::<u8>::new().into())
    }
}

impl From<Buffer> for CuGstBuffer {
    fn from(buffer: Buffer) -> Self {
        Self::Live(buffer)
    }
}

impl CuGstBuffer {
    pub fn map_readable(&self) -> CuResult<CuGstBufferRead<'_>> {
        match self {
            Self::Live(buffer) => buffer
                .as_ref()
                .map_readable()
                .map(CuGstBufferRead::Live)
                .map_err(|e| CuError::new_with_cause("Could not map the gstreamer buffer", e)),
            Self::Replay(bytes) => Ok(CuGstBufferRead::Replay(bytes)),
        }
    }

    pub fn as_live(&self) -> Option<&Buffer> {
        match self {
            Self::Live(buffer) => Some(buffer),
            Self::Replay(_) => None,
        }
    }
}

impl Serialize for CuGstBuffer {
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        self.map_readable()
            .map_err(serde::ser::Error::custom)?
            .as_slice()
            .serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for CuGstBuffer {
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: serde::Deserializer<'de>,
    {
        let data = Vec::<u8>::deserialize(deserializer)?;
        Ok(CuGstBuffer::Replay(data.into()))
    }
}

impl<Context> Decode<Context> for CuGstBuffer {
    fn decode<D: Decoder<Context = Context>>(decoder: &mut D) -> Result<Self, DecodeError> {
        let vec: Vec<u8> = Vec::decode(decoder)?;
        Ok(CuGstBuffer::Replay(vec.into()))
    }
}

impl<'de, Context> BorrowDecode<'de, Context> for CuGstBuffer {
    fn borrow_decode<D: BorrowDecoder<'de, Context = Context>>(
        decoder: &mut D,
    ) -> Result<Self, DecodeError> {
        CuGstBuffer::decode(decoder)
    }
}

impl Encode for CuGstBuffer {
    fn encode<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        self.map_readable()
            .map_err(|e| EncodeError::OtherString(e.to_string()))?
            .as_slice()
            .encode(encoder)
    }
}

pub type CuDefaultGStreamer = CuGStreamer<8>;

/// Frame delivery policy for [`CuGStreamer`]'s internal ring buffer.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, Reflect)]
pub enum FrameMode {
    /// Deliver buffered frames in FIFO order (default).
    #[default]
    Fifo,
    /// Deliver the most recent buffered frame and discard older queued frames.
    Newest,
}

impl FrameMode {
    pub fn from_config(config: &ComponentConfig) -> CuResult<Self> {
        match config.get::<String>("frame_mode")? {
            None => Ok(Self::default()),
            Some(mode) => match mode.as_str() {
                "fifo" => Ok(Self::Fifo),
                "newest" => Ok(Self::Newest),
                other => Err(CuError::from(format!(
                    "Invalid frame_mode '{other}': expected \"fifo\" or \"newest\"."
                ))),
            },
        }
    }
}

/// Largest `reconnect_interval_ms` that a [`CuDuration`] can represent.
///
/// `CuDuration` counts nanoseconds in a `u64`, so this is the largest
/// millisecond value that still fits in `u64::MAX` nanoseconds (~584 years).
const MAX_RECONNECT_INTERVAL_MS: u64 = u64::MAX / 1_000_000;

/// Longest single condvar wait while a reconnect delay is pending.
///
/// The delay itself is measured on the robot clock. The bus worker only sleeps
/// in short slices between clock reads, so a mocked or simulated clock that
/// advances is noticed promptly and `stop()` is never held up.
const RETRY_WAIT_SLICE: Duration = Duration::from_millis(50);

fn reconnect_interval_from_config(config: &ComponentConfig) -> CuResult<Option<CuDuration>> {
    match config.get::<u64>("reconnect_interval_ms")? {
        None => Ok(None),
        Some(0) => Err(CuError::from(
            "Invalid reconnect_interval_ms '0': expected a positive integer in milliseconds.",
        )),
        Some(ms) if ms > MAX_RECONNECT_INTERVAL_MS => Err(CuError::from(format!(
            "Invalid reconnect_interval_ms '{ms}': expected a positive integer no greater than {MAX_RECONNECT_INTERVAL_MS} milliseconds."
        ))),
        Some(ms) => Ok(Some(CuDuration::from_millis(ms))),
    }
}

const BUS_POLL_TIMEOUT: ClockTime = ClockTime::from_mseconds(50);

#[derive(Debug, Clone)]
enum StreamFailure {
    Eos,
    Error {
        source: String,
        message: String,
        debug: Option<String>,
    },
}

impl StreamFailure {
    fn to_cu_error(&self) -> CuError {
        match self {
            Self::Eos => CuError::from("GStreamer pipeline reached end-of-stream (EOS)."),
            Self::Error {
                source,
                message,
                debug,
            } => {
                let err = CuError::from(format!("GStreamer pipeline error from '{source}'"));
                match debug.as_deref().filter(|d| !d.is_empty()) {
                    Some(debug_info) => err.add_cause(&format!("{message} ({debug_info})")),
                    None => err.add_cause(message),
                }
            }
        }
    }
}

struct FrameRing<const N: usize> {
    buffer: FixedCircularBuffer<CuGstBuffer, N>,
    mode: FrameMode,
    dropped_frames: u64,
    terminal_failure: Option<StreamFailure>,
}

impl<const N: usize> FrameRing<N> {
    fn new(mode: FrameMode) -> Self {
        Self {
            buffer: FixedCircularBuffer::new(),
            mode,
            dropped_frames: 0,
            terminal_failure: None,
        }
    }

    fn push(&mut self, frame: CuGstBuffer) {
        if self.buffer.push_back(frame).is_some() {
            self.dropped_frames = self.dropped_frames.saturating_add(1);
        }
    }

    fn pop(&mut self) -> Option<CuGstBuffer> {
        match self.mode {
            FrameMode::Fifo => self.buffer.pop_front(),
            FrameMode::Newest => {
                let newest = self.buffer.pop_back()?;
                let stale = self.buffer.len() as u64;
                if stale > 0 {
                    self.dropped_frames = self.dropped_frames.saturating_add(stale);
                    self.buffer.clear();
                }
                Some(newest)
            }
        }
    }

    fn dropped_frames(&self) -> u64 {
        self.dropped_frames
    }

    fn terminal_failure(&self) -> Option<&StreamFailure> {
        self.terminal_failure.as_ref()
    }

    fn latch_failure(&mut self, failure: StreamFailure) {
        match (&self.terminal_failure, &failure) {
            (None, _) | (Some(StreamFailure::Eos), StreamFailure::Error { .. }) => {
                self.terminal_failure = Some(failure);
            }
            _ => {}
        }
    }

    fn reset(&mut self) {
        self.buffer.clear();
        self.dropped_frames = 0;
        self.terminal_failure = None;
    }

    fn clear_buffer(&mut self) {
        self.buffer.clear();
    }
}

struct BusWorker {
    stop: Arc<(Mutex<bool>, Condvar)>,
    bus: Bus,
    handle: Option<JoinHandle<()>>,
}

impl BusWorker {
    fn spawn<const N: usize>(
        pipeline: Pipeline,
        bus: Bus,
        frame_ring: Arc<Mutex<FrameRing<N>>>,
        clock: RobotClock,
        reconnect_interval: Option<CuDuration>,
    ) -> CuResult<Self> {
        let stop = Arc::new((Mutex::new(false), Condvar::new()));
        let worker_stop = stop.clone();
        let worker_bus = bus.clone();

        let handle = thread::Builder::new()
            .name("cu-gstreamer-bus".into())
            .spawn(move || {
                run_bus_worker(
                    pipeline,
                    worker_bus,
                    frame_ring,
                    worker_stop,
                    clock,
                    reconnect_interval,
                );
            })
            .map_err(|e| {
                CuError::new_with_cause("Failed to spawn GStreamer bus worker thread.", e)
            })?;

        Ok(Self {
            stop,
            bus,
            handle: Some(handle),
        })
    }

    fn stop(&mut self) -> CuResult<()> {
        {
            let mut stopped = self
                .stop
                .0
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            *stopped = true;
            self.stop.1.notify_all();
        }
        self.bus.set_flushing(true);
        if let Some(handle) = self.handle.take() {
            join_bus_worker(handle)?;
        }
        Ok(())
    }
}

impl Drop for BusWorker {
    fn drop(&mut self) {
        if let Err(err) = self.stop() {
            error!(
                "GStreamer bus worker panicked during drop: {}",
                err.to_string()
            );
        }
    }
}

fn panic_message(payload: &(dyn Any + Send)) -> &str {
    payload
        .downcast_ref::<&str>()
        .copied()
        .or_else(|| payload.downcast_ref::<String>().map(String::as_str))
        .unwrap_or("unknown panic payload")
}

fn join_bus_worker(handle: JoinHandle<()>) -> CuResult<()> {
    handle.join().map_err(|payload| {
        CuError::from(format!(
            "GStreamer bus worker panicked: {}",
            panic_message(payload.as_ref())
        ))
    })
}

fn is_stopped(stop: &(Mutex<bool>, Condvar)) -> bool {
    *stop.0.lock().unwrap()
}

/// Waits `delay` of robot-clock time, returning `false` if `stop` is set first.
fn wait_retry_delay(stop: &(Mutex<bool>, Condvar), clock: &RobotClock, delay: CuDuration) -> bool {
    let start = clock.now();
    let mut stopped = stop.0.lock().unwrap();
    while !*stopped {
        let elapsed = clock.now() - start;
        if elapsed >= delay {
            return true;
        }
        let remaining: Duration = (delay - elapsed).into();
        let slice = remaining.min(RETRY_WAIT_SLICE);
        let (guard, _) = stop.1.wait_timeout(stopped, slice).unwrap();
        stopped = guard;
    }
    false
}

fn message_source_name(msg: &gstreamer::Message) -> String {
    msg.src()
        .map(|src| src.path_string().to_string())
        .unwrap_or_else(|| "unknown".to_string())
}

fn reconnect_pipeline<const N: usize>(
    pipeline: &Pipeline,
    bus: &Bus,
    frame_ring: &Mutex<FrameRing<N>>,
    stop: &(Mutex<bool>, Condvar),
    clock: &RobotClock,
    interval: CuDuration,
) {
    loop {
        if !wait_retry_delay(stop, clock, interval) {
            return;
        }

        if let Err(err) = pipeline.set_state(gstreamer::State::Null) {
            error!(
                "GStreamer: failed to reset pipeline to Null before reconnect: {}",
                err.to_string()
            );
            continue;
        }

        frame_ring.lock().unwrap().clear_buffer();
        bus.set_flushing(true);
        bus.set_flushing(false);

        if is_stopped(stop) {
            return;
        }

        match pipeline.set_state(gstreamer::State::Playing) {
            Ok(_) => {
                debug!("GStreamer: requested Playing after reconnect reset.");
                return;
            }
            Err(err) => {
                error!(
                    "GStreamer: failed to restart pipeline during reconnect: {}",
                    err.to_string()
                );
            }
        }
    }
}

fn run_bus_worker<const N: usize>(
    pipeline: Pipeline,
    bus: Bus,
    frame_ring: Arc<Mutex<FrameRing<N>>>,
    stop: Arc<(Mutex<bool>, Condvar)>,
    clock: RobotClock,
    reconnect_interval: Option<CuDuration>,
) {
    while !is_stopped(&stop) {
        let Some(msg) = bus.timed_pop(Some(BUS_POLL_TIMEOUT)) else {
            continue;
        };

        if is_stopped(&stop) {
            break;
        }

        match msg.view() {
            MessageView::Warning(warn) => {
                let source = message_source_name(&msg);
                let err = warn.error().to_string();
                if let Some(debug_info) = warn.debug().filter(|d| !d.is_empty()) {
                    warning!(
                        "GStreamer warning from {}: {} ({})",
                        &source,
                        &err,
                        debug_info.as_str()
                    );
                } else {
                    warning!("GStreamer warning from {}: {}", &source, &err);
                }
            }
            MessageView::Error(err_msg) => {
                let source = message_source_name(&msg);
                let message = err_msg.error().to_string();
                let debug_info = err_msg
                    .debug()
                    .map(|d| d.to_string())
                    .filter(|d| !d.is_empty());

                if let Some(debug_str) = debug_info.as_deref() {
                    error!(
                        "GStreamer error from {}: {} ({})",
                        &source, &message, debug_str
                    );
                } else {
                    error!("GStreamer error from {}: {}", &source, &message);
                }

                if let Some(interval) = reconnect_interval {
                    reconnect_pipeline(&pipeline, &bus, &frame_ring, &stop, &clock, interval);
                } else {
                    frame_ring
                        .lock()
                        .unwrap()
                        .latch_failure(StreamFailure::Error {
                            source,
                            message,
                            debug: debug_info,
                        });
                }
            }
            MessageView::Eos(_) => {
                if let Some(interval) = reconnect_interval {
                    warning!(
                        "GStreamer pipeline reached EOS; scheduling reconnect in {} ms.",
                        interval.as_millis()
                    );
                    reconnect_pipeline(&pipeline, &bus, &frame_ring, &stop, &clock, interval);
                } else {
                    warning!("GStreamer pipeline reached EOS.");
                    frame_ring.lock().unwrap().latch_failure(StreamFailure::Eos);
                }
            }
            _ => {}
        }
    }
}

#[derive(Reflect)]
#[reflect(from_reflect = false)]
pub struct CuGStreamer<const N: usize> {
    #[reflect(ignore)]
    pipeline: Pipeline,
    #[reflect(ignore)]
    bus: Bus,
    #[reflect(ignore)]
    frame_ring: Arc<Mutex<FrameRing<N>>>,
    #[reflect(ignore)]
    _appsink: AppSink,
    #[reflect(ignore)]
    reconnect_interval: Option<CuDuration>,
    #[reflect(ignore)]
    bus_worker: Option<BusWorker>,
    dropped_frames: u64,
}

impl<const N: usize> CuGStreamer<N> {
    /// Returns the number of frames dropped by the frame ring since the last `start()`.
    pub fn dropped_frames(&self) -> u64 {
        self.frame_ring.lock().unwrap().dropped_frames()
    }

    fn stop_bus_worker(&mut self) -> CuResult<()> {
        if let Some(mut worker) = self.bus_worker.take() {
            worker.stop()?;
        }
        Ok(())
    }
}

impl<const N: usize> Drop for CuGStreamer<N> {
    fn drop(&mut self) {
        if let Err(err) = self.stop_bus_worker() {
            error!(
                "GStreamer bus worker panicked during drop: {}",
                err.to_string()
            );
        }
        // Drop cannot return a teardown error. Record which pipeline failed
        // to reach Null before its fields are released.
        if let Err(err) = self.pipeline.set_state(gstreamer::State::Null) {
            error!(
                "GStreamer pipeline '{}' failed to tear down to Null during drop (still {}): {}",
                self.pipeline.path_string().to_string(),
                self.pipeline.current_state().to_string(),
                err.to_string()
            );
        }
    }
}

impl<const N: usize> Freezable for CuGStreamer<N> {}

impl<const N: usize> CuSrcTask for CuGStreamer<N> {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(CuGstBuffer);

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
    where
        Self: Sized,
    {
        if !gstreamer::INITIALIZED.load(std::sync::atomic::Ordering::SeqCst) {
            gstreamer::init()
                .map_err(|e| CuError::new_with_cause("Failed to initialize gstreamer.", e))?;
        } else {
            debug!("Gstreamer already initialized.");
        }

        let config = config.ok_or_else(|| CuError::from("No config provided."))?;
        let frame_mode = FrameMode::from_config(config)?;
        let reconnect_interval = reconnect_interval_from_config(config)?;

        let pipeline = if let Some(pipeline_str) = config.get::<String>("pipeline")? {
            // Pipeline properties can contain credentials.
            debug!("Creating GStreamer pipeline.");
            let pipeline = parse::launch(pipeline_str.as_str())
                .map_err(|e| CuError::new_with_cause("Failed to parse pipeline.", e))?;
            Ok(pipeline)
        } else {
            Err(CuError::from("No pipeline provided."))
        }?;
        let caps_str = if let Some(caps_str) = config.get::<String>("caps")? {
            debug!("Creating with caps: {}", &caps_str);
            Ok(caps_str)
        } else {
            Err(CuError::from(
                "No Caps (ie format for example \"video/x-raw, format=NV12, width=1920, height=1080\") provided for the appsink element.",
            ))
        }?;

        let pipeline = pipeline
            .dynamic_cast::<Pipeline>()
            .map_err(|_| CuError::from("Failed to cast pipeline to gstreamer::Pipeline."))?;
        let bus = pipeline
            .bus()
            .ok_or_else(|| CuError::from("Failed to obtain GStreamer pipeline bus."))?;

        let appsink = pipeline.by_name("copper").ok_or::<CuError>("Failed to get find the \"appsink\" element in the pipeline string, be sure you have an appsink name=copper to feed this task.".into())?;
        let appsink = appsink
            .dynamic_cast::<AppSink>()
            .map_err(|_| CuError::from("Failed to cast appsink to gstreamer::AppSink."))?;
        let caps = Caps::from_str(caps_str.as_str())
            .map_err(|e| CuError::new_with_cause("Failed to create caps for appsink.", e))?;

        appsink.set_caps(Some(&caps));

        let frame_ring = Arc::new(Mutex::new(FrameRing::new(frame_mode)));

        // Configure `appsink` to handle incoming buffers
        appsink.set_callbacks(
            AppSinkCallbacks::builder()
                .new_sample({
                    let frame_ring = frame_ring.clone();
                    move |appsink| {
                        let sample = appsink
                            .pull_sample()
                            .map_err(|_| gstreamer::FlowError::Eos)?;
                        let buffer: &BufferRef =
                            sample.buffer().ok_or(gstreamer::FlowError::Error)?;
                        frame_ring
                            .lock()
                            .unwrap()
                            .push(CuGstBuffer::Live(buffer.to_owned()));
                        Ok(FlowSuccess::Ok)
                    }
                })
                .build(),
        );

        let s = CuGStreamer {
            pipeline,
            bus,
            frame_ring,
            _appsink: appsink,
            reconnect_interval,
            bus_worker: None,
            dropped_frames: 0,
        };
        Ok(s)
    }

    fn start(&mut self, ctx: &CuContext) -> CuResult<()> {
        debug!(ctx, "Gstreamer: Starting pipeline.");
        if let Err(err) = self.stop_bus_worker() {
            // The worker is already gone. Leave the pipeline stopped so a
            // panicked bus thread cannot keep a source Playing with nobody
            // reading the bus.
            return Err(match self.pipeline.set_state(gstreamer::State::Null) {
                Ok(_) => err,
                Err(null_err) => err.add_cause(&format!(
                    "Failed to stop the gstreamer pipeline after the bus worker panicked: {null_err}"
                )),
            });
        }
        self.frame_ring.lock().unwrap().reset();
        self.dropped_frames = 0;
        self.bus.set_flushing(true);
        self.bus.set_flushing(false);
        self.pipeline
            .set_state(gstreamer::State::Playing)
            .map_err(|e| CuError::new_with_cause("Failed to start the gstreamer pipeline.", e))?;
        match BusWorker::spawn(
            self.pipeline.clone(),
            self.bus.clone(),
            self.frame_ring.clone(),
            ctx.clock.clone(),
            self.reconnect_interval,
        ) {
            Ok(worker) => {
                self.bus_worker = Some(worker);
            }
            Err(err) => {
                // Nobody is reading the bus. Roll the pipeline back to Null.
                // It stays owned here; a failed rollback is returned with the
                // spawn error and the pipeline that could not be stopped.
                return Err(match self.pipeline.set_state(gstreamer::State::Null) {
                    Ok(_) => err,
                    Err(null_err) => {
                        let pipeline = self.pipeline.path_string();
                        let state = self.pipeline.current_state();
                        let message = format!(
                            "{err}\nFailed to stop gstreamer pipeline '{pipeline}' (still {state}) after the bus worker failed to spawn."
                        );
                        CuError::new_with_cause(&message, null_err)
                    }
                });
            }
        }
        debug!(ctx, "Gstreamer: Starting pipeline OK.");
        Ok(())
    }

    fn process(&mut self, ctx: &CuContext, new_msg: &mut Self::Output<'_>) -> CuResult<()> {
        let (buffer, dropped, failure) = {
            let mut frame_ring = self.frame_ring.lock().unwrap();
            let buffer = frame_ring.pop();
            let dropped = frame_ring.dropped_frames();
            let failure = if buffer.is_none() {
                frame_ring.terminal_failure().cloned()
            } else {
                None
            };
            (buffer, dropped, failure)
        };
        let prev_dropped = self.dropped_frames;
        self.dropped_frames = dropped;

        if let Some(buffer) = buffer {
            // TODO: do precise timing metadata from gstreamer
            new_msg.tov = ctx.now().into();
            new_msg.set_payload(buffer);
        } else {
            new_msg.clear_payload();
            if failure.is_none() {
                debug!(ctx, "Gstreamer: Empty circular buffer, sending no payload.");
            }
        }

        if dropped > 0 {
            new_msg
                .metadata
                .set_status(format_args!("dropped: {dropped}"));
            if dropped > prev_dropped {
                debug!(
                    ctx,
                    "Gstreamer: dropped {} frames (+{} since last tick).",
                    dropped,
                    dropped - prev_dropped
                );
            }
        }

        if let Some(failure) = failure {
            return Err(failure.to_cu_error());
        }
        Ok(())
    }

    fn stop(&mut self, _ctx: &CuContext) -> CuResult<()> {
        let join_result = self.stop_bus_worker();
        let null_result = self
            .pipeline
            .set_state(gstreamer::State::Null)
            .map(|_| ())
            .map_err(|e| CuError::new_with_cause("Failed to stop the gstreamer pipeline.", e));
        if null_result.is_ok() {
            let mut frame_ring = self.frame_ring.lock().unwrap();
            frame_ring.clear_buffer();
            self.dropped_frames = frame_ring.dropped_frames();
        }
        match (join_result, null_result) {
            (Ok(()), null_result) => null_result,
            (Err(join_err), Ok(())) => Err(join_err),
            (Err(join_err), Err(null_err)) => Err(join_err.add_cause(&null_err.to_string())),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn frame(id: u8) -> CuGstBuffer {
        CuGstBuffer::Replay(vec![id].into())
    }

    fn frame_id(buffer: CuGstBuffer) -> u8 {
        buffer.map_readable().unwrap().as_slice()[0]
    }

    #[test]
    fn fifo_keeps_up_without_drops() {
        let mut ring = FrameRing::<4>::new(FrameMode::Fifo);
        ring.push(frame(1));
        ring.push(frame(2));
        ring.push(frame(3));

        assert_eq!(ring.dropped_frames(), 0);
        assert_eq!(frame_id(ring.pop().unwrap()), 1);
        assert_eq!(frame_id(ring.pop().unwrap()), 2);
        assert_eq!(frame_id(ring.pop().unwrap()), 3);
        assert!(ring.pop().is_none());
        assert_eq!(ring.dropped_frames(), 0);
    }

    #[test]
    fn fifo_counts_overwritten_frames() {
        let mut ring = FrameRing::<4>::new(FrameMode::Fifo);
        for id in 0..6u8 {
            ring.push(frame(id));
        }

        assert_eq!(ring.dropped_frames(), 2);
        assert_eq!(frame_id(ring.pop().unwrap()), 2);
        assert_eq!(frame_id(ring.pop().unwrap()), 3);
        assert_eq!(frame_id(ring.pop().unwrap()), 4);
        assert_eq!(frame_id(ring.pop().unwrap()), 5);
        assert!(ring.pop().is_none());
        assert_eq!(ring.dropped_frames(), 2);
    }

    #[test]
    fn newest_delivers_latest_and_counts_overwritten_and_stale_frames() {
        let mut ring = FrameRing::<4>::new(FrameMode::Newest);
        for id in 0..6u8 {
            ring.push(frame(id));
        }

        // 2 frames overwritten on push (0, 1); popping back delivers 5 and clears 3 stale (2, 3, 4).
        assert_eq!(ring.dropped_frames(), 2);
        assert_eq!(frame_id(ring.pop().unwrap()), 5);
        assert_eq!(ring.dropped_frames(), 5);
        assert!(ring.pop().is_none());
        assert_eq!(ring.dropped_frames(), 5);
    }

    #[test]
    fn newest_single_frame_has_no_drops() {
        let mut ring = FrameRing::<4>::new(FrameMode::Newest);
        ring.push(frame(42));

        assert_eq!(frame_id(ring.pop().unwrap()), 42);
        assert_eq!(ring.dropped_frames(), 0);
        assert!(ring.pop().is_none());
    }

    #[test]
    fn capacity_one_counts_every_overwrite_in_both_modes() {
        for mode in [FrameMode::Fifo, FrameMode::Newest] {
            let mut ring = FrameRing::<1>::new(mode);
            for id in 0..4u8 {
                ring.push(frame(id));
            }
            assert_eq!(ring.dropped_frames(), 3);
            assert_eq!(frame_id(ring.pop().unwrap()), 3);
            assert!(ring.pop().is_none());
            assert_eq!(ring.dropped_frames(), 3);
        }
    }

    #[test]
    fn empty_pop_does_not_modify_drop_count() {
        for mode in [FrameMode::Fifo, FrameMode::Newest] {
            let mut ring = FrameRing::<2>::new(mode);
            assert!(ring.pop().is_none());
            assert_eq!(ring.dropped_frames(), 0);

            ring.push(frame(1));
            ring.push(frame(2));
            ring.push(frame(3));
            let _ = ring.pop();
            let _ = ring.pop();
            let drops = ring.dropped_frames();
            assert!(ring.pop().is_none());
            assert_eq!(ring.dropped_frames(), drops);
        }
    }

    #[test]
    fn reset_and_clear_buffer_lifecycle_semantics() {
        let mut ring = FrameRing::<2>::new(FrameMode::Fifo);
        ring.push(frame(1));
        ring.push(frame(2));
        ring.push(frame(3));
        assert_eq!(ring.dropped_frames(), 1);

        // stop(): clear queued frames while preserving dropped_frames
        ring.clear_buffer();
        assert!(ring.pop().is_none());
        assert_eq!(ring.dropped_frames(), 1);

        // start(): clear queued frames and reset dropped_frames
        ring.push(frame(4));
        ring.reset();
        assert!(ring.pop().is_none());
        assert_eq!(ring.dropped_frames(), 0);
    }

    #[test]
    fn frame_mode_from_config_parsing() {
        let empty = ComponentConfig::new();
        assert_eq!(FrameMode::from_config(&empty).unwrap(), FrameMode::Fifo);

        let mut fifo_cfg = ComponentConfig::new();
        fifo_cfg.set("frame_mode", "fifo".to_string());
        assert_eq!(FrameMode::from_config(&fifo_cfg).unwrap(), FrameMode::Fifo);

        let mut newest_cfg = ComponentConfig::new();
        newest_cfg.set("frame_mode", "newest".to_string());
        assert_eq!(
            FrameMode::from_config(&newest_cfg).unwrap(),
            FrameMode::Newest
        );

        let mut invalid_cfg = ComponentConfig::new();
        invalid_cfg.set("frame_mode", "drop_all".to_string());
        let err = FrameMode::from_config(&invalid_cfg).unwrap_err();
        let msg = err.to_string();
        assert!(
            msg.contains("drop_all") && msg.contains("fifo") && msg.contains("newest"),
            "unexpected error message: {msg}"
        );
    }

    #[test]
    fn reconnect_interval_from_config_parsing() {
        let empty = ComponentConfig::new();
        assert_eq!(reconnect_interval_from_config(&empty).unwrap(), None);

        let mut valid_cfg = ComponentConfig::new();
        valid_cfg.set("reconnect_interval_ms", 250u64);
        assert_eq!(
            reconnect_interval_from_config(&valid_cfg).unwrap(),
            Some(CuDuration::from_millis(250))
        );

        let mut zero_cfg = ComponentConfig::new();
        zero_cfg.set("reconnect_interval_ms", 0u64);
        let err = reconnect_interval_from_config(&zero_cfg).unwrap_err();
        assert!(
            err.to_string().contains("reconnect_interval_ms"),
            "unexpected error message: {err}"
        );

        let mut negative_cfg = ComponentConfig::new();
        negative_cfg.set("reconnect_interval_ms", -5i64);
        assert!(reconnect_interval_from_config(&negative_cfg).is_err());

        let mut max_cfg = ComponentConfig::new();
        max_cfg.set("reconnect_interval_ms", MAX_RECONNECT_INTERVAL_MS);
        assert_eq!(
            reconnect_interval_from_config(&max_cfg).unwrap(),
            Some(CuDuration::from_millis(MAX_RECONNECT_INTERVAL_MS))
        );

        for ms in [MAX_RECONNECT_INTERVAL_MS.saturating_add(1), u64::MAX] {
            let mut huge_cfg = ComponentConfig::new();
            huge_cfg.set("reconnect_interval_ms", ms);
            let err = reconnect_interval_from_config(&huge_cfg).unwrap_err();
            let msg = err.to_string();
            assert!(
                msg.contains("reconnect_interval_ms") && msg.contains(&ms.to_string()),
                "unexpected error message: {msg}"
            );
        }
    }

    #[test]
    fn retry_delay_follows_robot_clock_and_stays_interruptible() {
        // The delay elapses on the robot clock, not on wall time.
        let (clock, mock) = RobotClock::mock();
        let stop = Arc::new((Mutex::new(false), Condvar::new()));
        let waiter_stop = Arc::clone(&stop);
        let waiter_clock = clock.clone();
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let waiter = thread::spawn(move || {
            let proceed =
                wait_retry_delay(&waiter_stop, &waiter_clock, CuDuration::from_millis(20));
            let _ = done_tx.send(proceed);
        });
        assert!(
            done_rx.recv_timeout(Duration::from_millis(200)).is_err(),
            "retry delay returned before the robot clock advanced"
        );
        mock.increment(CuDuration::from_millis(20));
        match done_rx.recv_timeout(Duration::from_secs(2)) {
            Ok(proceed) => assert!(proceed, "retry delay must complete once robot time elapses"),
            Err(err) => panic!("retry delay did not follow the robot clock ({err})"),
        }
        waiter.join().expect("retry wait thread panicked");

        // `stop` cancels even the longest configurable delay.
        let (clock, _mock) = RobotClock::mock();
        let stop = Arc::new((Mutex::new(false), Condvar::new()));
        let waiter_stop = Arc::clone(&stop);
        let (done_tx, done_rx) = std::sync::mpsc::channel();
        let waiter = thread::spawn(move || {
            let proceed = wait_retry_delay(
                &waiter_stop,
                &clock,
                CuDuration::from_millis(MAX_RECONNECT_INTERVAL_MS),
            );
            let _ = done_tx.send(proceed);
        });
        thread::sleep(Duration::from_millis(30));
        {
            let mut stopped = stop.0.lock().unwrap();
            *stopped = true;
            stop.1.notify_all();
        }
        match done_rx.recv_timeout(Duration::from_secs(2)) {
            Ok(proceed) => assert!(!proceed, "stop must cancel a pending retry wait"),
            Err(err) => panic!("retry wait did not return after stop ({err})"),
        }
        waiter.join().expect("retry wait thread panicked");
    }

    #[test]
    fn join_bus_worker_reports_panic_payload() {
        let handle = thread::Builder::new()
            .name("cu-gstreamer-bus-panic-test".into())
            .spawn(|| panic!("bus worker exploded"))
            .unwrap();
        let err = join_bus_worker(handle).unwrap_err();
        let msg = err.to_string();
        assert!(
            msg.contains("panicked") && msg.contains("bus worker exploded"),
            "panic payload should be reported, got: {msg}"
        );
    }

    fn test_pipeline_config(pipeline: &str, reconnect_interval_ms: Option<u64>) -> ComponentConfig {
        let mut config = ComponentConfig::new();
        config.set("pipeline", pipeline.to_string());
        config.set("caps", "ANY".to_string());
        if let Some(ms) = reconnect_interval_ms {
            config.set("reconnect_interval_ms", ms);
        }
        config
    }

    fn wait_for_frame<const N: usize>(
        src: &mut CuGStreamer<N>,
        ctx: &CuContext,
        deadline: Duration,
    ) -> CuGstBuffer {
        let start = Instant::now();
        let mut msg = CuMsg::<CuGstBuffer>::default();
        while start.elapsed() < deadline {
            src.process(ctx, &mut msg)
                .expect("process should succeed while waiting for a frame");
            if let Some(payload) = msg.payload().cloned() {
                return payload;
            }
            thread::sleep(Duration::from_millis(5));
        }
        panic!("timed out after {deadline:?} waiting for frame");
    }

    fn wait_for_error<const N: usize>(
        src: &mut CuGStreamer<N>,
        ctx: &CuContext,
        deadline: Duration,
    ) -> CuError {
        let start = Instant::now();
        let mut msg = CuMsg::<CuGstBuffer>::default();
        while start.elapsed() < deadline {
            match src.process(ctx, &mut msg) {
                Ok(()) => thread::sleep(Duration::from_millis(5)),
                Err(err) => {
                    assert!(
                        msg.payload().is_none(),
                        "error tick should not carry a payload"
                    );
                    return err;
                }
            }
        }
        panic!("timed out after {deadline:?} waiting for terminal error");
    }

    #[test]
    fn eos_is_reported_after_last_frame_is_consumed() {
        let config = test_pipeline_config(
            "fakesrc name=src num-buffers=1 sizetype=fixed sizemax=16 ! appsink name=copper",
            None,
        );
        let mut src = CuGStreamer::<4>::new(Some(&config), ()).unwrap();
        let ctx = CuContext::new_with_clock();
        src.start(&ctx).unwrap();

        let frame = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        assert_eq!(frame.map_readable().unwrap().as_slice().len(), 16);

        let err = wait_for_error(&mut src, &ctx, Duration::from_secs(2));
        assert!(
            err.to_string().contains("EOS"),
            "expected EOS diagnostic, got: {err}"
        );

        let mut msg = CuMsg::<CuGstBuffer>::default();
        assert!(
            src.process(&ctx, &mut msg).is_err(),
            "EOS failure should remain latched across subsequent ticks"
        );
        assert!(msg.payload().is_none());

        src.stop(&ctx).unwrap();
    }

    #[test]
    fn bus_warning_preserves_delivery_and_error_reports_source_and_cause() {
        let config = test_pipeline_config(
            "fakesrc name=cam_src is-live=true sizetype=fixed sizemax=16 datarate=160 ! appsink name=copper",
            None,
        );
        let mut src = CuGStreamer::<4>::new(Some(&config), ()).unwrap();
        let ctx = CuContext::new_with_clock();
        src.start(&ctx).unwrap();

        let _ = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));

        let cam_src = src
            .pipeline
            .by_name("cam_src")
            .expect("synthetic source element should exist");
        let warning_msg = gstreamer::message::Warning::builder(
            gstreamer::ResourceError::Read,
            "transient packet loss",
        )
        .src(&cam_src)
        .debug("jitter spike")
        .build();
        src.bus.post(warning_msg).unwrap();

        let _ = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));

        let error_msg = gstreamer::message::Error::builder(
            gstreamer::ResourceError::OpenRead,
            "RTSP connection refused",
        )
        .src(&cam_src)
        .debug("host unreachable")
        .build();
        src.bus.post(error_msg).unwrap();

        let err = wait_for_error(&mut src, &ctx, Duration::from_secs(2));
        let diagnostic = err.to_string();
        assert!(
            diagnostic.contains("cam_src")
                && diagnostic.contains("RTSP connection refused")
                && diagnostic.contains("host unreachable"),
            "expected source and cause in diagnostic, got: {diagnostic}"
        );

        src.stop(&ctx).unwrap();
    }

    #[test]
    fn reconnect_delivers_new_frame_after_eos_and_stop_cancels_retry() {
        let ctx = CuContext::new_with_clock();

        // First verify automatic reconnect delivers a second run after EOS.
        let fast_cfg = test_pipeline_config(
            "fakesrc name=src num-buffers=1 sizetype=fixed sizemax=16 ! appsink name=copper",
            Some(50),
        );
        let mut src = CuGStreamer::<4>::new(Some(&fast_cfg), ()).unwrap();
        src.start(&ctx).unwrap();

        let first = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        assert_eq!(first.map_readable().unwrap().as_slice().len(), 16);

        let second = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        assert_eq!(second.map_readable().unwrap().as_slice().len(), 16);
        src.stop(&ctx).unwrap();

        // Next verify stop() interrupts a pending retry wait, keeps the pipeline stopped,
        // and allows a subsequent explicit start() to deliver frames again.
        let slow_cfg = test_pipeline_config(
            "fakesrc name=src num-buffers=1 sizetype=fixed sizemax=16 ! appsink name=copper",
            Some(400),
        );
        let mut src = CuGStreamer::<4>::new(Some(&slow_cfg), ()).unwrap();
        src.start(&ctx).unwrap();

        let _ = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        thread::sleep(Duration::from_millis(30));

        let stop_started = Instant::now();
        src.stop(&ctx).unwrap();
        assert!(
            stop_started.elapsed() < Duration::from_millis(250),
            "stop() should interrupt retry wait instead of sleeping for the full interval"
        );
        assert_eq!(src.pipeline.current_state(), gstreamer::State::Null);

        thread::sleep(Duration::from_millis(500));
        assert_eq!(
            src.pipeline.current_state(),
            gstreamer::State::Null,
            "stopped pipeline must not be restarted by a cancelled retry"
        );
        assert!(src.frame_ring.lock().unwrap().pop().is_none());

        src.start(&ctx).unwrap();
        let restarted = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        assert_eq!(restarted.map_readable().unwrap().as_slice().len(), 16);
        src.stop(&ctx).unwrap();
    }
}
