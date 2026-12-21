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
use std::fmt::Debug;
use std::ops::Deref;
use std::str::FromStr;
use std::sync::mpsc::{Receiver, SyncSender, TryRecvError, sync_channel};
use std::sync::{Arc, Mutex};
use std::thread::{Builder, JoinHandle};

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

#[derive(Debug, Clone, Copy)]
enum StreamFailure {
    Eos,
    Error,
}

impl StreamFailure {
    fn to_cu_error(self) -> CuError {
        CuError::from_static(match self {
            Self::Eos => "GStreamer pipeline reached end-of-stream (EOS).",
            Self::Error => "GStreamer pipeline error (see log for source and cause).",
        })
    }
}

/// A buffer pulled from the appsink, with the pipeline running time of its PTS.
struct Frame {
    buffer: CuGstBuffer,
    running_time: Option<ClockTime>,
}

/// Returns the robot time at which a frame was captured.
///
/// The frame's age is the pipeline running time now minus the running time of
/// its PTS. Frames without a running time (no PTS, or not in a `TIME` segment),
/// or read while the pipeline has no clock, fall back to `now`.
fn capture_time(
    now: CuTime,
    pipeline_running_time: Option<ClockTime>,
    frame_running_time: Option<ClockTime>,
) -> CuTime {
    match pipeline_running_time.zip(frame_running_time) {
        Some((pipeline, frame)) => {
            let age = pipeline.saturating_sub(frame);
            now.saturating_sub(CuTime::from_nanos(age.nseconds()))
        }
        None => now,
    }
}

struct FrameRing<const N: usize> {
    buffer: FixedCircularBuffer<Frame, N>,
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

    fn push(&mut self, frame: Frame) {
        if self.buffer.push_back(frame).is_some() {
            self.dropped_frames = self.dropped_frames.saturating_add(1);
        }
    }

    fn pop(&mut self) -> Option<Frame> {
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
            (None, _) | (Some(StreamFailure::Eos), StreamFailure::Error) => {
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

fn message_source_name(msg: &gstreamer::Message) -> String {
    msg.src()
        .map(|src| src.path_string().to_string())
        .unwrap_or_else(|| "unknown".to_string())
}

// Leave time for frame delivery even when elements continuously post bus messages.
const MAX_BUS_MESSAGES_PER_TICK: usize = 8;

struct ReconnectWorker {
    request: SyncSender<()>,
    // Reflect requires Sync. Only the task reads replies, through exclusive access.
    reply: Mutex<Receiver<bool>>,
    thread: JoinHandle<()>,
}

impl ReconnectWorker {
    fn spawn<const N: usize>(pipeline: Pipeline, ring: Arc<Mutex<FrameRing<N>>>) -> CuResult<Self> {
        let (request, requests) = sync_channel(1);
        let (results, reply) = sync_channel(1);
        let thread = Builder::new()
            .name("gst-reconnect".into())
            .spawn(move || {
                while requests.recv().is_ok() {
                    let result = pipeline.set_state(gstreamer::State::Null).and_then(|_| {
                        ring.lock().unwrap().clear_buffer();
                        pipeline.set_state(gstreamer::State::Playing)
                    });
                    if let Err(err) = result {
                        error!("GStreamer: reconnect failed: {}", err.to_string());
                    }
                    if results.send(result.is_ok()).is_err() {
                        break;
                    }
                }
            })
            .map_err(|e| {
                CuError::new_with_cause("Failed to start GStreamer reconnect worker.", e)
            })?;
        Ok(Self {
            request,
            reply: Mutex::new(reply),
            thread,
        })
    }

    fn stop(self) -> CuResult<()> {
        drop(self.request);
        self.thread
            .join()
            .map_err(|_| CuError::from("GStreamer reconnect worker panicked."))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ReconnectState {
    Idle,
    Waiting(CuTime),
    Restarting,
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
    reconnect: ReconnectState,
    #[reflect(ignore)]
    worker: Option<ReconnectWorker>,
    dropped_frames: u64,
    /// True once the empty ring has been logged, until the next frame arrives.
    #[reflect(ignore)]
    idle: bool,
}

impl<const N: usize> CuGStreamer<N> {
    /// Returns the number of frames dropped by the frame ring since the last `start()`.
    pub fn dropped_frames(&self) -> u64 {
        self.frame_ring.lock().unwrap().dropped_frames()
    }

    fn drain_bus(&mut self, ctx: &CuContext) {
        for _ in 0..MAX_BUS_MESSAGES_PER_TICK {
            let Some(msg) = self.bus.pop() else { break };
            match msg.view() {
                MessageView::Error(_) => self.on_stream_failure(ctx, StreamFailure::Error),
                MessageView::Eos(_) => {
                    self.on_stream_failure(ctx, StreamFailure::Eos);
                }
                _ => {}
            }
        }
    }

    /// Schedules a reconnect on the robot clock, or latches the failure when
    /// reconnect is disabled.
    fn on_stream_failure(&mut self, ctx: &CuContext, failure: StreamFailure) {
        match self.reconnect_interval {
            Some(interval) => {
                if self.reconnect == ReconnectState::Idle {
                    self.reconnect = ReconnectState::Waiting(ctx.now() + interval);
                }
            }
            None => {
                self.frame_ring.lock().unwrap().latch_failure(failure);
            }
        }
    }

    /// While the worker owns the pipeline, leave its bus and frames for the next tick.
    fn poll_reconnect(&mut self, ctx: &CuContext) -> CuResult<()> {
        let (Some(worker), Some(interval)) = (&mut self.worker, self.reconnect_interval) else {
            return Ok(());
        };
        match self.reconnect {
            ReconnectState::Waiting(due) if ctx.now() >= due => {
                worker
                    .request
                    .try_send(())
                    .map_err(|_| CuError::from_static("Failed to request GStreamer reconnect."))?;
                self.reconnect = ReconnectState::Restarting;
            }
            ReconnectState::Restarting => match worker.reply.get_mut().unwrap().try_recv() {
                Ok(true) => self.reconnect = ReconnectState::Idle,
                Ok(false) => self.reconnect = ReconnectState::Waiting(ctx.now() + interval),
                Err(TryRecvError::Empty) => {}
                Err(TryRecvError::Disconnected) => {
                    return Err(CuError::from_static("GStreamer reconnect worker stopped."));
                }
            },
            _ => {}
        }
        Ok(())
    }

    fn stop_worker(&mut self) -> CuResult<()> {
        self.reconnect = ReconnectState::Idle;
        self.worker.take().map_or(Ok(()), ReconnectWorker::stop)
    }
}

impl<const N: usize> Drop for CuGStreamer<N> {
    fn drop(&mut self) {
        if let Err(err) = self.stop_worker() {
            error!("GStreamer: {}", err.to_string());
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
        // A pipeline flushes its bus on READY->NULL and stops flushing on
        // NULL->READY when auto-flush-bus is set (the GStreamer default). stop()
        // and reconnect both go through Null, so this is what drops stale
        // EOS/Error messages from a previous run. Set it explicitly so the
        // reset does not depend on the default.
        pipeline.set_auto_flush_bus(true);
        let bus = pipeline
            .bus()
            .ok_or_else(|| CuError::from("Failed to obtain GStreamer pipeline bus."))?;

        // Build detailed diagnostics on the GStreamer posting thread.
        bus.set_sync_handler(|_, msg| {
            match msg.view() {
                MessageView::Warning(warn) => {
                    let source = message_source_name(msg);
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
                    let source = message_source_name(msg);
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
                }
                MessageView::Eos(_) => {
                    warning!("GStreamer pipeline reached EOS.");
                }
                _ => {}
            }
            gstreamer::BusSyncReply::Pass
        });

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
                        let running_time = buffer.pts().and_then(|pts| {
                            sample
                                .segment()?
                                .downcast_ref::<ClockTime>()?
                                .to_running_time(pts)
                        });
                        frame_ring.lock().unwrap().push(Frame {
                            buffer: CuGstBuffer::Live(buffer.to_owned()),
                            running_time,
                        });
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
            reconnect: ReconnectState::Idle,
            worker: None,
            dropped_frames: 0,
            idle: false,
        };
        Ok(s)
    }

    fn start(&mut self, ctx: &CuContext) -> CuResult<()> {
        debug!(ctx, "Gstreamer: Starting pipeline.");
        self.stop_worker()?;
        self.frame_ring.lock().unwrap().reset();
        self.dropped_frames = 0;
        self.idle = false;
        if self.reconnect_interval.is_some() {
            self.worker = Some(ReconnectWorker::spawn(
                self.pipeline.clone(),
                self.frame_ring.clone(),
            )?);
        }
        if let Err(err) = self.pipeline.set_state(gstreamer::State::Playing) {
            if let Some(interval) = self.reconnect_interval {
                warning!(
                    ctx,
                    "GStreamer: initial start failed, scheduling reconnect: {}",
                    err.to_string()
                );
                self.reconnect = ReconnectState::Waiting(ctx.now() + interval);
                return Ok(());
            }
            return Err(CuError::new_with_cause(
                "Failed to start the gstreamer pipeline.",
                err,
            ));
        }
        debug!(ctx, "Gstreamer: Starting pipeline OK.");
        Ok(())
    }

    fn process(&mut self, ctx: &CuContext, new_msg: &mut Self::Output<'_>) -> CuResult<()> {
        self.poll_reconnect(ctx)?;
        if self.reconnect == ReconnectState::Restarting {
            new_msg.clear_payload();
            return Ok(());
        }
        self.drain_bus(ctx);

        let (frame, dropped, failure) = {
            let mut frame_ring = self.frame_ring.lock().unwrap();
            let frame = frame_ring.pop();
            let dropped = frame_ring.dropped_frames();
            let failure = if frame.is_none() {
                frame_ring.terminal_failure().copied()
            } else {
                None
            };
            (frame, dropped, failure)
        };
        let prev_dropped = self.dropped_frames;
        self.dropped_frames = dropped;

        if let Some(frame) = frame {
            new_msg.tov = capture_time(
                ctx.now(),
                self.pipeline.current_running_time(),
                frame.running_time,
            )
            .into();
            new_msg.set_payload(frame.buffer);
            self.idle = false;
        } else {
            new_msg.clear_payload();
            // Log the transition only: an unthrottled loop polls far faster than frames arrive.
            if !self.idle && failure.is_none() {
                debug!(ctx, "Gstreamer: Empty circular buffer, sending no payload.");
                self.idle = true;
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
        let worker_result = self.stop_worker();
        self.pipeline
            .set_state(gstreamer::State::Null)
            .map_err(|e| CuError::new_with_cause("Failed to stop the gstreamer pipeline.", e))?;
        let mut frame_ring = self.frame_ring.lock().unwrap();
        frame_ring.clear_buffer();
        self.dropped_frames = frame_ring.dropped_frames();
        worker_result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;
    use std::time::{Duration, Instant};

    fn frame(id: u8) -> Frame {
        Frame {
            buffer: CuGstBuffer::Replay(vec![id].into()),
            running_time: None,
        }
    }

    fn frame_id(frame: Frame) -> u8 {
        buffer_id(frame.buffer)
    }

    fn buffer_id(buffer: CuGstBuffer) -> u8 {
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
        let repeated = src.process(&ctx, &mut msg).unwrap_err();
        assert_eq!(
            err.message().as_ptr(),
            repeated.message().as_ptr(),
            "latched EOS should reuse static diagnostic storage"
        );
        assert!(msg.payload().is_none());

        src.stop(&ctx).unwrap();
    }

    #[test]
    fn bus_warning_preserves_delivery_and_error_latches_failure() {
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
        assert_eq!(
            err.message(),
            "GStreamer pipeline error (see log for source and cause)."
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

        // Next verify stop() cancels a pending reconnect, keeps the pipeline stopped,
        // and allows a subsequent explicit start() to deliver frames again.
        let slow_cfg = test_pipeline_config(
            "fakesrc name=src num-buffers=1 sizetype=fixed sizemax=16 ! appsink name=copper",
            Some(400),
        );
        let mut src = CuGStreamer::<4>::new(Some(&slow_cfg), ()).unwrap();
        src.start(&ctx).unwrap();

        let _ = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        wait_for_scheduled_reconnect(&mut src, &ctx, Duration::from_secs(2));

        src.stop(&ctx).unwrap();
        assert!(
            src.reconnect == ReconnectState::Idle,
            "stop() must cancel the pending reconnect"
        );
        assert_eq!(src.pipeline.current_state(), gstreamer::State::Null);
        assert!(src.frame_ring.lock().unwrap().pop().is_none());

        src.start(&ctx).unwrap();
        let restarted = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        assert_eq!(restarted.map_readable().unwrap().as_slice().len(), 16);
        src.stop(&ctx).unwrap();
    }

    #[test]
    fn null_transition_flushes_stale_bus_messages() {
        let config = test_pipeline_config(
            "fakesrc name=src is-live=true sizetype=fixed sizemax=16 datarate=160 ! appsink name=copper",
            None,
        );
        let mut src = CuGStreamer::<4>::new(Some(&config), ()).unwrap();
        assert!(src.pipeline.is_auto_flush_bus());
        let ctx = CuContext::new_with_clock();
        src.start(&ctx).unwrap();
        let _ = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));

        // Queue an EOS that process() has not drained, then go through Null.
        src.bus.post(gstreamer::message::Eos::new()).unwrap();
        src.stop(&ctx).unwrap();
        assert!(
            src.bus.pop().is_none(),
            "the Null transition must drop messages still queued on the bus"
        );

        // Leaving Null stops flushing: the stale EOS is not reported and new
        // messages are delivered again.
        src.start(&ctx).unwrap();
        let _ = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        src.bus
            .post(gstreamer::message::Application::new(
                gstreamer::Structure::new_empty("cu-probe"),
            ))
            .unwrap();
        assert!(
            std::iter::from_fn(|| src.bus.pop())
                .any(|m| matches!(m.view(), MessageView::Application(_))),
            "bus must deliver messages again after leaving Null"
        );
        src.stop(&ctx).unwrap();
    }

    fn wait_for_scheduled_reconnect<const N: usize>(
        src: &mut CuGStreamer<N>,
        ctx: &CuContext,
        deadline: Duration,
    ) -> CuTime {
        let start = Instant::now();
        let mut msg = CuMsg::<CuGstBuffer>::default();
        while start.elapsed() < deadline {
            if let ReconnectState::Waiting(due) = src.reconnect {
                return due;
            }
            src.process(ctx, &mut msg)
                .expect("process should succeed while reconnect is enabled");
            thread::sleep(Duration::from_millis(5));
        }
        panic!("timed out after {deadline:?} waiting for a scheduled reconnect");
    }

    #[test]
    fn bus_backlog_leaves_time_for_frame_delivery() {
        let config = test_pipeline_config("fakesrc ! appsink name=copper", None);
        let mut src = CuGStreamer::<4>::new(Some(&config), ()).unwrap();
        for _ in 0..=MAX_BUS_MESSAGES_PER_TICK {
            src.bus
                .post(gstreamer::message::Application::new(
                    gstreamer::Structure::new_empty("cu-backlog"),
                ))
                .unwrap();
        }
        src.frame_ring.lock().unwrap().push(frame(42));
        let mut msg = CuMsg::default();
        src.process(&CuContext::new_with_clock(), &mut msg).unwrap();
        assert_eq!(buffer_id(msg.payload().unwrap().clone()), 42);
        assert_eq!(src.bus.iter().count(), 1);
    }

    #[test]
    fn missing_source_at_start_recovers_when_it_appears() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("input");
        let pipeline = format!(
            r#"filesrc location="{}" ! appsink name=copper"#,
            path.display()
        );
        let (ctx, clock) = CuContext::new_mock_clock();
        let config = test_pipeline_config(&pipeline, None);
        let mut disabled = CuGStreamer::<4>::new(Some(&config), ()).unwrap();
        assert!(disabled.start(&ctx).is_err());

        let interval = CuDuration::from_millis(25);
        let config = test_pipeline_config(&pipeline, Some(25));
        let mut src = CuGStreamer::<4>::new(Some(&config), ()).unwrap();
        src.start(&ctx).unwrap();
        assert_eq!(src.reconnect, ReconnectState::Waiting(ctx.now() + interval));

        // A second failed open must also schedule a retry on the robot clock.
        clock.increment(interval);
        let mut msg = CuMsg::default();
        src.process(&ctx, &mut msg).unwrap();
        assert_eq!(src.reconnect, ReconnectState::Restarting);
        assert_eq!(
            wait_for_scheduled_reconnect(&mut src, &ctx, Duration::from_secs(2)),
            ctx.now() + interval
        );

        std::fs::write(path, b"camera frame").unwrap();
        clock.increment(interval);
        let frame = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        assert_eq!(frame.map_readable().unwrap().as_slice(), b"camera frame");
        src.stop(&ctx).unwrap();
    }

    #[test]
    fn ticks_continue_while_pipeline_teardown_is_blocked() {
        let (ctx, clock) = CuContext::new_mock_clock();
        let config = test_pipeline_config("fakesrc num-buffers=1 ! appsink name=copper", Some(25));
        let mut src = CuGStreamer::<4>::new(Some(&config), ()).unwrap();
        src.start(&ctx).unwrap();
        wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        wait_for_scheduled_reconnect(&mut src, &ctx, Duration::from_secs(2));

        // Hold the first downward state transition until the task completes another tick.
        let (entered, teardown) = sync_channel(1);
        let (release, resume) = sync_channel(1);
        let resume = Mutex::new(Some(resume));
        src.bus.set_sync_handler(move |_, msg| {
            if let MessageView::StateChanged(state) = msg.view()
                && state.old() == gstreamer::State::Playing
                && state.current() == gstreamer::State::Paused
                && let Some(resume) = resume.lock().unwrap().take()
            {
                let _ = entered.send(());
                let _ = resume.recv_timeout(Duration::from_secs(2));
            }
            gstreamer::BusSyncReply::Pass
        });

        clock.increment(CuDuration::from_millis(25));
        let mut msg = CuMsg::default();
        src.process(&ctx, &mut msg).unwrap();
        teardown.recv_timeout(Duration::from_secs(2)).unwrap();
        msg.set_payload(frame(42).buffer);
        src.process(&ctx, &mut msg).unwrap();
        assert!(msg.payload().is_none());
        release
            .send(())
            .expect("tick must finish while teardown is blocked");
        wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        src.stop(&ctx).unwrap();
    }

    #[test]
    fn reconnect_waits_on_robot_clock() {
        let (ctx, mock) = CuContext::new_mock_clock();
        let config = test_pipeline_config(
            "fakesrc name=src num-buffers=1 sizetype=fixed sizemax=16 ! appsink name=copper",
            Some(50),
        );
        let mut src = CuGStreamer::<4>::new(Some(&config), ()).unwrap();
        src.start(&ctx).unwrap();

        let _ = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        let due = wait_for_scheduled_reconnect(&mut src, &ctx, Duration::from_secs(2));

        // Wall time passes but robot time does not: the reconnect must wait.
        thread::sleep(Duration::from_millis(150));
        let mut msg = CuMsg::<CuGstBuffer>::default();
        src.process(&ctx, &mut msg).unwrap();
        assert!(msg.payload().is_none());
        assert_eq!(src.reconnect, ReconnectState::Waiting(due));

        mock.increment(CuDuration::from_millis(50));
        let frame = wait_for_frame(&mut src, &ctx, Duration::from_secs(2));
        assert_eq!(frame.map_readable().unwrap().as_slice().len(), 16);

        src.stop(&ctx).unwrap();
    }

    #[test]
    fn capture_time_subtracts_frame_age_from_robot_now() {
        let now = CuTime::from_secs(10);
        let ms = ClockTime::from_mseconds;

        assert_eq!(
            capture_time(now, Some(ms(500)), Some(ms(470))),
            now - CuDuration::from_millis(30)
        );
        // Untimestamped frames and pipelines without a clock fall back to now.
        assert_eq!(capture_time(now, Some(ms(500)), None), now);
        assert_eq!(capture_time(now, None, Some(ms(470))), now);
        // A frame stamped ahead of the pipeline clock is not placed in the future.
        assert_eq!(capture_time(now, Some(ms(500)), Some(ms(600))), now);
        // An age larger than the robot time saturates at zero.
        assert_eq!(
            capture_time(CuTime::from_millis(5), Some(ms(500)), Some(ms(0))),
            CuTime::MIN
        );
    }

    #[test]
    fn queued_frames_keep_their_capture_time() {
        // 16-byte buffers at 800 B/s: one frame every 20 ms.
        let config = test_pipeline_config(
            "fakesrc is-live=true do-timestamp=true format=time sizetype=fixed sizemax=16 datarate=800 ! appsink name=copper",
            None,
        );
        let mut src = CuGStreamer::<8>::new(Some(&config), ()).unwrap();
        let (ctx, clock) = CuContext::new_mock_clock();
        clock.set_value(CuTime::from_secs(10).as_nanos());
        src.start(&ctx).unwrap();

        // The robot clock is frozen, so only the GStreamer timestamps can
        // separate frames that were queued before process() ran.
        thread::sleep(Duration::from_millis(200));
        let mut tovs = Vec::new();
        let mut msg = CuMsg::<CuGstBuffer>::default();
        loop {
            src.process(&ctx, &mut msg).unwrap();
            if msg.payload().is_none() {
                break;
            }
            match msg.tov {
                Tov::Time(tov) => tovs.push(tov),
                other => panic!("expected a single capture time, got {other:?}"),
            }
        }
        src.stop(&ctx).unwrap();

        assert!(tovs.len() >= 2, "expected queued frames, got {tovs:?}");
        assert!(tovs[0] < ctx.now(), "oldest frame must predate now");
        assert!(
            tovs.windows(2).all(|pair| pair[0] < pair[1]),
            "capture times must increase in FIFO order: {tovs:?}"
        );
    }
}
