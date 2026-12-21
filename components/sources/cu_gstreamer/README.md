# GStreamer Appsink Source for Copper

## Compatibility

It should be broad, any buffer you can send to a gstreamer Sink should be able to be handled on the Copper Side.

## Usage

Add the driver like any other source in Copper:

```RON
    tasks: [
        (
            id: "src",
            type: "cu_gstreamer::CuDefaultGStreamer", // the default is a pool of 8 images, you can define your own type to change this pool size.
            config: {   // a gstreamer pipeline example that takes a mjpeg webcam and converts it to NV12. IMPORTANT: the appsink has to be named "copper"
                "pipeline": "v4l2src device=/dev/video0 ! image/jpeg, width=1920, height=1080 ! jpegdec ! videoconvert ! video/x-raw, format=NV12 ! appsink name=copper",
                "caps": "video/x-raw, format=NV12, width=1920, height=1080",  // this is what the Copper source will accept, here we just match the pipeline we define.
                "frame_mode": "fifo",  // optional: "fifo" (default) or "newest"
                "reconnect_interval_ms": 1000,  // optional: retry delay in ms, from 1 to 18446744073709 (omit to report errors/EOS)
            },
        ),
     ],
```

### Frame mode and dropped-frame tracking

The optional `"frame_mode"` parameter controls how buffered frames are drained on each `process()` tick:

- `"fifo"` (default): delivers buffered frames in oldest-first order. When the ring buffer is full, incoming frames overwrite the oldest queued frame and increment the dropped-frame counter.
- `"newest"`: delivers the most recent buffered frame and clears any older queued frames, counting both ring overwrites and discarded stale frames as dropped.

Dropped frames can be inspected via `CuGStreamer::dropped_frames()` (and through `Reflect`). The counter resets on `start()` and is preserved across `stop()`. While the drop count is non-zero, `process()` also reports `dropped: <count>` in the output message metadata status.

### Frame timestamps

Each message's `tov` is the time the frame was captured, on the robot clock. The source takes the running time of the buffer's PTS, subtracts it from the pipeline's current running time to get the frame's age, and subtracts that age from the robot clock's `now`. Frames queued in the ring keep the time they were captured, not the time `process()` picked them up. Buffers without a PTS, buffers outside a `TIME` segment, and frames read while the pipeline has no clock are stamped with the robot clock's `now`.

### Stream error reporting and reconnect

Each frame-delivery tick handles up to eight GStreamer bus messages before checking for a frame.

- **Warnings** are logged without interrupting frame delivery.
- **Errors and EOS (default, reconnect disabled)**: queued frames already in the ring are delivered first; once the ring drains, `process()` returns a latched error identifying EOS or pipeline failure. The Copper log records the GStreamer error source and cause on the posting thread.
- **Opt-in reconnect (`"reconnect_interval_ms"`)**: set to a positive integer in milliseconds, at most 18446744073709 (~584 years, `u64::MAX` nanoseconds), to automatically retry after startup failures, bus errors, or EOS. Larger values are rejected. The robot clock sets the retry deadline. When it expires, a worker resets the pipeline through `Null`, clears stale frames and requests `Playing`. Ticks return an empty payload during the restart. A failed attempt schedules another retry. Calling `stop()` cancels a scheduled retry and waits for any restart in progress before teardown.

When you connect this driver to the rest of the system you need to use the `cu_gstreamer::CuGstBuffer` message type.

```RON
    cnx: [
        (src: "src",  dst: "dst",   msg: "cu_gstreamer::CuGstBuffer"),
    ],
```

You can see a small test application in the `tests/` folder on github.

### RTSP credentials from the environment

The [RTSP example](examples/rtsp.rs) builds the camera URL from `CAMERA_URL`
(e.g. `rtsp://camera.local/live`), `CAMERA_USER`, and `CAMERA_PASSWORD`.
It sets `.save_effective_config(false)` to omit the configuration snapshot from
log metadata. Replay that depends on runtime overrides needs a separately supplied config.

With those variables exported, run from this component's directory:

```sh
cargo run --features gst --example rtsp
```
