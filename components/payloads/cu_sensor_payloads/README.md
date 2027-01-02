# cu-sensor-payloads

Standardized sensor payload definitions for Copper.

The crate contains common payload types used by Copper sources, tasks, and
sinks, including image and point-cloud related data structures.

## Features

- `std` (default)
- `textlogs`
- `image`
- `kornia`
- `rerun`
- `reflect`: reflection support for payload fields.

Native encoding descriptions are always available, including captured image and
depth buffers. Enable `cu29/self-describing-logs` in the catalog application to
package these descriptions for offline decoding.

With `rerun`, IMU and magnetometer payloads expose sensor-frame direction arrows
in Copper's debugger and implement Rerun's `AsComponents`. Arrows have unit
length; labels carry the measured magnitude in m/s², rad/s, or µT. Separate
origins distinguish quantities and do not represent sensor mounting positions.
Zero vectors remain zero, nonfinite vectors are omitted, and temperature remains
available through field inspection.

Record an example with `cargo run -p cu-sensor-payloads --features rerun --example rerun_imu -- imu.rrd`,
then open `imu.rrd` in Rerun.

## Rerun depth images

Enable `rerun` to inspect `CuDepthMap` in Copper's 2D debug view or log it directly
with Rerun. All `CuDepthEncoding` implementations are decoded into metric depth
only when visualization is requested. Row padding is removed; invalid, nonfinite,
and nonpositive samples become zero (missing depth). Malformed layouts and short
buffers clear the previous depth image. Recorded payloads retain their native encoding.

Generate a sample recording with `cargo run -p cu-sensor-payloads --features rerun
--example rerun_depth -- depth.rrd`, then open `depth.rrd` in Rerun.

## Rerun point clouds

Enable `rerun` to view `PointCloud`, `PointCloudSoa<N>`, and
`PointCloudSoaHandle<N>` as 3D points in Copper's debugger or log them directly
with `RecordingStream::log`. Only the populated portion of each cloud is shown.
Handle-backed clouds are read when the representation is requested.

With `rerun` enabled, reflection of `CuHandlePayload<T, M>` requires
`T: Reflect + Typed` so the handle can forward its inner representation.
Other handle operations and builds without `rerun` retain their existing bounds.

Generate a recording with `cargo run -p cu-sensor-payloads --features rerun
--example rerun_pointcloud -- pointcloud.rrd`, then open it with
`rerun pointcloud.rrd`.

## Rerun images

Enable `rerun` to inspect `CuImage` in Copper's 2D debug view or log it directly
with Rerun. RGB/BGR, RGBA/BGRA, grayscale, NV12/NV21, I420/YV12, and YUYV/YUY2/UYVY are supported.
Subsampled 4:2:0 images require even width and height; packed 4:2:2 images
require even width.
Row padding is removed during visualization; the original buffer is unchanged.
Unsupported formats, malformed layouts, and short buffers clear the previous image.

Generate a sample recording with `cargo run -p cu-sensor-payloads --features rerun
--example rerun_image -- image.rrd`, then open `image.rrd` in Rerun.

### Filling and sharing images

Acquire a mutable binding, fill the buffer, then move the handle into the image.

```rust
let mut handle = pool.acquire().ok_or("Image pool exhausted")?;
handle.with_inner_mut(|pixels| pixels.copy_from_slice(frame));
output.set_payload(CuImage::new(format, handle));
```

Readers can borrow `&image.buffer_handle[..]` or use `with_inner`. Cloning an
image shares the same buffer. Replace older `.lock()` reads with a borrow.
Use `get_mut()` for conditional reuse. It returns `None` while any other
owner holds the buffer, including a pending log write. Calling
`with_inner_mut` on a shared handle panics. The final owner returns the
slot to the pool without clearing its contents.

For iterative tasks that intentionally modify the same storage across
clones, use `CuHostMemoryPool::acquire_mutable()` and `CuHandleMut<T>`.
See the Mandelbrot example. A unique mutable handle can transfer its slot
to a new `CuHandle` with `try_into_handle()`, allocating only the new header.
