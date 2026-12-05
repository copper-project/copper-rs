# mmap writeback pressure

Linux async section flush comes from [#1755](https://github.com/copper-project/copper-rs/pull/1755). Explicit `mmap-fsync` retains its persistence fence.

## PR 1 · Accepted records and bytes

One `LogIoMonitor` per physical mmap logger with `cu29/mmap-writeback-stats`. Each successful local record increments two relaxed atomic counters indexed by `UnifiedLogType`. Counts survive section rotation and missed UI samples. Section headers and synthetic EOF contribute zero.

```rust
// ByteSection::append_or_rebind, after successful encode and lease release
self.region.accepted(self.header.entry_type, count as u64);

// ByteLogger::write_static, after section initialization
region.accepted(kind, used);
```

`MmapStorage::region → Sampler::track` links newly active slabs using a link embedded in each mapping. Both five-second sample windows use fixed storage. Bandwidth history uses the application’s robot clock and retains samples at least 100 ms apart. When lag control is enabled the sampler polls at one quarter of the target interval, clamped to 10–500 ms. A 200 ms budget schedules a checkpoint every 50 ms and a 2 s budget every 500 ms. At each sample, `cu-log-io` opens and verifies the backing inode, then calls Linux `cachestat`. Each pass visits a detached snapshot of registered slabs with one telemetry FD open at a time. A live section or outstanding dirty pages keep the slab registered. A concurrent reacquisition invalidates clean retirement. Historical mappings can remain resident in the logger's map table.

```text
B = page_size × Σ(dirty_pages + writeback_pages)
input = Δaccepted_payload_bytes / Δtime
```

Page counts can overlap under redirty. Unsupported, partial and overwrite scans leave page-cache metrics unavailable. The sampler publishes to a try-lock UI slot independently of admission. [Append and metadata](../../core/cu29_unifiedlog/src/byte_log.rs) · [Sampler](../../core/cu29_unifiedlog/src/memmap/sampler.rs)

## PR 2 · ConsoleMon BW

`build_with_resources → with_local_log_io → CuMonitoringRuntime.log_io → MonitorModel::with_runtime → draw_copperlist_stats`. The Disk / Encoding table uses per-type counts, bytes and B/s. The existing CL callback supplies per-iteration sizes, memory and drop totals.

`WritebackGraph::update` stores the last 256 columns inline and draws them directly into the terminal buffer. The graph shows five-second accepted input in MiB/s. The sampler reads the backing disk’s Linux block statistics. Device writes are completed sectors × 512 per elapsed second, including other writers. Applications can set `logging.sustained_write_mib_s` to a measured sequential bandwidth for the log volume. The table shows this reference beside accepted input and live device writes. The logger input graph scales to the visible peak and includes the configured rate as a dashed reference line. Above it, a 0–100% graph shows whole-device activity from all processes. Both graphs follow the same samples. Device activity uses the change in Linux block stat field 10 divided by elapsed monotonic wall time. Opening the logger performs no calibration writes. ConsoleMon enables the sampler in its default features. [Graph](../../components/libs/cu_tuimon/src/writeback_graph.rs) · [BW tab](../../components/libs/cu_tuimon/src/ui.rs)

## PR 3 · Local async admission

The lag target is the time from stopping production until all retained local output is on disk. A backend with no completion estimate reports it as unavailable. Enable both `async-cl-io` and `mmap-writeback-stats` and set `logging: (shedding_lag_target_ms: 200)` to request a 200 ms target on a growing Linux log. Omitted or zero disables the controller. Distributed CopperLists and downstream log streaming bypass local shedding.

The sampler captures the accepted byte position across all streams before syncing the registered slab files. A successful pass advances the confirmed position. The observed dirty and writeback bytes divided by checkpoint duration yield a rate sample. Admission uses the median of the last five samples so a single long sync cannot halve the estimated rate for the next batch. A configured sustained write rate seeds the initial estimate. Otherwise the first measured checkpoint supplies the rate. The output worker reports the last record size and service time. Admission estimates the time for both outstanding disk bytes and queued records, allowing the two stages to overlap. The estimate can differ from the final sync when record sizes, filesystem latency or device throughput change suddenly. Structured records enter the estimate when appended to a slab. Their two 64 KiB staging batches and final close metadata can add drain time.

Admission reduces the fraction of ordinary CopperLists accepted as the next record exceeds the remaining time budget. A record larger than the budget can still make progress. The output worker retains its queue limit and keyframe reservation. The sampler performs the durability waits on its own thread. The stress test measures the actual interval from its final iteration to completed shutdown and file sync.

For a 50% target, accumulate `0.75 × x × (2 − x)` credit per ordinary CL, with phase `x` increasing from zero after the keyframe to one before the next. Drop at one credit. At 50% the fraction alone produces at most three consecutive drops. Capacity or keyframe reservation can extend an observation gap. [Admission](../../core/cu29_runtime/src/curuntime/writeback.rs) · [Submit and recycle](../../core/cu29_runtime/src/curuntime.rs)
