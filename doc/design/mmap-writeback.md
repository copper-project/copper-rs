# mmap writeback pressure

Baseline [#1755](https://github.com/copper-project/copper-rs/pull/1755) makes ordinary section flushes asynchronous. Explicit `mmap-fsync` retains its synchronous fence.

## PR 1 · Count records and encoded bytes by type. Refactor ConsoleMon.

Opt in with `cu29/mmap-writeback-stats`. One set of totals per physical logger, keyed by every `UnifiedLogType`. Measure successful local payload appends since open. Include CLs, frozen state, structured lines, lifecycle, continuity, metadata and catalog. Synthetic EOF and empty headers add zero. [Log types](../../core/cu29_traits/src/lib.rs)

**Writer call sites** (proposed). Count below `LogStream::log` so inline writes, async structured-log drains, rollover retries and direct section appends share one accounting point. Each writer publishes cumulative counters with relaxed stores. Fold by type on the sampler, carrying closed sections' totals forward exactly once. [Byte logger](../../core/cu29_unifiedlog/src/byte_log.rs) · [Structured drain](../../core/cu29_runtime/src/curuntime/structured_log.rs)

```rust
// ByteSection::append_or_rebind, after successful encode and lease release
self.stats.accepted(self.header.entry_type, count as u64); // +1 record, +count bytes
Ok(SectionAppendOutcome::Appended(count))

// ByteLogger::write_static, after initialize_section succeeds
self.stats.accepted(kind, used); // ApplicationMetadata or ValueDecodeCatalog
// write_boot_metadata already calls section.append. Comparing metadata adds zero.
```

**Builder → monitor → existing Disk / Encoding panel** (proposed). Bind the logger handle once at construction. [Generated builder](../../core/cu29_derive/src/runtime_macro.rs) · [Monitor runtime](../../core/cu29_runtime/src/monitoring.rs) · [Panel](../../components/libs/cu_tuimon/src/ui.rs)

```rust
// UnifiedLogWrite::io_stats(&self) -> Option<LogIoMonitor> (default None)
// Generated build_with_resources → CuRuntimeBuilder → CuMonitoringRuntime
let stats = unified_logger.lock()?.io_stats(); // optional handle
let copper_runtime = builder.with_log_io(stats).build()?;

// MonitorModel::with_runtime, called by CuConsoleMon::new
self.log_io = runtime.log_io();

// draw_copperlist_stats, on the UI thread
if let Some(sample) = self.model.log_io.as_ref().and_then(|io| io.latest()) {
    for row in sample.by_type() {
        draw_type_row(row.kind, row.records_total, row.encoded_bytes_total, row.encoded_bytes_per_sec);
    }
}
```

| Existing ConsoleMon source | PR 1 change |
| --- | --- |
| `draw_copperlist_stats`: “Structured BW”, “Total disk BW” = latest size × CL rate | Read per-type and total encoded B/s from timed counter deltas. Show estimated drain separately. |
| `observe_copperlist_io → CopperListStats::update_io` | Use the existing callback for per-CL sizes, pooled RAM, drop counts and the legacy display when the handle is absent. The process-wide structured counter measures a different boundary from local mmap acceptance. |

[ConsoleMon callback](../../components/monitors/cu_consolemon/src/lib.rs) · [Model](../../components/libs/cu_tuimon/src/model.rs) · [Structured counter](../../core/cu29_log_runtime/src/lib.rs)

**Linux sampler.** One thread per logger, every 100 ms. Scan a bounded set of writable slabs plus retired slabs awaiting a clean scan. Deduplicate by inode. Open FDs and query outside allocator locks. Acknowledge retirement by generation. On overflow mark the sample partial until coverage recovers. Historical scans retained every FD. Medians for 1/2/3 slabs were 0.21/0.50/0.91 ms at 1 Hz. Validate 10 Hz on target. [Slab lifecycle](../../core/cu29_unifiedlog/src/memmap.rs) · [Bench sampler and timings](../../../copper-log-bench/results/sustained-d8/REPORT.md)

```text
cachestat(fd, {off: 0, len: 0}, …, 0) → dirty pages, writeback pages
B = page_size × Σ(dirty + writeback)       # redirtied pages can overlap
input = Δ(sum of encoded bytes) / Δt
estimated drain = input − ΔB / Δt          # 2 s display window, B/s
```

Unsupported syscall, incomplete scan, overwrite, discontinuity or negative estimate → drain unavailable. Per-type totals remain readable. UI publication uses a separate try-lock slot. A busy reader can skip a sample. Cumulative totals survive. [cachestat(2)](https://man7.org/linux/man-pages/man2/cachestat.2.html)

## PR 2 · Graph keep-up

In `draw_copperlist_stats`, plot `100 × input / estimated_drain` once per fresh sample. Use a fixed 0–150% axis, green through 100% and red above. Show dirty/writeback MiB, render zero input as idle and leave gaps for unavailable estimates.

## PR 3 · Shed before enqueue

Proposed opt-in: `logging: (writeback_budget_mib: 32)`, default off. Sampler raises the drop target when sustained growth projects backlog past budget within 100 ms. Lower it below a recovery watermark. Publish target, validity and monotonic sample tick in one atomic word before UI publication. [Async admission](../../core/cu29_runtime/src/curuntime.rs)

```rust
// CopperListsManager::try_submit, local-only output, before pending_producer.push(item)
let target = pressure.load().fresh_target(now).unwrap_or(0.0);
if policy.drop_ordinary_cl(&item, target, self.pending_count) {
    return Ok(self.recycle_policy_drop(item)); // separate from queue-full drops
}
```

Reserve room for the captured keyframe and matching CL. Spread ordinary drops with fractional credit. At 50% load shedding, add `w = 0.75 × x × (2 − x)` per CL (`x = 0..1` between keyframes). Drop at one credit and subtract one. Scale toward zero or one for other targets. At 50%, policy alone drops at most three consecutive CLs. Queue exhaustion can widen the gap. [Replay boundary](../../core/cu29_runtime/src/continuity.rs)

**Acceptance**

- PR 1: reconcile counts and payload bytes by type across rollover, retries, async drain and static metadata. Stall the sampler and UI independently. Output continues and totals reconcile after recovery.
- PR 2: growing/flat/draining backlog plots above/at/below 100%. Idle and missing samples remain distinguishable.
- PR 3: compare on/off at equal load and pool depth. Correlate writer throttle traces with queue occupancy and deadlines under two dirty limits. The CachyOS USB-SD runs leave the 13.88 ms loop interval unattributed. Measure the longest observation gap separately from time to replay recovery. [Run settings](../../../copper-log-bench/results/sd/environment.json) · [Wait-channel samples](../../../copper-log-bench/results/flush-syscalls/pr1755-wchan-counts.txt) · [Measured tails](../../../copper-log-bench/RESULTS.md)
