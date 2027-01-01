# Linux io_uring log writer

**Experimental, opt-in, grow-only.** The Linux writer grows one
`_0.copper` file. The default mmap writer still rotates slabs. The NVMe
measurements below describe the earlier multi-file prototype. Repeat the
three-way comparison before drawing conclusions about single-file performance.

## File growth

`uring::create(path, growth_bytes)` starts a single sparse file. Both
descriptors point at the same inode. The initial length and rounding
increment are in bytes. Extending the file leaves all section offsets
valid. A record can cross any number of growth increments.

The writer reports the exclusive end offset of each new section. This
includes headers, padding and small records. A worker samples that offset
every 20 ms and estimates demand over the last 50 samples. During startup
it uses at least 100 ms as the divisor to limit the effect of the first
few sections. The worker targets four seconds of measured section growth,
with a minimum of one increment. It restores the full lead when the remaining
length drops below half the target. At 12 GiB/s it refills below 24 GiB
and aims for 48 GiB of sparse headroom, plus rounding.

The same calculation applies across camera counts and storage layouts.
At creation the writer reads the process file-size limit (`RLIMIT_FSIZE`).
It bounds the absolute file length by that limit and the signed file offset
range, rounded down to a page. The mmap reader needs enough virtual address
space to map the entire file, including speculative length.

Only extensions share a resize lock. The writer checks length before
publishing each section and extends synchronously if demand gets ahead
of the worker. Each extension rechecks length under the lock so a stale
target cannot shrink the file. A speculative extension error increments
a counter. Failure to cover a required section stops publication.

Sparse extension with `set_len` leaves allocation of disk blocks to writes.
Free space can run out inside an existing section. Buffered write failures
and failed direct completions fault the queue. Inspect `monitor.stats()?.growth`
to measure background extensions, synchronous catch-up and background errors.

On drop, the writer joins the worker and publishes compact bounds before
trimming spare length. An existing mmap reader holds a shared lock and
prevents trimming. The base path points to `_0.copper` and the standard
reader opens the v3 file.

## Ownership and storage design

Keep the [v3 layout](log-storage.md), allocator, section leases and reader.
The [existing Linux mmap adapter](../../core/cu29_unifiedlog/src/memmap.rs)
already uses positional writes for contiguous slab spans of at least 64 KiB.
The missing information at the storage boundary was how long an encoder's
source could safely remain in use after a write returned.

1. **Capture and freeze.** Finish producer DMA before calling
   [`CuHandle<Vec<u8>>::try_freeze_bytes`](../../core/cu29_runtime/src/pool.rs).
   A cloned mutable handle keeps a pool slot alive but permits mutation.
   Freezing consumes exclusive ownership before fan-out, or returns the handle
   on failure. Clones of `CuFrozenBytes` share immutable storage and preserve
   the byte vector encoding. Real camera drivers still need integration.
2. **Pass ownership through encoding.** [`Writer::write_shared`](../../core/cu_bincode/src/enc/write.rs)
   carries an immutable slice and its owner through
   [`ObservedWriter`](../../core/cu29_traits/src/lib.rs) and
   [`RegionWriter` to `ByteRegion`](../../core/cu29_unifiedlog/src/byte_log.rs).
   Default implementations write the borrowed bytes synchronously. Keep this
   extension optional for mmap, SD/eMMC and other encoders.
3. **Choose the data path.** [`UringStorage`](../../core/cu29_unifiedlog/src/uring.rs)
   uses buffered positional writes for headers, small writes and partial pages.
   For contiguous writes of at least 64 KiB, send whole interior pages through
   one `O_DIRECT` descriptor in chunks of at most 1 MiB.
   Check memory and offset alignment with `statx`. An aligned shared
   slice supplies the pointer for `Write`. Borrowed or misaligned data gets
   one copy into a registered staging slot for `WriteFixed`.
4. **Retain through completion.** One ring has 16 slots and 16 MiB of registered
   staging memory. Submit in groups of four or on wait. Each slot owns its
   source until the matching completion, including across out-of-order writes.
   Only the final owner can return the frame to its pool. Shared source pages
   are not registered. This path still makes submission and wait syscalls.
5. **Publish in order.** Drain pending writes before advancing the committed
   prefix, retrying an aborted record or closing. CopperList sections publish
   every eight records and on flush. An interruption can hide up to seven
   accepted records per section between commits. Other stream types publish
   per record. A short or failed write faults the queue. Logical publication,
   clean close and durable sync are separate operations.

`cu29/uring` enables `uring::create(path, growth_bytes)` and the generated
builder accepts the logger via `with_logger`. Use a fresh path because creation
replaces the log family. The prototype requires Linux, 4 KiB pages, page-aligned
growth, compatible direct I/O and sufficient locked memory. See the
[writer requirements](../../core/cu29_unifiedlog/README.md#experimental-linux-bulk-writer).

## Earlier multi-file prototype · XPG MARS 970 PLUS

Local prototype based on `fe687682470f`, Rust 1.101.0 release build,
`io-uring` 0.7.17, Linux 7.4.0-6-cachyos x86_64, Intel Core Ultra X9 388H.
NVMe firmware Y1104B, ext4 on the home partition, 4 KiB pages, 512 B logical
sectors. Reported direct I/O alignment was 4 B for memory and 512 B for file
offsets. The root and home partitions shared the same device.

Linux issued 1.413 TiB of discards across both partitions after a large
cleanup. That measures ranges submitted for discard. The amount the controller
actually reclaimed is unknown. The drive idled for five minutes before the
first post-TRIM fio run. Multiple fio runs preceded the Copper pair, with no
fresh TRIM between writers. Drive history and cooling varied.

### Independent fio reference

fio 3.43 wrote 151.03 GiB in 74.91 s with zero job errors. One sequential
writer used 1 MiB blocks, queue depth 16, io_uring, direct I/O and final sync.
The whole-job mean was 2,065 MiB/s. After a 30 s ramp, fio reported a **1,725
MiB/s steady-state mean** over 40 s. The eight 5 s samples ranged from 1,638
to 1,770 MiB/s, with 5.06% maximum deviation against a 10% criterion.
This is one measured interval. A drive can change speed again later.

Earlier timed runs with `fixedbufs=1` failed final sync with `EINVAL`, including
a run with `fsync_on_close`. Exclude them. The successful command uses ordinary
buffers and `end_fsync=1`. fio writes a single file without Copper framing,
slab rotation or mapped edges. Its rate is a reference for this volume.

### Matched Copper writes

The [storage example](../../examples/cu_log_stresstest/examples/storage.rs)
cycled through 16 deterministic pooled 1 MiB frames with sequence numbers.
Each pass wrote 98,304 records through `LogStream`, using 32 MiB sections and
256 MiB slabs. Both writers received the same frozen frames. A 16-byte record
prefix preserved 4-byte alignment on this device. Mmap ran first. Each timed
pass includes shutdown and `sync_data` on every slab, excluding readback.

| Metric | mmap | io_uring |
| --- | ---: | ---: |
| First 48 GiB (MiB/s) | 2,076 | 6,329 |
| Last 48 GiB through sync (MiB/s) | **1,908** | 1,436 |
| Full 96 GiB through sync (MiB/s) | 1,988.6 | **2,341.3** |
| Time through sync (s) | 49.433 | 41.987 |
| Final sync alone (ms) | 96.20 | 965.61 |
| Process CPU (s/GiB) | 0.187 | **0.035** |
| Minor faults per GiB | 1,025 | **6** |

The 17.7% overall throughput gain came from the initial burst. Over the last
half io_uring was 24.7% slower. Process CPU excludes external kernel workers.
Of 98,304 MiB of frame data, io_uring submitted 97,920 MiB (99.61%) from
shared buffers and zero via staging. The remaining 384 MiB used mapped edges.
These counters describe the writer's choices, without proving hardware DMA
behavior or eliminating all page faults.

The [4 GiB windows](io-uring-windows.csv) preserve cumulative payload and elapsed
time, per-window payload rate and filesystem device rate. Compute a range as
`(end_mib - start_mib) / (end_s - start_s)`. Only the last window includes
final sync. Device counters include unrelated writes.

**Verification incomplete.** Both writes synced. The thermal guard stopped
readback on CPU samples of 97°C for mmap and 90°C for io_uring. During timed
writes the respective CPU peaks were 60°C and 50°C. Across the successful fio
reference and Copper pair, NVMe composite peaked at 63.9°C and sensor 2 at
83.9°C. CPU throttle counters stayed flat and NVMe reported no warning or
critical temperature time. Firmware throttle transitions were unavailable.
The measurements cannot rule out controller throttling.

### Other evidence and limits

- Earlier verified 4 GiB passes with 1 MiB frames gave median process CPU
  costs of 0.154, 0.096 and 0.030 s/GiB for mmap, staged and shared io_uring
  respectively (three passes each). Short runs measure burst behavior.
- Before TRIM, io_uring ran first in a 192 GiB pair. It synced at 3,026 MiB/s
  and verified. Mmap synced at 2,107 MiB/s and readback was interrupted.
  Conditions differed from the 96 GiB pair. Keep these results separate.
- In the paced graph, variable metadata changed alignment. Only 20–21% of
  direct bytes came from shared frames in two 3 s runs at 2,048 Hz and
  2,048 MiB/s. Both backends replayed all 21 keyframes per run. Drops varied
  and concurrent activity makes these runs unsuitable for ranking writers.

## Comparing another platform

1. **Record the environment.** Capture revision and local changes, toolchain,
   enabled features, CPU, kernel, device and firmware, filesystem and mount
   options, page and sector sizes, both direct I/O alignments, locked memory
   limit, free space, cooling, recent writes and discard history. Try a second
   Linux NVMe host and an ARM64 camera target. Report unsupported configurations
   explicitly. The storage example currently runs only on Linux.
2. **Establish a reference.** Follow the [fio recipe](../../examples/cu_log_stresstest/README.md#independent-fio-reference)
   on the same volume. Check free space and write budget first. Use temporary
   files, monitor temperatures, throttle counters and free space throughout
   write and verification, and stop at host-appropriate limits. Save fio JSON,
   bandwidth samples and job status. Report steady state only if attained.
3. **Compare identical input.** Use the [release build and storage commands](../../examples/cu_log_stresstest/README.md#linux-io_uring-experiment)
   with `--frame-kib 1024 --total-mib 98304 --window-mib 4096` for this baseline.
   Run `mmap`, `staged` and `uring` separately. Rotate the order across passes,
   allow comparable cooldowns and record the order. Extend all passes equally
   if the last half still contains a burst. Keep different lengths separate.
4. **Validate and report.** Require an error-free exit, clean close and every
   frame verified for a correctness pass. Preserve interrupted runs as partial.
   Save per-run windows in the CSV layout above with a unique platform and run
   identifier. Report first half, last half, full rate, sync time, CPU, faults,
   shared/staged bytes and thermal peaks. Compare paired results and ranges
   across repetitions before claiming sustained gains.
5. **Check the runtime.** Repeat the paced graph with identical offered rates,
   keyframe settings and shedding disabled, toggling only `--uring`. Compare
   recovered bytes, drops, deadline misses, shutdown time and keyframe replay.
   Repeat with camera-sized frames and realistic pool pressure.

## Remaining implementation work

1. **Make failures testable.** Extend the [pool and rollback tests](../../core/cu29_runtime/src/pool.rs)
   with cancellation, a full filesystem, concurrent streams and shutdown
   under load. Unit tests cover short, failed and reordered completions and
   interrupted submission. Kernel tests cover failed publication and growth.
   Verify no early buffer reuse, commit past a gap or clean close after failure.
   Replace the emergency slot leak on indeterminate ring teardown only when
   kernel access has provably ended.
2. **Bound resource use and latency.** Measure growth stalls and small-write syscall costs.
   A shared mutex covers waits. Measure contention, submission calls,
   completion latency and pool occupancy. Test per-stream completion tracking
   against global drains while preserving [publication order](concurrent-logging.md).
3. **Integrate capture.** Prove that a real camera buffer remains immutable
   until all readers and writes finish, including error and device shutdown
   paths. Measure alignment losses before changing payload layout. Test pool
   exhaustion and a slow drive. Keep copy and latency costs explicit.
4. **Define supported modes.** Ring setup and the first direct open precede
   log replacement. Later creation errors can still leave a partial log.
   Improve diagnostics for ring access and locked memory limits. Keep append
   and rollover disabled until reuse, recovery and generation tests pass. Expose pending bytes and completions
   for [admission control](mmap-writeback.md) and distinguish sync from completion.
5. **Qualify the backend.** Complete large readbacks under controlled thermal
   conditions, compare staged and shared paths on multiple hosts, and verify
   mmap reader compatibility, replay, feature-off and `no_std` builds. Keep
   the API experimental until these checks and a review of the unsafe ownership
   boundary pass.
