# Copper log stress test

From this example directory, run:

```sh
cargo run -r
```

The default run offers 80 MiB/s at 30 Hz until you press **q** or **Ctrl+C**.
ConsoleMon opens in an interactive terminal. Pass a directory to select a
different volume, for example `cargo run -r -- /mnt/test-volume --seconds 10`.

## Measure sequential bandwidth

To measure the reference independently of Copper, follow the
[fio recipe for `logging.sustained_write_mib_s`](../../core/cu29_unifiedlog/README.md#measuring-sustained-write-bandwidth).

You can also run a forward-only write pass with this example on the filesystem that will hold the logs.
Choose a size in GiB that fits and runs long enough to see whether throughput settles.

```sh
cargo run -r -- /mnt/test-volume --calibrate-gib 8
```

This writes one temporary file in increasing offset order with 1 MiB buffered
writes. Each quarter ends with a data sync. The output includes bytes, elapsed
time and four quarter rates. The tool suggests a RON value only if the final
three quarters span at least 30 seconds and the fastest rate is within 20%
of the slowest. The suggested rate covers those three quarters through sync and rounds to the nearest whole MiB/s.
Use a larger pass if the later quarters are still slowing or the SSD cache can
hold the entire pass. These rates describe this filesystem under the measured load.

Set `logging.sustained_write_mib_s` in the application's RON, or pass
`--sustained-write-mib-s 81` to override it in memory for one run. Normal logging starts without a benchmark. The
stress test uses the reference as its offered rate when provided. For a different
load, `--mib-per-second` overrides the offered rate independently. `--config`
accepts a runtime RON file for the compiled stress-test graph, and `--hz` sets
the tick rate.

To exercise small writes at a high rate, run:

```sh
cargo run -r -- --hz 8192 --mib-per-second 64 --seconds 6
```

This offers 8 KiB per tick. Set `--mib-per-second 384` at the same tick rate
for 48 KiB per tick. Both exercise the small-write mmap path on Linux.
Add `--f32-payload` to serialize each record as individual floats. An 8 KiB
record then emits 2,048 four-byte values. Compare dropped CopperLists, deadline
misses, and recovered bandwidth through sync.

The default build enables asynchronous CopperList I/O and Linux writeback
statistics and ConsoleMon. For a headless build with the same logger, use
`--no-default-features --features async-cl-io,writeback-stats`. Use `--no-default-features` for inline logging, or
`--no-default-features --features async-cl-io` for async logging alone.
On Linux with async I/O and statistics the default drain target is 200 ms.
Set `logging: (shedding_lag_target_ms: 500)` in RON for a 500 ms target.
Use `--shedding-lag-target-ms 0` to measure unrestricted logging, or pass another
target in milliseconds. The shutdown summary compares the prediction at producer
stop with elapsed time through final sync. Run `cargo run --release -p cu-log-stresstest -- --help` for all parameters.

Each scheduled iteration offers one payload. The graph has eight
CopperList slots. The default mmap slab holds 10 seconds of offered payload, rounded
up to a whole MiB. Use `--slab-mib` to set its size directly.
CopperList sections normally batch four payloads and the startup
summary prints both sizes. The payload is mostly
zeroes, so filesystem compression or deduplication can materially reduce device
traffic. The offered load counts payload bytes. The summary reports deadline
misses, runtime drops, and recovered payload and encoded throughput from the
first release through shutdown and file sync. Late iterations catch up.

After timing, the benchmark decodes the log and requires a clean close,
strictly increasing CopperList IDs, a recovered CopperList for each recorded
keyframe, and recovered plus dropped CopperLists equal to scheduled iterations.
An accounting failure or exceeded drop limit exits unsuccessfully. Each run writes uniquely named slab files directly in the selected directory and
removes its files after verification. Allow room for the
offered rate times duration plus logging overhead and slab allocation.

The source and sink checkpoint their sequence markers every 300 CopperLists by
default. Use `--keyframe-interval 10` to exercise several recovery points in a
short run. After the timed run, the verifier restores each recorded keyframe into
fresh tasks, runs one iteration, and compares its marker with the matching
CopperList. With keyframe logging enabled, a nonempty run requires at least
one recoverable keyframe.

## Debug read benchmark

Run from the workspace root with at least 1 GiB free.

```sh
cargo +stable run --release -p cu-log-stresstest --no-default-features --example debug_read
```

The example records 2,048 iterations with 256 KiB payloads, 4 MiB sections
and keyframes every 64 iterations in a temporary directory under the current
directory. Recording finishes before timing starts. Each pass opens a fresh
local debug session with a four-section cache, steps through the recording,
then uses the same 256 deterministic random positions for timeline reads
(`cl_at`) and stateful seeks (`goto_cl`). The miss count covers timeline
reads only. Replay injects recorded source messages and skips sink I/O.

Discard pass 0 as warmup and compare medians across passes 1–7.
Times include decoding. The file cache stays warm and no RPC transport runs.

## Linux io_uring experiment

The [design note](../../doc/design/io-uring.md) records the first NVMe
measurements from the multi-file prototype. The current `staged` and
`uring` modes grow a single `_0.copper` file in 256 MiB increments. The
paced application also defaults to 256 MiB with `--uring`. Use `--slab-mib`
to change the initial length and rounding increment. The writer automatically
extends the sparse file ahead of recent demand. Check the background and
synchronous extension counts when comparing runs. A synchronous extension
means that the section still needed more space after any pending resize.
Physical space can still run out during writes.

Build both writers into one headless binary from the repository root. Use a
directory on the target filesystem, with at least the requested payload size
plus section and slab overhead free. Each pass writes a new log, reads it
back and removes it. Use a recording length that takes the drive past its
initial burst, and monitor free space and temperature for long passes.

```sh
mkdir -p target/log-volume
cargo build -r -p cu-log-stresstest --no-default-features --features async-cl-io,uring \
    --bin cu-log-stresstest --example storage
for writer in mmap staged uring; do
    target/release/examples/storage target/log-volume "$writer" \
        --frame-kib 1024 --total-mib 8192 --window-mib 1024
done
```

This short example checks the setup. For the sustained test we used
`--total-mib 196608 --window-mib 4096` (192 GiB per writer). Repeat with the
order reversed to check for effects of drive history. Each writer feeds the
same 16 deterministic pooled frames and sequence numbers through LogStream
without pacing. The 16-byte record prefix for large frames preserves 4-byte
alignment. `staged` forces the registered-buffer copy, while `uring` passes
immutable handles. The verifier compares every frame with the input.

Window rates count accepted payload bytes and Linux block device write
sectors for the filesystem, including other activity. The device rate is
unavailable on filesystems without a matching sysfs counter. Only the final
window includes shutdown and sync of all slabs. Compare the same late range
of payload bytes across runs using bytes divided by elapsed time. Report
the initial burst separately. CPU seconds and minor faults cover the
benchmark process through sync, excluding readback and external kernel
workers.

To measure runtime drops, deadline misses and keyframe replay, run the
regular application twice, adding `--uring` to the second command.

```sh
target/release/cu-log-stresstest target/log-volume --handle --hz 2048 \
    --mib-per-second 2048 --slab-mib 512 --seconds 3 --shedding-lag-target-ms 0
```

`--handle` reuses one immutable byte payload. Omit it to benchmark ordinary
borrowed encoder slices. CopperList metadata changes the alignment of frame
data. The buffered count is the misaligned subset of shared bytes. Writeback-based
shedding is unavailable on this experimental backend.

### Independent fio reference

For a Linux filesystem baseline, use the same directory and sequential
1 MiB transfers. This example runs for up to 90 seconds, can overwrite its
own 256 GiB test file on wrap and may write substantially more than 256 GiB.
Allow enough free space. Run separately from Copper and other disk workloads.

```sh
file=$(mktemp target/log-volume/fio.XXXXXXXX) &&
fio --name=copper-sustained --filename="$file" --kb_base=1000 \
    --rw=write --bs=1MiB --ioengine=io_uring --direct=1 \
    --iodepth=16 --numjobs=1 --fallocate=none --size=256GiB \
    --time_based --runtime=90s --ss_ramp=30s --ss_dur=40s --ss_interval=5s \
    --ss=bw:10% --end_fsync=1 --write_bw_log=target/fio-sustained \
    --log_avg_msec=1000 --output-format=json --output=target/fio-sustained.json \
    --unlink=1
```

Check that fio exits successfully and reports zero job errors. We leave
fixed buffers disabled because fio 3.43 returned `EINVAL` during the final
sync with fixed buffers on our test system.

The [fio steady-state check](https://fio.readthedocs.io/en/latest/fio_doc.html#steady-state)
starts after 30 seconds. We chose a 40-second window with every 5-second
sample within 10% of the window mean. Check whether fio reached this
criterion. A job can end at the runtime limit without reaching steady state.
Inspect the one-second bandwidth log for stalls. The whole-job average
includes the initial burst.
