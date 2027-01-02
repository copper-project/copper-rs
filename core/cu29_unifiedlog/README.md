# cu29-unifiedlog

Unified binary logging primitives used by Copper.

This crate provides the core data structures and I/O abstractions for Copper's
task-data and text-log stream format. It can be used independently if you need
the same log container format in another project.

## Features

- `std` enables standard library support without selecting a file backend.
- `mmap` (default) enables `std` and the memory-mapped reader and writer.
- `uring` enables the experimental Linux io_uring writer. Select
  `--no-default-features --features uring` to write without `memmap2`.
  Keep `mmap` enabled to read the file in the same application.
- `mmap-fsync` enables `mmap` and synchronizes mapped files on section flush.
- `mmap-writeback-stats` enables `mmap` and samples Linux page-cache writeback.
- `multi-build-log-append` records new boot metadata when appending across builds after reset.
- `compact` (default) is retained for compatibility. The v3 layout uses 512-byte blocks.

## Measuring sustained write bandwidth

Copper accepts a manually measured reference in
`logging.sustained_write_mib_s`. On Linux, run this Bash command
with fio and jq. Set `log_dir` to the directory where Copper will write its
logs. The pass needs 4 GiB of free space and removes its temporary file on exit.

```bash
(
  set -eo pipefail
  log_dir=/mnt/log-volume
  file=$(mktemp "$log_dir/copper-fio.XXXXXXXX")
  trap 'rm -f -- "$file"' EXIT
  fio --name=copper-volume --filename="$file" --kb_base=1000 \
    --rw=write --bs=1MiB --ioengine=psync --iodepth=1 --numjobs=1 \
    --direct=0 --fallocate=none --fdatasync=1024 --end_fsync=1 \
    --size=4GiB --output-format=json |
    jq -er '.jobs[0] | select(.error == 0) | (.write.bw_bytes / 1048576 | round) | select(. >= 1)'
)
```

One writer advances through a new file in 1 MiB buffered writes, syncing each
GiB and again at the end. The printed number is the whole-pass rate in
**MiB/s** (1 MiB = 1,048,576 bytes), including sync time, rounded to the nearest integer.
If the rate rounds to zero, leave the setting unset. Repeat with `--size=8GiB` on an
SD card. On a fast SSD, choose sizes representative of your recording length
and available space. If a larger pass is appreciably slower, the shorter pass
included a burst the volume could not sustain. Leave the optional field unset
until repeated, representative passes agree.

Copy the resulting number into the existing `logging` block in
`copperconfig.ron`. This example rounds the SD card measurement of 77.14 MiB/s to 77.

```ron
logging: (sustained_write_mib_s: 77),
```

## Encapsulation and application content

`UNIFIED_LOG_FORMAT_VERSION` is **3** (unreleased). Static application metadata
precedes a byte-addressed chain of rotating sections. Each section carries its
construction run, instance and numeric mission identity.
It versions only the file/section encapsulation and layout. **Never bump it for
changes to encoded section content**: CopperLists, payloads, keyframes, and codecs
are decoded by the logreader built for the exact application version that wrote
them. The encapsulation version cannot establish content compatibility.

CopperLists record `id` followed by `msgs`. Their lifecycle `state` is runtime
bookkeeping and is omitted from binary, Serde, Python, and remote-debug output.
A decoded list reconstructs `BeingSerialized` internally; this is not recorded
history. Compressed metadata retains its byte format with the selective
`cu_bincode::Uleb128` wrapper; ordinary integers retain their bincode encoding.

## Capacity and append

The mmap builder accepts `capacity(bytes, CapacityPolicy::{Grow, OverwriteOldest,
StopWhenFull})`; `rollover(bytes)` selects `OverwriteOldest`. SD/eMMC uses the same
policies within its partition. Slabs are backing allocations: a section can span
several files, and readers follow byte links across ring wrap.

Generated builders seal static `ApplicationMetadata` before resources or runtime
streams. Applications that enable self-description supply one compressed catalog
in the adjacent static section. Both bodies are compared when sharing or appending
to a logger. Append requires a clean close; mismatched metadata fails before any
write. Capacity policies may change on append, while retained storage cannot be
shrunk.

Independent streams use run ID zero and seal an empty metadata region when data
begins. Idle partial streams are sealed during reclamation and rebind on their
next write. A write in progress blocks reclamation. The allocator preallocates
64 concurrent section leases; one mmap section can span up to 64 backing files.
Choose backing allocation sizes appropriate to the largest section.

Allocations into free capacity do not wait for other streams to finish encoding.
Each section reserves separate 512-byte blocks for its allocator-owned descriptor
and encoder-owned commit metadata. Allocating a successor updates only the
descriptor, independently of an active encoder. Readers validate section origins,
generations, links, and committed lengths before exposing records.
Streams rebind when allocation revokes section access before encoding begins;
this does not report an encoding failure.

Native entries retain one encoding pass. Failed entries leave committed `used`
and the writer cursor unchanged. Inspection reads committed bytes of incomplete
logs; an open section or unclean main header prevents append.

Debug indexing and cache misses can decode directly from a read-only mapping
when the log closed cleanly and the committed payload fits in one slab.
Keep the recording unchanged throughout replay. Cross-slab payloads, open
sections and unclean recordings use an owned buffer. The decoded CopperLists
remain owned by the session cache. `UnifiedLogRead::raw_read_section` continues
to return owned bytes.

Under `Grow` and `StopWhenFull`, a section handle owns its commit block until
flush or drop, so ordinary appends need no reclamation CAS. Explicit logger close
requires live append-only handles to be flushed or dropped first. Dropping a
handle best-effort seals it; any storage failure prevents a clean logger close.

## Experimental Linux bulk writer

See the [design and benchmark results](https://github.com/copper-project/copper-rs/blob/master/doc/design/io-uring.md) for
buffer ownership, current limits and the cross-platform test plan.

Enable `cu29/uring` on Linux. To omit both mapped logs and shared-memory
pools, disable default features and select only `uring` on `cu29`.
Check the resolved features if another dependency enables either capability.

For a **new** grow-only log,
`uring::create(path, growth_bytes)` returns the logger and a byte counter
monitor. Pass the logger in an `Arc<Mutex<_>>` to the generated builder's
`with_logger`. Creation replaces the target log family. Use the normal mmap
reader after close. The writer needs 4 KiB pages, a page-aligned growth increment,
io_uring, 16 MiB of registerable memory and a filesystem reporting compatible
direct I/O alignment via statx. Setup failure is an error.

The writer automatically extends a sparse `_0.copper` file. The increment
sets its initial length and rounds up subsequent extensions. The writer queues
resizes on the write ring and targets four seconds of recent section growth, with a minimum of
one increment. At 12 GiB/s the target is 48 GiB ahead. File length stays
within the process file-size limit sampled at creation and the signed file
offset range. The writer extends synchronously if demand exceeds the
confirmed length after a resize or the kernel lacks io_uring truncate
support. Check `monitor.stats()?.growth` for
background extensions, synchronous extensions and background errors.

Sparse growth does not reserve disk blocks. Monitor free space throughout
recording. A failed data write prevents clean close. On drop, the writer
trims unused length unless a live mmap reader holds a shared lock.

The writer keeps the v3 format. Finish capture before sharing a
`CuHandle<Vec<u8>>`. Encoding forwards the same lease automatically, even
through `CuImage`. Host `Vec<f32>` handles follow the same path when
the encoder uses native byte order. Variable-length depth samples still
need scalar encoding. Each region coalesces small writes in one fixed
4 KiB page. Headers, short writes and partial pages use buffered
positional writes. For writes of at least 64 KiB, aligned shared interior
pages use direct I/O. Misaligned shared pages use buffered io_uring from
the original pointer. Only borrowed bulk data needs registered staging.
`buffered_shared_bytes` is a subset of `shared_bytes`.

The backend can hold up to 16 outstanding 1 MiB chunks. Size input pools
for outstanding writes as well as live readers. CopperList sections publish
committed lengths every eight records and on flush, so up to seven records
can be absent from an interrupted recording. Commit waits for completions,
including other streams on this ring. Queue pressure and section flushes
can block. Use asynchronous CopperList logging and avoid forking while
direct writes are in flight. Like normal mmap mode, a clean close does
not guarantee power-loss durability. The [benchmark](https://github.com/copper-project/copper-rs/blob/master/examples/cu_log_stresstest/README.md#linux-io_uring-experiment)
syncs each backing file explicitly.
