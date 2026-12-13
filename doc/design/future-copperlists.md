# Future CopperLists and connection offsets

Proposal. The runtime reserves future CopperLists. Each connection declares which iteration receives its output. For delivery from N to N + D, the producer writes the input into the reserved CopperList N + D. That list carries the input through consumption, recording and replay.

## 0. Refactor the planner on existing graphs

Implemented in [planner/layout.rs](../../core/cu29_runtime/src/planner/layout.rs). Both passes use the same validated step order.

1. Assign each node its CopperList index and ordered output ports. Sources and regular tasks use the same port layout. A declared task with no connected or explicitly typed output gets its payload type from the task trait. Sinks keep their unit slot.
2. Bind each input by producer node ID, payload type and source channel. Fanout reads the same producer port from the completed layout. The serialized connection order determines the input tuple across missions.

**Acceptance.** `topo_bfs_matches_legacy_walk_over_corpus` compares step order, CopperList indices, and input bindings on existing graphs. Compile fixtures exercise the inferred payload types. When offsets are added, pass one also assigns the delayed destination fields. Pass two can then bind a consumer whose producer comes later in the step order.

## 1. Reserve future CopperLists

The serial ring, manual capture pool and worker arena now reserve storage before admission. A managed dispatcher can yield to single stepping with the same prepared values. Stop and seek invalidate outstanding reservations. Current plan files select a horizon of zero. The storage tests exercise positive horizons, arena wrap and output backpressure directly. [Reservation tests](../../core/cu29_runtime/tests/reservations.rs)

**Contract.** Before dispatching a producer on CL N, the runtime prepares the storage it may address through N + H. H is the largest resolved connection offset in the mission, zero when every connection delivers in the current iteration. A reservation binds an absolute CL ID to initialized storage. Only admission starts processing, advances the admission cursor, captures a keyframe, or consumes a rate-limiter tick.

| Insert at | Change and reason |
| --- | --- |
| `core/cu29_runtime/src/copperlist.rs`, `CuListsManager::create` | Split reset/ID assignment from admission. Track free, reserved and admitted slots. Repeated reservation of the same ID returns the same generation. Promotion preserves preloaded fields. Keep today's path for H = 0. |
| `core/cu29_runtime/src/arena.rs`, `CuSlotLease::reset`; `curuntime.rs`, sync/async managers and `manual_output.rs` | Give the dispatcher sole ownership of the reservation. Lend a generated, typed field for the duration of an operation. Exclude reset, recycle and whole-list mutable borrows while any field is lent. Apply the same rule to ring, arena and manual-output storage. |
| `core/cu29_derive/src/runtime_macro.rs`, serial `create`, single-iteration `acquire_iteration_slot`, parallel dispatcher `free_copperlists` / `lanes.admit_with_keyframe` | Reserve the window before launch. Promote the matching reservation at admission. In parallel, keep the reserved arena lease separate from `in_flight_slots`, which is indexed modulo `max_in_flight`. A future list may already be admitted when the producer runs. Both paths must resolve the same field and generation. |
| `core/cu29_runtime/src/planner/explicit_schedule.rs`, capacity validation; `planner/distributed.rs`, storage sizing | Budget at least W + H execution/reservation slots for an admission window W, plus slots retained by the output policy. Check the bound for each mission. Under logger backpressure the dispatcher reclaims before granting work. Workers must never wait for a slot whose release needs that worker. |
| `parallel_rt.rs`, `LaneExecutor`; generated worker field access | Reservation protects lifetime only. Generate one writer per field and order every reader after publication. Use existing lane progress synchronization for cross-worker visibility. Keep unrelated fields independently executable. |

On stop, join workers before releasing unused reservations. Reserved-only IDs produce no records. Preserve pending values across consecutive single-iteration calls. On mission reset or seek, invalidate outstanding generations and initialize from the selected start state.

**Acceptance.** Exercise W = 1 and W > 1 across ring wrap with a slow output worker. Reserve twice, write before admission, admit once and read the original value. Verify stale-token rejection, stop with outstanding reservations, and progress at minimum capacity. Run against serial, parallel single-step and continuous worker execution.

## 2. Choose which iteration receives an output

The connection field is `delivery`. `delivery: plus(D)` delivers output from iteration N to N + D. `current` means `plus(0)`. A direct task self-loop defaults to `next`. Other connections default to `current`. For a cycle through multiple tasks, choose which connection to delay by setting its `delivery` field. `next` means `plus(1)`. With `future`, the compile-time scheduler chooses a strictly positive D.

```ron
(src: "A", dst: "B", msg: "Request"),
(src: "B", dst: "C", msg: "Solution", delivery: future),
(src: "C", dst: "A", msg: "State"),
```

If the scheduler chooses one iteration for B → C, B[10] supplies C[11], which supplies A[11]. Each edge gets one fixed offset D for the entire compiled mission. The first D inputs start empty. Preserve the original message and time of validity. For background work, count from the iteration where the wrapper publishes.

**Implementation status.** The planner resolves all four spellings per mission
and checks imported schedules against their worker order and storage budget.
Generated whole-task, bridge-receive and anytime producers can write directly
into a reserved destination when every connected port has the same delay.
Readers at that delay share the destination field. The recorded port carries
the arriving message, including its original ToV and metadata. A keyframe
seek restores it before any consuming task runs. For mixed offsets the producer writes into a preallocated typed publication.
Each distinct delayed (port, offset) has one owning reference, shared by all
its readers. The source and destination can retire independently. Arrival
fields retain the full message even when the source disables payload logging.

Replay sets the mock robot clock from the keyframe or the current iteration's
process starts. When every recorded output is delayed, the generated dataset
also records the first scheduled producer's existing process start in a
metadata-only slot named `runtime::iteration_clock`. This lets replay recover
the iteration time even on startup, before any message has arrived. The
producer uses the timestamp it already measured.

**Mixed fanout.** Suppose one output of B[10] feeds three readers on CL 10 (`current`) and two on CL 12 (`plus(2)`). The three current readers share one field on CL 10. Both delayed readers share one field in reserved CL 12. With inline storage this costs one extra message copy. With a shared immutable message, CL 12 takes one owning handle. In either case CL 12 can still read and record the message after CL 10 is recycled.

**Target already in flight.** The [Mandelbrot pipeline](../../examples/cu_parallel_mandelbrot/pipeline.ron) admits up to eight iterations. Suppose stage 4 feeds stage 1 with `plus(2)`. Iteration 12 may already be running when stage 4 publishes for iteration 10. Bind to the existing reservation for 12. Make publication by stage 4[10] a prerequisite for starting stage 1[12]. Independent work in 12 can proceed. This can limit pipeline throughput even when many iterations fit in memory. Generated schedules must install that dependency; reject an explicit schedule that cannot prove it. Observing an already-started consumer at publication is an executor invariant violation: stop with the edge and iteration IDs.

**Which loops fail?** A loop with offsets +2, +5 and +4 goes from A[10] to A[21]. It creates a recurrence across iterations. With nonnegative offsets, only a cycle made entirely of current-iteration edges can return to its starting occurrence. A specific worker order or storage budget can still make a requested schedule infeasible.

1. **Parse and type.** In `config.rs`, normalize the aliases to exact offsets and carry the typed policy from `SerializedCnx` to `Cnx`, through mission filtering and round trips. In `planner.rs`, keep all edges for port typing and input order. For within-iteration ordering, sort the current-iteration edges and report the named path of any cycle.
2. **Resolve and validate.** In `planner.rs` and `planner/schedule.rs`, start flexible edges at one. For each candidate worker schedule, derive the finite search bound from its reservation capacity after admission and output requirements. Keep exact offsets fixed. Where precedence fails, try larger offsets for the affected flexible edges within that bound. Prefer the smallest feasible maximum lookahead, then the smallest offsets in connection declaration order. Size the actual reservation window from the selected offsets. If no assignment fits, report the conflicting edge or worker order, candidate range and capacity.
   - For a period of P lists, a producer at offset i precedes the consumer at (i + D) % P with `cycle_lag = (i + D) / P` (integer division). Extend `PlanShape::required` and `CuPlan::validate` to check that precedence across the period boundary.
   - Store resolved offsets by connection in the mission plan in `planner/explicit_schedule.rs`. Validate imported offsets against the policy, capacity and worker precedence. Pass the same resolution to `planner/distributed.rs`, generated bindings, schedule inspection and replay. A schedule change can alter the age of a flexible input; expose that age in iterations in the plan.
3. **Bind once.** In `curuntime.rs` (`CuInputMsg`) and `cu29_derive/src/lib.rs` (`generate_task_input_binding` and output layout), resolve the delayed input through its reserved destination field. For mixed same-list and delayed fanout, use a preallocated typed message cell per live publication. The producer writes once. The source output and destination input refer to that immutable cell until all readers finish and each CopperList that records the cell has finished encoding it. Budget cells at build time; reclaim on last use. Keep ordinary ports inline. The publication measurements below cover this ownership change.
4. **Record and restore.** Encode each delayed input, including an empty input, in its destination CopperList. On seek, restore task state from the keyframe. In `replay.rs` and `distributed_replay.rs`, bind inputs produced before the seek boundary from each consuming list’s own record. Define a skipped producer as publishing empty; publish after the producer outcome is settled. Stop on fatal failure and discard outstanding work.

**Acceptance.** Verify B[10] → C[11] → A[11] under serial execution. Validate a fixed worker schedule where one iteration is too early and two is feasible: `future` resolves to two and `plus(1)` fails. Verify alias equivalence and exercise the stage-4 case with iteration 12 admitted before publication; assert stage 1[12] starts only after stage 4[10] publishes. Cover +2/+5/+4 recurrence, an all-current cycle, exhausted capacity and period wrap. Exercise the mixed fanout above with source payload logging disabled. Recycle CL 10 before either delayed reader runs, then verify both read the original value and CL 12 records it once. With `plus(2)`, have B publish 42 on CL 10 and 43 on CL 11. Start replay at the CL 12 keyframe with only records from CL 12 onward. Verify C reads 42 from CL 12 and 43 from CL 13. Export and reimport the plan and verify identical offsets.

## 3. Profile-guided scheduling

- In `planner/propose.rs`, fix the storage budget before search. Resolve `future` per candidate within `W + H + retained slots` capacity. Include cross-period waits in predicted throughput and chain latency before ranking.
- In `cu29_export/src/pgs.rs`, trace each consumed input to its source occurrence. For fan-in paths with different ages, identify the input covered by the chain deadline.
- Include declared delivery policies in `planner/pgs.rs::graph_signature`. Before ranking a measurement, verify its recorded offsets match the named candidate.

**Acceptance.** Use one CL per schedule period and separate source and sink workers. Publish on even CLs with `plus(1)`. Assert the predicted sink start on each odd CL waits for the preceding publication and the measured profile counts one sample per delivery, from source ToV to sink completion. Reject an over-capacity candidate and a measurement with mismatched offsets.

## Part 2 planner measurements

These runs compare the Part 1 stack tip, `0ca8000a461`, with the Part 2
planner changes on a Ryzen 9 9950X3D2 under Linux, built with Rust 1.100.0
in release mode. Both workloads use their existing zero-offset graphs.
These first measurements predate generated destination writes and replay support.

| Workload | Metric | Part 1 | Part 2 planner |
| --- | --- | ---: | ---: |
| Runtime Matrix `ManyToMany` | Median throughput (lists/s) | 4,729 | 4,724 |
| Runtime Matrix `ManyToMany` | Median p99 − p50 iteration latency (µs) | 4.20 | 5.80 |
| Runtime Matrix `ManyToManyBackground` | Median throughput (lists/s) | 4,722 | 4,700 |
| Runtime Matrix `ManyToManyBackground` | Median p99 − p50 iteration latency (µs) | 3.80 | 9.81 |
| Log stress test | Median recovered payload (MiB/s) | 63.94 | 63.94 |
| Log stress test | Deadline misses (range per 49,152 iterations) | 3–8 | 3–12 |

Runtime Matrix measured explicit single stepping with a mock robot clock. Background
work and asynchronous log output could overlap those steps. Continuous lane
dispatch requires a separate measurement. Runtime Matrix ran three trials per build with `async-cl-io,parallel-rt`,
128 warmups, 2 seconds per mission, 2,048 compute words, and 16 rounds.
In a separate 1,000-iteration `ManyToMany` trial, both builds made 2,269
futex calls under `strace -f -c -e trace=futex`. The trace counts kernel
calls. Measuring userspace lock contention would require a separate profile.
The headless log stress test ran three 6-second trials per build at 8,192 Hz
and 64 MiB/s. Each recovered all 49,152 lists through final sync with zero drops.

Five additional paired runs alternated build order and used 256 warmups and
3 seconds per mission. Median throughput stayed within 0.3% for both
missions. The median p99 − p50 latency spread changed from 5.44 to 9.49 µs in
`ManyToMany` and from 6.26 to 5.94 µs in `ManyToManyBackground`. The run-to-run
spread overlapped in both cases, so the latency result remains inconclusive.

For continuous dispatch, the headless Mandelbrot pipeline ran 384 frames
(6,528 stripes) with eight lists in flight. GNU time measured two release
runs per build in Part 1, planner, planner, Part 1 order.

| Metric per complete run | Part 1 | Part 2 planner |
| --- | --- | --- |
| Wall time (s) | 18.89, 19.03 | 19.02, 19.08 |
| User CPU time (s) | 131.92, 132.68 | 132.60, 132.73 |
| System CPU time (s) | 1.30, 1.22 | 1.24, 1.22 |
| Voluntary context switches | 569,853, 568,646 | 567,348, 566,959 |
| Involuntary context switches | 48,010, 44,326 | 46,007, 44,288 |

All four processes exited successfully. The mean wall time increased 0.5%.
Context switches include scheduling and I/O waits as well as lock waits.

A separate single-threaded publication microbenchmark used 16 physical slots,
one current reader and one delayed group at D = 2. Five optimized runs each
published three million times to preallocated storage. With an 8-byte payload,
median publication cost was 0.61 ns for an inline copy and 11.35 ns for a
reference-counted cell. With a 4 KiB payload, the corresponding times were
45.86 ns and 11.38 ns. These measure cell ownership overhead in isolation.
They exclude task execution, recording and cross-core cache traffic.

### Generated direct delivery and replay

The same zero-offset workloads were rerun against `c85a3679551`, which
includes generated destination writes and recorded-input replay. Each build
used the same host and release settings for a given workload. Runtime Matrix
used five paired trials with alternating build order. Some trials overlapped
local compilation. GNU time measured continuous workers in Part 1, Part 2,
Part 2, Part 1 order.

| Metric | Part 1 | Part 2 |
| --- | ---: | ---: |
| ManyToMany throughput, median lists/s | 4,727 | 4,700 |
| ManyToMany p99 − p50, median µs | 6.97 | 6.83 |
| ManyToManyBackground throughput, median lists/s | 4,718 | 4,697 |
| ManyToManyBackground p99 − p50, median µs | 10.60 | 7.29 |
| ManyToMany futex system calls, one traced run | 2,269 | 2,265 |
| Mandelbrot elapsed seconds, two runs | 19.10, 18.98 | 19.11, 19.16 |
| Mandelbrot voluntary context switches | 569,813, 574,360 | 569,173, 567,398 |
| Mandelbrot involuntary context switches | 54,154, 45,897 | 45,977, 45,658 |
| Recovered logging payload, median MiB/s | 63.95 | 64.00 |
| Logging deadline misses per 49,152 lists, range | 3–6 | 6–11 |

All six logging runs recovered every list and all four continuous runs
completed all frames. Median matrix throughput decreased by 0.6% and 0.5%.
The timing distributions overlap. At the offered logging rate, the candidate
had more deadline misses in two of three trials. These samples establish
lossless bandwidth at this load. They leave tail latency and userspace
lock contention unresolved.

### Paired check with fixed CPU affinity

The final comparison used the Part 1 tip `0ca8000a461` and Part 2
`f4df3b000bd`. Both were rebuilt with the same lockfile, release profile and
explicit feature flags. Each process could use CPUs 0–15, one hardware thread
per physical core. No local builds ran during these five paired trials. Build
order alternated. The input graphs use current delivery throughout.

| Metric | Part 1 | Part 2 |
| --- | ---: | ---: |
| ManyToMany throughput, median lists/s | 4,721.41 | 4,721.24 |
| ManyToMany p99 − p50, median µs (trial range) | 6.93 (4.63–10.60) | 7.29 (5.04–12.66) |
| ManyToManyBackground throughput, median lists/s | 4,707.09 | 4,710.12 |
| ManyToManyBackground p99 − p50, median µs (trial range) | 5.11 (4.43–8.15) | 5.54 (4.50–6.92) |
| Mandelbrot elapsed seconds, two continuous runs | 18.42, 18.37 | 18.25, 18.33 |
| Logging payload, median recovered MiB/s | 63.99 | 63.99 |
| Dropped lists by trial, 49,152 offered each | 0, 10, 30, 3, 0 | 0, 0, 12, 14, 0 |
| Logging deadline misses by trial | 0, 7, 11, 7, 11 | 1, 5, 11, 7, 2 |
| Futex calls in 1,000 ManyToMany iterations | 2,269 | 2,269 |
| Aggregate wall time in those futex calls, seconds | 0.748 | 0.753 |

Runtime Matrix used `async-cl-io,parallel-rt`, 256 warmups and at least three
seconds per mission. Mandelbrot used `std,parallel-rt`. The headless logger
used `async-cl-io,writeback-stats`, 8,192 Hz, 64 MiB/s and six seconds per run.
An earlier pinned Part 2 trial dropped 11 lists during concurrent compilation.
In the paired runs, both builds shed ordinary lists to reserve a keyframe
slot. All ten runs recovered all 164 keyframes. Runs with dropped lists
failed the zero-drop criterion and are included above.

Median throughput differed by less than 0.1% and logging bandwidth matched.
Median jitter increased by 0.36 and 0.43 µs, with overlapping trial ranges.
The futex trace (`strace -f -cw -e trace=futex`) includes thread wakeups and
waits. The two stepped mission entry points also had identical code sizes
across builds (6,176 and 6,753 bytes), each with 22 lock-prefixed x86
instructions. These measurements leave sub-microsecond jitter differences and
userspace wait times unresolved.

### Mixed fanout and all-delayed replay

The implemented typed cells in `fc3093c3a48` measured **11.53 ns** per
publication for 8 bytes and **11.71 ns** for 4 KiB (median of five trials).
The optimized single-thread harness pinned to CPU 2, reused 16 physical
slots, and published three million times to one current reader and one +2
group. These times include selection of the writable cell and transfer of the
owning reference. They exclude task execution, record encoding, and cross-core
contention. Readers at the same horizon share one reference.

Three more alternating pairs compared the saved Part 1 release binaries
(`0ca8000a461`) with a fresh build of `fc3093c3a48` using the same workload
settings and CPU affinity as above. The matrix and logging graphs contain
only current edges. Medians are over three runs, except for the single futex
trace per build.

| Metric | Part 1 | Part 2 with mixed fanout |
| --- | ---: | ---: |
| ManyToMany throughput (lists/s) | 4,743.71 | 4,729.31 |
| ManyToMany p99 − p50 (µs) | 3.50 | 3.63 |
| ManyToManyBackground throughput (lists/s) | 4,710.55 | 4,721.32 |
| ManyToManyBackground p99 − p50 (µs) | 3.88 | 3.63 |
| Recovered payload (MiB/s) | 63.99 | 63.99 |
| Dropped lists per 49,152 offered | 0, 0, 0 | 1, 6, 0 |
| Logging deadline misses | 5, 6, 9 | 8, 5, 8 |
| Futex calls, 1,000 ManyToMany iterations | 2,269 | 2,271 |
| Aggregate wall time in futex calls (s) | 0.746 | 0.734 |

Both builds recovered all 164 keyframes in every run. Part 2 shed seven
ordinary lists across 147,456 offers to reserve keyframe capacity. Recovered
bandwidth matched, and median throughput differed by −0.30% and +0.23%.
These samples do not establish a hard bound on scheduler jitter or lock waits.
