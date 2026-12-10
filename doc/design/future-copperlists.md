# Future CopperLists and connection offsets

Proposal. The runtime reserves future CopperLists. Each connection declares which iteration receives its output. For delivery from N to N + D, the producer writes the input into the reserved CopperList N + D. That list carries the input through consumption, recording and replay.

## 0. Refactor the planner on existing graphs

Split `plan_from_order` in `core/cu29_runtime/src/planner.rs` into two passes before adding reservations or delivery offsets. Both passes use the same validated step order.

1. Assign each node its CopperList index and output ports. Index the resulting layout by plan node ID. Source and regular tasks can share the port-building code. Preserve the sink’s unit output slot and the existing port order.
2. Build each execution step and bind its inputs against the completed layout by producer ID and source port. Today `collect_step_inputs` recursively searches the partially built plan and clones a producer’s entire output pack for each incoming edge. A lookup can borrow the port information directly, including when several consumers use the same port. Preserve serialized connection order across missions.

One further cleanup to check here is inferred outputs on declared tasks with no connected or typed output. Today `build_plan_graph` calls `add_nc_output(..., usize::MAX)` on a mirrored node so materialization can discover the inferred type. The layout pass could assign that type directly. Keep the inference criteria and explicitly declared unconnected ports intact.

**Acceptance.** Run `topo_bfs_matches_legacy_walk_over_corpus` to compare step order, CopperList indices, and input bindings on existing graphs. Verify inferred outputs still generate the same payload type. Once offsets are added, pass one also assigns the delayed destination fields and pass two can bind a consumer whose producer comes later in the step order.

## 1. Reserve future CopperLists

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

Proposed RON field on any connection. `delivery: plus(D)` delivers output from iteration N to N + D. Omission and `current` mean `plus(0)`. `next` means `plus(1)`. With `future`, the compile-time scheduler chooses a strictly positive D.

```ron
(src: "A", dst: "B", msg: "Request"),
(src: "B", dst: "C", msg: "Solution", delivery: future),
(src: "C", dst: "A", msg: "State"),
```

If the scheduler chooses one iteration for B → C, B[10] supplies C[11], which supplies A[11]. Each edge gets one fixed offset D for the entire compiled mission. The first D inputs start empty. Preserve the original message and time of validity. For background work, count from the iteration where the wrapper publishes.

**Mixed fanout.** Suppose one output of B[10] feeds three readers on CL 10 (`current`) and two on CL 12 (`plus(2)`). The three current readers share one field on CL 10. Both delayed readers share one field in reserved CL 12. With inline storage this costs one extra message copy. With a shared immutable message, CL 12 takes one owning handle. In either case CL 12 can still read and record the message after CL 10 is recycled.

**Target already in flight.** The [Mandelbrot pipeline](../../examples/cu_parallel_mandelbrot/pipeline.ron) admits up to eight iterations. Suppose stage 4 feeds stage 1 with `plus(2)`. Iteration 12 may already be running when stage 4 publishes for iteration 10. Bind to the existing reservation for 12. Make publication by stage 4[10] a prerequisite for starting stage 1[12]. Independent work in 12 can proceed. This can limit pipeline throughput even when many iterations fit in memory. Generated schedules must install that dependency; reject an explicit schedule that cannot prove it. Observing an already-started consumer at publication is an executor invariant violation: stop with the edge and iteration IDs.

**Which loops fail?** A loop with offsets +2, +5 and +4 goes from A[10] to A[21]. It creates a recurrence across iterations. With nonnegative offsets, only a cycle made entirely of current-iteration edges can return to its starting occurrence. A specific worker order or storage budget can still make a requested schedule infeasible.

1. **Parse and type.** In `config.rs`, normalize the aliases to exact offsets and carry the typed policy from `SerializedCnx` to `Cnx`, through mission filtering and round trips. In `planner.rs`, keep all edges for port typing and input order. For within-iteration ordering, sort the current-iteration edges and report the named path of any cycle.
2. **Resolve and validate.** In `planner.rs` and `planner/schedule.rs`, start flexible edges at one. For each candidate worker schedule, derive the finite search bound from its reservation capacity after admission and output requirements. Keep exact offsets fixed. Where precedence fails, try larger offsets for the affected flexible edges within that bound. Prefer the smallest feasible maximum lookahead, then the smallest offsets in connection declaration order. Size the actual reservation window from the selected offsets. If no assignment fits, report the conflicting edge or worker order, candidate range and capacity.
   - For a period of P lists, a producer at offset i precedes the consumer at (i + D) % P with `cycle_lag = (i + D) / P` (integer division). Extend `PlanShape::required` and `CuPlan::validate` to check that precedence across the period boundary.
   - Store resolved offsets by connection in the mission plan in `planner/explicit_schedule.rs`. Validate imported offsets against the policy, capacity and worker precedence. Pass the same resolution to `planner/distributed.rs`, generated bindings, schedule inspection and replay. A schedule change can alter the age of a flexible input; expose that age in iterations in the plan.
3. **Bind once.** In `curuntime.rs` (`CuInputMsg`) and `cu29_derive/src/lib.rs` (`generate_task_input_binding` and output layout), resolve the delayed input through its reserved destination field. For mixed same-list and delayed fanout, propose a preallocated typed message cell per live publication. The producer writes once. The source output and destination input refer to that immutable cell until all readers finish and each CopperList that records the cell has finished encoding it. Budget cells at build time; reclaim on last use. Keep ordinary ports inline. This ownership change needs a measured cost review before implementation.
4. **Record and restore.** Encode each delayed input, including an empty input, in its destination CopperList. On seek, restore task state from the keyframe. In `replay.rs` and `distributed_replay.rs`, bind inputs produced before the seek boundary from each consuming list’s own record. Define a skipped producer as publishing empty; publish after the producer outcome is settled. Stop on fatal failure and discard outstanding work.

**Acceptance.** Verify B[10] → C[11] → A[11] under serial execution. Validate a fixed worker schedule where one iteration is too early and two is feasible: `future` resolves to two and `plus(1)` fails. Verify alias equivalence and exercise the stage-4 case with iteration 12 admitted before publication; assert stage 1[12] starts only after stage 4[10] publishes. Cover +2/+5/+4 recurrence, an all-current cycle, exhausted capacity and period wrap. Exercise the mixed fanout above with source payload logging disabled. Recycle CL 10 before either delayed reader runs, then verify both read the original value and CL 12 records it once. With `plus(2)`, have B publish 42 on CL 10 and 43 on CL 11. Start replay at the CL 12 keyframe with only records from CL 12 onward. Verify C reads 42 from CL 12 and 43 from CL 13. Export and reimport the plan and verify identical offsets.

## 3. Profile-guided scheduling

- In `planner/propose.rs`, fix the storage budget before search. Resolve `future` per candidate within `W + H + retained slots` capacity. Include cross-period waits in predicted throughput and chain latency before ranking.
- In `cu29_export/src/pgs.rs`, trace each consumed input to its source occurrence. For fan-in paths with different ages, identify the input covered by the chain deadline.
- Include declared delivery policies in `planner/pgs.rs::graph_signature`. Before ranking a measurement, verify its recorded offsets match the named candidate.

**Acceptance.** Use one CL per schedule period and separate source and sink workers. Publish on even CLs with `plus(1)`. Assert the predicted sink start on each odd CL waits for the preceding publication and the measured profile counts one sample per delivery, from source ToV to sink completion. Reject an over-capacity candidate and a measurement with mismatched offsets.
