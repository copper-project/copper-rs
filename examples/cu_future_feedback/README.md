# Feedback across CopperLists

Run both missions in serial with `cargo run --release -p cu-future-feedback`.
Add `--features parallel-rt` to run the same graph with an eight-list pipeline.
Each mission steps 16 lists, then switches to continuous dispatch. The tasks
check their inputs on every iteration until at least 1,024 lists have run.

| Mission | Path | Delay around the loop |
| --- | --- | ---: |
| Nested | A → B (+2), B → C (+5), C → A (+4) | 11 lists |
| Nested | B → C (+5), C → B (+4) | 9 lists |
| Short | Echo → Echo (future) | 1 list |

The scheduler resolves the short mission’s flexible edge to one list in both supplied schedules.
The [connections](copperconfig.ron) set each input's age. C publishes one
value that Observe reads immediately and both A and B read four iterations later. B also consumes A's
value from two iterations ago. At startup, each input stays empty for its own
delay. Each nonempty payload identifies its producer and iteration. Every publication carries the producing list ID as its time of validity.
Every seventeenth publication has an empty payload. Each consumer checks both
fields, including the difference between startup and a deliberately empty
publication after wrap.

The example leaves `logging.copperlist_count` unset. From the workspace root,
run `just sched examples/cu_future_feedback/copperconfig.ron schedule.svg Nested parallel-rt`
to see why the pipeline preallocates 13 CopperLists: eight in flight and five
reserved for future deliveries. For a serial build using asynchronous output,
pass `async-cl-io` as the feature argument to include the retained output slot.
Setting an explicit count makes it a hard storage budget.
