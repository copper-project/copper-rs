# Feedback across CopperLists

Run both missions in serial with `cargo run --release -p cu-future-feedback`.
Add `--features parallel-rt` to run the same graph with an eight-list pipeline.
Each mission steps 16 lists, then switches to continuous dispatch. The tasks
check their inputs on every iteration until at least 1,024 lists have run.

| Mission | Path | Delay around the loop |
| --- | --- | ---: |
| Nested | A → B (+2), B → C (+5), C → A (+4) | 11 lists |
| Nested | B → C (+5), C → B (+4) | 9 lists |
| Short | Echo → Echo (next) | 1 list |

The [connections](copperconfig.ron) set each input's age. C publishes one
value that reaches both A and B four iterations later. B also consumes A's
value from two iterations ago. At startup, each input stays empty for its own
delay. Every stage publishes its current list ID so an early read, a stale
value after wrap, or an incorrect input binding fails an assertion.
