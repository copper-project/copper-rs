# Deliver a message on the next iteration

Run `cargo run -p cu-future-delivery` from the workspace root. The counter
publishes its CopperList ID. In [copperconfig.ron](copperconfig.ron), the
connection to the display uses `delivery: next`. The display receives an empty
message on list 0, then prints 0 on list 1, through 6 on list 7. The three
reserved slots are reused during the run.
