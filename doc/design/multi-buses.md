# Multi-Copper buses

Declare one local graph per role in `multi_copper.ron`. The following deployment
has 200 instances of the same graph. Each can publish a position to the group.

```ron
(
    subsystems: [(id: "drone", config: "drone.ron", instances: 200)],
    buses: [(
        id: "positions",
        publishers: ["drone/zenoh/position_tx"],
        subscribers: ["drone/zenoh/position_rx"],
        msg: "Position",
    )],
)
```

The optional positive count defaults to one. It describes a zero-based inventory
for tools. The launcher still assigns runtime IDs and starts the applications.
Older manifests with externally assigned IDs continue to work.

Each entry names a subsystem, bridge and channel. Both lists must be nonempty.
The loader checks direction, local wiring, message type and bridge type once per
endpoint. Existing point-to-point `interconnects` can coexist with buses.

A bus describes potential communication. Bridge routes, session configuration
and network reachability determine actual delivery. Replay needs the observed
receive order and sender provenance for each recipient. Expanding the bus into
all possible pairs would lose that distinction.
