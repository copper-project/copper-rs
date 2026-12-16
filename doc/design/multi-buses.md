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
Publishers need a local task connection. A subscriber wired to a task receives
through the normal CopperList schedule. A subscriber with no outgoing local
connection is configured from the bus message type for direct application
polling, such as a Zenoh batch drain. It has no scheduled receive or CopperList
slot. The application owns recording for those reads. The loader checks channel
direction, payload consistency and bridge type. Existing point-to-point
`interconnects` can coexist with buses.

A bus describes potential communication. Bridge routes, session configuration
and network reachability determine actual delivery. Replay needs the observed
receive order and sender provenance for each recipient. Expanding the bus into
all possible pairs would lose that distinction.

Run `just graph multi_copper.ron` from an application importing the viewer
recipes. Each subsystem heading shows the instance count and ID range for
repeated roles. Follow the arrows between bridge channel ports and the shared double
lines to see which channels publish and subscribe.
