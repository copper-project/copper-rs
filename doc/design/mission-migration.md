# Moving live state between missions

Use a directed transition when a component in the next graph needs state
owned by the current graph. Ordinary mission switches still release the old
app before constructing the next. No task migrates just because its ID matches.

```ron
missions: [(id: "survey"), (id: "race")],
transitions: [
    (from: "survey", to: "race", migrate: [
        "brake",
        (id: "filter", continuous: false),
        (from: "sensor", to: "race_sensor"),
        (from: "builder", to: "map", with: "crate::finish_survey"),
    ]),
],
```

```rust
runner.transition_to(CarMission::Race)?;
```

The first three entries call `Freezable::migrate` on matching types.
By default the component stays live. Copper skips both the source's
`stop` and the target's `start`. Set `continuous: false` to run both hooks.
An explicitly selected component without an implementation returns an
error so an uninitialized driver cannot start processing. For example, a driver can move a
connection without cloning or serializing it.

```rust
fn migrate(&mut self, next: &mut Self) -> CuResult<()> {
    next.connection = self.connection.take();
    Ok(())
}
```

The fourth entry follows normal stop and start semantics. It calls an application function with the concrete types
`fn finish_survey(old: &mut TrackBuilder, next: &mut RaceMap) -> CuResult<()>`.
The runtime macro resolves the component slots in each graph independently.
The Rust compiler checks the calls. An endpoint can appear only once on each
side of a transition. Background and stateless tasks cannot migrate. Only
bridges with scheduled channels have instances. Declare the reverse direction
separately if it also needs state.

## Lifecycle

The supervisor stops the other components, builds the destination, runs the
transfers in declaration order, drops the old app, then starts the new one.
A failed step leaves the supervisor idle. Moved state is never rolled back.
On failure Copper attempts to stop each live component on whichever side
owns it. A failed migration leaves ownership with the source. Validate before
moving anything. A continuous driver must leave the old instance safe to
drop and the new one ready to process. Open exclusive devices in `start` and
release them in `stop` or on drop. A resource factory that opens
the same exclusive device during construction will still conflict.

The transfer itself requires no framework serialization or allocation.
Building an app, starting it and running user hooks may take time. The caller
is responsible for choosing a safe boundary and draining outstanding work.
For simulations, prepare the destination in advance if needed. Call
`next.inner_mut().migrate_from_survey(&mut old.into_boxed(), callback)?`
to stop the source and migrate before starting
the new one with its own simulation callback. Replay from the beginning must
follow the same mission boundaries. Restore from a destination keyframe uses
`thaw` alone. Hardware handles never belong in a keyframe.
