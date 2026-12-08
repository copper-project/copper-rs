## Copper main macros

This crate is part of the Copper project.
This allows you to invoke the main proc macro of Copper to generate your robot runtime.

See the main crate cu29 for more information.

## Critical update notices

During expansion, `#[copper_runtime]` checks
`https://cdn.copper-robotics.com/critical-updates/<cu29-derive version>`.
Publish a UTF-8 plain-text message of up to 4096 bytes for each affected version.
Include the affected configuration, the fix or workaround, and the version to
upgrade to. Serve HTTP 404 to clear a notice.

The host caches each lookup attempt for 24 hours, including misses and network
failures. A failed refresh preserves the last known notice. The macro prints a
notice to stderr once per project per day. Set `CARGO_NET_OFFLINE=true` to use
only cached notices. To skip both network checks and cached notices, add
`"disable-critical-update-checks"` to the `features` list on your `cu29`
dependency in `Cargo.toml`.
