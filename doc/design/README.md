# Architecture notes

These notes describe the checked-in implementation, its constraints, and why the
design took this shape. Source links identify the code and regression coverage;
remaining work is labeled separately from implemented behavior.

| Area | Read for |
| --- | --- |
| [Mission migration](mission-migration.md) | Transfer live task and bridge state between named graphs |
| [cu-lut](cu-lut.md) | Proposed typed lookup tables, shared grid searches, interpolation and storage layouts |
| [Multi-Copper buses](multi-buses.md) | Instance counts and typed publish/subscribe groups |
| [Distributed replay](swarm-improvement.md) | Proposed TimeTraveler navigation, independent recovery and shared Rerun views |
| [Log storage](log-storage.md) | Byte addressing, static metadata, run identity, append, rollover, lifecycle |
| [Concurrent logging](concurrent-logging.md) | Format v3 ownership, reclamation, output handoff, failures, performance evidence |
| [Linux io_uring log writer](io-uring.md) | Immutable buffer ownership, NVMe results, cross-platform comparisons and remaining work |
| [mmap writeback pressure](mmap-writeback.md) | Proposed slab telemetry, ConsoleMon graph and replay-aware CopperList shedding |
| [Self-describing logs](self-describing-logs.md) | Native wire recipes, startup catalog, offline decoding, feature boundaries |
| [Clock synchronization](clock-sync.md) | Raw/execution timelines, reference discipline, uncertainty, replay |
| [Profile-Guided Scheduling](profile-guided-scheduling.md) | Recorded profiles, offline search, compile-time plans, measured selection |
| [Future CopperLists](future-copperlists.md) | Proposed slot reservation and per-connection delivery offsets |
| [Isaac Sim](isaac-sim.md) | Simulation stepping, shared-buffer ownership, task overrides, replay gaps |
| [V1 API contract](v1-api-surface.md) | Stability labels, supported application APIs, experimental and internal surfaces |
| [Workspace](workspace.md) | In-tree codec/camera/inference dependencies and import provenance |

Start with [log storage](log-storage.md) before reading the other logging notes.
The [V1 API contract](v1-api-surface.md) defines stability separately from
these implementation notes. Application setup belongs in crate/example READMEs;
maintainer checks belong in [CONTRIBUTING.md](../../CONTRIBUTING.md).
