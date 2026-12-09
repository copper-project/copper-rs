# Release notes

## 1.1.5

This final 1.1 maintenance release routes live logs to the active monitor pane, avoids an intermediate allocation when formatting `CuError`, and fixes a nightly compiler crash when constructing a replay callback.

Copper builds check for critical notices for the installed derive crate version and cache each lookup for 24 hours. Set `CARGO_NET_OFFLINE=true` to read cached notices only, or enable `disable-critical-update-checks` on `cu29` to skip the check. [#1786](https://github.com/copper-project/copper-rs/pull/1786)

Set `cu29 = "~1.1.5"` and run `cargo update`. Packages advancing to 1.1.5 include `cu-tuimon`, `cu29`, `cu29-derive`, `cu29-log-runtime`, `cu29-runtime`, `cu29-traits`.

## 1.2.2 and 1.1.4

Fix the background-task behavior to match the task specification: regular tasks configured with `background` now skip dispatch when the input payload is empty. Each completed background result is emitted once, including when collected on a tick with an empty input. Previously, empty inputs could launch background jobs and the last completed result could be emitted again on subsequent dispatches.

**Compatibility warning:** applications that rely on processing empty inputs or repeating the last completed result must opt into the old behavior. Add `background_process_empty: true` to each affected task in `copperconfig.ron`:

```ron
(
    id: "worker",
    type: "my_crate::Worker",
    background: true,
    background_process_empty: true,
)
```

Keep any existing background pool configuration; add the policy field alongside it. This option applies to regular background tasks. If constructing the wrapper directly, use `CuAsyncTask::<Task, Output, true>` to restore the old behavior. Omitting the option uses the corrected behavior.
