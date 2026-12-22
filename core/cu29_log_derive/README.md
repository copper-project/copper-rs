## Structured Logging Macros

The `cu29_log_derive` crate provides macros like `!debug` to enable structured logging, allowing you to efficiently log
data in
a binary format.

### Example Usage

```rust
debug!("This string won't be stored nor interpreted on the robot", myvaluename = 42);
```

Instead of storing the complete formatted string in a log file, this macro captures a unique identifier for the format
string and parameter names, then logs the values in a compact bincode format. This approach significantly improves
logging efficiency.

### Integration with Copper

If you are using this crate as part of a Copper project, no additional setup is required. The logs will automatically
integrate with the Unified Logger (`cu29_unifiedlog`), storing logs in the binary format.

### Multiple runtimes in one process

Prefer `info!(ctx, "iteration {}", n)` in callbacks. The context selects the
runtime's recording and clock, including when a worker uses a cloned context.
Stopping a runtime closes its own recording. Late calls through that context
cannot write to another app.

With `std`, calls such as `info!("ready")` inherit the runtime executing the
callback on that thread. Nested calls restore the previous runtime on return
or panic. Threads you spawn yourself need an explicit context to select a
recording reliably.

Outside a scope, including on `no_std`, context-free calls use the sole active
logger. If several are active, live listeners still receive the event and
no recording is selected. The low-level `log` function returns an error in
that case. Live listeners are process-wide.

### Standalone Usage

For those using this crate independently of Copper, follow the example setup provided
in [cu_standalone_structlog](https://github.com/copper-project/copper-rs/tree/master/examples/cu_standalone_structlog)
to configure your logger.

#### Extracting Logs

You can extract and view your logs using either Rust or Python:

- **Rust:** Refer to the [cu29_export](https://github.com/copper-project/copper-rs/tree/master/core/cu29_export) module.
- **Python:** Use the provided script
  in [readlog.py](https://github.com/copper-project/copper-rs/tree/master/examples/cu_standalone_structlog/readlog.py)
  for Python support.

