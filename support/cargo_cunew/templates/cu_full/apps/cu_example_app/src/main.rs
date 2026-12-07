mod messages;
mod tasks;

use clap::Parser;
use cu29::prelude::*;
use std::path::Path;
use std::thread::sleep;
use std::time::Duration;

const PREALLOCATED_STORAGE_SIZE: Option<usize> = Some(1024 * 1024 * 100);
const APP_NAME: &str = env!("CARGO_PKG_NAME");

#[derive(Parser)]
struct Args {
    /// Unified log base path.
    #[arg(long)]
    log: Option<std::path::PathBuf>,
}

#[copper_runtime(config = "copperconfig.ron")]
struct CuExampleAppApplication {}

fn main() {
    let logger_path = Args::parse().log.unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("logs")
        .join(format!("{APP_NAME}.copper")));
    cu29::install_shutdown_handler().expect("Failed to install shutdown handler.");
    if let Some(parent) = logger_path.parent() {
        if !parent.exists() {
            std::fs::create_dir_all(parent).expect("Failed to create logs directory");
        }
    }
    debug!("Logger created at {}.", &logger_path);
    debug!("Creating application... ");
    let application = CuExampleAppApplication::builder()
        .with_log_path(&logger_path, PREALLOCATED_STORAGE_SIZE)
        .expect("Failed to setup logger.")
        .build()
        .expect("Failed to create application.");
    debug!(
        "Running... starting clock: {}.",
        application.clock().now()
    );

    let stopped = application.run_until_shutdown().expect("Failed to run application.");
    debug!("End of program: {}.", stopped.clock().now());
    sleep(Duration::from_secs(1));
}
