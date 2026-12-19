// Modified for Copper from TiKV raft-rs 0.7.0 (Apache-2.0).
mod datadriven;
mod line_sparser;
mod test_data;
mod test_data_reader;

pub use self::datadriven::run_test;
pub use self::datadriven::walk;
pub use self::test_data::CmdArg;
pub use self::test_data::TestData;
use anyhow::Result;

use std::fs::read_dir;
use std::io;
use std::path::PathBuf;

use crate::engine::default_logger;
fn get_dirs_or_file(path: &str) -> Result<Vec<PathBuf>> {
    match read_dir(path) {
        Ok(dir) => Ok(dir
            .map(|res| res.map(|e| e.path()))
            .collect::<Result<Vec<_>, io::Error>>()?),
        _ => Ok(vec![PathBuf::from(path)]),
    }
}
