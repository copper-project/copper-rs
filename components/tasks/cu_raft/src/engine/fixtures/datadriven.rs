// Modified for Copper from TiKV raft-rs 0.7.0 (Apache-2.0).
//! Run the upstream quorum and configuration fixtures without rewriting them.
use super::{TestData, get_dirs_or_file, test_data_reader::TestDataReader};
use anyhow::Result;
use std::path::Path;

pub fn run_test(
    path: &str,
    mut run: impl FnMut(&TestData) -> String,
    logger: &slog::Logger,
) -> Result<()> {
    for file in get_dirs_or_file(path)? {
        let content = std::fs::read_to_string(&file)?;
        let mut reader = TestDataReader::new(&file, &content, logger);
        while reader.next()? {
            let mut actual = run(&reader.data);
            if !actual.is_empty() && !actual.ends_with('\n') {
                actual.push('\n');
            }
            assert_eq!(actual, reader.data.expected, "{}", file.display());
        }
    }
    Ok(())
}

pub fn walk(path: &str, run: impl Fn(&Path) -> Result<()>) -> Result<()> {
    for file in get_dirs_or_file(path)? {
        run(&file)?;
    }
    Ok(())
}
