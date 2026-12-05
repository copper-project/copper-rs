//! Standalone, forward-only sequential write test of the selected filesystem.
use std::io::{self, Write};
use std::path::Path;
use std::time::{Duration, Instant};

const MIB: usize = 1 << 20;

pub fn measure(directory: &Path, gib: u64) -> io::Result<()> {
    let bytes = gib
        .checked_mul(1 << 30)
        .ok_or_else(|| io::Error::other("Calibration size overflow"))?;
    let available = fs2::available_space(directory)?;
    if bytes > available {
        return Err(io::Error::other(format!(
            "Requested {gib} GiB but only {:.2} GiB is available",
            available as f64 / (1u64 << 30) as f64
        )));
    }
    let mut file = tempfile::tempfile_in(directory)?;
    let mut block = vec![0u8; MIB];
    getrandom::fill(&mut block).map_err(|e| io::Error::other(e.to_string()))?;
    let quarter = bytes / 4;
    println!("Sequential volume test: {gib} GiB, 1 MiB buffered writes, one data sync per quarter");
    let mut elapsed = [Duration::ZERO; 4];
    let mut written = 0u64;
    for (i, duration) in elapsed.iter_mut().enumerate() {
        let start = Instant::now();
        for _ in 0..quarter / MIB as u64 {
            // Make every page distinct without timing random data generation.
            for offset in (0..block.len()).step_by(4096) {
                block[offset..offset + 8].copy_from_slice(&(written + offset as u64).to_le_bytes());
            }
            file.write_all(&block)?;
            written += MIB as u64;
        }
        file.sync_data()?;
        *duration = start.elapsed();
        println!(
            "Quarter {}: {:.2} MiB/s through sync ({:.2} s)",
            i + 1,
            quarter as f64 / MIB as f64 / duration.as_secs_f64(),
            duration.as_secs_f64()
        );
    }
    let total: Duration = elapsed.iter().sum();
    let tail: Duration = elapsed[1..].iter().sum();
    let rate = ((bytes - quarter) as f64 / tail.as_secs_f64()) as u64;
    println!(
        "Full pass: {written} bytes in {:.2} s, {:.2} MiB/s through sync",
        total.as_secs_f64(),
        written as f64 / MIB as f64 / total.as_secs_f64()
    );
    println!(
        "Final three quarters: {:.2} MiB/s ({:.3} GB/s) through sync over {:.2} s",
        rate as f64 / MIB as f64,
        rate as f64 / 1e9,
        tail.as_secs_f64()
    );
    let mb_s = (rate as f64 / 1_048_576.0).round() as u64;
    if tail < Duration::from_secs(30)
        || elapsed[1..].iter().max().unwrap().as_secs_f64()
            > elapsed[1..].iter().min().unwrap().as_secs_f64() * 1.20
    {
        println!(
            "No sustained rate suggested. The last three quarters must span at least 30 s and their fastest and slowest rates must be within 20%. Repeat at the expected free space and workload."
        );
    } else if mb_s == 0 {
        println!("Measured rate rounds to 0 MiB/s. Leave sustained_write_mib_s unset.");
    } else {
        println!("logging: (sustained_write_mib_s: {mb_s})");
    }
    Ok(())
}
