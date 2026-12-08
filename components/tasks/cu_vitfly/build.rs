use std::{env, fs, io, path::PathBuf};

const MODEL: &str = "vitfly-vitlstm-f32.safetensors";

fn main() -> io::Result<()> {
    let local = PathBuf::from("weights").join(MODEL);
    let destination = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join(MODEL);
    println!("cargo:rerun-if-changed=build.rs");
    if local.is_file() {
        println!("cargo:rerun-if-changed={}", local.display());
        fs::copy(local, destination)?;
    } else {
        cu_asset_cache::ensure_asset(
            &format!("https://cdn.copper-robotics.com/models/{MODEL}"),
            &destination,
            Some(14_264_732),
        )?;
    }
    Ok(())
}
