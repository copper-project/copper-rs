use std::path::Path;
fn main() {
    cu29_build::setup();

    println!("cargo::rustc-check-cfg=cfg(cu_optimize_setup)");
    println!("cargo::rustc-check-cfg=cfg(cu_optimize_scheduler)");
    if rustversion::cfg!(since(1.101)) {
        let level = std::env::var("OPT_LEVEL").expect("Cargo must provide OPT_LEVEL");
        if level != "0" {
            println!("cargo::rustc-cfg=cu_optimize_setup");
        }
        if matches!(level.as_str(), "s" | "z") {
            println!("cargo::rustc-cfg=cu_optimize_scheduler");
        }
    }

    println!("cargo:rustc-check-cfg=cfg(has_nvidia_gpu)");
    if Path::new("/proc/driver/nvidia/gpus").exists() {
        println!("cargo:rustc-cfg=has_nvidia_gpu");
    }
}
