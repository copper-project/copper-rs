#[path = "../bake.rs"]
mod bake;

fn main() {
    cu29_build::setup();
    for file in [
        "multi_copper.ron",
        "copperconfig.ron",
        "ground.ron",
        "logging.ron.in",
    ] {
        println!("cargo:rerun-if-changed=../{file}");
    }
    // Copper's fixed-capacity inbound message batches need room on the Wasm stack.
    println!("cargo:rustc-link-arg=-zstack-size=16777216");
    bake::bake("../assets/cheetah/loop.svg");
}
