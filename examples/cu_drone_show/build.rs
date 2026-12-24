mod bake;

fn main() {
    cu29_build::setup();
    for config in [
        "multi_copper.ron",
        "copperconfig.ron",
        "ground.ron",
        "logging.ron.in",
    ] {
        println!("cargo:rerun-if-changed={config}");
    }
    bake::bake("assets/cheetah/loop.svg");
}
