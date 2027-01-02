fn main() {
    cu29_build::setup();
    println!("cargo:rerun-if-changed=copperconfig.ron");
    println!("cargo:rerun-if-changed=race.ron");
    println!("cargo:rerun-if-changed=../missions.ron");
    println!("cargo:rerun-if-changed=../race.ron");
    println!("cargo:rerun-if-changed=../sensors.ron");
    println!("cargo:rerun-if-changed=../vesc.ron");
    println!("cargo:rustc-link-arg=-zstack-size=16777216");
}
