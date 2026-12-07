include!("sim.rs");

#[cfg(not(feature = "sim"))]
fn main() {
    run_bevymon();
}
