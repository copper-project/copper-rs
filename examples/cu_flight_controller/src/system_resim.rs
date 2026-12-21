extern crate alloc;
mod autonomy_bridge;
mod compute_tasks;
mod messages;
mod sim_support;
mod tasks;
use cu29::distributed_replay::DistributedReplayPlan;
use cu29::prelude::*;
use cu29::remote_debug::{RemoteDebugPaths, RemoteDebugZenohServer, SystemScene, SystemView};
use std::path::Path;

mod compute {
    use cu29::prelude::*;
    pub mod tasks {
        pub use crate::compute_tasks::*;
    }
    #[copper_runtime(
        config = "flight_controller.ron",
        subsystem = "compute",
        sim_mode = true,
        ignore_resources = true
    )]
    struct Companion {}
    pub(super) type Replay = Companion;

    pub(super) fn callback(
        cl: &default::CuList,
        _: RobotClock,
        _: RobotClockMock,
    ) -> Box<dyn for<'a> FnMut(default::SimStep<'a>) -> SimOverride + '_> {
        Box::new(move |step| default::recorded_debug_replay_step(step, cl))
    }
}

#[copper_runtime(
    config = "flight_controller.ron",
    subsystem = "mcu",
    sim_mode = true,
    ignore_resources = true
)]
struct Flight {}

fn callback(
    cl: &default::CuList,
    _: RobotClock,
    _: RobotClockMock,
) -> Box<dyn for<'a> FnMut(default::SimStep<'a>) -> SimOverride + '_> {
    Box::new(move |step| default::recorded_debug_replay_step(step, cl))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("logs");
    for name in ["flight_controller_sim.copper", "flight_compute_sim.copper"] {
        cu29::replay::ensure_log_family_exists(&root.join(name))
            .map_err(|err| format!("{err}. Run `just record` first."))?;
    }
    let root = root.canonicalize()?;
    let mut server =
        RemoteDebugZenohServer::<Flight, _, _, _, NoopSectionStorage, NoopLogger, _>::new(
            RemoteDebugPaths::new("copper/examples/cu_flight_controller/system/debug/v1"),
            |_| Err("Open this recording with distributed.open".into()),
            callback,
            cu29::simulation::recorded_copperlist_timestamp,
        )?
        .with_local_replay::<Flight, _, _, _, NoopSectionStorage, NoopLogger, _>(
            |participant, _| {
                let (clock, mock) = RobotClock::mock();
                let app = Flight::builder()
                    .with_clock(clock.clone())
                    .with_instance_id(participant.instance_id)
                    .with_sim_callback(&mut |_| SimOverride::ExecuteByRuntime)
                    .build()?
                    .into_inner();
                Ok((app, clock, mock))
            },
            callback,
            cu29::simulation::recorded_copperlist_timestamp,
        )?
        .with_local_replay::<compute::Replay, _, _, _, NoopSectionStorage, NoopLogger, _>(
            |participant, _| {
                let (clock, mock) = RobotClock::mock();
                let app = compute::Replay::builder()
                    .with_clock(clock.clone())
                    .with_instance_id(participant.instance_id)
                    .with_sim_callback(&mut |_| SimOverride::ExecuteByRuntime)
                    .build()?
                    .into_inner();
                Ok((app, clock, mock))
            },
            compute::callback,
            cu29::simulation::recorded_copperlist_timestamp,
        )?
        .with_distributed_log_root(&root)
        .with_distributed_replay(move |dir| {
            if dir.canonicalize().ok().as_ref() != Some(&root) {
                return Err("Expected the simulation logs directory".into());
            }
            DistributedReplayPlan::builder("flight_controller.ron")?
                .discover_logs([
                    root.join("flight_controller_sim.copper"),
                    root.join("flight_compute_sim.copper"),
                ])?
                .register_debug::<Flight>(Flight::subsystem().id().expect("configured subsystem"))?
                .register_debug::<compute::Replay>(
                    compute::Replay::subsystem()
                        .id()
                        .expect("configured subsystem"),
                )
        })
        .with_system_view(SystemView::spatial_3d("airframe", "Airframe"), airframe)?;
    server.serve_until_stopped()?;
    Ok(())
}

use cu_rerun::rerun;
type Point = [f32; 3];
type Tint = [u8; 3];

/// Illustrative airframe in millimetres. Each independently selectable assembly
/// is a single indexed triangle mesh, including its connectors and fasteners.
#[derive(Default)]
struct Part {
    vertices: Vec<Point>,
    triangles: Vec<[u32; 3]>,
    colors: Vec<Tint>,
}
impl Part {
    fn prism(&mut self, center: Point, ring: &[[f32; 2]], height: f32, angle: f32, color: Tint) {
        let base = self.vertices.len() as u32;
        let n = ring.len() as u32;
        let (sin, cos) = angle.sin_cos();
        for z in [-height / 2., height / 2.] {
            for &[x, y] in ring {
                self.vertices.push([
                    center[0] + cos * x - sin * y,
                    center[1] + sin * x + cos * y,
                    center[2] + z,
                ]);
                self.colors.push(color);
            }
        }
        for i in 0..n {
            let a = base + i;
            let b = base + (i + 1) % n;
            self.triangles.extend([[a, b, b + n], [a, b + n, a + n]]);
            if i > 0 && i + 1 < n {
                self.triangles
                    .extend([[base, b, a], [base + n, a + n, b + n]]);
            }
        }
    }
    fn plate(&mut self, center: Point, size: Point, angle: f32, color: Tint) {
        let [x, y, h] = [size[0] / 2., size[1] / 2., size[2]];
        let r = 2f32.min(x * 0.3).min(y * 0.3);
        self.prism(
            center,
            &[
                [-x + r, -y],
                [x - r, -y],
                [x, -y + r],
                [x, y - r],
                [x - r, y],
                [-x + r, y],
                [-x, y - r],
                [-x, -y + r],
            ],
            h,
            angle,
            color,
        );
    }
    fn cylinder(&mut self, center: Point, r: f32, h: f32, color: Tint) {
        let ring: Vec<_> = (0..24)
            .map(|i| {
                let a = i as f32 * std::f32::consts::TAU / 24.;
                [r * a.cos(), r * a.sin()]
            })
            .collect();
        self.prism(center, &ring, h, 0., color);
    }
    fn mesh(self) -> rerun::Mesh3D {
        // Present the mounting deck at an incline for the overview.
        let (sin, cos) = 0.72_f32.sin_cos();
        rerun::Mesh3D::new(
            self.vertices
                .into_iter()
                .map(|[x, y, z]| [x, y * cos - z * sin, y * sin + z * cos]),
        )
        .with_triangle_indices(self.triangles)
        .with_vertex_colors(self.colors)
    }
}

fn airframe(scene: &mut SystemScene) -> CuResult<()> {
    let mut chassis = Part::default();
    let carbon = [55, 59, 69];
    let alloy = [165, 171, 185];
    let black = [26, 29, 36];
    chassis.plate([0., 0., 0.], [58., 132., 5.], 0., carbon);
    for x in [-98f32, 98.] {
        for y in [-92f32, 92.] {
            let a = y.atan2(x);
            chassis.plate([x / 2., y / 2., -3.], [146., 16., 7.], a, carbon);
            chassis.plate([x * 0.65, y * 0.65, 1.], [47., 3., 1.], a, alloy);
            chassis.cylinder([x, y, 0.], 16., 7., black);
            chassis.cylinder([x, y, 10.], 13., 16., alloy);
            chassis.cylinder([x, y, 12.], 14., 8., carbon);
            for i in 0..3 {
                let theta = a + i as f32 * std::f32::consts::TAU / 3.;
                chassis.prism(
                    [x, y, 21.],
                    &[[3., -4.], [67., -3.], [69., 2.], [58., 6.], [12., 8.]],
                    2.,
                    theta,
                    if y > 0. {
                        [165, 167, 183]
                    } else {
                        [91, 97, 117]
                    },
                );
            }
            chassis.cylinder([x, y, 23.], 6., 7., black);
            chassis.cylinder([x, y, 27.], 3., 2., alloy);
        }
    }
    let mut fc = Part::default();
    let mut computer = Part::default();
    for (board, y, w, d, tint) in [
        (&mut fc, 26., 44., 44., [104, 83, 196]),
        (&mut computer, -31., 52., 56., [56, 135, 83]),
    ] {
        board.plate([0., y, 12.], [w, d, 3.], 0., tint);
        for side in [-1., 1.] {
            for end in [-1., 1.] {
                let x = side * (w / 2. - 4.);
                let b = y + end * (d / 2. - 4.);
                board.cylinder([x, b, 7.], 2.5, 10., black);
                board.cylinder([x, b, 14.], 2., 2., alloy);
            }
            for j in -5..=5 {
                board.plate(
                    [side * (w / 2. - 4.), y + 2.5 * j as f32, 14.],
                    [4., 1.5, 2.],
                    0.,
                    alloy,
                );
            }
        }
    }
    fc.plate([0., 26., 15.], [16., 16., 3.], 0.78, black);
    fc.plate([0., 46., 16.], [13., 7., 5.], 0., alloy);
    fc.plate([0., 9., 16.], [21., 5., 4.], 0., black);
    computer.plate([0., -28., 16.], [29., 30., 5.], 0., black);
    for i in -4..=4 {
        computer.plate([i as f32 * 3., -28., 21.], [1.5, 29., 6.], 0., alloy);
    }
    for x in [-10., 10.] {
        computer.plate([x, -55., 17.], [15., 11., 7.], 0., alloy);
    }
    scene.log("", &rerun::ViewCoordinates::RIGHT_HAND_Z_UP())?;
    scene.log("frame", &chassis.mesh())?;
    scene.part(
        Flight::subsystem().id().expect("configured subsystem"),
        "flight_controller",
        &fc.mesh(),
    )?;
    scene.part(
        compute::Replay::subsystem()
            .id()
            .expect("configured subsystem"),
        "companion",
        &computer.mesh(),
    )
}
