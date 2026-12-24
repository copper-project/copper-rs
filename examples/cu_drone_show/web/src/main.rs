//! Bevy WebGPU front end with in-process preview telemetry.
use bevy::{camera::RenderTarget, prelude::*, render::render_resource::TextureFormat};
use focus::{CuBevyMonFocus, CuBevyMonFocusBorder, CuBevyMonSurface, CuBevyMonSurfaceNode};
use formation::{COUNT, Cue};
use sim::{Body, Fleet};
use split::{CuBevyMonSplitLayoutConfig, CuBevyMonSplitStyle};

#[path = "../../src/assignment.rs"]
mod assignment;
mod console;
#[path = "../../src/formation.rs"]
mod formation;
#[path = "../../src/hologram.rs"]
mod hologram;

#[path = "../../src/status.rs"]
mod radio;
#[path = "../../src/rotors.rs"]
mod rotors;
#[path = "../../src/scene.rs"]
mod scene;
#[path = "../../src/valley.rs"]
mod valley;
#[path = "../../src/viewer.rs"]
mod viewer;

// BevyMon's plugin owns a MonitorUi. Use its underlying surfaces and terminal
// directly so the application can draw the drone show's own Ratatui Frame.
#[path = "../../../../components/monitors/cu_bevymon/src/focus.rs"]
#[allow(dead_code)]
mod focus;
#[path = "../../../../components/monitors/cu_bevymon/src/split.rs"]
#[allow(dead_code)]
mod split;
#[path = "../../../../components/monitors/cu_bevymon/src/terminal.rs"]
mod terminal;

#[path = "../../src/board.rs"]
pub mod board;
mod bus;
#[path = "../../src/consensus.rs"]
mod consensus;
#[path = "../../src/epoch.rs"]
mod epoch;
#[path = "../../src/flight.rs"]
mod flight;
#[path = "../../src/legend.rs"]
mod legend;
#[path = "../../src/link.rs"]
mod link;
#[path = "../../src/peer.rs"]
mod peer;
#[path = "../../src/planning.rs"]
mod planning;
#[path = "../../src/show.rs"]
mod show;
#[path = "../../src/sim.rs"]
mod sim;
#[path = "../../src/traffic.rs"]
mod traffic;
#[path = "../../src/wind.rs"]
mod wind;
use show::Show;

#[derive(Component)]
struct Drone(usize);

#[derive(Component)]
struct CuBevyMonPanel;

#[derive(Resource, Default)]
struct Panel {
    cursor: Option<Vec2>,
    aspect: f32,
}

fn main() {
    let (fleet, network) = epoch::Network::browser(42).expect("start Copper");
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                canvas: Some("#bevy".into()),
                fit_canvas_to_parent: true,
                resolution: (1680, 960).into(),
                ..default()
            }),
            ..default()
        }))
        .insert_non_send(fleet)
        .insert_non_send(network)
        .init_resource::<Show>()
        .insert_resource(Time::<Fixed>::from_hz(flight::HZ as f64))
        .init_resource::<viewer::Orbit>()
        .init_resource::<hologram::Mode>()
        .init_resource::<Panel>()
        .init_resource::<console::Console>()
        .init_resource::<CuBevyMonFocus>()
        .add_systems(Startup, (scene::setup, hologram::setup))
        .add_systems(PostStartup, layout)
        .add_systems(FixedUpdate, (advance, rotors::spin, scene::fall).chain())
        .add_systems(
            Update,
            (
                focus::update_surface_focus_from_click,
                resize_layout,
                panel_geometry,
                console::input,
                show::controls
                    .run_if(|focus: Res<CuBevyMonFocus>| focus.0 == CuBevyMonSurface::Sim),
                legend::update,
                show::place,
                focus::update_surface_focus_borders,
                console::draw,
                viewer::navigate
                    .run_if(|focus: Res<CuBevyMonFocus>| focus.0 == CuBevyMonSurface::Sim),
                viewer::frame,
                scene::detail,
                scene::recolor,
                rotors::animate,
                hologram::project,
            )
                .chain(),
        )
        .run();
}

fn layout(
    mut commands: Commands,
    camera: Single<Entity, With<Camera3d>>,
    mut images: ResMut<Assets<Image>>,
) -> Result {
    let target = images.add(Image::new_target_texture(
        1,
        1,
        TextureFormat::Bgra8UnormSrgb,
        None,
    ));
    commands
        .entity(*camera)
        .insert(RenderTarget::Image(target.into()));
    let ui = commands
        .spawn((
            Camera2d,
            IsDefaultUiCamera,
            Camera {
                order: 1,
                ..default()
            },
        ))
        .id();
    let texture = images.add(Image::default());
    let panels = split::spawn_split_layout(
        &mut commands,
        texture.clone(),
        CuBevyMonSplitLayoutConfig::new(*camera)
            .with_ui_camera(ui)
            .with_style(CuBevyMonSplitStyle {
                sim_panel_percent: 67.,
                monitor_panel_percent: 33.,
                monitor_panel_inset_px: 4.,
                focused_border_color: Color::srgb(0.97, 0.72, 0.35),
                focused_border_width_px: 2.,
                unfocused_border_width_px: 2.,
                ..default()
            }),
    );
    commands
        .entity(panels.monitor_texture)
        .insert(ImageNode::new(texture).with_mode(bevy::ui::widget::NodeImageMode::Stretch));
    commands
        .entity(panels.sim_panel)
        .with_child(legend::panel());
    commands.insert_resource(terminal::CuBevyMonTerminal::from_options(
        &terminal::CuBevyMonFontOptions::new(14),
    )?);
    Ok(())
}

// Keep both panels large enough for the terminal grid on narrow windows.
fn resize_layout(
    window: Single<&Window>,
    mut root: Single<&mut Node, With<split::CuBevyMonSplitRoot>>,
    mut panels: Query<(&CuBevyMonSurfaceNode, &mut Node), Without<split::CuBevyMonSplitRoot>>,
) {
    let stacked = window.width() < 960. && window.height() > 540.;
    let direction = if stacked {
        FlexDirection::Column
    } else {
        FlexDirection::Row
    };
    if root.flex_direction == direction {
        return;
    }
    root.flex_direction = direction;
    root.row_gap = px(8);
    for (surface, mut node) in &mut panels {
        node.min_height = px(0);
        node.height = if stacked { Val::Auto } else { percent(100) };
        node.width = if stacked { percent(100) } else { Val::Auto };
        node.flex_grow = match (stacked, surface.0) {
            (true, _) => 50.,
            (false, CuBevyMonSurface::Sim) => 67.,
            (false, CuBevyMonSurface::Monitor) => 33.,
        };
    }
}

fn panel_geometry(
    window: Single<&Window>,
    surface: Single<
        (&ComputedNode, &bevy::ui::UiGlobalTransform),
        With<split::CuBevyMonSplitSimPanel>,
    >,
    mut panel: ResMut<Panel>,
    mut focus: ResMut<CuBevyMonFocus>,
    buttons: Res<ButtonInput<MouseButton>>,
    scroll: Res<bevy::input::mouse::AccumulatedMouseScroll>,
) {
    let (node, transform) = *surface;
    panel.aspect = node.size().x.max(1.) / node.size().y.max(1.);
    panel.cursor = focus::local_cursor_position(&window, node, transform);
    if panel.cursor.is_some() && (buttons.just_pressed(MouseButton::Right) || scroll.delta.y != 0.)
    {
        focus.0 = CuBevyMonSurface::Sim;
    }
}

fn advance(
    mut commands: Commands,
    mut fleet: NonSendMut<Fleet>,
    mut network: NonSendMut<epoch::Network>,
    mut show: ResMut<Show>,
    mut console: ResMut<console::Console>,
    drones: Query<(Entity, &Drone), Without<scene::Falling>>,
) {
    let period = u64::from(flight::HZ / 10);
    if (fleet.tick + 1).is_multiple_of(period) {
        let request = console.pending;
        if request.disable != radio::Mask::default() {
            fleet.inject_failure(request.disable, &mut show);
            for (entity, drone) in &drones {
                if fleet.controllers[drone.0].is_none() {
                    commands.entity(entity).insert(scene::Falling::default());
                }
            }
        }
        network.request(request.cue);
    }
    show.fly(&mut fleet);
    if let Some(status) = network.receive_status() {
        show.conflict = status.conflict;
        show.matching = usize::from(status.matching);
        if fleet.tick.is_multiple_of(period) {
            console.status = *status;
            console.status.frame = fleet.tick / period;
            console.acknowledge();
        }
    }
}
