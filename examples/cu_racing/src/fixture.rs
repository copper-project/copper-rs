use crate::car::*;
use avian3d::prelude::*;
use bevy::mesh::MeshPlugin;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;
use std::time::Duration;

#[cfg(test)]
pub(crate) fn fixture() -> (App, Entity) {
    build_fixture(None)
}

#[cfg(test)]
pub(crate) type RoadSetup = fn(Commands, ResMut<Assets<Mesh>>, ResMut<Assets<StandardMaterial>>);

#[cfg(test)]
pub(crate) fn build_fixture(road: Option<RoadSetup>) -> (App, Entity) {
    let (mut app, id) = spawn_fixture(road);
    advance(&mut app, 250);
    (app, id)
}

pub(crate) fn spawn_fixture<M>(road: Option<impl IntoSystem<(), (), M>>) -> (App, Entity) {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        AssetPlugin::default(),
        MeshPlugin,
        simulation,
    ))
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        1. / HZ,
    )));
    let flat_ground = road.is_none();
    if let Some(setup) = road {
        app.init_asset::<StandardMaterial>()
            .add_systems(Startup, setup);
    }
    app.finish();
    app.cleanup();
    if flat_ground {
        app.world_mut().spawn((
            RigidBody::Static,
            Collider::cuboid(200., 1., 200.),
            Transform::from_xyz(0., -0.5, 0.),
        ));
    }
    let id = app.world_mut().spawn(chassis()).id();
    (app, id)
}

pub(crate) fn advance(app: &mut App, ticks: usize) {
    for _ in 0..ticks {
        app.update();
    }
}
