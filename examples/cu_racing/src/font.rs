use bevy::prelude::*;
#[derive(Resource)]
pub(crate) struct HudFont(pub(crate) Handle<Font>);

pub(crate) fn load_hud_font(mut commands: Commands, mut fonts: ResMut<Assets<Font>>) {
    let font = fonts.add(Font::from_bytes(
        include_bytes!(
            "../../../components/libs/cu_bevy_terminal/assets/fonts/CopperMono-SemiBold.ttf"
        )
        .to_vec(),
    ));
    commands.insert_resource(HudFont(font));
}
