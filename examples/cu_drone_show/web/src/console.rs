use crate::{
    COUNT, CuBevyMonFocus, CuBevyMonPanel, CuBevyMonSurface, Cue,
    radio::{self, Mask, Request, Status},
    terminal::CuBevyMonTerminal,
};
use bevy::{prelude::*, ui::UiGlobalTransform};
#[path = "../../src/console/actions.rs"]
mod actions;
#[path = "../../src/console/ui.rs"]
mod ui;

pub const FONT_SIZE: u32 = 13;

#[derive(Resource, Default)]
pub struct Console {
    pub status: Status,
    received: Option<()>,
    pub pending: Request,
    selected: Mask,
    message: &'static str,
    targets: ui::Targets,
}

impl Console {
    fn linked(&self) -> bool {
        true
    }
}

fn switch(focus: &mut CuBevyMonFocus) {
    focus.0 = match focus.0 {
        CuBevyMonSurface::Monitor => CuBevyMonSurface::Sim,
        CuBevyMonSurface::Sim => CuBevyMonSurface::Monitor,
    };
}

pub fn input(
    mut console: ResMut<Console>,
    mut focus: ResMut<CuBevyMonFocus>,
    keys: Res<ButtonInput<KeyCode>>,
    buttons: Res<ButtonInput<MouseButton>>,
    window: Single<&Window>,
    panel: Single<(&ComputedNode, &UiGlobalTransform), With<CuBevyMonPanel>>,
    terminal: Res<CuBevyMonTerminal>,
) {
    if keys.just_pressed(KeyCode::Tab) {
        switch(&mut focus);
    }
    if focus.0 == CuBevyMonSurface::Sim {
        return;
    }
    if buttons.just_pressed(MouseButton::Left)
        && let Some((col, row)) = terminal.cell_at(&window, panel.0, panel.1)
        && console.click(col, row)
    {
        switch(&mut focus);
    }
    for key in keys.get_just_pressed() {
        match key {
            KeyCode::KeyQ | KeyCode::Escape => switch(&mut focus),
            KeyCode::KeyC => {
                console.selected = Mask::default();
                console.message = "";
            }
            KeyCode::Enter => console.enter(),
            KeyCode::KeyA => console.playback('a'),
            KeyCode::KeyS => console.playback('s'),
            KeyCode::KeyH => console.playback('h'),
            KeyCode::KeyD => console.playback('d'),
            KeyCode::KeyR => console.playback('r'),
            _ => {}
        }
    }
}

pub fn draw(
    mut console: ResMut<Console>,
    mut terminal: ResMut<CuBevyMonTerminal>,
    panel: Single<(&ComputedNode, &ImageNode), With<CuBevyMonPanel>>,
    mut images: ResMut<Assets<Image>>,
    mut last: Local<Option<(u64, Vec2, u32)>>,
    window: Single<&Window>,
) -> Result {
    let (node, texture) = *panel;
    let size = node.size();
    let font_size = (FONT_SIZE as f32 * window.scale_factor())
        .round()
        .clamp(10., 48.) as u32;
    let state = Some((console.status.frame, size, font_size));
    if size.min_element() < 1. || *last == state {
        return Ok(());
    }
    *last = state;
    console.received = Some(());
    // Three cells per drone plus six for the row labels and borders.
    terminal.resize(size, UVec2::new(66, 16), font_size);
    terminal.draw(|frame| console.draw(frame))?;
    if let Some(mut image) = images.get_mut(&texture.image) {
        terminal.update_image(&mut image);
    }
    Ok(())
}
