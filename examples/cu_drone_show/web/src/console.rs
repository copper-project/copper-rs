use crate::{
    COUNT, CuBevyMonFocus, CuBevyMonPanel, CuBevyMonSurface, Cue, focus,
    radio::{self, Mask, Request, Status},
    terminal::{self, CuBevyMonTerminal},
};
use bevy::{
    prelude::*,
    render::render_resource::{Extent3d, TextureDimension, TextureFormat},
    ui::UiGlobalTransform,
};
#[path = "../../src/console/actions.rs"]
mod actions;
#[path = "../../src/console/ui.rs"]
mod ui;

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
        && let Some(cursor) = focus::local_cursor_position(&window, panel.0, panel.1)
    {
        let area = terminal.backend().buffer().area;
        let cell = cursor / panel.0.size() * Vec2::new(area.width as f32, area.height as f32);
        if console.click(cell.x as u16, cell.y as u16) {
            switch(&mut focus);
        }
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
    let font_size = (14. * window.scale_factor()).round().clamp(10., 48.) as u32;
    let state = Some((console.status.frame, size, font_size));
    if size.min_element() < 1. || *last == state {
        return Ok(());
    }
    if last.is_some_and(|(_, _, old)| old != font_size) || (last.is_none() && font_size != 14) {
        terminal.backend_mut().set_font_size(font_size);
    }
    *last = state;
    console.received = Some(());
    let backend = terminal.backend();
    // Retain the entire cue bar and grid. Stretch only the fractional cell
    // remainder so the rendered rectangle also matches the mouse hit area.
    let minimum = Vec2::new(
        58. * backend.char_width as f32,
        16. * backend.char_height as f32,
    );
    terminal::sync_terminal_to_panel(&mut terminal, size * (minimum / size).max_element().max(1.));
    terminal.draw(|f| {
        use ratatui::style::Color;
        console.draw(f);
        // CopperMono includes the Nerd Font versions of these two symbols.
        for cell in &mut f.buffer_mut().content {
            if cell.bg == Color::Reset {
                cell.bg = Color::Rgb(10, 15, 22);
            }
            match cell.symbol() {
                "✣" => {
                    cell.set_symbol("\u{f069}");
                }
                "♛" => {
                    cell.set_symbol("\u{f01a5}");
                }
                _ => {}
            }
        }
    })?;
    let backend = terminal.backend();
    let mut image = images.get_mut(&texture.image).unwrap();
    if image.width() == backend.get_pixmap_width() as u32
        && image.height() == backend.get_pixmap_height() as u32
        && let Some(data) = image.data.as_mut()
    {
        for (pixel, rgb) in data
            .chunks_exact_mut(4)
            .zip(backend.get_pixmap_data().chunks_exact(3))
        {
            pixel[..3].copy_from_slice(rgb);
        }
        return Ok(());
    }
    *image = Image::new(
        Extent3d {
            width: backend.get_pixmap_width() as u32,
            height: backend.get_pixmap_height() as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        backend.get_pixmap_data_as_rgba(),
        TextureFormat::Rgba8UnormSrgb,
        default(),
    );
    Ok(())
}
