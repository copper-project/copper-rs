use crate::backend::Raster;
use bevy::prelude::{ComputedNode, Image, Resource, Result, UVec2, Vec2, Window};
use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
use bevy::ui::UiGlobalTransform;
use ratatui::Terminal;
use rusttype::Font;

const DEFAULT_FONT_SIZE_PX: u32 = 24;

const FONT_REGULAR: &[u8] = include_bytes!("../assets/fonts/CopperMono-Light.ttf");
const FONT_BOLD: &[u8] = include_bytes!("../assets/fonts/CopperMono-SemiBold.ttf");
const FONT_ITALIC: &[u8] = include_bytes!("../assets/fonts/CopperMono-LightItalic.ttf");

#[derive(Resource, Clone, Debug)]
pub struct CuBevyMonFontOptions {
    pub size_px: u32,
}

impl CuBevyMonFontOptions {
    pub fn new(size_px: u32) -> Self {
        Self { size_px }
    }

    fn clamped_size_px(&self) -> u32 {
        self.size_px.max(8)
    }
}

impl Default for CuBevyMonFontOptions {
    fn default() -> Self {
        Self::new(DEFAULT_FONT_SIZE_PX)
    }
}

#[derive(Resource)]
pub struct CuBevyMonTerminal {
    terminal: Terminal<Raster>,
}

impl CuBevyMonTerminal {
    /// Draw an application frame with the same Ratatui widgets as a native TUI.
    pub fn draw(&mut self, render: impl FnOnce(&mut ratatui::Frame)) -> Result {
        self.terminal.draw(render)?;
        Ok(())
    }

    /// Fit whole cells. Scale down the image only when the minimum grid cannot fit.
    pub fn resize(&mut self, panel: Vec2, minimum: UVec2, font_size: u32) {
        if panel.min_element() <= 1.0 {
            return;
        }
        if self
            .terminal
            .backend_mut()
            .resize(panel, minimum, font_size)
        {
            // Ratatui also needs a fresh diff if only the font or margins changed.
            let Ok(()) = self.terminal.clear();
        }
    }

    fn texture_size(&self) -> UVec2 {
        self.terminal.backend().pixels.dimensions().into()
    }

    /// Exclude the fractional cell margins when picking a terminal cell.
    pub fn cell_at(
        &self,
        window: &Window,
        node: &ComputedNode,
        transform: &UiGlobalTransform,
    ) -> Option<(u16, u16)> {
        let point = crate::focus::local_cursor_position(window, node, transform)?;
        self.cell_at_pixel(point / node.size() * self.texture_size().as_vec2())
    }

    fn cell_at_pixel(&self, point: Vec2) -> Option<(u16, u16)> {
        let backend = self.terminal.backend();
        let local = point - backend.margin.as_vec2();
        if local.min_element() < 0. {
            return None;
        }
        let cell = local.as_uvec2() / backend.cell;
        cell.cmplt(backend.grid)
            .all()
            .then_some((cell.x as u16, cell.y as u16))
    }

    pub fn image(&self) -> Image {
        let mut image = Image::default();
        self.update_image(&mut image);
        image
    }

    /// Keep the grid pixel-aligned by padding the texture to the panel size.
    pub fn update_image(&self, image: &mut Image) {
        let size = self.texture_size();
        if image.size() != size
            || image.texture_descriptor.format != TextureFormat::Rgba8UnormSrgb
            || image.data.is_none()
        {
            *image = Image::new_fill(
                Extent3d {
                    width: size.x,
                    height: size.y,
                    depth_or_array_layers: 1,
                },
                TextureDimension::D2,
                &[0; 4],
                TextureFormat::Rgba8UnormSrgb,
                Default::default(),
            );
        }
        self.terminal
            .backend()
            .copy_to(image.data.as_mut().unwrap());
    }

    pub fn from_options(options: &CuBevyMonFontOptions) -> Result<Self> {
        let fonts = [
            load_font(FONT_REGULAR, "CopperMono-Light.ttf")?,
            load_font(FONT_BOLD, "CopperMono-SemiBold.ttf")?,
            load_font(FONT_ITALIC, "CopperMono-LightItalic.ttf")?,
        ];
        let backend = Raster::new(fonts, options.clamped_size_px());
        Ok(Self {
            terminal: Terminal::new(backend)?,
        })
    }
}

fn load_font(bytes: &'static [u8], label: &str) -> Result<Font<'static>> {
    Font::try_from_bytes(bytes).ok_or_else(|| {
        std::io::Error::other(format!("failed to load bundled terminal font {label}")).into()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use ratatui::style::{Color, Stylize};

    #[test]
    fn mascot_occupies_two_cells_across_redraws() {
        for size in [13, 24] {
            let mut term =
                CuBevyMonTerminal::from_options(&CuBevyMonFontOptions::new(size)).unwrap();
            term.resize(Vec2::new(120., 48.), UVec2::ONE, size);
            term.draw(|frame| frame.render_widget("😼 ".bg(Color::Blue), frame.area()))
                .unwrap();
            let before = term.image();
            term.terminal.clear().unwrap();
            term.draw(|frame| frame.render_widget("😼 ".bg(Color::Blue), frame.area()))
                .unwrap();
            assert_eq!(before.data, term.image().data);
            let backend = term.terminal.backend();
            let width = backend.cell.x;
            for col in 0..3 {
                let has_gold = (col * width..(col + 1) * width).any(|x| {
                    (0..backend.cell.y).any(|y| {
                        let [r, g, b, _] = backend
                            .pixels
                            .get_pixel(x + backend.margin.x, y + backend.margin.y)
                            .0;
                        r > 180 && g > 100 && b < 130
                    })
                });
                assert_eq!(has_gold, col < 2);
            }
        }
    }

    #[test]
    fn clearing_a_selection_repaints_the_same_cells_as_a_fresh_frame() {
        let mut term = CuBevyMonTerminal::from_options(&CuBevyMonFontOptions::new(13)).unwrap();
        term.resize(Vec2::new(120., 48.), UVec2::ONE, 13);
        let draw = |frame: &mut ratatui::Frame| frame.render_widget(" ✣♛", frame.area());
        term.draw(draw).unwrap();
        let before = term.image();
        term.draw(|frame| frame.render_widget("▸✣♛".yellow(), frame.area()))
            .unwrap();
        assert_ne!(before.data, term.image().data);
        term.draw(draw).unwrap();
        assert_eq!(before.data, term.image().data);
        term.resize(Vec2::new(120., 48.), UVec2::ONE, 24);
        term.draw(draw).unwrap();
        assert_ne!(before.data, term.image().data);
        term.resize(Vec2::new(120., 48.), UVec2::ONE, 13);
        term.draw(draw).unwrap();
        assert_eq!(before.data, term.image().data);
    }

    #[test]
    fn selection_and_leader_symbols_are_available_in_all_faces() {
        for bytes in [FONT_REGULAR, FONT_BOLD, FONT_ITALIC] {
            let font = Font::try_from_bytes(bytes).unwrap();
            for ch in "✣♛○▸😼".chars() {
                assert_ne!(font.glyph(ch).id().0, 0, "{ch}");
            }
        }
    }

    #[test]
    fn pixel_margins_and_clicks_follow_the_same_grid() {
        let mut term = CuBevyMonTerminal::from_options(&CuBevyMonFontOptions::new(13)).unwrap();
        term.resize(Vec2::new(401., 229.), UVec2::new(66, 16), 13);
        let image = term.image();
        assert_eq!(image.size(), UVec2::new(401, 229));
        assert_eq!(term.cell_at_pixel(Vec2::ZERO), None);
        let first = term.terminal.backend().margin.as_vec2();
        assert_eq!(term.cell_at_pixel(first), Some((0, 0)));
        let end = first + (term.terminal.backend().cell * term.terminal.backend().grid).as_vec2();
        assert_eq!(term.cell_at_pixel(end - Vec2::ONE), Some((65, 16)));
        assert_eq!(term.cell_at_pixel(end), None);
        term.resize(Vec2::new(280., 145.), UVec2::new(66, 16), 13);
        let grid = term.terminal.backend().grid;
        assert!(grid.x >= 66 && grid.y >= 16);
        let last = term.terminal.backend().margin
            + (term.terminal.backend().cell * term.terminal.backend().grid)
            - UVec2::ONE;
        assert_eq!(
            term.cell_at_pixel(last.as_vec2()),
            Some((grid.x as u16 - 1, grid.y as u16 - 1))
        );
    }
}
