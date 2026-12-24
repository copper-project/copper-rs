//! Fullscreen Ratatui backend for Bevy. Adapted from soft_ratatui 0.2.0
//! by gold-silver-copper (Apache-2.0). Copper uses only TrueType and RGBA.
use bevy::math::{UVec2, Vec2};
use image::{Rgba, RgbaImage, imageops};
use ratatui::{
    backend::{Backend, ClearType, WindowSize},
    buffer::{Cell, CellWidth},
    layout::{Position, Size},
    style::{Color, Modifier},
};
use rusttype::{Font, Scale, point};
use std::convert::Infallible;

const BACKGROUND: Rgba<u8> = Rgba([10, 15, 22, 255]);

pub(crate) struct Raster {
    fonts: [Font<'static>; 3],
    scale: Scale,
    pub cell: UVec2,
    pub margin: UVec2,
    pub grid: UVec2,
    pub pixels: RgbaImage,
    cursor: Position,
    visible: bool,
}

impl Raster {
    pub fn new(fonts: [Font<'static>; 3], height: u32) -> Self {
        // The monitor can draw once before Bevy computes the first panel size.
        let grid = UVec2::new(100, 50);
        let (scale, cell) = Self::metrics(&fonts[0], height);
        let size = cell * grid;
        Self {
            fonts,
            scale,
            cell,
            grid,
            margin: UVec2::ZERO,
            pixels: RgbaImage::from_pixel(size.x, size.y, BACKGROUND),
            cursor: Position::ORIGIN,
            visible: false,
        }
    }

    fn metrics(font: &Font<'_>, height: u32) -> (Scale, UVec2) {
        let mut scale = Scale::uniform(height as f32);
        let advance = font.glyph('M').scaled(scale).h_metrics().advance_width;
        // Align box and block glyphs to the integer cell boundaries.
        scale.x *= advance.ceil() / advance;
        (scale, UVec2::new(advance.ceil() as u32, height))
    }

    pub fn resize(&mut self, panel: Vec2, minimum: UVec2, height: u32) -> bool {
        let height = height.max(8);
        let changed = height != self.cell.y;
        if changed {
            (self.scale, self.cell) = Self::metrics(&self.fonts[0], height);
        }
        let scale = ((minimum * self.cell).as_vec2() / panel)
            .max_element()
            .max(1.);
        let size = (panel * scale).round().as_uvec2().max(self.cell);
        if !changed && self.pixels.dimensions() == size.into() {
            return false;
        }
        self.grid = size / self.cell;
        self.margin = (size - self.grid * self.cell) / 2;
        self.pixels = RgbaImage::from_pixel(size.x, size.y, BACKGROUND);
        true
    }

    fn origin(&self, x: u16, y: u16) -> UVec2 {
        self.margin + self.cell * UVec2::new(x.into(), y.into())
    }

    fn fill(&mut self, origin: UVec2, size: UVec2, color: Rgba<u8>) {
        for y in origin.y..origin.y + size.y {
            let start = (y * self.pixels.width() + origin.x) as usize;
            self.pixels.as_chunks_mut::<4>().0[start..start + size.x as usize].fill(color.0);
        }
    }

    fn draw_cell(&mut self, x: u16, y: u16, cell: &Cell) {
        let origin = self.origin(x, y);
        let columns = u32::from(cell.cell_width().max(1)).min(self.grid.x - u32::from(x));
        let size = self.cell * UVec2::new(columns, 1);
        let style = cell.modifier;
        let mut fg = color(cell.fg, Rgba([221, 221, 221, 255]));
        let mut bg = color(cell.bg, BACKGROUND);
        if style.contains(Modifier::REVERSED) {
            std::mem::swap(&mut fg, &mut bg);
        }
        if style.contains(Modifier::DIM) {
            for channel in &mut fg.0[..3] {
                *channel = (u16::from(*channel) * 77 / 255) as u8;
            }
        }
        self.fill(origin, size, bg);
        if style.contains(Modifier::HIDDEN) {
            return;
        }
        let font = if style.contains(Modifier::ITALIC) {
            &self.fonts[2]
        } else if style.contains(Modifier::BOLD) {
            &self.fonts[1]
        } else {
            &self.fonts[0]
        };
        let symbol = cell.symbol();
        if columns > 1
            && let Some(bitmap) = bitmap(font, symbol, size)
        {
            imageops::overlay(&mut self.pixels, &bitmap, origin.x.into(), origin.y.into());
        } else if symbol != " " {
            let baseline = point(
                origin.x as f32,
                origin.y as f32 + font.v_metrics(self.scale).ascent,
            );
            let solid = matches!(symbol.chars().next(), Some('▀'..='▐' | '▔'..='▟'));
            for glyph in font.layout(symbol, self.scale, baseline) {
                let Some(bounds) = glyph.pixel_bounding_box() else {
                    continue;
                };
                glyph.draw(|dx, dy, coverage| {
                    let x = (bounds.min.x + dx as i32) as u32;
                    let y = (bounds.min.y + dy as i32) as u32;
                    if !(origin.x..origin.x + size.x).contains(&x)
                        || !(origin.y..origin.y + size.y).contains(&y)
                    {
                        return;
                    }
                    let alpha = if solid && coverage > 0. {
                        255
                    } else {
                        (coverage * 255.).round() as u16
                    };
                    let pixel = self.pixels.get_pixel_mut(x, y);
                    for (out, ink) in pixel.0.iter_mut().zip(fg.0) {
                        *out = ((u16::from(ink) * alpha + u16::from(*out) * (255 - alpha)) / 255)
                            as u8;
                    }
                });
            }
        }
        for (flag, offset) in [
            (Modifier::UNDERLINED, size.y - 1),
            (Modifier::CROSSED_OUT, size.y / 2),
        ] {
            if style.contains(flag) {
                self.fill(origin + UVec2::new(0, offset), UVec2::new(size.x, 1), fg);
            }
        }
    }

    // Invert only the uploaded copy so moving the cursor leaves no stale pixels.
    pub fn copy_to(&self, data: &mut [u8]) {
        data.copy_from_slice(&self.pixels);
        let Position { x, y } = self.cursor;
        if !self.visible || x as u32 >= self.grid.x || y as u32 >= self.grid.y {
            return;
        }
        let pos = self.origin(x, y);
        for y in pos.y..pos.y + self.cell.y {
            let start = (y * self.pixels.width() + pos.x) as usize;
            for pixel in &mut data.as_chunks_mut::<4>().0[start..start + self.cell.x as usize] {
                for channel in &mut pixel[..3] {
                    *channel = 255 - *channel;
                }
            }
        }
    }
}

fn bitmap(font: &Font<'_>, symbol: &str, size: UVec2) -> Option<RgbaImage> {
    let Font::Ref(face) = font else { return None };
    let glyph = face.glyph_index(symbol.chars().next()?)?;
    let strike = face.glyph_raster_image(glyph, size.y as u16)?;
    Some(
        image::load_from_memory_with_format(strike.data, image::ImageFormat::Png)
            .ok()?
            .resize_exact(size.x, size.y, imageops::FilterType::Triangle)
            .into_rgba8(),
    )
}

impl Backend for Raster {
    type Error = Infallible;

    fn draw<'a, I>(&mut self, cells: I) -> Result<(), Self::Error>
    where
        I: Iterator<Item = (u16, u16, &'a Cell)>,
    {
        for (x, y, cell) in cells {
            self.draw_cell(x, y, cell);
        }
        Ok(())
    }

    fn size(&self) -> Result<Size, Self::Error> {
        Ok(Size::new(self.grid.x as u16, self.grid.y as u16))
    }

    fn window_size(&mut self) -> Result<WindowSize, Self::Error> {
        Ok(WindowSize {
            columns_rows: self.size()?,
            pixels: Size::new(self.pixels.width() as u16, self.pixels.height() as u16),
        })
    }

    fn clear(&mut self) -> Result<(), Self::Error> {
        self.pixels.as_chunks_mut::<4>().0.fill(BACKGROUND.0);
        Ok(())
    }

    fn clear_region(&mut self, kind: ClearType) -> Result<(), Self::Error> {
        let Position { x, y } = self.cursor;
        let size = self.size()?;
        for row in 0..size.height {
            let (start, end) = match kind {
                ClearType::All => return self.clear(),
                ClearType::BeforeCursor if row < y => (0, size.width),
                ClearType::BeforeCursor if row == y => (0, x),
                ClearType::AfterCursor if row > y => (0, size.width),
                ClearType::AfterCursor if row == y => (x.saturating_add(1), size.width),
                ClearType::CurrentLine if row == y => (0, size.width),
                ClearType::UntilNewLine if row == y => (x, size.width),
                _ => continue,
            };
            if start < end {
                self.fill(
                    self.origin(start, row),
                    self.cell * UVec2::new(u32::from(end.min(size.width) - start), 1),
                    BACKGROUND,
                );
            }
        }
        Ok(())
    }

    fn hide_cursor(&mut self) -> Result<(), Self::Error> {
        self.visible = false;
        Ok(())
    }
    fn show_cursor(&mut self) -> Result<(), Self::Error> {
        self.visible = true;
        Ok(())
    }
    fn get_cursor_position(&mut self) -> Result<Position, Self::Error> {
        Ok(self.cursor)
    }
    fn set_cursor_position<P: Into<Position>>(&mut self, pos: P) -> Result<(), Self::Error> {
        self.cursor = pos.into();
        Ok(())
    }
    fn flush(&mut self) -> Result<(), Self::Error> {
        Ok(())
    }
}

// Match the monitor's ANSI palette and the xterm 256-color cube.
fn color(value: Color, fallback: Rgba<u8>) -> Rgba<u8> {
    use Color::*;
    let [r, g, b] = match value {
        Reset => return fallback,
        Black | Indexed(0) => [0, 0, 0],
        Red | Indexed(1) => [204, 4, 3],
        Green | Indexed(2) => [25, 203, 0],
        Yellow | Indexed(3) => [206, 203, 0],
        Blue | Indexed(4) => [13, 115, 204],
        Magenta | Indexed(5) => [203, 30, 209],
        Cyan | Indexed(6) => [13, 205, 205],
        Gray | Indexed(7) => [221, 221, 221],
        DarkGray | Indexed(8) => [118, 118, 118],
        LightRed | Indexed(9) => [242, 32, 31],
        LightGreen | Indexed(10) => [35, 253, 0],
        LightYellow | Indexed(11) => [255, 253, 0],
        LightBlue | Indexed(12) => [26, 143, 255],
        LightMagenta | Indexed(13) => [253, 40, 255],
        LightCyan | Indexed(14) => [20, 255, 255],
        White | Indexed(15) => [255; 3],
        Indexed(i @ 16..=231) => {
            let n = i - 16;
            [n / 36, n / 6 % 6, n % 6].map(|c| if c == 0 { 0 } else { 55 + 40 * c })
        }
        Indexed(i) => [8 + (i - 232) * 10; 3],
        Rgb(r, g, b) => [r, g, b],
    };
    Rgba([r, g, b, 255])
}
