//! Fleet grid, cue controls and mouse hit targets for the Teleops console.
use super::{COUNT, Console, radio};
use crate::Cue;
use ratatui::{
    prelude::*,
    widgets::{Block, Paragraph},
};

fn lamp_color([r, g, b]: [u8; 3]) -> Color {
    Color::Rgb(r, g, b)
}

const TOP: Color = Color::Reset;
const BOTTOM: Color = Color::Reset;
const ACTIVE: Color = Color::Rgb(56, 110, 120);
const INACTIVE: Color = Color::Rgb(15, 43, 54);
const GOLD: Color = Color::Rgb(198, 146, 64);
const GREEN: Color = Color::Rgb(25, 203, 0);
const RED: Color = Color::Rgb(242, 32, 31);
const YELLOW: Color = Color::Rgb(206, 203, 0);
const CYAN: Color = Color::Rgb(13, 205, 205);
const FG: Color = Color::Rgb(221, 221, 221);
const DIM: Color = Color::Rgb(118, 118, 118);

fn pill(line: &mut Line<'static>, key: &'static str, label: &'static str, fill: Color) {
    let (key_color, text) = match fill {
        ACTIVE => (Color::Rgb(255, 208, 128), Color::Rgb(245, 246, 247)),
        INACTIVE => (Color::Rgb(255, 208, 128), Color::Rgb(198, 200, 204)),
        _ => (Color::Rgb(248, 231, 176), Color::Rgb(236, 236, 236)),
    };
    line.spans.extend([
        " ".fg(fill),
        format!(" {key} ").bg(fill).fg(key_color).bold(),
        format!("{label} ").bg(fill).fg(text),
        "".fg(fill),
    ]);
}

fn strip(frame: &mut Frame, area: Rect, left: Line, right: Line, background: Color) {
    frame.render_widget(Block::default().bg(background), area);
    let width = (right.width() as u16).min(area.width);
    let [a, b] = Layout::horizontal([Constraint::Fill(1), Constraint::Length(width)]).areas(area);
    frame.render_widget(left, a);
    frame.render_widget(right, b);
}

const COLS: usize = 20;
const DRONE: &str = "✣";

const ARMED: Color = Color::Rgb(18, 92, 73);
const PARKED: Color = Color::Rgb(54, 69, 94);
const LOST: Color = Color::Rgb(121, 75, 17);
const FAILED: Color = Color::Rgb(91, 23, 39);

fn drone_cell(
    width: u16,
    rgb: [u8; 3],
    armed: bool,
    failed: bool,
    stale: bool,
    selected: bool,
    elected: bool,
) -> Line<'static> {
    let lamp = if rgb == [0; 3] {
        Color::Rgb(157, 175, 196)
    } else {
        lamp_color(rgb)
    };
    let (symbol, ink, fill) = if stale {
        ("?", YELLOW, LOST)
    } else if failed {
        ("×", RED, FAILED)
    } else if armed {
        (DRONE, lamp, ARMED)
    } else {
        ("○", lamp, PARKED)
    };
    let mut line = Line::default();
    // Center the same width in every column, including empty marker slots.
    let elected = elected && !failed && !stale;
    let rounded = width >= 3;
    let arrow = if selected {
        "▸".fg(YELLOW)
    } else {
        " ".into()
    };
    if width >= 5 {
        line.push_span(arrow.clone());
    }
    let cap = if width == 3 && selected {
        YELLOW
    } else if width == 3 && elected {
        GOLD
    } else {
        fill
    };
    if rounded {
        line.push_span("".fg(cap));
    }
    line.push_span(symbol.fg(ink).bg(fill).bold());
    if rounded {
        line.push_span("".fg(cap));
    }
    if width != 3 {
        let marker = if elected {
            let crown = "♛".fg(GOLD).bold();
            if width < 5 && selected {
                crown.black().bg(YELLOW)
            } else {
                crown
            }
        } else if width < 5 {
            arrow
        } else {
            " ".into()
        };
        line.push_span(marker);
    }
    line
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Action {
    All,
    Drone(usize),
    Row(usize),
    Column(usize),
    Disable,
    Clear,
    Playback(Cue),
    Quit,
}

#[derive(Default)]
pub(super) struct Targets(Vec<(Rect, Action)>);

impl Targets {
    fn button(
        &mut self,
        area: Rect,
        line: &mut Line<'static>,
        key: &'static str,
        label: &'static str,
        fill: Color,
        action: Action,
    ) {
        let start = line.width() as u16 + 1;
        if area.width < 68 && matches!(action, Action::Playback(_)) {
            line.push_span(format!(" {key} {label}").bg(fill).fg(FG));
        } else {
            pill(line, key, label, fill);
        }
        self.0.push((
            Rect::new(area.x + start, area.y, line.width() as u16 - start, 1),
            action,
        ));
    }
}

impl Console {
    pub(super) fn click(&mut self, x: u16, y: u16) -> bool {
        let Some(&(_, action)) = self
            .targets
            .0
            .iter()
            .find(|(rect, _)| rect.contains(Position::new(x, y)))
        else {
            return false;
        };
        match action {
            Action::All => self.toggle(0..COUNT),
            Action::Drone(id) => self.toggle(std::iter::once(id)),
            Action::Row(row) => self.toggle(row * COLS..(row + 1) * COLS),
            Action::Column(col) => self.toggle((col..COUNT).step_by(COLS)),
            Action::Clear => {
                self.selected = radio::Mask::default();
                self.message = "";
            }
            Action::Disable => self.enter(),
            Action::Playback(cue) => self.request_cue(cue),
            Action::Quit => return true,
        }
        false
    }

    fn bars(&mut self, f: &mut Frame, top: Rect, bottom: Rect) {
        let s = self.status;
        let mut tabs = Line::default();
        let linked = self.linked();
        let tab = |active: bool| {
            if linked && active { ACTIVE } else { INACTIVE }
        };
        if s.cue == Cue::Parked {
            self.targets.button(
                top,
                &mut tabs,
                "A",
                "Cube",
                tab(true),
                Action::Playback(Cue::Cube),
            );
            tabs.push_span("  Launch · 5 layers".fg(FG));
        } else if s.cue == Cue::Landing {
            tabs.push_span("  Landing · automatic disarm".fg(YELLOW));
        } else {
            self.targets.button(
                top,
                &mut tabs,
                "D",
                "Land",
                tab(false),
                Action::Playback(Cue::Landing),
            );
            if s.launching() {
                tabs.push_span("  Building white cube".fg(FG));
            } else {
                for (key, label, cue) in [
                    ("A", "Cube", Cue::Cube),
                    ("S", "Sphere", Cue::Sphere),
                    ("H", "Helix", Cue::Helix),
                    ("R", "Cheetah", Cue::Cheetah),
                ] {
                    self.targets.button(
                        top,
                        &mut tabs,
                        key,
                        label,
                        tab(s.cue == cue),
                        Action::Playback(cue),
                    );
                }
            }
        }
        strip(
            f,
            top,
            tabs,
            Line::from(" 😼 ").fg(Color::Rgb(245, 246, 247)),
            TOP,
        );

        let mut help = Line::default();
        self.targets.button(
            bottom,
            &mut help,
            "Enter",
            "Disable",
            Color::Rgb(136, 92, 78),
            Action::Disable,
        );
        self.targets.button(
            bottom,
            &mut help,
            "Q",
            if cfg!(target_arch = "wasm32") {
                "View"
            } else {
                "Quit"
            },
            Color::Rgb(124, 118, 76),
            Action::Quit,
        );
        let blue = Color::Rgb(92, 102, 150);
        let link = if self.linked() {
            Color::Rgb(86, 114, 98)
        } else {
            Color::Rgb(136, 92, 78)
        };
        let mut badges = Line::default();
        if bottom.width >= 75 {
            badges.spans.extend([
                "".fg(blue),
                " Swarm ".white().bg(blue).bold(),
                "".fg(blue).bg(link),
            ]);
        } else {
            badges.push_span("".fg(link));
        }
        badges.push_span(
            if self.linked() {
                if cfg!(target_arch = "wasm32") {
                    " Preview "
                } else {
                    " UDP 10 Hz "
                }
            } else {
                " OFFLINE "
            }
            .white()
            .bg(link)
            .bold(),
        );
        if bottom.width >= 60 {
            badges.spans.extend([
                "".fg(link).bg(GOLD),
                format!(" Frame {:08} ", s.frame).black().bg(GOLD).bold(),
                "".fg(GOLD),
            ]);
        } else {
            badges.push_span("".fg(link));
        }
        strip(f, bottom, help, badges, BOTTOM);
    }

    pub(super) fn draw(&mut self, f: &mut Frame) {
        self.targets.0.clear();
        let area = f.area();
        f.render_widget(Block::default().fg(FG).bg(Color::Reset), area);
        if area.width < 46 || area.height < 16 {
            f.render_widget(
                Paragraph::new("Resize to 46 × 16 or larger · Q quit").fg(FG),
                area,
            );
            return;
        }
        let compact = area.height < 23;
        let [top, summary, grid, command, bottom] = Layout::vertical([
            Constraint::Length(1),
            Constraint::Length(if compact { 1 } else { 4 }),
            Constraint::Fill(1),
            Constraint::Length(if compact { 2 } else { 4 }),
            Constraint::Length(1),
        ])
        .areas(area);
        self.bars(f, top, bottom);
        let panel = |title: &'static str| {
            Block::bordered()
                .border_type(ratatui::widgets::BorderType::Rounded)
                .border_style(Style::new().fg(DIM))
                .title(title.fg(YELLOW).bold())
        };
        let s = self.status;
        let live = COUNT
            - s.disabled()
                .iter()
                .map(|b| b.count_ones() as usize)
                .sum::<usize>();
        let responding = (0..COUNT).filter(|&id| {
            !radio::contains(&s.lights.disabled, id) && !radio::contains(&s.lights.stale, id)
        });
        let online = responding.clone().count();
        let armed = responding
            .filter(|&id| radio::contains(&s.lights.armed, id))
            .count();
        let (state, color) = if !self.linked() {
            ("OFFLINE", RED)
        } else if live == 0 {
            ("BLACKOUT", RED)
        } else if online < live {
            ("LINK LOSS", YELLOW)
        } else if s.conflict {
            ("CONFLICT", RED)
        } else if usize::from(s.matching) < live {
            ("ASSIGNING", CYAN)
        } else if s.cue == Cue::Parked {
            ("DISARMED", FG)
        } else if s.cue == Cue::Landing {
            ("LANDING", YELLOW)
        } else if s.launching() {
            ("STARTING", CYAN)
        } else if s.healed {
            ("IN FORMATION", GREEN)
        } else {
            ("MOVING", CYAN)
        };
        let count = if self.linked() {
            format!("{online}/{COUNT} live")
        } else {
            format!("--/{COUNT} live")
        };
        let status = Line::from(vec![
            format!(" {state:<12} ").fg(color).bold(),
            if self.linked() {
                format!("{armed}/{online} armed  ").fg(GREEN)
            } else {
                "-- armed  ".fg(DIM)
            },
            count.fg(FG),
            if !self.linked() {
                Span::raw("")
            } else if let Some(id) = s.leader {
                format!("  ♛ {id:03}  Term {}", s.term).fg(GOLD).bold()
            } else if live > 0 {
                "  Electing…".fg(YELLOW)
            } else {
                Span::raw("")
            },
            format!("   Epoch {}", s.epoch).fg(CYAN),
            format!("   Plans {}/{}   Changed {}", s.matching, live, s.changed).fg(FG),
        ]);
        let mut info = vec![status];
        if !compact {
            let width = usize::from(summary.width - 4);
            // Eighth-cell resolution keeps even a single loss visible.
            let units = if self.received.is_some() {
                armed * width * 8 / COUNT
            } else {
                0
            };
            let (full, partial) = (units / 8, units % 8);
            let (on, off) = if self.linked() {
                (GREEN, DIM)
            } else {
                (DIM, INACTIVE)
            };
            let mut bar = Line::from(vec![" ".into(), "█".repeat(full).fg(on)]);
            if partial > 0 {
                bar.push_span(
                    ["", "▏", "▎", "▍", "▌", "▋", "▊", "▉"][partial]
                        .fg(on)
                        .bg(off),
                );
            }
            bar.push_span("░".repeat(width - units.div_ceil(8)).fg(off));
            info.push(bar);
        }
        let mut summary_text = Paragraph::new(info);
        if !compact {
            summary_text = summary_text.block(panel(" Copper · Autonomous Drone Swarm "));
        }
        f.render_widget(summary_text, summary);

        let selected = self.selected;
        let count = (0..COUNT)
            .filter(|&id| self.available(id) && radio::contains(&selected, id))
            .count();
        let mut inner = command;
        if !compact {
            let fleet = panel(" Fleet · Click drones or offsets ").title_bottom(
                Line::from(vec![
                    " ✣ Armed ".fg(FG).bg(ARMED),
                    " ○ Disarmed ".fg(FG).bg(PARKED),
                    " ? Lost ".fg(FG).bg(LOST),
                    " ▸ Selected ".fg(YELLOW),
                    " × Failed ".fg(FG).bg(FAILED),
                ])
                .centered(),
            );
            f.render_widget(fleet, grid);
            let block = panel(" Disable drones ");
            inner = block.inner(command);
            f.render_widget(block, command);
        }
        self.grid(f, grid, &selected);
        let [summary, clear, _, disable, _] = Layout::horizontal([
            Constraint::Fill(1),
            Constraint::Length(11),
            Constraint::Length(2),
            Constraint::Length(15),
            Constraint::Length(1),
        ])
        .areas(inner);
        let status = match self.message {
            "Confirmed" => " Confirmed".fg(GREEN),
            msg => format!(" {msg}").fg(YELLOW),
        };
        f.render_widget(
            Paragraph::new(vec![
                Line::from(format!(" {count} selected")).fg(YELLOW).bold(),
                Line::from(status),
            ]),
            summary,
        );
        let danger = if count > 0 && self.linked() {
            Color::Rgb(174, 55, 45)
        } else {
            Color::Rgb(96, 49, 42)
        };
        for (area, label, color, action) in [
            (
                clear,
                Line::from(vec!["C ".fg(YELLOW), "Clear".white()]),
                ACTIVE,
                Action::Clear,
            ),
            (
                disable,
                Line::from(format!("Disable {count:3}")).white(),
                danger,
                Action::Disable,
            ),
        ] {
            let face = Rect::new(area.x, area.y, area.width, 1);
            let edge = Rect::new(area.x, area.y + 1, area.width, 1);
            f.render_widget(Paragraph::new(label).centered().bg(color).bold(), face);
            f.render_widget(
                Line::from("▀".repeat(area.width as usize)).fg(color).dim(),
                edge,
            );
            self.targets.0.push((area, action));
        }
    }

    fn grid(&mut self, f: &mut Frame, area: Rect, selected: &radio::Mask) {
        let rows = (COUNT / COLS) as u16;
        let pitch = ((area.width - 6) / COLS as u16).min(7);
        let stride = if area.height >= 2 * rows + 2 { 2 } else { 1 };
        let x = area.x + (area.width - 4 - pitch * COLS as u16) / 2;
        let y = area.y + (area.height - 2 - (rows - 1) * stride) / 2;
        let linked = self.linked();
        let selectable: [bool; COUNT] = std::array::from_fn(|id| self.available(id));
        let header = |text: String, width: u16, start: usize, end: usize, step: usize| {
            let mut available = (start..end)
                .step_by(step)
                .filter(|&id| selectable[id])
                .peekable();
            let full =
                available.peek().is_some() && available.all(|id| radio::contains(selected, id));
            if width as usize == text.len() {
                // At minimum terminal width both digits occupy the entire column.
                return Line::from(if full {
                    text.black().bg(YELLOW)
                } else {
                    text.fg(CYAN)
                });
            }
            Line::from(vec![
                if full { "▸".fg(YELLOW) } else { " ".into() },
                text.fg(CYAN),
            ])
        };
        let mut cell = |rect: Rect, label: Line, action: Action| {
            self.targets.0.push((rect, action));
            f.render_widget(label.centered(), rect);
        };
        cell(
            Rect::new(x, y, 4, 1),
            header("A".into(), 4, 0, COUNT, 1),
            Action::All,
        );
        for col in 0..COLS {
            cell(
                Rect::new(x + 4 + col as u16 * pitch, y, pitch, 1),
                header(format!("{col:02}"), pitch, col, COUNT, COLS),
                Action::Column(col),
            );
        }
        for row in 0..rows {
            let pos = y + 1 + row * stride;
            let base = row as usize * COLS;
            cell(
                Rect::new(x, pos, 4, 1),
                header(format!("{base:03}"), 4, base, base + COLS, 1),
                Action::Row(row as usize),
            );
            for col in 0..COLS {
                let id = base + col;
                let failed = radio::contains(&self.status.lights.disabled, id);
                let stale = !linked || (!failed && radio::contains(&self.status.lights.stale, id));
                let armed = radio::contains(&self.status.lights.armed, id);
                let marked = !failed
                    && (radio::contains(&self.pending.disable, id)
                        || radio::contains(selected, id));
                let label = drone_cell(
                    pitch,
                    self.status.light(id),
                    armed,
                    failed,
                    stale,
                    marked,
                    self.status.leader == Some(id as u8),
                );
                cell(
                    Rect::new(x + 4 + col as u16 * pitch, pos, pitch, 1),
                    label,
                    Action::Drone(id),
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn mask(ids: impl IntoIterator<Item = usize>) -> radio::Mask {
        let mut mask = radio::Mask::default();
        for id in ids {
            mask[id / 8] |= 1 << (id % 8);
        }
        mask
    }
    use ratatui::backend::TestBackend;

    #[test]
    fn cells_keep_lamp_and_link_state_separate() {
        for (armed, stale, bg) in [
            (true, false, ARMED),
            (false, false, PARKED),
            (true, true, LOST),
        ] {
            let line = drone_cell(3, [255, 0, 0], armed, false, stale, false, false);
            assert_eq!(line.width(), 3);
            assert_eq!(line.spans[1].style.bg, Some(bg));
            if stale {
                assert_eq!(line.spans[1].content, "?");
            } else {
                assert_eq!(line.spans[1].style.fg, Some(Color::Rgb(255, 0, 0)));
            }
        }
    }

    #[test]
    fn crown_keeps_the_lamp_and_both_caps() {
        for width in 2..=7 {
            for selected in [false, true] {
                let line = drone_cell(width, [1, 2, 3], true, false, false, selected, true);
                let peer = drone_cell(width, [1, 2, 3], true, false, false, selected, false);
                assert_eq!(line.width(), peer.width());
                assert!(line.width() <= width as usize);
                assert_eq!(
                    line.to_string().chars().position(|c| c == '✣'),
                    peer.to_string().chars().position(|c| c == '✣')
                );
                if width == 2 {
                    assert_eq!(line.to_string(), "✣♛");
                    continue;
                }
                assert!(line.to_string().ends_with(if width == 3 {
                    "✣"
                } else {
                    "✣♛"
                }));
                let lamp = &line.spans[if width >= 5 { 2 } else { 1 }];
                assert_eq!(lamp.style.bg, Some(ARMED));
                assert_eq!(lamp.style.fg, Some(Color::Rgb(1, 2, 3)));
            }
        }
    }

    #[test]
    fn selection_arrow_preserves_both_caps() {
        for width in 2..=7 {
            let line = drone_cell(width, [0; 3], true, false, false, true, false);
            assert!(line.width() <= width as usize);
            if width != 3 {
                let arrow = line.spans.iter().find(|s| s.content == "▸").unwrap();
                assert_eq!(arrow.style.bg, None);
            }
            if width >= 5 {
                assert_eq!(line.to_string(), "▸✣ ");
            } else if width == 4 {
                assert_eq!(line.to_string(), "✣▸");
            }
        }
    }

    #[test]
    fn corner_toggles_all_available_and_marks_full_headers() {
        let mut console = Console {
            received: Some(std::time::Instant::now()),
            ..Default::default()
        };
        console.status.lights.disabled[0] = 1;
        let mut terminal = Terminal::new(TestBackend::new(120, 32)).unwrap();
        terminal.draw(|frame| console.draw(frame)).unwrap();
        let (corner, _) = *console
            .targets
            .0
            .iter()
            .find(|(_, action)| *action == Action::All)
            .unwrap();
        console.click(corner.x, corner.y);
        assert_eq!(console.selected, mask(1..COUNT));
        terminal.draw(|frame| console.draw(frame)).unwrap();
        let text = terminal
            .backend()
            .buffer()
            .content
            .iter()
            .map(|c| c.symbol())
            .collect::<String>();
        assert!(text.contains("▸A") && text.contains("▸000") && text.contains("▸19"));
        console.click(corner.x, corner.y);
        assert_eq!(console.selected, radio::Mask::default());
    }

    #[test]
    fn cube_launches_from_the_pad_and_can_be_recalled_in_flight() {
        let mut console = Console {
            received: Some(std::time::Instant::now()),
            ..Default::default()
        };
        let mut terminal = Terminal::new(TestBackend::new(80, 24)).unwrap();
        terminal.draw(|frame| console.draw(frame)).unwrap();
        console.click(5, 0);
        assert_eq!(console.pending.cue, Some((Cue::Cube, 0)));
        console.playback('s');
        assert_eq!(console.pending.cue, Some((Cue::Cube, 0)));
        console.status.cue = Cue::Sphere;
        console.status.epoch = 4;
        console.status.lights.armed.fill(255);
        terminal.draw(|frame| console.draw(frame)).unwrap();
        console.click(15, 0);
        assert_eq!(console.pending.cue, Some((Cue::Cube, 4)));
        console.status.cue = Cue::Cube;
        console.playback('h');
        assert_eq!(console.pending.cue, Some((Cue::Helix, 4)));
    }

    #[test]
    fn clicks_edit_the_selection_until_disable_is_pressed() {
        let mut console = Console {
            received: Some(std::time::Instant::now()),
            ..Default::default()
        };
        console.status.lights.stale.fill(0);
        console.status.lights.disabled[0] = 1;
        console.status.lights.armed[5] = 4;
        console.status.lights.rgb[42] = [114, 204, 233];
        let mut terminal = Terminal::new(TestBackend::new(80, 24)).unwrap();
        terminal.draw(|frame| console.draw(frame)).unwrap();
        let buf = terminal.backend().buffer();
        assert_eq!(buf[(19, 9)].symbol(), DRONE);
        assert_eq!(buf[(19, 9)].fg, Color::Rgb(114, 204, 233));
        console.click(19, 9);
        assert_eq!(console.selected, mask([42]));
        console.click(19, 9);
        assert_eq!(console.selected, radio::Mask::default());
        console.click(8, 7);
        assert_eq!(console.selected, mask(1..20));
        console.click(8, 7);
        assert_eq!(console.selected, radio::Mask::default());
        console.click(13, 6);
        assert_eq!(console.selected, mask((20..COUNT).step_by(20)));
        console.click(13, 6);
        assert_eq!(console.selected, radio::Mask::default());
        console.click(8, 9);
        console.click(19, 9);
        assert_eq!(console.selected, mask((40..60).filter(|&id| id != 42)));
        assert_eq!(console.pending.disable, radio::Mask::default());
        console.click(71, 20);
        assert_eq!(
            console.pending.disable,
            mask((40..60).filter(|&id| id != 42))
        );
        assert_eq!(console.selected, radio::Mask::default());
        console.click(8, 9);
        assert_eq!(console.selected, mask([42]));
        console.click(56, 21);
        assert_eq!(console.selected, radio::Mask::default());
    }

    #[test]
    fn layouts_keep_commands_and_all_drones_visible() {
        for (width, height) in [(46, 16), (80, 24), (120, 32)] {
            let mut console = Console {
                selected: mask([0, 42]),
                ..Default::default()
            };
            console.status.cue = Cue::Cheetah;
            console.status.lights.armed.fill(255);
            console.status.lights.armed[24] = 127;
            console.status.lights.stale.fill(0);
            console.status.lights.disabled[24] = 128;
            console.received = Some(std::time::Instant::now());
            let mut terminal = Terminal::new(TestBackend::new(width, height)).unwrap();
            terminal.draw(|f| console.draw(f)).unwrap();
            let buf = terminal.backend().buffer();
            let text = buf.content.iter().map(|c| c.symbol()).collect::<String>();
            if height >= 22 {
                assert!(
                    buf.content
                        .iter()
                        .any(|cell| cell.symbol() == "×" && cell.fg == RED)
                );
            }
            assert!(
                text.find("Sphere") < text.find("Helix")
                    && text.find("Helix") < text.find("Cheetah")
            );
            for label in [
                "Cheetah",
                "Helix",
                "Sphere",
                "😼",
                "199/200 live",
                "199/199 armed",
                "Land",
                "Cube",
                "2 selected",
                "Enter",
                "Quit",
                "UDP 10 Hz",
            ] {
                assert!(text.contains(label), "{width}: {label}");
            }
            assert_eq!(
                text.matches(DRONE).count(),
                COUNT - 1 + usize::from(height >= 23)
            );
            assert!(text.contains("180") && text.contains("19"));
            assert!(text.contains("Disable   2"));
        }
    }
}
