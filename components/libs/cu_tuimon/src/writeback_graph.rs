use crate::palette;
use cu29::prelude::io_stats::LogIoSample;
use ratatui::text::{Line, Span};
use ratatui::widgets::{Block, Borders, Paragraph};
use std::collections::VecDeque;
use std::time::Instant;

#[derive(Clone, Copy)]
enum Load {
    Unavailable,
    Idle,
    Active(f64),
}

#[derive(Default)]
pub(crate) struct WritebackGraph {
    samples: VecDeque<(Load, bool)>,
    previous_drops: Option<u64>,
    last: Option<Instant>,
}

impl WritebackGraph {
    pub fn update(&mut self, sample: &LogIoSample, total_drops: u64) {
        if self.last == Some(sample.time) {
            return;
        }
        self.last = Some(sample.time);
        let input: f64 = sample.by_type.iter().map(|t| t.bytes_per_second).sum();
        let load = match sample.device_busy_peak_bytes_per_second {
            Some(_) if input == 0.0 => Load::Idle,
            Some(reference) => Load::Active(100.0 * input / reference),
            None => Load::Unavailable,
        };
        if self.samples.len() == 256 {
            self.samples.pop_front();
        }
        let dropped = self
            .previous_drops
            .replace(total_drops)
            .is_some_and(|last| total_drops > last);
        self.samples.push_back((load, dropped));
    }

    pub fn panel(&self, width: u16) -> Paragraph<'static> {
        let columns = usize::from(width.saturating_sub(8));
        let visible = self.samples.len().min(columns);
        let mut lines = Vec::new();
        for level in (0..6).rev() {
            let mut spans = vec![
                Span::raw(match level {
                    5 => "120% ",
                    4 => "100% ",
                    2 => " 60% ",
                    _ => "     ",
                }),
                Span::raw(" ".repeat(columns - visible)),
            ];
            for &(load, dropped) in self.samples.iter().skip(self.samples.len() - visible) {
                let color = if dropped {
                    palette::RED
                } else {
                    palette::GREEN
                };
                let span = match load {
                    Load::Active(pct) => {
                        let height =
                            ((pct / 20.0 - f64::from(level)).clamp(0.0, 1.0) * 8.0).ceil() as usize;
                        let ch = [" ", "▁", "▂", "▃", "▄", "▅", "▆", "▇", "█"][height];
                        Span::styled(ch, color)
                    }
                    _ if dropped && level == 0 => Span::styled("·", color),
                    Load::Idle if level == 0 => Span::styled("·", color),
                    _ => Span::raw(" "),
                };
                spans.push(span);
            }
            lines.push(Line::from(spans));
        }
        let current = match self.samples.back().map(|(load, _)| load) {
            Some(Load::Idle) => "idle".into(),
            Some(Load::Active(p)) if *p > 120.0 => ">120%".into(),

            Some(Load::Active(p)) => format!("{p:10.6}%"),
            _ => "n/a".into(),
        };
        Paragraph::new(lines).block(
            Block::default()
                .borders(Borders::ALL)
                .title(format!(" Logger input / device BW (5 s) · {current:>11} ")),
        )
    }
}

#[test]
fn low_rate_has_no_inferred_capacity_and_uses_independent_reference() {
    use std::time::Duration;
    let mut graph = WritebackGraph::default();
    let mut sample = LogIoSample {
        time: Instant::now(),
        by_type: Default::default(),
        dirty_bytes: Some(12 << 20),
        writeback_bytes: Some(0),
        drain_bytes_per_second: Some(1500.0),
        device_write_bytes_per_second: Some(1500.0),
        device_busy_peak_bytes_per_second: None,
    };
    sample.by_type[0].bytes_per_second = 1500.0;
    graph.update(&sample, 4);
    assert!(matches!(
        graph.samples.back(),
        Some((Load::Unavailable, false))
    ));
    sample.time += Duration::from_millis(100);
    sample.device_busy_peak_bytes_per_second = Some(10e9);
    graph.update(&sample, 5);
    assert!(
        matches!(graph.samples.back(),Some((Load::Active(p), true)) if (*p-0.000015).abs()<1e-12)
    );
}

#[test]
fn clipped_bars_keep_the_fixed_scale_and_actual_load() {
    use ratatui::{buffer::Buffer, layout::Rect, widgets::Widget};

    let mut graph = WritebackGraph::default();
    graph.samples.extend([
        (Load::Active(80.0), true),
        (Load::Unavailable, true),
        (Load::Active(200.0), false),
    ]);
    let area = Rect::new(0, 0, 64, 8);
    let mut buffer = Buffer::empty(area);
    graph.panel(area.width).render(area, &mut buffer);
    let text = |y| {
        (0..area.width)
            .map(|x| buffer[(x, y)].symbol())
            .collect::<String>()
    };
    assert!(text(0).contains(">120%"));
    assert!(text(1).contains("120%"));
    assert!(text(2).contains("100%"));
    let bar = (0..area.width)
        .find(|&x| buffer[(x, 1)].symbol() == "█")
        .unwrap();
    assert_eq!(buffer[(bar, 1)].fg, palette::GREEN);
    assert_eq!(buffer[(bar - 1, 6)].symbol(), "·");
    assert_eq!(buffer[(bar - 2, 6)].fg, palette::RED);
    assert_eq!(buffer[(bar - 2, 2)].symbol(), " ");
}

#[test]
fn load_field_keeps_the_title_width_fixed() {
    use ratatui::{buffer::Buffer, layout::Rect, widgets::Widget};
    let area = Rect::new(0, 0, 64, 8);
    let mut end = None;
    for load in [
        Load::Unavailable,
        Load::Idle,
        Load::Active(0.01),
        Load::Active(142.3),
        Load::Active(200.0),
    ] {
        let mut graph = WritebackGraph::default();
        graph.samples.push_back((load, false));
        let mut buffer = Buffer::empty(area);
        graph.panel(area.width).render(area, &mut buffer);
        let border = (1..area.width)
            .find(|&x| buffer[(x, 0)].symbol() == "─")
            .unwrap();
        assert_eq!(*end.get_or_insert(border), border);
    }
}
