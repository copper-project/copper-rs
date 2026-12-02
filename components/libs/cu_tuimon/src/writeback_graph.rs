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

impl Load {
    fn measure(input: f64, drain: Option<f64>) -> Self {
        match drain {
            None => Self::Unavailable,
            Some(_) if input == 0.0 => Self::Idle,
            Some(rate) => Self::Active(100.0 * input / rate),
        }
    }
}

#[derive(Default)]
pub(crate) struct WritebackGraph {
    samples: VecDeque<Load>,
    last: Option<Instant>,
    cache_bytes: Option<(u64, u64)>,
}

impl WritebackGraph {
    pub fn update(&mut self, sample: &LogIoSample) {
        if self.last == Some(sample.time) {
            return;
        }
        self.last = Some(sample.time);
        if self.samples.len() == 256 {
            self.samples.pop_front();
        }
        self.samples.push_back(Load::measure(
            sample.by_type.iter().map(|r| r.bytes_per_second).sum(),
            sample.drain_bytes_per_second,
        ));
        self.cache_bytes = sample.dirty_bytes.zip(sample.writeback_bytes);
    }

    pub fn panel(&self, width: u16) -> Paragraph<'static> {
        let columns = usize::from(width.saturating_sub(8));
        let visible = self.samples.len().min(columns);
        let mut lines = Vec::new();
        for level in (0..6).rev() {
            let mut spans = vec![
                Span::raw(match level {
                    5 => "150% ",
                    3 => "100% ",
                    1 => " 50% ",
                    _ => "     ",
                }),
                Span::raw(" ".repeat(columns - visible)),
            ];
            for load in self.samples.iter().skip(self.samples.len() - visible) {
                let span = match load {
                    Load::Active(pct) => {
                        let height = ((*pct / 25.0 - f64::from(level)).clamp(0.0, 1.0) * 8.0).ceil()
                            as usize;
                        let ch = [" ", "▁", "▂", "▃", "▄", "▅", "▆", "▇", "█"][height];
                        Span::styled(
                            ch,
                            if *pct > 100.0 {
                                palette::RED
                            } else {
                                palette::GREEN
                            },
                        )
                    }
                    Load::Idle if level == 0 => Span::styled("·", palette::GREEN),
                    _ => Span::raw(" "),
                };
                spans.push(span);
            }
            lines.push(Line::from(spans));
        }
        let current = match self.samples.back() {
            Some(Load::Idle) => "idle".into(),
            Some(Load::Active(p)) if p.is_finite() => format!("{p:.0}%"),
            Some(Load::Active(_)) => "stalled".into(),
            _ => "n/a".into(),
        };
        let cache = self.cache_bytes.map_or_else(String::new, |(d, w)| {
            format!(
                " · dirty {:.1} MiB · writeback {:.1} MiB",
                d as f64 / 1048576.0,
                w as f64 / 1048576.0
            )
        });
        Paragraph::new(lines).block(
            Block::default()
                .borders(Borders::ALL)
                .title(format!(" Accepted / estimated drain · {current}{cache} ")),
        )
    }
}

#[test]
fn overload_uses_input_over_drain() {
    assert!(matches!(
        Load::measure(120.0, Some(100.0)),
        Load::Active(120.0)
    ));
    assert!(matches!(Load::measure(1.0,Some(0.0)),Load::Active(v) if v.is_infinite()));
    assert!(matches!(Load::measure(0.0, Some(0.0)), Load::Idle));
    assert!(matches!(Load::measure(1.0, None), Load::Unavailable));
}

#[test]
fn clipped_bars_keep_the_fixed_scale_and_actual_load() {
    use ratatui::{buffer::Buffer, layout::Rect, widgets::Widget};

    let mut graph = WritebackGraph::default();
    graph
        .samples
        .extend([Load::Active(50.0), Load::Unavailable, Load::Active(200.0)]);
    let area = Rect::new(0, 0, 64, 8);
    let mut buffer = Buffer::empty(area);
    graph.panel(area.width).render(area, &mut buffer);
    let text = |y| {
        (0..area.width)
            .map(|x| buffer[(x, y)].symbol())
            .collect::<String>()
    };
    assert!(text(0).contains("200%"));
    assert!(text(1).contains("150%"));
    assert!(text(3).contains("100%"));
    let bar = (0..area.width)
        .find(|&x| buffer[(x, 1)].symbol() == "█")
        .unwrap();
    assert_eq!(buffer[(bar, 1)].fg, palette::RED);
    assert_eq!(buffer[(bar - 1, 6)].symbol(), " ");
    assert_eq!(buffer[(bar - 2, 6)].fg, palette::GREEN);
    assert_eq!(buffer[(bar - 2, 4)].symbol(), " ");
}
