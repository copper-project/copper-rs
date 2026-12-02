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

pub(crate) struct WritebackGraph {
    samples: VecDeque<Load>,
    last: Option<Instant>,
    cache_bytes: Option<(u64, u64)>,
    pub calibrated_bps: Option<f64>,
}

impl Default for WritebackGraph {
    fn default() -> Self {
        let calibrated_bps = std::env::var("CU_LOG_DEVICE_WRITE_BPS")
            .ok()
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|v| v.is_finite() && *v > 0.0);
        Self {
            samples: VecDeque::new(),
            last: None,
            cache_bytes: None,
            calibrated_bps,
        }
    }
}

impl WritebackGraph {
    pub fn update(&mut self, sample: &LogIoSample) {
        if self.last == Some(sample.time) {
            return;
        }
        self.last = Some(sample.time);
        self.cache_bytes = sample.dirty_bytes.zip(sample.writeback_bytes);
        let input: f64 = sample.by_type.iter().map(|t| t.bytes_per_second).sum();
        let load = match self
            .calibrated_bps
            .or(sample.device_busy_peak_bytes_per_second)
        {
            Some(_) if input == 0.0 => Load::Idle,
            Some(reference) => Load::Active(100.0 * input / reference),
            None => Load::Unavailable,
        };
        if self.samples.len() == 256 {
            self.samples.pop_front();
        }
        self.samples.push_back(load);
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
            Some(Load::Active(p)) if *p > 150.0 => ">150%".into(),

            Some(Load::Active(p)) => format!("{p:10.6}%"),
            _ => "n/a".into(),
        };
        let mib = |value: Option<u64>| match value {
            Some(bytes) => {
                let value = bytes as f64 / 1048576.0;
                if value >= 999999.95 {
                    ">999999".into()
                } else {
                    format!("{value:8.1}")
                }
            }
            None => format!("{:>8}", "n/a"),
        };
        let dirty = mib(self.cache_bytes.map(|v| v.0));
        let writeback = mib(self.cache_bytes.map(|v| v.1));
        Paragraph::new(lines).block(
            Block::default()
                .borders(Borders::ALL)
                .title(format!(" Logger input / device BW (5 s) · {current:>11} · dirty {dirty:>8} MiB · writeback {writeback:>8} MiB ")),
        )
    }
}

#[test]
fn low_rate_has_no_inferred_capacity_and_uses_independent_reference() {
    use std::time::Duration;
    let mut graph = WritebackGraph {
        calibrated_bps: None,
        ..Default::default()
    };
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
    graph.update(&sample);
    assert!(matches!(graph.samples.back(), Some(Load::Unavailable)));
    sample.time += Duration::from_millis(100);
    sample.device_busy_peak_bytes_per_second = Some(10e9);
    graph.update(&sample);
    assert!(matches!(graph.samples.back(),Some(Load::Active(p)) if (*p-0.000015).abs()<1e-12));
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
    assert!(text(0).contains(">150%"));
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

#[test]
fn title_labels_keep_their_columns_across_states_and_digit_changes() {
    use ratatui::{buffer::Buffer, layout::Rect, widgets::Widget};
    let area = Rect::new(0, 0, 110, 8);
    let mut positions = None;
    for (load, cache) in [
        (Load::Unavailable, None),
        (Load::Idle, Some((0, 0))),
        (Load::Active(100.0), Some((12 << 20, 1024))),
        (Load::Active(142.3), Some((1024 << 20, 100 << 20))),
        (Load::Active(f64::INFINITY), Some((u64::MAX, u64::MAX))),
    ] {
        let mut graph = WritebackGraph::default();
        graph.samples.push_back(load);
        graph.cache_bytes = cache;
        let mut buffer = Buffer::empty(area);
        graph.panel(area.width).render(area, &mut buffer);
        let title = (0..area.width)
            .map(|x| buffer[(x, 0)].symbol())
            .collect::<String>();
        let columns = (
            title.find("dirty").unwrap(),
            title.find("writeback").unwrap(),
            title.rfind("MiB").unwrap(),
        );
        assert_eq!(*positions.get_or_insert(columns), columns);
    }
}
