use crate::palette;
use cu29::prelude::io_stats::LogIoSample;
use ratatui::text::{Line, Span};
use ratatui::widgets::{Block, Borders, Paragraph};
use std::collections::VecDeque;
use std::time::{Duration, Instant};

#[derive(Clone, Copy)]
enum Load {
    Unavailable,
    Idle,
    Active(f64),
}

const WINDOW: Duration = Duration::from_secs(10);
const WARMUP: Duration = Duration::from_secs(4);
const NOISE_BYTES: f64 = 64.0 * 1024.0;

#[derive(Clone, Copy)]
struct Reading {
    time: Instant,
    accepted: u64,
    backlog: u64,
}

#[derive(Default)]
pub(crate) struct WritebackGraph {
    samples: VecDeque<Load>,
    readings: VecDeque<Reading>,
    last: Option<Instant>,
    cache_bytes: Option<(u64, u64)>,
}

impl WritebackGraph {
    pub fn update(&mut self, sample: &LogIoSample) {
        if self.last == Some(sample.time) {
            return;
        }
        if self
            .last
            .is_some_and(|t| sample.time.saturating_duration_since(t) > Duration::from_secs(1))
        {
            self.readings.clear();
        }
        self.last = Some(sample.time);
        self.cache_bytes = sample.dirty_bytes.zip(sample.writeback_bytes);
        let load = if let Some((dirty, writeback)) = self.cache_bytes {
            self.measure(Reading {
                time: sample.time,
                accepted: sample.by_type.iter().map(|r| r.bytes).sum(),
                backlog: dirty.saturating_add(writeback),
            })
        } else {
            self.readings.clear();
            Load::Unavailable
        };
        if self.samples.len() == 256 {
            self.samples.pop_front();
        }
        self.samples.push_back(load);
    }

    fn measure(&mut self, now: Reading) -> Load {
        self.readings.push_back(now);
        while self.readings.len() > 1 && now.time.duration_since(self.readings[1].time) >= WINDOW {
            self.readings.pop_front();
        }
        let first = self.readings[0];
        let span = now.time.duration_since(first.time);
        if span < WARMUP {
            return Load::Unavailable;
        }
        let middle = self.readings[self
            .readings
            .partition_point(|r| r.time < first.time + span / 2)];
        let growing = |a: Reading, b: Reading| {
            let input = b.accepted.saturating_sub(a.accepted) as f64;
            b.backlog.saturating_sub(a.backlog) as f64 > NOISE_BYTES.max(input * 0.01)
        };
        let persistent = growing(first, middle) && growing(middle, now);
        let input = now.accepted.saturating_sub(first.accepted) as f64;
        let growth = now.backlog as f64 - first.backlog as f64;
        let tolerance = NOISE_BYTES.max(input * 0.01);
        if input == 0.0 {
            Load::Idle
        } else if persistent || growth < -tolerance {
            let drain = (input - growth).max(0.0);
            Load::Active(100.0 * input / drain)
        } else {
            Load::Active(100.0)
        }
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
            Some(Load::Active(100.0)) => "balanced".into(),
            Some(Load::Active(p)) => format!("{p:5.1}%"),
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
                .title(format!(" Writeback balance (10 s) · {current:>8} · dirty {dirty:>8} MiB · writeback {writeback:>8} MiB ")),
        )
    }
}

#[test]
fn tiny_appends_and_one_large_burst_stay_balanced() {
    let start = Instant::now();
    let mut graph = WritebackGraph::default();
    for i in 0..160u64 {
        let burst = u64::from(i >= 30) * 6 * 1048576;
        let mut sample = LogIoSample {
            time: start + Duration::from_millis(i * 100),
            by_type: Default::default(),
            dirty_bytes: Some(12 * 1048576 + (i / 27) * 4096 + burst),
            writeback_bytes: Some(0),
            drain_bytes_per_second: None,
        };
        sample.by_type[0].bytes = i * 151 + burst;
        graph.update(&sample);
        if i >= 40 {
            assert!(matches!(graph.samples.back(), Some(Load::Active(100.0))));
        }
    }
}

#[test]
fn sustained_growth_triggers_and_draining_recovers() {
    let start = Instant::now();
    let mut graph = WritebackGraph::default();
    for i in 0..=140u64 {
        let mut sample = LogIoSample {
            time: start + Duration::from_millis(100 * i),
            by_type: Default::default(),
            dirty_bytes: Some((140 - i.abs_diff(40)) * 10000),
            writeback_bytes: Some(0),
            drain_bytes_per_second: None,
        };
        sample.by_type[0].bytes = i * 30000;
        graph.update(&sample);
        if i == 40 {
            assert!(matches!(graph.samples.back(), Some(Load::Active(150.0))));
        }
    }
    assert!(matches!(graph.samples.back(), Some(Load::Active(75.0))));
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
