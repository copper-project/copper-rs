use crate::palette;
use cu29::clock::CuTime;
use cu29::prelude::io_stats::LogIoSample;
use heapless::HistoryBuf;
use ratatui::{
    buffer::Buffer,
    layout::Rect,
    style::Style,
    widgets::{Block, Widget},
};
use std::fmt::Write;

#[derive(Clone, Copy)]
enum Load {
    Unavailable,
    Idle,
    Active(f64),
}

#[derive(Default)]
pub(crate) struct WritebackGraph {
    samples: HistoryBuf<(Load, bool), 256>,
    previous_drops: Option<u64>,
    last: Option<CuTime>,
}

impl WritebackGraph {
    pub fn update(&mut self, sample: &LogIoSample, total_drops: u64) {
        if self.last == Some(sample.time) {
            return;
        }
        self.last = Some(sample.time);
        let input: f64 = sample
            .by_type
            .iter()
            .map(|t| t.bytes_per_second as f64)
            .sum();
        let load = match sample.device_busy_peak_bytes_per_second {
            Some(_) if input == 0.0 => Load::Idle,
            Some(reference) => Load::Active(100.0 * input / reference.get() as f64),
            None => Load::Unavailable,
        };
        let dropped = self
            .previous_drops
            .replace(total_drops)
            .is_some_and(|last| total_drops > last);
        self.samples.write((load, dropped));
    }
}

impl Widget for &WritebackGraph {
    fn render(self, area: Rect, buf: &mut Buffer) {
        let area = area.intersection(buf.area);
        let block = Block::bordered();
        let inner = block.inner(area);
        block.render(area, buf);
        if inner.width == 0 || area.height == 0 {
            return;
        }
        let mut title = heapless::String::<64>::new();
        title
            .push_str(" Logger input / device BW (5 s) · ")
            .unwrap();
        match self.samples.recent().map(|(load, _)| load) {
            Some(Load::Active(p)) if *p <= 120.0 => write!(title, "{p:10.6}% "),
            Some(Load::Active(_)) => write!(title, "{:>11} ", ">120%"),
            Some(Load::Idle) => write!(title, "{:>11} ", "idle"),
            _ => write!(title, "{:>11} ", "n/a"),
        }
        .unwrap();
        buf.set_stringn(
            inner.x,
            area.y,
            title.as_str(),
            usize::from(inner.width),
            Style::default(),
        );

        let columns = area.width.saturating_sub(8);
        let visible = self.samples.len().min(usize::from(columns));
        for (row, label) in ["120% ", "100% ", "     ", " 60% ", "     ", "     "]
            .iter()
            .take(usize::from(inner.height))
            .enumerate()
        {
            let y = inner.y + row as u16;
            buf.set_stringn(
                inner.x,
                y,
                label,
                usize::from(inner.width),
                Style::default(),
            );
            let level = 5 - row;
            let start = inner.x.saturating_add(5 + columns - visible as u16);
            for (i, &(load, dropped)) in self
                .samples
                .oldest_ordered()
                .skip(self.samples.len() - visible)
                .enumerate()
            {
                let symbol = match load {
                    Load::Active(pct) => {
                        let height =
                            ((pct / 20.0 - level as f64).clamp(0.0, 1.0) * 8.0).ceil() as usize;
                        [" ", "▁", "▂", "▃", "▄", "▅", "▆", "▇", "█"][height]
                    }
                    _ if level == 0 && (dropped || matches!(load, Load::Idle)) => "·",
                    _ => " ",
                };
                let color = if dropped {
                    palette::RED
                } else {
                    palette::GREEN
                };
                buf[(start + i as u16, y)].set_symbol(symbol).set_fg(color);
            }
        }
    }
}

#[test]
fn low_rate_has_no_inferred_capacity_and_uses_independent_reference() {
    use cu29::clock::CuDuration;
    let mut graph = WritebackGraph::default();
    let mut sample = LogIoSample {
        time: CuTime::MIN,
        by_type: Default::default(),
        page_cache: None,
        drain_bytes_per_second: Some(1500),
        device_write_bytes_per_second: Some(1500),
        device_busy_peak_bytes_per_second: None,
    };
    sample.by_type[0].bytes_per_second = 1500;
    graph.update(&sample, 4);
    assert!(matches!(
        graph.samples.recent(),
        Some((Load::Unavailable, false))
    ));
    sample.time += CuDuration::from_millis(100);
    sample.device_busy_peak_bytes_per_second = core::num::NonZeroU64::new(10_000_000_000);
    graph.update(&sample, 5);
    assert!(
        matches!(graph.samples.recent(),Some((Load::Active(p), true)) if (*p-0.000015).abs()<1e-12)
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
    (&graph).render(area, &mut buffer);
    let text = |y| {
        (0..area.width)
            .map(|x| buffer[(x, y)].symbol())
            .collect::<String>()
    };
    assert!(text(0).contains(">120%"));
    assert!(text(1).contains("120%"));
    assert!(text(2).contains("100%"));
    let counter = cu29::monitoring::ScopedAllocCounter::new();
    for _ in 0..300 {
        graph.samples.write((Load::Active(12.5), false));
    }
    assert_eq!(counter.allocated(), 0);
    let mut redraw = buffer.clone();
    let render_counter = cu29::monitoring::ScopedAllocCounter::new();
    (&graph).render(area, &mut redraw);
    assert_eq!(render_counter.allocated(), 0);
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
        graph.samples.write((load, false));
        let mut buffer = Buffer::empty(area);
        (&graph).render(area, &mut buffer);
        let border = (1..area.width)
            .find(|&x| buffer[(x, 0)].symbol() == "─")
            .unwrap();
        assert_eq!(*end.get_or_insert(border), border);
    }
}
