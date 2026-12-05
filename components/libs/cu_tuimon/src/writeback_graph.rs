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

#[derive(Default)]
pub(crate) struct WritebackGraph {
    samples: HistoryBuf<Column, 256>,
    sustained: Option<f64>,
    previous_drops: Option<u64>,
    last: Option<CuTime>,
}

struct Column {
    input_mib_s: f64,
    dropped: bool,
    device_busy: Option<u8>,
}

#[derive(Clone, Copy)]
enum Series {
    DeviceBusy,
    LoggerInput,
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
        self.sustained = sample
            .sustained_write_bytes_per_second
            .map(|rate| rate.get() as f64 / 1_048_576.0);
        let dropped = self
            .previous_drops
            .replace(total_drops)
            .is_some_and(|last| total_drops > last);
        self.samples.write(Column {
            input_mib_s: input / 1_048_576.0,
            dropped,
            device_busy: sample.device_busy_percent,
        });
    }

    fn render_series(&self, series: Series, area: Rect, buf: &mut Buffer) {
        let area = area.intersection(buf.area);
        let block = Block::bordered();
        let inner = block.inner(area);
        block.render(area, buf);
        if inner.width == 0 || area.height == 0 {
            return;
        }
        let mut title = heapless::String::<96>::new();
        let reference = match series {
            Series::DeviceBusy => {
                title.push_str(" Logging Storage Device (5 s) · ").unwrap();
                match self.samples.recent().and_then(|c| c.device_busy) {
                    Some(percent) => write!(title, "{percent}% busy "),
                    None => write!(title, "n/a "),
                }
                .unwrap();
                None
            }
            Series::LoggerInput => {
                title.push_str(" Logger input (5 s) · ").unwrap();
                match self.samples.recent() {
                    Some(col) => write!(title, "{:10.3} MiB/s ", col.input_mib_s),
                    None => write!(title, "{:>10} MiB/s ", "n/a"),
                }
                .unwrap();
                if let Some(rate) = self.sustained {
                    write!(title, "┄ sustained {rate:.0} MiB/s ").unwrap();
                }
                self.sustained
            }
        };
        buf.set_stringn(
            inner.x,
            area.y,
            &title,
            usize::from(inner.width),
            Style::default(),
        );
        let columns = inner.width.saturating_sub(8);
        if inner.height == 0 || columns == 0 {
            return;
        }
        let visible = self.samples.len().min(usize::from(columns));
        let samples = || {
            self.samples
                .oldest_ordered()
                .skip(self.samples.len() - visible)
        };
        let scale = match series {
            Series::DeviceBusy => 100.0,
            Series::LoggerInput => {
                let peak = samples().map(|col| col.input_mib_s).fold(0.0, f64::max);
                (peak * 1.2).max(reference.unwrap_or(0.0)).max(0.001)
            }
        };
        let reference_level = reference
            .map(|rate| ((rate / scale * f64::from(inner.height)).ceil() as u16).saturating_sub(1));
        let right = inner.right();
        for row in 0..inner.height {
            let y = inner.y + row;
            let level = inner.height - row - 1;
            if row == 0 || level == 0 {
                let mut label = heapless::String::<32>::new();
                let value = if row == 0 { scale } else { 0.0 };
                let precision = if value == 0.0 || value >= 100.0 { 0 } else { 3 };
                write!(label, "{value:.precision$}").unwrap();
                buf.set_stringn(inner.x, y, label.as_str(), 7, Style::default());
            }
            if Some(level) == reference_level {
                for x in right - columns..right {
                    buf[(x, y)].set_symbol("┄");
                }
            }
            for (i, col) in samples().enumerate() {
                let (rate, color) = match series {
                    Series::LoggerInput => (
                        col.input_mib_s,
                        if col.dropped {
                            palette::RED
                        } else {
                            palette::GREEN
                        },
                    ),
                    Series::DeviceBusy => {
                        let Some(percent) = col.device_busy else {
                            continue;
                        };
                        (f64::from(percent), palette::LIGHT_BLUE)
                    }
                };
                let x = right - visible as u16 + i as u16;
                if Some(level) == reference_level && reference.is_some_and(|line| rate >= line) {
                    buf[(x, y)]
                        .set_symbol("┄")
                        .set_fg(palette::BLACK)
                        .set_bg(color);
                    continue;
                }
                let fraction =
                    (rate / scale * f64::from(inner.height) - f64::from(level)).clamp(0.0, 1.0);
                let symbol = if Some(level) == reference_level && fraction == 0.0 {
                    "┄"
                } else if rate == 0.0 && level == 0 {
                    "·"
                } else {
                    [" ", "▁", "▂", "▃", "▄", "▅", "▆", "▇", "█"][(fraction * 8.0).ceil() as usize]
                };
                buf[(x, y)].set_symbol(symbol).set_fg(color);
            }
        }
    }
}

impl Widget for &WritebackGraph {
    fn render(self, area: Rect, buf: &mut Buffer) {
        let height = area.height / 2;
        self.render_series(
            Series::DeviceBusy,
            Rect::new(area.x, area.y, area.width, height),
            buf,
        );
        self.render_series(
            Series::LoggerInput,
            Rect::new(area.x, area.y + height, area.width, area.height - height),
            buf,
        );
    }
}

#[test]
fn plots_device_busy_and_input_above_the_reference() {
    let mut graph = WritebackGraph::default();
    graph.samples.write(Column {
        input_mib_s: 0.0,
        device_busy: None,
        dropped: false,
    });
    graph.samples.write(Column {
        input_mib_s: 160.0,
        device_busy: Some(75),
        dropped: true,
    });
    for reference in [None, Some(80.0)] {
        graph.sustained = reference;
        let area = Rect::new(0, 0, 80, 16);
        let mut buf = Buffer::empty(area);
        (&graph).render(area, &mut buf);
        let line = |y| (0..80).map(|x| buf[(x, y)].symbol()).collect::<String>();
        assert!(line(0).contains("75%"));
        assert!(line(8).contains("160.000 MiB/s"));
        assert!(line(9).contains("192"));
        assert_eq!(line(8).contains("sustained 80 MiB/s"), reference.is_some());
        assert_eq!(buf[(30, 12)].symbol() == "┄", reference.is_some());
        if reference.is_some() {
            assert_eq!(buf[(78, 12)].symbol(), "┄");
            assert_eq!(buf[(78, 12)].bg, palette::RED);
        }
        assert_eq!(buf[(78, 10)].symbol(), "█");
        assert_eq!(buf[(78, 10)].fg, palette::RED);
        assert_eq!(buf[(78, 2)].symbol(), "▄");
        assert_eq!(buf[(77, 6)].symbol(), " ");
        let mut redraw = buf.clone();
        let counter = cu29::monitoring::ScopedAllocCounter::new();
        (&graph).render(area, &mut redraw);
        assert_eq!(counter.allocated(), 0);
    }
}
