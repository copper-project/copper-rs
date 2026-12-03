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
    samples: HistoryBuf<(f64, bool), 256>,
    sustained: Option<f64>,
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
        self.sustained = sample
            .sustained_write_bytes_per_second
            .map(|rate| rate.get() as f64 / 1_000_000.0);
        let dropped = self
            .previous_drops
            .replace(total_drops)
            .is_some_and(|last| total_drops > last);
        self.samples.write((input / 1_000_000.0, dropped));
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
        let mut title = heapless::String::<96>::new();
        title.push_str(" Logger input (5 s) · ").unwrap();
        match self.samples.recent() {
            Some((rate, _)) => write!(title, "{rate:10.3} MB/s "),
            None => write!(title, "{:>10} MB/s ", "n/a"),
        }
        .unwrap();
        if let Some(rate) = self.sustained {
            write!(title, "┄ sustained {rate:.0} MB/s ").unwrap();
        }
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
        let samples = self
            .samples
            .oldest_ordered()
            .skip(self.samples.len() - visible);
        let peak = samples
            .clone()
            .map(|(rate, _)| *rate)
            .fold(self.sustained.unwrap_or(0.0), f64::max);
        let scale = (peak * 1.2).max(0.001);
        let marker = self
            .sustained
            .map(|rate| ((rate / scale * f64::from(inner.height)).ceil() as u16).saturating_sub(1));
        let right = inner.right();
        for row in 0..inner.height {
            let y = inner.y + row;
            let level = inner.height - row - 1;
            if row == 0 || level == 0 {
                let mut label = heapless::String::<32>::new();
                let value = if row == 0 { scale } else { 0.0 };
                let precision = if value >= 100.0 { 0 } else { 3 };
                write!(label, "{value:.precision$}").unwrap();
                buf.set_stringn(inner.x, y, &label, 7, Style::default());
            }
            if marker == Some(level) {
                for x in right - columns..right {
                    buf[(x, y)].set_symbol("┄");
                }
            }
            for (i, &(rate, dropped)) in samples.clone().enumerate() {
                let x = right - visible as u16 + i as u16;
                let fraction =
                    (rate / scale * f64::from(inner.height) - f64::from(level)).clamp(0.0, 1.0);
                let symbol = if marker == Some(level) {
                    "┄"
                } else if rate == 0.0 && level == 0 {
                    "·"
                } else {
                    [" ", "▁", "▂", "▃", "▄", "▅", "▆", "▇", "█"][(fraction * 8.0).ceil() as usize]
                };
                buf[(x, y)].set_symbol(symbol).set_fg(if dropped {
                    palette::RED
                } else {
                    palette::GREEN
                });
            }
        }
    }
}

#[test]
fn plots_input_with_and_without_a_sustained_reference() {
    let mut graph = WritebackGraph::default();
    let mut sample = LogIoSample {
        time: CuTime::MIN,
        by_type: Default::default(),
        page_cache: None,
        device_write_bytes_per_second: None,
        sustained_write_bytes_per_second: None,
    };
    sample.by_type[0].bytes_per_second = 39_170;
    for reference in [None, core::num::NonZeroU64::new(81_000_000)] {
        sample.time += cu29::clock::CuDuration::from_millis(100);
        sample.sustained_write_bytes_per_second = reference;
        graph.update(&sample, 0);
        let area = Rect::new(0, 0, 80, 8);
        let mut buf = Buffer::empty(area);
        (&graph).render(area, &mut buf);
        let title: String = (0..80).map(|x| buf[(x, 0)].symbol()).collect();
        assert!(title.contains("0.039 MB/s"));
        assert_eq!(title.contains("sustained 81 MB/s"), reference.is_some());
        assert_eq!(
            (1..7).any(|y| buf[(30, y)].symbol() == "┄"),
            reference.is_some()
        );
        assert_ne!(buf[(78, 6)].symbol(), " ");
        let mut redraw = buf.clone();
        let counter = cu29::monitoring::ScopedAllocCounter::new();
        (&graph).render(area, &mut redraw);
        assert_eq!(counter.allocated(), 0);
    }
}
