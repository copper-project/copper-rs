//! Operator view of the last confirmed fleet state.
mod actions;
mod ui;
use super::{
    COUNT, Cue,
    radio::{self, Controls, MTU, Mask, Request, Status, controls},
};
use crossterm::{
    cursor,
    event::{
        self, DisableMouseCapture, EnableMouseCapture, Event, KeyCode, KeyEventKind, KeyModifiers,
        MouseButton, MouseEventKind,
    },
    execute,
    style::ResetColor,
    terminal,
};
use cu29::{
    bincode,
    logstream::{CuStreamTx, CuStreamTxError},
    teleops::{ReturnTx, Teleops},
};
use std::{
    io,
    net::UdpSocket,
    time::{Duration, Instant},
};

#[derive(Debug)]
struct Uplink(UdpSocket);
impl CuStreamTx for Uplink {
    fn try_send(&mut self, packet: &[u8]) -> Result<(), CuStreamTxError> {
        self.0
            .send(packet)
            .map(|_| ())
            .map_err(|_| CuStreamTxError::WouldBlock)
    }
}

type Operator = controls::Operator<ReturnTx<Uplink, MTU>>;

#[derive(Default)]
struct Console {
    status: Status,
    received: Option<Instant>,
    operator: Option<Operator>,
    pending: Request,
    selected: Mask,
    message: &'static str,
    targets: ui::Targets,
}

impl Console {
    fn linked(&self) -> bool {
        self.received
            .is_some_and(|t| t.elapsed() < Duration::from_millis(600))
    }

    fn read(&mut self, socket: &UdpSocket) -> io::Result<()> {
        let mut packet = [0; radio::STATUS_MTU + 1];
        for _ in 0..8 {
            let Ok(n) = socket.recv(&mut packet) else {
                break;
            };
            let Ok((status, len)) =
                bincode::decode_from_slice::<Status, _>(&packet[..n], bincode::config::standard())
            else {
                continue;
            };
            if len != n || n > radio::STATUS_MTU || status.frame == 0 {
                continue;
            }
            if status.session != self.status.session {
                if status.session < self.status.session {
                    continue;
                }
                self.operator = Some(Controls::operator(
                    ReturnTx::new(Uplink(socket.try_clone()?), status.session),
                    None,
                ));
                self.pending = Request::default();
                self.message = "";
            } else if status.frame <= self.status.frame {
                continue;
            }
            if !self.linked() {
                self.pending = Request::default();
            }
            self.status = status;
            self.received = Some(Instant::now());
            self.acknowledge();
        }
        Ok(())
    }

    fn submit(&mut self) {
        if !self.linked() {
            if self.pending != Request::default() {
                self.message = "Link lost. Check IDs before retrying.";
            }
            self.pending = Request::default();
        } else if let Some(op) = &mut self.operator
            && self.pending != Request::default()
        {
            let mut update = controls::Update {
                disable: (self.pending.disable != Mask::default())
                    .then(|| op.sampler.sample(self.pending.disable)),
                cue: self.pending.cue.map(|v| op.sampler.sample(v)),
            };
            if op.submit(self.status.frame, &mut update).is_err() {
                self.message = "Retrying";
            }
        }
    }
}

struct Screen;
impl Drop for Screen {
    fn drop(&mut self) {
        let _ = execute!(
            io::stdout(),
            DisableMouseCapture,
            ResetColor,
            cursor::Show,
            terminal::LeaveAlternateScreen
        );
        let _ = terminal::disable_raw_mode();
    }
}

pub fn run(mut running: impl FnMut() -> bool) -> io::Result<()> {
    let socket = radio::endpoint(radio::TUI, radio::SIM)?;
    // Lamp colors carry fleet state even when the launcher suppresses colored logs.
    crossterm::style::force_color_output(true);
    terminal::enable_raw_mode()?;
    let _screen = Screen;
    let mut out = io::stdout();
    execute!(
        out,
        terminal::EnterAlternateScreen,
        EnableMouseCapture,
        cursor::Hide
    )?;
    let mut terminal = ratatui::Terminal::new(ratatui::backend::CrosstermBackend::new(out))?;
    let mut console = Console::default();
    while running() {
        console.read(&socket)?;
        console.submit();
        terminal.draw(|frame| console.draw(frame))?;
        if !event::poll(Duration::from_millis(40))? {
            continue;
        }
        match event::read()? {
            Event::Mouse(mouse) if mouse.kind == MouseEventKind::Down(MouseButton::Left) => {
                if console.click(mouse.column, mouse.row) {
                    break;
                }
            }
            Event::Key(key) if key.kind != KeyEventKind::Release => match key.code {
                KeyCode::Char('q' | 'Q') | KeyCode::Esc => break,
                KeyCode::Char(c @ ('a' | 'A' | 'd' | 'D' | 'r' | 'R' | 'h' | 's' | 'H' | 'S'))
                    if key.kind == KeyEventKind::Press =>
                {
                    console.playback(c.to_ascii_lowercase())
                }
                KeyCode::Char('c') if key.modifiers.contains(KeyModifiers::CONTROL) => break,
                KeyCode::Enter => console.enter(),
                KeyCode::Char('c' | 'C') => {
                    console.selected = Mask::default();
                    console.message = "";
                }
                _ => {}
            },
            _ => {}
        }
    }
    Ok(())
}
