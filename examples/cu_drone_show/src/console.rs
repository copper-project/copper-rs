//! Operator view of the last confirmed fleet state.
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
            if self.pending != Request::default() {
                for (pending, off) in self.pending.disable.iter_mut().zip(status.disabled()) {
                    *pending &= !off;
                }
                if let Some((cue, epoch)) = self.pending.cue
                    && status.epoch > epoch
                {
                    if status.cue == cue || !status.cue.accepts(cue) {
                        self.pending.cue = None;
                    } else {
                        self.pending.cue = Some((cue, status.epoch));
                    }
                }
                if self.pending == Request::default() {
                    self.message = "Confirmed";
                }
            }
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

    fn playback(&mut self, key: char) {
        let cue = match key {
            'a' => Cue::Cube,
            'd' => Cue::Landing,
            'r' => Cue::Cheetah,
            'h' => Cue::Helix,
            's' => Cue::Sphere,
            _ => return,
        };
        self.request_cue(cue);
    }

    fn request_cue(&mut self, cue: Cue) {
        if !self.linked() {
            self.message = "No live telemetry";
            return;
        }
        if !self.status.cue.accepts(cue)
            || (self.status.cue == Cue::Cube && !self.status.healed && cue != Cue::Landing)
        {
            self.message = "Wait for setup or landing";
            return;
        }
        self.pending.cue = Some((cue, self.status.epoch));
        self.message = "Awaiting confirmation";
    }

    fn available(&self, id: usize) -> bool {
        !radio::contains(&self.status.lights.disabled, id)
            && !radio::contains(&self.pending.disable, id)
    }

    fn toggle(&mut self, ids: impl Iterator<Item = usize> + Clone) {
        if !self.linked() {
            self.message = "No live telemetry";
            return;
        }
        let mut selected = self.selected;
        let add = ids
            .clone()
            .any(|id| self.available(id) && !radio::contains(&selected, id));
        for id in ids.filter(|&id| self.available(id)) {
            let bit = 1 << (id % 8);
            if add {
                selected[id / 8] |= bit;
            } else {
                selected[id / 8] &= !bit;
            }
        }
        self.selected = selected;
        self.message = "";
    }

    fn enter(&mut self) {
        if !self.linked() {
            self.message = "No live telemetry";
            return;
        }
        let mut mask = self.selected;
        for id in 0..COUNT {
            if !self.available(id) {
                mask[id / 8] &= !(1 << (id % 8));
            }
        }
        if mask == Mask::default() {
            self.message = "Select a live drone";
            return;
        }
        for (byte, add) in self.pending.disable.iter_mut().zip(mask) {
            *byte |= add;
        }
        self.selected = Mask::default();
        self.message = "Awaiting confirmation";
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

/// Keep Bevy and Copper log output out of the alternate terminal screen.
pub fn run_with_preview() -> io::Result<()> {
    use std::{
        fs,
        process::{Command, Stdio},
    };
    let logs = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("logs");
    fs::create_dir_all(&logs)?;
    let path = logs.join("preview.log");
    let log = fs::File::create(&path)?;
    let mut child = Command::new(std::env::current_exe()?)
        .arg("--sim")
        .stdin(Stdio::null())
        .stdout(log.try_clone()?)
        .stderr(log)
        .spawn()?;
    let result = run(|| match child.try_wait()? {
        None => Ok(true),
        Some(status) if status.success() => Ok(false),
        Some(status) => Err(io::Error::other(format!(
            "preview exited with {status}, see {}",
            path.display()
        ))),
    });
    if child.try_wait()?.is_none() {
        child.kill()?;
        child.wait()?;
    }
    result
}

pub fn run(mut running: impl FnMut() -> io::Result<bool>) -> io::Result<()> {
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
    while running()? {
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
