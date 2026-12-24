use super::{COUNT, Console, Cue, Mask, Request, radio};

impl Console {
    pub(crate) fn acknowledge(&mut self) {
        if self.pending != Request::default() {
            for (pending, off) in self.pending.disable.iter_mut().zip(self.status.disabled()) {
                *pending &= !off;
            }
            if let Some((cue, epoch)) = self.pending.cue
                && self.status.epoch > epoch
            {
                if self.status.cue == cue || !self.status.cue.accepts(cue) {
                    self.pending.cue = None;
                } else {
                    self.pending.cue = Some((cue, self.status.epoch));
                }
            }
            if self.pending == Request::default() {
                self.message = "Confirmed";
            }
        }
    }

    pub(super) fn playback(&mut self, key: char) {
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

    pub(super) fn request_cue(&mut self, cue: Cue) {
        if !self.linked() {
            self.message = "No live telemetry";
            return;
        }
        if !self.status.cue.accepts(cue) || (self.status.launching() && cue != Cue::Landing) {
            self.message = "Wait for setup or landing";
            return;
        }
        self.pending.cue = Some((cue, self.status.epoch));
        self.message = "Awaiting confirmation";
    }

    pub(super) fn available(&self, id: usize) -> bool {
        !radio::contains(&self.status.lights.disabled, id)
            && !radio::contains(&self.pending.disable, id)
    }

    pub(super) fn toggle(&mut self, ids: impl Iterator<Item = usize> + Clone) {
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

    pub(super) fn enter(&mut self) {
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
