use super::{COUNT, Cue};
pub type Mask = [u8; COUNT.div_ceil(8)];

pub fn contains(mask: &Mask, id: usize) -> bool {
    mask[id / 8] & (1 << (id % 8)) != 0
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct Request {
    pub disable: Mask,
    /// Cue and the plan epoch seen by the operator.
    pub cue: Option<(Cue, u64)>,
}

#[derive(Clone, Copy)]
#[cfg_attr(
    not(target_arch = "wasm32"),
    derive(cu29::bincode::Encode, cu29::bincode::Decode),
    bincode(crate = "cu29::bincode")
)]
pub struct Colors {
    pub rgb: [[u8; 3]; COUNT],
    pub disabled: Mask,
    pub armed: Mask,
    pub stale: Mask,
}
impl Default for Colors {
    fn default() -> Self {
        Self {
            rgb: [[0; 3]; COUNT],
            disabled: Mask::default(),
            armed: Mask::default(),
            stale: [255; COUNT.div_ceil(8)],
        }
    }
}

#[derive(Clone, Copy, Default)]
#[cfg_attr(
    not(target_arch = "wasm32"),
    derive(cu29::bincode::Encode, cu29::bincode::Decode),
    bincode(crate = "cu29::bincode")
)]
pub struct Status {
    #[cfg(not(target_arch = "wasm32"))]
    pub session: [u8; 16],
    pub frame: u64,
    pub epoch: u64,
    pub lights: Colors,
    pub cue: Cue,
    pub healed: bool,
    pub matching: u8,
    pub changed: u8,
    pub conflict: bool,
    pub leader: Option<u8>,
    pub term: u64,
}

impl Status {
    pub fn launching(&self) -> bool {
        self.cue == Cue::Cube
            && (0..COUNT)
                .any(|id| !contains(&self.lights.disabled, id) && !contains(&self.lights.armed, id))
    }

    pub fn light(&self, id: usize) -> [u8; 3] {
        self.lights.rgb[id]
    }

    pub fn disabled(&self) -> Mask {
        self.lights.disabled
    }
}
