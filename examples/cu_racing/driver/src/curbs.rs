//! Survey of usable inside rumble strips on laguna-v1. Start (inclusive)
//! and end (exclusive) are fractional station indices. Left is positive.
//! The white band ends at 1.04 m. Adjacent surveyed curbs extend to 1.20 m.
//! T1 has paint only. Do not infer curb presence from the corner label.
pub const INSIDE: [(f32, f32, i8); 11] = [
    (75.4, 103.2, 1),
    (137.6, 153.8, -1),
    (191.8, 206.6, -1),
    (288.6, 310.2, 1),
    (375.8, 384., 1),
    (461.8, 465.4, -1),
    (478.4, 487.8, 1),
    (489.8, 497.4, -1),
    (515.4, 547.4, 1),
    (584.8, 596.2, -1),
    (640.2, 656.2, 1),
];
