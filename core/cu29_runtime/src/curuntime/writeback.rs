use cu29_unifiedlog::io_stats::LogIoMonitor;

pub(super) struct Admission {
    io: LogIoMonitor,
    interval: u32,
    credit: f64,
}

impl Admission {
    pub fn new(io: LogIoMonitor, lag_ms: u32, interval: u32) -> Self {
        io.set_shedding_lag_target_ms(lag_ms);
        Self {
            io,
            interval,
            credit: 0.0,
        }
    }

    /// Keep a handoff slot available for the next captured frame while ordinary output is saturated.
    pub fn reserves_keyframe_slot(&self) -> bool {
        self.interval > 0
    }

    pub fn submitted(&self) {
        self.io.copperlist_submitted();
    }

    pub fn shed(&mut self, id: u64) -> bool {
        let target = self.io.drop_target();
        shed_at_phase(&mut self.credit, target, id, self.interval)
    }
}

impl Drop for Admission {
    fn drop(&mut self) {
        self.io.set_shedding_lag_target_ms(0);
    }
}

fn shed_at_phase(credit: &mut f64, target: f64, id: u64, interval: u32) -> bool {
    if target <= 0.0 {
        *credit = 0.0;
        return false;
    }
    let weight = if interval <= 2 {
        target
    } else {
        let phase = (id % u64::from(interval)).saturating_sub(1) as f64 / f64::from(interval - 2);
        let half = 0.75 * phase * (2.0 - phase);
        if target <= 0.5 {
            2.0 * target * half
        } else {
            half + (2.0 * target - 1.0) * (1.0 - half)
        }
    };
    *credit += weight;
    if *credit >= 1.0 {
        *credit -= 1.0;
        true
    } else {
        false
    }
}

#[test]
fn half_rate_preserves_visibility_throughout_ten_second_intervals() {
    let mut credit = 0.0;
    let mut consecutive = 0;
    let mut drops = 0;
    for id in 0..3000 {
        if id % 300 != 0 && shed_at_phase(&mut credit, 0.5, id, 300) {
            consecutive += 1;
            drops += 1;
            assert!(consecutive <= 3);
        } else {
            consecutive = 0;
        }
    }
    assert!((1480..=1500).contains(&drops));
}

#[test]
fn inactive_or_expired_pressure_clears_partial_credit() {
    let mut credit = 0.9;
    assert!(!shed_at_phase(&mut credit, 0.0, 299, 300));
    assert_eq!(credit, 0.0);
}
