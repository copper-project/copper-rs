//! Deterministic minimum squared travel for a single formation change.
use cu_spatial_payloads::Point3f;
use cu29::units::si::{
    f64::Length,
    length::{meter, millimeter},
};
use pathfinding::kuhn_munkres::kuhn_munkres_min;
use pathfinding::matrix::Matrix;

/// Quantize once so every participant compares integer squared distances.
pub fn millimetres(position: Point3f) -> [i32; 3] {
    // Multiply by the exact scale. Dividing by 0.001f32 can shift half-way ties.
    let scale = Length::new::<meter>(1.).get::<millimeter>() as f32;
    [position.x, position.y, position.z].map(|x| (x.get::<meter>() * scale).round() as i32)
}

pub type DroneId = usize;
pub type SlotId = usize;

/// One position in millimetres per live drone and per destination slot.
#[derive(Clone, Default)]
pub struct Snapshot {
    pub members: Vec<(DroneId, [i32; 3])>,
    pub targets: Vec<(SlotId, [i32; 3])>,
}

/// Return the plan in drone ID order. Reject incomplete or ambiguous snapshots.
pub fn solve(snapshot: Snapshot) -> Vec<(DroneId, SlotId)> {
    let n = snapshot.members.len();
    if n == 0 || n != snapshot.targets.len() {
        return Vec::new();
    }
    // Canonicalize both axes so ties are independent of delivery order.
    let Snapshot {
        mut members,
        mut targets,
    } = snapshot;
    members.sort_unstable_by_key(|m| m.0);
    targets.sort_unstable_by_key(|t| t.0);
    if members.windows(2).any(|w| w[0].0 == w[1].0) || targets.windows(2).any(|w| w[0].0 == w[1].0)
    {
        return Vec::new();
    }
    let costs = Matrix::from_fn(n, n, |(row, col)| {
        let a = members[row].1;
        let b = targets[col].1;
        (0..3)
            .map(|i| (i64::from(a[i]) - i64::from(b[i])).pow(2))
            .sum::<i64>()
    });
    let (_, columns) = kuhn_munkres_min(&costs);
    members
        .into_iter()
        .zip(columns)
        .map(|((id, _), col)| (id, targets[col].0))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::formation::{COUNT, Cue};

    use rand::{SeedableRng, rngs::SmallRng, seq::SliceRandom};

    #[test]
    fn rounds_half_millimetres_away_from_zero() {
        assert_eq!(
            millimetres(Point3f::from_meters(0.0025, -0.0025, 1.0004)),
            [3, -3, 1000]
        );
    }

    fn points(cue: Cue, count: usize) -> Vec<(usize, [i32; 3])> {
        (0..count)
            .map(|i| (i, millimetres(cue.sample(i, 0, count))))
            .collect()
    }

    fn transition() -> Snapshot {
        Snapshot {
            members: points(Cue::Helix, COUNT),
            targets: points(Cue::Sphere, COUNT),
        }
    }

    fn repair() -> Snapshot {
        let mut members = points(Cue::Helix, COUNT);
        members.retain(|(id, _)| !matches!(id, 7 | 19 | 42..=49));
        let targets = points(Cue::Helix, members.len());
        Snapshot { members, targets }
    }

    fn check_replicas(mut snapshot: Snapshot) {
        let expected = solve(snapshot.clone());
        let ids: Vec<_> = expected.iter().map(|p| p.0).collect();
        assert_eq!(
            ids,
            snapshot.members.iter().map(|m| m.0).collect::<Vec<_>>()
        );
        let mut slots: Vec<_> = expected.iter().map(|p| p.1).collect();
        slots.sort_unstable();
        assert_eq!(
            slots,
            snapshot.targets.iter().map(|t| t.0).collect::<Vec<_>>()
        );
        let mut rng = SmallRng::seed_from_u64(42);
        for _ in 0..ids.len() {
            snapshot.members.shuffle(&mut rng);
            snapshot.targets.shuffle(&mut rng);
            assert_eq!(solve(snapshot.clone()), expected);
        }
    }

    #[test]
    fn replicas_agree_before_and_after_losses() {
        check_replicas(transition());
        check_replicas(repair());
    }

    #[test]
    fn equal_cost_ties_follow_sorted_ids() {
        let snapshot = Snapshot {
            members: vec![(3, [-1, 0, 0]), (17, [1, 0, 0])],
            targets: vec![(8, [0, 0, -1]), (90, [0, 0, 1])],
        };
        assert_eq!(solve(snapshot.clone()), [(3, 8), (17, 90)]);
        check_replicas(snapshot);
    }

    #[test]
    fn minimizes_total_cost_even_when_first_drone_prefers_the_other_slot() {
        let snapshot = Snapshot {
            members: vec![(2, [0, 0, 40000]), (4, [0, 0, 0])],
            targets: vec![(3, [0, 0, 0]), (9, [0, 0, 100000])],
        };
        assert_eq!(solve(snapshot), [(2, 9), (4, 3)]);
    }

    #[test]
    fn empty_single_and_invalid_snapshots() {
        let mut snapshot = Snapshot::default();
        assert!(solve(snapshot.clone()).is_empty());
        snapshot.members.push((89, [0; 3]));
        assert!(solve(snapshot.clone()).is_empty());
        snapshot.targets.push((13, [1; 3]));
        assert_eq!(solve(snapshot.clone()), [(89, 13)]);
        snapshot.members.push((90, [2; 3]));
        snapshot.targets.push((13, [3; 3]));
        assert!(solve(snapshot.clone()).is_empty());
        snapshot.targets[1].0 = 14;
        snapshot.members[1].0 = 89;
        assert!(solve(snapshot).is_empty());
    }
}
