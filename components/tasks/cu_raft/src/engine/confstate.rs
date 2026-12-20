// Modified for Copper from TiKV raft-rs 0.7.0 (Apache-2.0).
// Copyright 2020 TiKV Project Authors. Licensed under Apache-2.0.

use crate::engine::protocol::ConfState;

fn eq_without_order(lhs: &[u64], rhs: &[u64]) -> bool {
    for l in lhs {
        if !rhs.contains(l) {
            return false;
        }
    }
    for r in rhs {
        if !lhs.contains(r) {
            return false;
        }
    }
    true
}

// Returns true if the inputs describe the same configuration.
#[must_use]
pub fn conf_state_eq(lhs: &ConfState, rhs: &ConfState) -> bool {
    lhs == rhs
        || (lhs.auto_leave == rhs.auto_leave
            && eq_without_order(&lhs.voters, &rhs.voters)
            && eq_without_order(&lhs.learners, &rhs.learners)
            && eq_without_order(&lhs.voters_outgoing, &rhs.voters_outgoing)
            && eq_without_order(&lhs.learners_next, &rhs.learners_next))
}
