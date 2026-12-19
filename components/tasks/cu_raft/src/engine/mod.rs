// Modified for Copper from TiKV raft-rs 0.7.0 (Apache-2.0).
// Copyright 2019 TiKV Project Authors. Licensed under Apache-2.0.

// Copyright 2015 The etcd Authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Copper fork of TiKV raft-rs. See README.md for format and upstream details.
// The private upstream engine includes APIs outside the task's current subset.
#![allow(dead_code, clippy::field_reassign_with_default)]

mod change_types;
mod confstate;
#[cfg(test)]
mod fixtures;
pub mod protocol;
pub use change_types::*;
pub use confstate::conf_state_eq;

macro_rules! fatal {
    ($logger:expr, $msg:expr) => {{
        let owned_kv = ($logger).list();
        let s = crate::engine::util::format_kv_list(&owned_kv);
        if s.is_empty() {
            panic!("{}", $msg)
        } else {
            panic!("{}, {}", $msg, s)
        }
    }};
    ($logger:expr, $fmt:expr, $($arg:tt)+) => {{
        fatal!($logger, format_args!($fmt, $($arg)+))
    }};
}

mod confchange;
mod config;
mod errors;
mod log_unstable;
mod quorum;
#[cfg(test)]
pub mod raft;
#[cfg(not(test))]
mod raft;
mod raft_log;
pub mod raw_node;
mod read_only;
mod status;
pub mod storage;
mod tracker;
pub mod util;

pub use crate::engine::raft::{INVALID_ID, INVALID_INDEX, Raft, SoftState, StateRole};
pub use config::Config;
pub use errors::{Error, Result};
pub use quorum::joint::Configuration as JointConfig;
pub use quorum::majority::Configuration as MajorityConfig;

pub use raw_node::RawNode;
pub use status::Status;
pub use storage::{GetEntriesContext, Storage};
pub use tracker::{Inflights, Progress, ProgressState, ProgressTracker};
pub use util::majority;

#[cfg(test)]
fn default_logger() -> slog::Logger {
    slog::Logger::root(slog::Discard, slog::o!())
}

type DefaultHashBuilder = std::hash::BuildHasherDefault<rustc_hash::FxHasher>;
type HashMap<K, V> = std::collections::HashMap<K, V, DefaultHashBuilder>;
type HashSet<K> = std::collections::HashSet<K, DefaultHashBuilder>;
