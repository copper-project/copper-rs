//! # Runtime feature flags
//!
//! - `std` enables host tasks, scheduling, and ordinary heap-backed pools.
//! - `mmap` (default) adds mapped file logging, debugging, and replay to `std`.
//! - `mmap-fsync` synchronizes mapped files on section flush.
//! - `mmap-writeback-stats` samples Linux writeback for mapped logs.
//! - `uring` enables the Linux io_uring writer and automatic shared writes for `CuHandle<Vec<u8>>`.
//! - `shared-memory` enables `std` and file-backed pools for interprocess transfers.
//!   The Python task and Isaac Sim enable it. It is independent of log storage.
//!
//! With defaults disabled, enable `mmap` for file APIs or use a custom logger.
//! Disable all features for the core `no_std` runtime.
//!
#![doc = include_str!("../README.md")]
#![cfg_attr(docsrs, feature(doc_cfg))]
#![cfg_attr(not(feature = "std"), no_std)]

#[cfg(all(feature = "parallel-rt", not(feature = "std")))]
compile_error!("feature `parallel-rt` requires `std`");

extern crate alloc;
extern crate self as cu29;

#[doc(hidden)]
pub use paste::paste as __cu29_paste;

pub mod app;
#[cfg(feature = "std")]
mod app_sim;
#[cfg(feature = "std")]
#[doc(hidden)]
pub mod arena;
pub mod clock_sync;
pub mod config;
pub mod context;
pub mod continuity;
pub mod copperlist;
#[doc(hidden)]
pub mod copperlist_codec;
#[cfg(feature = "std")]
pub mod cuasynctask; // no no-std version yet
pub mod cubridge;
pub mod curuntime;
pub mod cutask;
pub mod cutask_anytime;
#[cfg(feature = "mmap")]
pub mod debug;
#[cfg(feature = "mmap")]
pub mod distributed_replay;
#[doc(hidden)]
pub mod fanout;
pub(crate) mod log;
pub mod logcodec;
#[cfg(feature = "telemetry")]
pub mod manual_output;
pub mod monitoring;
#[cfg(feature = "std")]
#[cfg_attr(not(feature = "parallel-rt"), doc(hidden))]
pub mod parallel_rt;
pub mod payload;
pub mod planner;
#[cfg(feature = "std")]
pub mod pool;
pub mod reflect;
#[cfg(feature = "remote-debug")]
pub mod remote_debug;
#[cfg(feature = "std")]
pub mod replay;
pub mod resource;
#[cfg(feature = "std")]
pub mod simulation;
pub(crate) mod sync_compat;
#[cfg(feature = "std")]
pub mod thread_pool;

#[cfg(feature = "self-describing-logs")]
#[doc(hidden)]
pub mod catalog;
