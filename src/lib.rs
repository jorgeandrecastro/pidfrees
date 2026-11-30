#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

//! `no_std` PID controllers for embedded systems.
//!
//! Version 0.7 adds checked Q16.16 and Q32.32 fixed-point arithmetic.
//! Arithmetic overflow is reported rather than silently wrapping.
//!
//! # Fixed-point example
//! ```
//! use pidfrees::{FixedPid, FixedPidConfig, Q16_16};
//! let cfg = FixedPidConfig::new(
//!     Q16_16::from_num(2).unwrap(), Q16_16::from_num(1).unwrap(),
//!     Q16_16::ZERO, Q16_16::ZERO, Q16_16::from_num(100).unwrap(),
//! ).unwrap();
//! let mut pid = FixedPid::new(cfg);
//! pid.set_target(Q16_16::from_num(25).unwrap());
//! let dt = Q16_16::from_ratio(1, 100).unwrap();
//! let output = pid.update(Q16_16::from_num(10).unwrap(), dt).unwrap();
//! assert!(output <= Q16_16::from_num(100).unwrap());
//! ```
//!
//! Select `f32` with `--no-default-features --features f32`.

#[cfg(all(feature = "f32", feature = "f64"))]
compile_error!("features `f32` and `f64` are mutually exclusive");
#[cfg(not(any(feature = "f32", feature = "f64")))]
compile_error!("enable exactly one floating-point feature: `f32` or `f64`");

/// Numeric type used by the floating-point controller.
#[cfg(feature = "f32")]
pub type Float = f32;
/// Numeric type used by the floating-point controller.
#[cfg(feature = "f64")]
pub type Float = f64;

pub mod benchmark;
mod controller;
mod error;
mod fixed;
mod fixed_controller;

pub use controller::{AntiWindup, ControlMode, PidConfig, PidController, PidSnapshot};
pub use error::{IntegralLimitsError, PidError};
pub use fixed::{Fixed, FixedError, Q16_16, Q32_32};
pub use fixed_controller::{
    FixedAntiWindup, FixedPid, FixedPidConfig, FixedPidConfigError, FixedPidError, FixedPidSnapshot,
};
