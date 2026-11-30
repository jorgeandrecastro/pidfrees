#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

//! A deterministic, allocation-free PID controller for embedded systems.
//!
//! Includes derivative filtering, setpoint ramping, output slew-rate limiting,
//! feedforward, anti-windup, and bumpless manual/automatic transfer.
//!
//! The application supplies the elapsed time (`dt`) in seconds.
//!
//! # Example
//! ```
//! use pidfrees::{AntiWindup, PidConfig, PidController};
//!
//! let config = PidConfig::new(2.0, 0.5, 0.1, 0.0, 100.0)
//!     .with_derivative_filter(0.02)
//!     .with_setpoint_rate_limit(5.0)
//!     .with_output_slew_rate(20.0)
//!     .with_anti_windup(AntiWindup::BackCalculation { gain: 2.0 });
//!
//! let mut pid = PidController::new(config).unwrap();
//! pid.set_target(50.0).unwrap();
//! let output = pid.update(10.0, 0.01).unwrap();
//! assert!(output.is_finite());
//! ```
//!
//! Select `f32` with `--no-default-features --features f32`.

#[cfg(all(feature = "f32", feature = "f64"))]
compile_error!("features `f32` and `f64` are mutually exclusive");
#[cfg(not(any(feature = "f32", feature = "f64")))]
compile_error!("enable exactly one numeric feature: `f32` or `f64`");

/// Numeric type used by the controller.
#[cfg(feature = "f32")]
pub type Float = f32;
/// Numeric type used by the controller.
#[cfg(feature = "f64")]
pub type Float = f64;

mod controller;
mod error;

pub use controller::{
    AntiWindup, ControlMode, PidConfig, PidController, PidSnapshot,
};
pub use error::PidError;
