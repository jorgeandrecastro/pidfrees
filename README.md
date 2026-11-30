# pidfrees

[![Crates.io](https://img.shields.io/crates/v/pidfrees.svg)](https://crates.io/crates/pidfrees)
[![License](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](LICENSE-MIT)
[![Docs.rs](https://docs.rs/pidfrees/badge.svg)](https://docs.rs/pidfrees/)

A `no_std`, allocation-free PID controller for embedded Rust. Includes output
saturation, anti-windup, derivative filtering, setpoint ramping, output
slew-rate limiting, manual/automatic control, feedforward, and runtime tuning.

## Features

- `no_std`; no heap allocation and no unsafe code.
- `f64` by default, or `f32` using a feature.
- Derivative on measurement to avoid setpoint kick.
- Optional first-order low-pass derivative filter.
- Conditional integration or back-calculation anti-windup.
- Output saturation and optional setpoint and output rate limits.
- Manual/automatic modes with bumpless manual-to-automatic transfer where possible.
- Feedforward, runtime gain tuning, and diagnostic snapshots.
- Caller-supplied `dt`; no dependency on a hardware timer.

## Installation

Default `f64`:

```toml
[dependencies]
pidfrees = "0.6"
```

For `f32`:

```toml
[dependencies]
pidfrees = { version = "0.6", default-features = false, features = ["f32"] }
```

Enable exactly one of `f32` or `f64`.

The examples below describe the current repository source.

## Advanced example

```rust
use pidfrees::{AntiWindup, PidConfig, PidController};

fn main() -> Result<(), pidfrees::PidError> {
    let config = PidConfig::new(2.0, 0.5, 0.1, 0.0, 100.0)
        .with_derivative_filter(0.02)
        .with_setpoint_rate_limit(10.0)
        .with_output_slew_rate(25.0)
        .with_anti_windup(AntiWindup::BackCalculation { gain: 2.0 });

    let mut pid = PidController::new(config)?;
    pid.set_target(60.0)?;
    let actuator = pid.update(12.0, 0.01)?;
    println!("Actuator command: {actuator}");
    Ok(())
}
```

## Manual / automatic transfer

```rust
use pidfrees::{ControlMode, PidConfig, PidController};

fn main() -> Result<(), pidfrees::PidError> {
    let mut pid = PidController::new(PidConfig::new(1.0, 0.0, 0.0, 0.0, 100.0))?;
    let measurement = 12.0;
    let dt = 0.01;

    pid.set_mode(ControlMode::Manual, measurement)?;
    pid.set_manual_output(25.0)?;
    let manual_command = pid.update(measurement, dt)?;

    // Seed the integral from the last applied output to minimize the bump.
    pid.set_mode(ControlMode::Automatic, measurement)?;
    let automatic_command = pid.update(measurement, dt)?;
    println!("Manual: {manual_command}, automatic: {automatic_command}");
    Ok(())
}
```

The transfer is bumpless only within the configured integral/output limits and
subject to output slew-rate limiting. The application must provide a current,
finite measurement at each mode transition.

## Timing and units

The caller supplies `dt` in seconds. Setpoint and output rate limits are
expressed in their respective units per second. Call `update` at the control
loop cadence and pass the measured elapsed time when timing jitter matters.

## Anti-windup

- `AntiWindup::Conditional`: freezes integration when the output is constrained
  and the error would drive it further into the constraint.
- `AntiWindup::BackCalculation { gain }`: tracks the difference between the
  applied and requested output. The gain is expressed in inverse seconds.

The integral contribution is also bounded by the configured output limits.
This is a pragmatic default; applications with unusual actuator bias or
asymmetric integral authority may need a separately configurable integral limit.

## Validation and error handling

Construction validates gains, limits, filter parameters, and rate limits.
Runtime methods reject non-finite values. `update` returns `PidError` for
non-finite samples or invalid time steps; it does not silently substitute a
zero control output.

## Build and test

```sh
cargo test
cargo test --no-default-features --features f32
cargo check --no-default-features --features f32
cargo check --no-default-features --features f64
cargo clippy --all-targets -- -D warnings
cargo fmt --all -- --check
```

## Scope

This crate implements the controller algorithm only. It does not provide
hardware timers, actuator drivers, sensor filtering beyond the derivative
filter, automatic gain tuning, or fixed-point arithmetic yet.
This is a control algorithm, not a safety-rated controller. Validate tuning,
actuator limits, sensor failure handling, watchdog behavior, and plant
response on the target system before deployment.

# 🛡️ License

Licensed under either of:

    MIT license (http://opensource.org/licenses/MIT)

    Apache License, Version 2.0 (http://www.apache.org/licenses/LICENSE-2.0)

at your option.

## 🦅 About

Developed by Jorge Andre Castro.
