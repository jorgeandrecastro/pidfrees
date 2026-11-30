# pidfrees

[![Crates.io](https://img.shields.io/crates/v/pidfrees.svg)](https://crates.io/crates/pidfrees)
[![License](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](LICENSE-MIT)
[![Docs.rs](https://docs.rs/pidfrees/badge.svg)](https://docs.rs/pidfrees/)

A `no_std`, allocation-free PID controller for embedded Rust. Includes output
saturation, anti-windup, derivative filtering, feedforward, runtime tuning,
and state inspection.

## Features

- `no_std`; no heap allocation and no unsafe code.
- `f64` by default, or `f32` using a feature.
- Derivative on measurement to avoid setpoint kick.
- Optional first-order low-pass derivative filter.
- Conditional integration or back-calculation anti-windup.
- Output clamping and feedforward.
- Runtime gain, target, integral, and feedforward updates.
- Caller-supplied `dt`; no dependency on a hardware timer.

## Installation

Default `f64`:

```toml
[dependencies]
pidfrees = "0.5"
```

For `f32`:

```toml
[dependencies]
pidfrees = { version = "0.5", default-features = false, features = ["f32"] }
```

Enable exactly one of `f32` or `f64`.

## Example

```rust
use pidfrees::{AntiWindup, PidConfig, PidController};

let config = PidConfig::new(2.0, 0.5, 0.1, 0.0, 100.0)
    .with_derivative_filter(0.02)
    .with_anti_windup(AntiWindup::BackCalculation { gain: 2.0 });

let mut pid = PidController::new(config)?;
pid.set_target(50.0)?;
let output = pid.update(10.0, 0.01)?;
# Ok::<(), pidfrees::PidError>(())
```

`dt` is expressed in seconds. Call `update` at a cadence appropriate for
your plant and pass the measured elapsed time between samples.

## Anti-windup

- `AntiWindup::Conditional`: freezes integration when the output is saturated
  and the error would drive it further into saturation.
- `AntiWindup::BackCalculation { gain }`: tracks the difference between the
  saturated and unsaturated output. The gain is expressed in inverse seconds.

The integral contribution is also bounded by the configured output limits.
This is a pragmatic default; applications with unusual actuator bias or
asymmetric integral authority may need a separately configurable integral limit.

## Validation and error handling

Construction validates gains, limits, and filter parameters. Runtime methods
reject non-finite values. `update` returns `PidError` for non-finite samples or
invalid time steps; it does not silently substitute a zero control output.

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
filter, automatic gain tuning, or fixed-point arithmetic yet. Validate and
tune every controller against the real plant, including actuator limits,
sampling jitter, sensor noise, and fail-safe behavior.

# 🛡️ License

Licensed under either of:

    MIT license (http://opensource.org/licenses/MIT)

    Apache License, Version 2.0 (http://www.apache.org/licenses/LICENSE-2.0)

at your option.

## 🦅 About

Developed by Jorge Andre Castro.
