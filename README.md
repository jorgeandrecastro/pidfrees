# pidfrees

[![Crates.io](https://img.shields.io/crates/v/pidfrees.svg)](https://crates.io/crates/pidfrees)
[![License](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](LICENSE-MIT)
[![Docs.rs](https://docs.rs/pidfrees/badge.svg)](https://docs.rs/pidfrees/)

A `no_std`, allocation-free PID controller for embedded Rust, with floating-point
and checked fixed-point implementations.

## Version 0.7 features

- `no_std`; no heap allocation and no unsafe code.
- `f64` by default, or `f32` using a feature.
- Both controllers provide output saturation, independent integral limits,
  conditional and back-calculation anti-windup, derivative filtering,
  manual/automatic modes, and diagnostic snapshots.
- Q16.16 and Q32.32 fixed-point arithmetic reports overflow and division by zero.
- Failed fixed-point updates leave controller state unchanged.
- Target-side cycle-measurement helper using a caller-provided counter.
- Floating-point controller:
  - Optional setpoint ramping and output slew-rate limiting.
  - Feedforward and runtime gain tuning.
- Derivative on measurement to avoid a setpoint derivative kick.
- Caller-supplied `dt`; no dependency on a hardware timer.

## Installation

Default `f64`:

```toml
[dependencies]
pidfrees = "0.7"
```

For `f32`:

```toml
[dependencies]
pidfrees = { version = "0.7", default-features = false, features = ["f32"] }
```

Enable exactly one of `f32` or `f64`. Fixed-point types are available with
either feature selection.

The examples below describe the current repository source.

## Floating-point example

```rust
use pidfrees::{AntiWindup, PidConfig, PidController};

fn main() -> Result<(), pidfrees::PidError> {
    let config = PidConfig::new(2.0, 0.5, 0.1, 0.0, 100.0)
        .with_derivative_filter(0.02)
        .with_integral_limits(-50.0, 50.0)
        .expect("valid integral limits")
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

The transfer is bumpless only where the configured integral limits can match
the last output. The next update can change the output through integration,
setpoint ramping, measurement changes, or output slew-rate limiting. The
application must provide a current, finite measurement at each transition.

On entry to manual mode, the last output is retained unless a manual command
was set in automatic mode. A preselected command is used on the next transition.

## Timing and units

The caller supplies `dt` in seconds. Setpoint and output rate limits are
expressed in their respective units per second. Call `update` at the control
loop cadence and pass the measured elapsed time when timing jitter matters.

## Anti-windup

- `AntiWindup::Conditional`: freezes integration when the output is constrained
  and the integral change would drive it further into the constraint.
- `AntiWindup::BackCalculation { gain }`: tracks the difference between the
  applied and requested output. The gain is expressed in inverse seconds.

Integral limits default to the output limits. Configure them independently
with `PidConfig::with_integral_limits` or `FixedPid::set_integral_limits`.
For fixed-point back-calculation, use `FixedAntiWindup::BackCalculation` with
`FixedPid::set_anti_windup`.

## Floating-point validation and error handling

`with_integral_limits` returns `IntegralLimitsError` for non-finite or
inverted limits. Controller construction validates gains, output limits,
filter parameters, and rate limits.
Runtime methods reject non-finite values. `update` returns `PidError` for
non-finite samples or invalid time steps; it does not silently substitute a
zero control output.

## Fixed-point formats

| Type | Storage | Fraction bits | Approximate range | Resolution |
|---|---:|---:|---:|---:|
| `Q16_16` | `i32` | 16 | -32768 to 32767.99998 | 1/65536 |
| `Q32_32` | `i64` | 32 | -2147483648 to 2147483647.9999999998 | 1/4294967296 |

## Fixed-point PID

```rust
use pidfrees::{FixedAntiWindup, FixedPid, FixedPidConfig, FixedPidError, Q16_16};

fn main() -> Result<(), FixedPidError> {
    let config = FixedPidConfig::new(
        Q16_16::from_num(2)?,
        Q16_16::from_ratio(1, 2)?,
        Q16_16::ZERO,
        Q16_16::ZERO,
        Q16_16::from_num(100)?,
    )?;
    let mut pid = FixedPid::new(config);
    pid.set_integral_limits(Q16_16::from_num(-50)?, Q16_16::from_num(50)?)
        .expect("valid integral limits");
    pid.set_derivative_filter(Q16_16::from_ratio(1, 10)?)
        .expect("valid filter time");
    pid.set_anti_windup(FixedAntiWindup::BackCalculation { gain: Q16_16::ONE })
        .expect("valid tracking gain");
    pid.set_target(Q16_16::from_num(30)?);
    let dt = Q16_16::from_ratio(1, 100)?;
    let output = pid.update(Q16_16::from_num(12)?, dt)?;
    println!("Actuator command: {}", output.to_f64());
    Ok(())
}
```

Replace `Q16_16` with `Q32_32` for a wider integer range and more fractional
precision. For checked arithmetic methods such as `checked_add`, bring the
`Fixed` trait into scope.

`FixedPid::set_mode` and `FixedPid::set_manual_output` provide the same manual
and automatic modes; transfer accuracy is limited by quantization and integral
bounds. Optional fixed-point configuration methods return
`FixedPidConfigError` when their parameters are invalid.

## Fixed-point overflow policy

Arithmetic operations report `FixedError::Overflow` or
`FixedError::DivisionByZero` rather than silently wrapping. `FixedPid::update`
maps arithmetic failures to `FixedPidError::Arithmetic` and leaves dynamic
controller state unchanged on failure.

Output saturation is separate from arithmetic overflow. Multiplication and
division truncate fractional results toward zero; include this quantization
behavior in the controller's error budget.

## Target-side measurements

Use `pidfrees::benchmark::measure` with a counter callback supplied by the
platform or HAL. See [`benches/riscv/README.md`](benches/riscv/README.md).
The crate does not assume permission to access RISC-V `mcycle`.

The `cargo bench --bench fixed_pid` command runs a fixed-point simulation; it
does not currently measure execution time or processor cycles.

## Build and test

```sh
cargo test
cargo test --no-default-features --features f32
cargo check --no-default-features --features f32
cargo check --no-default-features --features f64
cargo clippy --all-targets -- -D warnings
cargo clippy --all-targets --no-default-features --features f32 -- -D warnings
cargo fmt --all -- --check
```

## Scope

This crate implements the controller algorithm only. It does not provide
hardware timers, actuator drivers, sensor filtering beyond the derivative
filter, or automatic gain tuning.
This is a control algorithm, not a safety-rated controller. Validate tuning,
numeric ranges, quantization, actuator limits, timing, sensor failure handling,
watchdog behavior, and plant response on the target system before deployment.

# 🛡️ License

Licensed under either of:

    MIT license (http://opensource.org/licenses/MIT)

    Apache License, Version 2.0 (http://www.apache.org/licenses/LICENSE-2.0)

at your option.

## 🦅 About

Developed by Jorge Andre Castro.