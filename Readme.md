[![Docs.rs](https://docs.rs/pidfrees/badge.svg)](https://docs.rs/pidfrees/)
[![Crates.io](https://img.shields.io/crates/v/pidfrees.svg)](https://crates.io/crates/pidfrees)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/License-MIT%20or%20Apache--2.0-blue.svg)](https://opensource.org/licenses/MIT)
# Pidfrees

A **robust**, **high-performance**, and **secure** PID controller for Rust (std & no_std).

Optimized for embedded systems such as the **RP2040** (Pico), **Pico 2**, **STM32**, and **ESP32**.

## 🛡️ Mission

Pidfrees provides robust control logic while remaining strictly open source. This crate uses the **GPL-2.0-or-later** license to ensure that essential control algorithms remain a shared resource and are never privatized.

## ✨ Key Features

- **Adaptive Precision**: Choose `f64` for high precision (cloud/PC) or `f32` for lightning-fast performance on microcontrollers
- **Dynamic Tuning**: Update Kp, Ki, Kd, and the setpoint at runtime without resetting the controller
- **Explicit Feedforward**: Compensate for known disturbances using a hot-configurable feedforward term
- **Native no_std**: Built for bare-metal environments (Embassy, RTIC, custom kernels)
- **Guaranteed Robustness**: Built-in anti-windup protection and measurement-based derivative (PV) to prevent "derivative kicks"
- **Zero Overhead**: Zero-cost abstraction, with no binary overhead regardless of the chosen precision
- **Complete Safety**: `#![forbid(unsafe_code)]` for absolute confidence

## 📦 Installation

### Standard (f64 by default)

```toml
[dependencies]
pidfrees = "0.4"
```

### Ultra-Fast (f32 for RP2040 / Pico / ESP32)

```toml
[dependencies]
pidfrees = { version = "0.4", features = ["f32"] }
```

## 💡 Quick Start

```rust
use pidfrees::PidController;

// 1. Initialize: Kp, Ki, Kd, target, min_output, max_output
let mut pid = PidController::new(2.0, 0.5, 0.1, 50.0, 0.0, 100.0);

// 2. Calculate the output
let power = pid.update(45.0, 0.1);

// 3. Dynamic tuning - change the gains on the fly
pid.set_kp(1.5);
pid.set_target(60.0);
```

### ✨ What's New in Version 0.3.0

- Added a feedforward term to compensate for known disturbances and speed up convergence
- Added API helpers to read and adjust the controller state without starting from scratch
- Improved stability and robustness during transitions and saturation

### 🎮 Advanced Example: Gain Scheduling

```rust
// If your robot is carrying a heavy load, adjust the gains dynamically
if robot.is_carrying_load() {
    pid.set_kp(3.5);  // Increase the proportional gain
    pid.set_ki(0.8);  // Increase the integral gain to compensate for gravity
} else {
    pid.set_kp(2.0);  // Return to normal
    pid.set_ki(0.5);
}
```

## 📚 Full Documentation

See the [official documentation](https://docs.rs/pidfrees/) for detailed examples and the complete API.


You are free to use this code, but any modification or improvement **MUST be shared** with the community. This is the contract of software freedom.

## 📝 Changelog

For the complete version history, see the [CHANGELOG](CHANGELOG.md).


### Why Pidfrees?

In embedded systems, every CPU cycle and every byte of RAM counts. With the `f32` feature and dynamic tuning, pidfrees is one of the **lightest**, **most flexible**, and **safest** tools available for controlling your motors and sensors without compromising safety.


# 🛡️ License

Licensed under either of:

    MIT license (http://opensource.org/licenses/MIT)

    Apache License, Version 2.0 (http://www.apache.org/licenses/LICENSE-2.0)

at your option.

## 🦅 About

Developed by Jorge Andre Castro.