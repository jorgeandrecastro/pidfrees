# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.3.0] - 2026-07-25

### Added
- Added support for a feedforward term to compensate for known disturbances
- Added API helpers for hot configuration: `set_feedforward`, `get_feedforward`, `clear_feedforward`, `get_integral`, `set_integral`, as well as gain and limit getters

### Changed
- Improved controller stability during transitions, saturation, and variable disturbances
- Updated documentation with the new configuration and usage options

### Fixed
- Strengthened anti-windup behavior and first-call handling to prevent abrupt reactions

## [0.2.1] - 2026-04-27

### Added
- Improved the documentation and README style

## [0.2.0] - 2026-XX-XX

### Added
- **Safety**: Complete protection with `#![forbid(unsafe_code)]`
- **Performance**: Aggressive optimization with `opt-level = 3`
- **Dynamic Tuning** ✨: Update Kp, Ki, Kd, and the setpoint at runtime without resetting the controller

### Changed
- Optimized compilation for maximum speed

## [0.1.5] - 2026-XX-XX

### Fixed
- **Anti-Derivative Kick**: Added the `first_run` flag to prevent output spikes on the first `update()` call
- The controller now initializes `last_measurement` with the first observed value
- Very smooth startup for motors and actuators

### Added
- Native `no_std` support for bare-metal environments
- Built-in anti-windup robustness

## [0.1.4] - 2026-XX-XX

### Added
- `f32` feature for lightning-fast performance on microcontrollers (RP2040, Pico, ESP32)

## Previous Versions

- **0.1.3** and earlier: See the Git history for details
