use crate::{Float, IntegralLimitsError, PidError};

/// Integral anti-windup strategy.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AntiWindup {
    /// Freeze integration when the requested output is constrained and the
    /// integral change would drive it farther into that constraint.
    Conditional,
    /// Correct the integrator using the difference between the requested and
    /// actually applied output.
    BackCalculation {
        /// Tracking gain in inverse seconds.
        gain: Float,
    },
}

/// Operating mode of the controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlMode {
    /// PID algorithm computes the actuator command.
    Automatic,
    /// The caller supplies the actuator command.
    Manual,
}

/// Immutable controller configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidConfig {
    kp: Float,
    ki: Float,
    kd: Float,
    output_min: Float,
    output_max: Float,
    integral_min: Float,
    integral_max: Float,
    integral_limits_explicit: bool,
    derivative_filter_time: Float,
    setpoint_rate_limit: Option<Float>,
    output_slew_rate: Option<Float>,
    anti_windup: AntiWindup,
}

impl PidConfig {
    /// Create a configuration. Output limits must satisfy `min < max`.
    pub const fn new(
        kp: Float,
        ki: Float,
        kd: Float,
        output_min: Float,
        output_max: Float,
    ) -> Self {
        Self {
            kp,
            ki,
            kd,
            output_min,
            output_max,
            integral_min: output_min,
            integral_max: output_max,
            integral_limits_explicit: false,
            derivative_filter_time: 0.0,
            setpoint_rate_limit: None,
            output_slew_rate: None,
            anti_windup: AntiWindup::Conditional,
        }
    }

    /// Set the derivative low-pass filter time constant in seconds.
    /// A value of zero disables filtering.
    pub fn with_derivative_filter(mut self, time_constant: Float) -> Self {
        self.derivative_filter_time = time_constant;
        self
    }

    /// Set independent integral contribution limits. By default, the output
    /// limits are used. Equal limits fix the integral at a constant value.
    pub fn with_integral_limits(
        mut self,
        min: Float,
        max: Float,
    ) -> Result<Self, IntegralLimitsError> {
        if !min.is_finite() || !max.is_finite() {
            return Err(IntegralLimitsError::NonFinite);
        }
        if min > max {
            return Err(IntegralLimitsError::InvalidOrder);
        }
        self.integral_min = min;
        self.integral_max = max;
        self.integral_limits_explicit = true;
        Ok(self)
    }

    /// Limit the rate of change of the internal setpoint, in setpoint units
    /// per second. `None` (the default) disables ramping.
    pub fn with_setpoint_rate_limit(mut self, units_per_second: Float) -> Self {
        self.setpoint_rate_limit = Some(units_per_second);
        self
    }

    /// Limit the rate of change of the applied output, in output units per
    /// second. `None` (the default) disables slew-rate limiting.
    pub fn with_output_slew_rate(mut self, units_per_second: Float) -> Self {
        self.output_slew_rate = Some(units_per_second);
        self
    }

    /// Select the anti-windup strategy.
    pub fn with_anti_windup(mut self, strategy: AntiWindup) -> Self {
        self.anti_windup = strategy;
        self
    }

    fn validate(&self) -> Result<(), PidError> {
        if !self.kp.is_finite()
            || !self.ki.is_finite()
            || !self.kd.is_finite()
            || !self.output_min.is_finite()
            || !self.output_max.is_finite()
            || !self.integral_min.is_finite()
            || !self.integral_max.is_finite()
            || !self.derivative_filter_time.is_finite()
        {
            return Err(PidError::NonFinite);
        }
        if self.output_min >= self.output_max {
            return Err(PidError::InvalidOutputLimits);
        }
        if self.derivative_filter_time < 0.0 {
            return Err(PidError::InvalidFilterTime);
        }
        if let Some(rate) = self.setpoint_rate_limit {
            if !rate.is_finite() {
                return Err(PidError::NonFinite);
            }
            if rate <= 0.0 {
                return Err(PidError::InvalidRateLimit);
            }
        }
        if let Some(rate) = self.output_slew_rate {
            if !rate.is_finite() {
                return Err(PidError::NonFinite);
            }
            if rate <= 0.0 {
                return Err(PidError::InvalidRateLimit);
            }
        }
        if let AntiWindup::BackCalculation { gain } = self.anti_windup {
            if !gain.is_finite() {
                return Err(PidError::NonFinite);
            }
            if gain < 0.0 {
                return Err(PidError::InvalidAntiWindupGain);
            }
        }
        Ok(())
    }
}

/// Read-only snapshot of the latest PID terms and output.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidSnapshot {
    /// Proportional contribution.
    pub proportional: Float,
    /// Integral contribution.
    pub integral: Float,
    /// Filtered derivative contribution.
    pub derivative: Float,
    /// Feedforward contribution.
    pub feedforward: Float,
    /// Sum before output saturation and slew-rate limiting.
    pub requested_output: Float,
    /// Output actually returned by `update`.
    pub applied_output: Float,
    /// Internal ramped setpoint used by the controller.
    pub ramped_setpoint: Float,
}

/// Stateful PID controller.
#[derive(Debug, Clone)]
pub struct PidController {
    config: PidConfig,
    target: Float,
    ramped_setpoint: Float,
    integral: Float,
    previous_measurement: Float,
    filtered_derivative_rate: Float,
    feedforward: Float,
    manual_output: Float,
    manual_output_pending: bool,
    last_output: Float,
    initialized: bool,
    mode: ControlMode,
    snapshot: PidSnapshot,
}

impl PidController {
    /// Construct and validate a controller.
    pub fn new(config: PidConfig) -> Result<Self, PidError> {
        config.validate()?;
        let zero = 0.0 as Float;
        Ok(Self {
            config,
            target: zero,
            ramped_setpoint: zero,
            integral: if config.integral_limits_explicit {
                zero.clamp(config.integral_min, config.integral_max)
            } else {
                zero
            },
            previous_measurement: zero,
            filtered_derivative_rate: zero,
            feedforward: zero,
            manual_output: zero,
            manual_output_pending: false,
            last_output: zero,
            initialized: false,
            mode: ControlMode::Automatic,
            snapshot: PidSnapshot {
                proportional: zero,
                integral: zero,
                derivative: zero,
                feedforward: zero,
                requested_output: zero,
                applied_output: zero,
                ramped_setpoint: zero,
            },
        })
    }

    /// Calculate the control output from a process measurement and elapsed
    /// time. `dt` is expressed in seconds.
    ///
    /// The derivative is taken on measurement. The first sample initializes
    /// measurement history, avoiding a derivative kick. In manual mode the
    /// returned value follows the configured manual command (subject to output
    /// limits and the optional output slew-rate limiter).
    pub fn update(&mut self, measurement: Float, dt: Float) -> Result<Float, PidError> {
        if !measurement.is_finite() || !dt.is_finite() {
            return Err(PidError::NonFinite);
        }
        if dt <= 0.0 {
            return Err(PidError::InvalidTimeStep);
        }

        let next_ramped = self.advance_setpoint(dt);
        if !next_ramped.is_finite() {
            return Err(PidError::NonFinite);
        }

        let first_sample = !self.initialized;
        let raw_derivative_rate = if first_sample || self.mode == ControlMode::Manual {
            0.0 as Float
        } else {
            -(measurement - self.previous_measurement) / dt
        };

        let derivative_rate = if self.mode == ControlMode::Manual {
            0.0
        } else if self.config.derivative_filter_time > 0.0 {
            let tau = self.config.derivative_filter_time;
            let alpha = if tau > dt {
                1.0 / (1.0 + dt / tau)
            } else {
                let ratio = tau / dt;
                ratio / (1.0 + ratio)
            };
            alpha * self.filtered_derivative_rate + (1.0 - alpha) * raw_derivative_rate
        } else {
            raw_derivative_rate
        };

        if !derivative_rate.is_finite() {
            return Err(PidError::NonFinite);
        }

        let (p, d, requested, applied, next_integral) = match self.mode {
            ControlMode::Manual => {
                let requested = self.manual_output;
                let applied = self.apply_output_limits(requested, dt);
                (
                    0.0 as Float,
                    0.0 as Float,
                    requested,
                    applied,
                    self.integral,
                )
            }
            ControlMode::Automatic => {
                let error = next_ramped - measurement;
                let p = self.config.kp * error;
                let d = self.config.kd * derivative_rate;
                let integral_change = self.config.ki * error * dt;
                let candidate_integral = self.integral + integral_change;
                let requested_candidate = p + candidate_integral + d + self.feedforward;
                if !error.is_finite()
                    || !candidate_integral.is_finite()
                    || !requested_candidate.is_finite()
                {
                    return Err(PidError::NonFinite);
                }
                let applied_candidate = self.apply_output_limits(requested_candidate, dt);

                let integral = match self.config.anti_windup {
                    AntiWindup::Conditional => {
                        let constrained_high =
                            requested_candidate > applied_candidate && integral_change > 0.0;
                        let constrained_low =
                            requested_candidate < applied_candidate && integral_change < 0.0;
                        if constrained_high || constrained_low {
                            self.integral
                        } else {
                            candidate_integral
                        }
                    }
                    AntiWindup::BackCalculation { gain } => {
                        candidate_integral + gain * (applied_candidate - requested_candidate) * dt
                    }
                };
                if !integral.is_finite() {
                    return Err(PidError::NonFinite);
                }
                let integral = integral.clamp(self.config.integral_min, self.config.integral_max);

                let requested = p + integral + d + self.feedforward;
                let applied = self.apply_output_limits(requested, dt);
                (p, d, requested, applied, integral)
            }
        };

        if !p.is_finite()
            || !d.is_finite()
            || !requested.is_finite()
            || !applied.is_finite()
            || !next_integral.is_finite()
        {
            return Err(PidError::NonFinite);
        }

        self.ramped_setpoint = next_ramped;
        self.integral = next_integral;
        self.previous_measurement = measurement;
        self.filtered_derivative_rate = derivative_rate;
        self.initialized = true;
        self.last_output = applied;
        self.snapshot = PidSnapshot {
            proportional: p,
            integral: self.integral,
            derivative: d,
            feedforward: self.feedforward,
            requested_output: requested,
            applied_output: applied,
            ramped_setpoint: self.ramped_setpoint,
        };
        Ok(applied)
    }

    fn advance_setpoint(&self, dt: Float) -> Float {
        let Some(rate) = self.config.setpoint_rate_limit else {
            return self.target;
        };
        let max_step = rate * dt;
        let difference = self.target - self.ramped_setpoint;
        if difference > max_step {
            self.ramped_setpoint + max_step
        } else if difference < -max_step {
            self.ramped_setpoint - max_step
        } else {
            self.target
        }
    }

    fn apply_output_limits(&self, requested: Float, dt: Float) -> Float {
        let requested = requested.clamp(self.config.output_min, self.config.output_max);
        let Some(rate) = self.config.output_slew_rate else {
            return requested;
        };
        let max_step = rate * dt;
        let difference = requested - self.last_output;
        if difference > max_step {
            self.last_output + max_step
        } else if difference < -max_step {
            self.last_output - max_step
        } else {
            requested
        }
    }

    /// Set the requested target. With setpoint ramping enabled, the internal
    /// setpoint approaches this target at the configured rate on each update.
    pub fn set_target(&mut self, target: Float) -> Result<(), PidError> {
        if !target.is_finite() {
            return Err(PidError::NonFinite);
        }
        self.target = target;
        if self.config.setpoint_rate_limit.is_none() {
            self.ramped_setpoint = target;
        }
        Ok(())
    }

    /// Return the requested target.
    pub const fn target(&self) -> Float {
        self.target
    }

    /// Return the current internal ramped setpoint.
    pub const fn ramped_setpoint(&self) -> Float {
        self.ramped_setpoint
    }

    /// Return the current operating mode.
    pub const fn mode(&self) -> ControlMode {
        self.mode
    }

    /// Set the manual actuator command. It is clamped to output limits and
    /// passed through the output slew-rate limiter during `update`. A command
    /// set in automatic mode is used on the next switch to manual mode.
    pub fn set_manual_output(&mut self, output: Float) -> Result<(), PidError> {
        if !output.is_finite() {
            return Err(PidError::NonFinite);
        }
        self.manual_output = output.clamp(self.config.output_min, self.config.output_max);
        self.manual_output_pending = self.mode == ControlMode::Automatic;
        Ok(())
    }

    /// Switch operating mode.
    ///
    /// On a manual-to-automatic transition, the integral is initialized so
    /// that the unsaturated PID sum starts at the last applied output
    /// (`last_output - P - feedforward`). This is bumpless to the extent
    /// allowed by integral and output limits. Derivative history is reset to
    /// the supplied measurement to prevent a derivative kick.
    /// On an automatic-to-manual transition, the last applied output is used
    /// unless a manual command was explicitly set while in automatic mode.
    pub fn set_mode(&mut self, mode: ControlMode, measurement: Float) -> Result<(), PidError> {
        if !measurement.is_finite() {
            return Err(PidError::NonFinite);
        }
        if self.mode == mode {
            return Ok(());
        }

        if mode == ControlMode::Automatic {
            let p = self.config.kp * (self.ramped_setpoint - measurement);
            let seeded_integral = self.last_output - p - self.feedforward;
            if !p.is_finite() || !seeded_integral.is_finite() {
                return Err(PidError::NonFinite);
            }
            self.integral =
                seeded_integral.clamp(self.config.integral_min, self.config.integral_max);
            self.previous_measurement = measurement;
            self.filtered_derivative_rate = 0.0 as Float;
            self.initialized = true;
        } else if !self.manual_output_pending {
            self.manual_output = self.last_output;
        }

        self.manual_output_pending = false;
        self.mode = mode;
        Ok(())
    }

    /// Update all three PID gains.
    pub fn set_gains(&mut self, kp: Float, ki: Float, kd: Float) -> Result<(), PidError> {
        if !kp.is_finite() || !ki.is_finite() || !kd.is_finite() {
            return Err(PidError::NonFinite);
        }
        self.config.kp = kp;
        self.config.ki = ki;
        self.config.kd = kd;
        Ok(())
    }

    /// Set the proportional gain.
    pub fn set_kp(&mut self, value: Float) -> Result<(), PidError> {
        self.set_gains(value, self.config.ki, self.config.kd)
    }

    /// Set the integral gain.
    pub fn set_ki(&mut self, value: Float) -> Result<(), PidError> {
        self.set_gains(self.config.kp, value, self.config.kd)
    }

    /// Set the derivative gain.
    pub fn set_kd(&mut self, value: Float) -> Result<(), PidError> {
        self.set_gains(self.config.kp, self.config.ki, value)
    }

    /// Set the additive feedforward contribution.
    pub fn set_feedforward(&mut self, value: Float) -> Result<(), PidError> {
        if !value.is_finite() {
            return Err(PidError::NonFinite);
        }
        self.feedforward = value;
        Ok(())
    }

    /// Return the feedforward contribution.
    pub const fn feedforward(&self) -> Float {
        self.feedforward
    }

    /// Set the integral contribution, clamped to the configured integral limits.
    pub fn set_integral(&mut self, value: Float) -> Result<(), PidError> {
        if !value.is_finite() {
            return Err(PidError::NonFinite);
        }
        self.integral = value.clamp(self.config.integral_min, self.config.integral_max);
        Ok(())
    }

    /// Return the integral contribution.
    pub const fn integral(&self) -> Float {
        self.integral
    }

    /// Return configured output limits.
    pub const fn output_limits(&self) -> (Float, Float) {
        (self.config.output_min, self.config.output_max)
    }

    /// Return the latest diagnostic snapshot.
    pub const fn snapshot(&self) -> PidSnapshot {
        self.snapshot
    }

    /// Reset controller state, preserving configuration and requested target.
    pub fn reset(&mut self) {
        let zero = 0.0 as Float;
        self.ramped_setpoint = if self.config.setpoint_rate_limit.is_none() {
            self.target
        } else {
            zero
        };
        self.integral = if self.config.integral_limits_explicit {
            zero.clamp(self.config.integral_min, self.config.integral_max)
        } else {
            zero
        };
        self.previous_measurement = zero;
        self.filtered_derivative_rate = zero;
        self.feedforward = zero;
        self.manual_output = zero;
        self.manual_output_pending = false;
        self.last_output = zero;
        self.initialized = false;
        self.mode = ControlMode::Automatic;
        self.snapshot = PidSnapshot {
            proportional: zero,
            integral: zero,
            derivative: zero,
            feedforward: zero,
            requested_output: zero,
            applied_output: zero,
            ramped_setpoint: self.ramped_setpoint,
        };
    }
}
