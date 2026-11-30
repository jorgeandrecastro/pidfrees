//! Fixed-point PID implementation.

use crate::{ControlMode, Fixed, FixedError};

/// Errors returned by the fixed-point PID controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixedPidError {
    /// Output limits are invalid.
    InvalidOutputLimits,
    /// A checked arithmetic operation overflowed or divided by zero.
    Arithmetic(FixedError),
    /// The time step must be strictly positive.
    InvalidTimeStep,
}

/// Errors when configuring optional fixed-point controller features.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixedPidConfigError {
    /// The lower integral limit exceeds the upper limit.
    InvalidIntegralLimits,
    /// The derivative filter time constant must be non-negative.
    InvalidFilterTime,
    /// The back-calculation gain must be non-negative.
    InvalidAntiWindupGain,
}

/// Fixed-point integral anti-windup strategy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixedAntiWindup<F: Fixed> {
    /// Freeze integration when its change would deepen output saturation.
    Conditional,
    /// Feed the difference between applied and requested output into the integral.
    BackCalculation {
        /// Non-negative tracking gain in inverse seconds.
        gain: F,
    },
}

impl From<FixedError> for FixedPidError {
    fn from(value: FixedError) -> Self {
        Self::Arithmetic(value)
    }
}

/// Fixed-point PID configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedPidConfig<F: Fixed> {
    /// Proportional gain.
    pub kp: F,
    /// Integral gain per second.
    pub ki: F,
    /// Derivative gain in seconds.
    pub kd: F,
    /// Minimum actuator output.
    pub output_min: F,
    /// Maximum actuator output.
    pub output_max: F,
}

impl<F: Fixed> FixedPidConfig<F> {
    /// Construct a configuration with validated output limits.
    pub fn new(kp: F, ki: F, kd: F, output_min: F, output_max: F) -> Result<Self, FixedPidError> {
        if output_min >= output_max {
            return Err(FixedPidError::InvalidOutputLimits);
        }
        Ok(Self {
            kp,
            ki,
            kd,
            output_min,
            output_max,
        })
    }
}

/// Fixed-point PID diagnostic snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedPidSnapshot<F: Fixed> {
    /// Proportional contribution.
    pub proportional: F,
    /// Integral contribution.
    pub integral: F,
    /// Derivative contribution.
    pub derivative: F,
    /// Requested output before saturation.
    pub requested_output: F,
    /// Output after saturation.
    pub output: F,
}

/// Allocation-free fixed-point PID controller.
///
/// Every arithmetic operation is checked. An arithmetic error leaves the
/// controller's dynamic state unchanged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedPid<F: Fixed> {
    config: FixedPidConfig<F>,
    target: F,
    integral: F,
    previous_measurement: F,
    filtered_derivative_rate: F,
    derivative_filter_time: F,
    integral_min: F,
    integral_max: F,
    integral_limits_explicit: bool,
    anti_windup: FixedAntiWindup<F>,
    manual_output: F,
    manual_output_pending: bool,
    last_output: F,
    mode: ControlMode,
    initialized: bool,
    snapshot: FixedPidSnapshot<F>,
}

impl<F: Fixed> FixedPid<F> {
    /// Construct a controller from a validated configuration.
    pub fn new(config: FixedPidConfig<F>) -> Self {
        Self {
            config,
            target: F::ZERO,
            integral: F::ZERO,
            previous_measurement: F::ZERO,
            filtered_derivative_rate: F::ZERO,
            derivative_filter_time: F::ZERO,
            integral_min: config.output_min,
            integral_max: config.output_max,
            integral_limits_explicit: false,
            anti_windup: FixedAntiWindup::Conditional,
            manual_output: F::ZERO,
            manual_output_pending: false,
            last_output: F::ZERO,
            mode: ControlMode::Automatic,
            initialized: false,
            snapshot: FixedPidSnapshot {
                proportional: F::ZERO,
                integral: F::ZERO,
                derivative: F::ZERO,
                requested_output: F::ZERO,
                output: F::ZERO,
            },
        }
    }

    /// Set the target value.
    pub fn set_target(&mut self, target: F) {
        self.target = target;
    }
    /// Return the target value.
    pub fn target(&self) -> F {
        self.target
    }
    /// Return the integral contribution.
    pub fn integral(&self) -> F {
        self.integral
    }
    /// Return the latest diagnostic snapshot.
    pub fn snapshot(&self) -> FixedPidSnapshot<F> {
        self.snapshot
    }

    /// Set independent integral limits; by default the output limits are used.
    pub fn set_integral_limits(&mut self, min: F, max: F) -> Result<(), FixedPidConfigError> {
        if min > max {
            return Err(FixedPidConfigError::InvalidIntegralLimits);
        }
        self.integral_min = min;
        self.integral_max = max;
        self.integral_limits_explicit = true;
        self.integral = self.integral.clamp(min, max);
        Ok(())
    }

    /// Set the derivative filter time constant in seconds; zero disables it.
    pub fn set_derivative_filter(&mut self, time_constant: F) -> Result<(), FixedPidConfigError> {
        if time_constant < F::ZERO {
            return Err(FixedPidConfigError::InvalidFilterTime);
        }
        self.derivative_filter_time = time_constant;
        Ok(())
    }

    /// Select the anti-windup strategy.
    pub fn set_anti_windup(
        &mut self,
        strategy: FixedAntiWindup<F>,
    ) -> Result<(), FixedPidConfigError> {
        if let FixedAntiWindup::BackCalculation { gain } = strategy
            && gain < F::ZERO
        {
            return Err(FixedPidConfigError::InvalidAntiWindupGain);
        }
        self.anti_windup = strategy;
        Ok(())
    }

    /// Return the current operating mode.
    pub fn mode(&self) -> ControlMode {
        self.mode
    }

    /// Set the manual command, clamped to output limits. A command set in
    /// automatic mode is used on the next switch to manual mode.
    pub fn set_manual_output(&mut self, output: F) {
        self.manual_output = output.clamp(self.config.output_min, self.config.output_max);
        self.manual_output_pending = self.mode == ControlMode::Automatic;
    }

    /// Switch modes using the current measurement for a bumpless transfer.
    ///
    /// On entering automatic mode, the integral tracks the last output within
    /// its limits and derivative history is reset. On entering manual mode,
    /// the last output is retained unless a manual command was preselected.
    pub fn set_mode(&mut self, mode: ControlMode, measurement: F) -> Result<(), FixedPidError> {
        if mode == self.mode {
            return Ok(());
        }
        if mode == ControlMode::Automatic {
            let p = self
                .config
                .kp
                .checked_mul(self.target.checked_sub(measurement)?)?;
            let integral = self.last_output.checked_sub(p)?;
            self.integral = integral.clamp(self.integral_min, self.integral_max);
            self.previous_measurement = measurement;
            self.filtered_derivative_rate = F::ZERO;
            self.initialized = true;
        } else if !self.manual_output_pending {
            self.manual_output = self.last_output;
        }
        self.manual_output_pending = false;
        self.mode = mode;
        Ok(())
    }

    /// Reset integral and derivative history while preserving target/config.
    pub fn reset(&mut self) {
        self.integral = if self.integral_limits_explicit {
            F::ZERO.clamp(self.integral_min, self.integral_max)
        } else {
            F::ZERO
        };
        self.previous_measurement = F::ZERO;
        self.filtered_derivative_rate = F::ZERO;
        self.manual_output = F::ZERO;
        self.manual_output_pending = false;
        self.last_output = F::ZERO;
        self.mode = ControlMode::Automatic;
        self.initialized = false;
        self.snapshot = FixedPidSnapshot {
            proportional: F::ZERO,
            integral: F::ZERO,
            derivative: F::ZERO,
            requested_output: F::ZERO,
            output: F::ZERO,
        };
    }

    /// Update the controller. `dt` is expressed in seconds.
    ///
    /// Derivative is taken on measurement. Manual output is constrained by
    /// output limits. Arithmetic errors leave dynamic state unchanged.
    pub fn update(&mut self, measurement: F, dt: F) -> Result<F, FixedPidError> {
        if dt <= F::ZERO {
            return Err(FixedPidError::InvalidTimeStep);
        }

        let raw_rate = if self.initialized && self.mode == ControlMode::Automatic {
            self.previous_measurement
                .checked_sub(measurement)?
                .checked_div(dt)?
        } else {
            F::ZERO
        };
        let derivative_rate = if self.mode == ControlMode::Manual {
            F::ZERO
        } else if self.derivative_filter_time > F::ZERO {
            let alpha = self
                .derivative_filter_time
                .checked_div(self.derivative_filter_time.checked_add(dt)?)?;
            alpha
                .checked_mul(self.filtered_derivative_rate)?
                .checked_add(F::ONE.checked_sub(alpha)?.checked_mul(raw_rate)?)?
        } else {
            raw_rate
        };
        let (p, next_i, d, requested, output) = if self.mode == ControlMode::Manual {
            let requested = self.manual_output;
            (
                F::ZERO,
                self.integral,
                F::ZERO,
                requested,
                self.apply_output_limits(requested),
            )
        } else {
            let error = self.target.checked_sub(measurement)?;
            let p = self.config.kp.checked_mul(error)?;
            let d = self.config.kd.checked_mul(derivative_rate)?;
            let delta_i = self.config.ki.checked_mul(error)?.checked_mul(dt)?;
            let candidate_i = self
                .integral
                .checked_add(delta_i)?
                .clamp(self.integral_min, self.integral_max);
            let candidate_sum = p.checked_add(candidate_i)?.checked_add(d)?;
            let applied_candidate = self.apply_output_limits(candidate_sum);
            let next_i = match self.anti_windup {
                FixedAntiWindup::Conditional => {
                    let high = candidate_sum > applied_candidate && delta_i > F::ZERO;
                    let low = candidate_sum < applied_candidate && delta_i < F::ZERO;
                    if high || low {
                        self.integral
                    } else {
                        candidate_i
                    }
                }
                FixedAntiWindup::BackCalculation { gain } => {
                    let correction = gain
                        .checked_mul(applied_candidate.checked_sub(candidate_sum)?)?
                        .checked_mul(dt)?;
                    candidate_i.checked_add(correction)?
                }
            }
            .clamp(self.integral_min, self.integral_max);
            let requested = p.checked_add(next_i)?.checked_add(d)?;
            (p, next_i, d, requested, self.apply_output_limits(requested))
        };

        self.integral = next_i;
        self.previous_measurement = measurement;
        self.filtered_derivative_rate = derivative_rate;
        self.last_output = output;
        self.initialized = true;
        self.snapshot = FixedPidSnapshot {
            proportional: p,
            integral: next_i,
            derivative: d,
            requested_output: requested,
            output,
        };
        Ok(output)
    }

    fn apply_output_limits(&self, requested: F) -> F {
        requested.clamp(self.config.output_min, self.config.output_max)
    }
}
