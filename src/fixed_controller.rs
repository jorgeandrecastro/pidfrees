//! Fixed-point PID implementation.

use crate::{Fixed, FixedError};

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

impl From<FixedError> for FixedPidError {
    fn from(value: FixedError) -> Self { Self::Arithmetic(value) }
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
    pub fn new(kp: F, ki: F, kd: F, output_min: F, output_max: F)
        -> Result<Self, FixedPidError>
    {
        if output_min >= output_max { return Err(FixedPidError::InvalidOutputLimits); }
        Ok(Self { kp, ki, kd, output_min, output_max })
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
            initialized: false,
            snapshot: FixedPidSnapshot {
                proportional: F::ZERO, integral: F::ZERO, derivative: F::ZERO,
                requested_output: F::ZERO, output: F::ZERO,
            },
        }
    }

    /// Set the target value.
    pub fn set_target(&mut self, target: F) { self.target = target; }
    /// Return the target value.
    pub fn target(&self) -> F { self.target }
    /// Return the integral contribution.
    pub fn integral(&self) -> F { self.integral }
    /// Return the latest diagnostic snapshot.
    pub fn snapshot(&self) -> FixedPidSnapshot<F> { self.snapshot }

    /// Reset integral and derivative history while preserving target/config.
    pub fn reset(&mut self) {
        self.integral = F::ZERO;
        self.previous_measurement = F::ZERO;
        self.initialized = false;
        self.snapshot = FixedPidSnapshot {
            proportional: F::ZERO, integral: F::ZERO, derivative: F::ZERO,
            requested_output: F::ZERO, output: F::ZERO,
        };
    }

    /// Update the controller. `dt` is expressed in seconds.
    ///
    /// Derivative is taken on measurement. Integral is conditionally frozen
    /// when the output saturates and the error would deepen saturation.
    pub fn update(&mut self, measurement: F, dt: F) -> Result<F, FixedPidError> {
        if dt <= F::ZERO { return Err(FixedPidError::InvalidTimeStep); }

        // Calculate into locals first: no state is committed until all checked
        // arithmetic has succeeded.
        let error = self.target.checked_sub(measurement)?;
        let p = self.config.kp.checked_mul(error)?;
        let delta_i = self.config.ki.checked_mul(error)?.checked_mul(dt)?;
        let candidate_i = self.integral.checked_add(delta_i)?
            .clamp(self.config.output_min, self.config.output_max);

        let derivative_rate = if self.initialized {
            self.previous_measurement.checked_sub(measurement)?.checked_div(dt)?
        } else {
            F::ZERO
        };
        let d = self.config.kd.checked_mul(derivative_rate)?;
        let candidate_sum = p.checked_add(candidate_i)?.checked_add(d)?;
        let high = candidate_sum > self.config.output_max && error > F::ZERO;
        let low = candidate_sum < self.config.output_min && error < F::ZERO;
        let next_i = if high || low { self.integral } else { candidate_i };

        let requested = p.checked_add(next_i)?.checked_add(d)?;
        let output = requested.clamp(self.config.output_min, self.config.output_max);

        self.integral = next_i;
        self.previous_measurement = measurement;
        self.initialized = true;
        self.snapshot = FixedPidSnapshot {
            proportional: p, integral: next_i, derivative: d,
            requested_output: requested, output,
        };
        Ok(output)
    }
}
