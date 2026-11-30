use crate::{Float, PidError};

/// Integral anti-windup strategy.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AntiWindup {
    /// Stop integrating when the output is saturated and the error pushes
    /// the controller further into saturation.
    Conditional,
    /// Feed the difference between saturated and unsaturated output back
    /// into the integrator.
    BackCalculation {
        /// Tracking gain in inverse seconds.
        gain: Float,
    },
}

/// Immutable controller configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PidConfig {
    kp: Float,
    ki: Float,
    kd: Float,
    output_min: Float,
    output_max: Float,
    derivative_filter_time: Float,
    anti_windup: AntiWindup,
}

impl PidConfig {
    /// Create a configuration. Output limits must satisfy `min < max`.
    pub const fn new(kp: Float, ki: Float, kd: Float, output_min: Float, output_max: Float) -> Self {
        Self {
            kp, ki, kd, output_min, output_max,
            derivative_filter_time: 0.0,
            anti_windup: AntiWindup::Conditional,
        }
    }

    /// Set the derivative low-pass filter time constant (seconds).
    /// Zero disables filtering.
    pub fn with_derivative_filter(mut self, time_constant: Float) -> Self {
        self.derivative_filter_time = time_constant;
        self
    }

    /// Select the anti-windup strategy.
    pub fn with_anti_windup(mut self, strategy: AntiWindup) -> Self {
        self.anti_windup = strategy;
        self
    }

    fn validate(&self) -> Result<(), PidError> {
        if !self.kp.is_finite() || !self.ki.is_finite() || !self.kd.is_finite()
            || !self.output_min.is_finite() || !self.output_max.is_finite()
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
        if let AntiWindup::BackCalculation { gain } = self.anti_windup {
            if !gain.is_finite() { return Err(PidError::NonFinite); }
            if gain < 0.0 { return Err(PidError::InvalidAntiWindupGain); }
        }
        Ok(())
    }
}

/// Read-only snapshot of the latest controller state.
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
    /// Unsaturated sum of all contributions.
    pub unsaturated_output: Float,
    /// Output after saturation.
    pub output: Float,
}

/// Stateful PID controller.
#[derive(Debug, Clone)]
pub struct PidController {
    config: PidConfig,
    setpoint: Float,
    integral: Float,
    previous_measurement: Float,
    filtered_derivative: Float,
    feedforward: Float,
    initialized: bool,
    snapshot: PidSnapshot,
}

impl PidController {
    /// Construct and validate a controller.
    pub fn new(config: PidConfig) -> Result<Self, PidError> {
        config.validate()?;
        let zero = 0.0 as Float;
        Ok(Self {
            config, setpoint: zero, integral: zero, previous_measurement: zero,
            filtered_derivative: zero, feedforward: zero, initialized: false,
            snapshot: PidSnapshot {
                proportional: zero, integral: zero, derivative: zero,
                feedforward: zero, unsaturated_output: zero, output: zero,
            },
        })
    }

    /// Calculate the control output from a process measurement and elapsed time.
    ///
    /// The derivative is taken on measurement to avoid setpoint derivative kick.
    /// The first call initializes the measurement history and produces no
    /// derivative impulse. Invalid inputs return an error without updating state.
    pub fn update(&mut self, measurement: Float, dt: Float) -> Result<Float, PidError> {
        if !measurement.is_finite() { return Err(PidError::NonFinite); }
        if !dt.is_finite() { return Err(PidError::NonFinite); }
        if dt <= 0.0 { return Err(PidError::InvalidTimeStep); }

        if !self.initialized {
            self.previous_measurement = measurement;
            self.initialized = true;
        }

        let error = self.setpoint - measurement;
        let p = self.config.kp * error;

        // Derivative on measurement, filtered by a first-order low-pass.
        let raw_rate = -(measurement - self.previous_measurement) / dt;
        let derivative_rate = if self.config.derivative_filter_time > 0.0 {
            let tau = self.config.derivative_filter_time;
            let alpha = tau / (tau + dt);
            alpha * self.filtered_derivative + (1.0 - alpha) * raw_rate
        } else {
            raw_rate
        };
        let d = self.config.kd * derivative_rate;

        let candidate_integral = self.integral + self.config.ki * error * dt;
        let unsaturated_candidate = p + candidate_integral + d + self.feedforward;
        let saturated_candidate = unsaturated_candidate.clamp(self.config.output_min, self.config.output_max);

        self.integral = match self.config.anti_windup {
            AntiWindup::Conditional => {
                let high_and_worsening = unsaturated_candidate > self.config.output_max && error > 0.0;
                let low_and_worsening = unsaturated_candidate < self.config.output_min && error < 0.0;
                if high_and_worsening || low_and_worsening { self.integral } else { candidate_integral }
            }
            AntiWindup::BackCalculation { gain } => {
                candidate_integral + gain * (saturated_candidate - unsaturated_candidate) * dt
            }
        };
        self.integral = self.integral.clamp(self.config.output_min, self.config.output_max);

        let unsaturated = p + self.integral + d + self.feedforward;
        let output = unsaturated.clamp(self.config.output_min, self.config.output_max);

        if !p.is_finite() || !d.is_finite() || !self.integral.is_finite()
            || !unsaturated.is_finite() || !output.is_finite()
        {
            return Err(PidError::NonFinite);
        }

        self.previous_measurement = measurement;
        self.filtered_derivative = derivative_rate;
        self.snapshot = PidSnapshot {
            proportional: p, integral: self.integral, derivative: d,
            feedforward: self.feedforward, unsaturated_output: unsaturated, output,
        };
        Ok(output)
    }

    /// Change the target setpoint.
    pub fn set_target(&mut self, setpoint: Float) -> Result<(), PidError> {
        if !setpoint.is_finite() { return Err(PidError::NonFinite); }
        self.setpoint = setpoint;
        Ok(())
    }

    /// Return the current target.
    pub const fn target(&self) -> Float { self.setpoint }

    /// Update all three PID gains.
    pub fn set_gains(&mut self, kp: Float, ki: Float, kd: Float) -> Result<(), PidError> {
        if !kp.is_finite() || !ki.is_finite() || !kd.is_finite() { return Err(PidError::NonFinite); }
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
        if !value.is_finite() { return Err(PidError::NonFinite); }
        self.feedforward = value;
        Ok(())
    }

    /// Return the feedforward contribution.
    pub const fn feedforward(&self) -> Float { self.feedforward }

    /// Set the integral contribution, clamped to output limits.
    pub fn set_integral(&mut self, value: Float) -> Result<(), PidError> {
        if !value.is_finite() { return Err(PidError::NonFinite); }
        self.integral = value.clamp(self.config.output_min, self.config.output_max);
        Ok(())
    }

    /// Return the integral contribution.
    pub const fn integral(&self) -> Float { self.integral }

    /// Return the configured output limits.
    pub const fn output_limits(&self) -> (Float, Float) {
        (self.config.output_min, self.config.output_max)
    }

    /// Return the latest term-by-term controller snapshot.
    pub const fn snapshot(&self) -> PidSnapshot { self.snapshot }

    /// Clear dynamic state while preserving gains, limits, and target.
    pub fn reset(&mut self) {
        let zero = 0.0 as Float;
        self.integral = zero;
        self.previous_measurement = zero;
        self.filtered_derivative = zero;
        self.feedforward = zero;
        self.initialized = false;
        self.snapshot = PidSnapshot {
            proportional: zero, integral: zero, derivative: zero,
            feedforward: zero, unsaturated_output: zero, output: zero,
        };
    }
}
