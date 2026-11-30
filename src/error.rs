/// Errors returned by the floating-point controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PidError {
    /// A supplied value was NaN or infinite.
    NonFinite,
    /// The lower output limit must be strictly lower than the upper limit.
    InvalidOutputLimits,
    /// The derivative filter time constant must be non-negative.
    InvalidFilterTime,
    /// A configured rate limit must be strictly positive.
    InvalidRateLimit,
    /// The back-calculation gain must be non-negative.
    InvalidAntiWindupGain,
    /// The time step must be finite and strictly positive.
    InvalidTimeStep,
}

/// Errors when configuring independent floating-point integral limits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntegralLimitsError {
    /// An integral limit was NaN or infinite.
    NonFinite,
    /// The lower integral limit exceeds the upper limit.
    InvalidOrder,
}
