/// Errors returned by configuration and controller operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PidError {
    /// A supplied value was NaN or infinite.
    NonFinite,
    /// The lower output limit is greater than or equal to the upper limit.
    InvalidOutputLimits,
    /// The derivative filter time constant is negative.
    InvalidFilterTime,
    /// The back-calculation gain is negative.
    InvalidAntiWindupGain,
    /// The time step must be strictly positive.
    InvalidTimeStep,
}
