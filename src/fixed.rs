//! Checked fixed-point scalar types.

/// Errors produced by checked fixed-point arithmetic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FixedError {
    /// The result cannot be represented by the destination fixed-point type.
    Overflow,
    /// Division by zero was attempted.
    DivisionByZero,
}

/// Common arithmetic interface for the supported fixed-point formats.
///
/// Multiplication and division truncate fractional results toward zero.
/// All arithmetic is checked and never wraps silently.
pub trait Fixed: Copy + PartialEq + PartialOrd {
    /// Number of fractional bits.
    const FRAC_BITS: u32;
    /// Fixed-point zero.
    const ZERO: Self;
    /// Fixed-point one.
    const ONE: Self;
    /// Convert an integer to fixed point, checking the representable range.
    fn from_num(value: i64) -> Result<Self, FixedError>;
    /// Convert a rational number to fixed point, truncating toward zero.
    fn from_ratio(numerator: i64, denominator: i64) -> Result<Self, FixedError>;
    /// Return the underlying signed integer representation as `i64`.
    fn to_bits(self) -> i64;
    /// Convert to `f64` for diagnostics and test reporting.
    fn to_f64(self) -> f64;
    /// Checked addition.
    fn checked_add(self, rhs: Self) -> Result<Self, FixedError>;
    /// Checked subtraction.
    fn checked_sub(self, rhs: Self) -> Result<Self, FixedError>;
    /// Checked multiplication.
    fn checked_mul(self, rhs: Self) -> Result<Self, FixedError>;
    /// Checked division.
    fn checked_div(self, rhs: Self) -> Result<Self, FixedError>;
    /// Return the minimum representable value.
    fn min_value() -> Self;
    /// Return the maximum representable value.
    fn max_value() -> Self;

    /// Clamp a value between inclusive bounds.
    fn clamp(self, min: Self, max: Self) -> Self {
        if self < min {
            min
        } else if self > max {
            max
        } else {
            self
        }
    }

    /// Return absolute value, reporting overflow for the signed minimum.
    fn checked_abs(self) -> Result<Self, FixedError> {
        if self < Self::ZERO {
            Self::ZERO.checked_sub(self)
        } else {
            Ok(self)
        }
    }
}

/// Signed Q16.16 fixed-point number backed by `i32`.
///
/// Range: -32768.0 through 32767.9999847412. Resolution: 1/65536.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Q16_16(i32);

impl Q16_16 {
    /// Fractional scale (`2^16`).
    pub const SCALE: i64 = 1_i64 << 16;
    /// Fixed-point zero.
    pub const ZERO: Self = Self(0);
    /// Fixed-point one.
    pub const ONE: Self = Self(1 << 16);
    /// Construct from raw Q16.16 bits.
    pub const fn from_bits(bits: i32) -> Self {
        Self(bits)
    }
    /// Return raw Q16.16 bits.
    pub const fn to_bits(self) -> i32 {
        self.0
    }
    /// Convert an integer to Q16.16 with overflow checking.
    pub fn from_num(value: i32) -> Result<Self, FixedError> {
        <Self as Fixed>::from_num(value as i64)
    }
    /// Convert a ratio to Q16.16 with truncation toward zero.
    pub fn from_ratio(numerator: i32, denominator: i32) -> Result<Self, FixedError> {
        <Self as Fixed>::from_ratio(numerator as i64, denominator as i64)
    }
    /// Convert to `f64` for diagnostics.
    pub fn to_f64(self) -> f64 {
        self.0 as f64 / Self::SCALE as f64
    }
}

impl Fixed for Q16_16 {
    const FRAC_BITS: u32 = 16;
    const ZERO: Self = Self::ZERO;
    const ONE: Self = Self::ONE;

    fn from_num(value: i64) -> Result<Self, FixedError> {
        let raw = (value as i128) * (1_i128 << 16);
        i32::try_from(raw)
            .map(Self)
            .map_err(|_| FixedError::Overflow)
    }
    fn from_ratio(n: i64, d: i64) -> Result<Self, FixedError> {
        if d == 0 {
            return Err(FixedError::DivisionByZero);
        }
        let raw = ((n as i128) << 16) / d as i128;
        i32::try_from(raw)
            .map(Self)
            .map_err(|_| FixedError::Overflow)
    }
    fn to_bits(self) -> i64 {
        self.0 as i64
    }
    fn to_f64(self) -> f64 {
        self.to_f64()
    }
    fn checked_add(self, rhs: Self) -> Result<Self, FixedError> {
        self.0
            .checked_add(rhs.0)
            .map(Self)
            .ok_or(FixedError::Overflow)
    }
    fn checked_sub(self, rhs: Self) -> Result<Self, FixedError> {
        self.0
            .checked_sub(rhs.0)
            .map(Self)
            .ok_or(FixedError::Overflow)
    }
    fn checked_mul(self, rhs: Self) -> Result<Self, FixedError> {
        let raw = ((self.0 as i64) * (rhs.0 as i64)) / Self::SCALE;
        i32::try_from(raw)
            .map(Self)
            .map_err(|_| FixedError::Overflow)
    }
    fn checked_div(self, rhs: Self) -> Result<Self, FixedError> {
        if rhs.0 == 0 {
            return Err(FixedError::DivisionByZero);
        }
        let raw = ((self.0 as i64) * Self::SCALE) / rhs.0 as i64;
        i32::try_from(raw)
            .map(Self)
            .map_err(|_| FixedError::Overflow)
    }
    fn min_value() -> Self {
        Self(i32::MIN)
    }
    fn max_value() -> Self {
        Self(i32::MAX)
    }
}

/// Signed Q32.32 fixed-point number backed by `i64`.
///
/// Range: -2147483648.0 through 2147483647.9999999998.
/// Resolution: 1/4294967296.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Q32_32(i64);

impl Q32_32 {
    /// Fractional scale (`2^32`).
    pub const SCALE: i64 = 1_i64 << 32;
    /// Fixed-point zero.
    pub const ZERO: Self = Self(0);
    /// Fixed-point one.
    pub const ONE: Self = Self(1_i64 << 32);
    /// Construct from raw Q32.32 bits.
    pub const fn from_bits(bits: i64) -> Self {
        Self(bits)
    }
    /// Return raw Q32.32 bits.
    pub const fn to_bits(self) -> i64 {
        self.0
    }
    /// Convert an integer to Q32.32 with overflow checking.
    pub fn from_num(value: i64) -> Result<Self, FixedError> {
        <Self as Fixed>::from_num(value)
    }
    /// Convert a ratio to Q32.32 with truncation toward zero.
    pub fn from_ratio(numerator: i64, denominator: i64) -> Result<Self, FixedError> {
        <Self as Fixed>::from_ratio(numerator, denominator)
    }
    /// Convert to `f64` for diagnostics.
    pub fn to_f64(self) -> f64 {
        self.0 as f64 / Self::SCALE as f64
    }
}

impl Fixed for Q32_32 {
    const FRAC_BITS: u32 = 32;
    const ZERO: Self = Self::ZERO;
    const ONE: Self = Self::ONE;

    fn from_num(value: i64) -> Result<Self, FixedError> {
        let raw = (value as i128) * (1_i128 << 32);
        i64::try_from(raw)
            .map(Self)
            .map_err(|_| FixedError::Overflow)
    }
    fn from_ratio(n: i64, d: i64) -> Result<Self, FixedError> {
        if d == 0 {
            return Err(FixedError::DivisionByZero);
        }
        let raw = ((n as i128) << 32) / d as i128;
        i64::try_from(raw)
            .map(Self)
            .map_err(|_| FixedError::Overflow)
    }
    fn to_bits(self) -> i64 {
        self.0
    }
    fn to_f64(self) -> f64 {
        self.to_f64()
    }
    fn checked_add(self, rhs: Self) -> Result<Self, FixedError> {
        self.0
            .checked_add(rhs.0)
            .map(Self)
            .ok_or(FixedError::Overflow)
    }
    fn checked_sub(self, rhs: Self) -> Result<Self, FixedError> {
        self.0
            .checked_sub(rhs.0)
            .map(Self)
            .ok_or(FixedError::Overflow)
    }
    fn checked_mul(self, rhs: Self) -> Result<Self, FixedError> {
        let raw = ((self.0 as i128) * (rhs.0 as i128)) / (1_i128 << 32);
        i64::try_from(raw)
            .map(Self)
            .map_err(|_| FixedError::Overflow)
    }
    fn checked_div(self, rhs: Self) -> Result<Self, FixedError> {
        if rhs.0 == 0 {
            return Err(FixedError::DivisionByZero);
        }
        let raw = ((self.0 as i128) * (1_i128 << 32)) / rhs.0 as i128;
        i64::try_from(raw)
            .map(Self)
            .map_err(|_| FixedError::Overflow)
    }
    fn min_value() -> Self {
        Self(i64::MIN)
    }
    fn max_value() -> Self {
        Self(i64::MAX)
    }
}
