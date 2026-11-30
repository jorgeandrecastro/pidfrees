//! Portable helpers for target-side cycle measurements.
//!
//! The platform supplies the cycle-counter callback. This crate deliberately
//! does not issue RISC-V CSR instructions or use unsafe code.

/// Result of a target-side benchmark run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BenchmarkResult {
    /// Number of measured controller updates.
    pub iterations: u32,
    /// Total elapsed hardware cycles.
    pub total_cycles: u64,
    /// Integer average cycles per update.
    pub cycles_per_update: u64,
}

/// Measure repeated operations using a caller-provided monotonic cycle counter.
///
/// The counter callback may read RISC-V `mcycle` when permitted by the
/// execution environment, or a hardware timer exposed by the HAL.
pub fn measure<F, C>(iterations: u32, mut read_cycles: C, mut operation: F) -> BenchmarkResult
where
    F: FnMut(),
    C: FnMut() -> u64,
{
    let start = read_cycles();
    for _ in 0..iterations {
        operation();
    }
    let end = read_cycles();
    let elapsed = end.wrapping_sub(start);
    BenchmarkResult {
        iterations,
        total_cycles: elapsed,
        cycles_per_update: if iterations == 0 {
            0
        } else {
            elapsed / iterations as u64
        },
    }
}
