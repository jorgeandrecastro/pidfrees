# RISC-V target-cycle benchmark

`cargo bench --bench fixed_pid` is a host wall-clock microbenchmark. It is
useful for comparing builds on the same host, but it is not an embedded
RISC-V measurement.

For target measurements, use `pidfrees::benchmark::measure` and pass a
monotonic cycle-counter callback from the board support package:

```rust
use pidfrees::benchmark::measure;

// `read_cycles` is provided by the HAL/platform integration.
// `run_one_pid_update` executes one representative update.
let result = measure(10_000, read_cycles, run_one_pid_update);
defmt::info!("cycles/update={}", result.cycles_per_update);
```

On RISC-V, the callback can read `mcycle` when allowed by the privilege level
and platform policy. The crate intentionally does not issue CSR instructions
or use unsafe code.

For comparable results, record CPU frequency, target triple, chip revision,
Rust version, optimization flags, memory placement, interrupt state, and
iteration count. Warm up before sampling and report min/median/max across
multiple runs. Compare Q16.16 and Q32.32 with identical PID inputs.