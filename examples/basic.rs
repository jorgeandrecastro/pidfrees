use pidfrees::{AntiWindup, PidConfig, PidController};

fn main() {
    let config = PidConfig::new(2.0, 0.5, 0.1, 0.0, 100.0)
        .with_derivative_filter(0.02)
        .with_anti_windup(AntiWindup::BackCalculation { gain: 2.0 });

    let mut pid = PidController::new(config).expect("valid PID configuration");
    pid.set_target(50.0).expect("finite target");

    let mut measurement = 0.0;
    let dt = 0.01;
    for _ in 0..1_000 {
        let output = pid.update(measurement, dt).expect("valid sample");
        // Simple illustrative first-order plant, not a physical model.
        measurement += (output - measurement) * 0.02;
    }
    println!("final measurement: {measurement}");
}
