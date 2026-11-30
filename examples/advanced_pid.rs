use pidfrees::{AntiWindup, ControlMode, PidConfig, PidController};

fn main() {
    let config = PidConfig::new(2.0, 0.5, 0.1, 0.0, 100.0)
        .with_derivative_filter(0.02)
        .with_setpoint_rate_limit(10.0)
        .with_output_slew_rate(25.0)
        .with_anti_windup(AntiWindup::BackCalculation { gain: 2.0 });

    let mut pid = PidController::new(config).expect("valid PID configuration");
    pid.set_target(60.0).expect("finite target");

    let mut process_value = 0.0;
    let dt = 0.01;

    // Automatic control.
    for _ in 0..500 {
        let actuator = pid.update(process_value, dt).expect("valid sample");
        process_value += (actuator - process_value) * 0.01;
    }

    // Transfer to manual, then back to automatic without an avoidable jump.
    pid.set_mode(ControlMode::Manual, process_value).unwrap();
    pid.set_manual_output(30.0).unwrap();
    let manual_actuator = pid.update(process_value, dt).unwrap();

    pid.set_mode(ControlMode::Automatic, process_value).unwrap();
    let automatic_actuator = pid.update(process_value, dt).unwrap();

    println!("manual={manual_actuator}, automatic={automatic_actuator}");
}
