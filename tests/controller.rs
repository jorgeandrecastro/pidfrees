use pidfrees::{AntiWindup, Float, PidConfig, PidController, PidError};

fn controller() -> PidController {
    PidController::new(PidConfig::new(1.0, 0.2, 0.05, -10.0, 10.0).with_derivative_filter(0.01))
        .unwrap()
}

#[test]
fn output_is_saturated() {
    let mut pid = PidController::new(PidConfig::new(10.0, 0.0, 0.0, -5.0, 5.0)).unwrap();
    pid.set_target(100.0).unwrap();
    assert_eq!(pid.update(0.0, 0.1).unwrap(), 5.0);
}

#[test]
fn invalid_dt_is_reported_without_fake_zero_output() {
    let mut pid = controller();
    assert_eq!(pid.update(1.0, 0.0), Err(PidError::InvalidTimeStep));
}

#[test]
fn nan_measurement_is_rejected() {
    let mut pid = controller();
    assert_eq!(pid.update(Float::NAN, 0.1), Err(PidError::NonFinite));
}

#[test]
fn first_sample_has_no_derivative_kick() {
    let mut pid = PidController::new(PidConfig::new(0.0, 0.0, 10.0, -100.0, 100.0)).unwrap();
    assert_eq!(pid.update(20.0, 0.1).unwrap(), 0.0);
}

#[test]
fn conditional_anti_windup_stops_integrating_into_saturation() {
    let mut pid = PidController::new(
        PidConfig::new(1.0, 10.0, 0.0, -1.0, 1.0).with_anti_windup(AntiWindup::Conditional),
    )
    .unwrap();
    pid.set_target(10.0).unwrap();
    for _ in 0..100 {
        pid.update(0.0, 0.1).unwrap();
    }
    assert!(pid.integral() <= 1.0);
}

#[test]
fn reset_clears_state() {
    let mut pid = controller();
    pid.set_target(4.0).unwrap();
    pid.set_feedforward(2.0).unwrap();
    pid.set_integral(3.0).unwrap();
    pid.reset();
    assert_eq!(pid.integral(), 0.0);
    assert_eq!(pid.feedforward(), 0.0);
    assert_eq!(pid.target(), 4.0);
}

#[test]
fn back_calculation_configuration_runs() {
    let mut pid = PidController::new(
        PidConfig::new(2.0, 1.0, 0.0, -2.0, 2.0)
            .with_anti_windup(AntiWindup::BackCalculation { gain: 3.0 }),
    )
    .unwrap();
    pid.set_target(10.0).unwrap();
    for _ in 0..20 {
        assert!(pid.update(0.0, 0.01).unwrap() <= 2.0);
    }
}
