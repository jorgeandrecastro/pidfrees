use pidfrees::{
    AntiWindup, ControlMode, Float, IntegralLimitsError, PidConfig, PidController, PidError,
};

#[test]
fn setpoint_ramping_respects_rate_limit() {
    let config = PidConfig::new(1.0, 0.0, 0.0, -100.0, 100.0).with_setpoint_rate_limit(2.0);
    let mut pid = PidController::new(config).unwrap();
    pid.set_target(10.0).unwrap();

    pid.update(0.0, 0.5).unwrap();
    assert!((pid.ramped_setpoint() - 1.0).abs() < 1e-6);
    pid.update(0.0, 0.5).unwrap();
    assert!((pid.ramped_setpoint() - 2.0).abs() < 1e-6);
}

#[test]
fn output_slew_rate_limits_change_per_second() {
    let config = PidConfig::new(10.0, 0.0, 0.0, -100.0, 100.0).with_output_slew_rate(5.0);
    let mut pid = PidController::new(config).unwrap();
    pid.set_target(10.0).unwrap();

    let first = pid.update(0.0, 0.1).unwrap();
    let second = pid.update(0.0, 0.1).unwrap();
    assert!((first - 0.5).abs() < 1e-6);
    assert!((second - 1.0).abs() < 1e-6);
}

#[test]
fn manual_mode_uses_manual_command() {
    let mut pid = PidController::new(PidConfig::new(1.0, 0.0, 0.0, -10.0, 10.0)).unwrap();
    pid.set_manual_output(3.0).unwrap();
    pid.set_mode(ControlMode::Manual, 0.0).unwrap();
    assert_eq!(pid.update(0.0, 0.1).unwrap(), 3.0);
}

#[test]
fn manual_to_auto_transfer_preserves_output_when_integral_can_match() {
    let mut pid = PidController::new(PidConfig::new(1.0, 0.0, 0.2, -100.0, 100.0)).unwrap();
    pid.set_manual_output(12.0).unwrap();
    pid.set_mode(ControlMode::Manual, 4.0).unwrap();
    let manual = pid.update(4.0, 0.1).unwrap();

    pid.set_target(10.0).unwrap();
    pid.set_mode(ControlMode::Automatic, 4.0).unwrap();
    let automatic = pid.update(4.0, 0.1).unwrap();

    assert!((automatic - manual).abs() < 1e-6);
}

#[test]
fn automatic_to_manual_tracks_last_applied_output() {
    let mut pid = PidController::new(PidConfig::new(2.0, 0.0, 0.0, -20.0, 20.0)).unwrap();
    pid.set_target(5.0).unwrap();
    let automatic = pid.update(0.0, 0.1).unwrap();
    pid.set_mode(ControlMode::Manual, 0.0).unwrap();
    assert_eq!(pid.update(0.0, 0.1).unwrap(), automatic);
}

#[test]
fn manual_command_set_in_automatic_mode_is_used_only_on_next_transition() {
    let mut pid = PidController::new(PidConfig::new(1.0, 0.0, 0.0, -10.0, 10.0)).unwrap();
    pid.set_manual_output(30.0).unwrap();
    pid.set_mode(ControlMode::Manual, 0.0).unwrap();
    assert_eq!(pid.update(0.0, 0.1).unwrap(), 10.0);

    pid.set_mode(ControlMode::Automatic, 0.0).unwrap();
    pid.set_integral(2.0).unwrap();
    assert_eq!(pid.update(0.0, 0.1).unwrap(), 2.0);
    pid.set_mode(ControlMode::Manual, 0.0).unwrap();
    assert_eq!(pid.update(0.0, 0.1).unwrap(), 2.0);
}

#[test]
fn anti_windup_back_calculation_remains_available() {
    let config = PidConfig::new(2.0, 1.0, 0.0, -1.0, 1.0)
        .with_anti_windup(AntiWindup::BackCalculation { gain: 2.0 });
    let mut pid = PidController::new(config).unwrap();
    pid.set_target(10.0).unwrap();
    for _ in 0..50 {
        assert!(pid.update(0.0, 0.01).unwrap() <= 1.0);
    }
}

#[test]
fn invalid_rate_limits_are_rejected() {
    let config = PidConfig::new(1.0, 0.0, 0.0, -1.0, 1.0).with_output_slew_rate(0.0);
    assert_eq!(
        PidController::new(config).err(),
        Some(PidError::InvalidRateLimit)
    );
}

#[test]
fn derivative_filter_reduces_a_measurement_step() {
    let config = PidConfig::new(0.0, 0.0, 1.0, -100.0, 100.0).with_derivative_filter(0.1);
    let mut pid = PidController::new(config).unwrap();

    pid.update(0.0, 0.1).unwrap();
    let filtered = pid.update(10.0, 0.1).unwrap();

    // Raw derivative would be -100; the first-order filter attenuates it.
    assert!(filtered.abs() < 100.0);
    assert!(filtered.abs() > 0.0);
}

#[test]
fn integral_limits_are_independent_and_validated() {
    let config = PidConfig::new(0.0, 1.0, 0.0, -10.0, 10.0)
        .with_integral_limits(-0.5, 0.5)
        .unwrap();
    let mut pid = PidController::new(config).unwrap();
    pid.set_target(1.0).unwrap();
    assert_eq!(pid.update(0.0, 1.0).unwrap(), 0.5);
    pid.set_integral(-2.0).unwrap();
    assert_eq!(pid.integral(), -0.5);
    let invalid = PidConfig::new(1.0, 0.0, 0.0, -10.0, 10.0).with_integral_limits(1.0, -1.0);
    assert_eq!(invalid.err(), Some(IntegralLimitsError::InvalidOrder));
    assert_eq!(
        PidConfig::new(1.0, 0.0, 0.0, -10.0, 10.0)
            .with_integral_limits(Float::NAN, 1.0)
            .err(),
        Some(IntegralLimitsError::NonFinite),
    );
    let bounded = PidConfig::new(0.0, 0.0, 0.0, 1.0, 10.0)
        .with_integral_limits(2.0, 3.0)
        .unwrap();
    let mut pid = PidController::new(bounded).unwrap();
    assert_eq!(pid.integral(), 2.0);
    pid.reset();
    assert_eq!(pid.integral(), 2.0);
}

#[test]
fn snapshot_reports_requested_output_before_saturation() {
    let mut pid = PidController::new(PidConfig::new(2.0, 0.0, 0.0, -1.0, 1.0)).unwrap();
    pid.set_target(2.0).unwrap();
    assert_eq!(pid.update(0.0, 1.0).unwrap(), 1.0);
    assert_eq!(pid.snapshot().requested_output, 4.0);
}

#[test]
fn intermediate_overflow_does_not_modify_state() {
    let mut pid = PidController::new(PidConfig::new(0.0, Float::MAX, 0.0, -1.0, 1.0)).unwrap();
    pid.set_target(2.0).unwrap();
    let before = pid.snapshot();
    assert_eq!(pid.update(0.0, 1.0), Err(PidError::NonFinite));
    assert_eq!(pid.snapshot(), before);
}

#[test]
fn manual_mode_does_not_calculate_derivative() {
    let mut pid = PidController::new(PidConfig::new(1.0, 0.0, 1.0, -1.0, 1.0)).unwrap();
    pid.set_mode(ControlMode::Manual, 0.0).unwrap();
    pid.update(Float::MAX, 1.0).unwrap();
    assert_eq!(pid.update(-Float::MAX, 1.0).unwrap(), 0.0);
}

#[test]
fn conditional_anti_windup_allows_integral_to_reduce_saturation() {
    let mut pid = PidController::new(
        PidConfig::new(2.0, -0.5, 0.0, -1.0, 1.0)
            .with_integral_limits(-2.0, 2.0)
            .unwrap(),
    )
    .unwrap();
    pid.set_target(1.0).unwrap();
    assert_eq!(pid.update(0.0, 1.0).unwrap(), 1.0);
    assert_eq!(pid.integral(), -0.5);
}

#[test]
fn derivative_filter_handles_large_finite_time_constants() {
    let config = PidConfig::new(0.0, 0.0, 1.0, -1.0, 1.0).with_derivative_filter(Float::MAX);
    let mut pid = PidController::new(config).unwrap();
    pid.update(0.0, Float::MAX).unwrap();
    let output = pid.update(Float::MAX, Float::MAX).unwrap();
    assert!((output + 0.5).abs() < 1e-6);
}
