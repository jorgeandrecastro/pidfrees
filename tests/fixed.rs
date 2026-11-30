use pidfrees::{
    ControlMode, Fixed, FixedAntiWindup, FixedError, FixedPid, FixedPidConfig, FixedPidConfigError,
    FixedPidError, Q16_16, Q32_32,
};

#[test]
fn q16_arithmetic() {
    let a = Q16_16::from_ratio(3, 2).unwrap();
    let b = Q16_16::from_num(2).unwrap();
    assert!((a.checked_mul(b).unwrap().to_f64() - 3.0).abs() < 0.0001);
    assert!((b.checked_div(a).unwrap().to_f64() - 4.0 / 3.0).abs() < 0.0001);
}

#[test]
fn q32_arithmetic() {
    let a = Q32_32::from_ratio(7, 4).unwrap();
    let b = Q32_32::from_num(2).unwrap();
    assert!((a.checked_mul(b).unwrap().to_f64() - 3.5).abs() < 1e-8);
}

#[test]
fn division_by_zero_is_reported() {
    assert_eq!(
        Q16_16::ONE.checked_div(Q16_16::ZERO),
        Err(FixedError::DivisionByZero)
    );
    assert_eq!(
        Q32_32::ONE.checked_div(Q32_32::ZERO),
        Err(FixedError::DivisionByZero)
    );
}

#[test]
fn overflow_is_reported() {
    assert_eq!(
        Q16_16::max_value().checked_add(Q16_16::ONE),
        Err(FixedError::Overflow)
    );
    assert_eq!(
        Q32_32::max_value().checked_add(Q32_32::ONE),
        Err(FixedError::Overflow)
    );
    assert_eq!(Q16_16::min_value().checked_abs(), Err(FixedError::Overflow));
    assert_eq!(Q32_32::min_value().checked_abs(), Err(FixedError::Overflow));
}

#[test]
fn q16_pid_runs() {
    let cfg = FixedPidConfig::new(
        Q16_16::from_num(2).unwrap(),
        Q16_16::from_ratio(1, 2).unwrap(),
        Q16_16::ZERO,
        Q16_16::ZERO,
        Q16_16::from_num(100).unwrap(),
    )
    .unwrap();
    let mut pid = FixedPid::new(cfg);
    pid.set_target(Q16_16::from_num(20).unwrap());
    let dt = Q16_16::from_ratio(1, 100).unwrap();
    for _ in 0..100 {
        let y = pid.update(Q16_16::from_num(10).unwrap(), dt).unwrap();
        assert!(y >= Q16_16::ZERO && y <= Q16_16::from_num(100).unwrap());
    }
}

#[test]
fn q32_pid_runs() {
    let cfg = FixedPidConfig::new(
        Q32_32::from_num(2).unwrap(),
        Q32_32::from_ratio(1, 2).unwrap(),
        Q32_32::ZERO,
        Q32_32::ZERO,
        Q32_32::from_num(100).unwrap(),
    )
    .unwrap();
    let mut pid = FixedPid::new(cfg);
    pid.set_target(Q32_32::from_num(20).unwrap());
    let dt = Q32_32::from_ratio(1, 100).unwrap();
    assert!(
        pid.update(Q32_32::from_num(10).unwrap(), dt).unwrap() <= Q32_32::from_num(100).unwrap()
    );
}

#[test]
fn failed_update_does_not_commit_state() {
    let cfg = FixedPidConfig::new(
        Q16_16::max_value(),
        Q16_16::ZERO,
        Q16_16::ZERO,
        Q16_16::min_value(),
        Q16_16::max_value(),
    )
    .unwrap();
    let mut pid = FixedPid::new(cfg);
    pid.set_target(Q16_16::max_value());
    let before = pid.integral();
    assert!(pid.update(Q16_16::min_value(), Q16_16::ONE).is_err());
    assert_eq!(pid.integral(), before);
}

#[test]
fn q32_failed_update_preserves_full_state() {
    let cfg = FixedPidConfig::new(
        Q32_32::max_value(),
        Q32_32::ZERO,
        Q32_32::ZERO,
        Q32_32::min_value(),
        Q32_32::max_value(),
    )
    .unwrap();
    let mut pid = FixedPid::new(cfg);
    pid.set_target(Q32_32::max_value());
    let before = pid;
    assert_eq!(
        pid.update(Q32_32::min_value(), Q32_32::ONE),
        Err(FixedPidError::Arithmetic(FixedError::Overflow)),
    );
    assert_eq!(pid, before);
}

fn check_fixed_boundaries<F: Fixed + core::fmt::Debug>() {
    let min = F::min_value();
    let max = F::max_value();
    let neg_one = F::from_num(-1).unwrap();
    assert_eq!(F::from_ratio(1, 0), Err(FixedError::DivisionByZero));
    assert_eq!(F::ONE.checked_div(F::ZERO), Err(FixedError::DivisionByZero));
    assert_eq!(min.checked_sub(F::ONE), Err(FixedError::Overflow));
    assert_eq!(max.checked_add(F::ONE), Err(FixedError::Overflow));
    assert_eq!(min.checked_mul(neg_one), Err(FixedError::Overflow));
    assert_eq!(min.checked_div(neg_one), Err(FixedError::Overflow));
    assert_eq!(
        F::from_ratio(-1, 3)
            .unwrap()
            .checked_mul(F::from_num(3).unwrap())
            .unwrap()
            .to_bits(),
        -(3 * ((1_i64 << F::FRAC_BITS) / 3))
    );
}

#[test]
fn both_formats_report_boundary_errors_and_truncate_toward_zero() {
    check_fixed_boundaries::<Q16_16>();
    check_fixed_boundaries::<Q32_32>();
    assert_eq!(Q16_16::from_num(32768), Err(FixedError::Overflow));
    assert_eq!(Q32_32::from_num(2147483648), Err(FixedError::Overflow));
    assert_eq!(Q32_32::from_ratio(i64::MIN, i64::MIN), Ok(Q32_32::ONE));
}

fn check_fixed_controller_features<F: Fixed + core::fmt::Debug>() {
    let one = F::ONE;
    let two = F::from_num(2).unwrap();
    let ten = F::from_num(10).unwrap();
    let minus_ten = F::from_num(-10).unwrap();
    let half = F::from_ratio(1, 2).unwrap();
    let minus_half = F::from_ratio(-1, 2).unwrap();
    let cfg = FixedPidConfig::new(F::ZERO, one, F::ZERO, minus_ten, ten).unwrap();
    let mut pid = FixedPid::new(cfg);
    assert_eq!(
        pid.set_integral_limits(one, F::ZERO),
        Err(FixedPidConfigError::InvalidIntegralLimits)
    );
    assert_eq!(
        pid.set_anti_windup(FixedAntiWindup::BackCalculation { gain: minus_half }),
        Err(FixedPidConfigError::InvalidAntiWindupGain),
    );
    pid.set_integral_limits(minus_half, half).unwrap();
    pid.set_target(one);
    assert_eq!(pid.update(F::ZERO, one).unwrap(), half);
    pid.reset();
    assert_eq!(pid.update(F::ZERO, one).unwrap(), half);

    let cfg = FixedPidConfig::new(two, minus_half, F::ZERO, F::from_num(-1).unwrap(), one).unwrap();
    let mut pid = FixedPid::new(cfg);
    pid.set_integral_limits(minus_ten, ten).unwrap();
    pid.set_target(one);
    assert_eq!(pid.update(F::ZERO, one).unwrap(), one);
    assert_eq!(pid.integral(), minus_half);

    let cfg = FixedPidConfig::new(two, F::ZERO, F::ZERO, F::from_num(-1).unwrap(), one).unwrap();
    let mut pid = FixedPid::new(cfg);
    pid.set_integral_limits(minus_ten, ten).unwrap();
    pid.set_anti_windup(FixedAntiWindup::BackCalculation { gain: one })
        .unwrap();
    pid.set_target(two);
    assert_eq!(pid.update(F::ZERO, one).unwrap(), one);
    assert_eq!(pid.integral(), F::from_num(-3).unwrap());

    pid.set_manual_output(half);
    pid.set_mode(ControlMode::Manual, F::ZERO).unwrap();
    assert_eq!(pid.update(F::ZERO, one).unwrap(), half);
    pid.set_mode(ControlMode::Automatic, F::ZERO).unwrap();
    assert_eq!(pid.update(F::ZERO, one).unwrap(), half);

    pid.set_mode(ControlMode::Manual, F::ZERO).unwrap();
    pid.update(F::max_value(), one).unwrap();
    assert_eq!(pid.update(F::min_value(), one).unwrap(), half);
}

#[test]
fn both_fixed_controllers_support_independent_limits_and_modes() {
    check_fixed_controller_features::<Q16_16>();
    check_fixed_controller_features::<Q32_32>();
}

#[test]
fn fixed_derivative_filter_attenuates_step_and_rejects_negative_time() {
    let cfg = FixedPidConfig::new(
        Q16_16::ZERO,
        Q16_16::ZERO,
        Q16_16::ONE,
        Q16_16::from_num(-100).unwrap(),
        Q16_16::from_num(100).unwrap(),
    )
    .unwrap();
    let mut pid = FixedPid::new(cfg);
    assert_eq!(
        pid.set_derivative_filter(Q16_16::from_num(-1).unwrap()),
        Err(FixedPidConfigError::InvalidFilterTime)
    );
    pid.set_derivative_filter(Q16_16::ONE).unwrap();
    pid.update(Q16_16::ZERO, Q16_16::ONE).unwrap();
    let result = pid
        .update(Q16_16::from_num(10).unwrap(), Q16_16::ONE)
        .unwrap();
    assert_eq!(result, Q16_16::from_num(-5).unwrap());
}
