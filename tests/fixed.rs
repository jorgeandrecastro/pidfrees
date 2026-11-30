use pidfrees::{Fixed, FixedError, FixedPid, FixedPidConfig, Q16_16, Q32_32};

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
    assert_eq!(Q16_16::ONE.checked_div(Q16_16::ZERO), Err(FixedError::DivisionByZero));
    assert_eq!(Q32_32::ONE.checked_div(Q32_32::ZERO), Err(FixedError::DivisionByZero));
}

#[test]
fn overflow_is_reported() {
    assert_eq!(Q16_16::max_value().checked_add(Q16_16::ONE), Err(FixedError::Overflow));
    assert_eq!(Q32_32::max_value().checked_add(Q32_32::ONE), Err(FixedError::Overflow));
    assert_eq!(Q16_16::min_value().checked_abs(), Err(FixedError::Overflow));
    assert_eq!(Q32_32::min_value().checked_abs(), Err(FixedError::Overflow));
}

#[test]
fn q16_pid_runs() {
    let cfg = FixedPidConfig::new(
        Q16_16::from_num(2).unwrap(), Q16_16::from_ratio(1, 2).unwrap(),
        Q16_16::ZERO, Q16_16::ZERO, Q16_16::from_num(100).unwrap(),
    ).unwrap();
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
        Q32_32::from_num(2).unwrap(), Q32_32::from_ratio(1, 2).unwrap(),
        Q32_32::ZERO, Q32_32::ZERO, Q32_32::from_num(100).unwrap(),
    ).unwrap();
    let mut pid = FixedPid::new(cfg);
    pid.set_target(Q32_32::from_num(20).unwrap());
    let dt = Q32_32::from_ratio(1, 100).unwrap();
    assert!(pid.update(Q32_32::from_num(10).unwrap(), dt).unwrap()
        <= Q32_32::from_num(100).unwrap());
}

#[test]
fn failed_update_does_not_commit_state() {
    let cfg = FixedPidConfig::new(
        Q16_16::max_value(), Q16_16::ZERO, Q16_16::ZERO,
        Q16_16::min_value(), Q16_16::max_value(),
    ).unwrap();
    let mut pid = FixedPid::new(cfg);
    pid.set_target(Q16_16::max_value());
    let before = pid.integral();
    assert!(pid.update(Q16_16::min_value(), Q16_16::ONE).is_err());
    assert_eq!(pid.integral(), before);
}
