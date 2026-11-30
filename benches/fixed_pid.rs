use pidfrees::Fixed;
use pidfrees::{FixedPid, FixedPidConfig, Q16_16};

fn main() {
    let config = FixedPidConfig::new(
        Q16_16::from_ratio(3, 2).unwrap(),
        Q16_16::from_ratio(1, 4).unwrap(),
        Q16_16::from_ratio(1, 100).unwrap(),
        Q16_16::ZERO,
        Q16_16::from_num(100).unwrap(),
    )
    .unwrap();

    let mut pid = FixedPid::new(config);
    pid.set_target(Q16_16::from_num(40).unwrap());
    let dt = Q16_16::from_ratio(1, 100).unwrap();
    let mut measurement = Q16_16::ZERO;

    for _ in 0..1_000 {
        let actuator = pid.update(measurement, dt).unwrap();
        let delta = actuator
            .checked_sub(measurement)
            .unwrap()
            .checked_mul(Q16_16::from_ratio(1, 20).unwrap())
            .unwrap();
        measurement = measurement.checked_add(delta).unwrap();
    }
    println!("final measurement: {}", measurement.to_f64());
}
