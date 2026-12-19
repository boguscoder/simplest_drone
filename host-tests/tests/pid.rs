//! PID controller unit tests.

#[path = "../../src/consts.rs"]
mod consts;
#[path = "../../src/pid.rs"]
mod pid;

use pid::{Limits, Pid};

#[test]
fn p_term_only() {
    let mut p = Pid::new(2.0, 0.0, 0.0, 0.001, None, None);
    assert!((p.update(1.0, 0.0) - 2.0).abs() < 1e-6);
    assert!(p.update(0.5, 0.5).abs() < 1e-6);
}

#[test]
fn integral_ramps_then_clamps_at_limit_i() {
    // ki = 1, cycle 1 ms -> i grows 0.001/tick, hard-clamped at limit_i = 0.1
    let mut p = Pid::new(0.0, 1.0, 0.0, 0.001, None, None);
    let mut last = 0.0;
    for n in 1..=50 {
        last = p.update(1.0, 0.0);
        assert!((last - n as f32 * 0.001).abs() < 1e-6, "tick {n}: {last}");
    }
    for _ in 0..200 {
        last = p.update(1.0, 0.0);
    }
    assert!((last - 0.1).abs() < 1e-6, "i should clamp at 0.1, got {last}");
}

#[test]
fn output_limits_clamp() {
    let mut p = Pid::new(
        100.0,
        0.0,
        0.0,
        0.001,
        Some(Limits { min: 0.0, max: 1.0 }),
        None,
    );
    assert!((p.update(10.0, 0.0) - 1.0).abs() < 1e-6);
    assert!(p.update(-10.0, 0.0).abs() < 1e-6);
}

#[test]
fn anti_windup_recovers_fast_after_saturation() {
    let mut p = Pid::new(
        1.0,
        50.0,
        0.0,
        0.01,
        Some(Limits { min: 0.0, max: 1.0 }),
        None,
    );
    // Saturate high for 10 s; output must stay clamped the whole time.
    for _ in 0..1000 {
        assert!(p.update(100.0, 0.0) <= 1.0 + 1e-6);
    }
    // Error flips: bounded i (<= limit_i) means output slams to min at once.
    assert!(p.update(-100.0, 0.0) <= 1e-6);
}

#[test]
fn derivative_override() {
    let mut p = Pid::new(0.0, 0.0, 0.5, 0.01, None, None);
    // d = -kd * rate
    assert!((p.update_with_derivative(0.0, 0.0, 2.0) + 1.0).abs() < 1e-6);
}

#[test]
fn reset_clears_integral() {
    let mut p = Pid::new(0.0, 1.0, 0.0, 0.001, None, None);
    for _ in 0..100 {
        p.update(1.0, 0.0);
    }
    p.reset(0.0);
    let o = p.update(1.0, 0.0);
    assert!(o < 0.01, "i should be cleared by reset, got {o}");
}
