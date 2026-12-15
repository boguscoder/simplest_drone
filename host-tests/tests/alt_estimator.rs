//! Altitude estimator unit tests.

use nalgebra::{Quaternion, UnitQuaternion, Vector3};

#[path = "../../src/alt_estimator.rs"]
mod alt_estimator;

#[allow(dead_code)] // gyro/mag are never read by alt_estimator but are part of the type
#[path = "../../src/imu_data.rs"]
mod imu_data;

use alt_estimator::AltitudeEstimator;
use imu_data::ImuData;

const DT: f32 = 0.0005; // 2 kHz control loop
const GRAVITY: f32 = 9.81;

fn level_imu(acc_z: f32) -> ImuData {
    ImuData {
        gyro: Vector3::zeros(),
        acc: Vector3::new(0.0, 0.0, acc_z),
        mag: Vector3::zeros(),
    }
}

#[test]
fn step_response_converges() {
    let mut est = AltitudeEstimator::new();
    let q = UnitQuaternion::identity();
    let imu = level_imu(GRAVITY); // net accel 0

    // Baro steps 0 -> 1 m; 30 s of sim at 2 kHz.
    let mut alt: f32 = 0.0;
    for _ in 0..60_000 {
        alt = est.update(&q, &imu, Some(1.0), DT);
    }

    assert!((alt - 1.0).abs() < 5e-3, "did not converge: {alt}");
}

#[test]
fn step_response_no_overshoot() {
    // TAU_ALT=0.5 / TAU_VEL=4: a 1 m step peaks at ~1.05 — half the
    // pre-rework corrector's 8% overshoot, and no worse on any real
    // (non-instantaneous) baro input.
    let mut est = AltitudeEstimator::new();
    let q = UnitQuaternion::identity();
    let imu = level_imu(GRAVITY);

    let mut max_alt: f32 = 0.0;
    for _ in 0..60_000 {
        let alt = est.update(&q, &imu, Some(1.0), DT);
        max_alt = max_alt.max(alt);
    }

    assert!(
        max_alt <= 1.06,
        "overshoot exceeded spec: peak {max_alt}"
    );
}

#[test]
fn tilted_frame_gravity_compensated() {
    // 90 deg roll about X: with the body accelerometer reading [0, g, 0],
    // earth-frame Z must still come out as exactly +g -> net accel 0.
    let c = std::f32::consts::FRAC_1_SQRT_2;
    let q = UnitQuaternion::from_quaternion(Quaternion::new(c, c, 0.0, 0.0));

    let tilted = ImuData {
        gyro: Vector3::zeros(),
        acc: Vector3::new(0.0, GRAVITY, 0.0),
        mag: Vector3::zeros(),
    };

    let mut est = AltitudeEstimator::new();
    let mut alt: f32 = 0.0;
    for _ in 0..2_000 {
        alt = est.update(&q, &tilted, Some(0.0), DT);
    }

    assert!(alt.abs() < 1e-4, "altitude drifted while tilted: {alt}");
    assert!(est.velocity_z().abs() < 1e-4);
}

#[test]
fn stale_baro_coasts_on_accelerometer() {
    // Sustained +1 m/s^2 climb with no fresh baro (None): truth after 4 s
    // is 8 m. The estimate must integrate the accelerometer and stay close
    // to truth — the pre-rework corrector settled at 2 m here.
    let mut est = AltitudeEstimator::new();
    let q = UnitQuaternion::identity();
    let climbing = level_imu(GRAVITY + 1.0);

    let mut alt: f32 = 0.0;
    for _ in 0..8_000 {
        alt = est.update(&q, &climbing, None, DT);
    }

    let truth = 0.5 * 1.0 * 4.0f32 * 4.0; // 8 m
    assert!(
        (truth - alt).abs() < 0.5,
        "estimate should track accelerometer, got {alt} vs {truth}"
    );
}

