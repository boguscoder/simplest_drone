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
        alt = est.update(&q, &imu, 1.0, DT);
    }

    assert!((alt - 1.0).abs() < 1e-3, "did not converge: {alt}");
}

#[test]
fn step_response_overshoot_characterization() {
    // CHARACTERIZATION of the current PI corrector: a 1 m baro step
    // overshoots ~8% (analytical peak ~1.083 at t ~ 2.5 s) because the
    // K_ALT term injects velocity-like response without proportional
    // damping. The complementary-filter rework (Priority 1) should remove
    // this; when it does, tighten this to "no overshoot" or delete it.
    let mut est = AltitudeEstimator::new();
    let q = UnitQuaternion::identity();
    let imu = level_imu(GRAVITY);

    let mut max_alt: f32 = 0.0;
    for _ in 0..60_000 {
        let alt = est.update(&q, &imu, 1.0, DT);
        max_alt = max_alt.max(alt);
    }

    assert!(
        (1.05..1.12).contains(&max_alt),
        "unexpected overshoot peak: {max_alt}"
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
        alt = est.update(&q, &tilted, 0.0, DT);
    }

    assert!(alt.abs() < 1e-4, "altitude drifted while tilted: {alt}");
    assert!(est.velocity_z().abs() < 1e-4);
}

#[test]
fn stale_baro_drag_characterization() {
    // CHARACTERIZATION of pre-rework behavior (Priority 1).
    //
    // Sustained +1 m/s^2 climb with the barometer frozen at 0 (stale).
    // Truth after 4 s is 8 m. The current corrector fires every tick toward
    // the stale value and settles at a/K_VEL = 2 m instead of tracking the
    // accelerometer. After the complementary-filter rework, baro correction
    // must stop on stale data and this test gets rewritten to assert the
    // estimate follows truth within tolerance.
    let mut est = AltitudeEstimator::new();
    let q = UnitQuaternion::identity();
    let climbing = level_imu(GRAVITY + 1.0);

    let mut alt: f32 = 0.0;
    for _ in 0..8_000 {
        // 4 s, baro stale at 0
        alt = est.update(&q, &climbing, 0.0, DT);
    }

    let truth = 0.5 * 1.0 * 4.0f32 * 4.0; // 8 m
    assert!(
        truth - alt > 3.0,
        "estimate should lag stale-baro truth badly, got {alt} vs {truth}"
    );
    assert!(alt > 0.5, "estimate should still integrate somewhat, got {alt}");
}
