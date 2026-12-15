//! Motor mixing and throttle-mapping tests.

#[macro_use]
#[allow(dead_code)]
#[path = "../../src/telemetry.rs"]
mod telemetry;

#[allow(dead_code)]
#[path = "../../src/consts.rs"]
mod consts;

#[allow(dead_code)]
#[path = "../../src/imu_data.rs"]
mod imu_data;
#[path = "../../src/pid.rs"]
mod pid;
#[path = "../../src/rc_data.rs"]
mod rc_data;
#[path = "../../src/motor.rs"]
mod motor;

use consts::{MAX_POWER, RC_MAX, RC_MIN, SLOPE, THROTTLE_MIN};
use imu_data::ImuData;
use motor::{AltData, MotorInput, inputs_to_throttle, pid_to_throttle};
use nalgebra::Vector3;
use rc_data::RcData;

fn chan(throttle: f32) -> RcData {
    let mut c = [0u16; 16];
    c[2] = (RC_MIN as f32 + throttle * (RC_MAX - RC_MIN) as f32) as u16;
    RcData::from_channels(c)
}

#[test]
fn pid_to_throttle_maps_and_clamps() {
    assert_eq!(pid_to_throttle(0.0), THROTTLE_MIN as u16);
    assert_eq!(pid_to_throttle(-1.0), THROTTLE_MIN as u16);
    let cap = (THROTTLE_MIN + SLOPE * MAX_POWER) as u16;
    assert_eq!(pid_to_throttle(MAX_POWER), cap);
    assert_eq!(pid_to_throttle(1.0), cap);
}

#[test]
fn unarmed_outputs_zero() {
    assert_eq!(inputs_to_throttle(0.3, 0.0, 0.0, 0.0, false), [0u16; 4]);
}

#[test]
fn mixing_sign_table() {
    // mixed = [t-p-r+y, t+p+r+y, t-p+r-y, t+p-r-y]
    let t = 0.3;
    let d = 0.05;
    let base = inputs_to_throttle(t, 0.0, 0.0, 0.0, true);

    let roll = inputs_to_throttle(t, d, 0.0, 0.0, true);
    assert!(roll[1] > base[1] && roll[2] > base[2]);
    assert!(roll[0] < base[0] && roll[3] < base[3]);

    let pitch = inputs_to_throttle(t, 0.0, d, 0.0, true);
    assert!(pitch[1] > base[1] && pitch[3] > base[3]);
    assert!(pitch[0] < base[0] && pitch[2] < base[2]);

    let yaw = inputs_to_throttle(t, 0.0, 0.0, d, true);
    assert!(yaw[0] > base[0] && yaw[1] > base[1]);
    assert!(yaw[2] < base[2] && yaw[3] < base[3]);
}

#[test]
fn alt_hold_latches_hover_throttle() {
    let mut m = MotorInput::new(0.0005);
    let imu = ImuData {
        gyro: Vector3::zeros(),
        acc: Vector3::zeros(),
        mag: Vector3::zeros(),
    };
    let att = [0.0f32; 3];

    // Engage at 30% stick: hover throttle latches from this value.
    let engaged = m.update(
        &chan(0.3),
        &imu,
        &att,
        AltData {
            altitude: 1.0,
            velocity: 0.0,
            hold_on: false,
            went_on: true,
        },
        true,
    );

    // Stick pushed to 50% while holding: output must stay at the latched value.
    let holding = m.update(
        &chan(0.5),
        &imu,
        &att,
        AltData {
            altitude: 1.0,
            velocity: 0.0,
            hold_on: true,
            went_on: false,
        },
        true,
    );

    assert_eq!(engaged, holding);
}