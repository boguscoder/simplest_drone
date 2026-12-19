//! Motor mixing and throttle-mapping tests.

#[macro_use]
#[path = "../../src/telemetry.rs"]
mod telemetry;
#[path = "../../src/consts.rs"]
mod consts;
#[path = "../../src/imu_data.rs"]
mod imu_data;
#[path = "../../src/motor.rs"]
mod motor;
#[path = "../../src/params.rs"]
mod params;
#[path = "../../src/pid.rs"]
mod pid;
#[path = "../../src/rc_data.rs"]
mod rc_data;

use consts::{MAX_POWER, RC_MAX, RC_MIN, SLOPE, THROTTLE_MIN};
use imu_data::ImuData;
use motor::{AltData, MotorInput, inputs_to_throttle, pid_to_throttle};
use nalgebra::Vector3;
use params::Params;
use rc_data::RcData;

fn chan(throttle: f32) -> RcData {
    let mut c = [0u16; 16];
    c[2] = (RC_MIN as f32 + throttle * (RC_MAX - RC_MIN) as f32) as u16;
    RcData::from_channels(c)
}

#[test]
fn pid_to_throttle_maps_and_clamps() {
    assert_eq!(pid_to_throttle(0.0, MAX_POWER), THROTTLE_MIN as u16);
    assert_eq!(pid_to_throttle(-1.0, MAX_POWER), THROTTLE_MIN as u16);
    let cap = (THROTTLE_MIN + SLOPE * MAX_POWER) as u16;
    assert_eq!(pid_to_throttle(MAX_POWER, MAX_POWER), cap);
    assert_eq!(pid_to_throttle(1.0, MAX_POWER), cap);
    // A raised power cap lifts the ceiling.
    assert!(pid_to_throttle(1.0, 0.6) > cap);
}

#[test]
fn unarmed_outputs_zero() {
    assert_eq!(
        inputs_to_throttle(0.3, 0.0, 0.0, 0.0, false, MAX_POWER),
        [0u16; 4]
    );
}

#[test]
fn mixing_sign_table() {
    // mixed = [t-p-r+y, t+p+r+y, t-p+r-y, t+p-r-y]
    let t = 0.3;
    let d = 0.05;
    let base = inputs_to_throttle(t, 0.0, 0.0, 0.0, true, MAX_POWER);

    let roll = inputs_to_throttle(t, d, 0.0, 0.0, true, MAX_POWER);
    assert!(roll[1] > base[1] && roll[2] > base[2]);
    assert!(roll[0] < base[0] && roll[3] < base[3]);

    let pitch = inputs_to_throttle(t, 0.0, d, 0.0, true, MAX_POWER);
    assert!(pitch[1] > base[1] && pitch[3] > base[3]);
    assert!(pitch[0] < base[0] && pitch[2] < base[2]);

    let yaw = inputs_to_throttle(t, 0.0, 0.0, d, true, MAX_POWER);
    assert!(yaw[0] > base[0] && yaw[1] > base[1]);
    assert!(yaw[2] < base[2] && yaw[3] < base[3]);
}

#[test]
fn alt_hold_latches_hover_throttle() {
    let mut m = MotorInput::new(0.0005, &Params::from_consts());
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

#[test]
fn params_reach_the_output() {
    // Identical inputs, raised angle P gain: the rate loop must push harder —
    // i.e. the construction-time params reach the motors. The tilt is kept
    // small so neither output hits the PID limits (which would mask the diff).
    let imu = ImuData {
        gyro: Vector3::zeros(),
        acc: Vector3::zeros(),
        mag: Vector3::zeros(),
    };
    // All channels neutral except throttle — a raw 0 on the stick channels
    // would normalize below RC_MIN and fake a huge stick input.
    let mut c = [992u16; 16];
    c[2] = (RC_MIN as f32 + 0.3 * (RC_MAX - RC_MIN) as f32) as u16;
    let rc = RcData::from_channels(c);
    let att_tilt = [0.01f32, 0.0, 0.0];

    let mut hot = Params::from_consts();
    hot.angle_p *= 4.0;
    let mut base = MotorInput::new(0.0005, &Params::from_consts());
    let mut boosted = MotorInput::new(0.0005, &hot);

    let out_base = base.update(
        &rc,
        &imu,
        &att_tilt,
        AltData {
            altitude: 0.0,
            velocity: 0.0,
            hold_on: false,
            went_on: false,
        },
        true,
    );
    let out_boost = boosted.update(
        &rc,
        &imu,
        &att_tilt,
        AltData {
            altitude: 0.0,
            velocity: 0.0,
            hold_on: false,
            went_on: false,
        },
        true,
    );

    // A roll attitude error tilts the X-pattern diagonally: spread must widen.
    let spread = |v: [u16; 4]| (v[1].max(v[3]) - v[0].min(v[2])) as i32;
    assert!(
        spread(out_boost) > spread(out_base),
        "angle_p should widen the motor spread: {out_boost:?} vs {out_base:?}"
    );
}
