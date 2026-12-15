//! Arming and altitude-hold policy tests.
#![feature(associated_type_defaults)]

#[path = "../../src/alt_hold.rs"]
mod alt_hold;
#[path = "../../src/arming.rs"]
mod arming;
#[allow(dead_code)]
#[path = "../../src/consts.rs"]
mod consts;
#[path = "../../src/rc_data.rs"]
mod rc_data;
#[path = "../../src/switch.rs"]
mod switch;

use alt_hold::AltHold;
use arming::Arming;
use consts::{ALT_HOLD_THROTTLE_MIN, ARM_HOLD_TICKS, DISARM_HOLD_TICKS, RC_MAX, RC_MIN};
use rc_data::RcData;
use switch::{Switch, SwitchState, SwitchingPolicy};

fn raw(norm: f32) -> u16 {
    (RC_MIN as f32 + norm * (RC_MAX - RC_MIN) as f32) as u16
}

fn rc(throttle: f32, arm: f32, alt_hold: f32) -> RcData {
    let mut ch = [0u16; 16];
    ch[2] = raw(throttle);
    ch[4] = raw(arm);
    ch[5] = raw(alt_hold);
    RcData::from_channels(ch)
}

// ---------------------------------------------------------------- arming

#[test]
fn arming_engages_after_hold_ticks() {
    let mut sw = Switch::<Arming>::new();
    let good = rc(0.05, 0.9, 0.0);
    for n in 1..ARM_HOLD_TICKS {
        assert_eq!(sw.update(&good, true), SwitchState::Inactive, "tick {n}");
    }
    assert_eq!(sw.update(&good, true), SwitchState::Active);
    assert!(sw.went_on());
}

#[test]
fn arming_blocked_at_high_throttle() {
    let mut sw = Switch::<Arming>::new();
    for _ in 0..ARM_HOLD_TICKS * 2 {
        assert_eq!(
            sw.update(&rc(0.5, 0.9, 0.0), true),
            SwitchState::Inactive
        );
    }
}

#[test]
fn arming_disarm_needs_hold_ticks() {
    let mut sw = Switch::<Arming>::new();
    let armed = rc(0.05, 0.9, 0.0);
    for _ in 0..ARM_HOLD_TICKS {
        sw.update(&armed, true);
    }
    let off = rc(0.05, 0.0, 0.0);
    for n in 1..DISARM_HOLD_TICKS {
        assert_eq!(sw.update(&off, true), SwitchState::Active, "tick {n}");
    }
    assert_eq!(sw.update(&off, true), SwitchState::Inactive);
}

#[test]
fn arming_rc_or_imu_loss_disarms_immediately() {
    let mut sw = Switch::<Arming>::new();
    let armed = rc(0.05, 0.9, 0.0);
    for _ in 0..ARM_HOLD_TICKS {
        sw.update(&armed, true);
    }
    assert_eq!(sw.update(&armed, false), SwitchState::Inactive);
}

// ---------------------------------------------------------------- alt hold

#[test]
fn alt_hold_engages_above_min_throttle() {
    let mut sw = Switch::<AltHold>::new();
    let on = rc(ALT_HOLD_THROTTLE_MIN + 0.05, 0.9, 0.9);
    for _ in 0..AltHold::ON_TICKS - 1 {
        assert_eq!(sw.update(&on, true), SwitchState::Inactive);
    }
    assert_eq!(sw.update(&on, true), SwitchState::Active);
}

#[test]
fn alt_hold_blocked_below_min_throttle() {
    let mut sw = Switch::<AltHold>::new();
    let low = rc(ALT_HOLD_THROTTLE_MIN, 0.9, 0.9);
    for _ in 0..AltHold::ON_TICKS * 2 {
        assert_eq!(sw.update(&low, true), SwitchState::Inactive);
    }
}

#[test]
fn alt_hold_safety_trip_is_immediate() {
    let mut sw = Switch::<AltHold>::new();
    let on = rc(ALT_HOLD_THROTTLE_MIN + 0.05, 0.9, 0.9);
    for _ in 0..AltHold::ON_TICKS {
        sw.update(&on, true);
    }
    assert_eq!(sw.update(&on, false), SwitchState::Inactive);
}