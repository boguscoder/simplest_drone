//! Runtime params store unit tests.

#[path = "../../src/consts.rs"]
mod consts;
#[path = "../../src/params.rs"]
mod params;

use drone_consts::params::ParamId;
use params::Params;

#[test]
fn defaults_match_consts() {
    let p = Params::from_consts();
    assert_eq!(p.rate_kp, consts::KP_FIXED);
    assert_eq!(p.rate_ki, consts::KI_FIXED);
    assert_eq!(p.rate_kd, consts::KD_FIXED);
    assert_eq!(p.yaw_ki, consts::YAW_KI_FIXED);
    assert_eq!(p.alt_kd, consts::ALT_KD_FIXED);
    assert_eq!(p.ahrs_beta, consts::AHRS_BETA);
    assert_eq!(p.max_lean_angle, consts::MAX_LEAN_ANGLE_DEG);
    assert_eq!(p.tau_alt, consts::TAU_ALT);
    assert_eq!(p.tau_vel, consts::TAU_VEL);
    assert_eq!(p.max_power, consts::MAX_POWER);
    assert_eq!(p.pid_i_limit, consts::PID_I_LIMIT);
}

#[test]
fn set_clamps_to_bounds() {
    let mut p = Params::from_consts();

    // Above the ceiling.
    let applied = p.set(ParamId::RateKp, 999.0);
    assert_eq!(applied, ParamId::RateKp.max());
    assert_eq!(p.get(ParamId::RateKp), ParamId::RateKp.max());

    // Below the floor.
    let applied = p.set(ParamId::RateKp, -5.0);
    assert_eq!(applied, 0.0);
    assert_eq!(p.get(ParamId::RateKp), 0.0);

    // The power cap can never be pushed past its hard ceiling.
    let applied = p.set(ParamId::MaxPower, 1.5);
    assert_eq!(applied, 0.6);
    assert_eq!(p.get(ParamId::MaxPower), 0.6);
}

#[test]
fn set_get_round_trip() {
    let mut p = Params::from_consts();
    let samples = [
        (ParamId::YawKd, 0.001),
        (ParamId::AhrsBeta, 0.2),
        (ParamId::DFilterHz, 42.0),
        (ParamId::PidLimitMin, -0.25),
        (ParamId::TauVel, 6.5),
        (ParamId::ITermThrottleLimit, 0.05),
    ];
    for (id, value) in samples {
        let applied = p.set(id, value);
        assert_eq!(applied, value, "{id:?}");
        assert_eq!(p.get(id), value, "{id:?}");
    }
}

#[test]
fn nan_is_ignored() {
    let mut p = Params::from_consts();
    let before = p.get(ParamId::AltKp);
    let applied = p.set(ParamId::AltKp, f32::NAN);
    assert_eq!(applied, before);
    assert_eq!(p.get(ParamId::AltKp), before);
}

#[test]
fn every_id_is_reachable() {
    let mut p = Params::from_consts();
    for i in 0..ParamId::COUNT {
        let id = ParamId::try_from(i as u8).unwrap();
        // Every param must round-trip through set/get at its default.
        let default = p.get(id);
        assert!(!default.is_nan(), "{id:?} default is NaN");
        let applied = p.set(id, default);
        assert_eq!(applied, default, "{id:?}");
        assert_eq!(p.get(id), default, "{id:?}");
    }
}