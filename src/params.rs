use crate::consts::*;
use drone_consts::params::ParamId;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};

#[derive(Clone, Copy)]
pub struct Params {
    pub rate_kp: f32,
    pub rate_ki: f32,
    pub rate_kd: f32,
    pub yaw_kp: f32,
    pub yaw_ki: f32,
    pub yaw_kd: f32,
    pub alt_kp: f32,
    pub alt_ki: f32,
    pub alt_kd: f32,
    pub angle_p: f32,
    pub ahrs_beta: f32,
    pub d_filter_hz: f32,
    pub alt_d_filter_hz: f32,
    pub pid_limit_min: f32,
    pub pid_limit_max: f32,
    pub pid_i_limit: f32,
    pub max_lean_angle: f32,
    pub yaw_rate: f32,
    pub tau_alt: f32,
    pub tau_vel: f32,
    pub az_filter_hz: f32,
    pub i_term_throttle_limit: f32,
    pub max_power: f32,
}

impl Params {
    pub const fn from_consts() -> Self {
        Self {
            rate_kp: KP_FIXED,
            rate_ki: KI_FIXED,
            rate_kd: KD_FIXED,
            yaw_kp: YAW_KP_FIXED,
            yaw_ki: YAW_KI_FIXED,
            yaw_kd: YAW_KD_FIXED,
            alt_kp: ALT_KP_FIXED,
            alt_ki: ALT_KI_FIXED,
            alt_kd: ALT_KD_FIXED,
            angle_p: ANGLE_P_GAIN,
            ahrs_beta: AHRS_BETA,
            d_filter_hz: D_FILTER_CUTOFF_HZ,
            alt_d_filter_hz: ALT_D_FILTER_CUTOFF_HZ,
            pid_limit_min: PID_LIMIT_MIN,
            pid_limit_max: PID_LIMIT_MAX,
            pid_i_limit: PID_I_LIMIT,
            max_lean_angle: MAX_LEAN_ANGLE_DEG,
            yaw_rate: YAW_RATE_DEG,
            tau_alt: TAU_ALT,
            tau_vel: TAU_VEL,
            az_filter_hz: AZ_FILTER_HZ,
            i_term_throttle_limit: I_TERM_THROTTLE_LIMIT,
            max_power: MAX_POWER,
        }
    }

    pub fn get(&self, id: ParamId) -> f32 {
        match id {
            ParamId::RateKp => self.rate_kp,
            ParamId::RateKi => self.rate_ki,
            ParamId::RateKd => self.rate_kd,
            ParamId::YawKp => self.yaw_kp,
            ParamId::YawKi => self.yaw_ki,
            ParamId::YawKd => self.yaw_kd,
            ParamId::AltKp => self.alt_kp,
            ParamId::AltKi => self.alt_ki,
            ParamId::AltKd => self.alt_kd,
            ParamId::AngleP => self.angle_p,
            ParamId::AhrsBeta => self.ahrs_beta,
            ParamId::DFilterHz => self.d_filter_hz,
            ParamId::AltDFilterHz => self.alt_d_filter_hz,
            ParamId::PidLimitMin => self.pid_limit_min,
            ParamId::PidLimitMax => self.pid_limit_max,
            ParamId::PidILimit => self.pid_i_limit,
            ParamId::MaxLeanAngle => self.max_lean_angle,
            ParamId::YawRate => self.yaw_rate,
            ParamId::TauAlt => self.tau_alt,
            ParamId::TauVel => self.tau_vel,
            ParamId::AzFilterHz => self.az_filter_hz,
            ParamId::ITermThrottleLimit => self.i_term_throttle_limit,
            ParamId::MaxPower => self.max_power,
        }
    }

    #[cfg_attr(not(feature = "telemetry"), allow(dead_code))]
    pub fn set(&mut self, id: ParamId, value: f32) -> f32 {
        if value.is_nan() {
            return self.get(id);
        }
        let v = value.clamp(id.min(), id.max());
        match id {
            ParamId::RateKp => self.rate_kp = v,
            ParamId::RateKi => self.rate_ki = v,
            ParamId::RateKd => self.rate_kd = v,
            ParamId::YawKp => self.yaw_kp = v,
            ParamId::YawKi => self.yaw_ki = v,
            ParamId::YawKd => self.yaw_kd = v,
            ParamId::AltKp => self.alt_kp = v,
            ParamId::AltKi => self.alt_ki = v,
            ParamId::AltKd => self.alt_kd = v,
            ParamId::AngleP => self.angle_p = v,
            ParamId::AhrsBeta => self.ahrs_beta = v,
            ParamId::DFilterHz => self.d_filter_hz = v,
            ParamId::AltDFilterHz => self.alt_d_filter_hz = v,
            ParamId::PidLimitMin => self.pid_limit_min = v,
            ParamId::PidLimitMax => self.pid_limit_max = v,
            ParamId::PidILimit => self.pid_i_limit = v,
            ParamId::MaxLeanAngle => self.max_lean_angle = v,
            ParamId::YawRate => self.yaw_rate = v,
            ParamId::TauAlt => self.tau_alt = v,
            ParamId::TauVel => self.tau_vel = v,
            ParamId::AzFilterHz => self.az_filter_hz = v,
            ParamId::ITermThrottleLimit => self.i_term_throttle_limit = v,
            ParamId::MaxPower => self.max_power = v,
        }
        v
    }
}

static PARAMS: Mutex<CriticalSectionRawMutex, Params> = Mutex::new(Params::from_consts());

pub async fn snapshot() -> Params {
    *PARAMS.lock().await
}

#[cfg(any(feature = "serial", feature = "net"))]
pub async fn apply(id: ParamId, value: f32) {
    PARAMS.lock().await.set(id, value);
}

#[cfg(any(feature = "serial", feature = "net"))]
pub async fn get(id: ParamId) -> f32 {
    PARAMS.lock().await.get(id)
}

#[cfg(feature = "telemetry")]
pub async fn values() -> [f32; ParamId::COUNT] {
    let guard = PARAMS.lock().await;
    core::array::from_fn(|i| ParamId::try_from(i as u8).map_or(0.0, |id| guard.get(id)))
}

#[cfg(feature = "telemetry")]
pub async fn load_values(values: [f32; ParamId::COUNT]) {
    let mut guard = PARAMS.lock().await;
    for (i, value) in values.into_iter().enumerate() {
        if let Ok(id) = ParamId::try_from(i as u8) {
            guard.set(id, value);
        }
    }
}

#[cfg(feature = "telemetry")]
pub fn defaults_fingerprint() -> u32 {
    let p = Params::from_consts();
    let mut h = 2166136261u32;
    for i in 0..ParamId::COUNT as u8 {
        if let Ok(id) = ParamId::try_from(i) {
            h = (h ^ p.get(id).to_bits()).wrapping_mul(16777619);
        }
    }
    h
}
