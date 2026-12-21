use crate::{
    consts::*,
    imu_data::ImuData,
    params::Params,
    pid::{Limits, Pid},
    rc_data::RcData,
};
use drone_consts::telemetry::*;

pub fn pid_to_throttle(rc: f32, max_power: f32) -> u16 {
    let clamped_rc = rc.clamp(0.0, max_power);
    (THROTTLE_MIN + SLOPE * clamped_rc) as u16
}

pub(crate) fn inputs_to_throttle(
    throttle: f32,
    pid_roll: f32,
    pid_pitch: f32,
    pid_yaw: f32,
    is_armed: bool,
    max_power: f32,
) -> [u16; 4] {
    let mixed_vals = [
        throttle - pid_pitch - pid_roll + pid_yaw,
        throttle + pid_pitch + pid_roll + pid_yaw,
        throttle - pid_pitch + pid_roll - pid_yaw,
        throttle + pid_pitch - pid_roll - pid_yaw,
    ];

    tele!(
        Mode::Mix,
        mixed_vals[0],
        mixed_vals[1],
        mixed_vals[2],
        mixed_vals[3]
    );

    let throttle_vals = if is_armed {
        [
            pid_to_throttle(mixed_vals[0], max_power),
            pid_to_throttle(mixed_vals[1], max_power),
            pid_to_throttle(mixed_vals[2], max_power),
            pid_to_throttle(mixed_vals[3], max_power),
        ]
    } else {
        [0u16; 4]
    };

    tele!(
        Mode::Dshot,
        throttle_vals[0],
        throttle_vals[1],
        throttle_vals[2],
        throttle_vals[3]
    );

    throttle_vals
}

pub struct AltData {
    pub altitude: f32,
    pub velocity: f32,
    pub hold_on: bool,
    pub went_on: bool,
}

pub struct MotorInput {
    pid_roll: Pid,
    pid_pitch: Pid,
    pid_yaw: Pid,
    pid_alt: Pid,
    target_alt: f32,
    hover_throttle: f32,
    max_power: f32,
    max_lean_rad: f32,
    yaw_rate_rad: f32,
    angle_p: f32,
    i_term_thr: f32,
}

impl MotorInput {
    pub fn new(cycle_time: f32, params: &Params) -> MotorInput {
        let pid_limits = Some(Limits {
            min: params.pid_limit_min,
            max: params.pid_limit_max,
        });

        MotorInput {
            pid_roll: Pid::new(
                params.rate_kp,
                params.rate_ki,
                params.rate_kd,
                cycle_time,
                pid_limits,
                Some(params.d_filter_hz),
            ),
            pid_pitch: Pid::new(
                params.rate_kp,
                params.rate_ki,
                params.rate_kd,
                cycle_time,
                pid_limits,
                Some(params.d_filter_hz),
            ),
            pid_yaw: Pid::new(
                params.yaw_kp,
                params.yaw_ki,
                params.yaw_kd,
                cycle_time,
                pid_limits,
                None,
            ),
            pid_alt: Pid::new(
                params.alt_kp,
                params.alt_ki,
                params.alt_kd,
                cycle_time,
                pid_limits,
                Some(params.alt_d_filter_hz),
            ),
            target_alt: 0.0,
            hover_throttle: 0.0,
            max_power: params.max_power,
            max_lean_rad: params.max_lean_angle.to_radians(),
            yaw_rate_rad: params.yaw_rate.to_radians(),
            angle_p: params.angle_p,
            i_term_thr: params.i_term_throttle_limit,
        }
    }

    pub fn update(
        &mut self,
        rc_data: &RcData,
        imu: &ImuData,
        att: &[f32; 3],
        alt: AltData,
        is_armed: bool,
    ) -> [u16; 4] {
        let allow_i_term = rc_data.throttle() > self.i_term_thr;

        if !allow_i_term || !is_armed {
            self.pid_roll.zero_i();
            self.pid_pitch.zero_i();
            self.pid_yaw.zero_i();
        }

        if !allow_i_term || !is_armed || !alt.hold_on {
            self.pid_alt.zero_i();
        }

        if alt.went_on {
            self.target_alt = alt.altitude;
            self.hover_throttle = rc_data.throttle() * THROTTLE_STICK_MAX;
            self.pid_alt.reset(alt.altitude);
            log::info!(
                "AltHold locked: {:.2}m | Hover throttle: {:.2}",
                self.target_alt,
                self.hover_throttle
            );
        }

        let mut pid_alt = 0.0;
        let throttle = if alt.hold_on {
            pid_alt =
                self.pid_alt
                    .update_with_derivative(self.target_alt, alt.altitude, alt.velocity);
            (self.hover_throttle + pid_alt).clamp(0.0, self.max_power)
        } else {
            rc_data.throttle() * THROTTLE_STICK_MAX
        };

        let target_angle_roll = -rc_data.roll() * self.max_lean_rad;
        let angle_error_roll = target_angle_roll - att[0];
        let target_rate_roll = angle_error_roll * self.angle_p;
        let pid_roll = self.pid_roll.update(target_rate_roll, imu.gyro[0]);

        let target_angle_pitch = rc_data.pitch() * self.max_lean_rad;
        let angle_error_pitch = target_angle_pitch - att[1];
        let target_rate_pitch = angle_error_pitch * self.angle_p;
        let pid_pitch = self.pid_pitch.update(target_rate_pitch, imu.gyro[1]);

        let pid_yaw = self
            .pid_yaw
            .update(rc_data.yaw() * self.yaw_rate_rad, imu.gyro[2]);

        tele!(
            Mode::Pid,
            pid_roll,
            pid_pitch,
            pid_yaw,
            pid_alt,
            self.pid_roll.i_term(),
            self.pid_pitch.i_term(),
            self.pid_yaw.i_term(),
            self.pid_alt.i_term(),
        );

        inputs_to_throttle(
            throttle,
            pid_roll,
            pid_pitch,
            pid_yaw,
            is_armed,
            self.max_power,
        )
    }
}
