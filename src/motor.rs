use crate::consts::*;
use crate::{
    imu_data::ImuData,
    pid::{Limits, Pid},
    rc_data::RcData,
};
use drone_consts::telemetry::*;

pub fn pid_to_throttle(rc: f32) -> u16 {
    let clamped_rc = rc.clamp(0.0, MAX_POWER);
    (THROTTLE_MIN + SLOPE * clamped_rc) as u16
}

fn inputs_to_throttle(
    throttle: f32,
    pid_roll: f32,
    pid_pitch: f32,
    pid_yaw: f32,
    is_armed: bool,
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
            pid_to_throttle(mixed_vals[0]),
            pid_to_throttle(mixed_vals[1]),
            pid_to_throttle(mixed_vals[2]),
            pid_to_throttle(mixed_vals[3]),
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

pub struct MotorInput {
    pid_roll: Pid,
    pid_pitch: Pid,
    pid_yaw: Pid,
}

impl MotorInput {
    pub fn new(cycle_time: f32) -> MotorInput {
        let pid_limits = Some(Limits {
            min: PID_LIMIT_MIN,
            max: PID_LIMIT_MAX,
        });

        MotorInput {
            pid_roll: Pid::new(
                KP_FIXED,
                KI_FIXED,
                KD_FIXED,
                cycle_time,
                pid_limits,
                Some(D_FILTER_CUTOFF_HZ),
            ),
            pid_pitch: Pid::new(
                KP_FIXED,
                KI_FIXED,
                KD_FIXED,
                cycle_time,
                pid_limits,
                Some(D_FILTER_CUTOFF_HZ),
            ),
            pid_yaw: Pid::new(
                YAW_KP_FIXED,
                YAW_KI_FIXED,
                YAW_KD_FIXED,
                cycle_time,
                pid_limits,
                None,
            ),
        }
    }

    pub fn update(
        &mut self,
        rc_data: &RcData,
        imu: &ImuData,
        att: &[f32; 3],
        is_armed: bool,
    ) -> [u16; 4] {
        let allow_i_term = rc_data.throttle() > I_TERM_THROTTLE_LIMIT;

        if !allow_i_term || !is_armed {
            self.pid_roll.i = 0.0;
            self.pid_pitch.i = 0.0;
            self.pid_yaw.i = 0.0;
        }

        let throttle = rc_data.throttle() * THROTTLE_STICK_MAX;

        let target_angle_roll = -rc_data.roll() * MAX_LEAN_ANGLE;
        let angle_error_roll = target_angle_roll - att[0];
        let target_rate_roll = angle_error_roll * ANGLE_P_GAIN;
        let pid_roll = self.pid_roll.update(target_rate_roll, imu.gyro[0]);

        let target_angle_pitch = rc_data.pitch() * MAX_LEAN_ANGLE;
        let angle_error_pitch = target_angle_pitch - att[1];
        let target_rate_pitch = angle_error_pitch * ANGLE_P_GAIN;
        let pid_pitch = self.pid_pitch.update(target_rate_pitch, imu.gyro[1]);

        let pid_yaw = self.pid_yaw.update(rc_data.yaw() * YAW_RATE, imu.gyro[2]);

        tele!(
            Mode::Pid,
            pid_roll,
            pid_pitch,
            pid_yaw,
            self.pid_roll.i,
            self.pid_pitch.i,
            self.pid_yaw.i,
        );

        inputs_to_throttle(throttle, pid_roll, pid_pitch, pid_yaw, is_armed)
    }
}
