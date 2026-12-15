use crate::imu_data::ImuData;
use nalgebra::UnitQuaternion;

const GRAVITY: f32 = 9.81;
const K_ALT: f32 = 2.0;
const K_VEL: f32 = 0.5;

pub struct AltitudeEstimator {
    estimated_alt: f32,
    velocity_z: f32,
}

impl AltitudeEstimator {
    pub fn new() -> AltitudeEstimator {
        AltitudeEstimator {
            estimated_alt: 0.0,
            velocity_z: 0.0,
        }
    }

    pub fn update(
        &mut self,
        quat: &UnitQuaternion<f32>,
        imu: &ImuData,
        baro_alt: f32,
        dt: f32,
    ) -> f32 {
        let x = quat[0];
        let y = quat[1];
        let z = quat[2];
        let w = quat[3];

        let mut accel_z_earth = 2.0 * (x * z - w * y) * imu.acc[0]
            + 2.0 * (y * z + w * x) * imu.acc[1]
            + (w * w - x * x - y * y + z * z) * imu.acc[2];

        accel_z_earth -= GRAVITY;

        if accel_z_earth.abs() < 0.05 {
            accel_z_earth = 0.0;
        }

        self.velocity_z += accel_z_earth * dt;
        self.estimated_alt += self.velocity_z * dt;

        let alt_error = baro_alt - self.estimated_alt;

        self.estimated_alt += alt_error * K_ALT * dt;
        self.velocity_z += alt_error * K_VEL * dt;

        self.estimated_alt
    }

    #[inline(always)]
    pub fn velocity_z(&self) -> f32 {
        self.velocity_z
    }
}
