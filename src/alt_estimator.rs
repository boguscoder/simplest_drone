use crate::imu_data::ImuData;
use nalgebra::UnitQuaternion;
use signal_filters::{Pt2Filterf32, SignalFilter};

const GRAVITY: f32 = 9.81;
const TAU_ALT: f32 = 0.5;
const TAU_VEL: f32 = 4.0;
const AZ_FILTER_HZ: f32 = 15.0;
const FILTER_DT: f32 = 0.0005;

pub struct AltitudeEstimator {
    estimated_alt: f32,
    velocity_z: f32,
    az_filter: Pt2Filterf32,
}

impl AltitudeEstimator {
    pub fn new() -> AltitudeEstimator {
        let mut az_filter = Pt2Filterf32::new();
        az_filter.set_cutoff_frequency(AZ_FILTER_HZ, FILTER_DT);
        AltitudeEstimator {
            estimated_alt: 0.0,
            velocity_z: 0.0,
            az_filter,
        }
    }

    pub fn update(
        &mut self,
        quat: &UnitQuaternion<f32>,
        imu: &ImuData,
        baro_alt: Option<f32>,
        dt: f32,
    ) -> f32 {
        let x = quat[0];
        let y = quat[1];
        let z = quat[2];
        let w = quat[3];

        let accel_z_earth = 2.0 * (x * z - w * y) * imu.acc[0]
            + 2.0 * (y * z + w * x) * imu.acc[1]
            + (w * w - x * x - y * y + z * z) * imu.acc[2];

        let az = self
            .az_filter
            .update(accel_z_earth - GRAVITY);

        self.velocity_z += az * dt;
        self.estimated_alt += self.velocity_z * dt;

        if let Some(baro_alt) = baro_alt {
            let err = baro_alt - self.estimated_alt;
            self.estimated_alt += err * dt / (TAU_ALT + dt);
            self.velocity_z += err * dt / TAU_VEL;
        }

        self.estimated_alt
    }

    #[inline(always)]
    pub fn velocity_z(&self) -> f32 {
        self.velocity_z
    }
}