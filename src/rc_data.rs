use crate::consts::{RC_MAX, RC_MIN};

#[derive(Clone)]
pub struct RcData([u16; 16]);

impl RcData {
    pub const fn from_channels(channels: [u16; 16]) -> RcData {
        RcData(channels)
    }

    pub fn roll(&self) -> f32 {
        Self::normalize(self.0[0], RC_MIN, RC_MAX, -1.0, 1.0)
    }

    pub fn pitch(&self) -> f32 {
        Self::normalize(self.0[1], RC_MIN, RC_MAX, -1.0, 1.0)
    }

    pub fn throttle(&self) -> f32 {
        Self::normalize(self.0[2], RC_MIN, RC_MAX, 0.0, 1.0)
    }

    pub fn yaw(&self) -> f32 {
        Self::normalize(self.0[3], RC_MIN, RC_MAX, -1.0, 1.0)
    }

    pub fn arm_switch(&self) -> f32 {
        Self::normalize(self.0[4], RC_MIN, RC_MAX, 0.0, 1.0)
    }

    pub fn alt_hold(&self) -> f32 {
        Self::normalize(self.0[5], RC_MIN, RC_MAX, 0.0, 1.0)
    }

    pub fn bbox_record(&self) -> f32 {
        Self::normalize(self.0[6], RC_MIN, RC_MAX, 0.0, 2.0)
    }

    pub fn bbox_flush(&self) -> f32 {
        Self::normalize(self.0[7], RC_MIN, RC_MAX, 0.0, 2.0)
    }

    fn normalize(
        val: u16,
        original_min: u16,
        original_max: u16,
        new_min: f32,
        new_max: f32,
    ) -> f32 {
        new_min
            + ((new_max - new_min)
                * ((val as f32 - original_min as f32) / (original_max - original_min) as f32))
    }
}
