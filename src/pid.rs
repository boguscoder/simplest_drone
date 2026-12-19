use crate::consts::PID_I_LIMIT;
use signal_filters::{Pt2Filterf32, SignalFilter};

#[derive(Copy, Clone)]
pub struct Limits {
    pub min: f32,
    pub max: f32,
}

type LowPassFilter = Pt2Filterf32;

pub struct Pid {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    pub i: f32,
    error: f32,
    measured_rate: f32,
    cycle_time: f32,
    limit_i: f32,
    limit_pid: Option<Limits>,
    d_lp: Option<LowPassFilter>,
}

impl Pid {
    pub fn new(
        kp: f32,
        ki: f32,
        kd: f32,
        cycle_time: f32,
        limit_pid: Option<Limits>,
        d_filter_cutoff_hz: Option<f32>,
    ) -> Pid {
        let d_lp: Option<LowPassFilter> = d_filter_cutoff_hz.map(|freq| {
            let mut lp = LowPassFilter::new();
            lp.set_cutoff_frequency(freq, cycle_time);
            lp
        });

        Pid {
            kp,
            ki,
            kd,
            i: 0.0,
            error: 0.0,
            measured_rate: 0.0,
            cycle_time,
            limit_i: PID_I_LIMIT,
            limit_pid,
            d_lp,
        }
    }

    pub fn update(&mut self, desired: f32, measured: f32) -> f32 {
        self.update_inner(desired, measured, None)
    }

    pub fn update_with_derivative(&mut self, desired: f32, measured: f32, d: f32) -> f32 {
        self.update_inner(desired, measured, Some(d))
    }

    pub fn reset(&mut self, measured: f32) {
        self.i = 0.0;
        self.error = 0.0;
        self.measured_rate = measured;
        if let Some(filter) = &mut self.d_lp {
            filter.reset();
        }
    }

    pub fn zero_i(&mut self) {
        self.i = 0.0;
    }

    pub fn i_term(&self) -> f32 {
        self.i
    }

    fn update_inner(&mut self, desired: f32, measured: f32, d_override: Option<f32>) -> f32 {
        let error_rate = desired - measured;
        // P term
        let p = error_rate * self.kp;
        // I term
        let mut i = self.i + (error_rate * self.ki * self.cycle_time);
        i = i.clamp(-self.limit_i, self.limit_i);
        // D term
        let mut d = match d_override {
            Some(rate) => -self.kd * rate,
            None => -self.kd * (measured - self.measured_rate) / self.cycle_time,
        };

        if let Some(filter) = &mut self.d_lp {
            d = filter.update(d);
        }

        let pid = p + i + d;

        let output = if let Some(limits) = self.limit_pid {
            pid.clamp(limits.min, limits.max)
        } else {
            pid
        };

        self.measured_rate = measured;
        self.error = error_rate;

        if let Some(limits) = self.limit_pid {
            let saturated_low = output <= limits.min && i < 0.0;
            let saturated_high = output >= limits.max && i > 0.0;
            if !saturated_low && !saturated_high {
                self.i = i;
            }
        } else {
            self.i = i;
        }

        output
    }
}
