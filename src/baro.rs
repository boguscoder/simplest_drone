use crate::{consts::BARO_HZ, setup};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, watch::Watch};
use embassy_time::{Duration, Ticker};

pub static ALT_DATA: Watch<CriticalSectionRawMutex, f32, 1> = Watch::new();

// Sensor ODR is 0.5 Hz; the task polls at BARO_HZ and mostly re-reads the
// same conversion, so calibration must be paced in real time, not ticks.
const SETTLE_TICKS: u64 = BARO_HZ * 15;
const SAMPLE_EVERY_TICKS: u64 = BARO_HZ * 2;
const CALIB_SAMPLES: u64 = 10;

#[inline(always)]
fn pressure_to_altitude(pressure: f32, base_pressure: f32) -> f32 {
    const A: f32 = 8434.359;
    const B: f32 = 3414.806;
    let x = (base_pressure - pressure) / base_pressure;
    A * x + B * x * x
}

#[embassy_executor::task]
pub async fn baro_task(mut baro: setup::BaroReader) -> ! {
    let mut ticker = Ticker::every(Duration::from_hz(BARO_HZ));
    let sender = ALT_DATA.sender();

    let mut ground_pressure: Option<f32> = None;
    let mut ticks: u64 = 0;
    let mut pressure_accumulator = 0.0f32;
    let mut sample_count: u64 = 0;

    loop {
        match baro.read_pres().await {
            Ok(pressure) => {
                ticks += 1;

                let altitude = match ground_pressure {
                    Some(base) => pressure_to_altitude(pressure, base),
                    None => {
                        if ticks > SETTLE_TICKS && ticks.is_multiple_of(SAMPLE_EVERY_TICKS) {
                            pressure_accumulator += pressure;
                            sample_count += 1;
                            if sample_count >= CALIB_SAMPLES {
                                let base = pressure_accumulator / sample_count as f32;
                                ground_pressure = Some(base);
                                log::info!("Baro calibrated. Base: {:.2} hPa", base);
                            }
                        }
                        0.0
                    }
                };

                sender.send(altitude);
            }
            Err(e) => {
                log::error!("Failed to read barometer: {:?}", e);
            }
        }

        ticker.next().await;
    }
}
