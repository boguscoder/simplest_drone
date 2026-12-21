use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, watch::Watch};
use embassy_time::Timer;
use smart_leds::RGB8;

use crate::setup::NeoWs;

#[derive(Clone, Copy, PartialEq)]
pub enum SysState {
    Placement,
    Calibration,
    Ready,
    Armed,
    #[cfg(feature = "telemetry")]
    Flashing,
    Fail,
}

pub static LED_STATE: Watch<CriticalSectionRawMutex, SysState, 1> = Watch::new();

#[embassy_executor::task]
pub async fn led_task(mut ws: NeoWs) -> ! {
    let mut sys_rx = LED_STATE.receiver().unwrap();
    let mut on = false;

    loop {
        let state = sys_rx.try_get().unwrap_or(SysState::Placement);
        // (color, half-period ms); 0 = solid
        #[rustfmt::skip]
        let (base, half_period_ms) = match state {
            SysState::Placement => (RGB8::new(0, 0, 255), 500),     // blue
            SysState::Calibration => (RGB8::new(255, 140, 0), 500), // orange
            SysState::Ready => (RGB8::new(50, 50, 50), 0),          // white
            SysState::Armed => (RGB8::new(0, 255, 0), 0),           // green
            #[cfg(feature = "telemetry")]
            SysState::Flashing => (RGB8::new(255, 0, 255), 500),    // magenta
            SysState::Fail => (RGB8::new(255, 0, 0), 60),           // red strobe
        };

        if half_period_ms == 0 {
            ws.write(&[base]).await;
            Timer::after_millis(250).await;
        } else {
            on = !on;
            ws.write(&[if on { base } else { RGB8::new(0, 0, 0) }])
                .await;
            Timer::after_millis(half_period_ms).await;
        }
    }
}
