#![no_std]
#![no_main]
#![feature(associated_type_defaults)]

#[macro_use]
mod telemetry;

mod arming;
mod attitude;
mod consts;
mod device;
mod imu;
mod led;
mod logs;
mod motor;
mod pid;
mod rc;
mod setup;
mod switch;
mod usb;

#[cfg(feature = "telemetry")]
mod cmd;

#[cfg(feature = "telemetry")]
mod blackbox;

#[cfg(feature = "telemetry")]
use blackbox::{FlushSwitch, RecordSwitch};

use arming::Arming;
use attitude::Attitude;
use consts::*;
use drone_consts::telemetry::*;
use embassy_dshot::{Command, DshotPioTrait};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker};
use led::{LED_STATE, SysState};
use panic_probe as _;
use rc::RcData;
use switch::{Switch, SwitchState};

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut dshot = setup::connect(spawner).await;

    let mut loop_ticker = Ticker::every(Duration::from_hz(TICK_HZ));
    let mut motor = motor::MotorInput::new(CYCLE_TIME);
    let mut arming = Switch::<Arming>::new();
    let mut rc_reader = rc::RC_DATA.receiver().unwrap();
    let mut imu_reader = imu::IMU_DATA.receiver().unwrap();
    let mut att_transformer = Attitude::new();

    #[cfg(feature = "telemetry")]
    let (mut record, mut flush) = (Switch::<RecordSwitch>::new(), Switch::<FlushSwitch>::new());

    const ZERO_RC: RcData = RcData::from_channels([0; 16]);

    let mut last_imu: Option<Instant> = None;
    let mut last_loop = Instant::now();
    let mut led: Option<SysState> = None;

    loop {
        let now = Instant::now();
        let loop_dt = (now.duration_since(last_loop).as_micros() as f32 / 1_000_000.0).min(0.01);
        last_loop = now;
        let rc = rc_reader.try_get();

        let imu = match imu_reader.try_changed() {
            Some(fresh) => {
                last_imu = Some(now);
                Some(fresh)
            }
            None => imu_reader.try_get(),
        };
        let imu_ok =
            last_imu.is_none_or(|t| now.duration_since(t) <= Duration::from_millis(IMU_STALE_MS));
        if !imu_ok {
            rl_log!(TICK_HZ, "IMU stale, failsafe disarm");
        }

        let rc_ref = rc.as_ref().unwrap_or(&ZERO_RC);
        arming.update(rc_ref, rc.is_some() && imu_ok);

        if imu.is_some() {
            let want = if rc.is_none() {
                SysState::Fail
            } else if arming.state() == SwitchState::Active {
                SysState::Armed
            } else {
                SysState::Ready
            };
            if Some(want) != led {
                led = Some(want);
                LED_STATE.sender().send(want);
            }
        }

        #[cfg(feature = "telemetry")]
        {
            record.update(rc_ref, ());
            flush.update(rc_ref, ());
        }

        let throttle = if let (Some(imu), Some(rc)) = (imu, rc) {
            att_transformer
                .update(&imu.gyro, &imu.acc, &imu.mag, loop_dt)
                .map(|quat| {
                    let att: [f32; 3] = quat.euler_angles().into();
                    tele!(Mode::Attitude, att[0], att[1], att[2]);

                    motor.update(&rc, &imu, &att, arming.state() == SwitchState::Active)
                })
        } else {
            None
        };

        match (throttle, arming.state()) {
            (Some(t), SwitchState::Active) => dshot.throttle_clamp(t).unwrap_or_default(),
            _ => dshot.send_command(Command::MotorStop),
        }

        loop_ticker.next().await;
    }
}
