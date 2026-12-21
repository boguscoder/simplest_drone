#![no_std]
#![no_main]
#![feature(associated_type_defaults)]

#[macro_use]
mod telemetry;

mod alt_estimator;
mod alt_hold;
mod arming;
mod attitude;
mod baro;
mod consts;
mod device;
mod imu;
mod imu_data;
mod led;
mod motor;
mod params;
mod pid;
mod rc;
mod rc_data;
mod setup;
mod switch;
mod usb;

#[cfg(any(feature = "serial", feature = "net"))]
mod cmd;

#[cfg(feature = "net")]
mod usb_net;

#[cfg(feature = "telemetry")]
mod blackbox;

#[cfg(feature = "telemetry")]
use blackbox::{FlushSwitch, RecordSwitch};

use alt_estimator::AltitudeEstimator;
use alt_hold::AltHold;
use arming::Arming;
use attitude::Attitude;
use consts::*;
use drone_consts::telemetry::*;
use embassy_dshot::{Command, DshotPioTrait};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker};
use led::{LED_STATE, SysState};
use motor::AltData;
use panic_probe as _;
use rc_data::RcData;
use switch::{Switch, SwitchState};

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut dshot = setup::connect(spawner).await;

    let mut loop_ticker = Ticker::every(Duration::from_hz(TICK_HZ));
    let mut last_loop = Instant::now();

    let (mut arming, mut alt_hold) = (Switch::<Arming>::new(), Switch::<AltHold>::new());

    let (mut rc_reader, mut imu_reader, mut alt_reader) = (
        rc::RC_DATA.receiver().unwrap(),
        imu::IMU_DATA.receiver().unwrap(),
        baro::ALT_DATA.receiver().unwrap(),
    );

    let params = params::snapshot().await;
    let (mut att_transformer, mut alt_estimator) = (
        Attitude::new(params.ahrs_beta),
        AltitudeEstimator::new(&params),
    );

    #[cfg(feature = "telemetry")]
    let (mut record, mut flush) = (Switch::<RecordSwitch>::new(), Switch::<FlushSwitch>::new());

    const ZERO_RC: RcData = RcData::from_channels([0; 16]);

    let mut last_imu: Option<Instant> = None;
    let mut last_baro: Option<Instant> = None;
    let mut led: Option<SysState> = None;
    let mut motor = motor::MotorInput::new(CYCLE_TIME, &params);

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

        let alt = match alt_reader.try_changed() {
            Some(fresh) => {
                last_baro = Some(now);
                Some(fresh)
            }
            None => alt_reader.try_get(),
        };
        let baro_ok = last_baro
            .is_some_and(|t| now.duration_since(t) <= Duration::from_millis(BARO_STALE_MS));

        let rc_ref = rc.as_ref().unwrap_or(&ZERO_RC);
        arming.update(rc_ref, rc.is_some() && imu_ok);
        alt_hold.update(rc_ref, arming.state() == SwitchState::Active && baro_ok);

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

        let alt_hold_on = alt_hold.state() == SwitchState::Active;
        let alt_hold_went_on = alt_hold.went_on();

        let throttle = if let (Some(imu), Some(rc), Some(alt)) = (imu, rc, alt) {
            att_transformer
                .update(&imu.gyro, &imu.acc, &imu.mag, loop_dt)
                .map(|quat| {
                    let alt = alt_estimator.update(&quat, &imu, baro_ok.then_some(alt), loop_dt);
                    let att: [f32; 3] = quat.euler_angles().into();
                    tele!(Mode::Attitude, att[0], att[1], att[2], alt);

                    motor.update(
                        &rc,
                        &imu,
                        &att,
                        AltData {
                            altitude: alt,
                            velocity: alt_estimator.velocity_z(),
                            hold_on: alt_hold_on,
                            went_on: alt_hold_went_on,
                        },
                        arming.state() == SwitchState::Active,
                    )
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
