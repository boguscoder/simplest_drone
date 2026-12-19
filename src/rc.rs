use crate::{consts::RC_TIMEOUT_MS, rc_data::RcData, setup};
use drone_consts::telemetry::*;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, watch::Watch};
use embassy_time::{Duration, with_timeout};

pub static RC_DATA: Watch<CriticalSectionRawMutex, RcData, 1> = Watch::new();

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RcError {
    None,
    Failsafe,
    ReadError,
    Timeout,
}

fn change_state(state: &mut RcError, new_state: RcError) {
    if *state != new_state {
        log::info!("RC error state changed from {:?} to {:?}", state, new_state);
        *state = new_state;
    }
}

#[embassy_executor::task]
pub async fn rc_task(mut uart: setup::UartReader) -> ! {
    let rc_timeout = Duration::from_millis(RC_TIMEOUT_MS);
    let mut read_buffer = [0u8; 25];
    let mut sbusparser = sbus::SBusPacketParser::new();
    let rc_sender = RC_DATA.sender();
    let mut state = RcError::None;

    loop {
        let read_result = with_timeout(rc_timeout, uart.read(&mut read_buffer)).await;
        match read_result {
            Ok(Ok(())) => {
                sbusparser.push_bytes(&read_buffer);
                if let Some(packet) = sbusparser.try_parse() {
                    match packet.failsafe {
                        false => {
                            change_state(&mut state, RcError::None);
                            let rc_data = RcData::from_channels(packet.channels);

                            #[rustfmt::skip]
                            tele!(
                                Mode::Rc,
                                rc_data.roll(), rc_data.pitch(), rc_data.yaw(),
                                rc_data.throttle(), rc_data.arm_switch(), rc_data.alt_hold(),
                                rc_data.bbox_record(), rc_data.bbox_flush());

                            rc_sender.send(rc_data);
                            continue;
                        }
                        true => change_state(&mut state, RcError::Failsafe),
                    }
                }
            }
            Ok(Err(_e)) => {
                change_state(&mut state, RcError::ReadError);
            }
            Err(_) => {
                change_state(&mut state, RcError::Timeout);
            }
        }
        rc_sender.clear();
    }
}
