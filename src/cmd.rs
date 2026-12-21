#![cfg(any(feature = "serial", feature = "net"))]

use crate::{
    blackbox, params,
    telemetry::{PARAM_VALUE_CHANNEL, TELE_MODE},
};
use drone_consts::{params::ParamId, telemetry::*};
use portable_atomic::Ordering;

pub async fn process_payload(data: &[u8]) {
    // One packet can carry several coalesced commands; each has a fixed
    // wire length, so walk the buffer head by head.
    let mut rest = data;
    while let Some(cmd) = Command::parse(rest) {
        match cmd {
            Command::SetTelemetryMode(category) => {
                TELE_MODE.store(category as u8, Ordering::Relaxed);
            }
            Command::DumpFlash => {
                TELE_MODE.store(Mode::None as u8, Ordering::Release);
                blackbox::DUMP_SIGNAL.signal(());
            }
            Command::SetParam(id, value) => {
                params::apply(id, value).await;
                blackbox::SAVE_SIGNAL.signal(());
            }
            Command::GetParams => {
                for i in 0..ParamId::COUNT as u8 {
                    if let Ok(id) = ParamId::try_from(i) {
                        let value = params::get(id).await;
                        report_param(id, value);
                    }
                }
            }
        }
        rest = &rest[cmd.wire_len()..];
    }
}

fn report_param(id: ParamId, value: f32) {
    let mut frame = [0u8; TELE_FRAME_SIZE];
    frame[0] = PARAM_VALUE_START;
    frame[1] = id as u8;
    frame[2..6].copy_from_slice(&value.to_le_bytes());
    let _ = PARAM_VALUE_CHANNEL.try_send(frame);
}
