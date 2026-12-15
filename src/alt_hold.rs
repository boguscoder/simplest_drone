use crate::{
    consts::ALT_HOLD_THROTTLE_MIN,
    rc_data::RcData,
    switch::{SwitchWatch, SwitchingPolicy},
};

static ALT_HOLD_STATE: SwitchWatch = SwitchWatch::new();

pub struct AltHold;

impl SwitchingPolicy for AltHold {
    type UpdateContext = RcData;
    type SafetyContext = bool;

    const NAME: &'static str = "ALT_HOLD";
    const STATE: &'static SwitchWatch = &ALT_HOLD_STATE;

    fn want_on(rc: &RcData) -> bool {
        rc.alt_hold() > 0.5 && rc.throttle() > ALT_HOLD_THROTTLE_MIN
    }

    fn want_off(rc: &RcData) -> bool {
        rc.alt_hold() < 0.5
    }

    fn force_off(_rc: &RcData, ok: bool) -> bool {
        !ok
    }
}
