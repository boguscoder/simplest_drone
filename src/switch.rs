use crate::consts::SWITCH_FOLLOWERS;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, watch::Watch};

#[cfg(feature = "telemetry")]
use embassy_sync::watch::Receiver;

pub trait SwitchingPolicy {
    type UpdateContext;
    type SafetyContext = ();

    fn want_on(rc: &Self::UpdateContext) -> bool;
    fn want_off(rc: &Self::UpdateContext) -> bool;
    fn force_off(rc: &Self::UpdateContext, ctx: Self::SafetyContext) -> bool;

    const ON_TICKS: u64 = 10;
    const OFF_TICKS: u64 = 10;

    const NAME: &'static str;

    const STATE: &'static SwitchWatch;

    #[cfg(feature = "telemetry")]
    fn subscriber() -> Subscriber
    where
        Self: Sized,
    {
        Subscriber::new(Self::STATE)
    }
}

use core::marker::PhantomData;

#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum SwitchState {
    Inactive,
    Active,
}

pub type SwitchWatch = Watch<CriticalSectionRawMutex, SwitchState, SWITCH_FOLLOWERS>;

pub struct Switch<P: SwitchingPolicy> {
    state: SwitchState,
    prev_state: SwitchState,
    ticks: u64,
    _policy: PhantomData<P>,
}

impl<P: SwitchingPolicy> Switch<P> {
    pub const fn new() -> Self {
        Self {
            state: SwitchState::Inactive,
            prev_state: SwitchState::Inactive,
            ticks: 0,
            _policy: PhantomData,
        }
    }

    pub fn update(&mut self, rc: &P::UpdateContext, ctx: P::SafetyContext) -> SwitchState {
        self.prev_state = self.state;
        if P::force_off(rc, ctx) {
            self.ticks = 0;
            if self.state == SwitchState::Active {
                self.transition_to(SwitchState::Inactive, true);
            }
            return self.state;
        }

        let target_condition = match self.state {
            SwitchState::Inactive => P::want_on(rc),
            SwitchState::Active => P::want_off(rc),
        };

        if target_condition {
            self.ticks += 1;
            let threshold = match self.state {
                SwitchState::Inactive => P::ON_TICKS,
                SwitchState::Active => P::OFF_TICKS,
            };

            if self.ticks >= threshold {
                let next_state = match self.state {
                    SwitchState::Inactive => SwitchState::Active,
                    SwitchState::Active => SwitchState::Inactive,
                };
                self.transition_to(next_state, false);
            }
        } else {
            self.ticks = 0;
        }

        self.state
    }

    fn transition_to(&mut self, next_state: SwitchState, forced: bool) {
        self.state = next_state;
        self.ticks = 0;
        P::STATE.sender().send(next_state);

        match next_state {
            SwitchState::Active => {
                log::info!("[MODE] {} ENABLED", P::NAME);
            }
            SwitchState::Inactive => {
                if forced {
                    log::warn!("[MODE] {} FORCE DISENGAGED", P::NAME);
                } else {
                    log::info!("[MODE] {} DISABLED", P::NAME);
                }
            }
        }
    }

    #[inline(always)]
    pub fn state(&self) -> SwitchState {
        self.state
    }

    #[inline(always)]
    pub fn went_on(&self) -> bool {
        self.state == SwitchState::Active && self.prev_state == SwitchState::Inactive
    }
}

#[cfg(feature = "telemetry")]
pub struct Subscriber {
    rx: Receiver<'static, CriticalSectionRawMutex, SwitchState, SWITCH_FOLLOWERS>,
    last: SwitchState,
}

#[cfg(feature = "telemetry")]
impl Subscriber {
    pub fn new(watch: &'static SwitchWatch) -> Self {
        let current = watch.try_get().unwrap_or(SwitchState::Inactive);
        watch
            .receiver()
            .map(|rx| Self { rx, last: current })
            .expect("switch subscriber slots exhausted")
    }

    fn drain(&mut self) {
        if let Some(state) = self.rx.try_changed() {
            self.last = state;
        }
    }

    pub fn is_on(&mut self) -> bool {
        self.drain();
        self.last == SwitchState::Active
    }

    #[cfg(feature = "telemetry")]
    pub async fn wait_on(&mut self) {
        loop {
            let state = self.rx.changed().await;
            self.last = state;
            if state == SwitchState::Active {
                return;
            }
        }
    }
}
