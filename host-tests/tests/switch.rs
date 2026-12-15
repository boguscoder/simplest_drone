//! Switch state-machine unit tests.
#![feature(associated_type_defaults)]

#[path = "../../src/switch.rs"]
mod switch;

#[allow(dead_code)]
#[path = "../../src/consts.rs"]
mod consts;

use switch::{Switch, SwitchState, SwitchWatch, SwitchingPolicy};

static TEST_WATCH: SwitchWatch = SwitchWatch::new();
static FORCE_WATCH: SwitchWatch = SwitchWatch::new();

struct TestPolicy;

impl SwitchingPolicy for TestPolicy {
    type UpdateContext = bool;
    const ON_TICKS: u64 = 3;
    const OFF_TICKS: u64 = 2;
    const NAME: &'static str = "test";
    const STATE: &'static SwitchWatch = &TEST_WATCH;

    fn want_on(rc: &bool) -> bool {
        *rc
    }
    fn want_off(rc: &bool) -> bool {
        !*rc
    }
    fn force_off(_rc: &bool, _ctx: ()) -> bool {
        false
    }
}

struct ForcePolicy;

impl SwitchingPolicy for ForcePolicy {
    type UpdateContext = (bool, bool); // (input, safety trip)
    const ON_TICKS: u64 = 1;
    const OFF_TICKS: u64 = 1;
    const NAME: &'static str = "force-test";
    const STATE: &'static SwitchWatch = &FORCE_WATCH;

    fn want_on(rc: &(bool, bool)) -> bool {
        rc.0
    }
    fn want_off(rc: &(bool, bool)) -> bool {
        !rc.0
    }
    fn force_off(rc: &(bool, bool), _ctx: ()) -> bool {
        rc.1
    }
}

#[test]
fn on_debounce_and_release_hysteresis() {
    let mut sw = Switch::<TestPolicy>::new();

    assert_eq!(sw.update(&true, ()), SwitchState::Inactive); // 1/3
    assert_eq!(sw.update(&true, ()), SwitchState::Inactive); // 2/3
    assert_eq!(sw.update(&true, ()), SwitchState::Active); // 3/3
    assert!(sw.went_on());

    // Held on: want_off false -> state stays Active
    assert_eq!(sw.update(&true, ()), SwitchState::Active);
    assert!(!sw.went_on());

    // Release needs OFF_TICKS = 2 consecutive
    assert_eq!(sw.update(&false, ()), SwitchState::Active); // 1/2
    assert_eq!(sw.update(&false, ()), SwitchState::Inactive); // 2/2
    assert!(!sw.went_on());
}

#[test]
fn chatter_never_toggles() {
    let mut sw = Switch::<TestPolicy>::new();
    for i in 0..100 {
        // alternating input resets the tick counter every time
        assert_eq!(sw.update(&(i % 2 == 0), ()), SwitchState::Inactive);
    }
}

#[test]
fn force_off_is_immediate() {
    let mut sw = Switch::<ForcePolicy>::new();
    assert_eq!(sw.update(&(true, false), ()), SwitchState::Active);
    assert_eq!(sw.update(&(true, true), ()), SwitchState::Inactive); // trip wins over held input
}
