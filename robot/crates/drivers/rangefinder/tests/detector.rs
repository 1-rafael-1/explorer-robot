//! Host-side tests for the floor-drop detector transitions.
//!
//! Time is supplied by the test, so each transition is checked at an exact
//! millisecond boundary.

use rangefinder::{
    FRONT_DROP_THRESHOLD_MM, FloorDropDetector, FloorState, REAR_DROP_THRESHOLD_MM, RangeDiagnostics, RangeStatus,
    RangefinderReading, Reading, ReadingHealth,
};

/// Build a reading from its decoded parts.
const fn reading(reading: Reading, status: RangeStatus, raw_status: u8) -> RangefinderReading {
    RangefinderReading {
        reading,
        status,
        raw_status,
        diagnostics: RangeDiagnostics {
            signal_rate: 0,
            ambient_rate: 0,
            effective_spads: 0,
        },
    }
}

/// A valid floor-level reading.
const fn floor(mm: u16) -> RangefinderReading {
    reading(Reading::Valid(mm), RangeStatus::Valid, 9)
}

/// A valid reading below both sensor thresholds.
const fn near_floor() -> RangefinderReading {
    floor(30)
}

/// A valid reading strictly above both sensor thresholds.
const fn past_threshold() -> RangefinderReading {
    floor(100)
}

/// A reading with no target.
const fn no_target() -> RangefinderReading {
    reading(Reading::NoTarget, RangeStatus::OutOfBounds, 5)
}

/// A reading whose status reports a hardware failure.
const fn hardware_fail() -> RangefinderReading {
    reading(
        Reading::Invalid(RangeStatus::HardwareFail),
        RangeStatus::HardwareFail,
        1,
    )
}

#[test]
fn valid_reading_above_threshold_drops_immediately() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);

    let health = detector.update(past_threshold(), 50);

    assert_eq!(detector.state(), FloorState::Drop);
    assert_eq!(health, ReadingHealth::Valid);
    assert!(detector.is_drop());
}

#[test]
fn exact_threshold_is_still_floor() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);

    detector.update(floor(FRONT_DROP_THRESHOLD_MM), 50);

    assert_eq!(detector.state(), FloorState::Floor);
    assert!(!detector.is_drop());
}

#[test]
fn each_sensor_threshold_is_strictly_above_for_drop() {
    for (side, threshold) in [("front", FRONT_DROP_THRESHOLD_MM), ("rear", REAR_DROP_THRESHOLD_MM)] {
        let mut detector = FloorDropDetector::new(threshold);
        detector.arm(0);

        detector.update(floor(threshold), 50);
        assert_eq!(
            detector.state(),
            FloorState::Floor,
            "{side} at its exact threshold stays Floor"
        );
        assert!(!detector.is_drop(), "{side} at its exact threshold stays Floor");

        detector.update(floor(threshold + 1), 100);
        assert_eq!(detector.state(), FloorState::Drop, "{side} above its threshold drops");
        assert!(detector.is_drop(), "{side} above its threshold drops");
    }
}

#[test]
fn first_valid_floor_from_unknown_sets_floor() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);

    let health = detector.update(near_floor(), 50);

    assert_eq!(detector.state(), FloorState::Floor);
    assert_eq!(health, ReadingHealth::Valid);
}

#[test]
fn clearing_a_drop_requires_two_valid_floor_readings() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);
    detector.update(past_threshold(), 50);

    detector.update(near_floor(), 100);
    assert_eq!(detector.state(), FloorState::Drop);
    assert!(detector.is_drop());

    detector.update(near_floor(), 150);
    assert_eq!(detector.state(), FloorState::Floor);
    assert!(!detector.is_drop());
}

#[test]
fn invalid_and_no_target_report_unknown_then_fail_safe() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);
    detector.update(near_floor(), 50);
    assert_eq!(detector.state(), FloorState::Floor);

    let health = detector.update(no_target(), 100);
    assert_eq!(detector.state(), FloorState::Unknown);
    assert_eq!(health, ReadingHealth::NoTarget);
    assert!(!detector.is_drop(), "a floor decision is held, not a drop");

    let health = detector.update(hardware_fail(), 299);
    assert_eq!(detector.state(), FloorState::Unknown);
    assert_eq!(health, ReadingHealth::Invalid);
    assert!(!detector.is_drop(), "the held floor decision survives the hold");

    detector.update(hardware_fail(), 300);
    assert_eq!(detector.state(), FloorState::Drop);
    assert!(detector.is_drop());
}

#[test]
fn unknown_is_held_for_two_hundred_ms_before_failing_safe() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);

    detector.update(no_target(), 50);
    assert_eq!(detector.state(), FloorState::Unknown);
    assert!(!detector.is_drop());

    detector.update(no_target(), 249);
    assert_eq!(detector.state(), FloorState::Unknown);

    detector.update(no_target(), 250);
    assert_eq!(detector.state(), FloorState::Drop);
    assert!(detector.is_drop());
}

#[test]
fn a_single_invalid_reading_does_not_clear_a_drop() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);
    detector.update(past_threshold(), 50);

    detector.update(no_target(), 100);
    assert_eq!(detector.state(), FloorState::Unknown);
    assert!(detector.is_drop(), "the held drop survives the invalid streak");

    detector.update(near_floor(), 150);
    assert_eq!(detector.state(), FloorState::Drop);
    assert!(detector.is_drop());

    detector.update(near_floor(), 200);
    assert_eq!(detector.state(), FloorState::Floor);
    assert!(!detector.is_drop());
}

#[test]
fn invalid_reading_from_unknown_does_not_invent_a_drop() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);

    detector.update(no_target(), 100);

    assert_eq!(detector.state(), FloorState::Unknown);
    assert!(!detector.is_drop());
}

#[test]
fn fail_safe_latches_drop_until_a_fresh_arm() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);
    detector.update(near_floor(), 50);

    detector.fail_safe();
    assert_eq!(detector.state(), FloorState::Drop);
    assert!(detector.is_drop());

    detector.arm(100);
    assert_eq!(detector.state(), FloorState::Unknown);
    assert!(!detector.is_drop());
}

#[test]
fn stale_fires_after_one_hundred_fifty_ms_without_a_reading() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(1_000);

    assert!(!detector.is_stale(1_149));
    assert!(detector.is_stale(1_150));
}

#[test]
fn stale_is_false_before_the_first_reading() {
    let detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);

    assert!(!detector.is_stale(10_000));
}

#[test]
fn update_refreshes_the_stale_watchdog() {
    let mut detector = FloorDropDetector::new(FRONT_DROP_THRESHOLD_MM);
    detector.arm(0);

    detector.update(near_floor(), 100);

    assert!(!detector.is_stale(249));
    assert!(detector.is_stale(250));
}

#[test]
fn floor_state_encodes_and_decodes_every_variant() {
    for state in [FloorState::Unknown, FloorState::Floor, FloorState::Drop] {
        assert_eq!(FloorState::from_u8(state.as_u8()), state);
    }
    assert_eq!(FloorState::Unknown.as_u8(), 0);
    assert_eq!(FloorState::Floor.as_u8(), 1);
    assert_eq!(FloorState::Drop.as_u8(), 2);
    assert_eq!(FloorState::from_u8(3), FloorState::Unknown);
}
