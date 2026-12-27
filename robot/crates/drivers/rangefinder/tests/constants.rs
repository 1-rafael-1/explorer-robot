//! Host-side tests that pin the documented constants.

use rangefinder::{
    CLEAR_SAMPLES, FRONT_DROP_THRESHOLD_MM, FloorDropThresholds, GATE_TIMEOUT_MS, INVALID_HOLD_MS, RANGING_PERIOD_MS,
    REAR_DROP_THRESHOLD_MM, RESET_ATTEMPTS, STALE_TIMEOUT_MS, TEST_PUBLISH_HZ, TIMING_BUDGET_US,
};

#[test]
fn constants_match_the_adr() {
    assert_eq!(FRONT_DROP_THRESHOLD_MM, 70);
    assert_eq!(REAR_DROP_THRESHOLD_MM, 45);
    assert_eq!(RANGING_PERIOD_MS, 50);
    assert_eq!(TIMING_BUDGET_US, 33_000);
    assert_eq!(INVALID_HOLD_MS, 200);
    assert_eq!(STALE_TIMEOUT_MS, 150);
    assert_eq!(CLEAR_SAMPLES, 2);
    assert_eq!(RESET_ATTEMPTS, 3);
    assert_eq!(GATE_TIMEOUT_MS, 1_000);
    assert_eq!(TEST_PUBLISH_HZ, 10);
}

#[test]
fn floor_drop_thresholds_policy_matches_the_adr() {
    assert_eq!(FloorDropThresholds::POLICY, FloorDropThresholds::new(70, 45));
    assert_eq!(FloorDropThresholds::POLICY.front_mm, FRONT_DROP_THRESHOLD_MM);
    assert_eq!(FloorDropThresholds::POLICY.rear_mm, REAR_DROP_THRESHOLD_MM);
}
