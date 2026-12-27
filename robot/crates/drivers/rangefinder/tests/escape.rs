//! Host-side tests for the pure Floor-Drop Escape decision policy.
//!
//! The policy reads the coherent per-sensor `FloorState` snapshot and the pair
//! state. It never consults a held `is_drop` flag, so an invalid hold that
//! reports `Unknown` cannot be mistaken for a confirmed `Floor`.

use rangefinder::{EscapeDirection, FloorDropStatus, FloorState, PairState, escape_direction, escape_interlock};

/// Every sensor state the detector can report.
const FLOORS: [FloorState; 3] = [FloorState::Unknown, FloorState::Floor, FloorState::Drop];
/// Every pair state the lifecycle can report.
const PAIRS: [PairState; 5] = [
    PairState::Off,
    PairState::Arming,
    PairState::Armed,
    PairState::Degraded,
    PairState::Failed,
];

/// Build a snapshot from its parts.
const fn status(front: FloorState, rear: FloorState, pair: PairState) -> FloorDropStatus {
    FloorDropStatus::new(front, rear, pair)
}

#[test]
fn front_only_drop_chooses_reverse() {
    assert_eq!(
        escape_direction(status(FloorState::Drop, FloorState::Floor, PairState::Armed)),
        Some(EscapeDirection::Reverse)
    );
}

#[test]
fn rear_only_drop_chooses_forward() {
    assert_eq!(
        escape_direction(status(FloorState::Floor, FloorState::Drop, PairState::Armed)),
        Some(EscapeDirection::Forward)
    );
}

#[test]
fn both_dropped_chooses_no_escape() {
    for pair in PAIRS {
        assert_eq!(
            escape_direction(status(FloorState::Drop, FloorState::Drop, pair)),
            None,
            "{pair:?}"
        );
    }
}

#[test]
fn an_opposite_sensor_not_currently_floor_chooses_no_escape() {
    for opposite in [FloorState::Unknown, FloorState::Drop] {
        assert_eq!(
            escape_direction(status(FloorState::Drop, opposite, PairState::Armed)),
            None,
            "front drop with rear {opposite:?}"
        );
        assert_eq!(
            escape_direction(status(opposite, FloorState::Drop, PairState::Armed)),
            None,
            "rear drop with front {opposite:?}"
        );
    }
    // No drop at all is also no escape.
    assert_eq!(
        escape_direction(status(FloorState::Floor, FloorState::Floor, PairState::Armed)),
        None
    );
}

#[test]
fn a_pair_that_is_not_armed_chooses_no_escape() {
    for pair in [
        PairState::Off,
        PairState::Arming,
        PairState::Degraded,
        PairState::Failed,
    ] {
        assert_eq!(
            escape_direction(status(FloorState::Drop, FloorState::Floor, pair)),
            None,
            "front drop / {pair:?}"
        );
        assert_eq!(
            escape_direction(status(FloorState::Floor, FloorState::Drop, pair)),
            None,
            "rear drop / {pair:?}"
        );
    }
}

#[test]
fn the_complete_truth_table_matches_the_policy() {
    for front in FLOORS {
        for rear in FLOORS {
            for pair in PAIRS {
                let expected = if pair != PairState::Armed {
                    None
                } else {
                    match (front, rear) {
                        (FloorState::Drop, FloorState::Floor) => Some(EscapeDirection::Reverse),
                        (FloorState::Floor, FloorState::Drop) => Some(EscapeDirection::Forward),
                        _ => None,
                    }
                };
                let snapshot = status(front, rear, pair);
                assert_eq!(
                    escape_direction(snapshot),
                    expected,
                    "front={front:?} rear={rear:?} pair={pair:?}"
                );
            }
        }
    }
}

#[test]
fn the_ongoing_interlock_requires_the_armed_pair_and_the_opposite_floor() {
    // Forward travels away from the rear drop, so the front is the interlock.
    assert!(escape_interlock(
        status(FloorState::Floor, FloorState::Drop, PairState::Armed),
        EscapeDirection::Forward
    ));
    assert!(escape_interlock(
        status(FloorState::Floor, FloorState::Floor, PairState::Armed),
        EscapeDirection::Forward
    ));
    for front in FLOORS {
        for pair in PAIRS {
            let expected = pair == PairState::Armed && front == FloorState::Floor;
            assert_eq!(
                escape_interlock(status(front, FloorState::Drop, pair), EscapeDirection::Forward),
                expected,
                "front={front:?} pair={pair:?}"
            );
        }
    }

    // Reverse travels away from the front drop, so the rear is the interlock.
    assert!(escape_interlock(
        status(FloorState::Drop, FloorState::Floor, PairState::Armed),
        EscapeDirection::Reverse
    ));
    assert!(escape_interlock(
        status(FloorState::Floor, FloorState::Floor, PairState::Armed),
        EscapeDirection::Reverse
    ));
    for rear in FLOORS {
        for pair in PAIRS {
            let expected = pair == PairState::Armed && rear == FloorState::Floor;
            assert_eq!(
                escape_interlock(status(FloorState::Drop, rear, pair), EscapeDirection::Reverse),
                expected,
                "rear={rear:?} pair={pair:?}"
            );
        }
    }
}
