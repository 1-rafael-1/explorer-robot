//! Host-side integration tests for the `motor-cal` corrected verification.
//!
//! Every assertion is made through the crate's public API. The expected values
//! are the divergent count pairs and report shapes the Basic Motor Test produces,
//! never a re-run of the aggregation the module does.

use motor_cal::{
    AllLegMax, Direction, POWER_STEP_PERCENTS, VERIFICATION_MIN_POWER, VERIFICATION_REPEATS, Verification,
    VerificationMax, all_leg_divergence_percent, complete_leg_counts, divergence_percent, divergence_tenths,
};

/// The index of a Power Step in [`POWER_STEP_PERCENTS`], for readable assertions.
fn step(power: u8) -> usize {
    POWER_STEP_PERCENTS
        .iter()
        .position(|&percent| percent == power)
        .unwrap_or(POWER_STEP_PERCENTS.len())
}

/// Record `VERIFICATION_REPEATS` identical pairs at one point.
fn full_repeats(verification: &mut Verification, direction: Direction, power: u8, left: u16, right: u16) {
    for _ in 0..VERIFICATION_REPEATS {
        verification.record(direction, power, left, right);
    }
}

/// Fill every gated point with an identical pair, skipping the listed points so
/// the caller can record them differently.
fn fill_gated_zero(verification: &mut Verification, skip: &[(Direction, u8)]) {
    for direction in [Direction::Forward, Direction::Reverse] {
        for &power in &POWER_STEP_PERCENTS {
            if power < VERIFICATION_MIN_POWER || skip.contains(&(direction, power)) {
                continue;
            }
            full_repeats(verification, direction, power, 100, 100);
        }
    }
}

/// Fill every gated point's All-Leg Divergence with equal four-leg counts,
/// skipping the listed powers so the caller can record them differently.
fn fill_all_leg_zero(verification: &mut Verification, skip: &[u8]) {
    for &power in &POWER_STEP_PERCENTS {
        if power < VERIFICATION_MIN_POWER || skip.contains(&power) {
            continue;
        }
        for _ in 0..VERIFICATION_REPEATS {
            verification.record_all_legs(power, [100, 100, 100, 100]);
        }
    }
}

#[test]
fn two_repeats_average_and_the_worst_point_is_the_headline() {
    let mut verification = Verification::new();
    fill_gated_zero(&mut verification, &[(Direction::Forward, 50)]);

    // 10 % and 20 % at the same point average to 15 %.
    verification.record(Direction::Forward, 50, 100, 110);
    verification.record(Direction::Forward, 50, 100, 120);

    let report = verification.finish();
    assert!(report.complete);
    assert_eq!(
        report.max,
        Some(VerificationMax {
            tenths: 150,
            direction: Direction::Forward,
            power: 50,
        })
    );
    assert!(report.means[Direction::Forward.index()][step(50)].is_some_and(|mean| (mean - 15.0).abs() < 1e-3));
}

#[test]
fn a_gated_point_measured_once_makes_the_report_incomplete() {
    let mut verification = Verification::new();
    fill_gated_zero(&mut verification, &[(Direction::Reverse, 70)]);

    verification.record(Direction::Reverse, 70, 100, 150);

    let report = verification.finish();
    assert!(!report.complete);
    assert_eq!(report.max, None);
    // The single sample is still averaged and reported, but cannot headline.
    assert!(report.means[Direction::Reverse.index()][step(70)].is_some());
}

#[test]
fn invalid_and_zero_count_points_are_not_samples() {
    let mut verification = Verification::new();
    fill_gated_zero(&mut verification, &[(Direction::Forward, 40)]);

    // Zero counts on both sides: no ratio, so no sample.
    verification.record(Direction::Forward, 40, 0, 0);
    // One side zero: no ratio, so no sample.
    verification.record(Direction::Forward, 40, 100, 0);
    // Not a Power Step: ignored outright.
    verification.record(Direction::Forward, 45, 100, 120);

    let report = verification.finish();
    assert!(!report.complete);
    assert_eq!(report.max, None);
    assert_eq!(report.means[Direction::Forward.index()][step(40)], None);
}

#[test]
fn twenty_percent_is_informational_only() {
    let mut verification = Verification::new();
    fill_gated_zero(&mut verification, &[]);
    full_repeats(&mut verification, Direction::Forward, 20, 100, 300);

    let report = verification.finish();
    assert!(report.complete);
    assert!(report.low_power_means[Direction::Forward.index()].is_some_and(|mean| (mean - 200.0).abs() < 1e-3));
    assert_eq!(report.low_power_means[Direction::Reverse.index()], None);
    // Every gated mean is zero, so 20 % never becomes the headline.
    assert_eq!(
        report.max,
        Some(VerificationMax {
            tenths: 0,
            direction: Direction::Forward,
            power: 30,
        })
    );
    assert_eq!(report.means[Direction::Forward.index()][step(20)], None);
}

#[test]
fn the_max_is_chosen_before_rounding() {
    let mut verification = Verification::new();
    fill_gated_zero(&mut verification, &[(Direction::Forward, 40), (Direction::Reverse, 60)]);

    // 161 / 10 000 is 1.61 % and 164 / 10 000 is 1.64 %: both round to 16
    // tenths, but the raw means differ, and 1.64 % is the worse point.
    full_repeats(&mut verification, Direction::Forward, 40, 10_000, 10_161);
    full_repeats(&mut verification, Direction::Reverse, 60, 10_000, 10_164);

    let report = verification.finish();
    assert!(report.complete);
    assert_eq!(
        report.max,
        Some(VerificationMax {
            tenths: 16,
            direction: Direction::Reverse,
            power: 60,
        })
    );
}

#[test]
fn divergence_is_symmetric_because_the_slower_track_is_the_denominator() {
    // The denominator is `min(left, right)`, so a 100/150 pair must read 50 %
    // whichever track it is recorded on. Dividing by `left` would break one
    // order.
    assert_eq!(divergence_percent(150, 100), Some(50.0));
    assert_eq!(divergence_percent(100, 150), Some(50.0));
}

#[test]
fn the_worst_point_is_a_slower_right_track() {
    let mut verification = Verification::new();
    fill_gated_zero(&mut verification, &[(Direction::Forward, 50)]);

    // The right track is slower. The denominator must be the slower track, not
    // the left one: 50 / 100 is 50 %, whereas 50 / 150 would be 33 %.
    full_repeats(&mut verification, Direction::Forward, 50, 150, 100);

    let report = verification.finish();
    assert!(report.complete);
    assert_eq!(
        report.max,
        Some(VerificationMax {
            tenths: 500,
            direction: Direction::Forward,
            power: 50,
        })
    );
    assert!(report.means[Direction::Forward.index()][step(50)].is_some_and(|mean| (mean - 50.0).abs() < 1e-3));
}

#[test]
fn equal_counts_have_no_divergence() {
    assert!(divergence_percent(123, 123).is_some_and(|divergence| divergence.abs() < 1e-6));
}

#[test]
fn a_zero_count_has_no_divergence() {
    assert!(divergence_percent(0, 0).is_none());
    assert!(divergence_percent(0, 5).is_none());
    assert!(divergence_percent(5, 0).is_none());
}

#[test]
fn tenths_round_and_saturate() {
    assert_eq!(divergence_tenths(0.0), 0);
    assert_eq!(divergence_tenths(1.61), 16);
    assert_eq!(divergence_tenths(1.66), 17);
    assert_eq!(divergence_tenths(100.0), 1_000);
    assert_eq!(divergence_tenths(7_000.0), u16::MAX);
    assert_eq!(divergence_tenths(f32::MAX), u16::MAX);
}

#[test]
fn no_records_is_incomplete_and_has_no_max() {
    let report = Verification::new().finish();

    assert!(!report.complete);
    assert_eq!(report.max, None);
    assert!(report.means.iter().flatten().all(Option::is_none));
    assert_eq!(report.low_power_means, [None, None]);
    assert!(!report.all_leg_complete);
    assert_eq!(report.all_leg_max, None);
    assert!(report.all_leg_means.iter().all(Option::is_none));
    assert_eq!(report.all_leg_low_power_mean, None);
}

#[test]
fn all_leg_divergence_is_the_range_over_the_four_counts() {
    assert_eq!(all_leg_divergence_percent([100, 120, 110, 150]), Some(50.0));
    assert_eq!(all_leg_divergence_percent([150, 100, 120, 110]), Some(50.0));
    assert!(all_leg_divergence_percent([100, 100, 100, 100]).is_some_and(|divergence| divergence.abs() < 1e-6));
    assert_eq!(all_leg_divergence_percent([0, 100, 100, 100]), None);
    assert_eq!(all_leg_divergence_percent([0, 0, 0, 0]), None);
}

#[test]
fn all_leg_repeats_average_and_the_worst_gated_power_is_the_headline() {
    let mut verification = Verification::new();
    fill_all_leg_zero(&mut verification, &[50]);

    // 30 % and 50 % at 50 % average to 40 %.
    verification.record_all_legs(50, [100, 110, 120, 130]);
    verification.record_all_legs(50, [100, 120, 130, 150]);
    verification.record_all_legs(20, [100, 150, 200, 150]);

    let report = verification.finish();
    assert!(report.all_leg_complete);
    assert_eq!(
        report.all_leg_max,
        Some(AllLegMax {
            tenths: 400,
            direction: Direction::Forward,
            power: 50,
        })
    );
    assert!(
        report.all_leg_means[step(50)].is_some_and(|mean| (mean - 40.0).abs() < 1e-3),
        "the repeats at 50 % average to 40 %"
    );
    assert!(
        report
            .all_leg_low_power_mean
            .is_some_and(|mean| (mean - 100.0).abs() < 1e-3),
        "20 % is informational only"
    );
    assert_eq!(report.all_leg_means[step(20)], None, "20 % never gates the headline");
}

#[test]
fn an_all_leg_gated_point_measured_once_makes_that_report_incomplete() {
    let mut verification = Verification::new();
    fill_all_leg_zero(&mut verification, &[70]);

    verification.record_all_legs(70, [100, 100, 100, 150]);

    let report = verification.finish();
    assert!(!report.all_leg_complete);
    assert_eq!(report.all_leg_max, None);
    // The single sample is still averaged and reported, but cannot headline.
    assert!(report.all_leg_means[step(70)].is_some());
}

#[test]
fn a_zero_count_all_leg_repeat_is_not_a_sample() {
    let mut verification = Verification::new();
    fill_all_leg_zero(&mut verification, &[40]);

    verification.record_all_legs(40, [0, 100, 100, 100]);
    verification.record_all_legs(45, [100, 100, 100, 100]);

    let report = verification.finish();
    assert!(!report.all_leg_complete);
    assert_eq!(report.all_leg_max, None);
    assert_eq!(report.all_leg_means[step(40)], None);
}

#[test]
fn a_four_leg_repeat_records_both_axes() {
    let mut verification = Verification::new();
    for &power in &POWER_STEP_PERCENTS {
        if power < VERIFICATION_MIN_POWER {
            continue;
        }
        for _ in 0..VERIFICATION_REPEATS {
            let counts = if power == 60 {
                // Both reverse legs are 50 % slower than both forward legs: the
                // directions match left to right, so only All-Leg Divergence sees it.
                [Some(100), Some(50), Some(100), Some(50)]
            } else {
                [Some(100), Some(100), Some(100), Some(100)]
            };
            verification.record_repeat(power, counts);
        }
    }

    let report = verification.finish();
    assert!(report.complete);
    assert!(report.all_leg_complete);
    // Every direction matches left to right, so Track Divergence stays zero.
    assert_eq!(
        report.max,
        Some(VerificationMax {
            tenths: 0,
            direction: Direction::Forward,
            power: 30,
        })
    );
    assert_eq!(
        report.all_leg_max,
        Some(AllLegMax {
            tenths: 1000,
            direction: Direction::Reverse,
            power: 60,
        })
    );
}

#[test]
fn all_leg_direction_is_the_slowest_leg_at_the_worst_gated_power() {
    let mut verification = Verification::new();
    fill_all_leg_zero(&mut verification, &[80]);

    // Left reverse is the slowest leg, and 130 against 100 is 30 %.
    for _ in 0..VERIFICATION_REPEATS {
        verification.record_all_legs(80, [110, 100, 130, 120]);
    }

    let report = verification.finish();
    assert!(report.all_leg_complete);
    assert_eq!(
        report.all_leg_max,
        Some(AllLegMax {
            tenths: 300,
            direction: Direction::Reverse,
            power: 80,
        })
    );
}

#[test]
fn all_leg_direction_uses_each_legs_mean_across_repeats() {
    let mut verification = Verification::new();
    fill_all_leg_zero(&mut verification, &[60]);

    // Per-repeat slowest legs differ, but the means are LF 120, LR 110, RF 120,
    // RR 120, so left reverse is the slowest across the repeats.
    verification.record_all_legs(60, [100, 120, 120, 120]);
    verification.record_all_legs(60, [140, 100, 120, 120]);

    let report = verification.finish();
    assert!(report.all_leg_complete);
    assert_eq!(
        report.all_leg_max,
        Some(AllLegMax {
            tenths: 300,
            direction: Direction::Reverse,
            power: 60,
        })
    );
}

#[test]
fn all_leg_direction_ties_resolve_in_leg_order() {
    // Left forward and left reverse tie: LEG_ORDER picks left forward (Forward).
    let mut forward_tie = Verification::new();
    fill_all_leg_zero(&mut forward_tie, &[70]);
    for _ in 0..VERIFICATION_REPEATS {
        forward_tie.record_all_legs(70, [100, 100, 120, 130]);
    }
    assert_eq!(
        forward_tie.finish().all_leg_max,
        Some(AllLegMax {
            tenths: 300,
            direction: Direction::Forward,
            power: 70,
        })
    );

    // Left reverse and right forward tie: LEG_ORDER picks left reverse (Reverse).
    let mut reverse_tie = Verification::new();
    fill_all_leg_zero(&mut reverse_tie, &[70]);
    for _ in 0..VERIFICATION_REPEATS {
        reverse_tie.record_all_legs(70, [120, 100, 100, 130]);
    }
    assert_eq!(
        reverse_tie.finish().all_leg_max,
        Some(AllLegMax {
            tenths: 300,
            direction: Direction::Reverse,
            power: 70,
        })
    );
}

#[test]
fn complete_leg_counts_need_all_four_legs_in_leg_order() {
    assert_eq!(
        complete_leg_counts([Some(11), Some(22), Some(33), Some(44)]),
        Some([11, 22, 33, 44])
    );
    assert_eq!(complete_leg_counts([Some(11), None, Some(33), Some(44)]), None);
    assert_eq!(complete_leg_counts([None, None, None, None]), None);
}

#[test]
fn an_incomplete_four_leg_repeat_still_records_its_present_direction() {
    let mut verification = Verification::new();
    verification.record_repeat(40, [Some(100), Some(150), Some(100), None]);

    let report = verification.finish();
    assert!(
        report.means[Direction::Forward.index()][step(40)].is_some(),
        "the forward pair was complete"
    );
    assert_eq!(
        report.means[Direction::Reverse.index()][step(40)],
        None,
        "the reverse pair was missing a leg"
    );
    assert_eq!(
        report.all_leg_means[step(40)],
        None,
        "all four legs are required for All-Leg Divergence"
    );
}
