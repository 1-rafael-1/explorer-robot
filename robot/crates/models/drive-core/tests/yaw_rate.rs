//! Host tests for the filtered yaw-rate estimator and the observed stop model.
//!
//! These exercise the public Drive Core estimator/stop-model seam directly:
//! normal and reversing rates, noisy and quantised yaw, stale/duplicate/gap
//! boundaries, the ±180° seam, motion reset, and observed-stop updates to
//! Predicted Rest.

use drive_core::{RotationDirection, StopModel, YawRateEstimator, YawSample, rate_toward_target};

/// A timestamped yaw sample.
const fn yaw(yaw_deg: f32, timestamp_ms: u64) -> YawSample {
    YawSample { yaw_deg, timestamp_ms }
}

/// Assert two floats are the worked-example value.
fn assert_close(actual: f32, expected: f32) {
    assert!((actual - expected).abs() < 1e-4, "expected {expected}, got {actual}");
}

#[test]
fn normal_yaw_sequence_seeds_and_holds_the_rate() {
    let mut estimator = YawRateEstimator::new();
    assert_eq!(estimator.rate_deg_per_ms(), None);
    assert_eq!(estimator.last_yaw(), None);
    assert_eq!(estimator.last_timestamp_ms(), None);

    estimator.update(yaw(0.0, 1_000));
    assert_eq!(estimator.rate_deg_per_ms(), None);
    assert_eq!(estimator.last_yaw(), Some(0.0));
    assert_eq!(estimator.last_timestamp_ms(), Some(1_000));

    // First difference seeds the filter directly: 2° / 20 ms = 0.1°/ms.
    estimator.update(yaw(2.0, 1_020));
    assert_close(estimator.rate_deg_per_ms().expect("a rate after two samples"), 0.1);
    assert_eq!(estimator.last_yaw(), Some(2.0));
    assert_eq!(estimator.last_timestamp_ms(), Some(1_020));

    estimator.update(yaw(4.0, 1_040));
    assert_close(estimator.rate_deg_per_ms().expect("steady rate"), 0.1);
}

#[test]
fn reversing_yaw_crosses_zero_and_flips_sign() {
    let mut estimator = YawRateEstimator::new();
    for (index, yaw_deg) in [0.0, 2.0, 4.0, 4.0, 2.0, 0.0, -2.0].into_iter().enumerate() {
        estimator.update(yaw(yaw_deg, 1_000 + 20 * index as u64));
    }
    let rate = estimator.rate_deg_per_ms().expect("a rate after the reversal");
    assert!(rate < 0.0, "the reversed rate must be negative, got {rate}");
}

#[test]
fn noisy_yaw_sequence_is_smoothed_between_the_raw_extremes() {
    // Raw finite-difference rates are 0.12, 0.06, 0.115 and 0.09°/ms.
    let [(first_yaw, first_ms), rest @ ..] = [(0.0, 1_000), (2.4, 1_020), (3.6, 1_040), (5.9, 1_060), (7.7, 1_080)];
    let mut estimator = YawRateEstimator::new();
    estimator.update(yaw(first_yaw, first_ms));
    assert_eq!(estimator.rate_deg_per_ms(), None);
    for (yaw_deg, timestamp_ms) in rest {
        estimator.update(yaw(yaw_deg, timestamp_ms));
        let rate = estimator.rate_deg_per_ms().expect("a rate after the first difference");
        assert!(
            rate >= 0.06 - 1e-4 && rate <= 0.12 + 1e-4,
            "filtered rate {rate} must stay inside the raw range"
        );
    }
    let rate = estimator.rate_deg_per_ms().expect("final filtered rate");
    assert_close(rate, 0.103_125);
}

#[test]
fn quantised_yaw_sequence_has_no_rate_spikes() {
    // A 0.75°/20 ms motion quantised to 0.5° steps alternates 1.0°, 0.5° moves,
    // so the raw rates alternate 0.05 and 0.025°/ms.
    let [(first_yaw, first_ms), rest @ ..] = [
        (0.0, 1_000),
        (1.0, 1_020),
        (1.5, 1_040),
        (2.5, 1_060),
        (3.0, 1_080),
        (4.0, 1_100),
        (4.5, 1_120),
    ];
    let mut estimator = YawRateEstimator::new();
    estimator.update(yaw(first_yaw, first_ms));
    assert_eq!(estimator.rate_deg_per_ms(), None);
    for (yaw_deg, timestamp_ms) in rest {
        estimator.update(yaw(yaw_deg, timestamp_ms));
        let rate = estimator.rate_deg_per_ms().expect("a rate after the first difference");
        assert!(
            (0.025..=0.05).contains(&rate),
            "quantised filter must stay between the two raw rates, got {rate}"
        );
    }
    let rate = estimator.rate_deg_per_ms().expect("final filtered rate");
    assert_close(rate, 0.038_256_836);
    assert!(
        (rate - 0.0375).abs() < 0.01,
        "the filtered rate must approach the mean 0.0375, got {rate}"
    );
}

#[test]
fn stale_duplicate_gap_wrap_and_non_finite_samples_are_handled() {
    let mut estimator = YawRateEstimator::new();
    estimator.update(yaw(f32::NAN, 1_000));
    assert_eq!(estimator.last_yaw(), None);

    estimator.update(yaw(0.0, 1_000));
    estimator.update(yaw(2.0, 1_020));
    assert_close(estimator.rate_deg_per_ms().expect("seeded rate"), 0.1);

    // Duplicate and older timestamps are ignored, even with a different yaw.
    estimator.update(yaw(40.0, 1_020));
    assert_close(estimator.rate_deg_per_ms().expect("unchanged rate"), 0.1);
    assert_eq!(estimator.last_yaw(), Some(2.0));
    estimator.update(yaw(40.0, 1_010));
    assert_close(estimator.rate_deg_per_ms().expect("unchanged rate"), 0.1);
    assert_eq!(estimator.last_yaw(), Some(2.0));

    // A gap longer than the continuous-motion bound clears the rate and
    // re-anchors the baseline.
    estimator.update(yaw(10.0, 1_500));
    assert_eq!(estimator.rate_deg_per_ms(), None);
    assert_eq!(estimator.last_yaw(), Some(10.0));
    estimator.update(yaw(11.0, 1_520));
    assert_close(estimator.rate_deg_per_ms().expect("fresh rate after the gap"), 0.05);

    // Across the ±180° seam the delta normalises to +2°, not −358°.
    let mut wrap = YawRateEstimator::new();
    wrap.update(yaw(179.0, 2_000));
    wrap.update(yaw(-179.0, 2_020));
    assert_close(wrap.rate_deg_per_ms().expect("wrapped rate"), 0.1);
}

#[test]
fn motion_reset_zeroes_the_rate_and_seeds_the_next_difference_directly() {
    let mut estimator = YawRateEstimator::new();
    estimator.update(yaw(0.0, 1_000));
    estimator.update(yaw(2.0, 1_020));
    assert_close(estimator.rate_deg_per_ms().expect("moving rate"), 0.1);

    estimator.reset_motion();
    assert_close(estimator.rate_deg_per_ms().expect("resting rate"), 0.0);

    // -0.5° over 20 ms is -0.025°/ms; the reset seeds it directly instead of
    // attenuating it by the filter weight.
    estimator.update(yaw(1.5, 1_040));
    assert_close(estimator.rate_deg_per_ms().expect("post-rest rate"), -0.025);
}

#[test]
fn rate_toward_target_projects_the_turn_direction() {
    assert_close(rate_toward_target(0.1, RotationDirection::Clockwise), -0.1);
    assert_close(rate_toward_target(0.1, RotationDirection::CounterClockwise), 0.1);
    assert_close(rate_toward_target(-0.2, RotationDirection::Clockwise), 0.2);
    assert_close(rate_toward_target(-0.2, RotationDirection::CounterClockwise), -0.2);
}

#[test]
fn stop_model_predicts_rest_and_blends_observed_stops() {
    let mut model = StopModel::new();
    assert_close(model.stop_time_ms(), 80.0);
    assert_close(model.predicted_rest_position(0.0, Some(0.1)), 8.0);
    assert_close(model.predicted_rest_position(5.0, None), 5.0);

    // A stop from yaw 0 at 0.1°/ms resting at 9° observed 90 ms; blended with
    // the 80 ms default that is 85 ms.
    model.observe_stop(0.0, Some(0.1), 9.0);
    assert_close(model.stop_time_ms(), 85.0);
    assert_close(model.predicted_rest_position(0.0, Some(0.1)), 8.5);

    // A reverse stop is the same positive effective stopping time.
    model.observe_stop(0.0, Some(-0.1), -9.0);
    assert_close(model.stop_time_ms(), 87.5);

    // An implausibly long measured stop clamps to 250 ms: (87.5 + 250) / 2.
    model.observe_stop(0.0, Some(0.01), 10.0);
    assert_close(model.stop_time_ms(), 168.75);

    // An implausibly short measured stop clamps to 20 ms: (168.75 + 20) / 2.
    model.observe_stop(0.0, Some(0.1), 0.1);
    assert_close(model.stop_time_ms(), 94.375);

    // Missing, tiny-rate, moving-away and non-finite observations are ignored.
    let unchanged = model.stop_time_ms();
    model.observe_stop(0.0, None, 5.0);
    model.observe_stop(0.0, Some(0.005), 5.0);
    model.observe_stop(0.0, Some(0.1), -5.0);
    model.observe_stop(0.0, Some(0.1), f32::NAN);
    model.observe_stop(0.0, Some(f32::NAN), 5.0);
    assert_close(model.stop_time_ms(), unchanged);
}
