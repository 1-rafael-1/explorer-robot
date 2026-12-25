//! The corrected-verification aggregation behind the Basic Motor Test's
//! `Corr max` and `All-leg max` lines.
//!
//! The test drives two curve-applied repeats and asks two questions: once the
//! curve has corrected the tracks, how far apart are the two tracks in each
//! direction, and how far apart are all four Test Legs? Each measured pair
//! contributes a **Track Divergence** and each complete four-leg repeat a
//! **All-Leg Divergence**; this module averages the repeats per point and picks
//! the worst gated mean as each headline.
//!
//! It is pure and `no_std`, so the rules that decide the headlines live here and
//! are host-tested instead of inside the firmware task. The 20 % point is the
//! stiction band: it is recorded for information only and never gates the run or
//! becomes a headline.

use crate::curve_maths::{Direction, LEG_ORDER, POWER_STEP_PERCENTS, POWER_STEPS, TEST_LEGS, TestLeg, Track};

/// The lowest power, in whole percent, that gates the verification. Points
/// below it cannot make the report complete or set [`VerificationMax`].
pub const VERIFICATION_MIN_POWER: u8 = 30;

/// The informational-only power, in whole percent, below the gate.
pub const VERIFICATION_INFO_POWER: u8 = 20;

/// How many repeats every gated Power Step needs for a complete report.
pub const VERIFICATION_REPEATS: u8 = 2;

/// `|left - right| / min(left, right)` in percent, or `None` when either count
/// is zero and the ratio is undefined.
#[must_use]
pub fn divergence_percent(left: u16, right: u16) -> Option<f32> {
    let min = left.min(right);
    if min == 0 {
        return None;
    }
    Some((f32::from(left.abs_diff(right)) / f32::from(min)) * 100.0)
}

/// `(max - min) / min` over the four Test Leg counts, in percent, or `None` when
/// the slowest leg measured zero and the ratio is undefined.
///
/// The counts are the corrected Measurement Window counts in [`crate::LEG_ORDER`]
/// order: left forward, left reverse, right forward, right reverse.
#[must_use]
pub fn all_leg_divergence_percent(counts: [u16; TEST_LEGS]) -> Option<f32> {
    let mut min = u16::MAX;
    let mut max = 0_u16;
    for count in counts {
        min = min.min(count);
        max = max.max(count);
    }
    if min == 0 {
        return None;
    }
    Some((f32::from(max - min) / f32::from(min)) * 100.0)
}

/// Round a divergence in percent to tenths of a percent, saturating.
#[must_use]
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
pub fn divergence_tenths(divergence: f32) -> u16 {
    let rounded = divergence * 10.0 + 0.5;
    if rounded >= f32::from(u16::MAX) {
        u16::MAX
    } else {
        rounded as u16
    }
}

/// The worst gated mean, in tenths of a percent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VerificationMax {
    /// The worst gated mean, rounded to tenths of a percent.
    pub tenths: u16,
    /// The direction of the worst point.
    pub direction: Direction,
    /// The Power Step of the worst point, in whole percent.
    pub power: u8,
}

/// The worst gated All-Leg Divergence, in tenths of a percent.
///
/// The direction is the direction of the slowest Test Leg at the worst gated
/// Power Step, using each Test Leg's mean count across the repeats at that step;
/// ties resolve in [`LEG_ORDER`] order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AllLegMax {
    /// The worst gated mean, rounded to tenths of a percent.
    pub tenths: u16,
    /// The direction of the slowest Test Leg at the worst gated Power Step.
    pub direction: Direction,
    /// The Power Step of the worst point, in whole percent.
    pub power: u8,
}

/// The result of the verification repeats.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VerificationReport {
    /// The worst gated Track Divergence mean, only when `complete` is true.
    pub max: Option<VerificationMax>,
    /// Per-direction, per-Power-Step Track Divergence mean; `None` when
    /// unmeasured.
    pub means: [[Option<f32>; POWER_STEPS]; 2],
    /// Per-direction 20 % Track Divergence mean, informational only.
    pub low_power_means: [Option<f32>; 2],
    /// True only when every gated Power Step (30..=100) has all
    /// [`VERIFICATION_REPEATS`] Track Divergence samples. A point measured once
    /// can never be the headline.
    pub complete: bool,
    /// The worst gated All-Leg Divergence mean, only when `all_leg_complete` is
    /// true.
    pub all_leg_max: Option<AllLegMax>,
    /// Per-Power-Step All-Leg Divergence mean; `None` when unmeasured.
    pub all_leg_means: [Option<f32>; POWER_STEPS],
    /// 20 % All-Leg Divergence mean, informational only.
    pub all_leg_low_power_mean: Option<f32>,
    /// True only when every gated Power Step (30..=100) has all
    /// [`VERIFICATION_REPEATS`] All-Leg Divergence samples.
    pub all_leg_complete: bool,
}

/// Accumulates measured divergences across the verification repeats.
#[derive(Clone, Copy, Debug)]
pub struct Verification {
    /// Summed gated divergence in percent, indexed by direction and Power Step.
    sums: [[f32; POWER_STEPS]; 2],
    /// Number of measured gated repeats, indexed by direction and Power Step.
    samples: [[u8; POWER_STEPS]; 2],
    /// Summed 20 % divergence, indexed by direction.
    low_sums: [f32; 2],
    /// Number of measured 20 % repeats, indexed by direction.
    low_samples: [u8; 2],
    /// Summed gated All-Leg Divergence in percent, indexed by Power Step.
    all_leg_sums: [f32; POWER_STEPS],
    /// Summed corrected Test Leg counts, indexed by Power Step then [`LEG_ORDER`].
    ///
    /// Every complete repeat adds all four legs together, so at a Power Step the
    /// sample count is shared and the sums compare the legs' means directly.
    all_leg_leg_sums: [[u32; TEST_LEGS]; POWER_STEPS],
    /// Number of measured gated All-Leg repeats, indexed by Power Step.
    all_leg_samples: [u8; POWER_STEPS],
    /// Summed 20 % All-Leg Divergence in percent.
    all_leg_low_sum: f32,
    /// Number of measured 20 % All-Leg repeats.
    all_leg_low_samples: u8,
}

impl Verification {
    /// No points recorded yet.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            sums: [[0.0; POWER_STEPS]; 2],
            samples: [[0; POWER_STEPS]; 2],
            low_sums: [0.0; 2],
            low_samples: [0; 2],
            all_leg_sums: [0.0; POWER_STEPS],
            all_leg_leg_sums: [[0; TEST_LEGS]; POWER_STEPS],
            all_leg_samples: [0; POWER_STEPS],
            all_leg_low_sum: 0.0,
            all_leg_low_samples: 0,
        }
    }

    /// Record one measured pair's **Track Divergence**. Callers pass counts only
    /// for a pair whose both sides showed sustained motion. A power outside
    /// [`POWER_STEP_PERCENTS`] is ignored; zero counts are ignored.
    pub fn record(&mut self, direction: Direction, power: u8, left_count: u16, right_count: u16) {
        let Some(step_index) = power_step_index(power) else {
            return;
        };
        let Some(divergence) = divergence_percent(left_count, right_count) else {
            return;
        };
        let direction_index = direction.index();
        if power >= VERIFICATION_MIN_POWER {
            self.sums[direction_index][step_index] += divergence;
            self.samples[direction_index][step_index] = self.samples[direction_index][step_index].saturating_add(1);
        } else if power == VERIFICATION_INFO_POWER {
            self.low_sums[direction_index] += divergence;
            self.low_samples[direction_index] = self.low_samples[direction_index].saturating_add(1);
        }
    }

    /// Record one repeat's **All-Leg Divergence** from its four corrected Test
    /// Leg counts, in [`crate::LEG_ORDER`] order. A power outside
    /// [`POWER_STEP_PERCENTS`] is ignored; a zero count leaves the ratio
    /// undefined and records no sample.
    pub fn record_all_legs(&mut self, power: u8, counts: [u16; TEST_LEGS]) {
        let Some(step_index) = power_step_index(power) else {
            return;
        };
        let Some(divergence) = all_leg_divergence_percent(counts) else {
            return;
        };
        if power >= VERIFICATION_MIN_POWER {
            self.all_leg_sums[step_index] += divergence;
            for (leg_index, count) in counts.iter().enumerate() {
                self.all_leg_leg_sums[step_index][leg_index] =
                    self.all_leg_leg_sums[step_index][leg_index].saturating_add(u32::from(*count));
            }
            self.all_leg_samples[step_index] = self.all_leg_samples[step_index].saturating_add(1);
        } else if power == VERIFICATION_INFO_POWER {
            self.all_leg_low_sum += divergence;
            self.all_leg_low_samples = self.all_leg_low_samples.saturating_add(1);
        }
    }

    /// Record one corrected repeat at `power` from its four Test Leg counts, in
    /// [`crate::LEG_ORDER`] order, with `None` for a leg whose window was invalid
    /// or did not show sustained motion.
    ///
    /// Each direction whose two tracks are both present records a Track
    /// Divergence; when all four legs are present it also records an All-Leg
    /// Divergence.
    pub fn record_repeat(&mut self, power: u8, counts: [Option<u16>; TEST_LEGS]) {
        for direction in [Direction::Forward, Direction::Reverse] {
            let left = counts[TestLeg::new(Track::Left, direction).index()];
            let right = counts[TestLeg::new(Track::Right, direction).index()];
            if let (Some(left), Some(right)) = (left, right) {
                self.record(direction, power, left, right);
            }
        }
        if let Some(counts) = complete_leg_counts(counts) {
            self.record_all_legs(power, counts);
        }
    }

    /// Average the repeats, mark whether each report is complete, and pick the
    /// worst gated means.
    #[must_use]
    pub fn finish(&self) -> VerificationReport {
        let mut means: [[Option<f32>; POWER_STEPS]; 2] = [[None; POWER_STEPS]; 2];
        let mut low_power_means: [Option<f32>; 2] = [None; 2];
        let mut complete = true;

        for direction in [Direction::Forward, Direction::Reverse] {
            let direction_index = direction.index();
            for (step_index, &power) in POWER_STEP_PERCENTS.iter().enumerate() {
                if power < VERIFICATION_MIN_POWER {
                    continue;
                }
                let samples = self.samples[direction_index][step_index];
                if samples == 0 {
                    complete = false;
                    continue;
                }
                means[direction_index][step_index] = Some(self.sums[direction_index][step_index] / f32::from(samples));
                if samples != VERIFICATION_REPEATS {
                    complete = false;
                }
            }

            let low_samples = self.low_samples[direction_index];
            if low_samples > 0 {
                low_power_means[direction_index] = Some(self.low_sums[direction_index] / f32::from(low_samples));
            }
        }

        let mut all_leg_means: [Option<f32>; POWER_STEPS] = [None; POWER_STEPS];
        let mut all_leg_complete = true;
        for (step_index, &power) in POWER_STEP_PERCENTS.iter().enumerate() {
            if power < VERIFICATION_MIN_POWER {
                continue;
            }
            let samples = self.all_leg_samples[step_index];
            if samples == 0 {
                all_leg_complete = false;
                continue;
            }
            all_leg_means[step_index] = Some(self.all_leg_sums[step_index] / f32::from(samples));
            if samples != VERIFICATION_REPEATS {
                all_leg_complete = false;
            }
        }
        let all_leg_low_power_mean =
            (self.all_leg_low_samples > 0).then(|| self.all_leg_low_sum / f32::from(self.all_leg_low_samples));

        let max = if complete { worst_gated(&means) } else { None };
        let all_leg_max = if all_leg_complete {
            worst_gated_all_leg(&all_leg_means, &self.all_leg_leg_sums)
        } else {
            None
        };

        VerificationReport {
            max,
            means,
            low_power_means,
            complete,
            all_leg_max,
            all_leg_means,
            all_leg_low_power_mean,
            all_leg_complete,
        }
    }
}

impl Default for Verification {
    fn default() -> Self {
        Self::new()
    }
}

/// The index of `power` in [`POWER_STEP_PERCENTS`], or `None` when it is not a
/// Power Step.
fn power_step_index(power: u8) -> Option<usize> {
    POWER_STEP_PERCENTS.iter().position(|&percent| percent == power)
}

/// The worst gated mean, chosen before rounding; ties keep the first in
/// direction/step order.
fn worst_gated(means: &[[Option<f32>; POWER_STEPS]; 2]) -> Option<VerificationMax> {
    let mut worst: Option<VerificationMax> = None;
    let mut worst_mean = f32::NEG_INFINITY;
    for direction in [Direction::Forward, Direction::Reverse] {
        let direction_index = direction.index();
        for (step_index, &power) in POWER_STEP_PERCENTS.iter().enumerate() {
            let Some(mean) = means[direction_index][step_index] else {
                continue;
            };
            if mean > worst_mean {
                worst_mean = mean;
                worst = Some(VerificationMax {
                    tenths: divergence_tenths(mean),
                    direction,
                    power,
                });
            }
        }
    }
    worst
}

/// The four Test Leg counts when every leg is present, in [`LEG_ORDER`] order.
///
/// `None` when any leg's window was invalid or did not show sustained motion. The
/// order matches [`Verification::record_repeat`] and
/// [`Verification::record_all_legs`].
#[must_use]
pub const fn complete_leg_counts(counts: [Option<u16>; TEST_LEGS]) -> Option<[u16; TEST_LEGS]> {
    match counts {
        [
            Some(left_forward),
            Some(left_reverse),
            Some(right_forward),
            Some(right_reverse),
        ] => Some([left_forward, left_reverse, right_forward, right_reverse]),
        _ => None,
    }
}

/// The worst gated All-Leg mean, chosen before rounding; ties keep the first in
/// Power Step order. The direction is the slowest Test Leg's direction at that
/// Power Step, from the summed leg counts, with ties keeping the first in
/// [`LEG_ORDER`] order.
fn worst_gated_all_leg(
    means: &[Option<f32>; POWER_STEPS],
    leg_sums: &[[u32; TEST_LEGS]; POWER_STEPS],
) -> Option<AllLegMax> {
    let mut worst_step: Option<usize> = None;
    let mut worst_mean = f32::NEG_INFINITY;
    for (step_index, mean) in means.iter().enumerate() {
        let Some(mean) = mean else {
            continue;
        };
        if *mean > worst_mean {
            worst_mean = *mean;
            worst_step = Some(step_index);
        }
    }
    let step_index = worst_step?;
    let slowest_leg = slowest_leg_index(&leg_sums[step_index]);
    Some(AllLegMax {
        tenths: divergence_tenths(worst_mean),
        direction: LEG_ORDER[slowest_leg].direction,
        power: POWER_STEP_PERCENTS[step_index],
    })
}

/// The index of the slowest Test Leg from its summed counts; ties keep the first
/// in [`LEG_ORDER`] order.
fn slowest_leg_index(leg_sums: &[u32; TEST_LEGS]) -> usize {
    let mut slowest = 0;
    for (leg_index, &sum) in leg_sums.iter().enumerate().skip(1) {
        if sum < leg_sums[slowest] {
            slowest = leg_index;
        }
    }
    slowest
}
