//! Shared lifecycle helpers for the drive-test Procedure family.
//!
//! Straight Drive, Turns Test and Arc Drive share one panel readout leaf, one
//! outcome vocabulary and one finish sequence: publish the held Result Report
//! and complete on success, clear the readout and finish on Stop, clear and fail
//! with the reason on failure. Each task keeps its own body, phase vocabulary and
//! logs; these helpers own only the common finish/outcome and phase-publish
//! skeleton (ADR-0014).

use defmt::info;
use touch_ui::Readout;

use crate::{system::state::drive_test_readout, task::procedure::Claim};

/// How one drive-test run ended.
pub(super) enum DriveTestOutcome<S> {
    /// All actions ran and the run completed with its Result Report summary.
    Complete(S),
    /// The operator stopped the run; no Result Report is held.
    Stopped,
    /// An action failed with the reason to show the operator.
    Failed(&'static str),
}

/// Which drive test owns the always-on outcome log line.
#[derive(Clone, Copy)]
pub(super) enum DriveTestLog {
    /// Straight Drive.
    Straight,
    /// Turns Test.
    Turns,
    /// Arc Drive.
    Arc,
}

impl DriveTestLog {
    /// Log an operator Stop with the task's own always-on line.
    fn stopped(self) {
        match self {
            Self::Straight => info!("straight: outcome=stopped"),
            Self::Turns => info!("turns: outcome=stopped"),
            Self::Arc => info!("arc: outcome=stopped"),
        }
    }

    /// Log a failure reason with the task's own always-on line.
    fn failed(self, reason: &'static str) {
        match self {
            Self::Straight => info!("straight: outcome=failed reason={=str}", reason),
            Self::Turns => info!("turns: outcome=failed reason={=str}", reason),
            Self::Arc => info!("arc: outcome=failed reason={=str}", reason),
        }
    }
}

/// Publish a drive test's current phase to Activity and the live readout leaf.
pub(super) async fn publish_phase(claim: &Claim, label: &'static str, percent: u8, readout: Readout) {
    claim.phase(label, Some(percent)).await;
    drive_test_readout::publish_live(readout).await;
}

/// Finish a drive-test run: publish the Result Report or clear the leaf, log the
/// outcome and make the claim's terminal call.
pub(super) async fn finish<S: Copy>(
    claim: &Claim,
    outcome: DriveTestOutcome<S>,
    log: DriveTestLog,
    summary: impl FnOnce(S) -> Readout,
    log_outcome: impl FnOnce(&S),
    complete_detail: &'static str,
) {
    match outcome {
        DriveTestOutcome::Complete(summary_value) => {
            // Publish the summary before completing so the finished view has its
            // report on the very first draw. The readout leaf survives for the
            // held Result Report and is cleared when the next run starts.
            drive_test_readout::publish_summary(summary(summary_value)).await;
            log_outcome(&summary_value);
            claim.complete(complete_detail).await;
        }
        DriveTestOutcome::Stopped => {
            // An operator Stop ends the run with no Result Report, so nothing of
            // this run may linger on the panel.
            drive_test_readout::clear().await;
            log.stopped();
            claim.finish().await;
        }
        DriveTestOutcome::Failed(reason) => {
            drive_test_readout::clear().await;
            log.failed(reason);
            claim.fail(reason).await;
        }
    }
}
