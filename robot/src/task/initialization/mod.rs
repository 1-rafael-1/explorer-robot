//! System initialization and calibration coordination.
//!
//! Orchestrates boot-time setup, calibration loading, and the UI's handover to
//! the main menu.
//!
//! Progress is reported through [`crate::system::state::activity`] — the boot
//! flow takes the one Active Claim while it loads and records what it found — and
//! this module formats no display text. The claim is held in [`BOOT_CLAIM`] and
//! abandoned when the main menu is ready, because boot is not a Procedure and has
//! no Result Report. When another claim already holds the slot, boot loads
//! silently: it never writes over, or clears, a Procedure's Activity.

use defmt::{info, warn};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};

use crate::{
    system::state::{CalibrationStatus, calibration},
    task::{
        io::flash_storage::{self, CalibrationDataKind, CalibrationKind},
        procedure::{self, Claim, ClaimKind, ClaimOrigin},
        sensors::imu,
        ui,
    },
};

/// The boot flow's Active Claim, held for the duration of the calibration load.
///
/// `None` when another claim already held the slot, and again once boot has
/// abandoned its own; both mean boot writes no Activity.
static BOOT_CLAIM: Mutex<CriticalSectionRawMutex, Option<Claim>> = Mutex::new(None);

/// Handle system initialization.
pub async fn handle_initialize() {
    info!("System initializing");

    // Take the claim if it is free. A Procedure that already owns the slot keeps
    // it: the boot flow then reports progress only to the log.
    let claim = procedure::claim(ClaimKind::Boot, ClaimOrigin::Panel).await;
    if claim.is_none() {
        info!("Boot flow: another claim is held, reporting progress only to the log");
    }
    *BOOT_CLAIM.lock().await = claim;

    // Request motor calibration from flash.
    info!("Requesting motor calibration from flash");
    flash_storage::send_flash_command(flash_storage::FlashCommand::GetData(
        flash_storage::CalibrationKind::Motor,
    ))
    .await;

    // Request distance calibration from flash.
    info!("Requesting distance calibration from flash");
    flash_storage::send_flash_command(flash_storage::FlashCommand::GetData(
        flash_storage::CalibrationKind::Distance,
    ))
    .await;

    // Request the DMP Bias Snapshot from flash. Its response applies the snapshot
    // to the DMP and settles `dmp_cal_status`, which the boot gate waits for.
    info!("Requesting DMP bias snapshot from flash");
    flash_storage::send_flash_command(flash_storage::FlashCommand::GetData(
        flash_storage::CalibrationKind::DmpBias,
    ))
    .await;

    // Request the Attitude Zero record from flash. Its response publishes the
    // applied rotation and settles `attitude_cal_status`: Loaded, or NotAvailable
    // for a missing/corrupt record (the identity correction). Missing Attitude
    // Zero counts as a settled query and never blocks boot or any operation.
    info!("Requesting attitude zero from flash");
    flash_storage::send_flash_command(flash_storage::FlashCommand::GetData(
        flash_storage::CalibrationKind::AttitudeZero,
    ))
    .await;

    // Request the Drive Tuning record from flash last, after the Motor
    // Calibration query it resolves against. Its response resolves the record
    // against the loaded motor run id and floor and resolves
    // `drive_tuning_cal_status`; a missing, corrupt or stale record leaves the
    // compiled defaults applied and never blocks boot or any operation.
    info!("Requesting drive tuning from flash");
    flash_storage::send_flash_command(flash_storage::FlashCommand::GetData(
        flash_storage::CalibrationKind::DriveTuning,
    ))
    .await;

    // Note: initialization completes when calibration data arrives via events.
}

/// Publish a boot phase through the held claim, if there is one.
///
/// A late event from an older boot is inert: [`Claim::phase`] is a no-op once the
/// claim's generation no longer holds the slot.
async fn publish_phase(detail: &'static str, percent: Option<u8>) {
    let claim = *BOOT_CLAIM.lock().await;
    if let Some(claim) = claim {
        claim.phase(detail, percent).await;
    }
}

/// Handle calibration data loaded from flash storage.
pub async fn handle_calibration_data_loaded(kind: CalibrationKind, data: Option<CalibrationDataKind>) {
    match kind {
        CalibrationKind::Motor => report_motor_calibration(data).await,
        CalibrationKind::Distance => load_distance_calibration(data).await,
        CalibrationKind::DmpBias => {
            let words = data.and_then(|data| match data {
                CalibrationDataKind::DmpBias(words) => Some(words),
                _ => None,
            });
            load_dmp_calibration(words).await;
        }
        CalibrationKind::AttitudeZero => load_attitude_zero_calibration(data),
        CalibrationKind::DriveTuning => load_drive_tuning_calibration(data).await,
    }

    check_initialization_complete().await;
}

/// Apply the DMP Bias Snapshot to the DMP, or record that none is available.
///
/// `Loaded` is published only when the nine words were actually written to the
/// DMP. An absent, corrupt or wrong-version snapshot arrives as `None` (flash
/// validation rejects it), and a failed DMP write leaves the robot uncalibrated;
/// both are `NotAvailable` so System Info reports `Missing` and the boot gate is
/// not held shut once the query has settled.
async fn load_dmp_calibration(words: Option<flash_storage::DmpBiasWords>) {
    let status = if let Some(words) = words {
        info!("DMP bias snapshot found — applying to the DMP");
        match imu::apply_dmp_bias(words.into()).await {
            Ok(()) => {
                info!("DMP bias snapshot applied to the DMP");
                CalibrationStatus::Loaded
            }
            Err(error) => {
                warn!("DMP bias snapshot apply failed: {:?}", error);
                CalibrationStatus::NotAvailable
            }
        }
    } else {
        warn!("No valid DMP bias snapshot found — DMP calibration missing");
        CalibrationStatus::NotAvailable
    };

    // Never hold the state lock across the DMP write; it is taken only to store
    // the settled result. `check_initialization_complete` reads it next.
    calibration::set_dmp_cal_status(status).await;
}

/// Report the boot phase for the Motor Calibration Curve the flash task
/// already decoded and published.
///
/// The flash task owns the record bytes and publishes the derived curve to the
/// calibration state leaf in the same step, so there is no second copy of what
/// is applied here. This function only names the phase: a valid record loaded,
/// or the identity curve is in force.
async fn report_motor_calibration(data: Option<CalibrationDataKind>) {
    if let Some(CalibrationDataKind::Motor(summary)) = data {
        info!(
            "Motor calibration curve loaded: run={} floor={}%",
            summary.run_id, summary.floor_percent
        );
        publish_phase("Calibration loaded", None).await;
    } else {
        info!("No motor calibration curve found - identity curve in force");
        publish_phase("Need calibration", None).await;
    }
}

/// Report the Attitude Zero the flash task already loaded and published.
///
/// A missing, corrupt, truncated or wrong-version record arrives as `None`; the
/// flash task has already published the identity correction, `NotAvailable` and
/// a cleared summary, so this only names the boot outcome. The query still
/// counts as settled, so boot and test-mode gates proceed promptly.
fn load_attitude_zero_calibration(data: Option<CalibrationDataKind>) {
    match data {
        Some(CalibrationDataKind::AttitudeZero { pitch_deg, roll_deg }) => {
            info!("Attitude zero loaded: pitch={} roll={}", pitch_deg, roll_deg);
        }
        _ => {
            warn!("No valid attitude zero found — identity correction in force");
        }
    }
}

/// Report the Drive Tuning record the flash task already loaded and resolved.
///
/// A matching record names its run and source motor run; a missing, corrupt or
/// stale record has already left the compiled defaults applied and reports
/// `NotAvailable`, which still counts as a resolved query.
async fn load_drive_tuning_calibration(data: Option<CalibrationDataKind>) {
    match data {
        Some(CalibrationDataKind::DriveTuning(summary)) => {
            let status = calibration::get_drive_tuning_cal_status().await;
            if status == CalibrationStatus::Loaded {
                info!(
                    "Drive tuning loaded: run={} source_motor_run={} floor={}%",
                    summary.run_id, summary.source_motor_run_id, summary.source_motor_floor_percent
                );
            } else {
                warn!(
                    "Drive tuning record is stale (source motor run {} not loaded) - compiled defaults in force",
                    summary.source_motor_run_id
                );
            }
        }
        _ => {
            info!("No valid drive tuning record found - compiled defaults in force");
        }
    }
}

/// Report the directional distance scales the flash task already published.
///
/// Both scales live in the one Motor Calibration record, so the flash task read
/// them with the record and published them to the calibration leaf. This function
/// only names the phase: both direction scales and measured flags loaded, or the
/// nominal fallback is in force.
async fn load_distance_calibration(data: Option<CalibrationDataKind>) {
    if let Some(CalibrationDataKind::Distance(scales)) = data {
        info!(
            "Distance calibration loaded: fwd={} (measured={}) trim_fwd={}, rev={} (measured={}) trim_rev={}",
            scales.forward_counts_per_cm,
            scales.forward_measured,
            scales.forward_speed_trim,
            scales.reverse_counts_per_cm,
            scales.reverse_measured,
            scales.reverse_speed_trim
        );
        if !(scales.forward_measured && scales.reverse_measured) {
            publish_phase("Need calibration", None).await;
        }
    } else {
        info!("No distance calibration found - nominal scales in force");
        publish_phase("Need calibration", None).await;
    }
}

/// Check if initialization is complete and hand the panel to the main menu.
async fn check_initialization_complete() {
    let should_show_menu = {
        let state = calibration::CALIBRATION_STATE.lock().await;

        if state.is_initialized() {
            info!("System initialization complete");
            info!("  Motor calibration: {:?}", state.motor_cal_status);
            info!("  Distance calibration: {:?}", state.distance_cal_status);
            info!("  DMP calibration: {:?}", state.dmp_cal_status);
            info!("  Attitude zero: {:?}", state.attitude_cal_status);
            info!("  Drive tuning: {:?}", state.drive_tuning_cal_status);
            true
        } else {
            false
        }
    };

    if should_show_menu {
        // Boot is not a Result Report: it forgets its Activity and frees the slot.
        // Taking the claim means a repeated completion check abandons nothing.
        let boot_claim = BOOT_CLAIM.lock().await.take();
        if let Some(claim) = boot_claim {
            claim.abandon().await;
        }

        if !ui::ui_is_calibrating().await {
            ui::show_main_menu().await;
        }
    }
}
