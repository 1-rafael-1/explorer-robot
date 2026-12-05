//! Boot-time reset-cause flags.
//!
//! The `POWMAN` chip-reset flags are sticky across resets and are the only
//! record of why the previous run ended. [`main`](crate::main) reads them once
//! before the executor starts and stores them here; the Runtime page reads the
//! leaf through [`get`].
//!
//! # Lock order
//!
//! `BOOT_FLAGS` is an independent leaf and is lock-free (an [`AtomicU8`]), so it
//! may be read from any context and is never taken with another state lock. It is
//! written before the executor starts, so no task ever sees a torn value.

use core::sync::atomic::{AtomicU8, Ordering};

/// Bit for the power-on reset flag.
const POR: u8 = 1 << 0;
/// Bit for the brown-out reset flag.
const BOR: u8 = 1 << 1;
/// Bit for the glitch-detect flag.
const GLITCH: u8 = 1 << 2;
/// Bit for the debugger-requested reset flag.
const DEBUGGER: u8 = 1 << 3;
/// Bit for the RUN-pin reset flag.
const RUN: u8 = 1 << 4;
/// Bit for the watchdog reset flag.
const WATCHDOG: u8 = 1 << 5;
/// Bit for the rescue reset flag.
const RESCUE: u8 = 1 << 6;

/// The `POWMAN` reset-cause flags captured at boot.
///
/// A reset-cause register is naturally a set of independent sticky bits, so the
/// struct is a flag bag rather than a state machine.
#[allow(clippy::struct_excessive_bools)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootInfo {
    /// A power-on reset occurred.
    pub por: bool,
    /// A brown-out reset occurred.
    pub bor: bool,
    /// A clock or supply glitch was detected.
    pub glitch: bool,
    /// A debugger requested the reset.
    pub debugger: bool,
    /// The RUN pin was held low (the reset button).
    pub run: bool,
    /// A watchdog reset occurred (any `POWMAN` watchdog source).
    pub watchdog: bool,
    /// A rescue reset occurred.
    pub rescue: bool,
}

impl BootInfo {
    /// Encode the flags as one byte.
    const fn flags(self) -> u8 {
        let mut flags = 0;
        if self.por {
            flags |= POR;
        }
        if self.bor {
            flags |= BOR;
        }
        if self.glitch {
            flags |= GLITCH;
        }
        if self.debugger {
            flags |= DEBUGGER;
        }
        if self.run {
            flags |= RUN;
        }
        if self.watchdog {
            flags |= WATCHDOG;
        }
        if self.rescue {
            flags |= RESCUE;
        }
        flags
    }

    /// Decode the flags from one byte.
    const fn from_flags(flags: u8) -> Self {
        Self {
            por: flags & POR != 0,
            bor: flags & BOR != 0,
            glitch: flags & GLITCH != 0,
            debugger: flags & DEBUGGER != 0,
            run: flags & RUN != 0,
            watchdog: flags & WATCHDOG != 0,
            rescue: flags & RESCUE != 0,
        }
    }
}

/// The flags captured at boot; zero until [`set`] runs.
static BOOT_FLAGS: AtomicU8 = AtomicU8::new(0);

/// Store the boot-time reset-cause flags.
///
/// Called once from [`main`](crate::main) before the executor starts.
pub fn set(info: BootInfo) {
    BOOT_FLAGS.store(info.flags(), Ordering::Relaxed);
}

/// Read the boot-time reset-cause flags.
pub fn get() -> BootInfo {
    BootInfo::from_flags(BOOT_FLAGS.load(Ordering::Relaxed))
}
