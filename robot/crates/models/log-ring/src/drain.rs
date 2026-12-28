//! The LOG drain handshake between the log ring and the Link Core (ADR-0070).
//!
//! [`LogDrain`] owns the lifecycle that used to leak across the logger static, the Link Task
//! sampler, `flush_tx` and `LinkCore`: it gates draining on the Session's `LOG` request and the
//! previous batch's pending state, drains the ring into one batch, publishes it through the
//! [`LogLink`] seam, and confirms emission when the Link Core reports it. The Link Task calls two
//! operations — one per tick and one after a frame leaves the core — and never parses Link frames.

use crate::{BatchBuffer, LogRing};

/// The link-side seam the LOG drain talks to.
///
/// The firmware implements this over `LinkCore`; the host tests implement it over a small fake so
/// the drain lifecycle is exercised through the same interface.
pub trait LogLink {
    /// Returns whether a Log Capture requested the `LOG` Stream for the current Session.
    fn log_requested(&self) -> bool;
    /// Returns whether the previously published `LOG` batch is still waiting to emit.
    fn log_pending(&self) -> bool;
    /// Publishes one encoded `LOG` batch into the Link Core's `LOG` slot.
    fn publish_log_batch(&mut self, batch: &[u8], now_ms: u64);
    /// Returns whether a `LOG` batch was emitted since the previous call, clearing the notice.
    fn take_log_emitted(&mut self) -> bool;
}

/// The ring-side seam the LOG drain talks to.
///
/// The firmware implements this over the static ring under its critical section; the host tests
/// use [`LogRing`] directly.
pub trait LogRingSource {
    /// Drains at most one batch payload into `out`.
    fn take_batch(&mut self, out: &mut BatchBuffer) -> Option<usize>;
    /// Marks the last drained batch as emitted.
    fn confirm_batch(&mut self);
}

impl LogRingSource for LogRing {
    fn take_batch(&mut self, out: &mut BatchBuffer) -> Option<usize> {
        Self::drain_batch(self, out)
    }

    fn confirm_batch(&mut self) {
        Self::confirm_emitted(self);
    }
}

/// The `LOG` drain handshake over a ring source and a link seam.
///
/// One [`LogDrain::sample`] call per 10 Hz tick gates on the request and pending state, drains at
/// most one batch and publishes it; one [`LogDrain::confirm_emitted`] call after a Link Core
/// frame reports an emission releases the in-flight drop count.
#[derive(Clone, Copy, Debug, Default)]
pub struct LogDrain;

impl LogDrain {
    /// Runs one drain tick: when `LOG` is requested and no batch is pending, drains at most one
    /// batch from `ring` and publishes it through `link`.
    ///
    /// Returns whether a batch was published. The previous batch's pending guard is checked before
    /// draining, so an un-emitted batch waiting on `THROTTLE` is never overwritten while the ring
    /// accumulates.
    pub fn sample<R: LogRingSource, L: LogLink>(ring: &mut R, link: &mut L, now_ms: u64) -> bool {
        if link.log_pending() || !link.log_requested() {
            return false;
        }

        let mut batch = [0u8; log_batch::PAYLOAD_MAX];
        let Some(len) = ring.take_batch(&mut batch) else {
            return false;
        };
        link.publish_log_batch(&batch[..len], now_ms);
        true
    }

    /// Confirms the last published batch when `link` reports a `LOG` emission, releasing its
    /// in-flight drop count.
    ///
    /// Returns whether an emission was confirmed. An unconfirmed drain keeps its drop count in
    /// flight, so a Link Core replaced before emission rolls the count into the next batch.
    pub fn confirm_emitted<R: LogRingSource, L: LogLink>(ring: &mut R, link: &mut L) -> bool {
        let emitted = link.take_log_emitted();
        if emitted {
            ring.confirm_batch();
        }
        emitted
    }
}
