//! Shared LOG Stream batch byte layout (ADR-0070).
//!
//! One module owns the wire shape of a `LOG` batch: the little-endian `dropped` header, the
//! little-endian length-prefixed records, structural validation, iteration and packing. The
//! robot's `log-ring` keeps buffering policy on top of this layout and `link-protocol`'s `Log`
//! codec implements its payload seam on the same layout.
//!
//! The crate is `#![no_std]` and dependency-free; the `std` feature exists only for the host test
//! harness.

#![no_std]
#![warn(missing_docs)]

/// The largest encoded `LOG` batch payload in bytes (the robot-to-PC stream cap).
pub const PAYLOAD_MAX: usize = 1024;

/// Bytes in a batch's leading little-endian dropped-record count.
pub const HEADER_BYTES: usize = 2;

/// Bytes prefixed to each record in the ring and in a batch.
pub const RECORD_LENGTH_BYTES: usize = 2;

/// The largest single record payload a batch can carry.
pub const RECORD_MAX: usize = PAYLOAD_MAX - HEADER_BYTES - RECORD_LENGTH_BYTES;

/// Why a batch layout operation failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BatchError {
    /// The batch or a record is structurally truncated or exceeds the payload cap.
    Length,
    /// A record is zero length or its length cannot be represented.
    Value,
    /// The destination buffer is too small for the encoded bytes.
    BufferTooSmall,
}

/// Returns the bytes one complete record with `payload_len` payload bytes occupies.
#[must_use]
pub const fn frame_len(payload_len: usize) -> usize {
    RECORD_LENGTH_BYTES + payload_len
}

/// Encodes a record length as its little-endian prefix.
///
/// # Errors
///
/// Returns [`BatchError::Value`] when `payload_len` does not fit in a `u16`.
pub fn encode_length(payload_len: usize) -> Result<[u8; RECORD_LENGTH_BYTES], BatchError> {
    let len = u16::try_from(payload_len).map_err(|_| BatchError::Value)?;
    Ok(len.to_le_bytes())
}

/// Decodes a record's little-endian length prefix.
#[must_use]
pub fn decode_length(bytes: [u8; RECORD_LENGTH_BYTES]) -> usize {
    usize::from(u16::from_le_bytes(bytes))
}

/// Writes a batch's little-endian dropped header into `out`.
///
/// # Errors
///
/// Returns [`BatchError::BufferTooSmall`] when `out` cannot hold the header.
pub fn write_header(out: &mut [u8], dropped: u16) -> Result<usize, BatchError> {
    if out.len() < HEADER_BYTES {
        return Err(BatchError::BufferTooSmall);
    }
    out[..HEADER_BYTES].copy_from_slice(&dropped.to_le_bytes());
    Ok(HEADER_BYTES)
}

/// Reads a batch's little-endian dropped header from a full payload.
///
/// # Errors
///
/// Returns [`BatchError::Length`] when the payload is shorter than the header.
pub const fn read_header(payload: &[u8]) -> Result<u16, BatchError> {
    if payload.len() < HEADER_BYTES {
        return Err(BatchError::Length);
    }
    Ok(u16::from_le_bytes([payload[0], payload[1]]))
}

/// An iterator over the complete records in a validated record region.
///
/// Each item is one complete record's payload bytes, with its little-endian length prefix
/// stripped. The iterator assumes its input was validated by [`Batch::from_raw`] or
/// [`Batch::parse`].
#[derive(Clone, Debug)]
pub struct Records<'a> {
    /// The remaining length-prefixed records.
    bytes: &'a [u8],
}

impl<'a> Iterator for Records<'a> {
    type Item = &'a [u8];

    fn next(&mut self) -> Option<Self::Item> {
        if self.bytes.is_empty() {
            return None;
        }
        let len = decode_length([self.bytes[0], self.bytes[1]]);
        let (record, rest) = self.bytes[RECORD_LENGTH_BYTES..].split_at(len);
        self.bytes = rest;
        Some(record)
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        (0, None)
    }
}

/// One `LOG` batch: a dropped count followed by zero or more complete records.
///
/// The wire layout is a little-endian `u16` dropped count followed by zero or more records, each a
/// little-endian `u16` length and that many opaque bytes of one complete defmt frame. Record
/// bytes are never interpreted here; structural validity (no zero-length records, no truncated
/// or trailing bytes, and at most [`PAYLOAD_MAX`] bytes in total) is enforced strictly on both
/// decode and construction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Batch<'a> {
    /// The saturating count of Firmware Logs dropped since the previous emitted batch.
    pub dropped: u16,
    /// The validated, length-prefixed record region (everything after the dropped header).
    records: &'a [u8],
}

impl<'a> Batch<'a> {
    /// Builds a batch from a dropped count and a raw length-prefixed record region.
    ///
    /// # Errors
    ///
    /// Returns [`BatchError::Length`] when the total payload or a record is truncated or over the
    /// cap, and [`BatchError::Value`] for a zero-length record.
    pub fn from_raw(dropped: u16, records: &'a [u8]) -> Result<Self, BatchError> {
        if records.len() > PAYLOAD_MAX - HEADER_BYTES {
            return Err(BatchError::Length);
        }
        validate_records(records)?;
        Ok(Self { dropped, records })
    }

    /// Builds a marker-only batch: a dropped count and no records (ADR-0070).
    #[must_use]
    pub const fn marker(dropped: u16) -> Self {
        Self { dropped, records: &[] }
    }

    /// Decodes a complete batch payload strictly.
    ///
    /// # Errors
    ///
    /// Returns [`BatchError::Length`] when the payload is shorter than the header, longer than
    /// [`PAYLOAD_MAX`], or has a truncated or trailing record, and [`BatchError::Value`] for a
    /// zero-length record.
    pub fn parse(payload: &'a [u8]) -> Result<Self, BatchError> {
        if payload.len() > PAYLOAD_MAX || payload.len() < HEADER_BYTES {
            return Err(BatchError::Length);
        }
        let dropped = read_header(payload)?;
        Self::from_raw(dropped, &payload[HEADER_BYTES..])
    }

    /// Returns the encoded payload length, including the dropped header.
    #[must_use]
    pub const fn encoded_len(&self) -> usize {
        HEADER_BYTES + self.records.len()
    }

    /// Encodes the batch into `out`, returning the number of bytes written.
    ///
    /// The batch was validated on construction, so its record region is copied without
    /// revalidating it.
    ///
    /// # Errors
    ///
    /// Returns [`BatchError::BufferTooSmall`] when `out` cannot hold the batch.
    pub fn encode_payload(&self, out: &mut [u8]) -> Result<usize, BatchError> {
        let needed = self.encoded_len();
        if out.len() < needed {
            return Err(BatchError::BufferTooSmall);
        }
        write_header(out, self.dropped)?;
        out[HEADER_BYTES..needed].copy_from_slice(self.records);
        Ok(needed)
    }

    /// Returns the raw length-prefixed record region.
    #[must_use]
    pub const fn raw_records(&self) -> &'a [u8] {
        self.records
    }

    /// Iterates over the complete defmt frames in this batch, in wire order.
    #[must_use]
    pub const fn records(&self) -> Records<'a> {
        Records { bytes: self.records }
    }
}

/// Builds one validated [`Batch`] payload a complete frame at a time.
///
/// The builder writes the dropped header, then each record's little-endian length prefix and
/// frame bytes. Because it accepts only non-empty, representable frames that fit the payload cap,
/// [`BatchBuilder::finish`] returns a [`Batch`] without revalidating it.
#[derive(Debug)]
pub struct BatchBuilder<'a> {
    /// The destination payload buffer.
    out: &'a mut [u8],
    /// The saturating count of dropped records since the previous batch.
    dropped: u16,
    /// The number of payload bytes written so far, including the header.
    written: usize,
}

impl<'a> BatchBuilder<'a> {
    /// Starts a batch with the little-endian dropped header in `out`.
    ///
    /// # Errors
    ///
    /// Returns [`BatchError::BufferTooSmall`] when `out` cannot hold the header.
    pub fn new(out: &'a mut [u8], dropped: u16) -> Result<Self, BatchError> {
        let written = write_header(out, dropped)?;
        Ok(Self { out, dropped, written })
    }

    /// Returns the payload bytes written so far, including the header.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.written
    }

    /// Returns whether no records have been appended yet.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.written == HEADER_BYTES
    }

    /// Appends one complete frame, returning `false` when it does not fit this batch.
    ///
    /// # Errors
    ///
    /// Returns [`BatchError::Value`] for a zero-length frame or a length that cannot be
    /// represented in a `u16`.
    pub fn push_frame(&mut self, frame: &[u8]) -> Result<bool, BatchError> {
        self.push_frame_with(frame.len(), |out| out.copy_from_slice(frame))
    }

    /// Appends one complete frame whose payload bytes are written by `fill`.
    ///
    /// Returns `false` without invoking `fill` when the frame would exceed the payload cap or
    /// `out`; the caller keeps the frame for a later batch.
    ///
    /// # Errors
    ///
    /// Returns [`BatchError::Value`] for a zero-length frame or a length that cannot be
    /// represented in a `u16`.
    pub fn push_frame_with<F>(&mut self, payload_len: usize, fill: F) -> Result<bool, BatchError>
    where
        F: FnOnce(&mut [u8]),
    {
        if payload_len == 0 {
            return Err(BatchError::Value);
        }
        let prefix = encode_length(payload_len)?;
        let framed = frame_len(payload_len);
        let Some(end) = self.written.checked_add(framed) else {
            return Ok(false);
        };
        if end > PAYLOAD_MAX || end > self.out.len() {
            return Ok(false);
        }
        self.out[self.written..self.written + RECORD_LENGTH_BYTES].copy_from_slice(&prefix);
        let payload_start = self.written + RECORD_LENGTH_BYTES;
        fill(&mut self.out[payload_start..end]);
        self.written = end;
        Ok(true)
    }

    /// Finishes the batch as a validated [`Batch`] borrowing `out`.
    #[must_use]
    pub fn finish(self) -> Batch<'a> {
        let Self { out, dropped, written } = self;
        let out: &'a [u8] = out;
        Batch {
            dropped,
            records: &out[HEADER_BYTES..written],
        }
    }
}

/// Writes one complete record's length prefix and frame bytes through `write`.
///
/// The prefix is written first and the frame bytes follow verbatim, matching the batch record
/// layout used by [`encode_frames`] and [`Batch::records`].
///
/// # Errors
///
/// Returns [`BatchError::Value`] for a zero-length frame or a length that cannot be represented
/// in a `u16`.
pub fn write_record<F>(frame: &[u8], mut write: F) -> Result<usize, BatchError>
where
    F: FnMut(&[u8]),
{
    if frame.is_empty() {
        return Err(BatchError::Value);
    }
    let prefix = encode_length(frame.len())?;
    write(&prefix);
    write(frame);
    Ok(frame_len(frame.len()))
}

/// Validates a length-prefixed record region strictly.
fn validate_records(mut bytes: &[u8]) -> Result<(), BatchError> {
    while !bytes.is_empty() {
        if bytes.len() < RECORD_LENGTH_BYTES {
            return Err(BatchError::Length);
        }
        let len = decode_length([bytes[0], bytes[1]]);
        if len == 0 {
            return Err(BatchError::Value);
        }
        if len > RECORD_MAX || bytes.len() - RECORD_LENGTH_BYTES < len {
            return Err(BatchError::Length);
        }
        bytes = &bytes[RECORD_LENGTH_BYTES + len..];
    }
    Ok(())
}

/// Encodes a dropped count and a validated raw record region into `out`.
///
/// # Errors
///
/// Returns [`BatchError::Value`] when the payload would exceed [`PAYLOAD_MAX`] or the record
/// region is invalid, and [`BatchError::BufferTooSmall`] when `out` cannot hold the batch.
pub fn encode_records(dropped: u16, records: &[u8], out: &mut [u8]) -> Result<usize, BatchError> {
    let needed = HEADER_BYTES.checked_add(records.len()).ok_or(BatchError::Value)?;
    if needed > PAYLOAD_MAX {
        return Err(BatchError::Value);
    }
    validate_records(records).map_err(|error| match error {
        BatchError::Length | BatchError::Value => BatchError::Value,
        BatchError::BufferTooSmall => BatchError::BufferTooSmall,
    })?;
    if out.len() < needed {
        return Err(BatchError::BufferTooSmall);
    }
    write_header(out, dropped)?;
    out[HEADER_BYTES..needed].copy_from_slice(records);
    Ok(needed)
}

/// Encodes a dropped count and complete record frames into `out`.
///
/// Frames are written in iteration order, each preceded by its little-endian `u16` length. Frame
/// bytes are copied verbatim. This is the producer-side companion to [`Batch::records`].
///
/// # Errors
///
/// Returns [`BatchError::Value`] for a zero-length frame, an unrepresentable length, or a batch
/// that would exceed [`PAYLOAD_MAX`], and [`BatchError::BufferTooSmall`] when `out` is too small.
pub fn encode_frames<'a, I>(dropped: u16, frames: I, out: &mut [u8]) -> Result<usize, BatchError>
where
    I: IntoIterator<Item = &'a [u8]>,
{
    if out.len() < HEADER_BYTES {
        return Err(BatchError::BufferTooSmall);
    }
    write_header(out, dropped)?;
    let mut written = HEADER_BYTES;
    for frame in frames {
        if frame.is_empty() {
            return Err(BatchError::Value);
        }
        let length = encode_length(frame.len())?;
        let end = written
            .checked_add(RECORD_LENGTH_BYTES)
            .and_then(|value| value.checked_add(frame.len()))
            .ok_or(BatchError::Value)?;
        if end > PAYLOAD_MAX {
            return Err(BatchError::Value);
        }
        if end > out.len() {
            return Err(BatchError::BufferTooSmall);
        }
        out[written..written + RECORD_LENGTH_BYTES].copy_from_slice(&length);
        out[written + RECORD_LENGTH_BYTES..end].copy_from_slice(frame);
        written = end;
    }
    Ok(written)
}
