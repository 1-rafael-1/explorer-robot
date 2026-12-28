//! Log Capture: the daemon's Firmware Log sink (ADR-0070).
//!
//! `--logs <ELF>` loads the firmware's defmt table once at startup. Each `LOG` batch routed here
//! is decoded record by record: the batch's dropped count and any `LOG` sequence gap become fixed
//! marker lines, each record becomes one decoded Firmware Log line, and an undecodable record is
//! reported on stderr and skipped without ending the capture. Decoded lines and markers go to the
//! capture output (stdout in production); decode errors and the no-log warning stay on the
//! diagnostics stream (stderr in production).

use std::{
    fmt,
    io::Write,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

use defmt_decoder::{DecodeError, Encoding, Table};
use link_protocol::payload::stream::Log;

use crate::PROGRAM_NAME;

/// How long a Session may go without Firmware Logs before the capture warns on stderr (ADR-0070).
pub const NO_LOG_WARNING: Duration = Duration::from_secs(5);

/// The minimum interval between decode-error diagnostics on stderr.
const DECODE_ERROR_INTERVAL: Duration = Duration::from_secs(1);

/// Why `--logs <ELF>` could not be used.
#[derive(Debug)]
pub enum LogElfError {
    /// The path does not exist.
    Missing(PathBuf),
    /// The path could not be read as a file.
    Unreadable {
        /// The path that failed.
        path: PathBuf,
        /// The underlying read error.
        source: std::io::Error,
    },
    /// The file is not an ELF file.
    NotElf(PathBuf),
    /// The ELF has no `.defmt` table.
    NoDefmtTable(PathBuf),
    /// The ELF's defmt metadata could not be parsed.
    InvalidTable {
        /// The path that failed.
        path: PathBuf,
        /// The parser's description of the problem.
        detail: String,
    },
}

impl fmt::Display for LogElfError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Missing(path) => write!(formatter, "the logs ELF {} does not exist", path.display()),
            Self::Unreadable { path, source } => {
                write!(formatter, "the logs ELF {} could not be read: {source}", path.display())
            }
            Self::NotElf(path) => write!(formatter, "--logs {} is not an ELF file", path.display()),
            Self::NoDefmtTable(path) => write!(
                formatter,
                "the logs ELF {} has no .defmt table; supply the matching firmware ELF",
                path.display()
            ),
            Self::InvalidTable { path, detail } => write!(
                formatter,
                "the logs ELF {} has an invalid defmt table: {detail}",
                path.display()
            ),
        }
    }
}

impl std::error::Error for LogElfError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Unreadable { source, .. } => Some(source),
            _ => None,
        }
    }
}

/// Why one length-prefixed record could not be decoded.
#[derive(Debug)]
pub enum DecodeRecordError {
    /// defmt rejected the frame bytes against the table.
    Defmt(DecodeError),
    /// defmt decoded a frame but did not consume the whole record.
    Trailing(usize),
}

impl fmt::Display for DecodeRecordError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Defmt(error) => write!(formatter, "{error}"),
            Self::Trailing(extra) => write!(formatter, "the record has {extra} trailing byte(s)"),
        }
    }
}

impl std::error::Error for DecodeRecordError {}

/// The firmware's defmt table, loaded from the supplied ELF.
#[derive(Debug)]
pub struct FirmwareLogs {
    /// The decoded defmt table.
    table: Table,
}

impl FirmwareLogs {
    /// Loads the defmt table from an ELF file on disk.
    ///
    /// # Errors
    ///
    /// Returns [`LogElfError`] when the file is missing or unreadable, is not an ELF, has no
    /// `.defmt` table or has a defmt table this decoder cannot parse.
    pub fn from_elf_path(path: &Path) -> Result<Self, LogElfError> {
        let bytes = std::fs::read(path).map_err(|source| {
            if source.kind() == std::io::ErrorKind::NotFound {
                LogElfError::Missing(path.to_path_buf())
            } else {
                LogElfError::Unreadable {
                    path: path.to_path_buf(),
                    source,
                }
            }
        })?;
        Self::parse_bytes(&bytes).map_err(|error| match error {
            ElfBytesError::NotElf => LogElfError::NotElf(path.to_path_buf()),
            ElfBytesError::NoDefmtTable => LogElfError::NoDefmtTable(path.to_path_buf()),
            ElfBytesError::Invalid(detail) => LogElfError::InvalidTable {
                path: path.to_path_buf(),
                detail,
            },
        })
    }

    /// Loads the defmt table from an in-memory ELF image.
    ///
    /// # Errors
    ///
    /// Returns [`LogElfError`] using a `<memory>` path when the bytes are not an ELF, have no
    /// `.defmt` table or have a defmt table this decoder cannot parse.
    pub fn from_elf_bytes(bytes: &[u8]) -> Result<Self, LogElfError> {
        Self::parse_bytes(bytes).map_err(|error| {
            let path = PathBuf::from("<memory>");
            match error {
                ElfBytesError::NotElf => LogElfError::NotElf(path),
                ElfBytesError::NoDefmtTable => LogElfError::NoDefmtTable(path),
                ElfBytesError::Invalid(detail) => LogElfError::InvalidTable { path, detail },
            }
        })
    }

    /// Parses the ELF image into a defmt table, distinguishing the failure cases.
    fn parse_bytes(bytes: &[u8]) -> Result<Self, ElfBytesError> {
        if !bytes.starts_with(b"\x7fELF") {
            return Err(ElfBytesError::NotElf);
        }
        match Table::parse(bytes) {
            Ok(Some(table)) => Ok(Self { table }),
            Ok(None) => Err(ElfBytesError::NoDefmtTable),
            Err(error) => Err(ElfBytesError::Invalid(error.to_string())),
        }
    }

    /// Decodes one complete length-prefixed record against the table.
    ///
    /// The record's encoding follows the ELF's defmt table: raw builds decode directly, while
    /// defmt's default rzCOBS builds carry one encoded frame (optional leading separator byte,
    /// encoded body, one trailing `0x00` separator).
    ///
    /// # Errors
    ///
    /// Returns [`DecodeRecordError`] when defmt rejects the record or the table produces an
    /// incomplete frame that leaves trailing bytes in the record.
    pub fn decode_record(&self, record: &[u8]) -> Result<String, DecodeRecordError> {
        match self.table.encoding() {
            Encoding::Raw => self.decode_raw_record(record),
            Encoding::Rzcobs => self.decode_rzcobs_record(record),
            // `Encoding` is non-exhaustive; an encoding this decoder does not know cannot be
            // decoded and is reported as a bad record rather than guessed at.
            _ => Err(DecodeRecordError::Defmt(DecodeError::Malformed)),
        }
    }

    /// Decodes one raw (unframed) defmt record.
    fn decode_raw_record(&self, record: &[u8]) -> Result<String, DecodeRecordError> {
        let (frame, consumed) = self.table.decode(record).map_err(DecodeRecordError::Defmt)?;
        if consumed != record.len() {
            return Err(DecodeRecordError::Trailing(record.len() - consumed));
        }
        Ok(frame.display(false).to_string())
    }

    /// Decodes one rzCOBS-encoded record containing exactly one complete frame.
    ///
    /// An rzCOBS encoded body never contains `0x00`; a frame ends with one `0x00` separator,
    /// and the first frame of a stream may start with one as well. The stream decoder is built
    /// per record so records stay independent, and the record must end at the first separator.
    fn decode_rzcobs_record(&self, record: &[u8]) -> Result<String, DecodeRecordError> {
        let first_nonzero = record.iter().position(|&byte| byte != 0).unwrap_or(record.len());
        let encoded = &record[first_nonzero..];
        let Some(separator) = encoded.iter().position(|&byte| byte == 0) else {
            return Err(DecodeRecordError::Defmt(DecodeError::UnexpectedEof));
        };
        let trailing = encoded.len() - separator - 1;
        if trailing != 0 {
            return Err(DecodeRecordError::Trailing(trailing));
        }

        let mut decoder = self.table.new_stream_decoder();
        decoder.received(encoded);
        let frame = decoder.decode().map_err(DecodeRecordError::Defmt)?;
        Ok(frame.display(false).to_string())
    }
}

/// The in-memory ELF parse failure, mapped to the caller's path-bearing error.
enum ElfBytesError {
    /// The bytes are not an ELF.
    NotElf,
    /// The ELF has no defmt table.
    NoDefmtTable,
    /// The defmt table is malformed or unsupported.
    Invalid(String),
}

/// One Log Capture sink: the loaded table, its output streams and its sequence/error state.
pub struct LogCapture {
    /// The firmware's defmt table.
    logs: FirmwareLogs,
    /// Decoded Firmware Logs and the two loss markers (stdout in production).
    out: Box<dyn Write + Send>,
    /// Diagnostics: decode errors and the no-log warning (stderr in production).
    err: Box<dyn Write + Send>,
    /// The last `LOG` batch sequence seen in the current Session.
    last_seq: Option<u16>,
    /// Whether any `LOG` batch arrived in the current Session.
    received_any: bool,
    /// The last decode-error diagnostic time, for rate limiting.
    last_error_at: Option<Instant>,
    /// Decode errors suppressed since the last reported diagnostic.
    suppressed_errors: u64,
}

impl LogCapture {
    /// Builds a capture over a loaded table and explicit output streams.
    #[must_use]
    pub fn new(logs: FirmwareLogs, out: Box<dyn Write + Send>, err: Box<dyn Write + Send>) -> Self {
        Self {
            logs,
            out,
            err,
            last_seq: None,
            received_any: false,
            last_error_at: None,
            suppressed_errors: 0,
        }
    }

    /// Loads the supplied ELF and builds a capture over explicit output streams.
    ///
    /// # Errors
    ///
    /// Returns [`LogElfError`] under the same conditions as [`FirmwareLogs::from_elf_path`].
    pub fn from_elf_path(
        path: &Path,
        out: Box<dyn Write + Send>,
        err: Box<dyn Write + Send>,
    ) -> Result<Self, LogElfError> {
        Ok(Self::new(FirmwareLogs::from_elf_path(path)?, out, err))
    }

    /// Loads the supplied ELF and writes captured lines to stdout and diagnostics to stderr.
    ///
    /// # Errors
    ///
    /// Returns [`LogElfError`] under the same conditions as [`FirmwareLogs::from_elf_path`].
    pub fn stdout(path: &Path) -> Result<Self, LogElfError> {
        Self::from_elf_path(path, Box::new(std::io::stdout()), Box::new(std::io::stderr()))
    }

    /// Loads the supplied ELF bytes and builds a capture over explicit output streams.
    ///
    /// # Errors
    ///
    /// Returns [`LogElfError`] under the same conditions as [`FirmwareLogs::from_elf_bytes`].
    pub fn from_elf_bytes(
        bytes: &[u8],
        out: Box<dyn Write + Send>,
        err: Box<dyn Write + Send>,
    ) -> Result<Self, LogElfError> {
        Ok(Self::new(FirmwareLogs::from_elf_bytes(bytes)?, out, err))
    }

    /// Resets the per-Session sequence and received state before a new Session brings up.
    pub const fn reset_session(&mut self) {
        self.last_seq = None;
        self.received_any = false;
    }

    /// Returns whether any `LOG` batch arrived since the last [`Self::reset_session`].
    #[must_use]
    pub const fn received_any(&self) -> bool {
        self.received_any
    }

    /// Handles one decoded `LOG` batch.
    pub fn on_batch(&mut self, seq: u16, log: &Log<'_>) {
        self.note_sequence(seq);
        if log.dropped != 0 {
            self.emit_line(&format!("!! firmware-logs dropped: {}", log.dropped));
        }
        for (index, record) in log.records().enumerate() {
            match self.logs.decode_record(record) {
                Ok(line) => self.emit_line(&line),
                Err(error) => self.report_decode_error(&format!("record {index}: {error}")),
            }
        }
    }

    /// Handles a structurally malformed `LOG` payload as a skipped batch.
    pub fn on_invalid_batch(&mut self, seq: u16, detail: &str) {
        self.note_sequence(seq);
        self.report_decode_error(detail);
    }

    /// Writes the no-log warning to the diagnostics stream.
    pub fn warn_no_logs(&mut self, timeout: Duration) {
        let seconds = timeout.as_secs_f64();
        self.emit_diagnostic(&format!(
            "{PROGRAM_NAME}: no Firmware Logs arrived within {seconds} s; keeping the Session open"
        ));
    }

    /// Tracks the `LOG` sequence and emits the gap marker on a jump.
    fn note_sequence(&mut self, seq: u16) {
        self.received_any = true;
        if let Some(previous) = self.last_seq
            && seq != previous.wrapping_add(1)
        {
            self.emit_line(&format!("!! log batch gap: seq {previous} -> {seq}"));
        }
        self.last_seq = Some(seq);
    }

    /// Writes one captured line to the capture output and flushes it.
    fn emit_line(&mut self, line: &str) {
        let _ = writeln!(self.out, "{line}");
        let _ = self.out.flush();
    }

    /// Writes one diagnostic line to stderr and flushes it.
    fn emit_diagnostic(&mut self, line: &str) {
        let _ = writeln!(self.err, "{line}");
        let _ = self.err.flush();
    }

    /// Reports an undecodable record, rate-limited to one line per interval.
    fn report_decode_error(&mut self, detail: &str) {
        let now = Instant::now();
        let allowed = self
            .last_error_at
            .is_none_or(|last| now.duration_since(last) >= DECODE_ERROR_INTERVAL);
        if !allowed {
            self.suppressed_errors = self.suppressed_errors.saturating_add(1);
            return;
        }
        let suppressed = std::mem::take(&mut self.suppressed_errors);
        let suffix = if suppressed == 0 {
            String::new()
        } else {
            format!(" ({suppressed} earlier decode error(s) suppressed)")
        };
        self.emit_diagnostic(&format!(
            "{PROGRAM_NAME}: log decode error: {detail}; record skipped{suffix}"
        ));
        self.last_error_at = Some(now);
    }
}

impl fmt::Debug for LogCapture {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("LogCapture")
            .field("logs", &self.logs)
            .field("last_seq", &self.last_seq)
            .field("received_any", &self.received_any)
            .finish_non_exhaustive()
    }
}
