//! The `BuildInfo` payload: the robot's and the Bridge's build stamp (ADR-0062, ADR-0063).
//!
//! One fixed-size, `Copy` payload carries the build identity for both the robot and the Bridge; the
//! message and its direction name the component, so the payload carries neither a component nor a
//! format version. The robot sends it as the `GET_IDENTITY` acknowledgement and the Bridge sends it
//! to the robot as the `BRIDGE_INFO` control and to the daemon as the `BRIDGE_INFO` stream.
//!
//! | offset | size | field | encoding |
//! |---|---|---|---|
//! | 0 | 1 | `flags` | [`BuildInfoFlags`]; bit 0 `DIRTY`, bit 1 `COMMIT_UNKNOWN` |
//! | 1 | 4 | `build_unix` | `u32` seconds since the Unix epoch, little-endian |
//! | 5 | 3 | `version` | `major`, `minor`, `patch`, each `u8` |
//! | 8 | 8 | `commit` | eight ASCII hex characters; all-zero when `COMMIT_UNKNOWN` |
//!
//! Decoding is strict: the payload is exactly [`BuildInfo::ENCODED_LEN`] bytes, reserved flag bits
//! are a value error, a known commit must be exactly eight ASCII hex characters, and the commit
//! field must be all zero when `COMMIT_UNKNOWN` is set.

use crate::{
    codec::{PayloadCodec, read_u32_le, write_u32_le},
    error::{CodecError, EncodeError},
};

/// The short commit length in bytes.
pub const COMMIT_LEN: usize = 8;

/// An eight-character short commit hash, always ASCII hex.
///
/// The wire and the panel carry the short form; the full commit stays in the boot log. A commit is
/// never all zero: the all-zero field means "unknown", which [`BuildInfo::commit`] reports as
/// [`None`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Commit([u8; COMMIT_LEN]);

impl Commit {
    /// The commit length in bytes.
    pub const LEN: usize = COMMIT_LEN;

    /// Builds a commit from exactly eight ASCII hex characters, returning [`None`] otherwise.
    #[must_use]
    pub const fn new(hex: &str) -> Option<Self> {
        let bytes = hex.as_bytes();
        if bytes.len() != COMMIT_LEN {
            return None;
        }
        let mut raw = [0u8; COMMIT_LEN];
        raw.copy_from_slice(bytes);
        Self::from_bytes(raw)
    }

    /// Builds a commit from exactly eight raw bytes, returning [`None`] when any is not ASCII hex.
    #[must_use]
    pub const fn from_bytes(bytes: [u8; COMMIT_LEN]) -> Option<Self> {
        let mut index = 0;
        while index < COMMIT_LEN {
            if !bytes[index].is_ascii_hexdigit() {
                return None;
            }
            index += 1;
        }
        Some(Self(bytes))
    }

    /// Returns the eight ASCII hex bytes.
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; COMMIT_LEN] {
        &self.0
    }
}

/// The flags byte of a [`BuildInfo`] payload.
///
/// Bit 0 is `DIRTY` and bit 1 is `COMMIT_UNKNOWN`; bits 2–7 are reserved. [`BuildInfoFlags::from_bits`]
/// clears the reserved bits for construction, so this version never sends them; decode uses
/// [`BuildInfoFlags::from_wire`], which rejects them rather than clearing them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct BuildInfoFlags(u8);

impl BuildInfoFlags {
    /// The build has uncommitted changes.
    pub const DIRTY: Self = Self(0x01);
    /// The commit is unknown because the build had no git metadata.
    pub const COMMIT_UNKNOWN: Self = Self(0x02);

    /// The reserved bits, cleared by [`BuildInfoFlags::from_bits`] and rejected on decode.
    const RESERVED_BITS: u8 = 0xFC;

    /// Builds flags from a raw byte, clearing the reserved bits.
    #[must_use]
    pub const fn from_bits(bits: u8) -> Self {
        Self(bits & !Self::RESERVED_BITS)
    }

    /// Builds flags from a raw byte, returning [`None`] when a reserved bit is set.
    #[must_use]
    pub const fn from_wire(bits: u8) -> Option<Self> {
        if bits & Self::RESERVED_BITS != 0 {
            return None;
        }
        Some(Self(bits))
    }

    /// Returns the wire byte.
    #[must_use]
    pub const fn bits(self) -> u8 {
        self.0
    }

    /// Returns `true` when every bit in `other` is set.
    #[must_use]
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// Returns `true` when no flag bit is set.
    #[must_use]
    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }
}

impl core::ops::BitOr for BuildInfoFlags {
    type Output = Self;

    fn bitor(self, rhs: Self) -> Self::Output {
        Self(self.0 | rhs.0)
    }
}

impl core::ops::BitOrAssign for BuildInfoFlags {
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

/// A build stamp for one deployed package.
///
/// The manual version is a human label; the short commit is the identity. A dirty stamp may still
/// carry a commit, because the commit names the checked-out revision; the dirty bit is what stops
/// the stamp from claiming a clean build. [`BuildInfo::unknown`] is the no-git form: an all-zero
/// commit, `COMMIT_UNKNOWN` set and the dirty bit clear.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BuildInfo {
    /// The build flags.
    flags: BuildInfoFlags,
    /// Seconds since the Unix epoch.
    build_unix: u32,
    /// The version's major component.
    version_major: u8,
    /// The version's minor component.
    version_minor: u8,
    /// The version's patch component.
    version_patch: u8,
    /// The short commit, or [`None`] when known to be unknown.
    commit: Option<Commit>,
}

impl BuildInfo {
    /// The encoded payload length in bytes.
    pub const ENCODED_LEN: usize = 1 + 4 + 3 + COMMIT_LEN;

    /// Builds a stamped build with a known eight-character commit.
    ///
    /// Returns [`None`] when `commit` is not exactly eight ASCII hex characters.
    #[must_use]
    pub fn new(
        version_major: u8,
        version_minor: u8,
        version_patch: u8,
        build_unix: u32,
        dirty: bool,
        commit: &str,
    ) -> Option<Self> {
        let commit = Commit::new(commit)?;
        let mut flags = BuildInfoFlags::default();
        if dirty {
            flags |= BuildInfoFlags::DIRTY;
        }
        Some(Self {
            flags,
            build_unix,
            version_major,
            version_minor,
            version_patch,
            commit: Some(commit),
        })
    }

    /// Builds the no-git form: an all-zero commit, `COMMIT_UNKNOWN` set and dirty clear.
    #[must_use]
    pub const fn unknown(version_major: u8, version_minor: u8, version_patch: u8, build_unix: u32) -> Self {
        Self {
            flags: BuildInfoFlags::COMMIT_UNKNOWN,
            build_unix,
            version_major,
            version_minor,
            version_patch,
            commit: None,
        }
    }

    /// Returns the build flags.
    #[must_use]
    pub const fn flags(&self) -> BuildInfoFlags {
        self.flags
    }

    /// Returns the build time in seconds since the Unix epoch.
    #[must_use]
    pub const fn build_unix(&self) -> u32 {
        self.build_unix
    }

    /// Returns the version's major component.
    #[must_use]
    pub const fn version_major(&self) -> u8 {
        self.version_major
    }

    /// Returns the version's minor component.
    #[must_use]
    pub const fn version_minor(&self) -> u8 {
        self.version_minor
    }

    /// Returns the version's patch component.
    #[must_use]
    pub const fn version_patch(&self) -> u8 {
        self.version_patch
    }

    /// Returns the eight-character short commit, or [`None`] when unknown.
    #[must_use]
    pub const fn commit(&self) -> Option<Commit> {
        self.commit
    }
}

impl<'a> PayloadCodec<'a> for BuildInfo {
    fn decode(bytes: &'a [u8]) -> Result<Self, CodecError> {
        if bytes.len() != Self::ENCODED_LEN {
            return Err(CodecError::Length);
        }
        let flags = BuildInfoFlags::from_wire(bytes[0]).ok_or(CodecError::Value)?;
        let mut raw_commit = [0u8; COMMIT_LEN];
        raw_commit.copy_from_slice(&bytes[8..Self::ENCODED_LEN]);
        let commit = if flags.contains(BuildInfoFlags::COMMIT_UNKNOWN) {
            if raw_commit != [0u8; COMMIT_LEN] {
                return Err(CodecError::Value);
            }
            None
        } else {
            Some(Commit::from_bytes(raw_commit).ok_or(CodecError::Value)?)
        };
        Ok(Self {
            flags,
            build_unix: read_u32_le(bytes, 1),
            version_major: bytes[5],
            version_minor: bytes[6],
            version_patch: bytes[7],
            commit,
        })
    }

    fn encode_into(&self, out: &mut [u8]) -> Result<usize, EncodeError> {
        if out.len() < Self::ENCODED_LEN {
            return Err(EncodeError::BufferTooSmall);
        }
        let commit = if self.flags.contains(BuildInfoFlags::COMMIT_UNKNOWN) {
            [0u8; COMMIT_LEN]
        } else {
            match self.commit {
                Some(commit) => *commit.as_bytes(),
                None => return Err(EncodeError::Value),
            }
        };
        out[0] = self.flags.bits();
        write_u32_le(out, 1, self.build_unix);
        out[5] = self.version_major;
        out[6] = self.version_minor;
        out[7] = self.version_patch;
        out[8..Self::ENCODED_LEN].copy_from_slice(&commit);
        Ok(Self::ENCODED_LEN)
    }
}
