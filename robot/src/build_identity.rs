//! The build identity compiled into the firmware.
//!
//! [`build.rs`](../build.rs) probes git through the shared `build-support`
//! helper and emits the values as `cargo:rustc-env` directives; Cargo supplies
//! them to this crate's compilation and the `env!` calls below bake them into
//! the binary. Nothing is read from git at runtime and nothing is written to
//! flash, so the identity survives a power cycle.
//!
//! The commit is authoritative and there is no branch. When the build had no
//! git checkout the commit reads [`UNKNOWN`] and [`commit_unknown`] is true.

use link_protocol::BuildInfo;

/// The manual firmware version, assembled from the Cargo package version.
pub const VERSION: &str = concat!(
    env!("CARGO_PKG_VERSION_MAJOR"),
    ".",
    env!("CARGO_PKG_VERSION_MINOR"),
    ".",
    env!("CARGO_PKG_VERSION_PATCH"),
);

/// The eight-character short commit, or [`UNKNOWN`] when git was unavailable.
pub const COMMIT_SHORT: &str = env!("BUILD_COMMIT");

/// The full commit, or [`UNKNOWN`] when git was unavailable.
pub const COMMIT_FULL: &str = env!("BUILD_COMMIT_FULL");

/// The build time in seconds since the Unix epoch.
pub const BUILD_UNIX_SECONDS: &str = env!("BUILD_UNIX");

/// The build time in seconds since the Unix epoch, parsed once at compile time.
pub const BUILD_UNIX: u32 = parse_u32(env!("BUILD_UNIX"));

/// The value reported for the commit when the build had no git checkout.
pub const UNKNOWN: &str = "unknown";

/// The raw dirty flag (`"1"` or `"0"`) emitted by the build script.
const DIRTY_FLAG: &str = env!("BUILD_DIRTY");

/// The raw commit-unknown flag (`"1"` or `"0"`) emitted by the build script.
const COMMIT_UNKNOWN_FLAG: &str = env!("BUILD_COMMIT_UNKNOWN");

/// The version's major component.
const VERSION_MAJOR: u8 = parse_u8(env!("CARGO_PKG_VERSION_MAJOR"));

/// The version's minor component.
const VERSION_MINOR: u8 = parse_u8(env!("CARGO_PKG_VERSION_MINOR"));

/// The version's patch component.
const VERSION_PATCH: u8 = parse_u8(env!("CARGO_PKG_VERSION_PATCH"));

/// Whether the working tree was dirty when the firmware was built.
#[must_use]
pub fn dirty() -> bool {
    DIRTY_FLAG == "1"
}

/// Whether the commit is [`UNKNOWN`] because the build had no git checkout.
#[must_use]
pub fn commit_unknown() -> bool {
    COMMIT_UNKNOWN_FLAG == "1"
}

/// The robot's build stamp for the `GET_IDENTITY` acknowledgement.
///
/// The payload is the same fixed-size stamp the panel and the App Boundary show; the version is a
/// label, the short commit is the identity and the dirty bit stops an uncommitted build from
/// claiming the commit. A no-git build reports the [`BuildInfo::unknown`] form instead of an
/// invented commit.
#[must_use]
pub fn build_info() -> BuildInfo {
    if commit_unknown() {
        return BuildInfo::unknown(VERSION_MAJOR, VERSION_MINOR, VERSION_PATCH, BUILD_UNIX);
    }
    BuildInfo::new(
        VERSION_MAJOR,
        VERSION_MINOR,
        VERSION_PATCH,
        BUILD_UNIX,
        dirty(),
        COMMIT_SHORT,
    )
    .unwrap_or_else(|| BuildInfo::unknown(VERSION_MAJOR, VERSION_MINOR, VERSION_PATCH, BUILD_UNIX))
}

/// Parses an ASCII decimal into a `u8` at compile time.
///
/// A non-digit or a value beyond `u8` is a compile error, so a version component that does not fit
/// is a build error rather than a silent truncation.
const fn parse_u8(text: &str) -> u8 {
    let bytes = text.as_bytes();
    let mut value = 0u8;
    let mut index = 0;
    while index < bytes.len() {
        let byte = bytes[index];
        assert!(byte.is_ascii_digit(), "a version component must be decimal digits");
        value = value * 10 + (byte - b'0');
        index += 1;
    }
    value
}

/// Parses an ASCII decimal into a `u32` at compile time.
#[allow(clippy::cast_lossless)] // `u32::from(u8)` is not const on this toolchain.
const fn parse_u32(text: &str) -> u32 {
    let bytes = text.as_bytes();
    let mut value = 0u32;
    let mut index = 0;
    while index < bytes.len() {
        let byte = bytes[index];
        assert!(byte.is_ascii_digit(), "the build time must be decimal digits");
        value = value * 10 + (byte - b'0') as u32;
        index += 1;
    }
    value
}
