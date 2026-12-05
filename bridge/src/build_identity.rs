//! The build identity compiled into the Bridge firmware.
//!
//! [`build.rs`](../build.rs) probes git through the shared `build-support`
//! helper and emits the values as `cargo:rustc-env` directives; Cargo supplies
//! them to this crate's compilation and the `env!` calls below bake them into
//! the binary. Nothing is read from git at runtime and nothing is written to
//! flash, so the identity survives a power cycle.
//!
//! The commit is authoritative and there is no branch. When the build had no
//! git checkout the commit reads [`UNKNOWN`] and [`commit_unknown`] is true.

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

/// The value reported for the commit when the build had no git checkout.
pub const UNKNOWN: &str = "unknown";

/// The raw dirty flag (`"1"` or `"0"`) emitted by the build script.
const DIRTY_FLAG: &str = env!("BUILD_DIRTY");

/// The raw commit-unknown flag (`"1"` or `"0"`) emitted by the build script.
const COMMIT_UNKNOWN_FLAG: &str = env!("BUILD_COMMIT_UNKNOWN");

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
