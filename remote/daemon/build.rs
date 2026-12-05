//! Stamps the daemon's build identity into the binary (ADR-0062).
//!
//! [`build_support::emit`] probes git once and prints the `cargo:rustc-env` directives the crate
//! reads with `env!`, plus the `cargo:rerun-if-changed` rules that keep the stamp fresh.

use std::path::Path;

fn main() {
    // Compile the build identity into the binary and keep it fresh. The dirty
    // path set is the whole remote workspace (`remote`, which covers the daemon,
    // `bridge-net`, the stubs and the embedded app), the shared `link-protocol`
    // path dependency, and the shared `build-support` helper whose probe produces
    // the stamp. A change anywhere in this set flips the dirty flag and reruns the
    // stamp; a dirty robot-only path outside `link-protocol` does not, while a
    // dirty `link-protocol` or `build-support` marks the daemon dirty. The helper
    // also watches its own source, `.git/HEAD` and the ref HEAD points to, so a
    // branch switch with identical sources reruns the stamp.
    build_support::emit(
        Path::new(env!("CARGO_MANIFEST_DIR")),
        &["remote", "build-support", "robot/crates/link/link-protocol"],
    );
}
