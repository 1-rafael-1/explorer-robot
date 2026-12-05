//! Host-only build helper shared by the robot, Bridge and daemon build scripts.
//!
//! Each deployed package's `build.rs` calls [`emit`] with its own manifest
//! directory and the repository-relative paths that make up its dirty path set.
//! [`emit`] probes git once, prints the `cargo:rustc-env` directives the crate
//! reads with `env!`, and prints the `cargo:rerun-if-changed` rules that keep the
//! stamp fresh.
//!
//! The crate is its own workspace so it can be a path `[build-dependencies]`
//! entry of the robot, Bridge and daemon workspaces without belonging to any of
//! them (ADR-0040).
//!
//! There is no branch anywhere: the commit is authoritative. A checkout without
//! git still builds: the commit becomes [`UNKNOWN`], the commit-unknown flag is
//! set, the tree is reported clean and the build time is real.

#![forbid(unsafe_code)]

use std::{
    path::{Path, PathBuf},
    process::Command,
    time::{SystemTime, UNIX_EPOCH},
};

/// Environment variable holding the eight-character short commit.
pub const ENV_COMMIT_SHORT: &str = "BUILD_COMMIT";
/// Environment variable holding the full commit.
pub const ENV_COMMIT_FULL: &str = "BUILD_COMMIT_FULL";
/// Environment variable holding the dirty flag (`"1"` or `"0"`).
pub const ENV_DIRTY: &str = "BUILD_DIRTY";
/// Environment variable holding the commit-unknown flag (`"1"` or `"0"`).
pub const ENV_COMMIT_UNKNOWN: &str = "BUILD_COMMIT_UNKNOWN";
/// Environment variable holding the build time as Unix seconds.
pub const ENV_BUILD_UNIX: &str = "BUILD_UNIX";

/// The value reported for the commit when git is not available.
pub const UNKNOWN: &str = "unknown";

/// Number of hexadecimal characters in the short commit.
const SHORT_LEN: usize = 8;

/// The identity probed from one package's git state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Stamp {
    /// The eight-character short commit, or [`UNKNOWN`].
    pub commit_short: String,
    /// The full commit, or [`UNKNOWN`].
    pub commit_full: String,
    /// Whether the package's path set had tracked or untracked changes.
    pub dirty: bool,
    /// Whether the commit is [`UNKNOWN`] because git was unavailable.
    pub commit_unknown: bool,
    /// The wall-clock build time in seconds since the Unix epoch.
    pub build_unix: u32,
}

/// Returns the first [`SHORT_LEN`] characters of a commit.
///
/// A shorter value (including [`UNKNOWN`]) is returned unchanged, so this never
/// invents or pads a commit.
#[must_use]
pub fn short_commit(full: &str) -> String {
    full.chars().take(SHORT_LEN).collect()
}

/// Renders a boolean as the `"1"`/`"0"` flag the crate reads.
#[must_use]
pub const fn flag(value: bool) -> &'static str {
    if value { "1" } else { "0" }
}

/// Whether `git status --porcelain` output describes any change.
#[must_use]
pub fn is_dirty(status: &str) -> bool {
    !status.trim().is_empty()
}

/// The current wall-clock time as seconds since the Unix epoch.
///
/// Values beyond 2106 saturate rather than wrap; the build time is a
/// discriminator for dirty builds, not a reproducibility claim.
#[must_use]
pub fn unix_seconds() -> u32 {
    let seconds = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |elapsed| elapsed.as_secs());
    u32::try_from(seconds).unwrap_or(u32::MAX)
}

/// The no-git stamp: an unknown commit, a clean tree and a real build time.
#[must_use]
pub fn unknown_stamp(build_unix: u32) -> Stamp {
    Stamp {
        commit_short: UNKNOWN.to_string(),
        commit_full: UNKNOWN.to_string(),
        dirty: false,
        commit_unknown: true,
        build_unix,
    }
}

/// The `cargo:rustc-env` directives for a stamp, one per line without a newline.
#[must_use]
pub fn env_directives(stamp: &Stamp) -> Vec<String> {
    vec![
        format!("cargo:rustc-env={ENV_COMMIT_SHORT}={}", stamp.commit_short),
        format!("cargo:rustc-env={ENV_COMMIT_FULL}={}", stamp.commit_full),
        format!("cargo:rustc-env={ENV_DIRTY}={}", flag(stamp.dirty)),
        format!("cargo:rustc-env={ENV_COMMIT_UNKNOWN}={}", flag(stamp.commit_unknown)),
        format!("cargo:rustc-env={ENV_BUILD_UNIX}={}", stamp.build_unix),
    ]
}

/// Resolves the git repository root that contains `manifest_dir`, if any.
#[must_use]
pub fn repo_root(manifest_dir: &Path) -> Option<PathBuf> {
    git_path_output(manifest_dir, &["rev-parse", "--show-toplevel"]).map(PathBuf::from)
}

/// Probes the repository at `root` and returns its stamp.
///
/// `repo_paths` are repository-relative paths that make up the package's dirty
/// path set; they are passed to `git status --porcelain`, so an untracked file
/// inside one of them counts as dirty (the default does not pass
/// `--untracked-files=no`). Any git failure yields [`unknown_stamp`]; the build
/// never fails.
#[must_use]
pub fn probe(root: &Path, repo_paths: &[&str], build_unix: u32) -> Stamp {
    let Some(commit_full) = git_output(root, &["rev-parse", "HEAD"]) else {
        return unknown_stamp(build_unix);
    };
    if commit_full.is_empty() {
        return unknown_stamp(build_unix);
    }

    let mut status_args = vec!["status", "--porcelain", "--"];
    status_args.extend_from_slice(repo_paths);
    // If `status` fails after `rev-parse` succeeded, report dirty: a build that
    // cannot prove it is clean must not claim a clean commit.
    let dirty = git_output(root, &status_args).is_none_or(|status| is_dirty(&status));

    Stamp {
        commit_short: short_commit(&commit_full),
        commit_full,
        dirty,
        commit_unknown: false,
        build_unix,
    }
}

/// Probes git and prints the identity and rerun directives for a package.
///
/// `manifest_dir` is the package's `CARGO_MANIFEST_DIR`. `repo_paths` are
/// repository-relative paths: the package's own sources and manifests plus any
/// shared path dependencies and the workspace manifest/lockfile that affect the
/// binary. The helper also watches its own source, the package directory,
/// `.git/HEAD` and the ref it points to, so a branch switch with identical
/// sources reruns the stamp.
///
/// Without git it prints the unknown stamp and still watches the package
/// directory, so ordinary source edits rebuild the binary.
pub fn emit(manifest_dir: &Path, repo_paths: &[&str]) {
    let build_unix = unix_seconds();
    let root = repo_root(manifest_dir);
    let stamp = root
        .as_deref()
        .map_or_else(|| unknown_stamp(build_unix), |root| probe(root, repo_paths, build_unix));

    for directive in env_directives(&stamp) {
        println!("{directive}");
    }

    // The package tree covers its build script, sources, manifests and crates;
    // the helper's own source must rerun the stamp when the probe changes.
    let helper_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    emit_rerun(&helper_dir.join("src"));
    emit_rerun(&helper_dir.join("Cargo.toml"));
    emit_rerun(manifest_dir);

    let Some(root) = root.as_deref() else {
        // Without a repository root the repository-relative paths cannot be
        // resolved; the package directory above is the only safe rerun rule.
        return;
    };

    // Dirty path set for this package, as given by the build script. Keeping
    // these beside the rerun rules is the contract: a file inside this set
    // changes both the dirty flag and the rerun decision.
    for path in repo_paths {
        emit_rerun(&root.join(path));
    }

    if let Some(head) = git_path(root, "HEAD") {
        emit_rerun_if_exists(&head);
    }
    if let Some(reference) = git_output(root, &["symbolic-ref", "-q", "HEAD"])
        && let Some(ref_path) = git_path(root, &reference)
    {
        emit_rerun_if_exists(&ref_path);
    }
    if let Some(packed_refs) = git_path(root, "packed-refs") {
        emit_rerun_if_exists(&packed_refs);
    }
}

/// Runs `git -C dir` and returns trimmed stdout on success.
fn git_output(dir: &Path, args: &[&str]) -> Option<String> {
    let output = Command::new("git").arg("-C").arg(dir).args(args).output().ok()?;
    if !output.status.success() {
        return None;
    }
    String::from_utf8(output.stdout)
        .ok()
        .map(|text| text.trim().to_string())
}

/// Runs `git -C dir` and returns a non-empty trimmed line.
fn git_path_output(dir: &Path, args: &[&str]) -> Option<String> {
    let text = git_output(dir, args)?;
    if text.is_empty() { None } else { Some(text) }
}

/// Resolves `<git-dir>/name`, joining a relative result to the repository root.
fn git_path(root: &Path, name: &str) -> Option<PathBuf> {
    let path = PathBuf::from(git_path_output(root, &["rev-parse", "--git-path", name])?);
    Some(if path.is_absolute() { path } else { root.join(path) })
}

/// Prints a `cargo:rerun-if-changed` directive for `path`.
fn emit_rerun(path: &Path) {
    println!("cargo:rerun-if-changed={}", path.display());
}

/// Prints a `cargo:rerun-if-changed` directive only when `path` exists.
fn emit_rerun_if_exists(path: &Path) {
    if path.exists() {
        emit_rerun(path);
    }
}

#[cfg(test)]
/// Host tests for the pure formatting, the no-git fallback and the probe.
mod tests {
    use super::*;

    /// The short form is the first eight characters of a full commit.
    #[test]
    fn short_commit_takes_eight_characters() {
        let full = "5b9555ae0123456789abcdef0123456789abcdef";
        assert_eq!(short_commit(full), "5b9555ae");
    }

    /// A value shorter than eight characters is never padded or invented.
    #[test]
    fn short_commit_keeps_short_values_intact() {
        assert_eq!(short_commit(UNKNOWN), UNKNOWN);
        assert_eq!(short_commit("abc"), "abc");
    }

    /// Booleans render as the `1`/`0` env-var flags.
    #[test]
    fn flag_renders_one_and_zero() {
        assert_eq!(flag(true), "1");
        assert_eq!(flag(false), "0");
    }

    /// Any non-blank porcelain line, tracked or untracked, is dirty.
    #[test]
    fn dirty_status_detects_changes() {
        assert!(!is_dirty(""));
        assert!(!is_dirty("  \n "));
        assert!(is_dirty(" M robot/src/main.rs\n"));
        assert!(is_dirty("?? robot/src/new.rs\n"));
    }

    /// The no-git stamp is clean, unknown and keeps its real build time.
    #[test]
    fn unknown_stamp_is_clean_and_marked() {
        let stamp = unknown_stamp(1_700_000_000);
        assert_eq!(stamp.commit_short, UNKNOWN);
        assert_eq!(stamp.commit_full, UNKNOWN);
        assert!(!stamp.dirty);
        assert!(stamp.commit_unknown);
        assert_eq!(stamp.build_unix, 1_700_000_000);
    }

    /// A known stamp renders every `cargo:rustc-env` directive.
    #[test]
    fn env_directives_render_known_stamp() {
        let stamp = Stamp {
            commit_short: "5b9555ae".to_string(),
            commit_full: "5b9555ae0123456789abcdef0123456789abcdef".to_string(),
            dirty: true,
            commit_unknown: false,
            build_unix: 1_700_000_000,
        };
        assert_eq!(
            env_directives(&stamp),
            vec![
                "cargo:rustc-env=BUILD_COMMIT=5b9555ae",
                "cargo:rustc-env=BUILD_COMMIT_FULL=5b9555ae0123456789abcdef0123456789abcdef",
                "cargo:rustc-env=BUILD_DIRTY=1",
                "cargo:rustc-env=BUILD_COMMIT_UNKNOWN=0",
                "cargo:rustc-env=BUILD_UNIX=1700000000",
            ]
        );
    }

    /// The unknown stamp renders `unknown` and the commit-unknown flag.
    #[test]
    fn env_directives_render_unknown_stamp() {
        let directives = env_directives(&unknown_stamp(42));
        assert_eq!(
            directives,
            vec![
                "cargo:rustc-env=BUILD_COMMIT=unknown",
                "cargo:rustc-env=BUILD_COMMIT_FULL=unknown",
                "cargo:rustc-env=BUILD_DIRTY=0",
                "cargo:rustc-env=BUILD_COMMIT_UNKNOWN=1",
                "cargo:rustc-env=BUILD_UNIX=42",
            ]
        );
    }

    /// A path outside a git repository yields the no-git fallback.
    #[test]
    fn probe_outside_a_repository_uses_the_fallback() {
        let scratch = std::env::temp_dir().join(format!(
            "build-support-no-git-{}-{}",
            std::process::id(),
            unix_seconds()
        ));
        assert!(
            std::fs::create_dir_all(&scratch).is_ok(),
            "create the scratch directory"
        );

        let stamp = probe(&scratch, &["robot"], 1_700_000_000);
        std::fs::remove_dir_all(&scratch).ok();

        assert_eq!(stamp, unknown_stamp(1_700_000_000));
    }

    /// A path outside a git repository has no repository root.
    #[test]
    fn repo_root_outside_a_repository_is_none() {
        let scratch = std::env::temp_dir().join(format!(
            "build-support-no-root-{}-{}",
            std::process::id(),
            unix_seconds()
        ));
        assert!(
            std::fs::create_dir_all(&scratch).is_ok(),
            "create the scratch directory"
        );

        let root = repo_root(&scratch);
        std::fs::remove_dir_all(&scratch).ok();

        assert!(root.is_none());
    }

    /// The build time is a real wall-clock value.
    #[test]
    fn unix_seconds_is_nonzero() {
        assert!(unix_seconds() > 0);
    }
}
