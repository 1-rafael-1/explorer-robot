# Build identity at compile time: a stamp, not a lookup

The robot firmware, the Bridge firmware and the daemon are built from one
checkout but three workspaces (ADR-0040). When a board misbehaves or a bench run
does not reproduce, the operator has to answer one question first: *which build is
this?* A release tag or a hand-typed version cannot answer it, because every build
in this tree is a source build and a local edit leaves no published trace. The
identity must come from the build itself, must be different for two builds of
identical sources, and must never claim a clean commit for an uncommitted tree.

The answer is a **Build Stamp** compiled into each deployed package: the package's
manual version, the short commit, a dirty flag and the build time. There is no
branch anywhere — not computed, not stored, not shown. The commit is
authoritative, the version is a human label, the dirty bit is what stops an
uncommitted build from claiming the commit, and the build time distinguishes two
dirty builds at the same commit.

**Status:** accepted. The robot, Bridge and daemon build scripts call one shared
`build-support` helper that probes git once and prints `cargo:rustc-env`
directives; the crates read them with `env!`. Dirty state is per deployed package
over an explicit path set. A checkout without git still builds: the commit reads
`unknown`, `COMMIT_UNKNOWN` is set, the tree is reported clean and the build time
is real. The boot log prints version, full commit, dirty flag and build time.
Nothing is stored in flash. The wire and the panel form of the same stamp are
ADR-0063.

**Considered Options**

- **A release tag or a hand-bumped version shown on the panel.** Rejected. It
  names a distribution event, not the binary on the bench; a local edit is
  invisible and two builds of one tag are indistinguishable. The version stays as
  a label beside the commit, not as the identity.
- **The branch name.** Rejected. A branch is a moving pointer: two builds on one
  branch can differ, one commit can be on several branches, and a detached HEAD or
  a no-git copy has none. It also invites the reader to trust a name instead of
  the commit. The commit and the dirty bit already say what was built.
- **A human-set `BUILD_*` environment variable.** Rejected. It is unset on a
  fresh clone and easy to forget; a forgotten value lies silently. The values are
  printed by the build script and supplied by Cargo, so a normal `cargo build`
  cannot omit them.
- **Dirty detection over the whole repository.** Rejected. A dirty `docs/` tree,
  an edited `remote/app`, or a scratch file in an unrelated checkout must not mark
  the robot dirty, or the bit becomes noise and is ignored. Dirty is per deployed
  package over the sources and path dependencies it actually compiles.
- **`git status --untracked-files=no`.** Rejected. A new `.rs` file inside the
  package is a real source change; the path set is the filter, not the untracked
  setting. Untracked files inside the path set count as dirty.
- **A copy of the probe in each `build.rs`.** Rejected. Three copies of the git
  invocation, the dirty-path selection, the formatting and the no-git fallback
  drift; the shared helper makes the three packages agree by construction.
- **Probing git at runtime.** Rejected. A flashed robot has no checkout, and a
  runtime probe would report the build machine's current tree, not the binary's.
  The stamp is fixed when the crate is compiled.
- **A reproducible build time (`SOURCE_DATE_EPOCH`).** Rejected. The build time
  exists to tell two dirty builds apart; honouring a fixed epoch would erase
  exactly that distinction. This is a discriminator, not a reproducibility claim.

**Decision**

*The stamp fields.*

| field | source | why |
|---|---|---|
| manual version | the package's `CARGO_PKG_VERSION` (`major`, `minor`, `patch`) | a human label; each package bumps its own when it changes |
| short commit | the first eight characters of `git rev-parse HEAD` | the identity the panel and the wire carry |
| full commit | `git rev-parse HEAD` | the boot log names the build without a lookup |
| dirty | `git status --porcelain` over the package's path set | stops an uncommitted build from claiming the commit |
| build time | the wall clock, seconds since the Unix epoch | tells two dirty builds at one commit apart |
| branch | — | deliberately absent |

The commit is authoritative and the version is a label. If a version bump is
forgotten, the commit still names the build; if the tree is dirty, the commit
alone would have lied, so the dirty bit is non-negotiable. The full commit stays
in the boot log; the wire and the panel carry the short form (ADR-0063).

*The shared helper and `cargo:rustc-env`.*

`build-support` is a host-only crate with its own workspace, so it can be a path
`[build-dependencies]` entry of the robot, Bridge and daemon workspaces without
belonging to any of them (ADR-0040). Its
[`emit`](../../build-support/src/lib.rs) owns the probe, the dirty-path selection,
the formatting and the no-git fallback. Each package's build script calls it with
its own manifest directory and repository-relative path set:
[`robot/build.rs`](../../robot/build.rs), [`bridge/build.rs`](../../bridge/build.rs)
and [`remote/daemon/build.rs`](../../remote/daemon/build.rs).

`emit` probes git once and prints one directive per value:

| directive | variable | value |
|---|---|---|
| `cargo:rustc-env` | `BUILD_COMMIT` | the eight-character short commit, or `unknown` |
| `cargo:rustc-env` | `BUILD_COMMIT_FULL` | the full commit, or `unknown` |
| `cargo:rustc-env` | `BUILD_DIRTY` | `1` or `0` |
| `cargo:rustc-env` | `BUILD_COMMIT_UNKNOWN` | `1` or `0` |
| `cargo:rustc-env` | `BUILD_UNIX` | seconds since the Unix epoch, decimal |

Cargo supplies those values to the crate's compilation; each crate reads them with
`env!` (for example the robot's `src/build_identity.rs`). This is not a
human-set environment variable: the build script prints the directive and the
compiler bakes the value into the binary.

*Per-package dirty path sets.*

Dirty is per deployed package, from that package's compiled sources and path
dependencies. The repository-relative path sets are exactly:

| package | path set |
|---|---|
| robot (`explorer-robot`) | `robot`, `Cargo.toml`, `Cargo.lock` |
| Bridge (`bridge-firmware`) | `bridge`, `robot/crates/link/link-protocol`, `remote/bridge-net` |
| daemon (`remote-daemon`) | `remote`, `robot/crates/link/link-protocol` |

The robot's set is its own workspace tree plus the root workspace manifest and
lockfile. The Bridge's set is its workspace plus the two shared crates it
compiles in. The daemon's set is the whole `remote` tree — daemon, `bridge-net`,
the stubs, and the embedded app — plus `link-protocol`. A dirty `remote/app` does
not mark the robot; a dirty shared `link-protocol` marks every package that links
it. These path sets are written beside the `rerun-if-changed` lines in each build
script, so the contract sits where the next change looks.

Dirty detection includes untracked files within the path set. `emit` passes the
paths to `git status --porcelain`; the default includes untracked entries and
there is no `--untracked-files=no`. A new `.rs` under the robot source is a real
source change; a scratch file outside the package's paths is not. The path set is
the filter.

If `git status` fails after `git rev-parse HEAD` succeeded, the stamp is reported
dirty: a build that cannot prove it is clean must not claim a clean commit.

*Rerun rules.*

The stamp reruns on everything that changes the answer. `emit` prints
`cargo:rerun-if-changed` for:

- the helper's own `src/` and `Cargo.toml`, so a change to the probe reruns every
  package;
- the package's manifest directory, which covers its build script, sources,
  manifests and crates;
- each repository-relative path in the package's path set;
- `.git/HEAD`, the ref that `git symbolic-ref HEAD` points to, and
  `packed-refs`, each only when it exists.

Watching `HEAD` and its ref is what makes a branch switch with identical sources
rerun the stamp and change the commit. An uncommitted edit inside the path set
changes both the dirty flag and the rerun decision.

*The no-git fallback.*

No git never fails the build. `emit` prints the unknown stamp: the commit is
`unknown`, `COMMIT_UNKNOWN` is set, the dirty flag is clear and the build time is
still the real wall clock. The crate maps that to its unknown `BuildInfo`, the
panel and app render `—` for the commit, and nothing invents a hash. The package
directory is still watched (the repository-relative paths cannot be resolved
without a root), so ordinary source edits rebuild the binary.

*Build time.*

The build time is the wall clock read in the build script, saturating at
`u32::MAX` on the wire (past 2106). `SOURCE_DATE_EPOCH` is not honoured. Its job
is to distinguish two dirty builds of the same commit, not to make a build
reproducible.

*The boot log, not flash.*

The compiled identity is printed once at boot and never stored:

- robot: `explorer-robot v<version> booting... commit=<full commit> dirty=<bool> build_unix_seconds=<n>`;
- Bridge: `bridge build: version=<version> commit=<full commit> dirty=<bool> built_unix=<n>`;
- daemon: `remote-daemon: version=<version> commit=<short commit> dirty=<bool> build_unix=<n>`.

The identity survives a power cycle because it is compiled in. It is not written
to the flash storage region, so erasing calibration data cannot remove it and it
cannot be confused with calibration state. The panel's Firmware page and the app's
System section read the same compiled values (ADR-0063).

**Consequences**

- A build names itself with no network, no tag and no release process. The commit
  is the same fact on the boot log, the panel and the app.
- A branch switch with identical sources changes the commit; an edit inside the
  package's path set sets the dirty bit; a docs-only or unrelated-tree edit does
  not.
- The three packages share one probe, so they cannot drift in formatting or in the
  fallback. A change to the helper reruns all three stamps.
- A build script that shells out to git is a host-only cost, paid once per
  compilation. Cargo caches the result between builds that do not touch the rerun
  set.
- The identity is not a reproducibility mechanism and not an OTA or release
  artifact; the tree still has no packaged binary.
- The per-package path sets are a maintained contract. Adding a path dependency or
  moving a crate means updating the calling build script; the comment beside the
  rerun rules is where to start.

**Note on rendering the missing commit.** The spec's “Identifying the flashed build” story asks a
no-git build to read `unknown`, and the robot boot log prints the literal `unknown`. The panel and
the app render the shared unknown marker (`—` in the model and the app; the panel's ASCII fonts
draw it as a hyphen), following the spec's “unknown values render `—`” rule. The two spellings are
the same state; neither invents a commit.

**References**

- [ADR-0030](0030-link-protocol-envelope.md) — the envelope and the version rule.
- [ADR-0031](0031-link-protocol-payloads.md) — the payload catalogue.
- [ADR-0040](0040-repo-and-build-layout.md) — the three workspaces and the
  path-dependency rule that makes the helper its own workspace.
- [ADR-0050](0050-network-identity.md) — the older network identity; the Build
  Stamp is the firmware identity and does not replace the Device Name.
- [ADR-0063](0063-identity-on-the-wire.md) — the same stamp on the Link Protocol
  and in the App Snapshot.
- [Firmware identity bench and glass pass](../agents/firmware-identity-bench.md) —
  the manual acceptance for the compiled stamps and the per-package dirty cases.

**Amendment (2026-12-06).** The daemon's installed binary is now
`explorer-robot-remote-daemon` (ADR-0039 amendment), and its startup line prints the full commit
as well as the short one:
`explorer-robot-remote-daemon: version=<version> commit=<short commit> full=<full commit> dirty=<bool> build_unix=<n>`.
