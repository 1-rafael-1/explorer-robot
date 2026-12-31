## Agent skills

### Issue tracker

Local markdown — specs and tickets live as files under `.scratch/<feature>/`. When implementing, read the spec and ticket, check off acceptance criteria only after verification, set `Status: resolved` when complete, and append a dated comment. Never cite concrete `.scratch/` paths in persistent files; CI rejects them. See `docs/agents/issue-tracker.md`.

### Triage labels

Default canonical roles: `needs-triage`, `needs-info`, `ready-for-agent`, `ready-for-human`, `wontfix`. See `docs/agents/triage-labels.md`.

### Domain docs

Single-context — `CONTEXT.md` + `docs/adr/` at the repo root. See `docs/agents/domain.md`.

### Code graph

Use the graph for structure and impact questions; do not maintain it. Before any
exploration, planning, design/grilling pass, review or impact question, state your
lookup choice in one line: for structure/impact questions — how pieces fit together,
callers, consumers, dependents, paths between concepts, or a plan/review crossing
seams — name at least one `graphify` query you ran (`explain`, `path`, `affected`) and
verify its leads in source. Grep/direct reads alone are acceptable only for literal
strings, exact occurrences, a known path, or a tiny known surface; state which case
applies. If the graph is missing or a query fails, say so and fall back to source.
Agents do not check graph freshness or refresh it after changes — keeping the graph
current is the repository owner's responsibility, normally after a PR merge. Never
commit `graphify-out/`. Every build includes docs, ADRs and code; there is no
code-only mode. File-listing tools may hide the gitignored `graphify-out/` directory as
empty — query with `graphify` in the terminal. Full workflow: `docs/agents/graphify.md`.

### Versioning

A change to a deployed package bumps its manual package version in the same feature
before the final commit: `robot/Cargo.toml` for `robot/`, `bridge/Cargo.toml` for
`bridge/` (and its compiled path dependencies `robot/crates/link/link-protocol/` and
`remote/bridge-net/`), and `remote/daemon/Cargo.toml` for `remote/`. A wire change also
bumps `link-protocol` under its own wire rule. Details: `docs/agents/versioning.md`.

### Validation

Before completing, run the repository gates relevant to the change from
`docs/components/robot.md` (robot), `bridge/` and `remote/`, and run the full host
suite once at the end. The CI workflow is the command parity reference.

### Motor bench

Hardware-in-the-loop motor testing (auto-start recipe, power/floor caveats, RTT
parsing, and the corrected-divergence harness) is in `docs/agents/motor-bench.md`.
Use it before touching the panel or changing the measurement code.
