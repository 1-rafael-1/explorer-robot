# Issue tracker: Local Markdown

Issues and specs for this repo live as markdown files in `.scratch/`.

## Conventions

- One feature per directory: `.scratch/<feature-slug>/`
- The spec is `.scratch/<feature-slug>/spec.md`
- Implementation issues are one file per ticket at `.scratch/<feature-slug>/issues/<NN>-<slug>.md`, numbered from `01` — never a single combined tickets file
- Triage state is recorded as a `Status:` line near the top of each issue file (see `triage-labels.md` for the role strings)
- Comments and conversation history append to the bottom of the file under a `## Comments` heading
- Persistent tracked files (docs, ADRs, code comments) must not cite concrete child paths under `.scratch/` — scratch is local and ephemeral. Reference durable docs or ADRs instead; `.github/scripts/check_scratch_refs.py` fails CI on them. Only these agent rules may use the generic `.scratch/<feature-slug>/` convention.

## When implementing tickets

- Read the spec and the ticket in full before starting the slice.
- Check off an acceptance criterion (`- [ ]` -> `- [x]`) only once it is actually
  satisfied and validated.
- Set `Status: resolved` only when every criterion is checked and validation has passed;
  append a dated note under `## Comments` with what changed, validation, and deviations.
- Leave `ready-for-human` tickets open until the human records the manual observations.
- Follow the workflow in `AGENTS.md` for the graph, versioning and validation gates
  before the final commit.

## When a skill says "publish to the issue tracker"

Create a new file under `.scratch/<feature-slug>/` (creating the directory if needed).

## When a skill says "fetch the relevant ticket"

Read the file at the referenced path. The user will normally pass the path or the issue number directly.

## Wayfinding operations

Used by `/wayfinder`. The **map** is a file with one **child** file per ticket.

- **Map**: `.scratch/<effort>/map.md` — the Notes / Decisions-so-far / Fog body.
- **Child ticket**: `.scratch/<effort>/issues/NN-<slug>.md`, numbered from `01`, with the question in the body. A `Type:` line records the ticket type (`research`/`prototype`/`grilling`/`task`); a `Status:` line records `claimed`/`resolved`.
- **Blocking**: a `Blocked by: NN, NN` line near the top. A ticket is unblocked when every file it lists is `resolved`.
- **Frontier**: scan `.scratch/<effort>/issues/` for files that are open, unblocked, and unclaimed; first by number wins.
- **Claim**: set `Status: claimed` and save before any work.
- **Resolve**: append the answer under an `## Answer` heading, set `Status: resolved`, then append a context pointer (gist + link) to the map's Decisions-so-far in `map.md`.
