#!/usr/bin/env python3
"""Reject concrete ``.scratch/`` paths in persistent files.

``.scratch/`` is a gitignored local workspace: specs, tickets and handoff notes
there are ephemeral and absent from other clones. Committed files must cite
durable docs, ADRs or code instead. Generic convention references (``.scratch/``
and placeholders such as ``.scratch/<feature>/``) remain allowed.

Exit status is non-zero if any tracked or non-ignored untracked text file names
a concrete child path under ``.scratch/``.
"""

from __future__ import annotations

import os
import re
import subprocess
import sys
from pathlib import Path

# `.scratch/` followed by a concrete path character. Placeholders (`<...>`) and
# bare directory references such as ``.scratch/`` are allowed.
CONCRETE_SCRATCH_RE = re.compile(r"\.scratch/[A-Za-z0-9_.-]")


def repo_root() -> Path:
    result = subprocess.run(
        ["git", "rev-parse", "--show-toplevel"],
        check=True,
        capture_output=True,
        text=True,
    )
    return Path(result.stdout.strip())


def candidate_files(root: Path) -> list[str]:
    result = subprocess.run(
        ["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z"],
        cwd=root,
        check=True,
        capture_output=True,
    )
    return sorted(
        rel
        for rel in (os.fsdecode(item) for item in result.stdout.split(b"\0") if item)
        if rel != ".scratch" and not rel.startswith(".scratch/")
    )


def main() -> int:
    root = repo_root()
    offenders: list[tuple[str, int, str]] = []

    for rel in candidate_files(root):
        path = root / rel
        try:
            data = path.read_bytes()
        except OSError:
            continue
        if b"\0" in data:
            continue
        text = data.decode("utf-8", errors="replace")
        for line_number, line in enumerate(text.splitlines(), start=1):
            if CONCRETE_SCRATCH_RE.search(line):
                offenders.append((rel, line_number, line.strip()))

    for rel, line_number, line in offenders:
        print(f"{rel}:{line_number}: concrete .scratch path: {line}")

    if offenders:
        print(f"Concrete .scratch/ references: {len(offenders)}")
        return 1

    print("No concrete .scratch/ references in persistent files.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
