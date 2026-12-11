#!/usr/bin/env python3
"""SessionStart hook: inject the newest open self-handoff into the new session's context.

Looks in .superpowers/handoff/*.md (TEMPLATE.md excluded) for files whose front matter
says `status: open`, and returns the newest one as additionalContext. Fails open.
"""
from __future__ import annotations

import json
import re
import sys
import os
from pathlib import Path

HANDOFF_DIR = Path(os.environ.get("CLAUDE_PROJECT_DIR", os.getcwd())) / ".superpowers" / "handoff"
OPEN_RE = re.compile(r"^status:\s*open\b", re.MULTILINE)
MAX_CHARS = 8000


def newest_open() -> Path | None:
    files = [p for p in HANDOFF_DIR.glob("*.md") if p.name != "TEMPLATE.md"]
    opened = [p for p in files if OPEN_RE.search(p.read_text(encoding="utf-8")[:600])]
    return max(opened, key=lambda p: p.stat().st_mtime, default=None)


def main() -> None:
    path = newest_open()
    if path is None:
        return
    body = path.read_text(encoding="utf-8")[:MAX_CHARS]
    context = (f"OPEN SELF-HANDOFF found: {path}\n"
               "Resume from it: verify state with git log / the ledger, continue the next steps, "
               "then set `status: done` in its front matter.\n\n" + body)
    print(json.dumps({"hookSpecificOutput": {"hookEventName": "SessionStart",
                                             "additionalContext": context}}))


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:  # never break session start
        print(f"handoff_inject: skipped ({exc})", file=sys.stderr)
        sys.exit(0)
