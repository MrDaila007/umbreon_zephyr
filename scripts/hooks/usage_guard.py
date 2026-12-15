#!/usr/bin/env python3
"""PreToolUse guard: stop dispatching work before Claude/Codex usage limits run out.

Modes (argv[1]):
  dispatch  — for agent-spawning tools (Agent, Workflow, paseo create_agent/...).
              Denies when the target provider's 5h or weekly window is above the
              dispatch threshold.
  any       — for every tool. Denies (except resume-scheduling tools) only when the
              Claude 5h window is above the hard threshold, so the main session
              stops with a margin instead of hitting the wall mid-edit.

Data: `paseo usage --json` (cached in /tmp for CACHE_TTL seconds). Fails open:
any error -> allow, with a stderr note. Thresholds via env:
  USAGE_GUARD_DISPATCH_5H (90), USAGE_GUARD_DISPATCH_WEEK (90), USAGE_GUARD_HARD_5H (90).
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

CACHE = Path("/tmp/claude-usage-guard.json")
CACHE_TTL = 120
DISPATCH_5H = float(os.environ.get("USAGE_GUARD_DISPATCH_5H", 90))
DISPATCH_WEEK = float(os.environ.get("USAGE_GUARD_DISPATCH_WEEK", 90))
HARD_5H = float(os.environ.get("USAGE_GUARD_HARD_5H", 90))
RESUME_TOOLS = {
    "mcp__paseo__create_heartbeat", "mcp__paseo__delete_heartbeat",
    "ScheduleWakeup", "CronCreate", "CronList", "Read", "Edit", "Write", "ToolSearch",
}


def load_usage() -> list[dict]:
    if CACHE.exists() and time.time() - CACHE.stat().st_mtime < CACHE_TTL:
        return json.loads(CACHE.read_text())
    out = subprocess.run(["paseo", "usage", "--json"], capture_output=True,
                         text=True, timeout=10, check=True).stdout
    data = json.loads(out)
    CACHE.write_text(json.dumps(data))
    return data


def windows(data: list[dict], source: str) -> dict[str, dict]:
    for rec in data:
        if rec.get("sourceId") != source:
            continue
        rep = rec.get("report", {})
        if rep.get("status") != "available":
            rep = (rec.get("lastSuccessful") or {}).get("report", {})
        return {w["id"]: w for w in rep.get("windows", [])}
    return {}


def local_time(iso: str | None) -> str:
    try:
        dt = datetime.fromisoformat(str(iso).replace("Z", "+00:00"))
        return dt.astimezone().strftime("%H:%M %d.%m")
    except (ValueError, AttributeError):
        return str(iso)


def over(ws: dict[str, dict], lim_5h: float, lim_week: float) -> str | None:
    hits = []
    w5, ww = ws.get("five_hour"), ws.get("weekly")
    if w5 and w5.get("usedPct", 0) >= lim_5h:
        hits.append(f"5h {w5['usedPct']:.0f}% (reset {local_time(w5.get('resetsAt'))})")
    if ww and ww.get("usedPct", 0) >= lim_week:
        hits.append(f"weekly {ww['usedPct']:.0f}% (reset {local_time(ww.get('resetsAt'))})")
    return ", ".join(hits) or None


def target_provider(tool: str, tin: dict) -> str:
    if tool == "Agent":
        return "codex" if str(tin.get("subagent_type", "")).startswith("codex") else "claude"
    prov = str(tin.get("provider", ""))
    if prov.startswith("codex"):
        return "codex"
    if prov.startswith("claude"):
        return "claude"
    return "both"


def deny(reason: str) -> None:
    print(json.dumps({"hookSpecificOutput": {
        "hookEventName": "PreToolUse",
        "permissionDecision": "deny",
        "permissionDecisionReason": reason,
    }}))
    sys.exit(0)


HANDOFF_DIR = os.path.join(os.environ.get("CLAUDE_PROJECT_DIR", os.getcwd()), ".superpowers", "handoff")
RESUME_HINT = (
    " Do not retry now. Write a self-handoff so you (or a fresh agent) can continue later: "
    f"copy {HANDOFF_DIR}/TEMPLATE.md to {HANDOFF_DIR}/<YYYY-MM-DD_HHMM>-<who>.md and fill it "
    "(status: open; goal, done, in-flight agents/IDs, exact next steps, files, blockers). "
    "A subagent instead puts the handoff into its report file and returns BLOCKED: usage limit. "
    "Then the orchestrator schedules the resume: mcp__paseo__create_heartbeat, cron ~5 min after "
    "the reset time, maxRuns 1, prompt 'usage reset: read the newest open handoff in "
    f"{HANDOFF_DIR} and continue; set its status: done when picked up'. "
    "Alternatively route the work to the other provider if it has headroom.")


WRAPUP_CALLS = int(os.environ.get("USAGE_GUARD_WRAPUP_CALLS", 20))
WRAPUP_DIR = Path("/tmp/claude-usage-guard-wrapup")


def wrapup_count(key: str) -> int:
    """Increment and return how many tool calls this agent made past the threshold."""
    WRAPUP_DIR.mkdir(exist_ok=True)
    f = WRAPUP_DIR / "".join(c if c.isalnum() or c in "-_" else "_" for c in key)
    n = (int(f.read_text()) if f.exists() else 0) + 1
    f.write_text(str(n))
    return n


def warn(text: str) -> None:
    print(json.dumps({"hookSpecificOutput": {
        "hookEventName": "PreToolUse", "additionalContext": text}}))
    sys.exit(0)


def hard_stop(payload: dict, tool: str, hit: str) -> None:
    """Subagents get a small wrap-up budget to finish a nearly-done step; others stop now."""
    if tool in RESUME_TOOLS:
        return
    agent_id = payload.get("agent_id")
    if agent_id:
        n = wrapup_count(f"{payload.get('session_id', '')}-{agent_id}")
        left = WRAPUP_CALLS - n
        if left >= 0:
            if n == 1 or left % 5 == 0:
                warn(f"Usage guard: Claude {hit}. WRAP-UP MODE: {left} tool calls left. Finish the "
                     "current step only if it takes a few actions (tests green, commit), otherwise "
                     "stop now. Before the budget ends: commit work, write the handoff into your "
                     "report file (done / next steps / files), return BLOCKED: usage limit.")
            return
    deny(f"Usage guard (hard stop): Claude {hit}. Stop working with a margin." + RESUME_HINT)


def main() -> None:
    mode = sys.argv[1] if len(sys.argv) > 1 else "dispatch"
    payload = json.load(sys.stdin)
    tool, tin = payload.get("tool_name", ""), payload.get("tool_input") or {}
    data = load_usage()
    if mode == "any":
        hit = over(windows(data, "claude"), HARD_5H, DISPATCH_WEEK)
        if hit:
            hard_stop(payload, tool, hit)
        return
    prov = target_provider(tool, tin)
    for src in (["claude", "codex"] if prov == "both" else [prov]):
        hit = over(windows(data, src), DISPATCH_5H, DISPATCH_WEEK)
        if hit:
            deny(f"Usage guard: {src} {hit} — no new {src} agents." + RESUME_HINT)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:  # fail open: never block work because the guard broke
        print(f"usage_guard: skipped ({exc})", file=sys.stderr)
        sys.exit(0)
