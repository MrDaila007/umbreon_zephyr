---
tags: [decision, process]
date: 2026-12-11
status: accepted
decided_by: user
---

# ADR-001: Documentation and working process

## Context

Work on the car spans firmware, the ESP8266 bridge, bench and floor tests. Results were scattered over chat, Paseo comments, and local `tasks/` files. The owner asked to run the project with the `kb-orchestrated-dev` skill.

## Decisions

1. Documentation is an Obsidian vault in `docs/`. Every step goes into the journal `docs/journal/`. The vault is written in English.
2. Existing documents stay where they are (`docs/hardware.md`, `docs/wifi-protocol.md`, …), because `README.md` and `AGENTS.md` link to them. [[Home]] maps them.
3. `AGENTS.md` (C++/embedded accelerator policy) still applies: living specs in `specs/`, task state in `tasks/TASK-NNN/` (local), `DOD.md` before completion. The journal records steps; it does not replace those files.
4. The project knowledge graph is graphify (`graphify-out/`).
5. Branches: work happens on feature branches; `main` is untouched and nothing is pushed unless the owner asks. Every verified step is committed.
6. The main session orchestrates. Sonnet subagents implement; Haiku and Sonnet subagents review in parallel; the main session briefs, verifies and accepts.
7. Tasks live on the Paseo Tasks board (project `UMB`). Real tasks are created, not proposals.
8. File deletion goes to the Trash only (`gio trash`).
9. Hardware safety: flashing, resets and motor tests need the owner's scope. Motor tests run with wheels up, or on the floor with the owner present. `/dev/ttyUSB0` (owner's Meshtastic) is never touched.

## Alternatives and cost

- Open the repo root as the vault: Obsidian would index build dirs, the ESP SDK and worktrees.
- Move existing docs into vault folders: breaks links in `README.md` and `AGENTS.md` for little gain.

Related: [[Home]]
