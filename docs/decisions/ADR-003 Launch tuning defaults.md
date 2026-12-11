---
tags: [decision, control, tuning]
date: 2026-12-11
status: accepted
decided_by: user
---

# ADR-003: Launch tuning defaults MSP 1535, KOP 25, KOM 400

## Context

On the floor the car overshot low speed targets at launch (`UMB-40`). The launch windup cap (`89babd5`) helped only partly. The remaining overshoot comes from the plant:
- the first tachometer pulse arrives 1.2–2.0 s after start, because one pulse is about 94 mm of travel (2 pulses per wheel turn, 60 mm wheel);
- the car breaks away near 1565 µs, but once rolling 1537–1550 µs already gives 0.5–0.7 m/s.

## Decisions

1. Compile-time defaults in `shared/settings_params.def`: MSP (feed-forward floor) 1535 µs, KOP (start kick) 25 %, KOM (kick duration) 400 ms. Commit `6295983`, FW 2.0.20.
2. The test car already has the same values saved in NVS (verified after a power cycle).

## Evidence (floor, FW 2.0.19, owner present)

| Target | MSP 1550 / KOP 18 / KOM 300 | MSP 1535 / KOP 25 / KOM 400 |
|---|---|---|
| 0.3 m/s | peak 0.60 | peak 0.46 |
| 0.5 m/s | peak 0.71 | 0.49–0.52, no overshoot |
| 0.8 m/s | not measured | not measured (runs too short) |

Runs were 1.9–3 s long, so settling is only partly seen **[estimate]**. Log files are in `/tmp/umb-bench/floor*_s0*.txt` (not kept in the repo).

## Alternatives and cost

- Drop the drive straight to the running level at the first pulse (code change): not tried yet.
- Keep the old defaults: 40 % overshoot at 0.5 m/s.
- The real fix for low speeds is more tachometer resolution: see [[Open questions]].

Related: [[Home]], [[control-algorithm]], [[tuning-guide]], [[journal/2026-12-11]]
