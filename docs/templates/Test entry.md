---
tags: [template, testing]
---

# Test entry template

Copy one row into [[testing/Test log]] (table, newest first). Fill every column before drawing conclusions.

| Field | What to write |
|---|---|
| ID | `T-YYYYMMDD-NN`, NN counts tests of that day in time order |
| Date | `YYYY-MM-DD HH:MM` CET, start of the capture (say if inferred) |
| FW version (commit) | From `$GET` (`FWV=`) or the boot line. Add `*` and the base commit for a dirty/dev build |
| FW status | Status of that version after this test (`bench`, `soak`, `floor`, `track`, `broken`), as set in [[testing/Firmware versions]]; never `stable` (owner only) |
| Build | race, bench (UART0 console), usb, or hil |
| Setup | wheels up / floor / idle on the bench; power: battery (voltage) or bench supply; UART: Debug Probe, WiFi; who touched the car |
| Settings changed vs defaults | Only differences from the compile-time defaults (`$CFG`). Say "none known" if unverified |
| Duration | Capture length and running time in seconds |
| Result | Key numbers (counts and rates), not prose |
| Data | Path under `data/bench/` and the analysis script |
| Related | Task `UMB-NN` and ADR links |

Mark facts as [VERIFIED], [ASSUMED] or [UNKNOWN] when the source is not obvious.

Related: [[testing/Test log]], [[testing/Firmware versions]], [[Home]]
