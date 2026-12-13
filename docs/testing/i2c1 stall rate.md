---
tags: [testing, sensors]
created: 2026-12-13
---

# i2c1 stall rate

Question (owner, 2026-12-13): did the ToF I2C1 bus stalls become more frequent, and at which step? Tasks UMB-56, UMB-60. Raw numbers come from the captures listed in [[testing/Test log]]; counts were recomputed with `data/bench/scripts/analyze_physical_tests.py idle` and `data/bench/2026-12-12-passive/analyze.py`.

## Trend table

A stall = one `I2C_REC` / "I2C1 stuck" episode (in pre-fix firmware, a stall that ended in a watchdog reset). Rate per hour = stalls / running time x 3600. 95 % CI is the exact Poisson (Garwood) interval.

| Test | FW (commit) | Conditions | Running time s | Stalls | WDT / POR resets | Rate per h | 95 % CI per h | Mean interval s |
|---|---|---|---|---|---|---|---|---|
| T-20261211-12 | 2.0.18 (`89babd5`) | idle, fresh boot, `$DBG:2`, car moved at times | 862 | 5 | 5 / 0 | 20.9 (lower bound) | 6.8 to 48.7 | 172 |
| T-20261211-13 | UMB-44 r1 dev | idle, fresh boot, `$DBG:2` | 495 | 1 (never recovered) | 0 / 0 | 7.3 | 0.2 to 40.5 | 495 |
| T-20261211-14 | 2.0.18* dev | idle, fresh boot, `$DBG:2` | 892 | 2 | 0 / 1 | 8.1 | 1.0 to 29.2 | 446 |
| T-20261211-15 | 2.0.19 (`e1b8c36`) | idle, fresh boot (uptime < 0.3 h), `$DBG:2` | 895 | 3 | 0 / 0 | 12.1 | 2.5 to 35.3 | 298 |
| T-20261212-01 | 2.0.19 (`e1b8c36`) | idle, uptime 3.9 to 4.4 h, `$DBG` 1, battery at BAT_CUTOFF 6.00 V, car touched | 1803 | 11 | 0 / 0 | 22.0 | 11.0 to 39.3 | 164 |
| All four soaks (-12 to -15) | mixed | | 3144 | 11 | | 12.6 | 6.3 to 22.5 | 286 |

The pre-fix row counts only stalls that reached the watchdog, so it is a lower bound and not comparable with the rest.

Stall start times (uptime s) in the soaks: 26.9, 305.1, 11.5, 459.3, 76.6 | 504.7 | 233.5, 398.7 | 188.2, 316.6, 755.4. In the passive capture (seconds from capture start): 215, 259, 390, 901, 1132, 1208, 1228, 1288, 1309, 1581, 1590.

Firmware history: no `i2c1`-related firmware change exists between `e1b8c36` (2.0.19) and the passive capture, and the passive car still ran 2.0.19 (`$GET`, `FWV=2.0.19 (e1b8c36)`). The only firmware versions with bus-stall data are 2.0.18 and 2.0.19, so the data cannot say "which step" raised the rate: the change is between two captures of the same firmware, not between versions. What did change between them: running time since boot (minutes vs 4 h), `$DBG` level (2 vs 1), NVS settings (MSP 1535, KOP 25, KOM 400, irrelevant at idle), battery state, who touched the car, and the cable, probe and room situation (not recorded).

## Method

- Counts: `$EV:<ms>,I2C_REC` (passive) or `SNS_REC,state=start` (soaks). Duration: running time between first and last CSV row for the soaks, host timestamps for the passive capture.
- Rate comparison: Poisson counts. Exact Poisson CI, and a conditional binomial test for two rates (given n = a + b stalls, a follows Binomial(n, T_a / (T_a + T_b)) under equal rates).
- Correlation checks: stall times against the `BAT_CUTOFF` event and against the two moments the car was handled (uptime ~14795 s and ~14960 s, which are t = 782 s and 947 s of the capture).

## Statistics

| Comparison | Expected | Observed | p (one-sided unless noted) |
|---|---|---|---|
| Passive 1803 s vs soak rate 1/286 s (expected 6.3) | 6.3 | 11 | P(X >= 11) = 0.056 |
| Passive vs the 2.0.19 soak alone (3 in 895 s, expected 6.05) | 6.05 | 11 | 0.045 |
| Two-rate test, passive vs 2.0.19 soak (11 of 14 in the passive share) | 9.3 of 14 expected | 11 | 0.27 |
| Two-rate test, passive vs all soaks (11 of 22) | 8.2 of 22 | 11 | 0.14 |
| Before handling (0 to 782 s: 3 stalls) vs after (960 s on: 7 stalls) | equal rates | 3 vs 7 | two-sided about 0.41 |

Rate 1/164 s has a 95 % CI of 1/327 s to 1/92 s; the older figure 1/286 s lies inside it. The 2.0.19 soak (3 events) has a CI from 1/1440 s to 1/102 s, which contains both. The passive intervals (45, 130, 512, 230, 77, 20, 59, 22, 272, 9 s) have a coefficient of variation of 1.1, about what a Poisson process gives (1.0), so no strong clustering within the capture.

## Correlation with candidate factors

- Battery: `BAT_CUTOFF state=on v=6.00` occurred at t = 91 s and never cleared, so every stall (first at 215 s) happened in the cutoff state. There are 91 s of "before" data (0 stalls, 0.55 expected), which cannot separate the cases. The 6.00 V equals `BLV` exactly, so the reading may be a floor value, a probe/USB-only supply, or a battery at the limit [UNKNOWN]. No voltage was logged in any soak, so low voltage as a cause is neither supported nor excluded.
- Handling: one stall (t = 901 s) lies between the two handling moments (119 s after the first, 46 s before the second), none within 60 s of the first. Window 782 to 960 s is 10 % of the capture and holds 1 stall (1.1 expected): no correlation. The split is 3 stalls in 782 s (1 per 261 s, the old rate) before handling and 7 in 843 s (1 per 120 s) after the last one, which is suggestive but not significant (p about 0.4). Seven of the 11 stalls are in the last 40 % of the capture (1132 s on).
- `rc` of the recovery: 2 of 11 `I2C_REC` lines have `rc=-16` (at 1132 s and 1590 s, both in the late dense part); 9 have `rc=0`. The earlier soaks include `rc=-16` too, so this is not new, but it should be counted.

## Conclusion

The increase is not statistically established. 11 events against an expected 6.3 gives p = 0.056 against the pooled soak rate, and p = 0.27 when the two rates are compared properly, with the CIs overlapping. It is plausible noise, with the strongest candidate for a real difference being the condition of the car at the end of the capture, not a firmware step: the same FW 2.0.19 ran in both captures, and no change since 2.0.19 touches I2C1. Low battery and handling are both confounded with time in the single passive capture and cannot be separated from it. The pre-fix soak cannot be used as a baseline either, since only stalls that reached the watchdog were counted there.

Evidence is thin because the test log has only one capture longer than 15 minutes, and none with a measured battery voltage.

## Next measurement to separate the causes

Same firmware 2.0.19 (`e1b8c36`), bench build, `scripts/passive_capture.py` (no `$DBG`), car untouched, two captures of 30 min each, same room and cable:

1. Full battery (voltage read by `$BAT` at start and end; start only if no BAT_CUTOFF).
2. Bench supply at 7.9 V (or the same battery charged), same duration.

Both under the same uptime (reboot before each, so start uptime is also equal) and log `$BAT` every minute. A third run with the battery near cutoff would then show a dose-response. With about 6 stalls expected per 30 min, differences below a factor of 2 are not detectable per run; run each twice or stretch to 60 min to keep the 95 % CI inside a factor of 2. Add each as an entry to [[testing/Test log]] before analysing. Tooling idea (code change, not done): log `$BAT` in the passive stream; the capture had no voltage samples.

Related: [[testing/Test log]], [[decisions/ADR-004 Stuck ToF I2C bus recovery]], [[robot/Physical tests]], [[Open questions]]
