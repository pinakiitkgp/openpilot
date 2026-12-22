# CR-V gas learner full-route REPLAY (open loop)

Evidence label: replay only. Learner: CivicGasLearner(CRV_CALIB) from worktree crv-gas (113050a42f), pitch_bias overridden by dataclasses.replace. Logged gas comes from the OLD (legacy) learner on the car, so "replay vs logged" measures how differently the new learner would have commanded, not error vs truth.

## Sanity check (PASS)
Route 0000008e, 967.45-992 s, bias 0.021, start 1.0, reproduced with this pipeline (rlog re-extraction): applied factor 1.00..1.06, raw 0.99..1.11, replay gas 177..1560, logged 148..1600. Identical to replay_crv_calib.py output (also f0 start: 0.60..0.67, gas 136..1151).

## Fetched
Konik rlogs fetched: 0000008e segs 3-20 (3-15,17-19 new; 16,20 were present; 21 present locally), 0000008f segs 2-17. Selected from qlog carControl longControlState=='pid' (0000008e segs 4-19, 0000008f segs 3-16, +1 margin each side). Stored under ~/oprad-aaron-route/data. Per-segment extraction cache: scratchpad/replay/cache.

## Method notes
- Per-frame logic = run_new() of replay_crv_calib.py. Inputs: logged ACCEL_COMMAND (0x1DF) accel + gas, carState, carControl pitch/longControlState.
- Rate limit initial state: at each stretch start `last` = logged gas of first frame (reference used 0); the sanity run used the reference 0.
- State (gasfactor, windfactor) carried across stretches within a route; pass "f0" starts at factor inferred from first frame with logged gas>100 and force>0.3 of the first stretch (inferred values can be far below 1, e.g. 0.286, 0.097 in the reference window; learner clamps to 0.6); pass "1.0" starts at 1.0.
- MAE/p95 over frames with logged gas>0 (logged -30000 sentinel frames excluded). Logged gas is from the OLD legacy learner: this measures how differently the new learner would command, not error vs truth.
- Stretch time axis is seconds from the pickle t0 used in earlier replays (min logMonoTime in qlog extract).
- Stretches break at >2 s non-'pid' gaps; only 3 stretches on 8e and 2 on 8f because long control rarely dropped >2 s.

## UNRESOLVED
- Replay is open loop: the new factor does not feed back into logged accel/aEgo, so learning dynamics are only indicative.
- Why the factor sits at the 0.6 floor for most of route 8f (and the second half of 8e) is not diagnosed: legacy-start-independent, i.e. the learner wants to go lower than the hard clamp. Whether that is real (CR-V needs a smaller factor) or a replay artifact (e.g. legacy gas path's different force) is unproven.
- Nothing here is a safety claim; evidence = replay only.

## Route 0000008e--21320f26a9
rlog segments replayed: 3-21 (19 files, all fetched/present); engaged stretches (>=10 s, gap split 2 s): 3. Pass f0 start factor inferred = 0.286 (learner clamps to >=0.6) at first stretch; second pass starts at 1.0. Clamp frames counted with tolerance 1e-3 on the applied factor (raw in parentheses in stretch tables). Stretch list (s): 253-918, 967-1024, 1029-1179

### Route-level summary
| pass | bias | final factor | factor min..max | clamp frames 0.6 / 1.6 | MAE vs logged | p95 | max replay gas | frames | in-deadband share | worst diff (t, replay, logged) |
|---|---|---|---|---|---|---|---|---|---|---|
| f0 | 0.0 | 0.801 | 0.60..0.90 | 50 / 0 | 103 | 189 | 1164 | 43553 | 0.42 | 979s, 1112, 271 |
| f0 | 0.013 | 0.707 | 0.60..0.89 | 1005 / 0 | 99 | 189 | 1151 | 43553 | 0.84 | 979s, 1122, 271 |
| f0 | 0.021 | 0.660 | 0.60..0.89 | 1030 / 0 | 102 | 190 | 1178 | 43553 | 0.88 | 979s, 1150, 271 |
| 1.0 | 0.0 | 0.801 | 0.60..1.01 | 0 / 0 | 155 | 266 | 1208 | 43553 | 0.42 | 979s, 1142, 271 |
| 1.0 | 0.013 | 0.707 | 0.60..1.01 | 0 / 0 | 142 | 258 | 1151 | 43553 | 0.84 | 979s, 1122, 271 |
| 1.0 | 0.021 | 0.660 | 0.60..1.01 | 0 / 0 | 151 | 273 | 1178 | 43553 | 0.88 | 979s, 1150, 271 |

### Stretches, pass=f0 bias=0.0
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 253 | 665 | 0.3-31.3 | 0.37 | 0.60 / 0.69 / 0.63 | 50/0 (3533/0) | 96 | 164 | 1113 |
| 1 | 967 | 56 | 3.7-20.5 | 0.31 | 0.63 / 0.65 / 0.65 | 0/0 (0/0) | 212 | 615 | 1137 |
| 2 | 1029 | 150 | 4.2-20.6 | 0.69 | 0.60 / 0.90 / 0.80 | 0/0 (823/0) | 104 | 308 | 1164 |

### Stretches, pass=f0 bias=0.013
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 253 | 665 | 0.3-31.3 | 0.86 | 0.60 / 0.70 / 0.60 | 1005/0 (5739/0) | 91 | 153 | 1115 |
| 1 | 967 | 56 | 3.7-20.5 | 0.64 | 0.60 / 0.71 / 0.67 | 0/0 (280/0) | 216 | 612 | 1151 |
| 2 | 1029 | 150 | 4.2-20.6 | 0.81 | 0.67 / 0.89 / 0.71 | 0/0 (42/0) | 101 | 274 | 1115 |

### Stretches, pass=f0 bias=0.021
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 253 | 665 | 0.3-31.3 | 0.92 | 0.60 / 0.76 / 0.67 | 1030/0 (5169/0) | 94 | 157 | 1165 |
| 1 | 967 | 56 | 3.7-20.5 | 0.73 | 0.63 / 0.71 / 0.65 | 0/0 (55/0) | 218 | 601 | 1178 |
| 2 | 1029 | 150 | 4.2-20.6 | 0.76 | 0.65 / 0.89 / 0.66 | 0/0 (77/0) | 100 | 272 | 1115 |

### Stretches, pass=1.0 bias=0.0
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 253 | 665 | 0.3-31.3 | 0.37 | 0.66 / 1.01 / 0.66 | 0/0 (0/0) | 158 | 256 | 1208 |
| 1 | 967 | 56 | 3.7-20.5 | 0.31 | 0.66 / 0.69 / 0.68 | 0/0 (0/0) | 216 | 593 | 1168 |
| 2 | 1029 | 150 | 4.2-20.6 | 0.69 | 0.60 / 0.90 / 0.80 | 0/0 (804/0) | 104 | 308 | 1164 |

### Stretches, pass=1.0 bias=0.013
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 253 | 665 | 0.3-31.3 | 0.86 | 0.60 / 1.01 / 0.60 | 0/0 (1033/0) | 144 | 246 | 1115 |
| 1 | 967 | 56 | 3.7-20.5 | 0.64 | 0.60 / 0.71 / 0.67 | 0/0 (280/0) | 216 | 612 | 1151 |
| 2 | 1029 | 150 | 4.2-20.6 | 0.81 | 0.67 / 0.89 / 0.71 | 0/0 (42/0) | 101 | 274 | 1115 |

### Stretches, pass=1.0 bias=0.021
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 253 | 665 | 0.3-31.3 | 0.92 | 0.60 / 1.01 / 0.67 | 0/0 (392/0) | 154 | 264 | 1167 |
| 1 | 967 | 56 | 3.7-20.5 | 0.73 | 0.63 / 0.71 / 0.65 | 0/0 (55/0) | 218 | 601 | 1178 |
| 2 | 1029 | 150 | 4.2-20.6 | 0.76 | 0.65 / 0.89 / 0.66 | 0/0 (77/0) | 100 | 272 | 1115 |
## Route 0000008f--81a2c21f45
rlog segments replayed: 2-17 (16 files, all fetched/present); engaged stretches (>=10 s, gap split 2 s): 2. Pass f0 start factor inferred = 0.329 (learner clamps to >=0.6) at first stretch; second pass starts at 1.0. Clamp frames counted with tolerance 1e-3 on the applied factor (raw in parentheses in stretch tables). Stretch list (s): 220-353, 359-1015

### Route-level summary
| pass | bias | final factor | factor min..max | clamp frames 0.6 / 1.6 | MAE vs logged | p95 | max replay gas | frames | in-deadband share | worst diff (t, replay, logged) |
|---|---|---|---|---|---|---|---|---|---|---|
| f0 | 0.0 | 0.605 | 0.60..0.64 | 3464 / 0 | 82 | 142 | 704 | 39410 | 0.51 | 319s, 287, 58 |
| f0 | 0.013 | 0.601 | 0.60..0.74 | 2972 / 0 | 82 | 168 | 727 | 39410 | 0.88 | 319s, 305, 58 |
| f0 | 0.021 | 0.601 | 0.60..0.68 | 2087 / 0 | 79 | 151 | 712 | 39410 | 0.92 | 319s, 288, 58 |
| 1.0 | 0.0 | 0.605 | 0.60..1.00 | 1188 / 0 | 117 | 265 | 977 | 39410 | 0.51 | 227s, 973, 537 |
| 1.0 | 0.013 | 0.601 | 0.60..1.13 | 2280 / 0 | 111 | 308 | 1000 | 39410 | 0.88 | 227s, 996, 537 |
| 1.0 | 0.021 | 0.601 | 0.60..1.03 | 1436 / 0 | 103 | 270 | 981 | 39410 | 0.92 | 227s, 977, 537 |

### Stretches, pass=f0 bias=0.0
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 220 | 133 | 23.3-31.2 | 0.21 | 0.60 / 0.61 / 0.61 | 598/0 (1102/0) | 105 | 145 | 704 |
| 1 | 359 | 656 | 21.1-35.0 | 0.57 | 0.60 / 0.64 / 0.60 | 2866/0 (7975/0) | 77 | 142 | 624 |

### Stretches, pass=f0 bias=0.013
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 220 | 133 | 23.3-31.2 | 0.87 | 0.60 / 0.74 / 0.61 | 35/0 (696/0) | 131 | 184 | 727 |
| 1 | 359 | 656 | 21.1-35.0 | 0.88 | 0.60 / 0.66 / 0.60 | 2937/0 (10686/0) | 72 | 135 | 624 |

### Stretches, pass=f0 bias=0.021
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 220 | 133 | 23.3-31.2 | 0.91 | 0.60 / 0.68 / 0.61 | 35/0 (1018/0) | 113 | 158 | 712 |
| 1 | 359 | 656 | 21.1-35.0 | 0.93 | 0.60 / 0.66 / 0.60 | 2052/0 (10102/0) | 72 | 134 | 623 |

### Stretches, pass=1.0 bias=0.0
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 220 | 133 | 23.3-31.2 | 0.21 | 0.89 / 1.00 / 0.89 | 0/0 (0/0) | 230 | 325 | 977 |
| 1 | 359 | 656 | 21.1-35.0 | 0.57 | 0.60 / 0.89 / 0.60 | 1188/0 (3435/0) | 93 | 192 | 624 |

### Stretches, pass=1.0 bias=0.013
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 220 | 133 | 23.3-31.2 | 0.87 | 0.93 / 1.13 / 0.93 | 0/0 (0/0) | 262 | 379 | 1000 |
| 1 | 359 | 656 | 21.1-35.0 | 0.88 | 0.60 / 0.94 / 0.60 | 2280/0 (8004/0) | 79 | 174 | 624 |

### Stretches, pass=1.0 bias=0.021
| # | t0 s | dur s | v m/s | deadband share | factor min / max / end | clamp lo/hi (raw lo/hi) | MAE | p95 | max gas |
|---|---|---|---|---|---|---|---|---|---|
| 0 | 220 | 133 | 23.3-31.2 | 0.91 | 0.84 / 1.03 / 0.84 | 0/0 (0/0) | 227 | 319 | 981 |
| 1 | 359 | 656 | 21.1-35.0 | 0.93 | 0.60 / 0.85 / 0.60 | 1436/0 (8173/0) | 76 | 162 | 623 |

## Floor sweep and decision (2026-12-11)

Replay only, seeded near the logged factor. A 0.3 gas-factor floor lowered MAE 102→54 (8e) and 79→42 (8f), and bias went from +87 to −4 and from +78 to −10. 8f sits on 0.3 about 5% of the time. From a 1.0 start the gain is small, because the 150 s learn speed is slow. soft_lo had no material effect.

Owner's call: the CR-V gas floor is 0.3 (`CRV_CALIB.gas_hard_lo`) and a fresh or version-reset learner starts at 0.6 (`start_gasfactor`; was 0.3, raised 2026-12-11 after an owner reported a weak first launch). The Civic stays at 0.6 / 1.0 until its full-route replay is reviewed. The wind factor keeps the 0.6 floor.

- UNRESOLVED: whether the CR-V gas table is about 3× too large. The low factor may be compensating for the table.
- Risk: a 0.3 floor allows a 70% gas cut, so the car may get too little gas on a hill until the learner climbs back up.
