# Honda fuel economy from CAN (2019 Civic Sport)

Log evidence only (Konik rlogs 2026-10-30..12-13, PT bus = src 1). Replay of recorded drives; nothing here was run on the car.
Dongle id masked as `<D>`.

## The signal

- `0x324` (CRUISE), bytes 2-3 big-endian = `TRIP_FUEL_CONSUMED`. 10 Hz, PT bus only.
- Starts near 0 at trip start and rises in bursts (about 56% of frames step up). It is a 16-bit field, so it wraps at 65536 counts: about 1.8 gal, about 55 mi at 30 mpg. Whether any logged drive wrapped was not re-checked after the audit (the two drives below reach about 10k counts), so "no wrap" is not claimed. `fuel_mpg.py` handles a wrap (step = new + 65536 - previous) and a reset to a low value (step = new value), and reports them as "wraps/resets".
- Fuel-cut looks real: the rate is exactly 0 for 142 s (route 166) and 92 s (route 167) of windows with rpm > 600 at about 56 kph (decel fuel cut). Peaks 20-26 counts/s on acceleration.
- Odd: the counter keeps rising at speed 0 with `0x158` rpm = 0 (3.9 counts/s on 166, 3.0 on 167, 14% of all counts). A fuel counter should not run with the engine off. Either `0x158` rpm = 0 does not mean engine off, or there is a time term. UNRESOLVED.
- Ruled out as fuel: `0x1B9` (wheel-speed accumulator), `0x158` byte 6 (odometer), `src 128` timers. No average-MPG or range counter found.
- Speed is `0x158` bytes 0-1 (0.01 kph), rpm bytes 2-3. Distance is the integral of that speed. The `0x158` odometer byte reads 0.9% above the integral; which one matches the dash is UNRESOLVED (mpg would be 0.9% higher with the odometer).

## Calibration

Six full Fuelio fills, 10-31 to 12-12, giving 6 intervals. Distance per interval is the CAN-integrated speed over all logged routes (256 routes, 4905 segments, no missing segments). Fill times are unknown, so interval cuts were placed at route boundaries on fill days by choosing the cuts that best match logged miles to Fuelio miles (counts were not used, so k is not fitted twice).

| interval | Fuelio mi | logged mi | coverage | gal | counts | k (gal/count) | mpg Fuelio | mpg CAN |
|---|---|---|---|---|---|---|---|---|
| 1 10-31..11-06 | 319 | 299.8 | 0.94 | 10.335 | 359438 | 2.875e-5 | 30.9 | 30.2 |
| 2 11-06..11-08 | 395 | 386.6 | 0.98 | 10.604 | 390713 | 2.714e-5 | 37.3 | 35.9 |
| 3 11-08..11-11 | 371 | 370.7 | 1.00 | 10.644 | 390051 | 2.729e-5 | 34.9 | 34.5 |
| 4 11-11..11-18 | 301 | 299.6 | 1.00 | 10.566 | 382437 | 2.763e-5 | 28.5 | 28.4 |
| 5 11-18..12-03 | 284 | 279.8 | 0.99 | 10.182 | 373486 | 2.726e-5 | 27.9 | 27.2 |
| 6 12-03..12-12 | 296 | 293.5 | 0.99 | 10.539 | 382072 | 2.758e-5 | 28.1 | 27.8 |

- Model: gallons = k * counts through the origin. Pooled **k = 2.7584e-5 gal/count** (2.7379e-5 from intervals 2-6). 1 count = 0.104 mL, about 36250 counts per US gallon.
- Spread of per-interval k: sd 2.1% (interval 1 is the high one). Residual rms 0.198 gal (1.9% of a 10.4 gal fill); leave-one-out rms 0.234 gal.
- The idle model (subtracting the rpm = 0 seconds) was rejected: it fit with the wrong sign (-0.3 counts/s), no gain, worse leave-one-out (0.248 gal). An engine-on-seconds term gave rms 0.169 gal but is 2 parameters on 6 points, so not trusted. A miles term gave no gain.

## Results

- Route 166 (2026-12-13 18:31, ECON on): 7.57 mi, 9605 counts, 0.265 gal, **28.6 mpg**, moving average 50 kph.
- Route 167 (2026-12-13 20:19, ECON off): 7.67 mi, 10197 counts, 0.281 gal, **27.3 mpg**, moving average 59 kph.
- The 4.8% gap is about 2x the calibration spread, from one drive each with different speed profiles (rpm = 0 counts 14% on both). It is **not** a measured ECON effect. UNRESOLVED.
- 136 calibration-period routes of 3 mi or more (of 249 through 12-12; the 113 shorter routes are warm-up/idle dominated and excluded): mpg percentiles 5/25/50/75/95 = 21.4 / 27.0 / 29.8 / 32.3 / 36.5, min 17.5, max 44.7; mileage-weighted 31.8 mpg.
- By route length (median mpg): 3-8 mi 27.6 (n=53), 8-20 mi 30.7 (n=71), 20 mi or more 35.4 (n=12).
- By moving-average speed: under 40 kph 23.5 (n=6), 40-70 kph 29.7 (n=120), over 70 kph 38.3 (n=10).
- Whole period (Fuelio): 1966 mi / 62.87 gal = 31.3 mpg over the 6 intervals (sums of the table's mi and gal columns; an earlier line said 63.5 gal / 31.0 mpg, which does not match the table).

## Caveats

- The fill cuts are inferred, not measured. Moving any single cut by one route changes the pooled k by -5%/+0.5%. This is the biggest uncertainty; fill timestamps (pump receipt times) would pin it.
- Counter-to-fuel linearity was only checked at 6 points.
- `0x324` may be the instrument cluster's trip estimate, not injector truth.
- Per-route mpg for routes under 3 mi is dominated by idle and counter quantisation.

## Running it

```
python -I tools/honda_fuel/fuel_mpg.py --help
python -I tools/honda_fuel/fuel_mpg.py 00000167--7db1b2763c --cache <feats-dir>
```

`<feats-dir>` holds one small pickle per segment, `<route>_<seg>.pkl` (counter series, rpm, distance), so no rlog stays on disk. With `--fetch` (plus `--dongle <D>` or env `FUEL_DONGLE`) missing segments are streamed from Konik and reduced in memory. The Konik helpers are in `tools/konik/` and `cereal/log.capnp` is in-repo, so nothing else is needed except pycapnp, zstandard and numpy (the repo venv has them). Auth is read at run time from env `KONIK_TOKEN` , `~/.comma/auth-konik.json` (provider konik), or the Konik-host entry of `~/.comma/auth.json` (never its comma token); neither it nor the dongle id is stored in the repo. `--openpilot DIR` is an override only. Use the repo `.venv/bin/python` (system python has no numpy/capnp). Output for routes 166/167 reproduces 28.6 and 27.3 mpg.
