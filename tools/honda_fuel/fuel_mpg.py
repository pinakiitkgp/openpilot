#!/usr/bin/env python3
"""mpg of one drive from the Honda CAN fuel counter (0x324 bytes 2-3) and the 0x158 wheel speed.

Log evidence, see docs/HONDA_FUEL_ECONOMY.md. Not a measurement of injected fuel.

Per-segment features are cached as small pickles (no rlog is kept on disk):
  python -I tools/honda_fuel/fuel_mpg.py ROUTE --cache DIR
reads DIR/<route>_<seg>.pkl. Missing segments are streamed from Konik and reduced when --fetch is
given; that needs pycapnp + zstandard, the dongle id (--dongle or env FUEL_DONGLE) and a Konik token
(env KONIK_TOKEN, or your existing ~/.comma/auth-konik.json; the comma token is never used). The Konik helpers (tools/konik) and
cereal/log.capnp (openpilot/cereal, opendbc_repo/opendbc/car) are in this repo.
"""
import argparse
import io
import os
import pickle
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
sys.path.insert(0, REPO)  # so `from tools.konik import client` works however the script is started
OPENPILOT = os.path.join(REPO, 'openpilot')
OPENDBC_CAR = os.path.join(REPO, 'opendbc_repo', 'opendbc', 'car')  # car.capnp, imported by log.capnp

# Calibration: gallons = K * counts (through the origin). Pooled over 6 full Fuelio fill intervals
# 2026-10-31..12-12 matched against CAN-integrated distance: 6 intervals, per-interval spread
# sd 2.1% (2.714e-5 .. 2.875e-5), residual rms 0.198 gal. Moving one inferred fill cut by one route
# changes K by -5%/+0.5%. 1 count = 0.104 mL. See docs/HONDA_FUEL_ECONOMY.md.
K_GAL_PER_COUNT = 2.7584e-05
KM_PER_MI = 1.609344
COUNTER_MOD = 65536  # the counter is 16 bits (bytes 2-3)
MAX_STEP = 3000  # counts per 10 Hz frame; larger jumps are ignored (never seen in 4905 segments)


def reduce_segment(a158, a324):
    """a158/a324: dict(t=int64 ns array, d=(n,8) uint8 array) or None -> small per-segment dict."""
    import numpy as np
    r = {}
    if a158 is not None:
        t = a158['t'] / 1e9
        d = a158['d']
        spd = (d[:, 0].astype(int) * 256 + d[:, 1]) * 0.01  # kph
        rpm = d[:, 2].astype(int) * 256 + d[:, 3]
        dt = np.clip(np.diff(t, append=t[-1]), 0, 0.5)
        r['dist_km'] = float((spd / 3.6 * dt).sum() / 1000)
    if a324 is not None:
        t = a324['t'] / 1e9
        d = a324['d']
        r['c324'] = (t.astype(np.float64), (d[:, 2].astype(np.int64) * 256 + d[:, 3]).astype(np.int32))
        if a158 is not None:
            i = np.clip(np.searchsorted(a158['t'] / 1e9, t, side='right') - 1, 0, len(a158['t']) - 1)
            r['rpm_at'] = rpm[i].astype(np.int32)
    return r


def route_counts(segs):
    """Segment dicts in order -> (counts, wraps_or_resets, counts_rpm0).

    A negative step is either a 16-bit wrap (previous value within MAX_STEP of 65536 and the new value
    below MAX_STEP: the step is new + 65536 - previous) or a counter reset to the new value. Steps above
    MAX_STEP are ignored. The step between two segments is counted like any other step."""
    import numpy as np
    c = np.concatenate([s['c324'][1] for s in segs if 'c324' in s]).astype(np.int64)
    rpm = np.concatenate([s.get('rpm_at', np.zeros(len(s['c324'][1]), np.int32)) for s in segs if 'c324' in s])
    d = np.diff(c)
    wrap = (d < 0) & (c[:-1] >= COUNTER_MOD - MAX_STEP) & (c[1:] < MAX_STEP)
    inc = np.where(d < 0, np.where(wrap, d + COUNTER_MOD, c[1:]), d)
    inc = np.where(inc > MAX_STEP, 0, inc)
    return int(inc.sum()), int((d < 0).sum()), int(inc[rpm[1:] == 0].sum())


MAX_SEGMENTS_PER_MESSAGE = 64
MAX_MESSAGE_BYTES = 64 * 1024 * 1024


class CorruptLog(Exception):
    pass


def complete_prefix(raw):
    """Walk the capnp stream framing (segment table, then segment words) -> (end of the last complete message,
    bytes of a truncated final message). A message whose header or body runs past the end of the data is
    a truncated tail and is only accepted as the very last one. An implausible header (more than
    MAX_SEGMENTS_PER_MESSAGE segments or MAX_MESSAGE_BYTES) is corruption: CorruptLog."""
    pos, n = 0, len(raw)
    while pos < n:
        if n - pos < 4:
            return pos, n - pos
        nseg = int.from_bytes(raw[pos:pos + 4], 'little') + 1
        if nseg > MAX_SEGMENTS_PER_MESSAGE:
            raise CorruptLog(f'implausible segment count {nseg} at byte {pos}')
        header = (4 * (1 + nseg) + 7) // 8 * 8
        if n - pos < header:
            return pos, n - pos
        words = sum(int.from_bytes(raw[pos + 4 + 4 * i:pos + 8 + 4 * i], 'little') for i in range(nseg))
        if words * 8 > MAX_MESSAGE_BYTES:
            raise CorruptLog(f'implausible message size {words * 8} bytes at byte {pos}')
        if pos + header + words * 8 > n:
            return pos, n - pos
        pos += header + words * 8
    return pos, 0


def fetch_segments(route, a):
    """Stream the missing rlog segments from Konik, reduce them, write the cache."""
    import capnp
    import zstandard
    import numpy as np
    from tools.konik import client, plain_http
    dongle = a.dongle or os.environ.get('FUEL_DONGLE')
    if not dongle:
        sys.exit('--fetch needs --dongle or FUEL_DONGLE')
    tok = client.token()
    if not tok:
        sys.exit('no Konik token: set KONIK_TOKEN or log in so ~/.comma/auth-konik.json exists')
    try:
        urls = client.segment_urls(route, dongle, tok)
    except plain_http.HttpError as e:
        sys.exit(f'Konik request failed ({str(e)[:200]}); if this is a 401/403, run the Konik login again')
    if not urls:
        sys.exit(f'no rlog segments listed for {route}')
    capnp.remove_import_hook()
    log = capnp.load(a.openpilot + '/cereal/log.capnp', imports=[a.openpilot + '/cereal', a.openpilot, OPENDBC_CAR])
    for s, u in sorted(urls.items()):
        f = f'{a.cache}/{route}_{s}.pkl'
        if os.path.exists(f):
            continue
        try:
            data = client.download(u, tok)
        except RuntimeError as e:
            sys.exit(f'segment {s}: {e}')
        except Exception as e:  # noqa: BLE001  any other transport error: plain message, no traceback
            sys.exit(f'segment {s}: download error {type(e).__name__}: {str(e)[:200]}')
        try:
            raw = zstandard.ZstdDecompressor().stream_reader(io.BytesIO(data)).read()  # a truncated frame returns what it has
            end, tail = complete_prefix(raw)
        except (zstandard.ZstdError, CorruptLog) as e:
            sys.exit(f'segment {s}: corrupt rlog ({type(e).__name__}: {str(e)[:200]}); nothing cached for this segment')
        if tail:
            print(f'  note: segment {s}: truncated final message ({tail} bytes) dropped; the last frames of the segment are missing')
        raw = raw[:end]
        rows = {0x324: [], 0x158: []}
        it = iter(log.Event.read_multiple_bytes(raw))
        while True:
            try:
                ev = next(it)
            except StopIteration:
                break
            except Exception as e:  # noqa: BLE001  the truncated tail is already cut off, so this is corruption
                sys.exit(f'segment {s}: corrupt rlog, parse error after {len(rows[0x324])} 0x324 frames '
                         f'({type(e).__name__}: {str(e)[:200]}); nothing cached for this segment')
            if ev.which() != 'can':
                continue
            for m in ev.can:
                if m.src == 1 and m.address in rows:  # PT bus
                    rows[m.address].append((ev.logMonoTime, bytes(m.dat).ljust(8, b'\0')[:8]))
        feats = {}
        for addr, l in rows.items():
            feats[addr] = ({'t': np.array([x[0] for x in l], dtype=np.int64),
                            'd': np.frombuffer(b''.join(x[1] for x in l), dtype=np.uint8).reshape(-1, 8)} if l else None)
        with open(f + '.tmp', 'wb') as fh:
            pickle.dump(reduce_segment(feats[0x158], feats[0x324]), fh)
        os.replace(f + '.tmp', f)
    missing = [s for s in urls if not os.path.exists(f'{a.cache}/{route}_{s}.pkl')]
    if missing:
        sys.exit(f'segments listed by Konik but not fetched: {sorted(missing)}')


def cached_names(cache, route):
    return sorted((f for f in os.listdir(cache) if f.startswith(route + '_') and f.endswith('.pkl')
                   and f[len(route) + 1:-4].isdigit()), key=lambda f: int(f[:-4].rsplit('_', 1)[1]))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('route', help='route name, e.g. 00000167--7db1b2763c (the cache file prefix)')
    p.add_argument('--cache', required=True, help='directory of per-segment <route>_<seg>.pkl feature files')
    p.add_argument('--fetch', action='store_true', help='download and reduce segments missing from the cache')
    p.add_argument('--dongle', help='Konik dongle id (or env FUEL_DONGLE), only for --fetch')
    p.add_argument('--openpilot', default=OPENPILOT, help='dir holding cereal/log.capnp (default: in-repo %(default)s)')
    p.add_argument('--allow-gaps', action='store_true', help='print mpg even when segment numbers are not contiguous')
    p.add_argument('--k', type=float, default=K_GAL_PER_COUNT, help='gal per count (default: calibrated %(default)s)')
    a = p.parse_args()
    os.makedirs(a.cache, exist_ok=True)
    if a.fetch:
        fetch_segments(a.route, a)
    names = cached_names(a.cache, a.route)
    if not names:
        sys.exit(f'no cached segments for {a.route} in {a.cache} (use --fetch)')
    nums = [int(n[:-4].rsplit('_', 1)[1]) for n in names]
    gaps = sorted(set(range(nums[0], nums[-1] + 1)) - set(nums))
    if gaps and not a.allow_gaps:
        sys.exit(f'WARNING: segments {gaps} are missing between {nums[0]} and {nums[-1]}; mpg would be wrong. '
                 'Fetch them (--fetch) or pass --allow-gaps.')
    if gaps:
        print(f'  WARNING: segments {gaps} missing; distance and fuel of those segments are both missing')
    segs = []
    for n in names:
        path = os.path.join(a.cache, n)
        try:
            with open(path, 'rb') as fh:
                segs.append(pickle.load(fh))
        except Exception as e:  # noqa: BLE001
            sys.exit(f'unreadable cache file {path} ({type(e).__name__}); delete it and rerun (with --fetch to refetch)')
    counts, resets, c_rpm0 = route_counts(segs)
    km = sum(s.get('dist_km', 0.0) for s in segs)
    mi = km / KM_PER_MI
    gal = a.k * counts
    print(f'{a.route}: segments {len(segs)}  distance {mi:.2f} mi ({km:.2f} km, speed integral)  counts {counts}  wraps/resets {resets}')
    mpg = mi / gal if gal > 0 else float('nan')
    print(f'  fuel {gal:.3f} gal   mpg {mpg:.1f}   (about +-2% calibration, +-5% fill-cut sensitivity; '
          f'rpm=0 counts {c_rpm0} = {100 * c_rpm0 / max(counts, 1):.0f}%)')
    if mi < 3:
        print('  WARNING: under 3 mi; mpg is dominated by idle/warm-up and counter quantisation')


if __name__ == '__main__':
    main()
