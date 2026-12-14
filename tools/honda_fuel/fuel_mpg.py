#!/usr/bin/env python3
"""mpg of one drive from the Honda CAN fuel counter (0x324 bytes 2-3) and the 0x158 wheel speed.

Log evidence, see docs/HONDA_FUEL_ECONOMY.md. Not a measurement of injected fuel.

Per-segment features are cached as small pickles (no rlog is kept on disk):
  python -I tools/honda_fuel/fuel_mpg.py ROUTE --cache DIR
reads DIR/<route>_<seg>.pkl. Missing segments are streamed from Konik and reduced when --fetch is
given; that needs pycapnp + zstandard, the openpilot checkout (--openpilot DIR with cereal/log.capnp),
the Konik helper scripts (--konik-tools DIR with konik_fetch.py, konik_preflight.py, plain_http.py)
and the dongle id (--dongle or env FUEL_DONGLE).
"""
import argparse
import io
import os
import pickle
import subprocess
import sys

# Calibration: gallons = K * counts (through the origin). Pooled over 6 full Fuelio fill intervals
# 2026-10-31..12-12 matched against CAN-integrated distance: 6 intervals, per-interval spread
# sd 2.1% (2.714e-5 .. 2.875e-5), residual rms 0.198 gal. Moving one inferred fill cut by one route
# changes K by -5%/+0.5%. 1 count = 0.104 mL. See docs/HONDA_FUEL_ECONOMY.md.
K_GAL_PER_COUNT = 2.7584e-05
KM_PER_MI = 1.609344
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
    """Segment dicts in order -> (counts, resets, counts_rpm0). A negative step is a counter reset."""
    import numpy as np
    c = np.concatenate([s['c324'][1] for s in segs if 'c324' in s]).astype(np.int64)
    rpm = np.concatenate([s.get('rpm_at', np.zeros(len(s['c324'][1]), np.int32)) for s in segs if 'c324' in s])
    d = np.diff(c)
    inc = np.where(d < 0, c[1:], d)
    inc = np.where(inc > MAX_STEP, 0, inc)
    return int(inc.sum()), int((d < 0).sum()), int(inc[rpm[1:] == 0].sum())


def fetch_segments(route, a):
    """Stream the missing rlog segments from Konik, reduce them, write the cache."""
    sys.path.insert(0, a.konik_tools)
    import capnp
    import zstandard
    import numpy as np
    import plain_http
    from konik_preflight import KONIK_API_HOST, _token
    from konik_fetch import curl_config
    dongle = a.dongle or os.environ.get('FUEL_DONGLE')
    if not dongle:
        sys.exit('--fetch needs --dongle or FUEL_DONGLE')
    if not a.openpilot:
        sys.exit('--fetch needs --openpilot DIR (a checkout with cereal/log.capnp)')
    tok = _token(KONIK_API_HOST)
    files = plain_http.get_json(f'{KONIK_API_HOST}/v1/route/{dongle}|{route}/files',
                                headers={'Authorization': 'JWT ' + tok})
    urls = {int(u.split('?')[0].split('/')[-2]): u for u in files.get('logs', [])}
    capnp.remove_import_hook()
    log = capnp.load(a.openpilot + '/cereal/log.capnp', imports=[a.openpilot + '/cereal', a.openpilot])
    for s, u in sorted(urls.items()):
        f = f'{a.cache}/{route}_{s}.pkl'
        if os.path.exists(f):
            continue
        cfg = curl_config(u, tok, '/dev/null').replace('output = "/dev/null"\n', '')
        data = subprocess.run(['curl', '-K', '-', '--max-time', '600'], input=cfg.encode(), capture_output=True).stdout
        if not data:
            sys.exit(f'download failed for segment {s}')
        raw = zstandard.ZstdDecompressor().stream_reader(io.BytesIO(data)).read()
        rows = {0x324: [], 0x158: []}
        it = iter(log.Event.read_multiple_bytes(raw))
        while True:
            try:
                ev = next(it)
            except Exception:  # StopIteration or a truncated final message
                break
            if ev.which() != 'can':
                continue
            for m in ev.can:
                if m.src == 1 and m.address in rows:  # PT bus
                    rows[m.address].append((ev.logMonoTime, bytes(m.dat).ljust(8, b'\0')[:8]))
        feats = {}
        for addr, l in rows.items():
            feats[addr] = ({'t': np.array([x[0] for x in l], dtype=np.int64),
                            'd': np.frombuffer(b''.join(x[1] for x in l), dtype=np.uint8).reshape(-1, 8)} if l else None)
        with open(f, 'wb') as fh:
            pickle.dump(reduce_segment(feats[0x158], feats[0x324]), fh)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('route', help='route name, e.g. 00000167--7db1b2763c (the cache file prefix)')
    p.add_argument('--cache', required=True, help='directory of per-segment <route>_<seg>.pkl feature files')
    p.add_argument('--fetch', action='store_true', help='download and reduce segments missing from the cache')
    p.add_argument('--dongle', help='Konik dongle id (or env FUEL_DONGLE), only for --fetch')
    p.add_argument('--openpilot', help='openpilot checkout with cereal/log.capnp, only for --fetch')
    p.add_argument('--konik-tools', default='tools', help='dir with konik_fetch.py, konik_preflight.py, plain_http.py')
    p.add_argument('--k', type=float, default=K_GAL_PER_COUNT, help='gal per count (default: calibrated %(default)s)')
    a = p.parse_args()
    os.makedirs(a.cache, exist_ok=True)
    if a.fetch:
        fetch_segments(a.route, a)
    names = sorted((f for f in os.listdir(a.cache) if f.startswith(a.route + '_') and f.endswith('.pkl')),
                   key=lambda f: int(f[:-4].rsplit('_', 1)[1]))
    if not names:
        sys.exit(f'no cached segments for {a.route} in {a.cache} (use --fetch)')
    segs = []
    for n in names:
        with open(os.path.join(a.cache, n), 'rb') as fh:
            segs.append(pickle.load(fh))
    counts, resets, c_rpm0 = route_counts(segs)
    km = sum(s.get('dist_km', 0.0) for s in segs)
    mi = km / KM_PER_MI
    gal = a.k * counts
    print(f'{a.route}: segments {len(segs)}  distance {mi:.2f} mi ({km:.2f} km, speed integral)  counts {counts}  resets {resets}')
    mpg = mi / gal if gal > 0 else float('nan')
    print(f'  fuel {gal:.3f} gal   mpg {mpg:.1f}   (about +-2% calibration, +-5% fill-cut sensitivity; '
          f'rpm=0 counts {c_rpm0} = {100 * c_rpm0 / max(counts, 1):.0f}%)')
    if mi < 3:
        print('  WARNING: under 3 mi; mpg is dominated by idle/warm-up and counter quantisation')


if __name__ == '__main__':
    main()
