#!/usr/bin/env python3
"""Open-loop replay of RadarD.update (Bosch-A BoschALeadPolicy path) on rlogs. One RadarD update per logged modelV2, in log order.
usage (container, /work = repo root, route dir mounted at /route with r/<route>/<seg>/rlog.zst):
  python -I replay_radard.py OUT.pkl --xcp on|off --fix on|off [--segs a:b] [--logdir /route/r]
  --xcp: BoschALeadPolicy xcp_assist (the AlphaHondaXcpRadarAssist toggle); XCP snapshots are rebuilt from the logged xcp_array_b_20hz
         logMessage events exactly as _snapshot_from_xcp_radar_msg builds them from cereal xcpRadar and injected with set_xcp_snapshot.
  --fix: on = radar.XCP_RANGE_AUTHORITY (the XCP range authority change; only does anything with --xcp on); skip = on + XCP_BLEND_SKIP_NEARER;
         guard = on + XCP_LOWSPEED_NEARER (low-speed nearer-of guard); combo = guard + LEAD_STAB_* (blend reset, vision/XCP gate hysteresis, dwell, R2 stop bound); on/skip/off run with the guard disabled.
Writes a pickle of per-modelV2 rows: replayed leadOne/leadTwo, logged leadOne/leadTwo (radarState whose mdMonoTime == modelV2 logMonoTime),
the radard tracks, the model lead, vEgo, enabled/longActive, and the hold/bound flags. Replay evidence only."""
import sys, glob, os, pickle, argparse, math, json, bisect
sys.path[:0] = ['/work', '/work/openpilot', '/work/opendbc_repo', '/work/msgq_repo', '/work/panda', '/work/rednose_repo']
import capnp, zstandard as zstd
capnp.remove_import_hook()
if os.path.exists('/schema/openpilot/cereal/log.capnp'):
  # log SCHEMA only: this tree's log.capnp lacks xcpRadar (ATM v3), so route B's events are unknown. Load the cereal package from /work but with log/custom.capnp taken from the
  # tree mounted at /schema (run_radard.sh SCHEMA=<tree>). radard, radar.py and everything else under test is /work.
  import importlib.util, types
  _src = open('/work/openpilot/cereal/__init__.py').read().replace('os.path.join(CEREAL_PATH, "log.capnp")', '"/schema/openpilot/cereal/log.capnp"').replace('os.path.join(CEREAL_PATH, "custom.capnp")', '"/schema/openpilot/cereal/custom.capnp"').replace('files("openpilot.cereal")', "__import__('pathlib').Path('/work/openpilot/cereal')")
  _m = types.ModuleType('openpilot.cereal'); _m.__file__ = '/work/openpilot/cereal/__init__.py'; _m.__path__ = ['/work/openpilot/cereal']; _m.__package__ = 'openpilot.cereal'
  sys.modules['openpilot.cereal'] = _m; exec(compile(_src, _m.__file__, 'exec'), _m.__dict__)
from openpilot.cereal import log as logs
logs_read = logs
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
import openpilot.starpilot.car.honda.radar as hr
from openpilot.selfdrive.controls.radard import RadarD

ap = argparse.ArgumentParser()
ap.add_argument('out'); ap.add_argument('--fix', default='off'); ap.add_argument('--xcp', default='off'); ap.add_argument('--segs', default='0:999'); ap.add_argument('--logdir', default='/route/r')
a = ap.parse_args()
CMB = ('combo', 'combo2', 'combo_noxh', 'combo_xh_tight', 'combo2_eb1')
hr.XCP_RANGE_AUTHORITY = a.fix in ('on', 'skip', 'guard') + CMB
hr.XCP_LOWSPEED_NEARER = a.fix in ('guard',) + CMB
if a.fix in CMB:  # guard + the lead-stability combo (each flag independent, default False in radar.py)
  hr.LEAD_STAB_BLEND_RESET = hr.LEAD_STAB_VISION_HYST = hr.LEAD_STAB_XCP_HYST = hr.LEAD_STAB_DWELL = hr.LEAD_STAB_STOP_BOUND = True
  hr.LEAD_STAB_XCP_RELEASED_NO_REENTRY = a.fix == 'combo2_eb1'
  if a.fix == 'combo_noxh': hr.LEAD_STAB_XCP_HYST = False  # ablation: no XCP qualify hysteresis
  if a.fix == 'combo_xh_tight': hr.LEAD_STAB_XCP_DD_EXIT_ABS_M, hr.LEAD_STAB_XCP_DD_EXIT_FRAC, hr.LEAD_STAB_XCP_DY_EXIT_ADD_M = 2.0, 0.0, 0.25  # narrower XCP hysteresis  # variant: authority + low-speed nearer-of guard (plain 'on' = authority without it)
hr.XCP_BLEND_SKIP_NEARER = a.fix == 'skip'  # variant: fix + skip the blend on nearer handoffs
XCP_ON = a.xcp == 'on'
s0, s1 = map(int, a.segs.split(':'))
NEED = {'logMessage', 'carState', 'modelV2', 'radarTracks', 'starpilotCarState', 'xcpRadar', 'carParams', 'radarState', 'carControl', 'selfdriveState'}

class LMT(dict):
  def __missing__(self, k): return 0
class SM:
  def __init__(self):
    self.msgs = {}; self.logMonoTime = LMT(); self.recv_frame = LMT(); self.seen = {}; self.valid = {}; self.alive = {}; self.n = 0; self._empty = {}
  def __getitem__(self, k):
    if k in self.msgs: return self.msgs[k]
    if k not in self._empty:
      ev = logs.Event.new_message(); ev.init(k); self._empty[k] = getattr(ev, k)
    return self._empty[k]
  def all_checks(self, services=None): return True
  def set(self, k, ev):
    self.n += 1; self.msgs[k] = getattr(ev, k); self.logMonoTime[k] = ev.logMonoTime; self.recv_frame[k] = self.n; self.seen[k] = True

def ld(l):
  return dict(present=bool(l.present), radar=bool(l.radar), tid=int(l.radarTrackId), dRel=float(l.dRel), yRel=float(l.yRel), vRel=float(l.vRel),
              vLead=float(l.vLead), vLeadK=float(l.vLeadK), aLeadK=float(l.aLeadK), aLeadTau=float(l.aLeadTau), modelProb=float(l.modelProb), fcw=bool(l.deprecated.fcw) if hasattr(l, 'deprecated') else False)


def snap_from_event(m):
  """Same filter/fields as radar._snapshot_from_xcp_radar_msg, from the logged JSON event."""
  tg = []
  for t in m.get('targets') or ():
    if t.get('stage') != 'measured' or t.get('ghost') or int(t.get('lat_updated_ns') or 0) <= 0: continue
    if float(t['dRel_m']) == 0.0 and float(t['vRel_mps']) == 0.0 and float(t['ax_mps2']) == 0.0:
      continue
    op = t.get('op_track_id')
    tg.append(dict(slot=int(t['slot']), rtid=int(t['radar_track_id']), age=int(t['age']), stage=t['stage'], ghost=bool(t['ghost']), flags=int(t['flags']),
                   dRel_m=float(t['dRel_m']), yRel_m=float(t['yRel_m']), vRel_mps=float(t['vRel_mps']), ax_mps2=float(t['ax_mps2']),
                   kin_age_ms=float(t['kin_age_ms']), kin_updated_ns=int(t['kin_updated_ns']), kin_changed_ns=int(t['kin_changed_ns']),
                   lat_valid=True, trust_accel=bool(t['trust_accel']), op_track_id=(int(op) if op is not None and int(op) >= 0 else None)))
  by = {str(t['op_track_id']): {k: v for k, v in t.items() if k != 'op_track_id'} for t in tg if t['op_track_id'] is not None}
  return {'mono_ns': int(m['mono_ns']), 'tracks_by_op_id': by, 'targets': tg}

def xcp_lane_lead(snap):
  """The nearest in-lane XCP target passing the assist's own freshness gates (config-independent reference for the replay metrics)."""
  c = [t for t in snap['targets'] if t['kin_age_ms'] <= hr.XCP_ASSIST_MAX_KIN_AGE_MS and t['age'] >= hr.XCP_ASSIST_MIN_AGE and (t['flags'] & 0x1020) == 0
       and abs(t['yRel_m']) <= 1.2]
  t = min(c, key=lambda t: t['dRel_m']) if c else None
  return (t['dRel_m'], t['yRel_m'], t['vRel_mps'], t['slot']) if t else None

route_dir = sorted(glob.glob(a.logdir + '/*'))[0]
xevs = []; xmono = []; sm = SM(); rd = None; CP = None; rows = []; pending = {}; vego = 0.0; en = 0; la = 0; nxcp = 0; nerr = 0
last_s = None
for s in range(s0, s1):
  p = f'{route_dir}/{s}/rlog.zst'
  if not os.path.exists(p): continue
  if last_s is not None and s != last_s + 1 and CP is not None:
    rd = RadarD(CP.radarDelay, honda_bosch_a_radar=True, honda_bosch_a_xcp_assist=XCP_ON); sm = SM(); print('gap before seg', s, 'radard reset', file=sys.stderr); xevs = []  # segment gap: do not carry radard state across it
  last_s = s
  d = zstd.ZstdDecompressor().stream_reader(open(p, 'rb')).read()
  evs_all = list(logs_read.Event.read_multiple_bytes(d)); xl = []
  for e in evs_all:
    if e.which() == 'logMessage' and 'xcp_array_b_20hz' in e.logMessage:
      try:
        mm = json.loads(e.logMessage)['msg']
        if mm.get('event') == 'xcp_array_b_20hz': xl.append(mm)
      except Exception: pass
  xl.sort(key=lambda m: m['mono_ns']); xevs = xevs[-40:] + xl; xmono = [m['mono_ns'] for m in xevs]
  for e in evs_all:
    w = e.which()
    if w not in NEED or w == 'logMessage': continue
    t = int(e.logMonoTime)
    if w == 'carParams':
      if CP is None:
        CP = messaging.log_from_bytes(e.carParams.as_builder().to_bytes(), car.CarParams)
        rd = RadarD(CP.radarDelay, honda_bosch_a_radar=True, honda_bosch_a_xcp_assist=XCP_ON)
        print('CP', CP.carFingerprint, 'radarDelay', CP.radarDelay, file=sys.stderr)
      continue
    if w == 'radarState':
      md = int(e.radarState.mdMonoTime)
      if md in pending:
        pending[md]['log1'] = ld(e.radarState.leadOne); pending[md]['log2'] = ld(e.radarState.leadTwo)
      continue
    if w == 'xcpRadar': nxcp += 1
    if w == 'carControl': la = int(e.carControl.longActive); continue
    if w == 'selfdriveState': en = int(e.selfdriveState.enabled); continue
    if w == 'carState': vego = float(e.carState.vEgo)
    sm.set(w, e)
    if w == 'modelV2' and rd is not None and 'carState' in sm.msgs and 'radarTracks' in sm.msgs:
      xin = None
      if XCP_ON:
        k = bisect.bisect_right(xmono, t + 60_000_000)
        if k:
          xcur = xevs[k - 1]; sn = snap_from_event(xcur); rd.honda_bosch_a.set_xcp_snapshot(sn); xin = xcp_lane_lead(sn) if t - sn['mono_ns'] <= 200_000_000 else None
      try:
        rd.update(sm, sm['radarTracks'])
      except Exception as ex:
        nerr += 1
        if nerr < 4: import traceback; traceback.print_exc()
        continue
      rs = rd.radar_state
      L = sm['modelV2'].leadsV3
      m = L[0] if len(L) else None
      pol = rd.honda_bosch_a
      row = dict(t=t, seg=s, vEgo=vego, en=en, la=la, r1=ld(rs.leadOne), r2=ld(rs.leadTwo), log1=None, log2=None,
                 model=(float(m.x[0]), float(m.y[0]), float(m.v[0]), float(m.prob)) if m is not None else None,
                 model_ext=(float(m.xStd[0]), float(m.yStd[0]), float(rd.lead_prob_filters[0].x)) if m is not None else None,
                 tracks={int(k): (float(v.dRel), float(v.yRel), float(v.vRel), int(v.cnt)) for k, v in rd.tracks.items()},
                 xin=xin, xb=list(pol.xcp_range.active) if hasattr(pol, 'xcp_range') else [False, False], xend=list(pol.xcp_range.ended) if hasattr(pol, 'xcp_range') else [None, None], xsrc=list(pol.xcp_range.src) if hasattr(pol, 'xcp_range') else ['', ''], xg=list(pol.xcp_range.guard) if hasattr(pol, 'xcp_range') else [False, False],
                 xsb=list(pol.xcp_range.stop_bound) if hasattr(pol, 'xcp_range') else [False, False], xdw=list(pol.xcp_range.dwell_hold) if hasattr(pol, 'xcp_range') else [False, False])
      rows.append(row); pending[t] = row
  print('seg', s, len(rows), file=sys.stderr, flush=True)
print('xcpRadar events', nxcp, 'errors', nerr, file=sys.stderr)
pickle.dump(rows, open(a.out, 'wb'))
