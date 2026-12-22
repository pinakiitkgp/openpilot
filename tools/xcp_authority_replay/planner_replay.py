#!/usr/bin/env python3
"""Open-loop log replay of LongitudinalPlanner.update() on recorded rlog/qlog inputs.
usage (in container, /work = branch worktree root): python -I replay.py OUTCSV [--exp on|off|log] [--segs a:b] [--logdir /route/r]
Parses logs with the route's own capnp schema (/route/bcereal == ATMv3 cereal), feeds the branch's planner."""
import sys, os, glob, argparse, math, csv, types
sys.path[:0] = ['/work', '/work/opendbc_repo', '/work/msgq_repo', '/work/panda', '/work/rednose_repo']
import capnp, zstandard as zstd, numpy as np
capnp.remove_import_hook()
from openpilot.cereal import log as logs
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_safe_obstacle_distance
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan
from openpilot.selfdrive.controls.lib.longitudinal_planner import CONTROL_N_T_IDX
SRC=['cruise','lead0','lead1','lead2','e2e']
def srcname(x):
  try: return SRC[int(x)]
  except Exception: return str(x).split('.')[-1]


ap = argparse.ArgumentParser()
ap.add_argument('out'); ap.add_argument('--exp', default='log'); ap.add_argument('--segs', default='0:45')
ap.add_argument('--takeoff', type=int, default=0); ap.add_argument('--radar', default=None, help='pickle from replay_radard.py: feed its leadOne/leadTwo (previous modelV2 frame) as radarState'); ap.add_argument('--lead', default='r', help='r1/r2 (replay) or log1/log2 (logged) key prefix: r or log'); ap.add_argument('--logdir', default='/route/r'); ap.add_argument('--name', default='rlog.zst')
a = ap.parse_args()
s0, s1 = map(int, a.segs.split(':'))

NEED = {'carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState', 'modelV2', 'vehicleParameters',
        'radarTracks', 'deviceState', 'starpilotCarState', 'longitudinalPlan', 'slcState', 'slcVisionObservation',
        'slcDashboardObservation', 'starpilotNavigation', 'starpilotRadarState', 'starpilotLongitudinalPlan', 'carParams'}
DEFAULTS = {}
def default(svc):
  if svc not in DEFAULTS:
    DEFAULTS[svc] = getattr(logs.Event.new_message(), 'init')(svc).__class__ and getattr(logs.Event.new_message().init(svc), 'to_dict') and None
  return None

class Msg(dict): pass
class SM:
  def __init__(self):
    self.msgs = {}; self.logMonoTime = {}; self.valid = {}; self.alive = {}; self.seen = {}; self.recv_frame = {}
    self.updated = {}; self.frame = 0; self._empty = {}
  def __getitem__(self, k):
    if k in self.msgs: return self.msgs[k]
    if k not in self._empty:
      ev = logs.Event.new_message(); ev.init(k); self._empty[k] = getattr(ev, k)
    return self._empty[k]
  def all_checks(self, services=None): return True
  def set(self, k, ev, t):
    self.msgs[k] = getattr(ev, k); self.logMonoTime[k] = t; self.valid[k] = True; self.alive[k] = True
    self.seen[k] = True; self.recv_frame[k] = self.frame
  def __missing_defaults(self): pass

class DefDict(dict):
  def __missing__(self, k): return False
class LMT(dict):
  def __missing__(self, k): return 0

sm = SM(); sm.valid = DefDict(); sm.alive = DefDict(); sm.seen = DefDict(); sm.logMonoTime = LMT(); sm.recv_frame = LMT()
# services absent from the log are treated as valid+alive+seen with empty payload (matches "all_checks True")
for k in ('radarTracks','deviceState','starpilotCarState','slcVisionObservation','slcDashboardObservation','starpilotNavigation','starpilotRadarState','slcState','starpilotLongitudinalPlan'):
  sm.valid[k] = sm.alive[k] = sm.seen[k] = True

def seg_events(path):
  d = zstd.ZstdDecompressor().stream_reader(open(path, 'rb')).read()
  evs = [e for e in logs.Event.read_multiple_bytes(d)]
  return evs

RADAR = {}; PREV = {}
if a.radar:
  import pickle
  _R = pickle.load(open(a.radar, 'rb')); prev = None
  for _r in _R:
    RADAR[_r['t']] = prev; prev = _r
def mk_radarstate(prev_row, key):
  ev = logs.Event.new_message(); rs = ev.init('radarState')
  for nm, k in (('leadOne', key + '1'), ('leadTwo', key + '2')):
    d = prev_row[k]
    if d is None: continue
    L = getattr(rs, nm)
    L.present = d['present']; L.radar = d['radar']; L.radarTrackId = d['tid']; L.dRel = d['dRel']; L.yRel = d['yRel']; L.vRel = d['vRel']
    L.vLead = d['vLead']; L.vLeadK = d['vLeadK']; L.aLeadK = d['aLeadK']; L.aLeadTau = d['aLeadTau']; L.modelProb = d['modelProb']
  return ev
planner = None; CP = None; exp_override = {'on': True, 'off': False}.get(a.exp)
drive_id = 1
rows = []; plans = []; nbad = 0
route_dir = sorted(glob.glob(a.logdir + '/*'))[0]
latest_plan = None
t_first = None
for s in range(s0, s1):
  p = f'{route_dir}/{s}/{a.name}'
  if not os.path.exists(p): print('missing seg', s, file=sys.stderr); continue
  evs = seg_events(p)
  for e in evs:
    w = e.which()
    if w not in NEED: continue
    t = e.logMonoTime
    if w == 'carParams':
      if CP is None:
        CP = messaging.log_from_bytes(e.carParams.as_builder().to_bytes(), car.CarParams)
        planner = LongitudinalPlanner(CP)
        print('CP', CP.carFingerprint, 'openpilotLong', CP.openpilotLongitudinalControl, 'actuatorDelay', CP.longitudinalActuatorDelay, file=sys.stderr)
      continue
    if w == 'longitudinalPlan':
      plans.append((t, e.longitudinalPlan.modelMonoTime, e.longitudinalPlan.aTarget, srcname(e.longitudinalPlan.longitudinalPlanSource), int(e.longitudinalPlan.shouldStop), int(e.longitudinalPlan.allowThrottle), int(e.longitudinalPlan.hasLead)))
      latest_plan = (t, e.longitudinalPlan.aTarget, srcname(e.longitudinalPlan.longitudinalPlanSource), bool(e.longitudinalPlan.shouldStop), e.longitudinalPlan.modelMonoTime, bool(e.longitudinalPlan.allowThrottle))
    if w == 'radarState' and a.radar: continue
    sm.set(w, e, t)
    if w == 'modelV2' and a.radar and RADAR.get(int(t)) is not None:
      _ev = mk_radarstate(RADAR[int(t)], a.lead); sm.set('radarState', _ev, t)
    if w == 'modelV2' and planner is not None and 'carState' in sm.msgs and 'radarState' in sm.msgs and 'selfdriveState' in sm.msgs and 'carControl' in sm.msgs and 'controlsState' in sm.msgs and 'vehicleParameters' in sm.msgs:
      if exp_override is not None:
        # selfdriveState is a capnp reader; wrap to override experimentalMode
        base = sm.msgs['selfdriveState']
        sm.msgs['selfdriveState_w'] = base
      sd = sm['selfdriveState']
      if exp_override is not None:
        b = sd.as_builder(); b.experimentalMode = exp_override
        sm.msgs['selfdriveState'] = b
        sd = b
      sm.frame += 1
      sm.updated['modelV2'] = True
      try:
        planner.update(sm, now_ns=int(t), drive_id=drive_id, faster_lead_takeoff=bool(a.takeoff), takeoff_drive_id=drive_id)
      except Exception as ex:
        nbad += 1
        if nbad < 5: print('update error', repr(ex), file=sys.stderr)
        import traceback
        if nbad == 1: traceback.print_exc()
        sm.msgs['selfdriveState'] = sm.msgs.get('selfdriveState_w', sm.msgs['selfdriveState'])
        continue
      cs = sm['carState']; rs = sm['radarState']; l1 = rs.leadOne; l2 = rs.leadTwo
      T = float(planner.mpc.params[0, 4]); v = float(cs.vEgo)
      lp = latest_plan or (0, float('nan'), '', False, 0, False)
      rows.append(dict(t=t, seg=s, vEgo=v, aEgo=float(cs.aEgo), enabled=int(sm['selfdriveState'].enabled), longActive=int(sm['carControl'].longActive),
        exp=int(sm['selfdriveState'].experimentalMode), pers=str(sm['selfdriveState'].personality), lead1=int(l1.present), l1d=float(l1.dRel), l1v=float(l1.vLead), l1a=float(l1.aLeadK),
        lead2=int(l2.present), l2d=float(l2.dRel), vCruise=float(cs.vCruise), a_target=float(planner.output_a_target), src=srcname(planner.mpc.source), a_mpc=float(get_accel_from_plan(planner.v_desired_trajectory, planner.a_desired_trajectory, CONTROL_N_T_IDX, action_t=float(CP.longitudinalActuatorDelay)+0.05)),
        stop=int(planner.output_should_stop), tfollow=T, safe_gap=float(get_safe_obstacle_distance(v, T)), a_cruise=float(planner.a_cruise),
        a_e2e=float(sm['modelV2'].action.desiredAcceleration), sol=int(planner.mpc.solution_status), fcw=int(planner.fcw),
        allow_thr=int(planner.allow_throttle),
        lp_t=lp[0], lp_a=lp[1], lp_src=lp[2], lp_stop=int(lp[3]), lp_mm=lp[4], lp_allow=int(lp[5]), mm=int(t),
        gas=int(cs.gasPressed), brake=int(cs.brakePressed), standstill=int(cs.standstill)))
      if sm.msgs.get('selfdriveState_w') is not None: sm.msgs['selfdriveState'] = sm.msgs['selfdriveState_w']
  print('seg', s, 'rows', len(rows), 'errors', nbad, file=sys.stderr, flush=True)
  del evs
with open(a.out, 'w', newline='') as f:
  w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print('done rows', len(rows), file=sys.stderr)

with open(a.out + '.plans', 'w', newline='') as f:
  w = csv.writer(f); w.writerow(['t','mm','a','src','stop','allow','hasLead']); w.writerows(plans)
