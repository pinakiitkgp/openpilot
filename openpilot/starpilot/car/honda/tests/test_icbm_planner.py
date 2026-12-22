from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.starpilot.car.honda.icbm_planner import IcbmSubMaster, icbm_planner_active, planner_cp
from opendbc.car.honda.values import HondaFlags


class Msg(SimpleNamespace):
  def as_builder(self):
    return Msg(**vars(self))


class Params:
  def __init__(self, on=True, raises=False):
    self.on, self.raises = on, raises

  def get_bool(self, key):
    if self.raises:
      raise KeyError(key)
    return self.on


def _cp(**kw):
  base = {"brand": "honda", "flags": int(HondaFlags.BOSCH), "pcmCruise": True, "openpilotLongitudinalControl": False,
              "passive": False, "dashcamOnly": False, "notCar": False}
  return Msg(**{**base, **kw})


def test_active_truth_table():
  assert icbm_planner_active(_cp(), Params())
  assert not icbm_planner_active(_cp(), Params(on=False))
  assert not icbm_planner_active(_cp(), Params(raises=True))
  assert not icbm_planner_active(_cp(openpilotLongitudinalControl=True), Params())
  assert not icbm_planner_active(_cp(flags=int(HondaFlags.BOSCH | HondaFlags.BOSCH_RADARLESS)), Params())
  assert not icbm_planner_active(_cp(brand="toyota"), Params())
  for k in ("passive", "dashcamOnly", "notCar"):
    assert not icbm_planner_active(_cp(**{k: True}), Params())


def test_planner_cp_is_a_copy_with_olc():
  cp = _cp()
  out = planner_cp(cp)
  assert out.openpilotLongitudinalControl is True and cp.openpilotLongitudinalControl is False


class FakeSM:
  def __init__(self, enabled=True, cruise_enabled=True, gas=False, brake=False):
    self.frame, self.updated = 7, {"modelV2": True}
    self.d = {
      "carControl": Msg(longActive=False, orientationNED=[]),
      "controlsState": Msg(longControlState=LongCtrlState.off, forceDecel=False),
      "selfdriveState": Msg(enabled=enabled),
      "carState": Msg(cruiseState=Msg(enabled=cruise_enabled), gasPressed=gas, brakePressed=brake),
      "modelV2": Msg(x=1),
    }

  def __getitem__(self, k):
    return self.d[k]


def test_proxy_overrides_only_long_fields():
  real = FakeSM()
  sm = IcbmSubMaster(real)
  assert sm["carControl"].longActive is True and sm["controlsState"].longControlState == LongCtrlState.pid
  assert real["carControl"].longActive is False  # real message untouched
  assert sm["modelV2"] is real["modelV2"] and sm["carState"] is real["carState"]
  assert sm.frame == 7 and sm.updated["modelV2"]
  assert sm["carControl"] is sm["carControl"]  # cached per source message


def test_long_inactive_cases():
  for kw in ({"enabled": False}, {"cruise_enabled": False}, {"gas": True}, {"brake": True}):
    sm = IcbmSubMaster(FakeSM(**kw))
    assert sm["carControl"].longActive is False and sm["controlsState"].longControlState == LongCtrlState.off



def test_planner_cp_accepts_capnp_builder_and_reader():
  # card holds CI.CP as a builder after a fresh fingerprint; builders have no as_builder() (crashed card at startup)
  from openpilot.cereal import log
  from opendbc.car import structs
  builder = log.Event.new_message().init('carParams')
  builder.openpilotLongitudinalControl = False
  dc = structs.CarParams(openpilotLongitudinalControl=False)
  for src in (builder, builder.as_reader(), dc):
    out = planner_cp(src)
    assert out.openpilotLongitudinalControl is True
  assert builder.openpilotLongitudinalControl is False and dc.openpilotLongitudinalControl is False
