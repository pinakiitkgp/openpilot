"""The map overlay is created only when the AA layout enables it, prepared outside the frame, drawn at its placement."""
import copy
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.starpilot.system.starport import projection_onroad as projection
from openpilot.starpilot.system.starport.projection_layout import default_layout_for_viewport
from openpilot.starpilot.system.starport.tests import test_projection_onroad_boundary as boundary


class FakeMap:
  def __init__(self, *, fonts):
    self.fonts = fonts
    self.prepared, self.drawn, self.closed = [], [], False

  def prepare(self, data, width, height):
    self.prepared.append((data, width, height))

  def draw(self, rect, opacity):
    self.drawn.append((rect, opacity))

  def close(self):
    self.closed = True


class FakeInput:
  navigation_active = True

  def __eq__(self, other):
    return other == "map input"


class FakeFeed:
  active = True

  def __init__(self):
    self.reads = []
    self.destinations = []

  def read(self, sm, *, navigation_requested=None, destination=None):
    self.reads.append(sm)
    self.destinations.append(destination)
    data = FakeInput()
    data.navigation_active = self.active
    return data


class FakeLease:
  def __init__(self):
    self.touches, self.releases = 0, 0

  def touch(self):
    self.touches += 1

  def release(self):
    self.releases += 1


class TestProjectionMap(unittest.TestCase):
  def setUp(self):
    self.lease = FakeLease()
    patcher = patch.object(projection, 'MapLeaseWriter', return_value=self.lease)
    patcher.start()
    self.addCleanup(patcher.stop)

  def native(self):
    native, events = boundary.TestProjectionOnroad().dependencies()
    native.map_overlay, native.map_feed = FakeMap, FakeFeed
    return native, events

  def layout(self, **map_placement):
    document = default_layout_for_viewport((2880, 1080))
    document["widgets"]["nav_map"].update(map_placement)
    return document

  def test_disabled_map_builds_nothing(self):
    native, _ = self.native()
    view = projection.ProjectionOnroad(dependencies=native, viewport=(2880, 1080), customization=self.layout())
    self.assertIsNone(view.map)
    view.prepare()
    view.close()

  def test_enabled_map_prepares_onroad_and_draws_at_placement(self):
    native, _ = self.native()
    layout = self.layout(enabled=True, x=100, y=200, width=640, height=480, opacity=45)
    view = projection.ProjectionOnroad(dependencies=native, viewport=(2880, 1080), customization=layout)
    self.assertIsInstance(view.map, FakeMap)
    assert view.map is not None
    self.assertIs(view.map.fonts, view.fonts)
    self.assertEqual(view.onroad.map_layer, view._map_layer)
    view.prepare()
    assert view.map is not None
    self.assertEqual(view.map.prepared, [], "nothing to prepare while offroad")
    native.ui_state.started = True
    view.prepare()
    assert view.map is not None
    self.assertEqual(view.map.prepared, [("map input", 640, 480)])
    assert view.map_feed is not None
    self.assertEqual(view.map_feed.reads, [native.ui_state.sm])
    assert view.map_feed is not None
    self.assertEqual(view.map_feed.destinations, [None], "no favorites: the feed keeps navigation's own name")
    view._map_layer(None, None)
    assert view.map is not None
    self.assertEqual(view.map.drawn, [((100, 200, 640, 480), 0.45)])
    overlay = view.map
    view.close()
    assert overlay is not None
    self.assertTrue(overlay.closed)

  def test_older_dependencies_without_a_map_still_work(self):
    native, _ = self.native()
    del native.map_overlay
    view = projection.ProjectionOnroad(dependencies=native, viewport=(2880, 1080),
                                       customization=self.layout(enabled=True))
    self.assertIsNone(view.map)
    native.ui_state.started = True
    view.prepare()
    view.close()

  def test_layout_document_is_not_mutated(self):
    native, _ = self.native()
    layout = self.layout(enabled=True)
    before = copy.deepcopy(layout)
    view = projection.ProjectionOnroad(dependencies=native, viewport=(2880, 1080), customization=layout)
    native.ui_state.started = True
    view.prepare()
    view.close()
    self.assertEqual(layout, before)

  def test_turning_the_map_off_frees_it_and_the_lease_until_it_returns(self):
    native, _ = self.native()
    layout = self.layout(enabled=True)
    view = projection.ProjectionOnroad(dependencies=native, viewport=(2880, 1080), customization=layout)
    native.ui_state.started = True
    view.prepare()
    self.assertEqual(self.lease.touches, 1)
    overlay = view.map
    off = copy.deepcopy(layout)
    off["widgets"]["nav_map"]["enabled"] = False
    view.apply_layout(off)
    view.prepare()
    assert overlay is not None
    self.assertTrue(overlay.closed)
    self.assertIsNone(view.map)
    self.assertIsNone(view.onroad.map_layer)
    self.assertGreaterEqual(self.lease.releases, 1)
    view.apply_layout(layout)
    self.assertIsInstance(view.map, FakeMap)
    self.assertIsNot(view.map, overlay)
    view.close()


class TestMapOnlyWhileNavigating(TestProjectionMap):
  def started_view(self, active):
    native, _ = self.native()
    layout = self.layout(enabled=True, x=100, y=200, width=640, height=480, opacity=45)
    view = projection.ProjectionOnroad(dependencies=native, viewport=(2880, 1080), customization=layout)
    native.ui_state.started = True
    view.map_feed.active = active
    return native, view

  def test_hidden_with_no_route_and_does_no_work(self):
    native, view = self.started_view(False)
    view.prepare()
    view._map_layer(None, None)
    self.assertEqual(view.map.prepared, [], "no prepare while not navigating")
    self.assertEqual(view.map.drawn, [], "no draw while not navigating")
    self.assertIsNone(view.favorites.map_rect() if view.favorites is not None else None)

  def test_shown_once_a_route_starts_and_hidden_again_when_it_ends(self):
    native, view = self.started_view(False)
    view.prepare()
    self.assertEqual(view.map.prepared, [])
    view.map_feed.active = True
    view.prepare()
    view._map_layer(None, None)
    self.assertEqual(len(view.map.prepared), 1)
    self.assertEqual(len(view.map.drawn), 1)
    view.map_feed.active = False
    view.prepare()
    view._map_layer(None, None)
    self.assertEqual(len(view.map.prepared), 1)
    self.assertEqual(len(view.map.drawn), 1)


class TestIcbmReadCache(unittest.TestCase):
  def test_toggle_is_read_once_a_second_not_every_frame(self):
    class Params:
      reads = 0
      value = True

      def get_bool(self, key):
        Params.reads += 1
        return Params.value

    from opendbc.car.honda.values import HondaFlags
    cp = SimpleNamespace(brand='honda', flags=int(HondaFlags.BOSCH), pcmCruise=True, openpilotLongitudinalControl=False)

    view = object.__new__(projection.ProjectionOnroad)
    ui = SimpleNamespace(CP=cp, params=Params())
    clock = [100.0]
    with patch.object(projection.time, 'monotonic', lambda: clock[0]):
      for _ in range(50):
        self.assertTrue(view._icbm_on(ui))
      self.assertEqual(Params.reads, 1)
      Params.value = False
      clock[0] += 1.01
      self.assertFalse(view._icbm_on(ui))
      self.assertEqual(Params.reads, 2)
