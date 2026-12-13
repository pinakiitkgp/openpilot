import ast
from pathlib import Path
from types import SimpleNamespace

import pytest

DEFAULT_SMALL = "default-small"
BUNDLED_CURRENT = "bundled-current"


@pytest.fixture
def custom():
  path = Path(__file__).resolve().parents[1] / "modeld.py"
  function = next(node for node in ast.parse(path.read_text()).body
                  if isinstance(node, ast.FunctionDef) and node.name == "blendful_custom_model")
  namespace = {"DEFAULT_SMALL": DEFAULT_SMALL, "BUNDLED_CURRENT": BUNDLED_CURRENT}
  exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), namespace)
  return namespace["blendful_custom_model"]


class Wrapper:
  """Mimics JoiningModelState: chestnut and model_id forward to the active model."""
  def __init__(self, big, small_id=None):
    self.chestnut = big
    if small_id is not None and not big:
      self.model_id = small_id


def test_bundled_small_is_not_custom(custom):
  assert not custom(SimpleNamespace(model_id=DEFAULT_SMALL))
  assert not custom(SimpleNamespace(model_id=BUNDLED_CURRENT))


def test_non_default_small_is_custom(custom):
  assert custom(SimpleNamespace(model_id="some-other-model"))


def test_jetlink_big_without_model_id_is_custom(custom):
  w = Wrapper(big=True)
  assert custom(w, w)


def test_jetlink_small_fallback_default_id_is_not_custom(custom):
  w = Wrapper(big=False, small_id=DEFAULT_SMALL)
  assert not custom(w, w)


def test_jetlink_small_fallback_non_default_id_is_custom(custom):
  w = Wrapper(big=False, small_id="some-other-model")
  assert custom(w, w)


def test_no_attributes_is_not_custom(custom):
  assert not custom(object())
  assert not custom(object(), None)
  o = object()
  assert not custom(o, o)
