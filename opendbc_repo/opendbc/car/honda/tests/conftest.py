import pytest


@pytest.fixture
def stock_pid_startup(monkeypatch):
  """Startup/publication tests assert the CarParams equal get_params(); a PID Honda now defaults to the converted stock
  torque controller (controller_selection._honda_pid_torque_default, covered by test_controller_types), so those tests pin PID."""
  from openpilot.starpilot.lateral import controller_selection
  monkeypatch.setattr(controller_selection, "_honda_pid_torque_default", lambda cp: False)
