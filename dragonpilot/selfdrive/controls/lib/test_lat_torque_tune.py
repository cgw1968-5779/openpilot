from dragonpilot.selfdrive.controls.lib.lat_torque_tune import LAT_TORQUE_KI, LAT_FRICTION_THRESHOLD


def test_the_torque_controller_uses_the_dpcr_integral_gain():
  from openpilot.selfdrive.controls.lib import latcontrol_torque as L
  assert L.KI == LAT_TORQUE_KI == 0.30
  assert L.KP == 0.8   # untouched


def test_the_friction_compensation_is_full_at_a_smaller_error():
  from types import SimpleNamespace
  from opendbc.car.lateral import get_friction
  from openpilot.selfdrive.controls.lib import latcontrol_torque as L
  assert L.FRICTION_THRESHOLD == LAT_FRICTION_THRESHOLD == 0.15
  tp = SimpleNamespace(friction=0.15, latAccelFactor=1.5)
  f = lambda e, thr: get_friction(e, 0.0, thr, tp)
  assert abs(f(0.06, L.FRICTION_THRESHOLD) / f(0.06, 0.2) - 0.2 / 0.15) < 1e-6    # a third more for a small error
  assert abs(f(0.3, L.FRICTION_THRESHOLD) - 0.225) < 1e-9 and f(0.3, 0.2) == f(0.3, L.FRICTION_THRESHOLD)                     # nothing more for a large one
  assert abs(f(-0.06, L.FRICTION_THRESHOLD) + f(0.06, L.FRICTION_THRESHOLD)) < 1e-9
