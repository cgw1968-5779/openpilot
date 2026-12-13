from dragonpilot.selfdrive.controls.lib.lat_torque_tune import LAT_TORQUE_KI


def test_the_torque_controller_uses_the_dpcr_integral_gain():
  from openpilot.selfdrive.controls.lib import latcontrol_torque as L
  assert L.KI == LAT_TORQUE_KI == 0.30
  assert L.KP == 0.8   # untouched
