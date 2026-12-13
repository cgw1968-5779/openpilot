from types import SimpleNamespace as N

import pytest

from opendbc.car.toyota.urgent_switch import UrgentSwitch, hard_brake_floor, need_decel

KPH = 1 / 3.6


def lead(d, v_kph, a=0.0):
  return N(status=True, dRel=d, vLead=v_kph * KPH, aLeadK=a)


def test_regime_on_and_off_with_hysteresis():
  sw = UrgentSwitch(0.03)
  sw.prev_d = 44.0
  assert sw.update(100.8 * KPH, lead(43.8, 94.1, -1.93), False)        # fe 14:17 regime
  assert sw.active and not sw.cutin
  sw.update(98 * KPH, lead(42.0, 90, -2.0), False)                     # need ~2.0: still on (off below 1.5)
  assert sw.active
  sw.update(87 * KPH, lead(40.3, 86, -0.3), False)
  assert not sw.active


def test_disengaged_and_need():
  sw = UrgentSwitch(0.03)
  assert not sw.update(100 * KPH, lead(43.8, 94.1, -1.93), True)
  assert need_decel(20.0, 30.0, 20.0, 0.0) == 0.0


def test_a_hard_brake_is_not_sent_lighter_than_planned():
  # route 00000028 12-10 17:48:55: plan -3.46 at 22 km/h, the PID had taken the command to -2.34
  assert hard_brake_floor(-2.34, -3.46, 22.4 * KPH) == pytest.approx(-3.46)
  assert hard_brake_floor(-2.54, -3.09, 17.4 * KPH) == pytest.approx(-3.09)
  assert hard_brake_floor(-3.60, -3.46, 22.4 * KPH) == -3.60            # a firmer command stays
  assert hard_brake_floor(-1.40, -1.75, 30 * KPH) == pytest.approx(-1.575)   # half way in between -1.5 and -2.0


def test_ordinary_stops_and_the_stop_end_are_untouched():
  for plan in (-1.5, -1.2, -0.8, -0.3, 0.0, 0.5):
    for v in (3.0, 10.0, 40.0, 100.0):
      assert hard_brake_floor(plan + 0.4, plan, v * KPH) == plan + 0.4
  assert hard_brake_floor(-1.0, -2.5, 4.0 * KPH) == -1.0                # below 4 km/h the end layers alone
  assert hard_brake_floor(-1.0, -2.5, 6.0 * KPH) == pytest.approx(-1.75)


def test_the_floor_follows_the_plan_after_the_soft_onset_not_the_raw_plan():
  # route 0000002c 12-13 09:20:02: raw plan -2.94 in one frame (a radar ghost), the soft onset had the command at -0.58:
  # carcontroller hands the floor the onset's value, so nothing is added
  assert hard_brake_floor(-0.58, -0.58, 48.4 * KPH) == -0.58
  assert hard_brake_floor(-1.30, -1.36, 44.0 * KPH) == -1.30               # the onset's peak there: below the hard range
  import inspect
  from opendbc.car.toyota import carcontroller
  assert "hard_brake_floor(pcm_accel_cmd, self.prev_accel, CS.out.vEgo)" in inspect.getsource(carcontroller)
