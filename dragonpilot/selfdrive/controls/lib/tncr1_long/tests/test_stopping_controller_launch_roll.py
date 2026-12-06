"""
dpcr 2026-12-06 (owner, route 0000001e 17:10:45, bookmark 17:10:51: "that stop is too hard, uncomfortable"): stopped
6.3 m behind a creeping lead, the hold was let go for a launch (+0.15); the lead hesitated, should_stop came back and
the stopping state built the hold again; the car answered the launch 1.4 s late, began to roll at 1 km/h, and the
re-roll / creep path carried the request on to -1.17 at 0.2-0.9 km/h (car -1.17). A car that starts to roll within
LAUNCH_ROLL_T of the hold being let go is answering that launch: it is stopped on the soft creep-follow end.
"""
from types import SimpleNamespace as NS

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from dragonpilot.selfdrive.controls.lib.tncr1_long.stopping_controller import StoppingController

LIM = (-3.5, 2.0)
STOP, PID = LongCtrlState.stopping, LongCtrlState.pid


def cs(v, standstill):
  return NS(vEgo=v, standstill=standstill, aEgo=0.0)


def phase(sc, t, prev_state, state, v, standstill, a_target, accel, stock=None):
  out = []
  for _ in range(int(round(t / DT_CTRL))):
    state_out, accel = sc.update(prev_state, state, cs(v, standstill), a_target, accel, a_target if stock is None else stock, LIM,
                                 has_lead=True, pitch=0.0174, a_long=0.0, lead_d=6.5, lead_v=0.3)
    prev_state = state_out
    out.append(accel)
  return out, prev_state


def launch_then_stop(sc, t_since_release):
  hold, st = phase(sc, 4.0, STOP, STOP, 0.0, True, -0.3, -0.34)        # standing, the hold is on
  assert hold[-1] < -1.0
  go, st = phase(sc, 1.2, st, PID, 0.0, True, 0.15, hold[-1])          # the lead creeps: the hold is let go
  assert go[-1] > 0.1
  wait, st = phase(sc, t_since_release, st, STOP, 0.0, True, 0.05, go[-1])   # should_stop is back, the wheels still stand
  roll, st = phase(sc, 0.7, st, STOP, 0.28, False, 0.05, wait[-1])     # the car answers the launch: 1 km/h
  return wait, roll, st


def test_a_car_that_rolls_just_after_the_hold_was_let_go_is_stopped_softly():
  sc = StoppingController(-1.2)
  wait, roll, st = launch_then_stop(sc, 0.5)
  assert min(roll) >= min(wait[-1], -0.47) - 1e-6    # never firmer than it already was / the creep-follow end
  assert roll[-1] >= -0.40                           # eased onto the end line at 1 km/h (-0.36)
  stand, _ = phase(sc, 0.6, st, STOP, 0.0, True, 0.05, roll[-1])       # the wheels stand again: a little brake, smoothly
  assert -0.75 < stand[-1] < roll[-1]   # -0.6 within ~0.35 s, then the rest slowly (H)
  assert max(abs(b - a) for a, b in zip(stand, stand[1:])) < 0.02


def test_a_re_roll_long_after_the_release_keeps_the_firm_hold_path():
  sc = StoppingController(-1.2)
  wait, roll, _ = launch_then_stop(sc, sc.LAUNCH_ROLL_T + 0.5)         # the hold has been back on for 3.5 s
  assert min(roll) < -0.9                            # creep torque against the hold: pressed on as before
