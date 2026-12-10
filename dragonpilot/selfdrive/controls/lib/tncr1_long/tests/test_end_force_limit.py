# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
import numpy as np
import pytest
import dragonpilot.selfdrive.controls.lib.tncr1_long.end_force_limit as EFL
from openpilot.common.realtime import DT_CTRL
from dragonpilot.selfdrive.controls.lib.tncr1_long.end_force_limit import EndForceLimit, HOLD_RATE, HOLD_SOFT_RATE, POST_T, \
  SETTLE_MIN, SETTLE_MAX, V_LINE, END_ACCEL, CEIL_BP, CEIL_A, \
  END_RELEASE_RATE, END_FIRM_RATE, END_GAP_MIN


@pytest.fixture(autouse=True)
def _no_landing_for_the_older_tests(monkeypatch, request):
  # the tests written before the landing (REL_*) leave a_ego at its default (-1.0 = "slowing hard"); the landing has
  # its own tests below
  if 'landing' not in request.node.name:
    monkeypatch.setattr(EFL, 'REL_RATE', 0.0)
  # the tests of the line below 2 km/h jump from one speed to the next in a single frame; with the template's taper
  # (2026-11-26) the ceiling is no longer flat there, so such a jump would come off as the release ramp instead
  # the last let-off (LAST_*, 2026-12-08) has its own tests at the end
  # the last let-off is off since 12-10 (LAST_D 0.0); its own tests run it at the 0.08 it was driven with
  monkeypatch.setattr(EFL, 'LAST_D', 0.08 if 'last_let_off' in request.node.name else 0.0)
  if 'line' in request.node.name:
    monkeypatch.setattr(EFL, 'END_RELEASE_RATE', 1e3)



def ceil(kph):
  return float(np.interp(kph / 3.6, CEIL_BP, CEIL_A))


def test_line_from_2kph_to_minus_030():
  e = EndForceLimit()
  assert e.update(-0.92, 2.8 / 3.6, False, True) == ceil(2.8)    # above the 2 km/h line: the ceiling (template taper)
  assert e.update(-0.80, 2.0 / 3.6, False, True) == ceil(2.0)    # the ceiling (-0.52) caps it; a_line = -0.52
  out = e.update(-0.70, 1.0 / 3.6, False, True)                  # 18:51: -0.70 at 1.4 km/h asked -> the line / ceiling
  assert abs(out - max(ceil(1.0), END_ACCEL + (ceil(2.0) - END_ACCEL) * 0.5)) < 1e-9
  assert e.update(-0.46, 0.01, False, True) >= END_ACCEL - 0.01 * 0.5 / V_LINE - 1e-9  # at the stop: ~-0.34
  assert e.update(-0.46, 0.0, False, True) == END_ACCEL


def test_lighter_passes_and_never_firmer_than_030_at_zero():
  e = EndForceLimit()
  e.update(-0.25, 2.5 / 3.6, False, True)
  assert e.update(-0.25, 1.0 / 3.6, False, True) == -0.25
  assert e.update(-2.5, 0.0, False, True) == END_ACCEL            # no exceptions


def test_standstill_continues_into_the_hold_without_a_step():
  e = EndForceLimit()
  e.update(-0.6, 2.0 / 3.6, False, True)
  assert EndForceLimit().update(-0.6, 0.0, False, True) == END_ACCEL
  assert e.update(-0.6, 0.0, False, True, -0.5) == END_ACCEL      # at the stop the line is back on END_ACCEL
  # owner 2026-11-09: the instant of the stop and the body's settle stay on END_ACCEL (the hold asks -1.2 at once)
  for _ in range(int(SETTLE_MIN / DT_CTRL) - 1):
    assert e.update(-1.2, 0.0, True, True, -0.5) == END_ACCEL      # still settling (body moving)
  out = e.update(-1.2, 0.0, True, True, 0.0)                      # settled after SETTLE_MIN: firms up, softly (11-26)
  assert abs(out - (END_ACCEL - HOLD_SOFT_RATE * DT_CTRL)) < 1e-9
  for _ in range(300):
    out = e.update(-1.2, 0.0, True, True)
  assert out == -1.2 and e.out is None
  assert e.update(0.5, 0.0, True, True) == 0.5                    # launch passes


def test_settle_ends_at_settle_max_even_if_the_body_still_moves():
  e = EndForceLimit()
  e.update(-0.6, 2.0 / 3.6, False, True)
  e.update(-0.6, 0.0, False, True, -0.5)
  outs = [e.update(-1.2, 0.0, True, True, -0.5) for _ in range(int(SETTLE_MAX / DT_CTRL) + 20)]
  n = int(SETTLE_MAX / DT_CTRL)
  assert all(o == END_ACCEL for o in outs[:n - 1])
  assert outs[-1] < END_ACCEL and abs((outs[-2] - outs[-1]) - HOLD_SOFT_RATE * DT_CTRL) < 1e-9


def test_engaged_below_the_line():
  e = EndForceLimit()
  ceil15 = ceil(1.5)                                                      # tncr: the fixed ceiling caps -0.9 at 1.5 km/h
  assert abs(e.update(-0.9, 1.5 / 3.6, False, True) - ceil15) < 1e-9     # and the line is anchored there
  out = e.update(-0.9, 0.75 / 3.6, False, True)
  assert abs(out - max(ceil(0.75), END_ACCEL + (ceil15 - END_ACCEL) * 0.5)) < 1e-9
  assert e.update(-0.9, 0.0, False, True) == END_ACCEL


def test_stall_lets_the_line_go_and_reanchors_the_line():
  e = EndForceLimit()
  e.update(-0.6, 2.0 / 3.6, False, True, -0.5)
  assert e.update(-0.8, 1.5 / 3.6, False, True, -0.5) > -0.8      # on the line
  for _ in range(30):                                              # rolling at 1.5 km/h without slowing for 0.3 s
    out = e.update(-0.8, 1.5 / 3.6, False, True, 0.0)
  assert out == ceil(1.5)                                          # a stall is not the stop: the request passes - up to the
  e.update(-0.8, 1.4 / 3.6, False, True, -0.4)                     # ceiling (tncr: -0.49 at 1.5 km/h); then re-anchored there
  out = e.update(-0.8, 0.7 / 3.6, False, True, -0.4)
  assert abs(out - max(ceil(0.7), END_ACCEL + (ceil(1.5) - END_ACCEL) * 0.7 / 1.5)) < 1e-6
  assert e.update(-0.8, 0.0, False, True, -0.4) == END_ACCEL


def test_fixed_ceiling_from_5kph_caps_everything():  # tncr 2026-10-15 evening: -2.0 @5 -> -0.34 @0, no exceptions
  e = EndForceLimit()
  assert e.update(-2.7, 6.0 / 3.6, False, True) == -2.7                       # above 5 km/h: untouched
  # owner: 5 km/h may still need a firm brake; the last 1-0 km/h must be below -0.6, best -0.34
  # 2026-10-22 owner: 3 -0.37, 2 -0.37, 1 -0.36, 0 -0.34; dpcr 2026-11-26 (owner: "after my manual template"): the
  # template's taper 3 -0.60, 2 -0.52, 1 -0.42 (below 2 km/h the line from the 2 km/h anchor: 1 km/h -0.43 -> the table)
  # the table itself (each point on its own: from one frame to the next the cut now comes off as a ramp, see below)
  for kph, want in ((5.0, -2.0), (4.0, -1.30), (3.0, -0.60), (2.0, -0.52), (1.0, -0.42), (0.0, END_ACCEL)):
    out = EndForceLimit().update(-2.7, kph / 3.6, False, True)
    assert abs(out - want) < 0.005, (kph, out)
  e2 = EndForceLimit()
  assert e2.update(-0.65, 5.0 / 3.6, False, True) == -0.65                    # an ordinary end (END curve) never touches it
  assert e2.update(-0.60, 3.5 / 3.6, False, True) == -0.60                    # -0.95 ceiling at 3.5 km/h
  assert EndForceLimit().update(-0.90, 3.0 / 3.6, False, True) == -0.60      # the template's taper from 3 km/h
  e2.update(-0.90, 3.5 / 3.6, False, True)
  assert -0.90 < e2.update(-0.90, 3.0 / 3.6, False, True) < -0.60             # reached from 3.5 km/h: as a ramp
  # an ordinary stop asks -0.37 below 3 km/h (the plan's own end line): inside the taper, passed as it is
  assert EndForceLimit().update(-0.37, 3.0 / 3.6, False, True) == -0.37
  assert EndForceLimit().update(-0.37, 2.0 / 3.6, False, True) == -0.37
  e3 = EndForceLimit()                                                        # into the standstill hold without a step
  e3.update(-2.7, 1.0 / 3.6, False, True)
  assert e3.update(-2.7, 0.0, False, True, -0.5) == END_ACCEL
  assert e3.update(-1.2, 0.0, True, True) == END_ACCEL           # the stop itself: END_ACCEL (settle, owner 11-09)


def _arrive(e, a0, v0, decel, lead_d=None, lead_v=None, req=None):
  """a stop at a steady decel from v0 with a firm request; returns the outputs while moving"""
  v, d, outs, req = v0, lead_d, [], a0 if req is None else req
  e.update(a0, v0, False, True, -decel, lead_d=d, lead_v=lead_v)
  outs.append(e.sent)
  while v > 0.0:
    v = max(v - decel * DT_CTRL, 0.0)
    if d is not None:
      d -= v * DT_CTRL
    outs.append(e.update(req, v, False, True, -decel, lead_d=d, lead_v=lead_v))
  return outs


def test_hot_arrival_is_released_as_a_ramp_back_onto_the_end_value():
  # tncr 2026-10-28, route bb 09:17:46: arriving at 5.4 km/h with -2.26 the table cut it to -0.38 in 0.4 s, the brake let
  # go and the creep rolled the car toward the lead. Now the cut comes off as a ramp, just fast enough to be on
  # END_ACCEL as the wheels stop (no step, no jolt at the stop).
  outs = _arrive(EndForceLimit(), -2.26, 6.0 / 3.6, 2.0)
  steps = np.diff(outs)
  assert np.all(steps >= -1e-9)                                     # only ever lighter on the way in
  assert max(steps) < 0.1                                           # no step (the table alone dropped 1.6 in a frame)
  assert abs(outs[-1] - END_ACCEL) < 0.02                           # on the end value at the stop
  assert outs[1] < -2.0                                             # still firm right after crossing 5 km/h


def test_ordinary_stop_is_unchanged():
  # an ordinary end arrives at ~-0.6..-0.7 and is taken to -0.37 by the table slower than END_RELEASE_RATE anyway
  a, b = EndForceLimit(), EndForceLimit()
  v = 5.0 / 3.6
  for i in range(200):
    req = -0.7 + 0.33 * min(i / 50.0, 1.0)
    old = float(np.interp(v, CEIL_BP, CEIL_A))
    out = b.update(req, v, False, True, -0.6, lead_d=6.0, lead_v=0.0)
    if v >= V_LINE:
      assert abs(out - max(req, old)) < 1e-9
    v = max(v - 0.6 * DT_CTRL, 0.0)
    if v == 0.0:
      break
  assert END_RELEASE_RATE >= 0.74                                   # route bb 09:21:53: the table's own release, 0.74 m/s^3


def test_creep_toward_a_stopped_lead_is_held_gradually():
  # rolling at 2 km/h, not slowing, 2.6 m behind a stopped lead, the plan asking -0.8: the table would cut it to -0.37;
  # the need to stop END_GAP_MIN short keeps (and gradually builds) what the state needs instead
  e = EndForceLimit()
  v, d = 2.0 / 3.6, 2.6
  e.update(-0.37, v, False, True, 0.1, lead_d=d, lead_v=0.0)
  outs = []
  for _ in range(100):
    d -= v * DT_CTRL
    outs.append(e.update(-0.8, v, False, True, 0.1, lead_d=d, lead_v=0.0))
  assert min(outs) < -0.45                                          # firmer than the table's -0.37
  assert min(outs) >= -0.8                                          # never firmer than the plan
  assert np.all(np.diff(outs) >= -END_FIRM_RATE * DT_CTRL - 1e-9)   # built gradually
  assert d > END_GAP_MIN - 0.5


def test_rebound_right_after_the_stop_keeps_the_hold():
  # dpcr 2026-11-08, route f3 23:58:49.6: stopped on -0.35, the rebound + creep rolled the car at 0.45-1.2 km/h and the
  # end ceiling put the request back to -0.35 -> 0.7 m creep. Now the hold keeps firming through it
  e = EndForceLimit()
  e.update(-0.6, 2.0 / 3.6, False, True)
  e.update(-0.6, 0.0, False, True, -0.5)
  for _ in range(30):                                   # 0.3 s standing: settling on END_ACCEL (owner 11-09)
    out = e.update(-1.2, 0.0, True, True)
    assert out == END_ACCEL
  held = out
  for _ in range(30):                                   # rolls again at 1 km/h, standstill flag off: firms at once
    out2 = e.update(-1.2, 1.0 / 3.6, False, True, 0.9)
    assert out2 <= held + 1e-9                          # never back toward the end ceiling
    held = out2
  assert abs(out2 - (END_ACCEL - 30 * HOLD_RATE * DT_CTRL)) < 1e-6
  # a real launch (request >= 0) ends it at once
  assert e.update(0.4, 1.0 / 3.6, False, True) == 0.4
  # after POST_T a roll is a roll again (the ceiling applies)
  e = EndForceLimit()
  e.update(-0.6, 0.0, True, True)
  for _ in range(int(POST_T / DT_CTRL) + 5):
    e.update(-1.2, 0.0, True, True)
  assert e.update(-1.2, 1.0 / 3.6, False, True, 0.2) >= ceil(1.0) - 1e-9


def _landing(real_of, v0=3.4 / 3.6, accel=-0.37, lag=0.5, **kw):
  """a stop from v0 with the request `accel` (a number or a function of speed); the car's real decel is real_of(sent),
  answered with `lag`. Returns rows (v, sent, real, eased by the landing)"""
  req = accel if callable(accel) else (lambda v: accel)
  e = EFL.EndForceLimit(); v, a, rows = v0, real_of(req(v0)), []
  for _ in range(1500):
    out = e.update(req(v), v, False, True, a, **kw)
    a += (real_of(out) - a) * 0.01 / lag
    rows.append((v, out, a, e.feel)); v = max(v + a * 0.01, 0.0)
    if v <= 0.0:
      break
  return e, np.array(rows)


def test_landing_lets_the_pedal_come_up_just_before_the_stop():
  # the owner's template 0000000c 13:06:06: firm and steady to ~1.1 km/h, then 1360 -> 840 N in 0.4 s
  e, r = _landing(lambda s: 1.2 * s)
  start = r[np.argmax(r[:, 3] > 0.0), 0]
  assert 1.2 / 3.6 < start < 2.0 / 3.6                                    # not from 3-4 km/h as the feel line did
  assert np.allclose(r[r[:, 0] > 2.0 / 3.6, 1], -0.37, atol=1e-6)         # until then the plan as it is
  assert (np.diff(r[:, 1]) >= -1e-9).all()                                # only eases
  assert np.diff(r[:, 1]).max() <= EFL.REL_RATE * 0.01 + 5e-4             # slowly (+ the line's own ease below 2 km/h)
  assert r[-1, 1] == pytest.approx(EFL.REL_FLOOR, abs=0.01)               # to 0.70 of the request / the floor
  assert r[-1, 2] > 0.90 * r[0, 2]                                        # the car lands softer than it came
  # ... and the instant of the stop and the settle stay on what was eased (no step back to the end value)
  sent = r[-1, 1]
  assert e.update(-0.37, 0.0, True, True, 0.3) == pytest.approx(sent, abs=1e-6)
  assert e.update(-1.2, 0.0, True, True, 0.3) == pytest.approx(sent, abs=1e-6)


def test_landing_is_timed_by_the_real_decel():
  # a car that slows harder starts earlier (the same time before the stop), a car that hardly slows starts late
  starts = []
  for gain in (0.8, 1.2, 1.6):   # the car gives 0.8 / 1.2 / 1.6 x the request
    _, r = _landing(lambda s, g=gain: g * s)
    starts.append(r[np.argmax(r[:, 3] > 0.0), 0])
  assert starts[0] < starts[1] < starts[2] <= EFL.REL_V
  for st, gain in zip(starts, (0.8, 1.2, 1.6), strict=True):
    # ... but a decel the request cannot keep (more than REL_GAIN x it - 12:29:39) does not bring it forward
    assert st == pytest.approx(EFL.REL_T * max(min(gain, EFL.REL_GAIN) * 0.37, EFL.END_DECEL_MIN), abs=0.03)


def test_landing_never_goes_under_the_floor_nor_under_what_the_room_needs():
  _, r = _landing(lambda s: 1.2 * s, accel=-0.28)
  assert r[:, 1].max() == pytest.approx(EFL.REL_FLOOR, abs=1e-6) and r[:, 3].max() > 0.0
  # 2.6 m behind a standing lead at 3 km/h on a car that slows hard: the end keeps what still stops END_GAP_MIN short
  e = EFL.EndForceLimit(); v, d, a = 3.0 / 3.6, 2.6, -0.6
  for _ in range(1500):
    need = EFL.end_need(v, d, 0.0)
    out = e.update(-0.9, v, False, True, a, lead_d=d, lead_v=0.0)
    assert out <= -min(need, 0.9) + 1e-6
    a += (out - 0.13 - a) * 0.01 / 0.3; v = max(v + a * 0.01, 0.0); d -= v * 0.01
    if v <= 0.0:
      break
  assert d > EFL.END_GAP_MIN - 0.05


def test_landing_is_forgotten_for_the_next_stop():
  e, _ = _landing(lambda s: 1.2 * s)
  assert e.feel > 0.0
  e.update(-0.5, 7.0 / 3.6, False, True, -0.5)
  assert e.feel == 0.0


def test_landing_is_given_back_when_the_car_stops_slowing():
  # the hybrid's creep eats a light request (route 00000159: -0.30 gave ~0; 0000000b 12:29:40 -0.25 gave 0 at
  # 1.6 km/h): what was eased comes back slowly, never past the plan's own value
  e = EFL.EndForceLimit(); v = 1.6 / 3.6; outs = []
  for _ in range(60):
    outs.append(e.update(-0.37, v, False, True, -0.50))
  assert outs[-1] == pytest.approx(EFL.REL_FRAC * -0.37, abs=1e-6)
  for _ in range(200):
    outs.append(e.update(-0.37, v, False, True, -0.02))
  assert outs[-1] == pytest.approx(-0.37, abs=1e-6)
  assert (-np.diff(outs)).max() <= EFL.REL_RATE * 0.01 + 1e-9


def test_landing_leaves_a_car_that_rolls_on_alone():
  # route 0000000b 12:33:16: 2.2 km/h with no decel after a brake let go - the stop is not near, nothing is eased
  e = EFL.EndForceLimit()
  outs = [e.update(-0.37, 2.2 / 3.6, False, True, -0.05) for _ in range(150)]
  assert max(outs) == pytest.approx(-0.37, abs=1e-6) and e.feel == 0.0
  # ... and above REL_V a firm stop is never eased, however near the stop is by the clock
  e = EFL.EndForceLimit()
  outs = [e.update(-0.70, 4.2 / 3.6, False, True, -1.20) for _ in range(150)]
  assert max(outs) == pytest.approx(-0.70, abs=1e-6) and e.feel == 0.0


def test_landing_of_a_firm_arrival_is_one_steady_taper():
  # owner's template: -0.71 at 3 km/h, -0.63 at 2.2, -0.56 at 1.3 - a stop that arrives firm follows the ceiling's
  # taper and then lands; no cut to -0.37 at 3 km/h (0000000b 12:33:14: -0.70 -> -0.26 in 0.4 s, the car rolled 2 s)
  _, r = _landing(lambda s: 1.15 * s, v0=4.9 / 3.6, accel=lambda v: -0.75)
  assert (np.diff(r[:, 1]) >= -1e-9).all()                                # only eases
  assert np.diff(r[:, 1]).max() / 0.01 <= EFL.END_RELEASE_RATE + 1e-6     # and never a step
  at = lambda kph: r[np.argmin(np.abs(r[:, 0] - kph / 3.6)), 1]
  assert at(3.0) == pytest.approx(-0.60, abs=0.04) and -0.56 < at(2.0) < -0.40
  assert r[-1, 1] > -0.34 and r[-1, 1] <= EFL.REL_FLOOR + 1e-9


def test_hold_firms_softly_after_the_stop_and_fast_after_a_roll():
  # owner's template: 800-960 N kept for 2.5 s after the stop. 13:05:07: the hold went 1040 -> 2600 N in 0.7 s while the
  # car was still rolling under the wheel sensors' floor: -0.5 / +0.3 m/s^2 on the body
  e = EndForceLimit()
  e.update(-0.37, 1.0 / 3.6, False, True, -0.4)
  outs = [e.update(-1.2, 0.0, True, True, 0.0) for _ in range(200)]
  d = -np.diff(outs)
  assert d.max() <= HOLD_SOFT_RATE * DT_CTRL + 1e-9 and outs[-1] < -0.9
  e = EndForceLimit()
  e.update(-0.37, 1.0 / 3.6, False, True, -0.4)
  for _ in range(30):
    e.update(-1.2, 0.0, True, True, 0.0)
  a = e.update(-1.2, 0.8 / 3.6, False, True, 0.5)        # the wheels roll again
  b = e.update(-1.2, 0.8 / 3.6, False, True, 0.5)
  assert a - b == pytest.approx(HOLD_RATE * DT_CTRL, abs=1e-9)


def _stop(real_of, accel=-0.37, v0=3.4 / 3.6, lag=0.5, **kw):
  """as _landing, with the time to the wheel stop: rows (t to the stop, v, sent, real)"""
  e = EFL.EndForceLimit(); v, a, rows = v0, real_of(accel), []
  for i in range(1500):
    out = e.update(accel, v, False, True, a, **kw)
    a += (real_of(out) - a) * 0.01 / lag
    rows.append((i * 0.01, v, out, a)); v = max(v + a * 0.01, 0.0)
    if v <= 0.0:
      break
  r = np.array(rows); r[:, 0] -= r[-1, 0] + 0.01
  return e, r


def test_last_let_off_changes_nothing_until_the_stop_is_last_t_away(monkeypatch):
  # owner 2026-12-08: "only a tiny let-off at the very end; touch nothing else"
  e, r = _stop(lambda s: 1.5 * s)          # the Cross: -0.55 real on -0.37 sent
  last_d = EFL.LAST_D
  monkeypatch.setattr(EFL, 'LAST_D', 0.0)
  _, r0 = _stop(lambda s: 1.5 * s)
  n = min(len(r), len(r0)); diff = np.abs(r[:n, 2] - r0[:n, 2]) > 1e-9
  first = np.argmax(diff)
  assert diff.any() and -(EFL.LAST_T + 0.15) < r[first, 0] < -0.3          # sent about LAST_T before the stop ...
  assert not diff[:first].any()                                           # ... and before that the very same request
  assert (r[:n, 2] >= r0[:n, 2] - 1e-9).all()                             # only ever lighter
  assert (r[:n, 2] - r0[:n, 2]).max() == pytest.approx(last_d, abs=0.01)    # by LAST_D
  assert np.diff(r[:, 2]).max() <= (EFL.LAST_RATE + EFL.REL_RATE) * 0.01 + 5e-4   # eased in, not a step
  assert r[:, 2].max() <= EFL.LAST_CEIL + 1e-9                            # never let go
  # once the wheels stand it is taken back, without a step, onto what the landing alone had eased to
  stand = [e.update(-0.37, 0.0, True, True, 0.3) for _ in range(40)]
  assert stand[0] == pytest.approx(r[-1, 2], abs=EFL.LAST_BACK_RATE * 0.01 + 1e-6)
  assert np.abs(np.diff(stand)).max() <= EFL.LAST_BACK_RATE * 0.01 + 1e-6
  assert stand[-1] == pytest.approx(r0[-1, 2], abs=0.01)


def test_last_let_off_is_given_back_when_the_car_stops_slowing():
  e = EFL.EndForceLimit()
  for _ in range(60):
    out = e.update(-0.37, 1.0 / 3.6, False, True, -0.55)                  # 0.5 s to the stop: let off
  assert e.last == pytest.approx(EFL.LAST_D, abs=1e-6)
  for _ in range(60):
    back = e.update(-0.37, 1.0 / 3.6, False, True, 0.0)                   # the car rolls on at 1 km/h: back, slowly
  assert e.last == 0.0 and back < out


def test_last_let_off_keeps_what_the_room_behind_the_lead_needs():
  e = EFL.EndForceLimit(); outs = []
  for _ in range(40):
    outs.append(e.update(-0.37, 1.2 / 3.6, False, True, -0.6, lead_d=2.2, lead_v=0.0))   # 0.2 m of room left
  assert max(outs) <= -EFL.end_need(1.2 / 3.6, 2.2, 0.0) + 1e-6


def test_last_let_off_is_taken_back_when_the_stop_it_was_sent_for_does_not_come():
  # a car that keeps slowing a little but hangs at 1 km/h: after LAST_T + LAST_OVER the let-off goes back, once
  e = EFL.EndForceLimit(); outs = []
  for _ in range(250):
    outs.append(e.update(-0.37, 1.0 / 3.6, False, True, -0.55 if len(outs) < 30 else -0.15))
  n = int(round((EFL.LAST_T + EFL.LAST_OVER) / 0.01))
  assert e.last == 0.0 and outs[-1] < outs[n - 5] - 0.8 * EFL.LAST_D and outs[-1] == pytest.approx(outs[-50], abs=1e-6)
  assert np.abs(np.diff(outs)).max() <= (EFL.LAST_RATE + EFL.REL_RATE) * 0.01 + 5e-4


def test_the_last_let_off_is_off():
  # 12-10 route 00000026 16:46: taken to -0.17 at 1.6 km/h the Cross lost all its decel and rolled for 1.6 s
  import importlib
  assert importlib.reload(EFL).LAST_D == 0.0
