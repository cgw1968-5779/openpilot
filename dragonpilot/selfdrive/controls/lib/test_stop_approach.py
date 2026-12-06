import pytest
from types import SimpleNamespace as N

import numpy as np

import dragonpilot.selfdrive.controls.lib.stop_approach as SA
from dragonpilot.selfdrive.controls.lib.stop_approach import StopApproach

DT = 0.05


@pytest.fixture(autouse=True)
def _before_the_slope(monkeypatch, request):
  # the tests below were written for the brake phase + open-loop release (SLOPE_ENABLED False, STOP_GAP 3.2), which is
  # still the code path with the slope off; the slope's own tests are *_slope_*
  if 'radar_lag' not in request.node.name:
    monkeypatch.setattr(SA, 'RADAR_LAG', 0.0)   # the tests hand over the distance as it is (their own kinematics)
  if 'slope' not in request.node.name:
    monkeypatch.setattr(SA, 'SLOPE_ENABLED', False)
    monkeypatch.setattr(SA, 'STOP_GAP', 3.2)


def lead(d, v=0.0, status=True):
  return N(status=status, dRel=d, vLead=v)


def drive(v0, d0, a_mpc=-1.0, t_max=40.0):
  """point-mass car that follows the target exactly, approaching a stopped lead"""
  sa = StopApproach(DT)
  v, x, out = v0, 0.0, []
  for _ in range(int(t_max / DT)):
    a = sa.update(v, lead(d0 - x), a_mpc, False)
    out.append((v, d0 - x, a, sa.phase))
    v = max(0.0, v + a * DT)
    x += v * DT
    if v <= 0.0:
      break
  return out


def test_no_lead_and_moving_lead_pass_the_plan_through():
  sa = StopApproach(DT)
  for a in (-1.3, 0.2, -0.4):
    assert sa.update(15.0, lead(40.0, status=False), a, False) == a
    assert sa.update(15.0, lead(40.0, v=8.0), a, False) == a
    assert sa.phase is None


def test_far_stopped_lead_brakes_gently_at_once():
  # owner 2026-11-08: slow down as soon as the stopped car is seen. 50 km/h, 100 m: need ~0.99 -> K_EARLY x need,
  # built at J_EARLY (soft first touch), not the MPC's -1.0
  sa = StopApproach(DT)
  outs = [sa.update(50 / 3.6, lead(100.0), 0.2, False) for _ in range(40)]
  assert sa.phase == 'wait'
  need = (50 / 3.6) ** 2 / (2 * (100.0 - SA.STOP_GAP))
  assert abs(outs[-1] + SA.K_EARLY * need) < 1e-6
  assert outs[0] >= -SA.J_EARLY * DT - 1e-9 and np.min(np.diff(outs)) >= -SA.J_EARLY * DT - 1e-9


def test_build_is_linear_and_limited():
  out = drive(50 / 3.6, 90.0)
  a = np.array([o[2] for o in out if o[0] > 0.3])  # below 0.3 m/s the stopping controller owns the request
  assert np.min(np.diff(a)) >= -SA.J_BUILD * DT - 1e-9  # never firmer faster than J_BUILD
  assert any(o[3] == 'brake' for o in out)


def test_stops_near_the_gap_and_eases_at_the_end():
  for v0, d0 in ((50 / 3.6, 90.0), (40 / 3.6, 60.0), (30 / 3.6, 40.0)):
    out = drive(v0, d0)
    # an ideal lag-free car stops a little short of the aim (the end release); on the Cross model with the stopping
    # controller's end line the closed-loop sim ends 3.4-4.1 m (tncr1_curves/sim/sim_lead.py)
    d_end = out[-1][1]
    assert SA.STOP_GAP - 1.0 < d_end < SA.STOP_GAP + 1.0, (v0, d0, d_end)
    rel = [o for o in out if o[3] == 'release' and o[0] > 0.3]
    assert rel, 'no end release'
    a = np.array([o[2] for o in rel])
    assert np.all(np.diff(a) >= -1e-9)  # the release never firms up again (no second bite)
    assert np.max(np.diff(a)) <= SA.J_RELEASE * DT + 1e-9
    assert rel[-1][2] >= -0.7  # eased onto the end line before the stopping controller takes over


def test_urgent_follows_a_firmer_plan():
  sa = StopApproach(DT)
  a = sa.update(50 / 3.6, lead(12.0), -3.0, False)
  assert a <= -3.0


def test_handback_is_rate_limited():
  sa = StopApproach(DT)
  for _ in range(60):
    sa.update(40 / 3.6, lead(35.0), -1.0, False)
  a0 = sa.a
  a1 = sa.update(40 / 3.6, lead(35.0, v=5.0), 0.5, False)  # the lead pulls away
  assert sa.phase == 'handback'
  assert abs(a1 - a0) <= SA.J_HANDBACK * DT + 1e-9


def test_disengaged_is_untouched():
  sa = StopApproach(DT)
  assert sa.update(15.0, lead(30.0), 0.3, True) == 0.3


# the committed stop target before the experimental-only changes (11-07), kept here so experimental-off stays identical
class _Before11_07(StopApproach):
  def update(self, v_ego, lead, a_mpc, off, exp=False, a_ego=None):
    stopped_lead = (not off and lead is not None and bool(lead.status) and lead.vLead < SA.LEAD_STOPPED_V
                    and 0.0 < lead.dRel < SA.MAX_DIST and v_ego > 0.3)
    if not stopped_lead:
      if self.phase in (None, 'handback') and (self.phase is None or abs(self.a - a_mpc) < 0.05):
        self.phase = None
        self.a = a_mpc
        return a_mpc
      self.phase = 'handback'
      return self._step(a_mpc, SA.J_HANDBACK, SA.J_HANDBACK)
    need = SA._need(v_ego, lead.dRel)
    if self.phase in (None, 'handback'):
      self.a = a_mpc if self.phase is None else self.a
      self.phase = 'wait'
    if self.phase == 'wait' and SA._need(v_ego, lead.dRel - v_ego * 0.5) >= SA.START_NEED:
      self.phase = 'brake'
    if self.phase == 'wait':
      out = self._step(max(a_mpc, SA.WAIT_ACCEL), SA.J_EASE, SA.J_BUILD)
    else:
      goal = float(np.interp(v_ego, SA.END_CURVE_V, SA.END_CURVE_A))
      if self.phase == 'brake':
        a_end = float(np.interp(SA.END_V, SA.END_CURVE_V, SA.END_CURVE_A))
        t_rel = max(a_end - self.a, 0.0) / SA.J_RELEASE
        dv = -(self.a + a_end) / 2.0 * t_rel
        if v_ego - SA.END_V <= dv or (v_ego < SA.END_CURVE_V[-1] and self.a >= goal):
          self.phase = 'release'
      if self.phase == 'brake':
        out = self._step(-SA.K_NEED * need, SA.J_EASE, SA.J_BUILD)
      else:
        target = self.a if need > -self.a + 0.3 else min(goal, self.a + SA.J_RELEASE * self.dt)
        self.a = out = max(target, self.a)
    if need >= SA.URGENT_NEED and a_mpc < out:
      self.a = out = a_mpc
    return out


def test_exp_differs_only_in_the_wait_feedback():
  # owner 2026-11-07: experimental and normal share the stop target; only the WAIT feedback (needs a_ego) is experimental
  rng = np.random.default_rng(7)
  for _ in range(200):
    on, offm = StopApproach(DT), StopApproach(DT)
    v, d, vl = rng.uniform(1, 20), rng.uniform(5, 120), rng.choice([0.0, 0.0, 3.0])
    for _ in range(300):
      a_mpc = rng.uniform(-3.5, 0.5)
      ln = lead(d, vl, status=rng.random() > 0.05)
      assert on.update(v, ln, a_mpc, False, True, None) == offm.update(v, ln, a_mpc, False, False, None)
      v = max(0.0, v + rng.uniform(-0.15, 0.05)); d = max(0.5, d - v * DT + vl * DT)


def test_stopped_lead_starts_earlier_than_before_11_07():
  # 23:09:52: the brake started at 38.6 m from 43 km/h; the start now looks 1.0 s ahead (was 0.5 s)
  def start_d(cls):
    sa, v, x = cls(DT), 43 / 3.6, 0.0
    while True:
      sa.update(v, lead(110.0 - x), -0.3, False)
      if sa.phase == 'brake':
        return 110.0 - x
      x += v * DT
  assert start_d(StopApproach) > start_d(_Before11_07) + 4.0


def test_exp_wait_follows_the_real_decel():
  # 11-06 21:51: 8 km/h, stopped lead 12.7 m ahead, the car slows -0.8 on the -0.30 lift (uphill) -> the lift eases
  sa = StopApproach(DT)
  outs = [sa.update(8.3 / 3.6, lead(12.7), -0.3, False, True, -0.8) for _ in range(20)]
  assert sa.phase == 'wait'
  assert outs[-1] > SA.WAIT_ACCEL + 0.2 and max(outs) <= 0.0  # eased, never gas
  assert np.max(np.diff(outs)) <= SA.WAIT_FB_RATE * DT + 1e-9
  # experimental off: unchanged light lift
  sa = StopApproach(DT)
  assert sa.update(8.3 / 3.6, lead(12.7), -0.3, False, False, -0.8) == SA.WAIT_ACCEL
  # the car no longer slows harder than needed -> back to the light lift
  sa = StopApproach(DT)
  for _ in range(20):
    sa.update(8.3 / 3.6, lead(12.7), -0.3, False, True, -0.8)
  for _ in range(20):
    a = sa.update(8.3 / 3.6, lead(12.7), -0.3, False, True, -0.1)
  assert abs(a - SA.WAIT_ACCEL) < 1e-9


def test_lead_that_stops_while_braking_keeps_the_brake():
  # 11-07 000000f0 23:13:04: 15 km/h, the lead (moving) drops under LEAD_STOPPED_V 14.2 m ahead, plan -1.07:
  # no lift to WAIT_ACCEL, BRAKE on the need straight away, smooth ease to the end
  sa = StopApproach(DT)
  sa.update(15 / 3.6, lead(14.2, v=3.0), -1.07, False)
  a = sa.update(15 / 3.6, lead(14.2), -1.07, False)
  assert sa.phase == 'brake' and a < -0.9
  v, x, out = 15 / 3.6, 0.0, []
  for _ in range(200):
    a = sa.update(v, lead(14.2 - x), -0.8, False)
    out.append(a); v = max(0.0, v + a * DT); x += v * DT
    if v <= 0.3:
      break
  assert max(out[:20]) < -0.8                                      # held near the need at 15 -> 11 km/h (was -0.30)
  assert np.max(np.diff(out)) <= SA.J_RELEASE * DT + 1e-9          # eases, no jump
  # a lead first seen already stopped is unchanged: WAIT
  sa = StopApproach(DT)
  sa.update(15 / 3.6, lead(14.2), -1.07, False)
  assert sa.phase == 'wait'



def test_slow_lead_braking_to_a_stop_aims_at_its_stop_point():
  # 13:05 route 000000fa: 9.5 km/h, lead 5.0 m ahead at 6.8 km/h braking -1.76 -> it stands ~1.0 m further
  from types import SimpleNamespace as N2
  from dragonpilot.selfdrive.controls.lib import stop_approach as SA2
  sa = SA2.StopApproach(0.05)
  ld = N2(status=True, dRel=5.0, vLead=6.8 / 3.6, aLeadK=-1.76)
  sa.update(9.5 / 3.6, N2(status=True, dRel=5.3, vLead=7.5 / 3.6, aLeadK=-0.1), -1.5, False)   # tracked moving before
  out = [sa.update(9.5 / 3.6, ld, -2.06, False) for _ in range(20)][-1]   # eased from the plan's -2.06 at J_EASE: 0.6 s (10 steps were 0.4)
  need = (9.5 / 3.6) ** 2 / (2 * (5.0 + (6.8 / 3.6) ** 2 / (2 * 1.76) - SA2.STOP_GAP))
  assert sa.stopping and out > -2.06                       # lighter than the MPC's 6 m aim
  # an approach that starts from such a lead uses K_STOPPED (via_stopping: its stop point is already a prediction);
  # the test still expected K_NEED and had failed since that change
  assert out == pytest.approx(-SA2.K_STOPPED * need, abs=0.05)


def test_slow_lead_not_braking_stays_with_mpc():
  from types import SimpleNamespace as N2
  from dragonpilot.selfdrive.controls.lib import stop_approach as SA2
  sa = SA2.StopApproach(0.05)
  ld = N2(status=True, dRel=8.0, vLead=10 / 3.6, aLeadK=-0.1)
  assert sa.update(12 / 3.6, ld, -0.4, False) == -0.4
  assert not sa.stopping


def test_latched_slow_lead_that_stops_braking_hands_back():
  # 00000103 16:13:24.2: 5.6 km/h, lead 7.5 m at 9.7 km/h braking -0.69 -> latched; by 16:13:25.5 it brakes only
  # -0.22 and keeps rolling at 8-9 km/h -> no longer a stop point, back to the MPC (smoothly)
  from types import SimpleNamespace as N2
  from dragonpilot.selfdrive.controls.lib import stop_approach as SA2
  sa = SA2.StopApproach(0.05)
  sa.update(6.2 / 3.6, N2(status=True, dRel=7.3, vLead=10.1 / 3.6, aLeadK=-0.58), -0.55, False)
  sa.update(5.6 / 3.6, N2(status=True, dRel=7.5, vLead=9.7 / 3.6, aLeadK=-0.69), -0.50, False)
  assert sa.stopping
  sa.update(4.6 / 3.6, N2(status=True, dRel=8.4, vLead=9.3 / 3.6, aLeadK=-0.35), -0.10, False)
  assert sa.stopping                                       # still braking >= A_KEEP: kept
  outs = [sa.update(4.1 / 3.6, N2(status=True, dRel=9.1, vLead=8.9 / 3.6, aLeadK=-0.22), 0.2, False) for _ in range(20)]
  assert not sa.stopping
  assert outs[-1] == 0.2                                   # back to the MPC
  assert np.max(np.diff(outs)) <= SA2.J_HANDBACK * 0.05 + 1e-9


def test_virtual_lead_passed_stops_on_the_end_line():
  # owner 2026-11-09 12:57: the experimental stop point was already behind the car after the driver's gas; the MPC
  # never sees the virtual lead, so it must not be handed back (it sent -0.05 and the car crept over the line)
  from types import SimpleNamespace as N
  import numpy as np
  from dragonpilot.selfdrive.controls.lib import stop_approach as SA
  sa = SA.StopApproach(0.05)
  ld = N(status=True, dRel=0.1, vLead=0.0, virtual=True)
  v, outs = 4.5 / 3.6, []
  for _ in range(20):
    outs.append(sa.update(v, ld, 0.0, False, True, 0.0))
  goal = float(np.interp(v, SA.END_CURVE_V, SA.END_CURVE_A))
  assert abs(outs[-1] - goal) < 1e-6                           # reaches the end line
  assert min(outs) >= goal - 1e-9                              # never firmer than it
  assert all(b - a >= -SA.J_BUILD * 0.05 - 1e-9 for a, b in zip(outs, outs[1:], strict=False))  # built at J_BUILD
  # a real (radar) lead that close still goes through the normal phases (unchanged)
  sb = SA.StopApproach(0.05)
  real = N(status=True, dRel=0.1, vLead=0.0)
  out = sb.update(v, real, -3.0, False, True, 0.0)
  assert sb.phase != 'release' or abs(out - goal) > 1e-3



def _ideal_car(monkeypatch):
  # a car that gives exactly what is asked, at once
  monkeypatch.setattr(SA, 'SLOPE_DELIVER_GAIN', [1.0] * len(SA.SLOPE_DELIVER_V))
  monkeypatch.setattr(SA, 'SLOPE_DELIVER_ADD', [0.0] * len(SA.SLOPE_DELIVER_V))
  monkeypatch.setattr(SA, 'SLOPE_ANSWER_T', 0.0)
  monkeypatch.setattr(SA, 'SLOPE_LAND_V', [-2.0, -1.0])   # ... and down to the wheel stop (no landing)


def test_slope_is_one_line_worked_back_from_the_stop_point(monkeypatch):
  # owner 2026-11-23: the dppb end-brake principle on dpcr, the stop held at 3.5 m
  assert SA.STOP_GAP == 3.5
  a = [float(np.interp(k / 3.6, SA.SLOPE_V, SA.SLOPE_A)) for k in range(0, 61)]
  assert all(a[k + 1] <= a[k] for k in range(60))                               # one slope, firmer with speed
  assert a[0] == -0.34 and a[1] == -0.36 and a[2] == -0.37 and a[3] == -0.37    # the Cross end line below 3 km/h
  assert max(a[k] - a[k + 1] for k in range(60)) <= 0.12                        # no step in it
  for ideal in (False, True):
    if ideal:
      _ideal_car(monkeypatch)
    d = [SA.slope_distance(k / 3.6) for k in range(0, 61, 5)]
    assert all(d[k + 1] > d[k] for k in range(len(d) - 1))                       # distance -> speed is one-to-one
    on = lambda kph: SA.STOP_GAP + kph / 3.6 * SA.SLOPE_LAG + SA.slope_distance(kph / 3.6)
    for kph in (40.0, 20.0, 10.0, 5.0):
      assert abs(SA.slope_k(kph / 3.6, on(kph)) - 1.0) < 5e-3                    # on the reference: the plain slope
      assert SA.slope_k(kph / 3.6, on(kph) - 1.0) > 1.0 > SA.slope_k(kph / 3.6, on(kph) + 1.0)
  # the ideal car, first seen far out, ends at the stop point and only eases after the build
  for kph0, extra in ((30.0, 25.0), (50.0, 40.0), (15.0, 10.0), (5.0, 6.0)):
    sa = StopApproach(); v = kph0 / 3.6; d = on(kph0) + extra; outs = []
    for _ in range(8000):
      out = sa.update(v, lead(d), 0.0, False)
      outs.append((v, out, sa.phase))
      v = max(v + min(out, 0.0) * sa.dt, 0.0); d -= v * sa.dt
      if v <= 0.02:
        break
    assert abs(d - SA.STOP_GAP) < 0.5, (kph0, d)                                 # (from a crawl the floor ends it a little early)
    rel = [o[1] for o in outs if o[2] == 'release']
    i_peak = int(np.argmin(rel))
    assert all(rel[k + 1] >= rel[k] - 0.02 for k in range(i_peak, len(rel) - 1)), kph0   # after the build it only eases
    assert min(o[1] for o in outs if o[0] <= 3.0 / 3.6) >= -0.37 - 1e-9          # the end is the plain end line


def test_slope_scale_counts_on_what_the_car_gives():
  # 9-30 km/h: the send side's fixed additions make a light plan give more than asked, so the same speed and distance
  # need a lighter scale than a unity car would; the answer time shortens the eased end
  v, d = 20.0 / 3.6, 22.0
  k_real = SA.slope_k(v, d)
  gain, add, t = SA.SLOPE_DELIVER_GAIN, SA.SLOPE_DELIVER_ADD, SA.SLOPE_ANSWER_T
  try:
    SA.SLOPE_DELIVER_GAIN, SA.SLOPE_DELIVER_ADD, SA.SLOPE_ANSWER_T = [1.0] * len(gain), [0.0] * len(add), 0.0
    k_unity = SA.slope_k(v, d)
    d_unity = SA.slope_distance(5.0 / 3.6)
  finally:
    SA.SLOPE_DELIVER_GAIN, SA.SLOPE_DELIVER_ADD, SA.SLOPE_ANSWER_T = gain, add, t
  assert k_real < k_unity
  assert SA.slope_distance(5.0 / 3.6) < d_unity


def test_slope_light_scale_never_goes_lighter_than_the_floor():
  # sim 2026-11-23 (cases 33 / 32 / 21): a car slow for its distance got -0.15..-0.18 and crept 5-8 s at 1-3 km/h
  for kph in (25.0, 12.0, 8.0, 5.0, 3.0, 1.5):
    r = float(SA.slope_request(kph / 3.6, SA.SLOPE_K[0]))
    assert r <= max(float(np.interp(kph / 3.6, SA.SLOPE_V, SA.SLOPE_A)), SA.SLOPE_LIGHT_FLOOR) + 1e-9
    assert r <= -0.25 + 1e-9


def test_slope_wait_lift_is_no_more_than_the_need_at_crawl_speed():
  # 5 km/h, 10 m behind a standing car while the MPC asks -0.5: the old -0.30 lift stopped the car 4-7 m back
  sa = StopApproach(); v, d = 5.0 / 3.6, 10.0
  need = v ** 2 / (2.0 * (d - SA.STOP_GAP))
  outs = [sa.update(v, lead(d), -0.5, False) for _ in range(40)]
  assert sa.phase == 'wait' and min(outs[20:]) >= -need - 1e-6 and outs[-1] <= -SA.K_EARLY * need + 1e-6
  # ... and at speed the lift is the old one
  sa = StopApproach(); v, d = 50.0 / 3.6, 140.0
  outs = [sa.update(v, lead(d), -1.0, False) for _ in range(40)]
  assert sa.phase == 'wait' and min(outs[20:]) >= min(SA.WAIT_ACCEL, -SA.K_EARLY * v ** 2 / (2.0 * (d - SA.STOP_GAP))) - 1e-6


def test_slope_builds_at_the_dpcr_rate_and_stays_inside_its_bound():
  sa = StopApproach(); v = 50.0 / 3.6; outs = []
  d = SA.STOP_GAP + 0.55 * SA.slope_distance(v)                # far too fast for the distance: the slope scales up
  for _ in range(200):
    out = sa.update(v, lead(d), 0.0, False)
    outs.append(out)
    v = max(v + min(out, 0.0) * sa.dt, 0.0); d -= v * sa.dt
    if v < 20.0 / 3.6:
      break
  o = np.array(outs)
  assert o.min() >= min(SA.SLOPE_ENV_HARD_A) - 1e-9 and o.min() < -2.0          # deeper than the plain slope, bounded
  assert (-np.diff(o)).max() <= SA.J_BUILD * sa.dt + 1e-9                       # built at dpcr's own rate, no step


def test_slope_end_only_eases_and_is_kept_to_the_wheel_stop():
  for d0, kph in ((14.0, 20.0), (9.0, 12.0), (20.0, 20.0)):
    sa = StopApproach(); sa.phase = 'release'; sa.a = float(np.interp(kph / 3.6, SA.SLOPE_V, SA.SLOPE_A))
    v, d, outs = kph / 3.6, d0, []
    for k in range(4000):
      out = sa.update(v, lead(d), 0.0, False)
      outs.append((v, out))
      a_car = 0.0 if 3.0 / 3.6 < v < 3.4 / 3.6 and k % 3 else min(out, 0.0)      # a car that answers unevenly
      v = max(v + a_car * sa.dt, 0.0); d -= v * sa.dt
      if v <= 0.02:
        break
    low = np.array([o[1] for o in outs if o[0] < SA.SLOPE_EASED_V])
    low = low[int(np.argmin(low)):]                                            # (a stop that starts short builds first)
    assert (np.maximum.accumulate(low) - low).max() <= 1e-9, (d0, kph)         # once easing, no re-firming
    slow = [o[1] for o in outs if o[0] <= 0.3]
    assert len(slow) and min(slow) >= -0.37 - 1e-9 and max(slow) <= SA.SLOPE_LIGHT_FLOOR + 1e-9   # kept below 0.3 m/s too (no hand-back dip)
    # ... and SLOPE_STILL_T after the wheels stand, then back to the plan
    held = [sa.update(0.0, lead(d), 0.0, False) for _ in range(int(SA.SLOPE_STILL_T / sa.dt) - 1)]
    assert max(held) <= SA.SLOPE_LIGHT_FLOOR + 1e-9 and min(held) >= -0.37 - 1e-9
    later = [sa.update(0.0, lead(d), 0.0, False) for _ in range(40)]
    assert sa.phase in (None, 'handback') and later[-1] > held[-1]


def test_slope_adds_nothing_for_the_distance_below_5_kph():
  # the car gives half of what is asked between 8 and 3 km/h, so the room runs short: above SLOPE_REFIRM_V a really
  # short stop may be made up, below it the request only eases (item 0: nothing raises the force before the stop)
  sa = StopApproach(); sa.phase = 'release'; sa.a = -1.25
  v, d, outs = 15.0 / 3.6, 13.0, []
  for _ in range(4000):
    out = sa.update(v, lead(d), 0.0, False)
    outs.append((v, out))
    a_car = min(out, 0.0) * (0.5 if 3.0 / 3.6 < v < 8.0 / 3.6 else 0.9)
    v = max(v + a_car * sa.dt, 0.0); d -= v * sa.dt
    if v <= 0.02:
      break
  low = np.array([o[1] for o in outs if o[0] < SA.SLOPE_REFIRM_V])
  assert (np.maximum.accumulate(low) - low).max() <= 1e-9


def _creep_stop(kph, d0, gas_steps=4, a_mpc=-2.0):
  """the driver creeps up with the gas and lets go kph / d0 behind a standing car; the car gives what is asked"""
  sa = StopApproach(); v, d, outs = kph / 3.6, d0, []
  for k in range(4000):
    gas = k < gas_steps
    out = sa.update(v, lead(d), 0.3 if gas else a_mpc, gas, gas=gas)   # the gas overrides: long control is off
    if not gas:
      outs.append(out)
      v = max(v + min(out, 0.0) * sa.dt, 0.0)
    d -= v * sa.dt
    if v <= 0.02:
      break
  return np.array(outs), d


def test_slope_stop_after_a_gas_creep_is_soft():
  # owner 2026-11-23: "the stop after creeping up with the gas ... must be soft enough". The MPC answers the standing
  # car with -2.0 at once; the soft stop builds from the released gas and is decided once
  for kph, d0 in ((5.0, 6.0), (5.0, 5.0), (3.0, 4.5), (4.0, 5.0), (6.0, 7.0)):
    o, d = _creep_stop(kph, d0)
    assert o[0] >= -0.1 - SA.CREEP_J * 0.05 - 1e-9, (kph, d0)               # from ~0, not from the MPC's -2.0
    assert (-np.diff(o)).max() <= SA.CREEP_J * 0.05 + 1e-9, (kph, d0)       # built at CREEP_J
    assert o.min() >= -0.75, (kph, d0, o.min())                             # never a bite
    i = int(np.argmin(o))
    assert (np.maximum.accumulate(o[i:]) - o[i:]).max() <= 0.03, (kph, d0)  # one build, one ease
    assert d > 1.8, (kph, d0, d)                                            # and it stops


def test_slope_gas_creep_with_no_room_is_the_ordinary_stop():
  # 9 km/h let go 4.5 m behind the car: not a soft stop - the ordinary slope / the urgent rule, as before
  o, d = _creep_stop(9.0, 4.5)
  assert o.min() <= -1.5


def test_slope_without_gas_is_not_the_soft_stop():
  # the same approach with no gas pressed: the slope as it is (the soft cap is the gas creep's only)
  sa = StopApproach(); v, d, o = 9.0 / 3.6, 7.6, []
  for _ in range(400):
    out = sa.update(v, lead(d), -0.3, False)
    o.append(out); v = max(v + min(out, 0.0) * sa.dt, 0.0); d -= v * sa.dt
    if v <= 0.02:
      break
  assert not sa.creep and min(o) < -0.9


def test_slope_short_stop_is_made_up_a_little_not_put_back_on():
  # sim case 5: the car gave half of the request at 7-5.5 km/h for 1.2 s; the plan went -0.54 -> -1.29 in 0.5 s
  sa = StopApproach(); sa.phase = 'release'; sa.a = -1.0
  v, d, outs = 14.0 / 3.6, 14.0, []
  for _ in range(4000):
    out = sa.update(v, lead(d), 0.0, False)
    outs.append((v, out))
    a_car = min(out, 0.0) * (0.5 if 5.5 / 3.6 < v < 7.5 / 3.6 else 1.0)
    v = max(v + a_car * sa.dt, 0.0); d -= v * sa.dt
    if v <= 0.02:
      break
  low = np.array([o[1] for o in outs if o[0] < SA.SLOPE_EASED_V])
  low = low[int(np.argmin(low[:max(len(low) // 3, 1)])):]
  assert (np.maximum.accumulate(low) - low).max() <= SA.SLOPE_REFIRM_MAX + 1e-9   # "a little"
  assert (-np.diff(low)).max() <= SA.SLOPE_REFIRM_J * sa.dt + 1e-9               # and slowly
  assert d > SA.SLOPE_SAFE_GAP


def test_radar_lag_distance_is_brought_forward_at_the_closing_speed():
  # radarState is RADAR_LAG old: closing at 5 m/s on a standing lead the car is 0.95 m nearer than it says
  assert SA._Now(lead(10.0), 5.0).dRel == pytest.approx(10.0 - 5.0 * SA.RADAR_LAG)
  assert SA._Now(lead(10.0, v=3.0), 5.0).dRel == pytest.approx(10.0 - 2.0 * SA.RADAR_LAG)
  assert SA._Now(lead(10.0, v=6.0), 5.0).dRel == 10.0          # a lead pulling away: nothing taken off, nothing added
  assert SA._Now(lead(10.0), 0.0).dRel == 10.0                 # standing: the radar distance itself
  assert SA._Now(lead(0.5), 5.0).dRel > 0.0
  n = SA._Now(N(status=True, dRel=8.0, vLead=0.0, aLeadK=-1.0), 2.0)
  assert n.aLeadK == -1.0 and n.status and n.vLead == 0.0      # everything else as radard gives it


def test_radar_lag_stop_ends_where_the_true_distance_says(monkeypatch):
  # the same approach three ways: the true distance (no lag anywhere), a late radar taken as it is, a late radar
  # brought forward. Taken as it is the car plans on room it does not have and ends short.
  def run(lag_radar, lag_code):
    monkeypatch.setattr(SA, 'RADAR_LAG', lag_code)
    sa = StopApproach(); v, d, hist = 30.0 / 3.6, 45.0, []
    for _ in range(6000):
      hist.append(d)
      seen = hist[max(len(hist) - 1 - int(round(lag_radar / sa.dt)), 0)]
      out = sa.update(v, lead(seen), -0.2, False)
      v = max(v + min(out, 0.0) * sa.dt, 0.0); d -= v * sa.dt
      if v <= 0.02:
        break
    return d
  true, late, fixed = run(0.0, 0.0), run(0.19, 0.0), run(0.19, 0.19)
  assert late < true - 0.10
  assert abs(fixed - true) < abs(late - true) and abs(fixed - true) < 0.10


def _crawl_run(v, d, n=3000, give=lambda v, out: out):
  sa = StopApproach(); sa.phase = 'release'; sa.a = -0.3
  rows = []
  for _ in range(n):
    out = sa.update(v, lead(d), -0.3, False)
    rows.append((v, d, out, sa.crawl))
    v = max(v + give(v, out) * sa.dt, 0.0); d -= v * sa.dt
    if v <= 0.02:
      break
  return sa, np.array(rows)


def test_slope_crawls_on_to_the_stop_point_instead_of_stopping_far_back():
  # route 0000000a 23:14:13: 5 km/h with 9.2 m to a standing lead; the Cross stood at 5.6 m. Now the brake is let go
  # and the car held near CRAWL_V until the slope's own distance is left
  sa, r = _crawl_run(5.0 / 3.6, 9.2)
  assert r[:, 3].any()
  c = r[r[:, 3] > 0]
  assert c[:, 2].max() <= SA.CRAWL_A[1] + 1e-9 and c[:, 2].min() >= SA.CRAWL_A[0] - 1e-9      # a little push, never a launch
  assert np.abs(np.diff(r[:, 2])).max() <= max(SA.CRAWL_J, SA.SLOPE_J_BUILD[-1], SA.SLOPE_J_EASE) * sa.dt + 1e-9   # never a step
  assert c[len(c) // 2:, 0].max() < 4.5 / 3.6 and c[len(c) // 2:, 0].min() > 2.0 / 3.6           # held near CRAWL_V
  assert not r[-1, 3] and abs(r[-1, 1] - SA.STOP_GAP) < 0.6                                     # the slope ends it near the stop point


def test_slope_crawl_is_only_for_a_slow_car_with_room_and_never_from_rest():
  sa = StopApproach(); sa.phase = 'release'; sa.a = -0.3
  sa.update(4.0 / 3.6, lead(4.6), -0.3, False); assert not sa.crawl      # the slope's own distance is all that is left
  sa = StopApproach(); sa.phase = 'release'; sa.a = -0.8
  sa.update(12.0 / 3.6, lead(30.0), -0.8, False); assert not sa.crawl    # a faster approach is the slope's
  sa = StopApproach(); sa.phase = 'release'; sa.a = -0.3
  out = sa.update(0.2, lead(8.0), -0.3, False); assert not sa.crawl and out <= 0.0   # (nearly) stopped far back: stays
  sa = StopApproach(); sa.phase = 'release'; sa.a = -0.1
  sa.update(4.0 / 3.6, lead(9.0), -0.1, False, gas=True); assert not sa.crawl        # the driver's gas creep has its own stop
  sa = StopApproach()
  sa.update(4.0 / 3.6, lead(9.0), -0.3, False); assert sa.crawl
  sa.update(4.0 / 3.6, lead(9.0, v=2.0), -0.3, False); assert not sa.crawl            # the lead moves: back to the plan


def test_slope_counts_on_the_landing():
  # end_force_limit lets the pedal come up REL_T before the stop (owner's template 2026-11-26): the car gives less
  # over the last km/h, the slope's distance from low speed is the longer one - and nothing changes above it
  plain = 0.37 * float(np.interp(0.1, SA.SLOPE_DELIVER_V, SA.SLOPE_DELIVER_GAIN))
  assert float(SA.slope_deliver(0.1, -0.37)) == pytest.approx(SA.REL_FRAC * plain, abs=0.01)
  assert float(SA.slope_deliver(0.1, -0.37)) < plain
  for kph in (2.0, 3.5, 8.0, 20.0):
    v = kph / 3.6
    want = 0.6 * float(np.interp(v, SA.SLOPE_DELIVER_V, SA.SLOPE_DELIVER_GAIN)) + float(np.interp(v, SA.SLOPE_DELIVER_V, SA.SLOPE_DELIVER_ADD))
    assert float(SA.slope_deliver(v, -0.6)) == pytest.approx(want)


def test_stopping_lead_is_not_given_a_long_roll_on_a_soft_decel_estimate():
  # route 0000001e 17:15:01: lead 9.6 km/h, aLeadK -0.56 (lagging), really stopping at about -2 within ~1.5 m
  from types import SimpleNamespace as NS
  from dragonpilot.selfdrive.controls.lib import stop_approach as sa
  lead = NS(status=True, dRel=9.4, vLead=9.6 / 3.6, aLeadK=-0.56)
  d = sa._stop_point(lead, True)
  assert abs(d - (9.4 + (9.6 / 3.6) ** 2 / (2.0 * 1.5))) < 1e-6 and d < 9.4 + 2.5   # was 9.4 + 6.4
  # a lead that brakes harder than the floor is taken as it is, and the latch / unlatch rules are unchanged
  hard = NS(status=True, dRel=9.4, vLead=9.6 / 3.6, aLeadK=-2.0)
  assert abs(sa._stop_point(hard, True) - (9.4 + (9.6 / 3.6) ** 2 / 4.0)) < 1e-6
  assert sa._stop_point(NS(status=True, dRel=9.4, vLead=9.6 / 3.6, aLeadK=-0.2), True) is None    # braking less than A_KEEP
  assert sa._stop_point(NS(status=True, dRel=9.4, vLead=9.6 / 3.6, aLeadK=-0.4), False) is None   # not latched below A_STOPPING
  first = sa._stop_point(NS(status=True, dRel=9.4, vLead=2.0, aLeadK=-0.6), False)                # the latch itself: as before
  assert abs(first - (9.4 + 4.0 / 1.2)) < 1e-6
