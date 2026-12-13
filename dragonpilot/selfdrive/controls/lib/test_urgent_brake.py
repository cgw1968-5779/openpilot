from types import SimpleNamespace as N

from dragonpilot.selfdrive.controls.lib import urgent_brake as U

DT = 0.05
KPH = 1 / 3.6


def lead(d, v_kph, a=0.0, status=True):
  return N(status=status, dRel=d, vLead=v_kph * KPH, aLeadK=a)


def test_f8_0039_switches_to_full_brake_at_once():
  # route f8 00:39:02.5: 58 km/h, lead 27.4 m at 45.6 km/h braking -2.54 -> need ~2.7
  ub = U.UrgentBrake(DT)
  first = ub.update(57.6 * KPH, lead(27.4, 45.6, -2.54), -2.07, False)
  assert ub.active and first > U.ACCEL_MIN                          # soft start first (owner: every brake starts soft)
  outs = [ub.update(57.6 * KPH, lead(27.4, 45.6, -2.54), -2.07, False) for _ in range(3)]
  assert 2.6 < ub.switch.need < U.NEED_FULL and outs[-1] < -3.0      # between NEED_PROP and NEED_FULL: nearly all of it
  # 0.2 s on the lead brakes -4.4 (as it did): need >= NEED_FULL, the maximum
  outs = [ub.update(57.0 * KPH, lead(26.5, 43.0, -4.4), -2.3, False) for _ in range(2)]
  assert ub.switch.need >= U.NEED_FULL and outs[-1] == U.ACCEL_MIN


def test_normal_following_and_a_firm_lead_brake_do_not_switch():
  ub = U.UrgentBrake(DT)
  # 58 km/h, 2.5 s gap (40.3 m), lead braking -2.0 from the same speed: need ~1.3 (at 1.8 s this is the f8 regime)
  assert ub.update(58 * KPH, lead(40.3, 58, -2.0), -1.2, False) == -1.2
  # steady following / lead faster
  ub = U.UrgentBrake(DT)
  assert ub.update(58 * KPH, lead(29.5, 58, 0.0), 0.1, False) == 0.1
  # below 40 km/h never
  ub = U.UrgentBrake(DT)
  ub.switch.prev_d = 8.3                                                  # tracked before (not a cut-in)
  assert -2.65 - 1e-6 <= ub.update(35 * KPH, lead(8.0, 10, -3.0), -2.5, False) <= -2.5   # only the required-decel floor's build
  assert not ub.active
  assert not ub.active


def test_stopped_lead_needs_more():
  ub = U.UrgentBrake(DT)
  v = 50 * KPH  # need = v^2 / 2 / (d - 3.2 - v 0.5)
  assert ub.update(v, lead(45.0, 0), -2.0, False) == -2.0          # need ~2.8 < 3.0: the stop target's job
  ub.update(v, lead(38.0, 0), -2.0, False)
  assert ub.active                                                 # need ~3.5 > 3.0


def test_off_and_smooth_handback():
  ub = U.UrgentBrake(DT)
  for _ in range(4):
    a_on = ub.update(57.6 * KPH, lead(27.4, 45.6, -2.54), -2.07, False)
  out = ub.update(30 * KPH, lead(30.0, 30, 0.0), -1.0, False)     # need gone -> hand back at J_HANDBACK
  assert a_on < -3.0 and not ub.active and abs(out - (a_on + U.J_HANDBACK * DT)) < 1e-9
  for _ in range(100):
    out = ub.update(30 * KPH, lead(30.0, 30, 0.0), -1.0, False)
  assert out == -1.0
  ub.update(57.6 * KPH, lead(27.4, 45.6, -2.54), -2.07, False)
  assert ub.update(57.6 * KPH, lead(27.4, 45.6, -2.54), 0.3, True) == 0.3   # disengaged: untouched


def test_f8_regime_switches_earlier():
  # f8 00:39:02.25: 58 km/h, 28.2 m (1.75 s), lead 51 km/h, aLeadK -1.75 -> on (need alone ~2.0 not yet)
  ub = U.UrgentBrake(DT)
  ub.update(58.4 * KPH, lead(28.2, 51, -1.75), -0.5, False)
  assert ub.active
  # same lead decel with a 2.5 s gap, or at 45 km/h: not the regime
  for v, d in ((58.4, 40.6), (45.0, 20.0)):
    ub = U.UrgentBrake(DT)
    assert -0.65 - 1e-6 <= ub.update(v * KPH, lead(d, v - 7, -1.75), -0.5, False) <= -0.5   # only the required-decel floor's build
    assert not ub.active


def test_cut_in_skips_the_soft_start():
  # following 40 m back at 60 km/h; a car cuts in 12 m ahead at 40 km/h (0.72 s, need ~2.6): full brake at once
  ub = U.UrgentBrake(DT)
  ub.update(60 * KPH, lead(40.0, 60), 0.0, False)
  assert ub.update(60 * KPH, lead(12.0, 40), -0.5, False) == U.ACCEL_MIN
  # the same jump but the new car is faster (no need): nothing
  ub = U.UrgentBrake(DT)
  ub.update(60 * KPH, lead(40.0, 60), 0.0, False)
  assert ub.update(60 * KPH, lead(12.0, 65), 0.1, False) == 0.1
  # a lead closing in normally (no jump) starts soft
  ub = U.UrgentBrake(DT)
  ub.switch.prev_d = 12.3
  ub.update(60 * KPH, lead(12.0, 40), -0.5, False)                 # need ~2.6, tracked closing in (no jump)
  assert ub.active and ub.a > U.ACCEL_MIN



def test_fe_1417_cut_in_lead_slowing_brakes_in_proportion():
  # route fe 14:17:20.5: 101 km/h, 43.8 m (1.56 s), lead 94 km/h, aLeadK -1.93 -> regime on, need ~1.9:
  # soft start, then the need itself (about -1.9), not the full -3.5
  ub = U.UrgentBrake(DT)
  ld = lead(43.8, 94.1, -1.93)
  outs = [ub.update(100.8 * KPH, ld, -0.21, False) for _ in range(20)]
  assert ub.active
  assert outs[1] >= -0.21 - 2 * U.SOFT_J * DT - 1e-9                # first 0.1 s soft
  need = ub.switch.need
  assert 1.7 < need < 2.2
  assert abs(outs[-1] + need / U.DELIVER) < 0.05                   # settles where the car's own decel is the need
  assert min(outs) > U.ACCEL_MIN + 0.5
  steps = [outs[i] - outs[i + 1] for i in range(len(outs) - 1)]
  assert max(steps) <= 15.0 * DT + 1e-9                           # built at <= J(need)


def test_need_falling_eases_off():
  ub = U.UrgentBrake(DT)
  for _ in range(20):
    ub.update(100.8 * KPH, lead(43.8, 94.1, -1.93), -0.21, False)
  a0 = ub.a
  out = ub.update(100.8 * KPH, lead(43.8, 94.1, -1.6), -0.21, False)  # need ~1.6: still on, lighter target
  assert ub.active and a0 < out <= a0 + U.J_EASE * DT + 1e-9


def test_1208_0914_no_step_at_the_full_brake_need():
  # route 00000024 12-08 09:14:55: 57 km/h, 31 m, the need hovering at 2.45. The brake built toward is the need, and a
  # need just over NEED_PROP adds only a little - no step to the full brake
  def settled(d):
    ub = U.UrgentBrake(DT)
    for _ in range(40):
      out = ub.update(54.4 * KPH, lead(d, 40.9, -2.35), -1.9, False)
    return ub.switch.need, out
  n1, o1 = settled(30.0)
  n2, o2 = settled(28.9)
  assert 2.3 < n1 < U.NEED_PROP < n2 < 2.6
  assert abs(o1 + n1 / U.DELIVER) < 1e-6   # the car answers this brake with DELIVER x the request
  assert o1 - 0.5 < o2 < o1
  # and never lighter than the plan
  ub = U.UrgentBrake(DT)
  outs = [ub.update(54.4 * KPH, lead(30.0, 40.9, -2.35), -2.47, False) for _ in range(10)]
  assert min(outs) <= -2.47 and all(o <= -2.47 + 1e-9 for o in outs)


def test_1213_0935_a_moderate_need_builds_slowly_and_the_car_gets_the_need():
  # route 0000002d 12-13 09:35:37: 99 km/h, 44.6 m, lead 91 km/h, aLeadK -1.75..-1.9 -> regime on, need 1.8..2.0. The
  # plan went -0.82 -> -1.95 in 0.15 s (9.8 m/s^3) and the car gave -2.37. Now 3 m/s^3 toward need / DELIVER.
  ub = U.UrgentBrake(DT)
  outs = [ub.update(99.4 * KPH, lead(44.6, 91.2, -1.85), -0.48, False) for _ in range(30)]
  assert ub.active and 1.8 < ub.switch.need < 2.0
  steps = [a - b for a, b in zip(outs[:-1], outs[1:])]
  assert max(steps) <= 3.0 * DT + 1e-9                      # never faster than the soft start / 3 m/s^3
  assert abs(outs[-1] + ub.switch.need / U.DELIVER) < 1e-6
  assert outs[4] > -1.3 and outs[12] < -1.6                 # 0.25 s after switching on still building (was -1.95), there by 0.6 s


def test_a_rising_need_still_gets_the_fast_build_and_the_full_brake():
  assert float(U.np.interp(2.5, U.J_NEED_BP, U.J_NEED_V)) == 15.0
  ub = U.UrgentBrake(DT)
  for _ in range(20):
    out = ub.update(58 * KPH, lead(22.0, 40.0, -4.5), -1.0, False)
  assert ub.switch.need >= U.NEED_FULL and out == U.ACCEL_MIN


def test_1213_1107_a_braking_lead_gets_the_required_decel_before_the_plan_catches_up():
  # route 00000030 11:07: 28 km/h, 16 m, the lead's radar speed falling 1.7 m/s^2 while aLeadK still says -0.6
  ub = U.UrgentBrake(0.05)
  v_lead, a = 28.0, -0.2
  for _ in range(16):   # 0.8 s
    v_lead -= 1.7 * 3.6 * 0.05
    a = ub.update(28.0 / 3.6, lead(16.0, v_lead, a=-0.6), -0.2, False)
  assert not ub.switch.active
  assert -1.3 < a < -0.7                      # the plan alone: -0.2
  # builds without a step
  ub = U.UrgentBrake(0.05)
  v_lead, prev = 28.0, -0.2
  for _ in range(16):
    v_lead -= 1.7 * 3.6 * 0.05
    a = ub.update(28.0 / 3.6, lead(16.0, v_lead, a=-0.6), -0.2, False)
    assert prev - a <= U.FLOOR_J_ON * 0.05 + 1e-6
    prev = a


def test_the_floor_is_never_lighter_than_the_plan_and_leaves_a_steady_lead_alone():
  ub = U.UrgentBrake(0.05)
  for _ in range(40):
    assert ub.update(60.0 / 3.6, lead(40.0, 60.0, a=-0.3), -0.15, False) == -0.15   # a lead barely slowing: no floor
  ub = U.UrgentBrake(0.05)
  v_lead = 30.0
  for _ in range(20):
    v_lead -= 2.0 * 3.6 * 0.05
    assert ub.update(30.0 / 3.6, lead(16.0, v_lead, a=-2.0), -3.0, False) == -3.0   # the plan is already firmer


def test_the_floor_is_gone_at_the_stop_end_and_eases_out_slowly():
  ub = U.UrgentBrake(0.05)
  v_lead = 8.0
  for _ in range(20):
    v_lead = max(v_lead - 1.5 * 3.6 * 0.05, 0.0)
    assert ub.update(7.0 / 3.6, lead(5.0, v_lead, a=-1.5), -0.4, False) == -0.4     # below FLOOR_V_BP[0]: stop_approach's
  ub = U.UrgentBrake(0.05)
  v_lead = 28.0
  for _ in range(16):
    v_lead -= 1.7 * 3.6 * 0.05
    a = ub.update(28.0 / 3.6, lead(16.0, v_lead, a=-1.7), -0.2, False)
  a2 = ub.update(28.0 / 3.6, lead(16.0, v_lead, a=0.0, status=False), -0.2, False)   # lead lost: reset, the plan
  assert a2 == -0.2
  ub = U.UrgentBrake(0.05)
  v_lead = 28.0
  for _ in range(16):
    v_lead -= 1.7 * 3.6 * 0.05
    a = ub.update(28.0 / 3.6, lead(16.0, v_lead, a=-1.7), -0.2, False)
  for _ in range(12):   # the lead stops braking: the floor eases at FLOOR_J_OFF, no drop
    a_next = ub.update(28.0 / 3.6, lead(16.0, v_lead, a=0.0), -0.2, False)
    assert a_next - a <= U.FLOOR_J_OFF * 0.05 + 1e-6
    a = a_next


def test_the_floor_ignores_a_radar_track_switch_a_highway_lead_and_speed_noise():
  def tl(d, v_kph, a, tid):
    x = lead(d, v_kph, a=a)
    x.radarTrackId = tid
    return x
  # 110 km/h: the lead track switches to a slower car further ahead (speed 115 -> 106 in one frame): not a brake
  ub = U.UrgentBrake(0.05)
  for i in range(20):
    assert ub.update(110 * KPH, tl(118.0, 115, -0.4, 7), 0.03, False) == 0.03
  for i in range(20):
    assert ub.update(110 * KPH, tl(99.0 - 0.05 * i, 106, -0.4, 9), 0.03, False) == 0.03
  # the same track id but a distance step the closing speed does not explain: the window starts again
  ub = U.UrgentBrake(0.05)
  for i in range(20):
    ub.update(110 * KPH, tl(118.0, 115, -0.4, 7), 0.03, False)
  assert ub.update(110 * KPH, tl(99.0, 106, -0.4, 7), 0.03, False) == 0.03
  # a highway lead touching its brake (-1.0 at 100 km/h: 27 s from standing): no floor
  ub = U.UrgentBrake(0.05)
  v_lead = 100.0
  for i in range(20):
    v_lead -= 1.0 * 3.6 * 0.05
    assert ub.update(100 * KPH, tl(45.0, v_lead, -1.0, 3), -0.3, False) == -0.3
  # speed noise while the radar's own estimate shows no brake
  ub = U.UrgentBrake(0.05)
  for i in range(40):
    assert ub.update(30 * KPH, tl(16.0, 30.0 - (2.0 if i % 9 == 8 else 0.0), 0.0, 3), -0.1, False) == -0.1
