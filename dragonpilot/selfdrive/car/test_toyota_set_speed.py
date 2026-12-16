"""dppb: Toyota (Corolla Altis Hybrid TSS2) software set speed (copy of dpcr's tests, Altis dial numbers), ported from sunnypilot tncr1 test_toyota_software_cruise.py and
test_cruise_stalk_buttons.py: short press +/-5 on openpilot's own target, long press only moves the PCM ceiling,
target capped at PCM + headroom, CANCEL/RES keep the target, dial calibration on the HUD."""
import unittest

from cereal import car
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import VCruiseHelper, V_CRUISE_UNSET
from opendbc.car.toyota.software_set_speed import CruiseStalk, software_set_speed
from dragonpilot.selfdrive.car.toyota_set_speed import (TOYOTA_PCM_SET_SPEED_HEADROOM_KPH, TOYOTA_VIRTUAL_CRUISE_LONG_PRESS,
                                                        toyota_dial_from_canonical, toyota_canonical_from_dial,
                                                        pcm_ceiling_base_kph)

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type

PCM_KPH = 60.      # the Altis PCM's own set speed after a SET (11-05 route: 60 -> 65 on the dash)
PCM_DIAL_KPH = 65. # what the cluster shows for it (UI_SET_SPEED)
# the Altis PCM while a button is HELD (192 rlog segments 12-06 / 12-16): one step at the press, the next 0.76-0.85 s
# later, then every 0.29-0.30 s. (Until 2026-12-16 this said 45 / 35 frames: those were quick taps run together.)
PCM_REPEAT_FIRST = 80
PCM_REPEAT = 30


def cross_cp(**kw):
  d = dict(brand="toyota", carFingerprint="TOYOTA_COROLLA_TSS2", pcmCruise=True, openpilotLongitudinalControl=True)
  d.update(kw)
  return car.CarParams.new_message(**d)


class TestGate(unittest.TestCase):
  def test_only_cross_with_op_long(self):
    self.assertTrue(software_set_speed(cross_cp()))
    self.assertFalse(software_set_speed(cross_cp(openpilotLongitudinalControl=False)))
    self.assertFalse(software_set_speed(cross_cp(carFingerprint="TOYOTA_RAV4_TSS2")))
    self.assertIsNone(VCruiseHelper(cross_cp(carFingerprint="TOYOTA_RAV4_TSS2")).toyota_sss)


class TestToyotaSoftwareCruise(unittest.TestCase):
  def setUp(self):
    self.helper = VCruiseHelper(cross_cp())
    self.assertIsNotNone(self.helper.toyota_sss)
    self.pcm_kph = PCM_KPH
    self.pcm_dial_kph = PCM_DIAL_KPH
    self.engaged = True
    self.v_ego_kph = 60.
    self.held = None  # button the simulated PCM sees held
    self.held_frames = 0

  def cs(self, events=()):
    CS = car.CarState.new_message()
    CS.cruiseState.standstill = getattr(self, 'standstill', False)
    CS.cruiseState.available = True
    CS.cruiseState.enabled = self.engaged
    CS.cruiseState.speed = self.pcm_kph * CV.KPH_TO_MS
    CS.cruiseState.speedCluster = self.pcm_dial_kph * CV.KPH_TO_MS
    CS.vEgo = self.v_ego_kph * CV.KPH_TO_MS
    CS.buttonEvents = [ButtonEvent.new_message(type=t, pressed=p) for t, p in events]
    return CS

  def pcm_step(self, button):
    # the Altis PCM: 5 km/h on its dash per step, 30 minimum (pcm = dial line 11-05)
    d = 5. if button == ButtonType.accelCruise else -5.
    self.pcm_dial_kph = max(30., self.pcm_dial_kph + d)
    self.pcm_kph = round(toyota_canonical_from_dial(self.pcm_dial_kph))

  def pcm_sim(self, enabled, events):
    # simulated Altis PCM (route 190 / 19c): steps once on the press, then again every ~0.35 s while held
    for t, p in events:
      if t not in (ButtonType.accelCruise, ButtonType.decelCruise):
        continue
      if p:
        self.held, self.held_frames = t, 0
        if enabled and self.engaged:
          self.pcm_step(t)
      elif self.held == t:
        self.held = None
    if self.held is not None and not events:
      self.held_frames += 1
      if enabled and self.engaged and self.held_frames >= PCM_REPEAT_FIRST and \
         (self.held_frames - PCM_REPEAT_FIRST) % PCM_REPEAT == 0:
        self.pcm_step(self.held)

  def step(self, enabled=True, events=(), n=1):
    for _ in range(n):
      self.pcm_sim(enabled, events)
      self.helper.update_v_cruise(self.cs(events), enabled, is_metric=True)
      if enabled and self.engaged and 0 < self.helper.v_cruise_cluster_kph < 250 and self.helper.v_cruise_kph > 0:
        self.assertEqual(self.helper.v_cruise_cluster_kph, self.pcm_dial_kph)  # C3X == dash, every frame
      events = ()

  def engage_with_set(self):
    self.engaged = True
    self.step(enabled=False, events=[(ButtonType.decelCruise, True)])
    self.step(enabled=False, events=[(ButtonType.decelCruise, False)])
    self.step(enabled=True, n=3)

  def quick_taps(self, button, n, every=25, tail=50):
    # n quick taps as the car reports them: its stalk bit is stretched to ~0.5 s per press, so taps closer than that
    # run together into ONE continuous press; the PCM steps once per tap and does not auto-repeat
    self.step(events=[(button, True)])
    for _ in range(n - 1):
      self.step(n=every - 1)
      self.held_frames = 0
      self.pcm_step(button)
      self.step()
    self.step(n=tail - 1)
    self.step(events=[(button, False)])

  def tap(self, button, hold_frames=5):
    self.step(events=[(button, True)])
    self.step(n=hold_frames - 1)
    self.step(events=[(button, False)])

  def test_dial_calibration_round_trips(self):
    for dial in (30., 55., 80., 100., 120.):
      self.assertAlmostEqual(toyota_dial_from_canonical(toyota_canonical_from_dial(dial)), dial, places=6)
    # Altis PCM pairs (11-05): the canonical target is the PCM speed itself
    for pcm, dial in ((26., 30.), (31., 35.), (36., 40.), (41., 45.), (45., 50.), (50., 55.), (55., 60.), (60., 65.)):
      self.assertAlmostEqual(toyota_canonical_from_dial(dial), pcm, delta=0.5)

  def test_set_mirrors_pcm_on_dial_calibration(self):
    self.engage_with_set()
    self.assertEqual(self.helper.v_cruise_cluster_kph, PCM_DIAL_KPH)
    self.assertAlmostEqual(self.helper.v_cruise_kph, toyota_canonical_from_dial(PCM_DIAL_KPH), delta=0.1)
    self.assertAlmostEqual(self.helper.v_cruise_kph, PCM_KPH, delta=0.1)  # drives exactly the PCM speed, as before

  def test_engaging_press_is_not_a_set_speed_change(self):
    self.engage_with_set()
    self.assertEqual(self.helper.v_cruise_cluster_kph, PCM_DIAL_KPH)  # the SET/- that engaged did not step to 85

  def test_short_press_steps_the_display_by_the_increment(self):
    self.engage_with_set()
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 70.)
    self.assertAlmostEqual(self.helper.v_cruise_kph, toyota_canonical_from_dial(70.), delta=0.1)
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 65.)
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 60.)

  def test_rapid_taps_accumulate(self):
    self.engage_with_set()
    for _ in range(3):
      self.tap(ButtonType.decelCruise, hold_frames=3)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 50.)
    self.tap(ButtonType.accelCruise, hold_frames=2)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 55.)

  def test_press_and_release_in_one_cycle_counts(self):
    self.engage_with_set()
    self.step(events=[(ButtonType.decelCruise, True)])
    self.step(events=[(ButtonType.decelCruise, False), (ButtonType.decelCruise, True)])
    self.step(events=[(ButtonType.decelCruise, False)])
    self.assertEqual(self.helper.v_cruise_cluster_kph, 55.)

  def test_a_run_of_short_minus_stops_at_30_and_a_separate_tap_goes_to_0(self):
    # owner 2026-12-16: repeated short - presses only step -5 and must not end at 0; from 30 a press of its own
    # (not part of the run) goes straight to 0
    self.engage_with_set()
    seen = []
    for _ in range(25):
      self.tap(ButtonType.decelCruise, hold_frames=3)
      self.step(n=30)                                                 # taps 0.3 s apart
      seen.append(self.helper.v_cruise_cluster_kph)
    self.assertEqual([x for x in seen if x < 41][:4], [40., 35., 30., 30.])
    self.assertEqual(seen[-1], 30.)
    self.assertGreater(self.helper.v_cruise_kph, 20.)
    for gap in (60, 100, 140):                                        # still a run: less than 1.5 s after the last one
      self.step(n=gap - 30 if gap == 60 else gap)
      self.tap(ButtonType.decelCruise, hold_frames=20)
      self.assertEqual(self.helper.v_cruise_cluster_kph, 30.)
    self.step(n=160)                                                  # a pause, then one tap of its own
    self.tap(ButtonType.decelCruise, hold_frames=20)
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 0.)
    self.v_ego_kph = 10.  # rolling: RES/+ from 0 goes straight back to the ceiling
    self.tap(ButtonType.accelCruise)
    self.assertAlmostEqual(self.helper.v_cruise_kph, pcm_ceiling_base_kph(self.cs(), True), delta=0.15)

  def test_one_tap_at_30_goes_to_0_and_a_long_press_from_30_too(self):
    self.pcm_kph, self.pcm_dial_kph = 26., 30.
    self.engage_with_set()
    self.step(n=200)
    self.tap(ButtonType.decelCruise, hold_frames=20)
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.setUp()
    self.pcm_kph, self.pcm_dial_kph = 26., 30.
    self.engage_with_set()
    self.long_press(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 0.)

  def test_set_at_pcm_minimum_mirrors_the_dial(self):
    # PCM SET at dial 30 (canonical 25.7): no 30 km/h canonical floor any more, the HUD shows the dash's 30
    self.pcm_kph, self.pcm_dial_kph = 26., 30.
    self.engage_with_set()
    self.assertEqual(self.helper.v_cruise_cluster_kph, 30.)
    self.assertAlmostEqual(self.helper.v_cruise_kph, toyota_canonical_from_dial(30.), delta=0.1)

  def long_press(self, button, frames=180):
    self.step(events=[(button, True)])
    self.step(n=frames)
    self.step(events=[(button, False)])

  def test_long_press_minus_goes_to_zero_at_any_speed(self):
    # owner 2026-11-17: hold - for 1 s at any speed -> the stop target 0 at once; the dash keeps the PCM's own number
    # (the RES ceiling), and RES goes back to it
    for pcm, dial in ((63., 68.), (120., 127.), (36., 40.)):
      self.setUp()
      self.pcm_kph, self.pcm_dial_kph = pcm, dial
      self.engage_with_set()
      self.long_press(ButtonType.decelCruise, frames=40 * PCM_REPEAT)
      self.assertEqual(self.helper.v_cruise_kph, 0.)
      self.tap(ButtonType.accelCruise)
      self.assertAlmostEqual(self.helper.v_cruise_kph, pcm_ceiling_base_kph(self.cs(), True), delta=0.15)

  def test_minus_held_under_one_second_still_mirrors_the_pcm(self):
    self.pcm_kph, self.pcm_dial_kph = 103., 110.
    self.engage_with_set()
    self.tap(ButtonType.decelCruise, hold_frames=PCM_REPEAT_FIRST - 10)   # released before the PCM's auto-repeat
    self.assertGreater(self.helper.v_cruise_kph, 0.)
    self.assertEqual(self.helper.v_cruise_cluster_kph, self.pcm_dial_kph)

  def test_half_second_press_that_steps_the_pcm_twice(self):
    # route 19c (dppb fc084b1f) 11:48: a ~0.5 s - press moved the dash 110 -> 100 but the C3X only 110 -> 105
    self.pcm_kph, self.pcm_dial_kph = 103., 110.
    self.engage_with_set()
    self.quick_taps(ButtonType.decelCruise, 2, every=40, tail=10)
    self.assertEqual(self.pcm_dial_kph, 100.)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 100.)
    self.quick_taps(ButtonType.accelCruise, 2, every=40, tail=10)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 110.)

  def test_quick_taps_that_run_together_are_not_a_long_press(self):
    # owner 2026-12-16, route 0000020f 17:16:21 / 17:16:35 on 16f3e19d8: "three quick presses and it jumps to 0 again"
    # (55 -> 35 -> 0 and 70 -> 50 -> 0 within 1 s). The stalk bit stays "pressed" through quick taps.
    for n, every in ((3, 25), (4, 30), (5, 25), (7, 22), (6, 43), (4, 56)):
      self.setUp()
      self.pcm_kph, self.pcm_dial_kph = 103., 110.
      self.engage_with_set()
      self.quick_taps(ButtonType.decelCruise, n, every=every)
      self.assertEqual(self.helper.v_cruise_cluster_kph, 110. - 5 * n, msg=(n, every))
      self.assertGreater(self.helper.v_cruise_kph, 0., msg=(n, every))

  def test_taps_then_a_hold_is_a_long_press_at_the_pcm_auto_repeat(self):
    # route 1f6 (12-16): three quick taps, then the last one kept down - the PCM's first auto-repeat 0.82 s later
    self.pcm_kph, self.pcm_dial_kph = 103., 110.
    self.engage_with_set()
    self.step(events=[(ButtonType.decelCruise, True)])
    for _ in range(2):
      self.step(n=18)
      self.held_frames = 0
      self.pcm_step(ButtonType.decelCruise)
      self.step()
    self.step(n=PCM_REPEAT_FIRST - 5)
    self.assertGreater(self.helper.v_cruise_kph, 0.)                  # still only taps
    self.step(n=10)                                                    # the auto-repeat step
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.step(events=[(ButtonType.decelCruise, False)])
    self.assertEqual(self.helper.v_cruise_kph, 0.)

  def test_a_hold_whose_first_pcm_step_comes_late_is_a_long_press(self):
    # routes 204 / 1fa (12-16): no step at the press, the first 0.56-0.61 s after it, then every 0.3 s
    self.pcm_kph, self.pcm_dial_kph = 45., 50.
    self.engage_with_set()
    self.step(n=200)
    self.held = None
    self.helper.update_v_cruise(self.cs([(ButtonType.decelCruise, True)]), True, is_metric=True)   # the PCM does not step
    for _ in range(55):
      self.helper.update_v_cruise(self.cs(), True, is_metric=True)
    self.assertGreater(self.helper.v_cruise_kph, 0.)
    self.pcm_step(ButtonType.decelCruise)
    self.helper.update_v_cruise(self.cs(), True, is_metric=True)
    self.assertEqual(self.helper.v_cruise_kph, 0.)

  def test_a_run_of_quick_taps_onto_30_stays_at_30(self):
    self.pcm_kph, self.pcm_dial_kph = 41., 45.
    self.engage_with_set()
    self.step(n=200)
    self.quick_taps(ButtonType.decelCruise, 6, every=25)             # 45 -> 30 and three taps more, one 1.75 s "press"
    self.assertEqual(self.helper.v_cruise_cluster_kph, 30.)
    self.assertGreater(self.helper.v_cruise_kph, 20.)

  def test_long_press_minus_at_30_or_35(self):
    # 35 or 30: a long - goes to 0 as well; at 0 it stays 0
    self.engage_with_set()
    while self.helper.v_cruise_cluster_kph > 35.:
      self.tap(ButtonType.decelCruise, hold_frames=3)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 35.)
    self.long_press(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.long_press(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_kph, 0.)

  def test_res_from_zero_stopped_without_standstill_flag_returns_to_the_ceiling(self):
    # Altis route 190: the PCM never sets cruiseState.standstill while openpilot holds the car -> RES stepped 5, 10
    self.engage_with_set()
    self.long_press(ButtonType.decelCruise)   # to the stop target 0
    self.v_ego_kph, self.standstill = 0., False
    self.tap(ButtonType.accelCruise)
    self.assertAlmostEqual(self.helper.v_cruise_kph, pcm_ceiling_base_kph(self.cs(), True), delta=0.15)

  def test_long_res_from_zero_returns_to_the_raised_ceiling(self):
    for v, standstill in ((0., False), (0., True), (14., False)):
      self.setUp()
      self.engage_with_set()
      self.long_press(ButtonType.decelCruise)   # to the stop target 0
      self.v_ego_kph, self.standstill = v, standstill
      self.pcm_kph, self.pcm_dial_kph = 26., 30.  # the Altis PCM is at its 30 minimum after going down
      self.step(events=[(ButtonType.accelCruise, True)])
      self.step(n=TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 50)
      self.pcm_kph, self.pcm_dial_kph = 41., 45.  # the PCM climbed its own number while held
      self.step(events=[(ButtonType.accelCruise, False)])
      self.assertAlmostEqual(self.helper.v_cruise_kph, pcm_ceiling_base_kph(self.cs(), True), delta=0.15, msg=(v, standstill))
      self.assertGreater(self.helper.v_cruise_cluster_kph, 40.)

  def test_res_from_zero_at_standstill_returns_to_the_ceiling(self):
    self.engage_with_set()
    self.long_press(ButtonType.decelCruise)   # to the stop target 0
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.v_ego_kph, self.standstill = 0., True
    self.tap(ButtonType.accelCruise)
    self.assertEqual(self.helper.v_cruise_kph, round(pcm_ceiling_base_kph(self.cs(), True), 1))
    self.assertEqual(self.helper.v_cruise_cluster_kph, self.pcm_dial_kph)

  def test_cancel_at_zero_then_res_returns_to_the_ceiling(self):
    self.engage_with_set()
    self.long_press(ButtonType.decelCruise)   # to the stop target 0
    self.engaged = False
    self.step(enabled=False, n=20)
    self.assertEqual(self.helper.v_cruise_kph, 0.)
    self.step(enabled=False, events=[(ButtonType.accelCruise, True)])
    self.engaged = True
    self.step(enabled=False, events=[(ButtonType.accelCruise, False)])
    self.step(enabled=False, n=5)
    self.step(enabled=True, n=5)
    self.assertEqual(self.helper.v_cruise_kph, round(pcm_ceiling_base_kph(self.cs(), True), 1))

  def test_long_press_plus_follows_the_altis_pcm_climb(self):
    # 11-05 09:15:06: RES held 1.16 s, the PCM climbed 30 -> 45; the target follows it as it always did on the Altis
    self.engage_with_set()
    self.step(events=[(ButtonType.accelCruise, True)])
    for i in range(TOYOTA_VIRTUAL_CRUISE_LONG_PRESS + 40):
      if i % 40 == 12:
        self.pcm_kph += 5
        self.pcm_dial_kph += 5
      self.step()
    self.step(events=[(ButtonType.accelCruise, False)])
    self.assertGreaterEqual(self.pcm_dial_kph, 85.)  # it climbed while held
    self.assertEqual(self.helper.v_cruise_cluster_kph, self.pcm_dial_kph)

  def test_short_presses_land_on_the_dash_number(self):
    self.engage_with_set()
    for _ in range(6):
      self.tap(ButtonType.accelCruise)
    self.assertEqual(self.pcm_dial_kph, 95.)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 95.)
    self.assertAlmostEqual(self.helper.v_cruise_kph, pcm_ceiling_base_kph(self.cs(), True), delta=0.15)
    self.assertLessEqual(self.helper.v_cruise_kph, pcm_ceiling_base_kph(self.cs(), True) + TOYOTA_PCM_SET_SPEED_HEADROOM_KPH)

  def test_cancel_then_res_takes_the_dash_number(self):
    self.engage_with_set()
    self.tap(ButtonType.decelCruise)
    self.tap(ButtonType.decelCruise)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 55.)
    target = self.helper.v_cruise_kph
    self.engaged = False
    self.pcm_kph, self.pcm_dial_kph = 120., 128.
    self.step(enabled=False, n=20)
    self.assertEqual(self.helper.v_cruise_kph, target)  # held while cancelled
    self.step(enabled=False, events=[(ButtonType.accelCruise, True)])
    self.engaged = True
    self.step(enabled=False, events=[(ButtonType.accelCruise, False)])
    self.step(enabled=False, n=5)
    self.step(enabled=True, n=5)
    self.assertNotEqual(self.helper.v_cruise_kph, target)  # dppb 11-08: RES takes the dash's number
    self.assertEqual(self.helper.v_cruise_cluster_kph, 128.)

  def test_cancel_then_set_mirrors_the_pcm(self):
    self.engage_with_set()
    self.tap(ButtonType.decelCruise)
    self.engaged = False
    self.step(enabled=False, n=20)
    self.pcm_kph, self.pcm_dial_kph = 70., 76.
    self.step(enabled=False, events=[(ButtonType.decelCruise, True)])
    self.engaged = True
    self.step(enabled=False, events=[(ButtonType.decelCruise, False)])
    self.step(enabled=False, n=5)
    self.assertEqual(self.helper.v_cruise_cluster_kph, 76.)
    self.assertAlmostEqual(self.helper.v_cruise_kph, toyota_canonical_from_dial(76.), delta=0.1)

  def test_unset_when_cruise_unavailable(self):
    self.engage_with_set()
    CS = self.cs()
    CS.cruiseState.available = False
    self.helper.update_v_cruise(CS, True, is_metric=True)
    self.assertEqual(self.helper.v_cruise_kph, V_CRUISE_UNSET)


class FakeParser:
  def __init__(self, res, set_):
    self.vl_all = {"CLUTCH": {"CRUISE_BTN_RES": res, "CRUISE_BTN_SET": set_}}


class TestCruiseStalkButtons(unittest.TestCase):
  def setUp(self):
    self.stalk = CruiseStalk()

  def events(self, res, set_):
    return [(e.type, e.pressed) for e in self.stalk.update(FakeParser(res, set_))]

  def test_short_res_press_gives_one_press_and_release(self):
    self.assertEqual(self.events([1], [0]), [(ButtonType.accelCruise, True)])
    for _ in range(6):
      self.assertEqual(self.events([1], [0]), [])
    self.assertEqual(self.events([0], [0]), [(ButtonType.accelCruise, False)])
    self.assertEqual(self.events([], []), [])

  def test_set_press(self):
    self.assertEqual(self.events([0], [1]), [(ButtonType.decelCruise, True)])
    self.assertEqual(self.events([0], [0]), [(ButtonType.decelCruise, False)])

  def test_press_and_release_in_one_iteration(self):
    self.assertEqual(self.events([1, 0], [0, 0]), [(ButtonType.accelCruise, True), (ButtonType.accelCruise, False)])

  def test_both_bits_is_not_a_press(self):
    self.assertEqual(self.events([1], [1]), [])

  def test_switching_buttons_releases_the_first(self):
    self.assertEqual(self.events([1], [0]), [(ButtonType.accelCruise, True)])
    self.assertEqual(self.events([0], [1]), [(ButtonType.accelCruise, False), (ButtonType.decelCruise, True)])


if __name__ == "__main__":
  unittest.main()
