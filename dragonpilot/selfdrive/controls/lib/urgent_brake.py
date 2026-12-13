"""
dragonpilot (dpcr, Corolla Cross): full brake at once when a fast, close lead brakes hard (owner 2026-11-08: "00:39 the
brake was not enough and I had to take over. When the speed is fairly high and the lead is very close, the brake must
go straight to the maximum 0.1 s after it starts - even skipping the soft brake onset. Switch on the present speed and
following distance.").

Route 000000f8 00:39:05 (rlog): following at 58 km/h, 29.5 m (1.8 s), the lead braked about -4.5 m/s^2 from 58 km/h to
a stop. The plan took 1.25 s to build -0.1 -> -3.5 (the MPC's own rate), and on the send side the Toyota PID saw the
car already at -3.3 and backed the request off to -2.6..-3.1 - it never sent -3.5. The driver braked at 14 m / 32 km/h.

The switch is the decel needed to stop GAP behind where the lead will stop, from the present speed and distance:
  need = v^2 / (2 (dRel + lead's stopping distance - GAP - v T_REACT)),  lead's stopping distance = vLead^2 / (2 |aLead|)
  (a lead that is not braking: the closing speed against the gap)
ON at v >= V_ON when need >= NEED_ON (a moving lead) or NEED_ON_STOPPED (a stopped lead - the stop target handles the
rest); OFF when need < NEED_OFF or v < V_OFF. While ON the plan is ACCEL_MIN (-3.5) at once (the send side then skips its
soft onset and PID back-off, toyota carcontroller hook); on OFF the plan comes back at J_HANDBACK. f8 00:39 crosses
NEED_ON 2.5 at 2.4 s before the driver braked (the plan reached -3.5 0.5 s later, the send side never did). Over ~9 min
of engaged lead following >= 30 km/h on routes d6-f8 nothing else switches on.

Soft start in proportion to the need (owner 2026-11-08 ~14:30, route 000000fe 14:17:20: "a cut-in lead, it braked far
harder than needed" -> "the urgent brake should start soft too; brake in proportion to the need"). 14:17: after a
cut-in the lead slowed 103 -> 86 km/h; at 101 km/h, 43.8 m (1.56 s), aLeadK -1.93 the regime switched on and the plan
went to -3.5 after 0.1 s (car -3.08, 28 km/h lost) though the need was 1.9-2.1 and the lead stopped braking 1.5 s later.
At its trigger f8 00:39 looked the same (58 km/h, 28 m, aLeadK -1.75, need 1.7, closing 2 m/s) - only what the lead did
next differed - so the switch is unchanged and the brake is shaped instead: after the SOFT_T start it builds at
J(need) (J_NEED_BP -> J_NEED_V: 6 m/s^3 at need 1.5, 15 at 2.5) toward 1.2 x need (12-08: the need itself, see the
end), the full ACCEL_MIN only from NEED_FULL; while the need falls it eases toward that at J_EASE; never lighter than the plan. A cut-in still goes to
ACCEL_MIN at once. The send side passes this brake as is while the switch is on (carcontroller hook, shared
opendbc toyota/urgent_switch.py) so the car gets the designed build, not the lead-urgent onset template (<= 4 m/s^3).
Counterfactual f8 00:39 (cf_soft4.py): min gap 4.89 -> 3.54 m; 14:17 (point mass): car peak -3.49 -> -2.69, speed
lost 28 -> 16 km/h.

The need itself, not 1.2 x the need, and no step to the full brake (owner 2026-12-08, route 00000024 09:14:55: "a
heavier brake about ten seconds before the bookmark, uncomfortable"). 57 km/h, 31.0 m (1.98 s) behind a lead that
braked -2.1..-2.35 for 1.3 s (54 -> 39 km/h) and then accelerated: the regime switched on, need 1.5..2.45, and the
plan went -1.8 -> -2.75 in 0.1 s (J 13) toward 1.2 x need: peak -2.97 where the MPC's own plan peaked -2.47; the car
gave -3.4 and lost 19 km/h, the gap never under 27 m. The need already is the brake that stops GAP behind the lead
with T_REACT in hand, so K_NEED 1.2 only added to it - and it put a step at NEED_FULL (-3.0 -> -3.5), which with the
factor gone would be a full 1.0 right where this event sat (need 2.45; a closed-loop replay that braked a little later
crossed 2.5 and jumped to -3.15 at 15 m/s^3). Now the brake built toward is the need up to NEED_PROP 2.5 and one
straight line from there to ACCEL_MIN at NEED_FULL 2.75; J(need) and the switch are unchanged, and it is still never
lighter than the plan. 09:14:55 replayed on the record: peak -2.97 -> -2.47 (the MPC's own plan), fastest build
12.4 -> 5.8 m/s^3, gap 0.5 m closer (27.0 -> about 26.5 m); closed loop -2.58, 7.7 m/s^3. f8 00:39 (f8.py, the need
the radar gave): min gap 3.54 -> 3.32 m, the full brake 0.08 s later. Tried and left out: a slower J below need 2.5
(6 m/s^3) - nothing more on 09:14:55 once the factor is gone, and f8 00:39 loses another 0.8 m (2.53 m).

A slower build while the need is moderate, and the car's own decel = the need (owner 2026-12-13, route 0000002d
09:35:37: "another uncomfortable hard brake on the highway; the first brake as light as possible but as brief as
possible, then it should firm up as needed"). 99 km/h, 44.6 m (1.62 s), the lead braked -1.9 for about 1 s (97 -> 87
km/h): the regime switched on, need 1.8..2.0; after the 0.1 s soft start the plan went -0.82 -> -1.95 in 0.15 s
(9.8 m/s^3) and held -2.0 for 0.5 s; the car gave -2.37 and lost 16 km/h, the gap never under 41 m.
- J_NEED: 3 m/s^3 up to a need of 2.0, from there the line to 15 at 2.5 as before (was 6 at 1.5 .. 15 at 2.5): a
  moderate need is reached in about 0.5 s instead of 0.25 s; a need that keeps rising still gets the fast build.
- DELIVER 1.16: this brake is sent as is (no PID), and the car answers it with 1.16-1.18 x the request (-2.0 ->
  -2.37 here, -2.97 -> -3.41 on 12-08, -3.5 -> -4.05 on 12-10 17:48). Up to NEED_PROP the brake built toward is
  need / DELIVER, so the car's decel is the need; the line from there to ACCEL_MIN at NEED_FULL ends where it did.
Replayed on the records (ol2.py, open loop): 09:35:37 plan peak -1.99 -> -1.71, fastest build 9.8 -> 3.0 m/s^3, car
about -2.37 -> -2.0; 12-08 09:14:55 unchanged (-2.47: there the MPC's own plan leads). f8 00:39 (f8v.py): min gap
3.32 -> 3.01 m with the slower build alone on a car that gives exactly the request; with the 1.16 the car really
gives, closed-loop need: 3.72 -> 3.58 m.
A required-decel floor below the switch (owner 2026-12-13, route 00000030 11:07:11: "already quite good, but it still
feels too heavy and not linear; it should firm up around 30 km/h, not only below 20" -> "simply a little firmer around
30; below 20 it then naturally does not brake so hard"). Following at 30 km/h, 16.5 m (2.0 s); the lead braked -2.3 to
a stop. The MPC's plan was -0.21 at 28.0 km/h while the lead's radar speed was already falling 1.7 m/s^2 (aLeadK still
-0.5..-0.8), -1.01 at 26.6, then it had to catch up: -2.29 at 17-18 km/h (car -2.69). The switch never came on (need
below NEED_ON). The decel that stops GAP behind where the lead will stop was 0.9 at 28 km/h and 1.2-1.5 after.
While the lead brakes the plan is now not lighter than that decel:
  floor = w(lead decel) x w(v) x v^2 / (2 (dRel + vLead^2 / (2 |aLead|) - GAP))
  aLead = the firmer of aLeadK and the slope of the radar vLead over FLOOR_WIN (aLeadK lags a hard brake by ~0.5 s)
  w(lead decel): 0 at FLOOR_A_BP[0], whole at FLOOR_A_BP[1]; w(v): whole above FLOOR_V_BP[1], gone at FLOOR_V_BP[0] -
  the stop end stays with stop_approach, and crawling in a queue is not touched; w(time until the lead stands at its
  present decel): whole up to FLOOR_T_BP[0], gone from FLOOR_T_BP[1] - "the lead brakes to a stop" is only assumed of
  a lead that is about to (11:07: 3.6-5 s; a highway lead touching its brake at 100 km/h, -1.0: 27 s, no floor - the
  09:35 / 10:14 / 10:33 highway events of this day replay with the floor at 0 before the switch). Not while the urgent brake is on or handing back.
It builds at FLOOR_J_ON, eases at FLOOR_J_OFF, and only ever makes the plan firmer. No factor on the need: 1.2 x need
with no low-speed fade stopped ordinary lead stops at 6.3-7.4 m and queue crawls at up to 7.8 m (rejected).
Closed loop on the 11:07 lead (dsim_cr, six seeds), car decel by speed band 30-27 / 27-23 / 23-18 / 18-12 / 12-6 km/h:
-0.58 / -1.70 / -2.61 / -2.28 / -1.57 -> -0.83 / -1.65 / -1.92 / -1.73 / -1.17; car peak -2.75 -> -2.32.
Scenario regression (dscen_l): a lead stopping from 40 km/h at -1.0: peak sent -1.67 / -1.52 -> -1.45 / -1.41, stop gap
3.60 / 3.57 -> 3.72 / 3.62 m; at -1.5: -2.16 / -2.38 -> -1.50 / -1.53, 3.35 / 3.78 -> 3.06 / 3.77 m (one stop with
-0.55 at the stop instant, was -0.21); at -2.5: -2.38 / -2.45 -> -2.08 / -2.13; queue crawl, launch and gas-creep
stops identical. Six hard lead stops (hb.py, lead -2.5..-4.5): stop gaps 3.52-3.64 m as before.
Open loop on this day's records above 50 km/h (30.7 min, hwchk.py): the floor is firmer than the logged plan for 3.2 s
in all, at most 0.91 (a lead 87 m ahead braking -1.7 from 34 km/h while we do 54: -1.0 where the plan had -0.1..-0.45);
before the track / distance-step reset and the aLeadK condition below it was 43 s of radar track switches."""

from opendbc.car.interfaces import ACCEL_MIN
from opendbc.car.toyota.urgent_switch import UrgentSwitch, GAP
import numpy as np

SOFT_T = 0.1            # s
SOFT_J = 3.0            # m/s^3 (-0.3 in the first 0.1 s)
J_NEED_BP = [2.0, 2.5]  # m/s^2 need (12-13: 1.5 .. 2.5)
J_NEED_V = [3.0, 15.0]  # m/s^3 build after the soft start (12-13: 6 .. 15)
NEED_PROP = 2.5         # m/s^2: up to this need the brake built toward is the need itself ...
NEED_FULL = 2.75        # m/s^2 ... and from this need the full ACCEL_MIN, one straight line between (no step)
DELIVER = 1.16          # the car's decel per m/s^2 of this brake (sent as is): the brake built toward is need / DELIVER
J_EASE = 2.0            # m/s^3 while the need falls
J_HANDBACK = 2.0        # m/s^3
FLOOR_A_BP = [0.5, 1.0]             # m/s^2 of lead decel: no floor .. the whole required decel
FLOOR_WIN = 0.4                     # s: the lead's decel is also read from its radar speed over this window
FLOOR_V_BP = [8.0 / 3.6, 15.0 / 3.6]  # m/s: gone .. whole (the stop end is stop_approach's)
FLOOR_T_BP = [6.0, 12.0]            # s until the lead stands at its present decel: whole .. gone
FLOOR_D_STEP = 1.0                  # m: a distance step beyond the closing speed = another lead
FLOOR_J_ON = 3.0                    # m/s^3
FLOOR_J_OFF = 1.0                   # m/s^3


class UrgentBrake:
  def __init__(self, dt: float):
    self.dt = dt
    self.switch = UrgentSwitch(dt)
    self.active = False
    self.handback = False
    self.a = 0.0
    self.t_on = 0.0         # time since switching on
    self.soft = True        # this switch-on starts soft
    self.floor = 0.0        # the required-decel floor now (positive = brake)
    self.v_lead_hist: list[float] = []  # radar lead speed of the last FLOOR_WIN
    self.lead_key = None    # radar track the window belongs to
    self.lead_d = None      # its last distance

  def update(self, v_ego: float, lead, a_plan: float, off: bool) -> float:
    return self._floor(v_ego, lead, self._urgent(v_ego, lead, a_plan, off), off)

  def _floor(self, v_ego: float, lead, a: float, off: bool) -> float:
    """while the lead brakes, not lighter than the decel that stops GAP behind where it will stop"""
    if off or lead is None or not bool(lead.status):
      self.v_lead_hist, self.floor, self.lead_d = [], 0.0, None
      return a
    n = int(round(FLOOR_WIN / self.dt))
    # the speed slope is only read along ONE lead: a new radar track, or a distance step the closing speed does not
    # explain, starts the window again (a track switch at 110 km/h read as a -6 m/s^2 "brake" otherwise)
    key = getattr(lead, 'radarTrackId', -1)
    if key != self.lead_key or (self.lead_d is not None and abs(lead.dRel - self.lead_d - (lead.vLead - v_ego) * self.dt) > FLOOR_D_STEP):
      self.v_lead_hist = []
    self.lead_key, self.lead_d = key, lead.dRel
    self.v_lead_hist.append(lead.vLead)
    if len(self.v_lead_hist) > n + 1:
      self.v_lead_hist.pop(0)
    a_fast = (self.v_lead_hist[-1] - self.v_lead_hist[0]) / ((len(self.v_lead_hist) - 1) * self.dt) if len(self.v_lead_hist) > n else 0.0
    # ...and only sharpens a brake the radar's own estimate already shows (speed noise alone is not a brake)
    a_lead = min(lead.aLeadK, a_fast) if lead.aLeadK <= -0.5 * FLOOR_A_BP[0] else lead.aLeadK
    need = 0.0
    if a_lead < -FLOOR_A_BP[0] and lead.vLead < v_ego + 0.5:
      need = v_ego * v_ego / (2.0 * max(lead.dRel + lead.vLead ** 2 / (2.0 * -a_lead) - GAP, 0.5))
      need *= float(np.interp(lead.vLead / -a_lead, FLOOR_T_BP, [1.0, 0.0]))  # a lead that is really stopping
    if self.active or self.handback:
      need = 0.0  # the urgent brake shapes its own
    target = min(need * float(np.interp(-a_lead, FLOOR_A_BP, [0.0, 1.0])) * float(np.interp(v_ego, FLOOR_V_BP, [0.0, 1.0])), -ACCEL_MIN)
    start = max(self.floor, min(-a, target))  # from the brake already there: no step when the floor takes over
    self.floor = float(np.clip(target, start - FLOOR_J_OFF * self.dt, start + FLOOR_J_ON * self.dt))
    return min(a, -self.floor) if self.floor > 0.0 else a

  def _urgent(self, v_ego: float, lead, a_plan: float, off: bool) -> float:
    on_now = self.switch.update(v_ego, lead, off)
    if off:
      self.active = self.handback = False
      return a_plan
    if on_now:
      self.soft = not self.switch.cutin
      if not self.handback:
        self.a = a_plan
      self.handback, self.t_on = False, 0.0
    was_active, self.active = self.active, self.switch.active
    if self.active:
      self.handback = False
      self.t_on += self.dt
      need = self.switch.need
      if not self.soft:
        self.a = ACCEL_MIN
      elif self.t_on <= SOFT_T + 1e-9:
        self.a = self.a - SOFT_J * self.dt  # the soft start
      else:
        target = max(ACCEL_MIN, -float(np.interp(need, [0.0, NEED_PROP, NEED_FULL], [0.0, NEED_PROP / DELIVER, -ACCEL_MIN])))
        if self.a > target:
          self.a = max(target, self.a - float(np.interp(need, J_NEED_BP, J_NEED_V)) * self.dt)
        else:
          self.a = min(target, self.a + J_EASE * self.dt)
      self.a = min(a_plan, self.a)  # never lighter than the plan
      return self.a
    if was_active:
      self.handback = True
    if self.handback:
      self.a = min(a_plan, self.a + J_HANDBACK * self.dt)
      if self.a >= a_plan - 1e-6:
        self.handback = False
        return a_plan
      return self.a
    return a_plan
