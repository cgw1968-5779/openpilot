"""
dragonpilot (dpcr, Corolla Cross): when the urgent brake is on - shared by the planner (dragonpilot urgent_brake.py,
which shapes the brake) and the Toyota send side (carcontroller, which then sends that brake as is: no soft onset, no
PID back-off), so both decide from the same radar lead with the same rules.

The switch is the decel needed to stop GAP behind where the lead will stop, from the present speed and distance:
  need = v^2 / (2 (dRel + lead's stopping distance - GAP - v T_REACT)),  lead's stopping distance = vLead^2 / (2 |aLead|)
  (a lead that is not braking: the closing speed against the gap)
ON at v >= V_ON when need >= NEED_ON (a moving lead) or NEED_ON_STOPPED (a stopped lead); in the f8 00:39 speed + gap
regime (>= REGIME_V, time gap <= REGIME_HW, lead aLeadK <= REGIME_A) at once; within CUTIN_T of a cut-in (a lead
appearing / jumping CUTIN_JUMP closer within CUTIN_HW x v at >= CUTIN_V) when need >= CUTIN_NEED (then without the
soft start). OFF when need < NEED_OFF or v < V_OFF. History and numbers: see urgent_brake.py.
"""
GAP = 3.2               # m
T_REACT = 0.5           # s
V_ON = 40.0 / 3.6       # m/s
V_OFF = 20.0 / 3.6      # m/s
NEED_ON = 2.5           # m/s^2, a moving lead
NEED_ON_STOPPED = 3.0   # m/s^2, a stopped lead
NEED_OFF = 1.5          # m/s^2
LEAD_MOVING_V = 3.0     # m/s
REGIME_V = 50.0 / 3.6   # m/s
REGIME_HW = 2.0         # s
REGIME_A = -1.75        # m/s^2
CUTIN_V = 20.0 / 3.6    # m/s
CUTIN_HW = 1.0          # s
CUTIN_JUMP = 5.0        # m
CUTIN_T = 2.0           # s
CUTIN_NEED = 1.5        # m/s^2
# a hard brake is not sent lighter than it was planned (hard_brake_floor below)
HARD_PLAN_BP = [-2.0, -1.5]        # m/s^2 planned: whole .. not at all
HARD_V_BP = [4.0 / 3.6, 8.0 / 3.6]  # m/s: not at all .. whole (the stop end below this is the end layers' alone)


def need_decel(v_ego: float, d_rel: float, v_lead: float, a_lead: float) -> float:
  if a_lead < -0.5:
    d_lead = v_lead * v_lead / (2.0 * -a_lead)
    return v_ego * v_ego / (2.0 * max(d_rel + d_lead - GAP - v_ego * T_REACT, 0.5))
  if v_lead < v_ego:
    dv = v_ego - v_lead
    return dv * dv / (2.0 * max(d_rel - GAP - dv * T_REACT, 0.5))
  return 0.0


def hard_brake_floor(cmd: float, plan: float, v_ego: float) -> float:
  """the send side's own corrections (PID on the car's decel, delivery trim) may not make a hard brake lighter than it
  was planned. Route 00000028 12-10 17:48:53 (owner: "too close; the onset is soft enough, the middle must brake about
  0.3 more"): 37 km/h, 22 m, the lead braked -3.7..-4.7 to a stop. The plan went to -3.5 and was sent as is while it sat
  at ACCEL_MIN (the car gave -4.05); the moment the plan eased to -3.46 at 22 km/h the PID, seeing the car firmer than
  asked, took the command to -2.34 - 1.1 lighter than the plan - and it stayed 0.2..0.6 lighter down to 10 km/h. The
  car stopped 2.5 m behind the lead (and rolled on to 1.8 m). Full for a plan of HARD_PLAN_BP[0] or firmer, gone at
  HARD_PLAN_BP[1] - ordinary stops (plan about -0.5..-1.2) never get here - and gone below HARD_V_BP[0].

  `plan` is the plan AFTER the send side's soft brake onset (carcontroller's prev_accel), not the raw plan (12-13, route
  0000002c 09:20:02, owner: "a car cut in far ahead, the first brake was far too hard"): for two frames the radar lead
  was a standing roadside track at 46 m, the plan stepped -0.57 -> -2.94 in one frame and came back over 1 s; floored
  to the raw plan the command stepped to -2.94 at once (car -2.6, 48 -> 41 km/h) where the onset alone sends -1.36.
  The onset is the plan's own shaping, not a correction to undo; in the 12-10 event the two were equal (-3.46)."""
  w = _interp(plan, HARD_PLAN_BP, [1.0, 0.0]) * _interp(v_ego, HARD_V_BP, [0.0, 1.0])
  return cmd + w * min(plan - cmd, 0.0)


def _interp(x: float, bp: list, v: list) -> float:
  if x <= bp[0]:
    return v[0]
  if x >= bp[1]:
    return v[1]
  return v[0] + (v[1] - v[0]) * (x - bp[0]) / (bp[1] - bp[0])


class UrgentSwitch:
  def __init__(self, dt: float):
    self.dt = dt
    self.active = False
    self.cutin = False      # this switch-on came from a cut-in (no soft start)
    self.need = 0.0
    self.prev_d = None      # last lead distance (cut-in detection)
    self.cutin_t = 0.0      # time left in the cut-in window

  def update(self, v_ego: float, lead, off: bool) -> bool:
    """returns True on the frame it switches on"""
    ok = not off and lead is not None and bool(lead.status)
    self.need = need_decel(v_ego, lead.dRel, lead.vLead, lead.aLeadK) if ok else 0.0
    moving = ok and lead.vLead >= LEAD_MOVING_V
    d_now = lead.dRel if ok else None
    appeared = d_now is not None and (self.prev_d is None or self.prev_d - d_now >= CUTIN_JUMP)
    if appeared and v_ego >= CUTIN_V and d_now <= CUTIN_HW * v_ego:
      self.cutin_t = CUTIN_T
    else:
      self.cutin_t = max(self.cutin_t - self.dt, 0.0)
    self.prev_d = d_now
    if off:
      self.active = False
      return False
    if not self.active:
      cutin = self.cutin_t > 0.0 and self.need >= CUTIN_NEED
      regime = moving and v_ego >= REGIME_V and lead.dRel <= REGIME_HW * v_ego and lead.aLeadK <= REGIME_A
      if cutin or regime or (v_ego >= V_ON and self.need >= (NEED_ON if moving else NEED_ON_STOPPED)):
        self.active, self.cutin = True, cutin
        return True
    elif self.need < NEED_OFF or v_ego < V_OFF:
      self.active = False
    return False
