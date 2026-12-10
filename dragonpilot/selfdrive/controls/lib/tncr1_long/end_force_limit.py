# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import numpy as np

from openpilot.common.realtime import DT_CTRL

# End-force limit - the owner's end-of-stop rule (2026-10-14 evening, "remember it forever"): the request at the 0 km/h
# stop is always -0.30 (or -0.28), never firmer; a safe, effective stop does all its force modulation ABOVE 2 km/h;
# "if the MPC asks for more than this, always override it". Evidence: route 0000015a 18:51:26 (engaged at 7 km/h behind
# a stopped lead 4 m ahead) stopped at -0.46 with the car at -1.5..-1.9 m/s^2 - "the last moment too strong"; route
# 0000015c 19:35:40 stopped at -0.34.
# So this is the LAST stage of the request (after the stop-gap hold/close, creep-stall guard and boost): below V_LINE the
# request may not be firmer than a line in speed from what it was at V_LINE (a_line) down to END_ACCEL at 0 km/h.
# Lighter is always passed. No exceptions. Once the wheels stop, the request continues from where the line left it and
# may only firm up at HOLD_RATE into whatever holds the car (the standstill hold), so the stop itself has no step.
# Safety valve: if below V_LINE the car is not slowing (aEgo above STALL_A for STALL_T while still rolling above
# STALL_V - the hybrid's creep torque can beat a light request), the line is let go and re-anchored at the current speed
# and request once it slows again: a stall is not "the stop", and it still ends on -0.30 at 0 km/h.
V_LINE = 2.0 / 3.6     # m/s
END_ACCEL = -0.34      # m/s^2 at 0 km/h. tncr (Corolla Cross): -0.35 -> -0.34 (owner 2026-10-15 evening, "0.01 lighter");
                       # -0.35 was the Cross stop template (stopped at
                       # 800-840 N, no nod); the Altis rule above is -0.30 and stays so on tnpb3
HOLD_RATE = 1.5        # m/s^3: after the stop, toward the standstill hold (0.5 until dpcr 2026-11-08, see POST_*)
# dpcr, owner 2026-11-08 ("analyse it" - after two stops tonight the car moved again): route 000000f3 23:58:49.6 the
# car stopped on -0.35, the hold firmed at 0.5 m/s^3 (-0.44 after 0.25 s), then the body's rebound plus the hybrid's
# creep rolled it forward (+0.9..+1.05 m/s^2, standstill flag off at 0.45 km/h); the ceiling below 3 km/h put the
# request straight back to -0.35 and the car crept 0.7 m at 1.2 km/h for 2 s before stopping again (route f0 23:09:50
# the same, 0.9 m). AFTER the stop (owner rule 0 covers the force before it): the hold firms at HOLD_RATE 1.5 (-0.34 ->
# -1.2 in ~0.6 s), and for POST_T after the first standstill a roll under POST_V counts as still standing - the hold
# keeps firming instead of dropping back to the end ceiling. A launch (request >= 0) ends it at once.
POST_T = 2.0           # s after the first standstill of a stop
POST_V = 2.0 / 3.6     # m/s: a rebound / creep below this is still the stop
# dpcr, owner 2026-11-09 (route 00000000--41925a5692 13:00:17 bookmark: "at the stop point the force suddenly grows -
# the instant of stopping must never get more brake"): with HOLD_RATE 1.5 starting on the first standstill frame the
# request went -0.35 -> -0.45 (stop) -> -0.57 (+0.1 s) -> -0.83 (+0.3) -> -1.20 (+0.7) while the body rebounded (aEgo
# -1.12 -> +0.08); 13:28 / 13:36 the same (-0.36 -> -0.86 in 0.3 s). Owner: "the instant of the stop -0.34". So the
# stop SETTLES first: from the first standstill the request is never firmer than the end value (END_ACCEL, plus the
# approved downhill extra) until the body has settled (|aEgo| < SETTLE_A after SETTLE_MIN, at most SETTLE_MAX), and only
# then firms at HOLD_RATE into the standstill hold. The 11-08 protection stays and acts on what really happens: if the
# wheels roll again during the settle (the standstill flag drops - the wheel-pulse creep; a rebound keeps it set, 13:00
# +0.06 s: vEgo -0.16, flag 1), the settle ends at once and the hold firms at HOLD_RATE as before.
# dpcr, owner 2026-11-26 (template): after his stop he kept 800-960 N for 2.5 s and the body did not move again
# (IMU within 0.1). The system's hold firmed 0.55 s after the wheel sensors read 0 at 1.5 m/s^3 (1040 -> 2600 N in
# 0.7 s) - and the sensors read 0 from ~0.6 km/h: on the stops that ended light (13:05:07 one bookmark, 13:09:56,
# 11-24 09:12:14 / 09:13:53 / 09:18:17) the car was still rolling, the growing hold stopped it and the body took
# -0.5 / +0.3 m/s^2 (stops that had really stood: 0.06 / 0.09). That is force rising before the real stop (item 0).
# The hold now firms at HOLD_SOFT_RATE; HOLD_RATE is kept for a car whose wheels rolled again (the 11-08 creep).
HOLD_SOFT_RATE = 0.5   # m/s^3
SETTLE_MIN = 0.5       # s
SETTLE_MAX = 1.0       # s
SETTLE_A = 0.1         # m/s^2: |aEgo| below this = the body has settled
# tncr (Corolla Cross), owner 2026-10-15 evening after route 00000073 17:16:08 (a stop that ended with 4120 N at
# 2.7 km/h and -1.67 m/s^2 still on the car as the wheels stopped - the jolt): 'the car must, without exception, stop
# on a force that cannot jolt; the end must ease smoothly down to -0.34 at 0 km/h; 5 km/h may still need a firm brake'.
# So besides the anchored line below V_LINE there is a FIXED ceiling line from CEIL_V down to END_ACCEL at 0 km/h that
# nothing may exceed while the car moves (the roll guard included - controlsd no longer bypasses this stage): -2.0 at
# 5 km/h, -1.34 at 3, -1.0 at 2, -0.67 at 1, -0.34 at 0. An ordinary stop (END curve -0.65 at 5 km/h) never touches
# it; only the hold / guard / boost extras are capped. From 5 km/h at -2.0 (~2800 N) the pressure has to come off at
# ~2000 N/s to follow the line; the Cross released 4120 -> 1400 N in 0.4 s on 17:16:07 (~6800 N/s), so it can.
# Owner, same evening, on 17:16:07.8-08.0 (sent -0.71 at 1.0 km/h, the car stood with -1.67): "the cap for the last
# 1-0 km/h must be below -0.6, best stay at -0.34; at 07.8 the sent -0.71 should already have been back below -0.4; the
# gap was still 2.2 m, so a lighter force was allowed". So the ceiling is a table, not a straight line: -2.0 at 5 km/h,
# -1.2 at 3, -0.60 at 2, -0.38 at 1, -0.34 at 0 (1.4 km/h -0.47, 0.5 km/h -0.36). Note the -1.67 on 17:16 was not a
# request: the request was already -0.75 -> -0.37 over the last 1.4 km/h; it was the pressure left from the 4120 N
# spike at 2.7 km/h (the guard, now capped at 3 km/h to -1.2 ~ 1700 N) that the PCM could not release in 0.3 s.
# tncr 2026-10-22, owner after ed30444a37 (sim of a stop: -0.39 at 3, -0.45 at 2, -0.38 at 1 km/h): "3 km/h -0.37, 2 km/h
# -0.37, 1 km/h -0.36, 0 km/h -0.34 - put it in, I want to see the effect". The ceiling below 3 km/h is now that line
# (was -1.2 / -0.60 / -0.38 / -0.34); 3 -> 5 km/h still opens to -2.0. A ceiling only: a lighter request stays lighter
# (item 0 - nothing raises the force before the stop).
# dpcr, owner 2026-11-26 ("make the end of the stop after my manual template"): his own stop that day (route 0000000c
# 13:06:06, three bookmarks, not engaged) held 1360-1400 N from 4.6 to 1.2 km/h with the car on -0.76 at 3.8 km/h,
# -0.71 at 3, -0.63 at 2.2, -0.56 at 1.3 - one steady taper, ~0.2 m/s^3 - and only then let the pedal come up. The
# same shape on 10-05 (22:56:14: -0.67 at 3.6, -0.70 at 1.5) and 10-28 (09:19: -1.0 at 3, -0.8 at 1.5). The ceiling
# of 10-22 (-0.37 from 3 km/h down) cut every stop that arrived firmer to -0.37 between 4 and 3 km/h: 11-26 12:33:14
# the request went -0.70 -> -0.26 in 0.4 s, the brake 1120 -> 280 N, and the Cross rolled 2 s at 2.2 km/h with no
# decel before it was braked again (a two-stage stop, 2.12 m; 12:34 / 12:41 the same, and 11-24 before the feel).
# The ceiling below 3 km/h is now the template's taper as a request (his real decel / ~1.2, what the Cross gives for a
# request down there): a stop that arrives firm eases along it instead of being cut. Still a ceiling only - an
# ordinary stop asks -0.37 here and is not touched - and 0 km/h is the same -0.34.
CEIL_BP = [0.0, 1.0 / 3.6, 2.0 / 3.6, 3.0 / 3.6, 5.0 / 3.6]  # m/s
CEIL_A = [-0.34, -0.42, -0.52, -0.60, -2.0]                 # m/s^2 (CEIL_A[0] must equal END_ACCEL)
CEIL_V = CEIL_BP[-1]
CEIL_TOP = CEIL_A[-1]
STALL_V = 0.5 / 3.6    # m/s
STALL_A = -0.1         # m/s^2
STALL_T = 0.3          # s



# Downhill end braking (tncr, Corolla Cross, owner 2026-10-25, approved as an exception to item 0: "below 30 km/h, stopping on a
# downhill, add a little force step by step with the slope angle; start with 0.01 per degree"). The request AND every
# ceiling above (the end value -0.34 at 0 km/h included) move firmer by the same small amount, so the shape of the stop is
# unchanged and only its level follows the grade; flat roads and uphills are untouched. Pitch: calibrated pose (rad,
# + = nose up); standing on the flat both cars read +0.2..+1.6 deg (Altis routes 173-175 standstill p50 0.2-1.1, Cross
# route a3 stops p50 1.1; auto_brake_hold.FLAT_PITCH_DEG 1.0 from Altis routes ec/ee/f2), so downhill degrees count from
# +1.0 with a 0.5 deg dead band for the road crown and the nose dip under braking. 1 deg of grade is ~0.17 m/s^2 of
# gravity; 0.01 per degree is a first small step.
SLOPE_GAIN = 0.01             # m/s^2 per degree of downhill
SLOPE_FLAT_PITCH_DEG = 1.0    # deg
SLOPE_DEADBAND_DEG = 0.5      # deg
SLOPE_MAX = 0.10              # m/s^2 (reached at ~10.5 deg downhill)
SLOPE_V_BP = [25.0 / 3.6, 30.0 / 3.6]  # m/s: full below 25 km/h, none from 30 (no step at 30)
SLOPE_V_W = [1.0, 0.0]
SLOPE_A_BP = [-0.10, 0.0]     # m/s^2: only on a braking request (fades in from 0 to -0.1, cruise near 0 untouched)
SLOPE_A_W = [1.0, 0.0]


# Dynamic end (tncr, owner 2026-10-28, route 000000bb 09:17:46): the fixed ceiling above cut the request -2.26 -> -0.38
# in 0.4 s between 5.4 and 2.4 km/h while the stopped lead was only 2.5 m ahead (the plan still asked -1.3 .. -1.06); the
# brake let go, the hybrid's creep beat -0.37 (aEgo +0.17) and rolled the car from 2.1 to 1.3 m until the owner braked.
# Owner: the mid phase must blend smoothly into the end, never let go suddenly; only DYNAMIC handling, and ordinary soft
# stops must not change. So the ceiling (and the anchored line) may hold firmer than the table only by what the CURRENT
# state needs: (1) END_NEED - the constant decel that still stops END_GAP_MIN short of a stopped lead from the present
# speed and gap (it shrinks to nothing as the car slows with room to spare, so the end still tapers to END_ACCEL; it
# grows if the car creeps toward the lead); (2) whatever the ceiling / line cuts comes off as a ramp, never a step: at
# END_RELEASE_RATE, or faster when needed so that it is back on the end value just as the wheels stop (the remaining
# excess over the time to stop at the present decel) - the owner's own template (route bb 09:19:40-44, 3 bookmarks)
# releases the same way: -2.2 at 12 km/h, -1.5 at 9, -1.1 at 6, -1.0 at 3, -0.8 at 1.5, ~850 N at the stop, a steady
# 0.4-1.5 m/s^3 with no dip. Firming for (1) is at most END_FIRM_RATE. An ordinary stop arrives at ~-0.6..-0.7 and the
# table takes it to -0.37 over ~0.5 s anyway (09:21:53: 0.74 m/s^3): nothing changes there (C4 sim regression over 23
# stops: max difference 0.00-0.02 on the ordinary ones).
END_GAP_MIN = 2.0          # m: the closest a stop may end (owner: 2 m allowed when it is urgent)
END_LEAD_V_STOPPED = 1.0   # m/s: the lead counts as stopped below this
END_NEED_D_MIN = 0.3       # m: the gap left for the need never taken below this (no division blow-up)
END_NEED_MAX = 1.5         # m/s^2
END_RELEASE_RATE = 2.0     # m/s^3: how fast the held brake may come off
END_FIRM_RATE = 1.0        # m/s^3: how fast it may build (a creep toward the lead)
END_DECEL_MIN = 0.3        # m/s^2: the decel assumed for the time to stop when the car is barely slowing


# The landing (dpcr). 2026-11-24 the owner asked for dppb's smooth end ("the stop is not right, there is a jolt"); the
# first two tries followed a line of real decel from 3.5 / 4.5 km/h down (FEEL_A, 64b53b26f / 1193d9358) and eased to
# -0.17 early. Owner 2026-11-26 after the first of them: "still jolts a little", then "make the end of the stop after
# my manual template". What the template (0000000c 13:06:06, see CEIL_A) does at the very end: firm and steady down to
# 1.1 km/h, then the pedal comes up 1360 -> 840 N (x 0.62) in ~0.4 s, the decel fades -0.47 -> ~-0.1 over the last
# 0.35 s and the car lands; 840 N stays on. What the early ease did instead (hold.py over 35 stops): either the same
# -0.45 to the wheel stop (body rebound 0.5 m/s^2 peak to peak), or - eased to -0.17 from 3 km/h - the Cross hung at
# ~0.5 km/h on its creep torque until the standstill hold stopped it (HOLD_SOFT_RATE above).
# So the request stays on the plan until the stop is REL_T away (speed / the car's real decel - the Cross answers a
# request ~0.6 s late down here: 13:05:07 the ease reached -0.17 at 1.05 km/h and the decel fell 0.6 s later, so the
# real decel starts to fade over the last ~0.3 s as in the template), then eases at REL_RATE to REL_FRAC of itself -
# only eases, never lighter than REL_FLOOR nor than what still stops END_GAP_MIN behind the lead (END_NEED) - and what
# was eased stays through the wheel stop and the settle.
# The hybrid's creep torque sets how light and how early this may be: hands-off the same brake force gives ~0.25 m/s^2
# less than under his foot (1320 N: -0.45 engaged, -0.70 manual), -0.17 .. -0.25 sent has left the Cross rolling at
# 1.6 - 2.2 km/h with no decel at all (12:29:40, 12:33:16) and holding -0.20 another time (13:09:55). So REL_FRAC is
# 0.70, not the template's 0.62 (840 / 1360 N), the landing never begins above REL_V, and the decel that times it is
# never taken as more than REL_GAIN x the request: 12:29:39 the car was on -0.57 for 0.5 s at 2.5 km/h with -0.33
# asked (the brake filling in late after the regeneration ends at ~4.5 km/h) - not a decel the request can keep.
# A car that stops slowing meanwhile (aEgo above STALL_A while still measured) gets it back at the same slow rate, at
# most back to the plan's own value, so nothing is ever firmer than without the landing.
# LANDING LEAD (owner 2026-12-07, route 00000021, single bookmark 17:03:57: "only at the instant of the stop it is not
# released enough"). 35 engaged stops of 11-27 .. 12-07 (claude_work/dpcr_1207b/allstops.py; 0x343 command, PCM_CRUISE
# ACCEL_NET, aEgo, device accel): what the car does at the wheel stop depends on how long BEFORE it the eased request
# was reached -
#   reached < 0.45 s before (13 stops): real decel at the stop -0.39, body swing 0.48 m/s^2
#   0.45 - 0.7 s            (16)      :                         -0.30,            0.26
#   0.7 - 1.0 s             ( 4)      :                         -0.12,            0.11   (12-06 17:17:29, 3 bookmarks: 1.1 s, 0.0)
# - the Cross answers ~0.6 s late down here and the PCM adds its creep compensation (net -0.47 .. -0.55 for -0.25 .. -0.37
# sent), so the car is really on -0.55 .. -0.62 from 2.5 km/h to the stop (median of the 35: -0.57 for -0.38 sent), not
# for a moment as 12:29:39 suggested. At 17:03:49 that decel was counted as 1.3 x 0.37 = 0.48 only: the landing began at
# 1.7 km/h, 0.72 s before the stop, and was down 0.46 s before it - the car stopped on -0.40 .. -0.47.
# So the real decel counts up to 1.7 x the request, the landing begins 1.2 s before the stop and may begin from
# 2.6 km/h: on the recorded stops the eased request is then reached 0.54 s before the stop in the median (0.38 before),
# 14 of 35 at 0.7 s or more (3 before); 17:03:49: begins 1.08 s before at 2.5 km/h, down 0.79 s before. The landing
# value, its rate and the floor are unchanged, and it still only eases.
REL_V = 2.6 / 3.6          # m/s: the landing never begins above this (2.0 until 2026-12-07, see LANDING LEAD below)
REL_T = 1.2                # s to the stop (speed / real decel) at which the pedal starts to come up (was 1.0)
REL_GAIN = 1.7             # the real decel counted for that is at most this x the request (was 1.3)
REL_FRAC = 0.70            # of the request
REL_RATE = 0.35            # m/s^3
REL_FLOOR = -0.25          # m/s^2: the lightest landing request
# The last let-off (owner 2026-12-08: "the version before last night's is the ideal one; I only want a tiny let-off at the
# very end of the stop - the last 0.2 or even 0.1 s - so that every stop ends without a jolt; touch nothing else").
# 35 engaged stops of 11-27 .. 12-07 (claude_work/dpcr_1207b): the landing above is down on REL_FLOOR ~0.4 s before the
# wheels stop in the median, and the Cross answers a release 0.45 - 0.55 s late whatever its size (27 releases of
# 0.1 .. 0.7 m/s^2: a dead time, not a slow release), so the body is still on -0.28 (median) at the stop, -0.35 at the
# single bookmark of 12-07 17:03:49. A let-off that is to be FELT in the last 0.2 s therefore has to be SENT LAST_T
# before the stop. So when the stop is LAST_T away (speed / the car's real decel, uncapped - this late it is what the
# car is doing), the request is eased by LAST_D more at LAST_RATE, never lighter than LAST_CEIL nor than what still
# stops END_GAP_MIN behind the lead. Nothing before that moment changes. Like the landing: only eases, given back while
# the car is not slowing (STALL_A); once the wheels stand it is taken back at LAST_BACK_RATE (the landing's own value
# stays through the settle as before). Estimated on the recorded stops (dead
# time 0.45 s + 0.15 s lag): decel at the stop -0.28 -> -0.22 in the median (17:03:49: -0.35 -> -0.27), 0.3 cm farther.
LAST_T = 0.65              # s to the stop at which the last let-off is sent
LAST_D = 0.0               # m/s^2 it eases the request by. OFF since 2026-12-10 (0.08 in 379573a1e, 0.12 in aab621e64):
                           # first road test of 0.08 (route 00000026, fafe902ea, owner: "16:46 the brake is still let go
                           # before the stop, uncomfortable"). Two of three stops: the landing brought the request to
                           # -0.25 and this took it on to -0.17 at 1.4-1.6 km/h; 0.45 s later the car's decel went
                           # -0.9 -> 0.0 with 0.9-1.15 km/h left and it ROLLED for 1.2-1.6 s (-0.37 sent again gave no
                           # decel either), stopping at 2.72 / 3.04 m. The third stop, where this did not fire, ended at
                           # -0.25 with -0.33 real, as on 12-08. Why it cannot work as built: (1) on the Cross at
                           # ~1 km/h a request of -0.25 still slows the car (-0.3..-0.4 real), -0.17 does not at all -
                           # there is no "a little" in between; (2) it fired on speed / the decel of that moment, which
                           # was the decel from BEFORE the landing - the landing's own release was still inside the
                           # brake's 0.45 s dead time. Fired only once the landing has arrived (request steady 0.5 s)
                           # it would go out on 4 of 45 recorded stops, 0.2-0.3 s before the wheels stop - after the
                           # stop for the car. The lever that does decide the decel at the stop is WHEN the landing
                           # value arrives: 45 stops of 12-07/08: < 0.7 s before the stop -0.35..-0.6, 0.7-0.9 s
                           # -0.12..-0.32, > 1.1 s the car rolls.
LAST_RATE = 1.0            # m/s^3
LAST_CEIL = -0.10          # m/s^2: never lighter than this
LAST_OVER = 0.35           # s: wheels still rolling this long after the stop it was sent for -> it is taken back (once per stop)
LAST_BACK_RATE = 0.5       # m/s^3: once the wheels stand it is taken back (-0.13 held at a standstill lets the Cross creep)
FEEL_V_MIN = 0.8 / 3.6     # m/s: below this the wheel-speed decel is no longer a measurement
FEEL_V_OFF = 6.0 / 3.6     # m/s: above this a new stop begins (the landing is forgotten)


def end_need(v_ego: float, lead_d: float | None, lead_v: float | None) -> float:
  """the brake (m/s^2, >= 0) the present state needs to stop END_GAP_MIN short of a stopped lead; 0 without one"""
  if lead_d is None or lead_v is None or not math.isfinite(lead_d) or lead_v > END_LEAD_V_STOPPED or v_ego <= 0.0:
    return 0.0
  return min(v_ego ** 2 / (2.0 * max(lead_d - END_GAP_MIN, END_NEED_D_MIN)), END_NEED_MAX)


def downhill_extra(pitch: float | None, v_ego: float, accel: float) -> float:
  """extra braking (m/s^2, >= 0) for the grade; 0 on the flat, uphill, above 30 km/h or without a braking request"""
  if pitch is None or not math.isfinite(pitch) or accel >= 0.0:
    return 0.0
  deg = SLOPE_FLAT_PITCH_DEG - math.degrees(pitch) - SLOPE_DEADBAND_DEG
  if deg <= 0.0:
    return 0.0
  w = float(np.interp(v_ego, SLOPE_V_BP, SLOPE_V_W)) * float(np.interp(accel, SLOPE_A_BP, SLOPE_A_W))
  return min(SLOPE_GAIN * deg, SLOPE_MAX) * w

class EndForceLimit:
  def __init__(self):
    self.reset()

  def reset(self):
    self.a_line = None   # request at the line's anchor (crossing V_LINE, or the end of a stall)
    self.v_line = V_LINE # speed at the anchor
    self.out = None      # last limited output (None = not limiting)
    self.stall_t = 0.0
    self.sent = None     # last output while moving (for END_RELEASE_RATE / END_FIRM_RATE)
    self.holding = False # the dynamic end is holding firmer than the ceiling / line
    self.post_t = None   # time since the first standstill of this stop (None = not stopped yet)
    self.settle = False  # the stop is settling: no firmer than the end value yet
    self.feel = 0.0      # how much the landing has eased the request (REL_*)
    self.eased = None    # the eased request last sent while moving
    self.rolled = False  # the wheels rolled again after the stop: the hold firms at HOLD_RATE
    self.last = 0.0      # how much the last let-off has eased the request (LAST_*)
    self.last_sent = 0.0 # the part of `eased` that is the last let-off
    self.last_t = 0.0    # s since the last let-off was sent

  def update(self, accel: float, v_ego: float, standstill: bool, long_active: bool, a_ego: float = -1.0,
             pitch: float | None = None, lead_d: float | None = None, lead_v: float | None = None) -> float:
    """pitch: calibrated pose, rad, + = nose up (downhill end braking, see downhill_extra). lead_d / lead_v: radar lead
    (None without one) for the dynamic end (END_*)"""
    if not long_active or accel >= 0.0:
      self.reset()
      return accel
    if standstill and self.post_t is None:
      self.post_t, self.settle = 0.0, True
    if self.post_t is not None:
      self.post_t += DT_CTRL
      if not standstill:
        self.settle = False  # the wheels roll again: no more waiting, the hold firms now (11-08)
        self.rolled = True
      if not standstill and (v_ego > POST_V or self.post_t > POST_T):
        self.post_t, self.settle = None, False
      else:
        standstill = True  # a rebound / creep right after the stop is still the stop: keep the hold firming
    if standstill:
      self.sent, self.holding = None, False
      if self.settle:
        if self.post_t >= SETTLE_MAX or (self.post_t >= SETTLE_MIN and abs(a_ego) < SETTLE_A):
          self.settle = False
        else:
          # the instant of the stop and the body's settle: never firmer than the end value (owner 11-09)
          # ... less the last let-off, which is for the wheel stop only and is taken back as soon as they stand
          self.last = max(self.last - LAST_BACK_RATE * DT_CTRL, 0.0)
          self.out = max(accel, END_ACCEL - downhill_extra(pitch, v_ego, accel),
                         self.eased - self.last_sent + self.last if self.eased is not None else -9.0)   # an eased end stays eased
          return self.out
      return self._update(accel, v_ego, standstill, a_ego, pitch)
    want = accel - downhill_extra(pitch, v_ego, accel)
    out = self._update(accel, v_ego, standstill, a_ego, pitch)
    need = end_need(v_ego, lead_d, lead_v)
    if out > want:  # the ceiling / line cut the request: never drop it in a step, and hold what the state needs
      held = min(out, -need)
      if self.sent is not None:
        # release just fast enough to be back on the end value as the wheels stop (time to stop at the present decel)
        t_stop = max(v_ego / max(-a_ego, END_DECEL_MIN), DT_CTRL)
        rate = max(END_RELEASE_RATE, (END_ACCEL - self.sent) / t_stop)
        held = float(np.clip(held, self.sent - END_FIRM_RATE * DT_CTRL, self.sent + rate * DT_CTRL))
      held = max(want, held)
      self.holding = held < out - 1e-3
      if self.holding:
        out = self.out = held  # the standstill hold then continues from what was really sent
    else:
      self.holding = False
    # the landing: the pedal comes up just before the stop (only eases; kept to the wheel stop)
    self.eased = None
    if v_ego > FEEL_V_OFF:
      self.feel = 0.0
    elif v_ego < REL_V and not self.holding:   # not while the end is held firm for the room that is left (END_NEED)
      if v_ego > FEEL_V_MIN and a_ego > STALL_A:
        self.feel = max(self.feel - REL_RATE * DT_CTRL, 0.0)   # the car is not stopping: back toward the plan
      elif self.feel > 0.0 or (v_ego > FEEL_V_MIN and v_ego < REL_T * max(min(-a_ego, -REL_GAIN * out), END_DECEL_MIN)):
        self.feel += REL_RATE * DT_CTRL
    if self.feel > 0.0 and v_ego < REL_V and not self.holding:
      eased = min(out + self.feel, max(out, min(REL_FRAC * out, REL_FLOOR, -need)))
      self.feel = eased - out   # no wind-up past the landing value
      if eased > out + 1e-6:
        out = self.out = self.eased = eased
    # the last let-off: a little more, sent LAST_T before the stop so that the car gives it as the wheels stop
    if v_ego > FEEL_V_OFF:
      self.last, self.last_t = 0.0, 0.0
    elif v_ego < REL_V and not self.holding:
      if self.last_t > 0.0:
        self.last_t += DT_CTRL
      if self.last_t > LAST_T + LAST_OVER:
        self.last = max(self.last - LAST_BACK_RATE * DT_CTRL, 0.0)   # the stop it was sent for did not come: back
      elif v_ego > FEEL_V_MIN and a_ego > STALL_A:
        self.last = max(self.last - LAST_RATE * DT_CTRL, 0.0)
      elif self.last > 0.0 or (v_ego > FEEL_V_MIN and v_ego < LAST_T * max(-a_ego, END_DECEL_MIN)):
        self.last += LAST_RATE * DT_CTRL
        self.last_t = max(self.last_t, DT_CTRL)
    if self.last > 0.0 and v_ego < REL_V and not self.holding:
      eased = min(out + self.last, max(out, min(out + LAST_D, LAST_CEIL, -need)))
      self.last = eased - out
      self.last_sent = self.last
      if eased > out + 1e-6:
        out = self.out = self.eased = eased
    else:
      self.last_sent = 0.0
    self.sent = out
    return out

  def _update(self, accel: float, v_ego: float, standstill: bool, a_ego: float, pitch: float | None) -> float:
    # downhill (owner-approved exception to item 0): the request and every end value below sit `extra` firmer
    extra = downhill_extra(pitch, v_ego, accel)
    accel -= extra
    end_accel = END_ACCEL - extra

    if standstill:
      if self.out is None:
        return accel
      self.out = max(accel, self.out - (HOLD_RATE if self.rolled else HOLD_SOFT_RATE) * DT_CTRL)
      if self.out <= accel + 1e-6:
        self.out = None
        return accel
      return self.out

    ceil_in = accel
    if v_ego <= CEIL_V:  # the fixed ceiling line (never firmer, whatever asked for it)
      ceil = float(np.interp(max(v_ego, 0.0), CEIL_BP, CEIL_A)) - extra
      if accel < ceil:
        accel = ceil
    if v_ego >= V_LINE:
      self.a_line, self.v_line, self.out, self.stall_t = accel, V_LINE, None, 0.0
      self.out = accel if accel > ceil_in else None
      return accel

    self.stall_t = self.stall_t + DT_CTRL if (v_ego > STALL_V and a_ego > STALL_A) else 0.0
    if self.a_line is None or self.stall_t >= STALL_T:  # braking started below the line, or a stall: anchor here
      self.a_line, self.v_line = accel, max(v_ego, STALL_V)
      if self.stall_t >= STALL_T:
        self.out = None
        return accel
    a_top = min(self.a_line, end_accel)
    floor = end_accel + (a_top - end_accel) * min(max(v_ego, 0.0) / self.v_line, 1.0)
    if accel < floor:
      self.out = floor
      return floor
    self.out = accel if accel > ceil_in else None
    return accel
