"""
dragonpilot (dpcr, Corolla Cross Hybrid): integral gain of the lateral torque controller.

Owner 2026-12-13: route 00000030 bookmark 10:47:04 ("too far right, on the line": a right curve at 108 km/h, the car
78 cm inside, its right side 4-6 cm from the line for ~5 s) and route 00000032 bookmark 12:35:40 ("at 110 on the dash
in a right curve it again first drifted to the right line and then slowly came back in the curve; I want it centred
all the time": 45 cm inside), and the same day "the straights still sway slowly left and right".

What the 10:47 record shows (controlsState.lateralControlState.torqueState): for about 3 s of the curve entry the
car's lateral acceleration stayed 0.10-0.15 m/s^2 ABOVE the request (error -0.06..-0.14). The steering angle sat at
-0.86..-0.71 deg for 2.7 s while the output fell -0.34 -> -0.09 and the curvature at that angle kept rising
(5.8 -> 7.7e-4: the road banks into the curve). The lane pursuit above had already cut its request; the wheel did not
follow. The loop cannot remove an error of that size: P 0.8 x 0.14 = 0.11, the integral moved 0.02 in those 3 s
(KI 0.15), and the two together stay under the steering friction (learned 0.153 x latAccelFactor 1.47 = 0.22 m/s^2).
0.12 m/s^2 for 3 s is 54 cm - the drift that was seen. Over 15.5 min above 85 km/h of route 00000030: |error| median
0.035, p99 0.128; a same-sign error beyond 0.08 for 1.5 s or longer 8 times (median 2.4 s, longest 6.6 s). The slow
sway on straights is the same dead band (its corrections ask 0.11-0.13 of torque, inside the friction).

First, small step (owner: "do it, push"): KI 0.15 -> 0.30. The same 0.12 m/s^2 error now moves the integral 0.11
in 3 s instead of 0.05, about half the drift. Not simulated - there is no steering friction model to trust - so it is
road-tested in steps: if straights start to weave, back to 0.15; if it helps but not enough, next is full friction
compensation at a smaller error (opendbc lateral.FRICTION_THRESHOLD 0.2).

2026-12-13, second step (owner after route 00000034 on KI 0.30: "highway centring is closer to perfect" - the curves -
but "on a straight it still sways slowly left and right"; at 13:31:47 he marked a triple bookmark after holding the
centre with nine short pulses of his own, and the car went 16 cm right within 3 s of his hands leaving; "analyse the
cause" -> "do it"). Route 34, five straights (161 s, 87-110 km/h), 5-15 s band: the request leads the offset by 1.4 s
(model + lane centering are in time), but the car's curvature follows the request 0.75-1.3 s late and the tracking
error is as large as the curvature itself. The lag depends on the size of the request (20 s windows, all of the
route): swing 0.05-0.08 m/s^2 rms -> 0.75 s late, 65 % of it done; 0.08-0.12 -> 0.65 s, 75 %; 0.2-0.4 -> 0.60 s,
95 %; above 0.4 -> 0.55 s, 100 %. On a straight |error| is 0.031 median, 0.066 p90, so with the full friction
compensation only reached at an error of 0.2 the wheel gets 15-30 % of it and waits for the integral. A simple closed
loop with those numbers (lag 0.95 s, 72 %) leaves 42 % of each swing for the next one at a 6.6 s period (seen: 7-10
s); 0.70 s leaves 32 %, 0.50 s 5 %; more gain alone makes it worse (77 %), so neither KI nor KP is raised again.
LAT_FRICTION_THRESHOLD 0.15 (opendbc lateral.FRICTION_THRESHOLD is 0.2): the friction compensation is full at an
error of 0.15 m/s^2, i.e. a third more of it for every smaller error (+0.008 of torque at the median straight error,
+0.017 at p90); nothing changes above 0.2. Small step, not simulated (no steering friction model to trust): if the
wheel gets busy on straights, back to 0.2; if it helps but not enough, 0.12 next.
"""

LAT_TORQUE_KI = 0.30   # stock 0.15
LAT_FRICTION_THRESHOLD = 0.15   # m/s^2, stock 0.2 (opendbc lateral.FRICTION_THRESHOLD)
