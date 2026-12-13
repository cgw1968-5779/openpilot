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
"""

LAT_TORQUE_KI = 0.30   # stock 0.15
