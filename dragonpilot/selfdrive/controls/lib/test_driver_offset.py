import json
from types import SimpleNamespace as N

import numpy as np

from dragonpilot.selfdrive.controls.lib import driver_offset as D
from dragonpilot.selfdrive.controls.lib import lane_centering as LCm

DT = 0.01
V100 = 100.0 / 3.6


def run(do, seconds, v=V100, k=0.0, offset=0.0, pressed=False, active=True, blocked=False):
  for _ in range(int(round(seconds / DT))):
    do.update(v, k, offset, active, pressed, blocked, False)


def press(do, n, gap=0.5, **kw):
  for i in range(n):
    do.update(kw.get('v', V100), kw.get('k', 0.0), kw.get('offset', 0.0), True, False, False, True)
    run(do, gap, **kw)


def adjust_and_mark(do, off, v=V100, k=0.0, hold=2.0, wait=3.0, n=3):
  run(do, 5.0, v=v, k=k, offset=0.0)
  run(do, hold, v=v, k=k, offset=off, pressed=True)        # his hand: the car sits at `off`
  run(do, wait, v=v, k=k, offset=0.02)                      # let go: the system pulls it back
  press(do, n, v=v, k=k, offset=0.02)
  run(do, D.BM_GAP + 0.2, v=v, k=k, offset=0.02)


def test_empty_table_applies_nothing():
  do = D.DriverOffset(DT, None)
  run(do, 20.0, offset=0.1, pressed=True)
  assert do.d == 0.0 and do.target(V100) == 0.0


def test_triple_bookmark_remembers_the_position_during_the_correction_not_after():
  do = D.DriverOffset(DT, None)
  adjust_and_mark(do, 0.12)
  assert do.last['result'] == 'learned' and do.last['kind'] == 'straight' and do.last['band'] == 2
  assert abs(do.table['straight'][2] - 0.12) < 1e-6          # 0.12 (his hand), not 0.02 (after he let go)
  run(do, 5.0)
  assert abs(do.d - 0.12) < 1e-6                            # applied, after moving there at RATE
  # ...moved at RATE, no step
  do2 = D.DriverOffset(DT, None)
  do2.table['straight'][2] = 0.12
  d0 = do2.update(V100, 0.0, 0.0, True, False, False, False)
  assert 0.0 < d0 <= D.RATE * DT + 1e-9


def test_one_two_and_four_presses_learn_nothing():
  for n in (1, 2, 4):
    do = D.DriverOffset(DT, None)
    adjust_and_mark(do, 0.12, n=n)
    assert do.last is None and not do.table['straight'].any()


def test_not_learned_without_steering_too_long_ago_too_short_or_too_far():
  do = D.DriverOffset(DT, None)
  run(do, 12.0)
  press(do, 3)
  run(do, 3.0)
  assert do.last['result'].startswith('no steering')
  do = D.DriverOffset(DT, None)
  adjust_and_mark(do, 0.12, wait=11.0)                      # he marked more than 10 s after letting go
  assert do.last['result'].startswith('no steering')
  do = D.DriverOffset(DT, None)
  adjust_and_mark(do, 0.12, hold=0.2)
  assert do.last['result'] == 'steering too short'
  do = D.DriverOffset(DT, None)
  adjust_and_mark(do, 0.40)
  assert do.last['result'].startswith('further than') and not do.table['straight'].any()
  do = D.DriverOffset(DT, None)
  adjust_and_mark(do, 0.12, v=45.0 / 3.6)                   # below 50 km/h
  assert do.last['result'].startswith('no trusted') and not do.table['straight'].any()


def test_cells_by_curve_side_and_speed_and_the_newest_counts_half():
  do = D.DriverOffset(DT, None)
  adjust_and_mark(do, -0.10, k=8e-4)                        # right curve at 100 km/h: 10 cm right of the centre
  assert do.last['kind'] == 'right' and do.last['band'] == 2
  adjust_and_mark(do, 0.08, k=-8e-4, v=62.0 / 3.6)          # left curve at 62 km/h
  assert do.last['kind'] == 'left' and do.last['band'] == 0
  assert do.table['straight'].any() == False
  adjust_and_mark(do, -0.20, k=8e-4)                        # the same cell again
  assert abs(do.table['right'][2] + 0.15) < 1e-6
  # used: on a straight nothing, in a right curve at 100 km/h the cell, at 90 km/h half of it (the 80 km/h cell is empty)
  do.k = 0.0
  assert do.target(V100) == 0.0
  do.k = 8e-4
  assert abs(do.target(V100) + 0.15) < 1e-6
  assert abs(do.target(90.0 / 3.6) + 0.075) < 1e-6
  do.k = 3e-4                                               # between straight and curve: blended
  assert abs(do.target(V100) + 0.075) < 1e-6
  do.k = 8e-4
  assert do.target(45.0 / 3.6) == 0.0                       # gone below 50 km/h


def test_released_while_blocked_or_inactive():
  do = D.DriverOffset(DT, None)
  do.table['straight'][2] = 0.12
  run(do, 5.0)
  assert abs(do.d - 0.12) < 1e-6
  run(do, 5.0, blocked=True)                                # blinker / lane change: back to the lane centre at RATE
  assert do.d == 0.0
  run(do, 5.0)
  run(do, 5.0, active=False)
  assert do.d == 0.0


def test_file_round_trip_and_log(tmp_path):
  path = str(tmp_path / "driver_offset.json")
  do = D.DriverOffset(DT, path)
  adjust_and_mark(do, 0.12)
  for _ in range(200):
    try:
      d = json.loads(open(path).read())
      break
    except Exception:
      import time
      time.sleep(0.01)
  assert abs(d['table']['straight'][2] - 0.12) < 1e-6 and d['log'][-1]['result'] == 'learned'
  do2 = D.DriverOffset(DT, path)
  assert abs(do2.table['straight'][2] - 0.12) < 1e-6 and do2.count['straight'][2] == 1


def model(left, right, slope=0.0):
  x = np.array([0.0, 2.0, 5.0, 9.0, 14.0, 20.0, 27.0, 35.0, 44.0, 54.0, 65.0, 77.0, 90.0, 104.0, 119.0, 135.0])
  mk = lambda y0: N(x=x, y=y0 + slope * x)
  model.fid = getattr(model, 'fid', 0) + 1
  return N(laneLines=[mk(left - 3.5), mk(left), mk(right), mk(right + 3.5)], laneLineProbs=[0.9, 0.99, 0.99, 0.9],
           frameId=model.fid, meta=N(laneChangeState=0))


def test_lane_centering_aims_at_the_shifted_centre_and_is_unchanged_without_a_memory():
  CS = N(vEgo=V100, steeringPressed=False, leftBlinker=False, rightBlinker=False)
  # the car 0.12 m LEFT of the lane centre (lines at -1.63 / +1.87)
  a, b = LCm.LaneCentering(DT), LCm.LaneCentering(DT)
  b.driver.table['straight'][2] = 0.12
  for i in range(1500):
    md = model(-1.63, 1.87)
    ka = LCm.apply_lane_centering(a, 0.0, md, CS, True, 0.0)
    kb = LCm.apply_lane_centering(b, 0.0, md, CS, True, 0.0)
  assert ka > 2e-5                                          # no memory: steer right, back to the centre
  assert abs(kb) < 0.3 * ka                                 # remembered 0.12 left: (almost) nothing to correct
  assert abs(LCm.true_offset(b, md) - 0.12) < 1e-6          # the true offset is still measured against the real centre
