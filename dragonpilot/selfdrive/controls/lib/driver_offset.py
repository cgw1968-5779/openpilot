"""
dragonpilot (dpcr, Corolla Cross Hybrid): the lane position the driver set by hand, remembered from a triple bookmark.

Owner 2026-12-13 (the day the highway centring became "closer to perfect", tag dpcr-lat-good-20261213): "if I correct
the wheel while the system drives, can the lateral command be trimmed by my correction?" -> "when I mark a triple
bookmark it is ideal: in the same situation always remember to use my manual adjustment" -> "remember the centring
my correction produced while I was correcting, not what happens after I let go" -> "every time I finish an ideal
manual adjustment I mark the triple bookmark within ten seconds" -> "do it, from 50 km/h up".

Until now a correction left nothing behind: while the driver steers the lane centering pauses, and when he lets go it
pulls the car back to the middle of the two lines.

What is remembered: the car's offset from the lane-line centre while his hand was on the wheel - the median of the
last TAKE_T of the last steering episode (steeringPressed, gaps up to PRESS_GAP joined) that ended within LOOKBACK
before the first of three bookmark presses (each within BM_GAP of the one before; a fourth press makes it a "4" and
nothing is learned). It is stored per situation - by condition, not by place (he did not choose; my recommendation):
straight / left curve / right curve (|desired curvature| K_BP) x speed band (V_BP centres 60, 80, 100, 120 km/h),
the newest episode counting NEW_W against what the cell held. Nothing is learned from an episode shorter than
PRESS_MIN, without trusted lines, below V_MIN, with a blinker or lane change, or further than MAX from the centre.
Every triple bookmark is noted in the file ('log', the last 40) with what was taken or why not.

How it is used: lane_centering shifts the lane centre it measures and pursues by the remembered offset (one place,
LaneCentering.centre_fit), blended over curvature and speed between the cells and moved at RATE, so the PD part, the
line pursuit and the fits all aim at the same shifted centre. With an empty table the shift is exactly 0 and nothing
changes. The file DRIVER_OFFSET_FILE is kept on the device; deleting it restores the lane centre.
"""
import json
import threading
from collections import deque

import numpy as np

from dragonpilot.selfdrive.controls.lib.curve_bias_learn import _write

DRIVER_OFFSET_FILE = "/data/dp_driver_offset.json"

V_MIN = 50.0 / 3.6                               # m/s: neither learned nor applied below (faded in over V_FADE)
V_FADE = 5.0 / 3.6                               # m/s below V_MIN
V_BP = [60.0 / 3.6, 80.0 / 3.6, 100.0 / 3.6, 120.0 / 3.6]  # m/s: band centres (50-70, 70-90, 90-110, 110+)
K_BP = [2.0e-4, 4.0e-4]                          # 1/m of |desired curvature|: straight .. curve
K_TAU = 1.0                                      # s: low-pass on the curvature that picks the cell
MAX = 0.25                                       # m: an offset further from the centre is not learned
NEW_W = 0.5                                      # weight of the newest episode against what the cell held
RATE = 0.05                                      # m/s: how fast the applied offset moves
LOOKBACK = 10.0                                  # s before the first press in which the steering episode must end
PRESS_GAP = 0.3                                  # s: steeringPressed gaps up to this are one episode
PRESS_MIN = 0.5                                  # s: a shorter episode is not an adjustment
TAKE_T = 1.0                                     # s at the end of the episode that is measured
TAKE_MIN = 0.4                                   # s of trusted line samples needed in it
BM_GAP = 2.0                                     # s between two presses of one group
HIST_T = LOOKBACK + 20.0                         # s of history kept
HIST_DT = 0.05                                   # s
KINDS = ('straight', 'left', 'right')
LOG_N = 40


class DriverOffset:
  def __init__(self, dt: float, path: str | None = DRIVER_OFFSET_FILE):
    self.dt = dt
    self.path = path
    self.table = {k: np.zeros(len(V_BP)) for k in KINDS}   # m, positive = LEFT of the lane centre
    self.count = {k: np.zeros(len(V_BP)) for k in KINDS}
    self.log: list = []
    self.d = 0.0             # the offset applied now (m, positive = left)
    self.k = 0.0             # low-passed desired curvature (positive = right)
    self.clock = 0.0
    self.hist: deque = deque(maxlen=int(HIST_T / HIST_DT))   # (t, pressed, offset or None, v, k)
    self.t_hist = -1.0
    self.bm_first = self.bm_last = None
    self.bm_n = 0
    self.last = None         # the last triple bookmark's outcome (for tests and the file's log)
    self._load()

  # --- what lane_centering reads ---
  def target(self, v_ego: float) -> float:
    w = float(np.interp(abs(self.k), K_BP, [0.0, 1.0]))
    side = 'right' if self.k > 0.0 else 'left'
    d = (1.0 - w) * float(np.interp(v_ego, V_BP, self.table['straight'])) + w * float(np.interp(v_ego, V_BP, self.table[side]))
    return d * float(np.interp(v_ego, [V_MIN - V_FADE, V_MIN], [0.0, 1.0]))

  # --- every control cycle ---
  def update(self, v_ego: float, curvature: float, offset: float | None, lat_active: bool, steering_pressed: bool,
             blocked: bool, bookmark: bool) -> float:
    """offset: the car's offset from the TRUE lane-line centre (positive = left), None without trusted lines;
    blocked: blinker or lane change. Returns the offset to apply now."""
    self.clock += self.dt
    self.k += (curvature - self.k) * min(self.dt / K_TAU, 1.0)
    goal = self.target(v_ego) if lat_active and not blocked else 0.0
    self.d = min(max(goal, self.d - RATE * self.dt), self.d + RATE * self.dt)
    if self.clock - self.t_hist >= HIST_DT - 1e-9:
      self.t_hist = self.clock
      ok = lat_active and not blocked and v_ego >= V_MIN
      self.hist.append((self.clock, bool(steering_pressed) and lat_active, offset if ok else None, v_ego, self.k))
    if bookmark:
      if self.bm_last is None or self.clock - self.bm_last > BM_GAP:
        self.bm_first, self.bm_n = self.clock, 0
      self.bm_last = self.clock
      self.bm_n += 1
    elif self.bm_last is not None and self.clock - self.bm_last > BM_GAP:
      if self.bm_n == 3:
        self._learn(self.bm_first)
      self.bm_first = self.bm_last = None
      self.bm_n = 0
    return self.d

  # --- learning ---
  def _learn(self, t_first: float):
    h = [s for s in self.hist if s[0] <= t_first]
    end = next((i for i in range(len(h) - 1, -1, -1) if h[i][1]), None)
    if end is None or h[end][0] < t_first - LOOKBACK:
      return self._note('no steering in the 10 s before')
    start = end
    for i in range(end - 1, -1, -1):
      if h[i][1]:
        if h[start][0] - h[i][0] > PRESS_GAP + HIST_DT:
          break
        start = i
    if h[end][0] - h[start][0] + HIST_DT < PRESS_MIN:
      return self._note('steering too short')
    take = [s for s in h[start:end + 1] if s[0] >= h[end][0] - TAKE_T and s[2] is not None]
    if len(take) * HIST_DT < TAKE_MIN:
      return self._note('no trusted lane lines / below 50 km/h / blinker')
    off = float(np.median([s[2] for s in take]))
    v = float(np.median([s[3] for s in take]))
    k = float(np.median([s[4] for s in take]))
    if abs(off) > MAX:
      return self._note('further than %.2f m from the centre' % MAX, off=off, v=v, k=k)
    kind = 'straight' if abs(k) < 0.5 * (K_BP[0] + K_BP[1]) else ('right' if k > 0.0 else 'left')
    i = int(np.argmin([abs(v - x) for x in V_BP]))
    old = float(self.table[kind][i])
    self.table[kind][i] = off if self.count[kind][i] == 0 else (1.0 - NEW_W) * old + NEW_W * off
    self.count[kind][i] += 1
    self._note('learned', off=off, v=v, k=k, kind=kind, band=i, old=old, new=float(self.table[kind][i]))

  def _note(self, result: str, **kw):
    self.last = dict(result=result, **{a: (round(b, 5) if isinstance(b, float) else b) for a, b in kw.items()})
    self.log = (self.log + [self.last])[-LOG_N:]
    self._save()

  # --- the file ---
  def _load(self):
    if not self.path:
      return
    try:
      with open(self.path) as f:
        d = json.load(f)
      if [round(float(x), 3) for x in d['v_bp']] != [round(x, 3) for x in V_BP]:
        return
      for k in KINDS:
        t, c = np.array(d['table'][k], dtype=float), np.array(d['count'][k], dtype=float)
        if t.shape == (len(V_BP),) and c.shape == (len(V_BP),) and np.all(np.isfinite(t)):
          self.table[k], self.count[k] = np.clip(t, -MAX, MAX), c
      self.log = list(d.get('log', []))[-LOG_N:]
    except Exception:
      pass   # no file yet, or unreadable: the lane centre

  def _save(self):
    if not self.path:
      return
    data = json.dumps({'v_bp': [float(x) for x in V_BP], 'table': {k: [float(x) for x in self.table[k]] for k in KINDS},
                       'count': {k: [float(x) for x in self.count[k]] for k in KINDS}, 'log': self.log})
    threading.Thread(target=_write, args=(self.path, data), daemon=True).start()
