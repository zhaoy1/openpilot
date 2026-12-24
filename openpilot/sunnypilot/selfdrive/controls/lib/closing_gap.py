from collections import deque

import numpy as np

from openpilot.common.realtime import DT_MDL

# Without radar the camera reports a slowing lead 1-2 s late, while the measured gap is already shrinking.
# When the gap shrinks faster than the reported speeds explain, treat the lead as slower than reported.
WINDOW = round(3. / DT_MDL)       # the gap reading jumps by several meters between frames at 40-60 m, so fit a line over 3 s
MARGIN = 1.                       # m/s of mismatch to ignore
MAX_CORRECTION = 2.5              # m/s, so that a false trigger eases off instead of braking hard
MAX_RATE = 3. * DT_MDL            # m/s per frame
GAP_BP = [55., 65.]               # m, faded out beyond this because the reading gets too noisy
V_EGO_BP = [15., 20.]             # m/s, highway only

# A step in the gap is another car taking the lead's place, not the lead slowing down
STEP_FRAMES = round(0.5 / DT_MDL)
STEP_DISTANCE = 8.                # m


class ClosingGap:
  def __init__(self):
    self.history: deque[tuple[float, float]] = deque(maxlen=WINDOW)  # dRel, vRel
    self.correction = 0.

  def _target(self, v_ego: float) -> float:
    d_rel, v_rel = np.array(self.history).T
    if len(d_rel) >= 2 * STEP_FRAMES:
      before, after = np.median(d_rel[-2 * STEP_FRAMES:-STEP_FRAMES]), np.median(d_rel[-STEP_FRAMES:])
      if abs(after - before) > STEP_DISTANCE:
        self.history.clear()
        return 0.
    if len(d_rel) < WINDOW:
      return 0.

    gap_rate = np.polyfit(np.arange(WINDOW) * DT_MDL, d_rel, 1)[0]
    unexplained = np.mean(v_rel) - gap_rate - MARGIN
    weight = np.interp(np.mean(d_rel), GAP_BP, [1., 0.]) * np.interp(v_ego, V_EGO_BP, [0., 1.])
    return float(np.clip(unexplained, 0., MAX_CORRECTION) * weight)

  def update(self, lead) -> float:
    """m/s to take off the lead's reported speed, 0 for radar leads."""
    if not lead.present or lead.radar:
      self.history.clear()
      self.correction = 0.
      return 0.
    self.history.append((lead.dRel, lead.vRel))
    target = self._target(lead.vLead - lead.vRel)
    self.correction += float(np.clip(target - self.correction, -MAX_RATE, MAX_RATE))
    return self.correction
