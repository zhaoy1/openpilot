import numpy as np

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE

# The MPC keeps STOP_DISTANCE (6 m) on top of the follow time at every speed, which is also its whole gap behind a stopped car.
# Closer gap: 3 m at stops and in town, back to the full 6 m by 45 mph, so highway following doesn't change.
BUFFER_BP = [25. * CV.MPH_TO_MS, 45. * CV.MPH_TO_MS]
BUFFER_V = [3., STOP_DISTANCE]


class FollowBuffer:
  def __init__(self):
    self.params, self.enabled, self.frame = Params(), False, 0

  def update(self, v_plan: np.ndarray) -> np.ndarray:
    """Metres to take off the MPC's buffer at each node of the planned speed (0 when off)."""
    if self.frame % int(1. / DT_MDL) == 0:
      self.enabled = self.params.get_bool("FollowBufferReduced")
    self.frame += 1
    if not self.enabled:
      return np.zeros_like(v_plan)
    return STOP_DISTANCE - np.interp(v_plan, BUFFER_BP, BUFFER_V)
