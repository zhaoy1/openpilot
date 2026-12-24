from openpilot.cereal import log
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_lead_danger_factor

V_EGO = 20.


def lead(closing_speed, d_rel=40.):
  return log.RadarState.LeadData(present=True, dRel=d_rel, vLead=V_EGO - closing_speed)


class TestLeadDangerFactor(OpenpilotTestCase):
  @parameterized.expand([(-5., 0.8), (0., 0.8), (2., 0.82), (3., 0.85), (4., 0.88), (7., 0.92), (20., 0.92)])
  def test_rises_with_closing_speed(self, closing_speed, factor):
    self.assertAlmostEqual(get_lead_danger_factor(V_EGO, log.RadarState(leadOne=lead(closing_speed))), factor, places=5)

  def test_no_lead(self):
    self.assertAlmostEqual(get_lead_danger_factor(V_EGO, log.RadarState()), 0.8, places=5)

  def test_uses_the_closest_lead(self):
    radarstate = log.RadarState(leadOne=lead(0., d_rel=50.), leadTwo=lead(7., d_rel=20.))
    self.assertAlmostEqual(get_lead_danger_factor(V_EGO, radarstate), 0.92, places=5)
    radarstate = log.RadarState(leadOne=lead(0., d_rel=20.), leadTwo=lead(7., d_rel=50.))
    self.assertAlmostEqual(get_lead_danger_factor(V_EGO, radarstate), 0.8, places=5)
