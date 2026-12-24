import numpy as np

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.closing_gap import MAX_CORRECTION, MAX_RATE, WINDOW, ClosingGap

V_EGO = 28.


def lead(d_rel, v_rel=0., v_ego=V_EGO, radar=False):
  return log.RadarState.LeadData(present=True, dRel=float(d_rel), vRel=v_rel, vLead=v_ego + v_rel, radar=radar)


def run(gaps, **kwargs):
  closing_gap = ClosingGap()
  return np.array([closing_gap.update(lead(d, **kwargs)) for d in gaps])


def shrinking(speed, start=50., frames=2 * WINDOW):
  return start - speed * np.arange(frames) * DT_MDL


class TestClosingGap(OpenpilotTestCase):
  def test_corrects_unreported_closing(self):
    self.assertAlmostEqual(run(shrinking(2.5))[-1], 1.5, places=3)  # 2.5 m/s closing less the 1 m/s margin

  def test_limited_in_size_and_rate(self):
    corrections = run(shrinking(6.))
    self.assertAlmostEqual(corrections.max(), MAX_CORRECTION, places=3)
    self.assertLessEqual(np.abs(np.diff(corrections)).max(), MAX_RATE + 1e-6)

  def test_no_correction_when_speeds_explain_it(self):
    self.assertEqual(run(shrinking(5.), v_rel=-5.).max(), 0.)

  def test_no_correction_for_steady_or_growing_gap(self):
    self.assertEqual(run(np.full(2 * WINDOW, 45.)).max(), 0.)
    self.assertEqual(run(shrinking(-3., start=30.)).max(), 0.)

  def test_highway_and_close_leads_only(self):
    self.assertEqual(run(shrinking(4., start=30.), v_ego=14.).max(), 0.)
    self.assertEqual(run(shrinking(2., start=90.)).max(), 0.)

  def test_not_for_radar_leads(self):
    self.assertEqual(run(shrinking(4.), radar=True).max(), 0.)

  def test_cut_in_is_not_a_slowing_lead(self):
    corrections = run(np.concatenate([np.full(WINDOW, 50.), np.full(2 * WINDOW, 30.)]))
    self.assertLess(corrections.max(), 1.)  # a short blip until the step is recognized
    self.assertEqual(corrections[-WINDOW:].max(), 0.)

  def test_lost_lead_starts_over(self):
    closing_gap = ClosingGap()
    for d in shrinking(4.):
      closing_gap.update(lead(d))
    self.assertGreater(closing_gap.correction, 0.)
    self.assertEqual(closing_gap.update(log.RadarState.LeadData()), 0.)
    self.assertEqual(closing_gap.update(lead(30.)), 0.)
