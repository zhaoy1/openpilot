"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.sunnypilot.car.rivian.carstate_ext import MAX_SET_SPEED, MIN_SET_SPEED, CarStateExt
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP

IDLE, UP_1, UP_2, DOWN_1, DOWN_2 = 0, 1, 2, 3, 4
CARSTATE_DEFAULT = 145 * CV.KPH_TO_MS  # carstate's cruiseState.speed before update_ext (V_CRUISE_MAX)


class _FakeParser:
  def __init__(self):
    self.vl = {"VDM_AdasSts": {"VDM_UserAdasRequest": IDLE}}


class TestStockHarnessSetSpeed:
  def _make(self, long=True, harness=False):
    CP = structs.CarParams(brand='rivian', openpilotLongitudinalControl=long)
    CP_SP = structs.CarParamsSP()
    if harness:
      CP_SP.flags |= RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE.value
    self.parser = _FakeParser()
    return CarStateExt(CP, CP_SP)

  def _step(self, cs, vdm=IDLE, cruise=False, mph=50., gas=False):
    self.parser.vl["VDM_AdasSts"]["VDM_UserAdasRequest"] = vdm
    ret = structs.CarState()
    ret.cruiseState.enabled = cruise
    ret.cruiseState.speed = CARSTATE_DEFAULT
    ret.vEgoCluster = mph * CV.MPH_TO_MS
    ret.gasPressed = gas
    cs.update_longitudinal_stock(ret, self.parser) if not (cs.CP_SP.flags & RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE) else None
    return ret.cruiseState.speed * CV.MS_TO_MPH

  def test_engages_at_the_current_speed(self):
    cs = self._make()
    self._step(cs, mph=47)
    self._step(cs, DOWN_1, mph=47)  # the stalk press that engages: cruise isn't on yet
    assert round(self._step(cs, DOWN_1, cruise=True, mph=47.4), 1) == 47.0
    assert round(self._step(cs, IDLE, cruise=True, mph=52), 1) == 47.0  # driving faster doesn't move it

  def _engaged(self, mph):
    cs = self._make()
    self._step(cs, mph=mph)
    self._step(cs, DOWN_1, cruise=True, mph=mph)
    self._step(cs, IDLE, cruise=True, mph=mph)
    return cs

  def _press(self, cs, frames, **kw):
    for _ in range(frames):
      self._step(cs, DOWN_1, cruise=True, **kw)
    return round(self._step(cs, IDLE, cruise=True, **kw), 1)

  def test_engaging_press_is_not_an_adjustment(self):
    cs = self._make()
    self._step(cs, DOWN_1, mph=47)
    for _ in range(120):  # held through the engagement
      self._step(cs, DOWN_1, cruise=True, mph=47)
    assert round(self._step(cs, IDLE, cruise=True, mph=47), 1) == 47.0
    assert self._press(cs, 10, mph=47) == 48.0

  def test_tap_adds_one_mph(self):
    cs = self._engaged(47)
    assert self._press(cs, 10, mph=47) == 48.0
    assert self._press(cs, 49, mph=60) == 49.0  # the current speed only counts with the gas pressed

  def test_tap_with_gas_takes_the_current_speed(self):
    cs = self._engaged(47)
    assert self._press(cs, 10, mph=55, gas=True) == 55.0
    assert self._press(cs, 10, mph=50, gas=True) == 56.0  # slower than the set speed: +1

  def test_hold_goes_to_the_next_5_mph(self):
    for start, expected in ((47, (50.0, 55.0, 60.0)), (50, (55.0, 60.0, 65.0)), (30, (35.0, 40.0, 45.0))):
      for steps, mph in enumerate(expected, start=1):
        assert self._press(self._engaged(start), 50 * steps, mph=start) == mph  # and the release adds nothing

  def test_cancel_and_engage_again_resets(self):
    cs = self._engaged(47)
    self._press(cs, 100, mph=47)
    self._step(cs, UP_1, mph=40)
    assert round(self._step(cs, IDLE, cruise=True, mph=40), 1) == 40.0

  def test_limits(self):
    cs = self._make()
    self._step(cs, mph=8)
    assert abs(self._step(cs, IDLE, cruise=True, mph=8) - MIN_SET_SPEED * CV.MS_TO_MPH) < 1e-3
    self._press(cs, 1000, mph=8)
    assert abs(self._step(cs, IDLE, cruise=True, mph=8) - MAX_SET_SPEED * CV.MS_TO_MPH) < 1e-3

  def test_only_without_harness_and_with_openpilot_long(self):
    for cs in (self._make(long=False), self._make(harness=True)):
      ret = structs.CarState()
      ret.cruiseState.enabled = True
      ret.cruiseState.speed = CARSTATE_DEFAULT
      ret.vEgoCluster = 50 * CV.MPH_TO_MS
      self.parser.vl["VDM_AdasSts"]["VDM_UserAdasRequest"] = DOWN_1
      parsers = {Bus.pt: self.parser}
      if cs.CP_SP.flags & RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE:
        continue  # the harness path needs the alt bus; its behaviour is unchanged
      cs.update_ext(ret, parsers)
      assert abs(ret.cruiseState.speed - CARSTATE_DEFAULT) < 1e-3
