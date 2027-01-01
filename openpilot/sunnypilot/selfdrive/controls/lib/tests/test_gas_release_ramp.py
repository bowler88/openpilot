import itertools

from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.gas_release_ramp import COMFORT_JERK, MAX_RAMP_TIME, MAX_SPEED, GasReleaseRamp

A_PLAN = -1.5


class TestGasReleaseRamp(OpenpilotTestCase):
  def release(self, v_ego=1.0, a_plan=A_PLAN, **kwargs):
    ramp = GasReleaseRamp()
    ramp.update(a_plan, v_ego, True)
    return [ramp.update(a_plan, v_ego, False, **kwargs) for _ in range(int(3.0 / DT_MDL))]

  def test_builds_up_from_zero(self):
    assert GasReleaseRamp().update(A_PLAN, 1.0, True) == 0.0
    for v_ego in (0.0, 1.0, MAX_SPEED - 0.1):
      with self.subTest(v_ego=v_ego):
        accels = self.release(v_ego=v_ego)
        assert abs(accels[0] + COMFORT_JERK * DT_MDL) < 1e-6
        assert all(b <= a for a, b in itertools.pairwise(accels))
        assert all(a >= A_PLAN for a in accels)
        assert accels[-1] == A_PLAN

  def test_never_brakes_harder_than_plan(self):
    ramp = GasReleaseRamp()
    ramp.update(0.5, 1.0, True)
    for a_plan in (0.5, 0.0, -0.01, -0.3, -2.0):
      assert ramp.update(a_plan, 1.0, False) >= a_plan

  def test_passes_plan_through(self):
    assert set(self.release(v_ego=MAX_SPEED + 0.1)) == {A_PLAN}
    assert set(self.release(allowed=False)) == {A_PLAN}

  def test_released_just_below_limit(self):
    # leftover acceleration crossing the speed limit must not apply the full brake at once
    ramp = GasReleaseRamp()
    ramp.update(A_PLAN, MAX_SPEED - 0.05, True)
    assert ramp.update(A_PLAN, MAX_SPEED + 0.05, False) > A_PLAN

  def test_slowing_below_limit_without_gas(self):
    ramp = GasReleaseRamp()
    ramp.update(A_PLAN, MAX_SPEED + 1.0, True)
    assert ramp.update(A_PLAN, MAX_SPEED - 1.0, False) == A_PLAN

  def test_cancel_stays_off_until_next_gas(self):
    ramp = GasReleaseRamp()
    ramp.update(A_PLAN, 1.0, True)
    assert ramp.update(A_PLAN, 1.0, False) > A_PLAN
    assert ramp.update(A_PLAN, 1.0, False, allowed=False) == A_PLAN
    assert ramp.update(A_PLAN, 1.0, False) == A_PLAN

  def test_only_after_gas(self):
    assert GasReleaseRamp().update(A_PLAN, 1.0, False) == A_PLAN

  def test_time_limit(self):
    n = int(MAX_RAMP_TIME / DT_MDL)
    accels = self.release(a_plan=-3.5)
    assert accels[n - 2] > -3.5
    assert set(accels[n + 1:]) == {-3.5}
