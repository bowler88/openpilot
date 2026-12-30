import itertools
from types import SimpleNamespace

from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.gas_release_ramp import COMFORT_JERK, MAX_RAMP_TIME, MAX_SPEED, GasReleaseRamp

A_PLAN = -1.5


def lead(d_rel, v_lead=0.0):
  return SimpleNamespace(dRel=d_rel, vLead=v_lead)


class TestGasReleaseRamp(OpenpilotTestCase):
  def release(self, v_ego=1.0, leads=None, **kwargs):
    ramp = GasReleaseRamp()
    leads = [lead(6.0)] if leads is None else leads
    ramp.update(A_PLAN, v_ego, True, leads)
    return [ramp.update(A_PLAN, v_ego, False, leads, **kwargs) for _ in range(int(3.0 / DT_MDL))]

  def test_builds_up_from_zero(self):
    ramp = GasReleaseRamp()
    assert ramp.update(A_PLAN, 1.0, True, [lead(6.0)]) == 0.0

    accels = self.release()
    assert abs(accels[0] + COMFORT_JERK * DT_MDL) < 1e-6
    assert all(b <= a for a, b in itertools.pairwise(accels))
    assert all(a >= A_PLAN for a in accels)
    assert accels[-1] == A_PLAN

  def test_never_brakes_harder_than_plan(self):
    ramp = GasReleaseRamp()
    ramp.update(0.5, 1.0, True, [lead(6.0)])
    for a_plan in (0.5, 0.0, -0.01, -0.3, -2.0):
      assert ramp.update(a_plan, 1.0, False, [lead(6.0)]) >= a_plan

  def test_passes_plan_through(self):
    for kwargs in ({'leads': []}, {'leads': [lead(2.5)]}, {'leads': [lead(6.0), lead(2.0)]}, {'v_ego': MAX_SPEED + 0.1},
                   {'leads': [lead(4.0, v_lead=-3.0)]}, {'allowed': False}):
      with self.subTest(kwargs=kwargs):
        assert set(self.release(**kwargs)) == {A_PLAN}

  def test_builds_up_faster_with_less_room(self):
    assert self.release(v_ego=1.5, leads=[lead(4.0)])[5] < self.release(v_ego=1.5, leads=[lead(8.0)])[5]

  def test_cancels_when_gap_closes(self):
    ramp = GasReleaseRamp()
    ramp.update(A_PLAN, 1.0, True, [lead(6.0)])
    assert ramp.update(A_PLAN, 1.0, False, [lead(6.0)]) > A_PLAN
    assert ramp.update(A_PLAN, 1.0, False, [lead(2.0)]) == A_PLAN
    assert ramp.update(A_PLAN, 1.0, False, [lead(6.0)]) == A_PLAN  # stays off until the next gas press

  def test_only_after_gas(self):
    ramp = GasReleaseRamp()
    assert ramp.update(A_PLAN, 1.0, False, [lead(6.0)]) == A_PLAN

  def test_time_limit(self):
    ramp = GasReleaseRamp()
    ramp.update(-3.5, 1.0, True, [lead(6.0)])
    accels = [ramp.update(-3.5, 1.0, False, [lead(6.0)]) for _ in range(int(MAX_RAMP_TIME / DT_MDL) + 2)]
    assert accels[-1] == -3.5
