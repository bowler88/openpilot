from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL

MAX_SPEED = 20.0 * CV.KPH_TO_MS  # only soften the brake when the gas is released below this speed
MAX_RAMP_TIME = 2.0              # s, after this the plan is always passed through
COMFORT_JERK = 1.0               # m/s^3, how fast braking builds up


class GasReleaseRamp:
  """Builds braking up from zero after a low speed gas override, instead of applying the full plan at once.

  Applies with or without a lead, and to braking requested by any source, including the driving model.
  The gap to the lead is deliberately NOT checked: the driver must be ready to brake.
  It can only make braking milder than the plan, never stronger.
  """
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.reset()

  def reset(self):
    self.active = False
    self.elapsed = 0.0
    self.min_accel = 0.0

  def update(self, a_target, v_ego, gas_pressed, allowed=True):
    if not allowed:
      self.reset()
      return a_target

    if gas_pressed:
      self.reset()
      # keep the plan ready to start from zero braking at the moment of release
      self.active = v_ego < MAX_SPEED
      return max(a_target, 0.0) if self.active else a_target

    if not self.active:
      return a_target

    self.elapsed += self.dt
    self.min_accel -= COMFORT_JERK * self.dt
    if self.elapsed > MAX_RAMP_TIME or a_target >= self.min_accel:
      self.reset()
      return a_target
    return self.min_accel
