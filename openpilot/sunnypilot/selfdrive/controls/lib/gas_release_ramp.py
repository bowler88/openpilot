from openpilot.common.realtime import DT_MDL

MAX_SPEED = 3.0        # m/s, only soften the brake when the gas is released below this speed
MAX_RAMP_TIME = 2.0    # s, after this the plan is always passed through
COMFORT_JERK = 1.0     # m/s^3, how fast braking builds up when there is plenty of room
MAX_JERK = 4.0         # m/s^3, no softening once the available gap needs braking to build up faster than this
MIN_GAP = 2.0          # m, room to keep behind the lead when it is assumed to stop dead
REACTION_TIME = 0.3    # s, actuator lag and leftover acceleration from the gas pedal


class GasReleaseRamp:
  """Builds braking up from zero after a low speed gas override behind a lead, instead of applying the full plan at once.

  It can only make braking milder than the plan, never stronger, and passes the plan through whenever
  the gap is unknown, too small, or the driver did not just release the gas.
  """
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.reset()

  def reset(self):
    self.active = False
    self.elapsed = 0.0
    self.min_accel = 0.0

  @staticmethod
  def get_jerk(v_ego, leads):
    # jerk needed to stop MIN_GAP behind the closest lead with braking that builds up linearly from zero
    if not leads:
      return None
    jerk = COMFORT_JERK
    for lead in leads:
      v = max(v_ego - min(lead.vLead, 0.0), 0.0)  # treat a moving lead as stopped, account for one rolling back
      room = lead.dRel - v * REACTION_TIME - MIN_GAP
      if room <= 0.0:
        return None
      # stopping distance is 2/3 * v * sqrt(2 * v / jerk)
      jerk = max(jerk, 8.0 * v**3 / (9.0 * room**2))
    return jerk if jerk < MAX_JERK else None

  def update(self, a_target, v_ego, gas_pressed, leads, allowed=True):
    jerk = self.get_jerk(v_ego, leads)
    if not allowed or jerk is None or v_ego > MAX_SPEED:
      self.reset()
      return a_target

    if gas_pressed:
      # keep the plan ready to start from zero braking at the moment of release
      self.reset()
      self.active = True
      return max(a_target, 0.0)

    if not self.active:
      return a_target

    self.elapsed += self.dt
    self.min_accel -= jerk * self.dt
    if self.elapsed > MAX_RAMP_TIME or a_target >= self.min_accel:
      self.reset()
      return a_target
    return self.min_accel
