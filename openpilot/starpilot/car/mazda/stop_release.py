"""When this Mazda leaves a stop that StarPilot's Conditional Experimental Mode is holding.

The stop-light detector (conditional_mode/stop.py) commits to a stop on the approach, and once the car stands plannerd's
apply_conditional_stop_hold keeps shouldStop set until the detector lets go, whatever the model and the lead say. The
detector lets go for a model path of 54 m and more, or for StoppedLeadRelease's departing lead (6.3-18 m, the same 54 m).
Behind another car on this car it did neither in time (logs/tools/stoproll2, 12-18 to 12-26: plannerd itself replayed on
the drives). It held 10 of the 12 stops with a lead; in the 9 of those where the car ahead drove off, openpilot said go
only after the driver's gas (7) or 1-2 s late, after a go of one model frame (2). Two reasons:
- openpilot's long control could not leave 'stopping' at a standstill on this car. The detector's guard against committing
  again to a stop it has just cleared needs that (longitudinal_launch_active), so behind a slow lead its handoff
  committed again on the next model frame, for a path 4 m longer than the one it had just accepted (route 00000054
  12:25:15.03). values.openpilot_leaves_standstill is the fix, and enough for 3 of the 9;
- in the other 6 the model's path behind the car ahead was 5-51 m long while it already said go, or not monotonic to the
  millimetre, as a standing car's mostly is not, which reads as no path at all.

So, on this car, the held stop is also released when the planner itself says go (the model, the lead MPC and the cruise
together: plannerd's plan before the hold) and, for RELEASE_DWELL_NS,
- the car ahead is driving off (LEAD_MOVING_MPS). A stopped car ahead owns the stop: the MPC holds behind it, and a car
  that drives off has the light, or is moving up in the queue and is still between this car and the light; or
- nobody is ahead, the model asks for a real start (CLEAR_LAUNCH_ACCEL) and no turn is signalled. With a turn signal the
  driver waits for a gap the model does not judge (0000000d 19:21:48, 0000004f 20:08:59, 00000058 19:46:12 and 19:56:28),
  so a turn keeps the detector's own rule.
On the 150 logged standstills in Drive, most of them held by the driver, the first rule, held for 0.3 s in all, went more
than 3 s before the driver in 2 of 45 (queues moving up) and the second, held for 0.5 s, in none of 17 (claims.py in
logs/tools/resume-code; without its signal and steering conditions in none of 24). The car controller asks the same of a go
with nobody ahead at a stop the detector never committed to (CLEAR_START_ACCEL), but for the steering angle.

A stop that has been let go of also has to stay let go of. The detector's own clear leaves its light latch set, and behind
a slow car ahead (under 2 m/s) its handoff commits to the same stop again on any frame with a path under 54 m or with long
control 'stopping' (a flicker of the plan's stop). The wheels turn by then, so nothing lets go until they stand: plannerd
braked the car to a stop 1.7 ft on, with the car ahead driving away (closed loop on the logs: the owner's roll and stop,
route 00000054 12-18 12:27:55, and 0000005d 12-20 13:50:37). So when the detector lets go by itself and the plan goes, its
latch is cleared too (reset), as plannerd does for the two rules above.

A stop sign, a forced stop, a pedal, a door, the belt and stale or invalid inputs keep the hold, as in StoppedLeadRelease.
"""
import math

from opendbc.car import structs
from opendbc.car.mazda.values import openpilot_leaves_standstill

SOURCES = ('carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState', 'modelV2')
MAX_AGE_NS = 150_000_000
RELEASE_DWELL_NS = 100_000_000   # three model frames; the car controller then waits for the plan's go to last as well
MIN_TARGET_ACCEL = .1        # drive_helpers.should_stop: below this the plan is a stop
LEAD_MOVING_MPS = .3
LEAD_MAX_DISTANCE_M = 20.
LEAD_MAX_LATERAL_M = 1.5
CLEAR_LAUNCH_ACCEL = .3      # StarPilot's own floor for a launch (projection._stationary_launch_clear)
CLEAR_MAX_STEERING_DEG = 25. # turn_scene.MIN_STEERING_ANGLE_DEG: from here on it is a turn


def eligible(cp) -> bool:
  """The car whose stops openpilot itself holds and leaves: radar emulation (values.openpilot_leaves_standstill)."""
  return openpilot_leaves_standstill(cp) and not (cp.passive or cp.dashcamOnly or cp.notCar)


class MazdaStopRelease:
  """plannerd's owner of a held stop (conditional_mode.stop_release.owner_for): StarPilot's own release and the two above."""

  def __init__(self, native):
    self.native = native
    self.held: tuple | None = None   # the planner and the detector of the stop plannerd is holding
    self.reset()

  def reset(self) -> None:
    """plannerd calls this on every frame on which it holds no stop, so also on the one on which the detector let go by itself."""
    self.native.reset()
    self._clear()
    if self.held is not None and not self.held[1].committed:
      planner, detector = self.held
      self.held = None
      if planner.output_should_stop is False:
        detector._reset_light()  # not while the plan still stops (the car ahead stands): there the handoff keeps the stop

  def _clear(self) -> None:
    self.kind = None
    self.since_ns = self.last_ns = self.model_ns = 0

  def sample(self, sm, cp, planner, detector, *, now_ns: int, drive_id: int) -> bool:
    self.held = planner, detector
    native = self.native.sample(sm, cp, planner, detector, now_ns=now_ns, drive_id=drive_id)
    try:
      kind = self._go(sm, planner, detector, now_ns, drive_id)
      stamp = int(sm.logMonoTime['modelV2'])
    except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError, RuntimeError):
      kind, stamp = None, 0
    if kind is None:
      self._clear()
      return native
    if kind != self.kind or not self.last_ns < now_ns <= self.last_ns + MAX_AGE_NS or stamp <= self.model_ns:
      self.kind, self.since_ns = kind, now_ns
    self.last_ns, self.model_ns = now_ns, stamp
    return native or now_ns - self.since_ns >= RELEASE_DWELL_NS

  @staticmethod
  def _go(sm, planner, detector, now_ns: int, drive_id: int) -> str | None:
    car, model, control = sm['carState'], sm['modelV2'], sm['carControl']
    if (not 0 < drive_id < now_ns or detector.standstill_reason == 'sign' or
        planner.output_should_stop is not False or model.action.shouldStop or
        not math.isfinite(planner.output_a_target) or planner.output_a_target < MIN_TARGET_ACCEL or
        planner.fcw or planner.mpc.solution_status != 0 or
        planner.force_stop_plan.forcing or planner.force_stop_plan.should_stop or
        not car.standstill or car.vEgoRaw != 0. or car.gearShifter != structs.CarState.GearShifter.drive or
        car.gasPressed or car.brakePressed or not car.canValid or car.canTimeout or car.accFaulted or
        car.doorOpen or car.seatbeltUnlatched or
        not control.enabled or not control.longActive or not sm['selfdriveState'].enabled or
        sm['controlsState'].forceDecel):
      return None
    for name in SOURCES:
      received = int(sm.recv_time[name] * 1e9)
      if not (sm.valid[name] and sm.alive[name] and
              drive_id < sm.logMonoTime[name] <= now_ns and now_ns - sm.logMonoTime[name] <= MAX_AGE_NS and
              drive_id < received <= now_ns and now_ns - received <= MAX_AGE_NS):
        return None
    lead = sm['radarState'].leadOne
    if lead.present:
      moving = (0. < lead.dRel <= LEAD_MAX_DISTANCE_M and abs(lead.yRel) <= LEAD_MAX_LATERAL_M and
                LEAD_MOVING_MPS <= lead.vLead < 100.)
      return 'lead' if moving else None
    clear = (not sm['radarState'].leadTwo.present and model.action.desiredAcceleration >= CLEAR_LAUNCH_ACCEL and
             not (car.leftBlinker or car.rightBlinker) and abs(car.steeringAngleDeg) < CLEAR_MAX_STEERING_DEG)
    return 'clear' if clear else None
