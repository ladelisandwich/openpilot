"""The Mazda's release of a stop that StarPilot's Conditional Experimental Mode holds (stop_release.py), through plannerd's own
apply_conditional_stop_hold with StarPilot's own stop detector, and what LongControl then does at the standstill."""
import math
import random
from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.mazda.tests.emulation_bus import ti_re_cp
from opendbc.car.mazda.tests.test_stop_and_go_sp7 import owners_cp
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags, openpilot_leaves_standstill
from openpilot.selfdrive.controls import plannerd
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.starpilot.car.mazda.stop_release import MazdaStopRelease, eligible
from openpilot.starpilot.conditional_mode.stop import StopFrame, StopLead, StopLightDetector
from openpilot.starpilot.conditional_mode.stop_release import StoppedLeadRelease, owner_for

DRIVE = 1_000_000_000
START = 100_000_000_000
TICK = 50_000_000                # modelV2 at 20 Hz
DWELL_TICKS = 2                  # RELEASE_DWELL_NS
SERVICES = ('carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState', 'modelV2')
LCS = structs.CarControl.Actuators.LongControlState


def lead(present=True, d=4.5, v=0.0, y=0.0, a=0.3, p=1.0):
  return SimpleNamespace(present=present, dRel=d, vLead=v, yRel=y, aLeadK=a, modelProb=p, radar=False, radarTrackId=-1)


class Scene:
  """What plannerd has at a standstill: the messages, the plan before the hold, and StarPilot's stop detector."""
  def __init__(self, cp=None):
    self.cp = cp or ti_re_cp(experience=32)
    self.detector = StopLightDetector()
    self.detector.committed = self.detector.standstill_committed = True
    self.detector.standstill_reason = 'light'
    self.host = SimpleNamespace(
      mode=SimpleNamespace(drive_id=DRIVE, projector=SimpleNamespace(stop_detector=self.detector)),
      settings=SimpleNamespace(current=None, verdict=lambda *a, **k: SimpleNamespace(status='ready', safe_mode=False)),
      _fresh_service=lambda sm, name, drive, now: True)
    self.planner = SimpleNamespace(output_should_stop=False, output_a_target=0.3, fcw=False, allow_throttle=True,
                                   mpc=SimpleNamespace(solution_status=0),
                                   force_stop_plan=SimpleNamespace(forcing=False, should_stop=False, resume_override=False, model_ns=0))
    self.car = SimpleNamespace(standstill=True, vEgo=0.0, vEgoRaw=0.0, gearShifter=structs.CarState.GearShifter.drive, gasPressed=False,
                               brakePressed=False, canValid=True, canTimeout=False, accFaulted=False, vehicleSensorsInvalid=False,
                               regenBraking=False, doorOpen=False, seatbeltUnlatched=False, leftBlinker=False, rightBlinker=False,
                               steeringAngleDeg=0.0)
    self.model = SimpleNamespace(action=SimpleNamespace(shouldStop=False, desiredAcceleration=0.4), timestampEof=0,
                                 # the path of a stopped car: a few millimetres back at the start, 40 m long (both unusable to the detector)
                                 position=SimpleNamespace(x=[0.0, -0.002] + [40.0 * i / 32 for i in range(2, 33)], y=[0.0] * 33),
                                 velocity=SimpleNamespace(x=[10.0 * i / 32 for i in range(33)]))
    self.radar = SimpleNamespace(leadOne=lead(), leadTwo=lead(present=False))
    self.control = SimpleNamespace(enabled=True, longActive=True)
    self.state = SimpleNamespace(enabled=True)
    self.controls = SimpleNamespace(forceDecel=False)
    self.age = 2_000_000
    self.now = START
    self.held: list[bool] = []

  def tick(self, n=1):
    """n model frames through plannerd's own hold: whether it held the stop on each."""
    out = []
    for _ in range(n):
      stamp = self.now - self.age
      msgs = {'carState': self.car, 'carControl': self.control, 'controlsState': self.controls, 'selfdriveState': self.state,
              'radarState': self.radar, 'modelV2': self.model}
      self.model.timestampEof = stamp - 40_000_000

      class SM(dict):
        logMonoTime = dict.fromkeys(SERVICES, stamp)
        recv_time = dict.fromkeys(SERVICES, stamp / 1e9)
        valid = alive = dict.fromkeys(SERVICES, True)
        all_checks = staticmethod(lambda services: True)
      planner = self.planner
      stop, target = planner.output_should_stop, planner.output_a_target
      out.append(plannerd.apply_conditional_stop_hold(self.host, planner, SM(msgs), self.cp, self.now, DRIVE, now_boot_ns=self.now))
      assert planner.output_should_stop is (True if out[-1] else stop)
      assert planner.output_a_target == (min(target, 0.) if out[-1] else target) or math.isnan(target)
      planner.output_should_stop, planner.output_a_target = stop, target   # the next frame's plan, before the hold
      self.now += TICK
    self.held += out
    return out


def test_the_release_is_the_radar_emulation_cars_only():
  assert eligible(ti_re_cp(experience=32)) and eligible(ti_re_cp(experience=32, hybrid=True))
  assert isinstance(owner_for(ti_re_cp(experience=32)), MazdaStopRelease)
  stock = interfaces[CAR.MAZDA_CX9_2021].get_non_essential_params(CAR.MAZDA_CX9_2021)
  for op_long in (False, True):
    stock.openpilotLongitudinalControl = op_long
    assert not eligible(stock) and not isinstance(owner_for(stock), MazdaStopRelease)
  assert type(owner_for(stock)) is StoppedLeadRelease
  for flag in ('passive', 'dashcamOnly', 'notCar'):
    cp = ti_re_cp(experience=32)
    setattr(cp, flag, True)
    assert not eligible(cp) and owner_for(cp) is None


# --- behind a car --------------------------------------------------------------------------------------------------------

def test_a_stopped_car_ahead_owns_the_stop_and_the_car_leaves_when_it_drives_off():
  """Routes 00000064 12-23 12:26:33, 00000069 12-24 12:02:28 and 12:04:51, 00000070 12-26 12:25:38: the model and the lead MPC
  said go, the car ahead drove off, and the hold kept the plan at a stop until the driver's gas."""
  s = Scene()
  assert all(s.tick(100))                                 # the model says go, the car ahead stands: held
  s.radar.leadOne = lead(v=0.29)
  assert all(s.tick(20))
  s.radar.leadOne = lead(d=4.8, v=0.35)
  assert s.tick(DWELL_TICKS) == [True] * DWELL_TICKS and s.tick() == [False]
  assert not s.detector.committed and not s.detector.standstill_committed
  assert not any(s.tick(40))


@pytest.mark.parametrize('field, value', [('v', 0.2), ('v', -1.0), ('d', 21.0), ('d', 0.0), ('y', 1.6), ('y', -1.6), ('v', float('nan'))])
def test_only_a_car_ahead_that_drives_off_releases(field, value):
  s = Scene()
  s.radar.leadOne = lead(**({'v': 1.0} | {field: value}))
  assert all(s.tick(40))


def test_a_lead_speed_that_flickers_does_not_add_up():
  s = Scene()
  for _ in range(20):
    s.radar.leadOne = lead(v=0.5)
    assert all(s.tick(DWELL_TICKS))
    s.radar.leadOne = lead(v=0.1)
    assert all(s.tick())


# --- nobody ahead --------------------------------------------------------------------------------------------------------

def test_with_nobody_ahead_the_model_has_to_ask_for_a_real_start():
  s = Scene()
  s.radar.leadOne = lead(present=False)
  s.model.action.desiredAcceleration = 0.29               # the model's false gos at a red light stay below this
  assert all(s.tick(100))
  s.model.action.desiredAcceleration = 0.3
  assert s.tick(DWELL_TICKS) == [True] * DWELL_TICKS and s.tick() == [False]


@pytest.mark.parametrize('blinkers', [(True, False), (False, True)])
def test_a_signalled_turn_with_nobody_ahead_waits_for_the_driver(blinkers):
  """0000000d 11-25 19:21:48, 0000004f 12-13 20:08:59, 00000058 12-19 19:46:12 and 19:56:28: the model wanted to turn 1-2 s before
  the driver did."""
  s = Scene()
  s.radar.leadOne = lead(present=False)
  s.car.leftBlinker, s.car.rightBlinker = blinkers
  assert all(s.tick(100))
  s.car.leftBlinker = s.car.rightBlinker = False
  assert not s.tick(DWELL_TICKS + 1)[-1]


@pytest.mark.parametrize('angle', [25.0, -30.0])
def test_a_turned_wheel_with_nobody_ahead_waits_too(angle):
  s = Scene()
  s.radar.leadOne = lead(present=False)
  s.car.steeringAngleDeg = angle
  assert all(s.tick(100))


def test_a_second_car_ahead_without_the_first_is_not_nobody():
  s = Scene()
  s.radar.leadOne, s.radar.leadTwo = lead(present=False), lead(d=9.0)
  assert all(s.tick(100))


# --- what always keeps the hold ------------------------------------------------------------------------------------------

@pytest.mark.parametrize('ahead', [True, False])
@pytest.mark.parametrize('spoil', [
  lambda s: setattr(s.planner, 'output_should_stop', True),
  lambda s: setattr(s.planner, 'output_a_target', 0.09),
  lambda s: setattr(s.planner, 'output_a_target', float('nan')),
  lambda s: setattr(s.planner, 'fcw', True),
  lambda s: setattr(s.planner.mpc, 'solution_status', 1),
  lambda s: setattr(s.planner.force_stop_plan, 'forcing', True),
  lambda s: setattr(s.planner.force_stop_plan, 'should_stop', True),
  lambda s: setattr(s.model.action, 'shouldStop', True),
  lambda s: setattr(s.detector, 'standstill_reason', 'sign'),
  lambda s: setattr(s.car, 'vEgoRaw', 0.3),
  lambda s: setattr(s.car, 'gearShifter', structs.CarState.GearShifter.reverse),
  lambda s: setattr(s.car, 'accFaulted', True),
  lambda s: setattr(s.car, 'doorOpen', True),
  lambda s: setattr(s.car, 'seatbeltUnlatched', True),
  lambda s: setattr(s.controls, 'forceDecel', True),
  lambda s: setattr(s, 'age', 150_000_001),
], ids=['plan stops', 'plan below a start', 'plan not finite', 'fcw', 'mpc failed', 'forced stop', 'forced stop held', 'model stops', 'stop sign',
        'rolling', 'reverse', 'cruise fault', 'door', 'belt', 'driver monitoring', 'stale messages'])
def test_nothing_releases_against(spoil, ahead):
  s = Scene()
  s.radar.leadOne = lead(d=6.0, v=1.5) if ahead else lead(present=False)
  spoil(s)
  held = s.tick(40)
  assert s.detector.standstill_committed
  assert all(held) or s.age > 150_000_000                 # on stale messages plannerd neither holds nor clears (StarPilot's rule)


def test_a_gap_in_the_model_frames_starts_the_wait_again():
  s = Scene()
  s.radar.leadOne = lead(v=1.0)
  assert all(s.tick(DWELL_TICKS))
  s.now += 200_000_000
  assert all(s.tick(DWELL_TICKS)) and s.tick() == [False]


# --- the detector the release replaces -------------------------------------------------------------------------------------

def _stop_frame(t: float, horizon: float, *, speed=0.0, standstill=True, model_stop=False, launching=False, lead_mps=0.1) -> StopFrame:
  """What the projector gives the detector on one model frame at a light behind a slow car; launching: controlsd's long state is 'pid'."""
  return StopFrame(
    observed_mono_s=t, now_mono_s=t, speed_mps=speed, model_horizon_m=horizon, model_stop_time_s=8.0, traffic_mode=False,
    stop_sign_confirmed=False, forcing_stop=False, lead=StopLead(True, 4.3, lead_mps, False, 1.0, False), standstill=standstill,
    left_blinker=False, right_blinker=False, steering_angle_deg=0.0, driving_in_curve=False, car_fingerprint='MAZDA_CX9_2021',
    dashboard_stop_sign=False, pedal_override=False, model_should_stop=model_stop,
    longitudinal_stop_active=not launching, longitudinal_launch_active=launching)


def _detector_go_frames(long_control_leaves_stopping: bool) -> tuple[StopLightDetector, list[bool]]:
  """StarPilot's own detector behind a slow lead at a light: 3 s of a 56 m model path at the standstill, frame by frame whether it
  has let go. controlsd's long state on each frame is what the frame before made it."""
  det, t = StopLightDetector(), [100.0]

  def frame(horizon, **kw):
    t[0] += 0.05
    det.step(_stop_frame(t[0], horizon, **kw))
  for k in range(60):
    frame(12.0, speed=5.0 - 0.08 * k, standstill=False, model_stop=True)   # the approach to the light behind the car
  for _ in range(40):
    frame(2.0, model_stop=True)
  assert det.standstill_committed
  go: list[bool] = []
  for _ in range(60):
    frame(56.4, launching=long_control_leaves_stopping and bool(go) and go[-1])
    go.append(not det.standstill_committed)
  return det, go


def test_the_detector_keeps_its_own_clear_only_if_long_control_leaves_stopping():
  """Route 00000054 12-18 12:25:15.03, the one-frame go: the detector accepts a 56 m path after 0.5 s and, with long control still
  'stopping' on the next frame, its handoff to the slow lead 4 m ahead commits again, for a path 4 m longer than that. With
  openpilot_leaves_standstill long control is 'pid' by then, and the clear stands."""
  det, go = _detector_go_frames(False)
  assert go.count(True) == 1 and go.index(True) in (10, 11)
  assert det.commit_distance_m == pytest.approx(56.4)
  _, go = _detector_go_frames(True)
  first = go.index(True)
  assert first in (10, 11) and all(go[first:])


class LightScene(Scene):
  """Scene with StarPilot's detector stepped on every model frame before the hold, as plannerd does: up to a light behind a car and standing
  there. From then on the car ahead creeps at 0.2 m/s: slow enough for the detector's handoff, too slow for this car's own rule."""
  def __init__(self):
    super().__init__()
    self.detector.reset()
    self.radar.leadOne = lead(d=4.3, v=0.2)
    self.launching = False                                  # long control follows the plan published on the frame before
    self.stop_at_the_light()

  def frame(self, horizon, *, plan_stop=False, **kw) -> bool:
    self.detector.step(_stop_frame(self.now * 1e-9, horizon, launching=self.launching, lead_mps=0.2, **kw))
    self.planner.output_should_stop = plan_stop
    held = self.tick()[0]
    self.launching = not (held or plan_stop)
    return held

  def stop_at_the_light(self):
    self.car.standstill = False
    assert not any(self.frame(12.0, speed=5.0 - 0.08 * k, standstill=False, model_stop=True, plan_stop=True) for k in range(60))
    self.car.standstill = True
    assert all(self.frame(12.0, model_stop=True, plan_stop=True) for _ in range(40))

  def the_detector_lets_go(self):
    held = [self.frame(56.0) for _ in range(12)]
    assert held[:10] == [True] * 10 and not held[-1] and not self.detector.committed


@pytest.mark.parametrize('flicker', ['a path under 54 m', "two plan cycles of the plan's stop"])
def test_a_stop_the_detector_let_go_of_does_not_come_back_while_the_car_leaves(flicker):
  """The logged stops 00000054 12-18 12:27:55 and 0000005d 12-20 13:50:37, closed loop: the detector let go by itself, one such frame later
  its handoff to the slow car ahead committed to the stop again, and with the wheels turning by then nothing let go of it until the car
  stood, 1.7 ft on, with the car ahead driving away."""
  s = LightScene()
  s.the_detector_lets_go()
  assert not any(s.frame(56.0) for _ in range(10))          # the car's own hold is letting go
  if flicker == 'a path under 54 m':
    s.frame(53.8)
  else:
    s.frame(60.0, plan_stop=True)
    s.frame(60.0, plan_stop=True)
  s.car.vEgo = s.car.vEgoRaw = 0.1                          # the wheels turn, ENGINE_DATA still reads standstill
  assert not any(s.frame(60.0, speed=0.1) for _ in range(40)) and not s.detector.committed


def test_behind_a_car_that_still_stands_the_detectors_own_clear_does_not_end_the_stop():
  """The path opens, but the lead MPC still stops: the handoff keeps the stop, as in StarPilot, and with it a false go of the plan."""
  s = LightScene()
  held = [s.frame(56.0, plan_stop=True) for _ in range(40)]
  assert held.count(False) == 1 and s.detector.standstill_committed
  assert all(s.frame(56.0) for _ in range(20))


def test_the_next_light_is_a_stop_again():
  s = LightScene()
  s.the_detector_lets_go()
  s.car.standstill = False
  for k in range(200):
    s.car.vEgo = s.car.vEgoRaw = min(0.05 * k, 8.0)
    assert not s.frame(120.0, speed=s.car.vEgo, standstill=False)
  s.car.vEgo = s.car.vEgoRaw = 0.0
  s.stop_at_the_light()


# --- LongControl at the standstill ----------------------------------------------------------------------------------------

def _standing():
  cs = structs.CarState.new_message(vEgo=0.0, standstill=True, canValid=True)
  cs.cruiseState.enabled = cs.cruiseState.standstill = True
  return cs


def test_openpilot_leaves_stopping_at_the_standstill_with_its_own_target():
  loc = LongControl(owners_cp())
  cs = _standing()
  for _ in range(300):
    loc.update(True, cs, 0.0, True, (-3.5, 2.0))
  assert loc.long_control_state == LCS.stopping and loc.last_output_accel <= -1.9
  # the target itself for as long as the car stands: its hold keeps it from answering, so nothing may wind up on that
  assert all(loc.update(True, cs, 0.4, False, (-3.5, 2.0)) == pytest.approx(0.4) for _ in range(1000))
  assert loc.long_control_state == LCS.pid and loc.pid.i == 0.0
  cs.standstill = cs.cruiseState.standstill = False
  cs.vEgo = 0.3
  assert loc.update(True, cs, 0.4, False, (-3.5, 2.0)) > 0.4 and loc.pid.i > 0.0   # moving: as before
  cs.standstill = cs.cruiseState.standstill = True
  loc.update(True, cs, 0.0, True, (-3.5, 2.0))
  assert loc.long_control_state == LCS.stopping
  cs.brakePressed = True
  loc.update(True, cs, 0.4, False, (-3.5, 2.0))
  assert loc.long_control_state == LCS.stopping                           # never against the brake


def test_a_mazda_without_radar_emulation_keeps_waiting_for_its_own_cruise():
  """Stock MRCC waits for RES at a standstill: LongControl stays 'stopping' there, as in StarPilot."""
  cp = owners_cp()
  assert openpilot_leaves_standstill(cp)
  cp.flags &= ~int(MazdaSafetyFlags.RADAR_EMULATION)
  assert not openpilot_leaves_standstill(cp)
  loc = LongControl(cp)
  assert loc.extension is None
  loc.update(True, _standing(), 0.4, False, (-3.5, 2.0))
  assert loc.long_control_state == LCS.stopping


def test_moving_long_control_is_what_it_was_without_the_extension(monkeypatch):
  """Bit for bit, but for the standstill with the plan's go."""
  new = LongControl(owners_cp())
  monkeypatch.setattr('opendbc.car.mazda.values.openpilot_leaves_standstill', lambda cp: False)
  old = LongControl(owners_cp())
  assert new.extension is not None and old.extension is None
  rng = random.Random(3)
  v, stop, target, active = 5.0, False, 0.0, True
  for k in range(30_000):
    if k % 5 == 0:
      target = rng.uniform(-3.5, 2.0)
      stop = target < 0.0 and rng.random() < 0.3
    if k % 400 == 0:
      v, active = rng.choice([0.3, 0.6, 2.0, 12.0, 30.0]), rng.random() > 0.1
    cs = structs.CarState.new_message(vEgo=v, aEgo=rng.uniform(-2.0, 2.0), canValid=True, brakePressed=rng.random() < 0.02)
    out = [loc.update(active, cs, target, stop, (-3.5, 2.0)) for loc in (new, old)]
    assert out[0] == out[1] and new.long_control_state == old.long_control_state and new.pid.i == old.pid.i, k


def test_the_long_tuning_is_unchanged_by_the_extension():
  """The extension that carries the standstill switch adds nothing else: StarPilot's defaults, as without one."""
  loc = LongControl(ti_re_cp(experience=32))
  ext = loc.extension
  assert ext.ignore_cruise_standstill and ext.kp == 0.0 and ext.ki is None and loc.stopping_decel_rate == 1.0 and not ext.starting
  assert all(getattr(ext, n) is None for n in ('resume_policy', 'bolt_mode', 'vehicle_policy', 'stopping_policy', 'gm_start', 'vehicle_stop',
                                               'toyota_output', 'ioniq6_start', 'vehicle_target'))
  assert not ext.force_stop_distance_braking and not ext.toyota_stopped_lead
