"""The TI + radar emulation car's lateral-only output gate (selfdrive_hooks.LateralOnlyGate, selfdrived._decide_aol_axes)
and card's latch retention under it (stock_aol.temporary_restriction)."""
import ast
import random
from pathlib import Path
from types import SimpleNamespace as NS
from typing import cast

import pytest
from opendbc.car import gen_empty_fingerprint
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.stock_aol import (TI_RE_LAT_ONLY_PAUSE_MPS, TI_RE_LAT_ONLY_RESUME_MAX_ANGLE_DEG,
                                         TI_RE_LAT_ONLY_RESUME_MAX_DRIVER_TORQUE, TI_RE_LAT_ONLY_RESUME_MPS,
                                         TiReLateralOnlyHold, temporary_restriction)
from opendbc.car.mazda.values import CAR
from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.starpilot.aol.intent import AolSettings
from openpilot.starpilot.aol.runtime import AxisDecision
from openpilot.starpilot.aol.wire import IntentState, PandaSlot, SafetyState
from openpilot.starpilot.car.mazda.selfdrive_hooks import LateralOnlyGate, MazdaSelfdrive
from openpilot.starpilot.car.mazda.tests.test_main_startup import Card, driving, ti_re_cp


def stock_cp():
  stock = CarInterface.get_params(CAR.MAZDA_CX5_2022, gen_empty_fingerprint(), [], False, False, False)
  stock.alternativeExperience = 32
  return stock


def test_constants():
  assert (TI_RE_LAT_ONLY_PAUSE_MPS, TI_RE_LAT_ONLY_RESUME_MPS) == (2.0, 3.0)
  assert (TI_RE_LAT_ONLY_RESUME_MAX_ANGLE_DEG, TI_RE_LAT_ONLY_RESUME_MAX_DRIVER_TORQUE) == (45., 8)


def test_card_restriction_covers_the_gated_range_for_ti_re_only():
  cp = ti_re_cp()
  invalid = driving(1.)
  invalid.canValid = False
  for cs, restricted in ((driving(2.99), True), (driving(3.0), False), (driving(10., doorOpen=True), True),
                         (driving(10., seatbeltUnlatched=True), True), (driving(10.), False),
                         (invalid, False), (driving(1., steerFaultPermanent=True), False)):
    assert temporary_restriction(cp, cs.as_reader()) is restricted
  stock = stock_cp()
  assert stock.minSteerSpeed == 0
  for cs in (driving(2.99), driving(10., doorOpen=True), driving(10., seatbeltUnlatched=True)):
    assert not temporary_restriction(stock, cs.as_reader())  # param 0 unchanged


def test_card_keeps_the_latch_through_a_stop_and_drops_a_real_refusal_above_the_resume_speed():
  card = Card()
  card.run(driving(), 1.01)
  card.run(driving(), 0.2, granted=True)
  assert card.intent.allowed_latch
  stopped = driving(0., standstill=True)
  card.run(stopped, 5.0, requested=True)     # the panda refuses at a standstill (vehicle_moving)
  card.run(stopped, 5.0)                     # selfdrived withholds lateral-only: nothing requested
  creep = driving(0.27)
  card.run(creep, 2.0, requested=True)       # the refusal snapshot from the stop is still the latest wire (43 13:15:45.634)
  card.run(driving(2.9), 2.0)                # below the resume speed: neither a refusal nor a missing grant drops it
  assert card.intent.allowed_latch
  card.run(driving(3.5), 0.3, granted=True)  # resumed by itself
  assert card.intent.allowed_latch
  card.step(driving(5.0), requested=True)    # a refusal while moving is genuine: dropped at once
  assert not card.intent.allowed_latch
  card = Card()
  card.run(driving(), 1.01)
  card.run(driving(), 0.2, granted=True)
  card.run(driving(5.0), 0.39)               # no grant (nothing requested) while moving: the 400 ms grace, then dropped
  assert card.intent.allowed_latch
  card.run(driving(5.0), 0.02)
  assert not card.intent.allowed_latch


def gated(gate, v=10., *, active=False, armed=True, **fields):
  return gate.update(driving(v, standstill=v == 0., **fields).as_reader(), active=active, armed=armed)


def test_gate_hysteresis_and_resets():
  gate = LateralOnlyGate()
  assert gated(gate, 1.5)
  for v, inhibited in ((2.5, True), (2.99, True), (3.0, False), (2.5, False), (2.0, False), (1.99, True), (2.9, True),
                       (3.1, False)):
    assert gated(gate, v) is inhibited, v
  assert gated(gate, 0.)
  assert gated(gate, 2.5)  # after a stop, 2.5 m/s is still off
  for blocker in ({'doorOpen': True}, {'seatbeltUnlatched': True}):
    gated(gate, 10.)
    assert gated(gate, 10., **blocker)
    assert not gated(gate, 10.)
  for gear in ('reverse', 'park', 'neutral'):
    cs = driving(10.)
    cs.gearShifter = gear
    assert gate.update(cs.as_reader(), active=False, armed=True)
    assert not gated(gate, 3.0)
  # engaged steering is never gated, at a standstill neither, and does not disturb the state it comes back to
  assert not gated(gate, 0., active=True)
  assert gated(gate, 2.5)


def test_an_arm_while_rolling_below_the_resume_speed_lifts_the_pause_until_it_is_reached_or_the_car_stops():
  # the panda's MAIN grant needs a lateral request within 300 ms: a gated MAIN press would be refused at 3 m/s
  gate = LateralOnlyGate()
  assert gated(gate, 0., armed=False)
  assert gated(gate, 1.5, armed=False)
  assert not gated(gate, 1.5, armed=True)    # MAIN pressed while creeping: output from now on
  assert not gated(gate, 0.8)                # down to a crawl
  assert gated(gate, 0.)                     # the next stop ends it
  assert gated(gate, 1.5)                    # and pulling away is gated again
  # reaching the resume speed ends the lift too: from there on the usual 2 m/s pause applies
  gate = LateralOnlyGate()
  gated(gate, 1., armed=False)
  assert not gated(gate, 1., armed=True)
  assert not gated(gate, 3.2)
  assert gated(gate, 1.9)
  # a lift ends with the latch
  gate = LateralOnlyGate()
  gated(gate, 1., armed=False)
  assert not gated(gate, 1., armed=True)
  assert gated(gate, 1., armed=False)
  assert gated(gate, 1., armed=None)         # no current intent: nothing changes, nothing lifts


@pytest.mark.parametrize('case', ('standstill', 'not_paused', 'engaged', 'restart', 'door', 'reverse'))
def test_what_does_not_lift(case):
  gate = LateralOnlyGate()
  if case == 'restart':
    # selfdrived starting with the latch already armed (a process restart) is not a driver gesture
    assert gated(gate, 1.5, armed=True)
    return
  if case == 'not_paused':
    # an arm made above the resume speed changes nothing: the gate is open, and it closes below 2 m/s as usual
    gated(gate, 10., armed=False)
    assert not gated(gate, 10., armed=True)
    assert gated(gate, 1.5)
    return
  gated(gate, 1.5, armed=False)
  if case == 'standstill':
    assert gated(gate, 0., armed=True)
  elif case == 'engaged':
    assert not gated(gate, 1.5, active=True, armed=True)  # the engagement's own arm; engaged output is never gated
  elif case == 'door':
    assert gated(gate, 1.5, armed=True, doorOpen=True)
  else:
    cs = driving(1.5)
    cs.gearShifter = 'reverse'
    assert gate.update(cs.as_reader(), active=False, armed=True)
  assert gated(gate, 1.5)


def test_only_ti_re_gets_a_gate():
  ti = ti_re_cp()
  hooks = MazdaSelfdrive(ti, NS(get_bool=lambda _: False))
  assert hooks.lateral_only_gate is not None and hooks.lateral_only_inhibit(driving(1.).as_reader(), active=False)
  stock = CarInterface.get_params(CAR.MAZDA_CX9_2021, gen_empty_fingerprint(), [], False, False, False)
  stock.alternativeExperience = 32
  other = MazdaSelfdrive(stock, NS(get_bool=lambda _: False))
  assert other.lateral_only_gate is None and not other.lateral_only_inhibit(driving(1.).as_reader(), active=False)


class Messages(dict):
  def all_checks(self, services=None):
    return True


def decide(sd, cs, now, armed=True):
  cp = sd.CP
  model, word = int(cp.safetyConfigs[0].safetyModel.raw), int(cp.safetyConfigs[0].safetyParam)
  intent = IntentState('card', 1, now, now, now + 200_000_000, armed, False, False, True, armed)
  native = SafetyState(1, True, now, now + 200_000_000, model, word, True, False, True, False, 'panda', 'axis', now,
                       (PandaSlot(0, 'panda', model, word, cp.alternativeExperience),))
  return SelfdriveD._decide_aol_axes(cast(SelfdriveD, sd), cs.as_reader(), intent, native, now_ns=now)


def selfdrived(cp, hooks):
  sm = Messages(driverMonitoringState=NS(alertLevel=0, lockout=False, alwaysOnLockout=False),
                extrinsicsCalibration=NS(calStatus=log.ExtrinsicsCalibration.Status.calibrated))
  return NS(CP=cp, active=False, enabled=False, initialized=True, sm=sm, aol_settings=AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)),
            aol_axis_decision=AxisDecision(lateral_active=True, native_acknowledged=True), aol_car_state_log_ns=0,
            aol_session_id='axis', aol_dm_lateral_inhibit=False, nostalgia_paddle_cancel=False, events=Events(),
            mazda_hooks=hooks)


@pytest.mark.parametrize('ti', (True, False))
def test_selfdrived_withholds_lateral_only_after_a_stop_until_3_mps(ti):
  cp = ti_re_cp() if ti else stock_cp()
  sd = selfdrived(cp, MazdaSelfdrive(cp, NS(get_bool=lambda _: False)))
  now = 10_000_000_000
  desired = []
  for v in (10., 1.5, 0., 2.5, 2.99, 3.0, 2.5, 2.0, 1.9):
    now += 10_000_000
    desired.append(decide(sd, driving(v, standstill=v == 0.), now).desired_lateral)
  assert desired == ([True, False, False, False, False, True, True, True, False] if ti else [True] * 9)
  # engaged: unchanged at any speed, a standstill included
  sd.active = sd.enabled = True
  assert decide(sd, driving(0., standstill=True), now + 10_000_000).desired_lateral
  sd.active = sd.enabled = False
  assert decide(sd, driving(10., doorOpen=True), now + 20_000_000).desired_lateral is not ti
  # Dom's own tests run the method on a namespace without the hook
  bare = selfdrived(cp, None)
  del bare.mazda_hooks
  assert decide(bare, driving(1.5), now + 30_000_000).desired_lateral


def test_selfdrived_gate_sees_every_frame_even_when_another_inhibit_already_holds_lateral():
  # the gate's state must follow the stop although lateral_inhibit was already True for another reason then
  cp = ti_re_cp()
  sd = selfdrived(cp, MazdaSelfdrive(cp, NS(get_bool=lambda _: False)))
  now = 10_000_000_000
  assert decide(sd, driving(10.), now).desired_lateral
  sd.aol_dm_lateral_inhibit = True
  for i, v in enumerate((5., 1., 0., 1., 2.5)):
    assert not decide(sd, driving(v, standstill=v == 0.), now + (i + 1) * 10_000_000).desired_lateral
  sd.aol_dm_lateral_inhibit = False
  assert not decide(sd, driving(2.5), now + 70_000_000).desired_lateral  # still the post-stop pause
  assert decide(sd, driving(3.0), now + 80_000_000).desired_lateral


def test_selfdrived_main_press_while_creeping_requests_lateral_at_once():
  cp = ti_re_cp()
  sd = selfdrived(cp, MazdaSelfdrive(cp, NS(get_bool=lambda _: False)))
  now = 10_000_000_000
  assert not decide(sd, driving(0., standstill=True), now, armed=False).desired_lateral
  assert not decide(sd, driving(1.2), now + 10_000_000, armed=False).desired_lateral
  assert decide(sd, driving(1.2), now + 20_000_000, armed=True).desired_lateral
  # card's latch is still the same one: the second call of the frame (after the state machine) agrees
  assert decide(sd, driving(1.2), now + 20_000_000, armed=True).desired_lateral
  assert not decide(sd, driving(0., standstill=True), now + 30_000_000).desired_lateral


# ---- the resume waits for a near-straight wheel and relaxed hands (a real-world judge's finding) -----------------------

def test_gate_resumes_only_with_the_wheel_near_straight_and_the_hands_relaxed():
  gate = LateralOnlyGate()
  assert gated(gate, 0.)
  # route 40, 12-10 18:49:42.76: 3.00 m/s with the wheel at +408 deg, the driver at +1 unit, turning out of the stop
  assert gated(gate, 3.0, steeringAngleDeg=408., steeringTorque=1.)
  for angle, torque in ((120., 0.), (46., 0.), (-46., 0.), (0., 9.), (0., -9.), (30., 12.)):
    assert gated(gate, 5.0, steeringAngleDeg=angle, steeringTorque=torque), (angle, torque)
  assert gated(gate, 2.5)                                    # straight but slow: still the pause
  assert not gated(gate, 3.1, steeringAngleDeg=-45., steeringTorque=8.)
  # once steering, a turn or the driver's hands do not pause it (only a stop, D, door, belt or 2 m/s do)
  assert not gated(gate, 4.0, steeringAngleDeg=200., steeringTorque=20.)
  assert not gated(gate, 2.0, steeringAngleDeg=200.)
  assert gated(gate, 1.99)


def test_a_main_press_resumes_a_pause_held_for_the_wheel_and_an_engagement_arm_lifts_nothing():
  gate = LateralOnlyGate()
  gated(gate, 0., armed=False)
  assert gated(gate, 5.0, steeringAngleDeg=90., armed=False)
  assert not gated(gate, 5.0, steeringAngleDeg=90., armed=True)   # the driver's MAIN press: output at once
  assert not gated(gate, 5.0, steeringAngleDeg=90.)
  # a safety judge's case: the engagement's arm seen a frame before selfdrived is active (the cruise engaging while
  # creeping after a stop), then a brake disengage at 1.5 m/s with the latch kept: still no creep steering
  gate = LateralOnlyGate()
  gated(gate, 0., armed=False)
  assert gated(gate, 1.5, armed=False)
  cruise = driving(1.5)
  cruise.cruiseState.enabled = True
  gate.update(cruise.as_reader(), active=False, armed=True)
  for _ in range(20):
    assert not gate.update(cruise.as_reader(), active=True, armed=True)
  assert gated(gate, 1.5)


def hold_restricted(cp, hold, cs, *, engaged=False):
  """What card counts as restricted for the Mazda native observation (card.py), with the intent's copy of the gate. The
  intent updates its copy on every frame (MazdaStockCardIntent.update); card.py only reads the result."""
  held = hold.update(cs) and not engaged
  return temporary_restriction(cp, cs) or held


def random_drive(rng, frames):
  """A drive in 10 ms car states: stops, creeping, pull-aways turning out of them, doors, belts, gears, hands."""
  v, angle, torque, gear, door, belt = 0., 0., 0., 'drive', False, False
  for _ in range(frames):
    v = max(0., min(20., v + rng.choice((-1, 0, 1, 1)) * rng.random() * 0.6 if rng.random() < 0.95 else 0.))
    angle = max(-500., min(500., angle + rng.uniform(-40., 40.)))
    torque = max(-30., min(30., torque + rng.uniform(-4., 4.)))
    if rng.random() < 0.005:
      gear = rng.choice(('drive', 'drive', 'drive', 'reverse', 'neutral', 'park'))
    door, belt = rng.random() < 0.003 or door and rng.random() < 0.9, rng.random() < 0.002 or belt and rng.random() < 0.9
    cs = driving(v, standstill=v < 0.03, steeringAngleDeg=angle, steeringTorque=torque, doorOpen=door, seatbeltUnlatched=belt)
    cs.gearShifter = gear
    yield cs.as_reader()


@pytest.mark.parametrize('seed', range(8))
def test_card_never_counts_a_missing_grant_while_selfdrived_withholds_lateral_only(seed):
  """Whenever selfdrived's gate withholds lateral-only output (it then requests no lateral, so the panda grants none),
  card's restriction holds: card keeps the latch instead of dropping it 400 ms later. Not the reverse: card may hold a
  little longer (the gate's MAIN-press lift, one frame at the resume), which only keeps the latch."""
  cp = ti_re_cp()
  rng = random.Random(seed)
  gate, hold = LateralOnlyGate(), TiReLateralOnlyHold()
  withheld = held_past_resume = 0
  for cs in random_drive(rng, 20000):
    inhibited = gate.update(cs, active=False, armed=True)
    restricted = hold_restricted(cp, hold, cs)
    if inhibited:
      withheld += 1
      assert restricted, (cs.vEgo, cs.steeringAngleDeg, cs.steeringTorque)
      held_past_resume += cs.vEgo >= TI_RE_LAT_ONLY_RESUME_MPS
  assert withheld > 1000 and held_past_resume > 50  # the drive exercised the pause and the held resume


def test_card_keeps_the_latch_while_the_resume_waits_for_the_wheel_and_drops_a_missing_grant_after_it():
  card = Card()
  card.run(driving(), 1.01)
  card.run(driving(), 0.2, granted=True)
  assert card.intent.allowed_latch
  card.run(driving(0., standstill=True), 2.0)           # a stop: selfdrived withholds lateral-only, nothing requested
  card.run(driving(5.0, steeringAngleDeg=150.), 3.0)    # turning out of it at 11 mph: still withheld, nothing requested
  card.run(driving(6.0, steeringAngleDeg=20., steeringTorque=12.), 2.0)  # straight, the driver's hands still on it
  assert card.intent.allowed_latch
  card.run(driving(6.0, steeringAngleDeg=20.), 0.3, granted=True)          # resumed: the panda grants at once
  assert card.intent.allowed_latch
  # past the hold a missing grant counts again: the 400 ms grace, then dropped (as before this change)
  card.run(driving(6.0), 0.39)
  assert card.intent.allowed_latch
  card.run(driving(6.0), 0.02)
  assert not card.intent.allowed_latch


def test_card_hold_is_ti_re_only_and_never_while_engaged():
  from openpilot.starpilot.aol.intent import AolSettings as Settings
  from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent
  turning = driving(5.0, steeringAngleDeg=150.).as_reader()
  for cp, engaged, held in ((ti_re_cp(), False, True), (ti_re_cp(), True, False), (stock_cp(), False, False)):
    intent = MazdaStockCardIntent(cp, Settings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
    intent.update(driving(0., standstill=True).as_reader(), now_ns=10_000_000, standard_enabled=engaged)
    intent.update(turning, now_ns=20_000_000, standard_enabled=engaged)
    assert intent.lateral_only_held is held, (cp.safetyConfigs[0].safetyParam, engaged)


def test_card_py_passes_the_hold_to_the_mazda_native_observation():
  tree = ast.parse((Path(__file__).parents[5] / 'openpilot/selfdrive/car/card.py').read_text())
  calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'observe']
  restricted = [ast.unparse(k.value) for call in calls for k in call.keywords if k.arg == 'restricted']
  assert len(restricted) == 1
  assert "mazda_aol and getattr(self.aol_card_intent, 'lateral_only_held', False)" in restricted[0]


def test_selfdrived_withholds_a_turning_pull_away_until_the_wheel_is_straight():
  cp = ti_re_cp()
  sd = selfdrived(cp, MazdaSelfdrive(cp, NS(get_bool=lambda _: False)))
  now = 10_000_000_000
  desired = []
  for v, angle in ((10., 0.), (0., 0.), (3.0, 408.), (4.5, 200.), (5.5, 60.), (5.6, 40.), (6., 300.)):
    now += 10_000_000
    desired.append(decide(sd, driving(v, standstill=v == 0., steeringAngleDeg=angle), now).desired_lateral)
  assert desired == [True, False, False, False, False, True, True]
