"""Mazda Torque Interceptor + radar emulation (safety param 265): selfdrived treats the panda's LONG withdrawal on a
brake, CANCEL or PCM cruise drop as the ordinary disengage it is, even when pandad's wire reaches selfdrived before the
carState that shows it, instead of "TAKE CONTROL IMMEDIATELY / Controls Mismatch" (46--2 12:22:09.94 at 55 mph with
controls_allowed still read true; 42--12 12:13:55.55 longitudinal-only with the TI faulted and steeringPressed).

The excuse covers 200 ms from the first withdrawn wire; carState confirmed every logged case within 16 ms. Genuine
faults (LAT denied while requested, rx invalid, heartbeat lost, relay, blocking faults, missing proof, a stale wire, a
new panda) stay critical at once, and an unconfirmed withdrawal goes critical when the 200 ms run out. Real SelfdriveD
and Controls with this car's CarParams; synthetic clock and transport (test_ioniq_availability's harness, as for the
Ford case in test_ford_ordinary_long_withdrawal.py)."""
from contextlib import ExitStack

import pytest
from openpilot.cereal import log, messaging
from openpilot.common.prefix import OpenpilotPrefix
from opendbc.car import structs
from openpilot.starpilot.aol.intent import AolSettings
from openpilot.starpilot.aol.tests import test_ioniq_availability as fixture
from openpilot.starpilot.aol.tests.test_mazda_ti_long_withdrawal import mazda_cp
from openpilot.starpilot.aol.wire import PandaSlot, SafetyState, encode_safety
from openpilot.starpilot.car.mazda.aol import LONG_WITHDRAWAL_CONFIRM_NS, long_withdrawal_owner

EventName = log.OnroadEvent.EventName
BASE = 10_000_000_000
TICK = 10_000_000
WITHDRAWN = {'native_request_lat': True, 'allowed': True, 'native_request_long': True, 'long_allowed': False}


def first_withdrawn_ns(sd):
  return getattr(sd, '_mazda_long_withdrawal_first_ns', 0)


def harness(*, long_only=False, latched=True, ti_re=True):
  case = fixture.IoniqAvailabilityTests(methodName='runTest')
  stack = ExitStack()
  stack.callback(case.doCleanups)
  stack.enter_context(OpenpilotPrefix())
  cp = mazda_cp(ti_re=ti_re)
  sd, _, step = case._authority_callers(True, cp=cp, genuine_events=True)
  # read_settings() as on the car (the harness leaves None): AlwaysOnLateral 1, PauseAOLOnBrake 0.0, no button
  # actions (4f--0 initData). Mazda's CANCEL lateral retention reads it.
  sd.aol_settings = AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0))
  cs = fixture.car_state()
  cs.cruiseState.enabled = True
  cs.steerFaultTemporary = long_only  # 42--12: the TI fault held lateral off while openpilot drove LONG

  def drive(tick, **kw):
    kw.setdefault('latched', latched)
    kw.setdefault('steering', long_only)
    if long_only:
      kw.setdefault('native_request_lat', False)
      kw.setdefault('allowed', False)
    if not ti_re:
      kw.setdefault('native_request_long', False)  # the stock GEN1 has no openpilot longitudinal
    return step(tick, observed_state=cs, **kw)

  for tick in range(1, 10):
    a, s, c = drive(tick)
    assert s.enabled
    assert bool(a.longitudinalActive and c.longActive) is ti_re
    assert bool(a.lateralActive and c.latActive) is not long_only
  return stack, sd, cs, drive


@pytest.fixture
def combined():
  stack, sd, cs, drive = harness()
  with stack:
    yield sd, cs, drive


def critical(sd, axis):
  return str(axis.faultReason) == 'critical' or EventName.controlsMismatch in sd.events.names


def assert_ordinary(sd, axis, command, *, lateral):
  assert not critical(sd, axis) and not sd.aol_authority_lost, (str(axis.faultReason), sd.events.names)
  assert not axis.longitudinalActive and not command.longActive  # the panda's withdrawal is honoured at once
  assert bool(axis.lateralActive and command.latActive) is lateral


def confirm(cs, how):
  if how == 'brake':
    cs.brakePressed = True
  elif how == 'cruise_off':
    cs.cruiseState.enabled = False
  elif how == 'cancel':
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.cancel, pressed=True)]
  return {'brake': EventName.pedalPressed, 'cruise_off': EventName.pcmDisable, 'cancel': EventName.buttonCancel}[how]


@pytest.mark.parametrize('latched', (True, False), ids=('latched', 'unlatched'))
@pytest.mark.parametrize('panda_ca', (False, True), ids=('ca0', 'ca1_pcm_drop'))
@pytest.mark.parametrize('steering', (False, True))
@pytest.mark.parametrize('how', ('brake', 'cruise_off', 'cancel'))
def test_race_is_an_ordinary_disengage(latched, panda_ca, steering, how):
  # The wire first (LONG requested, not allowed, LAT still granted), then the carState that explains it.
  stack, sd, cs, drive = harness(latched=latched)
  with stack:
    axis, state, command = drive(10, steering=steering, panda_controls_allowed=panda_ca, **WITHDRAWN)
    assert_ordinary(sd, axis, command, lateral=True)
    assert state.enabled  # nothing physical in carState yet: still engaged, LONG withdrawn, steering continues
    assert first_withdrawn_ns(sd) == BASE + 10 * TICK
    event = confirm(cs, how)
    axis, state, command = drive(11, steering=steering, panda_controls_allowed=False, **WITHDRAWN)
    assert event in sd.events.names and not state.enabled and not state.active  # the normal disengage
    assert_ordinary(sd, axis, command, lateral=latched)  # AOL lateral carries on only with the latch
    axis, state, command = drive(12, steering=steering, panda_controls_allowed=False, native_request_lat=latched,
                                 allowed=latched, native_request_long=False, long_allowed=False)
    assert not critical(sd, axis) and not state.enabled
    assert bool(axis.lateralActive and command.latActive) is latched
    assert not first_withdrawn_ns(sd)


@pytest.mark.parametrize('how', ('brake', 'cruise_off', 'cancel'))
def test_longitudinal_only_race_with_steering_pressed_and_ti_fault(how):
  # 42--12: LAT not requested (TI fault), steeringPressed from resting hands; the panda withdraws LONG first.
  stack, sd, cs, drive = harness(long_only=True)
  with stack:
    axis, state, command = drive(10, native_request_long=True, long_allowed=False, panda_controls_allowed=False)
    assert_ordinary(sd, axis, command, lateral=False)
    assert state.enabled and first_withdrawn_ns(sd) == BASE + 10 * TICK
    event = confirm(cs, how)
    axis, state, command = drive(11, native_request_long=True, long_allowed=False, panda_controls_allowed=False)
    assert event in sd.events.names and not state.enabled
    assert not critical(sd, axis)


def test_longitudinal_only_race_while_a_lat_request_is_pending():
  # The TI has just recovered: selfdrived asks for LAT, the panda has not granted it yet, and LONG is withdrawn.
  # LAT was not active, so this is no lost LAT permission either (the panda health still counts, not the grant).
  stack, sd, cs, drive = harness(long_only=True)
  with stack:
    cs.steerFaultTemporary = False
    axis, state, command = drive(10, steering=False, native_request_lat=True, allowed=False, native_request_long=True,
                                 long_allowed=False, panda_controls_allowed=False)
    assert_ordinary(sd, axis, command, lateral=False)
    assert state.enabled and axis.desiredLateral and first_withdrawn_ns(sd) == BASE + 10 * TICK


def test_carstate_first_is_unchanged(combined):
  sd, cs, drive = combined
  cs.brakePressed = True
  axis, state, command = drive(10, panda_controls_allowed=False, **WITHDRAWN)
  assert not critical(sd, axis) and not state.enabled and not command.longActive
  assert EventName.pedalPressed in sd.events.names


def test_unconfirmed_withdrawal_goes_critical_after_200_ms(combined):
  sd, cs, drive = combined
  first = BASE + 10 * TICK
  last_excused = 10 + LONG_WITHDRAWAL_CONFIRM_NS // TICK
  for tick in range(10, last_excused + 1):  # 0..200 ms after the first withdrawn wire
    axis, state, command = drive(tick, panda_controls_allowed=False, **WITHDRAWN)
    assert_ordinary(sd, axis, command, lateral=True)
    assert state.enabled and first_withdrawn_ns(sd) == first, tick
  axis, state, command = drive(last_excused + 1, panda_controls_allowed=False, **WITHDRAWN)  # 210 ms, nothing in carState
  assert str(axis.faultReason) == 'critical' and EventName.controlsMismatch in sd.events.names
  assert not state.enabled and not axis.lateralActive and not command.latActive and not command.longActive


def test_a_gas_press_holds_the_bound_until_released(combined):
  # A driver override is never critical, but it does not restart the bound: released and still unexplained, critical.
  sd, cs, drive = combined
  for tick in range(10, 36):
    axis, _, _ = drive(tick, gas=tick >= 25, panda_controls_allowed=False, **WITHDRAWN)
    assert not critical(sd, axis), tick
  axis, state, _ = drive(36, panda_controls_allowed=False, **WITHDRAWN)
  assert critical(sd, axis) and not state.enabled


def test_long_allowed_again_ends_the_episode(combined):
  sd, cs, drive = combined
  drive(10, panda_controls_allowed=False, **WITHDRAWN)
  assert first_withdrawn_ns(sd)
  axis, state, command = drive(11)  # the panda allows LONG again (no disengage happened)
  assert not first_withdrawn_ns(sd) and not critical(sd, axis) and state.enabled
  for tick in range(12, 40):
    axis, state, command = drive(tick)
    assert state.enabled and axis.longitudinalActive, tick
  axis, state, command = drive(40, panda_controls_allowed=False, **WITHDRAWN)  # a new race, with a fresh 200 ms
  assert_ordinary(sd, axis, command, lateral=True)
  assert first_withdrawn_ns(sd) == BASE + 40 * TICK


def panda_messages(sd, now, *, heartbeat_lost=False, faults=(), fault_bits=0, controls_allowed=False,
                   serial='authority-panda', observed=None):
  """pandaStates and the AOL wire as the harness builds them (withdrawn LONG), with heartbeatLost, faults, another
  panda serial or an older wire stamp."""
  cp = sd.CP
  config = cp.safetyConfigs[-1]
  observed = now if observed is None else observed
  pandas = messaging.new_message('pandaStates', 1, valid=True, logMonoTime=now)
  panda = pandas.pandaStates[0]
  panda.safetyModel, panda.safetyParam = config.safetyModel, config.safetyParam
  panda.alternativeExperience, panda.controlsAllowed, panda.heartbeatLost = cp.alternativeExperience, controls_allowed, heartbeat_lost
  panda.faults = list(faults)
  native = messaging.new_message('aolSafetyWire', 0, valid=True, logMonoTime=observed)
  native.aolSafetyWire = encode_safety(SafetyState(1, True, observed, observed + 200_000_000, int(config.safetyModel.raw),
    config.safetyParam, True, False, True, True, serial, sd.aol_session_id, observed,
    (PandaSlot(0, serial, int(config.safetyModel.raw), config.safetyParam, cp.alternativeExperience,
               controls_allowed, False, heartbeat_lost, fault_bits),)))
  return {'panda_state_message': pandas, 'safety_message': native}


GENUINE = ('lat_denied', 'lat_and_long_denied_main_off', 'native_invalid', 'rx_invalid', 'heartbeat_lost', 'relay',
           'blocking_fault', 'serial_change', 'stale_wire', 'proof_absent', 'prior_absent', 'prior_expired',
           'soft_disable_event', 'immediate_disable_event')


@pytest.mark.parametrize('steering', (False, True))
@pytest.mark.parametrize('fault', GENUINE)
def test_genuine_faults_stay_critical_at_once(fault, steering):
  stack, sd, cs, drive = harness()
  with stack:
    now = BASE + 10 * TICK
    kw = {**WITHDRAWN, 'steering': steering, 'panda_controls_allowed': False}
    if fault == 'lat_denied':
      kw['allowed'] = False
    elif fault == 'lat_and_long_denied_main_off':  # MAIN off before carState shows it: R2b, not excused (deferred)
      kw.update(allowed=False, long_allowed=False)
    elif fault == 'native_invalid':
      kw['native_valid'] = False
    elif fault == 'rx_invalid':
      kw['panda_fault'] = True
    elif fault == 'heartbeat_lost':
      kw.update(panda_messages(sd, now, heartbeat_lost=True))
    elif fault == 'relay':
      kw['relay_fault'] = True
    elif fault == 'blocking_fault':
      kw.update(panda_messages(sd, now, faults=['interruptRateCan1'], fault_bits=1 << 3))
    elif fault == 'serial_change':
      kw.update(panda_messages(sd, now, serial='another-panda'))
    elif fault == 'stale_wire':
      kw.update(panda_messages(sd, now, observed=now - 210_000_000))
    elif fault == 'proof_absent':
      sd.aol_published_input_proof = None
    elif fault == 'prior_absent':
      sd.aol_published_input_native = None
    elif fault == 'prior_expired':
      proof = list(sd.aol_published_input_proof)
      proof[3] = now - 1
      sd.aol_published_input_proof = tuple(proof)
    elif fault == 'soft_disable_event':
      kw['critical_event'] = EventName.doorOpen
    elif fault == 'immediate_disable_event':
      kw['critical_event'] = EventName.canError
    axis, state, command = drive(10, **kw)
    assert not command.longActive and not command.latActive and not state.enabled, fault
    assert str(axis.faultReason) == 'critical', (fault, str(axis.faultReason))
    assert EventName.controlsMismatch in sd.events.names or fault == 'immediate_disable_event', sd.events.names
    assert not first_withdrawn_ns(sd)


def test_param_0_mazda_has_no_long_withdrawal_owner():
  # The stock GEN1 has no openpilot longitudinal: no LONG axis, no excuse, Dom's lateral rules throughout.
  stack, sd, cs, drive = harness(ti_re=False)
  with stack:
    assert not long_withdrawal_owner(sd.CP)
    axis, state, command = drive(10, panda_controls_allowed=False)
    assert axis.lateralActive and not axis.longitudinalActive and not first_withdrawn_ns(sd)
    axis, state, command = drive(11, allowed=False, panda_controls_allowed=False)  # LAT denied: critical as before
    assert critical(sd, axis) and not state.enabled and not first_withdrawn_ns(sd)
