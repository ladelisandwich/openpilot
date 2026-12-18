"""Mazda Torque Interceptor + radar emulation (safety param 265): a steering refusal the car's own camera explains is
not a Controls Mismatch while openpilot is engaged (starpilot/car/mazda/aol.lateral_withdrawal_excused).

The panda refuses all of this car's steering while the car camera reports its fault (CAM_LKAS ERR_BIT_1), engaged too.
On route 00000050 that refusal raised "TAKE CONTROL IMMEDIATELY / Controls Mismatch" and openpilot cancelled the car's
cruise twice (07:43:33 under emulation: the wire's refusal .012, the CAM_LKAS frame .022, the mismatch .020; 07:51:18 under
MRCC). card publishes the fault on starpilotCarState (lateralAuthorityUnavailable); a LAT-only refusal it shows at the
refused step, or within 200 ms of the first refused wire, keeps openpilot engaged on gas and brake with steering off and
no cancel; still unexplained after 200 ms it is critical as before, and so is an unexplained one within 10 s of an
unexplained one that ended with LAT granted again. Only LAT granted again, the camera or a disengage ends that wait: a
step without LAT requested or wanted (the driver's pause, a TI fault, the wire's request bits) or without the wire
keeps it, and the next step that requests LAT and is refused decides. Every other refusal (LONG too, controls_allowed
gone, another panda, a sick or stale wire, the stock car, another brand) stays critical at once, and a lateral-only
refusal is unchanged (no alarm either way). Real SelfdriveD and Controls with this car's CarParams; synthetic clock and
transport (R2's harness, test_mazda_ti_ordinary_long_withdrawal.py)."""
from contextlib import contextmanager
from types import SimpleNamespace as NS

import pytest
from opendbc.car import structs
from openpilot.cereal import log, messaging
from openpilot.starpilot.aol.tests import test_ioniq_availability as fixture
from openpilot.starpilot.aol.tests.test_mazda_ti_ordinary_long_withdrawal import BASE, TICK, critical, harness, panda_messages
from openpilot.starpilot.car.mazda import aol
from openpilot.starpilot.car.mazda.aol import LAT_WITHDRAWAL_CONFIRM_NS
from openpilot.starpilot.car.mazda.selfdrive_hooks import MazdaSelfdrive

EventName = log.OnroadEvent.EventName
REFUSED = {'allowed': False}  # the panda denies LAT alone: LONG requested and allowed, controls_allowed
BOUND = LAT_WITHDRAWAL_CONFIRM_NS // TICK  # steps


def first_ns(sd):
  return getattr(sd, '_mazda_lat_withdrawal_first_ns', 0)


@pytest.fixture
def engaged():
  stack, sd, cs, drive = harness()
  with stack:
    yield sd, cs, drive


@pytest.fixture
def logged(monkeypatch):
  out = []
  monkeypatch.setattr(aol, '_lateral_withdrawal_log', lambda sd, stage, after_ns, v_ego: out.append((stage, after_ns)))
  return out


def assert_engaged_without_steering(sd, axis, state, command):
  assert not critical(sd, axis) and not sd.aol_authority_lost, (str(axis.faultReason), sd.events.names)
  assert state.enabled and str(axis.faultReason) == 'none'
  assert axis.desiredLateral and not axis.lateralActive and not command.latActive  # the panda refuses it either way
  assert axis.longitudinalActive and command.longActive                           # gas and brake stay with openpilot
  assert not command.cruiseControl.cancel                                         # and the car's cruise stays


def test_the_camera_at_the_refused_step_keeps_openpilot_engaged_on_gas_and_brake(engaged, logged):
  sd, cs, drive = engaged
  axis, state, command = drive(10, authority_unavailable=True, **REFUSED)
  assert_engaged_without_steering(sd, axis, state, command)
  assert not first_ns(sd) and logged == [('confirmed', 0)]
  for tick in range(11, 1000):  # ten seconds of the fault: nothing else turns it into a mismatch or a disengage
    axis, state, command = drive(tick, authority_unavailable=True, **REFUSED)
    assert_engaged_without_steering(sd, axis, state, command)
  assert logged == [('confirmed', 0)]
  axis, state, command = drive(1000)  # the camera recovers: the panda grants LAT again, steering returns by itself
  axis, state, command = drive(1001)
  assert state.enabled and axis.lateralActive and command.latActive and not critical(sd, axis)


@pytest.mark.parametrize('later', range(1, BOUND + 1))
def test_the_camera_shown_within_200_ms_of_the_refused_wire(later, logged):
  # 07:43:33: the wire refused LAT at .012 and selfdrived saw it at .020; CAM_LKAS came at .022 (its carState .026)
  stack, sd, cs, drive = harness()
  with stack:
    for tick in range(10, 10 + later):
      axis, state, command = drive(tick, **REFUSED)
      assert_engaged_without_steering(sd, axis, state, command)
      assert first_ns(sd) == BASE + 10 * TICK
    axis, state, command = drive(10 + later, authority_unavailable=True, **REFUSED)
    assert_engaged_without_steering(sd, axis, state, command)
    assert not first_ns(sd) and logged == [('confirmed', later * TICK)]
    for tick in range(11 + later, 11 + later + 50):
      axis, state, command = drive(tick, authority_unavailable=True, **REFUSED)
      assert_engaged_without_steering(sd, axis, state, command)


def test_never_shown_is_critical_200_ms_after_the_first_refused_wire(engaged, logged):
  sd, cs, drive = engaged
  for tick in range(10, 10 + BOUND + 1):  # 0..200 ms
    axis, state, command = drive(tick, **REFUSED)
    assert_engaged_without_steering(sd, axis, state, command)
  axis, state, command = drive(11 + BOUND, **REFUSED)  # 210 ms: still unexplained
  assert str(axis.faultReason) == 'critical' and EventName.controlsMismatch in sd.events.names
  assert not state.enabled and not command.longActive and not command.latActive
  assert command.cruiseControl.cancel  # today's cancel of the car's cruise
  assert logged == [('unconfirmed', (BOUND + 1) * TICK)]


def test_a_held_gas_postpones_the_bound_until_released(engaged, logged):
  sd, cs, drive = engaged
  for tick in range(10, 36):
    axis, _, _ = drive(tick, gas=tick >= 25, **REFUSED)
    assert not critical(sd, axis), tick
  axis, state, _ = drive(36, **REFUSED)
  assert critical(sd, axis) and not state.enabled
  assert logged == [('unconfirmed', (BOUND + 1) * TICK)]  # once, though the bound ran out 5 steps before the release


def test_a_refusal_granted_again_inside_the_bound_leaves_a_log_line(logged):
  # an unexplained 150 ms refusal granted again before the bound: no alarm and no alert (steer_status waits 0.5 s), but
  # one regranted line for the post-drive scans; it left no trace at all before
  stack, sd, cs, drive = harness()
  with stack:
    for tick in range(10, 60):
      axis, state, command = drive(tick, **(REFUSED if tick < 25 else {}))
      assert not critical(sd, axis) and state.enabled and str(state.alertText1) == '', tick
    assert axis.lateralActive and logged == [('regranted', 15 * TICK)]


# One step inside the wait that makes LAT momentarily not requested (selfdrived's desired_lateral, the wire's request
# bits) or the wire unusable. Ending the wait there let a genuine refusal that went on escape the bound for good: the
# LAT term needs lateral active on the previous step, which the refusal keeps off.
TRANSIENTS = {
  'driver_pause': {'pause': True},
  'wire_lat_request_dropped': {'native_request_lat': False},
  'wire_both_requests_dropped': {'native_request_lat': False, 'native_request_long': False},
  'ti_steer_fault': {'steer_fault': True},
  'uncalibrated': {'calibrated': False},
  'wire_invalid': {'native_valid': False},
}


@pytest.mark.parametrize('transient', TRANSIENTS)
def test_one_transient_step_inside_the_wait_does_not_end_it(transient):
  # an unexplained LAT-only refusal from tick 10, one transient step at tick 11, then the same refusal: critical at the
  # latest 200 ms + one step after the first refused wire, as without the transient (caa35bfac: at tick 10)
  stack, sd, cs, drive = harness()
  with stack:
    first_critical = None
    for tick in range(10, 12 + BOUND):
      kw = {**REFUSED, **TRANSIENTS[transient]} if tick == 11 else dict(REFUSED)
      cs.steerFaultTemporary = kw.pop('steer_fault', False)
      axis, state, command = drive(tick, **kw)
      if critical(sd, axis):
        first_critical = tick
        break
    assert first_critical is not None and first_critical <= 11 + BOUND, (transient, first_critical)
    assert not state.enabled and not command.latActive and not command.longActive and command.cruiseControl.cancel


@pytest.mark.parametrize('granted', (False, True), ids=('refused_again', 'granted_again'))
def test_a_longer_pause_inside_the_wait_is_decided_when_lat_is_requested_again(granted, logged):
  # the driver pauses steering 10 ms into the wait, for 2 s (the wire stops requesting LAT, so the panda grants nothing):
  # nothing is decided meanwhile; the first step that requests LAT again decides it
  stack, sd, cs, drive = harness()
  with stack:
    drive(10, **REFUSED)
    for tick in range(11, 211):
      axis, state, command = drive(tick, pause=True, native_request_lat=False, allowed=False)
      assert not critical(sd, axis) and state.enabled and not axis.desiredLateral, tick
      assert first_ns(sd) == BASE + 10 * TICK
    axis, state, command = drive(211, **({} if granted else REFUSED))
    if granted:  # the refusal is gone: steering resumes, the episode is over (remembered for the repeat rule)
      assert not critical(sd, axis) and state.enabled and axis.lateralActive and command.latActive
      assert not first_ns(sd) and logged == [('regranted', 201 * TICK)]
    else:        # still refused, still unexplained, long past the bound: critical at once
      assert critical(sd, axis) and not state.enabled and command.cruiseControl.cancel
      assert logged == [('unconfirmed', 201 * TICK)]


def test_a_disengage_inside_the_wait_ends_it():
  # the driver brakes 20 ms into the wait: openpilot disengages and the wait ends with it, so a later refusal of
  # lateral-only, not engaged, is not taken for the engaged refusal's run-out bound
  stack, sd, cs, drive = harness()
  with stack:
    drive(10, **REFUSED)
    cs.brakePressed = True
    axis, state, command = drive(12, **REFUSED)
    assert not state.enabled and not critical(sd, axis)
    cs.brakePressed = False
    axis, state, command = drive(13, **REFUSED)
    assert not first_ns(sd)
    for tick in range(14, 100):
      axis, state, command = drive(tick, **REFUSED)
      assert not critical(sd, axis) and not first_ns(sd), tick


REPEAT = aol.LAT_WITHDRAWAL_REPEAT_NS // TICK  # steps


@contextmanager
def regranted():
  """A LAT-only refusal nothing explained (tick 10), granted again before the camera showed anything (tick 11)."""
  stack, sd, cs, drive = harness()
  with stack:
    drive(10, **REFUSED)
    assert first_ns(sd) == BASE + 10 * TICK
    axis, state, command = drive(11)
    assert not first_ns(sd) and state.enabled and not critical(sd, axis)
    yield sd, drive


def test_lat_allowed_again_ends_the_episode_and_the_same_refusal_again_is_critical_at_once(logged):
  # a genuine refusal that comes and goes faster than the bound would never reach it (and steering that keeps coming
  # back never reaches steer_status' 0.5 s): within 10 s of the grant coming back the next unexplained one is critical
  with regranted() as (sd, drive):
    for tick in range(12, 60):
      axis, state, command = drive(tick)
      assert axis.lateralActive and state.enabled
    axis, state, command = drive(60, **REFUSED)
    assert str(axis.faultReason) == 'critical' and EventName.controlsMismatch in sd.events.names
    assert not state.enabled and not command.latActive and command.cruiseControl.cancel  # as on caa35bfac
    assert not first_ns(sd) and logged == [('regranted', TICK), ('repeated', 49 * TICK)]


def test_after_10_s_a_new_refusal_gets_a_fresh_bound_and_the_camera_is_excused_any_time():
  with regranted() as (sd, drive):
    for tick in range(12, 12 + REPEAT):
      axis, state, command = drive(tick)
      assert axis.lateralActive and state.enabled
    axis, state, command = drive(12 + REPEAT, **REFUSED)  # 10.01 s after the grant came back
    assert_engaged_without_steering(sd, axis, state, command)
    assert first_ns(sd) == BASE + (12 + REPEAT) * TICK
  with regranted() as (sd, drive):
    for tick in range(12, 60):
      drive(tick)
    axis, state, command = drive(60, authority_unavailable=True, **REFUSED)  # the car camera's fault explains this one
    assert_engaged_without_steering(sd, axis, state, command)
    assert not first_ns(sd)


GUARDS = ('long_denied_too', 'controls_allowed_0', 'serial_change', 'stale_wire', 'rx_invalid', 'heartbeat_lost',
          'prior_absent', 'native_invalid')


@pytest.mark.parametrize('guard', GUARDS)
@pytest.mark.parametrize('shown', (False, True), ids=('no_camera', 'camera'))
def test_any_other_refusal_stays_critical_at_once(guard, shown):
  stack, sd, cs, drive = harness()
  with stack:
    now = BASE + 10 * TICK
    kw = {**REFUSED, 'authority_unavailable': shown}
    if guard == 'long_denied_too':
      kw['long_allowed'] = False
    elif guard == 'controls_allowed_0':
      kw['panda_controls_allowed'] = False
    elif guard == 'serial_change':
      kw.update(lat_refused(panda_messages(sd, now, serial='another-panda', controls_allowed=True)))
    elif guard == 'stale_wire':
      kw.update(lat_refused(panda_messages(sd, now, observed=now - 210_000_000, controls_allowed=True)))
    elif guard == 'rx_invalid':
      kw['panda_fault'] = True
    elif guard == 'heartbeat_lost':
      kw.update(lat_refused(panda_messages(sd, now, heartbeat_lost=True, controls_allowed=True)))
    elif guard == 'prior_absent':
      sd.aol_published_input_native = None
    elif guard == 'native_invalid':
      kw['native_valid'] = False
    axis, state, command = drive(10, **kw)
    assert str(axis.faultReason) == 'critical' and not state.enabled, (guard, str(axis.faultReason), sd.events.names)
    assert not command.latActive and not command.longActive
    assert not first_ns(sd)


def lat_refused(messages):
  """panda_messages' wire (LONG withdrawn) turned into a LAT-only refusal: LAT denied, LONG allowed."""
  from dataclasses import replace
  from openpilot.starpilot.aol.wire import decode_safety, encode_safety
  wire = messages['safety_message']
  state = decode_safety(wire.aolSafetyWire)
  wire.aolSafetyWire = encode_safety(replace(state, lateralAllowed=False, longitudinalAllowed=True))
  return messages


def test_the_stock_car_and_another_brand_stay_critical_with_the_flag():
  stack, sd, cs, drive = harness(ti_re=False)  # param 0: no hooks for it, Dom's rules
  with stack:
    assert not sd.mazda_hooks.ti_re
    axis, state, command = drive(10, allowed=False, panda_controls_allowed=False, authority_unavailable=True)
    assert critical(sd, axis) and not state.enabled and not first_ns(sd)
  # controls_allowed held (it has no openpilot longitudinal, LONG is not requested): every check of the excuse itself
  # would pass, so only selfdrived's TI_RE gate keeps the stock car's LAT refusal critical at once, without the wait
  stack, sd, cs, drive = harness(ti_re=False)
  with stack:
    for tick in range(10, 21):  # steering, controls_allowed in the wire and in pandaStates (10 Hz)
      axis, state, command = drive(tick, panda_controls_allowed=True)
      assert axis.lateralActive and state.enabled
    assert sd.sm['pandaStates'][0].controlsAllowed
    axis, state, command = drive(21, allowed=False, panda_controls_allowed=True)
    assert critical(sd, axis) and not state.enabled and not first_ns(sd)
  case = fixture.IoniqAvailabilityTests(methodName='runTest')
  from contextlib import ExitStack
  from openpilot.common.prefix import OpenpilotPrefix
  with ExitStack() as stack:
    stack.callback(case.doCleanups)
    stack.enter_context(OpenpilotPrefix())
    sd, _, step = case._authority_callers(True)  # a GM Volt with always-on lateral
    for tick in range(1, 10):
      step(tick)
    axis, state, command = step(10, allowed=False, authority_unavailable=True)
    assert str(axis.faultReason) == 'critical' and not state.enabled
    assert getattr(sd, 'mazda_hooks', None) is None and not first_ns(sd)


@pytest.mark.parametrize('shown', (False, True), ids=('no_camera', 'camera'))
def test_a_lateral_only_refusal_is_unchanged_no_alarm_either_way(shown):
  # not engaged, the latch up, the car's cruise off: pcmDisable on every frame is a user disable, which masks lost
  # permission (as on caa35bfac); card drops the latch at the refused wire and the cues speak (steer_status.py)
  stack, sd, cs, drive = harness()
  with stack:
    cs.cruiseState.enabled = False
    for tick in range(10, 40):
      axis, state, command = drive(tick, native_request_long=False, long_allowed=False)
    assert not state.enabled and axis.lateralActive and command.latActive
    for tick in range(40, 100):
      axis, state, command = drive(tick, native_request_long=False, long_allowed=False, authority_unavailable=shown,
                                   **REFUSED)
      assert EventName.controlsMismatch not in sd.events.names and str(axis.faultReason) != 'critical', tick
    assert not first_ns(sd)


def test_the_flag_pairs_with_the_carstate_selfdrived_steps_on():
  hooks = MazdaSelfdrive(harness_cp(), NS(get_bool=lambda key: False))

  class SM:
    """selfdrived's SubMaster holding one starpilotCarState"""
    def __init__(self, source, unavailable=True, valid=True, seen=True):
      message = messaging.new_message('starpilotCarState', valid=valid, logMonoTime=source)
      message.starpilotCarState.sourceCarStateMonoTime = source
      message.starpilotCarState.lateralAuthorityUnavailable = unavailable
      self.companion = message.as_reader().starpilotCarState
      self.seen, self.valid = {'starpilotCarState': seen}, {'starpilotCarState': valid}

    def __getitem__(self, service):
      return self.companion

  car = 50_000_000_000
  assert hooks.camera_fault(SM(source=car), car)
  assert hooks.camera_fault(SM(source=car - 30_000_000), car)       # its carState's companion, a step or two older
  assert hooks.camera_fault(SM(source=car + 10_000_000), car)       # one carState newer than selfdrived's
  assert not hooks.camera_fault(SM(source=car - 31_000_000), car)   # an older carState's: stale
  assert not hooks.camera_fault(SM(source=car, valid=False), car)
  assert not hooks.camera_fault(SM(source=car, seen=False), car)
  assert not hooks.camera_fault(SM(source=car, unavailable=False), car)
  assert not hooks.camera_fault(SM(source=car), 0)                  # no current carState
  stock = MazdaSelfdrive(harness_cp(ti_re=False), NS(get_bool=lambda key: False))
  assert not stock.ti_re and not stock.camera_fault(SM(source=car), car)


def harness_cp(ti_re=True):
  from openpilot.starpilot.aol.tests.test_mazda_ti_long_withdrawal import mazda_cp
  return mazda_cp(ti_re=ti_re)


@pytest.mark.parametrize('guard', ('main_off', 'reverse', 'can_invalid', 'not_engaged'))
def test_the_excuse_needs_main_drive_valid_can_and_engagement(engaged, guard):
  # through selfdrived these are other alerts or no LAT term at all; the excuse itself refuses them as well
  sd, cs, drive = engaged
  axis, state, command = drive(10, authority_unavailable=True, **REFUSED)
  assert state.enabled
  native = sd.aol_decision_native
  car = structs.CarState(canValid=True, gearShifter=structs.CarState.GearShifter.drive, vEgo=20.)
  car.cruiseState.available = True
  sd.aol_published_input_native = native
  now = int(native.observedMonoTime)
  assert aol.lateral_withdrawal_excused(sd, car, native, now, camera=True)
  if guard == 'main_off':
    car.cruiseState.available = False
  elif guard == 'reverse':
    car.gearShifter = structs.CarState.GearShifter.reverse
  elif guard == 'can_invalid':
    car.canValid = False
  elif guard == 'not_engaged':
    sd.enabled = False
  assert not aol.lateral_withdrawal_excused(sd, car, native, now, camera=True)


@pytest.mark.parametrize('lost', (None, 'wire', 'panda_states'), ids=('held', 'wire_slot', 'panda_states'))
def test_the_excuse_needs_controls_allowed_in_the_wire_and_in_panda_states(engaged, lost):
  # with LONG requested the transport check already needs controls_allowed, and through selfdrived other paths make
  # such a refusal critical too; with LONG not requested only the excuse's own two checks stand, so they are checked here
  from dataclasses import replace
  sd, cs, drive = engaged
  for tick in range(10, 21):  # pandaStates comes at 10 Hz
    drive(tick, authority_unavailable=True, panda_controls_allowed=lost != 'panda_states', **REFUSED)
  native = sd.aol_decision_native
  native = replace(native, requestedLongitudinal=False, longitudinalAllowed=False,
                   pandaInventory=tuple(replace(slot, controlsAllowed=lost != 'wire') for slot in native.pandaInventory))
  assert bool(sd.sm['pandaStates'][0].controlsAllowed) is (lost != 'panda_states')
  car = structs.CarState(canValid=True, gearShifter=structs.CarState.GearShifter.drive, vEgo=20.)
  car.cruiseState.available = True
  sd.enabled, sd.aol_published_input_native = True, native
  excused = aol.lateral_withdrawal_excused(sd, car, native, int(native.observedMonoTime), camera=True)
  assert excused is (lost is None)  # held: the same native passes every other check


@pytest.mark.parametrize('since_s', (0.5, 9.99, 10.01))
def test_the_repeat_window_is_10_s(engaged, since_s):
  # the harness cases reach the repeat rule 0.49 s and 10.01 s after a grant came back; this pins its length
  sd, cs, drive = engaged
  drive(10, authority_unavailable=True, **REFUSED)  # a LAT-only refusal the camera confirmed: no wait open
  native = sd.aol_decision_native
  car = structs.CarState(canValid=True, gearShifter=structs.CarState.GearShifter.drive, vEgo=20.)
  car.cruiseState.available = True
  now = int(native.observedMonoTime)
  sd.aol_published_input_native, sd._mazda_lat_withdrawal_regranted_ns = native, now - round(since_s * 1e9)
  assert not first_ns(sd)
  assert aol.lateral_withdrawal_excused(sd, car, native, now, camera=False) is (since_s > 10)
