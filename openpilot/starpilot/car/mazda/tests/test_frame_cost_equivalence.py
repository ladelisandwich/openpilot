"""card's and selfdrived's per-frame savings (the CPU commit) change no result: each shortcut is checked against the work
it replaced.

  - MazdaStockCardIntent.update reads CS through a view instead of a full CarState copy and ButtonEvent copies
  - selfdrived._decide_aol_axes asks the brand cancel / below-engage exceptions only when that event is present, and
    its model/DM input checks and the reverse pause once per frame
  - selfdrived.update_process_health and AolProcessFaultContext.observe scan each received managerState message once
  - card.current_native validates the safety wire once per step for card's frozen CarParams
  - selfdrived's source-deadline eligibility is computed once for its frozen CarParams
  - the safety wire's inventory match and transport_pause's two panda scans run once per message for the frozen
    CarParams, and intent_companion merges a newer intent sample without copying an unchanged intent (the integration)
"""
import random
from collections import deque
from types import SimpleNamespace
from typing import cast
from unittest.mock import patch

import pytest

from opendbc.car import frozen_params, structs
from opendbc.car.mazda import stock_aol
from opendbc.car.mazda.values import MazdaFlags
from openpilot.cereal import log
from openpilot.selfdrive.car import card as card_module
from openpilot.selfdrive.selfdrived import selfdrived as selfdrived_module
from openpilot.selfdrive.selfdrived.events import EVENTS, Events
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
from openpilot.starpilot.aol import intent as intent_module
from openpilot.starpilot.aol.intent import AOL_TOGGLE, PAUSE_LATERAL, PAUSE_LONGITUDINAL, AolSettings
from openpilot.starpilot.aol.runtime import AxisDecision
from openpilot.starpilot.aol.wire import IntentState, PandaSlot, SafetyState
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent
from openpilot.starpilot.nostalgia import aol_no_entry
from openpilot.system.manager.process_health import driving_process_failures

CarParams = structs.CarParams
EventName = log.OnroadEvent.EventName
ButtonType = structs.CarState.ButtonEvent.Type


def ti_re():
  cp = CarParams(brand='mazda', carFingerprint='MAZDA_CX9_2021', flags=stock_aol.TI_RE_FLAGS | int(MazdaFlags.HYBRID_LONG),
                 openpilotLongitudinalControl=True, pcmCruise=True, fingerprintSource=CarParams.FingerprintSource.fw,
                 transmissionType=CarParams.TransmissionType.automatic, alternativeExperience=32)
  cp.safetyConfigs = [CarParams.SafetyConfig(safetyModel=CarParams.SafetyModel.mazda, safetyParam=stock_aol.TI_RE_SAFETY_PARAM)]
  return cp


@pytest.fixture(autouse=True)
def thawed():
  frozen_params.thaw()
  yield
  frozen_params.thaw()


# ---------------------------------------------------------------------------------------------------------------------
# MazdaStockCardIntent.update: the view against the copy it replaced


class CopiedState:
  """What update() did before: a full copy of CS, and a copy of every ButtonEvent it assigned."""
  def __init__(self, cs):
    object.__setattr__(self, '_copy', structs.CarState(**cs.to_dict()))

  def __getattr__(self, name):
    return getattr(self._copy, name)

  def __setattr__(self, name, value):
    assert name == 'buttonEvents', name
    self._copy.buttonEvents = [structs.CarState.ButtonEvent(**event.to_dict()) for event in value]

  def as_reader(self):
    return self._copy.as_reader()


class CopyingIntent(MazdaStockCardIntent):
  _StateView = CopiedState


def observable(intent):
  """Every piece of the intent's own state (settings and CarParams are inputs)."""
  def plain(value):
    if isinstance(value, dict):
      return {key: plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple, deque)):
      return [plain(item) for item in value]
    if hasattr(value, '__dict__') and not isinstance(value, type):
      return {key: plain(item) for key, item in vars(value).items()}
    return value
  return {key: plain(value) for key, value in vars(intent).items() if key not in ('settings', 'cp')}


BUTTONS = (ButtonType.cancel, ButtonType.mainCruise, ButtonType.lkas, ButtonType.gapAdjustCruise, ButtonType.accelCruise,
           ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise, ButtonType.altButton2)
ACTIONS = (0, 0, AOL_TOGGLE, PAUSE_LATERAL, PAUSE_LONGITUDINAL)


def random_state(rng):
  cs = structs.CarState(canValid=rng.random() > 0.05, canTimeout=rng.random() < 0.03, gearShifter='drive',
                        vEgo=rng.uniform(0., 30.), steerFaultPermanent=rng.random() < 0.02, accFaulted=rng.random() < 0.02,
                        steerFaultTemporary=rng.random() < 0.05, brakePressed=rng.random() < 0.1, gasPressed=rng.random() < 0.1)
  cs.cruiseState.available = rng.random() > 0.2
  cs.cruiseState.enabled = rng.random() < 0.3
  cs.buttonEvents = [structs.CarState.ButtonEvent(type=rng.choice(BUTTONS), pressed=rng.random() < 0.5)
                     for _ in range(rng.choice((0, 0, 0, 1, 1, 2)))]
  return cs


@pytest.mark.parametrize('seed', range(12))
@pytest.mark.parametrize('reader', (True, False), ids=('reader', 'builder'))  # card passes its CarState builder
def test_view_update_matches_the_copy(seed, reader):
  rng = random.Random(seed)
  settings = AolSettings(rng.random() > 0.1, 0., rng.choice(ACTIONS), rng.choice(ACTIONS), (0, 0, 0),
                         tuple(rng.choice(ACTIONS) for _ in range(3)))
  cp = ti_re() if seed % 2 else CarParams(brand='mazda', carFingerprint='MAZDA_CX5_2022', flags=int(MazdaFlags.GEN1))
  if seed % 3 == 0:
    frozen_params.freeze(cp)
  mine, theirs = MazdaStockCardIntent(cp, settings), CopyingIntent(cp, settings)
  now = 1_000_000_000
  changes, last = 0, observable(mine)
  for _ in range(400):
    now += 10_000_000
    cs = random_state(rng)
    ready = rng.random() < 0.7
    kwargs = {'fault_active': rng.choice((None, False, False, True)), 'now_ns': now, 'standard_enabled': rng.random() < 0.3,
              'native_rejection_ns': now - 5_000_000 if rng.random() < 0.05 else 0,
              'consumed_buttons': frozenset({int(ButtonType.gapAdjustCruise)}) if rng.random() < 0.1 else frozenset()}
    for intent in (mine, theirs):
      intent.startup_native_ready = ready
      intent.update(cs.as_reader() if reader else cs, **kwargs)
    state = observable(mine)
    assert state == observable(theirs)
    changes += state != last
    last = state
  assert changes > 20  # the sequence exercised the intent


# ---------------------------------------------------------------------------------------------------------------------
# selfdrived._decide_aol_axes: the cancel / below-engage exceptions only with their event


EVENT_NAMES = sorted(EVENTS)


@pytest.mark.parametrize('seed', range(20))
def test_aol_no_entry_reads_each_exception_only_for_its_event(seed):
  rng = random.Random(seed)
  cs = structs.CarState(buttonEvents=[structs.CarState.ButtonEvent(type='cancel', pressed=True)] if seed % 2 else [])
  for _ in range(300):
    events = rng.sample(EVENT_NAMES, rng.choice((0, 1, 2, 3)))
    if rng.random() < 0.4:
      events.append(rng.choice((EventName.buttonCancel, EventName.belowEngageSpeed)))
    cancel, below, paddle, main = (rng.random() < 0.5 for _ in range(4))
    eager = aol_no_entry(events, cs, paddle_only_cancel=paddle, cruise_main_required=main,
                         allow_lateral_cancel=cancel, allow_below_engage_speed=below)
    lazy = aol_no_entry(events, cs, paddle_only_cancel=paddle, cruise_main_required=main,
                        allow_lateral_cancel=EventName.buttonCancel in events and cancel,
                        allow_below_engage_speed=EventName.belowEngageSpeed in events and below)
    assert eager == lazy, (events, cancel, below)


class Messages(dict):
  def all_checks(self, services=None):
    return True


def axes_self(events):
  now = 4_000_000_000
  sm = Messages(driverMonitoringState=SimpleNamespace(alertLevel=0, lockout=False, alwaysOnLockout=False),
                extrinsicsCalibration=SimpleNamespace(calStatus=log.ExtrinsicsCalibration.Status.calibrated))
  sd = SimpleNamespace(CP=ti_re(), active=False, enabled=False, initialized=True, sm=sm,
                       aol_settings=AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)),
                       aol_axis_decision=AxisDecision(lateral_active=True, native_acknowledged=True),
                       aol_car_state_log_ns=now, aol_session_id='axis', aol_dm_lateral_inhibit=False,
                       nostalgia_paddle_cancel=False, events=Events())
  for event in events:
    sd.events.add(event)
  intent = IntentState('card', 1, now, now, now + 200_000_000, True, False, False, True, True)
  model = int(sd.CP.safetyConfigs[0].safetyModel.raw)
  native = SafetyState(1, True, now, now + 200_000_000, model, stock_aol.TI_RE_SAFETY_PARAM, True, False, True, False,
                       'panda', 'axis', now, (PandaSlot(0, 'panda', model, stock_aol.TI_RE_SAFETY_PARAM, 32),))
  cs = structs.CarState(canValid=True, gearShifter='drive', vEgo=10.)
  cs.cruiseState.available = True
  return sd, cs, intent, native, now


# selfdrived's names for them (imported at module level)
CANCEL_EXCEPTIONS = ('physical_cancel_lateral_allowed', 'hkg_cancel_lateral_allowed', 'ford_cancel_lateral_allowed',
                     'honda_cancel_lateral_allowed', 'mazda_cancel_lateral_allowed', 'volkswagen_cancel_lateral_allowed')
BELOW_ENGAGE_EXCEPTIONS = ('toyota_below_engage_lateral_allowed', 'volkswagen_below_engage_lateral_allowed')


@pytest.mark.parametrize('events', ([], [EventName.buttonCancel], [EventName.belowEngageSpeed],
                                    [EventName.buttonCancel, EventName.belowEngageSpeed], [EventName.pcmDisable]))
def test_decide_aol_axes_asks_an_exception_only_with_its_event(events):
  sd, cs, intent, native, now = axes_self(events)
  expected = SelfdriveD._decide_aol_axes(cast(SelfdriveD, sd), cs, intent, native, now_ns=now)
  patches = {name: patch.object(selfdrived_module, name, wraps=getattr(selfdrived_module, name))
             for name in CANCEL_EXCEPTIONS + BELOW_ENGAGE_EXCEPTIONS}
  mocks = {name: p.start() for name, p in patches.items()}
  try:
    assert SelfdriveD._decide_aol_axes(cast(SelfdriveD, sd), cs, intent, native, now_ns=now) == expected
  finally:
    for p in patches.values():
      p.stop()
  # an or-chain runs until one exception allows; none does here (this CarState carries no CANCEL press), so with its
  # event every one of them runs, and without it none
  assert all(mocks[name].called == (EventName.buttonCancel in events) for name in CANCEL_EXCEPTIONS)
  assert all(mocks[name].called == (EventName.belowEngageSpeed in events) for name in BELOW_ENGAGE_EXCEPTIONS)


def gear_state(gear, valid=True):
  return structs.CarState(canValid=valid, gearShifter=gear).as_reader()


def test_reverse_pause_is_reused_only_for_the_same_received_messages():
  from openpilot.starpilot.aol import runtime
  rng = random.Random(3)
  gears = ('drive', 'neutral', 'reverse', 'park', 'unknown')
  for _ in range(300):
    cs = gear_state(rng.choice(gears), rng.random() > 0.1)
    samples = tuple((gear_state(rng.choice(gears)), rng.random() > 0.1) for _ in range(rng.choice((0, 1, 2))))
    expected = runtime._known_reverse_pause(cs, samples)
    for _ in range(3):  # selfdrived asks three times a frame
      assert runtime.known_reverse_pause(cs, samples) == expected
  # a builder (a test's CarState, changed in place) is evaluated every time
  cs = structs.CarState(canValid=True, gearShifter='drive')
  assert not runtime.known_reverse_pause(cs, ())
  cs.gearShifter = 'reverse'
  assert runtime.known_reverse_pause(cs, ())


def test_frame_checks_once_per_submaster_update():
  class Checked(Messages):
    frame = 1
    calls = 0

    def all_checks(self, services=None):
      self.calls += 1
      return services == ['modelV2', 'extrinsicsCalibration']
  sm = Checked()
  assert selfdrived_module.aol_frame_checks(sm) == (True, False)
  assert selfdrived_module.aol_frame_checks(sm) == (True, False)
  assert sm.calls == 2
  sm.frame = 2  # the next update
  selfdrived_module.aol_frame_checks(sm)
  assert sm.calls == 4
  other = Checked()
  selfdrived_module.aol_frame_checks(other)  # another SubMaster, same frame number
  assert other.calls == 2
  plain = Messages()  # no frame counter: checked on every call
  for _ in range(2):
    assert selfdrived_module.aol_frame_checks(plain) == (True, True)


# ---------------------------------------------------------------------------------------------------------------------
# managerState is scanned once per message


def manager_state(failed=(), ui=True):
  names = ('ui', 'modeld', 'radard', 'plannerd')
  message = log.ManagerState.new_message()
  message.processes = [{'name': name, 'shouldBeRunning': name != 'ui' or ui, 'running': name not in failed} for name in names]
  return message.as_reader()


def test_selfdrived_process_health_scans_each_message_once():
  messages = [manager_state(), manager_state(('radard',)), manager_state(('modeld', 'ui'))]
  sd = SimpleNamespace(sm=Messages(), events=Events(), not_running_prev=set())
  sd.sm.recv_frame = {'managerState': 1}
  with patch.object(selfdrived_module, 'driving_process_failures', wraps=driving_process_failures) as scan:
    for message in (messages[0], messages[0], messages[1], messages[1], messages[1], messages[2], messages[0]):
      sd.sm['managerState'] = message
      sd.events = Events()
      failed = SelfdriveD.update_process_health(cast(SelfdriveD, sd))
      expected = driving_process_failures(message.processes) - {'ui'}
      assert failed == bool(expected)
      assert sd.events.names == ([EventName.radarFault if expected == {'radard'} else EventName.processNotRunning]
                                 if expected else [])
    assert scan.call_count == 4  # one scan per new message object
  # a test that swaps the scan function (Dom's test_radar_lateral_isolation) is answered by the new one
  with patch.object(selfdrived_module, 'driving_process_failures', return_value={'radard'}):
    sd.events = Events()
    assert SelfdriveD.update_process_health(cast(SelfdriveD, sd))
    assert sd.events.names == [EventName.radarFault]
  context = intent_module.AolProcessFaultContext()
  sm = Messages(managerState=messages[0])
  sm.logMonoTime, sm.seen, sm.valid, sm.alive = ({'managerState': 100}, {'managerState': True}, {'managerState': True},
                                                 {'managerState': True})
  context.observe(sm, 200)
  assert context.history[-1][1] == frozenset()
  with patch.object(intent_module, 'driving_process_failures', return_value={'ui'}):
    context.observe(sm, 210)  # same message and stamp: as before, nothing new is appended for it
  assert list(context.history) == [(100, frozenset())]


def test_a_managerstate_changed_in_place_is_scanned_again():
  # only a received message (a reader) is scanned once; a builder a test edits in place is scanned every time
  message = log.ManagerState.new_message()
  message.processes = [{'name': 'modeld', 'shouldBeRunning': True, 'running': True}]
  sd = SimpleNamespace(sm=Messages(managerState=message), events=Events(), not_running_prev=set())
  sd.sm.recv_frame = {'managerState': 1}
  assert not SelfdriveD.update_process_health(cast(SelfdriveD, sd))
  message.processes = [{'name': 'modeld', 'shouldBeRunning': True, 'running': False}]
  assert SelfdriveD.update_process_health(cast(SelfdriveD, sd))
  context = intent_module.AolProcessFaultContext()
  message.processes = [{'name': 'ui', 'shouldBeRunning': True, 'running': True}]
  sm = Messages(managerState=message)
  sm.logMonoTime, sm.seen, sm.valid, sm.alive = ({'managerState': 100}, {'managerState': True}, {'managerState': True},
                                                 {'managerState': True})
  context.observe(sm, 200)
  assert len(context.history) == 1
  message.processes = [{'name': 'ui', 'shouldBeRunning': False, 'running': False}]
  context.observe(sm, 210)
  assert len(context.history) == 0  # as a scan every frame: the edited message no longer asks for the UI


def original_observe(context, sm, now_ns):
  """AolProcessFaultContext.observe before the once-per-message shortcut (aol/intent.py at 9ecb1b6fd)."""
  stamp = int(sm.logMonoTime.get('managerState', 0))
  if not (getattr(sm, 'seen', {}).get('managerState', False) and
          sm.valid.get('managerState', False) and sm.alive.get('managerState', False) and
          0 < stamp <= now_ns and now_ns - stamp <= intent_module.PROCESS_FAULT_MAX_AGE_NS):
    context.history.clear()
    return
  processes = sm['managerState'].processes
  ui_requested = any(p.name == 'ui' and p.shouldBeRunning for p in processes)
  if not ui_requested or (context.history and stamp < context.history[-1][0]):
    context.history.clear()
    return
  if not context.history or stamp > context.history[-1][0]:
    context.history.append((stamp, frozenset(driving_process_failures(processes))))


@pytest.mark.parametrize('seed', range(10))
def test_card_process_fault_context_matches_a_scan_every_frame(seed):
  rng = random.Random(seed)
  mine, theirs = intent_module.AolProcessFaultContext(), intent_module.AolProcessFaultContext()
  now, stamp, message = 1_000_000_000, 0, None
  sm = Messages()
  for _ in range(600):
    now += 10_000_000
    if message is None or rng.random() < 0.05:  # a new managerState message, 2 Hz on the device
      stamp = now - rng.choice((0, 1_000_000, 2_000_000_000)) if rng.random() < 0.6 else stamp  # or a new message, same stamp
      message = manager_state(rng.sample(('modeld', 'radard', 'ui'), rng.choice((0, 0, 1))), ui=rng.random() > 0.1)
    sm['managerState'] = message
    sm.logMonoTime = {'managerState': stamp}
    sm.seen = {'managerState': rng.random() > 0.02}
    sm.valid = {'managerState': rng.random() > 0.02}
    sm.alive = {'managerState': True}
    mine.observe(sm, now)
    original_observe(theirs, sm, now)
    assert list(mine.history) == list(theirs.history)
    event_ns = now - rng.choice((0, 5_000_000, 600_000_000))
    assert mine.temporary_ui_failure(event_ns, now) == theirs.temporary_ui_failure(event_ns, now)


# ---------------------------------------------------------------------------------------------------------------------
# card.current_native: once per step, for card's frozen CarParams only


class Wire(SimpleNamespace):
  pass


class FakeSubMaster(SimpleNamespace):
  def __getitem__(self, key):
    return self.data[key]


def test_card_validates_the_safety_wire_once_per_step():
  cp, other = ti_re(), ti_re()
  frozen_params.freeze(cp)
  wire = Wire()
  sm = FakeSubMaster(frame=7, valid={'aolSafetyWire': True}, alive={'aolSafetyWire': True},
                      seen={'aolSafetyWire': True}, logMonoTime={'aolSafetyWire': 100}, data={'aolSafetyWire': wire})
  calls = []

  def validate(sm_, CP, *, now_ns, axis_session_id=None):
    calls.append((CP, now_ns, axis_session_id))
    return object()

  with patch.object(card_module, 'runtime_current_native', side_effect=validate):
    first = card_module.current_native(sm, cp, now_ns=200, axis_session_id='axis')
    assert card_module.current_native(sm, cp, now_ns=200, axis_session_id='axis') is first
    assert len(calls) == 1
    # any other input is validated again
    for change in (lambda: setattr(sm, 'frame', 8), lambda: sm.logMonoTime.update(aolSafetyWire=101),
                   lambda: sm.valid.update(aolSafetyWire=False), lambda: sm.alive.update(aolSafetyWire=False),
                   lambda: sm.seen.update(aolSafetyWire=False), lambda: sm.data.update(aolSafetyWire=Wire())):
      change()
      card_module.current_native(sm, cp, now_ns=200, axis_session_id='axis')
      card_module.current_native(sm, cp, now_ns=200, axis_session_id='axis')
    assert len(calls) == 7
    card_module.current_native(sm, cp, now_ns=201, axis_session_id='axis')
    card_module.current_native(sm, cp, now_ns=201, axis_session_id=None)
    assert len(calls) == 9
    # a CarParams that is not card's frozen one (a test's builder) is validated on every call
    card_module.current_native(sm, other, now_ns=201, axis_session_id=None)
    card_module.current_native(sm, other, now_ns=201, axis_session_id=None)
    assert len(calls) == 11 and calls[-1][0] is other


# ---------------------------------------------------------------------------------------------------------------------
# selfdrived: source-deadline eligibility once per drive for its frozen CarParams


def test_source_deadline_eligibility_is_cached_only_for_the_frozen_carparams():
  for cp in (ti_re(), CarParams(brand='mazda', carFingerprint='MAZDA_CX5_2022', flags=int(MazdaFlags.GEN1),
                                alternativeExperience=32)):
    expected = (SelfdriveD.source_deadline_deferral_supported(SimpleNamespace(CP=cp, ford_source_deadline_supported=lambda: False)),)
    sd = SimpleNamespace(CP=cp)
    sd.ford_source_deadline_supported = lambda sd=sd: SelfdriveD.ford_source_deadline_supported(cast(SelfdriveD, sd))
    with patch.object(stock_aol, 'qualified', wraps=stock_aol.qualified) as check:
      assert (SelfdriveD.source_deadline_deferral_supported(cast(SelfdriveD, sd)),) == expected
      assert (SelfdriveD.source_deadline_deferral_supported(cast(SelfdriveD, sd)),) == expected
      assert check.call_count == 2  # not frozen: evaluated every time
      reader = cp.as_reader()
      frozen_params.freeze(reader)
      sd.CP = reader
      for _ in range(3):
        assert (SelfdriveD.source_deadline_deferral_supported(cast(SelfdriveD, sd)),) == expected
      assert check.call_count == 3  # frozen: once
    frozen_params.thaw()
  assert expected == (False,)  # the last one, param-0 GEN1 with stock longitudinal, is not a deadline owner


# ---------------------------------------------------------------------------------------------------------------------
# the integration's selfdrived savings: the wire's inventory and the pandaStates once per message, no copy of an
# unchanged intent (each against the work it replaced)

def random_wire(rng, cp):
  word = int(cp.safetyConfigs[0].safetyParam)
  slot = PandaSlot(rng.choice((0, 0, 0, 1)), rng.choice(('panda', 'panda', '')), rng.choice((23, 23, 23, 0)),
                   rng.choice((word, word, word, 0)), rng.choice((32, 32, 32, 0)), rng.random() < 0.7,
                   rng.random() < 0.1, rng.random() < 0.1, rng.choice((0, 0, 0, 1, 1 << 2, 1 << 30)))
  return SafetyState(1, True, 100, 200, 23, word, rng.random() < 0.5, rng.random() < 0.5, rng.random() < 0.5,
                     rng.random() < 0.5, rng.choice(('panda', 'panda', 'other')), 'axis', rng.choice((0, 0, 50)),
                     rng.choice(((slot,), (slot,), (slot,), (), (slot, slot))))


@pytest.mark.parametrize('seed', range(4))
def test_inventory_match_is_reused_only_for_the_same_wire_and_the_frozen_carparams(seed):
  from openpilot.starpilot.aol import runtime
  rng = random.Random(seed)
  cp = ti_re()
  wires = [random_wire(rng, cp) for _ in range(60)]
  expected = [runtime._native_inventory_matches_cp(w, cp) for w in wires]
  assert any(expected) and not all(expected)
  with patch.object(runtime, '_native_inventory_matches_cp', wraps=runtime._native_inventory_matches_cp) as check:
    assert [runtime.native_inventory_matches_cp(w, cp) for w in wires for _ in range(3)] == [e for e in expected for _ in range(3)]
    assert check.call_count == 180  # not frozen: every call
    frozen_params.freeze(cp)
    assert [runtime.native_inventory_matches_cp(w, cp) for w in wires for _ in range(3)] == [e for e in expected for _ in range(3)]
    assert check.call_count == 240  # frozen: once per wire object
    twin = SafetyState(**{f: getattr(wires[-1], f) for f in SafetyState.__dataclass_fields__})
    runtime.native_inventory_matches_cp(twin, cp)
    assert check.call_count == 241  # an equal but other object is checked
    frozen_params.freeze(cp)  # a re-freeze (new bytes): checked again
    runtime.native_inventory_matches_cp(twin, cp)
    assert check.call_count == 242
    other = ti_re()
    for _ in range(2):
      runtime.native_inventory_matches_cp(twin, other)
    assert check.call_count == 244


def panda_states(rng, cp):
  msg = log.Event.new_message()
  pandas = msg.init('pandaStates', 1)
  word = int(cp.safetyConfigs[0].safetyParam)
  for p in pandas:
    p.safetyModel = rng.choice(('mazda', 'mazda', 'mazda', 'noOutput'))
    p.safetyParam = rng.choice((word, word, word, 0))
    p.alternativeExperience = rng.choice((32, 32, 32, 0))
    p.safetyRxChecksInvalid = rng.random() < 0.1
    p.heartbeatLost = rng.random() < 0.1
    p.controlsAllowed = rng.random() < 0.6
    if rng.random() < 0.1:
      p.faults = ['interruptRateCan1']
  return msg.as_reader().pandaStates


@pytest.mark.parametrize('seed', range(4))
def test_transport_panda_scans_are_reused_only_for_the_same_messages_and_the_frozen_carparams(seed):
  from openpilot.starpilot.aol import transport_pause
  from openpilot.starpilot.aol.panda_faults import blocking_fault_list, blocking_fault_mask
  rng = random.Random(seed)
  cp = ti_re()

  def inventory_blocked(native, require_longitudinal):  # the expression the helper replaced
    return any(p.safetyRxChecksInvalid or p.heartbeatLost or blocking_fault_mask(p.faults, cp) or
               (require_longitudinal and native.requestedLongitudinal and str(config.safetyModel) not in ('silent', 'noOutput') and
                not p.controlsAllowed)
               for p, config in zip(native.pandaInventory, cp.safetyConfigs, strict=True))

  def pandas_configured(pandas, native, require_longitudinal):
    return all(int(p.safetyModel.raw) == int(c.safetyModel.raw) and p.safetyParam == c.safetyParam and
      p.alternativeExperience == cp.alternativeExperience and not p.safetyRxChecksInvalid and
      not p.heartbeatLost and not blocking_fault_list(p.faults, cp) and
      (not require_longitudinal or not native.requestedLongitudinal or str(c.safetyModel) in ('silent', 'noOutput') or p.controlsAllowed)
      for p, c in zip(pandas, cp.safetyConfigs, strict=True))

  wires = [w for w in (random_wire(rng, cp) for _ in range(80)) if len(w.pandaInventory) == 1]
  readers = [panda_states(rng, cp) for _ in range(40)]
  for frozen in (False, True):
    if frozen:
      frozen_params.freeze(cp)
    for _ in range(3):  # three frames with the same messages, in an order that alternates the keys
      for native in wires:
        for require in (True, False, True):
          assert transport_pause._inventory_blocked(native, cp, require) == inventory_blocked(native, require)
      for pandas, native in zip(readers, wires, strict=False):
        for require in (True, False):
          assert transport_pause._pandas_configured(pandas, cp, native, require) == pandas_configured(pandas, native, require)
  # only a decoded wire, a received (reader) pandaStates and the frozen CarParams are reused
  assert transport_pause._inventory_scans and transport_pause._panda_scans
  builder = log.Event.new_message().init('pandaStates', 1)
  transport_pause._panda_scans.clear()
  transport_pause._pandas_configured(builder, cp, wires[0], True)
  assert not transport_pause._panda_scans


def test_an_unchanged_intent_merge_is_the_intent_itself():
  import itertools
  from dataclasses import replace
  from openpilot.starpilot.aol.intent_companion import restricted_by
  fields = ('allowedLatch', 'pauseLateral', 'pauseLongitudinal', 'lateralArmed', 'optionalSetRelease')
  for a, b in itertools.product(itertools.product((False, True), repeat=5), repeat=2):
    intent = IntentState('card', 1, 1, 1, 2, *a[:3], True, *a[3:])
    latest = IntentState('card', 2, 2, 2, 3, *b[:3], True, *b[3:])
    merged = replace(intent, allowedLatch=intent.allowedLatch and latest.allowedLatch,
                     pauseLateral=intent.pauseLateral or latest.pauseLateral,
                     pauseLongitudinal=intent.pauseLongitudinal or latest.pauseLongitudinal,
                     lateralArmed=intent.lateralArmed and latest.lateralArmed,
                     optionalSetRelease=intent.optionalSetRelease and latest.optionalSetRelease)
    result = restricted_by(intent, latest)
    assert result == merged and all(getattr(result, f) is getattr(merged, f) for f in fields)
    assert (result is intent) == (merged == intent)
