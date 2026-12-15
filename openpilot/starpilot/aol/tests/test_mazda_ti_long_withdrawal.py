"""Mazda Torque Interceptor + radar emulation (safety param 265): card keeps the AOL latch through a physical
longitudinal withdrawal. The panda drops LONG on the PEDALS frame (brake, CANCEL, the PCM's own cruise drop) and pandad
reports that before carState has parsed the frame: the wire asks for LAT+LONG with only LAT allowed while carState shows
no pedal yet (variant A), or a newer pandaStates without controls_allowed arrives while the visible wire still allows
both (variant B). Route 45 lost the latch this way on plain brakes (06:31:00.868, 06:32:08.469, 06:40:10.804).

Genuine faults still reset, the stock GEN1 (param 0) keeps its old behaviour, and only LAT intent is kept: output still
needs the panda's grant and selfdrived's own per-step proof."""
import pytest

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.stock_aol import stock_qualified, ti_re_qualified
from opendbc.car.mazda.values import CAR
from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.starpilot.aol.intent import AolSettings
from openpilot.starpilot.aol.transport_pause import TransportPauseFeedback
from openpilot.starpilot.aol.wire import PandaSlot, SafetyState, encode_safety
from openpilot.starpilot.car.mazda.aol import long_withdrawal_context, long_withdrawal_owner, long_withdrawal_shown
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent

EventName = log.OnroadEvent.EventName
GearShifter = structs.CarState.GearShifter
ButtonType = structs.CarState.ButtonEvent.Type
NOW = 10_000_000_000
STEP = 10_000_000
PRODUCER, SESSION, SERIAL = 'mazda-card', 'mazda-axis', 'mazda-panda'
INTERRUPT_RATE_CAN1 = 1 << 3  # a blocking panda fault (every fault bit blocks for Mazda)


def mazda_cp(*, ti_re=True):
  """CarInterface.get_params for the CX-9 with the fork's three switches (Torque Interceptor, radar emulation, hybrid
  long) as the car runs it, or all off for an unmodified GEN1; card marks AOL with alternativeExperience 32."""
  with OpenpilotPrefix():
    params = Params()
    for key in ('TorqueInterceptorEnabled', 'RadarEmulationEnabled', 'MazdaHybridLong'):
      params.put_bool(key, ti_re, block=True)
    cp = CarInterface.get_params(CAR.MAZDA_CX9_2021, gen_empty_fingerprint(), [], False, False, False)
  cp.fingerprintSource = structs.CarParams.FingerprintSource.fw
  cp.alternativeExperience = 32
  assert (ti_re_qualified if ti_re else stock_qualified)(cp, marked_only=True)
  assert cp.safetyConfigs[0].safetyParam == (265 if ti_re else 0)
  assert long_withdrawal_owner(cp) == ti_re
  return cp


class Peers:
  """The peer messages card's SubMaster holds at one card step."""
  def __init__(self, messages):
    self.messages = {m.which(): m for m in messages}
    self.logMonoTime = {n: int(m.logMonoTime) for n, m in self.messages.items()}
    self.seen = dict.fromkeys(self.messages, True)
    self.valid = dict(self.seen)
    self.alive = dict(self.seen)

  def __getitem__(self, name):
    return getattr(self.messages[name], name)


def frame(cp, now, sequence, *, lat=True, long=True, desired_long=None, req=(True, True), ok=(True, True),
          inventory_ca=True, panda_ca=True, newer_panda=False, events=(), serial=SERIAL, rx_invalid=False,
          heartbeat_lost=False, relay=False, blocking=False, wire_age_ns=4_000_000, fault_reason='none',
          acknowledged=True, axis_ns=None, events_ns=None):
  """card's view at `now`: selfdrived's axis from 1 ms earlier (its source 3 ms before that), pandad's latest wire
  (10 Hz block stamped 4 ms ago) and pandaStates (that block's, or a newer one from the next block: variant B)."""
  cfg = cp.safetyConfigs[0]
  model, param, experience = int(cfg.safetyModel.raw), int(cfg.safetyParam), int(cp.alternativeExperience)
  wire_ns, axis_ns = now - wire_age_ns, now - 1_000_000 if axis_ns is None else axis_ns
  panda_ns = now - 500_000 if newer_panda else wire_ns
  fault_bits = (1 if relay else 0) | (INTERRUPT_RATE_CAN1 if blocking else 0)
  slot = PandaSlot(0, serial, model, param, experience, inventory_ca, rx_invalid, heartbeat_lost, fault_bits)
  native = SafetyState(1, True, wire_ns, wire_ns + 200_000_000, model, param, ok[0], ok[1], req[0], req[1], serial, SESSION,
                       sourcePandaStatesMonoTime=wire_ns, pandaInventory=(slot,))
  wire = messaging.new_message('aolSafetyWire', 0, valid=True, logMonoTime=wire_ns)
  wire.aolSafetyWire = encode_safety(native)
  axis = messaging.new_message('aolAxisState', valid=True, logMonoTime=axis_ns)
  a = axis.aolAxisState
  a.sessionId = a.faultSessionId = SESSION
  a.sequence, a.qualified, a.faultReason = sequence, True, fault_reason
  a.observedMonoTime, a.sourceCarStateMonoTime, a.validUntilMonoTime = axis_ns, axis_ns - 3_000_000, axis_ns + 30_000_000
  a.intentProducerSessionId, a.intentIntegrityEpoch = PRODUCER, 1
  events_ns = axis_ns if events_ns is None else events_ns
  a.faultEventMonoTime = events_ns
  a.desiredLateral = a.lateralActive = lat
  a.desiredLongitudinal = long if desired_long is None else desired_long
  a.longitudinalActive = long
  a.nativeAcknowledged = acknowledged
  a.mode = 'combined' if lat and long else 'lateralOnly' if lat else 'longitudinalOnly' if long else 'off'
  pandas = messaging.new_message('pandaStates', 1, valid=True, logMonoTime=panda_ns)
  p = pandas.pandaStates[0]
  p.safetyModel, p.safetyParam, p.alternativeExperience = cfg.safetyModel, cfg.safetyParam, cp.alternativeExperience
  p.controlsAllowed, p.safetyRxChecksInvalid, p.heartbeatLost = panda_ca, rx_invalid, heartbeat_lost
  p.faults = (['relayMalfunction'] if relay else []) + (['interruptRateCan1'] if blocking else [])
  return Peers([wire.as_reader(), axis.as_reader(), pandas.as_reader(), onroad_events(events_ns, events)])


def onroad_events(stamp, names, extra=None):
  """selfdrived's onroadEvents with each event's real flags (events.py), plus one hand-flagged (name, flag) event."""
  built = Events()
  for name in names:
    built.add(name)
  events = built.to_msg()
  if extra is not None:
    event = log.OnroadEvent.new_message()
    event.name = extra[0]
    setattr(event, extra[1], True)
    events.append(event)
  message = messaging.new_message('onroadEvents', len(events), valid=True, logMonoTime=stamp)
  message.onroadEvents = events
  return message.as_reader()


def car_state(**kwargs):
  cs = structs.CarState(canValid=True, vEgo=26., gearShifter=GearShifter.drive)
  cs.cruiseState.available = cs.cruiseState.enabled = True
  for key, value in kwargs.items():
    if key == 'cruise_enabled':
      cs.cruiseState.enabled = value
    elif key == 'main':
      cs.cruiseState.available = value
    elif key == 'cancel':
      cs.buttonEvents = [structs.CarState.ButtonEvent(type=ButtonType.cancel, pressed=value)]
    else:
      setattr(cs, key, value)
  return cs


def engaged(cp):
  """Combined engagement (LAT+LONG granted, controls_allowed) observed once: the feedback's lateral baseline."""
  feedback = TransportPauseFeedback(cp)
  assert not feedback.observe(frame(cp, NOW, 1), cp, car_state(), NOW, latched=True, intent_producer_session=PRODUCER)
  assert feedback.lateral_baseline_ns == NOW and feedback.availability_producer == PRODUCER
  assert feedback.lateral_inventory == (SERIAL, (SERIAL,)) and not feedback.failed
  return feedback


def armed_intent(cp):
  """The card intent after a MAIN off->on press: latched, as on the drive."""
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
  for tick, main in enumerate((False, False, True)):
    intent.update(car_state(main=main, cruise_enabled=False).as_reader(), fault_active=None, now_ns=NOW - (5 - tick) * STEP)
  assert intent.allowed_latch and intent.physical_arm_ns == NOW - 3 * STEP
  return intent


def withdrawal_kwargs(variant):
  if variant == 'A':  # 46--2 shape: req 11 / allowed 10; both CA readings stale or already 0
    return {'req': (True, True), 'ok': (True, False)}
  return {'req': (True, True), 'ok': (True, True), 'newer_panda': True, 'panda_ca': False}  # B: newer pandaStates CA=0


VARIANT_A = [  # carState: nothing yet, then each confirmation; with or without selfdrived's matching event
  ({}, (), True, True), ({}, (), False, False),
  ({'brakePressed': True}, (EventName.pedalPressed,), False, False),
  ({'cruise_enabled': False}, (EventName.pcmDisable,), True, False),
  ({'cancel': True}, (EventName.buttonCancel,), True, True),
  ({'cancel': False}, (), False, False),
]


@pytest.mark.parametrize('cs_kwargs, events, inventory_ca, panda_ca', VARIANT_A)
def test_variant_a_native_long_denial_keeps_the_latch(cs_kwargs, events, inventory_ca, panda_ca):
  cp = mazda_cp()
  feedback, intent = engaged(cp), armed_intent(cp)
  cs = car_state(**cs_kwargs)
  sm = frame(cp, NOW + STEP, 2, events=events, inventory_ca=inventory_ca, panda_ca=panda_ca, **withdrawal_kwargs('A'))
  reset = feedback.observe(sm, cp, cs, NOW + STEP, latched=intent.allowed_latch, intent_producer_session=PRODUCER,
                           main_arm_ns=intent.physical_arm_ns)
  assert not reset and not feedback.failed
  assert feedback.lateral_native_ns == NOW + STEP - 4_000_000  # the withdrawn wire is now the LAT reference
  intent.update(cs.as_reader(), fault_active=None, now_ns=NOW + STEP, standard_enabled=True)
  assert intent.allowed_latch


@pytest.mark.parametrize('cs_kwargs, events', [
  ({'brakePressed': True}, ()), ({'brakePressed': True}, (EventName.pedalPressed,)),
  ({'cruise_enabled': False}, (EventName.pcmDisable,)), ({'cancel': True}, (EventName.buttonCancel,)),
  ({'cancel': True, 'cruise_enabled': False}, (EventName.buttonCancel, EventName.pcmDisable)),
])
def test_variant_b_newer_panda_state_with_physical_withdrawal_keeps_the_latch(cs_kwargs, events):
  cp = mazda_cp()
  feedback, intent = engaged(cp), armed_intent(cp)
  cs = car_state(**cs_kwargs)
  sm = frame(cp, NOW + STEP, 2, events=events, **withdrawal_kwargs('B'))
  assert not feedback.observe(sm, cp, cs, NOW + STEP, latched=True, intent_producer_session=PRODUCER)
  assert not feedback.failed
  intent.update(cs.as_reader(), fault_active=None, now_ns=NOW + STEP, standard_enabled=True)
  assert intent.allowed_latch


def test_variant_b_needs_carstate_to_show_the_withdrawal():
  # A newer pandaStates without controls_allowed and nothing physical in carState is not a withdrawal; neither is a
  # brake with the gas also pressed (the patch as replayed keeps the existing `not gasPressed` conjunct).
  cp = mazda_cp()
  feedback = engaged(cp)
  assert feedback.observe(frame(cp, NOW + STEP, 2, **withdrawal_kwargs('B')), cp, car_state(), NOW + STEP,
                          latched=True, intent_producer_session=PRODUCER)
  feedback = engaged(cp)
  assert feedback.observe(frame(cp, NOW + STEP, 2, **withdrawal_kwargs('B')), cp, car_state(brakePressed=True, gasPressed=True),
                          NOW + STEP, latched=True, intent_producer_session=PRODUCER)


def test_withdrawal_then_lateral_only_continues_on_later_wires():
  # The following steps: selfdrived drops LONG, pandad stops asking for it; LAT stays granted by the panda's token.
  cp = mazda_cp()
  feedback = engaged(cp)
  cs = car_state(brakePressed=True, cruise_enabled=False)
  steps = [(NOW + STEP, frame(cp, NOW + STEP, 2, events=(EventName.pedalPressed,), **withdrawal_kwargs('A'))),
           (NOW + 2 * STEP, frame(cp, NOW + 2 * STEP, 3, long=False, desired_long=False,
                                  events=(EventName.pedalPressed, EventName.pcmDisable), **withdrawal_kwargs('A'))),
           (NOW + 12 * STEP, frame(cp, NOW + 12 * STEP, 4, long=False, desired_long=False, req=(True, False),
                                   ok=(True, False), inventory_ca=False, panda_ca=False))]
  for index, (now, sm) in enumerate(steps):
    assert not feedback.observe(sm, cp, cs, now, latched=True, intent_producer_session=PRODUCER), index
    assert not feedback.failed


GENUINE = {
  'lat_denied': ({}, {'ok': (False, False)}),  # MAIN off, a brake at a standstill (no motion for the token), R
  'native_rx_invalid': ({}, {'rx_invalid': True}),
  'heartbeat_lost': ({}, {'heartbeat_lost': True}),
  'relay_malfunction': ({}, {'relay': True}),
  'blocking_fault': ({}, {'blocking': True}),
  'serial_change': ({}, {'serial': 'other-panda'}),
  'stale_wire': ({}, {'wire_age_ns': 201_000_000}),
  'gear_reverse': ({'gearShifter': GearShifter.reverse}, {}),
  'gear_neutral': ({'gearShifter': GearShifter.neutral}, {}),
  'main_off': ({'main': False}, {}),
  'door_open': ({'doorOpen': True}, {}),
  'belt': ({'seatbeltUnlatched': True}, {}),
  'controls_mismatch': ({}, {'events': (EventName.controlsMismatch,)}),
  'door_event': ({}, {'events': (EventName.doorOpen,)}),
  'can_invalid': ({'canValid': False}, {}),
  'can_timeout': ({'canTimeout': True}, {}),
  'steer_fault_temporary': ({'steerFaultTemporary': True}, {}),
  'steer_fault_permanent': ({'steerFaultPermanent': True}, {}),
  'acc_fault': ({'accFaulted': True}, {}),
  'critical_axis': ({}, {'fault_reason': 'critical'}),
}


@pytest.mark.parametrize('variant', ('A', 'B'))
@pytest.mark.parametrize('fault', sorted(GENUINE))
def test_genuine_faults_still_reset(fault, variant):
  cp = mazda_cp()
  feedback, intent = engaged(cp), armed_intent(cp)
  cs_kwargs, frame_kwargs = GENUINE[fault]
  cs = car_state(brakePressed=True, **cs_kwargs)  # even with the brake in carState
  kwargs = {**withdrawal_kwargs(variant), **frame_kwargs}
  if variant == 'A' and fault in ('native_rx_invalid', 'heartbeat_lost', 'relay_malfunction', 'blocking_fault'):
    kwargs['panda_ca'] = False  # CA=0 together with the fault: still not a withdrawal
  sm = frame(cp, NOW + STEP, 2, **kwargs)
  assert feedback.observe(sm, cp, cs, NOW + STEP, latched=True, intent_producer_session=PRODUCER,
                          main_arm_ns=intent.physical_arm_ns)
  intent.update(cs.as_reader(), fault_active=True, now_ns=NOW + STEP, standard_enabled=True)
  assert not intent.allowed_latch


@pytest.mark.parametrize('cs_kwargs', [{'doorOpen': True}, {'seatbeltUnlatched': True}, {'main': False},
                                       {'gearShifter': GearShifter.reverse}])
def test_variant_a_outside_the_context_resets_before_selfdrived_reports_it(cs_kwargs):
  # The race with nothing physical in carState yet (no event either): only MAIN on, D, doors and belt closed count.
  cp = mazda_cp()
  feedback = engaged(cp)
  sm = frame(cp, NOW + STEP, 2, **withdrawal_kwargs('A'))
  assert feedback.observe(sm, cp, car_state(**cs_kwargs), NOW + STEP, latched=True, intent_producer_session=PRODUCER)


@pytest.mark.parametrize('cs_kwargs, inside', [({'main': False}, False), ({'gearShifter': GearShifter.reverse}, False),
                                              ({'doorOpen': True}, False), ({'seatbeltUnlatched': True}, False), ({}, True)])
def test_context_is_main_on_drive_doors_and_belt(cs_kwargs, inside):
  cp = mazda_cp()
  cs = car_state(brakePressed=True, **cs_kwargs)
  assert long_withdrawal_context(cp, cs) is inside
  assert long_withdrawal_shown(cp, cs, frame(cp, NOW, 1)['aolAxisState'])


@pytest.mark.parametrize('cs_kwargs, axis_kwargs, shown', [
  ({}, {}, False), ({'brakePressed': True}, {}, True), ({'cruise_enabled': False}, {}, True), ({'cancel': True}, {}, True),
  ({'cancel': False}, {}, True), ({'gasPressed': True}, {}, False), ({}, {'long': False, 'desired_long': False}, True),
  ({}, {'long': False, 'desired_long': True}, False),  # LONG still desired: not yet dropped by selfdrived
])
def test_withdrawal_shown(cs_kwargs, axis_kwargs, shown):
  cp = mazda_cp()
  assert long_withdrawal_shown(cp, car_state(**cs_kwargs), frame(cp, NOW, 1, **axis_kwargs)['aolAxisState']) is shown


def test_main_off_clears_the_mazda_latch_whatever_the_feedback():
  cp = mazda_cp()
  intent = armed_intent(cp)
  intent.update(car_state(main=False, cruise_enabled=False).as_reader(), fault_active=None, now_ns=NOW + STEP)
  assert not intent.allowed_latch


@pytest.mark.parametrize('kind', ('immediateDisable', 'softDisable'))
@pytest.mark.parametrize('name', ('controlsMismatch', 'commIssue', 'doorOpen', 'canError', 'steerTempUnavailable'))
def test_no_immediate_or_soft_disable_event_is_exempted(name, kind):
  cp = mazda_cp()
  feedback = engaged(cp)
  sm = frame(cp, NOW + STEP, 2, events=(EventName.pedalPressed,), **withdrawal_kwargs('A'))
  sm.messages['onroadEvents'] = onroad_events(sm.logMonoTime['onroadEvents'], (EventName.pedalPressed,), (name, kind))
  axis = sm['aolAxisState']
  assert feedback._native_long_withdrawal_lateral_current(sm, cp, car_state(brakePressed=True), axis, NOW + STEP,
                                                         latched=True, producer=PRODUCER) is None


def test_other_user_disable_events_are_not_exempted():
  cp = mazda_cp()
  feedback = engaged(cp)
  for name in (EventName.wrongCarMode, EventName.reverseGear, EventName.steerDisengage):
    sm = frame(cp, NOW + STEP, 2, events=(name,), **withdrawal_kwargs('A'))
    assert feedback._native_long_withdrawal_lateral_current(sm, cp, car_state(brakePressed=True), sm['aolAxisState'],
                                                           NOW + STEP, latched=True, producer=PRODUCER) is None, name


def test_param_0_mazda_is_unchanged():
  # The stock GEN1 has no openpilot longitudinal: the TI_RE exemption never applies and the old reset stands.
  cp = mazda_cp(ti_re=False)
  assert not long_withdrawal_context(cp, car_state(brakePressed=True))
  feedback = engaged(cp)
  sm = frame(cp, NOW + STEP, 2, **withdrawal_kwargs('A'))
  assert feedback._native_long_withdrawal_lateral_current(sm, cp, car_state(), sm['aolAxisState'], NOW + STEP,
                                                         latched=True, producer=PRODUCER) is None
  assert feedback.observe(sm, cp, car_state(), NOW + STEP, latched=True, intent_producer_session=PRODUCER)


def test_unarmed_card_keeps_no_intent():
  cp = mazda_cp()
  feedback = engaged(cp)
  sm = frame(cp, NOW + STEP, 2, **withdrawal_kwargs('A'))
  assert feedback._native_long_withdrawal_lateral_current(sm, cp, car_state(), sm['aolAxisState'], NOW + STEP,
                                                         latched=False, producer=PRODUCER) is None
  assert feedback._native_long_withdrawal_lateral_current(sm, cp, car_state(), sm['aolAxisState'], NOW + STEP,
                                                         latched=True, producer='other-card') is None
