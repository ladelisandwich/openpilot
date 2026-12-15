"""Mazda Torque Interceptor + radar emulation (safety param 265): a cruise MAIN off->on press arms the AOL latch, and the
idle axis selfdrived published while MAIN was still off cannot reject it during the following axis lifetime (30 ms).
Route 41--8 06:34:42.667: the press armed for one card step and card reset it at .677 on that older axis. GM has the
same rule (car/gm/aol.py prior_main_off_intent_current); param 0 and other brands are unchanged."""
import pytest

from opendbc.car import structs
from openpilot.starpilot.aol.runtime import AXIS_MAX_AGE_NS
from openpilot.starpilot.aol.tests.test_mazda_ti_long_withdrawal import EventName, NOW, PRODUCER, STEP, car_state, frame, mazda_cp
from openpilot.starpilot.aol.intent import AolSettings
from openpilot.starpilot.aol.transport_pause import TransportPauseFeedback
from openpilot.starpilot.car.mazda.aol import prior_main_off_intent_current
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent

IDLE = {'lat': False, 'long': False, 'req': (False, False), 'ok': (False, False), 'inventory_ca': False, 'panda_ca': False}
ARM = NOW + 5 * STEP  # the carState sample in which card saw MAIN come on


def main_off_then_on(cp):
  """MAIN on and idle (not armed), then MAIN off for a few steps, then on again at ARM: card's feedback and intent as
  they stand right after the press, and the idle unacknowledged axis selfdrived published just before it."""
  feedback = TransportPauseFeedback(cp)
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
  steps = [(NOW, True), (NOW + STEP, False), (NOW + 2 * STEP, False), (NOW + 3 * STEP, False), (NOW + 4 * STEP, False)]
  for sequence, (now, main) in enumerate(steps, start=1):
    events = () if main else (EventName.wrongCarMode,)
    sm = frame(cp, now, sequence, events=events, acknowledged=main, **IDLE)
    cs = car_state(main=main, cruise_enabled=False)
    assert not feedback.observe(sm, cp, cs, now, latched=intent.allowed_latch, intent_producer_session=PRODUCER,
                                main_arm_ns=intent.physical_arm_ns)
    intent.update(cs.as_reader(), fault_active=None, now_ns=now)
    assert not intent.allowed_latch
  cs = car_state(cruise_enabled=False)
  sm = frame(cp, ARM, 6, events=(EventName.wrongCarMode,), acknowledged=False, **IDLE)
  assert not feedback.observe(sm, cp, cs, ARM, latched=intent.allowed_latch, intent_producer_session=PRODUCER,
                              main_arm_ns=intent.physical_arm_ns)
  intent.update(cs.as_reader(), fault_active=None, now_ns=ARM)
  assert intent.allowed_latch and intent.physical_arm_ns == ARM
  return feedback, intent


def older_axis(cp, now, *, sequence=6, events=(EventName.wrongCarMode,), axis_ns=ARM - 1_000_000, **kwargs):
  """selfdrived's last step before it read the armed intent: idle, MAIN-off era, not acknowledging the latch."""
  return frame(cp, now, sequence, events=events, acknowledged=False, axis_ns=axis_ns, **{**IDLE, **kwargs})


def observe(feedback, intent, cp, sm, cs, now):
  return feedback.observe(sm, cp, cs, now, latched=intent.allowed_latch, intent_producer_session=PRODUCER,
                          main_arm_ns=intent.physical_arm_ns)


LOGGED = (EventName.wrongCarMode, EventName.gasPressedOverride, EventName.pcmDisable)  # 41--8, published .299


@pytest.mark.parametrize('events, events_ns', [
  (LOGGED, ARM - 368_000_000),  # the drive: the last onroadEvents (MAIN off era) 368 ms before the press, gas held
  ((EventName.wrongCarMode,), ARM - 1_000_000),
  ((EventName.pcmDisable,), ARM - 1_000_000),  # with pcmDisable or nothing, Dom's idle baseline already keeps it
  ((), ARM - 1_000_000),
])
def test_older_idle_axis_inside_the_axis_lifetime_keeps_the_arm(events, events_ns):
  cp = mazda_cp()
  feedback, intent = main_off_then_on(cp)
  cs = car_state(cruise_enabled=False, gasPressed=True)
  sm = older_axis(cp, ARM + STEP, events=events, events_ns=events_ns)
  assert prior_main_off_intent_current(feedback, sm, cp, cs, sm['aolAxisState'], ARM + STEP, latched=True,
                                       main_arm_ns=ARM, producer=PRODUCER)
  assert not observe(feedback, intent, cp, sm, cs, ARM + STEP)
  intent.update(cs.as_reader(), fault_active=None, now_ns=ARM + STEP)
  assert intent.allowed_latch
  # selfdrived's next step reads the armed intent and asks for LAT; card carries on under the ordinary rules
  fresh = frame(cp, ARM + 2 * STEP, 7, lat=True, long=False, req=(True, False), ok=(True, False), inventory_ca=False,
                panda_ca=False)
  assert not observe(feedback, intent, cp, fresh, cs, ARM + 2 * STEP)


def test_the_same_axis_resets_without_an_arm_on_record():
  # Today's behaviour, kept for every other case: an unacknowledged idle axis while latched is not a baseline.
  cp = mazda_cp()
  feedback, intent = main_off_then_on(cp)
  intent.physical_arm_ns = 0
  assert observe(feedback, intent, cp, older_axis(cp, ARM + STEP), car_state(cruise_enabled=False), ARM + STEP)


def test_after_the_axis_lifetime_the_ordinary_rules_apply():
  cp = mazda_cp()
  feedback, intent = main_off_then_on(cp)
  now = ARM + AXIS_MAX_AGE_NS + STEP
  # a newer idle axis that still does not acknowledge the arm, past the window: reset as today
  sm = older_axis(cp, now, sequence=7, axis_ns=now - 1_000_000)
  assert not prior_main_off_intent_current(feedback, sm, cp, car_state(cruise_enabled=False), sm['aolAxisState'], now,
                                           latched=True, main_arm_ns=ARM, producer=PRODUCER)
  assert observe(feedback, intent, cp, sm, car_state(cruise_enabled=False), now)


REJECTED = {
  'cancel_button': ({'cancel': True}, {}),
  'cancel_release': ({'cancel': False}, {}),
  'main_off': ({'main': False}, {}),
  'reverse': ({'gearShifter': structs.CarState.GearShifter.reverse}, {}),
  'door': ({'doorOpen': True}, {}),
  'can_invalid': ({'canValid': False}, {}),
  'steer_fault': ({'steerFaultTemporary': True}, {}),
  'acc_fault': ({'accFaulted': True}, {}),
  'cancel_event': ({}, {'events': (EventName.buttonCancel,)}),
  'brake_event_without_brake': ({}, {'events': (EventName.pedalPressed,)}),
  'pcm_disable_with_cruise_on': ({'cruise_enabled': True}, {'events': (EventName.pcmDisable,)}),
  'mismatch_event': ({}, {'events': (EventName.controlsMismatch,)}),
  'critical_axis': ({}, {'fault_reason': 'critical'}),
  'axis_not_idle': ({}, {'lat': True}),
  'axis_after_arm': ({}, {'axis_ns': ARM + 5_000_000, 'events': (), 'events_ns': ARM - 1_000_000}),  # source only
  'native_request': ({}, {'req': (True, False)}),
  'native_rx_invalid': ({}, {'rx_invalid': True}),
  'native_relay': ({}, {'relay': True}),
}


@pytest.mark.parametrize('case', sorted(REJECTED))
def test_rule_never_keeps_an_arm_after_cancel_main_off_or_a_fault(case):
  cp = mazda_cp()
  feedback, intent = main_off_then_on(cp)
  cs_kwargs, frame_kwargs = REJECTED[case]
  cs = car_state(**{'cruise_enabled': False, **cs_kwargs})
  sm = older_axis(cp, ARM + STEP, **frame_kwargs)
  assert not prior_main_off_intent_current(feedback, sm, cp, cs, sm['aolAxisState'], ARM + STEP, latched=True,
                                           main_arm_ns=ARM, producer=PRODUCER)


@pytest.mark.parametrize('cs_kwargs, events', [
  ({'cancel': True}, (EventName.wrongCarMode,)),
  ({}, (EventName.wrongCarMode, EventName.buttonCancel)),
  ({'main': False}, (EventName.wrongCarMode,)),
  ({'steerFaultTemporary': True}, (EventName.wrongCarMode,)),
  ({}, (EventName.wrongCarMode, EventName.controlsMismatch)),
])
def test_cancel_main_off_or_a_fault_inside_the_window_still_resets(cs_kwargs, events):
  # The MAIN-off era event that the rule accepts (wrongCarMode, older than the arm), plus a CANCEL, MAIN off again or
  # a fault inside the 30 ms: card resets as it does today.
  cp = mazda_cp()
  feedback, intent = main_off_then_on(cp)
  cs = car_state(**{'cruise_enabled': False, **cs_kwargs})
  assert observe(feedback, intent, cp, older_axis(cp, ARM + STEP, events=events, events_ns=ARM - 1_000_000), cs, ARM + STEP)


def test_brake_and_wrong_car_mode_events_need_their_physical_cause():
  cp = mazda_cp()
  feedback, _ = main_off_then_on(cp)
  sm = older_axis(cp, ARM + STEP, events=(EventName.pedalPressed,))
  assert prior_main_off_intent_current(feedback, sm, cp, car_state(cruise_enabled=False, brakePressed=True),
                                       sm['aolAxisState'], ARM + STEP, latched=True, main_arm_ns=ARM, producer=PRODUCER)
  sm = older_axis(cp, ARM + STEP, events=(EventName.wrongCarMode,), axis_ns=ARM + 1)  # an event from after the arm
  assert not prior_main_off_intent_current(feedback, sm, cp, car_state(cruise_enabled=False), sm['aolAxisState'],
                                           ARM + 2 * STEP, latched=True, main_arm_ns=ARM, producer=PRODUCER)


def test_feedback_state_and_producer_must_be_clean():
  cp = mazda_cp()
  for field, value in (('failed', True), ('paused', True), ('pending_event', 1), ('retention_started_ns', 1),
                       ('source_retention_started_ns', 1), ('longitudinal_cancel_ns', 1), ('signature', None)):
    feedback, _ = main_off_then_on(cp)
    setattr(feedback, field, value)
    sm = older_axis(cp, ARM + STEP)
    assert not prior_main_off_intent_current(feedback, sm, cp, car_state(cruise_enabled=False), sm['aolAxisState'],
                                             ARM + STEP, latched=True, main_arm_ns=ARM, producer=PRODUCER), field
  feedback, _ = main_off_then_on(cp)
  sm = older_axis(cp, ARM + STEP)
  for latched, producer, arm in ((False, PRODUCER, ARM), (True, 'other-card', ARM), (True, PRODUCER, 0),
                                 (True, PRODUCER, ARM + 2 * STEP)):
    assert not prior_main_off_intent_current(feedback, sm, cp, car_state(cruise_enabled=False), sm['aolAxisState'],
                                             ARM + STEP, latched=latched, main_arm_ns=arm, producer=producer)


def test_param_0_mazda_is_unchanged():
  cp = mazda_cp(ti_re=False)
  feedback, intent = main_off_then_on(cp)
  sm = older_axis(cp, ARM + STEP)
  assert not prior_main_off_intent_current(feedback, sm, cp, car_state(cruise_enabled=False), sm['aolAxisState'],
                                           ARM + STEP, latched=True, main_arm_ns=ARM, producer=PRODUCER)
  assert observe(feedback, intent, cp, sm, car_state(cruise_enabled=False), ARM + STEP)
