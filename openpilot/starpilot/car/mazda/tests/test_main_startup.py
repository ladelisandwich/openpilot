from dataclasses import replace

import pytest
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR
from openpilot.starpilot.aol.intent import AolSettings
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent


@pytest.mark.parametrize('identity', (CAR.MAZDA_CX5_2022, CAR.MAZDA_CX9_2021))
@pytest.mark.parametrize('blocker', ('disabled', 'main_toggle', 'lkas_toggle', 'active', 'permanent', 'fault'))
def test_startup_main_never_overrides_saved_off_or_disarming_fault(identity, blocker):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], False, False, False)
  settings = AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0))
  if blocker == 'disabled':
    settings = replace(settings, enabled=False)
  elif blocker == 'main_toggle':
    settings = replace(settings, main_action=9)
  elif blocker == 'lkas_toggle':
    settings = replace(settings, lkas_action=9)
  intent = MazdaStockCardIntent(cp, settings)
  cs = structs.CarState(canValid=True, gearShifter='drive')
  cs.cruiseState.available = True
  cs.cruiseState.enabled = blocker == 'active'
  cs.steerFaultPermanent = blocker == 'permanent'
  intent.update(cs.as_reader(), fault_active=blocker == 'fault', now_ns=1_000_000_000)
  assert not intent.allowed_latch
  cs.cruiseState.enabled = False
  cs.steerFaultPermanent = False
  for tick in range(10):
    intent.update(cs.as_reader(), fault_active=False, now_ns=1_010_000_000 + tick * 10_000_000)
    assert not intent.allowed_latch


@pytest.mark.parametrize('identity', (CAR.MAZDA_CX5_2022, CAR.MAZDA_CX9_2021))
def test_invalid_can_cannot_supply_startup_main(identity):
  cp = CarInterface.get_params(identity, gen_empty_fingerprint(), [], False, False, False)
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
  cs = structs.CarState(canValid=False, canTimeout=True)
  cs.cruiseState.available = True
  intent.update(cs.as_reader(), fault_active=False, now_ns=1_000_000_000)
  assert not intent.allowed_latch and intent.startup_main_pending


@pytest.mark.parametrize('bad', ('none', 'producer', 'session', 'future', 'expired', 'unacknowledged',
                                 'active', 'native_request', 'panda_fault', 'axis_invalid', 'events_stale'))
def test_startup_admission_requires_bound_current_idle_proof(bad):
  from openpilot.starpilot.tests.test_ford_reverse_intent import NOW, PRODUCER, change, native_change, sample

  cp = CarInterface.get_params(CAR.MAZDA_CX5_2022, gen_empty_fingerprint(), [], False, False, False)
  cp.alternativeExperience = 32
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
  cs = structs.CarState(canValid=True, gearShifter='drive')
  cs.cruiseState.available = True
  for tick in range(1, 4):
    now = NOW + tick * 10_000_000
    sm, native = sample(cp, now, now, tick, active=False, requested=False, allowed=False, event_stamp=now)
    producer = PRODUCER
    if bad == 'producer':
      producer = 'other-card'
    elif bad == 'session':
      change(sm, 'aolAxisState', lambda axis: setattr(axis, 'sessionId', 'other-axis'))
    elif bad == 'future':
      change(sm, 'aolAxisState', lambda axis, stamp=now: setattr(axis, 'sourceCarStateMonoTime', stamp + 1))
    elif bad == 'expired':
      change(sm, 'aolAxisState', lambda axis, stamp=now: setattr(axis, 'validUntilMonoTime', stamp - 1))
    elif bad == 'unacknowledged':
      change(sm, 'aolAxisState', lambda axis: setattr(axis, 'nativeAcknowledged', False))
    elif bad == 'active':
      change(sm, 'aolAxisState', lambda axis: setattr(axis, 'lateralActive', True))
    elif bad == 'native_request':
      native = native_change(sm, native, requestedLateral=True)
    elif bad == 'panda_fault':
      change(sm, 'pandaStates', lambda pandas: setattr(pandas[0], 'safetyRxChecksInvalid', True))
    elif bad == 'axis_invalid':
      sm.valid['aolAxisState'] = False
    elif bad == 'events_stale':
      sm.logMonoTime['onroadEvents'] = now - 1_500_000_001
    intent.observe_startup_readiness(sm, cs, native=native, panda_ready=True, now_ns=now, producer=producer)
    intent.update(cs.as_reader(), fault_active=False, now_ns=now)
  assert intent.allowed_latch is (bad == 'none')
  assert not native.lateralAllowed and not native.longitudinalAllowed


# ---- Torque Interceptor + radar emulation (safety param 265): the startup arm waits for a steady drive ----------------

def ti_re_cp():
  """The car's CarParams: the interface's own TI, radar emulation and hybrid branches (the toggles read through a patched
  Params), safety param 265, the AOL experience card adds, fingerprinted from FW."""
  from unittest.mock import patch
  from opendbc.car.mazda.stock_aol import TI_RE_SAFETY_PARAM, ti_re_qualified
  toggles = {'TorqueInterceptorEnabled', 'RadarEmulationEnabled', 'MazdaHybridLong'}
  with patch('opendbc.car.mazda.interface.Params') as params:
    params.return_value.get_bool.side_effect = lambda key, *_: key in toggles
    cp = CarInterface.get_params(CAR.MAZDA_CX9_2021, gen_empty_fingerprint(), [], False, False, False)
  cp.alternativeExperience = 32
  cp.fingerprintSource = structs.CarParams.FingerprintSource.fw
  assert cp.safetyConfigs[0].safetyParam == TI_RE_SAFETY_PARAM and cp.minSteerSpeed == 0 and cp.steerAtStandstill
  assert ti_re_qualified(cp, marked_only=True)
  return cp


def driving(v=6.0, **fields):
  cs = structs.CarState(canValid=True, gearShifter='drive', vEgo=v, **fields)
  cs.cruiseState.available = True
  return cs


class Card:
  """card.py's per-frame order for this intent: startup readiness, the Mazda native observation and rejection, update."""
  def __init__(self, cp=None):
    from openpilot.starpilot.tests.test_ford_reverse_intent import NOW
    self.cp = cp or ti_re_cp()
    self.intent = MazdaStockCardIntent(self.cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
    self.now, self.tick, self.pending_since = NOW, 0, 0
    self.arms = []

  def step(self, cs, *, granted=False, requested=None, faults=(), fault_active=False, dt=10_000_000):
    from opendbc.car.mazda.stock_aol import native_observation, temporary_restriction
    from openpilot.starpilot.aol.vehicle import native_latch_rejected
    from openpilot.starpilot.tests.test_ford_reverse_intent import PRODUCER, change, sample
    self.now += dt
    self.tick += 1
    requested = granted if requested is None else requested
    sm, native = sample(self.cp, self.now, self.now, self.tick, active=granted, requested=requested, allowed=granted,
                        event_stamp=self.now)
    if faults:  # sample() carries one event: it becomes this disarming fault
      def add_fault(events):
        events[0].name, events[0].immediateDisable, events[0].userDisable = faults[0], True, False
      change(sm, 'onroadEvents', add_fault)
    latched = self.intent.allowed_latch
    self.intent.observe_startup_readiness(sm, cs.as_reader(), native=native, panda_ready=True, now_ns=self.now, producer=PRODUCER)
    # as card.py: the restriction, or selfdrived holding lateral-only output after a stop (the intent's copy of the gate)
    restricted = temporary_restriction(self.cp, cs.as_reader()) or self.intent.lateral_only_held
    self.pending_since, _, reset = native_observation(native, latched=latched, panda_ready=True, restricted=restricted,
                                                      now_ns=self.now, pending_since_ns=self.pending_since)
    rejected = reset or native_latch_rejected(self.cp, native, state=cs.as_reader())
    rejection_ns = self.now if reset else int(native.observedMonoTime) if rejected else 0
    arms = self.intent.startup_arms
    self.intent.update(cs.as_reader(), fault_active=fault_active, now_ns=self.now, native_rejection_ns=rejection_ns)
    if self.intent.startup_arms != arms:
      self.arms.append(self.now)
    return self.intent.allowed_latch

  def run(self, cs, seconds, **kwargs):
    for _ in range(round(seconds * 100)):
      self.step(cs, **kwargs)
    return self.intent.allowed_latch


def test_ti_re_boot_transients_restart_the_dwell_instead_of_using_up_the_arm():
  card = Card()
  for faults in (('controlsMismatch',), ('canBusMissing',), ('commIssue',)):
    card.run(driving(), 0.5, faults=faults)
    assert card.intent.startup_main_pending and not card.intent.startup_native_ready and not card.intent.allowed_latch
  card.run(driving(), 0.99)
  assert not card.intent.allowed_latch and card.intent.startup_main_pending
  assert card.run(driving(), 0.03) and card.intent.startup_arms == 1 and not card.intent.startup_main_pending
  # param 0 keeps Dom's rule: the same transient uses the startup arm up
  stock = CarInterface.get_params(CAR.MAZDA_CX9_2021, gen_empty_fingerprint(), [], False, False, False)
  stock.alternativeExperience = 32
  stock_card = Card(stock)
  stock_card.run(driving(), 0.1, faults=('controlsMismatch',))
  assert not stock_card.intent.startup_main_pending
  assert not stock_card.run(driving(), 2.0)


def test_ti_re_arm_needs_one_second_steady_at_4_5_mps():
  card = Card()
  assert not card.run(driving(4.4), 5.0) and card.intent.startup_main_pending
  card.run(driving(4.5), 1.0)
  assert not card.intent.allowed_latch  # the first steady sample starts the dwell; 1.0 s has not passed yet
  assert card.step(driving(4.5))
  assert card.arms == [card.now]
  # a fault, readiness loss, too much wheel or a slower sample restarts the dwell
  for interrupt in ({'fault_active': True}, {'faults': ('controlsMismatch',)}):
    card = Card()
    card.run(driving(), 0.9)
    card.step(driving(), **interrupt)
    assert not card.run(driving(), 0.99) and card.run(driving(), 0.03)
  for cs in (driving(steeringTorque=16), driving(4.4), driving(steerFaultTemporary=True), driving(steeringAngleDeg=-46.)):
    card = Card()
    card.run(driving(), 0.9)
    card.step(cs)
    assert not card.run(driving(), 0.99) and card.run(driving(), 0.03)


def test_ti_re_hands_guiding_the_wheel_do_not_hold_off_the_arm():
  # the TI reads 8-16 counts with hands on the wheel (steeringPressed above 6); only more than the driver allowance waits
  card = Card()
  assert card.run(driving(steeringTorque=12, steeringPressed=True), 1.1)
  card = Card()
  assert not card.run(driving(steeringTorque=-20, steeringPressed=True), 5.0) and card.intent.startup_main_pending


@pytest.mark.parametrize('pedal', ('brakePressed', 'gasPressed'))
def test_ti_re_waits_for_the_pedal_to_be_released(pedal):
  card = Card()
  # never armed while the pedal is held: the harness's refused grant would clear such an arm 400 ms later, so the latch
  # alone cannot show it
  assert not card.run(driving(**{pedal: True}), 5.0) and card.arms == [] and card.intent.startup_main_pending
  assert card.step(driving())  # dwell long done: arms at the first sample with no pedal, as the panda grants then
  assert len(card.arms) == 1


@pytest.mark.parametrize('angle', (100., -100., 46.))
def test_ti_re_never_arms_in_a_turn(angle):
  # route 3f 12-10 18:44:57: the first steady second at 5 m/s came with the wheel at +101 deg
  card = Card()
  assert not card.run(driving(5.0, steeringAngleDeg=angle), 5.0) and card.arms == [] and card.intent.startup_main_pending
  card.run(driving(5.0, steeringAngleDeg=45.), 1.0)
  assert card.step(driving(5.0, steeringAngleDeg=45.)) and len(card.arms) == 1


@pytest.mark.parametrize('gear', ('reverse', 'park', 'neutral'))
def test_ti_re_never_arms_outside_drive(gear):
  card = Card()
  cs = driving()
  cs.gearShifter = gear
  assert not card.run(cs, 5.0) and card.intent.startup_main_pending
  assert card.run(driving(), 1.02)


@pytest.mark.parametrize('ending', ('engaged', 'main_off', 'permanent', 'acc_fault', 'disabled'))
def test_ti_re_startup_ends_like_param_0(ending):
  card = Card()
  cs = driving()
  if ending == 'engaged':
    cs.cruiseState.enabled = True
  elif ending == 'main_off':
    cs.cruiseState.available = False
  elif ending == 'permanent':
    cs.steerFaultPermanent = True
  elif ending == 'acc_fault':
    cs.accFaulted = True
  else:
    card.intent.settings = replace(card.intent.settings, enabled=False)
  card.run(cs, 0.5)
  assert not card.intent.startup_main_pending
  if ending == 'disabled':
    card.intent.settings = replace(card.intent.settings, enabled=True)
  card.run(driving(), 3.0)
  assert card.intent.startup_arms == 0
  # MAIN back on is a MAIN press: its own edge arms (Dom's MAIN arm; this fake panda never grants it), never the startup arm
  assert bool(card.intent.physical_arm_ns) == (ending == 'main_off')


def test_ti_re_retries_a_refused_arm_at_most_three_times_two_seconds_apart():
  from opendbc.car.mazda.stock_aol import TI_RE_NATIVE_GRANT_GRACE_NS
  card = Card()
  card.run(driving(), 30.0)  # the panda never grants (a pedal at its PEDALS frame, or its boot grant already used)
  assert len(card.arms) == 4 and card.intent.startup_arms == 4
  assert all(b - a >= 2_000_000_000 for a, b in zip(card.arms, card.arms[1:], strict=False))
  assert not card.intent.allowed_latch and not card.intent.startup_main_pending
  assert card.intent.latch_clear_reason == 'native_rejection'
  # each refused arm lasted the TI_RE grace: requested, never granted
  card = Card()
  card.run(driving(), 1.01)
  assert card.intent.allowed_latch
  card.run(driving(), (TI_RE_NATIVE_GRANT_GRACE_NS - 20_000_000) / 1e9)
  assert card.intent.allowed_latch
  card.run(driving(), 0.03)
  assert not card.intent.allowed_latch and card.intent.startup_main_pending


def test_ti_re_refused_with_lateral_requested_but_denied_also_retries():
  card = Card()
  card.run(driving(), 1.01)
  assert card.intent.allowed_latch
  card.step(driving(), requested=True)  # the panda's boot grant was used up (e.g. SET below MRCC's floor): denied
  assert not card.intent.allowed_latch and card.intent.startup_main_pending
  card.run(driving(), 30.0, requested=None)
  assert len(card.arms) <= 4


def test_ti_re_no_retry_once_the_panda_granted():
  card = Card()
  card.run(driving(), 1.01)
  assert card.intent.allowed_latch
  card.run(driving(), 0.2, granted=True)
  assert card.intent.allowed_latch and card.intent.startup_closed
  card.step(driving(), requested=True)  # a later refusal ends it: MAIN cycle or SET, as today
  assert not card.intent.allowed_latch
  assert not card.run(driving(), 10.0) and len(card.arms) == 1


def test_ti_re_engagement_or_main_off_after_the_arm_ends_retries():
  card = Card()
  card.run(driving(), 1.01)
  assert card.intent.allowed_latch
  engaged = driving()
  engaged.cruiseState.enabled = True
  card.step(engaged)
  assert card.intent.startup_closed
  card = Card()
  card.run(driving(), 1.01)
  off = driving()
  off.cruiseState.available = False
  card.step(off)
  assert not card.intent.allowed_latch and card.intent.startup_closed
  assert not card.run(driving(), 10.0) and len(card.arms) == 1


def test_native_grant_grace_is_400_ms_for_ti_re_and_200_ms_for_param_0():
  from opendbc.car.mazda.stock_aol import native_observation
  from openpilot.starpilot.aol.wire import SafetyState

  def reset_at(param, waited_ms):
    native = SafetyState(1, True, 1, 200_000_001, int(structs.CarParams.SafetyModel.mazda), param, False, False, False,
                         False, 'panda', 'axis')
    since, lost, _ = native_observation(native, latched=True, panda_ready=True, restricted=False, now_ns=1_000_000_000,
                                        pending_since_ns=0)
    assert since == 1_000_000_000 and not lost
    return native_observation(native, latched=True, panda_ready=True, restricted=False,
                              now_ns=since + waited_ms * 1_000_000, pending_since_ns=since)[2]
  assert not reset_at(265, 399) and reset_at(265, 400)
  assert not reset_at(0, 199) and reset_at(0, 200)


def test_a_carparams_without_the_fields_is_not_the_ti_car():
  # Dom's owner-agnostic tests (aol/tests/test_full_engagement.py) build this intent with a bare namespace CarParams
  from types import SimpleNamespace
  cp = SimpleNamespace(carFingerprint='', flags=0, safetyConfigs=[SimpleNamespace(safetyParam=0)])
  intent = MazdaStockCardIntent(cp, AolSettings(True, 0., 0, 0, (0, 0, 0), (0, 0, 0)))
  for now in range(1, 300):
    intent.update(driving().as_reader(), now_ns=now * 10_000_000, fault_active=False)
  assert intent.startup_arms == 0 and not intent.allowed_latch
