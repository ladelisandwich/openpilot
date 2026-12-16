from opendbc.car import structs
from opendbc.car.mazda.stock_aol import TiReLateralOnlyHold, qualified, ti_re_qualified
from openpilot.selfdrive.car.cruise import CRUISE_LONG_PRESS
from openpilot.starpilot.aol.intent import AolCardIntent, AOL_TOGGLE, ButtonType

# Startup arm of the Torque Interceptor + radar emulation car (safety param 265, stock_aol.ti_re_qualified). MAIN is
# on before openpilot starts on this car, and every boot brings transients that are not the driver's doing: the
# safety-mode switch's canBusMissing/commIssue/controlsMismatch and the TI's CAN_TMO (41--0 06:26:50.8, 45--0
# 06:25:27.9). They no longer use up the arm; it waits for a steady, healthy drive and then requests lateral once.
# The panda decides with its own one boot grant (mazda_stock_aol.h: moving, no pedal, a fresh host request).
TI_RE_STARTUP_MIN_MPS = 4.5                  # about 10 mph
TI_RE_STARTUP_DWELL_NS = 1_000_000_000       # every startup condition held this long, on card's clock
TI_RE_STARTUP_RETRIES = 3                    # re-arms after a refused startup arm, only while the panda never granted
TI_RE_STARTUP_RETRY_GAP_NS = 2_000_000_000   # between two startup arms
# No arm while the driver turns the wheel harder than openpilot's own command yields to (the engaged
# CarControllerParams.STEER_DRIVER_ALLOWANCE). Not steeringPressed: the TI's 6-count threshold is crossed by hands just
# guiding the wheel, which read 8-16 counts in town (true in 85 % of the frames at the arm speed in 45--0, 79 % in 41--0).
TI_RE_STARTUP_MAX_DRIVER_TORQUE = 15
# Nor in the middle of a turn: the arm starts lateral-only steering (and its "Steering Assist On" chime), and the TI
# then ramps toward up to 700 counts while the driver turns. In the December drives the first steady 1 s at 10 mph came
# with the wheel at +101 deg (route 3f, 18:44:57), +33 and -30 deg (40, 49, then 65-72 deg within 3 s); with this
# limit 13 of 15 drives arm at the same moment, the other two 2.2 s and 0.7 s later (a real-world judge's scan).
TI_RE_STARTUP_MAX_STEER_ANGLE_DEG = 45.


def _ti_re(cp) -> bool:
  """stock_aol.ti_re_qualified for this intent's CarParams. A CarParams that lacks the fields (Dom's owner-agnostic tests
  build this intent with a bare namespace) is not the TI car: it keeps Dom's param-0 startup arm."""
  try:
    return ti_re_qualified(cp, marked_only=True)
  except (AttributeError, TypeError, ValueError, IndexError):
    return False


class MazdaStockCardIntent(AolCardIntent):
  observe_stock_engagement = True

  def __init__(self, cp, settings):
    super().__init__(settings, explicit_latch=True)
    self.cp = cp
    self.main_seen = False
    self.startup_main_pending = True
    self.startup_main_source_ns = 0
    self.startup_native_ready = False
    self.startup_binding = None
    self.main_available = False
    self.main_neutral = False
    self.main_pulse = False
    self.cancel_held = False
    self.cancel_ticks = 0
    # TI_RE startup arm (_ti_re_startup): arms made this drive, the last one's time, whether the latch is still the
    # one it set, and whether retries are over (MAIN off, engagement, a panda grant, a permanent fault, the settings)
    self.startup_arms = 0
    self.startup_arm_ns = 0
    self.startup_latched = False
    self.startup_closed = False
    self.startup_clear_count = 0  # latch_clear_count after the previous update: a drop recorded since then has a reason
    # TI_RE: selfdrived holds lateral-only output after a stop until the wheel is straight, requesting no lateral; card
    # reads lateral_only_held and counts no missing grant meanwhile (stock_aol.TiReLateralOnlyHold, card.py)
    self.lateral_only_hold = TiReLateralOnlyHold()
    self.lateral_only_held = False

  def observe_startup_readiness(self, sm, CS, *, native, panda_ready, now_ns, producer):
    from openpilot.starpilot.aol.intent import disarming_fault
    from openpilot.starpilot.aol.runtime import AXIS_MAX_AGE_NS
    from openpilot.starpilot.aol.transport_pause import _healthy_transport_native, availability_only

    self.startup_native_ready = False
    if (self.startup_arms and not self.startup_closed and native is not None and native.requestedLateral and
        native.lateralAllowed and native.observedMonoTime >= self.startup_arm_ns):
      self.startup_closed = True  # the panda granted after a startup arm (TI_RE only arms one): no retry from here on
    if not self.startup_main_pending or not qualified(self.cp, marked_only=True):
      return
    ti_re = _ti_re(self.cp)
    if CS.steerFaultPermanent or CS.accFaulted:
      self.startup_main_pending = False
      return
    try:
      event_ns = int(sm.logMonoTime['onroadEvents'])
      events_current = bool(sm.seen['onroadEvents'] and sm.valid['onroadEvents'] and sm.alive['onroadEvents'] and
        0 < event_ns <= now_ns and now_ns - event_ns <= 1_500_000_000)
      events = sm['onroadEvents']
      faults = [event for event in events if disarming_fault([event], CS)]
      if events_current and faults and not availability_only(faults):
        if ti_re:
          # TI_RE: a disarming event (the boot transients above) only restarts the steady-drive dwell
          self.startup_binding = None
          self.startup_main_source_ns = 0
        else:
          self.startup_main_pending = False
        return
      axis = sm['aolAxisState']
      native = (_healthy_transport_native(sm, self.cp, CS, str(axis.sessionId), now_ns, native)
                if native is not None else None)
      self.startup_native_ready = bool(events_current and panda_ready and native is not None and native.pandaInventory and
        not native.requestedLateral and not native.lateralAllowed and not native.requestedLongitudinal and not native.longitudinalAllowed and
        all(not slot.controlsAllowed for slot in native.pandaInventory) and
        sm.seen['aolAxisState'] and sm.valid['aolAxisState'] and sm.alive['aolAxisState'] and
        int(sm.logMonoTime['aolAxisState']) == axis.observedMonoTime and
        axis.validUntilMonoTime - axis.observedMonoTime <= AXIS_MAX_AGE_NS and
        axis.qualified and axis.nativeAcknowledged and str(axis.faultReason) == 'none' and
        str(axis.sessionId) == native.axisSessionId and producer and axis.intentProducerSessionId == producer and
        not axis.desiredLateral and not axis.desiredLongitudinal and not axis.lateralActive and not axis.longitudinalActive and
        0 < axis.sourceCarStateMonoTime <= axis.observedMonoTime <= now_ns <= axis.validUntilMonoTime and
        now_ns - axis.sourceCarStateMonoTime <= AXIS_MAX_AGE_NS)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      self.startup_native_ready = False
    if self.startup_native_ready:
      binding = (str(axis.sessionId), producer, int(axis.intentIntegrityEpoch), native.pandaSerial,
                 tuple(slot.hardwareSerial for slot in native.pandaInventory))
      if binding != self.startup_binding:
        self.startup_main_source_ns = 0
        self.startup_binding = binding
    else:
      self.startup_binding = None
      self.startup_main_source_ns = 0

  def cancel_action(self, action):
    if action == AOL_TOGGLE and self.settings.enabled:
      self.allowed_latch = not self.allowed_latch
      if self.allowed_latch:
        self.pause_lateral = False
    else:
      self._perform(action)

  class _StateView:
    """CS with its own buttonEvents; every other field is read from CS itself. update() used to copy the whole
    CarState (structs.CarState(**CS.to_dict())) and every ButtonEvent each frame only to replace buttonEvents, about
    0.1 ms of card per frame on x86; AolCardIntent.update only reads its CS and never keeps it."""
    __slots__ = ('_cs', 'buttonEvents')

    def __init__(self, cs):
      self._cs = cs
      self.buttonEvents = cs.buttonEvents

    def __getattr__(self, name):
      return getattr(self._cs, name)

    def as_reader(self):
      return self

  def update(self, CS, **kwargs):
    state = self._StateView(CS)
    events = []
    for event in CS.buttonEvents:
      if event.type == ButtonType.cancel:
        if event.pressed:
          self.cancel_held = True
          self.cancel_ticks = 0
        else:
          if self.cancel_held and 0 < self.cancel_ticks < CRUISE_LONG_PRESS:
            self.cancel_action(self.settings.cancel_actions[0])
          self.cancel_held = False
          self.cancel_ticks = 0
      elif event.type in (ButtonType.mainCruise, ButtonType.lkas):
        action = self.settings.main_action if event.type == ButtonType.mainCruise else self.settings.lkas_action
        if action == AOL_TOGGLE:
          events.append(event)
        elif event.pressed:
          self._perform(action)
      else:
        events.append(event)
    available = bool(state.cruiseState.available)
    healthy = state.canValid and not state.canTimeout
    if healthy:
      if self.main_pulse:
        events.append(structs.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=False))
        self.main_pulse = False
      if not available:
        self.main_neutral = True
      elif self.main_seen and self.main_neutral and not self.main_available:
        events.append(structs.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=True))
        self.main_pulse = True
        self.main_neutral = False
      self.main_seen = True
      self.main_available = available
    else:
      self.cancel_held = False
      self.cancel_ticks = 0
      self.main_neutral = False
    startup_main = False
    # only while the startup arm can still change something: a capnp CarParams check costs ~14 us on the PC per call
    ti_re = bool((self.startup_main_pending or (self.startup_latched and not self.startup_closed)) and _ti_re(self.cp))
    if self.startup_main_pending and healthy and not ti_re:
      eligible = bool(available and not state.cruiseState.enabled and self.settings.enabled and
        self.main_action != AOL_TOGGLE and self.lkas_action != AOL_TOGGLE and
        not state.steerFaultPermanent and not state.accFaulted and
        not (self.cancel_held and any(self.settings.cancel_actions)))
      source_ns = kwargs.get('now_ns', 0)
      if not eligible:
        self.startup_main_pending = False
      elif self.startup_native_ready and kwargs.get('fault_active'):
        self.startup_main_pending = False
      elif self.startup_native_ready and self.startup_main_source_ns and source_ns > self.startup_main_source_ns:
        # The first valid sample initializes the transport feedback pipeline.
        # Confirm MAIN on a subsequent fresh sample before admitting startup intent.
        self.startup_main_pending = False
        startup_main = True
      elif self.startup_native_ready and source_ns > 0:
        self.startup_main_source_ns = source_ns
    state.buttonEvents = events
    super().update(state.as_reader(), **kwargs)
    if startup_main and not self._fault_inhibit:
      self.allowed_latch = True
      self._last_latch_edge_ns = kwargs.get('now_ns', 0)
    if not available:
      self.allowed_latch = False
    if ti_re:
      self._ti_re_startup(state, healthy=healthy, available=available, now_ns=kwargs.get('now_ns', 0),
                          fault_active=kwargs.get('fault_active'))
    # the same car state selfdrived's LateralOnlyGate sees; engaged steering is not held (the CarParams check is memoized
    # for card's frozen CarParams, opendbc/car/frozen_params.py)
    self.lateral_only_held = bool(_ti_re(self.cp) and self.lateral_only_hold.update(state) and
                                  not kwargs.get('standard_enabled'))
    if self.cancel_held:
      self.cancel_ticks += 1
      if self.cancel_ticks == CRUISE_LONG_PRESS:
        self.cancel_action(self.settings.cancel_actions[1])
      elif self.cancel_ticks == CRUISE_LONG_PRESS * 5:
        self.cancel_action(self.settings.cancel_actions[2])

  def _startup_ended(self, state, available) -> bool:
    """What ends the startup arm for good, as for param 0: MAIN off (its own edge arms), engagement (its arm takes
    over), AOL off or mapped to a button, a permanent fault, or a held CANCEL that has an action."""
    return bool(not available or state.cruiseState.enabled or not self.settings.enabled or
                self.main_action == AOL_TOGGLE or self.lkas_action == AOL_TOGGLE or
                state.steerFaultPermanent or state.accFaulted or (self.cancel_held and any(self.settings.cancel_actions)))

  def _ti_re_startup(self, state, *, healthy, available, now_ns, fault_active) -> None:
    """TI_RE startup arm, after the base update: arm once every startup condition has held for
    TI_RE_STARTUP_DWELL_NS with no pedal pressed at the arm itself; re-arm (at most TI_RE_STARTUP_RETRIES times,
    TI_RE_STARTUP_RETRY_GAP_NS apart) when the panda refused the arm before it ever granted, because its boot grant
    survives a refusal (a pedal pressed before its first PEDALS frame after the request)."""
    recorded = self.latch_clear_count != self.startup_clear_count
    self.startup_clear_count = self.latch_clear_count
    if self.startup_latched and not self.allowed_latch:
      self.startup_latched = False
      if (recorded and self.latch_clear_reason == 'native_rejection' and available and not self.startup_closed and
          self.startup_arms <= TI_RE_STARTUP_RETRIES):
        self.startup_main_pending = True
        self.startup_main_source_ns = 0
    if not self.startup_main_pending:
      if self.startup_arms and healthy and self._startup_ended(state, available):
        self.startup_closed = True
      return
    if not healthy:
      self.startup_main_source_ns = 0
      return
    if self._startup_ended(state, available):
      self.startup_main_pending = False
      self.startup_closed = True
      self.startup_main_source_ns = 0
      return
    steady = bool(self.startup_native_ready and not fault_active and not self._fault_inhibit and now_ns > 0 and
                  state.gearShifter == structs.CarState.GearShifter.drive and state.vEgo >= TI_RE_STARTUP_MIN_MPS and
                  abs(state.steeringTorque) <= TI_RE_STARTUP_MAX_DRIVER_TORQUE and
                  abs(state.steeringAngleDeg) <= TI_RE_STARTUP_MAX_STEER_ANGLE_DEG and not state.steerFaultTemporary and
                  not self.cancel_held)
    if not steady:
      self.startup_main_source_ns = 0
    elif not self.startup_main_source_ns:
      self.startup_main_source_ns = now_ns
    elif (now_ns - self.startup_main_source_ns >= TI_RE_STARTUP_DWELL_NS and
          (not self.startup_arms or now_ns - self.startup_arm_ns >= TI_RE_STARTUP_RETRY_GAP_NS) and
          not state.brakePressed and not state.gasPressed):
      self.startup_main_pending = False
      self.startup_main_source_ns = 0
      self.startup_arms += 1
      self.startup_arm_ns = now_ns
      self.startup_latched = True
      self.allowed_latch = True
      self._last_latch_edge_ns = now_ns
