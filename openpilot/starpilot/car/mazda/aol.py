from opendbc.car import structs
from opendbc.car.mazda.stock_aol import TI_RE_SAFETY_PARAM, qualified, temporary_restriction, ti_re_qualified
from openpilot.common.swaglog import cloudlog
from openpilot.starpilot.aol.policy import AolVehiclePolicy
from openpilot.starpilot.car.mazda.stock_intent import MazdaStockCardIntent


def policy_for(cp):
  admitted = qualified(cp)
  return AolVehiclePolicy(intent_supported=admitted, settings_supported=admitted, runtime_supported=admitted,
                          normal_runtime_supported=admitted, ordinary_axis_ack_required=qualified(cp, marked_only=True),
                          explicit_latch=admitted, alternative_experience_addition=32 if admitted else 0)


def native_profile_supported(model, param):
  # an unmodified GEN1 (0) or the fork's Torque Interceptor with radar emulation (stock_aol.TI_RE_SAFETY_PARAM)
  return model == int(structs.CarParams.SafetyModel.mazda) and param in (0, TI_RE_SAFETY_PARAM)


def native_accepts_cp(cp, model, param):
  return qualified(cp, marked_only=True) and native_profile_supported(model, param)


def native_latch_rejected(cp, native):
  return qualified(cp, marked_only=True) and native.requestedLateral and not native.lateralAllowed


def ordinary_axis_request_allowed(cp, state):
  return qualified(cp, marked_only=True) and state.canValid and not state.canTimeout and not state.steerFaultPermanent


def retain_on_native_denial(cp, native, state):
  return temporary_restriction(cp, state)


def create_intent(cp, settings):
  return MazdaStockCardIntent(cp, settings)


def long_withdrawal_owner(cp) -> bool:
  """The Torque Interceptor + radar emulation profile (safety param 265) with openpilot longitudinal.

  Its panda withdraws LONG on the PEDALS frame that carries the brake, the CANCEL's cruise drop or the PCM's own cruise
  drop, and pandad publishes that permission before carState has parsed the same frame (pandad.cc publishes
  pandaStates and the AOL wire from its own 10 Hz cycle), so card and selfdrived can see an ordinary physical
  withdrawal first as a native LONG denial: 46--2 12:22:09.944, 42--12 12:13:55.550, 45--5/6/14."""
  return bool(cp.brand == 'mazda' and ti_re_qualified(cp, marked_only=True) and cp.openpilotLongitudinalControl)


def long_withdrawal_context(cp, cs) -> bool:
  """card may read a LONG-only native denial as the driver's withdrawal only with MAIN on, in D, doors and belt
  closed. Outside it (MAIN off, R/N/P, a door, the belt) the ordinary rules decide, so those still reset."""
  return bool(long_withdrawal_owner(cp) and cs.cruiseState.available and
              cs.gearShifter == structs.CarState.GearShifter.drive and not cs.doorOpen and not cs.seatbeltUnlatched)


def long_withdrawal_shown(cp, cs, axis) -> bool:
  """carState shows the withdrawal (brake, cruise off, a CANCEL press) or selfdrived has already dropped LONG."""
  from openpilot.starpilot.nostalgia import physical_cancel
  return bool(cs.brakePressed or not cs.cruiseState.enabled or physical_cancel(cs, cp) or
              not axis.desiredLongitudinal and not axis.longitudinalActive)


# selfdrived classifies a native LONG denial that carState has not confirmed yet as the driver's ordinary withdrawal
# for at most this long. carState confirmed every logged brake, CANCEL and PCM drop within 16 ms (pedalPressed,
# buttonCancel, pcmDisable: a normal disengage); later than this it is a genuine disagreement again (critical).
LONG_WITHDRAWAL_CONFIRM_NS = 200_000_000


def long_withdrawal_excused(sd, native, now_ns) -> bool:
  """selfdrived's ordinary_native_long_withdrawal: start the episode at the first withdrawn wire (or keep the one
  running) and excuse the withdrawal only inside the bound."""
  first = getattr(sd, '_mazda_long_withdrawal_first_ns', 0) or int(native.observedMonoTime)
  sd._mazda_long_withdrawal_first_ns = first
  return 0 < first <= now_ns and now_ns - first <= LONG_WITHDRAWAL_CONFIRM_NS


def long_withdrawal_unconfirmed(sd, native, requested, now_ns) -> bool:
  """selfdrived, every step: an excused withdrawal that is still unconfirmed after the bound is lost permission
  (critical, as it was before the excuse). selfdrived drops LONG on the excused step, so its lost_permission check,
  which needs LONG active on the previous step, cannot see the bound run out; this does. The episode ends with the
  native gone, LONG allowed or no longer requested, or selfdrived no longer wanting LONG (the confirmed disengage)."""
  first = getattr(sd, '_mazda_long_withdrawal_first_ns', 0)
  if not first:
    return False
  if (native is None or native.longitudinalAllowed or not native.requestedLongitudinal or
      not requested.desired_longitudinal):
    sd._mazda_long_withdrawal_first_ns = 0
    return False
  return now_ns - first > LONG_WITHDRAWAL_CONFIRM_NS


# selfdrived: the panda refuses this car's steering while the car's own windshield camera reports its fault (CAM_LKAS
# ERR_BIT_1: mazda_stock_aol.h grants TI_RE lateral only with mazda_aol_sources == 1, engaged too). Engaged and steering,
# that refusal was an unexplained LAT denial: "TAKE CONTROL IMMEDIATELY / Controls Mismatch" and openpilot cancelled the
# car's cruise (route 00000050: 07:43:33 at 55 mph under emulation, 07:51:18 at 71 mph under MRCC). carState shows the
# fault through card's companion (opendbc mazda carstate.camera_fault -> starpilotCarState.lateralAuthorityUnavailable):
# CAM_LANEINFO's ERR_BIT 19-50 ms before the panda reads ERR_BIT_1, the wire once before the CAM_LKAS frame (07:43:33:
# wire .012, CAM_LKAS .022). A LAT-only denial the camera explains within this bound is an explained steering loss: no
# Controls Mismatch, openpilot stays engaged on gas and brake, and steering returns when the panda grants it again.
# Unexplained after the bound it is lost permission again (critical), at most this much later than before.
LAT_WITHDRAWAL_CONFIRM_NS = 200_000_000
# A denial the camera did not explain that ended with LAT granted again inside the bound leaves no excuse for this long:
# the next unexplained one is critical at once, as before the excuse. Otherwise a genuine refusal that comes and goes
# faster than the bound would never reach it, and steering that keeps coming back never reaches steer_status' 0.5 s.
LAT_WITHDRAWAL_REPEAT_NS = 10_000_000_000


def _lateral_withdrawal_log(sd, stage, after_ns, v_ego):
  """Once per episode, for the post-drive scans: confirmed (the camera explained it; afterMs from the first refused
  wire), unconfirmed (critical at the bound), regranted (LAT granted again before the camera explained it, which arms
  the repeat rule), repeated (critical at once under the repeat rule; afterMs since the grant came back)."""
  cloudlog.event('mazdaCameraLateral', stage=stage, afterMs=round(after_ns * 1e-6), vEgo=round(float(v_ego), 2))


def lateral_withdrawal_excused(sd, CS, native, now_ns, *, camera) -> bool:
  """selfdrived's LAT term of lost_permission, called only when it holds (lateral active on the previous step and
  requested, the wire denying it, no override): an engaged TI_RE car whose panda denied LAT alone (LONG allowed or not
  asked for), with controls_allowed in its own wire and in pandaStates, the healthy configured panda that granted the
  last published active step, MAIN on, in D, valid CAN. Excused when the car camera's fault is shown (`camera`: the
  episode ends, confirmed), or for at most LAT_WITHDRAWAL_CONFIRM_NS from the first denied wire while it is not yet
  (lateral_withdrawal_unconfirmed takes over from the next step), unless an unexplained one was granted again within
  LAT_WITHDRAWAL_REPEAT_NS. Anything else stays critical at once."""
  from openpilot.starpilot.aol.transport_pause import _configured_transport_native
  try:
    owners = [index for index, config in enumerate(sd.CP.safetyConfigs)
              if str(config.safetyModel) not in ('silent', 'noOutput')]
    prior = getattr(sd, 'aol_published_input_native', None)

    def identity(state):  # selfdrived's R2 identity: the same panda, session and configuration
      return (state.axisSessionId, state.pandaSerial, state.safetyModel, state.safetyParam,
              tuple((slot.slotIndex, slot.hardwareSerial, slot.safetyModel, slot.safetyParam, slot.alternativeExperience)
                    for slot in state.pandaInventory))
    healthy = bool(
      sd.enabled and (native.longitudinalAllowed or not native.requestedLongitudinal) and
      CS.canValid and not CS.canTimeout and CS.cruiseState.available and CS.gearShifter == structs.CarState.GearShifter.drive and
      len(owners) == 1 and native.pandaInventory and native.pandaInventory[owners[0]].controlsAllowed and
      sd.sm['pandaStates'][owners[0]].controlsAllowed and
      prior is not None and identity(prior) == identity(native) and
      0 < prior.observedMonoTime <= native.observedMonoTime <= now_ns <= prior.validUntilMonoTime and
      _configured_transport_native(sd.sm, sd.CP, sd.aol_session_id, now_ns, native, require_longitudinal=True,
                                   allow_restricted_lateral=True) is native)
  except (AttributeError, KeyError, IndexError, TypeError, ValueError):
    healthy = False
  first = getattr(sd, '_mazda_lat_withdrawal_first_ns', 0)
  if not healthy:
    sd._mazda_lat_withdrawal_first_ns = 0
    return False
  if camera:
    sd._mazda_lat_withdrawal_first_ns = 0
    _lateral_withdrawal_log(sd, 'confirmed', now_ns - first if first else 0, CS.vEgo)
    return True
  regranted = getattr(sd, '_mazda_lat_withdrawal_regranted_ns', 0)
  if not first and regranted and now_ns - regranted <= LAT_WITHDRAWAL_REPEAT_NS:
    _lateral_withdrawal_log(sd, 'repeated', now_ns - regranted, CS.vEgo)
    return False
  first = first or int(native.observedMonoTime)
  sd._mazda_lat_withdrawal_first_ns = first
  return 0 < first <= now_ns and now_ns - first <= LAT_WITHDRAWAL_CONFIRM_NS


def lateral_withdrawal_unconfirmed(sd, native, requested, now_ns, *, camera, v_ego=0.) -> bool:
  """selfdrived, every step while an excused denial waits for the camera: lost permission (critical, as before the
  excuse) once it is still unexplained after LAT_WITHDRAWAL_CONFIRM_NS. selfdrived drops lateral on the excused step, so
  the LAT term, which needs lateral active on the previous step, cannot see the bound run out; this does. The episode
  ends only with LAT allowed again (before the camera explained it: remembered for LAT_WITHDRAWAL_REPEAT_NS), the
  camera's fault shown (confirmed) or openpilot no longer engaged. A step without the wire, or with LAT not requested in
  it or not wanted by selfdrived (the driver's pause, a TI fault, a wire whose request bits dropped for one period) keeps
  the episode, and the bound is decided at the next step that requests LAT and is refused again: ending it there let a
  genuine refusal that outlasted one such step escape the bound for good (the LAT term never fires again)."""
  first = getattr(sd, '_mazda_lat_withdrawal_first_ns', 0)
  if not first:
    return False
  if native is not None and native.lateralAllowed:  # the panda grants LAT only while it is requested
    if not camera:
      sd._mazda_lat_withdrawal_regranted_ns = now_ns
      _lateral_withdrawal_log(sd, 'regranted', now_ns - first, v_ego)  # a short unexplained refusal leaves a trace
    sd._mazda_lat_withdrawal_first_ns = 0
    return False
  if camera:
    sd._mazda_lat_withdrawal_first_ns = 0
    _lateral_withdrawal_log(sd, 'confirmed', now_ns - first, v_ego)
    return False
  if not sd.enabled:
    sd._mazda_lat_withdrawal_first_ns = 0
    return False
  if native is None or not native.requestedLateral or not requested.desired_lateral:
    return False
  late = now_ns - first > LAT_WITHDRAWAL_CONFIRM_NS
  if late and not getattr(sd, '_mazda_lat_withdrawal_logged', False):
    sd._mazda_lat_withdrawal_logged = True
    _lateral_withdrawal_log(sd, 'unconfirmed', now_ns - first, v_ego)
  elif not late:
    sd._mazda_lat_withdrawal_logged = False
  return late


def prior_main_off_intent_current(feedback, sm, cp, cs, axis, now_ns, *, latched, main_arm_ns, producer):
  """An older idle response cannot reject a newly armed cruise MAIN request (car/gm/aol.py's rule for the TI_RE car).

  For one axis lifetime after a MAIN off->on arm, selfdrived's latest step may still be the one it computed before it
  read the armed intent: idle, published while MAIN was off, not acknowledging the latch (41--8 06:34:42.667 armed for
  one card step and was reset at .677). Keep only that just-made arm, and only with a healthy idle native."""
  from opendbc.car.structs import car
  from openpilot.cereal import log
  from openpilot.starpilot.aol.runtime import AXIS_MAX_AGE_NS
  from openpilot.starpilot.aol.transport_pause import _healthy_transport_native

  if (not ti_re_qualified(cp, marked_only=True) or not latched or not 0 < main_arm_ns <= now_ns or
      now_ns - main_arm_ns > AXIS_MAX_AGE_NS or
      feedback.failed or feedback.paused or feedback.pending_event or
      feedback.retention_started_ns or feedback.source_retention_started_ns or
      feedback.longitudinal_cancel_ns or feedback.honda_brake_ns or feedback.gm_withdrawal_ns or
      not feedback.signature or not producer or
      (str(axis.intentProducerSessionId), int(axis.intentIntegrityEpoch)) != feedback.signature[14:16] or
      str(axis.intentProducerSessionId) != producer or
      not cs.canValid or cs.canTimeout or not cs.cruiseState.available or cs.accFaulted or cs.doorOpen or
      cs.steerFaultTemporary or cs.steerFaultPermanent or cs.gearShifter != car.CarState.GearShifter.drive or
      any(event.type == car.CarState.ButtonEvent.Type.cancel for event in cs.buttonEvents) or
      str(axis.faultReason) != 'none' or
      axis.desiredLateral or axis.desiredLongitudinal or axis.lateralActive or axis.longitudinalActive or
      not 0 < axis.sourceCarStateMonoTime <= axis.observedMonoTime or axis.sourceCarStateMonoTime >= main_arm_ns or
      now_ns - axis.sourceCarStateMonoTime > AXIS_MAX_AGE_NS or
      not sm.seen['onroadEvents'] or not sm.valid['onroadEvents'] or not sm.alive['onroadEvents'] or
      not 0 < sm.logMonoTime['onroadEvents'] <= now_ns or
      now_ns - sm.logMonoTime['onroadEvents'] > 1_500_000_000):
    return False
  for event in sm['onroadEvents']:
    if event.immediateDisable or event.softDisable:
      return False
    if event.userDisable and not (
        event.name == log.OnroadEvent.EventName.pedalPressed and cs.brakePressed or
        event.name == log.OnroadEvent.EventName.pcmDisable and not cs.cruiseState.enabled or
        event.name == log.OnroadEvent.EventName.wrongCarMode and sm.logMonoTime['onroadEvents'] < main_arm_ns):
      return False
  native = _healthy_transport_native(sm, cp, cs, str(axis.sessionId), now_ns)
  return bool(native is not None and native.pandaInventory and
              not native.requestedLateral and not native.requestedLongitudinal and
              not native.lateralAllowed and not native.longitudinalAllowed)


def physical_cancel_lateral_allowed(cp, cs, intent, native, *, settings, previous,
                                    source_ns, now_ns, axis_session_id) -> bool:
  """Let the mapped intent owner apply Cancel while retaining a granted LAT axis."""
  from openpilot.starpilot.aol.intent import ButtonType
  from openpilot.starpilot.aol.runtime import (AXIS_MAX_AGE_NS, INTENT_MAX_AGE_NS, SAFETY_MAX_AGE_NS,
                                               native_inventory_matches_cp)
  try:
    return bool(qualified(cp, marked_only=True) and settings is not None and settings.enabled and
      previous is not None and previous.lateral_active and previous.native_acknowledged and
      intent is not None and intent.settingsQualified and intent.allowedLatch and intent.lateralArmed and
      not intent.pauseLateral and intent.producerSessionId and intent.carStateLogMonoTime == source_ns and
      0 < source_ns <= intent.observedMonoTime <= now_ns <= intent.validUntilMonoTime and
      now_ns - source_ns <= AXIS_MAX_AGE_NS and now_ns - intent.observedMonoTime <= INTENT_MAX_AGE_NS and
      intent.validUntilMonoTime - intent.observedMonoTime <= SAFETY_MAX_AGE_NS and
      cs.canValid and not cs.canTimeout and cs.cruiseState.available and not cs.steerFaultTemporary and
      not cs.steerFaultPermanent and not cs.accFaulted and not cs.doorOpen and
      any(event.type == ButtonType.cancel for event in cs.buttonEvents) and
      native is not None and native.compatible and int(native.protocolVersion) == 1 and
      axis_session_id and native.axisSessionId == axis_session_id and native.requestedLateral and native.lateralAllowed and
      native_accepts_cp(cp, native.safetyModel, native.safetyParam) and native.pandaInventory and
      native_inventory_matches_cp(native, cp) and
      0 < native.observedMonoTime <= now_ns <= native.validUntilMonoTime and
      now_ns - native.observedMonoTime <= SAFETY_MAX_AGE_NS and
      native.validUntilMonoTime - native.observedMonoTime <= SAFETY_MAX_AGE_NS)
  except (AttributeError, KeyError, IndexError, TypeError, ValueError, OverflowError):
    return False
