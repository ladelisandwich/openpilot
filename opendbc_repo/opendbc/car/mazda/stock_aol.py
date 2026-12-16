from opendbc.car import structs
from opendbc.car.mazda.values import CAR, MazdaFlags

CARS = frozenset((CAR.MAZDA_CX5_2022, CAR.MAZDA_CX9_2021))


# The ladelisandwich fork's GEN1 with the Torque Interceptor and radar emulation (hybrid longitudinal or not): openpilot
# longitudinal, safety param 265. The panda's mazda_aol_ti_re policy takes MAIN from PEDALS and drops the stock EPS's
# LKAS_BLOCK source (opendbc/safety/modes/mazda_stock_aol.h).
TI_RE_FLAGS = int(MazdaFlags.GEN1 | MazdaFlags.TORQUE_INTERCEPTOR | MazdaFlags.RADAR_EMULATION)
TI_RE_SAFETY_PARAM = TI_RE_FLAGS & 0xFFFF  # 1 | 8 | 256 = 265


def qualified(cp, *, marked_only=False):
  """Always-on-lateral admission: an unmodified GEN1, or the fork's Torque Interceptor with radar emulation."""
  return stock_qualified(cp, marked_only=marked_only) or ti_re_qualified(cp, marked_only=marked_only)


def ti_re_qualified(cp, *, marked_only=False):
  return (cp.brand == "mazda" and cp.carFingerprint in CARS and
          int(cp.flags) & ~int(MazdaFlags.HYBRID_LONG) == TI_RE_FLAGS and
          not cp.passive and not cp.notCar and not cp.dashcamOnly and
          cp.transmissionType != structs.CarParams.TransmissionType.manual and
          cp.fingerprintSource != structs.CarParams.FingerprintSource.fixed and
          cp.pcmCruise and cp.openpilotLongitudinalControl and len(cp.safetyConfigs) == 1 and
          cp.safetyConfigs[0].safetyModel == structs.CarParams.SafetyModel.mazda and
          cp.safetyConfigs[0].safetyParam == TI_RE_SAFETY_PARAM and cp.alternativeExperience in ((32,) if marked_only else (0, 32)))


def stock_qualified(cp, *, marked_only=False):
  return (cp.brand == "mazda" and cp.carFingerprint in CARS and int(cp.flags) == int(MazdaFlags.GEN1) and
          not cp.passive and not cp.notCar and not cp.dashcamOnly and
          cp.transmissionType != structs.CarParams.TransmissionType.manual and
          cp.fingerprintSource != structs.CarParams.FingerprintSource.fixed and
          cp.pcmCruise and not cp.openpilotLongitudinalControl and len(cp.safetyConfigs) == 1 and
          cp.safetyConfigs[0].safetyModel == structs.CarParams.SafetyModel.mazda and
          cp.safetyConfigs[0].safetyParam == 0 and cp.alternativeExperience in ((32,) if marked_only else (0, 32)))


# Lateral-only output of the TI_RE car (always-on lateral while openpilot is not engaged): selfdrived withholds it after a
# stop, below TI_RE_LAT_ONLY_PAUSE_MPS, outside D and with a door open or the driver's belt unlatched, and gives it back by
# itself at TI_RE_LAT_ONLY_RESUME_MPS in D (starpilot/car/mazda/selfdrive_hooks.py LateralOnlyGate; a MAIN press while
# rolling lifts the pause until then); engaged steering is not gated. The TI can otherwise steer from 0.1 km/h with up to
# 700 counts (parking lots, a wheel pre-turned at a light). Card keeps the latch through a refused or missing grant
# meanwhile (temporary_restriction): the panda still blocks output.
TI_RE_LAT_ONLY_RESUME_MPS = 3.0  # about 7 mph
TI_RE_LAT_ONLY_PAUSE_MPS = 2.0   # about 4.5 mph; once steering, it continues down to this
# It comes back only with the wheel near straight and the driver's hands relaxed (ti_re_lateral_only_resumes). At 3 m/s
# a pull-away is usually still the turn out of the stop: in the December drives the wheel was at a median 144 deg at the
# 65 resumes (44 above 45 deg), and lateral-only in turns of 60 deg or more at 2.5-6 m/s averaged 561 counts, 63 of 73
# frames pushing into the turn, then overshot past centre against the driver at the exit (route 40, 19:29:01-04). Waiting
# for both took a median 3.6 s more (p90 5.9 s, at most 12 s, never past the next stop), then about 11 mph.
TI_RE_LAT_ONLY_RESUME_MAX_ANGLE_DEG = 45.
TI_RE_LAT_ONLY_RESUME_MAX_DRIVER_TORQUE = 8  # TI units: the lateral-only driver allowance (values.py); resting hands 3-4


def ti_re_lateral_only_resumes(state) -> bool:
  """Lateral-only output paused after a stop comes back by itself (LateralOnlyGate, TiReLateralOnlyHold)."""
  return bool(state.vEgo >= TI_RE_LAT_ONLY_RESUME_MPS and
              abs(state.steeringAngleDeg) <= TI_RE_LAT_ONLY_RESUME_MAX_ANGLE_DEG and
              abs(state.steeringTorque) <= TI_RE_LAT_ONLY_RESUME_MAX_DRIVER_TORQUE)


class TiReLateralOnlyHold:
  """Card's copy of selfdrived's lateral-only pause (selfdrive_hooks.LateralOnlyGate), from the same car state: True from
  a stop, a speed below TI_RE_LAT_ONLY_PAUSE_MPS, a gear other than D or a door or belt, until ti_re_lateral_only_resumes.

  While selfdrived holds the output back it requests no lateral, so the panda grants none, and card would drop the latch
  400 ms later as a missing grant (native_observation) once the car is past TI_RE_LAT_ONLY_RESUME_MPS, where
  temporary_restriction ends but the pause now goes on until the wheel is straight. Card counts no missing grant while
  this holds (card.py, the restricted argument of the Mazda native observation; pandad's retain-arm heartbeat keeps the
  panda's token meanwhile). A refusal of a request (native_latch_rejected) still drops the latch as before. The gate's
  MAIN-press lift is not copied: it applies below the resume speed, where temporary_restriction holds anyway, and past it
  this copy only holds longer than the gate (card retains the latch, the panda still decides the output)."""
  def __init__(self):
    self.paused = True

  def update(self, state) -> bool:
    if (state.standstill or state.gearShifter != structs.CarState.GearShifter.drive or state.doorOpen or
        state.seatbeltUnlatched or state.vEgo < TI_RE_LAT_ONLY_PAUSE_MPS):
      self.paused = True
    elif ti_re_lateral_only_resumes(state):
      self.paused = False
    return self.paused


def temporary_restriction(cp, state):
  return bool(state is not None and qualified(cp, marked_only=True) and state.canValid and not state.canTimeout and
              not state.steerFaultPermanent and (state.gearShifter != structs.CarState.GearShifter.drive or
                                                 state.steerFaultTemporary or state.standstill or (cp.minSteerSpeed > 0 and state.vEgo < cp.minSteerSpeed) or
                                                 ti_re_lateral_only_restricted(cp, state)))


def ti_re_lateral_only_restricted(cp, state):
  # the state first: at speed with the doors shut (most frames) the CarParams check is not needed
  return bool((state.vEgo < TI_RE_LAT_ONLY_RESUME_MPS or state.doorOpen or state.seatbeltUnlatched) and
              ti_re_qualified(cp, marked_only=True))


NATIVE_GRANT_GRACE_NS = 200_000_000
# The TI_RE boot grant waits for the host's first lateral request, grants it as pending and permits only on a strictly
# later request (mazda_stock_aol.h): two pandad 10 Hz cycles plus a PEDALS frame, about 120-220 ms, which raced 200 ms.
TI_RE_NATIVE_GRANT_GRACE_NS = 400_000_000


def native_observation(native, *, latched, panda_ready, restricted, now_ns, pending_since_ns):
  lost = not panda_ready or native is None
  if not latched or lost or restricted:
    return 0, lost, False
  if native.requestedLateral and native.lateralAllowed:
    return 0, False, False
  pending_since_ns = pending_since_ns or now_ns
  grace = TI_RE_NATIVE_GRANT_GRACE_NS if getattr(native, 'safetyParam', 0) == TI_RE_SAFETY_PARAM else NATIVE_GRANT_GRACE_NS
  return pending_since_ns, False, now_ns - pending_since_ns >= grace
