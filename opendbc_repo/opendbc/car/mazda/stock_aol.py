from opendbc.car import structs
from opendbc.car.mazda.values import CAR, MazdaFlags

CARS = frozenset((CAR.MAZDA_CX5_2022, CAR.MAZDA_CX9_2021))
TI_RE_CARS = CARS | frozenset((CAR.MAZDA_CX8,))


# The ladelisandwich fork's GEN1 with the Torque Interceptor and radar emulation (hybrid longitudinal or not): openpilot
# longitudinal, safety param 265. The panda's mazda_aol_ti_re policy takes MAIN from PEDALS and drops the stock EPS's
# LKAS_BLOCK source (opendbc/safety/modes/mazda_stock_aol.h).
TI_RE_FLAGS = int(MazdaFlags.GEN1 | MazdaFlags.TORQUE_INTERCEPTOR | MazdaFlags.RADAR_EMULATION)
TI_RE_SAFETY_PARAM = TI_RE_FLAGS & 0xFFFF  # 1 | 8 | 256 = 265


def qualified(cp, *, marked_only=False):
  """Always-on-lateral admission: an unmodified GEN1, or the fork's Torque Interceptor with radar emulation."""
  return stock_qualified(cp, marked_only=marked_only) or ti_re_qualified(cp, marked_only=marked_only)


def ti_re_qualified(cp, *, marked_only=False):
  return (cp.brand == "mazda" and cp.carFingerprint in TI_RE_CARS and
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


# Lateral-only output of the TI_RE car (always-on lateral while openpilot is not engaged): selfdrived withholds it only at
# the panda's own standstill (carState.standstill, ENGINE_DATA at 0.1 km/h or less: the panda's vehicle_moving), outside
# D and with a door open or the driver's belt unlatched (starpilot/car/mazda/selfdrive_hooks.py LateralOnlyGate); engaged
# steering is not gated. Around a stop and a pull-away the panda decides on the same ENGINE_DATA 10-25 ms before
# selfdrived, so card reads a refused or missing lateral grant below TI_RE_LAT_ONLY_RESUME_MPS, the standstill included,
# and with a door or belt as a temporary restriction, not as a lost latch (temporary_restriction): the panda still blocks
# the output. Past it a refusal of a request drops the latch as before, and the 400 ms grace counts a missing grant.
TI_RE_LAT_ONLY_RESUME_MPS = 3.0  # about 7 mph

DRIVE = structs.CarState.GearShifter.drive
REVERSE, NEUTRAL = structs.CarState.GearShifter.reverse, structs.CarState.GearShifter.neutral
# The wheel speeds and ENGINE_DATA have no sign, so a car shifted into D while it still rolls back counts as moving: the
# owner's R -> N -> D at a drive start (55--0 12-18 19:44:46.2 at 0.67 m/s; 22 such rolls in the rlogs, 19 at drive
# starts, 0.19-1.08 s at 0.29-1.22 m/s). Every one of them passed an ENGINE_DATA standstill in D (0.31-1.51 s) before
# rolling forward, and vEgo never reached 0 there, so carState.standstill in D is what ends one.


def after_reverse(held: bool, gear, state) -> bool:
  """Rolling back in D after R, or after a standstill in N: set by a carState in R, or in N at a standstill
  (carState.standstill), cleared by a carState in D at a standstill (carState.standstill, ENGINE_DATA: the panda's own
  vehicle_moving), unchanged by P, an unknown gear, motion in N and motion in D. N sets it only at a standstill: a
  roll-back in N begins at rest in N or comes from R (one carried over from a roll-back in D is the hill roll-back,
  which nothing holds), while a shift D -> N -> D made rolling forward must not hold steering-only until the next stop,
  at any speed and with no sound (the latch stays armed). The TI_RE car's lateral-only gate
  (selfdrive_hooks.LateralOnlyGate), card's copy of it (TiReLateralOnlyHold) and the startup arm
  (stock_intent._ti_re_startup) withhold while it holds. Replayed on carState (logs/tools/zq-inv-rollback,
  gear_rule.txt): 1503 of 1503 steps rolling back after R held, none of 441,332 steps moving in D otherwise, none of 155
  forward starts delayed. `gear` is state.gearShifter, read once by the caller; standstill is read only in N and while
  it holds."""
  if gear == DRIVE:
    return held and not state.standstill
  return held or gear == REVERSE or (gear == NEUTRAL and bool(state.standstill))


class TiReLateralOnlyHold:
  """Card's copy of selfdrived's lateral-only pause (selfdrive_hooks.LateralOnlyGate), from the same car state: True at a
  standstill, in a gear other than D, with a door open or the driver's belt unlatched, and in D after R or a standstill
  in N until a standstill in D (after_reverse: rolling back).

  While selfdrived holds the output back it requests no lateral, so the panda grants none, and card must not count that
  as a missing grant (native_observation): card.py passes this as one term of the restricted argument of the Mazda native
  observation (pandad's retain-arm heartbeat keeps the panda's token meanwhile). Every case is also in
  temporary_restriction but rolling back above 3 m/s; the copy stays as the gate's documented mirror. The gate's 300 ms
  request after an arm at a standstill is not copied: there card only holds longer than the gate, which keeps the
  latch."""
  def __init__(self):
    self.paused = True
    self.after_reverse = False  # rolling back in D after R or a stop in N (after_reverse); the startup arm reads it too

  def update(self, state) -> bool:
    gear = state.gearShifter
    self.after_reverse = after_reverse(self.after_reverse, gear, state)
    self.paused = bool(self.after_reverse or state.standstill or gear != DRIVE or state.doorOpen or state.seatbeltUnlatched)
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
