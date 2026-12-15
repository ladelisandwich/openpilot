"""Mazda radar emulation: what openpilot's replacement radar tells the car's own cruise (the PCM's) whenever openpilot is
not commanding it, and dropping that cruise when openpilot lets go. The fork's Torque Interceptor with radar emulation
(safety param 265) only.

With the stock radar silenced, openpilot's CRZ_INFO/CRZ_CTRL are the PCM's ACC master. Standby frames do not drop the
car's cruise (hybrid.MrccSwitch, route 00000028), and with the cruise engaged and standby frames the PCM drives on its
own toward the set speed:
- route 0000004f seg 8, 20:09:03.87-06.05: a light gas press from a stop (PEDAL_GAS 272; a gas override: standby frames),
  then openpilot's paused longitudinal, gave +3.0 to +4.4 m/s^2 and an Excessive Actuation. With the cruise off a pedal of
  352 gives +0.58 from a stop;
- route 00000041 seg 8 from 06:34:54.62, after a System Lagging disengage at 67 mph: GAS_CMD 28 -> 157 toward the 71 mph
  set speed until the driver pressed CANCEL;
- all 217 rlogs (speed not matched): GAS_CMD with the cruise engaged and standby frames averages 100 at a pedal of
  200-299 and 144 at 500-599, against 39 and 56 with the cruise off and 84 and 71 under the stock radar.

The stock radar never sends standby frames while the cruise is engaged. In every frame of the logged drives with the
cruise engaged and the driver's pedal pressed (20 episodes, 0-116 km/h, 0.1-8.5 s) it keeps CRZ_INFO.ACC_ACTIVE,
ACC_SET_ALLOWED and CRZ_CTRL.CRZ_ACTIVE, CRZ_AVAILABLE set, with no stop bits, CRZ_ENDED 0 and DISABLE_TIMER_1 0, and its
cruise/follow profile (only the one press from a standstill hold, 42--12, went through its resume sequence).
ACC_ACTIVE_2 is the one field that follows the pedal: 0 in 65% of those frames and in all of them with the pedal at 1200
or more; after the release it is 1 in 93% of the frames of the first 50 ms, 98% of the next 50 and all after that
(longitudinal.build_crz_ctrl). Its own ACCEL_CMD goes on (median +508); openpilot's has to be 0, the one value the panda
passes while the gas is pressed or the longitudinal axis is not granted (mazda.h, longitudinal.h accel_inactive). So
when openpilot is not commanding, the frames say "ACC active, neutral": KEEPALIVE.

CRZ_CTRL.CRZ_ACTIVE needs the panda's controls_allowed (mazda.h mazda_tx_hook). PandaControls follows it from what the car
controller sees, and the frames fall back to what they were before (STANDBY) wherever it says the panda may not allow it.

Dropping the cruise (when openpilot lets go of a cruise it was running, while moving): KEEPALIVE from the first frame, a
CANCEL press (buttons.py) once openpilot has been disengaged for CANCEL_AFTER_NS, until PEDALS shows the cruise off. A
disengage of the car's own (brake, the driver's CANCEL, the PCM dropping) shows on PEDALS within about 50 ms (the driver's
CANCEL presses: 10-51 ms), so those never get a press. No presses after CANCEL_UNTIL_NS (carlog
mazdaEmulationCruiseDropFailed), and the keepalive ends at KEEPALIVE_UNTIL_NS: after openpilot's heartbeat stops saying
"engaged", the panda drops controls_allowed at its third 1 Hz tick (panda main.c), so 2.0-3.0 s later (route 0000004f
seg 8: 2.6 s, 20:09:45.32-47.92). At a standstill nothing changes: how the PCM takes a released emulated hold is unknown.
"""
from enum import IntEnum

from opendbc.car.carlog import carlog

CANCEL_AFTER_NS = 200_000_000      # 0.2 s from the disengage to the first CANCEL press
CANCEL_UNTIL_NS = 1_500_000_000    # 1.5 s from the start of a drop: no more presses
KEEPALIVE_UNTIL_NS = 1_800_000_000  # 1.8 s from the disengage: the panda's controls_allowed is certain for 2.0 s
GAS_RELEASE_NS = 100_000_000       # a gas release at a stop: active frames until CC.longActive is back (1-2 cycles)
CAN_LAG_NS = 500_000_000           # host CAN invalid this long: the panda's 1 s rx check may have dropped controls_allowed


class EmulationFrames(IntEnum):
  STANDBY = 0    # inactive: CRZ_INFO.ACC_ACTIVE 0, CRZ_CTRL.CRZ_ACTIVE 0 (as the car controller always sent without a command)
  COMMAND = 1    # openpilot's command, with its stop-and-go sequence
  KEEPALIVE = 2  # ACC active, neutral: ACCEL_CMD 0, no stop or hold bits, CRZ_ACTIVE 1, ACC_ACTIVE_2 0 under the gas


class PandaControls:
  """The car controller's view of the panda's controls_allowed for radar emulation (opendbc/safety/safety.h, mazda.h).

  The panda sets it on the rising edge of PEDALS.ACC_ACTIVE and nothing else restores it. It drops it when ACC_ACTIVE goes
  off, on the brake's rising edge or a brake held while moving (generic_rx_checks; the gas never drops it), and when a
  checked message has been missing for 1 s at its 1 Hz tick. The first two come from the same PEDALS and ENGINE_DATA
  frames the host reads; host CAN invalid counts as not allowed, and invalid for CAN_LAG_NS as dropped. While openpilot
  is engaged pandad's heartbeat says so and the heartbeat timeout cannot drop it; after a disengage it can, and that bound
  is the caller's (PcmCruise, KEEPALIVE_UNTIL_NS). The panda sees each frame a control cycle before the host parses it,
  the one window in which a frame can still be refused, as openpilot's own command frames can be at any disengage.
  """
  def __init__(self):
    self.allowed = False
    self.cruise_prev = False
    self.brake_prev = False
    self.can_invalid_ns: int | None = None

  def update(self, cruise_engaged: bool, brake: bool, moving: bool, can_valid: bool, now_ns: int) -> bool:
    if cruise_engaged and not self.cruise_prev:
      self.allowed = True
    if not cruise_engaged or (brake and (not self.brake_prev or moving)):
      self.allowed = False
    if can_valid:
      self.can_invalid_ns = None
    elif self.can_invalid_ns is None:
      self.can_invalid_ns = now_ns
    elif now_ns - self.can_invalid_ns >= CAN_LAG_NS:
      self.allowed = False
    self.cruise_prev = cruise_engaged
    self.brake_prev = brake
    return self.allowed and can_valid


class PcmCruise:
  """Which frames the emulated radar sends this cycle (EmulationFrames), and whether a CANCEL press is wanted
  (want_cancel; buttons.py decides when one goes out).

  - The car's cruise off, the brake pressed, or not the ACC master: STANDBY.
  - openpilot commanding (CC.longActive, not dropped by MrccSwitch) and no gas: COMMAND.
  - openpilot engaged but not commanding, moving or with the gas pressed (a gas override, a paused longitudinal axis,
    MrccSwitch's inactive window): KEEPALIVE. The gas is acted on in the cycle it shows, before CC.longActive follows
    one or two cycles later, so the panda is not sent a command under the pedal, which it refuses (route 00000041:
    72-92 ms CRZ_INFO gaps at 06:32:15.77 and 06:32:19.47). At a stop without the gas: STANDBY as before.
  - openpilot disengaged from a cruise it was running (long_was_active), moving: the drop described in the module
    docstring. No CANCEL of its own while MrccSwitch drops the cruise or hands the radar back (it presses itself).
  - anything else (a cruise the driver set while openpilot stays disengaged, a stop): STANDBY.
  """
  def __init__(self):
    self.panda = PandaControls()
    self.long_was_active = False
    self.enabled_prev = False
    self.disengaged_ns: int | None = None   # the first cycle without carControl.enabled
    self.gas_ns: int | None = None          # the last cycle with the gas pressed
    self.drop_ns: int | None = None         # the first cycle of a drop
    self.drop_pressing = False              # the drop reached its CANCEL presses (logged)
    self.drop_failed = False
    self.presses = 0
    self.want_cancel = False

  def note_cancel_sent(self) -> None:
    self.presses += 1

  def _end_drop(self, cruise_engaged: bool, now_ns: int) -> None:
    if self.drop_pressing and not cruise_engaged and not self.drop_failed:
      carlog.warning({"event": "mazdaEmulationCruiseDrop", "stage": "dropped", "presses": self.presses,
                      "afterS": round((now_ns - self.drop_ns) * 1e-9, 2)})
    self.drop_ns = None
    self.drop_pressing = False
    self.drop_failed = False
    self.presses = 0

  def update(self, *, master: bool, cruise_engaged: bool, brake: bool, gas: bool, standstill: bool, can_valid: bool,
             enabled: bool, long_active: bool, mrcc_switching: bool, now_ns: int, v_ego: float) -> EmulationFrames:
    allowed = self.panda.update(cruise_engaged, brake, not standstill, can_valid, now_ns)
    self.want_cancel = False
    if gas:
      self.gas_ns = now_ns
    if enabled:
      self.disengaged_ns = None
    elif self.enabled_prev or self.disengaged_ns is None:
      self.disengaged_ns = now_ns
    self.enabled_prev = enabled

    if not master or not cruise_engaged:
      self.long_was_active = False
      self._end_drop(cruise_engaged, now_ns)
      return EmulationFrames.STANDBY
    if enabled:
      self._end_drop(cruise_engaged, now_ns)
      if brake:
        return EmulationFrames.STANDBY
      if long_active and not gas:
        self.long_was_active = True
        return EmulationFrames.COMMAND
      gas_recent = self.gas_ns is not None and now_ns - self.gas_ns < GAS_RELEASE_NS
      if allowed and (not standstill or gas_recent):
        self.long_was_active = True
        return EmulationFrames.KEEPALIVE
      return EmulationFrames.STANDBY

    # openpilot has let go of the car's cruise
    if not self.long_was_active or standstill or brake:
      return EmulationFrames.STANDBY
    if self.drop_ns is None:
      self.drop_ns = now_ns
    if not self.drop_failed and not mrcc_switching:
      if now_ns - self.drop_ns >= CANCEL_UNTIL_NS:
        self.drop_failed = True
        carlog.error({"event": "mazdaEmulationCruiseDropFailed", "presses": self.presses, "vEgo": round(v_ego, 2)})
      else:
        self.want_cancel = now_ns - self.disengaged_ns >= CANCEL_AFTER_NS
        if self.want_cancel and not self.drop_pressing:
          # the cruise outlived openpilot by CANCEL_AFTER_NS: not the car's own drop (a disengage by brake or CANCEL)
          self.drop_pressing = True
          carlog.warning({"event": "mazdaEmulationCruiseDrop", "stage": "cancel", "vEgo": round(v_ego, 2),
                          "keepalive": allowed})
    if allowed and now_ns - self.disengaged_ns < KEEPALIVE_UNTIL_NS:
      return EmulationFrames.KEEPALIVE
    return EmulationFrames.STANDBY
