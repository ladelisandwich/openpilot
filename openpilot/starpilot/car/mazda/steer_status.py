"""What the driver is told when this car's steering is gone but openpilot is engaged, and around the car camera's fault
in lateral-only (the Torque Interceptor + radar emulation car, safety param 265; MazdaSelfdrive.aol_cues runs it).

The panda refuses all of this car's steering while the car's own windshield camera reports its fault (CAM_LKAS
ERR_BIT_1, mazda_stock_aol.h), engaged too, and clears its lateral-only token and boot grant. selfdrived keeps openpilot
engaged on gas and brake through such a refusal (starpilot/car/mazda/aol.lateral_withdrawal_excused) and keeps asking for
steering, which comes back by itself when the camera recovers. On route 00000050 (2026-12-17) three engagements in such a
fault ran 5-41 s with gas and brake and no steering and said nothing (07:40:56, 07:41:43, 07:43:51), the startup arm was
refused silently (07:40:45.8), and a brake at 07:42:23.9 ended steering with only the disengage chime: the latch had been
lost while engaged at 07:41:43.8.

warning (before AolCues, so its cues wait behind it): engaged, lateral wanted and not active for STEER_UNAVAILABLE_NS,
  or at once when steering that was active within STEER_LOSS_RECENT_NS goes with the camera's fault shown: an orange
  "Steering Unavailable" / "Car Camera: Take the Wheel" ("Take the Wheel" without the camera), Priority.MID, the
  steer-required dash warning and warningSoft for the first STEER_WARNING_SOUND_NS of the episode, then silent, re-added
  every frame and retired the frame it ends. Never with a soft or immediate disable event (their own alerts speak). An
  episode ends at a disengage, or when steering has been back STEER_ON_AFTER_NS while still engaged: then one "Steering
  Resumed", with LATCH_DOWN_TEXT while the always-on latch is down (after a camera loss above 7 mph it is: card drops
  it at the refused wire and the panda clears its token), when the next brake or CANCEL ends steering instead of
  leaving it to lateral-only. "Steering Assist On" is AolCues' word for the latch rising. A shorter return keeps the
  episode: no second sound.
cues (after AolCues): mid, normal, LOW, prompt, AolCues' rules (wait at most CUE_DEFER_NS while another alert is up,
  retired when one appears):
  E1 the latch falls while not engaged with the camera's fault shown: AolCues' own Off cue (steering was active) is
     renamed "Car Camera Unavailable"; otherwise (a refused startup arm or MAIN press) one "Steering Assist Off" / "Car
     Camera Unavailable" per camera episode.
  E2 the latch falls while engaged (MAIN on, D, CAN valid, AOL on, no MAIN/LKAS/CANCEL press within 1 s): remembered.
  E3 the next disengage after E2 with steering active within 2 s, no soft/immediate disable event and no MAIN/LKAS press
     within 1 s (a brake or a CANCEL, which otherwise keep lateral-only going): "Steering Assist Off" / REARM_HINT ("Car
     Camera Unavailable" while the fault is still shown).
  E4 the camera's fault clear for CAMERA_CLEAR_NS after a lost latch, not engaged, the latch down: one "Steering Assist
     Available" / REARM_HINT. Engaged at that moment: nothing (the Resumed cue, and E3 at the disengage).

ti_warning (after warning, before AolCues): the Torque Interceptor stops steering while openpilot steers. card publishes
  the TI's fault as carState.carFaultedNonCritical (opendbc mazda carstate.ti_fault: DISCOVER/OFF or a violation or
  error code, once it has run or has sent 3 s without running). The panda reads only the TI's torque and
  steerFaultTemporary needs LKAS_BLOCK, so above about 30-40 mph nothing else said so: 0000004f--e5d1402902--6 (12-13)
  20:07:16.407-47.706, 31 s of 0x33 TK_WLOAD at 44-60 mph, engaged, with only a 2 s "Turn Exceeds Steering Limit" at
  20:07:27. There openpilot keeps steering on the car's own lane-keep channel (LKAS_EFFECTIVE about 0.9 of the command):
  reduced, not gone. While lateral is active (selfdrived's axis decision, engaged or lateral-only) and the fault has
  lasted STEER_UNAVAILABLE_NS: an orange "Steering Reduced" / "Torque Interceptor Fault: Keep Hands On", Priority.MID
  with warningSoft and the steer-required dash warning for the first STEER_WARNING_SOUND_NS of the episode, then
  Priority.LOWER and silent, so "Turn Exceeds Steering Limit", driver-monitoring and lane-change prompts show over it.
  Re-added every frame lateral is active (inside an episode without a new debounce) and retired the frame it is not.
  Never with a soft or immediate disable event. The episode ends when the fault has been clear STEER_ON_AFTER_NS,
  steering or not: the warning is held until then (route 00000099 tripped again 0.14-0.58 s after four of its returns),
  then one "Steering Resumed" if steering (LATCH_DOWN_TEXT while the always-on latch is down). One sound per episode: a
  TI that stays off does not nag. Where LKAS_BLOCK is set (low speed) steerFaultTemporary withdraws lateral and its own
  alerts speak. Warn only: no event, no state.
"""
from copy import copy

from opendbc.car import structs
from openpilot.selfdrive.selfdrived.events import ET, Alert, AlertSize, AlertStatus, AudibleAlert, EventName, Priority, \
                                                VisualAlert

DRIVE = structs.CarState.GearShifter.drive
BUTTON_CANCEL = EventName.buttonCancel  # car_events adds it for every CANCEL press on this car

STEER_UNAVAILABLE_NS = 500_000_000      # engaged without steering this long: warn (engagement acks took at most 99 ms)
STEER_LOSS_RECENT_NS = 1_000_000_000    # steering active this recently and the camera's fault shown: warn at once
STEER_WARNING_SOUND_NS = 2_000_000_000  # the warning's sound and dash warning, from the episode's start
STEER_ON_AFTER_NS = 1_000_000_000       # steering back this long while engaged: the episode ends, "Steering Resumed"
CAMERA_CLEAR_NS = 1_000_000_000         # the fault clear this long: the camera episode is over (E4)
TOGGLE_NS = 1_000_000_000               # selfdrive_hooks.AOL_DRIVER_TOGGLE_NS: a MAIN/LKAS press (AolCues.toggle_ns) or a
                                        # CANCEL this recent explains a latch drop (a mapped AOL action)
CUE_RECENT_NS = 2_000_000_000           # selfdrive_hooks.AOL_OFF_RECENT_NS
CUE_DEFER_NS = 3_000_000_000            # selfdrive_hooks.AOL_CUE_DEFER_NS
ON_SECONDS = 1.5                        # selfdrive_hooks.AOL_ON_SECONDS
OFF_SECONDS = 2.0                       # selfdrive_hooks.AOL_OFF_SECONDS

WARNING_EVENT = 'mazdaSteerWarning'     # the warning's own event type: retiring a cue never retires it
WARNING_ALERT = 'mazdaSteerUnavailable/warning'
CUE_EVENT = 'mazdaSteerCue'
ON_ALERT = 'mazdaSteerOn/notification'
OFF_ALERT = 'mazdaSteerOff/notification'
AVAILABLE_ALERT = 'mazdaSteerAvailable/notification'
TI_WARNING_EVENT = 'mazdaTiWarning'     # the Torque Interceptor warning's own event type
TI_WARNING_ALERT = 'mazdaTiDropout/warning'
TI_ON_ALERT = 'mazdaTiResumed/notification'
CUE_ALERTS = (ON_ALERT, OFF_ALERT, AVAILABLE_ALERT, TI_ON_ALERT)

CAMERA_TEXT = "Car Camera Unavailable"
REARM_HINT = "Cycle MAIN while moving, or press SET"  # AolCues' Off cue's text2
LATCH_DOWN_TEXT = "Brake or CANCEL Ends Steering"     # the Resumed cue's text2 while the always-on latch is down
TI_TEXT = ("Steering Reduced", "Torque Interceptor Fault: Keep Hands On")


def _warning(camera: bool, sound: bool) -> Alert:
  alert = Alert("Steering Unavailable", "Car Camera: Take the Wheel" if camera else "Take the Wheel", AlertStatus.userPrompt,
                AlertSize.mid, Priority.MID, VisualAlert.steerRequired if sound else VisualAlert.none,
                AudibleAlert.warningSoft if sound else AudibleAlert.none, .2)
  alert.alert_type, alert.event_type = WARNING_ALERT, WARNING_EVENT
  return alert


def _ti_warning(sound: bool) -> Alert:
  # after the sound LOWER: every LOW-or-higher alert ("Turn Exceeds Steering Limit", driver monitoring) shows over it
  alert = Alert(*TI_TEXT, AlertStatus.userPrompt, AlertSize.mid, Priority.MID if sound else Priority.LOWER,
                VisualAlert.steerRequired if sound else VisualAlert.none,
                AudibleAlert.warningSoft if sound else AudibleAlert.none, .2)
  alert.alert_type, alert.event_type = TI_WARNING_ALERT, TI_WARNING_EVENT
  return alert


def _cue(alert_type: str, text1: str, text2: str, seconds: float) -> Alert:
  alert = Alert(text1, text2, AlertStatus.normal, AlertSize.mid if text2 else AlertSize.small, Priority.LOW,
                VisualAlert.none, AudibleAlert.prompt, seconds)
  alert.alert_type, alert.event_type = alert_type, CUE_EVENT
  return alert


def _busy(alerts) -> bool:
  return any(a.priority >= Priority.LOW or a.audible_alert != AudibleAlert.none or a.alert_status != AlertStatus.normal or
             a.visual_alert != VisualAlert.none for a in alerts if a.alert_type not in CUE_ALERTS)


def _disable_event(events) -> bool:
  return events.contains(ET.IMMEDIATE_DISABLE) or events.contains(ET.SOFT_DISABLE)


class SteeringStatus:
  """MazdaSelfdrive.aol_cues sets `sm` and `car_state_ns` each frame; `camera_reader(sm, car_state_ns)` reads the camera's
  fault (MazdaSelfdrive.camera_fault), only when a decision needs it. Calls are positional: this runs every frame."""
  def __init__(self, aol_off_alert: str, camera_reader):
    self.aol_off_alert = aol_off_alert  # AolCues' Off cue, renamed for the camera (E1)
    self.camera_reader = camera_reader
    self.sm = None
    self.car_state_ns = 0
    self.lat_ns = 0              # lateral active, last seen
    self.engaged_lat_ns = 0      # lateral active while engaged, last seen
    self.unavailable_ns = 0      # engaged, lateral wanted and not active: since (0: not now)
    self.episode_ns = 0          # a warning episode (shown): its start, for the sound (0: none)
    self.on_ns = 0               # steering back, engaged, inside an episode: since
    self.camera_text_ns = 0      # the warning last saw the camera's fault (its text stays CAMERA_CLEAR_NS after it)
    self.warning_live = False    # the warning was handed to the AlertManager last frame
    self.enabled = False
    self.latch = None            # the accepted intent's lateralArmed last seen; None until one is seen
    self.cancel_ns = 0           # the last CANCEL press
    self.camera_lost = False     # the latch fell while the camera's fault was shown (E1, E2)
    self.latch_lost_engaged = False  # the latch fell while engaged (E2)
    self.episode_cued = False    # a camera Off cue was given in this camera episode
    self.clear_ns = 0            # the camera's fault clear since, while an episode is open (0: shown or not tracked)
    self.clear_checked = False   # E4 looked at this clear
    self.due = None              # (alert_type, text1, text2, seconds, since_ns): a cue to show once nothing is up
    self.cue_live = False
    self.ti_since_ns = 0         # the TI's fault while steering, no episode open: since (0: not now)
    self.ti_episode_ns = 0       # a TI warning episode (shown): its start, for the sound (0: none)
    self.ti_clear_ns = 0         # the TI's fault clear since, while an episode is open (0: faulted)
    self.ti_live = False         # the TI warning was handed to the AlertManager last frame

  def camera(self) -> bool:
    return self.camera_reader(self.sm, self.car_state_ns)

  def warning(self, alerts, clear_event_types, enabled, desired_lateral, lateral_active, events, now_ns):
    """Before AolCues: add this frame's warning, if any."""
    if lateral_active:
      self.lat_ns = now_ns
      if enabled:
        self.engaged_lat_ns = now_ns
    if self.episode_ns:
      if not enabled:
        self.episode_ns = self.on_ns = self.camera_text_ns = 0
      elif not lateral_active:
        self.on_ns = 0
      elif not self.on_ns:
        self.on_ns = now_ns
      elif now_ns - self.on_ns >= STEER_ON_AFTER_NS:
        self.episode_ns = self.on_ns = self.camera_text_ns = 0
        self.due = (ON_ALERT, "Steering Resumed", "", ON_SECONDS, now_ns)  # text2 by the latch when shown (cues)
    shown = False
    if enabled and desired_lateral and not lateral_active:
      self.unavailable_ns = self.unavailable_ns or now_ns
      shown = bool((self.episode_ns or now_ns - self.unavailable_ns >= STEER_UNAVAILABLE_NS or
                    self.engaged_lat_ns and now_ns - self.engaged_lat_ns <= STEER_LOSS_RECENT_NS and self.camera()) and
                   not _disable_event(events))
    elif self.unavailable_ns:
      self.unavailable_ns = 0
    if shown:
      self.episode_ns = self.episode_ns or now_ns
      self.warning_live = True
      if self.camera():
        self.camera_text_ns = now_ns
      # the camera's text stays a moment after its fault clears: the panda grants steering about 0.1 s later (50--1
      # 07:41:57.722 -> .820), so the text does not flick to "Take the Wheel" just before the warning goes
      camera_text = bool(self.camera_text_ns and now_ns - self.camera_text_ns <= CAMERA_CLEAR_NS)
      return [*alerts, _warning(camera_text, now_ns - self.episode_ns < STEER_WARNING_SOUND_NS)]
    if self.warning_live:
      self.warning_live = False
      clear_event_types.add(WARNING_EVENT)
    return alerts

  def ti_warning(self, alerts, clear_event_types, CS, lateral_active, events, now_ns):
    """After warning, before AolCues: add this frame's Torque Interceptor warning, if any. `CS` is the carState
    selfdrived is processing (carFaultedNonCritical: the TI's fault), `lateral_active` selfdrived's axis decision.
    MazdaSelfdrive.aol_cues skips the call on the frames this first branch returns from with nothing open."""
    if not self.ti_episode_ns:
      if not lateral_active or not CS.carFaultedNonCritical:
        # steering with the TI running, or not steering (then the carState is not read)
        self.ti_since_ns = 0
        return alerts
      self.ti_since_ns = self.ti_since_ns or now_ns
      if now_ns - self.ti_since_ns < STEER_UNAVAILABLE_NS or _disable_event(events):
        return alerts
      self.ti_episode_ns, self.ti_since_ns = now_ns, 0
    else:
      if CS.carFaultedNonCritical:
        self.ti_clear_ns = 0
      elif not self.ti_clear_ns:
        self.ti_clear_ns = now_ns
      elif now_ns - self.ti_clear_ns >= STEER_ON_AFTER_NS:  # the TI back long enough: the episode ends, steering or not
        self.ti_episode_ns = self.ti_clear_ns = 0
        if lateral_active:
          self.due = (TI_ON_ALERT, "Steering Resumed", "", ON_SECONDS, now_ns)  # text2 by the latch when shown (cues)
      if not (self.ti_episode_ns and lateral_active) or _disable_event(events):
        if self.ti_live:
          self.ti_live = False
          clear_event_types.add(TI_WARNING_EVENT)
        return alerts
    self.ti_live = True
    return [*alerts, _ti_warning(now_ns - self.ti_episode_ns < STEER_WARNING_SOUND_NS)]

  def cues(self, alerts, before, clear_event_types, kw, aol_enabled, aol_cue):
    """After AolCues: `alerts` is its result, `before` what it was given, `kw` AolCues' keyword arguments, `aol_cue` it
    (its MAIN/LKAS press time and last steering time). Renames its Off cue for the camera and adds this frame's own cue,
    if any."""
    intent, enabled, events = kw['intent'], kw['enabled'], kw['events']
    latch = bool(intent.lateralArmed) if intent is not None else None
    if (alerts is before and enabled == self.enabled and (latch is None or latch == self.latch) and
        not (self.due or self.cue_live or self.camera_lost or self.latch_lost_engaged or self.episode_cued or
             self.clear_ns or self.clear_checked)):
      # most frames: no edge, nothing open, nothing to show. Only a CANCEL press is remembered while engaged and armed
      # (the one state where it can explain a latch drop, E2)
      if enabled and latch and BUTTON_CANCEL in events.names:
        self.cancel_ns = kw['now_ns']
      return alerts
    CS, now_ns = kw['CS'], kw['now_ns']
    camera = self.camera
    if BUTTON_CANCEL in events.names:
      self.cancel_ns = now_ns
    toggle_ns, aol_last_active_ns = aol_cue.toggle_ns, aol_cue.last_active_ns
    if (self.camera_lost or self.latch_lost_engaged) and not CS.cruiseState.available:
      self.camera_lost = self.latch_lost_engaged = False  # MAIN off: the driver's own action
    if latch is not None and self.latch is not None and latch != self.latch:
      if latch:
        self.latch_lost_engaged = False
        if self.camera_lost and not camera():
          self.camera_lost = False
      elif aol_enabled and self._steering_expected(CS):
        if enabled:
          if now_ns - max(toggle_ns, self.cancel_ns) > TOGGLE_NS:  # E2
            self.latch_lost_engaged = True
            self.camera_lost = self.camera_lost or camera()
        elif camera():  # E1
          self.camera_lost = True
          if (not self.episode_cued and not _disable_event(events) and
              not (aol_last_active_ns and now_ns - aol_last_active_ns <= CUE_RECENT_NS)):
            self.due = (OFF_ALERT, "Steering Assist Off", CAMERA_TEXT, OFF_SECONDS, now_ns)
          self.episode_cued = True
    if latch is not None:
      self.latch = latch
    if self.enabled and not enabled:  # E3
      if (self.latch_lost_engaged and latch is False and aol_enabled and self._steering_expected(CS) and
          self.lat_ns and now_ns - self.lat_ns <= CUE_RECENT_NS and now_ns - toggle_ns > TOGGLE_NS and
          not _disable_event(events)):
        faulted = camera()
        self.due = (OFF_ALERT, "Steering Assist Off", CAMERA_TEXT if faulted else REARM_HINT, OFF_SECONDS, now_ns)
        if not faulted:
          self.camera_lost = False
      self.latch_lost_engaged = False
    self.enabled = enabled
    if self.camera_lost or self.episode_cued:  # the camera episode's end (E4)
      if camera():
        self.clear_ns, self.clear_checked = 0, False
      elif not self.clear_ns:
        self.clear_ns = now_ns
      elif not self.clear_checked and now_ns - self.clear_ns >= CAMERA_CLEAR_NS:
        self.clear_checked, self.episode_cued = True, False
        if self.camera_lost and not enabled and latch is False and aol_enabled and self._steering_expected(CS):
          self.camera_lost = False
          self.due = (AVAILABLE_ALERT, "Steering Assist Available", REARM_HINT, OFF_SECONDS, now_ns)
    elif self.clear_ns or self.clear_checked:
      self.clear_ns, self.clear_checked = 0, False

    if alerts is not before and alerts and alerts[-1].alert_type == self.aol_off_alert and (self.camera_lost or camera()):
      renamed = copy(alerts[-1])  # E1: AolCues' Off cue for a drop the camera's fault explains
      renamed.alert_text_2 = CAMERA_TEXT
      alerts = [*alerts[:-1], renamed]
      self.episode_cued = True

    if self.due is None and not self.cue_live:
      return alerts
    frame = kw['frame']
    shown = [entry.alert for entry in kw['entries']
             if entry.alert is not None and entry.active(frame) and entry.alert.event_type not in clear_event_types]
    busy = _busy(alerts) or _busy(shown)
    self.cue_live = any(alert.alert_type in CUE_ALERTS for alert in shown)
    if busy and self.cue_live:
      clear_event_types.add(CUE_EVENT)
    if self.due is None:
      return alerts
    alert_type, text1, text2, seconds, since_ns = self.due
    still = (enabled and kw['lateral_active'] if alert_type == ON_ALERT else kw['lateral_active'] if alert_type == TI_ON_ALERT else
             not enabled and latch is False and self._steering_expected(CS))
    if not still or now_ns - since_ns > CUE_DEFER_NS:
      self.due = None
    elif not busy:
      self.due, self.cue_live = None, True
      if alert_type in (ON_ALERT, TI_ON_ALERT) and latch is False:
        text2 = LATCH_DOWN_TEXT
      return [*alerts, _cue(alert_type, text1, text2, seconds)]
    return alerts

  @staticmethod
  def _steering_expected(CS) -> bool:
    return bool(CS.cruiseState.available and CS.canValid and not CS.canTimeout and CS.gearShifter == DRIVE)
