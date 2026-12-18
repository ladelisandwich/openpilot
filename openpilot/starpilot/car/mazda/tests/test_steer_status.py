"""What the driver is told when steering is gone while engaged, around the car camera's fault in lateral-only, and when
the Torque Interceptor drops out while openpilot steers (starpilot/car/mazda/steer_status.py, run from
MazdaSelfdrive.aol_cues with AolCues; TI + radar emulation only).

Route 00000050 (2026-12-17), the car camera faulted 07:40:38-07:41:57.7, 07:43:33-07:45:03.4 and 07:51:18-07:52:00.3:
three engagements in it had gas and brake and no steering for 5-41 s with no message, the startup arm was refused
silently at 07:40:45.8, and the brake at 07:42:23.9 ended steering (the latch was lost while engaged at 07:41:43.8) with
only the disengage chime.

Route 0000004f seg 6 (2026-12-13): the Torque Interceptor was OFF with 0x33 TK_WLOAD 20:07:16.407-47.706 (31.3 s) at 44-60
mph while openpilot was engaged and steering; the only alert was a 2 s "Turn Exceeds Steering Limit" at 20:07:27.107."""
from pathlib import Path
from types import SimpleNamespace as NS

from opendbc.car import structs
from openpilot.cereal import messaging
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import (Alert, AlertSize, AlertStatus, AudibleAlert, EventName, Events, Priority,
                                                   VisualAlert)
from openpilot.starpilot.car.mazda.selfdrive_hooks import MazdaSelfdrive
from openpilot.starpilot.car.mazda.steer_status import LATCH_DOWN_TEXT, REARM_HINT
from opendbc.car.mazda.values import MazdaSafetyFlags

ButtonType = structs.CarState.ButtonEvent.Type
TI_RE_FLAGS = int(MazdaSafetyFlags.GEN1 | MazdaSafetyFlags.TORQUE_INTERCEPTOR | MazdaSafetyFlags.RADAR_EMULATION |
                  MazdaSafetyFlags.HYBRID_LONG)
CAMERA_WARNING = ('Steering Unavailable', 'Car Camera: Take the Wheel')
TI_WARNING = ('Steering Reduced', 'Torque Interceptor Fault: Keep Hands On')
TI_TYPE, TI_RESUMED_TYPE, S3_RESUMED_TYPE = 'mazdaTiDropout/warning', 'mazdaTiResumed/notification', 'mazdaSteerOn/notification'
REPO = Path(__file__).resolve().parents[5]


class Params:
  def get_bool(self, key):
    return False


def ti_re():
  from opendbc.car.mazda.stock_aol import TI_RE_SAFETY_PARAM
  cp = structs.CarParams(brand='mazda', carFingerprint='MAZDA_CX9_2021', flags=TI_RE_FLAGS)
  cp.openpilotLongitudinalControl = cp.pcmCruise = True
  cp.transmissionType = structs.CarParams.TransmissionType.automatic
  cp.fingerprintSource = structs.CarParams.FingerprintSource.fw
  cp.alternativeExperience = 32
  cp.safetyConfigs = [structs.CarParams.SafetyConfig(safetyModel=structs.CarParams.SafetyModel.mazda, safetyParam=TI_RE_SAFETY_PARAM)]
  return cp


class SM:
  """selfdrived's SubMaster: card's starpilotCarState for the carState of this step."""
  def __init__(self, now, camera):
    message = messaging.new_message('starpilotCarState', valid=True, logMonoTime=now)
    message.starpilotCarState.sourceCarStateMonoTime = now
    message.starpilotCarState.lateralAuthorityUnavailable = camera
    self.companion = message.as_reader().starpilotCarState
    self.seen = self.valid = {'starpilotCarState': True}

  def __getitem__(self, service):
    return self.companion


def alert(text1, status, priority, sound, event_type, alert_type, seconds=.2, size=AlertSize.mid):
  a = Alert(text1, '', status, size, priority, VisualAlert.none, sound, seconds)
  a.alert_type, a.event_type = alert_type, event_type
  return a


ENGAGE = alert('', AlertStatus.normal, Priority.MID, AudibleAlert.engage, 'enable', 'buttonEnable/enable', size=AlertSize.none)
DISENGAGE = alert('', AlertStatus.normal, Priority.MID, AudibleAlert.disengage, 'userDisable', 'pedalPressed/userDisable',
                  size=AlertSize.none)
CRITICAL = alert('TAKE CONTROL IMMEDIATELY', AlertStatus.critical, Priority.HIGHEST, AudibleAlert.warningImmediate,
                 'immediateDisable', 'controlsMismatch/immediateDisable', 2.)
SOFT = alert('TAKE CONTROL IMMEDIATELY', AlertStatus.userPrompt, Priority.MID, AudibleAlert.warningSoft, 'softDisable',
             'steerTempUnavailable/softDisable', 2., size=AlertSize.full)
STEER_SATURATED = Alert('Take Control', 'Turn Exceeds Steering Limit', AlertStatus.userPrompt, AlertSize.mid, Priority.LOW,
                        VisualAlert.steerRequired, AudibleAlert.promptRepeat, 2.)
STEER_SATURATED.alert_type, STEER_SATURATED.event_type = 'steerSaturated/warning', 'warning'


class Drive:
  """MazdaSelfdrive.aol_cues fed as selfdrived feeds it (selfdrived.update_alerts), one 10 ms step at a time, into a real
  AlertManager. Records what the driver gets: every shown alert's texts and sound per step. `ti`: the carState's
  carFaultedNonCritical (card's Torque Interceptor fault)."""
  def __init__(self, cp=None):
    self.hooks = MazdaSelfdrive(cp if cp is not None else ti_re(), Params())
    self.am, self.frame, self.now = AlertManager(), 0, 10_000_000_000
    self.log = []  # (t_s, text1, text2, sound, status, visual, priority, alert_type, size)
    self.camera = False

  def step(self, *, enabled=False, active=False, armed=True, desired=None, main=True, gear='drive', can_valid=True,
           events=(), alerts=(), buttons=(), seconds=0.01, aol_enabled=True, ti=False):
    for _ in range(max(1, round(seconds * 100))):
      self.frame += 1
      self.now += 10_000_000
      clear = set()
      cs = structs.CarState(canValid=can_valid, canTimeout=not can_valid, gearShifter=gear, vEgo=20., carFaultedNonCritical=ti)
      cs.cruiseState.available = main
      cs.buttonEvents = [structs.CarState.ButtonEvent(type=b, pressed=True) for b in buttons]
      cs = cs.as_reader()
      ev = Events()
      for name in events:
        ev.add(name)
      self.hooks.lateral_only_inhibit(cs, active=enabled, armed=armed)
      out = self.hooks.aol_cues(list(alerts), clear, CS=cs, intent=NS(lateralArmed=armed), enabled=enabled,
                                lateral_active=active, events=ev, entries=tuple(self.am.alerts.values()),
                                frame=self.frame, now_ns=self.now,
                                desired_lateral=bool(enabled or armed) if desired is None else desired,
                                sm=SM(self.now, self.camera), car_state_ns=self.now, aol_enabled=aol_enabled)
      self.am.add_many(self.frame, out)
      self.am.process_alerts(self.frame, clear)
      a = self.am.current_alert
      self.log.append((round((self.now - 10_000_000_000) / 1e9, 2), a.alert_text_1, a.alert_text_2, a.audible_alert,
                       a.alert_status, a.visual_alert, a.priority, a.alert_type, a.alert_size))
    return self.am.current_alert

  def texts(self, since=0):
    """The distinct shown messages, in order (consecutive repeats once)."""
    out = []
    for _, t1, t2, *_ in self.log[since:]:
      if t1 and (not out or out[-1] != (t1, t2)):
        out.append((t1, t2))
    return out

  def sounds(self, kind, since=0):
    """Onsets of a sound (a step with it after a step without)."""
    flags = [entry[3] == kind for entry in self.log[since:]]
    return sum(1 for i, f in enumerate(flags) if f and (i == 0 or not flags[i - 1]))


def engaged_without_steering(d, seconds, **kw):
  return d.step(enabled=True, active=False, armed=False, seconds=seconds, **kw)


# ---- S3: engaged without steering --------------------------------------------------------------------------------------

def test_a_normal_engagement_says_nothing_new():
  d = Drive()
  d.step(armed=False, seconds=1)
  d.step(enabled=True, armed=True, alerts=[ENGAGE])  # SET: the engage chime
  d.step(enabled=True, armed=True, seconds=0.3)      # the panda grants lateral within 99 ms; a slow one: 0.3 s
  d.step(enabled=True, active=True, armed=True, seconds=5)
  assert d.texts() == [] and d.sounds(AudibleAlert.warningSoft) == 0


def test_engaged_without_steering_warns_after_half_a_second_with_the_camera_text():
  # 50--0 07:40:56.690: SET during the camera's fault, gas and brake, no steering
  d = Drive()
  d.camera = True
  d.step(armed=False, seconds=1)
  d.step(enabled=True, armed=False, alerts=[ENGAGE])
  start = len(d.log)
  engaged_without_steering(d, 0.48)
  assert d.texts(start) == []                                   # the engage chime first, then nothing yet
  current = engaged_without_steering(d, 0.04)
  assert (current.alert_text_1, current.alert_text_2) == CAMERA_WARNING
  assert (current.alert_status, current.alert_size, current.priority) == (AlertStatus.userPrompt, AlertSize.mid, Priority.MID)
  assert current.audible_alert == AudibleAlert.warningSoft and current.visual_alert == VisualAlert.steerRequired
  first = next(i for i, e in enumerate(d.log) if e[1] == 'Steering Unavailable')
  assert d.log[first][0] == 1.51  # 0.5 s after the engagement at 1.01
  engaged_without_steering(d, 90)                               # 41 s at 07:43:51; it stays for as long as it lasts
  assert all(e[1:3] == CAMERA_WARNING for e in d.log[first:])
  sounding = [e for e in d.log[first:] if e[3] == AudibleAlert.warningSoft]
  assert len(sounding) == 200 and d.sounds(AudibleAlert.warningSoft) == 1    # 2 s of sound, once
  assert all(e[5] == VisualAlert.none for e in d.log[first + 200:])          # the dash warning with it, then quiet
  d.step(enabled=False, armed=False, alerts=[DISENGAGE])        # CANCEL: retired at the disengage
  assert d.step(armed=False).alert_text_1 == ''


def test_without_the_camera_it_says_take_the_wheel():
  d = Drive()
  d.step(enabled=True, armed=True, active=True, seconds=2)
  current = d.step(enabled=True, armed=True, active=False, seconds=0.6)
  assert (current.alert_text_1, current.alert_text_2) == ('Steering Unavailable', 'Take the Wheel')


def test_a_camera_loss_of_active_steering_warns_at_once():
  # 50--3 07:43:33.020 (emulation) and 50--10 07:51:18.319 (MRCC): steering on, the camera's fault, the panda refuses
  d = Drive()
  d.step(enabled=True, armed=True, active=True, seconds=5)
  d.camera = True
  current = d.step(enabled=True, armed=True, active=False)
  assert (current.alert_text_1, current.alert_text_2) == CAMERA_WARNING and current.audible_alert == AudibleAlert.warningSoft
  # the camera's frame one step after the refusal (the wire came first at 07:43:33): still at once, one step later
  d = Drive()
  d.step(enabled=True, armed=True, active=True, seconds=5)
  assert d.step(enabled=True, armed=True, active=False).alert_text_1 == ''
  d.camera = True
  assert d.step(enabled=True, armed=True, active=False).alert_text_1 == 'Steering Unavailable'


def test_steering_back_retires_it_and_says_steering_resumed_after_a_second():
  # 50--1: the camera recovered 07:41:57.722, engaged steering came back at .820 by itself. The latch had dropped at
  # 07:41:43.818 and stayed down, so the brake at 07:42:23.9 ended steering: not "Steering Assist On" (AolCues' word for
  # the latch rising, after which a brake leaves lateral-only steering) but what the next brake or CANCEL will do
  d = Drive()
  d.camera = True
  engaged_without_steering(d, 3)
  d.camera = False
  assert d.step(enabled=True, active=True, armed=False).alert_text_1 == ''   # retired the step steering is back
  start = len(d.log)
  d.step(enabled=True, active=True, armed=False, seconds=0.98)
  assert d.texts(start) == []
  d.step(enabled=True, active=True, armed=False, seconds=2)
  assert d.texts(start) == [('Steering Resumed', LATCH_DOWN_TEXT)]
  resumed = next(e for e in d.log[start:] if e[1] == 'Steering Resumed')
  assert resumed[3] == AudibleAlert.prompt and resumed[4] == AlertStatus.normal
  d.step(enabled=True, active=True, armed=False, seconds=10)
  assert d.texts(start) == [('Steering Resumed', LATCH_DOWN_TEXT)]
  # the latch kept through the loss (card keeps it below 7 mph): a brake or CANCEL leaves lateral-only steering
  d = Drive()
  d.step(enabled=True, active=True, armed=True, seconds=2)
  d.step(enabled=True, active=False, armed=True, seconds=1)
  start = len(d.log)
  d.step(enabled=True, active=True, armed=True, seconds=2)
  assert d.texts(start) == [('Steering Resumed', '')]


def test_the_camera_text_holds_through_the_gap_before_steering_returns():
  # 50--1: the camera's fault cleared at 07:41:57.722, the panda granted steering at .820
  d = Drive()
  d.camera = True
  engaged_without_steering(d, 3)
  d.camera = False
  current = engaged_without_steering(d, 0.1)
  assert (current.alert_text_1, current.alert_text_2) == CAMERA_WARNING
  # still without steering a second after the camera cleared: no longer the camera's doing
  current = engaged_without_steering(d, 1)
  assert (current.alert_text_1, current.alert_text_2) == ('Steering Unavailable', 'Take the Wheel')


def test_a_short_return_keeps_the_episode_no_second_sound_and_no_on_cue():
  d = Drive()
  d.camera = True
  engaged_without_steering(d, 3)
  d.step(enabled=True, active=True, armed=False, seconds=0.5)   # the panda grants it for half a second
  current = engaged_without_steering(d, 0.01)
  assert current.alert_text_1 == 'Steering Unavailable' and current.audible_alert == AudibleAlert.none
  engaged_without_steering(d, 5)
  assert d.sounds(AudibleAlert.warningSoft) == 1 and 'Steering Resumed' not in [t1 for t1, _ in d.texts()]


def test_nothing_after_a_disengage_and_nothing_for_overrides_or_lateral_only():
  d = Drive()
  d.camera = True
  engaged_without_steering(d, 2)
  d.step(enabled=False, armed=False, active=False, alerts=[DISENGAGE])
  d.step(enabled=False, armed=False, active=False, seconds=3)
  assert d.texts() == [CAMERA_WARNING]                         # no On cue, nothing more
  d = Drive()
  d.step(enabled=True, armed=True, active=True, seconds=20)      # steering pressed: the panda still permits, active
  d.step(armed=True, active=False, seconds=3)                    # lateral-only, paused (a stop): not engaged
  d.step(enabled=True, armed=True, desired=False, seconds=3)     # lateral not wanted (a TI fault, the DM): its own events
  assert d.texts() == []


def test_never_above_a_safety_alert_and_not_with_a_soft_or_immediate_disable():
  d = Drive()
  d.step(enabled=True, armed=True, active=True, seconds=2)
  d.camera = True
  current = d.step(enabled=True, armed=True, active=False, alerts=[CRITICAL], events=[EventName.controlsMismatch])
  assert current.alert_type == CRITICAL.alert_type
  d = Drive()
  d.step(enabled=True, armed=True, active=True, seconds=2)
  d.step(enabled=True, armed=True, active=False, events=[EventName.commIssue], seconds=1)  # a communication soft disable
  assert d.texts() == []
  d = Drive()
  d.camera = True
  engaged_without_steering(d, 2)
  assert d.step(enabled=True, armed=False, alerts=[CRITICAL]).alert_type == CRITICAL.alert_type  # HIGHEST stays on top


def test_other_cars_have_none_of_it():
  cp = ti_re()
  cp.safetyConfigs[0].safetyParam = 0  # not the TI + radar emulation car
  hooks = MazdaSelfdrive(cp, Params())
  assert hooks.steer_status is None and not hooks.ti_re
  assert hooks.aol_cues(['x'], set(), CS=None, intent=None, enabled=True, lateral_active=False, events=None, entries=(),
                        frame=0, now_ns=0, desired_lateral=True, sm=None, car_state_ns=0, aol_enabled=True) == ['x']


# ---- S4: lateral-only around the camera's fault, and a latch lost while engaged ------------------------------------------

def test_a_refused_startup_arm_says_the_camera_once_per_episode():
  # 50--0 07:40:45.730: the startup arm, the panda refused it (the camera since 07:40:38), the latch fell at .821
  d = Drive()
  d.camera = True
  d.step(armed=False, seconds=2)
  for _ in range(4):  # the arm and its three retries, 2 s apart
    d.step(armed=True, seconds=0.09)
    d.step(armed=False, seconds=1.91)
  assert d.texts() == [('Steering Assist Off', 'Car Camera Unavailable')]
  off = next(e for e in d.log if e[1] == 'Steering Assist Off')
  assert off[3] == AudibleAlert.prompt and off[4] == AlertStatus.normal


def test_a_camera_drop_of_lateral_only_renames_the_off_cue():
  d = Drive()
  d.step(enabled=True, armed=True, active=True, seconds=1)  # armed by an engagement, then disengaged: lateral-only
  d.step(armed=True, active=True, seconds=5)
  d.camera = True
  d.step(armed=True, active=False, seconds=0.1)              # the panda refuses at once
  d.step(armed=False, active=False, seconds=3)               # card drops the latch at the refused wire
  assert d.texts() == [('Steering Assist Off', 'Car Camera Unavailable')]
  # the camera recovers: one Available cue a second later
  d.camera = False
  start = len(d.log)
  d.step(armed=False, seconds=0.98)
  assert d.texts(start) == []
  d.step(armed=False, seconds=3)
  assert d.texts(start) == [('Steering Assist Available', REARM_HINT)]


def test_a_brake_after_an_engagement_that_lost_the_latch_says_steering_assist_off():
  # 50--1/2: SET at 07:41:43.749 in the fault, the latch dropped at .818; the camera back at 07:41:57.7 and steering at
  # .820; the brake at 07:42:23.909: lateral-only does not continue
  def drive(**at_disengage):
    d = Drive()
    d.camera = True
    d.step(armed=False, seconds=2)
    d.step(enabled=True, armed=True, alerts=[ENGAGE])
    d.step(enabled=True, armed=True, seconds=0.06)
    engaged_without_steering(d, 14)                            # the latch fell while engaged (E2)
    d.camera = False
    d.step(enabled=True, active=True, armed=False, seconds=26)
    start = len(d.log)
    events = at_disengage.pop('events', [EventName.pedalPressed])
    buttons = at_disengage.pop('buttons', ())
    kw = {'armed': False, **at_disengage}
    d.step(alerts=[DISENGAGE], events=events, buttons=buttons, **kw)
    d.step(seconds=4, **kw)
    return d.texts(start)
  assert drive() == [('Steering Assist Off', REARM_HINT)]
  assert drive(armed=True) == []                                  # the latch kept: lateral-only goes on
  assert drive(main=False) == []                                  # MAIN off: the driver's own
  assert drive(gear='park') == []
  assert drive(events=[EventName.controlsMismatch]) == []          # an immediate disable speaks for itself
  assert drive(events=[EventName.doorOpen]) == []                  # so does a soft disable
  assert drive(buttons=[ButtonType.lkas]) == []                    # a mapped AOL toggle
  assert drive(aol_enabled=False) == []
  # a CANCEL disengage keeps lateral-only going on any other day: here it does not, and says so
  assert drive(buttons=[ButtonType.cancel], events=[EventName.buttonCancel]) == [('Steering Assist Off', REARM_HINT)]


def test_a_latch_a_cancel_press_drops_while_engaged_is_the_drivers():
  # CANCEL mapped to an always-on lateral action drops the latch while engaged: no Off cue at the disengage after it
  d = Drive()
  d.step(enabled=True, active=True, armed=True, seconds=5)
  d.step(enabled=True, active=True, armed=False, buttons=[ButtonType.cancel], events=[EventName.buttonCancel])
  d.step(enabled=True, active=True, armed=False, seconds=5)
  d.step(armed=False, alerts=[DISENGAGE], events=[EventName.pedalPressed])
  d.step(armed=False, seconds=4)
  assert d.texts() == []


def test_a_cancel_after_a_fault_without_steering_gets_the_available_cue_not_the_off_cue():
  # 50--3/4: SET at 07:43:51.848 in the fault (latch dropped .926), the driver's CANCEL at 07:44:33.222 with no steering
  # all along, the camera back at 07:45:03.423: "Steering Assist Available" a second later
  d = Drive()
  d.camera = True
  d.step(enabled=True, armed=True, alerts=[ENGAGE])
  d.step(enabled=True, armed=True, seconds=0.08)
  engaged_without_steering(d, 41)
  start = len(d.log)
  d.step(armed=False, alerts=[DISENGAGE], buttons=[ButtonType.cancel], events=[EventName.buttonCancel])
  d.step(armed=False, seconds=30)
  assert d.texts(start) == []
  d.camera = False
  d.step(armed=False, seconds=3)
  assert d.texts(start) == [('Steering Assist Available', REARM_HINT)]


def test_no_available_cue_when_engaged_the_latch_is_up_main_is_off_or_the_camera_flickers():
  def recover(**kw):
    d = Drive()
    d.camera = True
    d.step(armed=True, seconds=0.09)
    d.step(armed=False, seconds=2)       # a refused arm: the Off cue
    flicker = kw.pop('flicker', False)
    d.camera = False
    if flicker:
      d.step(armed=False, seconds=0.5)
      d.camera = True
      d.step(armed=False, seconds=1)
      d.camera = False
      d.step(armed=False, seconds=0.5)
      d.camera = True
      d.step(armed=False, seconds=5)
      return d.texts()[1:]
    d.step(seconds=3, **{'armed': False, **kw})
    return d.texts()[1:]
  assert recover() == [('Steering Assist Available', REARM_HINT)]
  assert recover(enabled=True, active=True) == []        # engaged at the recovery: the Resumed cue's business
  assert recover(armed=True, active=True) == [('Steering Assist On', '')]  # re-armed meanwhile: AolCues' On cue only
  assert recover(main=False) == []
  assert recover(gear='park') == []
  assert recover(flicker=True) == []                     # clear for 0.5 s twice: no episode end


def test_cues_wait_for_and_never_sit_above_other_alerts():
  d = Drive()
  d.camera = True
  d.step(armed=False, seconds=1)
  d.step(armed=True, seconds=0.09)
  current = d.step(armed=False, alerts=[CRITICAL], seconds=1)
  assert current.alert_type == CRITICAL.alert_type        # due, held back (the alert's 2 s)
  assert d.step(armed=False, seconds=0.99).alert_type == CRITICAL.alert_type
  d.step(armed=False, seconds=0.5)
  assert d.texts() == [('TAKE CONTROL IMMEDIATELY', ''), ('Steering Assist Off', 'Car Camera Unavailable')]
  d = Drive()
  d.camera = True
  d.step(armed=True, seconds=0.09)
  d.step(armed=False, alerts=[CRITICAL], seconds=3.5)     # held back longer than 3 s: dropped
  d.step(armed=False, seconds=2)
  assert d.texts() == [('TAKE CONTROL IMMEDIATELY', '')]
  # a shown cue is retired as soon as another alert appears
  d = Drive()
  d.camera = True
  d.step(armed=True, seconds=0.09)
  d.step(armed=False, seconds=0.2)
  assert d.log[-1][1] == 'Steering Assist Off'
  assert d.step(armed=False, alerts=[DISENGAGE]).alert_text_1 == ''
  d.step(armed=False, seconds=3)
  assert d.texts() == [('Steering Assist Off', 'Car Camera Unavailable')]


# ---- the Torque Interceptor's dropout while openpilot steers ----------------------------------------------------------

def first(d, alert_type, since=0):
  """The log index of the first step showing `alert_type` from `since` on."""
  return next(i for i in range(since, len(d.log)) if d.log[i][7] == alert_type)


def steer(d, seconds, ti=False, enabled=True, **kw):
  return d.step(enabled=enabled, active=True, armed=kw.pop('armed', True), ti=ti, seconds=seconds, **kw)


def lateral_only(d):
  """Armed by an engagement (silent), then the brake: lateral-only steering goes on."""
  steer(d, 1)
  steer(d, 0.01, enabled=False, alerts=[DISENGAGE])
  steer(d, 2, enabled=False)


def test_ti_dropout_while_engaged_warns_once_then_says_steering_resumed():
  # 0000004f--e5d1402902--6 (12-13): engaged at 44-60 mph, the TI OFF 20:07:16.407-47.706 (31.3 s), lateral active and
  # LKAS_BLOCK clear throughout: the warning 0.5 s after the fault, its sound and dash warning for 2 s, then silent until
  # the TI has run again for 1 s, then "Steering Resumed"
  d = Drive()
  steer(d, 5)
  start = len(d.log)
  steer(d, 31.3, ti=True)
  end = len(d.log)
  steer(d, 3)
  assert d.texts() == [TI_WARNING, ('Steering Resumed', '')]
  shown = first(d, TI_TYPE)
  assert shown - start == 50                                          # +0.50 s, not +0.49 s
  # both lines on screen throughout (AlertSize.mid: a small alert would drop "Torque Interceptor Fault: Keep Hands On")
  for e in d.log[shown:shown + 200]:                                  # 2.00 s: Priority.MID, warningSoft, steer-required
    assert (e[1:3], e[3], e[4], e[5], e[6], e[8]) == (TI_WARNING, AudibleAlert.warningSoft, AlertStatus.userPrompt,
                                                      VisualAlert.steerRequired, Priority.MID, AlertSize.mid)
  for e in d.log[shown + 200:end + 100]:                              # then LOWER and silent, held 0.99 s after the fault
    assert (e[7], e[3], e[5], e[6], e[8]) == (TI_TYPE, AudibleAlert.none, VisualAlert.none, Priority.LOWER, AlertSize.mid)
  resumed = d.log[end + 100]                                          # +1.00 s after the TI runs again
  assert (resumed[1:3], resumed[3], resumed[4], resumed[6], resumed[7]) == \
         (('Steering Resumed', ''), AudibleAlert.prompt, AlertStatus.normal, Priority.LOW, TI_RESUMED_TYPE)
  assert d.sounds(AudibleAlert.warningSoft) == 1 and d.sounds(AudibleAlert.prompt) == 1
  # negative controls: a running TI says nothing; engaged without steering is S3's warning, never this one
  d = Drive()
  steer(d, 40)
  assert d.texts() == []
  d = Drive()
  steer(d, 2)
  d.step(enabled=True, active=False, armed=True, ti=True, seconds=5)
  assert d.texts() == [('Steering Unavailable', 'Take the Wheel')]


def test_turn_exceeds_steering_limit_shows_over_it_after_its_sound():
  # 4f--6 20:07:27.107: "Take Control / Turn Exceeds Steering Limit" (LOW, promptRepeat) 10.7 s into the dropout, the
  # driver's hands 0.17 s later: after its sound phase the warning is LOWER and never hides it
  d = Drive()
  steer(d, 2)
  steer(d, 5, ti=True)
  current = steer(d, 0.01, ti=True, alerts=[STEER_SATURATED])
  assert current.alert_type == 'steerSaturated/warning' and current.audible_alert == AudibleAlert.promptRepeat
  start = len(d.log)
  steer(d, 1.99, ti=True)
  assert all(e[7] == 'steerSaturated/warning' and e[3] == AudibleAlert.promptRepeat for e in d.log[start:])
  steer(d, 0.02, ti=True)
  assert (d.log[-1][7], d.log[-1][6], d.log[-1][3]) == (TI_TYPE, Priority.LOWER, AudibleAlert.none)  # its 2 s, then back
  # inside the sound phase (Priority.MID) it waits: hidden for up to 2 s, then it shows (the documented overlap)
  d = Drive()
  steer(d, 2)
  start = len(d.log)
  steer(d, 0.6, ti=True)
  steer(d, 2.4, ti=True, alerts=[STEER_SATURATED])                     # selfdrived re-adds it while the event lasts
  shown = first(d, TI_TYPE, start)
  assert all(e[7] == TI_TYPE and e[6] == Priority.MID for e in d.log[shown:shown + 200])
  assert d.log[shown + 200][7] == 'steerSaturated/warning'


def test_lateral_only_gets_the_same_warning_and_a_brake_chimes_over_it():
  # route 00000028 (October, under MRCC) and 47--6 (12-12): after the driver's brake, lateral-only steering with a lane
  # change while the TI was down, and nothing said
  d = Drive()
  lateral_only(d)
  start = len(d.log)
  steer(d, 31.3, ti=True, enabled=False)
  steer(d, 3, enabled=False)
  assert d.texts(start) == [TI_WARNING, ('Steering Resumed', '')]       # the latch is up: no second line
  assert first(d, TI_TYPE) - start == 50 and d.log[first(d, TI_TYPE)][3] == AudibleAlert.warningSoft
  assert d.log[first(d, TI_RESUMED_TYPE)][3] == AudibleAlert.prompt and d.sounds(AudibleAlert.warningSoft) == 1
  # an engaged dropout, then the brake after the warning's sound: the disengage chime, the warning goes on, no second
  # warning sound
  d = Drive()
  steer(d, 2)
  steer(d, 5, ti=True)
  assert steer(d, 0.01, ti=True, enabled=False, alerts=[DISENGAGE]).audible_alert == AudibleAlert.disengage
  steer(d, 10, ti=True, enabled=False)
  assert d.log[-1][7] == TI_TYPE and d.sounds(AudibleAlert.warningSoft) == 1 and d.sounds(AudibleAlert.disengage) == 1
  # the brake inside the warning's first 2 s (a known gap, HANDOFF): the disengage chime for its 0.2 s, then the warning's
  # sound again until its 2 s are up. The 52--18 what-if replay (a dropout injected at 12:41:25.0): the brake at
  # 12:41:27.203, the chime to 27.412, the warning's sound again to 27.512
  d = Drive()
  steer(d, 2)
  start = len(d.log)
  steer(d, 1.5, ti=True)                                               # the warning from +0.5 s, its sound to +2.5 s
  brake = len(d.log)
  steer(d, 0.01, ti=True, enabled=False, events=[EventName.pedalPressed], alerts=[DISENGAGE])  # the event with its alert
  steer(d, 3, ti=True, enabled=False)
  assert all(e[7] == DISENGAGE.alert_type for e in d.log[brake:brake + 21])
  assert all(e[7] == TI_TYPE and e[3] == AudibleAlert.warningSoft for e in d.log[brake + 21:start + 250])
  assert all(e[7] == TI_TYPE and e[3] == AudibleAlert.none for e in d.log[start + 250:])
  assert d.sounds(AudibleAlert.warningSoft) == 2 and d.sounds(AudibleAlert.disengage) == 1


def test_no_ti_warning_for_a_short_fault_without_steering_or_with_steering_withdrawn():
  d = Drive()
  steer(d, 2)
  steer(d, 0.49, ti=True)                                              # shorter than the debounce
  steer(d, 2)
  steer(d, 0.01, ti=True)                                              # one frame (none logged while steering: insurance)
  steer(d, 2)
  for _ in range(20):                                                  # lateral flickering inside the debounce
    steer(d, 0.4, ti=True)
    d.step(enabled=True, active=False, armed=True, ti=True)
  d.step(armed=True, active=False, ti=True, seconds=40)               # lateral-only paused (a stop): not steering
  assert TI_WARNING not in d.texts() and d.sounds(AudibleAlert.warningSoft) == 0
  steer(d, 0.51, ti=True, enabled=False)                               # steering again for 0.50 s: the same fault warns
  assert d.log[-2][7] != TI_TYPE and d.log[-1][7] == TI_TYPE
  # 42--12 12:13:49.265 (4 mph, LKAS_BLOCK): the carState that first carried the fault carried steerFaultTemporary, so
  # selfdrived withdrew lateral with steerTempUnavailable's soft disable in the same step; its own alert speaks
  d = Drive()
  steer(d, 2)
  start = len(d.log)
  d.step(enabled=True, active=False, armed=True, ti=True, events=[EventName.steerTempUnavailable], alerts=[SOFT], seconds=30)
  assert all(e[7] == SOFT.alert_type for e in d.log[start:]) and d.texts(start) == [('TAKE CONTROL IMMEDIATELY', '')]


def test_route_99_retrips_keep_the_episode_and_later_ones_start_a_new_one():
  # 00000099--71560819fd (11-09), CAN edges: the TI ran again for 0.144 s (582.789) and 0.584 s (614.845) before it
  # tripped again, and for 1.317 s (646.901) and 3.611 s
  def drive(back):
    d = Drive()
    steer(d, 2)
    steer(d, 31, ti=True)
    steer(d, back)
    again = len(d.log)
    steer(d, 31, ti=True)
    return d, again
  for back in (0.144, 0.584):
    d, _ = drive(back)
    assert d.texts() == [TI_WARNING] and all(e[7] == TI_TYPE for e in d.log[first(d, TI_TYPE):])  # held through it
    assert d.sounds(AudibleAlert.warningSoft) == 1 and d.sounds(AudibleAlert.prompt) == 0
  # both short returns in one episode: each re-trip restarts the 1 s hold, so one sound and one "Steering Resumed",
  # 1.00 s after the last return
  d = Drive()
  steer(d, 2)
  steer(d, 31, ti=True)
  steer(d, 0.144)
  steer(d, 20, ti=True)
  steer(d, 0.584)
  steer(d, 20, ti=True)
  end = len(d.log)
  steer(d, 3)
  assert d.texts() == [TI_WARNING, ('Steering Resumed', '')] and all(e[7] == TI_TYPE for e in d.log[first(d, TI_TYPE):end])
  assert d.sounds(AudibleAlert.warningSoft) == 1 and first(d, TI_RESUMED_TYPE) - end == 100
  for back in (1.317, 3.611):
    d, again = drive(back)
    assert d.texts() == [TI_WARNING, ('Steering Resumed', ''), TI_WARNING]
    assert again - first(d, TI_RESUMED_TYPE) == round(back * 100) - 100   # Resumed 1.00 s after the TI ran
    assert first(d, TI_TYPE, again) - again == 50 and d.log[first(d, TI_TYPE, again)][3] == AudibleAlert.warningSoft
    assert d.sounds(AudibleAlert.warningSoft) == 2


def test_a_ti_that_stays_off_sounds_once():
  # a class 1 fault stays until a power cycle: one sound, then the warning silent whenever openpilot steers again
  d = Drive()
  steer(d, 2)
  steer(d, 60, ti=True)                                                # engaged
  steer(d, 0.01, ti=True, enabled=False, alerts=[DISENGAGE])           # the brake: lateral-only
  steer(d, 30, ti=True, enabled=False)
  back, idle = [], []                                                  # idle: the steps openpilot does not steer
  for _ in range(3):
    idle.append(len(d.log))
    d.step(armed=True, active=False, ti=True, seconds=30)              # a stop: lateral-only paused
    back.append(len(d.log))
    steer(d, 60, ti=True, enabled=False)                               # pulling away
  idle.append(len(d.log))
  d.step(armed=False, active=False, main=False, ti=True, seconds=30)   # MAIN off
  d.step(armed=True, active=False, ti=True, seconds=0.2)               # MAIN on, the panda grants ~0.2 s later
  back.append(len(d.log))
  steer(d, 60, ti=True, enabled=False)
  steer(d, 0.01, ti=True, alerts=[ENGAGE])                             # SET
  steer(d, 240, ti=True)
  assert d.sounds(AudibleAlert.warningSoft) == 1
  assert all(d.log[i][7] == TI_TYPE and d.log[i][3] == AudibleAlert.none for i in back)  # back on the first steering frame
  # retired from the first step openpilot does not steer, the episode still open: never shown while nothing steers
  assert not any(d.log[i][7] == TI_TYPE for a, b in zip(idle, back, strict=True) for i in range(a, b))
  assert d.log[-1][7] == TI_TYPE and 'Steering Resumed' not in [t1 for t1, _ in d.texts()]


def test_an_engagement_during_a_fault_chimes_first_then_warns():
  # no episode open (nothing was steering): SET engages, lateral active 0.1 s later, the warning 0.5 s after that
  d = Drive()
  d.step(armed=True, active=False, ti=True, seconds=5)
  assert d.step(enabled=True, armed=True, active=False, ti=True, alerts=[ENGAGE]).audible_alert == AudibleAlert.engage
  d.step(enabled=True, armed=True, active=False, ti=True, seconds=0.09)
  rise = len(d.log)
  steer(d, 3, ti=True)
  assert first(d, TI_TYPE, rise) - rise == 50 and d.log[first(d, TI_TYPE)][3] == AudibleAlert.warningSoft
  assert d.sounds(AudibleAlert.engage) == 1 and d.sounds(AudibleAlert.warningSoft) == 1
  # an episode already open (lateral-only steering with the TI down): the engage chime over it, no second warning sound
  d = Drive()
  lateral_only(d)
  steer(d, 5, ti=True, enabled=False)
  assert steer(d, 0.01, ti=True, alerts=[ENGAGE]).audible_alert == AudibleAlert.engage
  steer(d, 5, ti=True)
  assert d.log[-1][7] == TI_TYPE and d.sounds(AudibleAlert.warningSoft) == 1
  # the engagement inside the warning's first 2 s (a known gap, HANDOFF): the engage chime for its 0.2 s, then the
  # warning's sound again until its 2 s are up
  d = Drive()
  lateral_only(d)
  start = len(d.log)
  steer(d, 1.5, ti=True, enabled=False)                                # the warning from +0.5 s, its sound to +2.5 s
  engage = len(d.log)
  assert steer(d, 0.01, ti=True, events=[EventName.buttonEnable], alerts=[ENGAGE]).audible_alert == AudibleAlert.engage
  steer(d, 3, ti=True)
  assert all(e[7] == ENGAGE.alert_type for e in d.log[engage:engage + 21])
  assert all(e[7] == TI_TYPE and e[3] == AudibleAlert.warningSoft for e in d.log[engage + 21:start + 250])
  assert d.log[-1][7] == TI_TYPE and d.sounds(AudibleAlert.warningSoft, start) == 2


def test_camera_and_ti_faults_together():
  # the panda refuses steering for the camera: S3's camera warning. The camera back with the TI still down: the TI's
  # warning, and S3's "Steering Resumed" never says steering is back while it is reduced
  d = Drive()
  steer(d, 2)
  d.camera = True
  d.step(enabled=True, active=False, armed=False, ti=True, seconds=5)  # card drops the latch at the refused wire
  assert d.texts() == [CAMERA_WARNING]
  d.camera = False
  back = len(d.log)
  steer(d, 10, ti=True, armed=False)
  assert d.texts(back) == [TI_WARNING]                                 # S3's retired the step steering is back
  assert first(d, TI_TYPE, back) - back == 50 and all(e[7] != S3_RESUMED_TYPE for e in d.log[back:])
  steer(d, 3, armed=False)
  resumed = d.log[first(d, TI_RESUMED_TYPE)]
  assert resumed[1:3] == ('Steering Resumed', LATCH_DOWN_TEXT)         # the latch is down: the next brake ends steering
  assert d.sounds(AudibleAlert.warningSoft) == 2                       # S3's, then the TI's


def test_a_disable_event_takes_its_frame_and_the_episode_returns_silent():
  for name, shown_alert in ((EventName.controlsMismatch, CRITICAL), (EventName.steerTempUnavailable, SOFT)):
    d = Drive()
    steer(d, 2)
    steer(d, 3, ti=True)                                               # shown from +0.5 s, its sound until +2.5 s
    current = steer(d, 0.01, ti=True, events=[name], alerts=[shown_alert])
    assert current.alert_type == shown_alert.alert_type and not d.am.alerts[TI_TYPE].active(d.frame)
    start = len(d.log)
    steer(d, 3, ti=True)
    assert all(e[7] == shown_alert.alert_type for e in d.log[start:start + 190])  # its own 2 s first
    assert d.log[-1][7] == TI_TYPE and d.log[-1][3] == AudibleAlert.none
    assert sum(e[7] == TI_TYPE and e[3] == AudibleAlert.warningSoft for e in d.log) == 200  # its own sound once, 2 s
  # inside the debounce: a disable event holds the warning back, the debounce goes on; the critical alert stays on top
  d = Drive()
  steer(d, 2)
  steer(d, 0.6, ti=True, events=[EventName.controlsMismatch], alerts=[CRITICAL])
  assert TI_TYPE not in d.am.alerts
  steer(d, 0.01, ti=True)
  assert d.log[-1][7] == CRITICAL.alert_type and d.am.alerts[TI_TYPE].active(d.frame)  # under the critical alert's 2 s


def test_aol_cues_wait_behind_the_ti_warning_and_are_dropped():
  # MAIN cycled during a TI fault in lateral-only: AolCues' "Steering Assist On" is due when steering comes back, the TI
  # warning shows that same step, so the cue waits behind it and is dropped after 3 s
  d = Drive()
  lateral_only(d)
  steer(d, 5, ti=True, enabled=False)
  d.step(armed=False, active=False, main=False, ti=True, seconds=2)
  d.step(armed=True, active=False, ti=True, seconds=0.2)
  back = len(d.log)
  steer(d, 5, ti=True, enabled=False)
  assert all(e[7] == TI_TYPE for e in d.log[back:])
  steer(d, 5, enabled=False)
  assert 'Steering Assist On' not in [t1 for t1, _ in d.texts()] and d.texts(back) == [TI_WARNING, ('Steering Resumed', '')]
  # an On cue up when the warning starts is retired by it
  d = Drive()
  d.step(armed=False, seconds=1)
  d.step(armed=True, ti=True, seconds=0.2)
  assert steer(d, 0.01, ti=True, enabled=False).alert_text_1 == 'Steering Assist On'
  steer(d, 3, ti=True, enabled=False)
  assert d.texts() == [('Steering Assist On', ''), TI_WARNING] and d.log[-1][7] == TI_TYPE


def test_the_ti_back_while_not_steering_ends_the_episode_without_a_cue():
  d = Drive()
  lateral_only(d)
  steer(d, 3, ti=True, enabled=False)
  d.step(armed=False, active=False, main=False, ti=True, seconds=5)    # MAIN off
  d.step(armed=False, active=False, main=False, seconds=5)             # the TI runs again while nothing steers
  d.step(armed=True, active=False, seconds=0.2)                        # MAIN on
  steer(d, 3, enabled=False)
  assert d.texts() == [TI_WARNING, ('Steering Assist On', '')]         # AolCues' cue, no Resumed
  start = len(d.log)
  steer(d, 3, ti=True, enabled=False)                                  # a new fault: a new episode, with its sound
  assert first(d, TI_TYPE, start) - start == 50 and d.sounds(AudibleAlert.warningSoft, start) == 1


def test_other_cars_get_no_ti_warning():
  param0 = ti_re()
  param0.safetyConfigs[0].safetyParam = 0
  no_emulation = ti_re()
  no_emulation.flags = int(MazdaSafetyFlags.GEN1 | MazdaSafetyFlags.TORQUE_INTERCEPTOR)
  no_emulation.safetyConfigs[0].safetyParam = 9
  aol_off = ti_re()
  aol_off.alternativeExperience = 0
  for cp in (param0, no_emulation, aol_off):
    d = Drive(cp)
    assert d.hooks.steer_status is None
    steer(d, 2)
    steer(d, 5, ti=True)
    assert d.texts() == []
  from openpilot.starpilot.car.mazda.selfdrive_hooks import make_selfdrive_hooks
  assert make_selfdrive_hooks(structs.CarParams(brand='toyota'), Params()) is None
  d = Drive()                                                          # the same drive on the TI_RE car
  steer(d, 2)
  steer(d, 5, ti=True)
  assert d.texts() == [TI_WARNING]


def test_the_camera_paths_ignore_the_ti_flag():
  # the S2 excuse's input (MazdaSelfdrive.camera_fault) and S3's camera text read only the companion's camera bit
  d = Drive()
  steer(d, 2)
  assert d.hooks.camera_fault(SM(d.now, False), d.now) is False
  d.step(enabled=True, active=False, armed=True, ti=True, seconds=1)
  assert d.texts() == [('Steering Unavailable', 'Take the Wheel')]
  steer(d, 1, ti=True)                                                 # steering again with the TI down: the TI's warning
  assert d.texts() == [('Steering Unavailable', 'Take the Wheel'), TI_WARNING]


def test_nothing_else_reads_the_flag():
  # carState.carFaultedNonCritical carries the TI's fault because nothing in openpilot reads it ("some ECU is faulted,
  # but car remains controllable"). A reader added at a rebase (an event, a disengage) would change what the fault does
  # on this car: it fails here first.
  found = set()
  for top in ('openpilot/selfdrive', 'openpilot/starpilot', 'openpilot/system', 'openpilot/tools', 'opendbc_repo/opendbc'):
    for path in (REPO / top).rglob('*'):
      if (path.suffix in ('.py', '.pyi', '.pyx', '.c', '.cc', '.h', '.hpp', '.capnp') and 'tests' not in path.parts and
          not path.name.startswith('test_') and path.is_file() and 'carFaultedNonCritical' in path.read_text(errors='ignore')):
        found.add(str(path.relative_to(REPO)))
  assert found == {'opendbc_repo/opendbc/car/car.capnp', 'openpilot/starpilot/car/mazda/steer_status.py',
                   'openpilot/starpilot/car/mazda/selfdrive_hooks.py',  # the warning's call guard in aol_cues
                   *(f'opendbc_repo/opendbc/car/{brand}/carstate.py' for brand in ('honda', 'mazda', 'subaru', 'toyota', 'volkswagen'))}
  from openpilot.selfdrive.car.car_events import CarEvents
  for cruise, v in ((False, 20.), (True, 20.), (True, 0.)):
    names = []
    for flag in (False, True):
      cs = structs.CarState(canValid=True, gearShifter='drive', vEgo=v, standstill=v == 0., carFaultedNonCritical=flag)
      cs.cruiseState.available, cs.cruiseState.enabled = True, cruise
      names.append(CarEvents(ti_re()).update(cs.as_reader(), cs.as_reader(), structs.CarControl().as_reader()).names)
    assert names[0] == names[1]
