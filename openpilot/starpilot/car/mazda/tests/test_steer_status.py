"""What the driver is told when steering is gone while engaged, and around the car camera's fault in lateral-only
(starpilot/car/mazda/steer_status.py, run from MazdaSelfdrive.aol_cues with AolCues; TI + radar emulation only).

Route 00000050 (2026-12-17), the car camera faulted 07:40:38-07:41:57.7, 07:43:33-07:45:03.4 and 07:51:18-07:52:00.3:
three engagements in it had gas and brake and no steering for 5-41 s with no message, the startup arm was refused
silently at 07:40:45.8, and the brake at 07:42:23.9 ended steering (the latch was lost while engaged at 07:41:43.8) with
only the disengage chime."""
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


class Drive:
  """MazdaSelfdrive.aol_cues fed as selfdrived feeds it (selfdrived.update_alerts), one 10 ms step at a time, into a real
  AlertManager. Records what the driver gets: every shown alert's texts and sound per step."""
  def __init__(self, cp=None):
    self.hooks = MazdaSelfdrive(cp if cp is not None else ti_re(), Params())
    self.am, self.frame, self.now = AlertManager(), 0, 10_000_000_000
    self.log = []  # (t_s, text1, text2, sound, status)
    self.camera = False

  def step(self, *, enabled=False, active=False, armed=True, desired=None, main=True, gear='drive', can_valid=True,
           events=(), alerts=(), buttons=(), seconds=0.01, aol_enabled=True):
    for _ in range(max(1, round(seconds * 100))):
      self.frame += 1
      self.now += 10_000_000
      clear = set()
      cs = structs.CarState(canValid=can_valid, canTimeout=not can_valid, gearShifter=gear, vEgo=20.)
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
                       a.alert_status, a.visual_alert))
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
