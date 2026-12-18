"""selfdrived's Mazda hooks (starpilot/car/mazda/selfdrive_hooks.py) and their call sites in selfdrived.py."""
import ast
from collections.abc import Callable
from pathlib import Path
from types import SimpleNamespace as NS
from typing import cast
from unittest.mock import patch

from opendbc.car import structs
from opendbc.car.mazda.values import MazdaSafetyFlags
from openpilot.cereal import messaging
from openpilot.selfdrive.selfdrived.bookmarks import BookmarkCounter
from openpilot.selfdrive.selfdrived.events import EventName, Events
from openpilot.starpilot.car.mazda.selfdrive_hooks import MazdaSelfdrive, make_selfdrive_hooks

HYBRID = int(MazdaSafetyFlags.GEN1 | MazdaSafetyFlags.TORQUE_INTERCEPTOR | MazdaSafetyFlags.RADAR_EMULATION |
             MazdaSafetyFlags.HYBRID_LONG)
SOURCE = Path(__file__).parents[4] / 'selfdrive' / 'selfdrived' / 'selfdrived.py'


class FakeParams:
  def __init__(self, **values):
    self.values = dict(values)

  def get_bool(self, key):
    return bool(self.values.get(key, False))


def cx9(flags=HYBRID):
  return structs.CarParams(brand='mazda', carFingerprint='MAZDA_CX9_2021', flags=flags)


def test_only_a_mazda_gets_hooks():
  assert isinstance(make_selfdrive_hooks(cx9(), FakeParams()), MazdaSelfdrive)
  assert make_selfdrive_hooks(structs.CarParams(brand='toyota'), FakeParams()) is None


def test_tcs_off_is_filtered_unless_the_toggle_is_on():
  events = [NS(name=EventName.espDisabled), NS(name=EventName.doorOpen)]
  params = FakeParams()
  hooks = MazdaSelfdrive(cx9(), params)
  assert [e.name for e in hooks.filter_events(events)] == [EventName.doorOpen]
  params.values['MazdaTcsOffAlert'] = True
  hooks.refresh(params)
  assert hooks.filter_events(events) == events


def test_planner_follows_the_hybrid_choice_only_with_hybrid_long():
  params = FakeParams(ExperimentalMode=True)
  hybrid = MazdaSelfdrive(cx9(), params)
  assert hybrid.planner_mode(False) is True
  params.values['ExperimentalMode'] = False
  hybrid.refresh(params)
  assert hybrid.planner_mode(True) is False
  plain = MazdaSelfdrive(cx9(int(MazdaSafetyFlags.GEN1 | MazdaSafetyFlags.TORQUE_INTERCEPTOR)), FakeParams(ExperimentalMode=True))
  assert plain.planner_mode(False) is False and plain.planner_mode(True) is True


def test_horn_bookmarks_count_rising_edges_when_enabled():
  sm = {'starpilotCarState': NS(hornPressed=True)}
  sm = type('SM', (dict,), {'seen': {'starpilotCarState': True}})(sm)
  off = MazdaSelfdrive(cx9(), FakeParams())
  assert off.horn_bookmarks(sm) == 0
  on = MazdaSelfdrive(cx9(), FakeParams(MazdaHornBookmark=True))
  assert on.horn_bookmarks(sm) == 1
  assert on.horn_bookmarks(sm) == 0  # held
  sm['starpilotCarState'] = NS(hornPressed=False)
  assert on.horn_bookmarks(sm) == 0
  sm['starpilotCarState'] = NS(hornPressed=True)
  assert on.horn_bookmarks(sm) == 1


def _method(name):
  module = ast.parse(SOURCE.read_text())
  owner = next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name == 'SelfdriveD')
  return next(node for node in owner.body if isinstance(node, ast.FunctionDef) and node.name == name), owner


def test_selfdrived_bookmark_count_includes_the_horn():
  method, _ = _method('_update_bookmarks')
  namespace: dict[str, object] = {'messaging': messaging, 'EventName': EventName}
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(SOURCE), 'exec'), namespace)
  update_bookmarks = cast(Callable[[NS], None], namespace['_update_bookmarks'])

  class Sources(dict):
    seen = {'deviceState': True, 'starpilotCarState': True}

  drive = NS(bookmarks=BookmarkCounter(), bookmark_sock=object(), params=NS(get=lambda _: b'0'))
  drive.events = Events(drive.bookmarks.event_rules())
  drive.sm = Sources(deviceState=NS(started=True, startedMonoTime=10), starpilotCarState=NS(hornPressed=True))
  drive.mazda_hooks = MazdaSelfdrive(cx9(), FakeParams(MazdaHornBookmark=True))
  with patch.object(messaging, 'recv_one_or_none', return_value=None):
    update_bookmarks(drive)
  assert drive.bookmarks.count == 1
  assert drive.events.names == [EventName.userBookmark]


def test_selfdrived_calls_every_hook():
  # a call site deleted or renamed in selfdrived.py (e.g. by a Dom merge) fails here instead of on the road
  module = ast.parse(SOURCE.read_text())
  owner = next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name == 'SelfdriveD')
  called = {node.func.attr for node in ast.walk(owner)
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and
            isinstance(node.func.value, (ast.Attribute, ast.Name)) and
            getattr(node.func.value, 'attr', getattr(node.func.value, 'id', None)) == 'mazda_hooks'}
  assert called == {'filter_events', 'horn_bookmarks', 'planner_mode', 'refresh', 'aol_cues', 'lateral_only_inhibit',
                    'parked_off_events', 'camera_fault'}


def _hook_site(hook):
  """The `if self.mazda_hooks is not None:` block in SelfdriveD that calls `hook`, the statement list holding it and
  its index there, so a test can run the block together with the Dom statements around it."""
  _, owner = _method('__init__')
  for node in ast.walk(owner):
    for body in (getattr(node, name, None) for name in ('body', 'orelse')):
      if not isinstance(body, list):
        continue
      for index, statement in enumerate(body):
        if (isinstance(statement, ast.If) and ast.unparse(statement.test) == 'self.mazda_hooks is not None' and
            any(isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute) and call.func.attr == hook
                for call in ast.walk(statement))):
          return body, index
  raise AssertionError(f'no guarded mazda_hooks.{hook} call in selfdrived.py')


def _run(statements, args, namespace):
  function = ast.FunctionDef(name='_slice', args=ast.arguments(posonlyargs=[], args=[ast.arg(arg=a) for a in args],
                             kwonlyargs=[], kw_defaults=[], defaults=[]), body=statements, decorator_list=[], returns=None,
                             type_params=[])
  module = ast.fix_missing_locations(ast.Module(body=[function], type_ignores=[]))
  exec(compile(module, str(SOURCE), 'exec'), namespace)
  return namespace['_slice']


def test_selfdrived_publishes_the_hybrid_choice_as_the_planner_mode():
  # the override runs after Conditional Mode decided and before selfdriveState goes out, whatever Conditional Mode said
  body, index = _hook_site('planner_mode')
  assert ast.unparse(body[index - 1]) == 'self.update_conditional_mode(CS)'
  assert ast.unparse(body[index + 1]).startswith('self.publish_selfdriveState(CS')
  publish, _ = _method('publish_selfdriveState')
  assert 'ss.experimentalMode = self.experimental_mode' in [ast.unparse(node) for node in ast.walk(publish)
                                                            if isinstance(node, ast.Assign)]
  tail = _run(body[index - 1:index + 2], ('self', 'CS', 'axis_published'), {})
  for hybrid_choice in (False, True):
    for conditional in (False, True):
      published = []
      drive = NS(mazda_hooks=MazdaSelfdrive(cx9(), FakeParams(ExperimentalMode=hybrid_choice)))
      drive.update_conditional_mode = lambda CS, drive=drive, conditional=conditional: setattr(drive, 'experimental_mode', conditional)
      drive.publish_selfdriveState = lambda CS, axis_published, drive=drive, published=published: published.append(drive.experimental_mode)
      tail(drive, None, False)
      assert published == [hybrid_choice]


def test_selfdrived_drops_tcs_off_before_adding_the_car_events():
  body, index = _hook_site('filter_events')
  assert 'self.events.add_from_msg' in ast.unparse(body[index + 1])
  add = _run(body[index:index + 2], ('self', 'car_events'), {'EventName': EventName})
  for alert, expected in ((False, [EventName.doorOpen]), (True, [EventName.espDisabled, EventName.doorOpen])):
    drive = NS(mazda_hooks=MazdaSelfdrive(cx9(), FakeParams(MazdaTcsOffAlert=alert)), events=Events())
    add(drive, [messaging.log.OnroadEvent.new_message(name=name).as_reader() for name in (EventName.espDisabled, EventName.doorOpen)])
    assert sorted(drive.events.names) == sorted(expected)  # Events keeps them sorted


# ---- always-on lateral cues (TI + radar emulation, safety param 265) ----------------------------------------------------

def ti_re():
  from opendbc.car.mazda.stock_aol import TI_RE_SAFETY_PARAM
  cp = cx9()
  cp.openpilotLongitudinalControl = cp.pcmCruise = True
  cp.transmissionType = structs.CarParams.TransmissionType.automatic
  cp.fingerprintSource = structs.CarParams.FingerprintSource.fw
  cp.alternativeExperience = 32
  cp.safetyConfigs = [structs.CarParams.SafetyConfig(safetyModel=structs.CarParams.SafetyModel.mazda, safetyParam=TI_RE_SAFETY_PARAM)]
  return cp


def events_of(names):
  events = Events()
  for name in names:
    events.add(name)
  return events


def car_state(main=True, buttons=(), gear='drive', can_valid=True, v=10., ti=False):
  cs = structs.CarState(canValid=can_valid, canTimeout=not can_valid, gearShifter=gear, vEgo=v, standstill=v == 0.,
                        carFaultedNonCritical=ti)
  cs.cruiseState.available = main
  cs.buttonEvents = [structs.CarState.ButtonEvent(type=b, pressed=True) for b in buttons]
  return cs.as_reader()


class Cues:
  """AolCues fed as selfdrived feeds it, one 10 ms step at a time (the lateral-only gate first, as _decide_aol_axes runs
  before update_alerts); records the cue alerts it adds."""
  def __init__(self):
    from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
    self.hooks = MazdaSelfdrive(ti_re(), FakeParams())
    self.am, self.frame, self.now, self.cues = AlertManager(), 0, 10_000_000_000, []

  def step(self, armed, active, *, enabled=False, main=True, events=(), alerts=(), buttons=(), seconds=0.01, v=10.,
           gear='drive', can_valid=True):
    for _ in range(max(1, round(seconds * 100))):
      self.frame += 1
      self.now += 10_000_000
      clear = set()
      cs = car_state(main, buttons, gear, can_valid, v)
      self.hooks.lateral_only_inhibit(cs, active=enabled, armed=armed)
      out = self.hooks.aol_cues(list(alerts), clear, CS=cs, intent=NS(lateralArmed=armed),
                                enabled=enabled, lateral_active=active, events=events_of(events),
                                entries=tuple(self.am.alerts.values()), frame=self.frame, now_ns=self.now)
      added = [a for a in out if a.alert_type.startswith('mazdaAol')]
      self.cues += [a.alert_text_1 for a in added]
      self.am.add_many(self.frame, out)
      self.am.process_alerts(self.frame, clear)
    return self.am.current_alert


def test_aol_cues_exist_only_for_ti_re():
  assert MazdaSelfdrive(cx9(), FakeParams()).aol_cue is None
  assert MazdaSelfdrive(ti_re(), FakeParams()).aol_cue is not None
  hooks = MazdaSelfdrive(cx9(), FakeParams())
  assert hooks.aol_cues(['x'], set(), CS=None, intent=None, enabled=False, lateral_active=False, events=None,
                        entries=(), frame=0, now_ns=0) == ['x']


def test_one_on_cue_per_automatic_arm_and_none_at_pull_away():
  from openpilot.selfdrive.selfdrived.events import AlertSize, AudibleAlert, Priority
  c = Cues()
  c.step(False, False, seconds=1)
  c.step(True, False, seconds=0.3)       # the startup arm or a MAIN press; the panda grants ~0.2 s later
  alert = c.step(True, True)
  assert c.cues == ['Steering Assist On']
  assert (alert.alert_text_1, alert.alert_size, alert.priority, alert.audible_alert) == \
         ('Steering Assist On', AlertSize.small, Priority.LOW, AudibleAlert.prompt)
  c.step(True, True, seconds=5)
  c.step(True, False, seconds=20)        # stopped: lateral output pauses, the latch is held
  c.step(True, True, seconds=5)          # pulling away: steering resumes by itself
  assert c.cues == ['Steering Assist On']
  assert c.step(True, True, seconds=2).alert_text_1 == ''  # 1.5 s, then gone


def test_on_cue_waits_for_the_first_activation_after_the_arm():
  c = Cues()
  c.step(False, False, seconds=0.5)
  c.step(True, False, seconds=30)        # armed while lateral cannot be active yet (a TI fault until it recovers)
  c.step(True, True)
  assert c.cues == ['Steering Assist On']
  c = Cues()
  c.step(False, False, v=1.2, seconds=0.5)
  c.step(True, False, v=1.2, seconds=0.2)  # MAIN pressed while creeping: the gate lets the request out (LateralOnlyGate)
  c.step(True, True, v=1.2)
  assert c.cues == ['Steering Assist On']


def test_engaged_arms_are_silent():
  c = Cues()
  c.step(True, False, enabled=True, seconds=0.2)  # SET engages; card arms the latch from the engagement
  c.step(True, True, enabled=True, seconds=5)
  c.step(True, True, enabled=False, seconds=5)    # brake: disengaged, lateral continues on the same latch
  assert c.cues == []


def test_off_cue_only_on_an_unexplained_drop_with_main_on():
  from openpilot.selfdrive.selfdrived.events import AlertSize, Priority

  def dropped(**kwargs):
    c = Cues()
    c.step(True, True, enabled=True, seconds=1)  # armed by the engagement (silent), then disengaged: lateral continues
    c.step(True, True, seconds=1)
    alert = c.step(False, False, **kwargs)
    return c, alert
  c, alert = dropped()
  assert c.cues == ['Steering Assist Off']
  assert (alert.alert_text_2, alert.alert_size, alert.priority) == ('Cycle MAIN while moving, or press SET', AlertSize.mid, Priority.LOW)
  assert dropped(main=False)[0].cues == []                                   # MAIN off: the driver's own action
  assert dropped(enabled=True)[0].cues == []                                 # engaged: the state machine speaks
  assert dropped(events=[EventName.controlsMismatch])[0].cues == []          # immediate disable has its own alert
  assert dropped(events=[EventName.doorOpen])[0].cues == []                  # soft disable has its own alert
  assert dropped(buttons=[structs.CarState.ButtonEvent.Type.lkas])[0].cues == []  # a mapped AOL toggle
  c = Cues()
  c.step(True, True, enabled=True, seconds=1)
  c.step(True, False, seconds=2.5)       # lateral not active for longer than 2 s while it could steer (a refused arm)
  c.step(False, False)
  assert c.cues == []


def test_off_cue_after_a_stop_when_the_car_pulls_away_and_the_latch_is_refused():
  # lateral-only was steering into the stop; the gate held output at the light for 30 s; at 3.5 m/s the panda refuses
  # (its token was lost at the stop) and card drops the latch: the driver hears why steering did not come back
  def drive(stop=None, drop=None):
    c = Cues()
    c.step(True, True, enabled=True, seconds=1)
    c.step(True, True, seconds=1)
    c.step(True, False, v=1., seconds=0.5)
    c.step(True, False, v=0., seconds=30, **(stop or {}))
    c.step(False, False, **(drop or {'v': 3.5}))
    c.step(False, False, seconds=0.5, **(drop or {'v': 3.5}))
    return c.cues
  assert drive() == ['Steering Assist Off']
  # parked, then the car is switched off: the latch drops on the CAN loss; a drop in P or on invalid CAN gets no cue
  assert drive(stop={'gear': 'park'}, drop={'v': 0., 'gear': 'park'}) == []
  assert drive(drop={'v': 0., 'can_valid': False}) == []
  assert drive(drop={'v': 0., 'gear': 'park', 'can_valid': False}) == []


def test_cues_never_sit_above_or_replace_a_safety_alert():
  from openpilot.selfdrive.selfdrived.events import Alert, AlertSize, AlertStatus, AudibleAlert, Priority, VisualAlert
  safety = Alert("TAKE CONTROL IMMEDIATELY", "Controls Mismatch", AlertStatus.critical, AlertSize.full, Priority.HIGHEST,
                 VisualAlert.steerRequired, AudibleAlert.warningImmediate, 2.)
  safety.alert_type, safety.event_type = 'controlsMismatch/immediateDisable', 'immediateDisable'
  disengage = Alert("", "", AlertStatus.normal, AlertSize.none, Priority.MID, VisualAlert.none, AudibleAlert.disengage, .2)
  disengage.alert_type, disengage.event_type = 'pcmDisable/userDisable', 'userDisable'
  # an Off cue waits for the disengage chime of the brake that caused it, then shows
  c = Cues()
  c.step(True, True, enabled=True, seconds=1)
  c.step(True, True, enabled=False, alerts=[disengage])
  c.step(False, False, alerts=[disengage])
  assert c.cues == []
  assert c.step(False, False, seconds=0.3).alert_text_1 == 'Steering Assist Off' and c.cues == ['Steering Assist Off']
  # an On cue due while a safety alert is up waits, and is dropped after 3 s
  c = Cues()
  c.step(True, False, seconds=0.2)
  assert c.step(True, True, alerts=[safety], seconds=3.2).alert_type == safety.alert_type
  assert c.step(True, True, seconds=2).alert_text_1 == '' and c.cues == []
  # a shown cue is retired as soon as a safety alert appears, and does not come back after it
  c = Cues()
  c.step(True, False, seconds=0.2)
  c.step(True, True)
  assert c.cues == ['Steering Assist On']
  assert c.step(True, True, alerts=[safety]).alert_type == safety.alert_type
  assert c.step(True, True, seconds=2.5).alert_text_1 == '' and c.cues == ['Steering Assist On']  # safety's 2 s, then nothing


class _Sources(dict):
  def __init__(self, **data):
    super().__init__(**data)
    self.seen = self.valid = self.alive = dict.fromkeys(data, True)
    self.logMonoTime = dict.fromkeys(data, 9_990_000_000)
    self.recv_time = dict.fromkeys(data, 9.995)
    self.frame = 1


def _selfdrived(hooks):
  """A SelfdriveD with just what update_alerts reads (cf. selfdrived/tests/test_force_stop_alert.py)."""
  from unittest.mock import Mock
  from openpilot.common.params import Params
  from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
  from openpilot.selfdrive.selfdrived.events import ET
  from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD
  from openpilot.starpilot.aol.runtime import AxisDecision
  from openpilot.starpilot.controllers.mode_actions import SwitchbackCooldown
  from openpilot.starpilot.longitudinal.force_stop_alert import HoldAlertState
  drive = SelfdriveD.__new__(SelfdriveD)
  drive.CP = ti_re()
  drive.enabled, drive.personality, drive.is_metric = False, messaging.log.LongitudinalPersonality.standard, False
  vars(drive)['state_machine'] = NS(current_alert_types=[ET.PERMANENT], soft_disable_timer=0)
  drive.events, drive.AM = Events(), AlertManager()
  names = ('deviceState', 'modelV2', 'longitudinalPlan', 'starpilotLongitudinalPlan', 'carControl')
  vars(drive)['sm'] = _Sources(**{name: getattr(messaging.new_message(name), name) for name in names})
  drive.params = Mock(spec=Params, get=lambda _key: None)
  drive.switchback_capable, drive.switchback_setting_ns, drive.switchback_cooldown_ns = False, 10_000_000_000, 0
  drive.switchback_cooldown = SwitchbackCooldown()
  drive.force_stop_hold_alert = HoldAlertState()
  drive.aol_car_state_log_ns, drive.conditional_car_state_valid = 9_990_000_000, True
  drive.mazda_hooks = hooks
  drive.aol_axis_decision = AxisDecision()
  drive.aol_last_intent = NS(lateralArmed=False, allowedLatch=False, pauseLateral=False)
  return drive


def test_selfdrived_shows_the_cue_through_its_alert_manager_and_keeps_safety_alerts_first():
  from openpilot.selfdrive.selfdrived.events import ET, AudibleAlert, Priority
  from openpilot.starpilot.aol.runtime import AxisDecision
  drive = _selfdrived(MazdaSelfdrive(ti_re(), FakeParams()))
  now = [10_000_000_000]

  def step(armed, active, *, events=(), types=()):
    now[0] += 10_000_000
    drive.sm.frame += 1
    drive.aol_last_intent = NS(lateralArmed=armed, allowedLatch=armed, pauseLateral=False)
    drive.aol_axis_decision = AxisDecision(desired_lateral=armed, lateral_active=active, native_acknowledged=True)
    drive.events = events_of(events)
    drive.state_machine.current_alert_types = [ET.PERMANENT, *types]
    with patch('openpilot.selfdrive.selfdrived.selfdrived.time.monotonic_ns', return_value=now[0]):
      drive.update_alerts(car_state())
    return drive.AM.current_alert
  step(False, False)
  step(True, False)
  alert = step(True, True)
  assert (alert.alert_text_1, alert.priority, alert.audible_alert) == ('Steering Assist On', Priority.LOW, AudibleAlert.prompt)
  assert alert.alert_type == 'mazdaAolOn/notification'
  # a genuine fault while the cue shows: the takeover alert is selected and the cue is retired for good
  alert = step(True, False, events=[EventName.controlsMismatch], types=[ET.IMMEDIATE_DISABLE])
  assert alert.priority > Priority.LOW and alert.alert_text_1 != 'Steering Assist On'
  seen = {step(True, False).alert_text_1 for _ in range(500)}  # the takeover alert's own 4 s, then nothing
  assert 'Steering Assist On' not in seen and drive.AM.current_alert.alert_text_1 == ''
  # same TI_RE car, param-0 hooks absent: selfdrived for every other car adds nothing
  other = _selfdrived(None)
  other.aol_last_intent = NS(lateralArmed=True, allowedLatch=True, pauseLateral=False)
  other.aol_axis_decision = AxisDecision(desired_lateral=True, lateral_active=True, native_acknowledged=True)
  with patch('openpilot.selfdrive.selfdrived.selfdrived.time.monotonic_ns', return_value=now[0]):
    other.update_alerts(car_state())
  assert other.AM.current_alert.alert_text_1 == ''


def test_selfdrived_shows_the_ti_warning_and_steer_saturated_over_it():
  # the Torque Interceptor's fault on carState (card: carFaultedNonCritical) while selfdrived's axis decision steers:
  # selfdrived's own update_alerts and AlertManager show the TI warning, and "Turn Exceeds Steering Limit" over it once
  # its sound is over (4f--6 20:07:27.107)
  from openpilot.selfdrive.selfdrived.events import ET, AudibleAlert, Priority
  from openpilot.starpilot.aol.runtime import AxisDecision
  now = [10_000_000_000]

  def step(drive, *, ti=True, events=(), types=()):
    now[0] += 10_000_000
    drive.sm.frame += 1
    drive.aol_last_intent = NS(lateralArmed=True, allowedLatch=True, pauseLateral=False)
    drive.aol_axis_decision = AxisDecision(desired_lateral=True, lateral_active=True, native_acknowledged=True)
    drive.events = events_of(events)
    drive.state_machine.current_alert_types = [ET.PERMANENT, *types]
    with patch('openpilot.selfdrive.selfdrived.selfdrived.time.monotonic_ns', return_value=now[0]):
      drive.update_alerts(car_state(ti=ti))
    return drive.AM.current_alert
  hooks = MazdaSelfdrive(ti_re(), FakeParams())
  hooks.aol_cue.armed = True  # armed before this window: no "Steering Assist On"
  drive = _selfdrived(hooks)
  assert step(drive).alert_text_1 == ''
  for _ in range(48):
    step(drive)
  assert step(drive).alert_text_1 == ''                       # 0.49 s
  alert = step(drive)                                         # 0.50 s
  assert (alert.alert_type, alert.alert_text_1, alert.priority, alert.audible_alert) == \
         ('mazdaTiDropout/warning', 'Steering Reduced', Priority.MID, AudibleAlert.warningSoft)
  for _ in range(250):
    alert = step(drive)
  assert (alert.alert_type, alert.priority, alert.audible_alert) == ('mazdaTiDropout/warning', Priority.LOWER, AudibleAlert.none)
  alert = step(drive, events=[EventName.steerSaturated], types=[ET.WARNING])
  assert (alert.alert_type, alert.audible_alert) == ('steerSaturated/warning', AudibleAlert.promptRepeat)
  for _ in range(100):
    step(drive, events=[EventName.steerSaturated], types=[ET.WARNING])
  alert = step(drive)                                         # the curve is over
  assert (alert.alert_type, alert.priority, alert.audible_alert) == ('mazdaTiDropout/warning', Priority.LOWER, AudibleAlert.none)
  # every other car (no hooks): nothing
  other = _selfdrived(None)
  for _ in range(100):
    assert step(other).alert_text_1 == ''
