"""The TI + radar emulation car switched off in P (selfdrive_hooks.ParkedOffTail and its call site in selfdrived.step):
the harness ignition line holds the device onroad for 52-174 s after the car's CAN goes quiet, and the
"CAN Bus Disconnected: Likely Faulty Cable" alert used to show for all of it at every park."""
import ast
from types import SimpleNamespace as NS

import pytest
from opendbc.car import structs
from openpilot.selfdrive.selfdrived.events import ET, EventName, Events
from openpilot.starpilot.car.mazda.selfdrive_hooks import PARKED_OFF_DWELL_NS, PARKED_OFF_MAX_NS, MazdaSelfdrive, ParkedOffTail
from openpilot.starpilot.car.mazda.tests.test_selfdrive_wiring import FakeParams, _hook_site, _run, cx9, ti_re

TAIL = (EventName.canBusMissing, EventName.controlsMismatch, EventName.locationdTemporaryError)


def parked(gear='park', standstill=True):
  return structs.CarState(canValid=False, canTimeout=True, gearShifter=gear, standstill=standstill).as_reader()


class Sm(dict):
  def __init__(self, *ignition_can, alive=True, seen=True):
    super().__init__(pandaStates=[NS(ignitionCan=i, ignitionLine=True) for i in ignition_can])
    self.seen, self.alive = {'pandaStates': seen}, {'pandaStates': alive}


def events_of(names):
  events = Events()
  for name in names:
    events.add(name)
  return events


def run(tail, seconds, *, cs=None, sm=None, enabled=False, names=TAIL, start=10_000_000_000, dt=10_000_000):
  """Feed `seconds` of 100 Hz selfdrived steps; returns the event names left at each step."""
  left = []
  for i in range(round(seconds * 1e9 / dt)):
    events = events_of(names)
    tail.update(events, cs or parked(), sm or Sm(False), enabled=enabled, now_ns=start + i * dt)
    left.append(tuple(events.names))
  return left


def test_constants():
  assert PARKED_OFF_DWELL_NS == 200_000_000 and PARKED_OFF_MAX_NS == 300_000_000_000


def test_the_can_alerts_go_after_the_dwell_and_everything_else_stays():
  left = run(ParkedOffTail(), 1.0)
  dropped = [i for i, names in enumerate(left) if EventName.canBusMissing not in names]
  assert dropped[0] == PARKED_OFF_DWELL_NS // 10_000_000 and dropped == list(range(dropped[0], len(left)))
  assert all(EventName.controlsMismatch in names and EventName.locationdTemporaryError in names for names in left)
  # canError ("Unknown Vehicle Variant") is the same CAN loss, before the timeout
  assert EventName.canError not in run(ParkedOffTail(), 0.3, names=(EventName.canError,))[-1]


def test_never_long_enough_for_the_alert_in_the_logged_tails():
  # the PERMANENT alerts need 1 s of their event; the alert came 0.47 s after ignitionCan fell (41--16), so the dwell
  # must end before that: here the event is present for at most the dwell after ignitionCan fell
  events = Events()
  tail = ParkedOffTail()
  shown = []
  for i in range(300):  # 3 s, canBusMissing throughout, ignitionCan false throughout
    events.clear()
    events.add(EventName.canBusMissing)
    tail.update(events, parked(), Sm(False), enabled=False, now_ns=10_000_000_000 + i * 10_000_000)
    shown += [a.alert_type for a in events.create_alerts([ET.PERMANENT], [None] * 6)]
  assert shown == []


@pytest.mark.parametrize('case', ('enabled', 'drive', 'moving', 'ignition_on', 'one_panda_on', 'stale', 'unseen'))
def test_kept_unless_switched_off_in_p_at_a_standstill_and_disengaged(case):
  kwargs = {'enabled': {'enabled': True}, 'drive': {'cs': parked('drive')}, 'moving': {'cs': parked(standstill=False)},
            'ignition_on': {'sm': Sm(True)}, 'one_panda_on': {'sm': Sm(False, True)}, 'stale': {'sm': Sm(False, alive=False)},
            'unseen': {'sm': Sm(False, seen=False)}}[case]
  assert all(EventName.canBusMissing in names for names in run(ParkedOffTail(), 2.0, **kwargs))


def test_any_break_restarts_the_dwell_and_it_ends_after_the_cap():
  tail = ParkedOffTail()
  run(tail, 1.0)
  assert EventName.canBusMissing in run(tail, 0.01, sm=Sm(True))[-1]  # ignitionCan back: a restart, or a glitch
  left = run(tail, 0.3, start=20_000_000_000)
  assert EventName.canBusMissing in left[0] and EventName.canBusMissing not in left[-1]
  tail = ParkedOffTail()
  run(tail, 0.3)
  assert EventName.canBusMissing not in run(tail, 0.01, start=10_000_000_000 + PARKED_OFF_MAX_NS)[-1]
  assert EventName.canBusMissing in run(tail, 0.01, start=10_000_000_000 + PARKED_OFF_MAX_NS + 10_000_000)[-1]


def test_only_ti_re_gets_it():
  events = events_of(TAIL)
  assert MazdaSelfdrive(cx9(), FakeParams()).parked_off is None
  assert not MazdaSelfdrive(cx9(), FakeParams()).parked_off_events(events, parked(), Sm(False), enabled=False,
                                                                   now_ns=10_000_000_000)
  hooks = MazdaSelfdrive(ti_re(), FakeParams())
  assert hooks.parked_off is not None
  assert not hooks.parked_off_events(events, parked(), Sm(False), enabled=False, now_ns=10_000_000_000)
  assert hooks.parked_off_events(events, parked(), Sm(False), enabled=False, now_ns=10_000_000_000 + PARKED_OFF_DWELL_NS)
  assert EventName.canBusMissing not in events.names


def test_selfdrived_filters_right_after_update_events():
  # after the car events, before anything reads them (the batch ENABLE filter, the AOL decisions, the state machine)
  body, index = _hook_site('parked_off_events')
  assert ast.unparse(body[index - 1]) == 'CS = self.event_car_state'
  assert 'self.update_events(CS)' in ast.unparse(body[index - 2])
  assert 'ET.ENABLE' in ast.unparse(body[index + 1])
  now = [10_000_000_000]
  clock = NS(monotonic_ns=lambda: now[0])
  step = _run(body[index:index + 1], ('self', 'CS'), {'time': clock})
  for hooks, enabled, expected in ((MazdaSelfdrive(ti_re(), FakeParams()), False, False),
                                   (MazdaSelfdrive(ti_re(), FakeParams()), True, True),
                                   (MazdaSelfdrive(cx9(), FakeParams()), False, True),
                                   (None, False, True)):
    drive = NS(mazda_hooks=hooks, sm=Sm(False), enabled=enabled)
    for i in range(30):
      now[0] = 10_000_000_000 + i * 10_000_000
      drive.events = events_of(TAIL)
      step(drive, parked())
    assert (EventName.canBusMissing in drive.events.names) is expected
