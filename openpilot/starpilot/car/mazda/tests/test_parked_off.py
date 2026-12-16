"""The TI + radar emulation car switched off in P (selfdrive_hooks.ParkedOffTail and its call site in selfdrived.step):
the harness ignition line holds the device onroad for 52-174 s after the car's CAN goes quiet, and the
"CAN Bus Disconnected: Likely Faulty Cable" alert used to show for all of it at every park."""
import ast
from types import SimpleNamespace as NS

import pytest
from opendbc.car import structs
from openpilot.selfdrive.selfdrived.events import ET, EventName, Events
from openpilot.starpilot.car.mazda.selfdrive_hooks import (PARKED_OFF_CLEAN_NS, PARKED_OFF_DWELL_NS, PARKED_OFF_MAX_NS,
                                                           MazdaSelfdrive, ParkedOffTail)
from openpilot.starpilot.car.mazda.tests.test_selfdrive_wiring import FakeParams, _hook_site, _run, cx9, ti_re

TAIL = (EventName.canBusMissing, EventName.controlsMismatch, EventName.locationdTemporaryError)


def parked(gear='park', standstill=True, can_valid=False):
  return structs.CarState(canValid=can_valid, canTimeout=not can_valid, gearShifter=gear, standstill=standstill).as_reader()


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


def switching_off(tail=None, *, gap=0.9, start=10_000_000_000):
  """The car in P with ignition and valid CAN, then its CAN invalid for `gap` s while ignitionCan is still on (0.87 s at
  45--16, 0.91 s at 41--16): the next step with ignitionCan false (run's default, at `start`) is the switch-off."""
  tail = tail or ParkedOffTail()
  t = start - round((1.0 + gap) * 1e9)
  run(tail, 1.0, cs=parked(can_valid=True), sm=Sm(True), names=(), start=t)
  run(tail, gap, sm=Sm(True), start=t + 1_000_000_000)
  return tail


def test_constants():
  assert PARKED_OFF_DWELL_NS == 200_000_000 and PARKED_OFF_MAX_NS == 300_000_000_000
  assert PARKED_OFF_CLEAN_NS == 1_500_000_000


def test_the_can_alerts_go_after_the_dwell_and_everything_else_stays():
  left = run(switching_off(), 1.0)
  dropped = [i for i, names in enumerate(left) if EventName.canBusMissing not in names]
  assert dropped[0] == PARKED_OFF_DWELL_NS // 10_000_000 and dropped == list(range(dropped[0], len(left)))
  assert all(EventName.controlsMismatch in names and EventName.locationdTemporaryError in names for names in left)
  # canError ("Unknown Vehicle Variant") is the same CAN loss, before the timeout
  assert EventName.canError not in run(switching_off(), 0.3, names=(EventName.canError,))[-1]


@pytest.mark.parametrize('gap', (-0.15, 0.87, 0.91))
def test_never_long_enough_for_the_alert_in_the_logged_tails(gap):
  # the PERMANENT alerts need 1 s of their event; the alert came 0.47 s after ignitionCan fell (41--16), so the dwell
  # must end before that: here the event is present for at most the dwell after ignitionCan fell. The gaps between
  # carState's CAN going invalid and ignitionCan falling at the three logged parks (4f--14, 45--16, 41--16).
  tail = ParkedOffTail()
  start = 10_000_000_000
  if gap < 0:  # 4f--14: ignitionCan fell 0.15 s before the CAN went invalid
    run(tail, 1.0, cs=parked(can_valid=True), sm=Sm(True), names=(), start=start - 1_000_000_000)
    run(tail, -gap, cs=parked(can_valid=True), start=start)
    start += round(-gap * 1e9)
  else:
    switching_off(tail, gap=gap, start=start)
  events = Events()
  shown = []
  for i in range(300):  # 3 s, canBusMissing throughout, ignitionCan false throughout
    events.clear()
    events.add(EventName.canBusMissing)
    tail.update(events, parked(), Sm(False), enabled=False, now_ns=start + i * 10_000_000)
    shown += [a.alert_type for a in events.create_alerts([ET.PERMANENT], [None] * 6)]
  assert shown == []


@pytest.mark.parametrize('gap', (1.6, 2.5, 3.5))
def test_a_lost_can_or_harness_with_the_car_on_keeps_its_alert(gap):
  """CAN lost in P with the engine running (a safety judge's case): carState's CAN goes invalid at once and the panda
  clears ignitionCan only at its timeout, 3-4 s later. The alert must not be hidden for the next 300 s, nor after a shift
  to D (the stale carState would still read P)."""
  tail = switching_off(gap=gap)
  assert all(EventName.canBusMissing in names for names in run(tail, 5.0))
  assert gap > PARKED_OFF_CLEAN_NS / 1e9


def test_no_switch_off_seen_no_filter():
  # ignitionCan already false when first seen in P (selfdrived started after it fell), or seen falling outside P
  assert all(EventName.canBusMissing in names for names in run(ParkedOffTail(), 2.0))
  tail = ParkedOffTail()
  run(tail, 1.0, cs=parked('drive', can_valid=True), sm=Sm(True), names=(), start=8_000_000_000)
  run(tail, 0.5, cs=parked('drive'), sm=Sm(True), start=9_000_000_000)
  assert all(EventName.canBusMissing in names for names in run(tail, 2.0))


@pytest.mark.parametrize('case', ('enabled', 'drive', 'moving', 'ignition_on', 'one_panda_on', 'stale', 'unseen'))
def test_kept_unless_switched_off_in_p_at_a_standstill_and_disengaged(case):
  kwargs = {'enabled': {'enabled': True}, 'drive': {'cs': parked('drive')}, 'moving': {'cs': parked(standstill=False)},
            'ignition_on': {'sm': Sm(True)}, 'one_panda_on': {'sm': Sm(False, True)}, 'stale': {'sm': Sm(False, alive=False)},
            'unseen': {'sm': Sm(False, seen=False)}}[case]
  assert all(EventName.canBusMissing in names for names in run(switching_off(), 2.0, **kwargs))


def test_any_break_restarts_the_dwell_and_it_ends_after_the_cap():
  tail = switching_off()
  run(tail, 0.5)
  # ignitionCan back for a moment soon after the CAN went quiet (the 0x274 tail flips it per frame): the next fall is
  # still a switch-off, and the dwell starts again
  assert EventName.canBusMissing in run(tail, 0.01, sm=Sm(True), start=10_500_000_000)[-1]
  left = run(tail, 0.3, start=10_510_000_000)
  assert EventName.canBusMissing in left[0] and EventName.canBusMissing not in left[-1]
  # long after the CAN went quiet a fall is no switch-off any more: the alert stays (as on 9ecb1b6fd)
  run(tail, 0.01, sm=Sm(True), start=20_000_000_000)
  assert all(EventName.canBusMissing in names for names in run(tail, 1.0, start=20_010_000_000))
  tail = switching_off()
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
  switching_off(hooks.parked_off)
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
    drive = NS(mazda_hooks=hooks, sm=Sm(True), enabled=enabled)
    for i in range(30):  # the car on in P, then switched off: CAN invalid with ignitionCan still on, then off
      now[0] = 9_000_000_000 + i * 10_000_000
      drive.events = events_of(TAIL)
      step(drive, parked(can_valid=i < 20))
    drive.sm = Sm(False)
    for i in range(30):
      now[0] = 10_000_000_000 + i * 10_000_000
      drive.events = events_of(TAIL)
      step(drive, parked())
    assert (EventName.canBusMissing in drive.events.names) is expected
