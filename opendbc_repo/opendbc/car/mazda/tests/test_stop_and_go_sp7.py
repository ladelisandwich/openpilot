"""Radar emulation stop-and-go the way openpilot 0.11 (StarPilot 7) drives it, closed loop at 100 Hz.

What openpilot gives the car controller here is not what StarPilot 6 gave it (test_stop_and_go.py models a start as the
long state 'starting' with startAccel 1.2):
- its own LongControl, used here as is: it has no 'starting' state. With values.openpilot_leaves_standstill it goes
  'pid' with the plan's go at the standstill, with the plan's own target as its command, and 'stopping' with the plan's
  stop. (Until 2026-12-27 it stayed 'stopping', at -2.0 m/s^2, until the car moved: the push came a second late);
- CC.cruiseControl.resume is the plan's no-shouldStop at the standstill, from one 20 Hz plan cycle to the next;
- carControl reaches the car controller one cycle after the carState it was computed from, and cc_lag cycles later
  still when card reuses the last carControl because the next one is late (routes 54-61: 21% of long-active cycles, two
  in a row on 0.17%);
- the planner's target at a standstill with faster lead takeoffs is +3.5 m/s^2, and it stays on the first moving cycle;
- with faster takeoffs controlsd publishes the long state LongControl has just computed, without them the one of the
  cycle before (state_lag): the first cycle of a go is then 'stopping' with the pid's command.

The car is a small model of what the logs show (routes 00000054 12:25:15-18 and 12:27:55-58, 00000057 12:26:16-20):
its hold lets go HOLD_RELEASE_S after openpilot's release (the RESUME_UNLATCHING frames; missed_pulses: it ignores that
many first) and, once it has, the car creeps at idle, or with openpilot's push if that has arrived (stuck: it does not
move at all), and a brake command does not hold it at the standstill; its hold
reads HOLD_STATE 3 (CarState.auto_hold_active) from HOLD_ENGAGE_S into the stop; ENGINE_DATA's speed
(CarState.standstill) reads 0 below ENGINE_STANDSTILL; moving, the car follows ACCEL_CMD CMD_DELAY_S late; braked to a
stop, it stays there while braked.

Every test runs on two car configurations: the owner's ("ti_re": the Torque Interceptor with radar emulation, safety
param 265, always-on lateral, so pcm_cruise.py and buttons.py run too, and the longitudinal tuning interface.py sets
with radar emulation) and the plain GEN1 + TI + radar emulation car of test_stop_and_go.py. The same car through the
real CarState, the panda and the hybrid layer: test_stop_and_go_bus.py."""
import logging
from collections import deque

import pytest

from opendbc.car.carlog import carlog
from opendbc.car.structs import car
from opendbc.car.mazda.carcontroller import (DEPARTURE_STOP_FRAMES, DEPARTURE_UNLATCH_RETRY_FRAMES, RESUME_PRESS_FRAMES,
                                             RESUME_SUSTAIN_FRAMES, RESUME_SUSTAIN_LEAD_FRAMES)
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.longitudinal import RADAR_BUS, accel_cmd_to_accel, accel_to_accel_cmd, near_stop_brake_accel
from opendbc.car.mazda.tests.emulation_bus import ti_re_cp
from opendbc.car.mazda.tests.test_stop_and_go import LANEINFO, emulation_car
from openpilot.selfdrive.controls.lib.longcontrol import LongControl

DT = 0.01
CRZ_INFO, CRZ_CTRL, CRZ_BTNS, RES_BIT = 0x21B, 0x21C, 0x09D, 0x04
PLAN_FRAMES = 5                  # the plan at 20 Hz
SUSTAIN_S = 0.5                  # how long openpilot's go has to last before the hold is released, nobody ahead
SUSTAIN_LEAD_S = 0.25            # and behind a car
START_ACCEL = 1.2                # the ceiling on the departure until 1 m/s (StarPilot 6's startAccel)
RELEASE_S = 0.5                  # without a go for this long at a standstill, the release is taken back
HOLD_RELEASE_S = 0.8             # the car's hold: release frames -> HOLD_STATE 2 plus the first creep (logs 0.7-0.95 s)
HOLD_ENGAGE_S = 3.0              # HOLD_STATE 3 this long into a stop (logs 2.9-3.5 s)
CREEP = 0.3                      # m/s^2 at idle (logs +0.29..+0.37)
ENGINE_STANDSTILL = 0.25         # m/s, ENGINE_DATA speed reads 0 below this (logs 0.25-0.29)
CMD_DELAY_S = 0.5                # moving, the car follows the command this late (logs 0.5-0.6 s)
TARGET_STANDSTILL = 3.5          # the planner's target at a standstill (faster lead takeoffs)
TARGET_MOVING = 0.6
STATE = {v: k for k, v in car.CarControl.Actuators.LongControlState.schema.enumerants.items()}
CONFIGS = ("ti_re", "plain")


def accel_cmd(dat: bytes) -> int:
  return (((dat[2] & 0x3) << 11) | (dat[3] << 3) | (dat[4] >> 5)) - 4096


def stop_bits(dat: bytes) -> bool:
  return bool((dat[5] >> 2) & 1)


def owners_cp(*, hybrid: bool = False):
  """The owner's car: TI + radar emulation, safety param 265, always-on lateral (alternative experience 32), and the
  longitudinal tuning interface.py gives radar emulation (the test CarParams have none: no RadarEmulationEnabled)."""
  CP = ti_re_cp(experience=32, hybrid=hybrid)
  CP.longitudinalTuning.kiBP = [0., 5., 20.]
  CP.longitudinalTuning.kiV = [0.18, 0.12, 0.08]
  CP.longitudinalActuatorDelay = 0.36
  return CP


def owners_car():
  CI = CarInterface(owners_cp())
  CS = CI.CS
  CS.cam_lkas = {"BIT_1": 0, "ERR_BIT_1": 0, "ERR_BIT_2": 0}
  CS.cam_laneinfo = dict.fromkeys(LANEINFO, 0)
  CS.lkas_allowed_speed = True
  CS.accel_button = 0
  CS.ti_lkas_allowed = True
  CS.crz_btns_counter = 0
  CS.fsc_settled_frames = 10**6
  CI.CC.radar_suppress_failed = False
  assert CI.CC.pcm_cruise is not None and CI.CC.cruise_buttons is not None
  return CI


@pytest.fixture(autouse=True, params=CONFIGS)
def config(request, monkeypatch):
  monkeypatch.setattr(Sp7Stop, "default_config", request.param)
  return request.param


class CarlogEvents(logging.Handler):
  def __init__(self):
    super().__init__()
    self.events: list[dict] = []

  def emit(self, record):
    if isinstance(record.msg, dict):
      self.events.append(record.msg)


@pytest.fixture
def carlog_events():
  handler = CarlogEvents()
  carlog.addHandler(handler)
  yield handler.events
  carlog.removeHandler(handler)


class Sp7Stop:
  """openpilot 0.11 and the car at a radar emulation stop, one 10 ms cycle per step()."""
  default_config = "ti_re"

  def __init__(self, *, hazards: bool = False, lead: bool = True, state_lag: bool = False, cc_lag: int = 0,
               missed_pulses: int = 0, creep: float = CREEP, stuck: bool = False, config: str | None = None):
    self.config = config or self.default_config
    self.CI = owners_car() if self.config == "ti_re" else emulation_car()
    self.state_lag = state_lag
    self.cc_lag = cc_lag
    self.cc_queue: deque = deque()
    self.CI.CS.hazard_lights = hazards
    self.loc = LongControl(self.CI.CP)
    self.lead = lead
    self.f = 0
    self.v, self.a = 0.0, 0.0
    self.held, self.release_frame, self.creeping = True, None, False
    self.missed_pulses, self.pulses, self.pulse_frames, self.unlatch_prev = missed_pulses, 0, [], False
    self.creep = creep
    self.stuck = stuck
    self.stand_frames = 0
    self.cmd = 0.0
    self.cmd_hist = deque([0.0] * int(round(CMD_DELAY_S / DT)), maxlen=int(round(CMD_DELAY_S / DT)))
    self.should_stop, self.a_target = True, 0.0
    self.blinkers = (False, False)
    self.cs_prev = self._cs(False)
    self.log: list[dict] = []

  def _cs(self, gas: bool):
    standstill = self.v < ENGINE_STANDSTILL
    cs = car.CarState.new_message(vEgo=self.v, aEgo=self.a, standstill=standstill, canValid=True, gasPressed=gas,
                                  leftBlinker=self.blinkers[0], rightBlinker=self.blinkers[1])
    cs.cruiseState.enabled = cs.cruiseState.available = True
    cs.cruiseState.standstill = standstill
    return cs

  def step(self, go: bool, *, wheel_res: bool = False, gas: bool = False, hazards: bool | None = None):
    f, prev = self.f, self.cs_prev
    cs = self._cs(gas)
    if f % PLAN_FRAMES == 0:
      # the plan, on the carState of its tick
      self.should_stop = not go
      self.a_target = 0.0 if not go else (TARGET_STANDSTILL if prev.standstill else TARGET_MOVING)
    # controlsd on the previous carState: its own LongControl, and CC.cruiseControl.resume as controlsd sets it
    long_active = not gas
    state_before = self.loc.long_control_state
    accel = float(self.loc.update(long_active, prev, self.a_target, self.should_stop, (-3.5, 3.5)))
    if not long_active:
      self.loc.reset()
    cc = car.CarControl.new_message(enabled=True, latActive=True, longActive=long_active)
    cc.actuators.accel = accel
    cc.actuators.longControlState = state_before if self.state_lag else self.loc.long_control_state
    cc.cruiseControl.resume = prev.cruiseState.standstill and not self.should_stop
    cc.cruiseControl.override = not long_active
    cc.hudControl.leadVisible = self.lead
    # card: the latest carControl it has, cc_lag cycles late
    self.cc_queue.append(cc.as_reader())
    while len(self.cc_queue) > self.cc_lag + 1:
      self.cc_queue.popleft()
    applied = self.cc_queue[0]
    self.CI.CS.out = cs
    self.CI.CS.accel_button = int(wheel_res)
    self.CI.CS.auto_hold_active = self.held and self.stand_frames * DT >= HOLD_ENGAGE_S
    if hazards is not None:
      self.CI.CS.hazard_lights = hazards
    _, sends = self.CI.apply(applied, int(f * DT * 1e9))
    info = next((bytes(d) for a, d, b in sends if a == CRZ_INFO and b == RADAR_BUS), None)
    ctrl = next((bytes(d) for a, d, b in sends if a == CRZ_CTRL and b == RADAR_BUS), None)
    res = any(a == CRZ_BTNS and b == 0 and d[0] & RES_BIT for a, d, b in sends)
    self.log.append({"f": f, "v": self.v, "standstill": cs.standstill, "state": str(applied.actuators.longControlState),
                     "accel": applied.actuators.accel, "resume": applied.cruiseControl.resume, "go": not self.should_stop,
                     "res": res, "info": info, "ctrl": ctrl})

    # the car
    if info is not None:
      self.cmd = accel_cmd_to_accel(accel_cmd(info), self.v)
      unlatch = bool((info[6] >> 6) & 1)
      if unlatch and not self.unlatch_prev:
        self.pulses += 1
        self.pulse_frames.append(f)
        if self.held and self.release_frame is None and self.pulses > self.missed_pulses:
          self.release_frame = f + int(round(HOLD_RELEASE_S / DT))
      self.unlatch_prev = unlatch
    delayed = self.cmd_hist[0]
    self.cmd_hist.append(self.cmd)
    if gas:
      a = 1.0
      self.held = self.creeping = False
    elif self.held:
      a = 0.0
      if self.release_frame is not None and f >= self.release_frame:
        self.held, self.creeping = False, True
    elif self.creeping:
      a = 0.0 if self.stuck else max(self.creep, delayed)   # released at the standstill: the brake command does not hold it (logs)
      self.creeping = self.v < ENGINE_STANDSTILL
    elif self.v <= 0.0 and delayed < 0.0:
      a = 0.0                               # braked to a stop
    else:
      a = delayed if delayed < 0.0 else max(delayed, self.creep)
    self.a = a
    self.v = max(0.0, self.v + a * DT)
    self.stand_frames = self.stand_frames + 1 if self.v == 0.0 else 0
    self.cs_prev = cs
    self.f += 1

  def run(self, seconds: float, go, **kw):
    """go: bool, or a function of the time (s) since the start of this run."""
    t0 = self.f
    for _ in range(int(round(seconds / DT))):
      self.step(go((self.f - t0) * DT) if callable(go) else go, **kw)
    return self

  # views
  def infos(self, start: int = 0, end: int | None = None):
    return [(e["f"], e["info"]) for e in self.log[start:end] if e["info"] is not None]

  def res_frames(self, start: int = 0, end: int | None = None):
    return [e["f"] for e in self.log[start:end] if e["res"]]

  def first(self, key, start: int = 0):
    return next((e["f"] for e in self.log[start:] if key(e)), None)

  def moved(self, start: int = 0):
    """The first cycle from start whose carState is not standstill."""
    return self.first(lambda e: not e["standstill"], start)

  def unlatch(self, start: int = 0):
    return self.first(lambda e: e["info"] is not None and (e["info"][6] >> 6) & 1, start)


def holding(info: bytes) -> bool:
  """The hold: a brake command, or the latched hold (ACCEL_CMD -1 with the stop bits cleared, as stock)."""
  return accel_cmd(info) < 0


def released(info: bytes) -> bool:
  return accel_cmd(info) >= 0 and not (info[5] >> 2) & 1 and not (info[6] >> 4) & 1


def stopped(sim: Sp7Stop, seconds: float) -> Sp7Stop:
  """At a standstill with openpilot stopped for that long (its own LongControl in 'stopping', the car held)."""
  return sim.run(seconds, False)


def leaves_once(sim: Sp7Stop, moved: int) -> bool:
  """From its first motion the car never stops again and gets under way."""
  after = [e["v"] for e in sim.log[moved:]]
  return min(after) > 0.2 and after[-1] > 3.0


# --- R1: a plan flicker at a standstill releases nothing ----------------------------------------------------------------

@pytest.mark.parametrize("stop_s", [3.0, 21.0])
@pytest.mark.parametrize("lead, go_s", [(True, 0.05), (True, 0.1), (True, 0.2), (False, 0.05), (False, 0.35), (False, 0.45)])
def test_a_short_go_at_a_standstill_changes_nothing_on_the_bus(stop_s, lead, go_s):
  """Routes 00000054 12:25:15.1 and 12:27:55.35 (one plan cycle, a lead creeping off 4 m ahead, 21 s and 105 s into
  the stop) and 12:31:52.65 (0.35 s, no lead, then 38 s more of the model's stop). The same stop without the flicker sends
  the same bytes: no RES, no unlatching, the stop bits and the hold as they were."""
  def plan(flicker):
    return lambda t: flicker and stop_s <= t < stop_s + go_s
  base = Sp7Stop(lead=lead).run(stop_s + 6.0, plan(False))
  sim = Sp7Stop(lead=lead).run(stop_s + 6.0, plan(True))
  assert any(e["resume"] and e["state"] == "pid" for e in sim.log)   # openpilot did say go, with its own command
  assert sim.res_frames() == [] and sim.unlatch() is None
  assert [e["info"] for e in sim.log] == [e["info"] for e in base.log]
  assert [e["ctrl"] for e in sim.log] == [e["ctrl"] for e in base.log]
  assert sim.moved() is None


# --- R2: a sustained go releases at any stop length and stays released until the car moves -----------------------------

@pytest.mark.parametrize("stop_s", [1.5, 4.0, 10.0, 30.0])
@pytest.mark.parametrize("lead", [True, False])
@pytest.mark.parametrize("state_lag", [False, True])
def test_a_sustained_go_releases_once_and_the_car_leaves_without_stopping_again(stop_s, lead, state_lag):
  """Route 00000057 12:26:16.3: openpilot's go held, the release went back to the hold brake and the stop bits after
  0.5 s, the car's hold let go anyway, the car crept against the brake and was braked to a stop a metre on. Stops
  shorter than 6 s were not released at all (00000055 19:48:57.9, the driver's gas)."""
  sim = stopped(Sp7Stop(lead=lead, state_lag=state_lag), stop_s)
  go = sim.f
  sim.run(8.0, True)
  moved = sim.moved(go)
  assert moved is not None
  # openpilot's long control is the real one: 'pid' with the planner's standstill target while it says go
  standing = [e for e in sim.log[go + 2:moved] if e["resume"]]
  assert standing and all(e["state"] == "pid" and e["accel"] > 3.0 for e in standing)
  # released on the cycle that completes the wait (or the next: CRZ_INFO goes out every other cycle)
  release, waited = sim.unlatch(go), int((SUSTAIN_LEAD_S if lead else SUSTAIN_S) / DT) - 1
  assert release is not None and 0 <= release - go - waited <= 3
  # the first RES with the release, then every RESUME_PRESS_FRAMES
  res = [f for f in sim.res_frames(go) if f < moved]
  assert res and release - 2 <= res[0] <= release and res[0] - go >= waited
  assert {b - a for a, b in zip(res, res[1:], strict=False)} == {RESUME_PRESS_FRAMES}
  # from the release until the car moves: released, never back on the hold brake or the stop bits; one unlatch pulse; and
  # openpilot's start already, bounded: the car answers half a second late and its hold takes longer than that
  assert all(released(i) and accel_cmd(i) == 1200 for f, i in sim.infos(release, moved))
  assert sim.pulses == 1
  # so the car is pulling as soon as its hold has let go: walking pace within a second of its first motion (creeping until
  # a command sent only then arrives, it took 1.6 s)
  assert sim.first(lambda e: e["v"] >= 1.0, moved) - moved <= 100
  # it does not stop again: no re-roll
  assert leaves_once(sim, moved)


def test_the_release_waits_for_a_res_frame_on_the_bus():
  """The unlatch sequence starts with or after the first RES frame, as before (the car sees the button first)."""
  sim = stopped(Sp7Stop(), 10.0)
  go = sim.f
  sim.run(2.0, True)
  assert sim.res_frames(go)[0] <= sim.unlatch(go)


@pytest.mark.parametrize("accel, blinkers, leaves", [(0.2, (False, False), False), (0.29, (False, False), False), (0.35, (False, False), True),
                                                     (3.5, (True, False), False), (3.5, (False, True), False)])
def test_with_nobody_ahead_only_a_real_start_leaves(monkeypatch, accel, blinkers, leaves):
  """At a light with nobody ahead only the model holds the car (StarPilot's stop hold commits to some of these stops): its go alone
  came more than 3 s early at 9 of 41 logged stops, never when it asked for CLEAR_START_ACCEL (route 00000057 12:37, 57 s
  before the light changed). And a signalled turn waits for the driver. Behind a car neither applies: the lead MPC holds."""
  monkeypatch.setitem(globals(), "TARGET_STANDSTILL", accel)
  for lead in (False, True):
    sim = Sp7Stop(lead=lead)
    sim.blinkers = blinkers
    stopped(sim, 10.0).run(4.0, True)
    assert (sim.moved() is not None) == (leaves or lead)
    if not (leaves or lead):
      assert sim.res_frames() == [] and sim.unlatch() is None and all(holding(i) for f, i in sim.infos(300))


def test_a_start_with_nobody_ahead_stands_when_openpilot_asks_for_less_after_it(monkeypatch):
  """Once released the car's hold has let go: a command that dips below CLEAR_START_ACCEL before the car moves takes nothing back."""
  sim = stopped(Sp7Stop(lead=False), 10.0)
  go = sim.f
  sim.run(SUSTAIN_S + 0.1, True)
  assert sim.unlatch(go) is not None
  monkeypatch.setitem(globals(), "TARGET_STANDSTILL", 0.15)
  sim.run(7.0, True)
  moved = sim.moved(go)
  assert moved is not None and all(released(i) for f, i in sim.infos(sim.unlatch(go), moved)) and leaves_once(sim, moved)


def test_the_waits_are_whole_press_periods():
  """The first RES goes out with the release only because of this (carcontroller.py counts the presses from the go)."""
  assert RESUME_SUSTAIN_FRAMES % RESUME_PRESS_FRAMES == RESUME_SUSTAIN_LEAD_FRAMES % RESUME_PRESS_FRAMES == 0
  assert RESUME_SUSTAIN_FRAMES * DT == SUSTAIN_S and RESUME_SUSTAIN_LEAD_FRAMES * DT == SUSTAIN_LEAD_S


def test_the_push_is_openpilots_own_when_it_asks_for_less_than_the_start(monkeypatch):
  """A gentle go (the model's +0.4 behind a car that creeps off, route 00000064 12:26:41): that, not the ceiling."""
  monkeypatch.setitem(globals(), "TARGET_STANDSTILL", 0.4)
  sim = stopped(Sp7Stop(), 10.0)
  go = sim.f
  sim.run(4.0, True)
  release, moved = sim.unlatch(go), sim.moved(go)
  assert all(accel_cmd(i) == 400 for f, i in sim.infos(release, moved))          # nothing wound up while its hold held it


# --- what openpilot sends once the car moves after the release (R3, R4) --------------------------------------------------

@pytest.mark.parametrize("state_lag", [False, True])
def test_once_moving_openpilots_own_command_goes_out_bounded_by_the_start(state_lag):
  sim = stopped(Sp7Stop(state_lag=state_lag), 10.0)
  go = sim.f
  sim.run(8.0, True)
  moved = sim.moved(go)
  departure = [e for e in sim.log[moved:] if e["info"] is not None and e["v"] <= 1.0]
  # the planner's standstill target (+3.5) reaches the first moving cycle(s): never more than the start goes out
  assert any(e["accel"] > 3.0 for e in sim.log[moved:moved + 10])
  assert departure and max(accel_cmd(e["info"]) for e in departure) <= 1250
  # openpilot's own command, not the near-stop clamp: positive, and its own value once below the start
  pid = [e for e in departure if e["state"] == "pid"]
  assert pid and all(accel_cmd(e["info"]) > 0 for e in pid)
  assert all(abs(accel_cmd_to_accel(accel_cmd(e["info"]), e["v"]) - min(e["accel"], START_ACCEL)) < 0.01 for e in pid)
  # the first moving cycle still carries the standstill 'stopping': no brake spike from it
  assert all(accel_cmd(i) >= 0 for f, i in sim.infos(moved, moved + 3))
  # under way: the full command again
  fast = [e for e in sim.log[moved:] if e["info"] is not None and e["v"] > 1.1 and e["state"] == "pid"]
  assert fast and all(abs(accel_cmd_to_accel(accel_cmd(e["info"]), e["v"]) - e["accel"]) < 0.01 for e in fast)


@pytest.mark.parametrize("stop_s", [1.5, 4.0, 10.0, 30.0])
@pytest.mark.parametrize("cc_lag", [1, 2, 3])
@pytest.mark.parametrize("state_lag", [False, True])
def test_a_late_carcontrol_at_the_first_motion_neither_lurches_nor_stops_the_car(stop_s, cc_lag, state_lag):
  """card reuses the last carControl when the next one is late (on 21% of long-active cycles in routes 54-61, twice in a
  row on 0.17%). The first moving cycles then carry the standstill's resume and +3.5 for longer: no brake frame, nothing
  above the start, no stop bits, no second stop."""
  sim = stopped(Sp7Stop(state_lag=state_lag, cc_lag=cc_lag), stop_s)
  go = sim.f
  sim.run(8.0, True)
  moved = sim.moved(go)
  assert moved is not None
  stale = [e for e in sim.log[moved:moved + 12] if e["resume"] and e["accel"] > 3.0]
  assert len(stale) >= cc_lag                      # the late carControl did reach the moving car
  departure = [e["info"] for e in sim.log[moved:] if e["info"] is not None and e["v"] <= 1.0]
  assert departure and min(accel_cmd(i) for i in departure) >= 0 and max(accel_cmd(i) for i in departure) <= 1250
  assert not any(stop_bits(i) for i in departure)
  assert sim.pulses == 1 and leaves_once(sim, moved)


def moving_departure(state_lag: bool = False, cc_lag: int = 0, lead: bool = True) -> tuple[Sp7Stop, int, int]:
  """A 10 s stop, then openpilot's go: the car, its first motion and the go's start."""
  sim = stopped(Sp7Stop(state_lag=state_lag, cc_lag=cc_lag, lead=lead), 10.0)
  go = sim.f
  ref = stopped(Sp7Stop(state_lag=state_lag, cc_lag=cc_lag, lead=lead), 10.0).run(4.0, True)
  return sim, go, ref.moved(go)


@pytest.mark.parametrize("after_motion_s", [0.05, 0.3, 0.6, 1.0])
@pytest.mark.parametrize("plan_cycles", [1, 2, 4])
@pytest.mark.parametrize("state_lag", [False, True])
def test_a_stop_flicker_while_the_departure_crawls_does_not_stop_the_car(after_motion_s, plan_cycles, state_lag):
  """The plan's shouldStop flickers for 0.10-0.16 s at a crawl (2 of 18 logged approaches). In a departure that flicker
  latched the stop, and the near-stop braking took the car to a stop, the roll and stop again. Now openpilot's own
  stopping command goes out for it (no stop bits), and the car carries on."""
  sim, go, moved = moving_departure(state_lag)
  t0 = (moved - go) * DT + after_motion_s
  t1 = t0 + plan_cycles * PLAN_FRAMES * DT
  sim.run(8.0, lambda t: not t0 <= t < t1)
  assert sim.moved(go) == moved
  flicker = [e for e in sim.log[moved:] if e["state"] == "stopping" and not e["resume"] and e["accel"] <= 0.0]
  assert flicker                                   # openpilot did stop for it
  moving = [e["info"] for e in sim.log[moved:] if e["info"] is not None and e["v"] <= 1.0]
  assert not any(stop_bits(i) for i in moving)
  assert min(accel_cmd(i) for i in moving) >= -300 and max(accel_cmd(i) for i in moving) <= 1250
  assert leaves_once(sim, moved)


@pytest.mark.parametrize("state_lag", [False, True])
@pytest.mark.parametrize("cc_lag", [0, 2])
def test_openpilot_stopping_again_once_moving_gets_the_near_stop_braking(state_lag, cc_lag):
  """A real stop while the departure crawls: openpilot's own stopping command for DEPARTURE_STOP_FRAMES (the flicker
  tolerance), then the near-stop braking with the stop bits on every frame, to a stop."""
  sim = stopped(Sp7Stop(state_lag=state_lag, cc_lag=cc_lag), 10.0)
  go = sim.f
  sim.run(1.5, True)
  moved = sim.moved(go)
  assert moved is not None and sim.log[-1]["v"] < 1.0
  stop = sim.f
  sim.run(3.0, False)
  first = sim.first(lambda e: e["state"] == "stopping" and not e["resume"] and e["accel"] <= 0.0, stop)
  assert first is not None and first - stop <= PLAN_FRAMES + cc_lag + 2
  latched = first + DEPARTURE_STOP_FRAMES
  tolerated = [i for f, i in sim.infos(stop, latched)]
  assert tolerated and not any(stop_bits(i) for i in tolerated) and min(accel_cmd(i) for i in tolerated) >= -300
  braking = [(sim.log[f]["v"], i) for f, i in sim.infos(latched + 2) if not sim.log[f]["standstill"]]
  assert braking and all(accel_cmd(i) <= accel_to_accel_cmd(near_stop_brake_accel(v), v) + 1 and stop_bits(i) for v, i in braking)
  assert sim.log[-1]["v"] == 0.0


def test_a_stop_that_begins_while_the_car_still_reads_standstill_is_not_tolerated_twice():
  """openpilot's go ends just before ENGINE_DATA reads the creep: the tolerance runs from the stop's first cycle, so the
  near-stop braking comes DEPARTURE_STOP_FRAMES after it, not that long after the car reads moving."""
  sim, go, moved = moving_departure()
  stop_t = (moved - go - 10) * DT
  sim.run(6.0, lambda t: t < stop_t)
  stop = go + moved - go - 10
  assert sim.moved(go) == moved
  first_brake = sim.first(lambda e: e["info"] is not None and stop_bits(e["info"]) and not e["standstill"], moved)
  assert first_brake is not None and first_brake - stop <= PLAN_FRAMES + DEPARTURE_STOP_FRAMES + 4


def test_a_crawl_below_engine_datas_zero_is_not_taken_to_a_stop(monkeypatch):
  """41 of the 152 logged standstill readings were crawls whose wheels never stopped (ENGINE_DATA's speed is 0 below about 0.25 m/s):
  slowing behind a car that then drives on, openpilot never stops, and the car is not braked to a stop for the reading."""
  sim = Sp7Stop()
  sim.held, sim.v = False, 2.0
  sim.cs_prev = sim._cs(False)
  for target, there in ((-0.6, lambda: sim.v <= 0.55), (0.4, lambda: sim.v >= 1.5)):
    monkeypatch.setitem(globals(), "TARGET_STANDSTILL", target)
    monkeypatch.setitem(globals(), "TARGET_MOVING", target)
    while not there():
      sim.step(True)
      assert sim.f < 1500
  assert any(e["standstill"] for e in sim.log) and min(e["v"] for e in sim.log) > 0.15


# --- a go that turns back into a stop before the car moves ---------------------------------------------------------------

@pytest.mark.parametrize("state_lag", [False, True])
def test_a_stop_flicker_during_the_release_does_not_take_it_back(state_lag):
  """Route 0000000d 19:21:55.10: one plan cycle of stop 0.5 s into a release, then go again."""
  sim = stopped(Sp7Stop(lead=False, state_lag=state_lag), 10.0)
  go = sim.f
  sim.run(SUSTAIN_S + 0.25, True)
  release = sim.unlatch(go)
  sim.run(0.05, False)
  sim.run(6.0, True)
  moved = sim.moved(go)
  assert release is not None and moved is not None
  assert all(released(i) for f, i in sim.infos(release, moved))
  assert min(e["v"] for e in sim.log[moved:]) > 0.2


@pytest.mark.parametrize("go_s", [SUSTAIN_LEAD_S + 0.2, SUSTAIN_LEAD_S + 0.25])   # one plan cycle apart: the release's last
def test_openpilot_stopping_again_before_the_car_moves_takes_the_hold_back(go_s):   # cycle on both CRZ_INFO phases
  sim = stopped(Sp7Stop(), 10.0)
  go = sim.f
  sim.run(go_s, True)
  assert sim.unlatch(go) is not None
  stop = sim.f
  sim.run(4.0, False)
  infos = sim.infos(stop)
  # the release stands RELEASE_S into the stop (a flicker of it does not end it), then the hold and its stop bits again,
  # from the first frame: never a frame of the hold brake without them or with the cruise profile (CRZ_CTRL byte 3)
  back = next(f for f, i in infos if holding(i))
  assert RELEASE_S - 0.02 <= (back - stop) * DT <= RELEASE_S + 0.05
  assert all(holding(i) and stop_bits(i) for f, i in infos if f >= back)
  assert all(sim.log[f]["ctrl"][3] >> 5 >= 3 for f, i in infos if f >= back)
  assert sim.res_frames(stop + 1) == []


@pytest.mark.parametrize("ticks", [1, 3])
def test_a_go_that_has_not_lasted_does_not_let_go_of_a_car_creeping_against_the_brake(ticks):
  """A go taken back before the car moves: its hold lets go anyway and it creeps against the brake. Another go of 1 or 3 plan cycles
  at about the first motion, too short for a release, let go of the stop there: a frame at +2000 raw and up to 7 without the stop bits."""
  first = SUSTAIN_LEAD_S + 0.1
  ref = stopped(Sp7Stop(creep=0.5), 10.0)
  go = ref.f
  ref.run(first, True)
  ref.run(3.0, False)
  back, moved = next(f for f, i in ref.infos(ref.unlatch(go)) if holding(i)), ref.moved(go)
  assert back < moved and ref.log[-1]["v"] == 0.0
  carried = 0
  for tick in range((moved - go) // PLAN_FRAMES - ticks, (moved - go) // PLAN_FRAMES + 2):   # plan cycles since the first go
    sim = stopped(Sp7Stop(creep=0.5), 10.0).run(first, True)
    sim.run(3.0, lambda t, tick=tick: tick <= round((t + first) / DT) // PLAN_FRAMES < tick + ticks)
    carried += sum(e["resume"] and not e["standstill"] for e in sim.log[go:])
    assert all(holding(i) and stop_bits(i) for f, i in sim.infos(back))
  assert carried                                         # a moving cycle did carry the standstill's go


# --- the car's hold misses the release -----------------------------------------------------------------------------------

@pytest.mark.parametrize("stop_s", [4.0, 10.0])
@pytest.mark.parametrize("missed", [1, 2])
def test_a_release_the_cars_hold_missed_is_pulsed_again(stop_s, missed, carlog_events):
  """A release made about when the car's hold engages (about 3 s into a stop) can come too early for it: the hold then
  holds, the release stands at idle creep, and without a second RESUME_UNLATCHING the car sat there until the gas. Never
  seen in the logs (every release let the hold go on its first pulse): here the hold ignores its first pulse(s)."""
  sim = stopped(Sp7Stop(missed_pulses=missed), stop_s)
  go = sim.f
  sim.run(8.0, True)
  assert sim.pulses == missed + 1
  gaps = [b - a for a, b in zip(sim.pulse_frames, sim.pulse_frames[1:], strict=False)]
  assert all(abs(g - DEPARTURE_UNLATCH_RETRY_FRAMES) <= 2 for g in gaps)
  assert [e["event"] for e in carlog_events].count("mazdaEmulationUnlatchRetry") == missed
  moved = sim.moved(go)
  assert moved is not None and all(released(i) for f, i in sim.infos(sim.unlatch(go), moved))
  assert min(e["v"] for e in sim.log[moved:]) > 0.2


def test_no_second_pulse_once_the_cars_hold_has_let_go():
  """The car's hold lets go on the pulse but the car does not move (a steep uphill): standing released, wheels still, but
  HOLD_STATE no longer 3, so no second pulse."""
  sim = stopped(Sp7Stop(stuck=True), 10.0)
  sim.run(5.0, True)
  assert sim.pulses == 1 and sim.moved() is None and not sim.held


# --- R5: hazards, the wheel RES, the gas ---------------------------------------------------------------------------------

def test_hazards_at_a_standstill_keep_the_hold_through_a_sustained_go():
  sim = stopped(Sp7Stop(hazards=True), 10.0)
  go = sim.f
  sim.run(5.0, True)
  assert sim.res_frames() == [] and sim.unlatch() is None and sim.moved() is None
  assert all(holding(i) for f, i in sim.infos(go))


@pytest.mark.parametrize("on_s", [0.0, 0.01, 0.25, 0.5, 0.7, 0.75])   # after the release, which the car's hold follows HOLD_RELEASE_S later
@pytest.mark.parametrize("target", [0.6, 3.5])
def test_hazards_switched_on_before_the_wheels_turn_keep_the_car(monkeypatch, on_s, target):
  """openpilot goes on saying go ('pid', its own start command). Taken back at once and a stop again from the first frame: the car creeps
  off its released hold and is braked to a stop. It drove off with the hazards on (53-124 ft in 8 s)."""
  monkeypatch.setitem(globals(), "TARGET_STANDSTILL", target)
  sim = stopped(Sp7Stop(creep=0.6), 10.0)
  go = sim.f
  while sim.unlatch(go) is None:
    sim.step(True)
  sim.run(on_s, True)
  on = sim.f
  assert sim.log[-1]["v"] == 0.0 and accel_cmd(sim.infos(go)[-1][1]) == min(target, START_ACCEL) * 1000
  sim.run(5.0, True, hazards=True)
  assert sim.res_frames(on) == []
  assert all(holding(i) and stop_bits(i) for f, i in sim.infos(on))
  assert all(sim.log[f]["ctrl"][3] >> 5 >= 3 for f, i in sim.infos(on))     # the hold's CRZ_CTRL profiles
  assert sim.log[-1]["v"] == 0.0 and sum(e["v"] for e in sim.log[on:]) * DT < 0.5


def test_a_wheel_res_releases_at_once_and_openpilots_go_keeps_it():
  """A wheel RES 3 s into a stop (the old 6 s wait never applied to it): released the cycle it is seen, and kept while
  openpilot says go after the button is let go."""
  sim = stopped(Sp7Stop(), 3.0)
  press = sim.f
  sim.run(0.3, True, wheel_res=True)
  assert sim.unlatch(press) - press <= 2
  sim.run(6.0, True)
  moved = sim.moved(press)
  assert moved is not None
  assert all(released(i) for f, i in sim.infos(press + 2, moved))
  assert min(e["v"] for e in sim.log[moved:]) > 0.2


def test_a_wheel_res_with_the_hazards_on_still_releases():
  sim = stopped(Sp7Stop(hazards=True), 10.0)
  sim.run(2.0, True)
  assert sim.unlatch() is None
  press = sim.f
  sim.run(0.2, True, wheel_res=True)
  sim.run(5.0, True)
  moved = sim.moved(press)
  assert sim.unlatch(press) - press <= 2 and moved is not None
  assert all(released(i) for f, i in sim.infos(press + 2, moved))


def test_a_wheel_res_against_openpilots_stop_is_taken_back_after_the_release_window():
  """openpilot says stop: the driver's RES still releases at once, and the hold returns RELEASE_S after the button."""
  sim = stopped(Sp7Stop(), 10.0)
  press = sim.f
  sim.run(0.2, False, wheel_res=True)
  up = sim.f
  sim.run(2.0, False)
  assert sim.unlatch(press) - press <= 2
  back = next(f for f, i in sim.infos(up) if holding(i))
  assert (back - up) * DT <= RELEASE_S + 0.05


def test_the_gas_at_a_standstill_releases_at_once_whatever_the_plan():
  sim = stopped(Sp7Stop(), 10.0)
  press = sim.f
  sim.run(0.3, False, gas=True)
  # the override: nothing of the hold goes out from the first cycle openpilot reports it
  assert all(not holding(i) and released(i) for f, i in sim.infos(press + 1))


@pytest.mark.parametrize("tap_s", [0.02, 0.15, 0.2])
@pytest.mark.parametrize("target, signal", [(0.6, True), (0.2, False)])
def test_a_standing_car_is_a_stop_whatever_the_long_state_says(monkeypatch, tap_s, target, signal):
  """The driver taps the gas at a held stop and lets go, the plan already saying go: long control goes from 'off' straight to 'pid'. A go
  that does not count (a turn signal, or too weak with nobody ahead) leaves the car standing: with the stop bits, as at any stop."""
  monkeypatch.setitem(globals(), "TARGET_STANDSTILL", target)
  monkeypatch.setitem(globals(), "TARGET_MOVING", target)
  sim = Sp7Stop(lead=False)
  sim.blinkers = (signal, False)
  stopped(sim, 10.0).run(tap_s, True, gas=True)
  up = sim.f
  sim.run(6.0, True)
  assert "stopping" not in {e["state"] for e in sim.log[up:]} and sim.log[-1]["state"] == "pid"
  still = [e["info"] for e in sim.log[up + 1:] if e["v"] == 0.0 and e["info"] is not None]
  assert len(still) > 200 and all(holding(i) and stop_bits(i) for i in still)
  assert sim.res_frames(up) == [] and sim.log[-1]["v"] == 0.0


# --- a lead creeping off: the plan flickers go, then goes ----------------------------------------------------------------

@pytest.mark.parametrize("state_lag", [False, True])
def test_a_lead_creeping_off_the_car_leaves_once(state_lag):
  """Route 00000054 12:24:54-12:25:19: a lead 4 m ahead creeping off, one-cycle gos at 21 s, then the real go. One
  departure, no re-roll."""
  def plan(t):
    return any(s <= t < s + 0.05 for s in (8.0, 10.0, 12.5)) or t >= 14.0
  sim = Sp7Stop(state_lag=state_lag).run(22.0, plan)
  unlatches = [f for f, i in sim.infos() if (i[6] >> 6) & 1]
  waited = int((14.0 + SUSTAIN_LEAD_S) / DT) - 1
  assert unlatches and unlatches[0] >= waited
  assert sim.res_frames() and sim.res_frames()[0] >= waited
  moved = sim.moved()
  assert moved is not None and min(e["v"] for e in sim.log[moved:]) > 0.2


@pytest.mark.parametrize("state_lag", [False, True])
def test_a_crawl_that_reads_standstill_again_stays_released(state_lag):
  """After the departure, ENGINE_DATA's speed drops back to 0 for a moment (a crawl below 0.25 m/s): the long state is
  'pid' with the planner's standstill target again. No hold brake comes back, and the target goes out bounded."""
  sim = stopped(Sp7Stop(state_lag=state_lag), 10.0)
  go = sim.f
  sim.run(1.5, True)
  moved = sim.moved(go)
  assert moved is not None and sim.log[-1]["v"] < 1.0       # not under way yet: the same departure
  sim.cmd_hist.extend([0.0] * sim.cmd_hist.maxlen)
  sim.v = 0.2                                           # the crawl
  dip = sim.f
  sim.run(0.5, True)
  dipped = [e for e in sim.log[dip:] if e["standstill"] and e["info"] is not None]
  assert dipped and all(released(e["info"]) for e in dipped)
  assert max(accel_cmd(e["info"]) for e in dipped) <= 1250


@pytest.mark.parametrize("state_lag", [False, True])
def test_a_stop_flicker_into_a_crawl_that_reads_standstill_stays_released(state_lag):
  """A flicker of the plan's stop that begins while the departure crawls and goes on as ENGINE_DATA's speed drops to 0:
  released for the rest of the tolerance (where the window from the standstill was gone), not the hold at once."""
  sim, go, moved = moving_departure(state_lag)
  sim.run((moved - go) * DT + 0.3, True)
  while sim.f % PLAN_FRAMES:
    sim.step(True)
  sim.cmd_hist.extend([0.0] * sim.cmd_hist.maxlen)
  sim.v = 0.26                                          # just above ENGINE_DATA's 0
  flick = sim.f                                         # a plan cycle: the plan's stop from here
  sim.run(0.04, False)
  sim.v = 0.2                                           # the crawl reads standstill during the flicker
  sim.run(0.11, False)
  sim.run(3.0, True)
  dipped = [e["info"] for e in sim.log[flick:] if e["standstill"] and e["info"] is not None]
  assert dipped and all(released(i) for i in dipped)
  assert min(e["v"] for e in sim.log[flick:]) > 0.1 and sim.log[-1]["v"] > 1.0


# --- the first drives' record --------------------------------------------------------------------------------------------

def test_each_go_at_a_standstill_is_logged(carlog_events):
  sim = stopped(Sp7Stop(), 10.0)
  sim.run(0.05, True)                                   # one plan cycle
  sim.run(2.0, False)
  sim.run(6.0, True)                                    # the departure
  gos = [e for e in carlog_events if e["event"] == "mazdaEmulationStandstillGo"]
  assert len(gos) == 2
  assert gos[0]["frames"] == PLAN_FRAMES and not gos[0]["released"] and not gos[0]["moved"]
  assert gos[1]["frames"] > 100 and gos[1]["released"] and gos[1]["moved"] and not gos[1]["gas"]


# --- the panda --------------------------------------------------------------------------------------------------------

def test_the_stop_and_go_passes_the_panda(config):
  """Through the real CarState and the panda's param-265 safety (emulation_bus.Car, libsafety): a stop, a one-cycle go,
  a sustained go with openpilot's start command at the standstill (the panda sees the car standing), then the departure
  with the planner's standstill target on its first moving cycles. Nothing refused, the RES presses among it; ACCEL_CMD
  within the panda's +-2000 and the departure within the start."""
  if config != "ti_re":
    pytest.skip("the bus is the owner's car (param 265) whatever the configuration")
  from opendbc.car.mazda.tests.emulation_bus import Car, Control, World
  bus = Car()
  v = 4.0
  bus.step(World(v=v), Control(accel=-1.0, lead=True), 30)
  while v > 0.0:
    v = max(0.0, v - 0.03)
    bus.step(World(v=v), Control(accel=-1.0, state="stopping" if v < 1.0 else "pid", lead=True))
  bus.step(World(v=0.0), Control(accel=-2.0, state="stopping", lead=True), 700)
  blip = bus.n
  bus.step(World(v=0.0), Control(accel=3.5, state="pid", resume=True, lead=True), PLAN_FRAMES)
  bus.step(World(v=0.0), Control(accel=-2.0, state="stopping", lead=True), 100)
  go = bus.n

  def res(start, end=None):
    return [i for i, o in enumerate(bus.out[start:end], start) if any(a == CRZ_BTNS and d[0] & RES_BIT for a, d, b in o["sends"])]
  assert res(blip, go) == [] and all(i.cmd < 0 and not i.unlatching for i in bus.infos(blip, go))
  bus.step(World(v=0.0), Control(accel=3.5, state="pid", resume=True, lead=True), 130)
  moving = bus.n
  bus.step(World(v=0.3), Control(accel=3.5, state="pid", resume=True, lead=True))
  bus.step(World(v=0.3), Control(accel=3.5, lead=True), PLAN_FRAMES)
  for k in range(150):
    bus.step(World(v=0.3 + 0.006 * k), Control(accel=0.6, lead=True))
  assert bus.panda.refused == []
  assert res(go, moving) and all(i.cmd == 1200 and not i.stopping for i in bus.infos(go + int(SUSTAIN_LEAD_S / DT) + 5, moving))
  assert all(-2000 <= i.cmd <= 2000 for i in bus.infos())
  assert max(i.cmd for i in bus.infos(moving, moving + 100)) <= 1250
