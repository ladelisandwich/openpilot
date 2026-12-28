"""Radar emulation stop-and-go in the owner's configuration end to end, closed loop at 100 Hz: the car's frames through the
real CarState (emulation_bus: ENGINE_DATA, WHEEL_SPEEDS, PEDALS, CRZ_BTNS; here also EPB's HOLD_STATE, the hazard switch, and
ENGINE_DATA's speed reading 0 below ENGINE_STANDSTILL), the real CarController with pcm_cruise.py and buttons.py (safety param 265,
always-on lateral, the radar emulation longitudinal tuning), and every frame it sends through the panda's param-265
safety. Hybrid: emulation_bus.HybridCar adds the stock radar, which openpilot takes over at 10 m/s before the stop
(Experimental Mode on), and leaves the panda out.

openpilot as in test_stop_and_go_sp7.py: its own LongControl on the carState of the cycle before, the plan at 20 Hz,
CC.cruiseControl.resume as controlsd sets it, the planner's +3.5 m/s^2 at a standstill. The car: it approaches and is
braked to a stop by openpilot's command (CMD_DELAY_S late); its own hold engages HOLD_ENGAGE_S into the stop (HOLD_STATE
3) and lets go HOLD_RELEASE_S after a RESUME_UNLATCHING pulse (missed_pulses: it ignores that many first); before it
engages, a command that is not negative lets the car creep; once let go, the car creeps whatever is commanded while
ENGINE_DATA reads 0."""
from collections import deque

import pytest

from opendbc.car.structs import car
from opendbc.car.mazda.longitudinal import accel_cmd_to_accel
from opendbc.car.mazda.tests.emulation_bus import Car, Control, HybridCar, World
from opendbc.car.mazda.tests.test_stop_and_go_sp7 import (CMD_DELAY_S, CREEP, ENGINE_STANDSTILL, HOLD_ENGAGE_S,
                                                          HOLD_RELEASE_S, PLAN_FRAMES, SUSTAIN_LEAD_S, TARGET_MOVING,
                                                          TARGET_STANDSTILL, owners_cp)
from openpilot.selfdrive.controls.lib.longcontrol import LongControl

DT = 0.01
CRZ_BTNS, RES_BIT = 0x09D, 0x04
STATE = {v: k for k, v in car.CarControl.Actuators.LongControlState.schema.enumerants.items()}


class BusStop:
  """The owner's car at a radar emulation stop through the bus, one 10 ms cycle per step()."""
  def __init__(self, *, hybrid: bool = False, lead: bool = True, state_lag: bool = False, cc_lag: int = 0,
               missed_pulses: int = 0):
    harness = self

    class Bus(HybridCar if hybrid else Car):
      def car_frames(self, w, t_ns):
        frames, btns = super().car_frames(w, t_ns)
        kph = 0.0 if w.v < ENGINE_STANDSTILL else w.v * 3.6
        frames[0] = self.packer.make_can_msg("ENGINE_DATA", 0, {"SPEED": kph, "PEDAL_GAS": w.gas})
        frames.append(self.packer.make_can_msg("EPB", 0, {"HOLD_STATE": 3 if harness.hold else 2}))
        frames.append(self.packer.make_can_msg("TURN_SWITCH", 0, {"HAZARD": int(harness.hazards)}))
        return frames, btns

    self.hybrid, self.hazards = hybrid, False
    self.bus = Bus(owners_cp(hybrid=hybrid))
    if hybrid:
      self.bus.experimental = True
    self.loc = LongControl(self.bus.CP)
    self.lead, self.state_lag, self.cc_lag = lead, state_lag, cc_lag
    self.cc_queue: deque = deque()
    self.f = 0
    self.v = 10.0 if hybrid else 4.0
    self.approach_frames = int((8.0 if hybrid else 0.3) / DT)
    self.cmd_hist = deque([0.0] * int(round(CMD_DELAY_S / DT)), maxlen=int(round(CMD_DELAY_S / DT)))
    self.hold, self.released, self.release_at, self.stand_frames = False, False, None, 0
    self.missed_pulses, self.pulses, self.unlatch_prev = missed_pulses, 0, False
    self.should_stop, self.a_target = False, 0.0
    self.stop_frame: int | None = None
    self.cs_prev = None
    self.log: list[dict] = []

  def step(self, go: bool | None = None):
    """go None: the approach (cruising, then braking to a stop); True/False: the plan at the stop."""
    f = self.f
    prev = self.cs_prev
    if prev is not None:
      if f % PLAN_FRAMES == 0:
        if go is None:
          self.should_stop, self.a_target = f >= self.approach_frames and prev.vEgo < 0.5, 0.0 if f < self.approach_frames else -1.0
        else:
          self.should_stop = not go
          self.a_target = 0.0 if not go else (TARGET_STANDSTILL if prev.standstill else TARGET_MOVING)
      state_before = self.loc.long_control_state
      accel = float(self.loc.update(True, prev, self.a_target, self.should_stop, (-3.5, 3.5)))
      self.cc_queue.append(Control(enabled=True, long_active=True, accel=accel, lead=self.lead,
                                   state=STATE[int(state_before if self.state_lag else self.loc.long_control_state)],
                                   resume=prev.cruiseState.standstill and not self.should_stop))
    while len(self.cc_queue) > self.cc_lag + 1:
      self.cc_queue.popleft()
    ctl = self.cc_queue[0] if self.cc_queue else Control(enabled=True, long_active=True, accel=0.0, lead=self.lead)
    w = World(v=self.v)
    if self.hybrid:
      self.bus.run(w, ctl)
    else:
      self.bus.step(w, ctl)
    cs = self.bus.CI.CS.out
    out = self.bus.out[-1]
    info = out["info"]
    res = any(a == CRZ_BTNS and b == 0 and d[0] & RES_BIT for a, d, b in out["sends"])
    self.log.append({"f": f, "v": self.v, "standstill": cs.standstill, "state": ctl.state, "accel": ctl.accel,
                     "resume": ctl.resume, "res": res, "info": info, "hold_seen": self.bus.CI.CS.auto_hold_active})

    # the car
    if info is not None:
      self.cmd_hist.append(accel_cmd_to_accel(info.cmd, self.v) if info.acc_active else 0.0)
      if info.unlatching and not self.unlatch_prev:
        self.pulses += 1
        if self.hold and self.release_at is None:
          if self.pulses > self.missed_pulses:
            self.release_at = f + int(round(HOLD_RELEASE_S / DT))
      self.unlatch_prev = bool(info.unlatching)
    else:
      self.cmd_hist.append(self.cmd_hist[-1])
    delayed = self.cmd_hist[0]
    if f < self.approach_frames:
      a = 0.0
    elif self.v <= 0.0:
      self.stand_frames += 1
      if self.hold:
        a = 0.0
        if self.release_at is not None and f >= self.release_at:
          self.hold, self.released = False, True
      elif self.released:
        a = max(CREEP, delayed)
      elif self.stand_frames * DT >= HOLD_ENGAGE_S and delayed < 0.0:
        self.hold, a = True, 0.0
      else:
        a = 0.0 if delayed < 0.0 else max(CREEP, delayed)
    elif self.released and self.v < ENGINE_STANDSTILL:
      a = max(CREEP, delayed)
    else:
      if self.released:
        self.released = False
        self.cmd_hist.extend([max(CREEP, c) for c in list(self.cmd_hist)])
        delayed = self.cmd_hist[0]
      a = delayed if delayed < 0.0 else max(delayed, CREEP)
    v = max(0.0, self.v + a * DT)
    if self.v > 0.0 and v <= 0.0:
      self.stand_frames, self.hold, self.released, self.release_at = 0, False, False, None
      if self.stop_frame is None:
        self.stop_frame = f
    self.v = v
    self.cs_prev = cs
    self.f += 1

  def approach(self):
    """Cruise, then openpilot brakes the car to a stop; returns with the car stopped."""
    while self.stop_frame is None:
      self.step()
      assert self.f < 3000, "no stop"
    return self

  def run(self, seconds: float, go):
    t0 = self.f
    for _ in range(int(round(seconds / DT))):
      self.step(bool(go((self.f - t0) * DT)) if callable(go) else go)
    return self

  # views
  def moved(self, start: int):
    return next((e["f"] for e in self.log[start:] if not e["standstill"]), None)

  def unlatch(self, start: int):
    return next((e["f"] for e in self.log[start:] if e["info"] is not None and e["info"].unlatching), None)

  @property
  def refused(self):
    return [] if self.hybrid else self.bus.panda.refused


def leaves_once(sim: BusStop, moved: int) -> bool:
  after = [e["v"] for e in sim.log[moved:]]
  return min(after) > 0.2 and after[-1] > 3.0


@pytest.mark.parametrize("hybrid", [False, True])
@pytest.mark.parametrize("stop_s", [1.5, 4.0, 10.0])
def test_a_sustained_go_leaves_once(hybrid, stop_s):
  sim = BusStop(hybrid=hybrid).approach()
  if hybrid:
    assert sim.bus.CI.CC.hybrid_radar.emulating
  sim.run(stop_s, False)
  go = sim.f
  sim.run(9.0, True)
  moved = sim.moved(go)
  assert moved is not None and leaves_once(sim, moved)
  release = sim.unlatch(go)
  assert release is not None and -1 <= release - go - int(SUSTAIN_LEAD_S / DT) <= 5
  assert sim.pulses == 1
  # openpilot's start from the release on, while the car's hold lets go: it is pulling when it first moves
  assert all(e["info"].cmd == 1200 for e in sim.log[release:moved] if e["info"] is not None)
  departure = [e["info"] for e in sim.log[moved:] if e["info"] is not None and e["v"] <= 1.0]
  assert departure and 0 <= min(i.cmd for i in departure) and max(i.cmd for i in departure) <= 1250
  assert not any(i.stopping for i in departure)
  assert sim.refused == []


@pytest.mark.parametrize("hybrid", [False, True])
def test_a_one_cycle_go_releases_nothing(hybrid):
  sim = BusStop(hybrid=hybrid).approach()
  sim.run(10.0, False)
  blip = sim.f
  sim.run(6.0, lambda t: t < 0.05)
  assert any(e["resume"] for e in sim.log[blip:])
  assert not any(e["res"] for e in sim.log[blip:]) and sim.unlatch(blip) is None and sim.moved(blip) is None
  assert sim.refused == []


@pytest.mark.parametrize("hybrid", [False, True])
@pytest.mark.parametrize("plan_cycles", [1, 3])
def test_a_stop_flicker_while_the_departure_crawls_does_not_stop_the_car(hybrid, plan_cycles):
  ref = BusStop(hybrid=hybrid).approach()
  ref.run(10.0, False)
  go = ref.f
  ref.run(4.0, True)
  moved = ref.moved(go)
  sim = BusStop(hybrid=hybrid).approach()
  sim.run(10.0, False)
  t0 = (moved - go) * DT + 0.3
  sim.run(9.0, lambda t: not t0 <= t < t0 + plan_cycles * PLAN_FRAMES * DT)
  assert sim.moved(go) == moved and leaves_once(sim, moved)
  moving = [e["info"] for e in sim.log[moved:] if e["info"] is not None and e["v"] <= 1.0]
  assert not any(i.stopping for i in moving) and min(i.cmd for i in moving) >= -300
  assert sim.refused == []


@pytest.mark.parametrize("hybrid", [False, True])
def test_a_late_carcontrol_at_the_first_motion(hybrid):
  sim = BusStop(hybrid=hybrid, cc_lag=3, state_lag=True).approach()
  sim.run(10.0, False)
  go = sim.f
  sim.run(9.0, True)
  moved = sim.moved(go)
  assert moved is not None and leaves_once(sim, moved)
  departure = [e["info"] for e in sim.log[moved:] if e["info"] is not None and e["v"] <= 1.0]
  assert departure and 0 <= min(i.cmd for i in departure) and max(i.cmd for i in departure) <= 1250
  assert not any(i.stopping for i in departure) and sim.refused == []


@pytest.mark.parametrize("hybrid", [False, True])
def test_the_hazard_switch_before_the_wheels_turn_keeps_the_car(hybrid):
  """Pressed 0.6 s after openpilot's release, 0.2 s before the car's hold lets go, while openpilot goes on saying go."""
  sim = BusStop(hybrid=hybrid).approach()
  sim.run(10.0, False)
  go = sim.f
  sim.run(SUSTAIN_LEAD_S + 0.6, True)
  on, sim.hazards = sim.f, True
  assert sim.unlatch(go) is not None and sim.v == 0.0
  sim.run(5.0, True)
  assert not any(e["res"] for e in sim.log[on:])
  assert all(e["info"].cmd < 0 and e["info"].stopping for e in sim.log[on:] if e["info"] is not None)
  assert sim.v == 0.0 and sum(e["v"] for e in sim.log[on:]) * DT < 0.5
  assert sim.refused == []


def test_a_missed_release_pulse_is_sent_again_on_hold_state():
  """The car's hold ignores the first RESUME_UNLATCHING pulse: EPB HOLD_STATE 3 through the real CarState
  (auto_hold_active) and a second pulse 1.5 s on."""
  sim = BusStop(missed_pulses=1).approach()
  sim.run(10.0, False)
  go = sim.f
  sim.run(9.0, True)
  assert sim.log[go]["hold_seen"]
  moved = sim.moved(go)
  assert sim.pulses == 2 and moved is not None and leaves_once(sim, moved)
  assert sim.refused == []
