"""The emulated radar while the car's cruise is engaged and openpilot is not commanding it, and the drop of that cruise
when openpilot lets go (opendbc/car/mazda/pcm_cruise.py), through the real CarState and CarController, with every frame
checked by the panda's param-265 safety model (emulation_bus.Panda: libsafety plus panda main.c's heartbeat tick)."""
import pytest

from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.pcm_cruise import CAN_LAG_NS, EmulationFrames, PandaControls, PcmCruise
from opendbc.car.mazda.stock_aol import ti_re_qualified
from opendbc.car.mazda.values import CAR
from opendbc.car.mazda.tests.emulation_bus import CRZ_BTNS, CRZ_CTRL, CRZ_INFO, MS, Car, Control, World, keepalive, ti_re_cp

ENGAGED = Control()
PAUSED = Control(long_active=False)
OFF = Control(enabled=False, long_active=False)


def test_the_owner_configuration_is_the_one_that_gets_it():
  for cp in (ti_re_cp(), ti_re_cp(hybrid=True), ti_re_cp(experience=0)):
    assert ti_re_qualified(cp) and CarInterface(cp).CC.pcm_cruise is not None and CarInterface(cp).CC.cruise_buttons is not None
  stock = CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021)   # param 0, stock longitudinal
  assert CarInterface(stock).CC.pcm_cruise is None and CarInterface(stock).CC.cruise_buttons is None
  for param in (0, 257, 9):            # the flags alone, radar emulation without the TI, the TI without radar emulation
    assert CarInterface(ti_re_cp(safety_param=param)).CC.pcm_cruise is None


# --- R9: a gas override or a paused longitudinal keeps the cruise fed ---------------------------------------------------

def test_gas_override_while_moving_is_active_and_neutral_from_the_first_frame():
  car = Car()
  car.step(World(), ENGAGED, 50)
  assert all(i.acc_active and i.cmd > 0 for i in car.infos(10))
  press = car.n
  car.step(World(gas=300), ENGAGED, 2)          # carControl follows the pedal two cycles later
  car.step(World(gas=300), PAUSED, 100)
  release = car.n
  car.step(World(), PAUSED, 2)                  # released, carControl not back yet
  car.step(World(), ENGAGED, 50)
  during = car.pairs(press, release)
  assert car.out[press]["info"] is not None and keepalive(car.out[press]["info"], car.out[press]["ctrl"], gas=True)
  assert during and all(keepalive(i, c, gas=True) for i, c in during)
  assert all(keepalive(i, c, gas=False) for i, c in car.pairs(release, release + 2))   # ACC_ACTIVE_2 back at once
  assert all(i.acc_active and i.cmd > 0 for i in car.infos(release + 2))                 # openpilot's command again
  assert not any(i.standby for i in car.infos())
  assert car.panda.refused == []


def test_gas_from_a_standstill_hold_is_never_standby():
  """Route 0000004f seg 8, 20:09:03.87-04.83: a light press from openpilot's stop. Before, the frames went standby for the
  whole press and the car's cruise surged (+4.4 m/s^2)."""
  car = Car()
  v = 4.0
  while v > 0.0:
    v = max(0.0, v - 0.02)
    car.step(World(v=v), Control(accel=-1.0, state="stopping" if v < 1.0 else "pid"))
  car.step(World(v=0.0), Control(accel=-2.0, state="stopping"), 400)
  assert car.infos()[-1].cmd < 0 and car.ctrls()[-1].profile in (3, 4)    # holding
  press = car.n
  car.step(World(v=0.0, gas=250), Control(accel=-2.0, state="stopping"), 2)
  for _ in range(90):
    v += 0.03
    car.step(World(v=v, gas=250), PAUSED)
  release = car.n
  car.step(World(v=v), PAUSED, 2)
  car.step(World(v=v), Control(accel=1.2), 50)
  assert all(keepalive(i, c, gas=True) for i, c in car.pairs(press, release))
  assert not any(i.standby for i in car.infos(press))
  assert car.panda.refused == []


def test_a_tap_at_a_standstill_bridges_until_carcontrol_is_back():
  car = Car()
  car.step(World(v=0.0), Control(accel=-2.0, state="stopping"), 300)
  tap = car.n
  car.step(World(v=0.0, gas=120), Control(accel=-2.0, state="stopping"), 3)
  car.step(World(v=0.0), Control(long_active=False, accel=-2.0, state="stopping"), 2)
  car.step(World(v=0.0), Control(accel=-2.0, state="stopping"), 20)
  assert not any(i.standby for i in car.infos(tap))
  assert car.panda.refused == []


def test_a_paused_longitudinal_while_moving_is_neutral():
  """Route 0000004f seg 8 from 20:09:05.16: openpilot engaged (soft-disabling), its longitudinal paused, no pedal."""
  car = Car()
  car.step(World(), ENGAGED, 30)
  start = car.n
  car.step(World(), PAUSED, 150)
  assert all(keepalive(i, c, gas=False) for i, c in car.pairs(start))
  assert car.panda.refused == []


def test_at_a_stop_without_the_gas_nothing_changes():
  car = Car()
  car.step(World(v=0.0), Control(long_active=False, accel=0.0), 50)
  assert all(i.standby for i in car.infos()) and all(c.crz_active == 0 for c in car.ctrls())


@pytest.mark.parametrize("lag", (0, 1, 3))
def test_after_a_brake_no_keepalive_until_the_cruise_engages_again(lag):
  """The brake drops the panda's controls_allowed (generic_rx_checks) until the next rising edge of the cruise, and
  CRZ_CTRL.CRZ_ACTIVE needs it. openpilot can still be engaged with its longitudinal withdrawn for a few cycles."""
  car = Car()
  car.step(World(), ENGAGED, 30)
  brake = car.n
  car.step(World(brake=True), ENGAGED, 2)
  car.step(World(), PAUSED, lag)
  car.step(World(), OFF, 30)
  assert not car.panda.controls_allowed
  seen = car.seen(brake, "brake", True)
  assert all(i.standby for i in car.infos(seen)) and all(c.crz_active == 0 for c in car.ctrls(seen))
  assert not car.cancel_cycles(brake)
  # the cruise cycles (the driver's SET): openpilot engaged again, its gas override fed again
  car.step(World(cruise=False), OFF, 10)
  again = car.n
  car.step(World(), ENGAGED, 30)
  car.step(World(gas=200), PAUSED, 30)
  assert all(keepalive(i, c, gas=True) for i, c in car.pairs(again + 30))
  assert car.panda.refused == []


def test_cruise_off_is_standby_at_once():
  car = Car()
  car.step(World(), ENGAGED, 30)
  off = car.n
  car.step(World(cruise=False), ENGAGED, 2)     # carControl still engaged
  car.step(World(cruise=False), OFF, 10)
  assert all(i.standby for i in car.infos(car.seen(off, "cruise", False)))
  assert car.panda.refused == []


@pytest.mark.parametrize("phase", (0, 1))
def test_a_gas_press_is_acted_on_before_carcontrol_follows(phase):
  """The panda refuses a command once it has seen the gas (longitudinal.h get_longitudinal_allowed), and it sees the gas
  a cycle before the car controller does. Before this change the command frames of the cycles until carControl followed
  were refused (route 00000041: 72-92 ms CRZ_INFO gaps at 06:32:15.77 and 06:32:19.47); now at most the one CRZ_INFO pair
  computed in the cycle before the gas was seen."""
  refused = {}
  for ti_re in (True, False):
    car = Car(ti_re_cp() if ti_re else ti_re_cp(safety_param=0))
    car.step(World(), ENGAGED, 30 + phase)
    car.step(World(gas=300), ENGAGED, late=True)          # the panda has seen the gas, the car controller not yet
    car.step(World(gas=300), ENGAGED, 2)
    car.step(World(gas=300), PAUSED, 30)
    refused[ti_re] = car.panda.refused
    assert all(r[1] == CRZ_INFO for r in car.panda.refused)
  assert len(refused[False]) >= 2 and len(refused[True]) <= 2 and len(refused[True]) < len(refused[False])


def test_engaged_frames_are_byte_identical_without_pedals():
  """Steady driving, a stop, a hold and a restart, no pedal: the same frames as the controller without pcm_cruise."""
  def run(CP):
    car = Car(CP)
    for f in range(1200):
      if f < 300:
        car.step(World(v=8.0), Control(accel=0.5 if f % 100 < 50 else -0.5, lead=f % 40 < 20))
      elif f < 500:
        car.step(World(v=max(0.0, 8.0 - (f - 300) * 0.04)), Control(accel=-1.0, state="stopping"))
      elif f < 1000:
        car.step(World(v=0.0), Control(accel=-2.0, state="stopping"))
      else:
        car.step(World(v=min(3.0, (f - 1000) * 0.01)), Control(accel=1.2, state="starting", resume=True))
    return [[(a, d, b) for a, d, b in o["sends"] if a in (CRZ_INFO, CRZ_CTRL, CRZ_BTNS)] for o in car.out]
  assert run(ti_re_cp()) == run(ti_re_cp(safety_param=0))


def test_with_the_always_on_lateral_panda_policy_too():
  """Alternative experience 32: the panda's longitudinal permission is the AOL policy's, CRZ_CTRL still needs the raw
  controls_allowed. The same override and drop, nothing refused."""
  car = Car(experience=32)
  car.step(World(cruise=False), OFF, 50)          # MAIN on, then the driver's SET
  car.step(World(), ENGAGED, 60)
  car.step(World(gas=400), ENGAGED, 2)
  car.step(World(gas=400), PAUSED, 60)
  car.step(World(), ENGAGED, 60)
  car.step(World(), OFF, 60)
  car.step(World(cruise=False), OFF, 20)
  assert car.panda.refused == []
  assert car.cancel_cycles()


def test_can_invalid_stops_the_keepalive():
  car = Car()
  car.step(World(), ENGAGED, 30)
  start = car.n
  car.step(World(can_valid=False), PAUSED, 5)
  assert all(i.standby for i in car.infos(start))
  car.step(World(), PAUSED, 5)                    # a short blip: the panda's 1 s rx check cannot have dropped it
  assert keepalive(*car.pairs()[-1], gas=False)
  car.step(World(can_valid=False), PAUSED, CAN_LAG_NS // (10 * MS) + 1)
  car.step(World(), PAUSED, 10)                   # long enough that it might have: only a new rising edge restores it
  assert all(i.standby for i in car.infos(car.n - 10))


# --- R10: openpilot lets go of the car's cruise while moving -------------------------------------------------------------

def disengage(car: Car, after: int = 30, **world) -> int:
  car.step(World(**world), ENGAGED, after)
  start = car.n
  car.step(World(**world), OFF)
  return start


@pytest.mark.parametrize("btns_phase_ms", (0, 3, 7, 50, 96))
def test_drop_keepalive_then_one_cancel_on_the_car_frame_until_the_cruise_is_off(btns_phase_ms):
  car = Car(btns_phase_ms=btns_phase_ms)
  start = disengage(car)
  car.step(World(), OFF, 30)                       # 0.2 s, and at most one car frame period more
  assert all(keepalive(i, c, gas=False) for i, c in car.pairs(start))
  presses = car.cancel_cycles(start)
  assert len(presses) == 1
  p = presses[0]
  t_press = car.out[p]["t_ms"]
  assert t_press - car.out[start]["t_ms"] >= 200
  # in the cycle that received a car frame, with the counter after it
  assert car.out[p]["btns"], "not in a cycle with a car frame"
  frame_t, frame_ctr = car.out[p]["btns"][-1]
  assert 0 <= t_press - frame_t // MS <= 10
  assert ((car.out[p]["cancel"][3] >> 2) & 0xF) == (frame_ctr + 1) % 16
  # the car drops its cruise 130 ms later: standby frames, no more presses
  car.step(World(), OFF, p + 13 - car.n)
  off = car.n
  car.step(World(cruise=False), OFF, 50)
  assert len(car.cancel_cycles(start)) == 1
  assert all(i.standby for i in car.infos(car.seen(off, "cruise", False)))
  assert car.panda.refused == []


def test_presses_are_300_ms_apart_and_end_at_1_5_s_with_the_keepalive_at_1_8_s():
  car = Car(btns_phase_ms=40)
  start = disengage(car)
  car.step(World(), OFF, 400)                      # the car never drops it
  t0 = car.out[start]["t_ms"]
  times = [car.out[i]["t_ms"] - t0 for i in car.cancel_cycles(start)]
  assert len(times) == 5 and 200 <= times[0] < 300
  assert all(b - a >= 300 for a, b in zip(times, times[1:], strict=False)) and times[-1] < 1500
  active = [car.out[i]["t_ms"] - t0 for i in range(start, car.n) if car.out[i]["info"] is not None and car.out[i]["info"].acc_active]
  assert active and max(active) < 1800 and min(active) == 0
  assert all(i.standby for i in car.infos(start + 181))
  assert car.panda.refused == []


@pytest.mark.parametrize("tick_phase_ms", (5, 250, 500, 990))
def test_the_keepalive_ends_before_the_panda_heartbeat_timeout(tick_phase_ms):
  """pandad's heartbeat says "not engaged" two cycles before the car controller sees openpilot disengaged; at the third
  1 Hz tick the panda drops controls_allowed. No CRZ_ACTIVE frame is ever refused, whatever the tick phase."""
  car = Car(tick_phase_ms=tick_phase_ms, btns_phase_ms=60)
  car.step(World(), ENGAGED, 300)
  car.step(World(), Control(heartbeat=False), 2)
  car.step(World(), OFF, 500)
  assert not car.panda.controls_allowed
  assert car.panda.refused == []


def test_no_cancel_at_a_standstill_or_with_the_brake():
  car = Car()
  disengage(car, v=0.0)
  car.step(World(v=0.0), OFF, 200)
  assert not car.cancel_cycles() and all(i.standby for i in car.infos(31))
  car = Car()
  start = disengage(car)
  car.step(World(brake=True), OFF, 3)
  car.step(World(), OFF, 25)                       # still engaged after the brake (it never is): not within 300 ms
  assert not [i for i in car.cancel_cycles(start) if car.out[i]["t_ms"] - car.out[start + 3]["t_ms"] < 300]
  assert car.panda.refused == []


def test_no_cancel_once_pedals_shows_the_cruise_off():
  car = Car()
  start = disengage(car)
  car.step(World(), OFF, 5)
  car.step(World(cruise=False), OFF, 100)          # the car dropped it on its own
  assert not car.cancel_cycles(start)


def test_a_fresh_driver_set_after_a_drop_is_not_cancelled():
  car = Car()
  disengage(car)
  car.step(World(cruise=False), OFF, 50)
  set_ = car.n
  car.step(World(), OFF, 300)                      # the driver's SET, openpilot does not engage
  assert not car.cancel_cycles(set_) and all(i.standby for i in car.infos(set_))


def test_no_press_on_top_of_the_drivers_button():
  car = Car()
  start = disengage(car)
  car.step(World(button="CAN_OFF"), OFF, 40)       # the driver holds CANCEL (the car would drop it at once)
  assert not car.cancel_cycles(start)


class TestPandaControls:
  def test_follows_the_panda(self):
    p = PandaControls()
    assert not p.update(False, False, True, True, 0)
    assert p.update(True, False, True, True, 1)       # the rising edge
    assert not p.update(True, True, True, True, 2)    # brake
    assert not p.update(True, False, True, True, 3)   # and nothing but a new rising edge restores it
    assert not p.update(False, False, True, True, 4)
    assert p.update(True, False, True, True, 5)
    assert not p.update(True, False, True, False, 6)  # CAN invalid: not now
    assert p.update(True, False, True, True, 7)       # a blip
    p.update(True, False, True, False, 8)
    assert not p.update(True, False, True, False, 8 + CAN_LAG_NS)
    assert not p.update(True, False, True, True, 9 + CAN_LAG_NS)   # long enough to count as dropped

  def test_a_held_brake_at_a_stop_does_not_drop_it_but_its_rising_edge_does(self):
    p = PandaControls()
    p.update(True, True, False, True, 0)              # engaged with the brake already held at a stop: the edge drops it
    assert not p.allowed
    p = PandaControls()
    assert p.update(True, False, False, True, 0)
    assert not p.update(True, True, False, True, 1)


class TestPcmCruise:
  def frames(self, pcm, now_ms, **kw):
    args = {"master": True, "cruise_engaged": True, "brake": False, "gas": False, "standstill": False, "can_valid": True,
            "enabled": True, "long_active": True, "mrcc_switching": False, "v_ego": 15.0}
    args.update(kw)
    return pcm.update(now_ns=now_ms * MS, **args)

  def test_decisions(self):
    pcm = PcmCruise()
    assert self.frames(pcm, 0) == EmulationFrames.COMMAND
    assert self.frames(pcm, 10, gas=True) == EmulationFrames.KEEPALIVE
    assert self.frames(pcm, 20, long_active=False) == EmulationFrames.KEEPALIVE
    assert self.frames(pcm, 30, master=False) == EmulationFrames.STANDBY
    assert self.frames(pcm, 40, cruise_engaged=False) == EmulationFrames.STANDBY
    assert self.frames(pcm, 50) == EmulationFrames.COMMAND                       # a new rising edge
    assert self.frames(pcm, 60, brake=True) == EmulationFrames.STANDBY
    assert self.frames(pcm, 70, long_active=False) == EmulationFrames.STANDBY   # the panda dropped controls_allowed

  def test_drop_timeline(self):
    pcm = PcmCruise()
    self.frames(pcm, 0)
    seen = {t: (self.frames(pcm, t, enabled=False, long_active=False), pcm.want_cancel) for t in range(10, 2100, 10)}
    assert seen[10] == (EmulationFrames.KEEPALIVE, False) and seen[200] == (EmulationFrames.KEEPALIVE, False)
    assert seen[210] == (EmulationFrames.KEEPALIVE, True) and seen[1500] == (EmulationFrames.KEEPALIVE, True)
    assert seen[1510] == (EmulationFrames.KEEPALIVE, False) and pcm.drop_failed
    assert seen[1800] == (EmulationFrames.KEEPALIVE, False) and seen[1810] == (EmulationFrames.STANDBY, False)

  def test_no_cancel_of_its_own_while_mrcc_switch_drops_the_cruise(self):
    pcm = PcmCruise()
    self.frames(pcm, 0)
    for t in range(10, 1000, 10):
      assert self.frames(pcm, t, enabled=False, long_active=False, mrcc_switching=True) == EmulationFrames.KEEPALIVE
      assert not pcm.want_cancel
