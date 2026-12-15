"""openpilot's CANCEL presses in step with the car's own CRZ_BTNS frames (opendbc/car/mazda/buttons.py), through the real
CarState and CarController on a simulated bus (emulation_bus), for every path that uses them: openpilot letting go of the
car's cruise under radar emulation (pcm_cruise.py), MrccSwitch in both its stages, and cancel_stuck_mrcc. A CANCEL only
because openpilot is disengaged under the stock radar keeps its frame % 10 timing."""
import random

import pytest

from opendbc.car.mazda.buttons import LOCKOUT_NS, MAX_AGE_NS
from opendbc.car.mazda.hybrid import RadarMaster
from opendbc.car.mazda.tests.emulation_bus import MS, Car, Control, World, ti_re_cp

OFF = Control(enabled=False, long_active=False)


def ctr(dat: bytes) -> int:
  return (dat[3] >> 2) & 0xF


def check_presses(car: Car, start: int = 0) -> list[int]:
  """Every CANCEL: in a cycle that received a car frame, 0-10 ms after it (the cycle is 10 ms) with its counter + 1, and
  none within 300 ms of another. Returns the press times (ms)."""
  times = []
  for i in car.cancel_cycles(start):
    o = car.out[i]
    assert o["btns"], f"press at {o['t_ms']} ms without a car frame in its cycle"
    frame_ns, frame_ctr = o["btns"][-1]
    assert 0 <= o["t_ms"] - frame_ns / MS < 10 + 1e-6
    assert ctr(o["cancel"]) == (frame_ctr + 1) % 16
    times.append(o["t_ms"])
  assert all(b - a >= LOCKOUT_NS // MS for a, b in zip(times, times[1:], strict=False)), times
  return times


@pytest.mark.parametrize("seed", range(12))
def test_random_phase_and_jitter(seed):
  """The car's 10 Hz frames at a random phase with up to +-3 ms jitter against the 100 Hz controller."""
  rng = random.Random(seed)
  car = Car(btns_phase_ms=rng.randrange(100), jitter_ms=3.0, seed=seed)
  car.step(World(), Control(), rng.randrange(30, 80))
  start = car.n
  car.step(World(), OFF, 160)                       # the car never drops it
  times = check_presses(car, start)
  assert 4 <= len(times) <= 5
  t0 = car.out[start]["t_ms"]
  assert 200 <= times[0] - t0 < 310 and times[-1] - t0 < 1500
  # this time the car drops it 130 ms after the first press: nothing more
  car2 = Car(btns_phase_ms=rng.randrange(100), jitter_ms=3.0, seed=seed + 100)
  car2.step(World(), Control(), 40)
  start = car2.n
  while not car2.cancel_cycles(start):
    car2.step(World(), OFF)
  car2.step(World(), OFF, 13)
  car2.step(World(cruise=False), OFF, 100)
  assert len(check_presses(car2, start)) == 1
  assert car.panda.refused == [] and car2.panda.refused == []


def test_a_lagging_control_loop_waits_for_the_next_car_frame():
  """A car frame that reaches the car controller more than MAX_AGE_NS late is not pressed after: the press would land
  too close to the car's next frame."""
  car = Car(btns_phase_ms=5)
  car.step(World(), Control(), 40)
  start = car.n                                     # disengaged at 410 ms: a press is due from 610 ms
  car.step(World(), OFF, 20)                        # up to 600 ms: none yet
  assert not car.cancel_cycles(start)
  car.step(World(), OFF, 5, take=False)             # 610-650 ms: the car's frame of 605 ms arrives, the control loop lags
  car.step(World(), OFF)                            # 660 ms: it takes all six packets at once, the frame 50 ms old
  assert car.CI.CS.crz_btns_fresh and car.CI.CS.crz_btns_age_ns > MAX_AGE_NS
  assert not car.cancel_cycles(start)
  car.step(World(), OFF, 6)                         # the car's next frame (705 ms), on time
  assert len(check_presses(car, start)) == 1


def test_stale_pedals_or_invalid_can_hold_the_press():
  car = Car(btns_phase_ms=0)
  car.step(World(), Control(), 40)
  start = car.n
  car.step(World(can_valid=False), OFF, 60)
  assert not car.cancel_cycles(start)
  car.step(World(), OFF, 60)
  assert check_presses(car, start)


@pytest.mark.parametrize("button", ("CAN_OFF", "RES", "SET_M", "DISTANCE_MORE"))
def test_never_on_top_of_the_drivers_button(button):
  car = Car()
  car.step(World(), Control(), 40)
  start = car.n
  car.step(World(button=button), OFF, 100)
  assert not car.cancel_cycles(start)


# --- hybrid: MrccSwitch and cancel_stuck_mrcc ------------------------------------------------------------------------------

def hybrid_car(CP=None, **kw) -> Car:
  """Hybrid long already emulating (the stock radar silent and ours), the driver in experimental mode."""
  car = Car(CP if CP is not None else ti_re_cp(hybrid=True), **kw)
  cc = car.CI.CC
  cc._publish_hybrid_master = lambda status: None
  cc._hybrid_experimental = lambda: True
  cc.hybrid_radar.state = RadarMaster.EMULATING
  cc.hybrid_radar.restore_from_emulation = True
  cc.hybrid_arbiter.want_emulation = True
  return car


def choose_mrcc(car: Car) -> None:
  car.CI.CC._hybrid_experimental = lambda: False


def test_mrcc_switch_drop_presses_on_the_car_frame():
  """Route 00000040 seg 45, 19:34:50.8: MrccSwitch pressed CANCEL at frame % 10 for 1.5 s and the cruise never dropped
  (mazdaHybridMrccSwitchFailed). Now every press follows a car frame."""
  car = hybrid_car(btns_phase_ms=37)
  car.step(World(v=20.0), Control(), 50)
  assert car.CI.CC.hybrid_radar.transmitting
  choose_mrcc(car)
  start = car.n
  car.step(World(v=20.0), Control(), 200)          # dropping: the car does not drop it
  times = check_presses(car, start)
  assert 4 <= len(times) <= 6 and car.CI.CC.mrcc_switch.failed
  assert car.panda.refused == []


def test_mrcc_switch_hand_back_stage_presses_on_the_car_frame():
  car = hybrid_car(btns_phase_ms=81)
  car.step(World(v=20.0), Control(), 50)
  choose_mrcc(car)
  start = car.n
  while not car.cancel_cycles(start):
    car.step(World(v=20.0), Control())
  car.step(World(v=20.0, cruise=False), OFF, 20)   # dropped: the radar is handed back (it stays silent here)
  sw = car.CI.CC.mrcc_switch
  assert sw.handing_back and car.CI.CC.hybrid_radar.state == RadarMaster.RESTORING
  again = car.n
  car.step(World(v=20.0), OFF, 100)                 # the driver's RES lands on our frames before the radar is back
  assert check_presses(car, again)
  assert car.panda.refused == []


def test_cancel_stuck_mrcc_presses_on_the_car_frame_and_plain_cancel_keeps_frame_10():
  def stuck_car(stuck: bool, CP=None) -> Car:
    car = Car(CP if CP is not None else ti_re_cp(hybrid=True), btns_phase_ms=3)
    cc = car.CI.CC
    cc._publish_hybrid_master = lambda status: None
    cc._hybrid_experimental = lambda: False
    if stuck:
      cc.mrcc_resync.failed = True
      cc.hybrid_radar.silence_failed = True
    car.step(World(v=20.0), Control(enabled=False, long_active=False, cancel=True), 150)
    assert not cc.hybrid_radar.transmitting
    return car

  car = stuck_car(True)
  assert car.CI.CC.cancel_stuck_mrcc
  assert 4 <= len(check_presses(car)) <= 5
  # openpilot merely disengaged under the stock radar (O7): unchanged, a press every 10 cycles, whatever the car's phase
  car = stuck_car(False)
  assert not car.CI.CC.cancel_stuck_mrcc
  presses = car.cancel_cycles()
  assert len(presses) == 15 and all(i % 10 == 0 for i in presses)   # cycle i is the car controller's frame i
  # without the TI_RE configuration MrccSwitch keeps frame % 10 too
  car = hybrid_car(ti_re_cp(hybrid=True, safety_param=0), btns_phase_ms=37)
  car.step(World(v=20.0), Control(), 50)
  choose_mrcc(car)
  start = car.n
  car.step(World(v=20.0), Control(), 60)
  presses = car.cancel_cycles(start)
  assert presses and all(b - a == 10 for a, b in zip(presses, presses[1:], strict=False))
