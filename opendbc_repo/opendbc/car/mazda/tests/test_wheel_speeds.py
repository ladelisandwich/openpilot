"""WHEEL_SPEEDS with a wheel at raw 0xFFFE or 0xFFFF is no speed: the Torque Interceptor with radar emulation holds the
last real one (opendbc/car/mazda/carstate.py). The logged shutdown tail (routes 0d, 41, 45): all four wheels at 0xFFFE
for six frames, then 0xFFFF, between frames at 0 km/h; vEgo read 154.26 m/s for those 60-70 ms."""
import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.emulation_bus import ti_re_cp

NO_SPEED = bytes.fromhex("2710271027102710")      # raw 10000 = 0 km/h, the frame before each logged burst
FFFE = bytes.fromhex("fffefffefffefffe")
FFFF = bytes.fromhex("ffffffffffffffff")


class Wheels:
  def __init__(self, CP):
    self.CI = CarInterface(CP)
    self.CI.update([])
    self.packer = CANPacker("mazda_2017")
    self.t = 0

  def frame(self, dat: bytes | None = None, kph: float | None = None):
    self.t += 10_000_000
    frames = [self.packer.make_can_msg("ENGINE_DATA", 0, {"SPEED": 0.0 if kph is None else kph})]
    if kph is not None:
      frames.append(self.packer.make_can_msg("WHEEL_SPEEDS", 0, dict.fromkeys(("FL", "FR", "RL", "RR"), kph)))
    elif dat is not None:
      frames.append((0x215, dat, 0))
    return self.CI.update([(self.t, frames)])


BURST = [NO_SPEED] * 50 + [FFFE] * 6 + [FFFF] + [NO_SPEED] * 50   # route 00000045 seg 18, 06:43:57.099-.159


def test_the_logged_shutdown_burst_holds_zero():
  w = Wheels(ti_re_cp())
  for dat in BURST:
    cs = w.frame(dat)
    assert cs.vEgoRaw == 0.0 and cs.vEgo == 0.0 and cs.aEgo == 0.0


def test_a_frame_that_stops_on_an_invalid_value_keeps_holding():
  w = Wheels(ti_re_cp())
  for dat in [NO_SPEED] * 50 + [FFFE] * 6 + [FFFF]:
    w.frame(dat)
  for _ in range(500):            # the parser keeps reporting the last frame it saw
    cs = w.frame()
    assert cs.vEgoRaw == 0.0 and cs.vEgo == 0.0


def test_without_the_ti_re_configuration_nothing_changes():
  w = Wheels(ti_re_cp(safety_param=0))
  seen = [w.frame(dat).vEgoRaw for dat in BURST]
  assert seen[50:57] == [pytest.approx(555.34 / 3.6, abs=0.01)] * 6 + [pytest.approx(555.35 / 3.6, abs=0.01)]
  assert seen[57:] == [0.0] * 50


@pytest.mark.parametrize("bad", (FFFE, FFFF, bytes.fromhex("2d822d82ffff2d82")))
def test_moving_an_invalid_frame_holds_the_last_speed_and_real_ones_follow(bad):
  w = Wheels(ti_re_cp())
  for _ in range(100):
    cs = w.frame(kph=72.0)
  held = cs.vEgoRaw
  assert held == pytest.approx(20.0, abs=0.01)
  for _ in range(5):
    cs = w.frame(bad)
    assert cs.vEgoRaw == held
  cs = w.frame(kph=71.0)
  assert cs.vEgoRaw == pytest.approx(71.0 / 3.6, abs=0.01)


def test_a_real_high_speed_is_not_held():
  w = Wheels(ti_re_cp())
  for kph in (100.0, 200.0, 250.0, 300.0):
    cs = w.frame(kph=kph)
    assert cs.vEgoRaw == pytest.approx(kph / 3.6, abs=0.01)
