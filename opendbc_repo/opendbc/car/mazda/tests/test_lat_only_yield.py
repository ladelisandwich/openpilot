"""Always-on-lateral steering while openpilot is not engaged (CC.latActive without CC.enabled) yields to the driver from
STEER_DRIVER_ALLOWANCE_LAT_ONLY (8 TI units) instead of 15 with the Torque Interceptor, on both steering channels.
Engaged steering, and a car without the interceptor, keep 15; a switch between the two only ever moves the command by
the normal ramp steps (opendbc/car/mazda/carcontroller.py)."""
import pytest

from opendbc.car.structs import car
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR, CarControllerParams, MazdaSafetyFlags

DT = 0.01
STOCK_LKAS, TI_LKAS = 0x243, 0x249
LANEINFO = ("LINE_VISIBLE", "LINE_NOT_VISIBLE", "LANE_LINES", "BIT1", "BIT2", "BIT3", "NO_ERR_BIT", "S1", "S1_HBEAM")


def lkas_request(dat: bytes) -> int:
  return (((dat[0] & 0x0F) << 8) | dat[1]) - 2048


def mazda(torque_interceptor: bool = True):
  CP = CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021)
  CP.flags = int(MazdaSafetyFlags.GEN1) | (int(MazdaSafetyFlags.TORQUE_INTERCEPTOR) if torque_interceptor else 0)
  CI = CarInterface(CP)
  CS = CI.CS
  CS.cam_lkas = {"BIT_1": 0, "ERR_BIT_1": 0, "ERR_BIT_2": 0}
  CS.cam_laneinfo = dict.fromkeys(LANEINFO, 0)
  CS.lkas_allowed_speed = True
  CS.accel_button = 0
  CS.ti_lkas_allowed = True
  CS.crz_btns_counter = 0
  CS.fsc_settled_frames = 10**6
  CI.CC.radar_suppress_failed = True   # stock longitudinal: the steering path alone
  return CI, CarControllerParams(CP)


class Steering:
  def __init__(self, torque_interceptor: bool = True):
    self.CI, self.ccp = mazda(torque_interceptor)
    self.f = 0

  def step(self, torque: float, driver: float, enabled: bool, frames: int = 1):
    """`frames` frames with a constant request and driver torque; returns [(stock, ti)] per frame (ti None without a TI)."""
    out = []
    for _ in range(frames):
      cs = car.CarState.new_message(vEgo=12.0, canValid=True, steeringTorque=driver, steeringPressed=abs(driver) > 6)
      cs.cruiseState.enabled = cs.cruiseState.available = enabled
      self.CI.CS.out = cs
      cc = car.CarControl.new_message(enabled=enabled, latActive=True)
      cc.actuators.torque = torque
      _, sends = self.CI.apply(cc.as_reader(), int(self.f * DT * 1e9))
      self.f += 1
      stock = next(lkas_request(d) for a, d, b in sends if a == STOCK_LKAS and b == 0)
      ti = next((lkas_request(d) for a, d, b in sends if a == TI_LKAS and b == 1), None)
      out.append((stock, ti))
    return out


# opposing driver torque -> the steady command with the full request (+1.0, clamped to the 700-count TI ceiling)
LAT_ONLY = {0: 700, 17: 440, 20: 320, 25: 120, 28: 0, 40: 0}
ENGAGED = {0: 700, 17: 700, 20: 600, 25: 400, 28: 280, 40: 0}


@pytest.mark.parametrize("enabled,expected", ((False, LAT_ONLY), (True, ENGAGED)))
@pytest.mark.parametrize("sign", (1, -1))
def test_steady_command_against_the_driver_on_both_channels(enabled, expected, sign):
  for opposing, command in expected.items():
    s = Steering()
    # 100 frames: the ramp (10 a frame) is done, and TiCeilingGuard's dip of a held command (1.2 s) has not come yet
    stock, ti = s.step(sign * 1.0, -sign * opposing, enabled, frames=100)[-1]
    assert stock == ti == sign * command, (enabled, opposing)


def test_the_numbers_follow_the_limiter_formula():
  ccp = CarControllerParams(CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021))
  assert ccp.STEER_DRIVER_ALLOWANCE == 15 and ccp.STEER_DRIVER_ALLOWANCE_LAT_ONLY == 8
  for opposing, command in LAT_ONLY.items():
    limit = ccp.STEER_MAX + (ccp.STEER_DRIVER_ALLOWANCE_LAT_ONLY - opposing) * ccp.STEER_DRIVER_MULTIPLIER
    assert command == max(min(limit, ccp.TI_CEILING), 0)


def test_a_driver_steering_the_same_way_is_not_limited():
  for enabled in (False, True):
    s = Steering()
    stock, ti = s.step(1.0, 25.0, enabled, frames=100)[-1]
    assert stock == ti == 700


def test_without_the_interceptor_lateral_only_keeps_the_engaged_allowance():
  for enabled in (False, True):
    s = Steering(torque_interceptor=False)
    stock, ti = s.step(1.0, -20.0, enabled, frames=100)[-1]
    assert ti is None
    assert stock == 800 + (15 - 20) * 40 == 600


def test_no_driver_torque_means_no_difference():
  requests = [0.1, 0.4, 0.9, 0.9, -0.3, -0.8, 0.0, 0.5]
  out = {}
  for enabled in (False, True):
    s = Steering()
    out[enabled] = [s.step(r, 3.0, enabled, frames=40) for r in requests]   # resting hands read 3-4
  assert out[False] == out[True]


@pytest.mark.parametrize("sign", (1, -1))
def test_switching_modes_moves_the_command_by_ramp_steps_only(sign):
  s = Steering()
  ccp = s.ccp
  engaged = s.step(sign * 1.0, -sign * 20.0, True, frames=150)
  assert engaged[-1] == (sign * 600, sign * 600)
  # engaged -> lateral-only: the allowed command drops from 600 to 320, one STEER_DELTA_DOWN step a frame
  lat_only = s.step(sign * 1.0, -sign * 20.0, False, frames=40)
  # lateral-only -> engaged: back up to 600, one STEER_DELTA_UP step a frame
  back = s.step(sign * 1.0, -sign * 20.0, True, frames=60)
  seq = [stock for stock, _ in engaged[-1:] + lat_only + back]
  assert all(stock == ti for stock, ti in lat_only + back)
  steps = [b - a for a, b in zip(seq, seq[1:], strict=False)]
  assert all(-ccp.STEER_DELTA_DOWN <= sign * d <= ccp.STEER_DELTA_UP for d in steps), steps
  assert lat_only[0][0] == sign * (600 - ccp.STEER_DELTA_DOWN)
  assert lat_only[-1][0] == sign * 320
  assert back[-1][0] == sign * 600


def test_the_panda_accepts_every_lateral_only_frame():
  """The TI_RE safety model (param 265) checks 0x243 against the TI driver torque with allowance 15 and multiplier 1, and
  0x249 against the ceiling and its own copy: the lower host allowance only ever sends less."""
  from opendbc.car.structs import CarParams
  from opendbc.safety.tests.common import CANPackerSafety, make_msg
  from opendbc.safety.tests.libsafety import libsafety_py

  safety = libsafety_py.libsafety
  safety.set_safety_hooks(CarParams.SafetyModel.mazda, 1 | 8 | 256)
  safety.init_tests()          # alternative experience 0: lateral follows controls_allowed
  safety.set_controls_allowed(True)
  packer = CANPackerSafety("mazda_2017")

  s = Steering()
  checked = 0
  for enabled, driver, frames in ((True, -20.0, 150), (False, -20.0, 60), (False, -30.0, 60), (True, -30.0, 80),
                                  (False, 0.0, 120), (True, 0.0, 40)):
    for _ in range(frames):
      safety.set_timer(s.f * 10_000)
      assert safety.safety_rx_hook(packer.make_can_msg_safety("TI_FEEDBACK", 1, {"TI_TORQUE_SENSOR": driver}))
      cs = car.CarState.new_message(vEgo=12.0, canValid=True, steeringTorque=driver, steeringPressed=abs(driver) > 6)
      s.CI.CS.out = cs
      cc = car.CarControl.new_message(enabled=enabled, latActive=True)
      cc.actuators.torque = 1.0
      _, sends = s.CI.apply(cc.as_reader(), int(s.f * DT * 1e9))
      s.f += 1
      for addr, dat, bus in sends:
        if addr in (STOCK_LKAS, TI_LKAS):
          assert safety.safety_tx_hook(make_msg(bus, addr, dat=dat)), (enabled, driver, hex(addr), lkas_request(dat))
          checked += 1
  assert checked == 2 * 510
