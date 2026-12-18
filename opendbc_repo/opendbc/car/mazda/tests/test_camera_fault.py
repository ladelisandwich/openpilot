"""The car camera's fault, read by the Torque Interceptor + radar emulation car's CarState (carstate.camera_fault) and
published by card on starpilotCarState.lateralAuthorityUnavailable (starpilot/car/mazda/dashboard.compose).

Route 00000050 (2026-12-17): CAM_LANEINFO ERR_BIT at 07:43:33.003, CAM_LKAS ERR_BIT_1 (what the panda reads) at .022;
the panda refused steering from there to 07:45:03.4. steerFaultTemporary/Permanent stay as they were: the stock
mapping (ERR_BIT_1 -> steerFaultPermanent) is kept for the stock car, and the TI car still reports neither."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.mazda.carstate import camera_fault
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.tests.emulation_bus import ti_re_cp
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags
from opendbc.car.structs import CarParams, car
from openpilot.starpilot.car.mazda import dashboard

MS = 1_000_000


def test_the_rule():
  assert camera_fault(laneinfo_err=True, laneinfo_fresh=True, lkas_err1=False)
  assert not camera_fault(laneinfo_err=True, laneinfo_fresh=False, lkas_err1=False)
  assert camera_fault(laneinfo_err=False, laneinfo_fresh=False, lkas_err1=True)
  assert camera_fault(laneinfo_err=True, laneinfo_fresh=False, lkas_err1=True)
  assert not camera_fault(laneinfo_err=False, laneinfo_fresh=True, lkas_err1=False)


class Camera:
  """The car's bus-2 camera frames into a real CarState: CAM_LANEINFO every 100 ms (when sent), CAM_LKAS every 20 ms."""
  def __init__(self, CP):
    self.CI = CarInterface(CP)
    self.CI.update([])
    self.packer = CANPacker("mazda_2017")
    self.t = 0

  def run(self, n=1, *, laneinfo=True, err=0, no_err=0, err1=0):
    for _ in range(n):
      self.t += 10 * MS
      frames = [self.packer.make_can_msg("ENGINE_DATA", 0, {"SPEED": 80.})]
      if laneinfo and (self.t // (10 * MS)) % 10 == 0:
        frames.append(self.packer.make_can_msg("CAM_LANEINFO", 2, {"ERR_BIT": err, "NO_ERR_BIT": no_err, "LANE_LINES": 3}))
      if (self.t // (10 * MS)) % 2 == 0:
        frames.append(self.packer.make_can_msg("CAM_LKAS", 2, {"ERR_BIT_1": err1}))
      self.CI.update([(self.t, frames)])
    return self.CI.CS


def test_ti_re_reads_the_camera_fault_from_either_frame():
  cam = Camera(ti_re_cp())
  assert not cam.run(200).camera_fault
  cs = cam.run(20, err=1)                     # 07:43:33.003: CAM_LANEINFO first
  assert cs.camera_fault and not cs.out.steerFaultPermanent and not cs.out.steerFaultTemporary
  cs = cam.run(20, err=1, err1=1)             # .022: CAM_LKAS too (what the panda reads)
  assert cs.camera_fault and not cs.out.steerFaultPermanent
  assert not cam.run(20, err=0, err1=0).camera_fault
  assert cam.run(4, err1=1).camera_fault      # ERR_BIT_1 alone (it never came alone on the road, but it is the panda's)
  assert not cam.run(20, no_err=1).camera_fault  # NO_ERR_BIT: the first seconds of a drive, not a fault


def test_a_stale_laneinfo_counts_for_nothing():
  cam = Camera(ti_re_cp())
  cam.run(20, err=1)
  assert cam.CI.CS.camera_fault
  assert cam.run(140, laneinfo=False).camera_fault           # within 1.5 s of the last frame: still current
  assert not cam.run(20, laneinfo=False).camera_fault        # past it: stale
  assert cam.run(4, laneinfo=False, err1=1).camera_fault     # unless ERR_BIT_1 says so


@pytest.mark.parametrize('kind', ('param0', 'ti_without_emulation'))
def test_other_mazdas_report_nothing_new(kind):
  if kind == 'param0':
    CP = CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021)
    CP.flags = int(MazdaSafetyFlags.GEN1)
    CP.safetyConfigs[0].safetyParam = 0
  else:
    CP = ti_re_cp(safety_param=9)
  cam = Camera(CP)
  cs = cam.run(40, err=1, err1=1)
  assert not cs.camera_fault
  # the stock car keeps the stock mapping: ERR_BIT_1 is a permanent steering fault there
  assert cs.out.steerFaultPermanent is (kind == 'param0')


def parsed(**kw):
  body = {attribute: False for attribute, _ in dashboard.BODY_INPUTS}
  return NS(dashboard_stop_sign=None, **{**body, **kw})


def test_card_publishes_it_on_the_companion():
  cp = ti_re_cp()
  state = car.CarState(canValid=True)
  on = dashboard.compose(cp, parsed(camera_fault=True), state, None, car_state_stamp=1234)
  assert on.starpilotCarState.lateralAuthorityUnavailable and on.starpilotCarState.sourceCarStateMonoTime == 1234
  off = dashboard.compose(cp, parsed(camera_fault=False), state, None, car_state_stamp=1234)
  assert not off.starpilotCarState.lateralAuthorityUnavailable
  # a car without it (no attribute) publishes the same bytes as before: the field's default
  plain = dashboard.compose(cp, parsed(), state, None, car_state_stamp=1234)
  assert plain.to_bytes() == off.to_bytes()
  # not a Mazda the dashboard serves: untouched
  other = CarParams(brand='toyota', carFingerprint='x')
  assert dashboard.compose(other, parsed(camera_fault=True), state, None, car_state_stamp=1) is None
