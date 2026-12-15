"""A Torque Interceptor fault is logged once, with its violation code, and once more when the TI runs again
(opendbc/car/mazda/carstate.py _log_ti_fault). The sequence of route 0000004f seg 6: RUN, then OFF with 0x33 TK_WLOAD at
44 mph for 29 s, OFF with no violation for 2 s, RUN."""
import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.mazda import carstate
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import TI_STATE
from opendbc.car.mazda.tests.emulation_bus import ti_re_cp


class Ti:
  def __init__(self, CP):
    self.CI = CarInterface(CP)
    self.CI.update([])
    self.packer = CANPacker("mazda_2017")
    self.t = 0

  def frames(self, state: int, viol: int = 0, n: int = 1, kph: float = 71.0):
    for _ in range(n):
      self.t += 10_000_000
      self.CI.update([(self.t, [self.packer.make_can_msg("TI_FEEDBACK", 1, {"STATE": state, "VIOL": viol, "TI_TORQUE_SENSOR": -4}),
                                self.packer.make_can_msg("WHEEL_SPEEDS", 0, dict.fromkeys(("FL", "FR", "RL", "RR"), kph)),
                                self.packer.make_can_msg("ENGINE_DATA", 0, {"SPEED": kph})])])


@pytest.fixture
def logged(monkeypatch):
  out = []
  monkeypatch.setattr(carstate.carlog, "warning", lambda msg, *a, **k: out.append(msg))
  return out


def ti_faults(logged) -> list[dict]:
  return [m for m in logged if isinstance(m, dict) and m.get("event") == "mazdaTiFault"]


def test_one_line_per_fault_and_one_when_it_runs_again(logged):
  ti = Ti(ti_re_cp())
  ti.frames(TI_STATE.DISCOVER, n=20)           # booting: not a fault before it has run
  ti.frames(TI_STATE.RUN, n=50)
  ti.frames(TI_STATE.DRIVER_OVER, n=20)        # the driver's override is no fault
  ti.frames(TI_STATE.RUN, n=20)
  assert ti_faults(logged) == []
  ti.frames(TI_STATE.OFF, 0x33, n=2930)
  ti.frames(TI_STATE.OFF, 0, n=200)
  faults = ti_faults(logged)
  assert len(faults) == 1
  assert faults[0]["viol"] == "0x33 TK_WLOAD (class 2)" and faults[0]["state"] == TI_STATE.OFF
  assert faults[0]["vEgo"] == pytest.approx(71.0 / 3.6, abs=0.1) and faults[0]["driverTorque"] == -4
  ti.frames(TI_STATE.RUN, n=10)
  faults = ti_faults(logged)
  assert len(faults) == 2 and faults[1] == {"event": "mazdaTiFault", "stage": "running", "afterS": 31.3}
  ti.frames(TI_STATE.DISCOVER, 0x12, n=30)    # a reboot: it comes back in DISCOVER with CAN_TMO
  assert ti_faults(logged)[-1]["viol"] == "0x12 CAN_TMO (class 3)"


def test_other_configurations_log_nothing(logged):
  ti = Ti(ti_re_cp(safety_param=9))           # the TI without radar emulation
  ti.frames(TI_STATE.RUN, n=20)
  ti.frames(TI_STATE.OFF, 0x33, n=20)
  assert ti_faults(logged) == []
