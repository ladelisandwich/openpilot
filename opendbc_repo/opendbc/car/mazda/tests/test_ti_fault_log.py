"""A Torque Interceptor fault is logged once, with its violation code, and once more when the TI runs again
(opendbc/car/mazda/carstate.py _log_ti_fault), and card publishes it on every carState it lasts as
carState.carFaultedNonCritical for selfdrived's warning (carstate.ti_fault). The sequence of route 0000004f seg 6: RUN,
then OFF with 0x33 TK_WLOAD at 44 mph for 29 s, OFF with no violation for 2 s, RUN."""
import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.mazda import carstate
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags, TI_STATE
from opendbc.car.mazda.tests.emulation_bus import ti_re_cp


class Ti:
  def __init__(self, CP):
    self.CI = CarInterface(CP)
    self.CI.update([])
    self.packer = CANPacker("mazda_2017")
    self.t = 0

  def frames(self, state: int, viol: int = 0, n: int = 1, kph: float = 71.0, error: int = 0, ramp_down: int = 0,
             version: int = 0) -> list:
    """n TI_FEEDBACK frames 10 ms apart, one CAN batch each; the CarState of each."""
    out = []
    for _ in range(n):
      self.t += 10_000_000
      ti = {"STATE": state, "VIOL": viol, "ERROR": error, "RAMP_DOWN": ramp_down, "VERSION_NUMBER": version,
            "TI_TORQUE_SENSOR": -4}
      out.append(self.CI.update([(self.t, [self.packer.make_can_msg("TI_FEEDBACK", 1, ti),
                                           self.packer.make_can_msg("WHEEL_SPEEDS", 0, dict.fromkeys(("FL", "FR", "RL", "RR"), kph)),
                                           self.packer.make_can_msg("ENGINE_DATA", 0, {"SPEED": kph})])]))
    return out


def flags(states) -> list[bool]:
  return [bool(cs.carFaultedNonCritical) for cs in states]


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


# ---- the published fault: carState.carFaultedNonCritical ----------------------------------------------------------------

def test_4f_6_the_fault_is_published_on_every_carstate_it_lasts(logged):
  # 0000004f--e5d1402902--6 (12-13): RUN, OFF with 0x33 TK_WLOAD 20:07:16.407-45.697, OFF to 47.706, RUN, at 44-60 mph
  ti = Ti(ti_re_cp())
  assert flags(ti.frames(TI_STATE.RUN, n=50)) == [False] * 50
  assert flags(ti.frames(TI_STATE.OFF, 0x33, n=2929)) == [True] * 2929   # from its first frame
  assert flags(ti.frames(TI_STATE.OFF, 0, n=201)) == [True] * 201
  assert flags(ti.frames(TI_STATE.RUN, n=50)) == [False] * 50            # from the first RUN frame
  faults = ti_faults(logged)
  assert len(faults) == 2 and faults[1] == {"event": "mazdaTiFault", "stage": "running", "afterS": 31.3}


def test_a_normal_power_up_is_no_fault(logged):
  # every boot: one OFF frame with 0x12 CAN_TMO, then OFF for 1.00-2.03 s (73 boots), then RUN
  ti = Ti(ti_re_cp())
  boot = ti.frames(TI_STATE.OFF, 0x12) + ti.frames(TI_STATE.OFF, n=202)   # the longest seen: 2.03 s
  assert flags(boot) == [False] * 203
  assert flags(ti.frames(TI_STATE.RUN, n=100)) == [False] * 100
  assert ti_faults(logged) == []
  assert flags(ti.frames(TI_STATE.OFF, 0x33)) == [True]                   # the same TI faulting later is published


def test_a_ti_that_never_runs_is_a_fault_after_three_seconds(logged):
  ti = Ti(ti_re_cp())
  assert flags(ti.frames(TI_STATE.OFF, 0x12) + ti.frames(TI_STATE.OFF, n=299)) == [False] * 300  # to 2.99 s
  assert ti_faults(logged) == []
  assert flags(ti.frames(TI_STATE.OFF, n=1)) == [True]                     # 3.00 s after its first frame
  assert ti_faults(logged) == [{"event": "mazdaTiFault", "state": TI_STATE.OFF, "viol": "", "vEgo": pytest.approx(19.72, abs=0.01),
                                "driverTorque": -4}]
  assert flags(ti.frames(TI_STATE.OFF, n=500)) == [True] * 500
  assert flags(ti.frames(TI_STATE.RUN, n=10)) == [False] * 10
  assert ti_faults(logged)[1:] == [{"event": "mazdaTiFault", "stage": "running", "afterS": 5.0}]


def test_driver_override_and_ramp_down_are_no_fault_an_error_code_is(logged):
  ti = Ti(ti_re_cp())
  ti.frames(TI_STATE.RUN, n=50)
  assert not any(flags(ti.frames(TI_STATE.DRIVER_OVER, n=3000)))        # the driver steering 30 s through a curve
  assert not any(flags(ti.frames(TI_STATE.RUN, ramp_down=1, version=16, n=100)))  # read with VERSION_NUMBER > 1
  assert ti.CI.CS.ti_ramp_down and not ti.CI.CS.ti_lkas_allowed
  assert ti_faults(logged) == []
  assert flags(ti.frames(TI_STATE.RUN, error=5, version=16, n=3)) == [True] * 3   # never seen: the TI's 0x41 LOGIC details
  assert ti_faults(logged)[0]["state"] == TI_STATE.RUN
  assert flags(ti.frames(TI_STATE.RUN, version=16)) == [False]


def test_a_one_frame_fault_is_published_for_that_frame_only(logged):
  # card publishes the raw fact; selfdrived's warning owns the debounce (steer_status.STEER_UNAVAILABLE_NS)
  ti = Ti(ti_re_cp())
  ti.frames(TI_STATE.RUN, n=50)
  assert flags(ti.frames(TI_STATE.RUN, n=5) + ti.frames(TI_STATE.OFF) + ti.frames(TI_STATE.RUN, n=5)) == [False] * 5 + [True] + [False] * 5
  assert len(ti_faults(logged)) == 2


def test_only_the_ti_re_car_publishes_it(logged):
  stock = CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021)
  stock.flags = int(MazdaSafetyFlags.GEN1)
  stock.safetyConfigs[0].safetyParam = 0
  for CP in (ti_re_cp(safety_param=9), stock):                            # the TI without radar emulation, a stock GEN1
    ti = Ti(CP)
    states = ti.frames(TI_STATE.RUN, n=20) + ti.frames(TI_STATE.OFF, 0x33, n=400) + ti.frames(TI_STATE.OFF, n=400)
    assert not any(flags(states))
  assert ti_faults(logged) == []
  ti = Ti(ti_re_cp(experience=0))                # TI_RE with always-on lateral off: the carlog's gate (nothing shows it)
  ti.frames(TI_STATE.RUN, n=20)
  assert flags(ti.frames(TI_STATE.OFF, 0x33, n=2)) == [True, True]


def test_ti_fault_rule():
  ti_fault, startup = carstate.ti_fault, carstate.TI_FAULT_STARTUP_NS
  assert startup == 3_000_000_000
  for state in (TI_STATE.DISCOVER, TI_STATE.OFF):
    assert ti_fault(state, 0, 0, True, 0)
    assert not ti_fault(state, 0, 0, False, startup - 1)
    assert ti_fault(state, 0, 0, False, startup)
  for state in (TI_STATE.DRIVER_OVER, TI_STATE.RUN):
    assert not ti_fault(state, 0, 0, True, 10 * startup)
    assert not ti_fault(state, 0, 0, False, 10 * startup)
    assert ti_fault(state, 0x33, 0, True, 0) and ti_fault(state, 0, 5, True, 0)
    assert not ti_fault(state, 0x33, 0, False, startup - 1) and ti_fault(state, 0, 5, False, startup)
  assert ti_fault(3.0, 0.0, 1.0, True, 0) and not ti_fault(3.0, 0.0, 0.0, True, 0)  # the parser's floats
