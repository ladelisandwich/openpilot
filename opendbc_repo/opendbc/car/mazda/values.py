from dataclasses import dataclass, field
from enum import Enum, IntFlag

from opendbc.car import DT_CTRL, Bus, CarSpecs, DbcDict, PlatformConfig, Platforms
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.structs import CarParams
from opendbc.car.docs_definitions import CarFootnote, CarHarness, CarDocs, CarParts, Column
from opendbc.car.fw_query_definitions import FwQueryConfig, Request, StdQueries

Ecu = CarParams.Ecu

class CarControllerParams:
  # --- FSC gate timing (ported from zoompilot's approach) ---
  # The Forward Sensing Camera checks for the radar at cold boot. Silencing it during that
  # window makes the FSC latch "Smart City Brake Support Malfunction", so defer the teardown
  # until CAM_LANEINFO has been reporting clean for this long.
  FSC_SETTLE_T = 10.0
  CAM_LANEINFO_FRESH_T = 1.5      # longest observed CAM_LANEINFO period
  FSC_SETTLE_FRAMES = int(FSC_SETTLE_T / DT_CTRL)
  CAM_LANEINFO_FRESH_FRAMES = int(CAM_LANEINFO_FRESH_T / DT_CTRL)

  def __init__(self, CP):
    self.STEER_STEP = 1 # 100 Hz
    if CP.flags & MazdaSafetyFlags.GEN1:
      self.STEER_MAX = 800                # theoretical max_steer 2047
      self.STEER_DELTA_UP = 10             # torque increase per refresh
      self.STEER_DELTA_DOWN = 25           # torque decrease per refresh
      self.STEER_DRIVER_ALLOWANCE = 15     # allowed driver torque before start limiting
      # Always-on-lateral steering while openpilot is not engaged, with the Torque Interceptor (carcontroller): the
      # TI's sensor reads 3-4 with resting hands and calls 6 a press, so at 15 the limiter barely acts. In the 45--12
      # lateral-only stretch 83% of the frames commanding more than half the range had the driver pushing the other way
      # with 17-30 units, and the output was cut by about 16%. From 8, 20 units of opposing torque leave 320 counts
      # instead of 600, and 28 leave none. Engaged steering keeps 15.
      self.STEER_DRIVER_ALLOWANCE_LAT_ONLY = 8
      # Lateral-only at crawl speed with the Torque Interceptor and radar emulation (carcontroller.LatOnlyCrawlYield):
      # below STEER_LAT_ONLY_YIELD_MAX_SPEED, once the driver's torque opposes the last command (at least
      # STEER_LAT_ONLY_YIELD_MIN_COMMAND counts) by more than STEER_LAT_ONLY_YIELD_DRIVER_TORQUE, the request is 0 and
      # STEER_DELTA_DOWN takes the command down; it stays 0 until the hands have been at or below that for
      # STEER_LAT_ONLY_YIELD_RELEASE_FRAMES, or the speed is reached. The one real crawl turn of the December drives
      # (45--12 06:38:16.5-17.5, lateral-only at 2.8-3.3 m/s) pushed +26..+240 counts against the driver's -16..-30 units;
      # over the 17 drives the yield cuts the opposition below 4.5 m/s from 198 s to 9 s (logs/tools/zs/zs_cf_eval.txt).
      # The driver torque is the owner's knob: 12 steers more with guiding hands and opposes more (47 s).
      self.STEER_LAT_ONLY_YIELD_MAX_SPEED = 4.5      # m/s, about 10 mph
      self.STEER_LAT_ONLY_YIELD_DRIVER_TORQUE = 8    # TI units: the lateral-only allowance; resting hands read 3-4
      self.STEER_LAT_ONLY_YIELD_MIN_COMMAND = 50     # counts
      self.STEER_LAT_ONLY_YIELD_RELEASE_FRAMES = 50  # 0.5 s of relaxed hands
      self.STEER_DRIVER_MULTIPLIER = 40     # weight driver torque
      self.STEER_DRIVER_FACTOR = 1         # from dbc
      self.STEER_ERROR_MAX = 350           # max delta between torque cmd and torque motor

      # The TI's input to the EPS stops growing at about 650 counts of command: the EPS torque sensor
      # reads 32-34 from 600 up and no more at 800 (CX-9 routes 00000022-35, 11 h), and the TI faults
      # for ~31 s after ~1.85 s at 800 (torque_interceptor.TiCeilingGuard). So both channels are
      # clamped at TI_CEILING, and the torque controller's limit sits there as well (latcontrol_torque:
      # steer_max = TI_CEILING / STEER_MAX), so a pinned TI is reported as saturation instead of hidden
      # behind the command/output mismatch. As a backstop, a command held above TI_CEILING_DIP is
      # dipped to it for TI_CEILING_DIP_FRAMES after TI_CEILING_HOLD_FRAMES.
      self.TI_CEILING = 700
      self.TI_CEILING_DIP = 680               # within one STEER_DELTA_DOWN step of the ceiling
      self.TI_CEILING_HOLD_FRAMES = 120       # 1.2 s
      self.TI_CEILING_DIP_FRAMES = 20         # 0.2 s

class TI_STATE:
  DISCOVER = 0
  OFF = 1
  DRIVER_OVER = 2
  RUN = 3


@dataclass
class MazdaCarDocs(CarDocs):
  package: str = "All"
  car_parts: CarParts = field(default_factory=CarParts.common([CarHarness.mazda]))
  footnotes: list[Enum] = field(default_factory=lambda: [Footnote.COMMA_POWER_REQUIRED])
  requires_comma_power: bool = True


class Footnote(Enum):
  COMMA_POWER_REQUIRED = CarFootnote(
    "Mazda vehicles <b>require</b> comma power installation.",
    Column.MAKE, setup_note=True)


@dataclass(frozen=True, kw_only=True)
class MazdaCarSpecs(CarSpecs):
  tireStiffnessFactor: float = 0.7  # not optimized yet


class MazdaSafetyFlags(IntFlag):
  # Safety flags
  GEN1 = 1
  # 2, 4, 16, 32, 64: the firmware's GEN2, GEN3, radar interceptor, no-FSC and no-MRCC bits (safety/modes/mazda.h),
  # 128 the old manual-transmission flag; none of them is set here
  TORQUE_INTERCEPTOR = 8
  # Software radar emulation: no hardware interceptor, the stock radar is silenced
  # over UDS and openpilot impersonates it.
  RADAR_EMULATION = 256
  # Software hybrid longitudinal: stock MRCC and radar emulation, switched at runtime by the
  # driver's mode choice on the distance-increase button (see hybrid.py). CarParams flag only -- it is never ORed
  # into safetyParam: the panda runs the RADAR_EMULATION safety mode in both sub-modes.
  HYBRID_LONG = 512


# upstream's name for the same flags (stock_aol.py, the StarPilot Mazda modules and card.py import it)
MazdaFlags = MazdaSafetyFlags


def openpilot_leaves_standstill(CP) -> bool:
  """Radar emulation: openpilot is the car's ACC, so its long control may leave 'stopping' at a standstill (openpilot 0.11
  keeps it there while cruiseState.standstill, which this car always sets at a standstill, for a stock ACC that waits for
  RES). The car controller then sees openpilot's own start command while the car's hold lets go, as on StarPilot 6
  (carcontroller.py). RES is still pressed: cruiseState.standstill itself, and so CC.cruiseControl.resume, is unchanged."""
  return CP.brand == "mazda" and bool(CP.openpilotLongitudinalControl) and bool(CP.flags & MazdaSafetyFlags.RADAR_EMULATION)


@dataclass
class MazdaPlatformConfig(PlatformConfig):
  dbc_dict: DbcDict = field(default_factory=lambda: {Bus.pt: 'mazda_2017'})


class CAR(Platforms):
  MAZDA_CX5 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-5 2017-21")],
    MazdaCarSpecs(mass=3655 * CV.LB_TO_KG, wheelbase=2.7, steerRatio=15.5, centerToFrontRatio=0.41),
    flags=MazdaSafetyFlags.GEN1,
  )
  MAZDA_CX8 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-8 2018-23")],
    MazdaCarSpecs(mass=4314 * CV.LB_TO_KG, wheelbase=2.930, steerRatio=15.5, centerToFrontRatio=0.41),
    flags=MazdaSafetyFlags.GEN1,
  )
  MAZDA_CX9 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-9 2016-20")],
    # 115.3 in (2.93 m) is the TC chassis' wheelbase; upstream's 3.1 was never the CX-9's
    MazdaCarSpecs(mass=4217 * CV.LB_TO_KG, wheelbase=2.93, steerRatio=17.6, centerToFrontRatio=0.41),
    flags=MazdaSafetyFlags.GEN1,
  )
  MAZDA_3 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda 3 2017-18")],
    MazdaCarSpecs(mass=2875 * CV.LB_TO_KG, wheelbase=2.7, steerRatio=14.0, centerToFrontRatio=0.41),
    flags=MazdaSafetyFlags.GEN1,
  )
  MAZDA_6 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda 6 2017-20")],
    MazdaCarSpecs(mass=3443 * CV.LB_TO_KG, wheelbase=2.83, steerRatio=15.5, centerToFrontRatio=0.41),
    flags=MazdaSafetyFlags.GEN1,
  )
  MAZDA_CX9_2021 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-9 2021-23", video="https://youtu.be/dA3duO4a0O4")],
    # the 2021-23 AWD's curb weight (4409 lb) on the same chassis
    MazdaCarSpecs(mass=4409 * CV.LB_TO_KG, wheelbase=2.93, steerRatio=17.6, centerToFrontRatio=0.41),
    flags=MazdaSafetyFlags.GEN1,
  )
  MAZDA_CX5_2022 = MazdaPlatformConfig(
    [MazdaCarDocs("Mazda CX-5 2022-25")],
    MAZDA_CX5.specs,
    flags=MazdaSafetyFlags.GEN1,
  )


class LKAS_LIMITS:
  STEER_THRESHOLD = 15
  DISABLE_SPEED = 45    # kph
  ENABLE_SPEED = 52     # kph
  TI_STEER_THRESHOLD = 6


class Buttons:
  NONE = 0
  SET_PLUS = 1
  SET_MINUS = 2
  RESUME = 3
  CANCEL = 4
  TURN_ON = 5


FW_QUERY_CONFIG = FwQueryConfig(
  fw_version_regex=br"[A-Z0-9-]{11,16}\x00{8,13}",
  requests=[
    # TODO: check data to ensure ABS does not skip ISO-TP frames on bus 0
    Request(
      [StdQueries.MANUFACTURER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.MANUFACTURER_SOFTWARE_VERSION_RESPONSE],
      bus=0,
    ),
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.MANUFACTURER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.MANUFACTURER_SOFTWARE_VERSION_RESPONSE],
      whitelist_ecus=[Ecu.engine],
    ),
    Request(
      [StdQueries.TESTER_PRESENT_REQUEST, StdQueries.MANUFACTURER_SOFTWARE_VERSION_REQUEST],
      [StdQueries.TESTER_PRESENT_RESPONSE, StdQueries.MANUFACTURER_SOFTWARE_VERSION_RESPONSE],
      bus=0,
      whitelist_ecus=[Ecu.eps, Ecu.abs, Ecu.fwdRadar, Ecu.fwdCamera],
    )
  ],
)

DBC = CAR.create_dbc_map()
