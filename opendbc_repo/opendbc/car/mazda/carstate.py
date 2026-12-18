from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.mazda.values import CarControllerParams, DBC, LKAS_LIMITS, MazdaSafetyFlags, TI_STATE
from opendbc.car.mazda.stock_aol import qualified, ti_re_qualified
from opendbc.car.mazda.torque_interceptor import violation_name

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter

# A wheel in WHEEL_SPEEDS at raw 0xFFFE or 0xFFFF (555.34 / 555.35 km/h, 154.26 m/s) is no speed at all. Seen only in
# park with the engine off, in all 217 rlogs: a 60-70 ms burst in the shutdown tail (routes 0d, 41 and 45), all four
# wheels at 0xFFFE for six frames and then 0xFFFF, between frames at 0 km/h (once 20 ms at a boot, route 0e). vEgo read
# 154.26 m/s for those frames. Such a wheel reads as ENGINE_DATA's speed only while ENGINE_DATA (the panda's own speed
# source, CarState.standstill) says the car is stopped. Moving, it passes through as before: a wheel-speed fault while
# driving stays loud (154 m/s, "Speed Too High") instead of a frozen, plausible but wrong speed with no alert.
WHEEL_SPEED_INVALID_RAW = 0xFFFE
WHEELS = ("FL", "FR", "RL", "RR")
CRZ_BUTTONS = ("CAN_OFF", "RES", "SET_P", "SET_M", "DISTANCE_LESS", "DISTANCE_MORE", "MODE_X", "MODE_Y", "TJA_BUTTON")


def camera_fault(laneinfo_err: bool, laneinfo_fresh: bool, lkas_err1: bool) -> bool:
  """The car's own windshield camera (bus 2) reports its fault. The panda refuses all of the Torque Interceptor + radar
  emulation car's steering while CAM_LKAS ERR_BIT_1 is set (mazda_stock_aol.h, engaged too). CAM_LANEINFO's ERR_BIT
  comes with it in every episode of 271 rlogs and 19-50 ms earlier at every onset, never without it (route 00000050,
  2026-12-17: 07:40:38-07:41:57, 07:43:33-07:45:03, 07:51:18-07:52:00; 11-25 08:35), so selfdrived sees the fault
  before or with the panda's refusal; a stale CAM_LANEINFO counts for nothing. NO_ERR_BIT (only in the first 6 s of a
  drive, never with ERR_BIT) is not part of it."""
  return bool((laneinfo_fresh and laneinfo_err) or lkas_err1)


TI_FAULT_STARTUP_NS = 3_000_000_000  # a Torque Interceptor that has sent this long without running is faulted


def ti_fault(state: int, viol: int, error: int, ran: bool, since_first_ns: int) -> bool:
  """The Torque Interceptor (TI_FEEDBACK, bus 1) is not steering: DISCOVER or OFF, or a violation or error code, once it
  has run, or once it has sent for TI_FAULT_STARTUP_NS without running (its power-up OFF, CAN_TMO for the first frame,
  lasted 1.00-2.03 s in 73 boots; this catches a TI that stays off from power-up, and a card restart during a fault).
  DRIVER_OVER (the driver's override: the TI hands over to the driver) and RAMP_DOWN are not faults. The state test comes
  first, so a running TI costs two comparisons."""
  return bool((state in (TI_STATE.DISCOVER, TI_STATE.OFF) or viol != 0 or error != 0) and
              (ran or since_first_ns >= TI_FAULT_STARTUP_NS))


class DashboardCameraParser(CANParser):
  def __init__(self, dbc_name):
    super().__init__(dbc_name, [], 2)
    self.dashboard_parser = CANParser(dbc_name, [("CAM_TRAFFIC_SIGNS", float('nan'))], 2)

  def update(self, strings, sendcan=False):
    packets = strings
    if packets and not isinstance(packets[0], list | tuple):
      packets = [packets]
    result = super().update(packets, sendcan)
    admitted = [(stamp, [(address, data, bus) for address, data, bus in frames
                         if address == 0x35F and bus == 2 and len(data) == 8]) for stamp, frames in packets]
    self.dashboard_parser.update(admitted, sendcan)
    return result


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)

    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])
    self.shifter_values = can_define.dv["GEAR"]["GEAR"]

    self.crz_btns_counter = 0
    # openpilot's CANCEL presses go out on the car's own CRZ_BTNS stream (buttons.py): whether a car frame arrived in this
    # CAN batch (openpilot's own frames come back with src 128 and are not parsed), its CAN time, whether it carries a
    # button, and how old it and the latest PEDALS are against the newest of the batch.
    self.crz_btns_fresh = False
    self.crz_btns_ns = 0
    self.crz_btns_pressed = False
    self.crz_btns_age_ns = 0
    self.pedals_age_ns = 0
    # the fork's Torque Interceptor with radar emulation: a wheel speed of raw 0xFFFE/0xFFFF reads as the stopped car's
    # ENGINE_DATA speed (WHEEL_SPEED_INVALID_RAW), and every Torque Interceptor fault is logged and published as
    # carState.carFaultedNonCritical (_log_ti_fault)
    ti_re = ti_re_qualified(CP)
    self.hold_invalid_wheel_speeds = ti_re
    self.log_ti_faults = ti_re
    # the same car: the car camera's fault (camera_fault), published by card on starpilotCarState for selfdrived
    self.report_camera_fault = ti_re
    self.camera_fault = False
    self.ti_seen_run = False
    self.ti_first_ns = 0  # the TI's first frame, its CAN time (0: none yet)
    self.ti_fault_ns: int | None = None
    self.acc_active_last = False
    self.lkas_allowed_speed = False
    self.cam_lkas = 0

    # the wheel's cruise buttons. accel_button is RES or SET+: the radar emulation HOLD release also reads it
    # as the physical resume press
    self.distance_button = 0
    self.accel_button = 0
    self.decel_button = 0
    self.cancel_button = 0
    # the other side of the distance rocker (distance increase): the hybrid longitudinal mode switch
    self.distance_increase_button = 0
    # the lane-keep (LAS) button on the dash: a 0.1 s pulse per press, reported as the LKAS button
    self.las_button = 0
    # body switches read for openpilot's own use (tools/mazda/CONTROLLABILITY.md has the signal notes).
    # starpilot/car/mazda/dashboard.py publishes them on starpilotCarState.
    self.hazard_lights = False
    self.wipers_active = False
    self.washer_active = False
    self.horn_pressed = False
    self.auto_hold_active = False
    self.lamps_on = False
    self.gear_shifter_last = None
    self.dashboard_stop_sign = None
    # The FSC checks for the radar at cold boot; tearing it down inside that window latches
    # "Smart City Brake Support Malfunction". Gate on settled, error-free CAM_LANEINFO.
    self.fsc_settled_frames = 0
    self.cam_laneinfo_stale_frames = CarControllerParams.CAM_LANEINFO_FRESH_FRAMES
    self.cam_laneinfo_ts_last = 0
    # Raw-frame stock radar witness, set by CarInterface (see hybrid.RadarWitness). Radar
    # liveness must NOT be read through a CANParser: reading cp.vl["CRZ_INFO"] subscribes the
    # parser to it, and once the radar is silenced the parser marks the whole bus invalid
    # (canError, shown as "Unknown Vehicle Variant").
    self.radar_witness = None
    self.ti_ramp_down = False
    self.ti_version = 1
    self.ti_state = TI_STATE.RUN
    self.ti_violation = 0
    self.ti_error = 0
    self.ti_lkas_allowed = False

  @property
  def fsc_settled(self) -> bool:
    return self.fsc_settled_frames >= CarControllerParams.FSC_SETTLE_FRAMES

  def _log_ti_fault(self, ts_ns: int, v_ego: float, driver_torque: float) -> bool:
    """The Torque Interceptor's fault (ti_fault) for this carState: one carlog when it starts and one when the TI runs
    again, and the result, which update publishes as carState.carFaultedNonCritical for selfdrived's warning
    (starpilot/car/mazda/steer_status.py); nothing in control reads it. Nothing else reports a fault while LKAS_BLOCK is
    clear (above about 30-40 mph while openpilot steers), where steerFaultTemporary (it needs LKAS_BLOCK) is never set:
    route 0000004f seg 6, 20:07:16.407-47.706, 31 s off with 0x33 TK_WLOAD at 44-60 mph and no event; the logs had to be
    decoded from bus 1."""
    if ts_ns == 0:
      return False
    if not self.ti_first_ns:
      self.ti_first_ns = ts_ns
    fault = ti_fault(self.ti_state, self.ti_violation, self.ti_error, self.ti_seen_run, ts_ns - self.ti_first_ns)
    if fault and self.ti_fault_ns is None:
      self.ti_fault_ns = ts_ns
      carlog.warning({"event": "mazdaTiFault", "state": int(self.ti_state), "viol": violation_name(int(self.ti_violation)),
                      "vEgo": round(v_ego, 2), "driverTorque": int(driver_torque)})
    elif not fault and self.ti_fault_ns is not None:
      carlog.warning({"event": "mazdaTiFault", "stage": "running", "afterS": round((ts_ns - self.ti_fault_ns) * 1e-9, 1)})
      self.ti_fault_ns = None
    if self.ti_state == TI_STATE.RUN:
      self.ti_seen_run = True
    return fault

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    cp_body = can_parsers[Bus.body]

    ret = structs.CarState()

    prev_distance_button = self.distance_button
    prev_accel_button = self.accel_button
    prev_decel_button = self.decel_button
    prev_cancel_button = self.cancel_button
    prev_las_button = self.las_button
    self.distance_button = cp.vl["CRZ_BTNS"]["DISTANCE_LESS"]
    self.distance_increase_button = cp.vl["CRZ_BTNS"]["DISTANCE_MORE"]
    # CX-9 has a dedicated RES button; some Mazdas emit SET_P for the wheel "+" instead
    self.accel_button = int(cp.vl["CRZ_BTNS"]["RES"] == 1 or cp.vl["CRZ_BTNS"]["SET_P"] == 1)
    self.decel_button = int(cp.vl["CRZ_BTNS"]["SET_M"] == 1)
    self.cancel_button = cp.vl["CRZ_BTNS"]["CAN_OFF"]
    self.las_button = int(cp.vl["MSG_05"]["LAS_BUTTON"] == 1)

    # Match panda speed reading
    speed_kph = cp.vl["ENGINE_DATA"]["SPEED"]

    wheels = tuple(cp.vl["WHEEL_SPEEDS"][w] for w in WHEELS)
    if (self.hold_invalid_wheel_speeds and speed_kph <= .1 and
        any(round((v + 100.) * 100.) >= WHEEL_SPEED_INVALID_RAW for v in wheels)):
      wheels = (speed_kph,) * 4
    self.parse_wheel_speeds(ret, *wheels)

    ret.standstill = speed_kph <= .1

    can_gear = int(cp.vl["GEAR"]["GEAR"])
    if can_gear == 0:
      # the lever between positions: GEAR reads 0 for a frame or two at every move. The reverse lamp is exact;
      # otherwise keep the last position rather than report unknown for the gap
      if cp.vl["MSG_11"]["REVERSE_LAMP"] == 1:
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = self.gear_shifter_last if self.gear_shifter_last is not None else GearShifter.unknown
    else:
      ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(can_gear, None))
      self.gear_shifter_last = ret.gearShifter

    ret.genericToggle = bool(cp.vl["BLINK_INFO"]["HIGH_BEAMS"])
    ret.leftBlindspot = cp.vl["BSM"]["LEFT_BS_STATUS"] != 0
    ret.rightBlindspot = cp.vl["BSM"]["RIGHT_BS_STATUS"] != 0
    # The stalk is steady while it is held; the lamps bridge a one-touch (three-flash) signal, the hold covering
    # the off phase of each flash. Hazards flash both lamps and are not a signal.
    hazard = cp.vl["TURN_SWITCH"]["HAZARD"] == 1
    self.hazard_lights = hazard
    lamp_left, lamp_right = self.update_blinker_from_lamp(40, cp.vl["BLINK_INFO"]["LEFT_BLINK"] == 1 and not hazard,
                                                          cp.vl["BLINK_INFO"]["RIGHT_BLINK"] == 1 and not hazard)
    ret.leftBlinker = cp.vl["TURN_SWITCH"]["TURN_LEFT_SWITCH"] == 1 or lamp_left
    ret.rightBlinker = cp.vl["TURN_SWITCH"]["TURN_RIGHT_SWITCH"] == 1 or lamp_right
    self.wipers_active = cp.vl["BLINK_INFO"]["WIPER_LO"] == 1 or cp.vl["BLINK_INFO"]["WIPER_HI"] == 1
    self.washer_active = cp.vl["BLINK_INFO"]["FRONT_WASHER"] == 1
    self.horn_pressed = cp.vl["TURN_SWITCH"]["HORN"] != 0
    self.lamps_on = cp.vl["MSG_11"]["LAMPS_ON"] == 1

    if self.CP.flags & MazdaSafetyFlags.TORQUE_INTERCEPTOR:
      ret.steeringTorque = cp_body.vl["TI_FEEDBACK"]["TI_TORQUE_SENSOR"]

      self.ti_version = cp_body.vl["TI_FEEDBACK"]["VERSION_NUMBER"]
      self.ti_state = cp_body.vl["TI_FEEDBACK"]["STATE"] # DISCOVER = 0, OFF = 1, DRIVER_OVER = 2, RUN=3
      self.ti_violation = cp_body.vl["TI_FEEDBACK"]["VIOL"] # 0 = no violation
      self.ti_error = cp_body.vl["TI_FEEDBACK"]["ERROR"] # 0 = no error
      if self.ti_version > 1:
        self.ti_ramp_down = (cp_body.vl["TI_FEEDBACK"]["RAMP_DOWN"] == 1)

      ret.steeringPressed = abs(ret.steeringTorque) > LKAS_LIMITS.TI_STEER_THRESHOLD
      self.ti_lkas_allowed = not self.ti_ramp_down and self.ti_state == TI_STATE.RUN
      # written only when set (a capnp write is not free; the field is False in a new CarState)
      if self.log_ti_faults and self._log_ti_fault(cp_body.ts_nanos["TI_FEEDBACK"]["STATE"], ret.vEgo, ret.steeringTorque):
        ret.carFaultedNonCritical = True
    else:
      ret.steeringTorque = cp.vl["STEER_TORQUE"]["STEER_TORQUE_SENSOR"]
      ret.steeringPressed = abs(ret.steeringTorque) > LKAS_LIMITS.STEER_THRESHOLD

    ret.steeringAngleDeg = cp.vl["STEER"]["STEER_ANGLE"]

    ret.steeringTorqueEps = cp.vl["STEER_TORQUE"]["STEER_TORQUE_MOTOR"]
    ret.steeringRateDeg = cp.vl["STEER_RATE"]["STEER_ANGLE_RATE"]

    ret.brakePressed = cp.vl["PEDALS"]["BRAKE_ON"] == 1

    ret.seatbeltUnlatched = cp.vl["SEATBELT"]["DRIVER_SEATBELT"] == 0
    ret.doorOpen = any([cp.vl["DOORS"]["FL"], cp.vl["DOORS"]["FR"],
                        cp.vl["DOORS"]["BL"], cp.vl["DOORS"]["BR"], cp.vl["DOORS"]["LIFTGATE_OPEN"]])
    ret.parkingBrake = cp.vl["EPB"]["EPB_ACTIVE"] == 1
    # the car's auto hold: 1 not available (unbelted), 2 standby, 3 holding, 6 releasing. Not reported as
    # brakeHoldActive, which would refuse engagement while it holds; logged, and read by the resume logic, instead
    self.auto_hold_active = cp.vl["EPB"]["HOLD_STATE"] == 3
    # one short press of DSC OFF. espDisabled soft-disables, so selfdrived keeps the event only behind a toggle
    ret.espDisabled = cp.vl["TRACTION"]["TCS_OFF"] == 1

    # TODO: this should be from 0 - 1.
    ret.gasPressed = cp.vl["ENGINE_DATA"]["PEDAL_GAS"] > 0

    # Either due to low speed or hands off
    lkas_blocked = cp.vl["STEER_RATE"]["LKAS_BLOCK"] == 1

    if self.CP.minSteerSpeed > 0:
      # LKAS is enabled at 52kph going up and disabled at 45kph going down
      # wait for LKAS_BLOCK signal to clear when going up since it lags behind the speed sometimes
      if speed_kph > LKAS_LIMITS.ENABLE_SPEED and not lkas_blocked:
        self.lkas_allowed_speed = True
      elif speed_kph < LKAS_LIMITS.DISABLE_SPEED:
        self.lkas_allowed_speed = False
    else:
      self.lkas_allowed_speed = True

    # TODO: the signal used for available seems to be the adaptive cruise signal, instead of the main on
    #       it should be used for carState.cruiseState.nonAdaptive instead
    ret.cruiseState.standstill = ret.standstill
    ret.cruiseState.speed = cp.vl["CRZ_EVENTS"]["CRZ_SPEED"] * CV.KPH_TO_MS

    if self.CP.flags & MazdaSafetyFlags.RADAR_EMULATION:
      # The stock radar is suppressed, so CRZ_CTRL is gone from the bus. Derive MRCC
      # state from PEDALS instead: ACC_OFF is asserted while MRCC is armed but not
      # controlling, ACC_ACTIVE once stock ACC takes over. Treating either as
      # "available" stops MADS reading a stock ACC engage as the main switch going off.
      acc_armed = cp.vl["PEDALS"]["ACC_OFF"] == 1
      acc_active = cp.vl["PEDALS"]["ACC_ACTIVE"] == 1
      ret.cruiseState.available = acc_armed or acc_active
      ret.cruiseState.enabled = acc_active
    else:
      ret.cruiseState.available = cp.vl["CRZ_CTRL"]["CRZ_AVAILABLE"] == 1
      ret.cruiseState.enabled = cp.vl["CRZ_CTRL"]["CRZ_ACTIVE"] == 1

    # stock lkas should be on
    # TODO: is this needed?
    if not self.CP.flags & MazdaSafetyFlags.TORQUE_INTERCEPTOR:
      if ret.cruiseState.enabled:
        if not self.lkas_allowed_speed and self.acc_active_last:
          self.low_speed_alert = True
        else:
          self.low_speed_alert = False
      ret.lowSpeedAlert = self.low_speed_alert

    # Check if LKAS is disabled due to lack of driver torque when all other states indicate
    # it should be enabled (steer lockout). Don't warn until we actually get lkas active
    # and lose it again, i.e, after initial lkas activation
    ret.steerFaultTemporary = self.lkas_allowed_speed and lkas_blocked and not self.ti_lkas_allowed

    self.acc_active_last = ret.cruiseState.enabled

    self.crz_btns_counter = cp.vl["CRZ_BTNS"]["CTR"]
    self.crz_btns_fresh = len(cp.vl_all["CRZ_BTNS"]["CTR"]) > 0
    self.crz_btns_ns = cp.ts_nanos["CRZ_BTNS"]["CTR"]
    self.crz_btns_pressed = any(cp.vl["CRZ_BTNS"][b] for b in CRZ_BUTTONS)
    pedals_ns = cp.ts_nanos["PEDALS"]["ACC_ACTIVE"]
    newest_ns = max(self.crz_btns_ns, pedals_ns, cp.ts_nanos["ENGINE_DATA"]["SPEED"])
    self.crz_btns_age_ns = newest_ns - self.crz_btns_ns
    self.pedals_age_ns = newest_ns - pedals_ns

    # camera signals
    # The camera's lane-keep state. With the Torque Interceptor the stock lane keep plays no part in steering,
    # and the dash lane-keep button (the LKAS button to openpilot) flips it with every press, so it is ignored there.
    stock_lkas_off = cp_cam.vl["CAM_LANEINFO"]["LANE_LINES"] == 0 and not self.CP.flags & MazdaSafetyFlags.TORQUE_INTERCEPTOR
    ret.invalidLkasSetting = stock_lkas_off
    self.lkas_disabled = stock_lkas_off
    self.cam_lkas = cp_cam.vl["CAM_LKAS"]
    self.cam_laneinfo = cp_cam.vl["CAM_LANEINFO"]

    # FSC settle gate. BIT2 is deliberately excluded: it can stay high for a whole ignition
    # cycle without indicating an incomplete boot. A camera dropout restarts the timer, and
    # the gate starts closed because an unpopulated parser reads all-zero and would
    # otherwise look settled.
    laneinfo = cp_cam.vl["CAM_LANEINFO"]
    # ts_nanos is 0 until a real frame arrives, so this also keeps the gate closed before
    # the first camera frame -- an unpopulated parser reads all-zero and would look settled.
    cam_ts = cp_cam.ts_nanos["CAM_LANEINFO"]["LANE_LINES"]
    if cam_ts != self.cam_laneinfo_ts_last:
      self.cam_laneinfo_ts_last = cam_ts
      self.cam_laneinfo_stale_frames = 0
    else:
      self.cam_laneinfo_stale_frames = min(self.cam_laneinfo_stale_frames + 1,
                                           CarControllerParams.CAM_LANEINFO_FRESH_FRAMES)
    cam_fresh = cam_ts != 0 and self.cam_laneinfo_stale_frames < CarControllerParams.CAM_LANEINFO_FRESH_FRAMES
    settled = cam_fresh and not (laneinfo["NO_ERR_BIT"] or laneinfo["ERR_BIT"])
    self.fsc_settled_frames = self.fsc_settled_frames + 1 if settled else 0
    ret.steerFaultPermanent = cp_cam.vl["CAM_LKAS"]["ERR_BIT_1"] == 1 if not self.CP.flags & MazdaSafetyFlags.TORQUE_INTERCEPTOR else False
    if self.report_camera_fault:
      self.camera_fault = camera_fault(laneinfo["ERR_BIT"] == 1, cam_fresh, cp_cam.vl["CAM_LKAS"]["ERR_BIT_1"] == 1)

    # cruise control button events: cancel (stock always-on-lateral cars only), distance, inc, dec, and the
    # dash lane-keep button as the LKAS button. The list is built in Python before assigning: reading
    # ret.buttonEvents back gives a capnp list builder, which cannot be concatenated with a Python list.
    ret.buttonEvents = [
      *(create_button_events(self.cancel_button, prev_cancel_button, {1: ButtonType.cancel}) if qualified(self.CP, marked_only=True) else []),
      *create_button_events(self.distance_button, prev_distance_button, {1: ButtonType.gapAdjustCruise}),
      *create_button_events(self.accel_button, prev_accel_button, {1: ButtonType.accelCruise}),
      *create_button_events(self.decel_button, prev_decel_button, {1: ButtonType.decelCruise}),
      *create_button_events(self.las_button, prev_las_button, {1: ButtonType.lkas}),
    ]

    self.dashboard_stop_sign = None
    if isinstance(cp_cam, DashboardCameraParser):
      dashboard = cp_cam.dashboard_parser
      stamp = dashboard.ts_nanos["CAM_TRAFFIC_SIGNS"]["STOP_SIGN"]
      if stamp > 0:
        self.dashboard_stop_sign = (dashboard.vl["CAM_TRAFFIC_SIGNS"]["STOP_SIGN"] == 9, stamp)

    return ret

  @staticmethod
  def get_can_parsers(CP):
    dbc = DBC[CP.carFingerprint][Bus.pt]
    return {
      Bus.pt: CANParser(dbc, [], 0),
      # bus 1: the Torque Interceptor's feedback
      Bus.body: CANParser(dbc, [], 1),
      # the camera bus, with the stop-sign observation for starpilot/car/mazda/dashboard.py
      Bus.cam: DashboardCameraParser(dbc) if not CP.notCar else CANParser(dbc, [], 2),
    }
