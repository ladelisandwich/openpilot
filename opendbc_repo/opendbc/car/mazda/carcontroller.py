import copy

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.lateral import apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.carlog import carlog
from opendbc.car.mazda import mazdacan
from opendbc.car.mazda.buttons import CruiseButtonSync
from opendbc.car.mazda.hybrid import HYBRID_MASTER_PARAM, HybridArbiter, HybridRadarManager, MrccResync, MrccSwitch, \
                                     RadarMaster, hybrid_master_status
from opendbc.car.mazda.longitudinal import CAM_BUS, LONG_COMMAND_STEP, NEAR_STOP_ENTRY_SPEED, RADAR_BUS, \
                                           RADAR_HEARTBEAT_STEP, TESTER_PRESENT_STEP, accel_cmd_to_accel, \
                                           create_longitudinal_messages, create_radar_heartbeat_messages, \
                                           create_radar_tester_present, hold_brake_accel, hold_latched_accel, \
                                           near_stop_brake_accel, update_captured_radar_frames
from opendbc.car.mazda.pcm_cruise import EmulationFrames, PcmCruise
from opendbc.car.mazda.stock_aol import ti_re_qualified
from opendbc.car.mazda.torque_interceptor import TiCeilingGuard, configured as ti_configured
from opendbc.car.mazda.values import CarControllerParams, Buttons, MazdaSafetyFlags
from openpilot.common.realtime import DT_CTRL
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

# radar emulation stop-and-go: the car counts as starting below this speed (CarParams.vEgoStarting on StarPilot 6; openpilot 0.11
# deprecated that field, so the value lives here)
RADAR_EMULATION_V_EGO_STARTING = 0.15
# The ceiling on what goes out from openpilot's release at a standstill until the car is under way (NEAR_STOP_ENTRY_SPEED):
# StarPilot 6's startAccel (interface.py still sets the deprecated CarParams field). openpilot's own start command goes out
# from the release on (values.openpilot_leaves_standstill), while the car's hold is still letting go: the car answers a
# command 0.55-0.85 s late and its hold takes 0.7-0.85 s, so a command that waits for the wheels to turn arrives about a
# second after them. The planner's standstill target is +3.5 with faster lead takeoffs (route 00000054 12:25:17.8 and
# 12:27:58.2, 00000057 12:26:19.6: +2000 raw for 0.3-0.6 s, a lurch): hence the ceiling.
RADAR_EMULATION_START_ACCEL = 1.2

# radar emulation stop-and-go phase timings
CRZ_CTRL_LATCH_FRAMES = int(round(2.0 / DT_CTRL))
CRZ_CTRL_PASSIVE_FRAMES = int(round(9.6 / DT_CTRL))
CRZ_CTRL_RESUME_REACTIVATE_FRAMES = int(round(0.08 / DT_CTRL))
CRZ_INFO_RESUME_PHASE_FRAMES = int(round(0.20 / DT_CTRL))
HOLD_REQUEST_FRAMES = int(round(6.0 / DT_CTRL))
RESUME_RELEASE_FRAMES = int(round(0.5 / DT_CTRL))
# openpilot's go at a standstill (CC.cruiseControl.resume: no shouldStop) presses RES and releases the car's hold only
# once it has lasted this long: resume follows a single plan cycle and nothing else filters it. With nobody ahead the
# model's go flickers for up to 0.35 s (route 00000054 12:31:52.65: 38 s more of the model's stop followed). Behind a car
# the lead MPC has to agree too, and all of the wait is time the car ahead is already driving off: there it is shorter. It
# is not what keeps the car behind one that stands. 15 of the 16 false gos there lasted 0.2 s or less, but one 0.6 s
# (+0.12 m/s^2, 7.5 m behind a standing car, route 00000060 12-20 15:17:09; plannerd without its stop hold, rp_nohold in
# logs/tools/stoproll2). That is plannerd's held stop, which this car leaves only behind a car that drives off
# (starpilot/car/mazda/stop_release.py); at a stop it does not hold, such a go rolls the car 0.4-0.8 ft (falsego_lead.py
# in logs/tools/resume-fixer). StarPilot 6 released after 0.35 s of aTarget above 0.15 m/s^2, at once with a lead. Real
# departures held the go until the car moved or the driver's gas, 0.45 s and more.
RESUME_SUSTAIN_FRAMES = int(round(0.5 / DT_CTRL))
RESUME_SUSTAIN_LEAD_FRAMES = int(round(0.25 / DT_CTRL))
RESUME_PRESS_FRAMES = 5
# With nobody ahead nothing but the model holds the car at a light, and its go alone is no start: held for 0.5 s it came
# more than 3 s before the driver went at 9 of the 41 logged stops where it came (asking for 0.11-0.21 m/s^2), at none of
# the 24 where it asked for this much (logs/tools/stoproll2/stand). StarPilot's stop hold covers this only at the stops it
# committed to (2 of the 3 logged ones with nobody ahead it had not). With a turn signal on the driver goes, not openpilot.
CLEAR_START_ACCEL = 0.3
# A departure (a release made at a standstill for openpilot's go, below) that moves acts on openpilot's stop once it has
# lasted this long (from its first cycle, standing or moving): then the near-stop braking and the stop bits, as on any
# stop. The plan's shouldStop flickers for 0.10-0.16 s at a crawl (2 of 18 logged approaches); in a departure the
# near-stop braking took such a flicker to a stop and the car started again, the roll and stop this is all about. A real
# stop in a departure is braked that much later, with openpilot's own stopping command meanwhile (about 0.1-0.2 m more at
# a crawl). The 'stopping' that the first moving cycles still carry from the standstill never counts (stale_stopping
# below): carControl is computed from the carState of the cycle before, card reuses the last carControl when the next one
# is late (routes 54-61: on 21% of long-active cycles, two in a row on 0.17%), and without faster takeoffs controlsd
# publishes the long state of the cycle before (route 0000000a 10:49:11.70: four moving cycles still 'stopping').
DEPARTURE_STOP_FRAMES = int(round(0.25 / DT_CTRL))
# A standing departure whose wheels have not turned this long after its last RESUME_UNLATCHING pulse, with the car's hold
# holding (EPB HOLD_STATE 3), sends the pulse again: a release made about when the car's hold engages (about 3 s into a
# stop) can come too early for it. Every logged release let the hold go on its first pulse (HOLD 3 -> 5 within 0.06 s,
# 2 after 0.6-0.85 s, the wheels turning 0.5-1.9 s after the pulse; in the slowest, route 0000000b, HOLD 2 at 0.67 s).
DEPARTURE_UNLATCH_RETRY_FRAMES = int(round(1.5 / DT_CTRL))
DEPARTURE_WHEELS_STILL_SPEED = 0.05   # m/s, vEgo (the wheels): 0.0000 in every logged row held by HOLD_STATE 3

# hybrid long (see hybrid.py)
HYBRID_MODE_READ_STEP = 10                          # experimental-mode state is read at 10 Hz
HYBRID_MASTER_WRITE_MIN_FRAMES = 20                 # the onroad icon's state is written at most every 0.2 s
HYBRID_WARMUP_MAX_FRAMES = int(20.0 / DT_CTRL)      # the icon shows "radar not ready" at most this long after a restart
HYBRID_HANDOVER_FRAMES = int(round(1.5 / DT_CTRL))  # blend from MRCC's last command after a takeover
HYBRID_HANDOVER_RC = 0.3                            # s, time constant of that blend
HYBRID_HANDOVER_ACCEL = (-3.5, 2.0)                 # clip on the blend's starting point


class LatOnlyCrawlYield:
  """Lateral-only steering of the Torque Interceptor + radar emulation car below STEER_LAT_ONLY_YIELD_MAX_SPEED yields
  to the driver's hands (values.py): once the driver's torque opposes the last command, the request is 0 (the normal
  STEER_DELTA_DOWN ramp takes the command down), held while the hands are on it in either direction and released
  STEER_LAT_ONLY_YIELD_RELEASE_FRAMES after they relax, or at the speed. Output only: latActive, the AOL latch and the
  panda's token stay, no alert. Never while engaged (CarController resets it)."""
  def __init__(self, ccp):
    self.max_speed = ccp.STEER_LAT_ONLY_YIELD_MAX_SPEED
    self.driver_torque = ccp.STEER_LAT_ONLY_YIELD_DRIVER_TORQUE
    self.min_command = ccp.STEER_LAT_ONLY_YIELD_MIN_COMMAND
    self.release_frames = ccp.STEER_LAT_ONLY_YIELD_RELEASE_FRAMES
    self.active = False
    self.relaxed_frames = 0

  def update(self, v_ego: float, driver_torque: float, last_command: int) -> bool:
    """True when this frame's request is 0."""
    if v_ego >= self.max_speed:
      self.active = False
    elif not self.active:
      if (abs(driver_torque) > self.driver_torque and abs(last_command) >= self.min_command and
          (driver_torque > 0) != (last_command > 0)):
        self.active, self.relaxed_frames = True, 0
    elif abs(driver_torque) > self.driver_torque:
      self.relaxed_frames = 0
    else:
      self.relaxed_frames += 1
      self.active = self.relaxed_frames <= self.release_frames
    return self.active


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.apply_torque_last = 0
    self.ti_apply_torque_last = 0
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.brake_counter = 0
    self.ccp = CarControllerParams(CP)
    self.ti_ceiling_guard = None
    # Always-on-lateral steering while openpilot is not engaged (CC.latActive without CC.enabled) yields to the driver
    # sooner with the Torque Interceptor: the same limits with STEER_DRIVER_ALLOWANCE_LAT_ONLY (values.py).
    self.ccp_lat_only = None
    if ti_configured(CP) and CP.flags & MazdaSafetyFlags.GEN1:
      self.ti_ceiling_guard = TiCeilingGuard(self.ccp.TI_CEILING_DIP, self.ccp.TI_CEILING_HOLD_FRAMES,
                                             self.ccp.TI_CEILING_DIP_FRAMES, self.ccp.TI_CEILING - self.ccp.TI_CEILING_DIP)
      self.ccp_lat_only = copy.copy(self.ccp)
      self.ccp_lat_only.STEER_DRIVER_ALLOWANCE = self.ccp.STEER_DRIVER_ALLOWANCE_LAT_ONLY
    # radar emulation state
    self.long_counter = 0
    self.radar_counter = 0
    self.standstill_hold_frames = 0
    self.stop_intent_latched = False
    self.resume_release_frames = 0
    self.hazard_release_latched = False
    self.resume_crz_latched_frames = 0
    self.resume_phase_frames = 0
    self.resume_ctrl_active_prev = False
    self.virtual_resume_sent_latched = False
    self.resume_button_prev = False
    self.resume_frames = 0          # consecutive standstill cycles with openpilot's go (RESUME_SUSTAIN_FRAMES)
    self.departure = False          # released at a standstill for a go, until under way (or openpilot stops again)
    self.departure_stopping_frames = 0
    self.departure_hold_frames = 0  # a standing departure's still wheels since its last pulse (DEPARTURE_UNLATCH_RETRY_FRAMES)
    self.start_capped = False       # a start that began as a departure, until under way (RADAR_EMULATION_START_ACCEL)
    self.radar_suppress_failed = None
    self.params = Params()
    # the onroad hybrid icon reads MazdaHybridMaster from the memory-backed store (see hybrid.py)
    self.params_memory = Params("/dev/shm/params")
    # Send phases for the replacement radar frames. Always 0 except in hybrid long, where a
    # takeover restarts them so the first frames go out the cycle the stock radar falls silent.
    self.long_phase = 0
    self.heartbeat_phase = 0
    # hybrid long state (see hybrid.py)
    self.hybrid = bool(CP.flags & MazdaSafetyFlags.HYBRID_LONG) and bool(CP.flags & MazdaSafetyFlags.RADAR_EMULATION)
    self.hybrid_arbiter = HybridArbiter()
    self.hybrid_radar = HybridRadarManager()
    self.mrcc_resync = MrccResync()
    self.mrcc_switch = MrccSwitch()
    self.hybrid_experimental = False
    self.hybrid_engaged_prev = False
    self.cancel_stuck_mrcc = False
    self.cancel_stuck_mrcc_prev = False
    self.hybrid_master_written: int | None = None
    self.hybrid_handback_frame: int | None = None
    self.hybrid_master_write_frame = 0
    self.handover_filter = FirstOrderFilter(0.0, HYBRID_HANDOVER_RC, DT_CTRL)
    self.handover_frames = 0
    # The fork's Torque Interceptor with radar emulation (safety param 265), with or without always-on-lateral: what the
    # emulated radar tells the car's own cruise while openpilot does not command it, and the drop of that cruise when
    # openpilot lets go (pcm_cruise.py), with CANCEL presses in step with the car's own button frames (buttons.py). Read
    # at construction, where the alternative experience is still 0 (ti_re_qualified admits 0 and 32).
    ti_re = ti_re_qualified(CP)
    self.pcm_cruise = PcmCruise() if ti_re else None
    self.cruise_buttons = CruiseButtonSync() if ti_re else None
    # The same car's lateral-only steering (always-on lateral, CC.latActive without CC.enabled) from the first motion:
    # nothing at a standstill, where its panda permits none, and the crawl-speed yield (LatOnlyCrawlYield)
    self.lat_only_crawl = LatOnlyCrawlYield(self.ccp) if ti_re and self.ccp_lat_only is not None else None

  def _reset_emulation_state(self):
    self.standstill_hold_frames = 0
    self.stop_intent_latched = False
    self.resume_release_frames = 0
    self.hazard_release_latched = False
    self.resume_crz_latched_frames = 0
    self.resume_phase_frames = 0
    self.resume_ctrl_active_prev = False
    self.virtual_resume_sent_latched = False
    self.resume_button_prev = False
    self.resume_frames = 0
    self.departure = False
    self.departure_stopping_frames = 0
    self.departure_hold_frames = 0
    self.start_capped = False

  def _hybrid_experimental(self) -> bool:
    """The driver's mode choice, never an automatic trigger: Experimental Mode on (emulation) or off (MRCC).
    On StarPilot 7 the distance-increase button flips the ExperimentalMode param itself (starpilot/car/mazda/
    hybrid_buttons.py); Conditional Experimental Mode's automatic triggers never touch it."""
    return self.params.get_bool("ExperimentalMode")

  def _update_hybrid(self, CC, CS, can_sends) -> bool:
    """Pick the ACC master for this cycle. Returns True while openpilot impersonates the radar."""
    witness = CS.radar_witness
    if witness is None:
      return False

    if self.frame % HYBRID_MODE_READ_STEP == 0:
      self.hybrid_experimental = self._hybrid_experimental()

    # openpilot's engagement, not just the car's cruise: with openpilot disengaged and the car's
    # cruise still on, openpilot is busy cancelling that cruise, and nothing here should fight it.
    engaged = CC.enabled and CS.out.cruiseState.enabled
    if self.hybrid_engaged_prev and not engaged:
      carlog.warning({"event": "mazdaHybridDisengaged", "master": str(self.hybrid_radar.state),
                      "masterFrames": self.hybrid_radar.state_frames, "brake": CS.out.brakePressed,
                      "gas": CS.out.gasPressed, "vEgo": round(CS.out.vEgo, 2)})
    elif engaged and not self.hybrid_engaged_prev and self.hybrid_radar.state == RadarMaster.MRCC:
      # The driver set or resumed cruise themselves, so the stock radar is properly engaged again.
      self.mrcc_resync.note_engaged_by_driver()
    self.hybrid_engaged_prev = engaged

    # The driver chose MRCC while openpilot drives: drop the cruise first (see hybrid.MrccSwitch), then hand
    # the radar back at once; the driver presses RES.
    # Once a restore has failed there is no radar to hand back to: openpilot keeps it for the drive.
    can_hand_back = self.hybrid_radar.emulating and not self.hybrid_radar.restore_failed
    self.mrcc_switch.update(can_hand_back, self.hybrid_radar.state == RadarMaster.RESTORING, engaged,
                            not self.hybrid_experimental, CS.out.cruiseState.enabled, CS.out.vEgo, CS.out.standstill,
                            CC.actuators.accel)
    if self.mrcc_switch.started:
      self.hybrid_arbiter.forget_takeover()
    if self.mrcc_switch.done:
      self.hybrid_arbiter.release_for_mrcc()

    v_ego = CS.out.vEgo
    want = self.hybrid_arbiter.update(self.hybrid_radar.emulating, engaged, CC.longActive, self.hybrid_experimental,
                                      CS.out.standstill, CS.out.brakePressed, CS.out.gasPressed, v_ego, CC.actuators.accel)
    self.hybrid_radar.update(want, witness, CS.out.canValid, CS.fsc_settled, v_ego=v_ego,
                             mrcc_unavailable=self.hybrid_arbiter.mrcc_unavailable)
    if self.hybrid_radar.diagnostic is not None:
      can_sends.append(self.hybrid_radar.diagnostic)

    if self.hybrid_radar.just_took_over:
      # Pick up exactly where the stock radar stopped: its own latest heartbeat frames and
      # counters, the first replacement frames this cycle, and its last command as the start
      # of the blend into openpilot's.
      update_captured_radar_frames(witness.heartbeat_frames())
      if witness.crz_info_counter is not None:
        self.long_counter = (witness.crz_info_counter + 1) % 16
      if witness.heartbeat_counter is not None:
        self.radar_counter = (witness.heartbeat_counter + 1) % 16
      self.long_phase = self.frame % LONG_COMMAND_STEP
      self.heartbeat_phase = self.frame % RADAR_HEARTBEAT_STEP
      stock_cmd = witness.stock_accel_cmd
      start = accel_cmd_to_accel(stock_cmd, CS.out.vEgo) if stock_cmd is not None else CC.actuators.accel
      self.handover_filter.x = min(max(start, HYBRID_HANDOVER_ACCEL[0]), HYBRID_HANDOVER_ACCEL[1])
      self.handover_filter.initialized = True
      self.handover_frames = HYBRID_HANDOVER_FRAMES
      self._reset_emulation_state()
      self.hybrid_arbiter.note_takeover()
      carlog.warning({"event": "mazdaHybridTakeover", "engaged": engaged, "stockAccelCmd": stock_cmd,
                      "startAccel": round(self.handover_filter.x, 3), "vEgo": round(CS.out.vEgo, 2)})
    if self.hybrid_radar.just_handed_back:
      self.handover_frames = 0
      carlog.warning({"event": "mazdaHybridHandedBack", "engaged": engaged,
                      "mrccDriving": witness.mrcc_driving, "crzActive": witness.stock_cruise_active,
                      "stockAccelCmd": witness.stock_accel_cmd, "vEgo": round(CS.out.vEgo, 2)})
      self.mrcc_resync.note_handback()
      if self.hybrid_handback_frame is None:
        self.hybrid_handback_frame = self.frame

    # The radar sleeps through emulation, so after a hand-back it comes back in standby: cruise
    # still reads engaged but nothing brakes. Nudge it with RES; if it will not take over, keep
    # the radar instead of leaving the car with throttle and no brakes.
    self.mrcc_resync.update(self.hybrid_radar.state == RadarMaster.MRCC, engaged, witness,
                            CS.out.brakePressed, CS.out.gasPressed, CS.out.vEgo)
    self.hybrid_arbiter.mrcc_unavailable = self.mrcc_resync.failed
    # ...and if openpilot may not take it back either (the radar would not stay silent, the car rejected a
    # takeover, or the takeover has been held back too long and is blocked), cancel the cruise: a plain disengage beats
    # coasting with nothing braking, and with the cruise off the radar is available again for the driver's own SET or RES.
    self.cancel_stuck_mrcc = (self.mrcc_resync.failed and self.hybrid_radar.state == RadarMaster.MRCC and
                              CS.out.cruiseState.enabled and
                              (self.hybrid_radar.silence_failed or self.hybrid_arbiter.takeover_rejected or
                               self.hybrid_radar.takeover_blocked))
    if self.cancel_stuck_mrcc and not self.cancel_stuck_mrcc_prev:
      carlog.error({"event": "mazdaHybridCancelStuckMrcc", "silenceFailed": self.hybrid_radar.silence_failed,
                    "takeoverRejected": self.hybrid_arbiter.takeover_rejected,
                    "takeoverBlocked": self.hybrid_radar.takeover_blocked, "vEgo": round(CS.out.vEgo, 2)})
    self.cancel_stuck_mrcc_prev = self.cancel_stuck_mrcc

    radar = self.hybrid_radar
    # After a restart the radar takes ~12 s before SET/RES work (see MrccSwitch): pulse the icon until it is
    # ready, from its first frame (still RESTORING) so the icon does not flash solid in between.
    if radar.state == RadarMaster.RESTORING and radar.restore_from_emulation and witness.alive and self.hybrid_handback_frame is None:
      self.hybrid_handback_frame = self.frame
    if self.hybrid_handback_frame is not None and (witness.set_allowed or CS.out.cruiseState.enabled or
                                                   self.frame - self.hybrid_handback_frame > HYBRID_WARMUP_MAX_FRAMES):
      self.hybrid_handback_frame = None
    mrcc_warming_up = (self.hybrid_handback_frame is not None and witness.alive and
                       radar.state in (RadarMaster.RESTORING, RadarMaster.MRCC))
    # Driving right now: openpilot commanding gas and brake through its frames, or MRCC holding the cruise with
    # the radar commanding (not a radar in standby).
    if radar.transmitting:
      master_active = engaged and CC.longActive
    else:
      master_active = CS.out.cruiseState.enabled and witness.alive and witness.mrcc_driving
    self._publish_hybrid_master(hybrid_master_status(
      radar.transmitting, self.hybrid_experimental, engaged,
      takeover_possible=not (radar.silence_failed or self.hybrid_arbiter.takeover_rejected or radar.takeover_blocked),
      handback_possible=not (radar.restore_failed or self.mrcc_switch.failed),
      mrcc_warming_up=mrcc_warming_up, master_active=master_active))

    return self.hybrid_radar.transmitting

  def _publish_hybrid_master(self, status: int) -> None:
    """For the onroad icon. Written only on a change, at most every HYBRID_MASTER_WRITE_MIN_FRAMES."""
    if status == self.hybrid_master_written:
      return
    if self.hybrid_master_written is not None and self.frame - self.hybrid_master_write_frame < HYBRID_MASTER_WRITE_MIN_FRAMES:
      return
    try:
      self.params_memory.put_int(HYBRID_MASTER_PARAM, status)
    except Exception as e:  # the icon must never cost a control cycle
      if self.hybrid_master_written is None or self.frame - self.hybrid_master_write_frame > 6000:
        carlog.error({"event": "mazdaHybridMasterWriteFailed", "error": str(e)})
    self.hybrid_master_written = status
    self.hybrid_master_write_frame = self.frame

  def update(self, CC, CS, now_nanos):
    _projection = self.learning_projection_observer
    if _projection is not None:
      _projection.begin(CC.actuators.torque, self.frame)
    # Hazards at a standstill say the driver does not want the car to move off on its own (a wait at the kerb,
    # a stop on the shoulder): no RES press and no planner release until the driver's gas, an override or a
    # wheel RES. CS.hazard_lights is the hazard switch itself, not the flashing lamps. A wheel RES at the
    # standstill lifts the block for the rest of that stop, so the release is not taken back half a second later.
    standstill = CS.out.standstill
    if standstill and bool(getattr(CS, "accel_button", 0)):
      self.hazard_release_latched = True
    elif not standstill:
      self.hazard_release_latched = False
    hazards = bool(getattr(CS, "hazard_lights", False)) and not self.hazard_release_latched
    can_sends = []

    apply_torque = 0
    ti_apply_torque = 0

    # TI + radar emulation lateral-only: no torque at a standstill (both channels 0 at once, as without latActive: the
    # panda permits that steering only while moving), and the crawl-speed yield to the driver's hands. Each CarControl
    # and CarState field is read once: a pycapnp read costs about 0.4 us on the PC, several times that on the device.
    lat_active, lat_only, crawl = CC.latActive, None, self.lat_only_crawl
    if crawl is not None:
      lat_only = bool(lat_active and not CC.enabled)
      if not lat_only:
        crawl.active, crawl = False, None
      elif standstill:
        crawl.active, lat_active = False, False

    if lat_active:
      # calculate steer and also set limits due to driver torque
      new_torque = int(round(CC.actuators.torque * self.ccp.STEER_MAX))
      if self.ti_ceiling_guard is not None:
        # The TI's authority ends at TI_CEILING (values.py), where the torque controller's own limit
        # sits; this catches a request from anywhere else. Before the driver limits, on both channels.
        new_torque = max(-self.ccp.TI_CEILING, min(self.ccp.TI_CEILING, new_torque))
      driver_torque = CS.out.steeringTorque
      if crawl is not None and crawl.update(CS.out.vEgo, driver_torque, self.apply_torque_last):
        new_torque = 0  # before the driver limit, on both channels: the ramps take the command down
      # Lateral-only (always-on-lateral, openpilot not engaged): the lower driver allowance. Only the driver limit
      # differs; the ramps after it are the same, so a switch between the two moves the command by at most one
      # STEER_DELTA_DOWN / STEER_DELTA_UP step per frame.
      limits = (self.ccp_lat_only if self.ccp_lat_only is not None and (not CC.enabled if lat_only is None else lat_only)
                else self.ccp)
      if _projection is not None:
        _projection.input(new_torque, self.ccp.STEER_MAX, self.apply_torque_last, driver_torque, limits, limiter='driver')
      apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                      driver_torque, limits)
      if self.CP.flags & MazdaSafetyFlags.TORQUE_INTERCEPTOR:
        if CS.ti_lkas_allowed:
          # MoreTore's StarPilot-dev (fe00f46 "fix ti command"): the Torque Interceptor is sent the
          # stock LKAS command itself -- same 800-count scale, same 10/25 ramps and driver backoff,
          # limited against the stock channel's last output. So it is never ramped on its own: when
          # the TI comes back from DRIVER_OVER or a ramp-down it resumes at the stock command instead
          # of climbing from zero.
          ti_apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last,
                                                             driver_torque, limits)

    if self.ti_ceiling_guard is not None:
      # A command held at 800 faulted the TI for ~31 s. The ceiling is 700 now, which never tripped it,
      # and a hold there is still dipped a moment as a backstop: both channels, so they stay one
      # command and the next frame's ramp starts from what was sent.
      ti_cap = self.ti_ceiling_guard.update(ti_apply_torque)
      if ti_cap is not None:
        ti_apply_torque = max(-ti_cap, min(ti_cap, ti_apply_torque))
        apply_torque = max(-ti_cap, min(ti_cap, apply_torque))

    self.apply_torque_last = apply_torque
    self.ti_apply_torque_last = ti_apply_torque

    # Hybrid long: whether openpilot's accel is what the car's ACC master follows this cycle, reported below
    long_applied = True
    if self.CP.flags & MazdaSafetyFlags.GEN1:
      if self.hybrid:
        # Hybrid long: stock MRCC or radar emulation, re-decided every cycle. While MRCC is the
        # master this runs the plain stock-long path below (cancel spam, RES spam from a stop).
        radar_emulation = self._update_hybrid(CC, CS, can_sends)
        long_applied = radar_emulation  # MRCC, a takeover still silencing the radar, an undo: nothing of ours is sent
      else:
        # Read once, after CarInterface.init() has run. If the radar refused the programming
        # session it is still transmitting, so never add our frames on top of it -- fall back
        # to stock MRCC for gas and brake.
        if self.radar_suppress_failed is None:
          self.radar_suppress_failed = self.params.get_bool("EcuDisableFailed")
        radar_emulation = bool(self.CP.flags & MazdaSafetyFlags.RADAR_EMULATION) and not self.radar_suppress_failed
      # TI_RE: which frames the emulated radar sends (pcm_cruise.py) and the CANCEL presses (buttons.py), followed on
      # every cycle whoever is the ACC master
      pcm_frames = None
      sync_cancel = False
      resume = CC.cruiseControl.resume
      v_ego = CS.out.vEgo
      gas = CS.out.gasPressed
      # Radar emulation: openpilot's go at a standstill presses RES and releases the car's hold (below) once it has lasted
      # RESUME_SUSTAIN_FRAMES, or RESUME_SUSTAIN_LEAD_FRAMES behind a car, and for as long as a release it made still
      # stands (a flicker of the plan's stop does not take that back). Hazards block it, as before.
      lead_visible = CC.hudControl.leadVisible
      go_frames = self.resume_frames
      go = (radar_emulation and standstill and resume and
            (lead_visible or self.departure or (CC.actuators.accel >= CLEAR_START_ACCEL and
                                                not (CS.out.leftBlinker or CS.out.rightBlinker))))
      self.resume_frames = go_frames + 1 if go else 0
      if go_frames and not self.resume_frames:
        # Each go at a standstill, for the check of the two waits on the drives: how long it lasted, whether a release
        # stands at its end (False: none was made, or the hazards took it back) and whether the car moved.
        carlog.warning({"event": "mazdaEmulationStandstillGo", "frames": go_frames, "released": self.departure,
                        "moved": not standstill, "gas": gas, "lead": lead_visible})
      go_sustained = self.departure or self.resume_frames >= (RESUME_SUSTAIN_LEAD_FRAMES if lead_visible else RESUME_SUSTAIN_FRAMES)
      # 20 Hz, counted from the go: both waits are multiples of it, so the first press goes out with the release
      virtual_res = go and go_sustained and not hazards and self.resume_frames % RESUME_PRESS_FRAMES == 0
      if self.pcm_cruise is not None:
        pcm_frames = self.pcm_cruise.update(master=radar_emulation, cruise_engaged=CS.out.cruiseState.enabled,
                                            brake=CS.out.brakePressed, gas=gas, standstill=standstill,
                                            can_valid=CS.out.canValid, enabled=CC.enabled,
                                            long_active=CC.longActive and not self.mrcc_switch.drop_cruise,
                                            mrcc_switching=self.mrcc_switch.dropping or self.mrcc_switch.handing_back,
                                            now_ns=now_nanos, v_ego=v_ego)
        want_cancel = (self.mrcc_switch.press_cancel or self.pcm_cruise.want_cancel) if radar_emulation else self.cancel_stuck_mrcc
        sync_cancel = self.cruise_buttons.update(CS, now_nanos, want_cancel and not virtual_res)
        if sync_cancel and radar_emulation and self.pcm_cruise.want_cancel:
          self.pcm_cruise.note_cancel_sent()
      virtual_resume_sent = False

      if radar_emulation:
        # openpilot owns CRZ_CTRL here. Inactive frames alone do not drop the car's cruise (hybrid.MrccSwitch, route
        # 00000028): with the Torque Interceptor pcm_cruise.py presses CANCEL for that, other configurations still only
        # send them. A RES press is still needed to ask the chassis to release the HOLD latch after a full stop.
        self.brake_counter = 0
        if virtual_res:
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))
          virtual_resume_sent = True
        elif sync_cancel:
          # TI_RE: MrccSwitch's drop, or openpilot letting go of the car's cruise (pcm_cruise.py), in step with the car's
          # own button frames (buttons.py)
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
        elif self.mrcc_switch.press_cancel and self.cruise_buttons is None and self.frame % 10 == 0:
          # hybrid only: the driver chose MRCC, drop the car's cruise first (see hybrid.MrccSwitch)
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
      elif self.cruise_buttons is not None and self.cancel_stuck_mrcc:
        # TI_RE: MRCC in standby with the cruise engaged, in step with the car's own button frames (buttons.py). A CANCEL
        # only because openpilot is disengaged under the stock radar keeps the timing below.
        self.brake_counter = 0
        if sync_cancel:
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
      elif CC.cruiseControl.cancel or self.cancel_stuck_mrcc:
        # If brake is pressed, let us wait >70ms before trying to disable crz to avoid
        # a race condition with the stock system, where the second cancel from openpilot
        # will disable the crz 'main on'. crz ctrl msg runs at 50hz. 70ms allows us to
        # read 3 messages and most likely sync state before we attempt cancel.
        self.brake_counter = self.brake_counter + 1
        if self.frame % 10 == 0 and not (CS.out.brakePressed and self.brake_counter < 7):
          # Cancel Stock ACC if it's enabled while OP is disengaged
          # Send at a rate of 10hz until we sync with stock ACC state
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.CANCEL))
      elif not radar_emulation:
        self.brake_counter = 0
        # Two reasons to press RES while the stock radar is the master: Mazda Stop and Go needs one
        # (or the gas) after a stop of more than 3 seconds, and a radar that came back from a
        # hand-back in standby needs one to start driving again (see hybrid.MrccResync).
        if (resume or self.mrcc_resync.press_resume) and self.frame % 5 == 0:
          can_sends.append(mazdacan.create_button_cmd(self.packer, self.CP, CS.crz_btns_counter, Buttons.RESUME))

      # send HUD alerts
      if self.frame % 50 == 0:
        ldw = CC.hudControl.visualAlert == VisualAlert.ldw
        steer_required = CC.hudControl.visualAlert == VisualAlert.steerRequired
        # TODO: find a way to silence audible warnings so we can add more hud alerts
        steer_required = steer_required and CS.lkas_allowed_speed
        can_sends.append(mazdacan.create_alert_command(self.packer, CS.cam_laneinfo, ldw, steer_required))

      if radar_emulation:
        # MrccSwitch drops the car's cruise by sending these frames inactive, the same way an openpilot
        # disengage does here. Never set outside hybrid long.
        long_active = CC.longActive and not self.mrcc_switch.drop_cruise
        actuators = CC.actuators
        long_control_state = actuators.longControlState
        accel_request = actuators.accel
        stopping = long_control_state == LongCtrlState.stopping
        starting = long_control_state == LongCtrlState.starting
        # Do not treat tiny positive low-speed PID noise as a real restart request.
        # Only the explicit upstream starting phase releases the synthetic HOLD clamp.
        restart_requested = starting
        # Physical wheel RES survives radar suppression on CRZ_BTNS. For virtual RES,
        # do not start the synthetic unlatch path until the first RES frame has
        # actually been transmitted on the bus.
        if not resume or not standstill:
          self.virtual_resume_sent_latched = False
        elif virtual_resume_sent:
          self.virtual_resume_sent_latched = True
        physical_resume_requested = bool(CS.accel_button)
        virtual_resume_requested = resume and self.virtual_resume_sent_latched
        effective_resume_requested = False
        release_hold_requested = False
        release_brake = False
        stop_go_release_requested = False
        if not long_active:
          self.standstill_hold_frames = 0
          self.stop_intent_latched = False
          self.resume_release_frames = 0
          self.hazard_release_latched = False
          self.resume_crz_latched_frames = 0
          self.resume_phase_frames = 0
          self.resume_ctrl_active_prev = False
          self.virtual_resume_sent_latched = False
          self.departure = False
          self.departure_stopping_frames = 0
          self.departure_hold_frames = 0
          self.start_capped = False
        else:
          # A moving departure tolerates openpilot's 'stopping' for DEPARTURE_STOP_FRAMES: no stop latched meanwhile.
          # Two kinds are openpilot saying go and do not count: with resume (the plan's go; the long state published
          # with it can be the one of the cycle before, and card reuses such a carControl when the next one is late),
          # and with a positive command (LongControl's stopping output is never positive here: the long state of the
          # cycle before, published with this cycle's pid command by controlsd without faster takeoffs).
          stale_stopping = stopping and (resume or accel_request > 0.0)
          stop_tolerated = (stopping and self.departure and not standstill and
                            (stale_stopping or self.departure_stopping_frames < DEPARTURE_STOP_FRAMES))
          # Wheels still and no release: a stop too, whatever the long state says. It is 'pid' at once when openpilot takes
          # over a standing car with the plan already saying go (the driver's gas let go, or engaging), and with a go that
          # does not count (above) the car then stood on the hold brake without the stop bits for the rest of the wait. Not
          # while it still rolls: 41 of the 152 logged standstill readings were crawls below ENGINE_DATA's 0.25 m/s whose
          # wheels never stopped, and the near-stop braking of a latched stop would take such a crawl to a stop.
          if (stopping and not stop_tolerated) or (standstill and not self.departure and v_ego < DEPARTURE_WHEELS_STILL_SPEED):
            self.stop_intent_latched = True

          # A physical wheel RES is an explicit driver request, so honour it immediately.
          # With the radar silenced nothing else acts on the CRZ_BTNS press, and gating it
          # behind the 6s latch phase made the button dead for exactly the short stops
          # where it is wanted. A virtual RES goes out only for a sustained go (go_sustained), which is what keeps a
          # shouldStop flicker from releasing the hold, at any stop length: the 6 s wait this used to have left every
          # shorter stop held while openpilot asked to go (route 00000055 19:48:57.9, the driver's gas).
          physical_resume_unlatch_requested = standstill and physical_resume_requested
          virtual_resume_unlatch_requested = standstill and virtual_resume_requested and not hazards
          resume_unlatch_requested = physical_resume_unlatch_requested or virtual_resume_unlatch_requested
          effective_resume_requested = resume_unlatch_requested
          resume_rising_edge = effective_resume_requested and not self.resume_button_prev
          release_brake = self.resume_release_frames > 0
          # Mirrors the stock-radar release condition: the planner asking to move is
          # sufficient on its own. HOLD_REQUEST_FRAMES governs how long HOLD is applied,
          # not whether a release is permitted -- conflating the two is what left the car
          # latched until the driver touched the gas.
          # The long state leaves 'stopping' with the plan's go at the standstill (values.openpilot_leaves_standstill),
          # so that alone is a go of one plan cycle: it has to last as the virtual RES does. The first moving cycles still
          # carry the standstill's resume, and need a departure too: a flicker there let go of a car creeping against the
          # brake, with a frame of the planner's standstill target (+2000 raw).
          planner_release_requested = (CC.cruiseControl.override or gas or
                                       (not hazards and (restart_requested or (resume and not stopping and go_sustained))))
          base_release_hold_requested = planner_release_requested or release_brake

          if standstill and self.stop_intent_latched and not base_release_hold_requested:
            self.standstill_hold_frames += 1
          else:
            self.standstill_hold_frames = 0

          if standstill and not base_release_hold_requested and resume_rising_edge and self.standstill_hold_frames >= CRZ_CTRL_PASSIVE_FRAMES:
            # Stock briefly re-enables ACC in the latched-hold profile when RES is first
            # pressed, then drops back into the active stop-go profile.
            self.resume_crz_latched_frames = CRZ_CTRL_RESUME_REACTIVATE_FRAMES
          elif self.resume_crz_latched_frames > 0:
            self.resume_crz_latched_frames -= 1

          # Drive the synthetic unlatch sequence from the planner too, not just RES. A release made at a standstill (a
          # departure) stands while openpilot still asks to go, until the car moves: the car's hold lets go 0.7-0.85 s
          # after the release and, once it has, the hold brake at a standstill no longer holds the car, which crept
          # against it and was braked to a stop a foot later (routes 00000054 12:25:15.6 and 12:27:55.9 after a
          # one-cycle go, 00000057 12:26:16.9 with the go held). Back on the hold only after RESUME_RELEASE_FRAMES without
          # a go, or at once with the hazards on: openpilot's start command goes out until then, and hazards that come up to
          # the first motion still keep the car. A shorter flicker of the stop does not take the release back. A crawl that
          # reads standstill again (ENGINE_DATA speed is 0 below about 0.25 m/s) with the long state still not
          # 'stopping' is the same departure.
          if standstill and (resume_unlatch_requested or (planner_release_requested and self.stop_intent_latched) or
                             (self.departure and (planner_release_requested or (not hazards and (resume or not stopping))))):
            self.resume_release_frames = RESUME_RELEASE_FRAMES
            if not self.departure:
              self.departure, self.departure_stopping_frames = True, 0
          elif self.resume_release_frames > 0:
            self.resume_release_frames = 0 if hazards and standstill else self.resume_release_frames - 1
          if self.departure:
            # openpilot's stop (the plan's shouldStop), counted from its first cycle whether the car stands or moves
            self.departure_stopping_frames = self.departure_stopping_frames + 1 if stopping and not stale_stopping else 0
            if standstill:
              if self.resume_release_frames == 0:
                if 0 < self.departure_stopping_frames <= DEPARTURE_STOP_FRAMES and not hazards:
                  # a crawl that reads standstill (ENGINE_DATA's speed is 0 below about 0.25 m/s) during a stop still
                  # tolerated: released (idle creep) for the rest of the tolerance
                  self.resume_release_frames = 1
                else:
                  # Taken back: a stop again from this frame on, also when the long state is 'pid' (the hazards against the
                  # plan's go). The car's hold lets go anyway and the car creeps: the near-stop braking has to stop it.
                  self.departure, self.stop_intent_latched = False, True
            elif self.departure_stopping_frames > DEPARTURE_STOP_FRAMES:
              # Moving, and openpilot's stop outlasts the tolerance: openpilot is stopping again. The stop latched above,
              # the near-stop braking and the stop bits below, as on any stop. Until then idle creep or more while the
              # release window from the standstill still runs (the first moving cycles carry the standstill's stopping
              # output, -2.0), then openpilot's own stopping command.
              self.departure = False
              self.resume_release_frames = 0
            elif not stopping:
              # Moving: openpilot's own command, without the near-stop clamp, up to the start until under way
              self.resume_release_frames = 0
              self.departure = v_ego <= NEAR_STOP_ENTRY_SPEED
          # The start stays bounded until under way whatever ends the departure: never the planner's standstill target
          if self.departure:
            self.start_capped = True
          elif standstill or v_ego > NEAR_STOP_ENTRY_SPEED:
            self.start_capped = False

          release_brake = self.resume_release_frames > 0
          # From this cycle's window, not the one it started with: on the cycle a release ends, the stop that ends it
          # takes over at once. With the window it started with, that cycle cleared the stop latch (a frame of the hold
          # brake without the stop bits and with the cruise profile at the end of every release; and a departure ended
          # by a stop while moving went out unclamped and uncapped: the planner's standstill target, +2000 raw).
          release_hold_requested = planner_release_requested or resume_unlatch_requested or release_brake
          stop_go_release_requested = self.stop_intent_latched and release_hold_requested

          if release_hold_requested or (not standstill and not stopping and v_ego > NEAR_STOP_ENTRY_SPEED):
            self.stop_intent_latched = False

        # Only enter the synthetic stop-go/HOLD path once upstream has actually
        # committed to a stop; keep it latched through standstill until a real
        # restart or a driver override releases it.
        stop_go_request = long_active and self.stop_intent_latched and not release_hold_requested
        standstill_hold_request = stop_go_request and standstill
        hold_latched = standstill_hold_request and self.standstill_hold_frames > HOLD_REQUEST_FRAMES
        brake_release_requested = release_hold_requested or effective_resume_requested

        crz_hold_latched = standstill_hold_request and self.standstill_hold_frames >= CRZ_CTRL_LATCH_FRAMES and \
                           (not effective_resume_requested or self.resume_crz_latched_frames > 0)
        # Stock resumes from passive hold by re-enabling ACC while RES is held, instead
        # of sitting indefinitely in the passive-hold substate.
        crz_hold_passive = standstill_hold_request and self.standstill_hold_frames >= CRZ_CTRL_PASSIVE_FRAMES and not effective_resume_requested
        release_brake = self.resume_release_frames > 0
        crz_ctrl_resume_active = release_brake and v_ego < RADAR_EMULATION_V_EGO_STARTING and not crz_hold_latched and not crz_hold_passive
        # A standing departure whose wheels have not turned DEPARTURE_UNLATCH_RETRY_FRAMES after its last pulse, with the
        # car's hold holding (EPB HOLD_STATE 3), is pulsed again: the release stands while openpilot says go, and its one
        # pulse can come before the car's hold engages (about 3 s into a stop), which would then hold the car until
        # the driver's gas. Never while the car creeps or once its hold has let go.
        if crz_ctrl_resume_active and self.departure and standstill and v_ego < DEPARTURE_WHEELS_STILL_SPEED:
          self.departure_hold_frames += 1
        else:
          self.departure_hold_frames = 0
        if crz_ctrl_resume_active:
          retry = self.departure_hold_frames >= DEPARTURE_UNLATCH_RETRY_FRAMES and CS.auto_hold_active
          if not self.resume_ctrl_active_prev or retry:
            if retry:
              carlog.warning({"event": "mazdaEmulationUnlatchRetry", "frames": self.departure_hold_frames})
            self.departure_hold_frames = 0
            self.resume_phase_frames = CRZ_INFO_RESUME_PHASE_FRAMES
          elif self.resume_phase_frames > 0:
            self.resume_phase_frames -= 1
        else:
          self.resume_phase_frames = 0
        crz_info_resume_unlatching = crz_ctrl_resume_active and self.resume_phase_frames > 0
        self.resume_ctrl_active_prev = crz_ctrl_resume_active
        # Keep CRZ_INFO stop bits cleared through the whole synthetic brake-release
        # window, or Mazda sees positive accel while we still advertise an active stop.
        crz_info_hold_request = stop_go_request and not (brake_release_requested or release_brake)

        accel = 0.0
        # hybrid takeover: blend from the stock radar's last command into openpilot's (never set
        # outside hybrid long)
        handover_accel = None
        if self.handover_frames > 0:
          self.handover_frames -= 1
          handover_accel = self.handover_filter.update(accel_request)
        if long_active:
          accel = accel_request
          if handover_accel is not None and not standstill:
            accel = handover_accel
          if release_brake:
            accel = max(accel, 0.0)
          elif standstill:
            accel = hold_latched_accel() if hold_latched else hold_brake_accel()
          elif self.stop_intent_latched and not release_hold_requested and (stopping or v_ego < NEAR_STOP_ENTRY_SPEED):
            accel = min(accel, near_stop_brake_accel(v_ego))
          if self.start_capped:
            # openpilot's own command from the release on, up to StarPilot 6's start (RADAR_EMULATION_START_ACCEL) until
            # under way: not the planner's standstill target. Idle creep (0, above) if it says 'stopping' meanwhile.
            accel = min(accel, RADAR_EMULATION_START_ACCEL)

        # hold the radar in its programming session so it stays silent (hybrid: the radar
        # manager owns all UDS traffic, including this)
        if not self.hybrid and self.frame % TESTER_PRESENT_STEP == 0:
          can_sends.append(create_radar_tester_present(RADAR_BUS))

        synthetic_radar_lead = long_active and (lead_visible or stop_go_request or standstill_hold_request or hold_latched or
                                                  crz_hold_latched or crz_hold_passive or crz_ctrl_resume_active or
                                                  stop_go_release_requested or release_brake or starting)
        frames_active = long_active
        gas_override = False
        if pcm_frames is not None and pcm_frames != EmulationFrames.COMMAND:
          # TI_RE, openpilot not commanding (pcm_cruise.py): KEEPALIVE says ACC active and neutral to the car's engaged
          # cruise, STANDBY is the inactive frame. The stop-and-go state machine above ran as before; neither its command
          # nor its stop-and-go bits are sent.
          frames_active = pcm_frames == EmulationFrames.KEEPALIVE
          accel = 0.0
          crz_info_hold_request = stop_go_request = hold_latched = crz_hold_latched = crz_hold_passive = False
          crz_ctrl_resume_active = crz_info_resume_unlatching = False
          synthetic_radar_lead = frames_active and lead_visible
          gas_override = frames_active and gas
        # openpilot's accel goes out only in its command frames (the handover blend included)
        long_applied = long_active and (pcm_frames is None or pcm_frames == EmulationFrames.COMMAND)
        if (self.frame - self.heartbeat_phase) % RADAR_HEARTBEAT_STEP == 0:
          for bus in (RADAR_BUS, CAM_BUS):
            can_sends.extend(create_radar_heartbeat_messages(bus, self.radar_counter, synthetic_lead=synthetic_radar_lead))
          self.radar_counter = (self.radar_counter + 1) % 16

        if (self.frame - self.long_phase) % LONG_COMMAND_STEP == 0:
          for bus in (RADAR_BUS, CAM_BUS):
            can_sends.extend(create_longitudinal_messages(bus, accel, self.long_counter,
                                                          frames_active, lead_visible,
                                                          hold_request=crz_info_hold_request,
                                                          crz_ctrl_hold_request=stop_go_request,
                                                          hold_latched=hold_latched,
                                                          crz_hold_latched=crz_hold_latched,
                                                          crz_hold_passive=crz_hold_passive,
                                                          crz_resume_active=crz_ctrl_resume_active,
                                                          crz_info_resume_unlatching=crz_info_resume_unlatching,
                                                          crz_available=CS.out.cruiseState.available,
                                                          v_ego=v_ego, gas_override=gas_override))
          self.long_counter = (self.long_counter + 1) % 16
        self.resume_button_prev = effective_resume_requested

    # send steering command
    steer_msgs = mazdacan.create_steering_control(
      self.packer, self.CP, self.frame, apply_torque, CS.cam_lkas,
      ti_apply_torque if self.CP.flags & MazdaSafetyFlags.TORQUE_INTERCEPTOR else None)
    can_sends.extend(steer_msgs)
    if _projection is not None:
      _projection.emit('mazda.CAM_LKAS', apply_torque, CC.latActive, steer_msgs[0])

    new_actuators = CC.actuators.as_builder()
    # As in MoreTore's build: the stock channel is reported. With the TI mirroring it, the two
    # are the same command whenever the TI is steering.
    new_actuators.torque = apply_torque / self.ccp.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    if self.hybrid and not long_applied:
      # Hybrid long: the car's ACC master does not follow openpilot's accel this cycle (MRCC drives, a takeover is still
      # silencing the radar, or the emulated radar sends keepalive/standby frames). card publishes this in
      # carOutput.actuatorsOutput and controlsd holds its speed controller reset meanwhile, so it cannot wind up toward
      # a command nobody receives (starpilot/car/mazda/long_master.py; 4f--6 20:07:00). Nothing sent changes.
      new_actuators.longControlState = LongCtrlState.off

    self.frame += 1
    if _projection is not None:
      _projection.finish(new_actuators.torque)
    return new_actuators, can_sends
