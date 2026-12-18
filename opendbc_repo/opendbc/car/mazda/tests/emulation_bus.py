"""A Mazda GEN1 with the Torque Interceptor and radar emulation (safety param 265) on a simulated bus, for the car
controller tests of pcm_cruise.py and buttons.py.

Every 10 ms control cycle: the car's frames of that cycle go to the panda first (libsafety in the param-265 mode, with
panda main.c's 1 Hz heartbeat rule applied here), then through the real CarState (CarInterface.update), then carControl
through the real CarController, and every frame it sends goes through the panda. The car's CRZ_BTNS comes every 100 ms
at a chosen phase (with optional jitter), PEDALS every 20 ms, everything else every 10 ms.
"""
import random
from dataclasses import dataclass

from opendbc.can.packer import CANPacker
from opendbc.car.structs import CarParams, car
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.longitudinal import CAM_BUS, RADAR_BUS, build_crz_ctrl, build_crz_info
from opendbc.car.mazda.stock_aol import TI_RE_SAFETY_PARAM
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags
from opendbc.safety.tests.common import make_msg
from opendbc.safety.tests.libsafety import libsafety_py

MS = 1_000_000
CYCLE_NS = 10 * MS
CRZ_INFO, CRZ_CTRL, CRZ_BTNS = 0x21B, 0x21C, 0x09D
UDS = 0x764
BUTTON_INV = {"CAN_OFF": "CAN_OFF_INV", "RES": "RES_INV", "SET_P": "SET_P_INV", "SET_M": "SET_M_INV",
              "DISTANCE_LESS": "DISTANCE_LESS_INV", "DISTANCE_MORE": "DISTANCE_MORE_INV", "MODE_X": "MODE_X_INV",
              "MODE_Y": "MODE_Y_INV"}


def ti_re_cp(*, hybrid: bool = False, experience: int = 32, safety_param: int = TI_RE_SAFETY_PARAM):
  CP = CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021)
  CP.flags = int(MazdaSafetyFlags.GEN1 | MazdaSafetyFlags.TORQUE_INTERCEPTOR | MazdaSafetyFlags.RADAR_EMULATION |
                 (MazdaSafetyFlags.HYBRID_LONG if hybrid else 0))
  CP.safetyConfigs[0].safetyParam = safety_param
  CP.openpilotLongitudinalControl = True
  CP.pcmCruise = True
  CP.fingerprintSource = CarParams.FingerprintSource.fw
  CP.alternativeExperience = experience
  return CP


def accel_cmd(dat: bytes) -> int:
  return (((dat[2] & 0x3) << 11) | (dat[3] << 3) | (dat[4] >> 5)) - 4096


@dataclass(frozen=True)
class Info:
  """CRZ_INFO as sent."""
  acc_active: int
  set_allowed: int
  cmd: int
  stopping: int
  unlatching: int
  ended: int

  @staticmethod
  def of(dat: bytes) -> 'Info':
    return Info(acc_active=(dat[4] >> 1) & 1, set_allowed=(dat[4] >> 2) & 1, cmd=accel_cmd(dat),
                stopping=(dat[5] >> 2) & 1, unlatching=(dat[6] >> 6) & 1, ended=(dat[4] >> 4) & 1)

  @property
  def standby(self) -> bool:
    return not self.acc_active


@dataclass(frozen=True)
class Ctrl:
  """CRZ_CTRL as sent. profile: byte 3's top bits, 1 cruise, 2 follow, 3 stop-go hold, 4 latched hold."""
  crz_active: int
  available: int
  acc_active_2: int
  profile: int
  disable_timer_1: int
  disable_timer_2: int

  @staticmethod
  def of(dat: bytes) -> 'Ctrl':
    return Ctrl(crz_active=(dat[0] >> 3) & 1, available=(dat[2] >> 1) & 1, acc_active_2=(dat[6] >> 4) & 1,
                profile=dat[3] >> 5, disable_timer_1=(dat[5] >> 2) & 7, disable_timer_2=dat[6] & 1)


def keepalive(info: Info, ctrl: Ctrl | None = None, *, gas: bool) -> bool:
  """The active, neutral frames (pcm_cruise.EmulationFrames.KEEPALIVE)."""
  ok = (info.acc_active == 1 and info.set_allowed == 1 and info.cmd == 0 and not info.stopping and not info.unlatching and
        not info.ended)
  if ctrl is not None:
    ok = ok and (ctrl.crz_active == 1 and ctrl.available == 1 and ctrl.acc_active_2 == int(not gas) and ctrl.profile in (1, 2) and
                 ctrl.disable_timer_1 == 0 and ctrl.disable_timer_2 == 0)
  return ok


@dataclass
class World:
  """The car and the driver in one cycle."""
  v: float = 15.0                 # m/s
  gas: int = 0                    # ENGINE_DATA.PEDAL_GAS
  brake: bool = False
  cruise: bool = True             # PEDALS.ACC_ACTIVE: the car's cruise engaged
  main: bool = True
  button: str | None = None       # a wheel button held (CRZ_BTNS signal)
  can_valid: bool = True


@dataclass
class Control:
  """openpilot's carControl in one cycle."""
  enabled: bool = True
  long_active: bool = True
  accel: float = 0.8
  state: str = "pid"
  lead: bool = False
  resume: bool = False
  cancel: bool = False
  heartbeat: bool | None = None   # pandad's "engaged" to the panda; None: openpilot's engagement (enabled)


class Panda:
  """libsafety in the param-265 mode. pandad's heartbeat "engaged" (heartbeat) is the caller's; main.c's tick drops
  controls_allowed at the third 1 Hz tick in a row that sees it allowed without an engaged heartbeat."""
  def __init__(self, experience: int = 0, tick_phase_ns: int = 0):
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()
    self.safety.set_alternative_experience(experience)
    self.safety.set_safety_hooks(CarParams.SafetyModel.mazda, TI_RE_SAFETY_PARAM)
    self.safety.set_aol_test_heartbeat(True)
    self.experience = experience
    self.heartbeat = True
    self.next_tick_ns = tick_phase_ns
    self.refused: list[tuple[int, int, int, str]] = []

  def rx(self, t_ns: int, frames) -> None:
    self.safety.set_timer((t_ns // 1000) & 0xFFFFFFFF)
    self.safety.set_aol_test_heartbeat(self.heartbeat)
    for addr, dat, bus in frames:
      assert self.safety.safety_rx_hook(make_msg(bus, addr, dat=dat)), hex(addr)
    while t_ns >= self.next_tick_ns:
      self.tick()
      self.next_tick_ns += 1_000_000_000

  def tick(self) -> None:
    if self.safety.get_controls_allowed() and not self.heartbeat:
      n = self.safety.get_heartbeat_engaged_mismatches() + 1
      self.safety.set_heartbeat_engaged_mismatches(n)
      if n >= 3:
        self.safety.set_controls_allowed(False)
    else:
      self.safety.set_heartbeat_engaged_mismatches(0)

  def tx(self, t_ns: int, sends) -> None:
    for addr, dat, bus in sends:
      if not self.safety.safety_tx_hook(make_msg(bus, addr, dat=dat)):
        self.refused.append((t_ns // MS, addr, bus, bytes(dat).hex()))

  @property
  def controls_allowed(self) -> bool:
    return bool(self.safety.get_controls_allowed())


class Car:
  """The bus, the panda and the car interface, one control cycle per step()."""
  def __init__(self, CP=None, *, btns_phase_ms: int = 0, jitter_ms: float = 0.0, seed: int = 0, experience: int = 0,
               tick_phase_ms: int = 0):
    self.CP = CP if CP is not None else ti_re_cp(experience=experience)
    self.CI = CarInterface(self.CP)
    self.CI.update([])   # the parsers learn their messages on first read: the first cycle then parses all of them
    self.CI.CC.radar_suppress_failed = False
    self.packer = CANPacker("mazda_2017")
    self.panda = Panda(experience, tick_phase_ms * MS)
    self.rng = random.Random(seed)
    self.jitter_ms = jitter_ms
    self.next_btns_ns = btns_phase_ms * MS
    self.btns_ctr = 0
    self.t_ns = 0
    self.held_batches: list[tuple[int, list]] = []        # car frames the control loop has not taken yet (lag)
    self.out: list[dict] = []                             # per cycle: t_ms, sends, info, ctrl, cancel, btns frames

  def car_frames(self, w: World, t_ns: int) -> tuple[list, list[tuple[int, int]]]:
    """The car's frames of the 10 ms ending at t_ns (CRZ_BTNS on its own 100 ms clock)."""
    p = self.packer
    kph = w.v * 3.6
    frames = [
      p.make_can_msg("ENGINE_DATA", 0, {"SPEED": kph, "PEDAL_GAS": w.gas}),
      p.make_can_msg("WHEEL_SPEEDS", 0, {"FL": kph, "FR": kph, "RL": kph, "RR": kph}),
      p.make_can_msg("STEER_TORQUE", 0, {}),
      p.make_can_msg("GEAR", 0, {"GEAR": 4}),
      p.make_can_msg("STEER_RATE", 0, {"LKAS_BLOCK": 0}),
      p.make_can_msg("TI_FEEDBACK", 1, {"TI_TORQUE_SENSOR": 0, "STATE": 3}),
      p.make_can_msg("CAM_LKAS", 2, {"ERR_BIT_1": 0, "LKAS_REQUEST": 0}),
    ]
    if (t_ns // CYCLE_NS) % 2 == 1:
      frames.append(p.make_can_msg("PEDALS", 0, {"ACC_ACTIVE": int(w.cruise), "ACC_OFF": int(w.main and not w.cruise),
                                                 "BRAKE_ON": int(w.brake)}))
    btns = []
    while self.next_btns_ns <= t_ns:
      values = {"CTR": self.btns_ctr, "BIT1": 1, "BIT2": 1, "BIT3": 1, **dict.fromkeys(BUTTON_INV.values(), 1)}
      if w.button is not None:
        values[w.button] = 1
        values[BUTTON_INV[w.button]] = 0
      btns.append((self.next_btns_ns, self.btns_ctr))
      frames.append(p.make_can_msg("CRZ_BTNS", 0, values))
      self.btns_ctr = (self.btns_ctr + 1) % 16
      jitter = self.rng.uniform(-self.jitter_ms, self.jitter_ms) if self.jitter_ms else 0.0
      self.next_btns_ns += int((100 + jitter) * MS)
    return frames, btns

  def step(self, w: World, c: Control, n: int = 1, *, take: bool = True, late: bool = False):
    """n cycles of the same world and control. take=False: the control loop does not run this cycle (it lags) and takes
    these frames with its next run, all in one batch. late=True: it runs, but on the frames up to the previous cycle
    (the panda has seen this cycle's frames, the car controller not yet)."""
    for _ in range(n):
      self.t_ns += CYCLE_NS
      frames, btns = self.car_frames(w, self.t_ns)
      self.panda.heartbeat = c.enabled if c.heartbeat is None else c.heartbeat
      if self.panda.experience == 32:
        self.panda.safety.aol_set_host_request(3 if c.enabled else 0)
      self.panda.rx(self.t_ns, frames)
      self.held_batches.append((self.t_ns, [(a, d, b) for a, d, b in frames], btns))
      if not take:
        continue
      if late:
        batches, self.held_batches = self.held_batches[:-1], self.held_batches[-1:]
      else:
        batches, self.held_batches = self.held_batches, []
      self.CI.update([(t, fr) for t, fr, _ in batches])
      cs = self.CI.CS.out
      cs.canValid = w.can_valid
      self.CI.CS.fsc_settled_frames = 10**6
      cc = car.CarControl.new_message(enabled=c.enabled, latActive=False, longActive=c.long_active)
      cc.actuators.accel = c.accel
      cc.actuators.longControlState = c.state
      cc.cruiseControl.resume = c.resume
      cc.cruiseControl.cancel = c.cancel
      cc.hudControl.leadVisible = c.lead
      _, sends = self.CI.apply(cc.as_reader(), self.t_ns)
      sends = [(a, bytes(d), b) for a, d, b in sends]
      self.panda.tx(self.t_ns, sends)
      info = [Info.of(d) for a, d, b in sends if a == CRZ_INFO and b == RADAR_BUS]
      ctrl = [Ctrl.of(d) for a, d, b in sends if a == CRZ_CTRL and b == RADAR_BUS]
      cam = [(a, d) for a, d, b in sends if a in (CRZ_INFO, CRZ_CTRL) and b == CAM_BUS]
      assert [(a, d) for a, d, b in sends if a in (CRZ_INFO, CRZ_CTRL) and b == RADAR_BUS] == cam
      cancels = [d for a, d, b in sends if a == CRZ_BTNS and d[0] == 0x01]
      self.out.append({"t_ms": self.t_ns // MS, "sends": sends, "info": info[0] if info else None,
                       "ctrl": ctrl[0] if ctrl else None, "cancel": cancels[0] if cancels else None,
                       "btns": [b for _, _, bs in batches for b in bs], "cruise": cs.cruiseState.enabled,
                       "brake": cs.brakePressed, "gas": cs.gasPressed})
    return self

  # views
  def infos(self, start: int = 0, end: int | None = None) -> list[Info]:
    return [o["info"] for o in self.out[start:end] if o["info"] is not None]

  def ctrls(self, start: int = 0, end: int | None = None) -> list[Ctrl]:
    return [o["ctrl"] for o in self.out[start:end] if o["ctrl"] is not None]

  def pairs(self, start: int = 0, end: int | None = None) -> list[tuple[Info, Ctrl]]:
    return [(o["info"], o["ctrl"]) for o in self.out[start:end] if o["info"] is not None]

  def cancel_cycles(self, start: int = 0) -> list[int]:
    return [i for i, o in enumerate(self.out) if i >= start and o["cancel"] is not None]

  def seen(self, start: int, key: str, value: bool) -> int:
    """The first cycle from start in which the car controller saw key ('cruise', 'brake', 'gas') at value."""
    return next(i for i in range(start, self.n) if self.out[i][key] == value)

  @property
  def n(self) -> int:
    return len(self.out)


class HybridCar(Car):
  """Car with hybrid longitudinal and the stock radar on bus 0 (CRZ_INFO and CRZ_CTRL every 20 ms, MRCC driving): it
  falls silent the cycle after the car controller's programming-session request and speaks again after its
  default-session request. The driver's mode choice is `experimental`, the FSC gate (CarState.fsc_settled) is
  `fsc_ok`; the car controller's longControlState, master and emulation frames of every cycle and the icon's states
  are recorded. The panda is left out: this is about what the car controller decides, returns and sends.
  controller: another CarController class to run instead (built as CarInterface builds its own)."""
  def __init__(self, CP=None, controller=None):
    super().__init__(CP if CP is not None else ti_re_cp(hybrid=True))
    self.panda.rx = lambda t_ns, frames: None
    self.panda.tx = lambda t_ns, sends: None
    if controller is not None:
      self.CI.CC = controller({bus: cp.dbc_name for bus, cp in self.CI.can_parsers.items()}, self.CP)
      self.CI.CC.radar_suppress_failed = False
    self.radar_on, self.radar_ctr, self.experimental, self.fsc_ok = True, 0, False, True
    harness = self

    class FscGate(type(self.CI.CS)):
      @property
      def fsc_settled(self):
        return harness.fsc_ok
    self.CI.CS.__class__ = FscGate
    cc = self.CI.CC
    self.statuses: list[int] = []
    cc._publish_hybrid_master = self.statuses.append
    cc._hybrid_experimental = lambda: self.experimental
    self.states: list = []
    self.masters: list = []
    self.frames: list = []
    apply = self.CI.apply

    def capture(cc_msg, t_ns):
      actuators, sends = apply(cc_msg, t_ns)
      self.states.append(actuators.longControlState)
      self.masters.append(self.CI.CC.hybrid_radar.state)
      self.frames.append(None if self.CI.CC.pcm_cruise is None else self.CI.CC.pcm_cruise_frames)
      return actuators, sends
    self.CI.apply = capture
    # the frames pcm_cruise chose this cycle, for the assertions (the controller keeps no copy)
    update = cc.pcm_cruise.update

    def frames(**kw):
      cc.pcm_cruise_frames = update(**kw)
      return cc.pcm_cruise_frames
    cc.pcm_cruise.update = frames
    cc.pcm_cruise_frames = None

  def car_frames(self, w, t_ns):
    frames, btns = super().car_frames(w, t_ns)
    if self.radar_on and (t_ns // CYCLE_NS) % 2 == 0:
      frames.append((CRZ_INFO, build_crz_info(-0.4, self.radar_ctr, True, False, w.v), RADAR_BUS))
      frames.append((CRZ_CTRL, build_crz_ctrl(True, False, False, False), RADAR_BUS))
      self.radar_ctr = (self.radar_ctr + 1) % 16
    return frames, btns

  def run(self, w: World, c: Control, n: int = 1):
    for _ in range(n):
      self.step(w, c)
      for addr, dat, bus in self.out[-1]["sends"]:
        if addr == UDS and bus == RADAR_BUS and dat[:2] == b"\x02\x10":
          self.radar_on = dat[2] == 0x01  # programming (0x02) silences the radar, default (0x01) restarts it
    return self
