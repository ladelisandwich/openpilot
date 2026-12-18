"""The hybrid car controller reports, in the actuators it returns (card's carOutput.actuatorsOutput), whether the car's ACC
master follows openpilot's accel this cycle: longControlState off while it does not (MRCC drives, a takeover is still
silencing the radar, the emulated radar's keepalive/standby frames, MrccSwitch's hand-back window), CarControl's own
state otherwise. controlsd holds its speed controller reset on off (starpilot/car/mazda/long_master.py): 4f--6
20:07:00.46 took over from MRCC into a controller wound to about -3 m/s^2 and braked 70 -> 39 mph. Nothing sent changes:
the same scenario through a controller with the report cut out of its source sends the same frames."""
import inspect
import re

from opendbc.car.mazda import carcontroller as carcontroller_module
from opendbc.car.mazda.hybrid import RadarMaster
from opendbc.car.mazda.pcm_cruise import EmulationFrames
from opendbc.car.mazda.tests.emulation_bus import Car, Control, HybridCar, World, ti_re_cp
from opendbc.car.structs import car

LongCtrlState = car.CarControl.Actuators.LongControlState


ENGAGED = Control(enabled=True, long_active=True, accel=-3.0, state="pid")
CRUISING = Control(enabled=True, long_active=True, accel=0.2, state="pid")
DRIVING = World(v=25.0)


def to_emulation(c: HybridCar) -> int:
  """MRCC engaged for 3 s, then the driver chooses Experimental; returns the takeover's cycle."""
  c.run(DRIVING, ENGAGED, 300)
  c.experimental = True
  for _ in range(400):
    c.run(DRIVING, ENGAGED)
    if c.CI.CC.hybrid_radar.state == RadarMaster.EMULATING:
      return c.n - 1
  raise AssertionError("no takeover")


def test_off_while_mrcc_drives_and_while_the_radar_is_being_silenced():
  c = HybridCar()
  takeover = to_emulation(c)
  assert all(m == RadarMaster.MRCC for m in c.masters[:300])
  assert all(s == LongCtrlState.off for s in c.states[:takeover])  # MRCC, then SILENCING: nothing of ours is sent
  assert RadarMaster.SILENCING in c.masters[300:takeover]
  # the takeover cycle sends openpilot's (blended) command: CarControl's own state from it on
  assert c.states[takeover] == LongCtrlState.pid and c.CI.CC.handover_frames > 0


def test_passes_through_under_command_and_through_the_handover_blend():
  c = HybridCar()
  takeover = to_emulation(c)
  for state in ("pid", "stopping", "starting"):
    c.run(DRIVING, Control(enabled=True, long_active=True, accel=0.3, state=state), 60)
    assert all(s == getattr(LongCtrlState, state) for s in c.states[-60:])
  assert all(f == EmulationFrames.COMMAND for f in c.frames[takeover:])
  assert c.CI.CC.handover_frames == 0  # the 1.5 s blend ran inside these cycles


def test_off_under_keepalive_standby_and_the_hand_back_window():
  c = HybridCar()
  to_emulation(c)
  c.run(DRIVING, ENGAGED, 200)
  # the gas, shown before CC.longActive follows: keepalive frames
  c.run(World(v=25.0, gas=600), ENGAGED, 3)
  assert c.frames[-1] == EmulationFrames.KEEPALIVE and c.states[-1] == LongCtrlState.off
  c.run(World(v=25.0, gas=600), Control(enabled=True, long_active=False, accel=0.0), 50)
  assert all(s == LongCtrlState.off for s in c.states[-50:])
  c.run(DRIVING, ENGAGED, 50)
  assert c.states[-1] == LongCtrlState.pid
  # the brake, shown before openpilot disengages: standby frames
  c.run(World(v=25.0, brake=True), ENGAGED, 2)
  assert c.frames[-1] == EmulationFrames.STANDBY and c.states[-1] == LongCtrlState.off
  c.run(DRIVING, ENGAGED, 50)
  # the driver chooses MRCC: MrccSwitch presses CANCEL with openpilot still commanding (pass-through), the cruise drops,
  # and in the hand-back window a cruise that engages on our frames again is dropped with the frames inactive: off
  c.experimental = False
  switch = c.CI.CC.mrcc_switch
  for _ in range(300):
    c.run(DRIVING, CRUISING)  # (not while openpilot brakes harder than -1 m/s^2)
    if switch.dropping:
      break
  assert switch.dropping and c.states[-1] == LongCtrlState.pid
  c.run(World(v=25.0, cruise=False), Control(enabled=False, long_active=False, accel=0.0), 2)
  assert switch.handing_back and all(s == LongCtrlState.off for s in c.states[-2:])
  c.radar_on = False  # the restarting radar has not spoken yet
  c.run(DRIVING, CRUISING, 5)
  assert switch.drop_cruise and c.CI.CC.hybrid_radar.state == RadarMaster.RESTORING
  assert all(s == LongCtrlState.off for s in c.states[-5:])


def test_other_cars_pass_through_unchanged():
  # the Torque Interceptor + radar emulation car without hybrid longitudinal: emulating, always CarControl's state
  c = Car(ti_re_cp())
  states = []
  apply = c.CI.apply
  c.CI.apply = lambda cc, t: (lambda out: (states.append(out[0].longControlState), out)[1])(apply(cc, t))
  for control in (ENGAGED, Control(enabled=True, long_active=False, accel=0.0, state="off"),
                  Control(enabled=False, long_active=False, accel=0.0, state="stopping")):
    c.step(World(v=25.0, gas=600), control, 20)
    c.step(DRIVING, control, 20)
    assert {str(state) for state in states[-40:]} == {control.state}


def stripped_controller():
  """carcontroller.CarController with the report cut out of its source."""
  source = inspect.getsource(carcontroller_module)
  block = re.search(r"\n    if self\.hybrid and not long_applied:\n(?:      .*\n)+", source)
  assert block is not None
  namespace = {"__name__": "carcontroller_without_report"}
  exec(compile(source.replace(block.group(0), "\n"), carcontroller_module.__file__, "exec"), namespace)
  return namespace["CarController"]


def test_sendcan_is_identical_without_the_report():
  # MRCC -> takeover -> emulation (gas, brake) -> the driver chooses MRCC -> hand-back -> MRCC
  runs = []
  for controller in (None, stripped_controller()):
    c = HybridCar(controller=controller)
    to_emulation(c)
    c.run(DRIVING, ENGAGED, 300)
    c.run(World(v=25.0, gas=600), ENGAGED, 3)
    c.run(World(v=25.0, gas=600), Control(enabled=True, long_active=False, accel=0.0), 50)
    c.run(DRIVING, ENGAGED, 100)
    c.experimental = False
    c.run(DRIVING, CRUISING, 100)
    c.run(World(v=25.0, cruise=False), Control(enabled=False, long_active=False, accel=0.0), 400)
    runs.append(c)
  report, plain = runs
  assert report.CI.CC.hybrid_radar.state == RadarMaster.MRCC and report.CI.CC.hybrid_radar.just_handed_back is False
  assert any(m == RadarMaster.RESTORING for m in report.masters)
  assert [o["sends"] for o in report.out] == [o["sends"] for o in plain.out]
  assert LongCtrlState.off in report.states and LongCtrlState.off not in plain.states[:300]
