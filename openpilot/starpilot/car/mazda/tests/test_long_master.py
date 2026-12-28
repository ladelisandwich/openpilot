"""controlsd's speed controller while the Mazda hybrid's stock radar drives (starpilot/car/mazda/long_master.py).

controlsd runs its own reset statement here (taken from controlsd.py's source), on the real LongControl with this car's
longitudinal tuning: under MRCC the PID no longer winds up (4f--6: carControl accel -3.0 to -3.27 with aTarget near 0,
then -2 m/s^2 for 8 s after a takeover), a takeover starts from aTarget, and while openpilot's accel is applied the PID
runs exactly as before."""
import ast
import random
from pathlib import Path
from types import SimpleNamespace as NS

from opendbc.car import structs
from opendbc.car.mazda.interface import CarInterface
from opendbc.car.mazda.values import CAR, MazdaSafetyFlags
from openpilot.cereal import messaging
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.starpilot.car.mazda.long_master import LongMaster, make_long_master
from openpilot.starpilot.longitudinal.extension import create_extension

SOURCE = Path(__file__).parents[4] / 'selfdrive' / 'controls' / 'controlsd.py'
TI_RE = int(MazdaSafetyFlags.GEN1 | MazdaSafetyFlags.TORQUE_INTERCEPTOR | MazdaSafetyFlags.RADAR_EMULATION)
HYBRID = TI_RE | int(MazdaSafetyFlags.HYBRID_LONG)
LIMITS = (-3.5, 2.0)


def mazda_cp(flags=HYBRID):
  cp = CarInterface.get_non_essential_params(CAR.MAZDA_CX9_2021)
  cp.flags = flags
  cp.openpilotLongitudinalControl = cp.pcmCruise = True
  cp.longitudinalTuning.kiBP = [0., 5., 20.]   # opendbc mazda interface.py, radar emulation
  cp.longitudinalTuning.kiV = [0.18, 0.12, 0.08]
  return cp


class SubMaster:
  def __init__(self, state=None):
    self.seen = {'carOutput': state is not None}
    message = messaging.new_message('carOutput')
    if state is not None:
      message.carOutput.actuatorsOutput.longControlState = state
    self.messages = {'carOutput': message.as_reader().carOutput}

  def __getitem__(self, service):
    return self.messages[service]


def test_the_hook_reads_the_car_controllers_report():
  master = make_long_master(mazda_cp())
  assert isinstance(master, LongMaster)
  assert master.not_applied(SubMaster('off'))
  for state in ('pid', 'stopping', 'starting'):
    assert not master.not_applied(SubMaster(state))
  assert not master.not_applied(SubMaster())  # nothing received yet: never a reset (today's behaviour)


def test_only_the_hybrid_car_has_it():
  assert make_long_master(mazda_cp(int(MazdaSafetyFlags.GEN1))) is None          # param 0
  assert make_long_master(mazda_cp(TI_RE)) is None                                 # TI + radar emulation, no hybrid
  assert make_long_master(structs.CarParams(brand='toyota', flags=HYBRID)) is None  # another brand with the same bits
  assert make_long_master(structs.CarParams(brand='mazda', flags=HYBRID)) is not None


def _state_control_reset():
  """controlsd's own statement: `if not CC.longActive: self.LoC.reset()` and the hybrid's elif after it."""
  module = ast.parse(SOURCE.read_text())
  owner = next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name == 'Controls')
  method = next(node for node in owner.body if isinstance(node, ast.FunctionDef) and node.name == 'state_control')
  body = next(body for node in ast.walk(method) for body in (getattr(node, 'body', None),) if isinstance(body, list) and
              any(isinstance(s, ast.If) and ast.unparse(s.test) == 'not CC.longActive' for s in body))
  index = next(i for i, s in enumerate(body) if isinstance(s, ast.If) and ast.unparse(s.test) == 'not CC.longActive')
  return body, index


def test_controlsd_resets_on_the_report_between_its_own_reset_and_the_update():
  body, index = _state_control_reset()
  statement = body[index]
  assert [ast.unparse(s) for s in statement.body] == ['self.LoC.reset()']
  hybrid = statement.orelse
  assert len(hybrid) == 1 and isinstance(hybrid[0], ast.If)
  assert ast.unparse(hybrid[0].test) == 'self.mazda_long_master is not None and self.mazda_long_master.not_applied(self.sm)'
  assert [ast.unparse(s) for s in hybrid[0].body] == ['self.LoC.reset()'] and not hybrid[0].orelse
  later = [ast.unparse(s) for s in body[index + 1:]]
  assert any('self.LoC.update(' in s for s in later)  # the update runs after the reset, in the same statement list
  init = next(node for node in ast.walk(ast.parse(SOURCE.read_text())) if isinstance(node, ast.FunctionDef) and
              node.name == '__init__' and any('self.steer_limit = make_steer_limit' in ast.unparse(s) for s in node.body))
  assert 'self.mazda_long_master = make_long_master(self.CP)' in [ast.unparse(s) for s in init.body]


def controls(master):
  """The reset statement of controlsd.py around a real LongControl for this car."""
  body, index = _state_control_reset()
  function = ast.FunctionDef(name='reset', args=ast.arguments(posonlyargs=[], args=[ast.arg(arg='self'), ast.arg(arg='CC')],
                             kwonlyargs=[], kw_defaults=[], defaults=[]), body=[body[index]], decorator_list=[],
                             returns=None, type_params=[])
  namespace: dict = {}
  exec(compile(ast.fix_missing_locations(ast.Module(body=[function], type_ignores=[])), str(SOURCE), 'exec'), namespace)
  cp = mazda_cp()
  extension = create_extension(cp)       # as the car runs: only the standstill switch (values.openpilot_leaves_standstill),
  assert extension is not None and extension.ignore_cruise_standstill   # nothing in it to reset: LongControl.reset()
  assert all(getattr(extension, name) is None for name in               # still resets only the PID
             ('vehicle_policy', 'toyota_output', 'stopping_policy', 'ioniq6_start', 'gm_start', 'vehicle_stop'))
  self = NS(LoC=LongControl(cp), mazda_long_master=master, sm=SubMaster('off'))

  def step(a_target, a_ego, v_ego=30.0, report='off', long_active=True):
    self.sm = SubMaster(report)
    namespace['reset'](self, NS(longActive=long_active))
    cs = structs.CarState(vEgo=v_ego, aEgo=a_ego)
    return self.LoC.update(long_active, cs, a_target, False, LIMITS)
  return self, step


def test_no_wind_up_while_mrcc_drives_and_a_takeover_starts_from_the_target():
  self, step = controls(make_long_master(mazda_cp()))
  for _ in range(int(120 / DT_CTRL)):  # two minutes of MRCC: the planner wants -0.2, the car holds its speed
    out = step(-0.2, 0.0)
  ki = 0.08  # at 30 m/s
  assert abs(self.LoC.pid.i) <= ki * DT_CTRL * 0.2 + 1e-12  # one cycle's integral, reset again the next cycle
  assert abs(out - -0.2) <= 0.002
  first = step(-0.2, 0.0, report='pid')  # the takeover: openpilot's accel is applied from here
  assert abs(first - -0.2) <= 0.002
  # without the rule (caa35bfac): the same two minutes wind the integral down to the clip
  base, base_step = controls(None)
  for _ in range(int(120 / DT_CTRL)):
    out = base_step(-0.2, 0.0)
  assert base.LoC.pid.i < -1.5 and out < -1.7


def test_emulation_runs_the_pid_exactly_as_before():
  rng = random.Random(7)
  rule, rule_step = controls(make_long_master(mazda_cp()))
  base, base_step = controls(None)
  for i in range(3000):
    a_target, a_ego, v_ego = rng.uniform(-2, 1.5), rng.uniform(-2, 1.5), rng.uniform(0, 35)
    long_active = i % 700 > 20  # a few disengages: both reset the same way
    out = rule_step(a_target, a_ego, v_ego, report='pid', long_active=long_active)
    ref = base_step(a_target, a_ego, v_ego, report='pid', long_active=long_active)
    assert out == ref and rule.LoC.pid.i == base.LoC.pid.i, i
