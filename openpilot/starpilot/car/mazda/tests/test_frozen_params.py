"""The frozen CarParams (opendbc/car/frozen_params.py) and the memoized predicates installed at process start
(starpilot/aol/preload.py): the same results as the original functions, for the frozen object only, and no CarParams
write after card or selfdrived freezes it."""
import ast
import importlib
import inspect
import itertools
from pathlib import Path

import pytest

from opendbc.car import frozen_params, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.config_cache import cached_config
from opendbc.car.mazda import stock_aol
from opendbc.car.mazda.values import MazdaFlags
from openpilot.starpilot.aol import preload, vehicle
from openpilot.starpilot.aol.transport_pause_session import cp_identity

CarParams = structs.CarParams
OPENPILOT = Path(__file__).parents[4]
# one platform per brand that STATIC has predicates for
OTHER_BRANDS = ('TOYOTA_RAV4H', 'TOYOTA_COROLLA_TSS2', 'VOLKSWAGEN_GOLF_MK7', 'VOLKSWAGEN_SHARAN_MK2', 'HYUNDAI_IONIQ_6',
                'KIA_EV6', 'CHEVROLET_BOLT_EUV', 'CHEVROLET_VOLT_ASCM', 'FORD_BRONCO_SPORT_MK1', 'HONDA_CIVIC', 'RIVIAN_R1',
                'SUBARU_IMPREZA_2020', 'NISSAN_LEAF', 'TESLA_MODEL_S_PREAP')


def mazda(flags, param, long, experience=32):
  cp = CarParams(brand='mazda', carFingerprint='MAZDA_CX9_2021', flags=flags, openpilotLongitudinalControl=long,
                 pcmCruise=True, fingerprintSource=CarParams.FingerprintSource.fw,
                 transmissionType=CarParams.TransmissionType.automatic, alternativeExperience=experience)
  cp.safetyConfigs = [CarParams.SafetyConfig(safetyModel=CarParams.SafetyModel.mazda, safetyParam=param)]
  return cp


def ti_re():
  """This car: TI, radar emulation and hybrid long, safety param 265, alternativeExperience 32."""
  return mazda(stock_aol.TI_RE_FLAGS | int(MazdaFlags.HYBRID_LONG), stock_aol.TI_RE_SAFETY_PARAM, True)


def stock_gen1():
  return mazda(int(MazdaFlags.GEN1), 0, False)


def other(fingerprint, experience):
  cp = interfaces[fingerprint].get_non_essential_params(fingerprint)
  cp.alternativeExperience = experience
  cp.fingerprintSource = CarParams.FingerprintSource.fw
  return cp


@pytest.fixture(autouse=True)
def thawed():
  preload.install()
  frozen_params.thaw()
  yield
  frozen_params.thaw()


def calls(function):
  """Every keyword combination the predicate accepts, from its signature."""
  flags = {'marked_only': (False, True), 'require_radar': (True, False), 'longitudinal': (False, True)}
  names = [name for name in inspect.signature(function).parameters if name in flags]
  return [dict(zip(names, values, strict=True)) for values in itertools.product(*(flags[n] for n in names))]


def outcome(function, cp, kwargs):
  try:
    return 'value', function(cp, **kwargs)
  except Exception as error:  # the wrapper must raise what the original raises
    return 'error', type(error)


CASES = [('ti_re', ti_re), ('stock_gen1', stock_gen1), ('ti_re unmarked', lambda: mazda(777, 265, True, experience=0))] + \
        [(f'{fp} {exp}', lambda fp=fp, exp=exp: other(fp, exp)) for fp in OTHER_BRANDS for exp in (0, 32)]


@pytest.mark.parametrize('name,make', CASES, ids=[name for name, _ in CASES])
def test_memoized_predicates_equal_the_originals(name, make):
  cp = make()
  originals = {}
  for module_name, function_name in preload.STATIC:
    wrapper = getattr(importlib.import_module(module_name), function_name)
    assert hasattr(wrapper, 'frozen_memo_of'), f'{module_name}.{function_name} was not wrapped'
    originals[(module_name, function_name)] = (wrapper, wrapper.frozen_memo_of)
  expected = {key: [outcome(original, cp, kw) for kw in calls(original)] for key, (_, original) in originals.items()}
  frozen_params.freeze(cp)
  for key, (wrapper, original) in originals.items():
    for _ in range(2):  # the first call computes, the second is served from the memo
      assert [outcome(wrapper, cp, kw) for kw in calls(original)] == expected[key], key
  if name == 'ti_re':
    assert stock_aol.qualified(cp, marked_only=True) and stock_aol.ti_re_qualified(cp, marked_only=True)
  if name == 'stock_gen1':
    assert stock_aol.stock_qualified(cp, marked_only=True) and not stock_aol.ti_re_qualified(cp)


def test_only_the_frozen_object_is_cached():
  frozen, other_cp = ti_re(), ti_re()
  frozen_params.freeze(frozen)
  assert frozen_params.frozen(frozen) and not frozen_params.frozen(other_cp)
  assert frozen_params.frozen_bytes(other_cp) is None and frozen_params.frozen_bytes(frozen) == frozen_params.snapshot(frozen)
  # an unregistered CarParams (a test's builder, a copy) is evaluated every call, so a write to it is seen at once
  assert stock_aol.qualified(other_cp, marked_only=True)
  other_cp.alternativeExperience = 0
  assert not stock_aol.qualified(other_cp, marked_only=True)
  assert stock_aol.qualified(other_cp) and cp_identity(other_cp) != cp_identity(frozen)
  # and after thaw() the formerly frozen object is too
  frozen_params.thaw()
  frozen.safetyConfigs[0].safetyParam = 9
  assert not stock_aol.qualified(frozen)


def test_refreezing_drops_the_old_results():
  first = ti_re()
  frozen_params.freeze(first)
  assert stock_aol.qualified(first, marked_only=True)
  second = stock_gen1()
  second.alternativeExperience = 0
  frozen_params.freeze(second)
  assert not stock_aol.qualified(second, marked_only=True) and stock_aol.qualified(second)
  assert stock_aol.qualified(first, marked_only=True)  # no longer frozen: the original function


def test_a_write_after_freeze_fails(monkeypatch):
  monkeypatch.setattr(frozen_params, 'VERIFY', False)  # this test also runs in a FROZEN_PARAMS_VERIFY=1 sweep
  cp = ti_re()
  frozen_params.freeze(cp)
  assert stock_aol.qualified(cp, marked_only=True)
  cp.alternativeExperience = 0
  # what the cache would do without the check: the stale answer. This is why nothing may write after freeze().
  assert stock_aol.qualified(cp, marked_only=True)
  monkeypatch.setattr(frozen_params, 'VERIFY', True)  # FROZEN_PARAMS_VERIFY=1
  with pytest.raises(AssertionError, match='written after'):
    stock_aol.qualified(cp, marked_only=True)
  with pytest.raises(AssertionError, match='written after'):
    vehicle._car_params_bytes(cp)


def test_refresh_restarts_the_memo_after_a_write():
  cp = ti_re()
  frozen_params.freeze(cp)
  assert stock_aol.qualified(cp, marked_only=True) and not frozen_params.refresh(cp)
  cp.alternativeExperience = 0
  assert frozen_params.refresh(cp)  # the next step sees the write: frozen again from the new content
  assert not stock_aol.qualified(cp, marked_only=True) and frozen_params.unchanged(cp)
  assert frozen_params.frozen_bytes(cp) == frozen_params.snapshot(cp)
  assert not frozen_params.refresh(cp) and not frozen_params.refresh(ti_re())  # unchanged; not the frozen object


def test_card_freezes_at_its_first_step_and_checks_every_step():
  from types import SimpleNamespace
  from openpilot.selfdrive.car import card as card_module
  card = SimpleNamespace(CP=ti_re(), car_params_freeze_pending=True)  # what Car.__init__ leaves
  assert not frozen_params.frozen(card.CP)
  card_module.guard_car_params(card)  # first step
  assert frozen_params.frozen(card.CP) and not card.car_params_freeze_pending
  assert stock_aol.qualified(card.CP, marked_only=True)
  card.CP.safetyConfigs[0].safetyParam = 0  # a write between steps (a test's edit; nothing in card does this)
  card_module.guard_car_params(card)
  assert not stock_aol.qualified(card.CP, marked_only=True)
  bare = SimpleNamespace(CP=ti_re())  # a card built without __init__ (Dom's tests): never frozen
  card_module.guard_car_params(bare)
  assert not frozen_params.frozen(bare.CP) and frozen_params.frozen(card.CP)


def test_reading_a_builder_is_not_a_write(monkeypatch):
  cp = ti_re()
  frozen_params.freeze(cp)
  monkeypatch.setattr(frozen_params, 'VERIFY', True)
  assert cp.longitudinalTuning is not None  # an unset struct field: the builder allocates a default one in its message
  assert frozen_params.snapshot(cp) != frozen_params.frozen_bytes(cp)  # other bytes, the same content
  assert frozen_params.unchanged(cp) and stock_aol.qualified(cp, marked_only=True)
  cp.longitudinalTuning.kiV = [1.0]
  assert not frozen_params.unchanged(cp)


def test_frozen_bytes_serve_the_byte_keyed_caches():
  cp = ti_re()
  key = frozen_params.freeze(cp)
  assert key == frozen_params.snapshot(cp) and key == cp.copy().to_bytes()
  assert vehicle._car_params_bytes(cp) is key  # no serialization per call
  assert vehicle.policy_for(cp) == vehicle._policy_for_uncached(cp)
  seen = []

  @cached_config
  def check(config, *, flag=False):
    seen.append(config)
    return bool(config.openpilotLongitudinalControl) and not flag
  assert check(cp) and check(cp) and not check(cp, flag=True)
  assert len(seen) == 2 and all(type(config) is not type(cp) for config in seen)  # evaluated on the frozen bytes
  assert frozen_params.freeze(structs.CarState()) is None and not frozen_params.frozen(cp)  # not a CarParams: nothing


def _method(source: Path, cls: str, name: str) -> ast.FunctionDef:
  module = ast.parse(source.read_text())
  owner = next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name == cls)
  return next(node for node in owner.body if isinstance(node, ast.FunctionDef) and node.name == name)


def _cp_writes(node) -> list[str]:
  """Assignments to an attribute (or item) of self.CP / self.CI.CP anywhere below node."""
  out = []
  for sub in ast.walk(node):
    targets = sub.targets if isinstance(sub, ast.Assign) else [sub.target] if isinstance(sub, (ast.AugAssign, ast.AnnAssign)) else []
    for target in targets:
      text = ast.unparse(target)
      if text.startswith(('self.CP.', 'self.CP[', 'self.CI.CP.')):
        out.append(f'L{sub.lineno} {text}')
  return out


def test_card_freezes_after_its_last_carparams_write():
  source = OPENPILOT / 'selfdrive' / 'car' / 'card.py'
  init = _method(source, 'Car', '__init__')
  # the wrappers at start-up, CP itself frozen by the first step
  assert [ast.unparse(node) for node in init.body[-2:]] == ['install_frozen_predicates()', 'self.car_params_freeze_pending = True']
  assert _cp_writes(init)  # the writes the freeze must come after are there
  step = _method(source, 'Car', 'step')
  assert ast.unparse(step.body[0]) == 'guard_car_params(self)', 'freeze and check CarParams first in step'
  module = ast.parse(source.read_text())
  car = next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name == 'Car')
  later = [write for node in car.body if isinstance(node, ast.FunctionDef) and node.name != '__init__'
           for write in _cp_writes(node)]
  assert later == [], f'CarParams written outside Car.__init__: {later}'


def test_selfdrived_freezes_only_the_carparams_it_reads():
  init = _method(OPENPILOT / 'selfdrive' / 'selfdrived' / 'selfdrived.py', 'SelfdriveD', '__init__')
  branch = next(node for node in init.body if isinstance(node, ast.If) and ast.unparse(node.test) == 'CP is None')
  assert 'freeze_car_params(self.CP)' in [ast.unparse(node) for node in branch.body]  # a reader of its own bytes
  assert 'freeze_car_params' not in ast.unparse(ast.Module(body=branch.orelse, type_ignores=[]))  # a caller's CP may be a builder
