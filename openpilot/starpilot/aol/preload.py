"""Process start for card, selfdrived and controlsd: no first-use import mid-drive, and the CarParams predicates once.

preload() imports the target of every function-local import in card, selfdrived, controlsd, starpilot/aol,
starpilot/car/*/aol.py, starpilot/nostalgia.py and opendbc/car/*/*aol*.py (tests/test_preload.py re-derives the list
from the sources). Otherwise the first use stalls the 100 Hz loop mid-drive: selfdrived's first CANCEL of a drive
imported a Hyundai module through a cancel predicate evaluated for every brand (39.5 ms on the device at 40--48
19:37:57.969, where it ended in a Controls Mismatch) and card's first control step imports FLM (a 43 ms frame replaying
41--0). Cost at process start, while the process waits for CAN or CarParams anyway: about 0.15 s and a few MB on x86.

install() replaces each STATIC predicate, once per process, by frozen_params.memo of it: in its own module and in every
loaded openpilot/opendbc module that imported it by name. card and selfdrived evaluate these 40-60 times a frame through
pycapnp attribute access, although the CarParams they ask about cannot change during a drive. The wrappers only serve
the CarParams the process froze (opendbc/car/frozen_params.py: card's at its first step, selfdrived's reader through
freeze()); any other CarParams still runs the original function.
"""
import importlib
import sys

from opendbc.car import frozen_params
from openpilot.common.swaglog import cloudlog

MODULES = (
  'math', 'opendbc.can.parser', 'opendbc.car', 'opendbc.car.chrysler.aol_contract', 'opendbc.car.ford.aol',
  'opendbc.car.ford.values', 'opendbc.car.gm.aol', 'opendbc.car.gm.cancel_remap',
  'opendbc.car.gm.steering_authority', 'opendbc.car.gm.values', 'opendbc.car.honda.accord_mvl_stock',
  'opendbc.car.honda.stock_aol', 'opendbc.car.honda.values', 'opendbc.car.hyundai.blended_longitudinal',
  'opendbc.car.hyundai.blended_stock_aol', 'opendbc.car.hyundai.canfd_angle_aol',
  'opendbc.car.hyundai.canfd_stock_aol', 'opendbc.car.hyundai.classic_long_aol',
  'opendbc.car.hyundai.classic_scc_aol', 'opendbc.car.hyundai.ecu_startup', 'opendbc.car.hyundai.ev6_aol',
  'opendbc.car.hyundai.ev6_startup', 'opendbc.car.hyundai.ev9_long_aol', 'opendbc.car.hyundai.g90_startup',
  'opendbc.car.hyundai.generic_hda2_startup', 'opendbc.car.hyundai.gv70_startup',
  'opendbc.car.hyundai.ioniq5pe_startup', 'opendbc.car.hyundai.left_paddle', 'opendbc.car.hyundai.legacy_long_aol',
  'opendbc.car.hyundai.pe_long_aol', 'opendbc.car.hyundai.torque_ev_startup', 'opendbc.car.hyundai.values',
  'opendbc.car.mazda.stock_aol', 'opendbc.car.rivian.stock_aol', 'opendbc.car.steering_projection',
  'opendbc.car.structs', 'opendbc.car.subaru.stock_aol', 'opendbc.car.tesla.preap.pedal_profile',
  'opendbc.car.toyota', 'opendbc.car.toyota.advert_filter', 'opendbc.car.toyota.angle_control',
  'opendbc.car.toyota.dsu_bypass', 'opendbc.car.toyota.interface', 'opendbc.car.toyota.pedal',
  'opendbc.car.toyota.pedal_composite', 'opendbc.car.toyota.prius_longitudinal', 'opendbc.car.toyota.radar_filter',
  'opendbc.car.toyota.rav4h_filter', 'opendbc.car.toyota.stock_aol', 'opendbc.car.volkswagen.long_aol',
  'opendbc.car.volkswagen.pq_aol', 'openpilot.cereal', 'openpilot.cereal.messaging',
  'openpilot.selfdrive.selfdrived.events', 'openpilot.selfdrive.selfdrived.state', 'openpilot.starpilot.aol',
  'openpilot.starpilot.aol.defaults', 'openpilot.starpilot.aol.dm', 'openpilot.starpilot.aol.intent',
  'openpilot.starpilot.aol.panda_faults', 'openpilot.starpilot.aol.reverse_intent',
  'openpilot.starpilot.aol.runtime', 'openpilot.starpilot.aol.seatbelt',
  'openpilot.starpilot.aol.temporary_steering', 'openpilot.starpilot.aol.transport_pause',
  'openpilot.starpilot.aol.vehicle', 'openpilot.starpilot.aol.wire',
  'openpilot.starpilot.audio.availability_warning', 'openpilot.starpilot.audio.blindspot_alert',
  'openpilot.starpilot.audio.departure_alert', 'openpilot.starpilot.car.chrysler.aol',
  'openpilot.starpilot.car.events', 'openpilot.starpilot.car.ford.aol', 'openpilot.starpilot.car.ford.command_pause',
  'openpilot.starpilot.car.ford.gas_override', 'openpilot.starpilot.car.ford.longitudinal_preferences',
  'openpilot.starpilot.car.ford.physical_pause', 'openpilot.starpilot.car.ford.reverse_intent',
  'openpilot.starpilot.car.gm.aol', 'openpilot.starpilot.car.gm.radar_recovery', 'openpilot.starpilot.car.honda.aol',
  'openpilot.starpilot.car.hyundai.aol', 'openpilot.starpilot.car.hyundai.button_migration',
  'openpilot.starpilot.car.hyundai.classic_long_intent', 'openpilot.starpilot.car.hyundai.classic_scc_intent',
  'openpilot.starpilot.car.hyundai.dashboard', 'openpilot.starpilot.car.hyundai.ev6_intent',
  'openpilot.starpilot.car.hyundai.forte_intent', 'openpilot.starpilot.car.hyundai.model_smoothing',
  'openpilot.starpilot.car.hyundai.settings', 'openpilot.starpilot.car.mazda.aol',
  'openpilot.starpilot.car.mazda.dashboard', 'openpilot.starpilot.car.mazda.selfdrive_hooks',
  'openpilot.starpilot.car.nissan.aol', 'openpilot.starpilot.car.subaru.aol',
  'openpilot.starpilot.car.subaru.smoothing', 'openpilot.starpilot.car.subaru.sng_caller',
  'openpilot.starpilot.car.subaru.software_cruise_caller', 'openpilot.starpilot.car.subaru.stop_start_caller',
  'openpilot.starpilot.car.tesla.coop_saturation', 'openpilot.starpilot.car.tesla.pedal_startup',
  'openpilot.starpilot.car.tesla.radar_context', 'openpilot.starpilot.car.tesla.stock_events',
  'openpilot.starpilot.car.toyota.aol', 'openpilot.starpilot.car.toyota.legacy_lateral',
  'openpilot.starpilot.car.toyota.security_key', 'openpilot.starpilot.car.volkswagen.aol',
  'openpilot.starpilot.car.volkswagen.model_smoothing', 'openpilot.starpilot.controllers.wheel_actions',
  'openpilot.starpilot.flm.evidence_hooks', 'openpilot.starpilot.flm.feedback_observation',
  'openpilot.starpilot.flm.feedback_wire', 'openpilot.starpilot.flm.live_trial_store',
  'openpilot.starpilot.flm.manual_coordinates', 'openpilot.starpilot.flm.native_baseline',
  'openpilot.starpilot.flm.offroad_runtime', 'openpilot.starpilot.flm.pid_stages',
  'openpilot.starpilot.lateral.applied_tuning', 'openpilot.starpilot.lateral.controller_selection',
  'openpilot.starpilot.lateral.learning_preferences', 'openpilot.starpilot.lateral.torque_tuning',
  'openpilot.starpilot.nostalgia',
)

# (module, function): each a pure function of the CarParams and hashable flags whose result is immutable (a bool, an
# enum, a tuple or a frozen dataclass), so frozen_params.memo may reuse it for the frozen CarParams. Never a function
# that reads CarState, params, files or time, or returns part of the CarParams (volkswagen stock_aol.safety_config).
STATIC = (
  ('opendbc.car.mazda.stock_aol', 'qualified'),
  ('opendbc.car.mazda.stock_aol', 'ti_re_qualified'),
  ('opendbc.car.mazda.stock_aol', 'stock_qualified'),
  ('openpilot.starpilot.car.mazda.dashboard', 'capable'),
  ('openpilot.starpilot.aol.transport_pause_session', 'cp_identity'),
  ('openpilot.starpilot.aol.transport_pause', 'stock_lateral_user_event'),
  ('openpilot.starpilot.aol.vehicle', 'native_admission_key'),
  ('openpilot.starpilot.aol.vehicle', 'policy_for'),
  ('openpilot.starpilot.controllers.wheel_actions', 'eligible'),
  ('openpilot.starpilot.conditional_mode.manual', 'ioniq6_media_eligible'),
  ('opendbc.car.ford.aol', 'qualified'),
  ('opendbc.car.honda.stock_aol', 'qualified'),
  ('opendbc.car.rivian.stock_aol', 'qualified'),
  ('opendbc.car.subaru.stock_aol', 'qualified'),
  ('opendbc.car.subaru.software_cruise', 'selected'),
  ('opendbc.car.subaru.software_cruise', 'eligible'),
  ('opendbc.car.tesla.preap.aol', 'qualified'),
  ('openpilot.starpilot.car.nissan.aol', 'qualified'),
  ('opendbc.car.gm.aol', 'qualified_gm'),
  ('opendbc.car.gm.cancel_remap', 'enabled'),
  ('opendbc.car.gm.cancel_remap', 'supported'),
  ('opendbc.car.gm.values', 'is_volt_ascm_longitudinal'),
  ('openpilot.starpilot.car.gm.aol', 'sdgm_alpha_lateral_owner'),
  ('openpilot.starpilot.car.gm.aol', 'stock_ascm_independent_lateral'),
  ('opendbc.car.hyundai.canfd_angle_aol', 'qualified'),
  ('opendbc.car.hyundai.canfd_stock_aol', 'qualified'),
  ('opendbc.car.hyundai.pe_long_aol', 'qualified'),
  ('opendbc.car.hyundai.ev9_long_aol', 'qualified'),
  ('openpilot.starpilot.car.hyundai.aol', 'qualified_ioniq6'),
  ('openpilot.starpilot.car.hyundai.aol', 'source_deadline_supported'),
  ('openpilot.starpilot.car.hyundai.aol', '_ioniq6_hda2_base'),
  ('openpilot.starpilot.car.hyundai.aol', '_stock_ioniq6'),
  ('opendbc.car.toyota.legacy_advert_filter', 'configured'),
  ('opendbc.car.toyota.dsu_bypass', 'configured'),
  ('opendbc.car.toyota.rav4h_filter', 'configured'),
  ('opendbc.car.toyota.legacy_sdsu', 'configured'),
  ('openpilot.starpilot.car.toyota.aol', 'qualified'),
  ('openpilot.starpilot.car.volkswagen.aol', 'qualified'),
  ('opendbc.car.volkswagen.long_aol', 'qualified'),
  ('opendbc.car.volkswagen.stock_aol', '_qualified'),
  ('opendbc.car.volkswagen.stock_aol', 'qualified'),
  ('opendbc.car.volkswagen.pq_aol', 'qualified'),
  ('opendbc.car.volkswagen.meb_modes', 'qualified'),
  ('opendbc.car.volkswagen.meb_modes', 'supported'),
)

_installed: dict[str, object] = {}  # 'module.function' -> its memo wrapper


def preload() -> list[str]:
  """Import MODULES. One that fails is left to fail where it is used, as before; returns their names."""
  failed = []
  for name in MODULES:
    try:
      importlib.import_module(name)
    except Exception:
      failed.append(name)
  if failed:
    cloudlog.warning(f'aol preload: import failed for {failed}')
  return failed


def freeze(cp) -> None:
  """Register the process's CarParams after its last write and memoize the STATIC predicates for it."""
  frozen_params.freeze(cp)
  install()


def _test_module(name: str) -> bool:
  parts = name.split('.')
  return 'tests' in parts or parts[-1].startswith('test_')


def install() -> int:
  """Wrap every STATIC predicate once per process and point the loaded modules' aliases at the wrapper.

  A name that does not hold the module's own function (a test's patch, say) is left alone and tried again on the next
  call. Test modules keep the originals, so a test can compare against them. Returns how many this call wrapped."""
  replaced = {}
  for module_name, name in STATIC:
    key = f'{module_name}.{name}'
    if key in _installed:
      continue
    try:
      module = importlib.import_module(module_name)
    except Exception:
      continue
    function = getattr(module, name, None)
    if (not callable(function) or getattr(function, '__module__', None) != module_name or
        getattr(function, '__qualname__', None) != name or hasattr(function, 'frozen_memo_of')):
      continue
    wrapper = _installed[key] = frozen_params.memo(function)
    setattr(module, name, wrapper)
    replaced[id(function)] = (function, wrapper)
  if replaced:
    for module_name, module in list(sys.modules.items()):
      if module is None or not module_name.startswith(('openpilot.', 'opendbc.')) or _test_module(module_name):
        continue
      namespace = getattr(module, '__dict__', None)
      if not isinstance(namespace, dict):
        continue
      for alias, value in list(namespace.items()):
        hit = replaced.get(id(value))
        if hit is not None and hit[0] is value:
          namespace[alias] = hit[1]
  return len(replaced)
