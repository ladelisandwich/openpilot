"""starpilot/aol/preload.py: MODULES holds the target of every function-local import in card, selfdrived, controlsd and
the AOL modules (a first use mid-drive stalls the 100 Hz loop: 39.5 ms at the first CANCEL of 40--48), importing them
starts nothing, and every STATIC predicate is a function preload.install() can wrap."""
import ast
import importlib
import os
import subprocess
import sys
from pathlib import Path

from openpilot.starpilot.aol import preload

ROOT = Path(__file__).parents[5]  # the checkout: openpilot/ and opendbc_repo/ below it
SCANNED = ('openpilot/selfdrive/car/card.py', 'openpilot/selfdrive/selfdrived/selfdrived.py',
           'openpilot/selfdrive/controls/controlsd.py', 'openpilot/starpilot/nostalgia.py', 'openpilot/starpilot/aol/*.py',
           'openpilot/starpilot/car/*/aol.py', 'opendbc_repo/opendbc/car/*/*aol*.py')


def function_local_imports(path: Path):
  """(module, name or None) of every import statement inside a function or lambda."""
  found = []

  def visit(node, inside):
    for child in ast.iter_child_nodes(node):
      if inside and isinstance(child, ast.Import):
        found.extend((alias.name, None) for alias in child.names)
      elif inside and isinstance(child, ast.ImportFrom):
        assert child.level == 0 and child.module, f'{path}:{child.lineno}: relative import'
        found.extend((child.module, alias.name) for alias in child.names)
      visit(child, inside or isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)))
  visit(ast.parse(path.read_text(), str(path)), False)
  return found


def scanned_targets() -> set[str]:
  targets = set()
  for pattern in SCANNED:
    for path in sorted(ROOT.glob(pattern)):
      for module, name in function_local_imports(path):
        targets.add(module)
        if name is not None:  # `from package import submodule` imports a module too
          owner = importlib.import_module(module)
          attribute = getattr(owner, name, None)
          if attribute is None or type(attribute).__name__ == 'module':
            try:
              importlib.import_module(f'{module}.{name}')
              targets.add(f'{module}.{name}')
            except ImportError:
              pass
  return targets


def test_every_function_local_import_target_is_preloaded():
  targets = scanned_targets()
  assert len(targets) > 100  # the scan found the files
  missing = sorted(targets - set(preload.MODULES))
  assert missing == [], f'add to starpilot/aol/preload.py MODULES: {missing}'
  assert list(preload.MODULES) == sorted(set(preload.MODULES))


def test_static_predicates_resolve_to_their_own_functions():
  for module_name, name in preload.STATIC:
    function = getattr(importlib.import_module(module_name), name)
    function = getattr(function, 'frozen_memo_of', function)
    assert callable(function) and function.__module__ == module_name and function.__qualname__ == name, (module_name, name)
  assert len(set(preload.STATIC)) == len(preload.STATIC)


def test_preloading_starts_nothing_and_fails_nothing():
  code = '\n'.join((
    'import threading, sys',
    'import openpilot.selfdrive.car.card, openpilot.selfdrive.selfdrived.selfdrived, openpilot.selfdrive.controls.controlsd',
    'from openpilot.starpilot.aol import preload',
    'threads = threading.active_count()',
    'failed = preload.preload()',
    'missing = [name for name in preload.MODULES if name not in sys.modules]',
    'assert failed == [] and missing == [], (failed, missing)',
    'assert threading.active_count() == threads, threading.enumerate()',
    'print("ok")',
  ))
  env = dict(os.environ, OPENPILOT_PREFIX=f'test_preload_{os.getpid()}')
  result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, env=env, timeout=120)
  assert result.returncode == 0 and result.stdout.strip().endswith('ok'), result.stderr[-3000:]


def test_install_points_the_loaded_aliases_at_the_wrappers():
  from openpilot.selfdrive.car import card
  from openpilot.starpilot.car.mazda import stock_intent
  preload.install()
  assert hasattr(card.qualified_mazda_aol, 'frozen_memo_of') and hasattr(stock_intent.qualified, 'frozen_memo_of')
  assert card.qualified_mazda_aol is importlib.import_module('opendbc.car.mazda.stock_aol').qualified
  assert preload.install() == 0  # once per process
