"""verify.py: the change -> tests map, the receipt computed from the index, the ELF check, the compiled-product
records. Runs anywhere (stdlib + git); the checks against this branch's own history skip outside a git checkout."""
import json
import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import verify

ROOT = verify.ROOT
IN_GIT = verify.in_git(ROOT)
needs_git = pytest.mark.skipif(not IN_GIT, reason='needs the branch checkout (the x86 copy has no .git)')


def test_group_paths_exist():
  for name, group in verify.GROUPS.items():
    for path in group.paths:
      assert (ROOT / path).exists(), f'{name}: {path}'


def test_rules_name_known_groups_and_products():
  for rule in verify.RULES:
    assert set(rule.groups) <= verify.GROUPS.keys(), rule
    assert set(rule.rebuild) <= verify.COMPILED.keys(), rule


@pytest.mark.parametrize('name', sorted(verify.GROUPS))
def test_no_group_runs_two_files_with_one_basename(name):
  assert not verify.duplicate_basenames(verify.GROUPS[name].paths, ROOT)


def test_every_fork_test_file_is_in_a_group():
  fork_tests = [p.relative_to(ROOT).as_posix() for pattern in ('**/test_*mazda*.py', '**/mazda/tests/test_*.py')
                for p in ROOT.glob(pattern) if 'mazda_sim' not in p.as_posix() and '.venv' not in p.parts]
  fork_tests += ['openpilot/starpilot/lateral/tests/test_steer_limit.py', 'openpilot/system/ui/lib/tests/test_tethering_auto.py',
                 'openpilot/system/ui/lib/tests/test_tethering_nat.py', 'openpilot/selfdrive/ui/tests/test_prime_state.py']
  assert fork_tests
  for path in fork_tests:
    assert verify.group_of_path(path), f'{path} is in no verify.py group'


def test_glob_semantics():
  assert verify.matches('opendbc_repo/opendbc/car/mazda/hybrid.py', ['opendbc_repo/opendbc/car/mazda/*.py'])
  assert not verify.matches('opendbc_repo/opendbc/car/mazda/tests/test_hybrid.py', ['opendbc_repo/opendbc/car/mazda/*.py'])
  assert verify.matches('panda/board/obj/panda.bin.signed', ['panda/board/**'])
  assert verify.matches('openpilot/selfdrive/assets/icons/mazda_mrcc_car.png', ['openpilot/selfdrive/assets/icons/mazda_*'])


@pytest.mark.parametrize('path, groups, rebuild', [
  ('opendbc_repo/opendbc/car/mazda/carcontroller.py', {'opendbc-mazda', 'car-interfaces', 'starpilot-mazda'}, set()),
  ('opendbc_repo/opendbc/car/mazda/values.py', {'opendbc-mazda', 'lateral-ti', 'starpilot-lateral', 'ui-mazda', 'fw-fingerprint'},
   set()),
  ('opendbc_repo/opendbc/safety/modes/mazda.h', {'safety-mazda', 'aol-mazda'}, {'firmware'}),
  ('opendbc_repo/opendbc/safety/ignition.h', {'safety-mazda'}, {'firmware'}),
  ('panda/board/main.c', {'starpilot-mazda'}, {'firmware'}),  # test_flag_consistency parses it
  ('openpilot/starpilot/car/mazda/aol_policy.h', {'aol-protocol', 'starpilot-mazda'}, {'pandad'}),
  ('opendbc_repo/opendbc/car/mazda/torque_interceptor.py', {'opendbc-mazda', 'starpilot-mazda', 'lateral-ti', 'card'}, set()),
  ('openpilot/selfdrive/car/card.py', {'card', 'starpilot-mazda'}, set()),
  ('openpilot/starpilot/car/mazda/card_hooks.py', {'starpilot-mazda', 'card', 'cruise'}, set()),
  ('openpilot/selfdrive/selfdrived/selfdrived.py', {'selfdrived', 'starpilot-mazda'}, set()),
  ('openpilot/starpilot/aol/preload.py', {'aol-mazda', 'starpilot-mazda', 'selfdrived', 'card'}, set()),
  ('openpilot/starpilot/aol/transport_pause.py', {'aol-mazda', 'starpilot-mazda', 'selfdrived', 'card'}, set()),
  ('opendbc_repo/opendbc/car/frozen_params.py', {'opendbc-mazda', 'starpilot-mazda', 'aol-mazda'}, set()),
  ('openpilot/starpilot/car/mazda/selfdrive_hooks.py', {'starpilot-mazda', 'selfdrived'}, set()),
  ('openpilot/selfdrive/car/cruise.py', {'cruise'}, set()),
  ('openpilot/selfdrive/controls/controlsd.py', {'lateral-ti', 'starpilot-mazda'}, set()),
  ('openpilot/selfdrive/controls/lib/latcontrol_torque.py', {'lateral-ti', 'starpilot-lateral'}, set()),
  ('openpilot/starpilot/lateral/mazda_ti_shaping.py', {'lateral-ti', 'starpilot-lateral'}, set()),
  ('openpilot/starpilot/lateral/steer_limit.py', {'lateral-ti', 'starpilot-lateral'}, set()),
  ('openpilot/starpilot/ui/mazda_toggles.py', {'ui-mazda'}, set()),
  ('openpilot/selfdrive/ui/layouts/settings/toggles.py', {'ui-mazda'}, set()),
  ('openpilot/starpilot/ui/tests/test_mazda_toggles.py', {'ui-mazda'}, set()),
  ('openpilot/common/params.py', {'params', 'starpilot-mazda'}, set()),
  ('openpilot/starpilot/car/mazda/tests/test_low_set_speed.py', {'starpilot-mazda'}, set()),
  ('openpilot/system/hardware/hardwared.py', {'hardwared'}, set()),
  ('openpilot/system/athena/athenad.py', {'athena'}, set()),
  ('openpilot/common/api.py', {'athena'}, set()),
  ('openpilot/system/loggerd/uploader.py', {'athena'}, set()),
  ('opendbc_repo/opendbc/safety/tests/test_mazda.py', {'safety-mazda'}, set()),
])
def test_map(path, groups, rebuild):
  plan = verify.make_plan([path], check_dom=False)
  assert groups <= plan.groups.keys(), sorted(plan.groups)
  assert set(plan.rebuild) == rebuild
  assert not plan.unmapped


def test_docs_need_no_car_tests():
  plan = verify.make_plan(['openpilot/tools/mazda/HANDOFF.md'], check_dom=False)
  assert set(plan.groups) == {'tools-mazda'} and not plan.rebuild


def test_flm_token_reminder():
  for path in ('openpilot/starpilot/lateral/mazda_ti_shaping.py', 'opendbc_repo/opendbc/car/mazda/carcontroller.py',
               'opendbc_repo/opendbc/safety/modes/mazda.h', 'openpilot/selfdrive/controls/lib/latcontrol_torque.py'):
    assert verify.FLM_NOTE in verify.make_plan([path], check_dom=False).notes, path
  for path in ('openpilot/starpilot/lateral/tests/test_steer_limit.py', 'openpilot/selfdrive/controls/controlsd.py',
               'openpilot/tools/mazda/HANDOFF.md', 'openpilot/starpilot/car/mazda/card_hooks.py'):
    assert verify.FLM_NOTE not in verify.make_plan([path], check_dom=False).notes, path
  # the reminder maps nothing: a new file it covers is still reported as unmapped
  assert verify.make_plan(['opendbc_repo/opendbc/car/common/new_helper.py'], check_dom=False).unmapped


def test_flm_closure_matches_flm_itself():
  # every file FLM hashes for this car (both controllers) is one the reminder names
  sys.path.insert(0, str(ROOT / 'openpilot/starpilot/flm'))
  try:
    import steering_compatibility
  finally:
    sys.path.pop(0)
  for controller in ('openpilot/selfdrive/controls/lib/latcontrol_torque.py', 'openpilot/starpilot/lateral/generic_torque_policy.py'):
    paths = steering_compatibility.source_paths(ROOT, ROOT / controller, ROOT / 'opendbc_repo/opendbc/car/mazda/interface.py')
    missed = [p.relative_to(ROOT).as_posix() for p in paths if not verify.matches(p.relative_to(ROOT).as_posix(), verify.FLM_CLOSURE)]
    assert not missed, missed


def test_unmapped_and_unowned_test_files_are_reported():
  plan = verify.make_plan(['somewhere/new_module.py', 'somewhere/tests/test_new.py'], check_dom=False)
  assert plan.unmapped == ['somewhere/new_module.py']
  assert plan.extra_tests == ['somewhere/tests/test_new.py']


def test_known_failures_are_inside_groups_and_get_deselected():
  known = verify.load_known_failures()
  for node in known:
    path = node.split('::', 1)[0]
    assert (ROOT / path).exists(), node
    name = node.rsplit('::', 1)[-1].split('[', 1)[0]
    assert f'def {name}(' in (ROOT / path).read_text(), f'{node}: no such test any more'
    assert verify.group_of_path(path), f'{node} is in no group: nothing to deselect it from'
  assert any(arg.startswith('--deselect=') for arg in verify.group_command('selfdrived', known))
  assert any(arg.startswith('--deselect=') for arg in verify.group_command('fw-fingerprint', known))
  assert not any(arg.startswith('--deselect=') for arg in verify.group_command('opendbc-mazda', known))


@pytest.mark.parametrize('machine, foreign', [(183, False), (62, True), (40, True)])
def test_elf_machine(machine, foreign):
  head = b'\x7fELF' + bytes([2, 1]) + b'\0' * 12 + machine.to_bytes(2, 'little')
  assert verify.elf_machine(head) == machine
  assert (verify.elf_machine(head) != 183) == foreign
  assert verify.elf_machine(b'#!/bin/sh\n' + b'\0' * 20) is None


def run(*args, cwd):
  subprocess.check_call(['git', '-c', 'user.name=t', '-c', 'user.email=t@t', *args], cwd=cwd, stdout=subprocess.DEVNULL)


def test_index_receipt_is_what_the_commit_records(tmp_path, monkeypatch):
  """The receipt from the index validates at the commit, with an unrelated unstaged edit still on disk, where Dom's
  disk-hashing write_receipt would have hashed the edit."""
  repo = tmp_path / 'repo'
  (repo / 'openpilot/common').mkdir(parents=True)
  (repo / 'openpilot/common/prebuilt_manifest.py').write_text((ROOT / 'openpilot/common/prebuilt_manifest.py').read_text())
  (repo / 'prebuilt').write_text('')
  (repo / 'a.c').write_text('int a;\n')
  (repo / 'tool.sh').write_text('#!/bin/sh\n')
  (repo / 'tool.sh').chmod(0o755)
  run('init', '-q', cwd=repo)
  run('add', '-A', cwd=repo)
  (repo / 'a.c').write_text('int a; /* unstaged */\n')
  receipt = verify.index_receipt(repo)
  (repo / 'prebuilt.json').write_text(json.dumps(receipt, sort_keys=True) + '\n')
  run('add', 'prebuilt.json', cwd=repo)
  run('commit', '-qm', 'x', cwd=repo)
  assert verify.receipt_valid('HEAD', repo)
  manifest = verify.load_manifest(repo)
  assert manifest.write_receipt(repo) != receipt  # the disk-based receipt includes the unstaged edit
  subprocess.check_call(['git', 'checkout', '-q', '--', 'a.c'], cwd=repo)
  assert manifest.write_receipt(repo) == receipt  # and agrees on a clean tree


def test_compiled_record_flags_stale_and_unrecorded_builds():
  entries = [('panda/board/main.c', '100644', 'a'), ('panda/board/obj/panda.bin.signed', '100644', 'b'),
             ('openpilot/selfdrive/pandad/pandad.cc', '100644', 'c'), ('openpilot/selfdrive/pandad/pandad', '100755', 'd')]
  record = {t: dict(zip(('inputs', 'outputs'), verify.compiled_state(entries, t), strict=True)) for t in verify.COMPILED}
  assert verify.compiled_problems(entries, record) == []
  source_edit = [('panda/board/main.c', '100644', 'a2')] + entries[1:]
  problems = verify.compiled_problems(source_edit, record)
  assert len(problems) == 1 and 'STALE' in problems[0] and 'firmware' in problems[0]
  rebuilt = source_edit[:1] + [('panda/board/obj/panda.bin.signed', '100644', 'b2')] + entries[2:]
  problems = verify.compiled_problems(rebuilt, record)
  assert len(problems) == 1 and 'without a record' in problems[0]
  assert 'pandad: no record' in verify.compiled_problems(entries, {'firmware': record['firmware']})[0]


@needs_git
def test_every_fork_file_is_mapped():
  assert verify.map_problems(verify.fork_changed(None)) == []  # the index: what the next commit holds


@needs_git
def test_compiled_products_match_their_record():
  assert verify.compiled_problems(verify.index_entries()) == []
