#!/usr/bin/env python3
"""Which checks does this change need? The Mazda fork's verification, made mechanical.

  python3 openpilot/tools/mazda/verify.py plan [--base REV] [PATH ...]  which tests and steps a change needs
  python3 openpilot/tools/mazda/verify.py test [--base REV] [--all]      sync to the x86 copy and run them
  python3 openpilot/tools/mazda/verify.py receipt                        refresh prebuilt.json from the index, stage it
  python3 openpilot/tools/mazda/verify.py commit-check                   before `git commit`: receipt, ELF, compiled, map
  python3 openpilot/tools/mazda/verify.py check [--rev REV|--range A..B] the same on committed revisions
  python3 openpilot/tools/mazda/verify.py compiled [--record firmware|pandad] firmware/pandad staleness
  python3 openpilot/tools/mazda/verify.py firmware [--run|--reproduce]   the panda firmware rebuild (dry run by default)
  python3 openpilot/tools/mazda/verify.py pandad                         the pandad rebuild steps (printed only)
  python3 openpilot/tools/mazda/verify.py copy --to DIR                  make an x86 test copy (btrfs reflink)

Everything here runs from a git checkout of the branch with the system python (stdlib only). The tests themselves
run in an x86 copy of the tree (see `copy`), named by --x86 or MAZDA_X86_COPY: this tree's committed libraries are
aarch64 and cannot load on the PC. The map below (RULES, GROUPS) is the source of truth for "which tests"; `check`
fails when a file the fork changed against Dom (DOM_ROOT) matches no rule, so a new fork file must be mapped.
This tool never pushes, never touches the device and never stashes: the receipt is computed from the index, so other
uncommitted edits can stay where they are.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DOM_ROOT = '8d3ae1b5'  # the branch's root commit: Dom (StarPilot 7) unmodified
HERE = 'openpilot/tools/mazda'
KNOWN_FAILURES = ROOT / HERE / 'known_failures.txt'
COMPILED_RECORD = ROOT / HERE / 'compiled_inputs.json'
SHARED_X86_TEMPLATE = 'openpilot-x86'  # the shared, built x86 tree: copied, never written
PYTEST = ('-m', 'pytest', '-q', '-p', 'no:cacheprovider', '-p', 'no:xdist', '-c', 'pyproject.toml', '--rootdir=.',
          '--confcutdir=.')
TEST_PYTHONPATH = '.:opendbc_repo:msgq_repo:rednose_repo'
# what the x86 copy keeps from its own build (the recipe in HANDOFF): never overwritten by a sync
BINARY_RE = re.compile(r'\.(so|so\.[0-9.]+|a|o|bin|signed|elf|pkl|onnx|thneed)$|/pandad$|_generated_code/')


# ---------------------------------------------------------------------------------------------------------------------
# The map: test groups (one pytest process each, so basenames never collide) and rules (changed path -> groups)

@dataclass(frozen=True)
class Group:
  paths: tuple[str, ...]
  args: tuple[str, ...] = ()
  slow: bool = False
  note: str = ''
  command: tuple[tuple[str, ...], ...] = ()  # a non-pytest group: shell-free commands run in the x86 copy


SAFETY_TESTS = 'opendbc_repo/opendbc/safety/tests'
GROUPS: dict[str, Group] = {
  'opendbc-mazda': Group(('opendbc_repo/opendbc/car/mazda/tests',),
                         ('--ignore=opendbc_repo/opendbc/car/mazda/tests/test_native_engagement_callers.py',),
                         note='car port, TI, hybrid, stop-and-go; ~2.5 min in one process, most of it the closed-loop stops'),
  'opendbc-mazda-native': Group(('opendbc_repo/opendbc/car/mazda/tests/test_native_engagement_callers.py',), slow=True,
                                note="Dom's Mazda native-engagement replay; ~90 s"),
  'car-interfaces': Group(('opendbc_repo/opendbc/car/tests/test_car_interfaces.py',), ('-k', 'MAZDA')),
  'car-interfaces-openpilot': Group(('openpilot/selfdrive/car/tests/test_car_interfaces.py',), ('-k', 'MAZDA')),
  'fw-fingerprint': Group(('opendbc_repo/opendbc/car/tests/test_fw_fingerprint.py',),
                          note="the FW queries and whitelists of every brand; two Mazda reds are known (known_failures.txt)"),
  'safety-mazda': Group((f'{SAFETY_TESTS}/test_mazda.py', f'{SAFETY_TESTS}/test_mazda_ti_aol.py',
                         f'{SAFETY_TESTS}/test_mazda_stock_aol.py', f'{SAFETY_TESTS}/test_mazda_engagement_aol.py'),
                        note='libsafety is compiled from the C sources at test time, so header edits are live'),
  'aol-mazda': Group(('openpilot/starpilot/aol/tests',), ('-k', 'mazda or Mazda'),
                     note='the Mazda cases of the 13k-test AOL suite; ~12 s'),
  'conditional-hold': Group(('openpilot/starpilot/conditional_mode/tests', 'openpilot/starpilot/tests/test_ford_recorded_departure.py',
                             'openpilot/starpilot/tests/test_mqb_stopped_lead.py'),
                            note="StarPilot's own suite for the conditional mode's stop hold and its release, every brand"),
  'long-control': Group(('openpilot/starpilot/longitudinal/tests',), slow=True,
                        note="StarPilot's own longitudinal suite, every brand (~1000 tests, ~2 min in one process)"),
  'starpilot-mazda': Group(('openpilot/starpilot/car/mazda/tests', 'openpilot/starpilot/aol/tests/test_full_engagement.py'),
                           note="card's and selfdrived's Mazda hooks and their call sites, flag consistency (C, C++, Python); " +
                                "Dom's every-intent-owner engagement cases, whose ids -k mazda does not select"),
  'card': Group(('openpilot/selfdrive/car/tests/test_init_lifecycle.py',)),
  'cruise': Group(('openpilot/selfdrive/car/tests/test_cruise_speed.py',)),
  'lateral-ti': Group(('openpilot/selfdrive/controls/tests/test_latcontrol_mazda_ti.py',
                       'openpilot/starpilot/lateral/tests/test_steer_limit.py',
                       'openpilot/selfdrive/controls/tests/test_latcontrol.py',
                       'openpilot/selfdrive/controls/tests/test_latcontrol_torque_buffer.py')),
  'starpilot-lateral': Group(('openpilot/starpilot/lateral/tests',),
                             ('--ignore=openpilot/starpilot/lateral/tests/test_gm_geometry_runtime.py',),
                             note='~65 s; test_gm_geometry_runtime needs rednose'),
  'selfdrived': Group(('openpilot/selfdrive/selfdrived/tests',)),
  'modeld': Group(('openpilot/selfdrive/modeld/tests',)),
  'torqued': Group(('openpilot/selfdrive/controls/tests/test_torqued_lat_accel_offset.py',)),
  'params': Group(('openpilot/common/tests/test_params_header_only.py', 'openpilot/common/tests/test_params.py')),
  'ui-mazda': Group(('openpilot/starpilot/ui/tests/test_onroad_mazda_hybrid.py',
                     'openpilot/starpilot/ui/tests/test_mazda_hybrid_mode_display.py',
                     'openpilot/starpilot/ui/tests/test_mazda_toggles.py',
                     'openpilot/starpilot/ui/tests/test_home_excessive_actuation.py',
                     'openpilot/starpilot/ui/tests/test_home_actions.py',
                     'openpilot/selfdrive/ui/tests/test_mazda_lat_smooth.py',
                     'openpilot/selfdrive/ui/tests/test_prime_state.py')),
  'tethering': Group(('openpilot/system/ui/lib/tests/test_tethering_auto.py',
                      'openpilot/system/ui/lib/tests/test_tethering_nat.py')),
  'hardwared': Group(('openpilot/system/hardware/tests',), note="hardwared's helpers, the cpu_freq_state diagnostics"),
  'athena': Group(('openpilot/system/athena/tests', 'openpilot/system/loggerd/tests/test_uploader.py'),
                  note="athenad's reconnect backoff, log forwarding and upload worker; the uploader's refusal backoff; ~20 s"),
  'tools-mazda': Group((f'{HERE}/tests',)),
  'mazda-sim': Group(('openpilot/tools/mazda_sim/tests',), note='the offline simulator; its metadrive/cv2 cases skip without them'),
  'aol-protocol': Group(('openpilot/selfdrive/pandad/tests/test_aol_protocol.cc',), command=(
    ('c++', '-std=c++17', '-I.', '-Iopenpilot', '-Iopendbc_repo', 'openpilot/selfdrive/pandad/tests/test_aol_protocol.cc',
     '-o', '{tmp}/test_aol_protocol'),
    ('{tmp}/test_aol_protocol',)), note="pandad's AOL policy, header-only, built and run on the PC"),
}

FIRMWARE = 'firmware'
PANDAD = 'pandad'
DOM_WIDE = 'needs the device: Dom-wide file with no targeted test'


@dataclass(frozen=True)
class Rule:
  patterns: tuple[str, ...]
  groups: tuple[str, ...] = ()
  rebuild: tuple[str, ...] = ()  # FIRMWARE / PANDAD: the compiled product this source goes into
  note: str = ''


MAZDA_FAST = ('opendbc-mazda', 'car-interfaces', 'car-interfaces-openpilot', 'starpilot-mazda')
RULES: tuple[Rule, ...] = (
  # opendbc: the car port
  Rule(('opendbc_repo/opendbc/car/mazda/values.py',),
       MAZDA_FAST + ('safety-mazda', 'aol-mazda', 'lateral-ti', 'starpilot-lateral', 'ui-mazda'),
       note='the flag enum and constants: every Mazda consumer'),
  Rule(('opendbc_repo/opendbc/car/mazda/stock_aol.py',), MAZDA_FAST + ('aol-mazda',)),
  Rule(('opendbc_repo/opendbc/car/config_cache.py', 'opendbc_repo/opendbc/car/frozen_params.py'), MAZDA_FAST + ('aol-mazda',),
       note="the CarParams card and selfdrived freeze (starpilot/aol/preload.py): every brand's memoized CarParams " +
            'predicates read it; test_frozen_params.py compares them with the unwrapped functions'),
  Rule(('opendbc_repo/opendbc/car/mazda/torque_interceptor.py',), MAZDA_FAST + ('lateral-ti', 'starpilot-lateral', 'card'),
       note='configured() is the one "Mazda with a Torque Interceptor" rule: carcontroller, ti_startup, model_smoothing, ' +
            'mazda_ti_shaping and steer_limit all call it'),
  Rule(('opendbc_repo/opendbc/car/mazda/*.py',), MAZDA_FAST),
  Rule(('opendbc_repo/opendbc/car/mazda/tests/**',), ('opendbc-mazda',)),
  Rule(('opendbc_repo/opendbc/dbc/mazda_*.dbc',), MAZDA_FAST + ('safety-mazda',)),
  Rule(('opendbc_repo/opendbc/can/dbc.py',), ('opendbc-mazda', 'car-interfaces', 'safety-mazda')),
  Rule(('opendbc_repo/opendbc/car/fingerprints.py', 'opendbc_repo/opendbc/car/torque_data/*.toml'),
       ('opendbc-mazda', 'car-interfaces', 'car-interfaces-openpilot')),
  Rule(('opendbc_repo/opendbc/car/mazda/values.py', 'opendbc_repo/opendbc/car/mazda/fingerprints.py',
        'opendbc_repo/opendbc/car/fingerprints.py'), ('fw-fingerprint',), note='FW query config (values.py) and FW versions'),
  # panda safety and firmware
  Rule(('opendbc_repo/opendbc/safety/modes/mazda*.h', 'opendbc_repo/opendbc/safety/ignition.h'),
       ('safety-mazda', 'aol-mazda', 'starpilot-mazda'), rebuild=(FIRMWARE,)),
  Rule(('opendbc_repo/opendbc/safety/tests/common.py', 'opendbc_repo/opendbc/safety/tests/test_mazda*.py'),
       ('safety-mazda',)),
  Rule(('panda/board/obj/**',), note='compiled firmware: `compiled` checks it against its recorded sources'),
  Rule(('panda/board/main.c',), ('starpilot-mazda',), rebuild=(FIRMWARE,)),  # test_flag_consistency
  # pandad
  Rule(('openpilot/starpilot/car/mazda/aol_policy.h',), ('aol-protocol', 'starpilot-mazda'), rebuild=(PANDAD,)),
  Rule(('openpilot/selfdrive/pandad/tests/test_aol_protocol.cc',), ('aol-protocol', 'starpilot-mazda')),
  Rule(('openpilot/selfdrive/pandad/pandad',), note='compiled pandad: `compiled` checks it against its recorded sources'),
  # StarPilot's Mazda modules and the Dom files that call them
  Rule(('openpilot/starpilot/car/mazda/**',), ('starpilot-mazda',)),
  Rule(('openpilot/starpilot/conditional_mode/stop_release.py', 'openpilot/starpilot/car/mazda/stop_release.py'),
       ('starpilot-mazda', 'conditional-hold'), note="plannerd's release of a held stop: every brand goes through owner_for"),
  Rule(('openpilot/starpilot/longitudinal/extension.py',), ('starpilot-mazda', 'opendbc-mazda', 'long-control'),
       note="LongControl's vehicle extension: every brand builds one"),
  Rule(('openpilot/starpilot/car/mazda/hybrid_buttons.py',), ('ui-mazda', 'selfdrived')),
  Rule(('openpilot/starpilot/car/mazda/model_smoothing.py', 'openpilot/starpilot/car/hyundai/model_smoothing.py'),
       ('starpilot-mazda', 'modeld', 'lateral-ti')),
  Rule(('openpilot/starpilot/car/mazda/wipers.py',), ('modeld',)),
  Rule(('openpilot/starpilot/car/mazda/card_hooks.py', 'openpilot/starpilot/car/mazda/low_set_speed.py',
        'openpilot/starpilot/car/mazda/ti_startup.py'), ('card', 'cruise')),
  Rule(('openpilot/starpilot/car/mazda/selfdrive_hooks.py', 'openpilot/starpilot/car/mazda/steer_status.py'), ('selfdrived',)),
  Rule(('openpilot/starpilot/car/mazda/dashboard.py',), ('opendbc-mazda',)),
  Rule(('openpilot/starpilot/car/mazda/aol.py',), ('aol-mazda', 'opendbc-mazda')),
  Rule(('openpilot/starpilot/aol/*.py',), ('aol-mazda', 'starpilot-mazda', 'selfdrived', 'card'),
       note='Dom AOL runtime: run the full openpilot/starpilot/aol/tests once'),
  Rule(('openpilot/selfdrive/car/card.py',), ('card', 'starpilot-mazda', 'aol-mazda')),
  Rule(('openpilot/selfdrive/car/cruise.py',), ('cruise', 'starpilot-mazda')),
  Rule(('openpilot/selfdrive/controls/controlsd.py',), ('lateral-ti', 'starpilot-mazda'),
       note="controlsd's fork hooks are steer_limit (starpilot/lateral/steer_limit.py, test_steer_limit.py in lateral-ti) and " +
            'long_master (starpilot/car/mazda/long_master.py, test_long_master.py in starpilot-mazda)'),
  Rule(('openpilot/selfdrive/controls/lib/latcontrol_torque.py',), ('lateral-ti', 'starpilot-lateral')),
  Rule(('openpilot/selfdrive/controls/tests/test_latcontrol_mazda_ti.py',), ('lateral-ti',)),
  Rule(('openpilot/selfdrive/locationd/torqued.py',), ('torqued', 'starpilot-lateral')),
  Rule(('openpilot/selfdrive/modeld/modeld.py',), ('modeld', 'starpilot-mazda'),
       note="FLM pins modeld.py's source (producer_clock_equivalence; flm/tests/test_upstream_producer_transport.py): the " +
            "fork's wiper-gate edit already makes FLM refuse its original capture (\"unsupported original mixed-producer " +
            'source closure\"); those tests need git, so they cannot run in the x86 copy'),
  Rule(('openpilot/selfdrive/selfdrived/selfdrived.py',), ('selfdrived', 'starpilot-mazda')),
  Rule(('openpilot/starpilot/lateral/**',), ('starpilot-lateral', 'lateral-ti')),  # steer_limit, mazda_ti_shaping (MazdaTiPlant)
  # params, cereal
  Rule(('openpilot/common/params.py', 'openpilot/common/params_keys.h', 'openpilot/common/tests/test_params_header_only.py'),
       ('params', 'starpilot-mazda', 'ui-mazda'),
       note='the x86 libparams in the copy is built from its own header; the device serves the fork keys from <params>/dx ' +
            '(test_params_header_only simulates that)'),
  Rule(('openpilot/cereal/custom.capnp', 'openpilot/cereal/gen/cpp/custom.capnp.*'),
       ('starpilot-mazda', 'opendbc-mazda', 'ui-mazda'), rebuild=(PANDAD,)),
  # UI and network
  Rule(('openpilot/selfdrive/ui/layouts/settings/toggles.py', 'openpilot/selfdrive/ui/layouts/settings/mazda_lat_smooth.py',
        'openpilot/selfdrive/ui/onroad/hud_renderer.py', 'openpilot/selfdrive/ui/lib/prime_state.py',
        'openpilot/selfdrive/ui/tests/test_mazda_lat_smooth.py', 'openpilot/selfdrive/ui/tests/test_prime_state.py',
        'openpilot/starpilot/ui/**', 'openpilot/selfdrive/assets/icons/mazda_*'), ('ui-mazda',)),  # mazda_toggles.py
  Rule(('openpilot/system/ui/lib/tethering_*.py', 'openpilot/system/ui/lib/wifi_manager.py',
        'openpilot/system/ui/widgets/network.py', 'openpilot/system/ui/lib/tests/test_tethering_*.py'),
       ('tethering', 'ui-mazda')),
  # athenad and the uploader: CPU and data while the backend refuses this device (Dom files)
  Rule(('openpilot/system/athena/**', 'openpilot/common/api.py', 'openpilot/system/loggerd/uploader.py'), ('athena',)),
  # hardwared: the cpu_freq_state diagnostics (Dom file)
  Rule(('openpilot/system/hardware/hardwared.py',), ('hardwared',)),
  # the fork's tools and docs
  Rule((f'{HERE}/**',), ('tools-mazda',)),
  Rule(('openpilot/tools/mazda_sim/**',), ('mazda-sim',)),
  # Dom-wide edits with no targeted test
  Rule(('openpilot/common/version.py', 'launch_chffrplus.sh', 'scripts/branch-migration.json'), note=DOM_WIDE),
  Rule(('prebuilt.json',), note='the receipt itself (`receipt`)'),
)

# FLM's steering-compatibility token (starpilot/flm/steering_compatibility.py source_paths, for this car's controllers
# and opendbc/car/mazda/interface.py) hashes these files: an edit to one invalidates saved FLM learning for the car.
# A reminder only (learning is off by default for this car); it maps nothing, so it never hides an unmapped file.
FLM_CLOSURE = ('openpilot/selfdrive/controls/lib/latcontrol*.py', 'openpilot/selfdrive/controls/lib/vehicle_model*.py',
               'openpilot/selfdrive/controls/lib/drive_helpers*.py', 'openpilot/starpilot/lateral/*.py',
               'openpilot/starpilot/lateral/*.json', 'openpilot/starpilot/lateral/*.toml', 'openpilot/starpilot/flm/*.py',
               'openpilot/common/constants.py', 'openpilot/common/filter_simple.py', 'openpilot/common/pid.py',
               'openpilot/common/realtime.py', 'opendbc_repo/opendbc/car/mazda/*.py', 'opendbc_repo/opendbc/car/mazda/*.json',
               'opendbc_repo/opendbc/car/mazda/*.toml', 'opendbc_repo/opendbc/car/__init__.py',
               'opendbc_repo/opendbc/car/interfaces.py', 'opendbc_repo/opendbc/car/lateral.py',
               'opendbc_repo/opendbc/car/structs.py', 'opendbc_repo/opendbc/car/vehicle_model.py',
               'opendbc_repo/opendbc/car/common/*.py', 'opendbc_repo/opendbc/dbc/mazda*.dbc',
               'opendbc_repo/opendbc/dbc/generator/mazda/**', 'opendbc_repo/opendbc/safety/*.h',
               'opendbc_repo/opendbc/safety/modes/mazda*.h')
FLM_NOTE = ("changes FLM's steering-compatibility token (starpilot/flm/steering_compatibility.py): saved FLM learning " +
            'for this car stops matching; moot while learning is off for it (the default)')

# Compiled products and the tracked sources each is built from. `compiled` fails when the sources moved but the
# product did not (a stale build), or the product moved without a record. Taken at the fork's d9d0243c3 (the later
# Python-only cleanup changed none of these files): its
# firmware rebuilds byte for byte from these sources (`firmware --reproduce`); pandad, built on the device, cannot be
# re-derived here and is trusted as HANDOFF records it.
COMPILED: dict[str, dict[str, tuple[str, ...]]] = {
  FIRMWARE: {
    'inputs': ('panda/board/**', 'panda/SConscript', 'opendbc_repo/opendbc/safety/*.h', 'opendbc_repo/opendbc/safety/*.c',
               'opendbc_repo/opendbc/safety/modes/*.h'),
    'exclude': ('panda/board/obj/**',),
    'outputs': ('panda/board/obj/**',),
  },
  PANDAD: {
    'inputs': ('openpilot/selfdrive/pandad/*.cc', 'openpilot/selfdrive/pandad/*.h', 'openpilot/selfdrive/pandad/SConscript',
               'openpilot/starpilot/car/*/aol_policy.h', 'panda/board/can.h', 'panda/board/comms_definitions.h',
               'panda/board/health.h', 'openpilot/cereal/gen/cpp/car.capnp.h', 'openpilot/cereal/gen/cpp/custom.capnp.h',
               'openpilot/cereal/gen/cpp/log.capnp.h'),
    'exclude': (),
    'outputs': ('openpilot/selfdrive/pandad/pandad',),
  },
}


# ---------------------------------------------------------------------------------------------------------------------
# helpers

def glob_regex(pattern: str) -> re.Pattern:
  """`**` crosses directories, `*` and `?` do not."""
  out, i = [], 0
  while i < len(pattern):
    if pattern.startswith('**', i):
      out.append('.*')
      i += 2
    elif pattern[i] == '*':
      out.append('[^/]*')
      i += 1
    elif pattern[i] == '?':
      out.append('[^/]')
      i += 1
    else:
      out.append(re.escape(pattern[i]))
      i += 1
  return re.compile(''.join(out) + r'\Z')


def matches(path: str, patterns) -> bool:
  return any(glob_regex(p).match(path) for p in patterns)


def git(*args: str, root: Path = ROOT, stdin: bytes | None = None, text: bool = True, quiet: bool = False):
  out = subprocess.check_output(['git', '-c', 'core.hooksPath=/dev/null', '-C', str(root), *args], input=stdin,
                                stderr=subprocess.DEVNULL if quiet else None)
  return out.decode() if text else out


def in_git(root: Path = ROOT) -> bool:
  try:
    return git('rev-parse', '--is-inside-work-tree', root=root, quiet=True).strip() == 'true'
  except (subprocess.CalledProcessError, FileNotFoundError):
    return False


def load_manifest(root: Path = ROOT):
  sys.path.insert(0, str(root / 'openpilot/common'))
  try:
    import prebuilt_manifest
  finally:
    sys.path.pop(0)
  return prebuilt_manifest


def group_of_path(path: str) -> list[str]:
  return [name for name, g in GROUPS.items() if any(path == p or path.startswith(p.rstrip('/') + '/') for p in g.paths)]


def is_test_file(path: str) -> bool:
  return bool(re.search(r'(^|/)test_[^/]*\.(py|cc)$', path))


def dom_owned(path: str, root: Path = ROOT) -> bool:
  try:
    git('cat-file', '-e', f'{DOM_ROOT}:{path}', root=root, quiet=True)
    return True
  except subprocess.CalledProcessError:
    return False


# ---------------------------------------------------------------------------------------------------------------------
# plan

@dataclass
class Plan:
  files: list[str]
  groups: dict[str, list[str]] = field(default_factory=dict)  # group -> the files that selected it
  rebuild: dict[str, list[str]] = field(default_factory=dict)
  notes: dict[str, list[str]] = field(default_factory=dict)
  unmapped: list[str] = field(default_factory=list)
  dom_files: list[str] = field(default_factory=list)
  extra_tests: list[str] = field(default_factory=list)  # changed test files no group covers


def make_plan(files, root: Path = ROOT, check_dom: bool = True) -> Plan:
  plan = Plan(sorted(set(files)))
  for path in plan.files:
    hit = False
    for rule in RULES:
      if not matches(path, rule.patterns):
        continue
      hit = True
      for g in rule.groups:
        plan.groups.setdefault(g, []).append(path)
      for r in rule.rebuild:
        plan.rebuild.setdefault(r, []).append(path)
      if rule.note:
        plan.notes.setdefault(rule.note, []).append(path)
    if is_test_file(path):
      owners = group_of_path(path)
      for g in owners:
        plan.groups.setdefault(g, []).append(path)
      if not owners and path.endswith('.py'):
        plan.extra_tests.append(path)
      hit = True
    if matches(path, FLM_CLOSURE):
      plan.notes.setdefault(FLM_NOTE, []).append(path)
    if not hit:
      plan.unmapped.append(path)
    if check_dom and path != 'prebuilt.json' and in_git(root) and dom_owned(path, root):
      plan.dom_files.append(path)
  return plan


def print_plan(plan: Plan, skip_slow: bool = False) -> None:
  print(f'{len(plan.files)} changed file(s)')
  for path in plan.files:
    owners = sorted(g for g, fs in plan.groups.items() if path in fs)
    print(f'  {path}  ->  {", ".join(owners) if owners else "-"}')
  print('\ntest groups:' if plan.groups or plan.extra_tests else '\ntest groups: none')
  for name in sorted(plan.groups):
    g = GROUPS[name]
    flag = ' [slow' + (', skipped]' if skip_slow else ']') if g.slow else ''
    print(f'  {name}{flag}: {" ".join(g.paths + g.args)}' + (f'  ({g.note})' if g.note else ''))
  for path in plan.extra_tests:
    print(f'  (changed test, no group) {path}')
  for target, fs in sorted(plan.rebuild.items()):
    how = ('`verify.py firmware --run`, `verify.py firmware --reproduce`' if target == FIRMWARE else '`verify.py pandad`')
    print(f'\nREBUILD {target} (sources: {", ".join(fs)}): {how}, then `verify.py compiled --record {target}`')
  for note, fs in plan.notes.items():
    print(f'\nnote ({", ".join(fs)}): {note}')
  if plan.dom_files:
    print(f'\nDom files: {", ".join(plan.dom_files)}\n  the groups above cover the Mazda hooks in them; an edit outside the hooks ' +
          "needs Dom's own suite for that file (`./test` from Dom)")
  if plan.unmapped:
    print(f'\nUNMAPPED (no rule in verify.py RULES; add one): {", ".join(plan.unmapped)}')
  print('\nalways, per commit: `verify.py receipt` after staging, then `verify.py commit-check`')


def changed_files(base: str, root: Path = ROOT) -> list[str]:
  tracked = git('diff', '--name-only', '-z', base, root=root).split('\0')
  untracked = git('ls-files', '--others', '--exclude-standard', '-z', root=root).split('\0')
  return sorted({p for p in tracked + untracked if p})


# ---------------------------------------------------------------------------------------------------------------------
# running tests in the x86 copy

def load_known_failures(path: Path = KNOWN_FAILURES) -> list[str]:
  if not path.exists():
    return []
  out = []
  for line in path.read_text().splitlines():
    line = line.split('#', 1)[0].strip()
    if line:
      out.append(line)
  return out


def x86_copy(arg: str | None) -> Path:
  value = arg or os.environ.get('MAZDA_X86_COPY')
  if not value:
    raise SystemExit('no x86 copy: pass --x86 DIR or set MAZDA_X86_COPY (make one with `verify.py copy --to DIR`)')
  copy = Path(value).resolve()
  if copy.name == SHARED_X86_TEMPLATE or copy == ROOT:
    raise SystemExit(f'{copy} is the shared x86 tree or this checkout: tests run in your own copy')
  if not (copy / '.venv/bin/python').exists():
    raise SystemExit(f'{copy} has no .venv/bin/python: not an x86 test copy')
  if (copy / '.git').exists():
    raise SystemExit(f'{copy} has a .git: a test copy must not share a git directory with a checkout')
  return copy


def sync(copy: Path, root: Path = ROOT) -> None:
  """Overlay this checkout's sources (tracked + untracked, not ignored) on the copy, keeping its x86 binaries, and
  remove from the copy the tracked sources this checkout no longer has."""
  files = [p for p in git('ls-files', '-z', root=root).split('\0') + git('ls-files', '--others', '--exclude-standard', '-z',
                                                                       root=root).split('\0')
           if p and not BINARY_RE.search(p) and (root / p).exists()]
  with tempfile.NamedTemporaryFile('wb', delete=False) as listing:
    listing.write(b'\0'.join(p.encode() for p in files))
  try:
    subprocess.check_call(['rsync', '-a', '--from0', f'--files-from={listing.name}', './', f'{copy}/'], cwd=root)
  finally:
    os.unlink(listing.name)
  present = set(files)
  gone = {p for p in git('ls-tree', '-r', '--name-only', '-z', DOM_ROOT, root=root).split('\0') +
          git('ls-tree', '-r', '--name-only', '-z', 'HEAD', root=root).split('\0')
          if p and not BINARY_RE.search(p) and p not in present and not (root / p).exists()}
  for p in sorted(gone):
    target = copy / p
    if target.is_file() or target.is_symlink():
      target.unlink()
      print(f'  removed from the copy: {p}')


def group_command(name: str, known: list[str]) -> list[str]:
  g = GROUPS[name]
  deselect = [f'--deselect={node}' for node in known
              if any(node.split('::', 1)[0] == p or node.startswith(p.rstrip('/') + '/') for p in g.paths)]
  return [*PYTEST, *g.paths, *g.args, *deselect]


def duplicate_basenames(paths, base: Path) -> set[str]:
  names: dict[str, str] = {}
  dups = set()
  for p in paths:
    full = base / p
    files = sorted(full.rglob('test_*.py')) if full.is_dir() else [full]
    for f in files:
      if f.name in names and names[f.name] != str(f):
        dups.add(f.name)
      names[f.name] = str(f)
  return dups


def run_groups(names, extra_tests, copy: Path, dry_run: bool) -> int:
  known = load_known_failures()
  env = dict(os.environ, PYTHONPATH=TEST_PYTHONPATH)
  python = str(copy / '.venv/bin/python')
  results = []
  with tempfile.TemporaryDirectory(prefix='mazda-verify-') as tmp, \
       tempfile.TemporaryDirectory(prefix='mazda-verify-params-') as params, \
       tempfile.TemporaryDirectory(prefix='msgq_mazdaverify-', dir='/dev/shm') as messaging:
    # isolated params and msgq names, as Dom's tools/ci/run_local_tests.py does: other runs on this PC cannot interfere
    env.update(PARAMS_ROOT=params, OPENPILOT_PREFIX=Path(messaging).name.removeprefix('msgq_'))
    jobs = [(name, None) for name in names] + [(f'changed:{p}', [*PYTEST, p]) for p in extra_tests]
    for name, cmd in jobs:
      g = GROUPS.get(name)
      if g is not None and g.command:
        cmds = [[part.replace('{tmp}', tmp) for part in step] for step in g.command]
      else:
        cmds = [[python, *(cmd or group_command(name, known))]]
      print(f'\n=== {name}', flush=True)
      for c in cmds:
        print('  ' + ' '.join(c), flush=True)
      if dry_run:
        continue
      start = time.monotonic()
      rc = 0
      for c in cmds:
        rc = subprocess.call(c, cwd=copy, env=env)
        if rc:
          break
      results.append((name, rc, time.monotonic() - start))
  if dry_run:
    return 0
  print('\n=== summary')
  for name, rc, took in results:
    print(f'  {"PASS" if rc == 0 else f"FAIL ({rc})"}  {name}  {took:.0f} s')
  if known:
    print(f'  ({len(known)} known baseline failures deselected: {KNOWN_FAILURES.relative_to(ROOT)})')
  return 1 if any(rc for _, rc, _ in results) else 0


# ---------------------------------------------------------------------------------------------------------------------
# repo checks: receipt, ELF, compiled products, map coverage

ELF_MACHINES = {183: 'aarch64', 62: 'x86-64', 3: 'x86', 40: 'ARM', 243: 'RISC-V'}


def elf_machine(head: bytes) -> int | None:
  """e_machine of an ELF header, or None when the bytes are not an ELF file."""
  if len(head) < 20 or head[:4] != b'\x7fELF':
    return None
  return int.from_bytes(head[18:20], 'little' if head[5] == 1 else 'big')


def foreign_elves_on_disk(root: Path = ROOT) -> list[str]:
  """`git ls-files -z | xargs -0 file | grep ELF | grep -v aarch64`, without `file`: any tracked ELF not for aarch64."""
  bad = []
  for p in git('ls-files', '-z', root=root).split('\0'):
    full = root / p
    if not p or full.is_symlink() or not full.is_file():
      continue
    with open(full, 'rb') as f:
      machine = elf_machine(f.read(20))
    if machine is not None and machine != 183:
      bad.append(f'{p} ({ELF_MACHINES.get(machine, machine)})')
  return bad


def foreign_elves_in_blobs(spec_paths: list[tuple[str, str]], root: Path = ROOT) -> list[str]:
  """the same check on committed or staged blobs (`REV:path` or `:path`)."""
  bad = []
  for spec, path in spec_paths:
    try:
      head = git('cat-file', 'blob', spec, root=root, text=False, quiet=True)[:20]
    except subprocess.CalledProcessError:
      continue
    machine = elf_machine(head)
    if machine is not None and machine != 183:
      bad.append(f'{path} ({ELF_MACHINES.get(machine, machine)})')
  return bad


def index_entries(root: Path = ROOT) -> list[tuple[str, str, str]]:
  entries = []
  for record in git('ls-files', '--stage', '-z', root=root).split('\0'):
    if not record:
      continue
    meta, path = record.split('\t', 1)
    mode, blob, stage = meta.split()
    if stage != '0' or mode == '160000':
      raise SystemExit(f'index has an unresolved or nested entry: {path}')
    entries.append((path, mode, blob))
  return entries


def revision_entries(rev: str, root: Path = ROOT) -> list[tuple[str, str, str]]:
  entries = []
  for record in git('ls-tree', '-rz', '--full-tree', rev, root=root).split('\0'):
    if record:
      meta, path = record.split('\t', 1)
      mode, _kind, blob = meta.split()
      entries.append((path, mode, blob))
  return entries


def index_receipt(root: Path = ROOT) -> dict:
  """prebuilt.json for what the index holds: what `git commit` will record, whatever else is on disk. Dom's
  prebuilt_manifest.write_receipt hashes the working tree instead, so it is right only on an otherwise clean tree."""
  manifest = load_manifest(root)
  return {'schema_version': 1, 'protected_inventory_sha256': manifest.inventory_digest(index_entries(root))}


def receipt_valid(rev: str, root: Path = ROOT) -> bool:
  manifest = load_manifest(root)
  return manifest.valid_receipt(lambda *a, stdin=None: git(*a, root=root, stdin=stdin), rev)


def compiled_state(entries, target: str) -> tuple[dict[str, str], dict[str, str]]:
  spec = COMPILED[target]
  inputs = {p: b for p, _, b in entries if matches(p, spec['inputs']) and not matches(p, spec['exclude'])}
  outputs = {p: b for p, _, b in entries if matches(p, spec['outputs'])}
  return inputs, outputs


def diff_names(old: dict, new: dict) -> list[str]:
  return sorted(p for p in old.keys() | new.keys() if old.get(p) != new.get(p))


def compiled_problems(entries, record: dict | None = None) -> list[str]:
  record = record if record is not None else (json.loads(COMPILED_RECORD.read_text()) if COMPILED_RECORD.exists() else {})
  problems = []
  for target in COMPILED:
    inputs, outputs = compiled_state(entries, target)
    rec = record.get(target)
    if rec is None:
      problems.append(f'{target}: no record in {COMPILED_RECORD.name}; `verify.py compiled --record {target}`')
      continue
    moved_in, moved_out = diff_names(rec['inputs'], inputs), diff_names(rec['outputs'], outputs)
    if moved_in and not moved_out:
      problems.append(f'{target}: STALE, sources changed since the recorded build, the binary did not: {", ".join(moved_in)}. ' +
                      f'Rebuild (`verify.py {target}`) and `verify.py compiled --record {target}`; if the edit cannot change ' +
                      f'the binary (a comment), `verify.py compiled --record {target} --sources-only`.')
    elif moved_out:
      problems.append(f'{target}: binary changed without a record ({", ".join(moved_out)}'
                      + (f'; sources: {", ".join(moved_in)}' if moved_in else '') +
                      f'). Once it is built from these sources: `verify.py compiled --record {target}`.')
  return problems


def fork_changed(rev: str | None, root: Path = ROOT) -> list[str]:
  """Files the fork changed against Dom, at REV, or in the index when REV is None."""
  args = ['diff', '--cached', '--name-only', '-z', DOM_ROOT] if rev is None else ['diff', '--name-only', '-z', DOM_ROOT, rev]
  return [p for p in git(*args, root=root).split('\0') if p]


def map_problems(files) -> list[str]:
  plan = make_plan(files, check_dom=False)
  return [f'unmapped fork file (add a rule to verify.py RULES): {p}' for p in plan.unmapped]


def report(title: str, problems: list[str]) -> bool:
  print(f'{"ok  " if not problems else "FAIL"} {title}')
  for p in problems:
    print(f'       {p}')
  return not problems


def check_revision(rev: str, full_disk_elf: bool) -> bool:
  entries = revision_entries(rev)
  ok = report(f'{rev}: prebuilt.json receipt valid', [] if receipt_valid(rev) else
              ['prebuilt.json does not match this commit: `verify.py receipt` before committing'])
  changed = [p for p in git('diff-tree', '--no-commit-id', '--name-only', '-r', '-z', '--root', rev).split('\0') if p]
  ok &= report(f'{rev}: no non-aarch64 ELF in the commit', foreign_elves_in_blobs([(f'{rev}:{p}', p) for p in changed]))
  if full_disk_elf:
    ok &= report('working tree: no tracked non-aarch64 ELF', foreign_elves_on_disk())
  record = record_at(rev)
  if not record:
    print(f'skip {rev}: compiled products and test map (no {HERE}/compiled_inputs.json at this revision)')
    return ok
  ok &= report(f'{rev}: compiled products match their recorded sources', compiled_problems(entries, record))
  ok &= report(f'{rev}: every fork file is mapped to tests', map_problems(fork_changed(rev)))
  return ok


def record_at(rev: str) -> dict:
  try:
    return json.loads(git('show', f'{rev}:{HERE}/compiled_inputs.json', quiet=True))
  except subprocess.CalledProcessError:
    return {}


# ---------------------------------------------------------------------------------------------------------------------
# commands

def cmd_plan(args) -> int:
  files = args.paths or changed_files(args.base)
  plan = make_plan(files)
  print_plan(plan)
  return 1 if plan.unmapped and args.strict else 0


def cmd_test(args) -> int:
  copy = x86_copy(args.x86)
  if args.group:
    unknown = set(args.group) - GROUPS.keys()
    if unknown:
      raise SystemExit(f'unknown group(s): {", ".join(sorted(unknown))}; groups: {", ".join(GROUPS)}')
    names, extra = [n for n in GROUPS if n in args.group], []
  elif args.all:
    names = [n for n, g in GROUPS.items() if not (g.slow and args.skip_slow)]
    extra = []
  else:
    plan = make_plan(args.paths or changed_files(args.base))
    print_plan(plan, skip_slow=args.skip_slow)
    names = [n for n in GROUPS if n in plan.groups and not (GROUPS[n].slow and args.skip_slow)]
    extra = plan.extra_tests
    if not names and not extra:
      print('\nnothing to run')
      return 1 if plan.unmapped else 0
  if not args.no_sync and not args.dry_run:
    print(f'\nsyncing sources to {copy}', flush=True)
    sync(copy)
  for name in names:
    dups = duplicate_basenames(GROUPS[name].paths, copy)
    if dups:
      raise SystemExit(f'group {name} would run test files with the same basename in one process: {", ".join(sorted(dups))}')
  return run_groups(names, extra, copy, args.dry_run)


def cmd_receipt(args) -> int:
  if args.check:
    ok = receipt_valid(args.check)
    print(f'{args.check}: receipt {"valid" if ok else "INVALID"}')
    return 0 if ok else 1
  receipt = index_receipt()
  (ROOT / 'prebuilt.json').write_text(json.dumps(receipt, sort_keys=True) + '\n')
  git('add', 'prebuilt.json')
  unstaged = [p for p in git('diff', '--name-only', '-z').split('\0') if p and load_manifest().protected(p)]
  print(f'prebuilt.json written from the index and staged: {receipt["protected_inventory_sha256"]}')
  if unstaged:
    print(f'  not in it (unstaged, so not part of the commit either): {", ".join(unstaged)}')
  return 0


def cmd_commit_check(args) -> int:
  entries = index_entries()
  staged = [p for p in git('diff', '--cached', '--name-only', '-z', '--diff-filter=AM').split('\0') if p]
  try:
    staged_receipt = json.loads(git('show', ':prebuilt.json', quiet=True))
  except (subprocess.CalledProcessError, ValueError):
    staged_receipt = None
  ok = report('staged prebuilt.json matches the index', [] if staged_receipt == index_receipt() else
              ['run `verify.py receipt` (after staging everything that goes into the commit)'])
  ok &= report('no staged non-aarch64 ELF', foreign_elves_in_blobs([(f':{p}', p) for p in staged]))
  record = json.loads(git('show', f':{HERE}/compiled_inputs.json')) if f'{HERE}/compiled_inputs.json' in \
    {p for p, _, _ in entries} else {}
  ok &= report('compiled products match their recorded sources', compiled_problems(entries, record))
  ok &= report('every fork file is mapped to tests', map_problems(fork_changed(None)))
  return 0 if ok else 1


def cmd_check(args) -> int:
  if args.range:
    revs = git('rev-list', '--reverse', args.range).split()
    results = [check_revision(rev, False) for rev in revs]  # every revision, not only up to the first failure
    ok = all(results)
  else:
    rev = git('rev-parse', '--short', args.rev).strip()
    ok = check_revision(rev, full_disk_elf=args.rev == 'HEAD')
  return 0 if ok else 1


def cmd_compiled(args) -> int:
  entries = index_entries()
  record = json.loads(COMPILED_RECORD.read_text()) if COMPILED_RECORD.exists() else {}
  if not args.record:
    return 0 if report('compiled products match their recorded sources (index)', compiled_problems(entries, record)) else 1
  inputs, outputs = compiled_state(entries, args.record)
  old = record.get(args.record, {'inputs': {}, 'outputs': {}})
  if diff_names(old['inputs'], inputs) and not diff_names(old['outputs'], outputs) and not args.sources_only:
    raise SystemExit(f'{args.record}: the sources changed and the binary did not. Rebuild first, or pass --sources-only ' +
                     'when the edit cannot change the binary.')
  record[args.record] = {'inputs': inputs, 'outputs': outputs}
  COMPILED_RECORD.write_text(json.dumps(record, indent=1, sort_keys=True) + '\n')
  git('add', str(COMPILED_RECORD.relative_to(ROOT)))
  print(f'{args.record}: recorded {len(inputs)} sources and {len(outputs)} products (staged {COMPILED_RECORD.name}); ' +
        'now `verify.py receipt`')
  return 0


FIRMWARE_WRAPPER = '.mazda-firmware.SConstruct'


def firmware_steps(venv: Path, jobs: int) -> list[tuple[str, list[str] | None]]:
  return [
    ('opendbc must resolve to this tree (a venv from another worktree compiles that worktree\'s safety headers)',
     [str(venv / 'bin/python'), '-c', 'import opendbc; print(opendbc.__file__)']),
    ('a fresh .sconsign.dblite (a stale one keeps the old gitversion.h)', None),
    (f'build from the repo root through {FIRMWARE_WRAPPER} = SConscript("panda/SConscript"); from panda/ the paths ' +
     'embedded in the binary differ',
     [str(venv / 'bin/scons'), '-f', FIRMWARE_WRAPPER, f'-j{jobs}', 'panda/board/obj']),
  ]


# what the fork's firmware commits hold: the signed app images and the version header. The bootstubs and `version`
# stay as Dom built them (pandad flashes the signed app images), so a rebuild restores them.
FIRMWARE_COMMITTED = ('panda/board/obj/*.bin.signed', 'panda/board/obj/gitversion.h', 'panda/board/obj/cert.h')
FIRMWARE_KEPT_FROM_DOM = ('panda/board/obj/bootstub.*.bin', 'panda/board/obj/version')
FAKE_GIT = """#!/bin/sh
# the two calls panda/SConscript's get_version makes, answered with the pinned version
case "$*" in
  "rev-parse --short=8 HEAD") echo "$MAZDA_FW_SHORT" ;;
  "rev-parse --show-toplevel") echo "$MAZDA_FW_TOPLEVEL" ;;
  *) echo "verify.py fake git: $*" >&2; exit 1 ;;
esac
"""


def build_firmware(root: Path, venv: Path, jobs: int, env: dict) -> int:
  gcc = subprocess.check_output([str(venv / 'bin/arm-none-eabi-gcc'), '-dumpversion'], text=True).strip()
  if gcc != '13.2.1':
    raise SystemExit(f'arm-none-eabi-gcc {gcc}: the committed firmware was built with 13.2.1')
  located = subprocess.check_output([str(venv / 'bin/python'), '-c', 'import opendbc; print(opendbc.__file__)'],
                                    env=env, cwd=root, text=True).strip()
  if not Path(located).resolve().is_relative_to(root):
    raise SystemExit(f'opendbc resolves to {located}, outside {root}')
  for stale in (root / '.sconsign.dblite', root / 'panda/.sconsign.dblite'):
    stale.unlink(missing_ok=True)
  wrapper = root / FIRMWARE_WRAPPER
  if wrapper.exists():
    raise SystemExit(f'{wrapper} exists: remove it first')
  wrapper.write_text("SConscript('panda/SConscript')\n")
  try:
    return subprocess.call([str(venv / 'bin/scons'), '-f', FIRMWARE_WRAPPER, f'-j{jobs}', 'panda/board/obj'], cwd=root, env=env)
  finally:
    wrapper.unlink(missing_ok=True)


def firmware_reproduce(copy: Path, jobs: int, no_sync: bool) -> int:
  """Rebuild the firmware in the x86 copy with the version string pinned to the one committed, and compare every
  committed product byte for byte with the index. Proves the firmware in the commit is built from its sources."""
  header = git('show', ':panda/board/obj/gitversion.h')
  found = re.search(r'"[A-Z]+-([0-9a-f]{8})-', header)
  if not found:
    raise SystemExit(f'no version in the committed gitversion.h: {header!r}')
  dirty = [p for p in git('diff', '--name-only', '-z').split('\0') if p and
           matches(p, COMPILED[FIRMWARE]['inputs']) and not matches(p, COMPILED[FIRMWARE]['exclude'])]
  if dirty and not no_sync:
    raise SystemExit(f'unstaged firmware sources ({", ".join(dirty)}): the copy would build them, the index holds others')
  if not no_sync:
    sync(copy)
  venv = copy / '.venv'
  with tempfile.TemporaryDirectory(prefix='mazda-fw-') as tmp:
    fake = Path(tmp) / 'git'
    fake.write_text(FAKE_GIT)
    fake.chmod(0o755)
    env = dict(os.environ, PATH=f'{tmp}:{venv / "bin"}:{os.environ.get("PATH", "")}', PYTHONPATH=f'{copy}:{copy / "opendbc_repo"}',
               MAZDA_FW_SHORT=found.group(1), MAZDA_FW_TOPLEVEL=str(copy))
    print(f'building the firmware in {copy} with the committed version ({found.group(1)})', flush=True)
    rc = build_firmware(copy, venv, jobs, env)
  if rc:
    return rc
  committed = [p for p, _, _ in index_entries() if matches(p, FIRMWARE_COMMITTED)]
  differ = [p for p in committed if (copy / p).read_bytes() != git('cat-file', 'blob', f':{p}', text=False)]
  ok = report(f'{len(committed)} committed firmware products rebuild byte for byte from the sources', differ)
  return 0 if ok else 1


def cmd_firmware(args) -> int:
  if args.reproduce:
    return firmware_reproduce(x86_copy(args.x86), args.jobs, args.no_sync)
  if args.venv:
    venv = Path(args.venv).resolve()
  elif args.run or args.x86 or os.environ.get('MAZDA_X86_COPY'):
    venv = x86_copy(args.x86) / '.venv'
  else:
    venv = Path('<x86 copy>/.venv')
  root = ROOT
  env = dict(os.environ, PATH=f'{venv / "bin"}:{os.environ.get("PATH", "")}', PYTHONPATH=f'{root}:{root / "opendbc_repo"}')
  print(f'panda firmware rebuild in {root}\n  env: PATH={venv / "bin"}:$PATH PYTHONPATH={env["PYTHONPATH"]}')
  for i, (why, cmd) in enumerate(firmware_steps(venv, args.jobs), 1):
    print(f'  {i}. {why}\n     ' + (' '.join(cmd) if cmd else f'rm -f {root}/.sconsign.dblite {root}/panda/.sconsign.dblite'))
  print(f'  4. restore the bootstubs and version file Dom built (the fork commits only {", ".join(FIRMWARE_COMMITTED)})\n' +
        '  then: verify.py firmware --reproduce (byte-identical rebuild in the x86 copy); verify.py compiled --record ' +
        'firmware; git add panda/board/obj; verify.py receipt; commit; verify.py check\n' +
        '  the version string names the current HEAD (the parent of the commit that will hold the firmware): expected')
  if not args.run:
    print('(dry run: --run builds here; it rewrites the tracked panda/board/obj files)')
    return 0
  kept = [p for p, _, _ in index_entries() if matches(p, FIRMWARE_KEPT_FROM_DOM)]
  if git('diff', '--name-only', '--', *kept).strip():
    raise SystemExit("the bootstubs or version file differ from the index already: restore them first")
  rc = build_firmware(root, venv, args.jobs, env)
  git('checkout', '--', *kept)
  print(f'restored {len(kept)} files the fork keeps from Dom; changed: '
        + (', '.join(p for p in git('diff', '--name-only', '-z', '--', 'panda/board/obj').split('\0') if p) or 'nothing'))
  return rc


def cmd_pandad(args) -> int:
  print("""pandad is compiled and links the AOL policy (openpilot/starpilot/car/mazda/aol_policy.h). This tool only prints
the steps: it never connects to the device.

On the PC (no device): the policy logic itself
  verify.py test openpilot/starpilot/car/mazda/aol_policy.h      # builds and runs pandad/tests/test_aol_protocol.cc
                                                                 # and the flag consistency test

How the committed binary was built (HANDOFF, 2026-11-27), done BY THE OWNER on the device, never in /data/openpilot:
  1. git clone --shared /data/openpilot /data/aolbuild && cd /data/aolbuild && git checkout <commit>
  2. PATH=/usr/local/venv/bin:$PATH scons openpilot/selfdrive/pandad/pandad
  3. check: the pandad symbols match Dom's, and mazda_aol_param disassembles to `param == 0 || param == 0x109`
  4. build and run openpilot/selfdrive/pandad/tests/test_aol_protocol there too
  5. copy the binary into this checkout (openpilot/selfdrive/pandad/pandad)
  (clang 20 and a static libusb on the device: not byte-identical to Dom's laptop build, the symbols match)
An untried alternative with Dom's toolchain: scripts/laptop_device_build.sh (Docker aarch64 cross-build).

Then, here: verify.py compiled --record pandad; verify.py receipt; commit; verify.py check""")
  return 0


def cmd_copy(args) -> int:
  template = Path(args.template).resolve()
  target = Path(args.to).resolve()
  if target.exists():
    raise SystemExit(f'{target} exists')
  if not (template / '.venv/bin/python').exists():
    raise SystemExit(f'{template} is not a built x86 tree')
  cmd = ['cp', '-a', '--reflink=always', str(template), str(target)]
  print(' '.join(cmd))
  subprocess.check_call(cmd)
  (target / '.git').unlink(missing_ok=True)
  print(f'x86 copy ready: export MAZDA_X86_COPY={target}')
  return 0


def main(argv=None) -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  sub = ap.add_subparsers(dest='command', required=True)

  p = sub.add_parser('plan', help='which tests and steps the changed files need')
  p.add_argument('paths', nargs='*', help='paths instead of the git diff')
  p.add_argument('--base', default='HEAD', help='diff the working tree against this revision (default HEAD)')
  p.add_argument('--strict', action='store_true', help='exit 1 when a file has no rule')
  p.set_defaults(func=cmd_plan)

  p = sub.add_parser('test', help='sync to the x86 copy and run the planned groups')
  p.add_argument('paths', nargs='*')
  p.add_argument('--base', default='HEAD')
  p.add_argument('--all', action='store_true', help='every group')
  p.add_argument('--group', action='append', help='run this group (repeatable) instead of the plan')
  p.add_argument('--skip-slow', action='store_true')
  p.add_argument('--x86', help='the x86 copy (default $MAZDA_X86_COPY)')
  p.add_argument('--no-sync', action='store_true')
  p.add_argument('--dry-run', action='store_true')
  p.set_defaults(func=cmd_test)

  p = sub.add_parser('receipt', help='write prebuilt.json from the index and stage it')
  p.add_argument('--check', metavar='REV', help='only check the receipt committed at REV')
  p.set_defaults(func=cmd_receipt)

  p = sub.add_parser('commit-check', help='the staged commit: receipt, ELF, compiled products, map coverage')
  p.set_defaults(func=cmd_commit_check)

  p = sub.add_parser('check', help='the same checks on a committed revision or range')
  p.add_argument('--rev', default='HEAD')
  p.add_argument('--range', help='e.g. 8d3ae1b5..HEAD: every commit in it')
  p.set_defaults(func=cmd_check)

  p = sub.add_parser('compiled', help='compiled products against their recorded sources')
  p.add_argument('--record', choices=sorted(COMPILED))
  p.add_argument('--sources-only', action='store_true', help='record a source edit that cannot change the binary')
  p.set_defaults(func=cmd_compiled)

  p = sub.add_parser('firmware', help='the panda firmware rebuild recipe (dry run unless --run)')
  p.add_argument('--run', action='store_true', help='build in this checkout')
  p.add_argument('--reproduce', action='store_true',
                 help='rebuild in the x86 copy with the committed version string and compare byte for byte')
  p.add_argument('--no-sync', action='store_true', help='with --reproduce: build the copy as it is')
  p.add_argument('--venv', help='venv with scons and arm-none-eabi-gcc 13.2.1 (default: the x86 copy\'s)')
  p.add_argument('--x86')
  p.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2) - 1))
  p.set_defaults(func=cmd_firmware)

  p = sub.add_parser('pandad', help='the pandad rebuild steps (printed only)')
  p.set_defaults(func=cmd_pandad)

  p = sub.add_parser('copy', help='make an x86 test copy (btrfs reflink) without its .git')
  p.add_argument('--to', required=True)
  p.add_argument('--template', default=str(ROOT.parent / SHARED_X86_TEMPLATE))
  p.set_defaults(func=cmd_copy)

  args = ap.parse_args(argv)
  if args.command not in ('pandad',) and not in_git() and args.command != 'firmware':
    raise SystemExit(f'{ROOT} is not a git checkout: run verify.py from the branch checkout, not the x86 copy')
  return args.func(args)


if __name__ == '__main__':
  sys.exit(main())
