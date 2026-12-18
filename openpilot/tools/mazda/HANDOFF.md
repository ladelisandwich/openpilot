# Mazda CX-9 (GEN1 + TI1) work: handoff

State of the work on `mazda-long-ti1-testing` as of 2026-10-27 (evening, PC session), written so a new session,
local or cloud, can continue without the old conversation.


## Where each Mazda behaviour lives, and how to check a change (2026-11-27, branch `sp7-improve-minimal`)

The fork diff against Dom was cut down and the Mazda logic inside Dom's daemons moved behind one named object per
file, so a one-line Mazda change edits a fork module and is checked by that module's tests. Python only: the panda
firmware, pandad and `mazda.h` are unchanged (their dead GEN2/GEN3/RI/no-FSC/no-MRCC branches and the 0x274
ignition rule wait for the next firmware build).

Removed (none of it reachable with safety param 265): the GEN2/GEN3 platforms, fingerprints and DBCs; the radar
interceptor, NoMRCC, NoFSC, ManualTransmission and BlendedACC paths, params and toggles; `radar_session.py`;
`hybrid.ce_status_*`; the unused TI_STEER_* / TI_DISABLE/ENABLE_SPEED / radar-session timing constants; the
regenerated `acados_ocp_long.json` (back to Dom's; only a dev machine's paths differed). Lower Minimum Set Speed
stays: it is live (`low_set_speed.py`).

| Behaviour | Fork module (tests next to it) | Hook in the Dom file |
|---|---|---|
| Set-speed owner, hybrid mode button, TI readiness, inactive keepalive | `starpilot/car/mazda/card_hooks.py` (`test_card_wiring.py`, `test_low_set_speed.py`, `test_card_hooks.py`, `test_ti_startup.py`) | `card.py`: `self.mazda_hooks` (None for other brands), 4 guarded calls |
| TCS-off filter, horn bookmarks, hybrid planner mode, their toggles | `starpilot/car/mazda/selfdrive_hooks.py` (`test_selfdrive_wiring.py`) | `selfdrived.py`: `self.mazda_hooks`, 4 guarded calls |
| Steer-limit classifier | `starpilot/lateral/steer_limit.py` (`starpilot/lateral/tests/test_steer_limit.py`) | `controlsd.py`: `self.steer_limit` (None unless Mazda torque car with the toggle) |
| Speed controller held reset while the hybrid's stock radar drives (2026-12-17) | `starpilot/car/mazda/long_master.py` (`test_long_master.py`) | `controlsd.py`: `self.mazda_long_master` (None unless the hybrid car), one guarded `elif` |
| TI ceiling, speed-shaped plant, error scales (both controllers) | `starpilot/lateral/mazda_ti_shaping.py` `MazdaTiPlant` (`selfdrive/controls/tests/test_latcontrol_mazda_ti.py`) | `latcontrol_torque.py`: `self.mazda_ti`, 3 guarded calls; `generic_torque_policy.py` |
| "Mazda with a Torque Interceptor" | `opendbc/car/mazda/torque_interceptor.py` `configured()` (`test_flag_consistency.py`) | every TI check calls it |
| Toggle rows | `starpilot/ui/mazda_toggles.py` (`starpilot/ui/tests/test_mazda_toggles.py`) | `toggles.py`: one update, visibility, row insert |
| Safety flags in C, C++ and Python | `values.py` `MazdaSafetyFlags`, `stock_aol.TI_RE_SAFETY_PARAM` | `test_flag_consistency.py` parses `mazda.h`, `panda/board/main.c`, `aol_policy.h`, `test_aol_protocol.cc` |

Still in Dom files, by design: `cruise.py` `owner_set_speed` (tested by `test_low_set_speed.py`), modeld's wiper
gate (`wipers.py`), torqued's `ALLOWED_CARS`, `params.py`'s header-only store, `hyundai/model_smoothing.py`'s
redirect, the hotspot changes, `version.py`'s build-metadata fallback, and the removal of Dom's
`scripts/branch-migration.json` with its `launch_chffrplus.sh` hook (that migration would move the device to
Dom's `testing` branch; keep it removed).

Checking a change: `openpilot/tools/mazda/verify.py` (stdlib only; run it from this checkout with the system python).
The tests run in an x86 reflink copy of the tree (`--x86 DIR` or `MAZDA_X86_COPY`; no `.git` in it), because the
committed libraries are aarch64:

```
verify.py copy --to ../x86-<name>          # once: a reflink of ../openpilot-x86 without its .git
verify.py plan [--base REV] [PATH ...]     # changed files -> test groups, rebuilds, notes (default: uncommitted vs HEAD)
verify.py test [--base REV] [PATH ...]     # rsync the sources into the copy (files deleted here go there too), run them
verify.py test --all [--skip-slow]         # every group, one pytest process each (~4 min; --skip-slow drops the
                                           # 95 s opendbc-mazda-native replay)
git add ...; verify.py receipt             # prebuilt.json from the INDEX, staged (other edits may stay on disk)
verify.py commit-check                     # staged receipt, no non-aarch64 ELF, compiled products, every fork file mapped
git commit ...; verify.py check [--range A..B]   # the same on commits
verify.py firmware [--run | --reproduce]   # panda firmware recipe; --reproduce rebuilds in the copy, compares byte for byte
verify.py pandad                           # prints the on-device pandad build steps; never connects to the device
```

- The map is `GROUPS` and `RULES` in verify.py. `check`/`commit-check` fail when a file in `git diff 8d3ae1b5` matches
  no rule, and `tools/mazda/tests/test_mazda_verify.py` fails when a Mazda test file is in no group, so a new fork
  file is mapped when it is added. For a Dom-owned file the groups cover its Mazda hooks; an edit elsewhere in it needs
  Dom's own suite for that file.
- `known_failures.txt` is deselected, so a red group is a new failure: Dom's own reds inside the groups
  (test_jetlink_event_faults 2, test_bookmarks numbered alert 2, flaky) and the two fork-caused FW-query reds below.
- `compiled_inputs.json` holds the git blobs of the panda firmware's and pandad's sources and binaries (recorded at
  d9d0243c3; this cleanup touched none of them). A source edit without a rebuild fails as STALE; after the rebuild,
  `verify.py compiled --record firmware|pandad` (a comment-only edit: `--sources-only`). `firmware --reproduce`
  matches every committed `*.bin.signed`, gitversion.h and cert.h byte for byte at this commit.
- `prebuilt_manifest.py .` (Dom's) hashes the working tree and is right only on an otherwise clean tree, with new
  files already `git add`ed; `verify.py receipt` hashes the index instead.
- Card's and selfdrived's call sites are exercised, not only listed: `test_card_wiring.py` runs Car.step (TI startup,
  inactive keepalive) and a real Car for this configuration through state_update (Lower Minimum Set Speed's
  owner_set_speed, decided before the cruise helper runs) and state_publish (the hybrid button); `test_selfdrive_wiring.py`
  runs selfdrived's own statements around each hook (TCS-off filter, horn bookmarks, the planner mode between
  Conditional Mode and the selfdriveState publish).
- FLM's steering-compatibility token (starpilot/flm/steering_compatibility.py: a hash over latcontrol*, the whole of
  starpilot/lateral/*.py, opendbc's mazda/*.py and the safety headers) changes with this cleanup (mazda_ti_shaping,
  steer_limit's move into starpilot/lateral, latcontrol_torque, generic_torque_policy, the opendbc Mazda files), so
  any saved FLM learning for this car no longer matches. Learning is off by default for this car, so this is moot
  unless it was turned on. The verification graft after it (tests, tools, controlsd's class default) leaves the token
  unchanged (checked). `verify.py plan` prints a note for any change to a file the token hashes.
- Not in any group: `starpilot/aol/tests` in full (about 30 min): 28 failures left, all Dom's own (25 in
  test_panda_inventory.py, 3 in test_pq_preferences.py). Other known Dom reds outside the groups: test_lkas_long_only
  (4), test_publish_cycle_timing (4, a spec'd Mock without `LaC`; Controls has a class-level `steer_limit = None` so
  the fork does not change how it fails), test_camera_speed_gates (2), 64 in starpilot/ui/tests (Ford/IONIQ 6
  developer panels, widget art, network panel, covered camera).
- Fixed by this cleanup: `test_car_interfaces` for the five GEN2/GEN3 platforms (gone), `test_init_lifecycle` Bolt
  (card no longer reads `CI.can_parsers` for other brands), `test_against_torque_driver` after
  `test_late_lateral_inputs.py` (TestMazdaSafety clears the alternative experience),
  `test_fw_fingerprint::test_request_ecus_in_versions` (shiftByWire left the Mazda whitelist).
- Still red, fork-caused, left on purpose: `test_fw_fingerprint::test_fw_request_ecu_whitelist` and
  `test_fw_query_timing` (the port's two extra tester-present FW requests for Mazda; dropping or widening them
  changes what the car is queried for at fingerprinting, which AOL depends on, so that needs a drive).


## The Torque Interceptor dropout warning (2026-12-18)

Built on b9d564bdd after the owner's "push it and add the dropout warning, warn only". Spec `logs/tools/td/SPEC-TD.md`
(T1, T2; T3 left to the owner), two investigations (`logs/tools/td/inv-scan`, `inv-events`) and the device's tune
exports (`~/tune_export_*.tar`: route 00000028 in October, route 00000099 on 11-09;
`logs/tools/td/design/exports_scan.txt`, `route99.txt`). Python only: no panda firmware, pandad, cereal schema or
EventName change (`verify.py compiled`: nothing stale). The Torque Interceptor + radar emulation car only
(`stock_aol.ti_re_qualified`; the warning with `marked_only=True`, as S3): param 0, a TI without radar emulation and
every other brand run what they ran before.

**After the judges** (three, at ffbe26ea1: safety and logic, real-world driving, measurement and evidence;
`logs/tools/td-judge-safety`, `td-judge-realworld`, `td-judge-measure`): no blocker, every requirement accepted, and
each reproduced the evidence in its own copy. Their required fixes are in: a tests-only commit pinning what their
mutation run found unpinned (the banner retired on every step nothing steers inside an episode, the 1 s hold restarted
by each re-trip, the alert's size) and today's chime inside the first 2 s (`logs/tools/td-fix/mutants_fix.txt`: each new
assertion fails with its mutant, every mutant passes the build's own tests); and the corrections in this section (the
driver notes: the speed band, what can still disengage during a dropout, prompts over the banner only after its first
2 s, the TI's power after switch-off; the evidence: 0d--0's boot check, the 3 s rule through a bus-1 silence, the CPU
inside a dropout, the reason for the debounce, the equivalence's warm-up). No code changed after ffbe26ea1. Their
optional ideas are owner decisions below.

**After the final judges** (two, at 5957e4b67: safety and process, and a real-world ride-along of the next drives;
`logs/tools/td-final-safety-1`, `td-final-realworld-1`): both approve, no blocker. Each re-ran the checks, the tests and
the replays in its own copy (4f--6 identical to the millisecond; 42--12, 45--15/16 and two ordinary 12-17 windows
identical to b9d564bdd; what-ifs on 45--13, 4f--7/8 and 50--1 with engagement and axes equal to b9d564bdd at every
step). Their corrections, all to the driver notes, are in this section: the comma screen is off while driving (the
warning is heard, not seen); a lane-keep block shorter than 3 s gives gas, brake and steering back by itself; "hands on"
means steering torque, not resting hands; the slowdown way into the low-speed alarm; the blind-spot alerts in the first
2 s; the cues that wait behind the banner and are dropped; "Steering Resumed" waits behind other alerts; WARNING alerts
show only while engaged; the TI's reset key for a class 1 code; the CPU reference; the 41--6 precedent for the dash bits
in steering-only.

**What the logs showed.**
- The TI drops out with VIOL 0x33 TK_WLOAD (class 2): OFF with the code about 29.3 s, OFF without it 2 s, then RUN:
  31.1-31.9 s in all. 18 on record: 2 in October (route 28), 10 on 11-09 (route 99, 13 min), 6 on 12-11..13 (routes 42,
  45, 47, 4f); none in the other logged drives (rlogs, qlogs and the five tune exports). The TI's own output-stage
  check, not openpilot's command: three of the December trips came with no command at all.
- At highway speed nothing said so: openpilot still steers (the panda reads only the TI's torque byte, `mazda.h`;
  steerFaultTemporary needs LKAS_BLOCK, set while openpilot steers on every frame below 25 mph, on 88/60/36 % of them
  at 25-30/30-35/35-40 mph, 5.3 % at 40-45 and at most 1 % above 45; `td/inv-scan/lkas_block_speed.txt`, latActive
  frames; the real-world judge's sample by selfdrived's axis decision: 77/47/32/7 % from 25 to 45 mph, 0.5 % at 45-55,
  0.1 % above). So the warning holds steadily above about 45 mph. 4f--6 (12-13)
  20:07:16.407-47.706, 31.3 s at 44-60 mph engaged: only a 2 s "Take Control / Turn Exceeds Steering Limit" at 20:07:27.
  47--6 (12-12) about 12:42:36 at 54 mph and route 28 (October, at 53 mph under MRCC): nothing, through lateral-only
  steering with a lane change after the driver's brake. Route 99: eight engaged trips at 47-60 mph, nothing. card only
  wrote the `mazdaTiFault` carlog.
- There steering is reduced, not gone: the EPS keeps applying openpilot's command on the car's own lane-keep channel
  (LKAS_EFFECTIVE about 0.9 of it, as with the TI) and only the TI's share is missing. In 4f--6 the command sat at the
  700 ceiling 15.7 % of the outage, and the curve at 20:07:25-29 needed more than the channel gives (roughly 1.8-1.9
  m/s^2 at 53-59 mph with the hands off, against 2-3 asked: the real-world judge's `sat_lat.py`, from controlsState).
- Wherever LKAS_BLOCK is set (always below about 25 mph, often up to 45, and in rare blocks of about 3 s at highway
  speed: 45--13 06:38:41.8-44.9 at 56 mph, engaged, the TI running) a TI fault makes steerFaultTemporary withdraw
  steering in the same carState and the existing alarm speaks (42--12 12:13:49.265 "TAKE CONTROL IMMEDIATELY / Steering
  Assist Temporarily Unavailable" at 4 mph; the same at 45--13 06:38:41.854 with a dropout injected there, in both
  trees).
- Route 99's TI tripped again 0.14-0.58 s after four of its returns and 1.3-17 s after four others.
- The TI resumes at the stock command and soft-starts its own torque over 0.3-0.6 s: 4f--6 at -248 and route 99's eight
  engaged returns up to -520 in a curve, no jolt, driver torque unchanged.
- Power-up: one OFF frame with 0x12 CAN_TMO, then OFF for 1.0-2.03 s (73 boots) before RUN; 0d--0 (11-25, a device
  reboot at 72 mph) steered 0.39 s before the TI's first RUN.

**What the build does** (one commit each, with its tests):
- **The TI's fault on carState** (T1, `opendbc/car/mazda/carstate.py` `ti_fault`, `_log_ti_fault`). card sets
  `carState.carFaultedNonCritical` ("some ECU is faulted, but car remains controllable": an existing field nothing in
  openpilot reads, written by the honda, subaru, toyota and volkswagen ports, never set on a Mazda before) while
  TI_FEEDBACK shows DISCOVER or OFF, or a VIOL or ERROR code, once the TI has run, or once it has sent 3 s without
  running (`TI_FAULT_STARTUP_NS`, counted in the TI's own frame times). DRIVER_OVER (the driver's override) and
  RAMP_DOWN are not faults. Raw per carState, written only when set; the `mazdaTiFault` carlog follows the same rule (it
  now also logs an ERROR code and a TI that never ran). ti_lkas_allowed, steerFaultTemporary, both commands, the car
  camera's fault and what the panda sees are unchanged. Alone this commit changes nothing anyone reads.
- **The warning** (T2, `starpilot/car/mazda/steer_status.py` `SteeringStatus.ti_warning`, from `MazdaSelfdrive.aol_cues`
  between the camera warning and AolCues). While openpilot steers (selfdrived's axis decision has lateral active,
  engaged or lateral-only) and the carState selfdrived is processing has shown the fault for 0.5 s, with no soft or
  immediate disable event that frame: orange "Steering Reduced / Torque Interceptor Fault: Keep Hands On", warningSoft
  and the dash's steer-required for the first 2 s (Priority.MID), then silent at Priority.LOWER for as long as it lasts,
  so after its first 2 s "Turn Exceeds Steering Limit" (engaged only), driver-monitoring and lane-change prompts show
  over it (in those 2 s it covers a LOW prompt that starts then, and a driver-monitoring prompt already on screen).
  Inside an episode it is re-added every frame steering is active (no new debounce, no new sound) and retired on any
  frame it is not. Once the TI has been back 1 s, steering or not, the episode ends and, if steering, "Steering Resumed"
  follows ("Brake or CANCEL Ends Steering" while the always-on latch is down; it waits behind other alerts like S3's
  cues); a TI back for less than 1 s keeps the episode, and each re-trip restarts that second. A TI that stays off
  sounds once. Never while steering is withdrawn (wherever LKAS_BLOCK is set: the existing alarm speaks). With the car
  camera's fault S3 speaks (steering is refused), and S3's "Steering Resumed" waits behind this warning and is dropped
  while steering is still reduced. aol_cues calls it only when it has something to do (an episode or its debounce open,
  or steering with the flag set) and reads the flag with the carState reader's own getter (`CS._get`, which attribute
  access itself goes through; Dom's `pandad_api_impl` likewise reads every CAN frame through a reader getter,
  `_get_by_field`; attribute access would cost 2.6k instructions more per steering frame, +5.6k against +3.0k in the
  measurement judge's runs). Warn only: it adds and retires an alert; no event, no engagement,
  axis, latch, gas, brake or torque change. The one output to the car is the HUD steer-required bits (CAM_LANEINFO,
  every 0.5 s) for the 2 s of the sound, as S3's warning and steerSaturated set them when engaged; in steering-only at
  speed neither of those shows, so the bits are new there. The EPS ignored such bits inside the 4f--6 dropout, engaged
  (steerSaturated's, 20:07:27.503-29.003): LKAS_EFFECTIVE/LKAS_REQUEST 0.89 before and during, 0.88 after, no LKAS_BLOCK
  frame (`td-judge-safety/hud_eps_check.txt`). In steering-only one logged precedent: 41--6 06:33:14.083-18.730 at
  59-68 mph, not engaged, CAM_LANEINFO carried the bits for about 4.7 s during a selfdrivedLagging alert, LKAS_BLOCK 0
  on all 389 frames through 3 s after (`td-final-realworld-1/hud_latonly.txt`).

**Constants** (each needs a drive before it is changed)

| What | Where | Value |
|---|---|---|
| A TI that has sent this long without running is faulted | `carstate.TI_FAULT_STARTUP_NS` | 3 s |
| The fault while steering this long, then warn | `steer_status.STEER_UNAVAILABLE_NS` (S3's) | 0.5 s |
| Sound, dash steer-required, Priority.MID | `steer_status.STEER_WARNING_SOUND_NS` (S3's) | 2 s |
| The TI back this long: the episode ends, "Steering Resumed" | `steer_status.STEER_ON_AFTER_NS` (S3's) | 1 s |
| The Resumed cue on screen | `steer_status.ON_SECONDS` | 1.5 s |

**Evidence** (tools and outputs in `logs/tools/td/`; base = b9d564bdd in x86-sf, run read-only):
- The real card on the logged CAN (`cardflag/run.sh`, `ti_flag_windows.py`, `compare_td.py`; both trees over 4f--6,
  42--12, 45--15, 45--16 and 0d--0): this build sets the flag on 4f--6 from the carState carrying the 20:07:16.407 TI
  frame (20:07:16.412) to the one before 20:07:47.706's RUN, 42--12 12:13:49.265-12:14:20.974, 45--15 06:40:51.013 to
  the segment's end, 45--16 06:41:22.274-06:41:35.264 (card starts mid-fault in that segment: the 3 s rule counts from
  its first TI frame, 06:41:17.609, in the TI's own frame times, so the 2 s bus-1 silence 06:41:20.219-22.269 counts
  toward it, but the flag cannot change before a frame arrives: set at 22.274, the first carState after the silence,
  4.66 s after that first frame; on the device it ran from 06:40:51). 0d--0 never, but that run is vacuous: route 0d's
  CarParams are not TI_RE-qualified (fingerprintSource fixed, alternativeExperience 0), so card's gate is off there.
  That a normal power-up never flags holds where the gate is on: the safety judge ran the real CarInterface with
  qualified CarParams from the first CAN frame over 7 boots (0d--0 and segment 0 of routes 41, 45, 4f, 50, 51 and 52;
  boot OFF 1.01-1.72 s) and it never flagged (`td-judge-safety/boot_check.txt`); the other two judges' route-carried
  scans of all 334 rlog segments find the flag only at 0d--12's power-down HIN_ERR in P, 42--12, 45--15/16 and 4f--6.
  Card equals the reconstruction (`ti_fault` over the logged bus-1 frames) on all 28,630 carStates; the base never sets
  it; every other output identical, sendcan identical.
- selfdrived (`replays_td.sh`, `sd_replay_td.py` fed this build's recorded card; `replays/`): 4f--6 the warning at
  20:07:16.921 (MID, warningSoft, steer-required), silent at Priority.LOWER from 20:07:18.921, "Take Control / Turn
  Exceeds Steering Limit" 20:07:27.101-29.112 exactly as the base, the warning again to 20:07:48.721, then "Steering
  Resumed" (prompt) to 20:07:50.231; engaged with both axes throughout, as the base. From the reconstruction (`--cf
  ti_flag`) the same alerts. 42--12 (12:13:40-12:14:25) and 45--15/16 (06:40:45-06:41:40): alerts identical to the base
  (12:13:49.265 "TAKE CONTROL IMMEDIATELY / Steering Assist Temporarily Unavailable", 12:13:51.275 "Steering Assist
  Temporarily Unavailable"; 06:41:21.323 "CAN Bus Disconnected" during the TI's reboot, not engaged), no TI text.
- What reaches the car (`hud/run.sh`, 4f--6): each tree's card fed the logged carControl with the HUD visual alert from
  its own selfdrived (as controlsd copies selfdriveState.alertHudVisual; the base's reproduces the logged HUD on every
  frame): this build's carControl differs on 200 frames (steerRequired, the 2 s of the sound) and card sends 4 frames
  differently, all CAM_LANEINFO 0x440 (the steer-required bits, 20:07:16.980-18.481); both steering commands and every
  other frame identical.
- Equivalence (`equiv_td.sh`: `bench_td.py` record and `compare_td.py`, whole segments, AOL on, all 113 AOL-era rlogs;
  `equiv/compare.txt`): card differs only in carState.carFaultedNonCritical and only in the four fault windows above,
  sendcan identical on every segment; selfdrived (both trees fed the same flagged carStates) 0 differing frames on every
  segment but 4f--6, where only selfdriveState's alert fields differ (20:07:16.926-27.096 and 29.117-50.226). 4f--15 and
  50--18 have no carParams: not replayable on either tree (their TI frames would set no flag). Each segment replays
  fresh (card's `ti_seen_run` and `ti_first_ns` start over) and its first 300 frames are warm-up, not compared; the
  carry across segments (45--15 into 45--16) is covered by the two-segment 45 replay above and the judges' route-carried
  scans.
- CPU (`cpu/`): `aol_cues_instr_td.py` (aol_cues per frame, each tree, minimum of 3): +3.15k instructions per call
  engaged and steering (64.1k -> 67.2k), +3.09k lateral-only, +0.2-0.4k not steering, +19.5k in aol_cues on a frame
  inside a dropout (the spec aimed at 3k, 0.08 % of a 4.0 M selfdrived frame; the call without its guard costs
  +6.4-6.9k, the guard with attribute access +5.6k; `aol_cues_instr_summary.txt`, the measurement judge's
  `td-judge-measure/cpu/aol_cues_variants_summary.txt`). The whole frame inside 4f--6's dropout (the measurement judge,
  frames 2200-4200, `instr_dropout_summary.txt`): selfdrived +38.0k instructions (+0.93 %, A/A +0.11 %), card +5.9k
  (+0.11 %, A/A +0.10 %), for the ~31 s of a dropout. `instr.sh` (instructions per step, 2000 frames, 2 reps, minimum;
  "A/A" is x86-sf against itself): card AOL on +0.03..+0.16 % (A/A -0.07..+0.31 %), selfdrived on +0.04..+0.29 % (A/A
  -0.16..+0.29 %), AOL off within the same scatter (`instr_summary.txt`). `rank_td.sh` (time per frame, pinned, 3 reps,
  minimum): card 744 / 746 / 744 us (base / A/A / this build) on 45--8, 745 / 750 / 749 on 4f--3, 773 / 777 / 776 on
  41--6 (lateral-only); selfdrived 582 / 583 / 583, 579 / 583 / 580, 634 / 623 / 633: inside the A/A spread
  (`rank_summary.txt`).
- Tests: 7 new cases in test_ti_fault_log.py, 14 in test_steer_status.py and 1 in test_selfdrive_wiring.py fail with
  b9d564bdd's carstate.py, steer_status.py and selfdrive_hooks.py while the 35 earlier cases of those files pass
  (`negative_control.txt`); each code commit alone passes its planned groups (`per_commit_tests.sh`,
  `per_commit/summary.txt`); at the head the planned groups (car-interfaces, car-interfaces-openpilot, opendbc-mazda,
  selfdrived, starpilot-mazda, tools-mazda), `verify.py check --range b9d564bdd..HEAD`, the ELF check and
  `verify.py compiled` (`final_checks.txt`). After the judges, test_steer_status.py also pins the retirement while
  nothing steers, both short returns in one episode, AlertSize.mid and a brake or engagement inside the first 2 s; each
  fails with its mutant (`td-fix/mutants_fix.txt`).
- The debounce's reason, corrected: the spec's "a 19 ms flash at 42--12 without one" came from the investigator's
  carControl.latActive gate, one frame late. With selfdrived's axis decision (the built gate) nothing logged would flash
  without it, 42--12 included (lateral was already inactive on its first flagged carState), so the 0.5 s is insurance.
  The 3 s startup rule keeps 0d--0's reboot at 72 mph from flagging at all; without it, 0.379 s of flag while steering
  (a near miss for the debounce; the measurement judge's `fp_scan.txt`). Over all rlogs the build's own code gives one
  episode, 4f--6, and no false positive (334 segments, 884,193 steering frames).

**Deviations from the owner's ask.** LOWER after its 2 s sound (MID would have hidden 4f--6's only alert, the
steerSaturated the driver acted on 0.17 s later, and driver-monitoring and lane-change prompts for 31 s); "Steering
Reduced" instead of "Take the Wheel" (the car's own channel steers wherever it shows); held 1 s after the TI's return
(route 99's re-trips); lateral-only gets the same warning and sound; nothing new where LKAS_BLOCK is set (the existing
alarm, engaged with no steering torque in the last 1.5 s the soft disable that ends gas, brake and steering; mostly at
low speed, rarely at highway speed; unchanged); no clean-return ramp; not with Always On Lateral off; carried on
carState.carFaultedNonCritical (a test fails if anything else starts reading it); the carlog also logs ERROR and a TI
that never ran. The flag is read with pycapnp's `_get`, which the safety fix build declined for controlsd's carOutput
read (known gaps there): here it is the alert path, and Dom's own CAN conversion does the same.

**Owner decisions** (not built):
- The TI's hardware: 18 TK_WLOAD trips, in bursts; reseat its connectors; if it recurs, MoreTorque support with route
  99's export and 4f--6's rlog (`tools/mazda/ti_fault_dump.py`). A class 1 code needs a power cycle or the TI's reset
  key.
- LKAS_BLOCK during a TI fault (pre-existing, not only at low speed): every LKAS_BLOCK frame is then steerFaultTemporary
  (`carstate.py`), and engaged with no steering torque from the driver in the last 1.5 s that is steerTempUnavailable's
  soft disable (`car_events.py`), which on this AOL car suspends gas, brake and steering while the block lasts and
  disengages once it has lasted 3 s (`state.py` SOFT_DISABLE_TIME). A shorter block gives them back by itself, still
  engaged, while "TAKE CONTROL IMMEDIATELY" stays on screen about 2 s more (the final judges' 45--13 what-if with a 0.5
  s block: stopped 06:38:41.854, all back 42.354 with no driver input, text to 43.863; identical in b9d564bdd). 42--12
  at 4 mph (12:13:49.265-50.755); 45--13 at 56 mph with a dropout injected over the logged 3.07 s block: "TAKE CONTROL
  IMMEDIATELY" 06:38:41.854, critical 44.364, disengaged 45.864, identical in b9d564bdd. Steering torque means the TI's
  reading above 6 (`values.py` TI_STEER_THRESHOLD; resting hands read 3-4): with such an input in the last 1.5 s it is
  the softer steerTempUnavailableSilent (gas and brake kept, no disengage; the 50--1 what-if 07:41:58.815), and a driver
  already steering when the block starts gets no alert while still steering. The usual way into it is slowing down
  during the ~31 s outage (traffic, an exit): the 4f--7/8 what-if, a dropout at 65 mph, then at 20:08:51.453 (27.7 mph,
  no driver torque for 8.9 s, about 9 s before the logged stop) "TAKE CONTROL IMMEDIATELY" ended gas and brake while the
  car was slowing for the stop, disengaged 20:08:55.463; identical in b9d564bdd. Keep it, or warn there too (a separate
  build: steerTempUnavailable's path).
- The comma screen: TurnOffCommaScreen is 1 on the device (initData of routes 45, 4f, 50, 51, 52), and the screen wakes
  by itself only for critical alerts (`selfdrive/ui/ui_state.py`, the auto_screen_off line; 10 s onroad timeout). It was
  on for 3.7 % of the logged steering time, after taps. So this warning, like S3's and "Turn Exceeds Steering Limit",
  reaches the driver as 2 s of warningSoft (soundd plays it whatever the screen does) and the dash's steer-required; the
  banner only after a tap (it stays up the whole outage); "Steering Resumed" as a beep. Options: wake the screen for the
  2 s sound phase of `mazdaTiDropout/warning` and `mazdaSteerUnavailable/warning` (ui_state treats them like critical:
  clear `_screen_off`, reset the interaction timeout; gated by alert type; a test in
  `selfdrive/ui/tests/test_display_preferences.py`), or the owner turns Turn Off Comma Screen off.
- With the screen dark, a TI that stays off (class 1) sounds once and its later re-shows are silent and unseen. A sound
  at each new engagement inside an episode (SPEC-TD Appendix C, declined in the design) is a tunable for this owner.
- The car camera's fault and a TI fault together: S3's latch-down hint ("Brake or CANCEL Ends Steering" after the
  camera's Resumed) waits behind the banner and is dropped; it shows only with the TI's own Resumed (the 50--1
  what-if: b9d564bdd's at 07:42:01.756, the banner instead here). Option: LATCH_DOWN_TEXT as the banner's second line
  while the latch is down.
- T3, the clean TI return: after a fault only (never after DRIVER_OVER or RAMP_DOWN), restart the TI channel from 0 at
  10 counts per frame up to the stock command, TiCeilingGuard unchanged, its own commit with a test of a return at 700.
  Not built: no jolt at nine engaged returns, and a ramp would hold back up to 0.7 s of authority in a pinned curve.
- Tunables: the 0.5 s debounce (insurance, see the evidence); the 1 s confirmation (1.5 s would also merge route 99's
  1.3 s re-trip); the 2 s sound (the safety build's final judge suggested sounding until the hands are seen, capped near
  4 s); the wording; LOWER after the sound.
- One sound per burst instead of per outage (route 99 would get about five sounds and five "Steering Resumed" in 13
  min): no new sound within, say, 60 s of the last episode's end, at the cost of a silent warning for a new 31 s outage.
- The warning with Always On Lateral off (the S3 machinery is `marked_only`), and a dedicated schema field
  (`starpilotCarState.torqueInterceptorFault`, needs a pandad rebuild) instead of the reused one.
- The judges' optional ideas, each small, none needed for the push:
  - A brake or an engagement inside the warning's first 2 s ends its sound phase, so the chime plays whole and the
    warning's sound does not come back (the 52--18 what-if replay: the disengage chime cut after 0.21 s, then one more
    loop of the warning's sound; S3 never did this, its episode ends at a disengage). One line in `ti_warning` on
    USER_DISABLE or ENABLE: `ti_episode_ns = min(ti_episode_ns, now_ns - STEER_WARNING_SOUND_NS)`; the two tests that
    pin today's behaviour change with it.
  - After a card restart, a TI frame with a violation code other than CAN_TMO 0x12 counts as a fault before the TI has
    been seen running, so a card restart mid-fault flags at once instead of after 3 s (no false "Steering Resumed", see
    known gaps). No boot on record shows another code (a boot is one OFF frame with 0x12, then OFF without a code: 7
    boots checked by the safety judge, 73 in the spec).
  - Flag a VIOL or ERROR code only while STATE is not RUN: with RUN the TI channel is still sent (ti_lkas_allowed), so a
    class 3 code (HIGH_TMP, LOW_VOLT, CAN_ERR) with the TI still steering would say "reduced" untruly. Never seen in
    1.5 M frames.
- Disengaging on a dropout stays declined.

**What the driver will notice.** First, the screen: Turn Off Comma Screen is on, so the comma screen is dark while
driving and wakes by itself only for critical alerts. This warning is therefore heard, not seen: 2 s of the soft warning
sound and the car's own dash hands-on request. The orange banner shows only after a tap on the screen (it stays up for
the whole outage, so a tap shows it), and "Steering Resumed" is just a beep. b9d564bdd's "Steering Unavailable" warning
and "Turn Exceeds Steering Limit" already work this way (owner decision: wake the screen for it).

On a normal day nothing new (no flag and no new alert on any AOL-era segment without a TI fault). If the TI drops out
while openpilot steers above about 45 mph (engaged or steering-only): about half a second later an orange "Steering
Reduced / Torque Interceptor Fault: Keep Hands On" with 2 s of the soft warning sound and the dash's steer-required
warning, then the banner stays, silent, for the roughly 31 s the TI takes to recover. openpilot keeps steering, but only
with the car's own lane-keep strength (in 4f--6 roughly 1.8-1.9 m/s^2 of cornering at 53-59 mph with the hands off,
where the curve asked for up to 3), so hold the wheel and take over in curves. After the banner's first 2 s, "Take
Control / Turn Exceeds Steering Limit", driver-monitoring and lane-change prompts show over it (with the screen dark,
their sounds); these are WARNING alerts, shown only while engaged (`state.py`), so in steering-only none of them appear
and the banner is the only cue. During its first 2 s the banner and its sound cover a LOW alert that starts then ("Turn
Exceeds Steering Limit", a lane-change prompt, "Car Detected in Blindspot" or StarPilot's blind-spot advisory; openpilot
still blocks the lane change and the mirror lights still show), which shows when the 2 s are up only if it is still
active then, and a driver-monitoring prompt already on screen. In steering-only its 2 s of dash steer-required warning
are new (one harmless precedent, 41--6). A brake or an engagement inside the first 2 s plays its chime for about 0.2 s,
then the warning sound comes back until the 2 s are up. About a second after the TI is back: "Steering Resumed" (with
"Brake or CANCEL Ends Steering" if the always-on latch is down); it waits behind any alert on screen, for at most 3 s,
then it is dropped. If the TI drops again within a second the banner simply continues (no new sound); a new outage later
sounds once more. Every existing alarm still fires, but during a dropout some show late or not at all: in the banner's
first 2 s the LOW alerts above, a driver-monitoring prompt already up and the rest of a soft-disable alert whose event
has just ended; while the banner is up, AolCues' "Steering Assist On" after a MAIN re-arm and S3's "Steering Resumed /
Brake or CANCEL Ends Steering" after a car-camera fault wait behind it and are dropped (with the screen dark, their
beeps too). No critical, disable or HIGH alert is affected (zero displaced in the final safety judge's forced-flag
replays).

The warning itself never disengages, cancels or blocks anything. But while the TI is out, the car's own lane-keep block
(LKAS_BLOCK) still brings the existing alarm instead of the banner, and there steering really stops: always below about
25 mph, part of the time between about 25 and 45 mph (on 5-88 % of steering frames, more the slower, so the banner and
the alarm can alternate), and rarely at highway speed (a 3 s block at 56 mph is on record, 12-12 06:38:41). Engaged, if
you have not turned the wheel in the last 1.5 s, that alarm is "TAKE CONTROL IMMEDIATELY / Steering Assist Temporarily
Unavailable": gas, brake and steering stop for as long as the block lasts. A block of 3 s or more disengages (engage
again afterwards); a shorter one gives them back by itself while the alarm text stays up about 2 s. Exactly as on
b9d564bdd. If you turned the wheel within the last 1.5 s it is only the softer "Steering Assist Temporarily Unavailable"
and gas and brake stay on. Only steering torque counts: the TI's torque reading must exceed 6, and resting hands read
about 4, so it takes a slight turn of the wheel, not just hands resting on it. The usual way into that alarm is slowing
down during the ~31 s outage (traffic, an exit): at about 25-28 mph with no steering torque, "TAKE CONTROL IMMEDIATELY"
ends gas and brake while the car may be braking for a stop, so be ready to brake (the 4f--7/8 what-if, 27.7 mph, about
9 s before the stop). In steering-only it is "Steering Assist Temporarily Unavailable"; in the judges' replays such a
block also dropped the always-on latch (unconfirmed on the car), so after the TI recovers steering-only may need MAIN
cycled, or SET.

If the TI stays off, the banner returns silently whenever openpilot steers at speed (with the screen dark, unseen). For
a fault that needs a power cycle (class 1): the TI kept running 54-63 s after the car was switched off (routes 45, 4f
and 51; on 4f and 51 still when the log ended), so a quick restart probably does not reset it. The TI's reset key is the
sure way. On route 45 the TI went silent 63 s after switch-off (06:42:42.889) and stayed silent to 06:44:12.8, so
leaving the car off for several minutes fits; whether that silence clears a class 1 code is unverified.

**First drive.**
1. A normal drive: selfdriveState.alertType never `mazdaTiDropout/warning`; `carState.carFaultedNonCritical` never set
   while driving (after a power-down HIN_ERR frame in P it may stay set: harmless, nothing steers in P); no
   `mazdaTiFault` carlog while driving.
2. CPU unchanged: procLog card about 55 % (medians 52-55.6 %, up to 57.5 % on caa35bfac's 12-17 drives; b9d564bdd
   itself has not run on the device yet), selfdrived about 46-48 % of a core; selfdrived runs without a restart or
   "Communication Issue" through the first minutes of steering (aol_cues calls `CS._get` on every steering frame; low
   risk by pycapnp 2.1.0's source, where attribute access itself goes through `_get`).
3. If a dropout happens: about 0.5 s after the TI's report, 2 s of the soft warning sound and the dash hands-on request
   (tap the comma screen to see the banner; it stays until about 1 s after RUN), then the "Steering Resumed" beep; the
   warning itself disengages and cancels nothing (a lane-keep block during the dropout still brings the existing alarm:
   `event_scan.py` shows it as steerTempUnavailable or steerTempUnavailableSilent). Note what the dash showed, whether
   the wheel felt weaker, and the speed; at home check with `ti_window.py` and `event_scan.py` (item 4).
4. Back home: `logs/tools/td/design/ti_window.py <rlog> <from> <to>` around any `mazdaTiFault` carlog (TI state, axes,
   alerts); `logs/tools/td/ti_flag_windows.py` for the published flag against the reconstruction; `event_scan.py` for
   disengage causes. A warning outside a TI fault, or a TI fault while steering with no warning after 0.5 s, is a bug.
5. If TK_WLOAD comes back: the connectors, then MoreTorque (owner decisions).

**Known gaps.**
- The first 0.5 s of a dropout is not announced (the debounce), and the banner still says reduced for 1 s after the TI
  is back.
- A TI return while the command is held at 700 has never been logged (largest -520); T3 is the owner's.
- 47--6 is qlog-only and routes 28 and 99 are 20 Hz exports: only 4f--6 replays frame-exact as a highway true positive.
- Never seen, so untested on the road: a TI in RUN reporting a VIOL or ERROR (shown as reduced although it may still
  steer; with LKAS_BLOCK set it would undersell), a long RAMP_DOWN while steering (silent), the stock EPS after a long
  hands-off with the TI out (expected: LKAS_BLOCK, then the existing alarm).
- A selfdrived restart during a fault sounds again. A card restart during a fault (or a replay of a segment that starts
  in one, 45--16): card's 3 s rule counts from card's first TI frame, in the TI's frame times, so the flag stays clear
  until the first TI frame at least 3 s after it (a bus-1 silence counts, but the flag cannot change before a frame
  arrives: 45--16 06:41:22.274). If openpilot steers meanwhile, the episode closes after 1 s without the flag: a false
  "Steering Resumed", then a second warning sound 0.5 s after the flag returns (the judges' unit runs). Rare (a card
  restart inside a 31 s outage; none on record); the owner option above would close it.
- In its first 2 s the warning (MID) covers every LOW alert (steerSaturated or a lane-change prompt that starts then
  shows when the sound ends; the first "Pay Attention" already on screen is hidden for those 2 s) and a MID
  driver-monitoring prompt ("Pay Attention / Driver Distracted", "Touch Steering Wheel") already on screen (at equal
  priority the later start wins, `alertmanager.process_alerts`); a MID one that starts inside the 2 s shows over it and
  cuts its sound (the 52--10 what-if: "Pay Attention / Driver Distracted" 12:33:42.642-44.701 over a banner from 42.002,
  which then came back silent). It can also cover the rest of a soft-disable alert whose event has just cleared.
- A one-frame steering gap inside an episode retires the banner and re-adds it with a new start (the AlertManager
  restarts an alert not added on the previous frame), so it then covers a LOWER status alert that was showing.
- A brake or an engagement inside the first 2 s: its chime for about 0.2 s, then the warning's sound again until the 2 s
  are up (the 52--18 what-if 12:41:27.203-27.512; pinned by test_steer_status; owner option above).
- A re-trip 1-1.5 s after a return (route 99's 1.317 s) leaves "Steering Resumed" on screen for up to 0.5 s into the new
  outage, until the new episode's warning (the debounce).
- AolCues' "Steering Assist On" after a MAIN re-arm inside a TI episode waits behind the banner and is dropped (the
  banner shows the state instead).
- Wherever LKAS_BLOCK sets during a TI fault, engaged with no steering torque in the last 1.5 s, it is still the
  pre-existing soft disable: gas, brake and steering stop while the block lasts and a block of 3 s disengages, at
  highway speed too (45--13 06:38:41.854, injected; owner decision above). Slowing down through 25-45 mph inside an
  outage is the usual way in (4f--7/8 what-if).
- With the comma screen dark (the owner's setting) the banner, "Steering Resumed" and every other non-critical alert
  are heard and not seen until a tap (owner decision above).
- The car camera's fault and a TI fault together: S3's latch-down hint waits behind the banner and is dropped (owner
  decision above).
- Pre-existing and unconfirmed (the safety judge's counterfactual card replays, fed the logged selfdriveState and safety
  wire): in steering-only, card dropped the always-on latch at the first faulted LKAS_BLOCK frame, in both trees: 51--3
  12:01:39.8 at 27 mph (then AolCues' "Steering Assist Off / Cycle MAIN while moving, or press SET"), 51--7 12:04:53.2
  at 20 mph (silent: a MAIN press had armed it under 1 s before). Steering-only then stays off after the TI recovers
  until MAIN or SET. Cause not traced (intent.py's native_rejection or disarming_fault paths).
- A future reader of carState.carFaultedNonCritical (an event at a Dom rebase) would change what the fault does:
  `test_steer_status.test_nothing_else_reads_the_flag` fails first. It scans .py/.pyi/.pyx/.c/.cc/.h/.hpp/.capnp under
  five directories (not .cpp, mapd_repo, jetlink_repo or panda); today no reader exists anywhere (the safety judge's git
  grep over the whole tree, C++ getters and Go accessors included). The guard's `CS._get` needs pycapnp's getter (2.1.0,
  pinned): the starpilot-mazda tests run it.
- Not pinned by a test: card's flag before the TI's first frame is False (a mutant returning True passes; moot, since
  without TI_FEEDBACK the car has canBusMissing and never steers, routes 0-9). The docstring of `carstate.ti_fault` says
  a running TI costs two comparisons; it is four, about 1.2k instructions per card frame in all (a comment, left as is).
- The zero-speed build (`sp7-zero-speed`, 6bc099527) meets this build where it met b9d564bdd: `git merge-tree` with it
  conflicts in HANDOFF.md and prebuilt.json only, as against b9d564bdd; after the rebase re-run test_steer_status.py,
  `td/replays_td.sh` and `td/equiv_td.sh`.

## The safety fix build: the car camera's fault, the speed controller under MRCC, the cues (2026-12-17)

Built on caa35bfac from its first drives (2026-12-17, routes 00000050-52), two investigations (`logs/tools/fd1`, `fd2`,
their `workflow_result.json`) and the spec `logs/tools/sf/SPEC-SF.md` (S1a, S1b, S2a, S2b, S3, S4, S6, S7; S5 left to the
owner). Python only: no panda firmware, pandad or schema change (`verify.py compiled`: nothing stale). Gated on the car it
applies to: the speed controller and the takeover limit on the hybrid longitudinal car (`hybrid_buttons.
mazda_hybrid_buttons_active`, the car controller's `self.hybrid`), the camera parts on the Torque Interceptor + radar
emulation car (`stock_aol.ti_re_qualified`, `marked_only=True` in selfdrived). Param 0 and every other brand run what they
ran before.

**What the first drive showed** (route 00000050; the corrected account, verified on the rlogs):
- The car's own windshield camera (bus 2) faulted three times, all on that cold morning within 11 min of the start:
  CAM_LKAS ERR_BIT_1 at 07:40:38.0-07:41:57.7, 07:43:33.0-07:45:03.4 and 07:51:18.3-07:52:00.3; CAM_LANEINFO's ERR_BIT
  came with it, 19-50 ms earlier at every onset (271 rlogs: one other episode, 11-25 08:35, parked). Cause unknown.
- The panda then refuses all of this car's steering, engaged too (`mazda_stock_aol.h` permission: TI_RE lateral needs
  `mazda_aol_sources == 1`), and clears its lateral-only token and boot grant. The host did not know (`carstate.py` maps
  ERR_BIT_1 to steerFaultPermanent only on cars without the TI).
- 07:43:33 (55 mph, emulation) and 07:51:18 (71 mph, MRCC): steering refused while openpilot steered engaged; selfdrived's
  LAT term of lost_permission raised "TAKE CONTROL IMMEDIATELY / Controls Mismatch" and openpilot cancelled the cruise
  (.247 / .357); the car coasted and drifted 0.3-0.45 m before the driver steered. The driver pressed nothing.
- 07:42:23 (50 mph) was the driver's brake (PEDALS' early switch 30 ms before the PCM dropped the cruise; carState showed
  only pcmDisable), and 07:44:33 (56 mph) the driver's own CANCEL (CRZ_BTNS CAN_OFF 10 ms before). After the brake,
  lateral-only did not continue: the latch had been lost when the panda refused the engagement's arm at 07:41:43.8, and
  only the disengage chime said anything. `logs/tools/event_scan.py` now names these causes from the rlog.
- Three engagements in the fault (07:40:56, 07:41:43, 07:43:51): the engage chime, gas and brake, no steering for 5, 14
  and 41 s, no message. The startup arm at 07:40:45.7 was refused: no "Steering Assist On" that morning.
- In lateral-only a camera fault could not raise the alarm: with the cruise off, pcmDisable on every frame is a user
  disable, which masks lost_permission (`selfdrived.py`, `not driver_override and (...)`).
- The phantom brake (December, 4f--6 20:07:00): while MRCC drives, openpilot stays engaged with CC.longActive true and
  sends nothing, but LongControl integrated aTarget - aEgo for minutes (carControl accel -3.0 to -3.27 with aTarget near
  0; still in caa35bfac: 52--10/11 to -3.50). A distance+ long press switched to Experimental at 70 mph; the takeover
  sent ACCEL_CMD -2000 from 20:07:00.78 and braked at about -2 m/s^2 for 8 s to 39 mph with no lead, until the gas.
- Deferred takeovers: a wish the takeover gate held back (FSC needs 10 s of clean camera after a fault) waited with no
  limit, the icon pulsing "pending" (07:41:45.469 and 07:43:52.418 waited 14-18 s until withdrawn).
- Kept from caa35bfac: no Controls Mismatch at 9 driver disengages, steering kept through 6 brake disengages, "Steering
  Assist On" 2 of 2 with a healthy camera, lateral-only 84-95 % of eligible time, card about 55 % and selfdrived about
  47 % of a core, no CAN Bus Disconnected at parks.

**What the build does** (one commit each, with its tests):
- **Speed controller under MRCC** (S1a, `starpilot/car/mazda/long_master.py`). The hybrid car controller reports in the
  actuators card publishes as carOutput.actuatorsOutput `longControlState off` whenever its ACC master does not follow
  openpilot's accel (MRCC, a takeover still silencing the radar, an undo, the emulated radar's keepalive/standby frames);
  controlsd resets LongControl's PID on such a cycle, as it does when CC.longActive is false (`controlsd.py`: one guarded
  `elif` after `if not CC.longActive`). CC.longActive, LongControl's state and everything sent while MRCC drives are
  unchanged; carOutput lags one card cycle, so a takeover starts from the stock radar's command (the existing 1.5 s
  blend) into aTarget with a fresh integral. The emulating output differs from caa35bfac only by the integral caa35bfac
  carried into a takeover from MRCC (wound while MRCC drove), until the next common reset: at most 0.034 m/s^2 on the
  replayed takeovers (50--1..3, 41--8), identical with emulation already running (4f--8). An unseen carOutput never resets.
- **Takeover limit** (S1b, `hybrid.HybridRadarManager`). A wish the gate holds back (reason `can`, `fsc` or `radar`) is
  blocked after 3.0 s: one carlog `mazdaHybridTakeoverBlocked {reason, afterS, mrccUnavailable, vEgo}`, no takeover
  while the wish stands (even when the gate opens), cleared when it ends: the driver chooses again, the gas held about a
  second, or more than 2 s disengaged (a quicker re-engage or a 0.5 s gas press keeps it; the judges' runs); a new wish
  gets 3 s again, and with the gate open the switch then happens at once (e.g. right after the gas is released). The
  icon shows solid MRCC instead of pending while blocked. `cancel_stuck_mrcc` also holds when the blocked wish is
  MrccResync's (MRCC asleep after a hand-back): the cruise is cancelled rather than left coasting.
- **The camera's fault on the companion** (S2a). `carstate.camera_fault` = CAM_LANEINFO ERR_BIT with a CAM_LANEINFO frame
  in the last 1.5 s, or CAM_LKAS ERR_BIT_1; card writes it to `starpilotCarState.lateralAuthorityUnavailable` (an existing
  field, read only by GM code until now; written only when set). steerFault* unchanged.
- **No Controls Mismatch for a camera refusal while engaged** (S2b, `starpilot/car/mazda/aol.lateral_withdrawal_excused`,
  `_unconfirmed`, `MazdaSelfdrive.camera_fault`). The LAT term of lost_permission is excused while engaged when the panda
  denied LAT alone (LONG allowed or not requested), controls_allowed holds in its wire and in pandaStates, the transport is
  healthy and configured, it is the panda that granted the last published active step, MAIN on, D, CAN valid, and the
  camera's fault is shown by the companion paired within 30 ms with selfdrived's carState: at the refused step, or within
  200 ms of the first refused wire. Unexplained after 200 ms: critical as before (a held pedal postpones it, as R2). Only
  LAT granted again, the camera's fault or a disengage ends that wait: a step without a usable wire, or with LAT not
  requested or not wanted (the driver's pause, a TI fault, the wire's request bits dropped for one 10 Hz period), keeps
  it, and the next step that requests LAT and is refused decides (critical once the 200 ms have run out). An unexplained
  refusal that ended with LAT granted again leaves 10 s in which the next unexplained one is critical at once, so a
  refusal that keeps coming back is critical from its second time; one shorter than 200 ms that does not come back
  within 10 s raises nothing (steering is back before the warning's 0.5 s) and is only logged. After an excused step
  openpilot stays engaged on gas and brake (no cancel), steering off, and keeps asking for steering, which returns by
  itself when the camera recovers. selfdrived logs `mazdaCameraLateral` once per episode (`confirmed` / `unconfirmed` /
  `regranted` / `repeated`, afterMs, vEgo).
- **Engaged without steering is never silent when openpilot knows it is not steering** (the panda refuses it; a Torque
  Interceptor dropout is not covered, see known gaps) (S3, `starpilot/car/mazda/steer_status.py`, from
  `MazdaSelfdrive.aol_cues`).
  Engaged, lateral wanted and not active for 0.5 s, or at once when steering active within 1 s goes with the camera's
  fault shown: orange "Steering Unavailable / Car Camera: Take the Wheel" ("Take the Wheel" without the camera; the camera
  text holds 1 s past the fault, so it does not flick just before steering returns), Priority.MID, warningSoft and the
  dash's steer-required for the first 2 s, then silent, on screen as long as it lasts. Never with a soft or immediate
  disable event and never above a critical or soft-disable alert; as Priority.MID it does cover an orange
  driver-monitoring prompt that started before it (the red driver-monitoring alert still shows) and LOW alerts (LDW is off
  on this car). Steering back for 1 s while engaged: "Steering Resumed", with "Brake or CANCEL Ends Steering" while the
  always-on latch is down, as it is after a camera loss above 7 mph (card drops it at the refused wire; the panda clears
  its token). The first version said "Steering Assist On", AolCues' word for the latch rising: the opposite of what the
  next brake does. A shorter return keeps the episode (no second sound).
- **Lateral-only cues** (S4, same module; AolCues unchanged). The latch dropped while not engaged with the camera's fault
  shown renames AolCues' Off cue to "Car Camera Unavailable", or (a refused startup arm or MAIN press) one "Steering Assist
  Off / Car Camera Unavailable" per camera episode; a latch lost while engaged gets "Steering Assist Off / Cycle MAIN while
  moving, or press SET" at the next disengage (brake or CANCEL) with steering active within 2 s ("Car Camera Unavailable"
  as its second line while the fault is still shown); a disengage with no steering in those 2 s (07:44:33's CANCEL) gets
  no Off cue; the camera's fault clear for 1 s after a lost latch, not engaged, MAIN on, in D: one "Steering Assist
  Available / Cycle MAIN while moving, or press SET" (engaged at that moment, steering simply returns).

**Constants** (each needs a drive before it is changed).

| What | Where | Value |
|---|---|---|
| LAT refusal excused until the camera's fault is shown | `aol.LAT_WITHDRAWAL_CONFIRM_NS` | 200 ms |
| After an unexplained refusal granted again, the next unexplained one is critical at once for | `aol.LAT_WITHDRAWAL_REPEAT_NS` | 10 s |
| The companion paired with selfdrived's carState | `runtime.INTENT_MAX_AGE_NS` (`MazdaSelfdrive.camera_fault`) | 30 ms |
| CAM_LANEINFO counts while this fresh | `values.CarControllerParams.CAM_LANEINFO_FRESH_T` | 1.5 s |
| Warning after / at once if steering was on within / sound and dash warning / Resumed cue after | `steer_status.STEER_UNAVAILABLE_NS`, `STEER_LOSS_RECENT_NS`, `STEER_WARNING_SOUND_NS`, `STEER_ON_AFTER_NS` | 0.5 / 1.0 / 2.0 / 1.0 s |
| The camera's fault clear before the Available cue (camera episode end) | `steer_status.CAMERA_CLEAR_NS` | 1.0 s |
| Deferred takeover limit | `hybrid.HybridRadarManager.TAKEOVER_DEFER_LIMIT_FRAMES` | 3.0 s |
| Cues (unchanged, the same values in `steer_status`) | `AOL_ON_SECONDS`, `AOL_OFF_SECONDS`, `AOL_OFF_RECENT_NS`, `AOL_CUE_DEFER_NS` | 1.5, 2, 2, 3 s |

**Evidence** (tools and outputs in `logs/tools/sf/`; base = caa35bfac in x86-cand-final):
- `takeover_replay.py` (each tree's own controlsd reset statement, the real LongControl and CarController over the logged
  drive; `replays/takeover_*`): caa35bfac reproduces 4f--6 (LongControl within 0.0001 m/s^2 of the logged accel from the
  seed, ACCEL_CMD -2000 at 20:07:00.781 as the device sent it); this build sends +0.08 m/s^2 at the takeover (the stock
  radar's last command; 0.31 from aTarget on that first frame) blending to -0.20 (aTarget -0.21..-0.24), never lower until
  the driver's gas at 20:07:08.6 (after it the replay follows the logged world: -1.285 at 20:07:08.681, the logged
  aTarget). 52--10..12 with Experimental forced at 12:35:44.512: base -2000 0.28 s after the takeover, this build within
  0.18 m/s^2 of aTarget to 12:35:52.6 (lowest -0.48, as the plan asked). `takeover_equiv.sh`: emulation already
  running (4f--8 20:09:00-07) identical; after a takeover from MRCC (50--1..3 07:42:10, 07:42:52; 41--8 06:34:50) this
  build's command is higher by the base's pre-takeover integral (at most 0.034 m/s^2, 33 raw) until the next common
  reset. 50--2..4 07:43:45-07:44:30: blocked for fsc at 07:43:55.406 and 07:44:20.476 (3.0 s after each wish), every
  frame sent equal to the base's.
- `sd_replay_sf.py` (selfdrived of a tree over the logged messages; `cam_flag` = this build's flag from the logged CAN):
  07:43:33.020 and 07:51:18.319 confirmed at the refused step, no mismatch, engaged with LONG until the logged cruise drop
  the device's own CANCEL caused; the flag from CAM_LKAS alone confirms 07:43:33 17 ms after the refused wire; the base
  reproduces the logged mismatch at .020 / .319. Negative control (50--9, LAT refused from 07:50:00.012, no flag): critical
  at 07:50:00.220 (the base: at once). Route 50 segments 0-4 (`replays/sd_alerts_50_0_4_*`): the camera Off cue at
  07:40:45.821; the warning 07:40:57.196 (sound to .59.205) to the disengage at 07:41:01.946; 07:41:44.256 to steering
  back at 07:41:57.8, the return cue 07:41:58.826; the Off cue at 07:42:24.115 after the disengage chime; the warning
  at 07:43:33.016 instead of the mismatch; 07:43:52.346 to the CANCEL at 07:44:33.227; "Steering Assist Available"
  07:45:04.426. Nothing else new. (After 07:43:33.295 the logged world is the device's: its CANCEL dropped the cruise.)
  `replays_recheck.sh`: the same runs of this build after the 10 s repeat rule print the same. After the judges' fixes
  (`logs/tools/sf-fix/replays_fix.sh`, outputs in `sf-fix/replays/`): the same except the return cue, now "Steering
  Resumed / Brake or CANCEL Ends Steering" at 07:41:58.826 (the latch was down from 07:41:43.818 to 07:42:43.477,
  `sf/latch_trace_50_0_2.txt`), and the negative control's steps after its critical at 07:50:00.220: the wait now ends
  at the disengage, so lost_permission is not raised again there (the alert is the same, the authority loss is latched).
- `cardflag/run.sh` (the real card of this build over 50--0..4, 10, 11; `card_flag_windows.py`): lateralAuthorityUnavailable
  published 07:40:37.993-07:41:57.726, 07:43:33.006-07:45:03.426 and 07:51:18.226-07:52:00.306, 3-4 ms after the
  CAM_LANEINFO ERR_BIT onset and the CAM_LKAS ERR_BIT_1 clear, the same windows as sd_replay_sf's reconstruction; every
  carState had its companion with the same stamp.
- `equiv.sh` (inv-cpu/bench.py record and compare, whole segments, AOL on; `equiv/compare.txt`): routes 51 and 52 and
  50--5..17: selfdrived 0 differing frames; card's starpilotCarState identical and carOutput different only in
  actuatorsOutput.longControlState (off while MRCC drives engaged); sendcan identical except 6-12 frames on 50--5/7/8/9:
  the base's UDS programming requests for a takeover the replay alone wanted (bench.py replays with the boot-time
  ExperimentalMode = 1 and the FSC gate shut for its first 10 s; the device sent none) that this build blocks. 50--18 has
  no carParams (24 s): not replayable on either tree.
- CPU (`cpu/`): user-space instructions per step (`zs/build/bench_instr.py`, 2000 frames, 2 reps, minimum) against
  caa35bfac in an x86 copy made the same way (x86-sf-base), on 45--8, 4f--3 (engaged), 41--6, 45--2 (lateral-only),
  50--10, 52--11 (MRCC engaged): card AOL on -0.01..+0.33 %, off -0.14..+0.16 %; selfdrived on +0.16..+0.51 %, off
  +0.02..+0.29 % (`instr_summary.txt`). The same run with identical code in both copies scatters by up to 0.28 %
  (`instr_summary_aa.txt`). Counted directly: the steering status adds 4,400-5,100 instructions to selfdrived's alert step
  (a frame is about 4.0 M; `aol_cues_instr.txt`); controlsd's carOutput check about 12,700 per frame while openpilot's
  longitudinal is active (nothing otherwise and on other cars; `controlsd_hook_instr.txt`). Against real controlsd frames
  (the judges' `sf-judge-measure/cpu/summary_instr.txt`, 3 reps, minimum): controlsd +5.3k / +12.9k / +15.9k
  instructions on 45--8 / 4f--3 / 52--11 (MRCC), +0.10 / +0.25 / +0.29 % of 5.1-5.5 M frames, nothing lateral-only
  (41--6); card +0.01..+0.11 %, selfdrived +0.17..+0.45 %, an A/A copy -0.13..+0.07 %. The first figure here, 0.42 %, was
  against the harness's 3.0 M frame. Per frame in time, sequential on one pinned core, 6 reps, minimum
  (`summary_seq_time.txt`): card and controlsd within the A/A scatter (-4.7..+5.3 us), selfdrived +0.6..+5.7 us
  (+0.1..+1.1 %). (`cpu/rank_sf.sh`'s parallel runs, 3 reps: card 735 / 732 / 732 (45--8), 727 / 733 / 735 (4f--3),
  762 / 763 / 759 (41--6); selfdrived 565 / 570 / 571, 562 / 564 / 564, 619 / 622 / 623 for caa35bfac in x86-cand-final /
  in x86-sf-base / this build; parallel runs favour whichever loop finishes last, so the sequential figures stand.) The
  judges' fixes add nothing per frame: the code they change runs only while an excused refusal's wait is open, or when
  the Resumed cue is shown.
- `per_commit_tests.sh`: each commit of the build checked out alone passes its own planned groups.
- After the judges' fixes (`logs/tools/sf-fix/`): `equiv_fix.sh`, selfdrived of caa35bfac against this build on 52--12,
  51--2, 52--8, 50--9, 46--2 and 41--8 (engagements, a lateral-only lane change and brake disengage, MRCC engaged,
  December brake disengages): 0 differing frames on all six. The judges' adversarial cases
  (`sf-judge-safety/test_judge_sf_safety.py`, `sf-judge-measure/test_zz_judge_gap.py`) are critical by 200 ms + one step
  for every transient kind (an invalid wire at once, through another path; a held gas at its release); their check that
  two short refusals 10.75 s apart (150 and 100 ms) leave no trace now finds two `regranted` lines and still no alert.

**Deviations from the owner's ask, said plainly.**
- A refusal the camera does not explain within 200 ms is still the red TAKE CONTROL / Controls Mismatch with the cruise
  cancel, up to 200 ms + one step later than before (the panda refuses the steering frames either way); if LAT was not
  requested in that time (the driver's pause, a TI fault), at the first step it is requested and refused again. A single
  unexplained refusal shorter than 200 ms that does not come back within 10 s raises nothing (logged `regranted`).
- Steering is not kept through the camera's fault (the panda refuses it; that is firmware, below), and lateral-only does
  not come back by itself after one (the panda's token and boot grant are gone): one Available cue says how.
- In lateral-only the camera's fault gives a chime cue, not the persistent warning (gas and brake are not engaged).
- The warning sounds (warningSoft, the dash's steer-required) for 2 s: steering is gone at highway speed. It waits 0.5 s
  except for a camera loss of active steering (normal engagements are acknowledged within 99 ms; the engage chime first).
- A takeover held back 3 s stays blocked until the wish ends: Experimental chosen during the camera's fault, for about
  10 s after it clears, or within about 16 s of starting the car (the camera's start-up flag lasts about 6 s, then the
  FSC gate needs 10 s of clean frames; also a CAN fault or no stock radar seen) stays on MRCC until chosen again, the gas
  held about a second, or more than 2 s disengaged; then the switch happens by itself at the next chance (e.g. right
  after the gas is released). Meanwhile the screen keeps "ACC - Experimental" (the planner follows the choice,
  `hybrid_buttons.py`): only the solid icon says the car's radar drives, and MRCC does not stop for red lights or stop
  signs whatever the screen says.
- New cues the owner did not list: the refused startup arm or MAIN press names the camera; an Off cue at a disengage after
  the latch was lost while engaged (that is steering-only switching off, which was silent at 07:42:23). At most one each
  per camera episode.
- Under emulation an engagement keeps openpilot's vision longitudinal through the camera's fault (dropping it would leave
  nothing braking while the radar is silenced); openpilot's own lane lines read a median 0.98 in the faults.
- The first frame of a takeover from MRCC is the stock radar's own last command (the blend, unchanged), which can sit
  more than 0.3 m/s^2 from aTarget for a frame or two (4f--6: 0.31).

**Owner decisions** (not built):
- Panda firmware, only after a controlled TI-only highway test. F1: `mazda_stock_aol.h` TI_RE permission grants LAT
  with `acc_main_on && (mazda_aol_sources & 1U) != 0U && (controls_allowed || (mazda_aol_sources == 1U && token &&
  vehicle_moving))`: engaged steering no longer gated on the camera bit, lateral-only keeps the gate. F2 (on top): refuse
  while the bit is set but keep the token and boot grant, so lateral-only resumes by itself. Open question: openpilot's
  0x243 copies the camera's ERR_BIT_1/ERR_BIT_2, so the EPS sets LKAS_BLOCK; TI-only steering with LKAS_BLOCK has never
  been seen above 56 mph for more than a few seconds. Tests: `test_mazda_ti_aol.py` cases, the safety-mazda group, MISRA;
  build with `verify.py firmware --reproduce` then `--run` in a throwaway worktree, commit the 17 `*.bin.signed` and
  gitversion.h, `verify.py compiled --record firmware`, receipt. With F1 this build's excuse and warning become a rarely
  used safety net.
- S5: a short "Experimental Cruise" / "Standard Cruise" cue on every mode change by the distance button (three toggles in
  13 s at 07:44:09-22 with unknown intent; 4f--6's long press). With this build the switch no longer brakes.
- Automatic lane changes run in lateral-only (52--12 12:35:59 at 69 mph, not engaged): show their alerts when not
  engaged, or turn them off in lateral-only.
- Emulation through a camera fault: keep openpilot's longitudinal (this build) or disengage as before (coast).
- Tunables: the 3 s limit, the 0.5 s warning wait, warningSoft vs promptRepeat, the refused-arm cue at boot.
- Always On Lateral off on cold mornings is no longer needed to avoid the red alarm. With it off the panda has no AOL
  policy (`mazda.h`: alternative experience 32), so engaged steering is not gated on the car camera at all and openpilot
  keeps commanding the TI through the fault (read from the code, never driven: the EPS's LKAS_BLOCK is set then, and
  TI-only steering with it is untested above 56 mph); and lateral-only is lost.
- From the judges, not built: drop the warning to Priority.LOW once its 2 s sound ends (so it stops covering an earlier
  driver-monitoring prompt); keep its sound until the driver's hands are seen (capped at about 4 s) instead of 2 s;
  announce returning torque at once, or require a re-engage after an excused loss (today steering returns by itself,
  "Steering Resumed" 1 s later); no Resumed cue when soundd's engage chime already marked the return (an engagement that
  began in the fault: two sounds, 07:41:57.821 and 07:41:58.826); a one-time "Experimental Unavailable / Car Camera" cue
  at a blocked takeover, or let the held-back takeover start once the gate opens (with S1a a late takeover no longer
  brakes); the repeat memory to the end of the engagement instead of 10 s; confirm the excuse on CAM_LKAS ERR_BIT_1
  alone (the bit the panda reads; LANEINFO only adds the 19-50 ms lead). The final safety judge recommends the warning's
  sound until the hands are seen: a hands-off driver at 71 mph now gets 2 s of warningSoft where caa35bfac gave the red
  alarm.
- A warning for a Torque Interceptor dropout while engaged: built warn-only on 2026-12-18 (the section above);
  disengaging on a dropout declined by the owner.
- The first cold morning in Experimental: whether the car's cruise keeps the emulated cruise through a camera fault, and
  how openpilot's camera-only longitudinal behaves while the radar is silenced (never driven).

**The judges' fixes** (three judges: safety and logic, real-world driving, measurement; no requirement rejected; one
commit each, with tests that fail without it):
- The camera excuse's 200 ms wait is no longer ended by one step with LAT not requested or not wanted, or without a
  usable wire (safety, measurement: a genuine refusal that outlasted such a step, e.g. the driver's pause, a TI fault
  blip or one wire whose request bits dropped, was never critical); it ends only on LAT granted again, the camera's
  fault or a disengage. The judges' transient cases are critical by 200 ms + one step.
- An unexplained refusal granted again inside the bound is logged (`mazdaCameraLateral regranted`; safety).
- Tests pin the excuse's controls_allowed checks, selfdrived's TI_RE gate and the 10 s repeat window (measurement's
  mutation run found them unpinned).
- The return cue says "Steering Resumed" ("/ Brake or CANCEL Ends Steering" while the always-on latch is down) instead
  of "Steering Assist On", AolCues' arm cue, which promised steering through the next brake (real world).
- This section's corrections: what the excuse can miss, what clears a blocked takeover, the warning's priority, when the
  Off and Available cues come, the CPU figures against real frames.

**The final judges** (safety and logic; a real-world ride-along) approved b58223512 with no blocker, each in its own x86
copy (`logs/tools/sf-final-safety-1/`, `sf-final-realworld-1/`): `verify.py check` over the range, the ELF and compiled
checks, 13 linear commits on caa35bfac with no panda, opendbc safety, pandad, cereal or capnp change; `verify.py test
--all`, all 23 groups; Dom's full AOL suite (the 28 baseline reds only); a 193-case sweep of the camera excuse (8
transient kinds x 7 positions x 3 lengths, alternating, the repeat window, a stale wait: every persisting unexplained
refusal critical by the first LAT-requested refused step at or after 210 ms; 97 of its 180 transient cases fail with
c299732b1's aol.py); the route-50 replays and the 4f--6 / route-52 takeover replays byte- or cycle-identical to the
fixer's; selfdrived of caa35bfac against this build on 52--11, 4f--6, 45--5 and 50--12, 0 differing frames. Their
corrections to the driver notes are in above; what they found is in the known gaps (a TI dropout while engaged is still
silent; a refusal the camera explained that persists for another reason; a logging nit). A last spot check on the PC
(`logs/tools/fd-mine/sf-check/`): 07:43:33, 07:51:18 and the negative control identical to the fixer's, the 4f--6
takeover 0 of 1000 cycles different from the builder's (lowest -0.197 m/s^2, never -2000).

**What the driver will notice.** On a normal day nothing new (routes 51 and 52 and the December segments replay with no
new alert). On a morning when the car's own windshield camera faults:
- At the start, if the camera is already faulted when steering-only would arm (route 50: about 8 s into the fault):
  "Steering Assist Off / Car Camera Unavailable" instead of "Steering Assist On". Once the camera has been back 1 s, not
  engaged, MAIN on and in D: "Steering Assist Available / Cycle MAIN while moving, or press SET"; steering-only does not
  come back by itself.
- Engaging during the fault: the engage chime, then about 0.5 s later the orange "Steering Unavailable / Car Camera: Take
  the Wheel" with 2 s of the soft warning sound and the dash's steer-required. It stays on screen, silent, while gas and
  brake work: you steer.
- A fault while it steers: the same orange warning at once, no red alarm, no cruise cancel, MRCC or openpilot keeps gas
  and brake, provided the car camera's fault reaches openpilot within 0.2 s of the panda's refusal (at both route-50
  onsets it came first: about 10 ms before at 07:43:33 and about 90 ms before at 07:51:18; from CAM_LKAS alone it would
  have come just after, still inside 0.2 s); otherwise it is the red alarm as before. Replayed up to the moment the logged drive diverged
  (the device's own CANCEL); the 40-90 s after are inferred from the 41 s MRCC engagement at 07:43:51-07:44:33, and
  there is no drive data for emulation through a fault.
- When the camera recovers while you are still engaged, steering comes back by itself: the orange warning goes at that
  moment and you may feel the wheel being taken (if you engaged during the fault, the engage chime too); 1 s later
  "Steering Resumed / Brake or CANCEL Ends Steering" (the second line while the always-on latch is down: after any fault
  during which the car went above about 7 mph, so every route-50 case; below that, "Steering Resumed" alone). After a
  disengage during the fault, steering-only stays off until SET or a MAIN cycle while moving (the Available cue says
  so). Keep your hands on the wheel during the warning. Replayed for an engagement made inside the
  fault (07:41:57.8 / 07:41:58.826); for a fault that starts while steering this is expected, not replayed.
- After such an engagement the next brake or CANCEL ends steering too, and says "Steering Assist Off / Cycle MAIN while
  moving, or press SET" if it was steering within the 2 s before ("Car Camera Unavailable" as the second line while the
  fault lasts). A brake or CANCEL while it is not steering (07:44:33) says nothing then; "Steering Assist Available"
  comes 1 s after the camera recovers.
- Experimental by the distance+ long press while engaged no longer brakes on its own: it starts from the car radar's
  last command and blends over 1.5 s into openpilot's plan, which still brakes for a lead (replays: +0.08 then about
  -0.2 m/s^2 on 4f--6, as low as -0.48 on the route-52 what-if). During a camera fault, for about 10 s after it clears,
  or within about 16 s of starting the car (so also on a normal morning with Experimental left on from the last drive,
  for an engagement in those first seconds), the icon pulses up to 3 s and then stays solid on the car's radar while the
  screen keeps "ACC - Experimental", your choice: trust the solid icon. The car's radar cruise then drives and does not
  stop for red lights or stop signs. It stays on MRCC until you choose again, hold the gas about a second, or stay
  disengaged more than 2 s (a quicker re-engage keeps it on MRCC); then it switches by itself at the next chance, for
  example when you release the gas.
- A red TAKE CONTROL still means a real fault: steer, and do not press CANCEL twice (the second press switches MAIN off).
  For a steering refusal the camera does not explain it now comes up to 0.2 s later (at once if one came and went in the
  10 s before; if you had paused steering, when steering is asked for again; with the gas held, when you release it,
  the orange "Take the Wheel" showing after 0.5 s meanwhile; if another soft disable is already running, e.g.
  calibration, its own orange TAKE CONTROL IMMEDIATELY comes first; a brake or CANCEL inside those 0.2 s gives only the
  disengage chime, inferred); a single one shorter than 0.2 s raises nothing and is only logged.

**First drive** (a cold morning if possible, the car parked outside overnight):
1. MAIN on at the start: "Steering Assist On" about 1 s after 10 mph with a healthy camera (unchanged), or the camera cues
   (Off at the arm if the camera is faulted then, Available 1 s after it recovers).
2. If the camera faults while engaged: the orange warning with 2 s of sound, no red alarm, the cruise stays; steering
   comes back by itself, then "Steering Resumed / Brake or CANCEL Ends Steering"; the next brake ends steering with
   "Steering Assist Off / Cycle MAIN while moving, or press SET".
3. A brake and a single CANCEL while engaged on a normal stretch: the disengage chime, steering continues (unchanged).
4. Optional (the replays cover it): an empty road, foot near the gas, engaged on MRCC for a minute, long-press distance+:
   the switch to Experimental must not brake on its own.
5. Back home: `sf/cam_bits_scan.py` for camera episodes, `sf/latch_trace.py` around them; selfdriveState alertType
   `mazdaSteerUnavailable/warning` only inside camera episodes while engaged without steering; no controlsMismatch while
   moving; `controlsState.uiAccelCmd` within +-0.05 while MRCC drives engaged; carlog `mazdaHybridTakeoverBlocked` and
   cloudlog `mazdaCameraLateral` (`confirmed` / `unconfirmed` / `regranted` / `repeated`) with their reasons (any
   `regranted` or `unconfirmed` outside a camera episode is a refusal the camera did not explain: look at it);
   `event_scan.py` for the disengage causes; procLog card at most about 55 %, selfdrived about 47 %.
6. Note what the car's dash showed during a camera fault and the windshield's state (frost, fog).

**Known gaps.**
- Why the camera faults, and how often (2 of 9 morning rlog routes, 0 of 19 others).
- A camera refusal the host sees only after 200 ms (never seen: the flag led the wire at both onsets) stays critical.
- An unexplained LAT-only refusal shorter than 200 ms that does not come back within 10 s raises no alarm and no alert,
  only `mazdaCameraLateral regranted` (never seen: every engaged LAT refusal in 113 AOL-era rlogs came with the camera's
  fault, one of them 10 ms before its CAM_LKAS frame; the judges' `sf-judge-measure/wire_req_gap_scan.txt`).
- A CANCEL mapped to an always-on lateral action that drops the latch while engaged is the driver's (no Off cue); an
  unmapped CANCEL keeps the latch as before.
- A camera fault that starts and clears while in P or with MAIN off clears the panda's boot grant with no cue: no
  "Steering Assist On" at the start and no Off or Available cue (route 00000009, 11-25 08:35; as in caa35bfac).
- A camera fault that starts during a takeover's SILENCING (about 0.1-0.5 s) no longer aborts the takeover as caa35bfac's
  disengage did; emulation then starts with the FSC unsettled (inferred from hybrid.py, a small window).
- The 40-90 s after an engaged onset cannot be replayed (the device's own CANCEL changed the logged world at .247 /
  .357); the closest real evidence is the 41 s MRCC engagement at 07:43:51-07:44:33. The harness covers 10 s.
- The zero-speed build (`sp7-zero-speed`, 6bc099527) rebases onto this build with only prebuilt.json conflicting in its
  code commits (simulated commit by commit with `git merge-tree`), plus this HANDOFF, whose December paragraphs both
  rewrite: that merge is manual. Its Off cue text ("Cycle MAIN or press SET") goes into `steer_status.REARM_HINT` too.
  After it, re-run test_steer_status.py, `sf-fix/replays_fix.sh` (the S4 cues) and the selfdrived equivalence: zs keeps
  the latch through standstill refusals and adds standstill and lateral-only states (the S3 warning fires on any engaged
  state without steering). Also the final judges' `sf-final-safety-1/test_zzz_final_safety_judge.py` and
  `test_zzz_final_safety_long.py` (copied into the aol and opendbc mazda test directories of a synced copy) and
  `sf-final-realworld-1/replays_final.sh`.
- controlsd's carOutput read costs 5-16k instructions per engaged frame on the PC (two pycapnp field reads), 0.10-0.29 %
  of a real controlsd frame, above the spec's 0.2 % target on 4f--3 and under MRCC; pycapnp's `_get` would halve it
  but is a private API, not used in a control loop here.
- R2's LONG excuse (December) ends its episode when LONG is granted again and has no repeat rule, and its wait also
  ends on a step with LONG not requested (`aol.long_withdrawal_unconfirmed`), the gap fixed here for LAT; not changed.
- Dom's full AOL suite ran at c299732b1 (13,522 passed and the 28 baseline reds, `sf/aolfull2.*`) and again at
  b58223512 (the final safety judge: 13,538 passed, the same 28 baseline reds, `sf-final-safety-1/aolfull/`); `verify.py
  test --all` there: all 23 groups pass (`sf-final-safety-1/verify_all.log`).
- A Torque Interceptor dropout while openpilot steers: warned since 2026-12-18 (the section above; what is left is
  in its known gaps).
- Once the camera's fault has explained an episode, a refusal that persists after the camera recovers for another
  reason does not escalate (the warning turns to "Take the Wheel" with no new sound); the same for a flag that appears
  while steering is paused inside the 0.2 s wait. It needs a second, unrelated fault and has never been seen.
- Pre-existing: a refusal that begins exactly on a step where steering is paused or not asked for (the driver's pause,
  a TI fault, the wire's request bit) never raises the red alarm, as in caa35bfac (the LAT term needs lateral active on
  the previous step); this build adds the orange warning after 0.5 s. A possible fix: escalate the S3 state (engaged,
  LAT requested and refused, no camera flag) after a few seconds.
- Logging only: a `_mazda_lat_withdrawal_logged` left over from an earlier unconfirmed episode suppresses a later
  episode's `unconfirmed` line when its wait sees no LAT-requested step before the bound (the critical still fires;
  `sf-final-safety-1/dbg/dbg_logged_flag.py`). Fix: clear it when an episode opens in `lateral_withdrawal_excused`.
- Test gaps the judges' mutation run left (`sf-judge-measure/mutants.log`): the excuse's wire-time, transport-native and
  one-owner guards (critical through other selfdrived paths, not pinned alone), its LONG-allowed guard (the transport
  check covers it), a refusal starting under a driver override, the takeover's defer count at a takeover start (S1b),
  the once-per-episode camera cue (S4).

## The December build: always-on lateral whenever MAIN is on, half the AOL CPU, the radar emulation fixes (2026-12-15)

Built from the Dec 10-13 drives (routes 3f-4f, `logs/tools/inv-synth/spec/SPEC.md` R1-R16 with its reports) as four
packages (CPU, withdrawal, arming, emulation), each reviewed by three judges (safety and logic, real-world driving,
measurement), then integrated on `sp7-mazda-long-ti1` with every fix the judges required. Everything new is gated on the
Torque Interceptor + radar emulation car (`stock_aol.ti_re_qualified`, safety param 265; the withdrawal parts on
`starpilot/car/mazda/aol.long_withdrawal_owner`): param 0 and every other car run what they ran before. No panda firmware,
pandad or schema change (`verify.py compiled`: nothing stale). The sections below say what each part does; this one
holds what applies to the whole build.

**What changes for the driver.**
- Drive start with MAIN already on: about 1 s after holding 10 mph with light hands, no pedal and the wheel within 45 deg,
  lateral-only steering starts with a "Steering Assist On" chime (a qlog approximation of the 17 December drives: 15 would
  have armed, a median 27 s in; before, lateral came at the first SET, 44-282 s in).
- Brake, CANCEL or the PCM dropping the cruise while engaged: the normal disengage chime, and steering continues (the
  latch is kept; before, 31 of 40 such disengages silently lost steering). No "TAKE CONTROL IMMEDIATELY / Controls
  Mismatch" from the pandad publication race (46--2 12:22:09.956, 42--12 12:13:55.560) or the first-CANCEL import stall
  (40--48 19:37:57.969).
- A MAIN off -> on press while driving arms and stays (before, 1 press in 6), with the On chime.
- Stops: lateral-only lets go below about 4.5 mph and comes back by itself, silently, at about 7 mph once the wheel is
  near straight and the hands relaxed. Lateral-only yields to the driver's opposing torque from 8 TI units (20 units leave
  at most 320 counts, 28 none); engaged steering is unchanged.
- An unexplained loss of the latch while not engaged with MAIN on: one "Steering Assist Off / Cycle MAIN while moving, or
  press SET" cue. Since 2026-12-17 (the safety fix build): "Car Camera Unavailable" as its second line when the car
  camera's fault caused it (or a refused startup arm or MAIN press in that fault), one "Steering Assist Available / Cycle
  MAIN while moving, or press SET" once the camera is back, and the Off cue also at a disengage after the latch was lost
  while engaged.
- Under radar emulation: a gas override sends ACC-active neutral frames instead of standby (the 4f--8 surge, +4.4 m/s^2
  and Excessive Actuation, came from the car's own cruise driving on standby frames); when openpilot lets go at speed
  (System Lagging, a soft disable) the car's cruise is cancelled with CANCEL presses in step with the car's own button
  frames, so the car coasts instead of accelerating toward the set speed (41--8 06:34:54.6).
- Home shows an Excessive Actuation lockout with an Acknowledge button; no "CAN Bus Disconnected" for the 1-3 min after
  switching the car off in P.
- CPU (x86 replay, AOL on/off from the same tree, `logs/tools/integrate/rank_final_*.txt`): card 1.49-1.50x its AOL-off
  cost (9ecb1b6fd: 1.99-2.00x), selfdrived 1.63-1.64x (2.13-2.14x); per frame card 998 -> 730 us, selfdrived 809 ->
  560 us; what AOL adds per frame halves (card 498 -> 240 us, selfdrived 429 -> 217 us). On the device, INFERRED (a
  linear map onto the December procLog): card about 52 % and selfdrived about 45 % of a core at normal clock (66/60 %
  before, 40/34 % without AOL), about 78/69 % on a capped-clock drive (99/93 %).

**Constants** (each needs a drive before it is changed).

| What | Where | Value |
|---|---|---|
| Startup arm: speed, steady time, wheel, driver torque | `stock_intent.TI_RE_STARTUP_MIN_MPS`, `_DWELL_NS`, `_MAX_STEER_ANGLE_DEG`, `_MAX_DRIVER_TORQUE` | 4.5 m/s, 1.0 s, 45 deg, 15 units |
| Startup retries after a refusal | `TI_RE_STARTUP_RETRIES`, `TI_RE_STARTUP_RETRY_GAP_NS` | 3, 2 s apart |
| First grant after an arm (param 265) | `stock_aol.TI_RE_NATIVE_GRANT_GRACE_NS` | 400 ms (param 0: 200 ms) |
| Lateral-only pause / resume | `stock_aol.TI_RE_LAT_ONLY_PAUSE_MPS`, `TI_RE_LAT_ONLY_RESUME_MPS` | 2.0 / 3.0 m/s |
| Resume only with | `TI_RE_LAT_ONLY_RESUME_MAX_ANGLE_DEG`, `TI_RE_LAT_ONLY_RESUME_MAX_DRIVER_TORQUE` | 45 deg, 8 units |
| Lateral-only driver allowance | `values.CarControllerParams.STEER_DRIVER_ALLOWANCE_LAT_ONLY` | 8 (engaged 15) |
| LONG withdrawal excused until carState confirms | `aol.LONG_WITHDRAWAL_CONFIRM_NS` | 200 ms |
| A MAIN arm survives the older idle axis | `runtime.AXIS_MAX_AGE_NS` | 30 ms |
| Cruise drop after openpilot lets go: first CANCEL, last press, keepalive end | `pcm_cruise.CANCEL_AFTER_NS`, `CANCEL_UNTIL_NS`, `KEEPALIVE_UNTIL_NS` | 0.2, 1.5, 1.8 s |
| Gas release at a stop; host CAN invalid | `pcm_cruise.GAS_RELEASE_NS`, `CAN_LAG_NS` | 0.1, 0.5 s |
| CANCEL lockout (after a press, the brake, a driver button frame); frame age | `buttons.LOCKOUT_NS`, `MAX_AGE_NS` | 0.3 s, 40 ms |
| Cues | `selfdrive_hooks.AOL_ON_SECONDS`, `AOL_OFF_SECONDS`, `AOL_OFF_RECENT_NS`, `AOL_CUE_DEFER_NS` | 1.5 s, 2 s, 2 s, 3 s |
| Shutdown tail | `PARKED_OFF_DWELL_NS`, `PARKED_OFF_CLEAN_NS`, `PARKED_OFF_MAX_NS` | 0.2 s, 1.5 s, 300 s |
| AOL settings read | card's and selfdrived's params threads | once a second |
| athenad short session, log forwarding; upload refusal | `athenad.HEALTHY_CONNECTION_S`, `LOG_FORWARD_DELAY_S`; `uploader.REJECTED_BACKOFF_S` + jitter | 60 s, 10 s; 30-35 min |

**The judges' fixes** (one commit each): the startup arm waits for the wheel within 45 deg and a pedal at the arm frame is
pinned by its test (real world, measurement); lateral-only resumes only with a near-straight wheel and relaxed hands, and
card keeps the latch meanwhile (real world; the card-side copy is the integration's, since the gate alone would have
dropped the latch 400 ms into every such pull-away); no openpilot CANCEL within 0.3 s of the driver's own cruise button
(safety: a slow PCM could have taken it on a dropping cruise and switched MAIN off); an invalid wheel speed reads as the
stopped car's speed only while ENGINE_DATA says stopped (safety, real world: the first version froze vEgo while moving);
the parked CAN-alert filter applies only after a switch-off (safety); selfdrived's per-message panda checks (measurement:
the merged packages measured 1.81x). The lift of the low-speed pause needs the cruise not engaged (a safety hardening).

**Known gaps, said plainly.**
- R2b not done: MAIN off while engaged, or a brake at a standstill while engaged, can still raise Controls Mismatch if
  pandad's wire beats carState (both axes denied; never seen in 59 AOL segments). Genuine panda faults keep their
  immediate critical; a genuine panda-only LONG denial is now critical up to 200 ms later (LONG output is withdrawn at
  once either way).
- Genuine faults (a TI reboot, CAN errors, a real mismatch) still clear the latch: cycle MAIN while moving, or SET. So does
  the car camera's fault: the panda refuses all TI_RE steering then, engaged too, and clears its token and boot grant (see
  the 2026-12-17 section).
- A MAIN cycle at a standstill cannot arm this car (the panda grants only while moving); a SET or RES below 19 mph before
  the startup arm uses up the panda's boot grant (the arm is refused, retries end; cycle MAIN while moving).
- A brake no longer releases the wheel in lateral-only: the escape is wheel torque (28 units and more leave no TI torque)
  or MAIN off. Driver-monitoring nags will rise with the time lateral is on.
- Nothing happens at a standstill after openpilot lets go under emulation (no CANCEL, no keepalive: the PCM's reaction to a
  released emulated hold is unknown and needs a parked test).
- INFERRED, needs the car: that the PCM adds no drive torque under the ACC-active neutral frames while the gas is pressed;
  that one synchronized CANCEL drops this PCM's cruise (one data point, 4f--9 20:10:04.008); if it does not, presses end
  at 1.5 s (`mazdaEmulationCruiseDropFailed`) and the old drive-on behaviour returns at 1.8 s. A reflex CANCEL from the
  driver after the cruise has already dropped switches MAIN off (AOL ends with no cue; a MAIN press recovers): no longer
  inferred, 7 of 7 such presses in the rlogs switched MAIN off within 19-60 ms (`fd2/synthesis/cam_cancel_all_rlogs.txt`).
- The emulation changes (R9-R11, R16b, the TI fault log) gate on `ti_re_qualified(CP)` without `marked_only`, so they stay
  on with Always On Lateral turned off (intended: the surge does not depend on AOL).
- The MRCC-master CANCEL path (O7) still collides with the car's own button frames at random (owner's decision).
- If the panda drops controls_allowed for a cause the car controller cannot see (`pcm_cruise.PandaControls`), the
  KEEPALIVE frames (CRZ_ACTIVE 1) are refused for up to 1.8 s after a disengage, or while engaged and not commanding: the
  PCM then gets no CRZ_CTRL (a likely cruise fault or drop; the synchronized CANCEL still runs from 0.2 s). On the first
  drives, look for refused CRZ frames and PCM cruise faults.
- Bisecting: cef99215f (R3) alone fails Dom's `test_full_engagement[<lambda>4]`; f31fbdba0, three commits later, fixes it.
- Rolling turns: lateral-only stays on through any turn taken above 2.0 m/s (about 60 sharp turns an hour of not-engaged
  town driving in the December drives, `logs/tools/final-realworld/turns_live.txt`). The TI follows into the turn up to
  700 counts and can push past centre at the exit (route 40 19:29:01-04); it backs off only against more than 8 units
  (20 leave at most 320 counts, 28 none). An angle-based pause at low speed is a candidate for a later build.
- TI faults above 45 km/h are only logged (`mazdaTiFault`), not shown. The lag drops (41--8, 49--15; O4 not done) now
  give an Off cue instead of silence.
- The speed controller wound up while MRCC drove (to -3.5 m/s^2); a takeover braked 4f--6 20:07:00 from 70 to 39 mph
  (fixed 2026-12-17: the speed controller stays reset while MRCC drives).

**First drive.**
- The On chime about 1 s after reaching 10 mph with light hands and a straight wheel; with a foot on the gas it waits for
  the lift-off.
- Brake and CANCEL while engaged: the normal disengage chime, steering continues, no Controls Mismatch in onroadEvents
  except with a genuine fault.
- MAIN off and on while moving: the On chime once lateral is active.
- A light in lateral-only: no steering below about 4.5 mph; turning out of it, steering returns after the turn at about
  7 mph or more, silently.
- Empty lot under emulation: a light gas press from a stop shows no surge and the release is smooth. An MRCC long press
  above 19 mph while emulating completes with MAIN still on. No `mazdaEmulationCruiseDropFailed` in the logs.
- Switch off in P: no "CAN Bus Disconnected" for the tail.
- Under emulation, after a TAKE CONTROL at speed the build cancels the cruise itself within about 0.2-0.3 s (verified
  2026-12-17 07:43:33: CANCEL .247, cruise off .292, MAIN kept). Do not press CANCEL then: with the cruise already off it
  switches MAIN off and ends lateral with no cue. Brake or take the wheel; press MAIN while moving to get steering back.
  With the safety fix build a car-camera fault no longer gives TAKE CONTROL; a genuine fault still does, and this advice
  stands.
- procLog: card at most about 55 %, selfdrived about 50 %, athenad under 2 %; `cpu_freq_state` events in the rlog.

**Owner actions** (not code): after installing, if the device stays offroad, press Acknowledge Excessive Actuation on
Home (or remove `Offroad_ExcessiveActuation` over SSH). Optionally `LKASButtonControl=3` as a steering-only off switch,
after a parked test of the LAS button.


## Always-on lateral: the startup arm, the low-speed gate and the driver's cues (2026-12-15)

From the December drives (`logs/tools/inv-synth/spec/SPEC.md`, R3, R5 and R12). Torque Interceptor + radar emulation only
(`stock_aol.ti_re_qualified`, safety param 265): param 0 and every other car behave as before.

- **Startup arm** (`starpilot/car/mazda/stock_intent.py`, `_ti_re_startup`). MAIN is already on when openpilot starts on this
  car, and the boot's own transients (the safety-mode switch's canBusMissing/commIssue/controlsMismatch, the TI's CAN_TMO)
  used up Dom's one startup arm on every drive (45--0 06:25:27.963), so lateral came only with the first SET, 40-254 s into
  the drive. A disarming event now only restarts a dwell. Card arms once all of these held for 1.0 s
  (`TI_RE_STARTUP_DWELL_NS`): the idle native/axis readiness proof, CAN valid, MAIN on and cruise not engaged, D, at least
  4.5 m/s (`TI_RE_STARTUP_MIN_MPS`, about 10 mph), driver torque at most 15 TI counts (`TI_RE_STARTUP_MAX_DRIVER_TORQUE`, the
  engaged driver allowance), the wheel within 45 deg (`TI_RE_STARTUP_MAX_STEER_ANGLE_DEG`: not in the middle of a turn;
  route 3f would have armed at +101 deg), no steer, ACC or host fault, CANCEL not held; and no pedal at the arm itself (the
  panda grants its boot token only with no pedal). Not steeringPressed: the TI's 6-count threshold is crossed by hands just guiding the
  wheel (85 % of the frames at the arm speed in 45--0, 79 % in 41--0), and with it neither drive start would have armed.
  Replays (`inv-aol-always/card_intent_replay.py`, STARTUP=1): 45--0 arms at 06:25:36.66, 41--0 at 06:27:01.81.
- **Retries.** When the panda refuses before it ever granted (its boot grant waits through a pedal, so a foot on the gas at
  its PEDALS frame refuses this arm, not the next), card re-arms up to 3 times (`TI_RE_STARTUP_RETRIES`), at least 2 s apart.
  Any grant, MAIN off, engagement, AOL turned off or mapped to a button, or a permanent fault ends the retries.
- **Grace.** `stock_aol.native_observation` waits 400 ms (`TI_RE_NATIVE_GRANT_GRACE_NS`) for param 265 instead of 200 ms: the
  boot grant permits only on a strictly later request, two pandad cycles plus a PEDALS frame (120-220 ms).
- **Known limit.** A RES or SET press with MAIN on that does not engage (SET below MRCC's 19 mph floor) uses up the panda's
  boot grant (`mazda_stock_aol.h`, the 0x9D branch). The startup arm is then refused, its retries end, and lateral needs a
  MAIN cycle or a SET above 19 mph, as before. A device reboot while driving with MAIN on gets a new boot grant: lateral arms
  after readiness and 1 s steady.
- **Low-speed gate** (`selfdrive_hooks.LateralOnlyGate`, one OR term in `selfdrived._decide_aol_axes`, evaluated on every
  call because it keeps state; constants `stock_aol.TI_RE_LAT_ONLY_PAUSE_MPS` = 2.0 and `TI_RE_LAT_ONLY_RESUME_MPS` = 3.0).
  Lateral-only output (openpilot not engaged) stops after a stop, below 2.0 m/s, outside D, with a door open or the
  driver's belt unlatched, and comes back by itself, with no chime, at 3.0 m/s (about 7 mph) in D once the wheel is within
  45 deg and the driver's torque at most 8 units (`TI_RE_LAT_ONLY_RESUME_MAX_ANGLE_DEG`, `TI_RE_LAT_ONLY_RESUME_MAX_DRIVER_TORQUE`,
  `stock_aol.ti_re_lateral_only_resumes`). At 3 m/s a pull-away is usually still the turn out of the stop (65 logged
  resumes: wheel at a median 144 deg, 44 above 45 deg), where the TI pushed into the turn and overshot against the driver at
  the exit; waiting delays 55 of the 65 by a median 4.1 s, never past the next stop. Once steering it continues down to
  2.0 m/s, through turns too. Engaged steering is never gated, at a standstill neither. The latch is kept: for param 265
  card's `stock_aol.temporary_restriction` also covers vEgo < 3.0 m/s and door/belt, so neither the immediate
  native-denial rejection nor the 400 ms grace drops it (route 43 13:15:45.634, the logged pull-away drop at 0.27 m/s with
  the stop's refusal still on the wire: this tree keeps the latch, `logs/tools/build-arming/pullaway_43.py`); past 3 m/s,
  while the resume waits for the wheel, card runs a copy of the pause on the same car state (`stock_aol.TiReLateralOnlyHold`
  in the Mazda card intent, one term of the restricted argument of card's native observation) that stops the missing-grant
  timer (a refusal of a request still drops the latch). Over the 17 December drives (149,051 carState frames) card's
  restriction holds in every frame the gate withholds output (`logs/tools/integrate/gate_card_alignment.py`). pandad's
  retain-arm heartbeat keeps the panda's token while nothing is requested.
- **MAIN pressed while rolling below 3 m/s** lifts the pause until the car reaches 3 m/s or stops: the panda's MAIN grant
  lapses unless a lateral request follows within 300 ms (`mazda_stock_aol.h`), so a gated press would be refused at 3 m/s.
  A MAIN press while the resume waits for the wheel above 3 m/s resumes at once (the driver asked). Only with the cruise
  not engaged: an engagement's own arm never lifts the pause. Any rise of the latch while disengaged counts, so the
  startup arm and its retries lift it too: output starts at the arm with the hands at up to 15 units, not 8 (benign: the
  arm already needs 4.5 m/s and the wheel within 45 deg). Card's `TiReLateralOnlyHold` has no lift: with no grant and the
  hands above 8 it keeps the latch without retrying until they relax (`logs/tools/final-safety/tests/test_fsafety_arm_gate.py`).
  The lift has no wheel or hand condition below 3 m/s either: a MAIN press while creeping with the wheel turned can bring
  lateral-only torque at creep speed.
  **MAIN pressed at a standstill does not arm** on this car, before this build either: the panda grants output only while
  moving, and card resets a fresh arm the panda refuses (`logs/tools/build-arming/standstill_arm_probe.py`). With the gate
  the arm is held and refused at 3 m/s instead. Cycle MAIN while moving.
- **Cues** (`starpilot/car/mazda/selfdrive_hooks.py` `AolCues`, one guarded call in `selfdrived.update_alerts`). "Steering
  Assist On" (small, prompt, 1.5 s) the first time lateral becomes active after an arm made while disengaged (the startup
  arm, a MAIN press; also one made while it cannot steer yet, e.g. a TI fault, which chimes once steering starts);
  engagement arms and pull-aways are silent. "Steering Assist Off / Cycle MAIN while moving, or press SET" (mid, prompt,
  2 s: the shell draws a second line only for mid; "while moving" because a MAIN cycle at a standstill cannot arm this
  car, see above) when the latch drops while disengaged with MAIN on, in D with valid CAN,
  lateral active within 2 s (a gate pause that began while steering counts, so a refusal at the pull-away after a stop
  cues), no immediate or soft-disable event (they show their own alert) and no MAIN/LKAS press. Switching the car off in P
  never cues. Both are LOW-priority ad-hoc alerts (no EventName, no schema change); a cue waits up to 3 s while any other
  alert that is LOW or above, or sounds, is up, and a shown cue is retired when one appears.
- The `stock_aol.py` edits change FLM's steering-compatibility token; moot while learning is off for this car.
- **First drive:** the On chime about 1 s after reaching 10 mph with no pedal and light hands; with the foot on the gas it
  waits for the lift-off. MAIN off and on again while moving: the On chime once lateral is active. At a light in
  lateral-only: steering lets go below about 4.5 mph and comes back by itself at about 7 mph once the wheel is near
  straight and the hands relaxed, without a chime; turning out of the light it waits until the turn is done. Backing out
  of a space and pulling away with the wheel turned: no steering until about 7 mph and a straight wheel.


## Excessive Actuation: acknowledge it on the StarPilot Home (2026-12-15)

After any Excessive Actuation trip selfdrived sets `Offroad_ExcessiveActuation`, and hardwared's `no_excessive_actuation`
startup condition keeps the device offroad while that key exists, Force On-road included (SPEC C6). The stock offroad
alerts panel with its "Acknowledge Excessive Actuation" button is not part of the StarPilot shell, so after the 4f trip
(20:09:05) nothing on screen could bring openpilot back.

- The LARGE Home (comma 3X: `selfdrive/ui/ui.py` picks `StarMainLayout` once the reviewed assets validate) now shows, in
  place of the records column while the key exists: the alert's own text with its lateral/longitudinal, "openpilot will not
  start until acknowledged", and an "Acknowledge Excessive Actuation" button that removes that one key, as the stock
  button does (`starpilot/ui/home_state.py` state, action and geometry; `home.py` the panel; `runtime_snapshot.py` reads
  the key on Home only; `runtime_app.py` the action). The check and the flag itself are unchanged. The compact (mici)
  Home is unchanged.
- **Owner, once this build is installed:** if the device stays offroad, open Home and press the button (or remove
  `Offroad_ExcessiveActuation` over SSH). It goes onroad at the next ignition.


## The shutdown tail: no "CAN Bus Disconnected" after switching the car off (2026-12-15)

The harness ignition line stays high 52-174 s after the car is switched off, so the device stays onroad while the car's
ECUs go quiet within about half a second, and "CAN Bus Disconnected: Likely Faulty Cable" showed for the whole tail at
every park (45: 151 s, 4f: 53 s; bugs-logs finding 5). That teaches the driver to ignore it when it is real (45--16
06:41:21, the TI reboot at 17 mph).

- For param 265 selfdrived drops canBusMissing and canError (`selfdrive_hooks.ParkedOffTail`, one guarded call in
  `selfdrived.step` right after `update_events`) once every panda has shown ignitionCan false for 0.2 s
  (`PARKED_OFF_DWELL_NS`; the car says ignition off on CAN, 0x9E 6 -> 2, before going quiet), in P at a standstill (the
  carState kept from before the CAN went quiet), never while enabled, and for at most 300 s (`PARKED_OFF_MAX_NS`), after
  which a cable fault with the car on shows again. When the device goes offroad is unchanged (hardwared, from the ignition
  line); controlsMismatch and every other event stay.
- Only after a switch-off: ignitionCan must have fallen, seen in P, within 1.5 s (`PARKED_OFF_CLEAN_NS`) of carState's
  last valid CAN. The car reports ignition off on a live bus: carState's CAN went invalid 0.87 s (45--16) and 0.91 s
  (41--16) before ignitionCan fell, and 0.15 s after it (4f--14). A lost CAN or harness with the car on clears
  ignitionCan only by the panda's timeout (its fourth 1 Hz tick without an ignition frame, 3-4 s), so its "Likely Faulty
  Cable" alert stays (a safety judge's finding; the first version hid it for up to 300 s, and after a shift to D too).
- 0.2 s, not 2 s: the alert's 1 s creation delay ran out 0.47-1.5 s after ignitionCan fell (41--16 06:43:27.0, 45--16
  06:41:41.3, 4f--14 20:15:04.4), so with 2 s it would still flash for 0.5-1.5 s at every park. Replayed on those three
  parks (`logs/tools/build-arming/tail_replay.py`): without the filter the alert starts at exactly the logged times and
  stays to the end of each replayed window (151 s on 45, 53 s on 4f; the 41 window ended after 73 s), with it never; the
  45--16 mid-drive alert at 06:41:21.3 is unchanged. The same with the switch-off check
  (`logs/tools/integrate/r16a_tail_replay.txt`).
- **First drive:** switch the car off in P: the screen stays on for a minute or two without "CAN Bus Disconnected".


## Brake, CANCEL and PCM drops while engaged: the latch stays, no Controls Mismatch (2026-12-15)

For the TI + radar emulation car with openpilot longitudinal (param 265, `starpilot/car/mazda/aol.long_withdrawal_owner`).
The panda withdraws LONG on the PEDALS frame that carries the brake, the CANCEL's cruise drop or the PCM's own cruise
drop, and pandad publishes that before carState has parsed the same frame.
- Card (`transport_pause.TransportPauseFeedback._native_long_withdrawal_lateral_current`): Ford-shaped exemptions keep the
  AOL latch when the panda withdraws LONG before carState shows the brake, CANCEL or PCM drop, only with MAIN on, in D, and
  the doors and belt closed (`aol.long_withdrawal_context`, `long_withdrawal_shown`). Genuine faults still reset: rx
  invalid, heartbeat lost, relay or blocking faults (also only in the newer pandaStates), LAT denied, a wire older than
  200 ms, another panda serial, R/N, MAIN off, a door, the belt, any soft or immediate disable event. Replay
  (`inv-aol-always/replay_batch.py`): the logged latch drops at 45--5 06:31:00.868, 45--6 06:32:08.469 and 45--14
  06:40:10.804 are gone.
- selfdrived (`ordinary_native_long_withdrawal`): that race is an ordinary disengage for at most 200 ms
  (`aol.LONG_WITHDRAWAL_CONFIRM_NS`, from the withdrawn wire's stamp); still unconfirmed after that it is critical as before
  (`aol.long_withdrawal_unconfirmed`, OR-ed into `lost_permission`; a held gas postpones it to the release). A
  longitudinal-only engagement (lateral paused, or the TI faulted, 42--12) is covered too, with the panda's own health in
  place of the TI's steerFaultTemporary. Replays (`inv-cpu/bench.py`): no critical at 46--2 12:22:09.956 or 42--12
  12:13:55.560, the normal pcmDisable / pedalPressed disengage instead.
- A MAIN off -> on arm survives selfdrived's older idle step for one axis lifetime (30 ms;
  `aol.prior_main_off_intent_current`, GM's rule for this car): 41--8 06:34:42.667 armed for one card step and was reset
  at .677; now it holds.
- Not done: R2b (see the build section above). Re-scan new drives with `logs/tools/build-withdrawal/lat_denied_scan.py`.


## Radar emulation: the car's cruise while openpilot is not commanding it; CANCEL in step with the car (2026-12-15)

`opendbc/car/mazda/pcm_cruise.py` and `buttons.py`, gated on `ti_re_qualified(CP)` (AOL on or off).
- With the stock radar silenced openpilot's CRZ_INFO/CRZ_CTRL are the PCM's ACC master, and standby frames with the cruise
  engaged let the PCM drive on its own toward the set speed. When openpilot is engaged but not commanding (a gas override,
  a paused longitudinal axis, MrccSwitch's inactive window), moving or with the gas pressed, the frames now say "ACC
  active, neutral" (KEEPALIVE: CRZ_INFO ACC_ACTIVE 1, ACCEL_CMD 0, no stop or hold bits; CRZ_CTRL CRZ_ACTIVE 1, the
  engaged profile, ACC_ACTIVE_2 0 under the gas), as the stock radar does (20 logged episodes), and the gas is acted on in
  the cycle carState shows it (P7). Only while `PandaControls` says the panda allows CRZ_ACTIVE; otherwise standby as
  before. Replay of 4f--8 20:09:03.870-04.830: standby CRZ_INFO 48/48 -> 0/48.
- When openpilot lets go of a cruise it was running, while moving and without the brake: KEEPALIVE from the first frame, a
  CANCEL from 0.2 s, presses at most every 0.3 s until PEDALS shows the cruise off, none after 1.5 s (carlog
  `mazdaEmulationCruiseDropFailed`), keepalive until 1.8 s (the panda can drop controls_allowed from 2.0 s after pandad's
  heartbeat stops saying engaged), then standby as before. Nothing at a standstill. Replay of 41--8: CANCELs at 54.820,
  55.126, 55.426, 55.730, each just after a car frame.
- `buttons.CruiseButtonSync`: a CANCEL goes out only in the control cycle that received a car CRZ_BTNS frame, with its
  counter + 1, while PEDALS shows the cruise engaged and both frames are at most 40 ms old, CAN valid, no brake within
  0.3 s, no press within 0.3 s, and no driver button in that frame or within 0.3 s of one. Used by the drop above,
  MrccSwitch (both stages) and `cancel_stuck_mrcc`; the MRCC-master `CC.cruiseControl.cancel` path and RES keep their
  frame % 10 timing (O7). The only openpilot CANCELs on the device (4f--8/9) collided with the car's frames 249 of 251
  times; in replay 0 of 4.
- Lateral-only driver allowance 8 instead of 15 (`CarControllerParams.STEER_DRIVER_ALLOWANCE_LAT_ONLY`, both TI channels): replay of
  45--12, driver opposing 20-24 units: mean command 279 -> 213 counts, 400+ counts 16 % -> 0 %; resting hands unchanged.
- A wheel speed of raw 0xFFFE/0xFFFF (the 60-70 ms shutdown bursts in park) reads as ENGINE_DATA's speed only while
  ENGINE_DATA says the car is stopped; moving it passes through, so a wheel-speed fault stays loud. Each TI fault and its
  violation code is logged once (`mazdaTiFault`, and a "running" line when it recovers); nothing reads it.


## CPU: card/selfdrived per frame, athenad, the CPU clock log (2026-12-15)

With always-on lateral card ran 63-69 % and selfdrived 57-63 % of a core (38-42 / 32-35 % without it, route 23), and
93-99 % on the drives where the big cores ran ~1.65x slower (41, 49: every System Lagging onset). Nothing here changes
what card or selfdrived publish: recorded whole segments are byte-identical before and after (`inv-cpu/bench.py compare`;
the CPU package on 6 segments, 68,307 frames; the integration's own CPU commit on 9 segments, 101,767 frames).

- **Once per drive, not per frame** (R7). Card freezes its CarParams at its first step (`card.guard_car_params`; every
  write is in `Car.__init__`) and checks at every later step that it is unchanged (a write is seen from the next step on
  and logged as `card.car_params_changed`); selfdrived freezes the reader it loads (`opendbc/car/frozen_params.py`). For
  that one object `starpilot/aol/preload.py` memoizes ~45 pure CarParams predicates of every brand (`STATIC`), and
  config_cache / the AOL policy cache use its bytes; any other CarParams (a test's builder, a copy) runs the original code.
  Rules for later merges: never write card's CarParams outside `__init__` (`test_frozen_params.py` checks card.py by AST;
  with `FROZEN_PARAMS_VERIFY=1` any use after a write raises), and only pure functions of CarParams go in `STATIC`.
  `intent_companion.restricted_by` returns the stored intent itself when the newer sample restricts nothing (it was a
  `dataclasses.replace` copy), and `selfdrived._expire_axis_source` compares intents by identity
  (`aol_publication_retained_intent is intent`): only an expired-source step that re-accepts the same sample can see a
  different result (same values, output withdrawn either way). Keep both in mind when merging Dom's intent code, as well
  as keeping SafetyState and PandaSlot frozen and the received pandaStates immutable (the integration's memos).
- **No first-use import mid-drive** (P4). `preload()` imports the target of every function-local import of card,
  selfdrived, controlsd and the AOL modules at process start: the first CANCEL of a drive imported a Hyundai module in
  selfdrived (39.5 ms at 40--48 19:37:57.969, the Controls Mismatch; 26.9 ms at 41--6), card's first control step FLM
  (43 ms in replay of 41--0). A new function-local import there must be added to `preload.MODULES` (`test_preload.py`
  fails otherwise).
- Also: `MazdaStockCardIntent.update` reads CS through a view instead of copying it; selfdrived asks the cancel and
  below-engage exceptions only with their event, imports `_decide_aol_axes`' helpers once, checks its model/DM inputs and
  the reverse pause once per frame and its source-deadline eligibility once per drive; card and selfdrived scan each
  managerState once (2 Hz); card validates the safety wire once per step. The integration added: the wire's inventory
  match (`runtime.native_inventory_matches_cp`) and `transport_pause._configured_transport_native`'s two panda scans once
  per message for the frozen CarParams, no copy of an unchanged intent in `intent_companion` (`restricted_by`), and
  cheaper Mazda hooks. `test_frame_cost_equivalence.py` compares each with the work it replaced.
- **Measured** (x86, 45--8 / 4f--3, pinned, minimum of 6 interleaved runs, AOL on/off from the same tree,
  `logs/tools/integrate/rank_final_*.txt`): card 1.49 / 1.50 (9ecb1b6fd 2.00 / 1.99), selfdrived 1.63 / 1.64 (2.13 / 2.14).
  The CPU package alone measured card 1.47 / 1.48 and selfdrived 1.70 / 1.71 this way; the four packages merged before the
  integration's CPU commit 1.73-1.81. The spec's limits were card <= 1.6 and selfdrived <= 1.7 after integration.
  Those two segments are engaged. In lateral-only windows (41--6, 45--2), now the common state, card measured 1.57-1.59
  (9ecb1b6fd 2.08-2.10) and selfdrived 1.85 (2.36-2.38); idle with MAIN on (41--12) 1.56 / 1.74
  (`logs/tools/final-realworld/rank_summary.txt`). The per-frame saving (25-30 %) holds in every state; selfdrived's
  lateral-only path is the next CPU target (check procLog in lateral-only stretches on a drive).
- **Settings once a second** (O11): card's and selfdrived's params threads read the AOL settings (about 20 param files)
  at 1 Hz instead of 10 Hz, so a changed AOL setting is in effect within 1 s (was 0.1 s).
- **athenad and the uploader** (R8). The backend accepts this device's websocket and drops it 0.1 s later (or
  refuses upload_url): athenad reconnected every ~2 s forever, at ~50 % of a little core, and the uploader rescanned
  the log root every ~3 min. Now a session shorter than 60 s counts as a failed attempt (backoff up to 128 s, about
  one attempt a minute; a session of 60 s or more resets it, so a healthy server after a network change reconnects at
  once), logs are forwarded only after 10 s on a connection, the swaglog scan reads the provider config once, the
  upload threads subscribe to deviceState only when an item arrives (and then wait for it before the metered check),
  the JWT key is parsed once per Api, and a 4xx from upload_url (not 429) waits 30-35 min. The logs now say why:
  `athenad.ws_recv.server_close` (code, reason), `athenad.main.short_session`, `upload_failed` with "HTTP <status>".
- **CPU clock diagnostics** (R14), log only: hardwared logs `cpu_freq_state` after every `set_power_save` and once a
  minute onroad: policy0/policy4 governor, scaling_max_freq, scaling_cur_freq, cpu4-7 online, and each devfreq
  device's governor and frequency. On a normal drive policy4_max_freq should read 1689600 (the onroad cap); a slow
  drive with a different picture is the lead for the 1.65x state. The cap itself is unchanged.
- The numbers behind this section: `logs/tools/build-perf/` (rank, equivalence, sweep logs) and `logs/tools/integrate/`.


## StarPilot 7: the first drives and what changed after them (2026-11-25, PC session)

The owner's findings after the first sp7 drives (routes `0000000a--0fb6848ddf` and `0000000b--62399ad21f`, 7 min
each, in `/data/media/0/realdata`; the new tree logs there, not to `realdata_konik`): low-speed steering over-tuned,
highway steering in an over-steer/correct loop, the long-switch icon gone, emulation not always in Experimental Mode.
Baseline: the old branch's `000000ca`/`000000cb` (2026-11-23). Measured from the rlogs (lateralTorqueParameters,
lateralDelay, controlsState.lateralControlState.torqueState):

- **Lateral delay.** Both sp7 drives ran on `lateralDelay` 0.535 s, "unestimated", the whole time. The old branch ran
  on its learned 0.216 s (std 0.007, 50 blocks) plus 0.1 s lateral smoothing = 0.316 s into the model and the
  controller. 0.11's lagd starts at steerActuatorDelay + 0.2 (the fork's 0.335 gave 0.535), learns only above 50 mph
  (the old one from 15 m/s), and its version bump threw the old estimate away. On the sp7 highway stretch the wheel
  wove about 4 deg at roughly 1.7 Hz with the model's own desired lateral accel oscillating with it; the old routes at
  the same speeds are smooth. Fix: the TI's steerActuatorDelay is 0.115, so lagd starts at 0.315 s (the old total)
  until it learns its own.
- **Controller.** The device has `LateralControllerSelection` = `{"MAZDA_CX9_2021": "starpilot"}`, saved between the two
  drives: `0a` ran Dom's standard controller (torqueState version 1), `0b` the StarPilot one (version 2). The StarPilot
  controller (starpilot/lateral/hkg_torque_policy.py, GenericTorquePolicy for this car) is StarPilot 6's controller
  almost line for line (flat KP 0.6, KI 0.35, LOW_SPEED_X/Y, MAX_LAT_JERK_UP, the unwind and center-chatter logic),
  but the port hooked the Mazda TI shaping only into the standard path, so `0b` ran with no error scale (about 5x the
  old P at 5 m/s) and no speed shaping of latAccelFactor/friction. Note: StarPilot 6's SteerKP toggle pinned the KP
  at a flat 0.6 every frame (controlsd), so its P per m/s^2 of error was (0.6 + LSF) * scale: 1.13 at 5 m/s, 1.08 at
  7.5, 1.11 at 10 and 13.5, 0.76 at 20, 0.63 at 30; the port's sp6_effective_gain had dropped the division by KP.
  Fix: GenericTorquePolicy applies the TI speed shape and StarPilot 6's error scale exactly as the old controller did,
  the StarPilot controller is this car's default, and the standard controller's conversion uses the corrected gain.
  Both are selectable in Dom's settings ("Steering Controller": StarPilot Controller = the StarPilot 6 tune, Stock
  Controller = 0.11's controller with the converted shaping).
- **Live learning.** torqued's `useParams` was true, but its filtered values were still the CarParams ones (calPerc
  9-25), and FLM (steerlearnerd, `starpilotLateralState.learningEvidence`) only recorded: neither changed the drives
  yet. The old branch never fed the live tune to this car. Learning is now off by default for the Mazda TI (Dom's "Use
  StarPilot Auto Learn" row turns it on per vehicle; learning_preferences.py).
- **Experimental Mode under emulation.** The planner follows `selfdriveState.experimentalMode`, which with Dom's
  Conditional Mode on (its default, Automatic, whenever `ConditionalModeConfig` is absent, as on this device) is
  Conditional Mode's own decision; the car controller picks emulation from the raw ExperimentalMode param. Fix:
  selfdrived publishes the hybrid master choice as the planner's mode for hybrid long
  (hybrid_buttons.planner_experimental), StarPilot 6's forced CEStatus.
- **Icon.** The device's screen is the StarPilot shell (starpilot/ui/runtime_app.py, large layout on the tizi); it
  uses the stock AugmentedRoadView only as a camera/model painter, so the stock HUD's icon hook never ran. The shell
  now draws it from its extra overlays, left of its steering wheel (or in the wheel's place when hidden), not under an
  alert (onroad_mazda_hybrid.render_shell). `/dev/shm/params/dx` was missing only because the device had rebooted.

**Second drive (route `0000000e`, 2026-11-25 22:23, build 4c026b03).** lagd learned 0.208 s within minutes (the old
branch's 0.216), the StarPilot controller ran with the TI shaping, fixed tune (useParams false). Rocking in the
0.8-3 Hz band, median angle rms per 4 s window: 0.75 deg at 45-56 mph and 0.48 at 56-67 (old branch 0.19 and 0.15;
the first sp7 drive 1.9 and 2.7); from 67 mph equal to the old branch. The owner felt it around 22:26 and it stopped
when the driver held the wheel. Everything in the loop was 2-3x the old branch at 45-67 mph: the model's desired curvature
(0.039 vs 0.017 m/s^2), the controller output (0.071 vs 0.022), the car (0.069 vs 0.022). The one loop difference left
was openpilot 0.11 dropping the 0.1 s lateral smoothing (modeld's desired-curvature filter plus the same 0.1 s on the
model's and the controller's delay). starpilot/car/mazda/model_smoothing.py restores it for the TI through the hook
modeld and controlsd already call for the Kona (hyundai/model_smoothing.py), so this needs no edit in either file
(modeld.py carries only the wiper gate, `starpilot/car/mazda/wipers.py`; it is hash-pinned by FLM's
producer_clock_equivalence). The amount is the owner's to tune: Toggles, "Steering Smoothing"
(MazdaLatSmoothSeconds, 0.01-0.10 s in 0.01 s steps, default 0.05 s, half of StarPilot 6's), read when modeld and
controlsd start. The stepper subclasses InitialCruiseSpeedControl so the StarPilot shell's settings adapter shows it. Scan script: PC scratch osc_scan.py (band-passed angle/output/
desired per 4 s window, episodes with wall-clock times).

**Always-on-lateral (2026-11-27, branch `sp7-mazda-aol`).** Dom's Mazda AOL admitted only an unmodified GEN1
(param 0, stock ACC). It now also admits this car's configuration, GEN1 + Torque Interceptor + radar emulation (with
or without hybrid long), safety param 265, in all three layers:
- Panda (`opendbc/safety/modes/mazda_stock_aol.h`, `mazda.h`, flag `mazda_aol_ti_re`): MAIN and the cruise state come
  from PEDALS (the radar's CRZ_CTRL is silenced), so the main-edge, boot and engagement grants run from the PEDALS
  branch; the stock EPS's LKAS_BLOCK is not a source (set below about 45 km/h, where the TI steers); permission:
  lateral = request & 1 with MAIN, gear D and no camera fault, and either controls_allowed or (token and moving);
  longitudinal = request & 2 with controls_allowed (no motion gate: stop and go). The bus-1 CRZ_CTRL engagement rule
  is limited to the radar interceptor. Tests: `safety/tests/test_mazda_ti_aol.py`. Firmware rebuilt.
- pandad (`starpilot/car/mazda/aol_policy.h`: param 0 or 265). pandad is compiled; it was rebuilt ON THE DEVICE in a
  scratch clone (`git clone --shared /data/openpilot /data/aolbuild`, then `scons openpilot/selfdrive/pandad/pandad`
  with /usr/local/venv/bin on PATH), never in /data/openpilot. Dom's prebuilt pandad came from a laptop build (clang
  18, shared libusb from a newer vendored package); the device has clang 20 and the vendored libusb as a static
  library only (SConstruct: "older device venvs still have static .a only"), so the binary is not byte-identical, but
  the pandad symbols match and mazda_aol_param disassembles to `param == 0 || param == 0x109`. `test_aol_protocol`
  built and passed on the device.
- Python (`opendbc/car/mazda/stock_aol.py` qualified = stock_qualified or ti_re_qualified; `car/mazda/aol.py`).
- Prerequisite on the car: Vehicle Selection must be Automatic. Dom refuses AOL on a fixed (forced) fingerprint, and
  the device had `VehicleSelection` = MAZDA_CX9_2021 since the port; the car's FW fingerprints exactly as
  MAZDA_CX9_2021 (checked against route 00000010's carFw). With the forced selection nothing of this is active.
- AlwaysOnLateral was already 1 on the device, so AOL is live from the first drive after the selection change.
- Firmware build gotcha: the documented recipe must also put the tree's own `opendbc_repo` first on PYTHONPATH; a venv
  from another worktree resolves `opendbc` (and the safety headers the panda build includes) to that worktree.
- To check on the car: arming on a MAIN off->on press; steering below 28 mph and at a standstill while engaged;
  stop and go in emulation; brake drops longitudinal and keeps lateral; MAIN off while emulation is master ends
  AOL (the emulated CRZ_CTRL echoes CRZ_AVAILABLE from PEDALS; the hand-back after the disengage bounds it, but no
  drive has turned MAIN off during emulation yet).

**Lower Minimum Set Speed (2026-11-26).** On the StarPilot 6 fork the toggle only ever worked with plain radar
emulation (8a17f8aa2 made hybrid long ignore it); on sp7 nothing read it. It works again while openpilot's emulated
radar is the ACC master: starpilot/car/mazda/low_set_speed.py tells card's cruise helper to own the set speed
(VCruiseHelper.owner_set_speed): seeded from the PCM's speed when emulation takes over, stepped by SET+/SET- down to
V_CRUISE_MIN (8 km/h), back to the PCM's speed when MRCC takes over (a disengage always hands back). MRCC itself keeps
the car's 19 mph floor; no software can change that. Untested on the car: cruising far below 19 mph with no lead
(the PCM's reaction is unknown; the old fork had the same exposure).

Also fixed the same day, from an audit of the port: card now sends inactive frames on any invalid carControl while
radar emulation is configured (Dom sends nothing then, and a bus fault anywhere left the PCM without its ACC frames
and the radar without tester-present; ti_startup.inactive_keepalive); the hybrid button ignores a press while CAN is
invalid (a stale DISTANCE_MORE could read as a long press on recovery); the tools in `tools/mazda/` import again
(opendbc's `get_raw_value` moved onto `Signal`); the Wipers Mean Rain text no longer promises weather offsets; the
dead `'mazda'` in `learning_allowed`'s native_brand was reverted (a Mazda's policy is 'generic', which returns first).

Open from that audit (not done; each needs its own change and a drive):
- Done on branch `sp7-mazda-safety` (not driven yet): the panda now checks the GEN1 TI command 0x249 on bus 1 (same
  decode as 0x243, 0 without controls_allowed, |cmd| <= 800, its CHKSUM copy must equal the command; no rate check,
  the TI legitimately jumps from 0 to the LKAS command) and allows the radar programming-session request only with
  controls_allowed (default session and tester-present always). The hybrid takeover asks for it only while engaged,
  except that after a disengage mid-takeover the arbiter's debounce and dwell keep SILENCING asking for up to ~3 s
  (the panda now drops those; if the radar had ignored the first request this ends in a silence timeout, takeovers
  off for the drive, instead of silencing the radar while disengaged). CarInterface.init()'s non-hybrid silence goes
  out before ControlsReady, in ELM327 mode, so it is unaffected. Replayed against the 81 sp7 segments in
  `logs/sp7`: no frame the car sent would have been blocked that 0x243's check did not already block. Tests:
  `TestMazdaTiRadarEmulationSafety` in test_mazda.py (the full car-safety suite for param 265). Firmware rebuilt.
- Firmware build, reproducible: from the repo root, `scons -f <file containing SConscript('panda/SConscript')>
  panda/board/obj` with the venv's arm-none-eabi-gcc 13.2.1 and a fresh `.sconsign.dblite` (a stale one keeps the
  old gitversion.h). Building from `panda/` embeds `./board/...` paths instead and does not match. The firmware the
  port committed was built with one line different from its committed mazda.h: `gen1 = GET_FLAG(param, FLAG_GEN1);`
  instead of the GEN1-by-default line (byte-identical otherwise); it changes nothing for param 265.
- Still open, reported only: the GEN2 ignition rule (0x274 data[5] & 4, ignition.h) runs on this GEN1 car; on the
  drives it agrees with 0x9E except at shutdown, where it stays on ~0.8 s longer (ignition_can flips per frame in
  that window); harmless here because the harness ignition line is high throughout. The bus-1 CRZ_CTRL rule
  (mazda.h rx hook, any config) is a radar-interceptor leftover: bus 1 on this car carries only TI_FEEDBACK and
  diagnostic traffic, so it is dead code; it is gated on radar_interceptor (mazda.h rx hook), so 0x21c on bus 1
  no longer drives controls_allowed in any other configuration.
- Hazards do not hold the RES spam while MRCC is master (carcontroller RES path), unlike the emulation path.
- Other writers of ExperimentalMode switch the ACC master too (Dom's Conditional Mode commit writes it as its
  baseline; the onroad experimental button). With the planner now following the master this stays consistent, but
  a dedicated param would make the master independent of them.
- Dead code for this car: the Python side was removed on 2026-11-27 (see the section at the top). Still there:
  plain radar emulation without hybrid (the EcuDisableFailed path, reachable if MazdaHybridLong is turned off) and
  the firmware side (mazda.h's GEN2/GEN3, RI, no-FSC and no-MRCC modes, the 0x274 ignition rule). The stock AOL
  pieces stay (Dom's tests depend on them).
- selfdrived always initializes through its 6 s timeout with the TI (CarState invalid until ControlsReady).
- FLM: the TI speed shaping rewrites torque_params each frame below 21 m/s, which resets FLM's baseline; moot while
  learning is off (the new default), but FLM cannot hold an effect on this car if it is turned on.

Analysis scripts used for the above (lat_summary.py, trace.py, delay_flm.py) were PC scratch tools; the same reads
are easy with `openpilot.tools.lib.logreader._LogFileReader`.


## The StarPilot 7 branch: `sp7-mazda-long-ti1` (made 2026-11-24)

The fork's work re-ported onto StarPilotHQ/StarPilot branch `Dom` ("StarPilot 7.0", openpilot 0.11.2 base, the
big model, prebuilt). Read this before anything else on that branch; `mazda-long-ti1-testing` stays the StarPilot 6
branch and is untouched.

**How the branch was made.** Dom's own history could not be pushed to this fork (GitHub refuses it: old Dom commits
point at Git LFS objects that live only in StarPilot's repository), so the branch starts from a single root commit
holding the tree of Dom at `2c9a556f` (2026-11-17), and the port sits on top as ordinary commits. Later Dom changes
come over as diffs against that root (the Dom commit is fetchable from this fork by SHA, `git fetch origin 2c9a556f`;
the two repositories share GitHub's object store), never as a `git merge`.

**What carried over (and how it moved).**
- opendbc Mazda: the Torque Interceptor, radar emulation, hybrid longitudinal, the body inputs, the DBC decodes,
  the tests. Dom's car code no longer takes StarPilot toggles and no longer returns a StarPilot car state, so the
  car state keeps the body inputs as attributes and `openpilot/starpilot/car/mazda/dashboard.py` publishes them on
  `starpilotCarState` (fields renumbered @40-@46; `openpilot/cereal/gen/cpp/custom.capnp.*` regenerated).
  Upstream's flag class is `MazdaFlags`; ours is the same enum under both names. The wheel's RES/SET+ and SET- now
  always raise accelCruise/decelCruise button events, as every Mazda on Dom does.
- The panda safety (`opendbc_repo/opendbc/safety/modes/mazda.h`): our TI/RI/RE/hybrid modes plus Dom's stock
  always-on-lateral hooks, which only arm for an unmodified GEN1 (safety param 0). Unlike upstream, a flagged
  configuration keeps its transmit tables when the AOL alternative experience is set. The firmware was rebuilt for
  every variant in `panda/board/obj/` (debug cert, as Dom ships it); pandad flashes on the signature mismatch at
  the first boot. The Mazda CAN-ignition exception (0x9E) lives in `opendbc_repo/opendbc/safety/ignition.h` on
  Dom and is intact; the GEN2 one (0x274) was added there.
- Params: Dom's compiled `libparams_c.so` does not know our keys (TorqueInterceptorEnabled, RadarEmulationEnabled,
  MazdaHybridLong, the body-input toggles, MazdaHybridMaster, TetheringEnabled, EcuDisableFailed), so the
  header-only fallback was re-done on Dom's ctypes `Params` (`openpilot/common/params.py`): the same `<params>/dx`
  file store as the StarPilot 6 fork, so the device's settings carry over, plus the StarPilot 6 era names
  (`get_int`/`put_int`, `*_nonblocking`). Keys declared in `params_keys.h` with a CLEAR_ON_* flag are not served.
- The hybrid mode switch: Dom has no CEStatus; the distance-increase button now flips the stock `ExperimentalMode`
  param (long press toggles, a tap leaves emulation), and the car controller reads that
  (`openpilot/starpilot/car/mazda/hybrid_buttons.py`, run from card.py's Mazda branch). Conditional Experimental
  Mode's automatic triggers never touch it. The horn-tap bookmark is counted in selfdrived from
  `starpilotCarState.hornPressed` (the port first published `userBookmark` from card, but the UI publishes that
  service too, and msgq's second publisher raises on send, which would have taken card down; fixed 2026-11-25).
- Steering: the TI ceiling (700/800) and the speed-shaped plant moved to `openpilot/starpilot/lateral/
  mazda_ti_shaping.py` and Dom's `latcontrol_torque.py`. Dom's controller has no low-speed curvature factor; it
  raises the proportional gain itself (KP_INTERP, 14x at 5 m/s). The fork's low-speed error scale was tuned
  against the old factor, so the port converts the fork's *effective* gain (a flat 1.2-1.5x of the highway gain
  from 5 to 13.5 m/s, 1.0 from 30 m/s) onto Dom's schedule (`mazda_ti_error_scale`). This has not been driven:
  the first drives should be compared against the fork's routes with `ti_steer_report.py`. The steer-limit
  classifier (`openpilot/starpilot/lateral/steer_limit.py` since 2026-11-27) is wired into Dom's controlsd behind
  the same toggle (read at startup).
- The learned tune: Mazda is admitted to torqued (`ALLOWED_CARS`) and to StarPilot's `learning_allowed`, so the
  live tune reaches the controller on every drive without Force Auto Tune; this was the open finding on the fork.
  Dom reads the Force Auto Tune files directly, so the fork's cache-reader fix is not needed there.
- selfdrived: TCS off (espDisabled) filtered unless MazdaTcsOffAlert, read with the other params. modeld: the
  wiper gate (no automated lane change while wiping, none for 3 s after the washer) is applied to Dom's
  `auto_ready` through `openpilot/starpilot/car/mazda/wipers.py`; modeld subscribes `starpilotCarState` for it.
- UI: the eight Mazda toggles and the Steering Smoothing row sit in Dom's Toggles page, shown only when the car is a
  Mazda (defined in `openpilot/starpilot/ui/mazda_toggles.py` since 2026-11-27). The hybrid master
  icon draws left of the experimental-mode button (`openpilot/starpilot/ui/onroad_mazda_hybrid.py`). The hotspot
  Off/Always/Onroad modes, the NAT rules and the "share cellular unless on a comma SIM" rule were re-applied to
  Dom's network widget and Wi-Fi manager. The build-metadata fallback in `openpilot/common/version.py`.
- Tools: `openpilot/tools/mazda/` and `openpilot/tools/mazda_sim/` as they were (imports checked); this file and
  CONTROLLABILITY.md.

**Upstream conventions the port had to meet (and the tests that enforce them).**
- A stock GEN1 runs with safety param 0 on openpilot 0.11: the panda now treats 0 as GEN1, and the interface sets
  the GEN1 bit only together with a fork flag (TI, RI, RE, NoMRCC, NoFSC), so a stock car stays `qualified()` for
  StarPilot's AOL and the firmware's TI bus switch still sees GEN1|TI. The fork's steerActuatorDelay (0.335, 0.115 since 2026-11-25) and
  "no dashcam-only" apply with the Torque Interceptor toggle; without it upstream's 0.1 and dashcam rule hold
  (the GEN2/GEN3 platforms steer only through the interceptor anyway).
- `CarParams.vEgoStarting/vEgoStopping/startAccel/startingState` and `longitudinalTuning.kpBP/kpV` are deprecated
  on 0.11 (`ret.deprecated.*`, unused): the emulation's resume threshold lives in the car controller
  (`RADAR_EMULATION_V_EGO_STARTING`), and its longitudinal loop runs on the I term and feedforward only, as every
  car's does on 0.11. The stop-and-go feel of the emulation is on the "needs the car" list for that reason.
- `CAR.with_flags()` is gone; the GEN1/GEN2/GEN3 sets are built from the platform configs.
- Dom's Mazda tests feed a fixed frame set and enumerate every platform as a stock GEN1: the harness now also sends
  the body-input messages the fork reads (TURN_SWITCH, MSG_05, MSG_11, EPB, TRACTION), the dashboard camera and
  the blind-spot test enumerate GEN1 only, and the stock-AOL safety test encodes this fork's policy that a flagged
  safety word keeps its own transmit table (upstream empties it under the AOL experience).
- Dom's card initializes the car interface, and so signals `ControlsReady`, only once CarState is valid with no
  bus timeout ("keep stock ECU output intact until CAN and controls are ready"). With the Torque Interceptor
  that never happens on its own: its feedback (TI_FEEDBACK, bus 1) exists only once pandad has set the Mazda
  safety mode with the TI flag, which routes bus 1 to the OBD-C port, and pandad waits for `ControlsReady`.
  The first drive on this branch sat in `elm327` safety with "CAN Bus Disconnected: Likely Faulty Cable".
  `openpilot/starpilot/car/mazda/ti_startup.py` lets card initialize on the car bus alone while bus 1 is the
  only silent parser, which is what the fork's previous base did implicitly (it set `ControlsReady`
  unconditionally once selfdrived had initialized). The same gate also wants a valid `carControl`, which
  controlsd marks valid only with a valid CarState, so during that startup the message's liveness stands in.
  After the init Dom's card also sends controls only with a valid `carControl`; the interceptor reports only
  once it is addressed, so during the same pending state card applies an inactive CarControl (Dom's own
  keepalive pattern) until the feedback arrives. Verified on the CX-9 on 2026-11-25: with d8590976 the alert
  is gone and the interceptor reports.
- Verified here (x86 builds of the libraries, restored to the device's aarch64 binaries before the commit): 482 tests
  in the Mazda, params, controller, card-hook, steer-limit, tethering and prime-state suites and 85 in Dom's Mazda
  safety, params, torque-controller, CAN-subscription and cache suites. Dom's AOL deadline test needs the acados
  solver, which was not built here.

**Not carried, and why.**
- The rain driving offsets from the wipers (WeatherChecker.apply_wipers): Dom has no weather driving offsets
  to attach them to; the lane-change half of "Wipers Mean Rain" is there.
- Lower Minimum Set Speed's StarPilot params part (redneckCruiseAvailable / pcmCruiseSpeed): Dom moved
  `get_starpilot_params` out of opendbc. (The toggle itself works again since 2026-11-26, low_set_speed.py.)
- The install-backup changes (offroad hold, no git history), the Galaxy dashboard stats and params fix, the
  lateral_maneuvers tool edits: Dom's replacements of those modules are different code.
- card.py's strip-the-long-flag fallback when the radar refuses to go silent (EcuDisableFailed): Dom has no
  such block; hybrid long never silences the radar at init, so it does not arise on this car.
- BlendedACC's reset on a mode change in longcontrol (radar interceptor path only).
- The StarPilot 6 `mici` (comma four) settings entries.

**Dom's prebuilt rules.** `prebuilt` is present, so the device never builds. Every commit that changes a
"protected" file (anything but .py under the UI/software/galaxy roots) must refresh the receipt, or Dom's fast
updater refuses the update: run `python3 openpilot/common/prebuilt_manifest.py .` after staging, then commit the
new `prebuilt.json`. Every committed shared library is aarch64; never commit a locally built one. After any x86
test build, check before committing that `git ls-files -z | xargs -0 file | grep ELF | grep -v aarch64` prints
nothing. The first push of this branch shipped the x86 `libqpOASES_e.so.3.1` from the test build: the device's
loader skips a library of the wrong architecture and reports it as missing, so every process that imports the
longitudinal MPC (the UI included) died on import and the boot logo stayed on screen until the file was restored
from Dom's snapshot. Dom's own channel-migration hook (Dom -> testing) was removed from the launcher on this
branch.

**Needs the car.** Steering feel at low speed on the new controller (above); the hybrid switch on the distance
button and the onroad icon; the horn bookmark; the hotspot modes; that the learned tune now shows `useParams`
on every drive (`tune_export.py`'s `ltp_use` column); that pandad flashes the rebuilt firmware once.

**Installing.** On the device: `cd /data/openpilot && git fetch origin sp7-mazda-long-ti1 && git checkout
sp7-mazda-long-ti1`, reboot. The first boot on the 0.11 base recalibrates and may take a few minutes.

## Rules the owner set

- Never push to `mazda-long-ti1`. All testing goes to `mazda-long-ti1-testing`, the only branch to push.
- Do not touch `mazda-hybrid-long`. Never force-push. Leave `stash@{0}` (a blocked lead-based WIP) alone.
- If something does not match, stop and report rather than guess.
- No model identifiers in commits or code.

## The device

- comma three on the car, SSH as `comma` at `192.168.50.226` on the home Wi-Fi (key `~/.ssh/comma` on the PC
  `LinuxSandwich`); on its own hotspot it is `192.168.43.1`.
- Logs: `/data/media/0/realdata_konik/<route>--<segment>/rlog.zst`, one segment a minute.
- The updater downloads and stages a push soon after it (UpdateAvailable=1, `/data/safe_staging/finalized`), but
  installs it at a scheduled restart, not when the car is switched off (checked on the device 2026-12-16):
  `/data/starpilot/software/auto-install/settings.json`, cron `0 0 * * *` in UTC, so 4:00 PM Pacific daily, and only if
  the car is parked and offroad in that minute (otherwise the next day). The owner can also install by hand from the
  device's software settings while parked. Check with ssh: `/data/openpilot` HEAD against the UpdaterNewDescription
  param. The restart kills a long tool running on the device: run it after the install.
- Running a tool over plain ssh: `cd /data/openpilot && source launch_env.sh && export PYTHONPATH=/data/openpilot`
  first (the system python has no capnp). A copy of a tool at `/data/<tool>.py` also works and survives updates.
  Long runs: `nohup ... > log 2>&1 &`; `tune_export.py` takes about 15 s per segment. `Params()` from such a
  shell reads `/tmp/params`, not `/data/params/d`: read the param files directly.
- The PC clone `~/openpilot` has the fork as `origin` with this branch checked out (no `mine` remote needed).

## Tools in `tools/mazda/`

- `tune_export.py`: per-route 20 Hz rows while engaged (steering, longitudinal, hybrid, body switches, the
  live tune, its gates: the toggles controlsd ran on from the logged toggle broadcast, the message's validity,
  torqued's inputs and the message interval) plus an events file. `--days N --out <new dir>`; it skips
  routes already in the out dir. Tar the dir and copy it to the PC.
- `can_census.py`: what is on the buses, with `--watch` (change timeline for addresses) and `--dump --window`
  (every frame of a stretch to a gzipped CSV).
- `can_dump_events.py`: a dump to a timeline of decoded-signal and undecoded-byte changes.
- `analysis/`: the offline readers used for the write-ups (see its README).
- `CONTROLLABILITY.md`: what each decoded CAN signal is, and what the fork now does with it.

## What changed this week (newest last)

1. TI ceiling 700 with a guard, speed-shaped lateral gain and friction for the TI, correct CX-9 wheelbase and
   mass, zoompilot's steer-limit classifier behind `MazdaSteerLimitClassifier` (off by default).
2. The resume-from-stop fix for radar emulation (keep the brake released until the car moves).
3. DBC decodes from two parked action recordings: light switch and lever, wipers and washers, horn, lock
   switch, window switch, wheel buttons, lane-keep and DSC OFF buttons, off-road traction button, lamps,
   reverse, parking brake, auto hold states, liftgate position, ignition bits.
4. Car state reads them: parking brake blocks engagement, liftgate counts as a door, TCS off is espDisabled
   (alert only with `MazdaTcsOffAlert`), blinkers from the stalk, hazards hold the hybrid resume, the
   lane-keep button is the LKAS button (and the camera's lane-keep state is ignored on TI cars), gear is kept
   through the gap between positions. Toggles `MazdaWiperWeatherMode` and `MazdaHornBookmark`. The custom
   car state gained six fields, so a device rebuild happens on first boot after the update.
5. The live-tune gate found and fixed (190f74d0, on the device since the evening of 27 Oct): the StarPilot
   process read torqued's cached `LiveTorqueParameters` with the wrong capnp struct, so `has_auto_tune` and
   `liveValid` were bits of the cache's timestamp. `read_live_torque_cache()` in `starpilot_variables.py` reads
   it as the event torqued writes, with a regression test. The export gained the `fat fato cust_laf cust_fric
   ltp_dt` columns and a `toggles` event; `analysis/gate.py` reads them.
6. Hotspot shares the LTE connection (1 Nov). Two commits. The first widened the forwarding rule (off only on a
   comma prime data SIM, `PrimeState.uses_comma_sim()`); harmless but not the cause here, since this device
   reports prime type 2 (lite) and forwarding was already on. The cause, from NetworkManager's journal: its
   shared mode runs dnsmasq fine (phones get 192.168.43.x) but every `/usr/sbin/iptables` call it makes fails
   with exit code 4, because that binary is the nf_tables build and the comma three's 4.9 kernel has no
   nf_tables, so the MASQUERADE rule never lands and nothing is routed out. `system/ui/lib/tethering_nat.py`
   installs NetworkManager's three rules through `iptables-legacy` (which works on this kernel) 5 s after
   tethering comes up and removes them when it goes down; the Wi-Fi manager logs a "tethering nat" event with
   the per-rule result. Unit tests in `system/ui/lib/tests/test_tethering_nat.py`. To confirm on the car:
   turn tethering on, join a phone; afterwards `grep "tethering nat" /data/log/swaglog.*` should show "added"
   for all three rules and `sudo iptables-legacy -t nat -S POSTROUTING` the MASQUERADE line while it is on.
7. Tethering by driving state (3 Nov, owner's request: hotspot on while driving, off when parked). The network
   panel's on/off toggle is now an Off / Always / Onroad selector on the existing `TetheringEnabled` param (0/1/2;
   the old Qt UI had the same values, the new UI had dropped it). `system/ui/lib/tethering_auto.py` runs on its
   own thread from the panel (built at UI start), every 2 s compares the wanted state (mode + `ui_state.started`)
   with the hotspot and switches on a mismatch, setting forwarding first; retries a non-taking attempt after
   20 s, waits for the Wi-Fi backend (`WifiManager.tethering_available()`), logs "tethering auto". Offroad the
   device leaves the hotspot and rejoins its saved Wi-Fi. Tests in `system/ui/lib/tests/test_tethering_auto.py`.
   The compact (comma four) UI is unchanged.

## Findings from the exports (3 days + today, 15 routes)

- The interceptor never faulted on the new ceiling; the guard dips within about a second. (The export used to
  count the TI's power-up frame as a fault; fixed.)
- Highway steering is unchanged by the torque change, as intended. Low speed is still too thin to judge: a
  town loop with hands off in turns is the drive that would settle it.
- Driver-pressed at low speed is real hands in sharp turns, not the sensor.
- The important one, now explained: the learned lateral tune (gain about 2.1 vs the fixed 1.76, offset -0.22
  m/s^2, both steady across days) reached the controller on 2 of 8 long drives (routes 58 and 61, from their
  first highway minute to the end: the controller latches the live values once taken). Mazda is not in
  torqued's `ALLOWED_CARS`, so the live tune applies only through Force Auto Tune, and that toggle has been ON
  since 2026-10-06 (`/data/params/d/ForceAutoTune` = 1, `ForceAutoTuneOff` = 0; the older export tool did not
  record those keys, which is why the snapshots looked identical). The toggle broadcast controlsd runs on
  (`starpilotPlan.starpilotToggles`) nevertheless carried `force_auto_tune` False on the drives without the tune
  and True on the two with it, and it flipped to False 90 s into route 61. Cause: `starpilot_variables.py`
  parsed the cached `LiveTorqueParameters` (a whole capnp *event*, as torqued writes it) as the bare
  `LiveTorqueParametersData` struct, so `has_auto_tune` was bit 1 and `liveValid` bit 0 of the cache's
  `logMonoTime`: a coin flip at every cache write (every 12 s of driving). `has_auto_tune` True hides Force Auto
  Tune, hence the random drives; the random `liveValid` also started torqued in decimated mode at random.
  Verified on the device by parsing the cache both ways, and by the re-export of routes 50-63 with the new
  columns (`~/tune_export_gate_20261027.tar` on the PC, `analysis/gate.py`): the toggle broadcast (`fat`) was 0
  for the whole of every drive without the tune and 1 for the whole of route 58; in route 61 it was 1 until a
  recompute 31 s in and 0 after, by which time controlsd had already latched the live values (first valid
  message at 15 s; engagement at 125 s). The message itself was valid from about 12 s into every route
  (`ltp_valid`, `pose_ok`, `lag_ok`, `cal` all 1.00), so validity never was the gate. Without the live tune the
  integrator holds the whole 0.23 bias and the gain is 20% lower:

  | route | build | fat | ff intercept | mean i | learned offset | verdict |
  |---|---|---|---|---|---|---|
  | 50, 52, 53, 54, 57 | 17c2993 | 0.00 | -0.04 .. -0.00 | +0.22 .. +0.28 | -0.21 .. -0.25 | not applied |
  | 58 | 17c2993 | 1.00 | +0.234 | -0.005 | -0.244 | applied |
  | 5b | 17c2993 | 0.00 | -0.007 | +0.245 | -0.220 | not applied |
  | 5d | 7f9512b | 0.00 | -0.008 | +0.219 | -0.215 | not applied |
  | 60 | 1230769 | 0.00 | -0.001 | +0.246 | -0.210 | not applied |
  | 61 | 07edfa1 | 1 then 0 at 31 s | +0.208 | +0.106 | -0.219 | applied (latched) |
  | 62 | 07edfa1 | 0.00 | -0.001 | +0.226 | -0.223 | not applied |

## Next steps

1. Done 27 Oct: the cache-reader fix and the export/analysis changes are pushed (190f74d0, d04f6aa4) and
   installed; after the reboot the device's toggle broadcast reads Force Auto Tune on and liveValid from the
   real cache. With the fix, Force Auto Tune ON makes the live tune apply on
   every drive as soon as torqued's message is valid, which is the "apply on every drive" option without
   touching `ALLOWED_CARS`. Adding `mazda` there would additionally show the torque-calibration progress in the
   UI and make the toggle moot; not required.
2. After the next drives on the fixed build: `analysis/gate.py` on a fresh export should show `fat` = 1 all
   route and the `ff_fit` intercept near +0.21 on every route; `ltp_valid` and `ltp_dt` (3.2-4.8 Hz is what
   controlsd accepts) cover the remaining gate.
3. A town-loop drive for the low-speed shape; then `lat_compare.py` on it. (Still open: the 2-9 Nov drives
   have under a minute of hands-off steering per state below 9 m/s.)
4. Auto hold at engaged stops: the export's `hold` column and the stop events' `auto_hold`/`hazards` fields
   are waiting for the first engaged stops on the new build.
5. Still unidentified: the three sensor-like bytes of 0x09e; the climate bits; `DOORS_LOCKED` is tentative.
6. Earlier open items: the panda GEN1 TI torque-check gap in `opendbc/safety/modes/mazda.h`; the owner
   confirmed the long press on the mode switch works.

## Export of 2-9 Nov (routes 82-99, `~/tune_export_smart_20261109.tar`; build 5547cf2 / 8338e42, same lateral code)

- **Live tune: fixed for good.** `gate.py`: Force Auto Tune reached controlsd (`fat` = 1) and the ff_fit
  intercept is +0.17..+0.28 ("applied") on all 15 routes with enough highway. Highway mean integrator fell from
  +0.21..+0.23 (October) to about +0.06, and steering-limit alerts from 24.6/h (October) to about 3/h.
- **Smarter Steer Limit Flag** (`MazdaSteerLimitClassifier`): off on 2 Nov (routes 82-85, 16 min lateral), on
  from 3 Nov (94 min). `analysis/flag_compare.py`: integrator frozen 5.7% -> 3.8% of movable frames, as designed;
  |error| 20-27 m/s 0.060 -> 0.052, 15-20 m/s 0.075 -> 0.061, 27-40 m/s 0.050 -> 0.053; speed-mix-weighted
  0.057 -> 0.055. Saturation alerts 3.3/h -> 2.5/h (5 alerts in all, too few to rank). A small gain, no harm
  seen; the off sample is one day. Left on. Below 9 m/s too thin to judge (under a minute per state).
- **TI violation codes, decoded** from the original TI's documentation (MoreTorque "TI General Documentation",
  Google Doc 17faej3N3h-GKf32WHjsLmEe10jIoHXrlPkugUnHBZcA, Part 2): the VIOL byte is the green-LED code as two
  hex digits. Class 2 recovers by itself 30 s after the condition clears, then RUN 2 s later (the ~31 s outage).
  Table in `opendbc/car/mazda/torque_interceptor.py` (`VIOLATIONS`, `violation_name()`); the export and
  `ti_fault_dump.py` now print the names.
  - 0x11 `LKAS_STUK`: "LKAS request input does not change when not 0 or +/-600", i.e. any held nonzero value,
    not only the ceiling. Route 97 tripped it at 0.5 mph with -1 count held 2.0 s. `TiCeilingGuard` now also
    lowers any nonzero command held unchanged for 1.2 s by 20 counts toward zero (to zero when smaller) for
    0.2 s. Across 22 drives only the ceiling (guard already) and |cmd| <= 2 at a creep were held >= 0.5 s.
  - 0x31 `HIN_ERR`: EPS hall input out of window; route 8e at standstill at the end of the drive (power-down).
  - 0x33 `TK_WLOAD`: the TI's measured output out of window under load, a check of its own analog output stage.
    Route 99 (9 Nov 20:03): 10 times in 13 minutes at small commands (-190..+139 counts), 8-60 mph, no driver
    torque, clean 50 Hz timing; each time the 30 s recovery, RUN, and again within 0.1-10 s; then it stopped.
    The drive before had none. Not something openpilot sends: wiring/connector or the unit itself. Owner to
    reseat the TI connectors; if it comes back, MoreTorque support (Discord) with route 99's dump.

## Upstream survey: StarPilotHQ/StarPilot branch `Dom` (looked at 2026-10-30)

- `Dom` is the devs' live branch for "StarPilot 7.0 — Domathon": a rebase of StarPilot onto current openpilot
  (commaai 2ab952d5 of 2026-10-19, i.e. 0.11.2 plus the 0.11.3 Autospeed work; big 880M model, external-GPU
  model runtime `tinygrad_model_runtime/`, comma four). Its README and RELEASES.md say it is not a finished
  release: "feature migration, vehicle qualification, and Auto Learn validation are still in progress".
  `Codename-Domi` stopped 2026-09-18 and `Dom-3.24.26` 2026-03-21; neither is the one meant.
- History is rewritten: no common ancestor with our branch (GitHub compare 404), so a merge or rebase is a
  re-port, not a `git merge`. The tree is restructured too: openpilot code under `openpilot/`, StarPilot
  split into `openpilot/starpilot/{aol, flm, galaxy, lateral, longitudinal, controllers, companion, ...}`,
  vendored `mapd_repo`, `jetlink_repo`, `sentry_sdk_repo`. 1709 commits since our upstream snapshot
  (last firestar5683 commit in our history: 2026-08-25), 1488 of them in October.
- Against our tree (measured on the default branch `StarPilot`, which Dom extends): 1325 files differ,
  +143k/-40k lines; 399 files new upstream (147 in the Galaxy web app alone), 98 params keys added
  (Bluetooth audio, wheel-control slots, standby wake, model lab, custom accel profile breakpoints, screen
  brightness, Subaru/Tesla/Toyota options), 25 of ours absent there.
- Features new since our snapshot (commit subjects): Galaxy web app rewrite (localization, language
  selection, calibration reset, battery voltage, toggle-defaults reset, iOS/Android companion apps), Blendful
  lateral policy (alpha, from sunnypilot), both torque controllers offered on every torque car, torque
  tuning for every controller, lane centering on by default, Experimental Speed Nudge and group driving
  personalities, stopped-lead CEM on by default, Turn Signal Guidance on by default, Bluetooth audio and
  wheel controls daemons, Android Auto, fast updater with scheduled install, SpacePilot parked mode, many
  Toyota/GM/Ford/HKG/Subaru/Tesla vehicle additions, StarPort head-unit layouts.
- Live torque tune on Dom: rewritten (`openpilot/starpilot/lateral/torque_runtime.py` TorqueHost,
  `controller_selection.learning_allowed`, service renamed `lateralTorqueParameters`). The Force Auto Tune
  files are read directly, so our cache-reader coin flip does not exist there in that form. But torqued's
  `ALLOWED_CARS` is still toyota/hyundai/rivian/honda/volkswagen and `force_auto` comes only from the GM
  geometry runtime, so a Mazda on Dom gets no learned tune at all unless ported.
- Mazda on Dom: 13 commits in October, all stock Always-On-Lateral (`opendbc/car/mazda/stock_aol.py`,
  `safety/modes/mazda_stock_aol.h`, `starpilot/car/mazda/{aol,stock_intent,dashboard}.py`): MAIN-on lateral
  start, lateral kept through Cancel/Reverse/standstill, camera stop-sign observations. `qualified()` admits
  only CX-5 2022 / CX-9 2021 with flags exactly GEN1, pcmCruise and no openpilot longitudinal, safetyParam 0:
  it excludes our Torque Interceptor flag and our hybrid longitudinal. Nothing upstream about the TI, radar
  emulation, the hybrid handover, or the body-switch inputs.
- Our fork-only work vs upstream: 105 files / about 20k lines (opendbc mazda TI + radar session + tests,
  `safety/modes/mazda.h` TI section, steer-limit classifier, `tools/mazda*`, the Mazda toggles). Moving to
  Dom means re-porting all of it onto the restructured tree, plus the Mazda-specific live-tune admission.
- The StarPilot repo is a read-only remote `starpilot` in the PC clone (default branch fetched; a full
  fetch of `Dom` was still running when this was written). Survey facts came from the GitHub API.

## Compact log of the last days (what was asked, what was done)

**Fri 24 Oct, steering.** Owner: still running out of torque on steering commands, low speed sluggish and slow.
From the tune export: the interceptor faults (STATE OFF, VIOL 0x11) after about 1.9 s of an unbroken 800 command,
and the EPS torque sensor stops answering above about 650 counts. Done: TI ceiling 700 with a dip guard,
speed-shaped lateral gain and friction for the TI, the CX-9's real wheelbase and mass, zoompilot's steer-limit
classifier behind a toggle (owner asked to look at zoompilot and at the other branches' torque controllers:
nothing TI-specific anywhere). Also: resume from a stop was not happening on its own; fixed by keeping the brake
released until the car moves. 185 lateral tests, 59 Mazda tests, panda harness runs.

**Sat 25 Oct, the bus.** Owner asked what lives on the CAN bus and could be controlled (blinkers, high beams).
Built `can_census.py`; three minutes of one drive identified RPM, speed, acceleration and steering-angle bytes,
multiplexed frames, the VIN text broadcast, node beacons. Owner: "dig into the unknown third." Gave an action
recording protocol; owner recorded at 8:05 pm (route 00000060) and later an all-parked afternoon session
(route 0000005f). Added `--dump` and `can_dump_events.py`; matched every byte change to the switch operated;
about forty signals added to the DBC (light switch and lever, wipers, washers, horn, lock switch, window
switch, wheel buttons, lane-keep and DSC OFF buttons, off-road traction button, lamps, reverse, parking brake,
auto-hold states, liftgate position, ignition bits), the last five named from the owner's answers. The device
rebooted twice mid-run: its updater installs each push when the car is off.

**Sun 26 Oct, using the inputs.** Owner asked what each signal could control: wrote `CONTROLLABILITY.md`
(only the four existing outputs are commandable; everything decoded is an input). Owner asked for ideas,
then to implement them all, and noted the mode-switch long press works. Done: parking brake blocks
engagement, liftgate counts as a door, TCS off as espDisabled behind a toggle, blinkers from the stalk,
hazards hold the hybrid resume, the lane-keep button as the LKAS button (camera lane-keep state ignored on
TI cars at the owner's request), gear kept through the lever gap, auto hold and lamps logged, "Wipers Mean
Rain" and "Horn Tap Bookmarks" toggles, export columns. Three-day export read: no interceptor faults (the
counted one per route was its power-up frame, export fixed), highway unchanged, low speed too thin to judge,
a steady +0.23 integrator bias at highway speed, driver-pressed at low speed is real hands.

**Mon 27 Oct (UTC; Sun evening PDT), the live tune.** Today's two drives exported with the new offset column: torqued's offset is
-0.22 and steady; the integrator cancels it. Fitting the feedforward showed the live tune reaches the
controller on only some drives (2 of 8). Mazda is not in torqued's allowed list, so it applies only through
Force Auto Tune; which gate flips between drives is not yet known. Export instrumented to say; owner asked to
re-export today's drives and whether Force Auto Tune was changed. Owner then asked to move the session off
the cloud: analysis scripts and this note went into the repo; the PC's `~/openpilot` clone has no remote for
the fork yet (add `mine` for ladelisandwich/openpilot, or use whichever clone already has it).

**Mon 27 Oct, PC session, the gate.** Owner moved the work to the PC (clone ready, fork as `origin`) and the
comma came onto the home Wi-Fi. Traced every gate between torqued and the controller; the old exports showed the
offset present from the first highway minute of routes 58 and 61 only. On the device: Force Auto Tune has been on
since 6 Oct, yet the logged toggle broadcast said off on the drives without the tune. Found the wrong-struct parse
of the live-tune cache (bits of the timestamp as `useParams`/`liveValid`), fixed it with `read_live_torque_cache()`
and a regression test, verified on the device (19 fixture-free tests pass, lint unchanged). Export gained the
toggle-broadcast and message-interval columns; `analysis/gate.py` added. Re-exported routes 50-63 on the device
into `/data/tune_export_gate` with the new tool (`/data/tune_export.py`). Owner said to push once the export
finished: pushed 190f74d0 and d04f6aa4 over ssh (the https remote has no credential helper from a plain shell),
signalled the updater (it checks only once per boot; SIGHUP is what the Download button sends), the device
rebooted onto d04f6aa4 and its broadcast now reads Force Auto Tune on. This note's wording was corrected in a
later docs-only commit.

**Sun 9 Nov, the flag.** Owner drove with the Smarter Steer Limit Flag off, then on, and asked to pull logs and
adjust. Exported routes 82-99 on the device; the live-tune fix holds on every drive. The flag helps a little
and is left on. Found the TI's own violation table: route 97's stuck fault came from a -1 count held at a creep,
so the guard now covers any held command; route 99's ten 0x33 faults are the TI's output stage (hardware check
for the owner). `analysis/flag_compare.py` added; tools name the codes. Pushed.

