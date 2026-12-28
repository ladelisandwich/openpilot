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
| When a stop held by Conditional Experimental Mode is left (2026-12-27) | `starpilot/car/mazda/stop_release.py` (`test_stop_release.py`) | `conditional_mode/stop_release.py`: `owner_for` |
| openpilot may leave a standstill itself (2026-12-27) | `opendbc/car/mazda/values.py` `openpilot_leaves_standstill` (`test_stop_and_go_sp7.py`, `test_long_master.py`) | `longitudinal/extension.py`: `mazda_standstill` |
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
verify.py test --all [--skip-slow]         # every group, one pytest process each (longer than the ~4 min it was: the
                                           # closed-loop stops alone take 2.5); --skip-slow drops the 95 s
                                           # opendbc-mazda-native replay and the 70 s long-control suite; several at
                                           # the same time: one `test --no-sync --group NAME` each, after one sync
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


## Resume from a stop: openpilot leaves a stop by itself (2026-12-27, branch `sp7-resume`)

The owner's report (2026-12-27, after the drives of 12-23 to 12-26 on 30582ba20, routes 62-73): "resume from stop does
not seem to work still with or without a lead car". Built on 30582ba20: one commit with the fix, one with this section.
Python only: no panda, pandad, cereal or firmware change. Outputs under `logs/tools/`: `stoproll2/` (the real plannerd
replayed on the logs, the tables; README.txt), `resume-safety`, `resume-realworld` (the closed loop), `resume-code`,
`resume-fixer` (the fix round) and `resume-final`.

**What the 12-21 fix ("Radar emulation stops", below) missed.** It handles what happens after openpilot says go, and
behind a car openpilot almost never said go. On those routes openpilot held 9 stops, 7 behind a car. In 5 of the 7 the
car ahead drove off (up to 14 m), the model and the lead MPC said go, and the plan stayed a stop until the driver's gas
(64 12-23 12:26, 67 12-23 19:47, 69 12-24 12:02 and 12:04, 70 12-26 12:25). In one the car ahead stood still (70
12:26), in one the plan went 0.6 s before the gas (69 12:03). No RES press at any standstill, no re-roll.

**The two causes.**
- **StarPilot's stop hold.** The stop-light detector of Conditional Experimental Mode (`conditional_mode/stop.py`)
  commits to a stop on the approach, and `plannerd.apply_conditional_stop_hold` then keeps shouldStop set, whatever the
  model and the lead say, until the detector lets go: a model path of 54 m for 0.5 s, or `StoppedLeadRelease` (a
  departing lead and the same 54 m). Behind a car the path was 5-51 m long while the model already said go, or not
  monotonic, as a standing car's mostly is not, which reads as no path. In the logs: `slcState.conditionalMode.reason
  == "cem_stop"`. With Experimental Mode always on, as the owner has it, this hold is the only thing Conditional
  Experimental Mode does.
- **Long control could not leave 'stopping' at a standstill**, because this car sets cruiseState.standstill at every
  standstill. StarPilot's guard against committing again to a stop it has just cleared needs it out of 'stopping'
  (`longitudinal_launch_active`), so behind a slow lead the hold came back after one model frame. Those are the
  one-frame gos of the 12-18 roll and stop ("Radar emulation stops", below): the same root.

`stoproll2/replay_planner.py` runs the real plannerd on the logs. It publishes the car's own stop decision on every
frame at 12 of 15 stops, on at least 97.6 % at the rest; with only the hold taken out it says go 1.2 to 4.3 s before
the driver's gas at those 5.

**The fix.**
- `values.openpilot_leaves_standstill` (radar emulation with openpilot long): LongControl may go to 'pid' at a
  standstill, through the extension's existing `ignore_cruise_standstill`, so `create_extension()` returns an extension
  for this car. Its integral is frozen while the car stands. CC.cruiseControl.resume is unchanged: RES is still
  pressed.
- `starpilot/car/mazda/stop_release.py`, `MazdaStopRelease`, which `conditional_mode/stop_release.owner_for` makes for
  this car only: a held stop is also let go of when the plan before the hold (model, lead MPC and cruise together) says
  go for 0.1 s and either the car ahead is driving off (0.3 m/s or more, up to 20 m ahead and 1.5 m aside), or nobody
  is ahead (neither lead slot), the model asks for 0.3 m/s^2, no turn is signalled and the wheel is within 25 degrees.
  A stop sign, a forced stop, the model's own stop, FCW, a failed MPC, a pedal, a door, the belt, a gear other than D,
  forceDecel and stale messages keep the hold.
- **A stop that was let go of stays let go of** (`MazdaStopRelease.reset`): when the detector lets go by itself and the
  plan goes, its light latch is cleared too. Otherwise its handoff to a slow car ahead commits to the same stop again
  on one path under 54 m or a two-cycle stop of the plan; the wheels turn by then, both rules need a standing car, and
  plannerd braked the car to a stop 1.7 ft on (closed loop, 12-18 12:27:55 and 12-20 13:50:37).
- `carcontroller.py`: behind a car a go has to last 0.25 s (`RESUME_SUSTAIN_LEAD_FRAMES`), with nobody ahead 0.5 s.
  With nobody ahead it counts only if it asks for `CLEAR_START_ACCEL` (0.3 m/s^2) with no turn signalled, at every
  stop, held or not. RES presses are counted from the go, so the first one goes out with the release.
- `carcontroller.py`: openpilot's own start command goes out from the release on, up to the 1.2 m/s^2 ceiling, while
  the car's hold is still letting go. It was 0 until the wheels turned, and the car answers a command 0.55-0.85 s late.
- `carcontroller.py`: a standing car without a release is a latched stop whatever the long state says (it can be 'pid'
  at once now, after a gas tap or on engaging), with the wheels still (under 0.05 m/s): a crawl that only reads
  standstill is not braked to a stop. Hazards take a release back at once. A go that has not lasted no longer clears
  the latch at the first moving cycle.
- Carlog `mazdaEmulationStandstillGo` has a new field `lead`, and with nobody ahead it now covers only gos that count.

**When it leaves by itself.**

| At a stop | openpilot |
|---|---|
| Behind a car that drives off | goes: 0.25 s after the plan's go, the wheels turn about 0.8 s later |
| Behind a car that stands | waits |
| Nobody ahead, no turn signal | goes once the plan has asked for 0.3 m/s^2 for 0.5 s |
| Nobody ahead, turn signal on | waits for the driver: RES once the plan says go, or the gas. A stop the detector holds needs the gas |
| Nobody ahead, wheel past 25 degrees | a held stop waits for the detector's own release |
| A stop sign openpilot recognises | waits for the driver |
| Force Stop (on in the owner's settings), a second owner of a stop | can hold the first 2 s of a stop, and again after a short gas tap (route 4f 12-13 20:09:02) |
| Hazards on | waits, also when switched on after the release up to the first motion |

**Evidence.** Closed loop (`resume-realworld/closed.py`: the real plannerd, LongControl, CarState, CarController and
the param-265 panda around a car model fitted to the logs, the scene from the log):
- The 24 stops openpilot has held. Behind a car, 14: the new build leaves by itself at all of them, the installed one
  never at 4 and 3 to 6.5 s later at 7. Nobody ahead, 10, with the turn signal on at 7: the installed build leaves at
  all 10, the new one at 6, one of those 5.5 s later. The four it does not leave all had the signal on. A 0.3 s tap on
  the wheel's RES at the moment the driver went started the car at 4 of the 5 signalled stops concerned; at the fifth
  the plan did not say go yet.
- All 150 logged standstills in Drive. Early (more than 3 s before the driver) behind a car: 2 of 45, queues moving up.
  Nobody ahead: none of 17 (without the 0.3 m/s^2, the model's go alone: 9 of 41, asking for 0.11-0.21). The hold came
  back after a release at 4 stops before the latch was cleared, at none now.
- With the turn signal on and nobody ahead when the driver went, 26 of those standstills (16 left, 10 right;
  `fd4/signalled.py`): the model's go alone, which the installed build follows, came at 17, at 5 of them 4 to 21 s
  before the driver; with at least 0.3 m/s^2 at 7, never more than 1.2 s before; the new build waits at all 26. All of
  those gos were the older driving model's: at the 6 such stops with Polaris Vega 2 it never said go.
- By driving model (`fd4/rules_by_model.py`; the car ran Pop Model V2 from 11-25 to 12-24 08:01, Polaris Vega 2 before
  and since): behind a car the new rule went at 33 of 68 stops with Pop, at 11 of 18 with Polaris, early by more than 3
  s at 1 each; nobody ahead at 9 of 41 and 8 of 15, early at none. (The rest were held by the driver until they went,
  or the go came later.)
- The start after openpilot's go, installed -> new: behind a car driving off the wheels turn after 1.38 -> 1.07 s, 1
  m/s after 3.2 -> 1.9 s, 5 mph after 4.2 -> 2.9 s.
- A go that is taken back rolls the car, installed -> new: nobody ahead, 1 s of go 1.4 -> 1.8 ft, 1.5 s 2.3 -> 3.6 ft,
  under 0.3 m/s^2 up to 3 -> 0 ft; behind a car with the strongest target, 1 s 0.8 -> 2.0 ft, 1.5 s 1.2 -> 5.3 ft, 2 s
  3.7 -> 10.2 ft. That is with a target that does not react; with the real plannerd and a car ahead that goes and stops
  dead again, the gap never fell below 6.6 ft from a start 10.8 ft behind it (6.7 installed, after the same go).
- Hazards switched on up to 0.75 s after a release: at most 2.7 ft (installed: up to 113 ft with the quickest car
  model, if the plan goes on asking).
- Nothing changes while driving: 710,610 logged controller cycles with openpilot long, 0 different while moving, 87 at
  a standstill. Every other car: the extension, LongControl's tuning and the release owner are unchanged (1,783
  comparisons over all opendbc cars). CPU: 1.5 us per 10 ms cycle in LongControl, 1.8 us per model frame while a stop
  is held.

**Reviews.** Three independent reviewers (safety, real world, code), one fix round, one final check. The real-world
reviewer's blocker was the hold that comes back while the car leaves: the open-loop replay cannot show it, because its
car never moves. The safety reviewer found the hazards case, the code reviewer the missing stop bits after a gas tap
and the uncapped frame at the first motion. All are fixed, each with a test that fails without it.

**Tests.** All 13 verify.py groups the change maps to pass on the final sources (4,622 tests, 160 s at the same time in
one x86 copy). `test_stop_release.py` runs plannerd's own hold with StarPilot's own detector; `test_stop_and_go_sp7.py`
and `_bus.py` are closed loop. verify.py maps the two StarPilot files (groups conditional-hold and long-control).
carcontroller.py and values.py change FLM's steering-compatibility token (moot: learning is off for this car).

**Not a way out: "Conditional driving modes: Stock".** It takes the hold away, and with it the only thing besides the
model that keeps the car at a red light with nobody ahead: on the installed build 9 of 41 logged gos would have been
more than 3 s early.

**Limits.** Replay and a car model; not driven yet. The model's output in the closed loop is the log's, a standing
car's until the driver left. Never logged: a push while the car's own hold still holds (0.84 s in the model, at most
+1200 raw; StarPilot 6's code did the same), and a release at 2.6-2.8 s into a stop, about when that hold engages (in
the model the wheels then turn 2.3 s after the release instead of 0.85, after the retry pulse). When the car ahead
leaves but the light is still red (it turns right on red), only the model holds the car: with the model's stop one
second late, 8 to 53 ft at up to 10.6 mph. A lead that goes and stops within a second is followed for a few feet. A
crawl that openpilot stops and starts again between 0.25 and 0.3 m/s now stops for a moment (48 of 792 simulated
crawls; the installed build stopped at 30 others). The only two crawls logged with openpilot driving were the 12-18
re-rolls. `MazdaStopRelease` also applies while the stock radar drives (Experimental Mode off), where the car
controller has no wait: on the logged stops with nobody ahead it was early at none.

**Follow-ups.** The driver's own RES or gas tap as the go-ahead for a stop the detector holds, or with the turn signal
on; 0.35 instead of 0.3 m/s^2 for both floors after the first drives (the longest logged false go asked for up to
0.28); keep the detector's commitment while the car still stands; an uphill backstop.

**First drive (Experimental Mode stops, feet off the pedals, right foot over the brake).**
1. Behind a car at a light: when it drives off, a gentle start about 1 to 1.5 s later. Nothing 3 s after it moved:
   press the gas and note the time.
2. First at a red light, straight on, no turn signal: on green the car moves within about 2 s.
3. Turn signal on, nobody ahead: it waits. When the way is clear, tap RES, or press the gas.
4. Stop-and-go traffic; one stop of about 3 s; one uphill.
5. The car ahead turns right on red: watch that the car stays.

Note the time of a roll and second stop, of a start that feels too hard, and of every stop that needed the gas. Logs after
the drive: the carlog lines `mazdaEmulationStandstillGo` and `mazdaEmulationUnlatchRetry`, `stoproll2/stops2.py`, then
`stoproll2/replay_planner.py` (LAUNCH=1) for a stop that did not leave.

**The next change to stops** goes through the closed loop as well as the tests: `resume-realworld/run_jobs.py <x86
tree> <out> 6 sel=op` (the 24 stops openpilot held, about 2 min; without `sel` all 150) and `resume-final/owner.py` for
the table.


## Drives 62-74 on 30582ba20: the quick start on the road, the driving model's margin, the camera (2026-12-23 to 12-27)

Read with `logs/tools/fd4/` (`lat_extract.py`, `starts.py`, `why_late.py`, `gas_wait.py` for the steering; `events/`
from `event_scan.py`; `modelstats.py`, `modelid.py`, `devfreq.py`, `modellag.py` for the model). The stops are in the
section above.

- **The quick start works as built.** 17 of the 19 logs have steering (74 is a one-minute move with the belt off, 6f
  the camera fault below). Where the comma was ready and the foot off the gas it came 0.13-0.5 s after the first roll,
  at 1-3 mph; right after a start it waits for the comma, 13-21 s after the log begins.
- **The gas is what it waits for.** On 10 of the 17 the driver was on the gas when the comma was ready, and steering came
  0.13-0.22 s after the lift-off: after 14 s of rolling in the median, 45 s at most, at 3 to 34 mph. That is the panda's
  boot grant (moving, D, no brake and no gas, once per boot), so only a firmware change moves it.
- After the first start, steering was on for 96 % of the moving time below 5 mph, 89 % at 5-10, 94 % at 10-25 and 98.7
  % above. The losses: a stop in P with MAIN on (66 12-23 13:23:17: none for 73 s after it, until cruise was set), one
  hard hand override in a lot (64 12:28:14, 4.5 s), the model lag and the camera, below.
- **"TAKE CONTROL IMMEDIATELY / Driving Model Lagging"** at 48 mph (6b 12-25 14:47:16 to 14:48:15, several times;
  cruise dropped twice). modeld ran 44 ms, up to 51, of the 50 ms it has. Two things together: the driving model had been
  changed on the comma on 12-24 08:01 from Pop Model V2 (`pop223`, 27.8 ms) to Polaris Vega 2 (`spz_polaris_vega2`,
  37.5 ms), and that start of the comma came up slow, CPU and GPU by 1.15-1.4x at the same reported clocks, bus speeds
  and temperatures. 3 of the 25 cold starts with logs were like that (0a 11-25, 41 12-11, 6b), each for the whole
  drive; 6c, after a restart of the comma, was normal. It looks like the ~1.65x state of the CPU section (41 is in both).
  Pop Model V2 stayed at 34 ms in it. Cause open: `cpu_freq_state` shows nothing.
- **The car camera's fault again** on an early morning (6e 12-26 06:21:59 at 8 mph; no steering for the rest of 6e and
  all of 6f, 16 min of driving). The cues came as built ("Steering Assist Off / Car Camera Unavailable", then "Steering
  Unavailable / Car Camera: Take the Wheel" when cruise was set). The comma was restarted at 60 mph (06:24:39), which
  did not help; at 12:21 the camera was fine.


## Radar emulation stops: one start after openpilot's go, no roll and second stop (2026-12-21, branch `sp7-stop-roll`)

Superseded in part on 2026-12-27 ("Resume from a stop", above). No longer true here: create_extension() returns None
and the long state stays 'stopping' until the wheels read motion (it goes to 'pid' with the plan's go at the
standstill); every go needs 0.5 s (0.25 s behind a car; with nobody ahead 0.5 s of at least 0.3 m/s^2 and no turn
signal); the car creeps off after about 1.4 s and the push comes a second later (it pushes from the release on, the
wheels turn after about 1.1 s); hazards just after a release roll the car about 1.3 ft (they take the release back at
once); faster starts as a follow-up (done). And it did not say that behind a car openpilot's go almost never came:
StarPilot's stop hold kept it back.

The owner's report (2026-12-21): "when i come to a stop with raidar emulaton running (open pilot tells car to stop) the
car will roll for a second when i thinks it should go but about a foot later then come to a stop again". Built on the
quick start (e2544c67d, the next section) and pushed together with it (the owner: "push both together"). One commit,
26a2eec7f: the GEN1 radar emulation stop-and-go block of `opendbc/car/mazda/carcontroller.py` and its tests. Outputs
under `logs/tools/`: `stoproll/` (the extraction and scan tools), `stoproll-verify-code`, `stoproll-verify-logs`,
`stoproll-design` (with the open-loop replay), `stoproll-judge-safety`, `stoproll-judge-realworld`, `stoproll-fix` (the
fix round) and `stoproll-final`. This is the port's "stop-and-go feel ... needs the car" item (the StarPilot 7 branch
section, upstream conventions).

**The cause: the port lost StarPilot 6's standstill release.**
- openpilot 0.11's LongControl has no starting state: at a standstill it stays 'stopping' until ENGINE_DATA reads motion
  (above 0.1 km/h, about 0.27 m/s at the wheels), because this car's carState sets cruiseState.standstill = standstill
  and create_extension() returns None (TakeoffStart needs the cruise standstill bit clear). 'starting' appears 0 times
  in the 3.31 M logged carState rows.
- The release was written for StarPilot 6, whose `_stop_release_ready` moved stopping -> starting after 0.35 s of
  aTarget above 0.15 (at once with a lead) and then sent startAccel 1.2. Ported unchanged, its planner release needs
  `resume and not stopping`, which never happens at such a stop. Only the virtual RES released the car's hold, and only
  after 6 s (HOLD_REQUEST_FRAMES), for 0.5 s at ACCEL_CMD 0 (RESUME_RELEASE_FRAMES); then the hold brake (-1024 raw) and
  the STOPPING bits came back while the plan still said go. CC.cruiseControl.resume follows a single 50 ms plan cycle.
- The car's auto hold (EPB HOLD_STATE 3, about 3 s into every stop) lets go anyway (3 -> 5 at +0.06 s, 5 -> 2 at about
  +0.7 s) and the reverted standstill command does not hold the car (0 of 6): it creeps at +0.4..+0.8 m/s^2. Below
  1 m/s the stop latch's near-stop clamp (about -780..-940 raw with the STOPPING bits; -2000 while the plan still says
  stop) brakes it to a near-stop 0.6-1.1 m on while openpilot asks for +0.4..+1.4. At ENGINE_DATA's next zero the long
  state is 'pid', the release holds and passes max(accel, 0) unshaped: the planner's standstill target (+3.5 with
  FasterLeadTakeoff) goes out as +2000 raw for 0.3-0.7 s, often with the wheels still turning. That is the lurch.
- In the logs (18 emulation stops, 12 on this code: routes 54-60): 3 re-rolls with no pedal (54 12-18 12:25:16,
  0.59 m; 54 12:27:56, 0.68 m; 57 12-19 12:26:17, 1.06 m), 2 creeps against the clamp ended by the driver's gas
  (54 12:29:59 with no lead, 54 12:32:31) and 7 driver's gas at a standstill, one of them after 0.93 s of go that the
  6 s gate held (55 12-18 19:48:57.9). No stop left cleanly on its own. test_stop_and_go.py passed because it models
  StarPilot 6's 'starting' and 1.2.

**The fix.**
- **A sustained go** (`RESUME_SUSTAIN_FRAMES`, 0.5 s): a virtual RES, and so the release, needs
  CC.cruiseControl.resume held 0.5 s at a standstill. A shorter go changes nothing on the bus. The longest logged false
  go is 0.35 s (54 12:31:52.65; 0b 11-25 11:06:01.35); real departures held the go 1 s and more.
- **At any stop length**: the 6 s gate (`hold_latched_ready`) on the virtual release is gone.
- **A departure stands until the car moves**: a release made at a standstill re-arms its window every cycle while
  openpilot still asks to go (resume, or a long state other than 'stopping' in a crawl that reads standstill again).
  The hold comes back only after 0.5 s without a go, or with the hazards on.
- **Moving**: openpilot's own command without the near-stop clamp, capped at `RADAR_EMULATION_START_ACCEL` (1.2 m/s^2,
  StarPilot 6's startAccel) until 1 m/s (`start_capped`, kept whatever ends the departure). openpilot's 'stopping' in a
  moving departure is acted on after `DEPARTURE_STOP_FRAMES` (0.25 s). Stale rows never count: with resume set, or with
  a positive command (LongControl's stopping output is never positive for this car). Card reuses a late carControl on
  21% of long-active cycles (routes 54-61), and controlsd publishes the previous long state without faster takeoffs.
- **A retry** (`DEPARTURE_UNLATCH_RETRY_FRAMES`, 1.5 s): a standing departure whose wheels have not turned
  (vEgo < 0.05) with HOLD_STATE 3 (`CS.auto_hold_active`) sends the RESUME_UNLATCHING pulse again, for a release that
  comes about when the car's hold engages (never logged). Carlog `mazdaEmulationUnlatchRetry`.
- **The window's last cycle**: `release_hold_requested` uses this cycle's window. That removes the one frame of hold
  brake without the stop bits at the end of every release, and an uncapped +2000 when a stop ended a departure.
- **Carlog `mazdaEmulationStandstillGo`** at the end of every go at a standstill: `frames` (10 ms cycles), `released`,
  `moved`, `gas`. It measures the 0.5 s sustain's margin on the next drives.
- Unchanged: the wheel's RES (at once; it now stays released while openpilot also says go), the hazards (no RES and no
  release), the gas and override, pcm_cruise's KEEPALIVE/STANDBY, MrccSwitch, the latched and passive CRZ_CTRL profiles,
  the approach clamp (byte-identical on every logged approach) and the panda (no new message; ACCEL_CMD within +-2000,
  at most +1200 below 1 m/s). CPU: the block reads each CarState/CarControl field once, 57-62 us per cycle against
  67-75 us for e2544c67d (PC bench, `stoproll-fix/bench_fix.txt`).

**Checks.** Both verifiers confirmed the diagnosis. The safety judge's blocker (a late carControl at the first motion
ended the departure with an uncapped +2000, or with 4 or more stale cycles re-rolled the car through the clamp) and
every concern of both judges were fixed in the fix round; the final judge approved with no blockers. Tests:
test_stop_and_go_sp7.py (SP7's own LongControl against a car model calibrated on the logged re-rolls, 101 cases in two
configurations: the owner's TI_RE param 265 with always-on lateral 32 and the logged tuning, and a plain one),
test_stop_and_go_bus.py (real CarState from CAN, the param-265 panda, the hybrid layer), test_stop_and_go.py (the
hold-return assertion counts from the last go). With e2544c67d's controller 203 of the cases fail
(`stoproll-fix/tests_discrimination.txt`). verify.py groups opendbc-mazda, starpilot-mazda, car-interfaces and
car-interfaces-openpilot pass. The open-loop replay of all 21 logged standstill rises
(`stoproll-fix/replay_report_fix.txt`): no release on the one-cycle gos, one release after a sustained go that stays
until the car moves, at most +1200 below 1 m/s (e2544c67d: +2000).

**What the driver notices (stops in Experimental Mode; nothing changes while driving).**
- openpilot's go has to last half a second before the brake lets off. Once it does, it stays off until the car is
  moving: one start, no second stop, no lurch.
- A start: the car creeps off about 1.4 s after openpilot settles on going, as if you had lifted off the brake;
  openpilot's push comes about a second later and stays moderate until about 2 mph, reached about 3 s after the go.
  About half a second slower and softer than StarPilot 6. The gas is always fine.
- Short stops: the car leaves by itself, as on StarPilot 6 (not yet driven on this build).
- A momentary stop from openpilot while pulling away (under about 2 mph) no longer brakes the car to a halt. A real
  stop there is braked a quarter second later: 4-7 in further on, 10-25 in after several momentary stops in a row.
- If the car's hold misses the release, it tries again every 1.5 s.
- A go of more than half a second that openpilot takes back before the car moves still rolls about 2 ft and stops,
  without the lurch. Hazards switched on just after a release: the same, about 1.3 ft.
- Hazards on at a stop keep the car held until the gas or RES; switched off while openpilot already wants to go, the
  car lets go at once.
- RES on the wheel lets go at once. If openpilot wants to stay stopped, the brake comes back half a second after the
  button is let go, and the car may roll a little and stop, as before.
- Don't switch Experimental Mode off at a red light: the car stays on radar emulation until it moves, but the planner
  leaves e2e, so with no car ahead it may move off after half a second.
- Uphill stops are untested (every logged emulation stop is within about 3% grade): the release puts no brake on, so
  watch for a brief roll back (ENGINE_DATA's speed is unsigned).

**Limits.** The sustain's margin is about 3 plan cycles over the longest logged false go. Never driven: releases before
6 s and near the car's hold engaging at about 3 s, the retry pulse, a release standing longer than 0.5 s, the cap's end
at 1 m/s (a step of up to about 0.35 m/s^2 for the logged targets). The 0.25 s tolerance restarts after each one-cycle
go, so a planner hovering at its stop threshold while crawling behind a lead keeps openpilot's own commands instead of
the Mazda near-stop braking (harmless in the lead-aware models). Not handled: a carControl stale for 49 or more cycles
at the first motion (one -2000 frame without the stop bits when the window ends: a brake).

**Follow-ups.** A carlog event when a moving departure tolerates a stop (its length, the speed, whether it latched: the
final judge); the sustain revisited with the go-length log; faster starts (a small positive standing command once the
car's hold has let go, or a shorter sustain with a confident departing lead); an uphill backstop.

**First drive (Experimental Mode stops).**
1. Behind a car that creeps off slowly at a stop: one start, no roll and second stop, no lurch.
2. Stop-and-go traffic with 2-4 s stops: the car leaves by itself each time. If it sits still more than about 3 s
   while the car ahead pulls away, press the gas and note the time.
3. A green light with no car ahead.
4. An uphill stop, if there is one: watch for a brief roll back.
Logs after the drive: the carlog lines `mazdaEmulationStandstillGo` and `mazdaEmulationUnlatchRetry`;
`logs/tools/stoproll/stop_extract.py` on the new rlogs, then `stop_scan.py` and `stop_table.py` (re-rolls: none
expected).


## The quick start: steering from the first roll, no steering rolling back, and the drive review's fixes (2026-12-21, branch `sp7-zero-speed-q`)

The owner's ask (2026-12-21): "i want the zero speed to start up much sooner almost right away like if the brake is not
being pushed it should be running regardless of speed", and on the wheel angle: "Start at first roll, any angle". Then,
after the review of drives 55-61 on 346cc9ab0 (`logs/tools/fd3-*`), the owner chose Q7 and Q8. Built on the approved,
unpushed zero-speed build (zr 8dec797b7, the next section, which stays the fallback) from `logs/tools/zq/SPEC-ZQ.md`
with three investigations (`logs/tools/zq-inv-arm`, `zq-inv-rollback`, `zq-inv-holds`). One commit per item, each with
its tests and a negative control (`logs/tools/zq/negctl_q*.txt`):
- c3a47abc7 **Q2**, no lateral-only output and no startup arm while rolling back in D after R or N (N narrowed to a
  standstill by 8d905de72, below);
- 149e04213 **Q1**, the quick start: the startup arm at the first roll in D with no pedal, any wheel angle and speed
  (removes the 1 s dwell and F1's 45 deg wait; the early brake switch; retries 0.5 s apart);
- 487e93ff4 **Q3**, the startup arm waits for the doors shut and the belt latched;
- 5703ba81a **Q5**, the Torque Interceptor's own driver override at a crawl pauses steering-only instead of ending it;
- 43e7f76bf **Q6**, openpilot's own cruise cancel with the gas held keeps steering-only;
- 53c087156 **Q7**, a TI fault that takes steering away in the LKAS_BLOCK band gets the strong warning;
- 15e3d5f15 **Q8**, "Steering Assist Off" (lost by itself) plays the disengage chime;
- 52a6e9e01, the TI pause only for a held latch and the quick start's pedal terms first (card's frame cost).
Then three judges on ede29e50c (`logs/tools/zq-judge-safety`, `-realworld`, `-measure`): one blocker, every requirement
accepted as is or with fixes. Their fixes (`logs/tools/zq-fix/`), each its own commit:
- 8d905de72 **the blocker (Q2/Q4)**, N sets the rolling-back hold only at a standstill. With N at any speed a shift
  D -> N -> D made while rolling forward, at any speed, held steering-only until the next stop in D with no sound (the
  latch stayed armed): with the panda's own code 0 accepted torque frames in the 60 s after the shift at 2, 8, 20 and
  30 m/s (`zq-judge-safety/out/dnd_at_speed.txt`). Now steering-only is withheld in N only and back at the first D frame,
  as in zr; an N roll-back after a stop in N is still held. R is unchanged (any speed);
- a194fbd43, tests only: selfdrived's skip of its armed-AOL "Temporarily Unavailable" for the TI's own handover (Q5) is
  run, not read, in its test (only its source order was pinned: a neutered call site passed every group);
- this note's corrections, made in place below: the drive start's readiness and its gain, the gas workaround, P, the
  crawl yield's give-way, the brake window, the first grant used up silently, the pushes at full lock, the sounds, the
  MRCC switch, the hill roll-back, the CPU where the new behaviour acts, first-drive items 2, 4 and 8. The commit message
  of 487e93ff4 (Q3) cites 08:17:51.548 for the arm 61--0 would have had without Q3: that moment is inside the backward
  roll, which Q2 holds; with Q2 it is 08:17:52.348 (the measurement judge).
The Torque Interceptor + radar emulation car only (`stock_aol.ti_re_qualified`, `marked_only` where AOL-specific): param 0
and every other car run what they ran before. Python only: no panda firmware, pandad, cereal or EventName change.

**What the driver notices, against the deployed build (346cc9ab0).** With the comma screen off these are heard plus the
car's dash. A short beep (prompt) is "Steering Assist On", "Steering Resumed", "Steering Assist Available" (steering-only
still needs MAIN cycled or SET), "Steering Assist Temporarily Unavailable", and also the blind-spot and attention
prompts. A chime (disengage) means something turned off: openpilot itself (a brake or CANCEL while engaged, after which
steering-only can continue), MAIN, P, or now steering-only by itself ("Steering Assist Off"). The long orange tone
(warningSoft) with the dash's steer-required light is a warning that steering is reduced or gone. Numbers are the
logged starts and windows replayed with this build's code (`[inferred]` where open loop).
- **Drive start on a street.** About 0.2 s after the car first rolls forward in D with neither pedal pressed, once the
  system is ready (about 13 s after power-on, and not while still in P: if you sit in P it comes once you leave P), you
  hear the beep and it steers, at any speed and wheel angle. 346cc9ab0 waited for 10 mph with a straight wheel and light
  hands. On the 25 logged starts that steered: a median 0.19 s after that first no-pedal roll, 23 of 25 within 0.3 s.
  Against 346cc9ab0 on the 21 AOL-era starts: earlier on 14 (by a median 8.3 s on those 14, up to 51.4 s in the model on
  60--0, where the device itself steered only at 15:10:59.17 after the owner cycled MAIN), the same on 7 (6 of them
  because the gas was held until 346cc9ab0's own arm moment), never later: a median 1.9 s over all 21. It also steers on
  4 starts where 346cc9ab0 steered nothing in the window (`logs/tools/zq/drive_starts.txt`). If you roll before the
  system is ready, it comes as soon as it is ready (60--0: rolling at 15:10:01, ready 15:10:06.4, steering 15:10:06.6).
  On the latest drives (55-61) it is earlier on 8 of 13, the same on 4 where the gas was held from the first roll, and
  nothing on 61 (the belt) (`logs/tools/zq-judge-realworld/park_after_arm_zq.txt`, a qlog approximation).
- **With the gas held from the first roll** (12 of the 27 logged starts) it waits for the lift-off and steers about 0.2 s
  after it (51--0: gas 11:58:06-40, steering 11:58:40.567 at 20 mph). The panda's one boot grant needs both pedals up:
  firmware, no host change can move it. To have it from the first roll with the gas held: cycle MAIN in D at a
  standstill before you pull away (a MAIN press needs no pedal; doors shut, belt latched, stay in D half a second), but
  only once the system is ready (about 15 s after power-on and out of P; with the screen off, count it). A MAIN cycle
  before that is lost and also ends the quick start for the drive (the panda's MAIN off clears its boot grant,
  `mazda_stock_aol.h:154-157`; card's real intent arms nothing then and nothing after readiness,
  `zq-judge-realworld/tests/test_zqjrw_main_cycle.txt`): cycle MAIN again later. On 3 of the 13 drives 55-61 the car
  stood in D 4-13 s before readiness (5b, 5c, 60).
- **Parking lots and driveways.** The same first roll arms there too, at any wheel angle (the owner's choice; F1's
  45 deg wait is gone): 56--0 06:19:49.867 at 0.58 m/s with the wheel at -73 deg, 5d--0 13:44:02.410 at +449 deg. It
  may push against your turn, up to its 700-count ceiling, until the crawl yield (below 10 mph) gives way, and that needs
  your hands to push against it by more than about 8 TI units (a resting hand reads 3-4). With a light grip it turns the
  wheel toward its own path, also while you let a lot turn unwind (56--0 and 59--0: it held against the unwinding about
  2.5 s after the arm with the hands at -1..+5 units [inferred], `zq-judge-realworld/lot_push_a.txt`). Hold the wheel
  while manoeuvring.
- **The brake.** The arm waits for the brake fully up, the pedal's early switch included (it closes about 20 ms before
  the brake light switch the panda reads); a press within about a tenth of a second after the arm (the arm to the
  panda's grant frame: 17-115 ms, median 76 ms) can still be refused by the panda. Above about 7 mph (3 m/s) the arm then
  drops and repeats 0.5 s after the first one at the next moment with no pedal (346cc9ab0: 2 s); below it the latch
  stays armed and steering starts at the next moment moving with both pedals up, with no re-arm.
- **Belt unlatched or a door open.** No arm and no steering until they are closed while moving in D; the beep and
  steering then come together (346cc9ab0's arm could come first and steer later).
- **After R, rolling back.** Shifting R -> N -> D while the car still rolls back (the owner's habit at drive starts:
  55--0 19:44:46.2 at 0.67 m/s; 11 of the 13 drives 55-61 start so): nothing arms and nothing steers until the car has
  stopped in D. The drive's first beep and steering then come at the first forward roll with neither pedal pressed (with
  the gas held from the stop: at the lift-off, as 55--0 19:44:56.2). In a 3-point turn with steering-only already on it
  steers again from the first forward roll (zr would steer while rolling back: 54--15 12:35:42.5, 0a--1 10:49:36.8).
  The same after a stop in N and a roll back in N. A shift D -> N -> D made while still rolling forward is not held
  (8d905de72): steering-only is withheld in N only and back at the first D frame, as in zr. Held until the next stop in
  D, silently: a stop in N, then a forward roll in N (downhill, a car wash's conveyor) and D while still rolling (never
  logged).
- **Rolling back on a hill** from a stop in D (after the hill launch assist lets go, no gas): NOT held. Nothing on this
  car tells the direction reliably (Known gaps); steering-only can steer from about 0.5 mph rolling back, and the
  drive's first arm can come on that roll; it keeps steering backward until you brake (in the safety judge's simulation
  a median 2 s, up to 5 s, with a slow reaction). Hold the wheel and brake. zr steered there too; its arm needed 1 s of it.
- **Stops, pull-aways, MAIN at a red light, the rolling shift, the car camera's fault**: as the zero-speed build (next
  section): steering down to the last moving frame and from the first roll, silent at the stop and the pull-away.
- **P** ends steering-only, as on 346cc9ab0 and zr. It is not silent: the shift into P chimes (AxisAlerts' disengage at
  the latch fall; every logged drive end, e.g. 55 20:02:14.06), then nothing steers and nothing is heard in D until
  MAIN is cycled in D or SET pressed. With the quick start the first beep comes in the lot, so a P stop in the lot after
  it (a garage door, a passenger) leaves the rest of the drive without steering-only until MAIN: 3f 12-10, the quick
  start's arm at 18:43:53.6, P at 18:44:01.9, then 150 s in D without it, where 346cc9ab0 and zr armed after that P (1 of
  33 logged drives the quick start arms; `zq-judge-realworld/park_after_arm_zq.txt`). A chime at P means: cycle MAIN
  once you are in D.
- **Parking with the wheel at full lock and a hard push.** The TI hands over to you (DRIVER_OVER); steering pauses with
  no sound and comes back by itself when the TI is back in RUN, 0.5-5 s after the push, and can then turn the wheel
  toward its path again: keep your hands on while the car moves (346cc9ab0: steering-only ended, "Steering Assist Off"
  in D, a chime in R, until MAIN was cycled: 5f--6 14:48:46, 54--15 12:35:48, 5b--18 12:52:01). This holds once
  steering-only is running, after the drive's first beep. A hard push in the first fraction of a second after the
  drive's first arm (about 50-150 ms after it, before the beep) uses up the panda's one boot grant: no beep and no
  steering until MAIN is cycled (Known gaps). A push that jumps past the TI's limit with no lighter hands on the frame
  before still ends steering-only with the chime; none of the 8 logged pushes did (the hands rose through 20-48 units
  for 3 frames or more first).
- **Switching to MRCC with the gas held** (a distance+ long press at speed): steering continues and you hear one chime,
  the cruise going off, not "Steering Assist Off" (346cc9ab0: steering-only ended, a chime cut short and an Off beep,
  then 14.2 s without steering at 67-71 mph on 5a--5 10:08:32 until SET-). The same for your own CANCEL or the cruise
  dropping by itself while engaged with the gas held (unit-tested only: no logged case). (The earlier precaution "lift
  off the gas before holding distance" is no longer needed for steering.)
- **A TI fault at speed** (above about 25 mph): unchanged, "Steering Reduced / Torque Interceptor Fault: Keep Hands On"
  with the orange tone and the dash for 2 s.
- **A TI fault below about 25 mph while it steers** (the LKAS_BLOCK band, where the fault takes steering away at once):
  "Steering Unavailable / Torque Interceptor Fault: Take the Wheel" with the orange tone (2.25 s) and the dash
  steer-required for 2 s, then silent on screen until the TI is back (346cc9ab0: one short beep, the same as "Steering
  Resumed": 5f--4 14:46:08.00). One tone per TI episode: slowing into the band inside an episode, or a re-trip within
  a second, only changes the text (5f--3 14:45:56.12 today gave a beep; now silent). "Steering Resumed" (beep) when the TI
  has run again for 1 s.
- **"Steering Assist Off"** (steering-only ended by itself: the car camera, a refusal) now chimes instead of beeping.
  So a beep means on or available ("Steering Assist On", "Steering Resumed"; "Steering Assist Available" still needs MAIN
  cycled or SET), and "Temporarily Unavailable", the blind-spot and the attention prompts beep too; a chime means
  something turned off: openpilot itself (steering-only can continue), MAIN, P, or steering-only by itself. Switching
  MAIN off chimes as before.
- **What stays the same**: engaged steering and longitudinal, the safety fix build (S1-S4), the TI warning above the band,
  the gate at a standstill, outside D, with a door or the belt, the crawl yield, F2/F3, MAIN at a standstill, P dropping
  steering-only, Controls Mismatch, every soft or immediate disable.

**How it works.**
- **Rolling back** (`opendbc/car/mazda/stock_aol.after_reverse`): set by a carState in R (any speed) or in N at a
  standstill, cleared by a carState in D at a standstill (ENGINE_DATA at 0.1 km/h or less: the panda's own
  `vehicle_moving`), unchanged by P, an unknown gear, motion in N and motion in D (8d905de72: N at any speed held a
  rolling D -> N -> D to the next stop). While set: `selfdrive_hooks.LateralOnlyGate` withholds lateral-only output (and
  opens no arm window), card's copy `stock_aol.TiReLateralOnlyHold` counts no missing grant, and the startup arm does
  not arm. Engaged steering is never gated. Each logged reversal passed 0.31-1.51 s of ENGINE_DATA standstill; vEgo
  never reached 0 there, so the rule reads `standstill`, never vEgo.
- **The quick start** (`stock_intent._ti_re_startup`): the first card frame that is ready, healthy, moving in D, not
  rolling back, with no steer fault, CANCEL not held, the doors shut and the belt latched, and with no pedal (BRAKE_ON,
  the PEDALS early switch NO_BRAKE, the gas). The early switch comes from card's own PEDALS parse
  (`carstate.brake_switch_released`, TI_RE only) through Dom's `observe_physical_samples` hook (card.py calls it with
  CI.CS before the intent's update). Retries: 3, only while the panda never granted, `TI_RE_STARTUP_RETRY_GAP_NS` 0.5 s.
  "Steering Assist On" plays only once lateral is active, which needs the panda's rq1 ok1 wire (AolCues), as before.
- **The TI pause** (`starpilot/car/mazda/aol.ti_steer_pause` in `TransportPauseFeedback.observe`): with a held latch, no
  healthy native and the axis fully off (never engaged), the TI's own steer fault (steerFaultTemporary: LKAS_BLOCK with
  the TI not in RUN) lets the panda's wire decide (`_configured_transport_native`: the session, a fresh wire, the
  inventory, no rx/heartbeat/blocking fault, no refused request), as a paused intent does. selfdrived skips its armed-AOL
  "Temporarily Unavailable" for the TI's own handover (`MazdaSelfdrive.ti_driver_override`: steerFaultTemporary without
  a TI fault); a TI fault keeps it under Q7's warning.
- **The gas at a cruise drop** (`transport_pause._native_long_withdrawal_lateral_current`): for this car's LONG
  withdrawal a cruise drop or a CANCEL press explains it with the gas held (`mazda_cruise_drop`); a brake with the gas
  while the cruise still shows on keeps the old conjunct.
- **Q7** (`steer_status.ti_warning`): the withdrawn variant (not lateral active, steering wanted, the TI's fault and
  steerFaultTemporary) starts the TI episode at once when steering was active within 1 s; MID throughout (silent after
  2 s), so steerTempUnavailableSilent's prompt never sounds under it; an engaged soft disable speaks instead.
- **Q8**: `selfdrive_hooks._cue` and `steer_status._cue` give the Off cues `AudibleAlert.disengage`. AxisAlerts already
  chimes at the latch fall when no other sound is up, and soundd does not restart a sound still playing, so a cue within
  `AOL_OFF_CHIME_MERGE_NS` (0.9 s) merges into it; a cue deferred longer behind a silent alert is shown silently.

**Constants.**

| What | Where | Value |
|---|---|---|
| Startup arm | `stock_intent._ti_re_startup` | the first steady frame with no pedal (no dwell, no wheel limit) |
| Startup re-arm gap | `stock_intent.TI_RE_STARTUP_RETRY_GAP_NS` | 0.5 s (was 2 s), 3 retries |
| Rolling back | `stock_aol.after_reverse` | R, or N at a standstill, until a standstill in D (`TI_RE_REVERSING_GEARS` removed) |
| TI warning in the band: recent steering, sound | `steer_status.STEER_LOSS_RECENT_NS`, `STEER_WARNING_SOUND_NS` | 1 s, 2 s |
| Off chime merges with AxisAlerts' | `selfdrive_hooks.AOL_OFF_CHIME_MERGE_NS` | 0.9 s (the chime is 0.95 s) |
| Removed | `TI_RE_STARTUP_DWELL_NS`, `TI_RE_STARTUP_MAX_STEER_ANGLE_DEG` (F1) | 1.0 s, 45 deg |

**Verified** (`logs/tools/zq/`; `[V]` ran for this build, `[I]` an investigator's result used as is).
- [V] `verify.py plan --base 8dec797b7`: opendbc-mazda 385, car-interfaces 14, car-interfaces-openpilot 7, aol-mazda 369,
  starpilot-mazda 734, card 5, selfdrived 113 passed (`groups_planned.log`; tools-mazda after this note:
  `groups_final.log`); Dom's full AOL suite 13,563 passed with exactly the 28 baseline reds (`aolfull/`); `verify.py check
  --range 346cc9ab0..HEAD`, the ELF check and `verify.py compiled` clean.
- [V] Drive starts (`drive_starts.txt`; `arm_sim_zq.py` = zq-inv-arm's chain model with the built rule: the panda's own
  safety code fed every logged CAN frame, the host at the logged pandad cycles; 36 starts, 25 steered): the model's zq arm
  equals the real zq code's first arm (card_intent_replay with the early switch) to the millisecond on all 21 AOL-era
  starts (`validate_zq.txt`), and its first steering equals zq-inv-arm's z0dbGr variant on every start; zr and 346cc9ab0
  as zq-inv-arm (validated there against the device: the first rq1 ok1 wire within 1 ms on 12/12 deployed arms [I]). No
  arm and no permitted wire while rolling back after R/N on any start.
- [V] The cases (`cases.txt`): 5f--6, 54--15, 5b--18 keep the latch through the override (no Off cue, no prompt); 5a--5
  keeps it through the MRCC switch with the gas (one uncut 0.95 s chime, the cruise drop's); 54--3 unchanged; 5f--3/4:
  the band crossing silent, trip 2 the orange tone for 2.25 s with the dash for 2 s. The TI warning's own replays (4f--6,
  42--12, 45--15/16) identical to zr's (`accept/td_replays_compare.txt`).
- [V] zr's acceptance runs (`accept/`): card's retention and stop probes give zr's verdicts (`probes_diff.txt`: only the
  observe() line numbers moved; identical with them masked); the final safety judge's stop matrices A, B and C
  byte-identical to zr's (`zr/fu/f3/judge/`: 0 resets in every row but the caa35bfac-like control); the real-world
  judge's shift test with F2's expectation 40 passed, the same 40 verdicts as zr's (`test_zsfrw_shift_f2_zq.txt`).
- [V] CPU (`cpu/instr_summary.txt`: user-space instructions per frame of the head against 8dec797b7,
  zs/build/bench_instr.py, 3 interleaved reps pinned to a core, 2000 frames): card +0.10 % on the drive start 55--0,
  +0.14 % on the crawl with a lateral-only stop 52--5, +0.18 % on the highway 5a--5 (min to min; rep spread up to
  0.27 %); selfdrived -0.12 to +0.08 %, inside its rep spread. Before 52a6e9e01 card cost +0.5 to +0.8 % on the drive
  start (the TI pause at the TI's power-up, `cpu/instr_runs.txt`, the profile diff in the commit message). Where the new
  behaviour acts it stays well under 1 % (the measurement judge, 6 reps, `zq-judge-measure/cpu/`): card +0.65 % on
  54--15 (the latch kept after the override), selfdrived +0.58 % on 5f--4 (Q7's warning up).
- [V] The judges' fixes (`logs/tools/zq-fix/`): 8d905de72's rule with the real gate, card's copy and the startup arm on
  card's carState of all 575 rlogs (44 routes, the zq-inv-holds hx cache; the safety judge's `replay_rollback.py`): line
  for line the judge's output on ede29e50c (1478 of 1478 moving D frames of the backward rolls after R withheld, the
  same 22 one-frame holds at a roll's end, no arm inside a roll; `replay_rollback_fixed.txt`). The judge's closed loop
  with the panda's own code (`dnd_at_speed.py`): torque again at the first D frame after a D -> N -> D at 2, 8, 20 and
  30 m/s, the latch kept, the flag clear (`dnd_at_speed_fixed.txt`; the judge's unit test of the hold now fails, as it
  should, `judge_q2_tests_fixed.txt`). The F2 shift test 40 passed with the same verdicts
  (`test_zsfrw_shift_f2_zqfix.txt`); the stop matrices and the probes have no N in them. Negative controls: the old rule
  fails 8 of the tests, R only 4 (`negctl_n_rule_old.txt`, `negctl_n_rule_r_only.txt`); a194fbd43's test fails with
  selfdrived's call site neutered two ways with its text kept (`negctl_q5_selfdrived_skip.txt`). The planned groups once
  on the final code (`groups_planned.log`): opendbc-mazda 385, car-interfaces 14, car-interfaces-openpilot 7, aol-mazda
  369, starpilot-mazda 739, card 5, selfdrived 113 (4 known deselected), tools-mazda 73 (2 skipped) passed; `verify.py
  check --range 346cc9ab0..HEAD` 128 ok before this note's commit (`check_range_pre_handoff.txt`), the ELF check and
  `verify.py compiled` clean. CPU not re-measured: in D the rule's path is unchanged (it returns on the D branch first),
  and N reads one more field. Dom's full AOL suite not re-run (no transport_pause change).

**Known gaps, said plainly.**
- **A roll-back from a stop in D on a hill is not held** (above). The wheel speeds and ENGINE_DATA have no sign; no CAN
  bit separates backward from forward (a search over buses 0-2 [I]); the comma's own velocity estimate (deviceMotion)
  had the wrong sign 57-73 % of the time in the logged backward rolls, the camera's odometry was right only 47-70 % of
  the time there, and both start 11-13 s after boot [I]. No such roll exists in 155 rlog and 78 qlog starts [I]. See the owner decisions.
- With the gas held from the first roll the boot grant waits for the lift-off (firmware). SET, RES or a MAIN press before
  the arm uses the boot grant first, as before; a MAIN cycle before readiness also ends the quick start for the drive
  (cycle MAIN again once ready). A car camera fault at boot (50--0) clears the boot grant before readiness: MAIN or SET
  once the fault ends.
- A brake press within about a tenth of a second after card's arm (the arm to the panda's grant frame: 17-115 ms, median
  76 ms over 23 single-arm modelled starts, the measurement judge) is refused; above 3 m/s the arm drops after 0.4 s and
  re-arms 0.5 s after the first arm; below 3 m/s and at a stop the latch waits for the panda's next grantable frame.
- The drive's first grant is used up silently when the request it needs is withheld right after the arm: the gate's
  300 ms arm window bridges only a stop, so a door, the belt, a shift out of D, CANCEL or a steer fault (the TI's
  DRIVER_OVER from a hard push, e.g. at full lock in a lot) about 50-150 ms after the drive's first arm, or within about
  100 ms after a late grant (after a first miss), leaves the boot grant unacknowledged: no beep and no steering until
  MAIN is cycled. The safety judge's closed loop with the panda's code: a DRIVER_OVER at +0/50/100/150/200/300/500 ms
  after the arm lost it in 1/11/11/1/0/0/0 of 12 runs; the belt unlatched 156 ms after the arm in 1 of 80 door/belt
  starts; 0 of 27 modelled logged starts; the device did it on 60--1 15:10:57.966 with a CANCEL. The 3 logged pushes at
  drive starts (54--0 12:21:13.49, 58--0 19:45:20.78, 60--0 15:10:02.30) came with the gas held or before readiness, so
  none met an arm. Any-angle lot arms make it likelier than in zr. Fails safe (no torque).
- While the rolling-back flag holds (after R, or after a stop in N, until a standstill in D), a MAIN press made in D is
  lost (the gate withholds, so the panda's pending MAIN grant lapses); press it again once stopped in D. A selfdrived or
  card restart during a roll-back clears the flag for that roll. A single ENGINE_DATA zero frame in the middle of a
  roll-back would clear it too (none in 638 rlogs: the shortest standstill between two moving frames is 0.300 s).
- The TI pause holds the latch through every TI steer fault in the band with the latch held: the driver's override, the
  TI's ramp-down and a TI fault that never recovers (no torque meanwhile; a fault is told by Q7's warning when steering
  was active within 1 s). A TI fault that begins while steering-only is paused at a stop gets only the old "Temporarily
  Unavailable" beep, not the strong warning.
- Engaged, steerTempUnavailableSilent's alert outlasts its event by up to 1.8 s, so at the TI's return its beep can
  surface as Q7's warning gives way (steering-only clears it at once).
- An Off cue deferred more than 0.9 s behind a silent alert is shown silently (AxisAlerts' chime at the fall said it);
  none of the 3 logged Off cues was deferred past 0.17 s. steer_status' own Off cue (E3) has no such guard, so one
  deferred more than 0.95 s behind a silent alert after the chime could chime twice; AolCues judges whether a sound was
  up on selfdrived's fall frame, AxisAlerts on soundd's tick up to about 50 ms later (the safety judge's nits; both need
  a cue deferred past 0.9 s, which no logged cue was).
- The TI pause needs the hands pressed on the step before the TI's handover (steerOverride or steeringPressed): an
  abrupt push with no lighter hands first still resets the latch at the onset, with the chime (fails safe; 0 of the 8
  logged onsets). The judge's closed loop pins the axis' fault reason to "none", so how soft-disable events
  (commIssue, selfdrivedLagging, steerTempUnavailable) meet the pause was not judged there; torque is unaffected (no
  lateral under steerFaultTemporary).
- Engaging during a TI fault in the band (5f 14:46:39.65-41.45 replayed): the engage chime cut to 0.20 s, a stale
  "Temporarily Unavailable" beep (pre-existing), then "Steering Resumed" 1.6 s later: two beeps in 1.6 s, harmless.
- Unpinned by a test (the measurement judge's mutants): the startup arm's CANCEL-held term (since zr) and 52a6e9e01's
  "latched" restriction of the TI pause (cost only); the steerFaultTemporary term of the arm repeats readiness.
- The replays are open loop (the logged wire follows the device's own build), so the latch's later "native_reset" in
  54--15 and 5a--5 are the logged wire's, and steering after the TI's return is shown by the closed-loop tests
  (lateral active again 30-70 ms after the return) and the device's own 5f--3 14:46:03.654 (32 ms after a TI fault).

**Owner decisions (none needed to drive this build).**
- **A hill roll-back backstop**: an onset classifier in selfdrived's gate on sign(aEgo) x sign(deviceMotion's
  acceleration), 5 equal steps within 1 s of the motion, held to the next stop (zq-inv-rollback: 0 false holds in 155
  forward starts and 68 qlog starts, 13 of 13 backward onsets in R decided within 0.04 s). Not built: validated only on
  proxies (onsets in R), blind for 12-13 s after boot, it decides 30-40 ms into the roll (at a drive start pandad can
  write the request first and the pending boot grant is then lost silently), and card would have to subscribe to
  deviceMotion too, or a false hold past 3 m/s ends the drive's steering-only silently. With a 3 m/s release it costs at
  most a few seconds on a false hold. Ask for it after a drive on a hill shows the need.
- **R only, or R and N at a standstill** for the rolling-back flag: built R at any speed and N at a standstill
  (8d905de72; the judges' blocker removed N at any speed, which held a rolling D -> N -> D silently to the next stop).
  R only would also free the one case still held (a stop in N, a forward roll in N, D while rolling: held to the next
  stop, silent, never logged) and lose an N roll-back after a stop in N (never logged).
- **A debounce on the flag's clear** (the safety judge's optional hardening): about 10 standstill frames in D before
  the flag clears, against a lone ENGINE_DATA zero frame in the middle of a roll-back (none in 638 rlogs). It would cost
  nothing on the logs (the shortest standstill in D before the car rolled forward after R was 300 ms, on 28 pull-aways,
  `logs/tools/zq-fix/d_standstill_after_r.txt`), but a D standstill shorter than it before a pull-away would hold
  steering-only silently to the next stop. Not built.
- **The startup arm waiting for light hands** (the safety judge, optional): below about 25-30 TI units at the arm, so a
  hard push right after it cannot use up the boot grant (all 8 logged DRIVER_OVERs rose through 20-48 units first). It
  delays lot arms while you turn the wheel, against "Start at first roll, any angle"; not built.
- **The dash's steer-required at a band crossing inside a TI episode** (5f--3 14:45:56.12 lost today's one beep and its
  dash frames; now silent text).
- **The strong TI warning for a fault that began at a stop**: count the gate's hold as recent steering (as AolCues does),
  so the warning comes at the pull-away (the real-world judge: worth taking).
- **After P** (the real-world judge's recommended first follow-up): with the quick start a P stop after the first beep
  costs the rest of the drive (3f 12-10, 150 s). An Off cue with the chime at the first D after the latch dropped in P
  with MAIN on (AolCues, TI_RE only) would say "cycle MAIN"; the host cannot restore steering itself (the panda's boot
  grant is used). Or keep the latch through P (Dom's AOL rule).
- From the zero-speed build's list (next section): F1 is dropped (the owner's choice); "the startup arm's door and belt"
  is Q3, "rolling back after R" is Q2, "a distinct sound for Off" is Q8; the rest stand (the crawl yield's strength, a
  speed-scaled ceiling, after P, F3's chain, a hold for the rolling shift, firmware).

**First drive (in this order; the screen off: listen).**
1. A street start: power on, wait about 15 s, D, release the brake with the gas up: the beep and steering within about
   a quarter second of rolling. With the gas held from the start the beep comes as you lift off.
2. A lot start backing out: R, back up, stop fully, D, roll with neither pedal pressed: the beep and steering at the
   first forward roll at any wheel angle (with the gas held: at the lift-off); note any push against your turn and hold
   the wheel firmly (a light grip lets it turn the wheel). Once, R -> D while still rolling back slowly: nothing until
   the car has stopped in D, then steering forward.
3. Start once with the belt unlatched: nothing; latch it while rolling in D: the beep and steering together.
4. Only after the drive's first beep: parking at full lock, push hard against the wheel: no sound; steering-only back by
   itself when the TI is back (0.5-5 s), and it can then turn the wheel again: keep your hands on.
5. Where safe, the MRCC switch (distance+ long press) with the gas held: steering continues.
6. If steering-only ends by itself you hear a chime now (not a beep); MAIN off chimes as before.
7. A TI fault below about 25 mph while it steers: the orange tone and the dash light for 2 s; take the wheel.
8. Optional, in an empty place on a hill at walking pace, hands on the wheel and the foot over the brake: let it roll
   back in D after the hill hold. It is not held: it keeps steering backward until you brake (about 2 s with a slow
   reaction in simulation).
9. The zero-speed build's first-drive items 3, 4, 6, 7, 9 and 10 (next section) still apply, with this build's sounds:
   P chimes at the shift, and the camera's "Steering Assist Off" (item 10) chimes where that list says it sounds like
   On. Logs after the drive:
   `logs/tools/zq/arm_sim_zq.py` on the new starts (first steering against the first no-pedal roll; refused arms;
   arms while rolling back: none expected), `logs/tools/zq-inv-holds/q5_driver_over.py` (overrides: no latch drop),
   `q6_cruise_drops.py` (cruise drops with the gas: no latch drop), `q8_off_cues.py` (Off cues and their sound).

## Always-on lateral from 0 mph: the zero-speed build (2026-12-15; rebased onto 346cc9ab0 and finished with F1-F3 2026-12-19, branch `sp7-zero-speed-r`)

The owner's ask: "making the always on lat always on from 0mph up to speed then down to 0mph". Built on caa35bfac (the
December build, deployed and not driven yet) from `logs/tools/zs/SPEC-ZS.md` (Z1-Z8, with its evidence tools and outputs
in `logs/tools/zs/`; the build's acceptance runs in `logs/tools/zs/build/`): ce49157b2 (Z3), 396b846de (Z5), 1af3c6faf
(Z1, Z2, Z6, Z7), e10a627f8 (Z4), ce78cc53f (Z5's field reads, no output change) and this note. Then three judges
(`logs/tools/zs-judge-safety`, `-realworld`, `-measure`; no blocker, every requirement accepted) and their fixes
(`logs/tools/zs-fix`): 497996f9a (a refusal at one stop stays that stop's when the car stops again before the next
wire), bb59464dd (every guard of card's retention pinned by a test), 909377590 (card's retention reads each wire it
cannot hold once: the stop frames' CPU), 3a04067e1 (card's hold pinned for the belt and R/N/P), 74be7c08d (the earlier
stop's window and a wire without the panda inventory pinned) and this note's corrections. Two final judges on bc2ca8452
(`logs/tools/zs-final-safety-1`, `logs/tools/zs-final-realworld-1`) approve with no blocker; the two latch drops they
found (a shift, door or belt right after a stop; a stop right after a very short creep) and the startup arm's wheel are
the follow-ups F1-F3 below. Torque Interceptor + radar emulation car only (`stock_aol.ti_re_qualified`, `marked_only`
where it is AOL-specific; the car controller's part, built while the experience is still 0, as `pcm_cruise`): param 0 and
every other car run what they ran before. Python only: no panda firmware, pandad or schema change.
It replaces the December low-speed rules below (the startup arm's 10 mph and hand limit, the 4.5/7 mph gate with its
wheel and hand wait, "MAIN at a standstill cannot arm"); the December sections say so where they describe them.

**The rebase onto 346cc9ab0 (2026-12-19).** The deployed build (the safety fix build b9d564bdd and the Torque Interceptor
warning, the two sections below) is the base now: branch `sp7-zero-speed-r` is 346cc9ab0 plus zs's ten code commits,
cherry-picked in order with `-x` (each message ends with the zs commit it came from): 9f5e8a14a (ce49157b2), f5c96d5ad
(396b846de), 59b5f6a83 (1af3c6faf), cdd715f40 (e10a627f8), 959c6e9fe (ce78cc53f), e8a0cc200 (497996f9a), 22dd33ae7
(bb59464dd), 39855c392 (909377590), 17e620c2f (3a04067e1), a9b29f9c7 (74be7c08d). Every pick conflicted in prebuilt.json
only (each receipt regenerated from the index); no code conflict, and every code file equals `git merge-tree --write-tree
346cc9ab0 6bc099527`'s. zs's four HANDOFF commits (caf12f78e, 9259cf677, bc2ca8452, 6bc099527) are this section and the
December edits below. Two integration commits, then bdce8bc75, this note (tools and outputs: `logs/tools/zr/`,
`REBASE.md`):
- 453fd50c9, one re-arm hint: the safety fix build's Off cue after a latch lost while engaged and its "Steering Assist
  Available" said "Cycle MAIN while moving, or press SET" (`steer_status.REARM_HINT`), AolCues' Off cue (zs) "Cycle MAIN or
  press SET". A MAIN press at a standstill arms now, so REARM_HINT says "Cycle MAIN or press SET" and AolCues shows
  REARM_HINT. The cues' logic is unchanged.
- 0274194d7, tests only: what the driver gets at stops and pull-aways under this gate (test_steer_status.py; its harness now
  carries the speed, the standstill and selfdrived's clock into the gate): lateral-only stops of 0.05, 2 and 60 s, an
  engaged stop and a brake at a stop are silent; a MAIN press at a standstill gives "Steering Assist On" at the first
  motion; the car camera faulting during a lateral-only stop, and a standstill MAIN press refused for the camera, are told
  at the pull-away. Mutants killed: AolCues not counting the gate's hold, no arm window, the December pause below 2 m/s.

**The follow-ups F1-F3 (2026-12-19; spec `logs/tools/zr/SPEC-ZR.md`, tools and outputs `logs/tools/zr/fu/`).** Each is its
own commit with its tests, so any one can be dropped:
- 1e2850515 **F1**, the first chime of a drive waits for the wheel within 45 deg: the startup arm's 1 s of motion in D
  counts only while the wheel is within 45 deg (caa35bfac's limit, `TI_RE_STARTUP_MAX_STEER_ANGLE_DEG`); turning past it
  restarts the second, as a stop does. The startup arm only: no speed floor or hand limit comes back, the gate has no wheel
  condition (lateral-only steers from 0.5 mph at any angle once armed) and a MAIN press arms in a turn.
- acca71fe8 **F2**, a shift to N or R, a door or the belt right after a stop keeps the latch: card's retention keeps the
  stop's own race refusal (stamped within 50 ms of the stop's first standstill carState, the stop begun in D with the doors
  shut and the belt latched) through N, R, a door or the belt and the events they bring (wrongGear, reverseGear, doorOpen,
  seatbeltNotLatched). One wire: pandad's next one requests nothing. P is not held: Dom's AOL drops the latch in P anyway
  (below).
- a14e926b4 **F3**, a stop right after a short creep keeps the latch: in the 200 ms after a stop's motion, below 3 m/s, card
  also holds a refusal while it is at most 50 ms old (the panda saw the next stop first), and accepts the axis still
  showing lateral active for one axis lifetime after the wire. The final safety judge's prototype, narrowed to that window
  (the prototype read carState.vEgo on every moving frame: +5.4k instructions per call for no difference in the judge's
  runs).
What they turned up on the way (each verified, see Known gaps): a shift into **P drops the latch** (Dom's AOL; 346cc9ab0
too: selfdrived's axis is unacknowledged in P from its first step and card resets), with no cue at the next D; on 51--0
the startup arm waited for the gas lift-off (11:58:06.5-40.3), not for the wheel; the belt at a stop is already kept
by Dom's ordinary-warning retention when selfdrived pauses for it.

**The judges of F1-F3 (2026-12-19, on 5bc04d2c9: `logs/tools/zr-judge-safety`, `-realworld`, `-measure`; the fixes in
`logs/tools/zr-fix/`).** No blocker; the rebase, F1, F2 and F3 accepted (the real-world judge rates F1 a real
improvement, F2 and F3 low-cost robustness for cases the December logs never contain). Their fixes, each its own commit:
- 13950b75f, tests only: F2's window was not pinned at its lower edge (the test's -60 ms stamp was also the last wire's,
  which the decode shortcut ends before the stamp is looked at; the bound removed passed). Now -51/-60/-70 ms not held,
  -50/-40 ms held; the bound removed, widened or made strict fails it (`zr-fix/mutants_f2.txt`).
- c88f70254, tests only: F3's 3 m/s bound was not pinned: the test the commit, SPEC-ZR and this note cited as its control
  (`test_a_refusal_at_3_mps_or_more_still_resets_on_its_own_step`) has no stop in the 200 ms before its refusal and returns
  before F3's term. Two tests now reach it (2.9 m/s held 50 ms, 3.0 and 5.0 m/s reset on their own step; a spurious
  standstill at speed); the bound removed, raised to 10 m/s, made inclusive or lowered to 2 m/s fails them
  (`zr-fix/mutants_f3.txt`).
- This note's corrections (below, in place): F3's cost under ENGINE_DATA flicker (a genuine loss hidden until the flicker
  ends, not "at most 50 ms later"); F1's street-start claims (the same moment as the deployed build on all six logged
  street starts, not 1.25 s and 9.8 s earlier: those were harness artifacts) and 52--4's wheel; the standstill MAIN press
  (lost by N, R, P, a door or the belt within about 0.4 s); one sound for every cue; P after the lot arm; rolling back
  after R -> D; the re-arm text in the older sections. The commit messages of 1e2850515 (45--0 1.25 s, 50--0 9.8 s, "+464
  deg 1 s before") and a14e926b4 ("at most 50 ms later", the 3 m/s control) carry the errors; this note is the record.
Verified after the fixes (`logs/tools/zr-fix/`): no code file changed since 5bc04d2c9 (only the retention tests, this note
and the receipt), so the judges' replays, stop matrices, equivalence and CPU stand; the 13 planned groups pass once
(`groups_planned.log`: starpilot-mazda 697, the other counts as before); `verify.py check --range 346cc9ab0..HEAD` 76 ok
before this note's commit (`check_range_pre_handoff.txt`), the ELF check and `verify.py compiled` clean. Re-run here: the
real-world judge's standstill MAIN-press exits (identical) and the safety judge's flicker model over every timing.

**The final judges (2026-12-19, on 0951a2acc: `logs/tools/zr-final-safety-1`, `logs/tools/zr-final-realworld-1`).** Both
approve, no blocker: a linear fast-forward from 346cc9ab0 (20 commits), `check --range` 80 ok, `verify.py test --all`
23/23 (slow group included), Dom's full AOL suite 13,538 with the 28 baseline reds, the earlier judges' tests and
replays reproduced; no path to lateral-only torque at a standstill, outside D, with a door open or the belt unlatched
(the gate, the car controller's standstill zero and the panda each hold it alone). The real-world judge replayed all 46
logged stops in D with a pull-away (335 rlogs, 30 timings each) through card's real latch decision in closed loop: the
latch never dropped but at the one stop that went through P, and a camera fault starting at the stop was told 80-170 ms
after the first roll on every trace. Their corrections to the driver notes are made in place by the commit after
0951a2acc: the firm pushes out of a stop (about 1 turn in 4, not 1 in 10), what the yield needs to let go, the drive
starts' moments, the startup arm with a door open or the belt unlatched, a **rolling shift out of D** (new, Known
gaps), "Steering Assist Temporarily Unavailable" at a crawl, driver monitoring, controlsd's load, and first-drive items
2, 3, 6 and 9. Should fix later (owner decisions below): a hold for the rolling shift, the startup arm's door and belt,
the Off cue after P, the rule for rolling back after R. Cosmetic: the ten cherry-picks end with "(cherry picked from
commit ...)" after the trailer; future picks go without `-x`.

What the rebase checked, point by point (code read, then tests and replays; `REBASE.md` has the line references):
- The safety fix build's warning "Steering Unavailable" (S3) cannot start from this gate: the gate never withholds engaged
  steering (it returns `paused and not active`), and where it withholds (disengaged, or preEnabled) decide_axes drops
  desired_lateral with it, which S3 needs. The car controller's standstill zero and crawl yield act on lateral-only frames
  only, and card's retention holds no refusal with the cruise engaged.
- Its cues (S4) and AolCues need a latch edge or the camera's fault. At a normal stop card keeps the latch, so stops and
  pull-aways stay silent. Their "steering expected" has no speed term (MAIN on, D, valid CAN), as the gate; AolCues' hold
  is now only the standstill/D/door/belt pause, so a latch lost at a stop is told at the pull-away.
- The Torque Interceptor warning needs lateral active. Below about 25 mph a TI fault withdraws lateral in the same carState
  (LKAS_BLOCK -> steerFaultTemporary; 42--12 12:13:49.265 engaged at 4 mph, the logged drive), so at a lateral-only crawl
  the existing "Steering Assist Temporarily Unavailable" speaks, not the warning, and only once the hands let go: for an
  armed AOL session selfdrived adds it only while not steeringPressed (`selfdrived.py:2472-2479`), and the owner's hands
  read more than 6 units for 58 % of crawl time, so a dropout at a crawl can be silent until they relax (pre-existing
  logic, newly reached because lateral-only now steers at a crawl). At a standstill lateral-only is withheld.
  The TI's torque sensor kept reading the hands while it was OFF (42--12: -4..-12 units), so the crawl yield's input stays
  valid; the yield zeroes the request ahead of both channels' limits. Nothing here reads carState.carFaultedNonCritical
  (card's retention reads the steer faults; test_nothing_else_reads_the_flag passes).
- The camera's excuse (S2) is engaged only and unchanged. In lateral-only a camera fault that starts while the car stands
  clears the panda's token with nothing refused at the standstill; card resets the latch at the first refused wire after
  the motion, about 0.1-0.2 s into the pull-away (with F3 up to 50 ms later, or when the flicker ends if the creep flickers
  at ENGINE_DATA's floor, see Known gaps), and AolCues' Off cue plays there, "Car Camera Unavailable" while the fault
  lasts. A MAIN press at a standstill during the fault is held by card's retention like the stop-instant race (it reads
  no camera flag) and told the same way at the pull-away. At a crawl see the known gaps.
- The speed controller under MRCC and the takeover limit (S1): nothing here touches longitudinal code. F1-F3 touch only
  card's startup arm and its standstill retention (`stock_intent.py`, `aol.retain_standstill_refusal`).

Verified after the rebase (`logs/tools/zr/`): `verify.py check --range 346cc9ab0..HEAD`, the ELF check and `verify.py
compiled` clean; the 12 planned groups pass once; Dom's full AOL suite 13,538 passed with the 28 baseline reds; zs's final
judges' tests and the probes give the judges' own outputs (the shift test's 15/15 resets at 20-90 ms, the stop matrix, the
clean drives' resets seed by seed, the same five race-window events failing the judge's widening test, an accepted gap);
the safety fix build's route-50 camera replays
and its takeover replays, and the TI warning's (4f--6, 42--12, 45--15/16), equal 346cc9ab0's but for the re-arm text and
a call-site line number; zs's acceptance replays equal zs-fix's; card and selfdrived over all 114 AOL-era rlogs (routes
40-52 and 55--0) against 346cc9ab0 differ only where this build acts (the Off cue's text, the startup arm, the crawl
yield, the request from the first motion and to the last moving frame), plus replay artifacts explained in `REBASE.md`
(the logged wire follows the old build's request, so card resets the latch after turned pull-aways that build held past
3 m/s; a cold-started segment's first On cue); CPU per step within -0.5..+0.1 % of 346cc9ab0 (2 unpinned reps; the
measurement judge's pinned, interleaved re-run on 7 segments: instructions within +-0.3 %, inside its 0.72 % rep spread,
time within +-1.2 %, `zr-judge-measure/cpu/`: no measurable change). Comparisons with caa35bfac
below hold for 346cc9ab0: neither later build changed the lateral-only gate, the startup arm or the car controller's
steering.
Verified after F1-F3 (`logs/tools/zr/fu/`): `verify.py check --range 346cc9ab0..HEAD` (64 ok before the HANDOFF commit:
16 commits x receipt, ELF, compiled, mapping), the ELF check and `verify.py compiled` clean; the 13 planned groups pass
once (`groups_planned.log`: opendbc-mazda 382, car-interfaces 14, car-interfaces-openpilot 7, fw-fingerprint 14,
safety-mazda 92, aol-mazda 344, starpilot-mazda 692, card 5, lateral-ti 86, starpilot-lateral 968, selfdrived 113, ui-mazda
31, tools-mazda 73); Dom's full AOL suite not re-run (F1-F3 change only the Mazda port's `stock_intent.py` and `aol.py`;
Dom's Mazda cases are the aol-mazda group); zs's judges' card, selfdrived and startup tests 34 passed with the same five
race-window events failing as at the rebase (`judges_zsj_fu.txt`); zs's acceptance replays and probes, the judges' stop
matrix, creep race and random drives, the startup replays, the selfdrived replays with an edited carState and CPU as in
Measured; card and selfdrived over all 114 AOL-era rlogs against bdce8bc75 (`equiv/compare.txt`): selfdrived 0
differences, card only F1's open-loop startup retries.

**What the driver notices, against the deployed build (346cc9ab0).** With Turn Off Comma Screen on these are heard, not
seen, and every cue is the same short prompt sound: "Steering Assist On", "Steering Assist Off", "Steering Assist
Available" and "Steering Resumed" with nothing on the dash, "Steering Assist Temporarily Unavailable" with the dash's
steer-required light (`selfdrive_hooks._cue`, `steer_status._cue`, `events.py` steerTempUnavailableSilent). So with the
screen off On and Off sound alike: tap the screen to read which, or assume no steering. Only the safety fix build's and
the TI warning's orange warnings have their own sound (warningSoft) with the dash's steer-required light. Open-loop
numbers are from the December drives replayed with this build's own code (17 routes, 1.46 h of MAIN on, not engaged, in
D); 346cc9ab0 has caa35bfac's lateral-only rules, so "the December build" below is the deployed one.
- **Drive start** (replaced by the quick start, previous section: now about 0.2 s after the first forward roll with no
  pedal, at any wheel angle). One "Steering Assist On" after 1 s of rolling in D with the wheel within 45 deg the whole second, once
  the system is ready (about 13 s after power-on, and not while still in P) and the Torque Interceptor is running (no
  steer fault), with neither pedal
  pressed at that moment, at any speed and hand torque (346cc9ab0 also waited for 10 mph and light hands). On the six
  logged drive starts (41, 45 and 55 backing out of a space) it comes at the same moment as on the deployed build,
  because something else set that moment there: the system becoming ready (41--0, 50--0) or the gas lift-off (45, 4f,
  51, 55). If the system is ready and the gas comes up below 10 mph, it now comes then (once the straight rolling second
  is done), where 346cc9ab0 waited for 10 mph. It can also arm while you creep with a door open or the belt unlatched;
  the On sound and steering then come when the door is shut or the belt latched while moving, at any wheel angle
  (Known gaps). The real card of both trees arms
  together on 41--0, 45--0, 4f--0, 51--0 and 55--0 (`zr-judge-measure/f1/rec_starts.txt`; on 4f, 51 and 55 at the gas
  lift-off, and on 51 and 55 as the device did), and on 50--0 the device armed under the deployed rule at 07:40:45.730,
  the moment this rule's second ends too (it was refused for the car camera's fault). Only 50, 51, 52 and 55 ran the
  deployed rule on the device; 41, 45 and 4f are replays. With the gas held it waits for the lift-off, as before.
- **Parking lots and driveways** (replaced by the quick start, previous section: F1 is removed, the first roll arms at
  any wheel angle). The first chime waits for the first straight second: in the December lots at the same
  moment as the deployed build or earlier (the qlog scan at 10 Hz, approximate, `fu/f1/startup_scan_f1.txt`: 47 and 4c
  up to 17 and 39 s earlier; its deployed-rule column runs late, 7.8 s on 41--0 against the real card). It never comes
  with the wheel past 45 deg in the second before (unless a door was open or the belt unlatched when it armed, above),
  but it can come just before the next turn (4c 09:33:33, about 1.5 s
  before a full-lock left turn out of the lot). Without F1 it came 2-8 s after the first roll with the wheel at up to 545
  deg, mid-manoeuvre. After the arm, lateral-only steers from about 0.5 mph (0.84 km/h, a sixth of walking pace) at any
  wheel angle (346cc9ab0: nothing below 4.5 mph, and after each stop nothing until 7 mph with a straight wheel and relaxed
  hands).
- **Below 10 mph it yields to your hands.** It steers until your hands push against it (more than 8 TI units against a
  command of 50 counts or more), then stays off while your grip stays firm in either direction; hands steering the same
  way as its command do not stop it. Turning out of a stop it pushed against the turn for a moment in 13 of 25 turned
  pull-aways, firmly (300-700 counts, up to its full 700 when it was already steering as you took the wheel) in 7 of
  them, about 1 turn in 4, about 0.4 s each, 5.0 s in all (the December build 8 and 2, 6.5 s). Over all its give-ways
  the push is usually light (median 58 counts; 1 in 10 at 330 counts or more). It then ramps to 0 (25
  counts a frame, 700 -> 0 in 0.28 s) and stays 0 while your hands push more than 8 TI units either way (a resting grip
  reads 3-4 and does not hold it off); half a second after they relax it comes back, at full strength 0.7 s later. While
  you manoeuvre it yields about once every 5 s of crawling. In numbers: torque allowed 58 % of the time at 0-4.5 mph (the
  December build 0 %), 40 % at 4.5-7 mph and 38 % at 7-10 mph (55 % and 73 %), 89 % driving straight with relaxed hands
  (35 %), 32 % with hands guiding the wheel (44 %); against your hands far less (9 vs 76 s per 1.46 h). If that is too
  passive, see the owner decisions (Zv12, Zva).
- **With relaxed hands, not only hands off, it can turn the wheel at walking pace**: on 40--40 19:29:53-55 (lateral-only
  on 9ecb1b6fd at 2-6 mph, hands at 1-5 units) 80-466 counts moved the wheel in pulses of up to 40 deg/s, from -1 to -21
  deg in 2 s. In a sharp lot turn it tends to unwind the wheel toward the model's path when you loosen your grip. Hold the
  wheel while manoeuvring.
- **Stops and pull-aways.** Steering down to the last moving frame of a stop and from the first roll again, with no chime
  and no Off cue (in the tests and the judges' stop matrices: 0 drops in 840 stop timings, and since F3 none after short
  creeps or ENGINE_DATA flicker either; the random clean drives still drop it 11 times in 30 seeds, each a model jump
  from 3.5-8 m/s straight into a flicker that a car cannot make). No torque at a dead stop (the panda permits lateral-only
  only while moving): the command drops to 0 at once, so the wheel can twitch at the stop (14 counts median at the last
  moving frame of 67 lateral-only stops, up to 392 with the wheel straight while parking, 246 in a turn; open loop). No
  drive has run this yet.
- **MAIN off and on at a red light** arms, in D with the doors shut and the belt latched: the On chime and steering come
  as you pull away (346cc9ab0: a MAIN press at a standstill did nothing; "Cycle MAIN while moving"). A press with a door
  open or the belt unlatched is lost without any cue, and so is one followed within about 0.4 s by a shift out of D (N,
  R or P), a door or the belt (the 300 ms arm window plus one wire: lost at 50-350 ms, kept from 500 ms by N, R, a door or
  the belt, never by P; card's real pipeline, `zr-judge-realworld/tests/test_zrjrw_main_press_exit.txt`, re-run in
  `zr-fix/main_press_exit_rerun.txt`). Press it again in D once shut and latched, and stay in D for half a second, or
  press it while moving. Shown in the panda simulation and card's tests only.
- **Rolling backwards in D** (since the quick start, previous section: after R, or after a stop in N, it is held until a
  stop in D; on a hill it is not) (on a hill, or after R -> D while still rolling back) above about 0.5 mph counts as moving:
  the car reports speed without a direction, so lateral-only can steer there and the startup arm can arm on it. The
  torque controller's gain at 1 m/s is 250, so the command can reach the 700 ceiling at 10 counts a frame: hold the wheel
  when rolling back. 346cc9ab0 never steered below 4.5 mph.
- **A 3-point turn** (D -> R as or right after the car stops, backing up, D): no cue, and steering returns at the first
  roll in D (F2: before it, a shift in the ~100 ms after a stop where the panda raced selfdrived dropped the latch
  silently). In R and N nothing steers (the gate and the panda both need D). 346cc9ab0 also kept the latch there (it
  requested nothing at stops, so there was no race for the shift to meet); what is new is steering in the slow D legs.
  Stop before shifting R -> D: shifted while still rolling back, lateral-only can steer as the car rolls backwards (see
  Rolling backwards in D; the panda simulation permits there in 5 of 5 phases; 10 such shifts in 272 rlogs, at 0.43-1.11
  m/s for 0.47-0.92 s, `zr-judge-safety/rd_roll_scan.txt`; 55--0 19:44:46.2 R -> D at 0.67 m/s). Stop fully before
  shifting out of D too: a shift to N or R while the car still creeps forward (above about 0.5 mph) can end always-on
  lateral with no sound, in about 1 to 3 such shifts in 10 in the panda simulation (Known gaps, the rolling shift).
  Nothing is heard in N or R or at the next D; cycle MAIN in D. 346cc9ab0 requested nothing below about 4.5 mph, so
  it did not happen there.
- **P drops the latch, as in 346cc9ab0.** Shifting into P (a drive-through window, waiting for someone) ends always-on
  lateral: AxisAlerts' chime at the shift (no cue), and after D again nothing steers and nothing is heard until MAIN is
  cycled in D (a press in P, R or N is lost without a sound) or SET pressed. The startup chime does not come back (it is
  one per drive). Because the first arm now comes in the lot after the first straight second (since the quick start,
  previous section: at the first roll with no pedal), a P stop in the lot after it (waiting for a passenger) leaves the
  whole drive without lateral-only, with only that chime at P; 346cc9ab0's 10 mph arm usually came after such a stop. Not seen
  with F1 in 21 December drives (without F1 once, 3f: the arm at 18:43:54.55, P at 18:44:01.85, 150 s in D unlatched;
  `zr-judge-realworld/park_after_arm.py`); route 40 shows it mid-drive on every build (P at 19:24:17, 81 s in D without
  lateral-only until an engagement). This is Dom's AOL rule, unchanged by this build; see the owner decisions.
- **At speed** (above 10 mph) lateral-only steers as 346cc9ab0 except: after a stop it no longer waits for a straight wheel
  and relaxed hands, so it is already steering through the rest of a turn out of a stop (open loop, 100+ counts at 10-18
  mph rise 12 %, with the same opposition, but 3 of 25 turned pull-aways got a 300+ count push against the unwinding above
  10 mph, 0 before), and there only the 8-unit allowance applies (no yield).
- **On a morning when the car's own camera faults** (the safety fix build's cues): a fault that begins while lateral-only
  is stopped is told at the pull-away, "Steering Assist Off / Car Camera Unavailable" about 0.1-0.25 s after the first roll
  (later if the creep flickers at ENGINE_DATA's floor: when the flicker ends; no torque meanwhile: the panda refuses), and
  a MAIN press at a standstill during the fault is told the same way when you pull away, with the same sound as the "On"
  you expect then: tap the screen, or assume no steering. Engaged nothing changes ("Steering Unavailable / Car Camera:
  Take the Wheel").
- **Texts.** Every Off and "Steering Assist Available" cue says "Cycle MAIN or press SET" (346cc9ab0: "Cycle MAIN while
  moving, or press SET" in the safety fix build's cues).
- **"Steering Assist Temporarily Unavailable" at a crawl.** Its logic is unchanged, but it can now come while
  lateral-only steers at a crawl: a Torque Interceptor fault below about 25 mph gives the prompt sound and the dash
  light (only once the hands let go of the wheel, see above) and no steering while it lasts (the December crawl
  dropout, 42--12, lasted 31 s), and the latch may then drop silently (Known gaps, since the rebase).
- **Driver monitoring** counts lateral-only steering as engaged (`dmonitoringd` with
  `runtime.monitoring_lateral_engaged`: the axis active and the panda permitting), so its prompts can now come in the
  slow driving after stops and in parking lots, from about 6 mph (`_ALERT_MIN_SPEED`, 10 km/h; below it no prompt),
  where 346cc9ab0 mostly withheld lateral-only. Read from the code, not measured.
- **What stays the same**: engaged steering (allowance 15, steering at a standstill), the speed controller and takeover
  limit (S1), the camera excuse and its warning (S2/S3), the lateral-only camera cues' logic (S4), the Torque Interceptor
  warning, Controls Mismatch, every soft or immediate disable, the shutdown tail, MAIN in P/R/N not arming.

**How it works.**
- **Gate** (`starpilot/car/mazda/selfdrive_hooks.py` `LateralOnlyGate`, one OR term in `selfdrived._decide_aol_axes`, on
  every call). Lateral-only output is withheld only at carState.standstill (ENGINE_DATA at 0.1 km/h or less, the panda's own
  `vehicle_moving`), outside D, with a door open or the belt unlatched. No speed, hysteresis, wheel or hand term, no MAIN
  lift. Engaged steering is never gated. `paused` is still what the cues read as held.
- **Arm window** (Z6, `TI_RE_STANDSTILL_ARM_REQUEST_NS` = 300 ms): an arm made while disengaged (a MAIN press, also the
  startup arm; the latch rising while not engaged and the cruise not engaged, in D, door shut, belt latched) lets the request
  out at a standstill for 300 ms of selfdrived's clock. The panda grants a MAIN press as pending and keeps it only if a
  lateral request follows within 300 ms (`mazda_stock_aol.h:76-95`): pandad writes it 2-3 times, the panda acknowledges and
  refuses the output (standstill), keeps the token, and permits at the first motion. Ends early with the latch, outside D,
  a door or the belt; an engagement's arm and the first intent after a restart open none.
- **Card** keeps the latch: `stock_aol.TiReLateralOnlyHold` (card's copy of the gate: a standstill, not D, door, belt)
  stops the missing-grant timer while the gate withholds; `stock_aol.temporary_restriction` still treats a refused or
  missing grant below `TI_RE_LAT_ONLY_RESUME_MPS` (3.0 m/s, now only that bound), with a door or the belt as temporary.
  `starpilot/car/mazda/aol.retain_standstill_refusal` (one Mazda call site in `TransportPauseFeedback.observe` after the
  MAIN-arm site): the panda decides on ENGINE_DATA 10-25 ms before card's carState, so at a stop a pandad cycle can publish
  the old request refused (rq1 ok0) before or after selfdrived's withdrawn axis arrives (the stop-instant race: 2, 3 and 5
  of 10 pandad phases at 10, 20 and 40 ms of host lag in the panda sim), and the arm window's requests are refused the
  same way; caa35bfac reset the latch on both. A frame whose newest wire refuses lateral only, stamped from
  `STANDSTILL_REFUSAL_LEAD_NS` (50 ms) before a stop's first standstill carState until before its first moving one, with
  everything else healthy (MAIN on, cruise off, D, door, belt, CAN, steer/ACC faults, the same axis session, producer and
  panda inventory, no immediate/soft disable, user disables only pcmDisable/pedalPressed, rx/heartbeat/blocking faults
  clear, no LONG, the axis acknowledged and not active), keeps the latch and renews nothing; the first wire produced after
  the motion decides as before. The stop can be the open one or an earlier one whose motion began less than
  `STANDSTILL_REFUSAL_AFTER_MOTION_NS` (200 ms, one wire lifetime) before (497996f9a). Since F2 a stop that began in D
  with the doors shut and the belt latched (`feedback.mazda_stop_clear`, recorded at its first standstill carState) keeps
  its own race refusal (stamped within 50 ms either side of that carState, before the stop's motion) through N, R, a
  door or the belt, accepting wrongGear, reverseGear, doorOpen and seatbeltNotLatched then; P, an unknown gear and every
  other check stay as before. Since F3, in the 200 ms after a stop's motion and below 3 m/s, a refusal at most 50 ms old
  is held too (the panda saw the next stop first; card's standstill follows within that time and the stop's own window
  takes over), and the axis may still show lateral active for 30 ms (`AXIS_MAX_AGE_NS`) after the wire. At speed, with no
  stop in the last 200 ms, it returns after two stamps of bookkeeping. At a stop a wire that is not a lateral-only refusal
  (every wire of a normal stop, and of an engaged one) is decoded once and ends the call at once, its stamp remembered
  (909377590; card meets each wire about ten times); only a refusal goes on to the checks above. Each guard is pinned by a
  test (bb59464dd, and F2's and F3's own).
- **Car controller** (`opendbc/car/mazda/carcontroller.py` `LatOnlyCrawlYield`, lateral-only frames only): at
  CS.out.standstill both channels send 0 at once (as without latActive): from card's first standstill carState no
  lateral-only frame is left for the panda to block while selfdrived's withdrawal is on its way (the panda reads
  ENGINE_DATA about a frame earlier, so about 4 blocked frames a stop at most are expected; 9ecb1b6fd, which requested
  through stops, had 18-22 a stop). Below `STEER_LAT_ONLY_YIELD_MAX_SPEED` (4.5 m/s), when the driver's torque opposes the
  last command (at least 50 counts) by more than `STEER_LAT_ONLY_YIELD_DRIVER_TORQUE` (8 units), the request is 0 before
  the driver limit (the normal ramps, both channels), held while the hands read more than 8 in either direction, released
  after `STEER_LAT_ONLY_YIELD_RELEASE_FRAMES` (50 frames, 0.5 s) of relaxed hands or at 4.5 m/s. latActive, the latch and
  the panda's token stay; no alert. From the same last command it only takes the command toward 0.
- **Startup arm** (replaced by the quick start, previous section) (Z4 and F1, `stock_intent._ti_re_startup`): 1.0 s (`TI_RE_STARTUP_DWELL_NS`) of motion in D
  (carState.standstill false) with the wheel within 45 deg (`TI_RE_STARTUP_MAX_STEER_ANGLE_DEG`, F1), readiness, no fault,
  no steer fault and CANCEL not held; a stop or the wheel past 45 deg restarts it; no pedal at the arm frame, the 3
  retries 2 s apart and the 400 ms grace are unchanged. caa35bfac's 4.5 m/s and 15-unit limits are gone. The dwell stays
  because the boot grant is one per boot (16 of 94 December moving runs at drive starts and in lots lasted 1 s or less).
- **Cues**: unchanged logic. One On cue at the first activation after a disengaged arm (the startup arm; a MAIN press at a
  standstill: at the first motion); stops and pull-aways are silent; Off only on an unexplained latch loss, in D with
  MAIN on (so not for a loss in P, R or N).

**Constants** (each needs a drive before it is changed).

| What | Where | Value |
|---|---|---|
| Lateral-only withheld | `LateralOnlyGate` | standstill, not D, door, belt (no speed) |
| Arm window at a standstill | `selfdrive_hooks.TI_RE_STANDSTILL_ARM_REQUEST_NS` | 300 ms |
| Card: refused/missing grant is temporary below | `stock_aol.TI_RE_LAT_ONLY_RESUME_MPS` | 3.0 m/s |
| Card: a standstill refusal stamped from / looked at until | `aol.STANDSTILL_REFUSAL_LEAD_NS`, `STANDSTILL_REFUSAL_AFTER_MOTION_NS` | 50 ms before a stop / 200 ms after its motion (also an earlier stop's) |
| Card (F2): the stop's race refusal through N, R, a door, the belt | `STANDSTILL_REFUSAL_LEAD_NS` | stamped within 50 ms of the stop's first standstill carState |
| Card (F3): a fresh refusal after a stop's motion, below | `STANDSTILL_REFUSAL_LEAD_NS`, `TI_RE_LAT_ONLY_RESUME_MPS`, `runtime.AXIS_MAX_AGE_NS` | 50 ms old, 3.0 m/s, the axis active 30 ms after the wire |
| Crawl yield: below, driver torque, command, release | `values.CarControllerParams.STEER_LAT_ONLY_YIELD_MAX_SPEED`, `_DRIVER_TORQUE`, `_MIN_COMMAND`, `_RELEASE_FRAMES` | 4.5 m/s, 8 units, 50 counts, 50 frames (0.5 s) |
| Startup arm (removed by the quick start, previous section) | `stock_intent.TI_RE_STARTUP_DWELL_NS` (motion in D), `TI_RE_STARTUP_MAX_STEER_ANGLE_DEG` (F1) | 1.0 s, 45 deg |

**Measured** (PC, logs; `[V]` ran for this build or its fixes, `[D]` the designer's run in `logs/tools/zs/`, `[J]` a judge's
run in `logs/tools/zs-judge-*`, `[I]` inferred).
- [V] Replays of the drive starts (`inv-aol-always/card_intent_replay.py`, STARTUP=1, `build/startup_*.txt`): the first
  arm at 45--0 06:25:35.414 (caa35bfac 06:25:36.664: the 15-unit limit held it, hands at -19), 41--0 06:27:01.816 and
  4f--0 20:01:27.068 (as caa35bfac). [J] That 1.25 s gain depends on the harness: bench.py's real card arms 45--0 at
  06:25:34.974 in both trees (`zs-judge-measure/tools/intent_track.py`). [D] The qlog scan (`zs_startup_scan.txt`) is
  approximate and contradicts the rlog replays on both drives where both exist (41: scan 7.8 s earlier, replay 0 s; 45:
  scan 0 s, replay 1.25 s); the large gains it shows, 17-65 s on 3f, 4c, 47, 43 and 44, are slow driveway and
  parking-lot starts that exist only as qlogs. (e10a627f8's message quotes this scan as "earlier on 11, median 5.7 s".)
  [J] In the lots the arm comes mid-manoeuvre, 2-8 s after the first roll (43 3.6 s, 44 4.7 s, 48 4.6 s, 4c 7.6 s; with
  the gas held at the lift: 49 +12.4 s, 4f +14.8 s; `zs-judge-realworld/rw_starts.txt`).
- [V] Gate availability (`build/zs_avail_bands_*.txt`, 17 routes, MAIN on, D, not engaged, door shut, belt latched): output
  let through 100 % at every moving speed (caa35bfac 0 / 58.7 / 78.5 / 91.9 / 99.2 % at 0-2 / 2-3 / 3-4.5 / 4.5-8 / 8+ m/s),
  0 % at the standstill (1621 s). [D] The yield's share comes on top: open loop on the same drives (`zs_cf_eval.txt`, `Zv`)
  torque permitted 58 / 40 / 38 % at 0-2 / 2-3 / 3-4.5 m/s, opposition to the driver below 4.5 m/s 9 s per 1.46 h (with no
  yield 198 s, caa35bfac 76 s), about 134 silent yields an hour of not-engaged driving below 4.5 m/s.
- [J] Both other judges re-ran that open loop with the build's own `LatOnlyCrawlYield` (`zs-judge-measure/cf_built.txt`,
  `zs-judge-realworld/rw_cf.txt`): 57.6 / 40.1 / 37.7 / 98.2 % permitted at 0-2 / 2-3 / 3-4.5 / 4.5-8 m/s (caa35bfac 0.0
  / 54.8 / 73.1 / 90.4), 9 s opposing below 4.5 m/s (3 at 300+ counts; caa35bfac 76 and 29), 133 yields an hour (one per
  about 5 s of crawl, 39 an hour within 2 s of the last release), the push at the trigger p50 / p90 / max 58 / 328 / 700
  counts, 13 of 25 turned pull-aways opposed (7 at 300+; caa35bfac 8 and 2), 100+ counts per 1.46 h by band 120 / 49 /
  84 / 869 / 1937 s (caa35bfac 0 / 75 / 193 / 773 / 1914); at the last moving frame of 67 lateral-only stops the command
  was 14 counts median, p90 130, max 392.
- [V] Gate against card (`build/zs_gate_card_alignment.txt`, the logged latch and clock): 16,951 withheld frames, a missing
  grant counted in 0; the panda refusing for motion in 16,751 frames with valid CAN, a refusal read as a rejection in 0.
- [V] The panda's unchanged safety code with the real gate as host (`build/zs_host_sim_real.txt`): stops of 5/60/180 s in all
  10 pandad phases keep the token and permit at 15 km/h, motion -> permission 30-120 ms; a MAIN press at a standstill (brake
  held or not): 310 ms of requests, token kept, permission 50-120 ms after the motion; 20 stop-and-go creeps: token kept; a
  stop 80 ms after the startup arm keeps the pending boot grant (acknowledged by the window at the standstill).
- [V] Card's retention (`zs_retention_probe.py --tree`, `build/zs_retention_probe_tree_z3.txt`): the race in both orderings,
  the MAIN press, a pull-away 150 ms after it and an 80 ms blip stop keep the latch; a refusal produced after the motion, an
  immediate disable, a door and reverse reset; a refusal while creeping without a stop is Dom's, as before.
- [V] The car controller on 45--12/13 (`build-emulation/cc_replay.py`, `build/cc_45_12_steer.txt`): identical to caa35bfac
  until 06:38:16.551 (54 counts against -17 units at 3.16 m/s), 0 from 16.571, held until 4.5 m/s at 18.791, then up 10 a
  frame into the turn; the last difference at 20.864.
- [V] Equivalence (`inv-cpu/bench.py run --record` of whole segments on both trees, `bench.py compare`, session ids
  masked; `build/equiv/compare.txt`): card byte-identical on 40--48, 41--6, 41--8, 41--12, 42--12, 45--2, 45--8, 46--2,
  49--15, 4f--3, 4f--8; on 41--0 and 45--0 only the intent's allowedLatch/lateralArmed differ (the startup arm and its
  open-loop retries), on 45--12/13 only 06:38:16.561-17.570 and 20.664-20.874 (the yield, then TiCeilingGuard's dip
  timing; the bench's 3 s warm-up hides the ramp at the start of 45--13). selfdrived byte-identical on 41--0, 41--6, 41--12,
  42--12, 45--0, 45--2, 45--8, 45--12, 4f--3, 4f--8; on 40--48, 41--8, 46--2 and 49--15 only the Off cue's new second line
  (201 frames each); on 45--13 06:38:20.610-22.968 caa35bfac's gate, stateful and started by the bench at the segment
  boundary in mid-turn, withholds until the wheel is within 45 deg and its On cue follows (run continuously over
  45--12+13 it withholds nothing there, `build/gate_45_13_start.txt`). No first-use import after the warm-up in any of the
  60 runs. The December acceptance replays (`logs/tools/zs/replays.sh`, `replays/`): R1, R4, R9, R10 and the 4f--8/9
  CANCEL timing identical (the replayed CAN too), R3 only by the startup arm.
- [V] Tests: Dom's full AOL suite once (`openpilot/starpilot/aol/tests`, `build/aolfull/`): 13,473 passed (the chunk logs'
  sum; this note first said 13,476), the 28 known reds and no other.
- [V] CPU. Counting the user-space instructions of each card and selfdrived step (`build/bench_instr.py`:
  inv-cpu/bench.py with its step timer on a perf_event_open counter, so the PC's load does not move it; 2000 frames, 2
  reps, `build/instr_summary.txt`) this build equals caa35bfac within -0.37 % to +0.11 % on frames while moving (45--8,
  4f--3, 41--6 and 45--2 have no standstill frame): card AOL on 5252 -> 5242 k per frame on 45--8, 5231 -> 5227 on 4f--3
  (engaged), 5748 -> 5748 on 41--6, 5872 -> 5871 on 45--2 (lateral-only); selfdrived 3826 -> 3825, 3807 -> 3809, 4278 ->
  4269, 4282 -> 4266; on/off ratios within 0.008 (card 1.445-1.622, selfdrived 1.639-1.799). The car controller's first
  version (396b846de) cost +31.3k instructions per lateral-only frame in pycapnp field reads; ce78cc53f reads each field
  once (no output change: the 45--12/13 replay and card's recordings of 45--12, 45--13, 45--8, 41--6 identical). The
  CPU-time ranking (`integrate/rank.sh`, `build/rank_summary.txt`) ran next to a game using 3-4 cores and four jobs at
  once: per-frame times 40 % above the quiet December runs and 20 % apart between reps of the same tree, so it resolves
  nothing near 1.5 %; its minima show no increase beyond that noise. [J] The measurement judge, pinned and interleaved:
  card and selfdrived within max(1.5 %, 10 us) of caa35bfac on those four segments (moving frames). Stops were not
  covered: on 4f--8's 346 engaged-stop frames card cost +70.0k instructions per frame (+1.3 %), and card's retention
  about 204k per call at a lateral-only stop with the latch held (about +4 % of a card frame on every frame of such a
  stop; `zs-judge-measure/instr/`).
- [V] CPU at stops after 909377590 (`logs/tools/zs-fix`, card on 4f--8 frames 300-2300, pinned). Card's retention inside
  the real card (`opt_retention_real.py`): 14.0k instructions per call at an engaged stop (73.6k before), 12.1k at speed
  (12.1k before). The judge's lateral-only stop probe (`opt_retention_probe_fix.py`): 13.6k for the nine calls that meet
  a wire again, 17.1k for the first, 13.9k a call over a wire period (204k before). Frame level (`instr_by_state.py`,
  `stop_split.txt`): against caf12f78e the engaged-stop frames cost -49.4 / -61.7 / -64.8k in 3 interleaved pairs,
  moving frames -8.8 to +8.0k; against caa35bfac, 6 pairs: engaged-stop frames +5.0 to +31.8k (mean +15.0k, +0.28 %;
  median +9.7k), moving frames -11.7 to +11.4k (means +2.8k engaged, -3.6k not). Reps of one tree scatter by about
  +-15k, so the frame-level target (stop frames within +10k of caa35bfac) is met within that noise; what remains at a
  stop is the retention's per-call floor that every Mazda frame pays (about 12k with the measuring wrapper), plus about
  2k at a stop. In the test harness (`retention_instr.txt`): lateral-only stop 451k -> 11.9k a call over a wire period,
  engaged stop 165k -> 11.9k, at speed 8.7k -> 8.8k; the stop-instant race (a few frames a stop, the full path) 458k ->
  470k.
- [V] The fixes' acceptance (`logs/tools/zs-fix`). Card's retention probe and stop probe on the tree: byte-identical to
  the build's (`zs_retention_probe_tree_fix.txt`, `zs_stop_probe_fix.txt`). The December replays R1, R3 (41--0, 45--0),
  R4, R9, R10 and the 4f--8/9 CANCEL timing: identical to the build's (`replays/`). Card's whole-segment recordings of
  the 15 equivalence segments: byte-identical to caf12f78e's, no first-use import in 30 runs (`equiv/compare.txt`). The
  retention before and after 909377590, step for step through card's real feedback on 30 named sequences and 500 random
  drives (167,345 calls, 1,271 held): identical (`shortcut_differential.txt`). The judges' mutants of the retention's 16
  guards and of the hold's 4 terms, with their own tool and strings: all killed (`mutations_guards_judge_strings.txt`,
  `mutations_z2_hold.txt`); 29 mutants of the retention as it stands, its guards and both windows (`mutate_final.py`):
  all killed after 74be7c08d (`mutations_final.txt`). Selfdrived, the gate, the panda sim, the availability bands and the gate/card alignment are
  untouched by the fixes (no change to selfdrive_hooks.py, stock_aol.py, selfdrived.py or the panda) and were not
  re-run.
- [V] F1-F3 (`logs/tools/zr/fu/`, against the rebased head bdce8bc75 in `x86-zr-base` and the deployed 346cc9ab0 in
  `x86-td`, read-only):
  - F1 drive starts in the card_intent_replay harness (`f1/startup_f1.py` = inv-aol-always/card_intent_replay.py
    STARTUP=1, `f1/startup_{deployed,base,f1}.txt`): 41--0 06:27:01.816 on all three; 45--0 06:25:35.414 (346cc9ab0
    06:25:36.664); 4f--0 20:01:27.068, 51--0 11:58:40.376 and 55--0 19:44:56.221 on all three (gas lift-offs); 50--0
    07:40:46.921 (346cc9ab0 07:40:56.696); 52--4 12:27:59.512 at -44.5 deg and 3.6 m/s, the wheel swinging back through
    centre (without F1 12:27:59.092; the wheel was at +465 deg at 12:27:55.8, 3.3 s before that, and about +160 deg 1 s
    before; `zr-judge-realworld/traces/trace_52_4.txt`; the device 12:28:09.044). [J] Harness outputs, not arm times,
    where they differ (the measurement and real-world judges): the real card (`bench.py --record` of both trees,
    `zr-judge-measure/f1/rec_starts.txt`) arms 346cc9ab0 and this build together on 41--0 06:27:01.838, 45--0
    06:25:34.974, 4f--0 20:01:27.068, 51--0 11:58:40.376 and 55--0 19:44:56.221 (51 and 55 as the device). On 50--0 the
    device (caa35bfac, whose startup arm and card are 346cc9ab0's) armed at 07:40:45.730 (5.4 m/s, wheel +15 deg),
    refused for the camera at .821; both trees' replays lose readiness at 07:40:45.739 to that logged request
    (`zr-judge-realworld/traces/startup_probe_50_0_*.txt`: this rule's dwell began at 07:40:44.729), so this build arms at
    the device's moment too; 346cc9ab0's replayed 07:40:56.696 is the driver's engagement (the cruise on at 07:40:57.08).
    52--4 starts mid-drive and the real card arms on neither tree, so its +0.4 s is the harness's. 1e2850515's message
    ("45--0 1.25 s, 50--0 9.8 s earlier", "+464 deg 1 s before") quotes the harness. The qlog scan
    (`f1/startup_scan_f1.txt`, 19 starts with an arm, approximate): F1 never later than caa35bfac's rule; later than
    without F1 on 9 (40 +0.2, 52 +0.4, 49 +2.6, 48 +5.7, 42 +6.7, 47 +8.7, 44 +16.9, 43 +22.3, 3f +65 s; on 3f a 47 s P
    stop between). `f1/negctl_f1.txt`: the new startup tests fail without the wheel term.
  - F2: zr's real selfdrived over 52--5's lateral-only stop with the carState edited and a race wire (`sd_replay_cs.py`,
    `f2_sd/`): N and R 'none' with wrongGear (+reverseGear), a door 'none' with doorOpen, the belt 'availabilityPause'
    (acknowledged) while the race refusal is its newest wire, P 'availabilityPause' unacknowledged from the first P step
    (346cc9ab0's selfdrived the same, `f2_sd/sd_52_5_park_deployed.txt`). Card under those (`f2/realaxis.py`): before F2
    N, R, the door and the belt with the axis 'none' reset at 20-90 ms (the belt with selfdrived's pause was kept by Dom's
    ordinary-warning retention, `negctl_f2.txt`), after F2 all four kept at 20-300 ms with or without the race; P reset at
    every timing on both (`realaxis_{base,f2}.txt`). The final real-world
    judge's shift test with the race-window expectation updated (`f2/judge/test_zsfrw_shift_f2.txt`): 40 passed (N, R,
    door, belt 12/12 kept at 20-90 ms; P reset). `f2/negctl_f2.txt`: 18 new cases fail with bdce8bc75's aol.py.
  - F3: the final safety judge's runs on the head (`f3/judge/`): stop_matrix.py A, B and C 0 resets in every row (B 2-12
    and C 2-19 of 120 before; the caa35bfac-like control 42/120); test_zsf_creep_race.py's finding inverts (kept for 50,
    80, 120 ms creeps), its four controls pass; clean drives 95 -> 4 resets on seeds 200-214 and 104 -> 7 on 215-229, every
    one left a model jump from 3.5-8 m/s to 0 in 10 ms (`f3/debug_b2.py`); the envelope drives (`f3/judge/
    test_zsf_retention_props_zr.py`: the judge's P1-P7 widened only by F2's and F3's own bounds) no violation but the
    judge's own seed 38 (P1: a wire from another panda after an identity change, failing as at bdce8bc75); held steps over
    seeds 0-39: 7,638 at stops, 22 by F2, 442 by F3's fresh-refusal hold, 273 by its axis allowance. `f3/negctl_f3.txt`: 8
    fail with F2's aol.py. (The control those runs and a14e926b4 cite for the 3 m/s bound never reached it; c88f70254's
    tests do. The zs final safety judge's original envelope test fails all 40 seeds by design, on F3's fresh hold and
    axis allowance; only the widened copy passes, and its F2/F3 checks restate the code's own bounds.)
  - F3 under ENGINE_DATA flicker (the safety judge's closed-loop model `zr-judge-safety/tests/zrj_sim.py`, re-run here over
    every timing, 10 pandad phases x lags 1-3: `logs/tools/zr-fix/chain_all.py`, `chain_all.txt`): the token lost at a
    stop, then a 3 s pull-away creep flickering at the floor (10-30 ms stops, 30-80 ms of motion). This build resets
    2.98-3.15 s after the first motion, when the flicker ends, in every timing of the 10/30, 10/40, 20/40 and 30/50 ms
    patterns (20/80 ms: 0.09-3.1 s); F2 alone and bdce8bc75 reset at a median 0.09-0.2 s, but also up to 3.1 s in the
    timings where every wire lands on a flicker standstill (the stop windows already chain there). Each hold is at most
    50 ms per refused wire; the next flicker stop takes the refusal into its own window and the hold starts again. No
    torque meanwhile (every wire refuses). [J] Random drives with a token loss (`zr-judge-safety/tests/loss_latency.py`):
    median 160 ms, p90 1.8 s, max 3.66 s, partly Dom's crawl retention. The judge's bounded variants (judge-only,
    `tests/aol_head_bounded2.py`, `bounded3.py`: the fresh-refusal hold only within T of the motion of the last stop of
    at least 50 ms): T = 500 ms chains at most 0.8 s with 15 clean-drive resets on seeds 200-214, T = 1.5 s 1.6 s and 9
    (this build 4, bdce8bc75 95). No moving run of 300 ms or less between two standstills in 217 rlogs (the zs final
    safety judge's blip scan), so this cost and F3's benefit are both the model's only.
  - CPU, card instructions per call of the retention (`f3/retention_instr_zr.py`, repeated on one core in
    `retention_instr_repeat.txt`): at speed and on crawl frames with no stop 8.7k -> 9.0k, a stop's wire 10.7k -> 11.0k
    (hit) / 20.7k -> 20.9k (miss), the race's full path 468k -> 470k (about 9 % of a card frame, on the up to 10 frames a
    race refusal is the newest wire; F2 and F3 add such frames only at exits and short creeps, which logged replays
    cannot exercise: per-call numbers only); the +0.3k on the unchanged fast path is reproducible
    (inferred: the larger frame of the function, which now has more locals; 0.006 % of a card frame). The judge's
    prototype form cost 14.1k at speed and 17.2k at a crawl (`retention_instr_zr_v1.txt`). Per card step (`cpu/instr_summary.txt`, zs/build/bench_instr.py, 3 interleaved reps of 2000 frames): 45--8
    +0.12 %, 4f--8 +0.12 %, 52--5 +0.10 %, 51--8 +0.22 % (min to min; one tree's reps scatter up to 0.6 %); on 51--8 the
    difference is F1's wheel read while the bench's startup arm is still pending (each replayed segment starts as a drive
    start): with F1's term removed it equals the base (`cpu/instr_51_8_f1split.txt`). On the car that read happens only
    before the drive's first arm.
  - zs's retention and stop probes (`probes_diff.txt`): every verdict as before; the frame where the axis is still
    active at the race is now held by this retention instead of Dom's stop retention, and the token-lapsed pull-away
    resets 60 ms later (F3, by design). zs's acceptance replays: `zs_replays/` against `zr/zs_replays/` identical but
    one open-loop startup retry on 45--0, which F1 moves from 06:25:46.853 (the wheel at -51 deg) to 48.842
    (`zs_replays_compare.txt`). Card and selfdrived over the AOL-era rlogs against bdce8bc75 (`equiv/compare.txt`): 114
    rlogs, 228 comparisons: 221 with 0 differing frames, 4 failed on both trees (4f--15 and 50--18 have no carParams, as
    at the rebase), 3 differ, all card's aolIntentWire only with sendcan identical: on 45--0, 4f--0 and 50--0 the
    replay's open-loop startup retries (the logged panda never grants the replayed arm) that F1 keeps off a turned wheel
    (45--0 06:25:46.853 at -51 deg -> 48.842, 4f--0 20:01:32.809 at -96 deg -> 47.710, 50--0 07:40:54.805 at -232 deg ->
    after the segment); the first arms identical. selfdrived identical on all 112, the TI fault segments (4f--6, 42--12,
    45--15/16) and route 50's camera faults included. No logged stop has a shift, door or belt with the latch held or a
    short-creep race (the logged wire follows the old build's request), so F2 and F3 cannot differ there.

**Known gaps, said plainly.**
- No lateral-only torque below 0.84 km/h: the panda refuses at an exact stop (firmware below). The controller's request
  there is usually a few counts (median 14 at the last moving frame of 67 lateral-only stops), up to 392 with the wheel
  straight while parking and 246 in a turn, and Z5 sends 0 at once.
- **P drops the latch** (Dom's AOL, in 346cc9ab0 as here; found while building F2): selfdrived's axis is
  an unacknowledged 'availabilityPause' from the first step in P (wrongGear is excused only in N and R,
  `runtime.known_reverse_pause`), and card's transport feedback fails on it (`transport_pause.py` observe, the
  not-'none' branch). No cue in P (the Off cue needs D), none at the next D, no steering until MAIN is cycled or SET
  pressed; the startup arm does not come back (one per drive). Shown with the real selfdrived and card
  (`logs/tools/zr/fu/f2_sd/sd_52_5_park*.txt`, `fu/f2/realaxis_*.txt`), not driven: every logged shift to P had the latch
  already off. See the owner decisions.
- MAIN pressed in P, R or N does not arm (selfdrived asks for no lateral outside D, so the panda's pending grant
  lapses): press it in D. At a standstill in D a press arms only with the doors shut and the belt latched (the gate's
  window needs them) and with selfdrived seeing it within about 200 ms (panda sim: kept in 10/10 phases up to 200 ms of
  lag, 6/10 at 250, 1/10 at 300); a shift out of D (N, R or P), a door or the belt within about 0.4 s after the press
  (the 300 ms window plus one wire) loses it too: card resets at that exit (lost at 50, 90, 200 and 350 ms; kept from
  500 ms by N, R, a door or the belt, never by P; `zr-judge-realworld/tests/test_zrjrw_main_press_exit.txt`, re-run in
  `zr-fix/main_press_exit_rerun.txt`). F2 covers a stop's own race refusal, not the arm window's. A lost press has no cue
  at all (lateral was never active): the arm is refused at the pull-away and dropped (sim S2: token lost in 4/4
  phases).
- A SET or RES below 19 mph before the startup arm still uses up the boot grant; MAIN recovers, now also at a
  standstill.
- The startup arm also arms while creeping with a door open or the belt unlatched (with the wheel within 45 deg);
  steering and the On chime then start when the door is shut or the belt latched while moving.
- At the stop instant the latch still drops, with an Off cue (silently when a soft-disable alert is up, which suppresses
  the cue), when a commIssue, commIssueAvgFreq, selfdrivedLagging, the parking brake or CANCEL lands inside the ~100 ms
  the race refusal is the newest wire: the retention takes no soft or user disable but pcmDisable/pedalPressed (and,
  since F2, the four that leaving the stop brings), while a stop without the race survives those
  (`logs/tools/zs-judge-safety/tests/test_zsj_card.py`). Left as it is: it needs the event's onset inside those 100 ms at
  a stop where the panda raced selfdrived, and it fails safe. The safety judge's optional widening (accept the
  availability-only events and parkBrake) is not built. A card stall of more than 50 ms at a stop, or a panda token lost
  at the stop, also resets the latch as before.
- What F2 does not cover: P (above); a gear other than D, N, R or P; a stop that began out of D, with a door open or the
  belt unlatched (a shift before the car stopped resets at the shift itself, while still moving: the rolling shift
  below; a door or the belt opened while moving does not race, the panda does not read them and selfdrived withdraws
  before the stop); a
  refusal stamped more than 50 ms after the stop's first standstill carState, or more than 50 ms before it (that edge
  pinned since 13950b75f); any other event at the same time; the race refusal of an earlier stop when ENGINE_DATA
  flickered and the driver leaves the later stop (F2 checks only the current stop's stamp: reset in 1 of 10 pandad
  phases in the safety judge's model, silently in N or R); the standstill MAIN press's arm window (above). All of them
  fail safe: the latch drops, no torque. When the token was really lost at the stop, F2 moves that drop from N or R (no
  cue) to the pull-away in D, where the Off cue plays (the safety judge's model).
- **The rolling shift: a shift out of D while still creeping forward can end always-on lateral silently** (the final
  safety judge, `logs/tools/zr-final-safety-1`, reproducers in `mine/`). The panda reads the gear frame 0x228 itself,
  before card's carState (`mazda_stock_aol.h:105`, `:128`), so pandad can publish the lateral-only request refused, and
  card's first N or R carState then resets the latch in Dom's transport feedback: the retention returns at its moving
  early return (`aol.py:304`), and F2 holds only a stop's own race refusal. Closed loop 21 of 60 timings at 0.3-2.5 m/s;
  with the panda's own code 0, 1 and 3 of 10 pandad phases at 10, 20 and 40 ms of host lag. The panda keeps its token,
  but nothing is heard (AolCues' Off cue needs D) in N or R or at the next D, and nothing steers until MAIN is cycled in
  D or SET pressed. New below about 2 m/s (346cc9ab0's gate withheld lateral-only at 0.5-1.5 m/s); the same race exists
  at 2 m/s and above on 346cc9ab0. The logs have 4 shifts out of D while moving in 272 rlogs (0.19-1.08 m/s,
  `shift_out_scan.txt`), two mid-drive with MAIN on (0a--1 10:49:32.247, 0d--11 19:23:17.431), the latch off in all
  four. Fails safe (no torque). A host-only hold for it is an owner decision.
- What F3 does not cover: the clean random drives keep 11 resets in 30 seeds, each a model jump from 3.5-8 m/s to 0 in
  10 ms (not a car); a creep longer than 200 ms with no grant (none in the judge's matrix: by then the panda has granted
  and Dom's stop retention holds). And what it costs: each hold is at most 50 ms per refused wire, but under ENGINE_DATA
  flicker the holds chain from stop to stop (the next flicker stop within 50 ms takes the refusal into its own window,
  which holds it 200 ms past that stop's motion, and the next wire is fresh again), so a genuine loss of the panda's
  token at a stop stays hidden, no torque and no cue, for as long as the flicker lasts: 2.98-3.15 s after the first
  motion through a 3 s flicker creep in the model, against a median 0.09-0.2 s before F3 (up to 3.1 s already in the
  timings where every wire met a flicker standstill; Measured). Without flicker a genuine refusal produced after a stop's
  motion below 3 m/s resets 50 ms later than before (60 ms after its stamp), and one decided within 50 ms before a stop
  is held until the first wire after the next motion, as the existing gap at a stop (now also when card first meets it
  still moving). a14e926b4's message ("at most 50 ms later") states the per-wire bound only. Flicker has not been seen
  in 217 rlogs. A cap on the chain is an owner decision.
- A genuine refusal decided up to 50 ms before card's first standstill carState, or during the 300 ms arm window (a
  lapsed MAIN grant), is held until the first wire produced after the motion: no torque meanwhile (the panda has no
  token), and the Off cue comes at the pull-away. A genuine refusal while crawling with no stop in between is held by
  Dom's stop retention until 3 m/s or the next stop (no torque meanwhile), as at caa35bfac: about 2 s at a steady 2 m/s
  in the safety judge's token-loss model. Since this build steers from 0.5 mph, that silent span now covers speeds where
  you expect steering (346cc9ab0: its 2-3 m/s band).
- Rolling backwards in D counts as moving (the wheel speeds and ENGINE_DATA have no sign): on a hill, or after R -> D
  while still rolling back, lateral-only can steer from about 0.5 mph (up to the 700 ceiling, see above) and the
  startup arm can arm. caa35bfac's 2 m/s floor kept it out. No direction signal is used; a first-drive check. The panda
  permits there too (the safety judge's sim with the panda's own code, `zr-judge-safety/panda/panda_3pt.py`: 5 of 5
  phases while rolling back at 2 km/h in D after R), and the model's path is a forward path. The logs have 10 shifts
  into D while still rolling back in 272 rlogs (R -> N -> D at 0.43-1.11 m/s for 0.47-0.92 s, 8 at drive starts, 9 with
  the wheel past 45 deg; `zr-judge-safety/rd_roll_scan.txt`): F1 and the 1 s dwell keep the startup arm off all of
  them, but a latch armed earlier in the drive (a 3-point turn, backing into a space) steers there, and F2 keeps the
  latch through a few more 3-point turns (those with the shift inside the race window). A host-only rule is an owner
  decision.
- The yield also holds while the hands steer the same way as the request (45--12 06:38:17.7-18.7: caa35bfac's command
  went into the turn with the driver while the yield held 0). A guiding or firm grip (6-16 units; the owner's hands read
  more than 6 for 58 % of crawl time) gets little crawl steering: 32 % permitted with guiding hands. That is the main
  way this falls short of "always on" at a crawl; the knobs are 12 units (`Zv12`) or `Zva`. At or above 4.5 m/s the TI
  may still hold a turn while the driver lets the wheel unwind (45--13 06:38:19-21), unchanged.
- Below 4.5 m/s nothing bounds the push before the yield, or the wheel's motion under relaxed hands, but the 700-count
  ceiling and the 10-count ramp (the torque controller's KP is 250 at 1 m/s, `latcontrol_torque.py:34-35`).
- A one-frame ENGINE_DATA standstill that card misses (two frames in one card batch): the panda zeroes its 0x243 rate
  state on the frame it refuses (`lateral.h:141-148`) while the host keeps its command, so later non-zero 0x243 frames
  are blocked until the command passes near 0; the TI frame 0x249 has no rate check and keeps steering. Not seen: card
  saw all 6 standstill runs in D in the rlogs (30-316 frames). Log check: `safetyTxBlocked` growing outside stops.
- The TI commands more at a crawl (about 120 s more of 100+ counts at 0-2 m/s per 1.46 h); a December TK_WLOAD (0x33)
  came at 4 mph pulling away (42--12 12:13:49, engaged, -115 counts, a 31 s outage). Watch `mazdaTiFault` per hour at a
  crawl.
- Closed loop is not measured: the hands-off and relaxed-hands authority at walking pace, the yield's feel, the On chime
  in a parking lot, the model's path at a crawl in lots. None of the logs has a lateral-only stop with the latch held
  under this build's gate, a MAIN press at a standstill in D, or a shift, door or belt with the latch held (every logged
  exit from D, 18 in the rlogs, had the latch already off), so stops, the standstill MAIN press, F2 and F3 are shown by
  tests, probes, the panda sim and replays of the real selfdrived with an edited carState only.
- The card retention's per-call floor, about 9-12k instructions on every Mazda frame (moving too), is the remaining CPU
  cost (see Measured); F1-F3 add about 0.3k a call to it (8.7-8.8k -> 9.0-9.1k moving, 11.8k -> 12.1k per stop frame over
  a wire period; the measurement judge's re-run), still about 0.006 % of a card frame. Not in those figures: controlsd
  runs its steering controller whenever lateral is active, about 18 % of a core more than with lateral off (the final
  real-world judge's fit over December procLog windows, `zr-final-realworld-1/cpu_latactive.txt`), so it now sits at
  that normal cruising level while lateral-only crawls too: no new peak, nowhere near double.
- Since the rebase, with the safety fix build's camera cues (inferred from the code and zs's card tests, not driven):
  - a camera fault that starts and ends while lateral-only crawls below 3 m/s: the panda clears its token, Dom's stop
    retention holds the refusal to 3 m/s (or the next stop), and the latch then drops silently if steering was last active
    more than 2 s before and the fault has cleared (E1 names it only while the fault is shown; the logged faults lasted
    42-90 s). 346cc9ab0 had the same in its 2-3 m/s band; below 2 m/s its gate held the output, so its Off cue came at the
    resume. No torque meanwhile.
  - a MAIN press at a standstill refused for the camera is told at the pull-away, not at the press (card's retention holds
    the arm window's refusals whatever the panda's reason; 346cc9ab0 never armed at a standstill).
  - a TI fault while lateral-only steers at a crawl gives no Torque Interceptor warning (steerFaultTemporary withdraws
    lateral at once below about 25 mph) but the existing "Steering Assist Temporarily Unavailable", and that only once
    the hands let go of the wheel (not while steeringPressed), so it can be silent at first; the TI warning
    section's unconfirmed latch drop at the first faulted LKAS_BLOCK frame in steering-only (51--3, 51--7) can now also
    happen below 3 m/s, where lateral-only steers since this build.
- The rebase's equivalence cannot replay this build's closed loop at stops and pull-aways: the logged wire follows the old
  build's request. Its card therefore resets the latch 0.4 s past 3 m/s after a turned pull-away that build held for the
  wheel (50--13 07:53:46.636, 51--1, 52--5, 52--6): on the car the request goes out from the first motion and is granted.

**Owner decisions (none needed to drive this build; each is a code change and a push).**
- **The crawl yield's strength**: `STEER_LAT_ONLY_YIELD_DRIVER_TORQUE` 8 -> 12 (`Zv12`: 67 / 53 / 52 % permitted at 0-2 /
  2-3 / 3-4.5 m/s, 47 s opposing per 1.46 h) if it lets go too eagerly; `Zva` (held only while the hands oppose; exists
  only as a variant in `zs_cf_eval`); 6 units or a 1.0 s release (`Zv1`) if the push before it lets go is too strong.
- **A speed-scaled lateral-only ceiling below about 2 m/s**: would bound the push before the yield and the wheel's motion
  under relaxed hands without changing the yield (the spec rejected a crawl cap on the count of opposed pull-aways, not on
  their size). Not built.
- **After P**: (a) an Off cue when D comes back after the latch was dropped in P (AolCues remembers the drop and plays
  "Steering Assist Off / Cycle MAIN or press SET" at the first D with MAIN on), or (b) keep the latch through P at a
  standstill like N and R (Dom's AOL rule; wider, it touches every brand's runtime unless gated). Neither built: P's drop is
  346cc9ab0's behaviour too. The real-world judge recommends (a), AolCues only and TI_RE only, as the first follow-up
  after the first drive: the lot arm can now come before a P stop in the lot, which 346cc9ab0's 10 mph arm usually did
  not (not seen with F1 in 21 December drives).
- **A distinct sound for the Off and Available cues** (the Off cues chime since the quick start's Q8, previous
  section; Available still beeps): every AOL and steering cue is the same prompt sound
  (`selfdrive_hooks._cue`, `steer_status._cue`), so with the screen off On and Off are told apart only by a tap. Not built.
- **F3's chain under ENGINE_DATA flicker**: cap it, e.g. hold a fresh refusal only within a fixed time of the motion of
  the last stop that lasted at least 50 ms (the safety judge's judge-only prototypes: 500 ms chains at most 0.8 s with 15
  clean-drive resets on seeds 200-214, 1.5 s 1.6 s with 9; as built about 3 s with 4; bdce8bc75 95), or drop F3. Both its
  benefit and this cost exist only in the model (no flicker or short creep in 217 rlogs). Not built.
- **Rolling back after R** (built in the quick start as Q2: R, or N at a standstill, previous section) (the safety judge, host only): after any gear other than D, `LateralOnlyGate` (and card's mirror
  `TiReLateralOnlyHold`) would withhold lateral-only until the first standstill in D or 2 m/s. Forward motion after R
  always starts from a standstill, so forward driving would lose nothing. Not built. The final real-world judge suggests
  it as the second follow-up: in 10 of the 46 logged stops the owner shifted into D while still rolling back, once
  mid-drive in a 3-point turn with the latch held (0a 10:49:36.9).
- **A hold for the rolling shift** (the final safety judge, host only, in `aol.retain_standstill_refusal`): on every
  moving frame remember card's last carState in D with the doors shut and the belt latched, and hold a lateral-only
  refusal stamped within `STANDSTILL_REFUSAL_LEAD_NS` before card's first N/R carState after it, through N/R with
  wrongGear/reverseGear only, for that one wire, with the same guards. The panda keeps its token through the shift, so
  steering would resume at the next D. Cost: 2-3 pycapnp reads per moving frame (re-measure the per-call floor).
  Not built.
- **The startup arm's door and belt** (built in the quick start as Q3, previous section): adding "door shut and belt latched" to the startup arm's steady second
  (`stock_intent._ti_re_startup`) would keep the first On sound and steering off a belt latched mid-turn in a lot. The
  startup arm only, withholds only. Not built.
- **Firmware FW-1/FW-2: not recommended** (below); FW-3 never.
- **Dropping a follow-up**: F1 (1e2850515) reverts alone (only the receipt conflicts). F3 goes with the tests that pin its
  3 m/s bound: revert c88f70254, then a14e926b4 (only the receipt conflicts). F2 (acca71fe8) shares lines of `aol.py` with
  F3, so it goes with F3 (then 13950b75f, then acca71fe8) or by hand. F1 if the owner prefers the earlier chime in lots
  to the straight wheel.

**Firmware (owner decision; not needed and not recommended).** Lateral-only at an exact standstill needs the panda:
FW-1 changes `mazda_stock_aol.h:105` `(controls_allowed || (mazda_aol_token && vehicle_moving))` to
`(controls_allowed || mazda_aol_token)` for TI_RE (the boot grant at L160 keeps `vehicle_moving`), with the host no longer
withholding or zeroing at a standstill. It removes the panda's only independent guard against lateral-only torque while the
car stands in D (the panda sees no door, belt or hands, and the TI frame has no driver-torque check) for no lane-keeping
gain (at 0 m/s there is no lane to keep; the request at the last moving frame is usually a few counts, median 14 over 67
lateral-only stops, up to 392 with the wheel straight while parking and 246 in a turn, and Z5 sends 0 at the stop).
FW-2 (narrower): only a token that already
permitted while moving in D keeps permitting at a standstill (`logs/tools/zs-inv-panda/zs_lib.py` `PERMISSION_HOLD`,
needs its own move-then-stop test).
FW-3 (boot grant at a standstill): never. Steps for either: replace `test_mazda_ti_aol.py::test_token_needs_motion_but_
engaged_control_does_not` (the one pinning test), groups safety-mazda, aol-mazda, starpilot-mazda; build in a throwaway
worktree (`verify.py firmware --run`, `firmware --reproduce`, `compiled --record firmware`, commit the 17
`panda/board/obj/*.bin.signed` and `gitversion.h`, receipt, commit-check); pandad flashes it at the first boot after the
install when the signature differs (`selfdrive/pandad/pandad.py:25-56`).

**First drive (in this order; the screen off, listen for the prompt sound, which is the same for On and Off: tap the
screen when it matters which).**
1. Empty lot first: creep straight with light hands, then relax your grip (not hands off) for a moment: how strongly
   does it turn the wheel at walking pace? Then turn out of a stop against it: how firm is the push, does it let go
   within a fraction of a second?
2. (Replaced by the quick start's first-drive items 1-3, previous section.) A lot drive start (F1): the On sound 1 s
   after rolling in D with the wheel within 45 deg and no pedal pressed (after the
   usual 12-16 s of start-up), never with the wheel past 45 deg in the second before (unless a door was open or the belt
   unlatched when it armed: then it comes when they are shut and latched, at any angle); it can come just before the
   next turn. Steering from then on at any angle. Note where it came.
3. Red lights and stop signs: steering down to the stop and from the first roll, no sound at the stop or the pull-away; a
   small twitch of the wheel at the stop is possible. Also an engaged (MRCC) stop ended with the brake or CANCEL at the
   standstill, then the pull-away: only the disengage chime, and lateral-only from the first roll (the commonest
   engaged stop; tested, never driven).
4. MAIN off/on at a red light, in D, doors shut, belt latched, and stay in D for half a second: the On sound as you pull
   away. (With a door open or the belt unlatched, or N, R, P, a door or the belt within about 0.4 s of the press, nothing
   happens and nothing is heard: press it again in D.)
5. A turn out of a stop that reaches 10 mph before the wheel is straight: it keeps steering through the unwinding (no
   straight-wheel wait any more); note any push against the unwinding.
6. A 3-point turn (F2): stop fully, then D -> R, back up, stop fully, then D: steering at the first roll in D and no
   sound. If it does not steer, note the time and whether the car was still creeping at the shift, and cycle MAIN in D.
   (Shifting out of D while still creeping forward can end always-on lateral silently, the rolling shift in Known gaps;
   shifting R -> D while still rolling back lets it steer as the car rolls backwards: item 8.)
7. P (unchanged from 346cc9ab0, so expected): shift into P at a stop, then D and drive off: no steering and no sound;
   cycle MAIN in D: the On sound and steering. Note how often this happens on ordinary drives, and whether a P stop in a
   lot came after the first chime (the owner decision on P).
8. On a hill, in an empty place, at walking pace, hands on the wheel: let it roll back a little in D; and once shift R -> D
   while still rolling back slowly (brake almost to a stop first). Note any wheel movement.
9. Logs after the drive: no latch drop at stops (`inv-aol-always/aol_scan.py`, `logs/tools/event_scan.py`);
   `pandaStates.safetyTxBlocked` growing by at most one TI+LKAS cycle (2-4 frames) per lateral-only stop (9ecb1b6fd:
   18-22) and not at all outside stops; no canBusMissing or Controls Mismatch at stops; any shift, door or belt at a stop
   with the latch held (`logs/tools/zr/fu/exits_scan.py`, rlog) and whether the latch survived; shifts out of D while
   still moving (`logs/tools/zr-final-safety-1/shift_out_scan.py`) and whether the latch survived; `mazdaTiFault` per
   hour at a crawl against December's (about 1 per 20 rlog-minutes); lateral-only time below 4.5 m/s and yields per hour
   against `zs_cf_eval.txt` (133 an hour); the stops through `logs/tools/zr-final-realworld-1/ride_stops.py`
   (ALL_MAIN=1); procLog card at most about 55 %, selfdrived about 50 % (as caa35bfac), controlsd about 45-50 % while
   lateral-only crawls (its cruising level, not a regression).
10. With the safety fix build's cues, on a cold morning with a camera fault: a lateral-only stop during the fault gives
    "Steering Assist Off / Car Camera Unavailable" at the pull-away (the same sound as On: tap the screen), and once the
    camera is back "Steering Assist Available / Cycle MAIN or press SET"; MAIN cycled at a standstill (in D, doors shut,
    belt latched) then arms, with the On sound as you pull away. Engaged it is the safety fix build's orange warning, as
    before.
11. If the yield feels too eager (steering off whenever the hands guide the wheel) or its push too strong, see the owner
    decisions (`Zv12`, `Zv1`).


## The Torque Interceptor dropout warning (2026-12-18)

Built on b9d564bdd after the owner's "push it and add the dropout warning, warn only". Spec `logs/tools/td/SPEC-TD.md`
(T1, T2; T3 left to the owner), two investigations (`logs/tools/td/inv-scan`, `inv-events`) and the device's tune
exports (`~/tune_export_*.tar`: route 00000028 in October, route 00000099 on 11-09;
`logs/tools/td/design/exports_scan.txt`, `route99.txt`). Python only: no panda firmware, pandad, cereal schema or
EventName change (`verify.py compiled`: nothing stale). The Torque Interceptor + radar emulation car only
(`stock_aol.ti_re_qualified`; the warning with `marked_only=True`, as S3): param 0, a TI without radar emulation and
every other brand run what they ran before.

**Since the quick start (2026-12-21, branch `sp7-zero-speed-q`, the section at the top).** Q7 (53c087156) gives a TI
fault in the LKAS_BLOCK band the same warning: below about 25 mph the fault's steerFaultTemporary withdraws lateral at
once, so this warning's 0.5 s debounce never ran and only steerTempUnavailableSilent's beep spoke (5f--4 14:46:08.00).
When steering active within 1 s is withdrawn that way (engaged or the always-on latch armed), the episode starts at
once as "Steering Unavailable" / "Torque Interceptor Fault: Take the Wheel", warningSoft and the dash for 2 s, then
silent at MID while withdrawn; inside an episode a band crossing or a re-trip only changes the text. Q5 (5703ba81a)
keeps the always-on latch through the TI's own driver override (no fault: carstate.ti_fault) and silences its
"Temporarily Unavailable". The owner decision below on LKAS_BLOCK during a TI fault is unchanged (no disengage).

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
  12:01:39.8 at 27 mph (then AolCues' "Steering Assist Off / Cycle MAIN while moving, or press SET"; zero-speed build:
  "Cycle MAIN or press SET"), 51--7 12:04:53.2 at 20 mph (silent: a MAIN press had armed it under 1 s before).
  Steering-only then stays off after the TI recovers until MAIN or SET. Cause not traced (intent.py's native_rejection or
  disarming_fault paths).
- A future reader of carState.carFaultedNonCritical (an event at a Dom rebase) would change what the fault does:
  `test_steer_status.test_nothing_else_reads_the_flag` fails first. It scans .py/.pyi/.pyx/.c/.cc/.h/.hpp/.capnp under
  five directories (not .cpp, mapd_repo, jetlink_repo or panda); today no reader exists anywhere (the safety judge's git
  grep over the whole tree, C++ getters and Go accessors included). The guard's `CS._get` needs pycapnp's getter (2.1.0,
  pinned): the starpilot-mazda tests run it.
- Not pinned by a test: card's flag before the TI's first frame is False (a mutant returning True passes; moot, since
  without TI_FEEDBACK the car has canBusMissing and never steers, routes 0-9). The docstring of `carstate.ti_fault` says
  a running TI costs two comparisons; it is four, about 1.2k instructions per card frame in all (a comment, left as is).
- The zero-speed build was rebased onto this build on 2026-12-19 (`sp7-zero-speed-r`, its section above): only prebuilt.json
  conflicted in its code commits. Re-run there: test_steer_status.py (with four new stop and pull-away cases),
  `td/replays_td.sh` (adapted copy `logs/tools/zr/replays_td_zr.sh`: identical to this build but for selfdrived.py's
  call-site line numbers) and the whole-segment equivalence (`zr/equiv_zr.sh`, every AOL-era rlog: the TI fault segments
  4f--6, 42--12 and 45--15/16 0-difference in card and selfdrived). It does not change where the warning can start: at a
  lateral-only crawl, where that build steers, a TI fault withdraws lateral at once (steerFaultTemporary). Its follow-ups
  F1-F3 (2026-12-19) touch only card's startup arm and standstill retention; the TI fault segments are still 0-difference
  in card and selfdrived against the rebase (`logs/tools/zr/fu/equiv/compare.txt`).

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
  moving, or press SET" (zero-speed build: "Cycle MAIN or press SET", here and below) at the next disengage (brake or
  CANCEL) with steering active within 2 s ("Car Camera Unavailable" as its second line while the fault is still shown); a
  disengage with no steering in those 2 s (07:44:33's CANCEL) gets no Off cue; the camera's fault clear for 1 s after a
  lost latch, not engaged, MAIN on, in D: one "Steering Assist Available / Cycle MAIN while moving, or press SET"
  (engaged at that moment, steering simply returns).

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
  engaged, MAIN on and in D: "Steering Assist Available / Cycle MAIN while moving, or press SET" (zero-speed build:
  "Cycle MAIN or press SET", here and below); steering-only does not come back by itself.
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
   "Steering Assist Off / Cycle MAIN or press SET" (346cc9ab0: "Cycle MAIN while moving, or press SET").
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
- The zero-speed build was rebased onto 346cc9ab0 (this build plus the TI warning) on 2026-12-19 (`sp7-zero-speed-r`, its
  section above): only prebuilt.json conflicted in its code commits, the HANDOFF was merged by hand. `steer_status.
  REARM_HINT` is now "Cycle MAIN or press SET" and AolCues' Off cue shows it (453fd50c9), so this section's "Cycle MAIN
  while moving, or press SET" reads that way on that branch. Re-run there: test_steer_status.py; `sf-fix/replays_fix.sh`
  and the takeover replays (`logs/tools/zr/replays_sf_zr.sh`: identical but for that text and a call-site line number);
  the selfdrived equivalence (no S3 or S4 alert differs); `test_zzz_final_safety_judge.py` (193 passed) and
  `test_zzz_final_safety_long.py`. S3 cannot fire from that gate: it never withholds engaged steering, and where it
  withholds, desired_lateral falls with it. Its follow-up F3 (a14e926b4) holds a refusal produced in the 200 ms after a
  lateral-only stop's motion while it is at most 50 ms old, so the camera's Off cue at such a pull-away can come up to
  50 ms later (until the flicker ends if the creep flickers at ENGINE_DATA's floor: the holds chain, see that section's
  known gaps); engaged nothing changes (the retention holds no refusal with the cruise engaged).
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
  lateral-only steering starts with a "Steering Assist On" chime (the zero-speed build above: 1 s after rolling in D with the
  wheel within 45 deg, at any speed or hands) (a qlog approximation of the 17 December drives: 15 would
  have armed, a median 27 s in; before, lateral came at the first SET, 44-282 s in).
- Brake, CANCEL or the PCM dropping the cruise while engaged: the normal disengage chime, and steering continues (the
  latch is kept; before, 31 of 40 such disengages silently lost steering). No "TAKE CONTROL IMMEDIATELY / Controls
  Mismatch" from the pandad publication race (46--2 12:22:09.956, 42--12 12:13:55.560) or the first-CANCEL import stall
  (40--48 19:37:57.969).
- A MAIN off -> on press while driving arms and stays (before, 1 press in 6), with the On chime.
- Stops (superseded by the zero-speed build above: steering down to the stop and from the first roll, a crawl-speed yield
  to the hands): lateral-only lets go below about 4.5 mph and comes back by itself, silently, at about 7 mph once the wheel
  is near straight and the hands relaxed. Lateral-only yields to the driver's opposing torque from 8 TI units (20 units leave
  at most 320 counts, 28 none); engaged steering is unchanged.
- An unexplained loss of the latch while not engaged with MAIN on: one "Steering Assist Off / Cycle MAIN while moving, or
  press SET" cue (zero-speed build: "Cycle MAIN or press SET", in every cue that names it). Since 2026-12-17 (the safety
  fix build): "Car Camera Unavailable" as its second line when the car camera's fault caused it (or a refused startup arm
  or MAIN press in that fault), one "Steering Assist Available / Cycle MAIN while moving, or press SET" (zero-speed
  build: "Cycle MAIN or press SET") once the camera is back, and the Off cue also at a disengage after the latch was lost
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
| Startup arm: speed, steady time, wheel, driver torque (zero-speed build: 1.0 s of motion in D within 45 deg) | `stock_intent.TI_RE_STARTUP_MIN_MPS`, `_DWELL_NS`, `_MAX_STEER_ANGLE_DEG`, `_MAX_DRIVER_TORQUE` | 4.5 m/s, 1.0 s, 45 deg, 15 units |
| Startup retries after a refusal | `TI_RE_STARTUP_RETRIES`, `TI_RE_STARTUP_RETRY_GAP_NS` | 3, 2 s apart |
| First grant after an arm (param 265) | `stock_aol.TI_RE_NATIVE_GRANT_GRACE_NS` | 400 ms (param 0: 200 ms) |
| Lateral-only pause / resume (zero-speed build: removed; 3.0 m/s stays as card's restriction bound) | `stock_aol.TI_RE_LAT_ONLY_PAUSE_MPS`, `TI_RE_LAT_ONLY_RESUME_MPS` | 2.0 / 3.0 m/s |
| Resume only with (zero-speed build: removed) | `TI_RE_LAT_ONLY_RESUME_MAX_ANGLE_DEG`, `TI_RE_LAT_ONLY_RESUME_MAX_DRIVER_TORQUE` | 45 deg, 8 units |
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
- Genuine faults (a TI reboot, CAN errors, a real mismatch) still clear the latch: cycle MAIN (zero-speed build: at a
  standstill too, in D with the doors shut and the belt latched) or SET. So does the car camera's fault: the panda refuses
  all TI_RE steering then, engaged too, and clears its token and boot grant (see the 2026-12-17 section).
- A MAIN cycle at a standstill cannot arm this car (the panda grants only while moving; the zero-speed build arms it, see
  its section); a SET or RES below 19 mph before the startup arm uses up the panda's boot grant (the arm is refused,
  retries end; cycle MAIN).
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
- Rolling turns (zero-speed build: at any speed from the first motion, with the crawl yield below 4.5 m/s): lateral-only
  stays on through any turn taken above 2.0 m/s (about 60 sharp turns an hour of not-engaged
  town driving in the December drives, `logs/tools/final-realworld/turns_live.txt`). The TI follows into the turn up to
  700 counts and can push past centre at the exit (route 40 19:29:01-04); it backs off only against more than 8 units
  (20 leave at most 320 counts, 28 none). An angle-based pause at low speed is a candidate for a later build.
- TI faults above 45 km/h are only logged (`mazdaTiFault`), not shown. The lag drops (41--8, 49--15; O4 not done) now
  give an Off cue instead of silence.
- The speed controller wound up while MRCC drove (to -3.5 m/s^2); a takeover braked 4f--6 20:07:00 from 70 to 39 mph
  (fixed 2026-12-17: the speed controller stays reset while MRCC drives).

**First drive.**
- The On chime about 1 s after reaching 10 mph with light hands and a straight wheel; with a foot on the gas it waits for
  the lift-off (zero-speed build: 1 s after rolling in D with the wheel within 45 deg; its own first-drive list above).
- Brake and CANCEL while engaged: the normal disengage chime, steering continues, no Controls Mismatch in onroadEvents
  except with a genuine fault.
- MAIN off and on while moving: the On chime once lateral is active.
- A light in lateral-only: no steering below about 4.5 mph; turning out of it, steering returns after the turn at about
  7 mph or more, silently (zero-speed build: steering to the stop and from the first roll).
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
(`stock_aol.ti_re_qualified`, safety param 265): param 0 and every other car behave as before. **The zero-speed build (the
section above) replaced the startup arm's speed and hand limits (its wheel limit is back since F1), the low-speed gate and
its MAIN lift, and "MAIN at a standstill does not arm"; what follows on those is caa35bfac's behaviour.** The retries, the grace, the known limit and the
cues' logic still hold.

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
  the arm is held and refused at 3 m/s instead. Cycle MAIN while moving. (The zero-speed build arms it in D with the doors
  shut and the belt latched: the 300 ms arm window and card's standstill-refusal retention, above.)
- **Cues** (`starpilot/car/mazda/selfdrive_hooks.py` `AolCues`, one guarded call in `selfdrived.update_alerts`). "Steering
  Assist On" (small, prompt, 1.5 s) the first time lateral becomes active after an arm made while disengaged (the startup
  arm, a MAIN press; also one made while it cannot steer yet, e.g. a TI fault, which chimes once steering starts);
  engagement arms and pull-aways are silent. "Steering Assist Off / Cycle MAIN while moving, or press SET" (mid, prompt,
  2 s: the shell draws a second line only for mid; "while moving" because a MAIN cycle at a standstill could not arm this
  car; the zero-speed build's text is "Cycle MAIN or press SET") when the latch drops while disengaged with MAIN on, in D
  with valid CAN,
  lateral active within 2 s (a gate pause that began while steering counts, so a refusal at the pull-away after a stop
  cues), no immediate or soft-disable event (they show their own alert) and no MAIN/LKAS press. Switching the car off in P
  never cues. Both are LOW-priority ad-hoc alerts (no EventName, no schema change); a cue waits up to 3 s while any other
  alert that is LOW or above, or sounds, is up, and a shown cue is retired when one appears.
- The `stock_aol.py` edits change FLM's steering-compatibility token; moot while learning is off for this car.
- **First drive** (caa35bfac; the zero-speed build has its own list above): the On chime about 1 s after reaching 10 mph
  with no pedal and light hands; with the foot on the gas it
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

