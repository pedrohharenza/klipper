# Ender 3 S1 Pro test log

**Last updated 2026-12-16** · Bench sessions on December 14–16, 2026

**Live engraving remains unverified. Keep the 5 W laser disconnected.**
The scope measurements below describe the controller output with the module
disconnected. They establish neither optical power nor safe operation.

**Next step** — Keep the laser disconnected. Review the enclosure,
interlock and emergency power cutoff before proceeding to live tests.
The main switch also cuts Pi power. Skip abrupt power cycling as a test.

Use the [regression checklist](Machine_Mode_Regression.md) for procedures.
Check a box only after recording the result. Keep older measurements when
retesting a different build.

## Tested setup

| Item | Recorded value |
| --- | --- |
| Machine | Ender 3 S1 Pro, STM32F401XC, Katapult application address `0x08008000` |
| Host | Raspberry Pi running the Klipper fork and custom Mainsail |
| Controller build | `6acc6e1b-dirty-20261215_214504-mainsail`, 160 commands confirmed in the Pi log |
| Firmware SHA-256 | `f64bdce591ee08a22e3167c27f84fdca8ba9609fe0e00bb9e467b1f47076258e` |
| Repository | [PR #3](https://github.com/pedrohharenza/klipper/pull/3) merged into `develop` at `5adabd07`. The Pi ran locally patched sources before the merge. |
| Instrument | Fluke 124 ScopeMeter, DC coupling, PC0 PWM relative to connector ground |
| Last motion profile | PWM and motion sync enabled, continuous motion off, Z disabled, S maximum 1000, arm timeout 60 s |
| Safety equipment reported | Goggles and printer main switch only. The switch cuts power to both printer and Pi. No dedicated emergency stop or interlocked enclosure. Klipper reported `interlock=unconfigured`. |

## Automated verification

- [x] December 14 baseline — 124 tests passed.
- [x] December 15 cancellation change — 129 tests passed, including the
  native GPIO harness with simulated pin, queue and clock. Covered queued
  and active cancellation, repeated stops and missing acknowledgement.
- [ ] Record a full Klipper integration run using
  [test_klippy.py](../scripts/test_klippy.py) and matching MCU dictionaries
  for the merged revision. No result recorded for that run.

## Printer and mode switching

- [x] Stock Sprite configuration homed and completed a real print on the
  custom host before the final MCU update.
- [x] Split configuration preserved the saved calibration block byte for
  byte. Verified Z offset 3.223 mm, extruder PID Kp 20.114, bed PID Kp
  66.714, PC0 hotend fan and probe Z endstop.
- [x] Printer mode loaded printer hardware and excluded the laser module.
  A pending tool change rejected G1. Cancelling and restarting retained
  printer mode.
- [x] Laser mode persisted after power cycling. Extruder, bed heater, fans,
  probe and bed mesh were absent. XY endstops and homing worked without
  Z motion. Explicit Z homing and Z travel were rejected.
- [ ] Repeat printer startup, cooling, calibration, homing and a print
  with the Sprite and CR Touch restored on the final firmware.

## Simulation and Mainsail

- [x] Unarmed simulation was rejected. Arming expired after the configured
  timeout. Timed simulation and manual disarm returned power to zero.
- [x] Out-of-range S1001 latched a fault and blocked rearming. Clearing
  the fault returned the simulator to idle.
- [x] `laser-preview-test.gcode` previewed a 20 mm square in six moves
  over 42.84 s. Progress updated, simulated power reached 50%, the
  physical toolhead stayed still and the simulator disarmed at completion.
- [x] Custom dashboard loaded. The preview path, smooth position tracking
  and pause/resume worked after the UI and host changes.
- [x] Fixed the file-close exception on cancellation. Klipper stayed
  ready, Moonraker reported cancelled with no open file, and the next
  preview completed.
- [x] With physical PWM configured, a 50% timed simulation showed zero
  requested duty and no scope trigger.
- [ ] Monitor the entire file preview, pause, resume and cancellation
  on the scope with the final motion profile. Confirm no physical pulses.

## Disconnected electrical measurements

| Check | Observation | Result |
| --- | --- | --- |
| Cold power-on | Intermittent microsecond-scale ringing. Shorted probe tips showed no oscillation. Source and effect on the module remain unknown. | Open |
| Klipper restart | No unexpected trigger observed, including after the cancellation update. | Passed for observed restarts |
| Stationary PWM before fix | 1 kHz, approximately 0–3 V. Duty matched 25%, 50% and 75%. Normal burst lasted 250 ms. | Passed |
| Back-to-back M3 and M5 | Before fix, about 100 ms of PWM. After fix, no detected pulse, idle state and zero requested duty. | Retest passed |
| Normal burst after fix | 50% duty for approximately 250 ms. | Passed |
| M5 during stationary pulse | With 180 ms and 120 ms host delays, bursts lasted about 190 ms and 80 ms respectively. Both ended idle without faults. | Early stop observed |
| Unarmed M3 | Command rejected and no scope trigger. | Passed |
| M3 synchronized motion | 20 mm at 1,200 mm/min. Five divisions at 200 ms/div gave about 1 s of PWM during motion. | Duration matched |
| G0 travel | No scope trigger during the return move. | Passed |
| M4 acceleration | At 2 ms/div the pulses widened in steps toward 50% duty at about 1 kHz. | Acceleration observed |

The host delays include HTTP and process timing. Burst lengths are not
measurements of MCU response time. A missing trigger applies only to the
capture settings and interval used. The December 16 capture below shows
the full M4 burst. Only PWM was recorded, so timing relative to the last
motor step remains unverified.

## Remaining checks

### Before considering live operation

- [ ] Resolve the cold-start transient. Capture startup, reset and power
  loss separately and compare with the module's documented input limits.
  Confirm PWM thresholds, polarity and frequency with the manufacturer.
- [x] Mainsail emergency stop during synchronized motion stopped movement
  and PWM. No subsequent pulses were observed.
- [x] After emergency-stop recovery, the 22:20 status reported idle,
  motion disarmed, zero requested duty, watchdog idle and no fault.
- [ ] Confirm no pulse or resumed movement during recovery. The status
  snapshot alone does not cover the restart interval.
- [ ] Measure stop-request-to-last-edge latency.
- [ ] Verify a hardware emergency cutoff independent of Klipper. The
  connector supply after main switch operation has not been measured.
- [x] A two-second Klippy process stall during motion triggered MCU
  shutdown with `Laser host watchdog expired`. Movement and PWM stopped.
- [ ] Check for delayed pulses and automatic rearming during recovery.
- [x] Disconnecting USB during motion stopped both movement and PWM.
- [x] USB reconnection and firmware restart returned Klipper to Ready
  without observed pulses or movement. The USB test did not establish
  the shutdown cause, cutoff latency or post-restart arming status.
- [ ] Install and validate an appropriate interlocked enclosure. Verify
  that an open interlock blocks arming, opening it during operation
  latches a fault, and closing it alone cannot resume operation.
- [x] M4 pulses narrowed near the end of a short move and returned to baseline.
- [ ] Compare PWM with actual step signals. Check M3 and M4 at rest,
  speed limiting and the timing of cutoff relative to motion completion.
- [x] December 16, 20:29, before resumable pause — Mainsail Pause during synchronized file motion
  triggered the expected Klipper shutdown, `Interrupted powered laser motion`.
  The operator confirmed that physical motion and PWM both stopped.
  Cancel was unavailable in the UI and was not tested.
- [x] December 16 — [Controlled file pause](../docs/G-Codes.md#pausing-a-synchronized-file)
  showed X15.80 Y10.00 in Mainsail. The operator confirmed that the file
  resumed correctly after explicit motion rearming and console RESUME.
- [x] December 16 — The operator confirmed the marker fix on the Pi.
  The paused file reported `simulation=false`, `motion_armed=False`,
  `pwm_duty=0`, idle watchdog and no fault.
- [x] December 16 — After explicit motion rearming, the Mainsail Resume
  button continued the file from the paused position.
- [ ] Measure pause latency to the last PWM edge on the scope.
- [ ] Confirm motion and PWM stay off through recovery. Check that job
  cancellation and restart cannot replay a buffered move.
- [ ] Review enclosure, eyewear rating, extraction, material suitability
  and fire precautions before a separate decision on live testing.

### Additional regression coverage

- [ ] Verify rejection of incompatible MCU firmware with stationary PWM
  enabled. Use an offline or disconnected setup.
- [ ] If continuous motion is enabled later, repeat motion and loss tests
  across corners, travel segments, buffered cancellation and end of file.
- [ ] If relative focus is enabled later, verify Z travel limits and return.
- [ ] After bench testing, restore disabled output defaults and verify
  startup with PWM, motion sync and continuous motion off.

## Retest history

Append a row for each new measurement. Include the capture settings and
an evidence reference where available.

| Date | Host and MCU build | Test and setup | Expected | Observed | Result and evidence |
| --- | --- | --- | --- | --- | --- |
| 2026-12-15 | Patched build listed above | Mainsail emergency stop during synchronized M3 motion | Motion stops and PWM stays low | Motion stopped. PWM burst lasted about 1.4 s total, with no later pulses observed. | Functional stop passed. Stop latency unmeasured. |
| 2026-12-15 | Patched build listed above | Klippy suspended for 2 s during motion | MCU watchdog shutdown | Movement stopped. PWM burst about 250 ms total. Last deadline 2622690064, shutdown clock 2622690215. | Passed. MCU logged shutdown 151 ticks (1.8 µs at 84 MHz) after its deadline. Electrical cutoff latency unmeasured. |
| 2026-12-16 | Version not rechecked | M4 S500, 0.4 mm at F1200, 5 ms/div, 2 V/div | 30 ms at 2,000 mm/s² | About 30 pulses over six divisions. Narrower pulses at both ends, then low for the rest of the capture. | Qualitative ramp and cutoff passed. Fluke 124 single-shot photo. |
| 2026-12-16 | Version not rechecked | `laser-motion-test.gcode`, 500 ms/div, 2 V/div | Three 10 mm G1 bursts with a longer gap for G0 travel | Three bursts of about 0.5 s each. Low intervals about 0.35 s and 1.6 s. | Pattern matched. Klipper reported complete, 5 moves, 4.05 s, idle, disarmed, zero duty and no fault. Scope capture ended before the full return. |
