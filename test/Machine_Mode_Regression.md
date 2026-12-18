# Machine mode regression guide

## Run without a printer

From the repository root, use a Python 3.10 virtual environment and run

```sh
python -m pip install -r scripts/klippy-requirements.txt
python -B -m unittest discover -s test -p "test_*.py" -v
```

The tests use temporary configurations and simulated devices. They do
not connect to Moonraker or change a running printer. Failure injection
can log errors about missing files and failed saves. Check the final
unittest result and process exit code.

| Suite | What to check if it fails |
| --- | --- |
| `test_machine_mode.py` | Printer defaults, heaters, extrusion, homing, motion planning and focus limits |
| `test_machine_mode_switching.py` | Macro visibility, saved modes, interrupted writes, cancellation, arming, interlocks and faults |
| `test_conditional_config.py` | Include selection, calibration retention, endstops and shared pin conflicts |
| `test_laser_gcode.py` | M3/M4/M5, S scaling, virtual XY moves, file isolation, pause, cancellation, faults and printer dispatch |
| `test_laser_pwm.py` | PWM ownership, arming, duty, timeout, interruptions and preview isolation |
| `test_laser_motion.py` | Planner timing, continuous joins and corners, M3 and M4 duty, watchdog refresh, travel, file execution and interruptions |
| `test_laser_watchdog.py` | Heartbeat loss, reboot, deadlines, diagnostics and simulated MCU GPIO events |
| `test_laser_regression.py` | Complete jobs, return to printer mode, file errors, lost heartbeat replies and long raster jobs |

The native watchdog test compiles the actual GPIO handlers with a fake
clock and output queue. It requires `cc` or a Visual Studio developer
shell. Check for a skipped test if no compiler is available.

The [Build test workflow](../.github/workflows/build-test.yaml) runs
the host suite in the `machine-mode` job on pushes and pull requests.
The separate `build` job compiles MCU dictionaries and runs Klippy
startup tests. On Linux with that build environment already prepared,
repeat the laser startup cases with

```sh
ci_build/python-env/bin/python scripts/test_klippy.py -d ci_build/dict \
    test/klippy/conditional_laser.test test/klippy/conditional_laser_conflict.test \
    test/klippy/laser_pwm.test test/klippy/laser_motion.test
```

The first case must start and accept XY motion. The second deliberately
assigns the fan to reserved PC0 and must fail startup. The host suite
checks the rejection reason. Keep the conflict fixture off the printer.
The third case initializes the PWM driver, runs a dry preview and checks
physical arming and disarming without requesting a pulse.
The fourth does the same with the queued motion driver.

## Profile a simulated engraving job

The host suite runs a 32-row raster with 4,128 moves through the virtual
SD reader, Python motion planner and queued PWM driver. A simulated clock
and MCU handle heartbeat replies and capture output messages. The test
checks that output timestamps increase, power drops to zero only at the
end, and all moves finish. For this workload the test requires fewer
than 256 pending moves and 1,024 queued PWM updates at sampled points.
These are regression thresholds for the fixture.

To print the counters, elapsed time and peak traced Python allocations,
set `KLIPPER_LASER_ROWS` to an integer of at least 32. For example, run
16,512 moves in a POSIX shell with

```sh
KLIPPER_LASER_ROWS=128 python -B -m unittest discover -s test -p 'test_laser_regression.py'
```

Compare runs on the same host. Tracing adds overhead and excludes native
buffers. Timing and memory are informational. The simulation cannot
measure Pi throughput, physical PWM timing or electrical shutdown.

## Pi Zero 2 W and Ender 3 S1 Pro checklist

Record the date, Git revision, board revision, configuration backup,
Klipper and Mainsail versions, and any relevant console or log excerpts.
Mark each item passed, failed or skipped with a reason. Stop on unexpected
motion, heating, or configuration errors. Keep the laser disconnected
throughout. Software tests cannot verify the electrical state of PC0.

### Printer baseline

- [ ] Back up the working configuration, includes and saved calibration.
      Verify the Sprite and CR Touch are installed with power off.
- [ ] Confirm the existing printer configuration starts without
      `[machine_mode]`. Record normal temperature readings and fan behavior.
- [ ] With the calibrated printer profile and dashboard macros installed,
      confirm `GET_MACHINE_MODE` reports printer and no pending change.
      Verify normal homing, cooling and an established printer test job.
      Laser safety and focus macros should be absent.
- [ ] While idle, select `LASER_MODE`. Confirm printer remains active,
      laser is pending and movement commands are blocked. Cancel with
      `CANCEL_MODE_CHANGE` before swapping tools. Restart and confirm
      printer mode and calibration are retained.

### Laser simulation

- [ ] Stage laser mode again. Follow the [tool change procedure](../docs/G-Codes.md#set_machine_mode).
      Wait for cooldown and power off before disconnecting the Sprite
      ribbon and CR Touch. Leave the expansion port disconnected.
- [ ] After startup confirm laser mode, no pending change, and no loaded
      extruder, hotend fan or probe. Confirm the three safety macros appear.
      `GET_MACHINE_SAFETY` should report idle. Record the interlock state.
- [ ] Check clearance before homing. Verify `G28` homes only X and Y.
      Confirm `G28 Z` and ordinary Z moves are rejected. Focus buttons
      should be absent by default. If testing relative focus, check travel
      clearance first and verify a small jog and return.
- [ ] Confirm `LASER_SIMULATE POWER=0.1` is rejected before arming.
      Use `ARM_LASER`, wait beyond the configured timeout and verify idle.
      Arm again, simulate once and verify zero simulated power after expiry
      with `GET_LASER_STATUS`. Verify `DISARM_LASER` cancels arming.
- [ ] If an interlock input is configured, check that opening it while
      armed latches a fault. Closing it alone must leave the fault latched.
      After correcting the cause, verify `RESET_MACHINE_FAULT` returns
      to idle without arming.
- [ ] With the laser disconnected, confirm laser mode and `[laser]` are
      active. Use the [file preview](../docs/G-Codes.md#laser-file-preview)
      through Mainsail. Verify progress, virtual XY changes and zero
      physical motion. Check pause, rearming, resume and cancellation.
- [ ] With the laser disconnected, confirm the controller has the updated
      firmware with `CONFIG_WANT_LASER_WATCHDOG=y`. Verify older firmware
      rejects the physical profile before any output test.
- [ ] Optional electrical check with the laser still disconnected. Enable
      [PWM testing](../docs/G-Codes.md#laser_arm) and monitor the output
      with suitable test equipment. Record boot, reset and idle levels.
      Verify previews never pulse, then measure duty, frequency and duration
      of a single test. Send M3 and M5 together and check for any pulse.
      Repeat with M5 during a pulse and measure the time to low. Check
      for idle after acknowledgement, emergency shutdown and host loss.
      Restore the default disabled setting and restart after testing.
- [ ] With the module still disconnected, follow the
      [motion test procedure](../docs/G-Codes.md#synchronized-laser-motion).
      Check actual XY travel and compare PC0 to the step signals. Verify
      idle, G0, M5 and move completion leave PWM off. Check a move longer
      than 500 ms. Compare M3 and M4 on the same path. Verify M4 ramps
      up and down, respects speed limits, and is off at rest. Verify
      cancellation during a powered move requests shutdown and clears
      queued output.
- [ ] Keep the module disconnected for the
      [file pause test](../docs/G-Codes.md#pausing-a-synchronized-file).
      Pause midway through a long G1. Measure time to the last PWM edge,
      check the axes stop without parking, and verify no later pulses
      while paused. Confirm Resume alone and simulation arming fail.
      Rearm motion explicitly and resume. Verify the remaining path runs
      once, including a relative move, with no skip or repeated segment.
      Repeat during G0, at EOF, and with continuous motion enabled.
      Cancel a paused job and verify it cannot resume. Check that interlock
      and watchdog faults still interrupt the pause.
- [ ] With the module disconnected, enable `continuous_motion` and compare
      consecutive straight segments and corners. Check M3 continuity, M4
      duty during cornering, and zero output during travel and after EOF.
      Check a straight burn, S0 travel and another burn against the step
      signals. Verify PWM switches off and back on at the two boundaries
      without a forced motion stop. Repeat with G0 and with a file M5
      followed by a hatch return and M4. Check a full direction reversal.
      Interrupt a buffered job and confirm shutdown clears pending output.
      While monitoring PC0 with the module disconnected, test Pi process
      loss and communication loss separately during buffered motion.
      Record time to zero output, check for delayed pulses and confirm
      recovery starts disarmed. Restore all three disabled defaults.
- [ ] Stage printer mode, power off and restore the Sprite and CR Touch.
      Verify printer startup, saved calibration and normal cooling again.
      If recovery is needed, restore the matching hardware and backed-up
      printer configuration before resuming operation.
