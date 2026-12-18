Welcome to the Klipper project!

[![Klipper](docs/img/klipper-logo-small.png)](https://www.klipper3d.org/)

https://www.klipper3d.org/

## Fork development workflow

This fork adds optional machine modes while preserving Klipper's printer
behavior. [Laser mode](docs/Config_Reference.md#machine_mode) restricts
heating, extrusion, and Z homing. Z movement is disabled by default.
Cartesian and CoreXY machines can opt into bounded manual focus
adjustments. The optional [laser simulator](docs/Config_Reference.md#laser)
supports timed simulations and [G-code previews](docs/G-Codes.md#laser)
with M3, M4, M5, S and G54 work coordinates. Arm before each run. In laser mode with
`[laser]`, virtual SD files default to previews with simulated XY motion.
While disarmed, use [LASER_ESTIMATE](docs/G-Codes.md#laser_estimate)
to predict synchronized motion time from the current XY position, planner
limits and continuous motion setting. Synchronized file preflight also
calculates this estimate automatically.
Normal disarmed console moves can still move the machine.
The Ender profile reserves the shared hotend fan pin PC0 in laser mode.
An optional [PWM test](docs/G-Codes.md#laser_arm) can drive the pin
for a short stationary measurement. It is disabled by default and requires
matching MCU firmware with stationary pulse cancellation support.
[Stationary aiming](docs/G-Codes.md#laser_aim) supports five-second
previews. Its optional 250 ms PWM measurement is for disconnected
electrical testing only. If configured, the interlock must be closed.
An experimental [motion test](docs/G-Codes.md#synchronized-laser-motion)
can synchronize constant M3 or speed-dependent M4 power with real G1
moves. It requires separate configuration and explicit motion arming.
M4 now defaults to linear scaling from a 5% minimum duty up to the
requested power. The minimum never exceeds the request.
This can increase energy per mm on slow moves. Review the
[laser settings](docs/Config_Reference.md#laser) before running existing
files. Set `min_effective_pwm: 0` to restore proportional scaling or
select `min_pwm_strategy: clamp` to apply the minimum only when needed.
Virtual SD files can opt into [continuous motion](docs/G-Codes.md#continuous-file-motion)
to let Klipper plan engraving and laser-off travel together. File power
changes no longer force a stop in this mode. Console moves remain separate.
[Pausing a synchronized file](docs/G-Codes.md#pausing-a-synchronized-file)
lets queued motion and PWM finish before disarming. Resume requires
explicit motion rearming. Use emergency stop for an immediate interruption.
Synchronized laser files are checked against homed XY limits before
motion, including travel moves and work offsets. Allow temporary disk
space for a checked copy. Verify fixture and material clearance separately.
Keep the laser disconnected until hardware validation is complete.
Physical PWM now requires [MCU watchdog support](docs/Config_Reference.md#laser).
Build and flash the updated controller firmware before electrical tests.
Printer mode and dry previews with PWM disabled need no watchdog support.

To prepare a toolhead change from Mainsail, follow the
[setup instructions](docs/Config_Reference.md#machine_mode) and install
the optional [dashboard macros](config/sample-machine-mode.cfg).
The mode buttons [save the next startup mode](docs/G-Codes.md#set_machine_mode)
and leave Klipper running for cooldown. Power off before exchanging tools.
Use `CANCEL_MODE_CHANGE` to cancel before the swap.
The [Ender 3 S1 Pro example](config/ender3-s1-pro-modes/printer.cfg)
uses [conditional includes](docs/Config_Reference.md#include_if) to load
the Sprite and CR Touch settings only in printer mode.
Both modes use a default XY acceleration limit of 500 mm/s² in
[machine-common.cfg](config/ender3-s1-pro-modes/machine-common.cfg).

See the [machine mode regression guide](test/Machine_Mode_Regression.md)
for the host test command, GitHub Actions checks and a Pi hardware checklist.

| Branch | Purpose |
| --- | --- |
| `master` | Tracks original Klipper's `upstream/master`, without fork-specific changes. |
| `main` | Tested releases of this fork. |
| `develop` | Integrates features and selected upstream updates before release. |
| `feature/*` | Individual changes, with pull requests targeting `develop`. |

Create feature and documentation branches from `develop`. Merge completed
changes into `develop`, test them together, and then promote them to `main`.
Tag tested fork releases so an exact working version can be restored.

Keep `master` aligned with upstream independently. To adopt a newer Klipper
release, create an integration branch from `develop`, merge the selected
upstream release tag, resolve conflicts, and test before merging back into
`develop`. Updating `master` does not automatically update the fork's other
branches. Keep fork-specific documentation on the fork's development and
release branches rather than on `master`.

## About Klipper

The Klipper firmware controls 3d-Printers. It combines the power of a
general purpose computer with one or more micro-controllers. See the
[features document](https://www.klipper3d.org/Features.html) for more
information on why you should use the Klipper software.

Start by [installing Klipper software](https://www.klipper3d.org/Installation.html).

Klipper software is Free Software. See the [license](COPYING) or read
the [documentation](https://www.klipper3d.org/Overview.html). We
depend on the generous support from our
[sponsors](https://www.klipper3d.org/Sponsors.html).
