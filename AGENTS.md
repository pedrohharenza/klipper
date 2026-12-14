# Working on this Klipper fork

This fork extends Klipper to support 3D printing and laser engraving on
the same machine. A third mode for CNC drilling is planned for a future
release. Preserve upstream printer behavior for existing users.
Keep the changes easy to review and carry forward to new Klipper releases.

## Design and implementation

- Preserve existing printer configurations and G-code behavior when
  machine mode is omitted or set to `printer`.
- Prefer optional host modules in `klippy/extras/`. Reuse Klipper's
  configuration, status, and command interfaces. Keep machine-specific
  logic isolated and changes to shared motion or MCU code small.
- Check what the current branch implements before relying on a mode.
  A reported `laser` mode alone gives no assurance that output control
  or command restrictions are active.
- Follow the naming, formatting, and error handling of nearby code.
  Avoid unrelated refactoring and unnecessary dependencies.
- Before substantial changes, explain the proposed design, its effect
  on printer compatibility, and any tradeoffs for future upstream merges.

## Branches and Git

- Keep `master` aligned with `upstream/master`. Keep fork changes off it.
- Use `main` for tested releases. It is the default branch on GitHub.
- Use `develop` to integrate changes and test them together before
  promoting them to `main`.
- Start `feature/*` and `docs/*` branches from `develop` and target
  `develop` with pull requests.
- To adopt a Klipper release, create an integration branch from `develop`,
  merge the selected upstream tag, and test before merging back.
- Check the current branch and working tree before editing. Preserve
  unrelated local changes. Commit or push only when explicitly requested.

## Verification and documentation

- Test changed behavior and the existing printer path. For mode changes,
  cover configurations without `[machine_mode]`, each supported mode,
  the default value, and invalid selections.
- Use relevant cases in `test/klippy/` with `scripts/test_klippy.py`.
  See `scripts/ci-build.sh` for the test environment and MCU dictionaries.
  Report which checks ran and any gaps in startup or hardware testing.
- Document new configuration options in `docs/Config_Reference.md`,
  status fields in `docs/Status_Reference.md`, and commands in
  `docs/G-Codes.md`. Keep the README accurate for the branch it describes.
