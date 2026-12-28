# Changelog

All notable changes to this project are documented here. The format
follows Keep a Changelog, and versions follow semantic versioning.

## [Unreleased]

## [0.1.0] - 2026-12-28

### Added

- Steady descent sizing: descent rate for a canopy, and canopy
  diameter or area for a target descent rate, with ISA air density
  and an optional temperature correction.
- Canopy type defaults for drag coefficient on nominal area
  (flat circular, hemispherical, cross, annular), always overridable
  with a manufacturer value.
- Deployment simulation: detection delay, linear canopy inflation,
  opening load and peak deceleration, altitude lost before steady
  descent, estimated minimum deployment altitude, wind drift with
  cruise-speed carry, and touchdown speed and energy.
- `plan_recovery` verdicts against a target descent rate, release
  altitude with margin, and an optional operator-set touchdown
  energy limit.
- `compare_canopies` for sizing trade-offs across canopy diameters.
- Command line interface `drone-recovery` with `size`, `plan`, and
  `compare` subcommands and JSON output.
- Test suite covering hand-computed sizing values, simulation
  behaviour, verdicts, and the CLI.

### Scope notes

- Planning estimates only. No tumbling, entanglement, snatch
  dynamics, canopy failure modes, terrain, or compliance testing.
  A manufacturer minimum deployment altitude for the exact installed
  system, and any applicable standard such as ASTM F3322, override
  every number this package produces.
