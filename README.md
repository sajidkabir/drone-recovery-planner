# drone-recovery-planner

[![CI](https://github.com/sajidkabir/drone-recovery-planner/actions/workflows/ci.yml/badge.svg)](https://github.com/sajidkabir/drone-recovery-planner/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)](https://www.python.org/)

Parachute recovery planning for small drones in Python: canopy
sizing for a target descent rate, deployment altitude loss,
opening load, wind drift, and touchdown energy. Pure standard
library, no dependencies.

## Why this exists

A parachute is the ground-risk mitigation operators reach for when a
SORA assessment needs the impact energy down (the M2 family: reduce
the effects of ground impact), and ASTM F3322 is the standard a
credible system is tested against. But the planning questions come
before any of that. How big a canopy does this aircraft need for a
4.5 m/s touchdown? From what altitude does the system actually
protect anyone, once detection delay and inflation time eat their
share? How far does it drift in the day's wind, and what energy does
it land with?

Surveyed 28 December 2026: those answers live in web calculators
(one descent-rate form at a time), closed vendor sizing pages, and
rocketry recovery tools built for dual-deploy drogue and main
canopies. No pip-installable Python library treats the drone case as
one scriptable plan: size the canopy, simulate the deployment from
cruise speed, and get the altitude, drift, opening load, and
touchdown verdicts together. This package is that library.

## Install

From source:

```bash
git clone https://github.com/sajidkabir/drone-recovery-planner.git
cd drone-recovery-planner
pip install -e .
```

## Quickstart

```bash
$ drone-recovery size --mass 6 --target-rate 4.5
canopy diameter for 4.50 m/s at 6.00 kg: 2.75 m
check descent rate: 4.50 m/s

$ drone-recovery plan --mass 6 --target-rate 4.5 --altitude 120 --wind 5 --initial-horizontal 12
mass 6.00 kg, canopy 2.76 m (flat_circular, Cd 0.80)
steady descent rate: 4.50 m/s
estimated minimum deployment altitude: 7.3 m AGL
time to ground: 26.6 s
drift distance: 141.4 m
touchdown: 4.47 m/s down, 5.00 m/s across, 6.71 m/s total
touchdown energy: 135.1 J (like a drop from 2.30 m)
peak opening load: 88 N (1.5 g)
- descent rate 4.50 m/s meets the 4.50 m/s target
- release at 120 m AGL clears the estimated minimum deployment altitude 7.3 m plus 10 m margin

$ drone-recovery compare --mass 6 --diameters 2 2.75 3.5 --wind 5
 diameter   descent   min alt    drift    energy  peak g
    2.00 m    6.22 m/s     8.8 m    90.1 m    189.7 J     1.4
    2.75 m    4.52 m/s     7.6 m   126.2 m    135.7 J     1.4
    3.50 m    3.55 m/s     6.6 m   162.1 m    112.4 J     1.5
```

In Python:

```python
from drone_recovery_planner import plan_recovery

plan = plan_recovery(
    mass_kg=6.0,
    target_rate_m_s=4.5,
    release_altitude_m=120.0,
    wind_m_s=5.0,
    initial_horizontal_m_s=12.0,
)
print(plan.diameter_m, plan.deployment.drift_distance_m)
for verdict in plan.verdicts:
    print(verdict)
```

See `examples/mapping_drone_example.py` for a worked case with the
canopy trade-off table.

## What it computes

- Steady descent rate for a canopy, and canopy diameter or area for
  a target rate, at altitude and temperature (ISA density with an
  optional hot-day correction).
- Deployment simulation, time-stepped: detection delay with body
  drag only, linear canopy inflation, opening load and peak
  deceleration, altitude lost before the descent settles within
  10 percent of steady, and the estimated minimum deployment
  altitude that follows from it.
- Wind drift including the carry from cruise speed at failure, time
  to ground, touchdown vertical, horizontal, and total speed,
  touchdown kinetic energy, and the equivalent free-drop height.
- Verdicts against the target descent rate, the release altitude
  with a safety margin, and an optional operator-set energy limit.
- Canopy comparison across diameters: the bigger canopy lands softer
  and drifts further, and the table shows both numbers at once.

Canopy drag defaults on nominal area (flat circular 0.80,
hemispherical 0.75, cross 0.70, annular 0.85) sit inside the
published planning ranges (Knacke, Parachute Recovery Systems Design
Manual, 1992). A manufacturer value for a specific canopy always
wins: pass `cd` explicitly.

## Honest scope

Planning estimates, not a tested system and not a compliance claim.
The simulation does not model tumbling, line entanglement, snatch
dynamics, canopy failure modes, terrain, or the flight termination
and motor-cut sequence. Inflation is a linear drag ramp over a time
you supply. The minimum deployment altitude is an estimate from
that model: the manufacturer figure for the exact installed system,
and drop testing under a standard such as ASTM F3322, override
every number here. Use it to size, compare, and brief, then test.

## Part of a toolkit

Companion tools by the same author: `jarus-sora` for the ground and
air risk assessment this mitigation feeds, `drone-mission-planner`
for the survey flight itself, `lidar-mission-planner` for the sensor
plan, `uav-link-budget` for the control link, and
`flight-log-analyzer` for what the aircraft actually did.

## License

MIT. See `LICENSE`.
