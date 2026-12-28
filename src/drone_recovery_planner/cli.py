"""Command line interface: drone-recovery."""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict

from .core import (
    CANOPY_CD_DEFAULTS,
    compare_canopies,
    descent_rate,
    equivalent_drop_height,
    plan_recovery,
    required_diameter,
)


def _add_common(p: argparse.ArgumentParser) -> None:
    p.add_argument("--mass", type=float, required=True, help="all-up mass in kg, canopy included")
    p.add_argument("--cd", type=float, default=None, help="canopy drag coefficient on nominal area")
    p.add_argument(
        "--canopy-type", default="flat_circular", choices=sorted(CANOPY_CD_DEFAULTS),
        help="canopy type for the default drag coefficient",
    )
    p.add_argument("--temperature", type=float, default=None, help="air temperature in Celsius")


def _add_deployment(p: argparse.ArgumentParser) -> None:
    p.add_argument("--altitude", type=float, default=120.0, help="release altitude AGL in m")
    p.add_argument("--wind", type=float, default=0.0, help="wind speed in m/s")
    p.add_argument("--delay", type=float, default=0.5, help="detection delay in s")
    p.add_argument("--inflation", type=float, default=1.0, help="canopy inflation time in s")
    p.add_argument("--initial-vertical", type=float, default=0.0, help="downward speed at failure in m/s")
    p.add_argument("--initial-horizontal", type=float, default=0.0, help="forward speed at failure in m/s")
    p.add_argument("--energy-limit", type=float, default=None, help="touchdown energy limit in joules")
    p.add_argument("--json", action="store_true", help="print JSON instead of text")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="drone-recovery",
        description="Parachute recovery planning for small drones: canopy sizing, "
        "deployment altitude loss, opening load, wind drift, touchdown energy.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_size = sub.add_parser("size", help="canopy diameter for a target descent rate")
    _add_common(p_size)
    p_size.add_argument("--target-rate", type=float, required=True, help="target descent rate in m/s")
    p_size.add_argument("--altitude", type=float, default=0.0, help="sizing altitude in m")
    p_size.add_argument("--json", action="store_true", help="print JSON instead of text")

    p_plan = sub.add_parser("plan", help="simulate one deployment and judge it")
    _add_common(p_plan)
    _add_deployment(p_plan)
    group = p_plan.add_mutually_exclusive_group(required=True)
    group.add_argument("--diameter", type=float, help="canopy diameter in m")
    group.add_argument("--target-rate", type=float, help="size the canopy for this descent rate in m/s")

    p_compare = sub.add_parser("compare", help="compare several canopy sizes")
    _add_common(p_compare)
    _add_deployment(p_compare)
    p_compare.add_argument(
        "--diameters", type=float, nargs="+", required=True, help="canopy diameters in m"
    )
    return parser


def _plan_dict(plan) -> dict:
    data = asdict(plan)
    data["deployment"].pop("samples", None)
    return data


def _print_plan(plan) -> None:
    d = plan.deployment
    print(f"mass {plan.mass_kg:.2f} kg, canopy {plan.diameter_m:.2f} m "
          f"({plan.canopy_type}, Cd {plan.cd:.2f})")
    print(f"steady descent rate: {plan.steady_descent_rate_m_s:.2f} m/s")
    if d.minimum_deployment_altitude_m is not None:
        print(f"estimated minimum deployment altitude: {d.minimum_deployment_altitude_m:.1f} m AGL")
    else:
        print("estimated minimum deployment altitude: not reached before touchdown")
    print(f"time to ground: {d.time_to_ground_s:.1f} s")
    print(f"drift distance: {d.drift_distance_m:.1f} m")
    print(f"touchdown: {d.touchdown_vertical_m_s:.2f} m/s down, "
          f"{d.touchdown_horizontal_m_s:.2f} m/s across, "
          f"{d.touchdown_speed_m_s:.2f} m/s total")
    print(f"touchdown energy: {d.touchdown_energy_j:.1f} J "
          f"(like a drop from {equivalent_drop_height(d.touchdown_speed_m_s):.2f} m)")
    print(f"peak opening load: {d.peak_drag_force_n:.0f} N ({d.peak_deceleration_g:.1f} g)")
    for verdict in plan.verdicts:
        print(f"- {verdict}")


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "size":
            diameter = required_diameter(
                args.mass, args.target_rate, args.cd, args.canopy_type,
                args.altitude, args.temperature,
            )
            rate = descent_rate(
                args.mass, diameter, args.cd, args.canopy_type,
                args.altitude, args.temperature,
            )
            if args.json:
                print(json.dumps({
                    "mass_kg": args.mass,
                    "target_rate_m_s": args.target_rate,
                    "diameter_m": diameter,
                    "check_descent_rate_m_s": rate,
                }, indent=2))
            else:
                print(f"canopy diameter for {args.target_rate:.2f} m/s at "
                      f"{args.mass:.2f} kg: {diameter:.2f} m")
                print(f"check descent rate: {rate:.2f} m/s")
        elif args.command == "plan":
            plan = plan_recovery(
                args.mass, diameter_m=args.diameter,
                target_rate_m_s=args.target_rate,
                release_altitude_m=args.altitude, cd=args.cd,
                canopy_type=args.canopy_type, wind_m_s=args.wind,
                detection_delay_s=args.delay, inflation_time_s=args.inflation,
                initial_vertical_m_s=args.initial_vertical,
                initial_horizontal_m_s=args.initial_horizontal,
                temperature_c=args.temperature, energy_limit_j=args.energy_limit,
            )
            if args.json:
                print(json.dumps(_plan_dict(plan), indent=2))
            else:
                _print_plan(plan)
        elif args.command == "compare":
            plans = compare_canopies(
                args.mass, args.diameters, release_altitude_m=args.altitude,
                cd=args.cd, canopy_type=args.canopy_type, wind_m_s=args.wind,
                detection_delay_s=args.delay, inflation_time_s=args.inflation,
                temperature_c=args.temperature,
            )
            if args.json:
                print(json.dumps([_plan_dict(p) for p in plans], indent=2))
            else:
                print(f"{'diameter':>9} {'descent':>9} {'min alt':>9} "
                      f"{'drift':>8} {'energy':>9} {'peak g':>7}")
                for plan in plans:
                    d = plan.deployment
                    min_alt = (
                        f"{d.minimum_deployment_altitude_m:.1f} m"
                        if d.minimum_deployment_altitude_m is not None else "n/a"
                    )
                    print(f"{plan.diameter_m:>8.2f} m {plan.steady_descent_rate_m_s:>7.2f} m/s "
                          f"{min_alt:>9} {d.drift_distance_m:>7.1f} m "
                          f"{d.touchdown_energy_j:>8.1f} J {d.peak_deceleration_g:>7.1f}")
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
