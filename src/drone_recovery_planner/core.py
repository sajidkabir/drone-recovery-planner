"""Parachute recovery planning for small drones.

Steady descent sizing plus a time-stepped deployment simulation:
detection delay, canopy inflation, opening load, wind drift, and
touchdown energy. Pure standard library.

Sign conventions: vertical speed is positive downward, altitude is
height above the landing surface (AGL), wind speed is positive in the
drift direction. All units are SI.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

G = 9.80665
RHO_SEA_LEVEL = 1.225

# Planning defaults for drag coefficient on nominal canopy area
# (pi * D^2 / 4). Published ranges for round canopies on nominal area
# run roughly 0.75 to 0.90 and for cross canopies roughly 0.60 to
# 0.85 (Knacke, Parachute Recovery Systems Design Manual, 1992).
# These defaults sit mid-range. A manufacturer value for a specific
# canopy always overrides them: pass cd explicitly.
CANOPY_CD_DEFAULTS = {
    "flat_circular": 0.80,
    "hemispherical": 0.75,
    "cross": 0.70,
    "annular": 0.85,
}


def _positive(name: str, value: float) -> float:
    if value <= 0:
        raise ValueError(f"{name} must be positive, got {value}")
    return value


def _non_negative(name: str, value: float) -> float:
    if value < 0:
        raise ValueError(f"{name} must not be negative, got {value}")
    return value


def air_density(altitude_m: float = 0.0, temperature_c: float | None = None) -> float:
    """Air density in kg/m3.

    ISA troposphere density at the given altitude. If a temperature is
    given, the ISA density is scaled by the ratio of ISA temperature
    to actual temperature at that altitude (ideal gas, same pressure),
    so a hot day gives thinner air and a faster descent.
    """
    if altitude_m < -500 or altitude_m > 11000:
        raise ValueError("altitude_m outside the ISA troposphere model range")
    rho = RHO_SEA_LEVEL * (1.0 - 2.25577e-5 * altitude_m) ** 4.25588
    if temperature_c is not None:
        isa_temp_k = 288.15 - 0.0065 * altitude_m
        actual_temp_k = temperature_c + 273.15
        if actual_temp_k <= 0:
            raise ValueError("temperature_c below absolute zero")
        rho *= isa_temp_k / actual_temp_k
    return rho


def canopy_area(diameter_m: float) -> float:
    """Nominal canopy area in m2 for a canopy of the given diameter."""
    _positive("diameter_m", diameter_m)
    return math.pi * diameter_m**2 / 4.0


def resolve_cd(canopy_type: str = "flat_circular", cd: float | None = None) -> float:
    """Drag coefficient: explicit value wins, else the type default."""
    if cd is not None:
        return _positive("cd", cd)
    try:
        return CANOPY_CD_DEFAULTS[canopy_type]
    except KeyError:
        known = ", ".join(sorted(CANOPY_CD_DEFAULTS))
        raise ValueError(f"unknown canopy_type {canopy_type!r}; known: {known}") from None


def descent_rate(
    mass_kg: float,
    diameter_m: float,
    cd: float | None = None,
    canopy_type: str = "flat_circular",
    altitude_m: float = 0.0,
    temperature_c: float | None = None,
) -> float:
    """Steady descent rate in m/s: weight balanced by canopy drag.

    v = sqrt(2 * m * g / (rho * Cd * S))
    """
    _positive("mass_kg", mass_kg)
    rho = air_density(altitude_m, temperature_c)
    drag_area = resolve_cd(canopy_type, cd) * canopy_area(diameter_m)
    return math.sqrt(2.0 * mass_kg * G / (rho * drag_area))


def required_diameter(
    mass_kg: float,
    target_rate_m_s: float,
    cd: float | None = None,
    canopy_type: str = "flat_circular",
    altitude_m: float = 0.0,
    temperature_c: float | None = None,
) -> float:
    """Canopy diameter in m that gives the target steady descent rate."""
    _positive("mass_kg", mass_kg)
    _positive("target_rate_m_s", target_rate_m_s)
    rho = air_density(altitude_m, temperature_c)
    area = 2.0 * mass_kg * G / (rho * resolve_cd(canopy_type, cd) * target_rate_m_s**2)
    return math.sqrt(4.0 * area / math.pi)


def required_area(
    mass_kg: float,
    target_rate_m_s: float,
    cd: float | None = None,
    canopy_type: str = "flat_circular",
    altitude_m: float = 0.0,
    temperature_c: float | None = None,
) -> float:
    """Nominal canopy area in m2 for the target steady descent rate."""
    return canopy_area(
        required_diameter(mass_kg, target_rate_m_s, cd, canopy_type, altitude_m, temperature_c)
    )


def touchdown_energy(mass_kg: float, speed_m_s: float) -> float:
    """Kinetic energy at touchdown in joules: 0.5 * m * v^2."""
    _positive("mass_kg", mass_kg)
    _non_negative("speed_m_s", speed_m_s)
    return 0.5 * mass_kg * speed_m_s**2


def equivalent_drop_height(speed_m_s: float) -> float:
    """Height in m of a free drop that reaches this speed: v^2 / (2g).

    A plain-language severity check: a 5 m/s touchdown lands like a
    drop from about 1.3 m.
    """
    _non_negative("speed_m_s", speed_m_s)
    return speed_m_s**2 / (2.0 * G)


@dataclass
class DeploymentResult:
    """Outcome of one simulated deployment from release to touchdown."""

    release_altitude_m: float
    steady_descent_rate_m_s: float
    altitude_loss_to_steady_m: float | None  # None if ground came first
    minimum_deployment_altitude_m: float | None
    time_to_ground_s: float
    drift_distance_m: float
    touchdown_vertical_m_s: float
    touchdown_horizontal_m_s: float
    touchdown_speed_m_s: float
    touchdown_energy_j: float
    peak_drag_force_n: float
    peak_deceleration_g: float
    reached_steady_descent: bool
    samples: list[dict] = field(default_factory=list)


def simulate_deployment(
    mass_kg: float,
    diameter_m: float,
    release_altitude_m: float,
    cd: float | None = None,
    canopy_type: str = "flat_circular",
    initial_vertical_m_s: float = 0.0,
    initial_horizontal_m_s: float = 0.0,
    detection_delay_s: float = 0.5,
    inflation_time_s: float = 1.0,
    wind_m_s: float = 0.0,
    body_drag_area_m2: float = 0.0,
    temperature_c: float | None = None,
    dt_s: float = 0.002,
    record_samples: bool = False,
) -> DeploymentResult:
    """Simulate a deployment from failure to touchdown.

    Sequence: the aircraft falls with body drag only during the
    detection delay, then the canopy drag area ramps linearly to full
    over the inflation time, then the system settles to steady
    descent. Horizontal speed decays toward the wind speed under the
    same drag, so drift includes both the carry from cruise speed and
    wind drift under canopy.

    The minimum deployment altitude reported is the altitude lost
    before the descent rate first settles within 10 percent of the
    steady rate, measured in this simulation. It is a planning
    estimate, not a tested figure: a manufacturer minimum deployment
    altitude for the exact installed system always overrides it.
    """
    _positive("mass_kg", mass_kg)
    _positive("release_altitude_m", release_altitude_m)
    _non_negative("detection_delay_s", detection_delay_s)
    _positive("inflation_time_s", inflation_time_s)
    _non_negative("body_drag_area_m2", body_drag_area_m2)
    _positive("dt_s", dt_s)
    if dt_s > 0.05:
        raise ValueError("dt_s too large for a stable deployment simulation")

    full_drag_area = resolve_cd(canopy_type, cd) * canopy_area(diameter_m)
    steady = descent_rate(
        mass_kg, diameter_m, cd, canopy_type, release_altitude_m, temperature_c
    )

    altitude = release_altitude_m
    v_vert = initial_vertical_m_s
    v_horiz = initial_horizontal_m_s
    drift = 0.0
    t = 0.0
    peak_drag = 0.0
    altitude_loss_to_steady: float | None = None
    samples: list[dict] = []

    # Hard stop so a pathological input cannot loop forever: even at
    # 1 m/s from 11 km the descent ends well inside this bound.
    max_time = 3600.0
    while altitude > 0.0 and t < max_time:
        rho = air_density(max(altitude, 0.0), temperature_c)
        if t < detection_delay_s:
            canopy_fraction = 0.0
        elif t < detection_delay_s + inflation_time_s:
            canopy_fraction = (t - detection_delay_s) / inflation_time_s
        else:
            canopy_fraction = 1.0
        drag_area = body_drag_area_m2 + canopy_fraction * full_drag_area

        # Drag opposes motion relative to the air. Vertically the air
        # is still; horizontally it moves at wind speed.
        rel_horiz = v_horiz - wind_m_s
        rel_speed = math.hypot(v_vert, rel_horiz)
        drag_factor = 0.5 * rho * drag_area * rel_speed / mass_kg
        a_vert = G - drag_factor * v_vert
        a_horiz = -drag_factor * rel_horiz

        drag_force = 0.5 * rho * drag_area * rel_speed**2
        peak_drag = max(peak_drag, drag_force)

        v_vert += a_vert * dt_s
        v_horiz += a_horiz * dt_s
        altitude -= v_vert * dt_s
        drift += v_horiz * dt_s
        t += dt_s

        if (
            altitude_loss_to_steady is None
            and canopy_fraction >= 1.0
            and abs(v_vert - steady) <= 0.10 * steady
            and altitude > 0.0
        ):
            altitude_loss_to_steady = release_altitude_m - altitude

        if record_samples and len(samples) < 100000:
            samples.append(
                {
                    "t_s": round(t, 3),
                    "altitude_m": round(max(altitude, 0.0), 3),
                    "vertical_m_s": round(v_vert, 3),
                    "horizontal_m_s": round(v_horiz, 3),
                    "drift_m": round(drift, 3),
                }
            )

    touchdown_speed = math.hypot(v_vert, v_horiz)
    return DeploymentResult(
        release_altitude_m=release_altitude_m,
        steady_descent_rate_m_s=steady,
        altitude_loss_to_steady_m=altitude_loss_to_steady,
        minimum_deployment_altitude_m=altitude_loss_to_steady,
        time_to_ground_s=t,
        drift_distance_m=drift,
        touchdown_vertical_m_s=v_vert,
        touchdown_horizontal_m_s=v_horiz,
        touchdown_speed_m_s=touchdown_speed,
        touchdown_energy_j=touchdown_energy(mass_kg, touchdown_speed),
        peak_drag_force_n=peak_drag,
        peak_deceleration_g=peak_drag / (mass_kg * G),
        reached_steady_descent=altitude_loss_to_steady is not None,
        samples=samples,
    )


@dataclass
class RecoveryPlan:
    """Sizing plus deployment outcome plus plain verdicts."""

    mass_kg: float
    diameter_m: float
    canopy_type: str
    cd: float
    steady_descent_rate_m_s: float
    target_rate_m_s: float | None
    deployment: DeploymentResult
    verdicts: list[str] = field(default_factory=list)


def plan_recovery(
    mass_kg: float,
    diameter_m: float | None = None,
    target_rate_m_s: float | None = None,
    release_altitude_m: float = 120.0,
    cd: float | None = None,
    canopy_type: str = "flat_circular",
    initial_vertical_m_s: float = 0.0,
    initial_horizontal_m_s: float = 0.0,
    detection_delay_s: float = 0.5,
    inflation_time_s: float = 1.0,
    wind_m_s: float = 0.0,
    body_drag_area_m2: float = 0.0,
    temperature_c: float | None = None,
    energy_limit_j: float | None = None,
    altitude_margin_m: float = 10.0,
) -> RecoveryPlan:
    """Plan one recovery: size or check a canopy, simulate, judge.

    Give either diameter_m (check this canopy) or target_rate_m_s
    (size a canopy for this descent rate). Verdicts compare the plan
    against the target rate, the release altitude with margin, and an
    optional touchdown energy limit set by the operator.
    """
    if (diameter_m is None) == (target_rate_m_s is None):
        raise ValueError("give exactly one of diameter_m or target_rate_m_s")
    resolved_cd = resolve_cd(canopy_type, cd)
    if diameter_m is None:
        diameter_m = required_diameter(
            mass_kg, target_rate_m_s, resolved_cd, canopy_type,
            release_altitude_m, temperature_c,
        )
    steady = descent_rate(
        mass_kg, diameter_m, resolved_cd, canopy_type,
        release_altitude_m, temperature_c,
    )
    deployment = simulate_deployment(
        mass_kg, diameter_m, release_altitude_m,
        cd=resolved_cd, canopy_type=canopy_type,
        initial_vertical_m_s=initial_vertical_m_s,
        initial_horizontal_m_s=initial_horizontal_m_s,
        detection_delay_s=detection_delay_s,
        inflation_time_s=inflation_time_s,
        wind_m_s=wind_m_s,
        body_drag_area_m2=body_drag_area_m2,
        temperature_c=temperature_c,
    )

    verdicts: list[str] = []
    if target_rate_m_s is not None:
        if steady <= target_rate_m_s * 1.001:
            verdicts.append(
                f"descent rate {steady:.2f} m/s meets the {target_rate_m_s:.2f} m/s target"
            )
        else:
            verdicts.append(
                f"descent rate {steady:.2f} m/s misses the {target_rate_m_s:.2f} m/s target"
            )
    if deployment.reached_steady_descent:
        needed = deployment.minimum_deployment_altitude_m + altitude_margin_m
        if release_altitude_m >= needed:
            verdicts.append(
                f"release at {release_altitude_m:.0f} m AGL clears the estimated "
                f"minimum deployment altitude {deployment.minimum_deployment_altitude_m:.1f} m "
                f"plus {altitude_margin_m:.0f} m margin"
            )
        else:
            verdicts.append(
                f"release at {release_altitude_m:.0f} m AGL is inside the estimated "
                f"minimum deployment altitude {deployment.minimum_deployment_altitude_m:.1f} m "
                f"plus {altitude_margin_m:.0f} m margin"
            )
    else:
        verdicts.append(
            "canopy never reached steady descent before touchdown: "
            "release altitude is too low for this delay and inflation time"
        )
    if energy_limit_j is not None:
        if deployment.touchdown_energy_j <= energy_limit_j:
            verdicts.append(
                f"touchdown energy {deployment.touchdown_energy_j:.1f} J is within "
                f"the {energy_limit_j:.1f} J limit"
            )
        else:
            verdicts.append(
                f"touchdown energy {deployment.touchdown_energy_j:.1f} J exceeds "
                f"the {energy_limit_j:.1f} J limit"
            )

    return RecoveryPlan(
        mass_kg=mass_kg,
        diameter_m=diameter_m,
        canopy_type=canopy_type,
        cd=resolved_cd,
        steady_descent_rate_m_s=steady,
        target_rate_m_s=target_rate_m_s,
        deployment=deployment,
        verdicts=verdicts,
    )


def compare_canopies(
    mass_kg: float,
    diameters_m: list[float],
    release_altitude_m: float = 120.0,
    cd: float | None = None,
    canopy_type: str = "flat_circular",
    wind_m_s: float = 0.0,
    detection_delay_s: float = 0.5,
    inflation_time_s: float = 1.0,
    temperature_c: float | None = None,
) -> list[RecoveryPlan]:
    """Plan the same recovery under several canopy sizes, smallest first."""
    if not diameters_m:
        raise ValueError("diameters_m must not be empty")
    return [
        plan_recovery(
            mass_kg, diameter_m=d, release_altitude_m=release_altitude_m,
            cd=cd, canopy_type=canopy_type, wind_m_s=wind_m_s,
            detection_delay_s=detection_delay_s,
            inflation_time_s=inflation_time_s,
            temperature_c=temperature_c,
        )
        for d in sorted(diameters_m)
    ]
