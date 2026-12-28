"""Parachute recovery planning for small drones."""

from .core import (
    CANOPY_CD_DEFAULTS,
    DeploymentResult,
    RecoveryPlan,
    air_density,
    canopy_area,
    compare_canopies,
    descent_rate,
    equivalent_drop_height,
    plan_recovery,
    required_area,
    required_diameter,
    resolve_cd,
    simulate_deployment,
    touchdown_energy,
)

__version__ = "0.1.0"

__all__ = [
    "CANOPY_CD_DEFAULTS",
    "DeploymentResult",
    "RecoveryPlan",
    "__version__",
    "air_density",
    "canopy_area",
    "compare_canopies",
    "descent_rate",
    "equivalent_drop_height",
    "plan_recovery",
    "required_area",
    "required_diameter",
    "resolve_cd",
    "simulate_deployment",
    "touchdown_energy",
]
