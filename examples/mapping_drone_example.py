"""Worked example: parachute for a 6 kg mapping drone.

The aircraft flies survey lines at 120 m AGL and 12 m/s. The operator
wants a 4.5 m/s touchdown and needs to know the canopy size, whether
120 m is enough altitude for the system to open, how far the aircraft
drifts in a 5 m/s wind, and what energy it lands with.
"""

from drone_recovery_planner import compare_canopies, plan_recovery

plan = plan_recovery(
    mass_kg=6.0,
    target_rate_m_s=4.5,
    release_altitude_m=120.0,
    wind_m_s=5.0,
    initial_horizontal_m_s=12.0,
    detection_delay_s=0.5,
    inflation_time_s=1.0,
)

d = plan.deployment
print(f"canopy diameter: {plan.diameter_m:.2f} m")
print(f"steady descent: {plan.steady_descent_rate_m_s:.2f} m/s")
print(f"minimum deployment altitude (estimate): {d.minimum_deployment_altitude_m:.1f} m")
print(f"drift in 5 m/s wind: {d.drift_distance_m:.1f} m")
print(f"touchdown energy: {d.touchdown_energy_j:.1f} J")
print(f"peak opening load: {d.peak_drag_force_n:.0f} N ({d.peak_deceleration_g:.1f} g)")
for verdict in plan.verdicts:
    print(f"- {verdict}")

print("\ncanopy trade-off at the same mass and wind:")
for candidate in compare_canopies(6.0, [2.0, 2.75, 3.5], wind_m_s=5.0):
    cd = candidate.deployment
    print(
        f"  {candidate.diameter_m:.2f} m: {candidate.steady_descent_rate_m_s:.2f} m/s, "
        f"drift {cd.drift_distance_m:.0f} m, energy {cd.touchdown_energy_j:.0f} J"
    )
