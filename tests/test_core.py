import math

import pytest

from drone_recovery_planner import (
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


def test_air_density_sea_level():
    assert air_density(0.0) == pytest.approx(1.225)


def test_air_density_falls_with_altitude():
    assert air_density(3000.0) < air_density(1000.0) < air_density(0.0)


def test_air_density_hot_day_is_thinner():
    assert air_density(0.0, temperature_c=35.0) < air_density(0.0, temperature_c=15.0)


def test_air_density_rejects_out_of_range():
    with pytest.raises(ValueError):
        air_density(20000.0)


def test_canopy_area():
    assert canopy_area(2.0) == pytest.approx(math.pi)


def test_resolve_cd_default_and_override():
    assert resolve_cd("flat_circular") == 0.80
    assert resolve_cd("flat_circular", cd=0.9) == 0.9
    with pytest.raises(ValueError):
        resolve_cd("parafoil")


def test_descent_rate_hand_computed():
    # 6 kg under a 2 m canopy, Cd 0.8, sea level:
    # v = sqrt(2 * 6 * 9.80665 / (1.225 * 0.8 * pi)) = 6.18 m/s
    assert descent_rate(6.0, 2.0) == pytest.approx(6.18, abs=0.01)


def test_descent_rate_scales_with_mass_and_diameter():
    base = descent_rate(4.0, 2.0)
    assert descent_rate(8.0, 2.0) == pytest.approx(base * math.sqrt(2.0))
    assert descent_rate(4.0, 4.0) == pytest.approx(base / 2.0)


def test_descent_rate_faster_at_altitude_and_on_hot_day():
    assert descent_rate(6.0, 2.0, altitude_m=3000.0) > descent_rate(6.0, 2.0)
    assert descent_rate(6.0, 2.0, temperature_c=40.0) > descent_rate(6.0, 2.0)


def test_required_diameter_hand_computed():
    # 6 kg, target 4.5 m/s, Cd 0.8, sea level: D = 2.75 m
    assert required_diameter(6.0, 4.5) == pytest.approx(2.75, abs=0.01)


def test_sizing_round_trip():
    diameter = required_diameter(9.5, 4.0, altitude_m=500.0)
    assert descent_rate(9.5, diameter, altitude_m=500.0) == pytest.approx(4.0, abs=1e-6)
    assert required_area(9.5, 4.0, altitude_m=500.0) == pytest.approx(canopy_area(diameter))


def test_touchdown_energy_and_drop_height():
    assert touchdown_energy(6.0, 5.0) == pytest.approx(75.0)
    assert equivalent_drop_height(5.0) == pytest.approx(1.275, abs=0.001)


def test_invalid_inputs_raise():
    with pytest.raises(ValueError):
        descent_rate(0.0, 2.0)
    with pytest.raises(ValueError):
        required_diameter(6.0, 0.0)
    with pytest.raises(ValueError):
        simulate_deployment(6.0, 2.0, release_altitude_m=0.0)
    with pytest.raises(ValueError):
        simulate_deployment(6.0, 2.0, 120.0, dt_s=0.5)


def test_deployment_from_120m_reaches_steady_descent():
    result = simulate_deployment(6.0, 2.75, 120.0, wind_m_s=5.0)
    assert result.reached_steady_descent
    assert result.minimum_deployment_altitude_m < 30.0
    assert result.touchdown_vertical_m_s == pytest.approx(
        result.steady_descent_rate_m_s, rel=0.05
    )
    # Horizontal speed settles near wind speed under canopy.
    assert result.touchdown_horizontal_m_s == pytest.approx(5.0, abs=0.5)
    assert result.drift_distance_m > 50.0


def test_deployment_too_low_never_settles():
    result = simulate_deployment(
        6.0, 2.75, 8.0, detection_delay_s=1.0, inflation_time_s=2.0
    )
    assert not result.reached_steady_descent
    assert result.minimum_deployment_altitude_m is None
    assert result.touchdown_vertical_m_s > result.steady_descent_rate_m_s


def test_longer_delay_costs_altitude():
    quick = simulate_deployment(6.0, 2.75, 200.0, detection_delay_s=0.2)
    slow = simulate_deployment(6.0, 2.75, 200.0, detection_delay_s=2.0)
    assert slow.minimum_deployment_altitude_m > quick.minimum_deployment_altitude_m
    assert slow.peak_deceleration_g > quick.peak_deceleration_g


def test_faster_inflation_raises_opening_load():
    gentle = simulate_deployment(6.0, 2.75, 200.0, inflation_time_s=2.5)
    abrupt = simulate_deployment(6.0, 2.75, 200.0, inflation_time_s=0.3)
    assert abrupt.peak_drag_force_n > gentle.peak_drag_force_n


def test_cruise_speed_carries_drift_and_load():
    hover = simulate_deployment(6.0, 2.75, 120.0)
    cruise = simulate_deployment(6.0, 2.75, 120.0, initial_horizontal_m_s=15.0)
    assert cruise.drift_distance_m > hover.drift_distance_m + 5.0
    assert cruise.peak_drag_force_n > hover.peak_drag_force_n


def test_no_wind_no_cruise_no_drift():
    result = simulate_deployment(6.0, 2.75, 120.0)
    assert result.drift_distance_m == pytest.approx(0.0, abs=0.01)
    assert result.touchdown_horizontal_m_s == pytest.approx(0.0, abs=0.01)


def test_touchdown_energy_matches_speed():
    result = simulate_deployment(6.0, 2.75, 120.0, wind_m_s=4.0)
    assert result.touchdown_energy_j == pytest.approx(
        0.5 * 6.0 * result.touchdown_speed_m_s**2
    )


def test_samples_recorded_on_request():
    result = simulate_deployment(6.0, 2.75, 60.0, record_samples=True)
    assert result.samples
    assert result.samples[0]["altitude_m"] <= 60.0
    assert result.samples[-1]["altitude_m"] == pytest.approx(0.0, abs=0.5)


def test_plan_by_target_rate_sizes_canopy():
    plan = plan_recovery(6.0, target_rate_m_s=4.5, release_altitude_m=120.0)
    assert plan.diameter_m == pytest.approx(2.75, abs=0.05)
    assert any("meets" in v for v in plan.verdicts)
    assert any("clears" in v for v in plan.verdicts)


def test_plan_by_diameter_flags_low_release():
    plan = plan_recovery(
        6.0, diameter_m=2.75, release_altitude_m=15.0,
        detection_delay_s=1.0, inflation_time_s=2.0,
    )
    assert any("never reached steady" in v or "inside" in v for v in plan.verdicts)


def test_plan_energy_limit_verdict():
    plan = plan_recovery(
        6.0, diameter_m=1.5, release_altitude_m=120.0, energy_limit_j=50.0
    )
    assert any("exceeds" in v for v in plan.verdicts)


def test_plan_requires_exactly_one_sizing_input():
    with pytest.raises(ValueError):
        plan_recovery(6.0)
    with pytest.raises(ValueError):
        plan_recovery(6.0, diameter_m=2.0, target_rate_m_s=4.5)


def test_compare_canopies_orders_and_trades_off():
    plans = compare_canopies(6.0, [3.5, 2.0, 2.75], release_altitude_m=120.0, wind_m_s=5.0)
    assert [p.diameter_m for p in plans] == [2.0, 2.75, 3.5]
    rates = [p.steady_descent_rate_m_s for p in plans]
    assert rates[0] > rates[1] > rates[2]
    # Bigger canopy: slower touchdown, longer time aloft, more drift.
    assert plans[2].deployment.drift_distance_m > plans[0].deployment.drift_distance_m
    assert plans[2].deployment.touchdown_energy_j < plans[0].deployment.touchdown_energy_j
