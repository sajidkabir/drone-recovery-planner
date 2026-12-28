import json

from drone_recovery_planner.cli import main


def test_size_command(capsys):
    assert main(["size", "--mass", "6", "--target-rate", "4.5"]) == 0
    out = capsys.readouterr().out
    assert "2.75 m" in out


def test_size_json(capsys):
    assert main(["size", "--mass", "6", "--target-rate", "4.5", "--json"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["diameter_m"] > 2.7
    assert abs(data["check_descent_rate_m_s"] - 4.5) < 0.01


def test_plan_command(capsys):
    assert main([
        "plan", "--mass", "6", "--diameter", "2.75",
        "--altitude", "120", "--wind", "5",
    ]) == 0
    out = capsys.readouterr().out
    assert "steady descent rate" in out
    assert "touchdown energy" in out
    assert "peak opening load" in out


def test_plan_by_target_rate_json(capsys):
    assert main([
        "plan", "--mass", "6", "--target-rate", "4.5", "--json",
    ]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["deployment"]["reached_steady_descent"] is True
    assert data["verdicts"]


def test_compare_command(capsys):
    assert main([
        "compare", "--mass", "6", "--diameters", "2", "2.75", "3.5",
        "--wind", "5",
    ]) == 0
    lines = capsys.readouterr().out.strip().splitlines()
    assert len(lines) == 4  # header plus three canopies


def test_bad_input_returns_error_code(capsys):
    assert main(["size", "--mass", "-1", "--target-rate", "4.5"]) == 2
    assert "error" in capsys.readouterr().err
