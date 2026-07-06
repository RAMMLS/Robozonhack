from pathlib import Path

from robozon_conveyor_sim.calibration import (
    acceptance_from_config,
    compare_trajectories,
    load_calibration_config,
    load_trajectory_csv,
    main,
)


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE_ROOT / "config" / "physical_calibration.yaml"
TEMPLATE = PACKAGE_ROOT / "measurements" / "real_trajectory_template.csv"


def test_physical_calibration_config_requires_real_measurements():
    config = load_calibration_config(CONFIG)

    assert config["calibration"]["status"] == "uncalibrated"
    assert config["calibration"]["measurements"]["required"] is True
    acceptance = acceptance_from_config(config)
    assert acceptance.max_xy_error_m == 0.005
    assert acceptance.min_samples_per_item >= 5


def test_measurement_template_uses_required_csv_schema():
    samples = load_trajectory_csv(TEMPLATE)

    assert samples[0].item_id == "queue_wrong_dimensions_00"
    assert samples[-1].route == "C"


def test_calibration_comparison_passes_for_matching_trajectories(tmp_path):
    csv_text = """time_s,item_id,x_m,y_m,z_m,yaw_rad,route
0.0,item_a,0.000,0.000,0.800,0.000,main
0.5,item_a,0.100,0.000,0.800,0.000,main
1.0,item_a,0.200,0.010,0.800,0.010,C
1.5,item_a,0.300,0.020,0.800,0.020,C
2.0,item_a,0.400,0.030,0.800,0.030,C
"""
    real = tmp_path / "real.csv"
    sim = tmp_path / "sim.csv"
    real.write_text(csv_text, encoding="utf-8")
    sim.write_text(csv_text, encoding="utf-8")

    report = compare_trajectories(
        load_trajectory_csv(real),
        load_trajectory_csv(sim),
        acceptance_from_config(load_calibration_config(CONFIG)),
    )

    assert report.passed
    assert report.max_xy_error_m == 0.0


def test_calibration_comparison_fails_when_physical_error_is_too_large(tmp_path):
    real = tmp_path / "real.csv"
    sim = tmp_path / "sim.csv"
    real.write_text(
        """time_s,item_id,x_m,y_m,z_m,yaw_rad,route
0.0,item_a,0.000,0.000,0.800,0.000,main
0.5,item_a,0.100,0.000,0.800,0.000,main
1.0,item_a,0.200,0.000,0.800,0.000,C
1.5,item_a,0.300,0.000,0.800,0.000,C
2.0,item_a,0.400,0.000,0.800,0.000,C
""",
        encoding="utf-8",
    )
    sim.write_text(
        """time_s,item_id,x_m,y_m,z_m,yaw_rad,route
0.0,item_a,0.030,0.000,0.800,0.000,main
0.5,item_a,0.130,0.000,0.800,0.000,main
1.0,item_a,0.230,0.000,0.800,0.000,C
1.5,item_a,0.330,0.000,0.800,0.000,C
2.0,item_a,0.430,0.000,0.800,0.000,C
""",
        encoding="utf-8",
    )

    report = compare_trajectories(
        load_trajectory_csv(real),
        load_trajectory_csv(sim),
        acceptance_from_config(load_calibration_config(CONFIG)),
    )

    assert not report.passed
    assert report.max_xy_error_m > 0.005


def test_calibration_cli_refuses_require_calibrated_without_real_benchmark():
    assert main(["--config", str(CONFIG), "--require-calibrated"]) == 2
