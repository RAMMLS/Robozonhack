from pathlib import Path
import math
import re


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
URDF_XACRO = PACKAGE_ROOT / "urdf" / "roller_conveyor.urdf.xacro"


def _xacro_property(text: str, name: str) -> float:
    match = re.search(rf'<xacro:property name="{re.escape(name)}" value="([0-9.]+)"\s*/>', text)
    assert match, f"missing xacro property {name}"
    return float(match.group(1))


def _roller_positions(text: str) -> list[float]:
    positions = re.findall(r'<xacro:roller idx="\d+"\s+x="(-?[0-9.]+)"\s*/>', text)
    assert positions, "missing roller positions"
    return [float(value) for value in positions]


def test_roller_hinges_clear_at_full_45_degree_steer():
    text = URDF_XACRO.read_text(encoding="utf-8")
    roller_x = _roller_positions(text)
    pitch = min(right - left for left, right in zip(roller_x, roller_x[1:]))
    max_steer = math.radians(45.0)
    perpendicular_pitch = pitch * math.cos(max_steer)

    roller_diameter = 2.0 * _xacro_property(text, "roller_radius")
    hinge_diameter = 2.0 * _xacro_property(text, "hinge_radius")
    bearing_block_width = _xacro_property(text, "bearing_block_x")
    steering_arm_width = _xacro_property(text, "steering_arm_x")

    assert perpendicular_pitch - roller_diameter >= 0.012
    assert perpendicular_pitch - hinge_diameter >= 0.012
    assert perpendicular_pitch - bearing_block_width >= 0.012
    assert perpendicular_pitch - steering_arm_width >= 0.030
