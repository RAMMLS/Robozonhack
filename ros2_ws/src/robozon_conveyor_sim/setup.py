import os
from glob import glob

from setuptools import find_packages, setup

package_name = "robozon_conveyor_sim"


def package_files(directory):
    files = []
    for root, _, filenames in os.walk(directory):
        if filenames:
            files.append(
                (
                    os.path.join("share", package_name, root),
                    [os.path.join(root, filename) for filename in filenames],
                )
            )
    return files


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*.xacro")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.sdf")),
    ]
    + package_files("measurements")
    + package_files("models"),
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Robozonhack Team",
    maintainer_email="team@example.com",
    description="Detailed ROS 2 roller conveyor simulation for Track 3 theory checks.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "calibration_report = robozon_conveyor_sim.calibration:main",
            "divert_demo_controller = robozon_conveyor_sim.divert_demo_controller:main",
            "roller_conveyor_node = robozon_conveyor_sim.conveyor_sim_node:main",
        ],
    },
)
