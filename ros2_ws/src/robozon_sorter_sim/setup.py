from glob import glob
import os

from setuptools import find_packages, setup


package_name = "robozon_sorter_sim"


def package_files(directory: str) -> list[str]:
    return [
        path
        for path in glob(os.path.join(directory, "**", "*"), recursive=True)
        if os.path.isfile(path)
    ]

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        *[
            (
                os.path.join("share", package_name, os.path.dirname(path)),
                [path],
            )
            for path in package_files("models")
        ],
        (os.path.join("share", package_name, "worlds"), glob("worlds/*")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Robozonhack Team",
    maintainer_email="team@robozonhack.local",
    description="Simulation nodes for an automated warehouse sorter.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "item_source_node = robozon_sorter_sim.item_source_node:main",
            "singulator_node = robozon_sorter_sim.singulator_node:main",
            "dws_scanner_node = robozon_sorter_sim.dws_scanner_node:main",
            "wms_route_planner_node = robozon_sorter_sim.wms_route_planner_node:main",
            "nbs_sorter_node = robozon_sorter_sim.nbs_sorter_node:main",
            "box_motion_node = robozon_sorter_sim.box_motion_node:main",
            "conveyor_node = robozon_sorter_sim.conveyor_node:main",
            "sorter_controller_node = robozon_sorter_sim.sorter_controller_node:main",
            "metrics_node = robozon_sorter_sim.metrics_node:main",
            "performance_node = robozon_sorter_sim.performance_node:main",
        ],
    },
)
