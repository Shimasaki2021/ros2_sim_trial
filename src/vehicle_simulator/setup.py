import os
from glob import glob

from setuptools import setup

package_name = "vehicle_simulator"


def collect_files(directory):

    data_files = []

    for root, dirs, files in os.walk(directory):

        if not files:
            continue

        install_dir = f"share/{package_name}/{root}"

        source_files = [
            os.path.join(root, f)
            for f in files
        ]

        data_files.append(
            (install_dir, source_files)
        )

    return data_files


setup(
    name=package_name,
    version="0.0.1",

    packages=[package_name],

    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name]
        ),
        (
            "share/" + package_name,
            ['package.xml']
        ),
    ]
    + collect_files("launch")
    + collect_files("worlds")
    + collect_files("models")
    + collect_files("urdf")
    + collect_files("rviz"), # type: ignore

    install_requires=["setuptools"],

    zip_safe=True,

    maintainer="simasaki",
    maintainer_email="simasaki@example.com",

    description="ROS 2 vehicle simulator",

    license="Apache-2.0",

    tests_require=["pytest"],

    entry_points={
        "console_scripts": [
            "vehicle_controller = vehicle_simulator.vehicle_controller:main",
            "vehicle_control_gui = vehicle_simulator.vehicle_control_gui:main",
            "scene_publisher = vehicle_simulator.scene_publisher:main",
        ],
    },
)
