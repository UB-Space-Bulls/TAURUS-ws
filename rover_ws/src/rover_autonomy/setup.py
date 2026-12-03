from glob import glob

from setuptools import find_packages, setup

package_name = "rover_autonomy"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Space Bulls",
    maintainer_email="june.bang.h@gmail.com",
    description=(
        "Mission logic state machine: navigation, target detection and approach, "
        "with timeout/failure/cancel handling"
    ),
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_node = rover_autonomy.mission_node:main",
            "send_mission = rover_autonomy.send_mission:main",
            "mock_nav2 = rover_autonomy.mock_servers:main_nav2",
            "mock_approach = rover_autonomy.mock_servers:main_approach",
            "sim_detections = rover_autonomy.sim_detections:main",
        ],
    },
)
