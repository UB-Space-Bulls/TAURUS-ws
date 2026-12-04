from setuptools import setup

name = "urc_gesture_detector"

setup(
    name=name,
    version="0.1.0",
    packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml", "README.md", "requirements.txt"]),
        ("share/" + name + "/launch", ["launch/realsense_gestures.launch.py"]),
        ("share/" + name + "/models", ["models/yolo11n-pose.pt", "models/ULTRALYTICS_LICENSE.txt"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Devan Ng",
    maintainer_email="devan.amar.ng@gmail.com",
    description="ROS 2 RealSense RGB-D adapter for the TAURUS URC gesture detector.",
    license="See upstream source and model notices",
    entry_points={"console_scripts": ["gesture_node = urc_gesture_detector.node:main"]},
)
