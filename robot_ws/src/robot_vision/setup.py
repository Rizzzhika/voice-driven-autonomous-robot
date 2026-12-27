from setuptools import setup

PKG = "robot_vision"

setup(
    name=PKG,
    version="1.0.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PKG]),
        ("share/" + PKG, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Single camera pipeline (H.264 to MediaMTX + ROS frames) and AprilTag detection",
    license="MIT",
    entry_points={
        "console_scripts": [
            "camera_node = robot_vision.camera_node:main",
            "apriltag_detector = robot_vision.apriltag_node:main",
        ],
    },
)
