from setuptools import setup

PKG = "robot_mock"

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
    description="Mock motor, odometry, LiDAR, ultrasonic and AprilTag interfaces for the inspection robot",
    license="MIT",
    entry_points={"console_scripts": ["mock_base = robot_mock.mock_base_node:main"]},
)
