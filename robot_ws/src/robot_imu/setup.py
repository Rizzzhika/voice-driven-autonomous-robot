from setuptools import setup

PKG = "robot_imu"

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
    description="MPU-6050 IMU driver (I2C) for the inspection robot",
    license="MIT",
    entry_points={"console_scripts": ["mpu6050 = robot_imu.mpu6050_node:main"]},
)
