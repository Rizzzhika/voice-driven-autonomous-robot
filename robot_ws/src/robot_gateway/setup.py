import os
from glob import glob

from setuptools import setup

PKG = "robot_gateway"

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
    description="WebSocket/HTTP bridge between ROS 2 and the operator dashboard",
    license="MIT",
    entry_points={
        "console_scripts": [
            "gateway = robot_gateway.gateway_node:main",
        ],
    },
)
