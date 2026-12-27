import os
from glob import glob

from setuptools import setup

PKG = "safety_supervisor"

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
    description="Latched emergency stop, velocity gate, reset checks and dashboard watchdog",
    license="MIT",
    entry_points={
        "console_scripts": [
            "safety_supervisor = safety_supervisor.safety_supervisor_node:main",
        ],
    },
)
