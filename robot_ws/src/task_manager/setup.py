import os
from glob import glob

from setuptools import setup

PKG = "task_manager"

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
    description="Task state machine (Navigate/Inspect/Patrol/Return, waiting countdown) and AprilTag place registry",
    license="MIT",
    entry_points={
        "console_scripts": [
            "task_manager = task_manager.task_manager_node:main",
            "place_registry = task_manager.place_registry_node:main",
            "goto_place = task_manager.goto_place:main",
        ],
    },
)
