import os
from glob import glob

from setuptools import setup

PKG = "robot_bringup"

setup(
    name=PKG,
    version="1.0.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PKG]),
        ("share/" + PKG, ["package.xml"]),
        (os.path.join("share", PKG, "launch"), glob("launch/*.py")),
        (os.path.join("share", PKG, "config"), glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Launch files and config for the dashboard stack (camera, AprilTags, MediaMTX)",
    license="MIT",
    entry_points={"console_scripts": []},
)
