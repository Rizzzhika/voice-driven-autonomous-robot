from glob import glob

from setuptools import setup

PKG = "robot_description"

setup(
    name=PKG,
    version="1.0.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PKG]),
        ("share/" + PKG, ["package.xml"]),
        ("share/" + PKG + "/urdf", glob("urdf/*")),
        ("share/" + PKG + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="URDF/Xacro model of the inspection robot",
    license="MIT",
)
