from setuptools import setup

PKG = "nav_lite"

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
    description="Simple go-to-pose navigation until the LiDAR + Nav2 are fitted",
    license="MIT",
    entry_points={
        "console_scripts": [
            "nav_lite = nav_lite.nav_lite_node:main",
        ],
    },
)
