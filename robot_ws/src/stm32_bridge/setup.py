from setuptools import setup

PKG = "stm32_bridge"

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
    description="USB serial bridge to the STM32 motor controller",
    license="MIT",
    entry_points={
        "console_scripts": [
            "stm32_bridge = stm32_bridge.bridge_node:main",
        ],
    },
)
