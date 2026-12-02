from glob import glob
import os
from setuptools import find_packages, setup

package_name = "geomagic_esp32_grasper_bridge"

setup(
    name=package_name,
    version="0.3.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml", "README.md"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "tools"), glob("tools/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ahnaf Naheen",
    maintainer_email="anaheen@ualberta.ca",
    description=(
        "Map a Geomagic Touch position clutch to an ESP32 dual-servo "
        "grasper."
    ),
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "bridge = geomagic_esp32_grasper_bridge.bridge_node:main",
        ],
    },
)
