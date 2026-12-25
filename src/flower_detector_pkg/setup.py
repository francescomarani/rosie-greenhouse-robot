import os
from glob import glob

from setuptools import find_packages, setup

package_name = "flower_detector_pkg"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            os.path.join("share", package_name, "models"),
            [f for f in glob("models/*") if os.path.isfile(f)],
        ),
        (
            os.path.join("share", package_name, "models", "flower_detector_rknn"),
            glob("models/flower_detector_rknn/*"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Stado Vlems",
    maintainer_email="maintainer@example.com",
    description="Counts flowers and insects in the arm camera image with YOLO.",
    license="All rights reserved",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "flower_detector = flower_detector_pkg.flower_detector_node:main",
            "flower_detector_opi = flower_detector_pkg.flower_detector_node_orange_pi:main",
        ],
    },
)
