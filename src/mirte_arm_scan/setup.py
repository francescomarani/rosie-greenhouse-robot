from glob import glob

from setuptools import setup

package_name = "mirte_arm_scan"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Francesco Marani",
    maintainer_email="maintainer@example.com",
    description="Action server that moves the MIRTE arm to named camera views.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "arm_named_view_server = mirte_arm_scan.arm_named_view_server:main",
        ],
    },
)
