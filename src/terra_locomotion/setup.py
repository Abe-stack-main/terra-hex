from glob import glob
import os
from setuptools import find_packages, setup

package_name = "terra_locomotion"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="TERRA-HEX Maintainer",
    maintainer_email="terra-hex@example.com",
    description="Scale-invariant hexapod kinematics, gait generation, stabilization, and leg odometry.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "locomotion_node = terra_locomotion.locomotion_node:main",
            "gait_teleop = terra_locomotion.teleop_demo_node:main",
        ],
    },
)
