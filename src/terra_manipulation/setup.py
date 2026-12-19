from glob import glob
import os
from setuptools import find_packages, setup

package_name = "terra_manipulation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (
            os.path.join("share", package_name, "config", "moveit"),
            glob("config/moveit/*"),
        ),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="TERRA-HEX Maintainer",
    maintainer_email="terra-hex@example.com",
    description="Scale-invariant 4-DoF crane kinematics, 3-finger adaptive gripper controller, MoveIt 2 config skeleton, and PickAndStow action server.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "manipulation_node = terra_manipulation.manipulation_node:main",
            "pick_demo = terra_manipulation.pick_demo_node:main",
            "crane_teleop = terra_manipulation.crane_teleop_node:main",
        ],
    },
)
