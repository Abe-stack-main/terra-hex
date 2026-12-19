from glob import glob
import os
from setuptools import find_packages, setup

package_name = "terra_sim_webots"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "protos"), glob("protos/*.proto")),
        (os.path.join("share", package_name, "resource"), glob("resource/*.urdf")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.wbt")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="TERRA-HEX Maintainer",
    maintainer_email="terra-hex@example.com",
    description="Scale-invariant Webots R2025a outdoor proving ground, PROTO generator, and webots_ros2_driver bridge.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "generate_webots_assets = terra_sim_webots.proto_builder:main",
            "auto_pick_button = terra_sim_webots.auto_pick_button_node:main",
        ],
    },
)
