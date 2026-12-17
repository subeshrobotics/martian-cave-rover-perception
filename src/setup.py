import os
from glob import glob
from setuptools import find_packages, setup

package_name = "cave_explorer"


def generate_data_files(share_path, directory):
    """Collect nested package directories (URDFs, worlds) for ROS 2 installation."""
    data_files = []
    for path, _, files in os.walk(directory):
        entries = [os.path.join(path, f) for f in files if not f.startswith(".")]
        if entries:
            data_files.append((share_path + path, entries))
    return data_files


setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*launch.[pxy][yma]*")),
        ("share/" + package_name + "/config", glob("config/*")),
    ]
    + generate_data_files("share/" + package_name + "/", "urdf")
    + generate_data_files("share/" + package_name + "/", "worlds"),
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Subesh Shanmugam",
    maintainer_email="subeshforwork@gmail.com",
    description="ROS 2 Humble Martian cave rover RGB-D perception, artefact localisation, and autonomous exploration package.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "cave_explorer = cave_explorer.cave_explorer:main",
            "perception1_saver = cave_explorer.perception1_saver:main",
            "perception2_detector = cave_explorer.perception2_detector:main",
            "perception3_localizer = cave_explorer.perception3_localizer:main",
        ],
    },
)
