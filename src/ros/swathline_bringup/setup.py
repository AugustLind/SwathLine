from glob import glob

from setuptools import setup

package_name = "swathline_bringup"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="developer",
    maintainer_email="august04lind@gmail.com",
    description="Launch system to make everything ready for mission",
    license="Apache-2.0",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "depth_obstacles = swathline_bringup.depth_obstacles:main",
            "simulated_range_finder = swathline_bringup.range_finder:main",
        ],
    },
)
