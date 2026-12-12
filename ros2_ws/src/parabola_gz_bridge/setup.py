from glob import glob
import os

from setuptools import setup

package_name = "parabola_gz_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="PARABOLA",
    maintainer_email="noreply@example.com",
    description="Gazebo fixed-wing camera bridge and QGC H.264 video overlay",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "vision_video_node = parabola_gz_bridge.vision_video_node:main",
        ],
    },
)
