from glob import glob

from setuptools import setup

package_name = "qr_ground"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Ground station: telemetry to ROS 2 topics",
    license="MIT",
    entry_points={"console_scripts": ["telemetry = qr_ground.telemetry_node:main"]},
)
