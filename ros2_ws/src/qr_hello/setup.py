from setuptools import setup

package_name = "qr_hello"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Day 0 ROS 2 hello node",
    license="MIT",
    entry_points={"console_scripts": ["hello = qr_hello.hello:main"]},
)
