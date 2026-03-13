from glob import glob
from setuptools import find_packages, setup


package_name = "motor_control_sdk"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Capstone Team",
    maintainer_email="student@example.com",
    description="Mock-friendly ROS2 motor SDK skeleton for differential drive robots.",
    license="Apache License 2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "motor_sdk_node = motor_control_sdk.motor_sdk_node:main",
        ],
    },
)
