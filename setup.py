from setuptools import setup

package_name = "pixy_ros2"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="pixy_ros2 maintainers",
    maintainer_email="maintainer@example.invalid",
    description="Aim an EMEET PIXY webcam from ROS 2 using plain V4L2",
    license="MIT",
    entry_points={"console_scripts": ["pixy_node = pixy_ros2.node:main", "pixy_probe = pixy_ros2.probe:_cli"]},
)
