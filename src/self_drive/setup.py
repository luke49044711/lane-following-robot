from setuptools import setup

name = "self_drive"
nodes = ['camera', 'lane', 'sign', 'tag', 'imu', 'motor', 'odom', 'mission', 'llm', 'gui']

setup(
    name=name,
    version="1.0.0",
    packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
        ("share/" + name + "/launch", ["launch/self_drive.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="jetson",
    maintainer_email="jetson@example.com",
    description="Lane driving with goals, stop sign, map, Qwen and GUI",
    license="Apache-2.0",
    entry_points={"console_scripts": ["%s_node = self_drive.%s_node:main" % (n, n) for n in nodes]},
)
