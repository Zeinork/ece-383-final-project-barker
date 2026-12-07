from glob import glob

from setuptools import find_packages, setup

package_name = "guard_robot"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Caleb Pucylowski",
    maintainer_email="NETID@duke.edu",
    description="Guard robot brain for the Kinova Gen3 Lite",
    license="TODO",
    entry_points={
        "console_scripts": [
            # ros2 run guard_robot guard_brain
            "guard_brain = guard_robot.scripts.guard_brain:main",
            # simulation stand-ins for Wynton's detector and Curran's face
            "fake_person = guard_robot.fake_person:main",
            "fake_face = guard_robot.fake_face:main",
        ],
    },
)
