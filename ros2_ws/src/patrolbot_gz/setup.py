"""ament_python package: installs launch files, worlds and the robot model into share/patrolbot_gz."""
from glob import glob

from setuptools import setup

PKG = "patrolbot_gz"
setup(
    name=PKG,
    version="0.2.0",
    packages=[PKG],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PKG}"]),
        (f"share/{PKG}", ["package.xml"]),
        (f"share/{PKG}/launch", glob("launch/*.py")),
        (f"share/{PKG}/worlds", glob("worlds/*.sdf")),
        (f"share/{PKG}/config", glob("config/*")),
        (f"share/{PKG}/models/patrolbot", glob("models/patrolbot/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    license="Apache-2.0",
    entry_points={"console_scripts": [f"explore = {PKG}.explore_node:main"]},
)
