import os
from glob import glob

from setuptools import find_packages, setup

package_name = "hsr_ekf"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    author="Lam Phan",
    maintainer="Lam Phan",
    maintainer_email="lamph031208@gmail.com",
    description="Error-state EKF that predicts with the vehicle's hydrodynamics.",
    license="TODO: License declaration",
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": ["ekf_node = hsr_ekf.node:main"]},
)
