from glob import glob

from setuptools import setup

package_name = "turret_safety"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="jina",
    maintainer_email="todo@example.com",
    description="레이저 인터록",
    license="TODO",
    entry_points={"console_scripts": ["turret_safety = turret_safety.safety_node:main"]},
)
