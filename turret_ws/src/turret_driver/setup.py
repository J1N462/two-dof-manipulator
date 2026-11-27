from glob import glob

from setuptools import setup

package_name = "turret_driver"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="jina",
    maintainer_email="todo@example.com",
    description="터렛 하드웨어 어댑터 (mock / sim / team)",
    license="TODO",
    entry_points={"console_scripts": ["turret_driver = turret_driver.driver_node:main"]},
)
