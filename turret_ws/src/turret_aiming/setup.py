from glob import glob

from setuptools import setup

package_name = "turret_aiming"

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
    description="조준: 화면의 불 → 레이저 관절 각도 (거리 추정 2방식, 시차, 역기구학), 시뮬 레이저 참값, 조준 평가",
    license="TODO",
    entry_points={"console_scripts": ["aim_solver = turret_aiming.aim_solver_node:main", "laser_truth = turret_aiming.laser_truth_node:main", "aim_eval = turret_aiming.aim_eval_node:main"]},
)
