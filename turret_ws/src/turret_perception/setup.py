from glob import glob

from setuptools import setup

package_name = "turret_perception"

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
    description="불 검출(HSV ↔ ONNX 자동 전환, N프레임 확인, 처리 시간), 카메라 정보 읽기",
    license="TODO",
    entry_points={"console_scripts": ["fire_detector = turret_perception.fire_detector_node:main"]},
)
