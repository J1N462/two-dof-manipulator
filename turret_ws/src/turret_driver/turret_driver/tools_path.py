"""turret_tools 폴더 찾기·불러오기 (ROS 노드가 turret_tools/config/*.yaml 과 파이썬 함수를 그대로 쓰도록)

찾는 순서: 파라미터로 준 경로 → 환경변수 TURRET_TOOLS_DIR → 이 파일 위쪽 폴더들 옆의 turret_tools
(~/dev/capstone/turret_ws/install/... 또는 src/... 에서 위로 올라가면 ~/dev/capstone/turret_tools 를 찾음)
"""
import os
import sys

import yaml


def find_turret_tools(explicit=""):
    cands = []
    if explicit:
        cands.append(os.path.expanduser(explicit))
    if os.environ.get("TURRET_TOOLS_DIR"):
        cands.append(os.path.expanduser(os.environ["TURRET_TOOLS_DIR"]))
    d = os.path.dirname(os.path.realpath(__file__))
    while True:
        cands.append(os.path.join(d, "turret_tools"))
        parent = os.path.dirname(d)
        if parent == d:
            break
        d = parent
    for c in cands:
        if os.path.isfile(os.path.join(c, "config", "turret.yaml")):
            return os.path.realpath(c)
    raise FileNotFoundError("turret_tools 폴더를 못 찾음 (turret_tools_dir 파라미터나 TURRET_TOOLS_DIR 환경변수로 지정)")


def load_tools_yaml(tools_dir, name):
    with open(os.path.join(tools_dir, "config", name), encoding="utf-8") as fh:
        return yaml.safe_load(fh) or {}


def import_tools_module(tools_dir, name):
    """turret_tools 의 파이썬 모듈 불러오기 (예: turret_backend)"""
    if tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)
    return __import__(name)
