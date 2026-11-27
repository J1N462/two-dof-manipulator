"""turret_tools 보정값 읽기 (ROS 노드용). 파일이 없으면 보정 없음(= 그대로)

turret_calib.yaml (09_calib_turret.py): 축마다 실제 = scale × 명령 + offset_deg  (turret_tools common.Turret과 같은 식)
"""
import os

import yaml


class TurretCalib:
    def __init__(self, data=None):
        self.data = data or {}

    @classmethod
    def from_tools(cls, tools_dir, name="turret_calib.yaml"):
        p = os.path.join(tools_dir, "config", name)
        if not os.path.exists(p):
            return cls(None)
        with open(p, encoding="utf-8") as fh:
            return cls(yaml.safe_load(fh))

    @property
    def present(self):
        return bool(self.data)

    def actual_to_cmd(self, axis, actual):
        c = self.data.get(axis)
        return actual if not c else (actual - c["offset_deg"]) / c["scale"]

    def cmd_to_actual(self, axis, cmd):
        c = self.data.get(axis)
        return cmd if not c else c["scale"] * cmd + c["offset_deg"]
