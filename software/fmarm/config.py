"""Joint table generated from the CAD files (software/tools/gen_joint_config.py).

Names, axes, zero pose, positive direction and limits come from release/cad/fm_params.py and
fm_model.json, so they match the CAD / URDF. Do not edit data/joint_config.json by hand.
"""
import json
from dataclasses import dataclass
from functools import lru_cache
from importlib import resources
from typing import Dict, List, Optional


@dataclass(frozen=True)
class JointConfig:
    name: str
    kind: str                 # "stepper" or "servo"
    axis: tuple
    lower_deg: float
    upper_deg: float
    vmax_deg_s: float
    accel_deg_s2: float
    steps_per_deg: Optional[float] = None
    microstep: Optional[int] = None
    ratio: Optional[float] = None
    motor: str = ""
    driver_slot: str = ""
    follow_err_deg: Optional[float] = None
    step_rate_max_hz: Optional[float] = None

    def check(self, deg: float) -> None:
        if not (self.lower_deg - 1e-6 <= deg <= self.upper_deg + 1e-6):
            raise ValueError(f"{self.name} target {deg:g} deg is outside its limits "
                             f"[{self.lower_deg:g}, {self.upper_deg:g}]")


@dataclass(frozen=True)
class ArmConfig:
    joints: List[JointConfig]
    grip_min_mm: float
    grip_max_mm: float
    raw: dict

    @property
    def steppers(self) -> List[JointConfig]:
        return [j for j in self.joints if j.kind == "stepper"]

    def joint(self, name: str) -> JointConfig:
        name = name.upper()
        for j in self.joints:
            if j.name == name:
                return j
        raise KeyError(f"unknown joint {name!r}; use one of {', '.join(j.name for j in self.joints)}")

    def by_name(self) -> Dict[str, JointConfig]:
        return {j.name: j for j in self.joints}


def _from_dict(d: dict) -> ArmConfig:
    joints = []
    for j in d["joints"]:
        joints.append(JointConfig(
            name=j["name"], kind=j["kind"], axis=tuple(j["axis"]),
            lower_deg=float(j["lower_deg"]), upper_deg=float(j["upper_deg"]),
            vmax_deg_s=float(j["vmax_deg_s"]), accel_deg_s2=float(j["accel_deg_s2"]),
            steps_per_deg=j.get("steps_per_deg"), microstep=j.get("microstep"), ratio=j.get("ratio"),
            motor=j.get("motor", ""), driver_slot=j.get("driver_slot", ""),
            follow_err_deg=j.get("follow_err_deg"), step_rate_max_hz=j.get("step_rate_max_hz")))
    g = d["gripper"]
    return ArmConfig(joints, float(g["opening_min_mm"]), float(g["opening_max_mm"]), d)


@lru_cache(maxsize=1)
def load_config(path: Optional[str] = None) -> ArmConfig:
    if path:
        with open(path) as f:
            return _from_dict(json.load(f))
    txt = resources.files("fmarm").joinpath("data/joint_config.json").read_text()
    return _from_dict(json.loads(txt))
