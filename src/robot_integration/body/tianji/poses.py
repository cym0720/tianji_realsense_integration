"""Named, validated joint targets independent of the robot transport."""
from dataclasses import dataclass
import math
from pathlib import Path
from types import MappingProxyType
from typing import Mapping

import yaml


@dataclass(frozen=True)
class JointPose:
    name: str
    arms: Mapping[str, tuple[float, ...]]

    def __post_init__(self):
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("pose name must be a nonempty string")
        if not isinstance(self.arms, Mapping) or not self.arms:
            raise ValueError(f"pose {self.name}: arms must be a nonempty mapping")
        normalized = {}
        for arm, values in self.arms.items():
            if arm not in ("A", "B"):
                raise ValueError(f"pose {self.name}: unknown arm {arm!r}")
            if not isinstance(values, (list, tuple)) or len(values) != 7:
                raise ValueError(f"pose {self.name}, arm {arm}: expected seven joint values")
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
                raise ValueError(f"pose {self.name}, arm {arm}: joint values must be finite numbers")
            normalized[arm] = tuple(float(v) for v in values)
        object.__setattr__(self, "arms", MappingProxyType(normalized))

    def select(self, arms: tuple[str, ...] | None = None) -> "JointPose":
        if arms is None:
            return self
        if not arms or len(set(arms)) != len(arms) or any(a not in self.arms for a in arms):
            raise ValueError("selected arms must be unique and present in the pose")
        return JointPose(self.name, {arm: self.arms[arm] for arm in arms})


class _UniqueLoader(yaml.SafeLoader):
    pass


def _mapping(loader, node, deep=False):
    result = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if not isinstance(key, (str, int, float, bool)):
            raise ValueError("YAML mapping keys must be scalar")
        if key in result:
            raise ValueError(f"duplicate YAML key: {key!r}")
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


_UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _mapping)


def load_pose_library(path: str | Path) -> dict[str, JointPose]:
    with open(path, encoding="utf-8") as stream:
        data = yaml.load(stream, Loader=_UniqueLoader)
    if not isinstance(data, dict) or set(data) != {"units", "poses"} or data["units"] != "rad" or not isinstance(data["poses"], dict):
        raise ValueError("pose library must contain units: rad and a poses mapping")
    result = {}
    for name, entry in data["poses"].items():
        if not isinstance(entry, dict) or set(entry) != {"arms"}:
            raise ValueError(f"pose {name!r}: expected an arms mapping")
        result[name] = JointPose(name, entry["arms"])
    return result
