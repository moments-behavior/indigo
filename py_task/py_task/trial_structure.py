from __future__ import annotations
from enum import Enum
from dataclasses import dataclass, field
from typing import List


# --- Enums ---
class ObjectState(Enum):
    OFFARENA = 0
    ONARENA = 1
    ONRAMP = 2
    ONRAMPFAKE = 3
    ONCONTAINER = 4
    ONLONGCONTAIER = 5
    ONCONTAINERFAKE = 6


# --- Small value type for vec3 ---
@dataclass
class Vec3:
    x: float = 0.0  # mm
    y: float = 0.0  # mm
    z: float = 0.0  # mm


# --- ObjectVariables (matches your struct) ---
@dataclass
class ObjectVariables:
    state: ObjectState = ObjectState.OFFARENA
    xyz: Vec3 = field(default_factory=Vec3)  # mm
    rz: float = 0.0  # radians


# helper to make fixed-size lists of ObjectVariables (size 3)
def _objvars3() -> List[ObjectVariables]:
    return [ObjectVariables(), ObjectVariables(), ObjectVariables()]


@dataclass
class Trial:
    name: str = ""
    is_close_loop: bool = True
    ramps: List[ObjectVariables] = field(default_factory=_objvars3)
    containers: List[ObjectVariables] = field(default_factory=_objvars3)
    balls: List[ObjectVariables] = field(default_factory=_objvars3)
    give_balls: List[ObjectVariables] = field(default_factory=_objvars3)
    long_obstacles: List[ObjectVariables] = field(default_factory=_objvars3)
    long_containers: List[ObjectVariables] = field(default_factory=_objvars3)
    containers_after: List[ObjectVariables] = field(default_factory=_objvars3)
