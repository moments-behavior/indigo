from __future__ import annotations

from typing import List, Optional
import flatbuffers

# --- generated modules from your FlatBuffers schema ---
from FetchCurr.v1 import (
    ObjectVariables as FBObjectVariables,
    Vec3 as FBVec3,
    Trial as FBTrial,
    Curr as FBCurr,
)
from FetchCurr.v1.ObjectState import ObjectState as FBObjectState
from FetchCurr.v1.ObjectType import ObjectType as FBObjectType

# --- your Python-side structures ---
from trial_structure import (
    ObjectState as PyObjectState,
    Trial as PyTrial,
)

# If your project has dedicated Vec3 / ObjectVariables classes, import them here:
# from trial_structure import Vec3 as PyVec3, ObjectVariables as PyObjectVariables
# If not, the light-weight fallbacks below will work; or just delete them if you have your own.
try:
    from trial_structure import Vec3 as PyVec3  # type: ignore
except Exception:  # pragma: no cover
    from dataclasses import dataclass
    @dataclass
    class PyVec3:
        x: float
        y: float
        z: float

try:
    from trial_structure import ObjectVariables as PyObjectVariables  # type: ignore
except Exception:  # pragma: no cover
    from dataclasses import dataclass
    @dataclass
    class PyObjectVariables:
        state: PyObjectState
        xyz: PyVec3
        rz: float


FB2PY_STATE = {
    FBObjectState.OFFARENA: PyObjectState.OFFARENA,
    FBObjectState.ONARENA: PyObjectState.ONARENA,
    FBObjectState.ONRAMP: PyObjectState.ONRAMP,
    FBObjectState.ONRAMPFAKE: PyObjectState.ONRAMPFAKE,
    FBObjectState.ONCONTAINER: PyObjectState.ONCONTAINER,
}

# For nice errors if the schema grows new state values later:
def _map_state_fb_to_py(state_fb: int) -> PyObjectState:
    try:
        return FB2PY_STATE[state_fb]
    except KeyError:
        raise ValueError(f"Unknown FB ObjectState value: {state_fb}")

# Convenience to coerce FlatBuffers string (bytes) to str
def _fb_str(s: Optional[bytes]) -> str:
    if s is None:
        return ""
    return s.decode("utf-8") if isinstance(s, (bytes, bytearray)) else str(s)

def _empty_group() -> list[Optional[PyObjectVariables]]:
    # exactly three slots, one per robot_id {0,1,2}
    return [None, None, None]

def _insert_into_group(
    groups: dict[str, list[Optional[PyObjectVariables]]],
    fb_type: int,
    robot_id: int,
    item: PyObjectVariables,
) -> None:
    if robot_id < 0 or robot_id > 2:
        raise ValueError(f"robot_id must be 0..2, got {robot_id}")

    key: str
    if fb_type == FBObjectType.Ramp:
        key = "ramps"
    elif fb_type == FBObjectType.Container:
        key = "containers"
    elif fb_type == FBObjectType.LongObstacle:
        key = "long_obstacles"
    elif fb_type == FBObjectType.Ball:
        key = "balls"
    elif fb_type == FBObjectType.GiveBall:
        key = "give_balls"
    else:
        raise ValueError(f"Unknown FB ObjectType value: {fb_type}")

    if groups[key][robot_id] is not None:
        raise ValueError(f"Duplicate {key} for robot_id={robot_id}")
    groups[key][robot_id] = item

def _finalize_group(name: str, vals: list[Optional[PyObjectVariables]]) -> list[PyObjectVariables]:
    if any(v is None for v in vals):
        missing = [i for i, v in enumerate(vals) if v is None]
        raise ValueError(f"Group '{name}' missing entries for robot_id(s): {missing}")
    # type: ignore[return-value]
    return vals  # now guaranteed to be full

def flatbuffer_to_trials(buf: bytes) -> List[PyTrial]:
    """
    Parse bytes for root type `Curr` and return a list of Python `Trial` objects.
    Mirrors the layout produced by your `trials_to_flatbuffer`.
    """
    # Access root
    root = FBCurr.Curr.GetRootAsCurr(buf, 0)

    trials: List[PyTrial] = []
    for i in range(root.TrialsLength()):
        tr_fb = FBTrial.Trial()
        root.Trials(tr_fb, i)

        name = _fb_str(tr_fb.Name())
        # bool fields in FB Python API are returned as bool already
        is_close_loop = bool(tr_fb.IsCloseLoop())

        # Prepare groups (3 per robot)
        groups = {
            "ramps": _empty_group(),
            "containers": _empty_group(),
            "long_obstacles": _empty_group(),
            "balls": _empty_group(),
            "give_balls": _empty_group(),
        }

        # Walk the flat vector<ObjectVariables>
        ov_fb = FBObjectVariables.ObjectVariables()
        for j in range(tr_fb.ObjectsLength()):
            tr_fb.Objects(ov_fb, j)

            fb_type = ov_fb.Type()
            robot_id = ov_fb.RobotId()
            state_py = _map_state_fb_to_py(ov_fb.State())
            rz = float(ov_fb.Rz())

            xyz_fb = ov_fb.Xyz()  # FB struct access
            # Struct getters are typically methods, not attributes
            x = float(xyz_fb.X())
            y = float(xyz_fb.Y())
            z = float(xyz_fb.Z())

            py_item = PyObjectVariables(
                state=state_py,
                xyz=PyVec3(x=x, y=y, z=z),
                rz=rz,
            )
            _insert_into_group(groups, fb_type, robot_id, py_item)

        # Ensure all groups have exactly 3 entries
        ramps = _finalize_group("ramps", groups["ramps"])
        containers = _finalize_group("containers", groups["containers"])
        long_obstacles = _finalize_group("long_obstacles", groups["long_obstacles"])
        balls = _finalize_group("balls", groups["balls"])
        give_balls = _finalize_group("give_balls", groups["give_balls"])

        # Build your Python Trial
        trials.append(
            PyTrial(
                name=name,
                is_close_loop=is_close_loop,
                ramps=ramps,
                containers=containers,
                long_obstacles=long_obstacles,
                balls=balls,
                give_balls=give_balls,
            )
        )

    return trials


# Handy file helpers to match your __main__ usage pattern
def load_trials_from_file(path: str) -> List[PyTrial]:
    with open(path, "rb") as f:
        buf = f.read()
    return flatbuffer_to_trials(buf)


if __name__ == "__main__":
    import os
    # Example: read back the file you wrote in your writer's __main__
    # (adjust the path to match your environment)
    path = os.path.expanduser("~/indigo_data/curriculum/tube_3.bin")
    if os.path.exists(path):
        trials = load_trials_from_file(path)
        print(f"Loaded {len(trials)} trials")
        for t in trials[:1]:
            print("Trial name:", t.name, "| close-loop:", t.is_close_loop)
            print("ramps[0] state:", t.ramps[0].state, "xyz:", t.ramps[0].xyz, "rz:", t.ramps[0].rz)

