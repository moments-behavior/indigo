# fb_loader.py
from __future__ import annotations

from typing import List, Optional
import flatbuffers

# --- generated modules from your FlatBuffers schema ---
from .FetchCurr.v1 import (
    ObjectVariables as FBObjectVariables,
    Vec3 as FBVec3,  # not used directly, but kept for clarity
    Trial as FBTrial,
    Curr as FBCurr,
)
from .FetchCurr.v1.ObjectState import ObjectState as FBObjectState
from .FetchCurr.v1.ObjectType import ObjectType as FBObjectType

# --- your Python-side structures (as you shared) ---
from .trial_structure import (
    ObjectState as PyObjectState,
    Vec3 as PyVec3,
    ObjectVariables as PyObjectVariables,
    Trial as PyTrial,
)

# ------------------------
# Enum mappings
# ------------------------
FB2PY_STATE = {
    FBObjectState.OFFARENA: PyObjectState.OFFARENA,
    FBObjectState.ONARENA: PyObjectState.ONARENA,
    FBObjectState.ONRAMP: PyObjectState.ONRAMP,
    FBObjectState.ONRAMPFAKE: PyObjectState.ONRAMPFAKE,
    FBObjectState.ONCONTAINER: PyObjectState.ONCONTAINER,
    FBObjectState.ONLONGCONTAINER: PyObjectState.ONLONGCONTAIER,
    FBObjectState.ONCONTAINERFAKE: PyObjectState.ONCONTAINERFAKE,
}


def _map_state_fb_to_py(state_fb: int) -> PyObjectState:
    try:
        return FB2PY_STATE[state_fb]
    except KeyError:
        raise ValueError(f"Unknown FB ObjectState value: {state_fb}")


# ------------------------
# FlatBuffers Python API shims (handle 1-arg vs 2-arg accessors)
# ------------------------
def _trial_at(root: FBCurr.Curr, i: int) -> FBTrial.Trial:
    """
    Return FBTrial at index i for either API style:
      - root.Trials(i)              # newer "return" API
      - root.Trials(trial_obj, i)   # older "fill" API
    """
    try:
        # New-style accessor (flatc newer Python emitter)
        return root.Trials(i)  # type: ignore[return-value]
    except TypeError:
        # Old-style accessor (flatc older Python emitter)
        tr_fb = FBTrial.Trial()
        root.Trials(tr_fb, i)  # type: ignore[arg-type]
        return tr_fb


def _object_at(
    tr_fb: FBTrial.Trial, j: int
) -> FBObjectVariables.ObjectVariables:
    """
    Return FBObjectVariables at index j for either API style:
      - tr_fb.Objects(obj, j)
      - tr_fb.Objects(j)
    """
    try:
        ov_fb = FBObjectVariables.ObjectVariables()
        tr_fb.Objects(ov_fb, j)  # type: ignore[arg-type]
        return ov_fb
    except TypeError:
        return tr_fb.Objects(j)  # type: ignore[return-value]


def _fb_str(s: Optional[bytes]) -> str:
    if s is None:
        return ""
    return s.decode("utf-8") if isinstance(s, (bytes, bytearray)) else str(s)


# ------------------------
# Group assembly helpers
# ------------------------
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

    if fb_type == FBObjectType.Ramp:
        key = "ramps"
    elif fb_type == FBObjectType.Container:
        key = "containers"
    elif fb_type == FBObjectType.LongObstacle:
        key = "long_obstacles"
    elif fb_type == FBObjectType.LongContainer:
        key = "long_containers"
    elif fb_type == FBObjectType.Ball:
        key = "balls"
    elif fb_type == FBObjectType.GiveBall:
        key = "give_balls"
    elif fb_type == FBObjectType.ContainerAfter:
        key = "containers_after"
    else:
        raise ValueError(f"Unknown FB ObjectType value: {fb_type}")

    if groups[key][robot_id] is not None:
        raise ValueError(f"Duplicate {key} for robot_id={robot_id}")
    groups[key][robot_id] = item


# def _finalize_group(
#     name: str, vals: list[Optional[PyObjectVariables]]
# ) -> list[PyObjectVariables]:
#     missing = [i for i, v in enumerate(vals) if v is None]
#     if missing:
#         raise ValueError(
#             f"Group '{name}' missing entries for robot_id(s): {missing}"
#         )
#     # mypy: guaranteed non-None here
#     return [v for v in vals]  # type: ignore[return-value]


def _finalize_group(
    name: str,
    vals: list[Optional[PyObjectVariables]],
    *,
    default_state: PyObjectState = PyObjectState.OFFARENA,
) -> list[PyObjectVariables]:
    """
    Ensure the group has 3 entries (robot_id 0..2).
    If any are missing, fill with OFFARENA at (0,0,0), rz=0.0.
    """
    out: list[PyObjectVariables] = []
    missing: list[int] = []
    for idx, v in enumerate(vals):
        if v is None:
            missing.append(idx)
            out.append(
                PyObjectVariables(
                    state=default_state,
                    xyz=PyVec3(x=0.0, y=0.0, z=0.0),
                    rz=0.0,
                )
            )
        else:
            out.append(v)

    # optional: warn instead of raising
    if missing:
        # replace with your logger if you have one
        print(
            f"[fb_loader] Filled '{name}' missing robot_id(s): {missing} with OFFARENA"
        )
    return out


# ------------------------
# Public API
# ------------------------
def flatbuffer_to_trials(buf: bytes) -> List[PyTrial]:
    """
    Parse bytes for root type `Curr` and return a list of Python `Trial` objects.
    Mirrors the layout produced by the writer in your prompt.
    """
    root = FBCurr.Curr.GetRootAsCurr(buf, 0)
    trials: List[PyTrial] = []

    for i in range(root.TrialsLength()):
        tr_fb = _trial_at(root, i)

        name = _fb_str(tr_fb.Name())
        is_close_loop = bool(tr_fb.IsCloseLoop())

        groups = {
            "ramps": _empty_group(),
            "containers": _empty_group(),
            "long_obstacles": _empty_group(),
            "long_containers": _empty_group(),
            "balls": _empty_group(),
            "give_balls": _empty_group(),
            "containers_after": _empty_group(),
        }

        for j in range(tr_fb.ObjectsLength()):
            ov_fb = _object_at(tr_fb, j)

            fb_type = ov_fb.Type()
            robot_id = ov_fb.RobotId()
            state_py = _map_state_fb_to_py(ov_fb.State())
            rz = float(ov_fb.Rz())

            # Vec3 is a struct; accessors are methods (X(), Y(), Z())
            xyz_fb = ov_fb.Xyz()
            x = float(xyz_fb.X())
            y = float(xyz_fb.Y())
            z = float(xyz_fb.Z())

            py_item = PyObjectVariables(
                state=state_py,
                xyz=PyVec3(x=x, y=y, z=z),
                rz=rz,
            )
            _insert_into_group(groups, fb_type, robot_id, py_item)

        ramps = _finalize_group("ramps", groups["ramps"])
        containers = _finalize_group("containers", groups["containers"])
        long_obstacles = _finalize_group(
            "long_obstacles", groups["long_obstacles"]
        )
        long_containers = _finalize_group(
            "long_containers", groups["long_containers"]
        )
        balls = _finalize_group("balls", groups["balls"])
        give_balls = _finalize_group("give_balls", groups["give_balls"])
        containers_after = _finalize_group(
            "containers_after", groups["containers_after"]
        )

        trials.append(
            PyTrial(
                name=name,
                is_close_loop=is_close_loop,
                ramps=ramps,
                containers=containers,
                long_obstacles=long_obstacles,
                long_containers=long_containers,
                balls=balls,
                give_balls=give_balls,
                containers_after=containers_after,
            )
        )

    return trials


def load_trials_from_file(path: str) -> List[PyTrial]:
    with open(path, "rb") as f:
        buf = f.read()
    return flatbuffer_to_trials(buf)


# ------------------------
# Optional quick CLI test
# ------------------------
if __name__ == "__main__":
    import os
    import sys

    path = (
        sys.argv[1]
        if len(sys.argv) > 1
        else os.path.expanduser("~/indigo_data/curriculum/tube_3.bin")
    )
    print(f"Reading: {path}")
    trials = load_trials_from_file(path)
    print(f"Loaded {len(trials)} trial(s).")
    if trials:
        t0 = trials[0]
        print(
            "Trial[0] -> name:", t0.name, "| is_close_loop:", t0.is_close_loop
        )
        print("  ramps[0]:", t0.ramps[0])
        print("  containers[0]:", t0.containers[0])
