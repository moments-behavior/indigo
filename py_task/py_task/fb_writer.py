from __future__ import annotations

from typing import List
import flatbuffers

# --- generated modules from your FlatBuffers schema ---
from .FetchCurr.v1 import (
    ObjectVariables as FBObjectVariables,
    Vec3 as FBVec3,
    Trial as FBTrial,
    Curr as FBCurr,
)
from .FetchCurr.v1.ObjectState import ObjectState as FBObjectState
from .FetchCurr.v1.ObjectType import ObjectType as FBObjectType

from .trial_structure import (
    ObjectState as PyObjectState,
    Trial,
)

PY2FB_STATE = {
    PyObjectState.OFFARENA: FBObjectState.OFFARENA,
    PyObjectState.ONARENA: FBObjectState.ONARENA,
    PyObjectState.ONRAMP: FBObjectState.ONRAMP,
    PyObjectState.ONRAMPFAKE: FBObjectState.ONRAMPFAKE,
    PyObjectState.ONCONTAINER: FBObjectState.ONCONTAINER,
    PyObjectState.ONLONGCONTAIER: FBObjectState.ONLONGCONTAINER,
    PyObjectState.ONCONTAINERFAKE: FBObjectState.ONCONTAINERFAKE,
}


def _ensure_len3(name: str, seq) -> None:
    if len(seq) != 3:
        raise ValueError(
            f"{name} must have length 3 (one per robot); got {len(seq)}"
        )


def _write_objectvariables(
    b: flatbuffers.Builder,
    *,
    obj_type: int,  # FBObjectType.*
    robot_id: int,  # 0..2 (ubyte)
    state_fb: int,  # FBObjectState.*
    x: float,
    y: float,
    z: float,
    rz: float,  # radians
) -> int:
    # Struct (Vec3) must be created before ending the table
    xyz = FBVec3.CreateVec3(b, x, y, z)

    FBObjectVariables.ObjectVariablesStart(b)
    FBObjectVariables.ObjectVariablesAddXyz(b, xyz)
    FBObjectVariables.ObjectVariablesAddType(b, obj_type)
    FBObjectVariables.ObjectVariablesAddRobotId(b, robot_id)
    FBObjectVariables.ObjectVariablesAddState(b, state_fb)
    FBObjectVariables.ObjectVariablesAddRz(b, rz)
    return FBObjectVariables.ObjectVariablesEnd(b)


def _objects_to_offsets_for_group(
    b: flatbuffers.Builder,
    group_list,  # list[ObjectVariables] (your Python dataclass)
    fb_type: int,  # FBObjectType.*
) -> list[int]:
    offsets: list[int] = []
    for robot_id, ov in enumerate(group_list):
        offsets.append(
            _write_objectvariables(
                b,
                obj_type=fb_type,
                robot_id=robot_id,  # index → robot_id
                state_fb=PY2FB_STATE[ov.state],  # Python enum → FB enum
                x=ov.xyz.x,
                y=ov.xyz.y,
                z=ov.xyz.z,
                rz=ov.rz,  # already radians
            )
        )
    return offsets


def trials_to_flatbuffer(trials: List[Trial]) -> bytes:
    """
    Build a FlatBuffer for root type `Curr` from a list of your Python `Trial` dataclasses.

    - Each Trial's (ramps, containers, long_obstacles, long_containers, balls, give_balls) must have length 3.
    - `robot_id` is set from position (0,1,2) in each group.
    - Result is bytes suitable for writing to a .bin file or sending over the wire.
    """
    b = flatbuffers.Builder(initialSize=4096)
    trial_offsets: list[int] = []

    for tr in trials:
        # Enforce exactly 3 per group (one per robot)
        _ensure_len3("ramps", tr.ramps)
        _ensure_len3("containers", tr.containers)
        _ensure_len3("long_obstacles", tr.long_obstacles)
        _ensure_len3("long_containers", tr.long_containers)
        _ensure_len3("balls", tr.balls)
        _ensure_len3("give_balls", tr.give_balls)
        _ensure_len3("containers_after", tr.containers_after)

        # Name
        name_off = b.CreateString(tr.name)

        # Flatten all 5 groups into one objects vector
        obj_offsets: list[int] = []
        obj_offsets += _objects_to_offsets_for_group(
            b, tr.ramps, FBObjectType.Ramp
        )
        obj_offsets += _objects_to_offsets_for_group(
            b, tr.containers, FBObjectType.Container
        )
        obj_offsets += _objects_to_offsets_for_group(
            b, tr.long_obstacles, FBObjectType.LongObstacle
        )
        obj_offsets += _objects_to_offsets_for_group(
            b, tr.long_containers, FBObjectType.LongContainer
        )
        obj_offsets += _objects_to_offsets_for_group(
            b, tr.balls, FBObjectType.Ball
        )
        obj_offsets += _objects_to_offsets_for_group(
            b, tr.give_balls, FBObjectType.GiveBall
        )
        obj_offsets += _objects_to_offsets_for_group(
            b, tr.containers_after, FBObjectType.ContainerAfter
        )

        # Build vector<ObjectVariables> (write in reverse)
        FBTrial.TrialStartObjectsVector(b, len(obj_offsets))
        for off in reversed(obj_offsets):
            b.PrependUOffsetTRelative(off)
        objects_vec = b.EndVector()  # no numElems (new API)

        # Trial table
        FBTrial.TrialStart(b)
        FBTrial.TrialAddName(b, name_off)
        FBTrial.TrialAddIsCloseLoop(b, tr.is_close_loop)
        FBTrial.TrialAddObjects(b, objects_vec)
        trial_off = FBTrial.TrialEnd(b)
        trial_offsets.append(trial_off)

    # Curr.trials vector
    FBCurr.CurrStartTrialsVector(b, len(trial_offsets))
    for off in reversed(trial_offsets):
        b.PrependUOffsetTRelative(off)
    trials_vec = b.EndVector()  # no numElems (new API)

    # Curr root
    FBCurr.CurrStart(b)
    FBCurr.CurrAddTrials(b, trials_vec)
    curr_off = FBCurr.CurrEnd(b)

    b.Finish(curr_off)
    return bytes(b.Output())


if __name__ == "__main__":
    from datetime import datetime
    from trial_sampler import two_container_task
    import os

    # trials = two_container_task(randomize=True, seed=42)
    # trials = two_container_task(randomize=True, seed=38)
    trials = two_container_task(randomize=True, seed=22)
    buf = trials_to_flatbuffer(trials)

    now = datetime.now()
    filename = now.strftime("%Y_%m_%d")
    file_path = os.path.expanduser(
        "~/indigo_data/curriculum/{}.bin".format(filename)
    )
    print(file_path)
    with open(file_path, "wb") as file:
        file.write(buf)
