import numpy as np
import os
from trial_sampler import *
from py_task import trials_to_flatbuffer


def trial_from_ramp_obs_vars(trial_name_idx, task_vars):
    t = Trial(name=str(trial_name_idx), is_close_loop=True)
    which_robot = int(task_vars[0])

    # ramp
    ramp_height = 50
    ramp_xyz = [task_vars[1], task_vars[2], ramp_height]
    t.ramps[which_robot].state = ObjectState.ONARENA
    t.ramps[which_robot].xyz = Vec3(*ramp_xyz)
    t.ramps[which_robot].rz = task_vars[3]

    # ball
    ball_xyz = [0, 0, task_vars[4]]
    t.balls[which_robot].state = ObjectState.ONRAMP
    t.balls[which_robot].xyz = Vec3(*ball_xyz)

    # obstacle
    obs_height = 50
    obs_xyz = [task_vars[5], task_vars[6], obs_height]
    t.containers[0].state = ObjectState.ONARENA
    t.containers[0].xyz = Vec3(*obs_xyz)
    t.containers[0].rz = task_vars[7]
    return t


def pick_warmups_for_day(
    first_trial_row, warmup_trials, day_idx, start_robot=0
):
    """
    Returns two warmup trials matching first_trial_row[5:8].

    The first warmup alternates robot by day:
        day 0 -> start_robot
        day 1 -> other robot
        day 2 -> start_robot
        ...

    Returns:
        warmups: list of two warmup rows (ordered)
        indices: list of corresponding indices in warmup_trials
    """

    warmup_trials = np.asarray(warmup_trials, dtype=float)
    desired_tail = np.asarray(first_trial_row[5:8], dtype=float)

    # Find all warmups that match tail
    matching = []
    for idx, w in enumerate(warmup_trials):
        if np.array_equal(w[5:8], desired_tail):
            matching.append((idx, w))

    if len(matching) != 2:
        raise ValueError(
            f"Expected 2 warmups with tail {desired_tail.tolist()}, "
            f"found {len(matching)}"
        )

    # Determine which robot starts today
    if day_idx % 2 == 0:
        first_robot = start_robot
    else:
        first_robot = 2 if start_robot == 0 else 0

    # Order them
    if int(matching[0][1][0]) == first_robot:
        ordered = matching
    else:
        ordered = matching[::-1]

    warmups = [ordered[0][1], ordered[1][1]]
    indices = [ordered[0][0], ordered[1][0]]

    return warmups, indices


ramp_obs, warmup_trials = get_obstacle_unique_trials()
schedule_idx = []
schedule = []
for i in range(5):
    order, shuffled = random_order_obstacle_trials(ramp_obs, tol=1.0, seed=i)
    # print(i)
    # print("Order:", order)
    # print("Collide flags in order:", shuffled[:, 8].astype(int))
    # print("robot_idx:", shuffled[:, 0].astype(int))
    # print("obs_x:", shuffled[:, 5].astype(int))
    schedule_idx.append(order)
    schedule.append(shuffled)


home_dir = os.path.expanduser("~")
curr_folder = home_dir + "/curr/obs_curr"
os.makedirs(curr_folder, exist_ok=True)


all_trials_structured = []
for name_idx, task_vars in enumerate(warmup_trials):
    trial_name = "warmup_{}".format(name_idx)
    t = trial_from_ramp_obs_vars(trial_name, task_vars)
    all_trials_structured.append(t)

for name_idx, task_vars in enumerate(ramp_obs):
    t = trial_from_ramp_obs_vars(name_idx, task_vars)
    all_trials_structured.append(t)

# save for see all trials
buf = trials_to_flatbuffer(all_trials_structured)
filename = "viz_obs_curr.bin"
file_path = os.path.join(curr_folder, filename)
with open(file_path, "wb") as file:
    file.write(buf)


repeats = 3
for which_day, (idx_per_day, trials_per_day) in enumerate(
    zip(schedule_idx, schedule)
):
    blocks = []
    warmups, warmup_indices = pick_warmups_for_day(
        first_trial_row=trials_per_day[0],
        warmup_trials=warmup_trials,
        day_idx=0,
        start_robot=0,
    )

    for warmup, warmup_idx in zip(warmups, warmup_indices):
        warmup_trial_name = "warmup_{}".format(warmup_idx)
        t_warmup = trial_from_ramp_obs_vars(warmup_trial_name, warmup)
        blocks.append(t_warmup)

    base_trials = []
    for trial_name_idx, task_vars in zip(idx_per_day, trials_per_day):
        t = trial_from_ramp_obs_vars(trial_name_idx, task_vars)
        base_trials.append(t)
    for tr in base_trials:
        for _ in range(repeats):
            blocks.append(deepcopy(tr))

    buf = trials_to_flatbuffer(blocks)
    filename = "obs_curr_day{}.bin".format(which_day)
    file_path = os.path.join(curr_folder, filename)
    with open(file_path, "wb") as file:
        file.write(buf)
