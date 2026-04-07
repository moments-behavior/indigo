import numpy as np
import os
from trial_sampler import *
from py_task import trials_to_flatbuffer


def trial_from_ramp_vars(trial_name_idx, task_vars):
    """
    [robot_idx, x, y, angle, ball_drop_height, fake_drop_flag]
    """
    t = Trial(name=str(trial_name_idx), is_close_loop=True)

    which_robot = int(task_vars[0])

    ramp_height = 50
    # ramp
    ramp_xyz = [task_vars[1], task_vars[2], ramp_height]
    t.ramps[which_robot].state = ObjectState.ONARENA
    t.ramps[which_robot].xyz = Vec3(*ramp_xyz)
    t.ramps[which_robot].rz = task_vars[3]

    # ball
    ball_xyz = [0, 0, task_vars[4]]

    t.balls[which_robot].state = ObjectState.ONRAMP
    t.balls[which_robot].xyz = Vec3(*ball_xyz)
    return t


def trial_from_augumented_ramp_vars(trial_name_idx, task_vars):
    """
    [robot_idx, x, y, angle, ball_drop_height, fake_drop_flag]
    """
    if task_vars[5] == 0:
        trial_name = str(trial_name_idx) + "_ct"
    else:
        trial_name = str(trial_name_idx)
    t = Trial(name=trial_name, is_close_loop=True)

    which_robot = int(task_vars[0])

    ramp_height = 50
    # ramp
    ramp_xyz = [task_vars[1], task_vars[2], ramp_height]
    t.ramps[which_robot].state = ObjectState.ONARENA
    t.ramps[which_robot].xyz = Vec3(*ramp_xyz)
    t.ramps[which_robot].rz = task_vars[3]

    # ball
    ball_xyz = [0, 0, task_vars[4]]

    if task_vars[5] == 0:
        t.balls[which_robot].state = ObjectState.ONRAMPFAKE
    else:
        t.balls[which_robot].state = ObjectState.ONRAMP
    t.balls[which_robot].xyz = Vec3(*ball_xyz)
    return t


# load your trials (replace with your actual function / array)
unique_trials = get_ramp_catchtrials()  # shape (6, 5)

warmup_trials = []
warmup_trials.append([0, -88, -531, np.deg2rad(65.3), 55])
warmup_trials.append([2, -88, 531, np.deg2rad(-65.3), 55])

home_dir = os.path.expanduser("~")
curr_folder = home_dir + "/curr/ramp_catchtrials"
os.makedirs(curr_folder, exist_ok=True)

warmup_trials_np = np.asarray(warmup_trials, dtype=float)
all_trials_structured = []
for name_idx, task_vars in enumerate(warmup_trials_np):
    trial_name = "warmup_{}".format(name_idx)
    t = trial_from_ramp_vars(trial_name, task_vars)
    all_trials_structured.append(t)
for name_idx, task_vars in enumerate(unique_trials):
    # task_vars is already: [robot_idx, x, y, angle, ball_height]
    t = trial_from_ramp_vars(name_idx, task_vars)
    all_trials_structured.append(t)
# save for see all trials
buf = trials_to_flatbuffer(all_trials_structured)
filename = "viz_ramp_catchtrials.bin"
file_path = os.path.join(curr_folder, filename)
with open(file_path, "wb") as file:
    file.write(buf)

schedule_idx = []
schedule = []
for i in range(5):
    rng = np.random.default_rng(i)
    order, shuffled = random_shuffle_catch_trials(unique_trials, rng=rng)
    schedule_idx.append(order)
    schedule.append(shuffled)


for which_day, (idx_per_day, trials_per_day) in enumerate(
    zip(schedule_idx, schedule)
):

    all_trials = []
    # add warmup trials: 4 of them, repeat 2 configuration
    if which_day % 2 == 0:
        warmup_order = [0, 1]
    else:
        warmup_order = [1, 0]

    for warmup_idx in warmup_order:
        task_vars = warmup_trials[warmup_idx]
        warmup_trial_name = "warmup_{}".format(warmup_idx)
        t_warmup = trial_from_ramp_vars(warmup_trial_name, task_vars)
        all_trials.append(t_warmup)

    for trial_name_idx, task_vars in zip(idx_per_day, trials_per_day):
        # task_vars is already: [robot_idx, x, y, angle, ball_height]
        t = trial_from_augumented_ramp_vars(trial_name_idx, task_vars)
        all_trials.append(t)

    buf = trials_to_flatbuffer(all_trials)
    filename = "ramp_catchtrial_day{}.bin".format(which_day)
    file_path = os.path.join(curr_folder, filename)
    with open(file_path, "wb") as file:
        file.write(buf)
