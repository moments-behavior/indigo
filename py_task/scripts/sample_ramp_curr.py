from trial_sampler import *
from collections import defaultdict
from py_task import trials_to_flatbuffer
import os


def trial_from_ramp_vars(trial_name_idx, task_vars):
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


# load your trials (replace with your actual function / array)
unique_trials = get_ramp_unique_trials()  # shape (N, 5)

# set parameters
num_days = 8  # e.g. for 36 trials balanced over 9 days, 32 trials over 8 days
per_day = 20
seed = 123  # reproducible tie-breaking
repeats = 3


schedule_idx, schedule, counts = balanced_sampler_equal_low_high(
    unique_trials,
    num_days,
    per_day=per_day,
    low_height=55,
    high_height=90,
    seed=seed,
)

# idx -> indices per day, schedule -> parameters per day
print("schedule_idx shape:", schedule_idx.shape)
print("counts per trial:", counts)

# 1) Which day each trial was first shown (0-based days)
# ---- compute first-seen day ----
n_trials = unique_trials.shape[0]
first_seen_day = np.full(n_trials, -1, dtype=int)

for d in range(num_days):
    for i in schedule_idx[d]:
        if first_seen_day[i] == -1:
            first_seen_day[i] = d

print("First seen day per trial (0-based):")
print(first_seen_day)

for d in range(num_days):
    heights = schedule[d, :, 4]
    n_low = np.sum(heights == 55)
    n_high = np.sum(heights == 90)
    print(f"Day {d+1}: low={n_low}, high={n_high}")


curr_folder = "/home/user/indigo_data/curriculum/ramp_curr"
os.makedirs(curr_folder, exist_ok=True)

for which_day, (idx_per_day, trials_per_day) in enumerate(
    zip(schedule_idx, schedule)
):

    base_trials = []
    for trial_name_idx, task_vars in zip(idx_per_day, trials_per_day):
        # task_vars is already: [robot_idx, x, y, angle, ball_height]
        t = trial_from_ramp_vars(trial_name_idx, task_vars)
        base_trials.append(t)

    blocks = []

    # add warmup trials: 4 of them, repeat 2 configuration
    warmup_trials = []
    warmup_trials.append([0, -88, -531, np.deg2rad(65.3), 55])
    warmup_trials.append([2, -88, 531, np.deg2rad(-65.3), 55])

    rng = np.random.default_rng(seed + which_day)

    warmup_indices = np.arange(len(warmup_trials))
    rng.shuffle(warmup_indices)

    for warmup_idx in warmup_indices:
        task_vars = warmup_trials[warmup_idx]
        warmup_trial_name = "warmup_{}".format(warmup_idx)
        t_warmup = trial_from_ramp_vars(warmup_trial_name, task_vars)
        blocks.append(t_warmup)

    for tr in base_trials:
        for _ in range(repeats):
            blocks.append(deepcopy(tr))

    buf = trials_to_flatbuffer(blocks)
    filename = "ramp_curr_day{}.bin".format(which_day)
    file_path = os.path.join(curr_folder, filename)
    with open(file_path, "wb") as file:
        file.write(buf)
