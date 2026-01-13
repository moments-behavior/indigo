from py_task import Trial, ObjectState, ObjectVariables, Vec3
import numpy as np
import random


def two_container_task(randomize: bool = False, seed: int | None = None):
    bumblebee_x = [-350, 0, 350]
    grimlock_x = [-350, 0, 350]
    robot_with_ball = [0, 2]
    container_y = {0: -300, 2: 300}
    trials = []
    trial_id = 0
    for robot_idx in robot_with_ball:
        for b_x_value in bumblebee_x:
            for g_x_value in grimlock_x:
                t = Trial(name=str(trial_id), is_close_loop=True)
                t.containers[0].state = ObjectState.ONARENA
                t.containers[0].xyz = Vec3(b_x_value, container_y[0], 60)
                t.containers[0].rz = np.deg2rad(90)

                t.containers[2].state = ObjectState.ONARENA
                t.containers[2].xyz = Vec3(g_x_value, container_y[2], 60)
                t.containers[2].rz = np.deg2rad(-90)

                t.balls[robot_idx].state = ObjectState.ONCONTAINER
                t.balls[robot_idx].xyz = Vec3(0.0, 0.0, 200.0)

                trial_id = trial_id + 1
                trials.append(t)

    if randomize:
        if seed is not None:
            random.seed(seed)
        random.shuffle(trials)

    return trials


def one_ball_task(
    number_of_trials,
    is_easy=False,
    is_close_loop=False,
    randomize: bool = False,
    seed: int | None = None,
):
    ball_grids = [
        [400, -400, 100],
        [400, 0, 100],
        [400, 400, 100],
        [0, -400, 100],
        [0, 0, 100],
        [0, 400, 100],
        [-400, -400, 100],
        [-400, 0, 100],
        [-400, 400, 100],
    ]
    ball_robot = [0, 0, 2, 0, 2, 2, 1, 1, 1]

    if is_easy:
        ball_grids = ball_grids[:6]
        ball_robot = ball_robot[:6]

    # Build base trials
    base_trials = []
    for idx, ball_xyz in enumerate(ball_grids):
        t = Trial(name=str(idx), is_close_loop=is_close_loop)
        which_ball = ball_robot[idx]
        t.balls[which_ball].state = ObjectState.ONARENA
        t.balls[which_ball].xyz = Vec3(*ball_xyz)
        base_trials.append(t)

    n_base = len(base_trials)

    # ---------- NON-RANDOMIZED ----------
    if not randomize:
        reps = (number_of_trials + n_base - 1) // n_base
        return (base_trials * reps)[:number_of_trials]

    # ---------- RANDOMIZED ----------
    if seed is not None:
        random.seed(seed)

    trials = []
    first_block_done = False

    while len(trials) < number_of_trials:
        indices = list(range(n_base))

        if not first_block_done and n_base >= 5:
            # Force first block to always start with [1, 4, ...]
            first_two = [1, 4]
            remaining = [i for i in indices if i not in first_two]
            random.shuffle(remaining)
            ordered_indices = first_two + remaining
            first_block_done = True
        else:
            # Normal randomized block
            random.shuffle(indices)
            ordered_indices = indices

        block = [base_trials[i] for i in ordered_indices]
        trials.extend(block)

    return trials[:number_of_trials]


def one_ball_task_16(
    number_of_trials,
    is_close_loop=False,
    randomize: bool = False,
    seed: int | None = None,
):
    ball_grids = [
        [600, -600, 100],
        [600, -300, 100],
        [600, 300, 100],
        [600, 600, 100],
        [300, -600, 100],
        [300, -300, 100],
        [300, 300, 100],
        [300, 600, 100],
        [-300, -600, 100],
        [-300, -300, 100],
        [-300, 300, 100],
        [-300, 600, 100],
        [-600, -600, 100],
        [-600, -300, 100],
        [-600, 300, 100],
        [-600, 600, 100],
    ]
    ball_robot = [0, 0, 2, 2, 0, 0, 2, 2, 0, 1, 1, 2, 1, 1, 1, 1]

    # Build base trials
    base_trials = []
    for idx, ball_xyz in enumerate(ball_grids):
        t = Trial(name=str(idx), is_close_loop=is_close_loop)
        which_ball = ball_robot[idx]
        t.balls[which_ball].state = ObjectState.ONARENA
        t.balls[which_ball].xyz = Vec3(*ball_xyz)
        base_trials.append(t)

    n_base = len(base_trials)

    # ---------- NON-RANDOMIZED ----------
    if not randomize:
        reps = (number_of_trials + n_base - 1) // n_base
        return (base_trials * reps)[:number_of_trials]

    # ---------- RANDOMIZED ----------
    if seed is not None:
        random.seed(seed)

    trials = []
    first_block_done = False

    while len(trials) < number_of_trials:
        indices = list(range(n_base))

        if not first_block_done and n_base >= 5:
            # Force first block to always start with [1, 4, ...]
            first_two = [1, 2]
            remaining = [i for i in indices if i not in first_two]
            random.shuffle(remaining)
            ordered_indices = first_two + remaining
            first_block_done = True
        else:
            # Normal randomized block
            random.shuffle(indices)
            ordered_indices = indices

        block = [base_trials[i] for i in ordered_indices]
        trials.extend(block)

    return trials[:number_of_trials]


def one_ball_task_optimus_only(
    number_of_trials,
    is_close_loop=False,
    randomize: bool = False,
    seed: int | None = None,
):
    ball_grids = [
        [-300, -600, 100],
        [-300, -300, 100],
        [-300, 300, 100],
        [-300, 600, 100],
        [-600, -600, 100],
        [-600, -300, 100],
        [-600, 300, 100],
        [-600, 600, 100],
    ]
    ball_robot = [1, 1, 1, 1, 1, 1, 1, 1]

    # Build base trials
    base_trials = []
    for idx, ball_xyz in enumerate(ball_grids):
        t = Trial(name=str(idx), is_close_loop=is_close_loop)
        which_ball = ball_robot[idx]
        t.balls[which_ball].state = ObjectState.ONARENA
        t.balls[which_ball].xyz = Vec3(*ball_xyz)
        base_trials.append(t)

    n_base = len(base_trials)

    # ---------- NON-RANDOMIZED ----------
    if not randomize:
        reps = (number_of_trials + n_base - 1) // n_base
        return (base_trials * reps)[:number_of_trials]

    # ---------- RANDOMIZED ----------
    if seed is not None:
        random.seed(seed)

    trials = []
    first_block_done = False

    while len(trials) < number_of_trials:
        indices = list(range(n_base))

        if not first_block_done and n_base >= 5:
            # Force first block to always start with [1, 4, ...]
            first_two = [1, 2]
            remaining = [i for i in indices if i not in first_two]
            random.shuffle(remaining)
            ordered_indices = first_two + remaining
            first_block_done = True
        else:
            # Normal randomized block
            random.shuffle(indices)
            ordered_indices = indices

        block = [base_trials[i] for i in ordered_indices]
        trials.extend(block)

    return trials[:number_of_trials]


def one_ball_task_interleave_open_close(
    number_of_trials,
    is_easy=False,
    randomize: bool = False,
    seed: int | None = None,
):
    ball_grids = [
        [400, -400, 100],
        [400, 0, 100],
        [400, 400, 100],
        [0, -400, 100],
        [0, 0, 100],
        [0, 400, 100],
        [-400, -400, 100],
        [-400, 0, 100],
        [-400, 400, 100],
    ]
    ball_robot = [0, 0, 2, 0, 2, 2, 1, 1, 1]

    if is_easy:
        ball_grids = ball_grids[:6]
        ball_robot = ball_robot[:6]

    rng = random.Random(seed)

    # Build per-grid trial pairs: {idx: {"OL": trial, "CL": trial}}
    per_grid = {}
    for idx, ball_xyz in enumerate(ball_grids):
        which_ball = ball_robot[idx]

        t_ol = Trial(name=f"{idx}_OL", is_close_loop=False)
        t_ol.balls[which_ball].state = ObjectState.ONARENA
        t_ol.balls[which_ball].xyz = Vec3(*ball_xyz)

        t_cl = Trial(name=f"{idx}_CL", is_close_loop=True)
        t_cl.balls[which_ball].state = ObjectState.ONARENA
        t_cl.balls[which_ball].xyz = Vec3(*ball_xyz)

        per_grid[idx] = {"OL": t_ol, "CL": t_cl}

    n_grids = len(per_grid)  # 9 (or 6 if easy)
    n_base = 2 * n_grids  # 18 (or 12 if easy)

    # ---------- NON-RANDOMIZED ----------
    if not randomize:
        base_trials = []
        for i in range(n_grids):
            base_trials.extend([per_grid[i]["OL"], per_grid[i]["CL"]])
        reps = (number_of_trials + n_base - 1) // n_base
        return (base_trials * reps)[:number_of_trials]

    # ---------- RANDOMIZED (18-trial blocks) ----------
    trials = []
    first_block_done = False

    while len(trials) < number_of_trials:
        # start with full set of 18 (or 12) trials
        remaining = []
        for i in range(n_grids):
            remaining.extend([per_grid[i]["OL"], per_grid[i]["CL"]])

        if not first_block_done and n_grids >= 5:
            # Force first two trials to be grid 1 then grid 4,
            # but mode for each is randomly OL or CL.
            mode1 = rng.choice(["OL", "CL"])
            mode4 = rng.choice(["OL", "CL"])
            first_two = [per_grid[1][mode1], per_grid[4][mode4]]

            # Remove those two exact trial objects from remaining
            remaining.remove(first_two[0])
            remaining.remove(first_two[1])

            rng.shuffle(remaining)
            block = first_two + remaining
            first_block_done = True
        else:
            rng.shuffle(remaining)
            block = remaining

        trials.extend(block)

    return trials[:number_of_trials]


def single_ramp_first_day(
    number_of_trials,
    is_close_loop=True,
    randomize: bool = False,
    seed: int | None = None,
):
    robot_idx = [0] * 15 + [2] * 15 + [0] * 15 + [2] * 15
    ball_height0 = [10, 10, 10, 35, 35, 35, 10, 10, 10, 65, 65, 65, 10, 35, 65]
    name0 = np.asarray([0, 0, 0, 1, 1, 1, 0, 0, 0, 2, 2, 2, 0, 1, 2])
    ball_height1 = [35, 35, 35, 65, 65, 65, 35, 35, 35, 85, 85, 85, 35, 65, 85]
    name1 = np.asarray([1, 1, 1, 2, 2, 2, 1, 1, 1, 3, 3, 3, 1, 2, 3])

    name0_mirror = name0 + 4
    name1_mirror = name1 + 4

    ball_height = ball_height0 + ball_height0 + ball_height1 + ball_height1
    ball_height = np.asarray(ball_height)
    ball_height = ball_height[:, np.newaxis]
    ramp_left = [-88, -531, 50.0, np.deg2rad(65.3)]  # x, y, z, rz
    ramp_right = [-88, 531, 50.0, np.deg2rad(-65.3)]
    ramp = ramp_left * 15 + ramp_right * 15 + ramp_left * 15 + ramp_right * 15
    ramp = np.asarray(ramp)
    ramp = ramp.reshape([-1, 4])
    names = np.concatenate((name0, name0_mirror, name1, name1_mirror))

    # Build base trials
    base_trials = []
    for idx, task_varialbes in enumerate(ramp):
        t = Trial(name=str(names[idx]), is_close_loop=is_close_loop)
        which_robot = robot_idx[idx]

        ramp_xyz = [ramp[idx, 0], ramp[idx, 1], ramp[idx, 2]]
        t.ramps[which_robot].state = ObjectState.ONARENA
        t.ramps[which_robot].xyz = Vec3(*ramp_xyz)
        t.ramps[which_robot].rz = ramp[idx, 3]

        ball_xyz = [0, 0, ball_height[idx]]
        t.balls[which_robot].state = ObjectState.ONRAMP
        t.balls[which_robot].xyz = Vec3(*ball_xyz)
        base_trials.append(t)

    n_base = len(base_trials)

    # ---------- NON-RANDOMIZED ----------
    if not randomize:
        reps = (number_of_trials + n_base - 1) // n_base
        return (base_trials * reps)[:number_of_trials]

    # ---------- RANDOMIZED ----------
    if seed is not None:
        random.seed(seed)

    trials = []
    first_block_done = False

    while len(trials) < number_of_trials:
        indices = list(range(n_base))

        if not first_block_done and n_base >= 5:
            # Force first block to always start with [1, 4, ...]
            first_two = [1, 2]
            remaining = [i for i in indices if i not in first_two]
            random.shuffle(remaining)
            ordered_indices = first_two + remaining
            first_block_done = True
        else:
            # Normal randomized block
            random.shuffle(indices)
            ordered_indices = indices

        block = [base_trials[i] for i in ordered_indices]
        trials.extend(block)

    return trials[:number_of_trials]


def single_ramp_3_repeats(
    is_close_loop=True,
    randomize: bool = False,
    seed: int | None = None,
):
    unique_trials = []
    unique_trials.append([2, -500, 600, -60, 65])
    unique_trials.append([2, -500, 600, -60, 110])
    unique_trials.append([0, -500, -600, 60, 65])
    unique_trials.append([0, -500, -600, 60, 110])
    unique_trials.append([2, -400, 600, -89, 50])
    unique_trials.append([2, -400, 600, -89, 85])
    unique_trials.append([0, -400, -600, 89, 50])
    unique_trials.append([0, -400, -600, 89, 85])
    unique_trials.append([2, -88, 531, -65.3, 65])
    unique_trials.append([2, -88, 531, -65.3, 85])
    unique_trials.append([0, -88, -531, 65.3, 65])
    unique_trials.append([0, -88, -531, 65.3, 85])
    unique_trials.append([1, -600, 0, 25, 55])
    unique_trials.append([1, -600, 0, 25, 90])
    unique_trials.append([1, -600, 0, -25, 55])
    unique_trials.append([1, -600, 0, -25, 90])
    unique_trials.append([2, 400, 600, -120, 60])
    unique_trials.append([2, 400, 600, -120, 95])
    unique_trials.append([0, 400, -600, 120, 60])
    unique_trials.append([0, 400, -600, 120, 95])
    np.random.shuffle(unique_trials)

    unique_trials = np.asarray(unique_trials)
    unique_trials[:, 4] = np.deg2rad(unique_trials[:, 4])

    names = list(range[len(unique_trials)])

    # Build base trials
    base_trials = []
    for idx, task_varialbes in enumerate(unique_trials):
        t = Trial(name=str(names[idx]), is_close_loop=is_close_loop)
        which_robot = task_varialbes[0]

        ramp_xyz = [task_varialbes[1], task_varialbes[2], 50.0]
        t.ramps[which_robot].state = ObjectState.ONARENA
        t.ramps[which_robot].xyz = Vec3(*ramp_xyz)
        t.ramps[which_robot].rz = task_varialbes[idx, 3]

        ball_xyz = [0, 0, task_varialbes[4]]
        t.balls[which_robot].state = ObjectState.ONRAMP
        t.balls[which_robot].xyz = Vec3(*ball_xyz)
        base_trials.append(t)

    n_base = len(base_trials)

    return
