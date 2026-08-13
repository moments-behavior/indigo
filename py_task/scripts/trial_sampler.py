from py_task import Trial, ObjectState, ObjectVariables, Vec3
import numpy as np
import random
from copy import deepcopy
from collections import defaultdict


def container_swap_task(randomize: bool = False, seed: int | None = None):
    """6 unique trials for the container-swap experiment.

    Containers always start at:
      - container[0]: (0, -380, 60), rz = +90°
      - container[2]: (0,  380, 60), rz = -90°

    4 swap trials: one robot grabs the real ball, the other mimes
    (ONCONTAINERFAKE). After the ball trigger, both containers move to new x
    positions (±380), preserving y. Both ball-position × swap-direction
    combinations are covered:
      - ball@0, c0 -> x=+380, c2 -> x=-380
      - ball@0, c0 -> x=-380, c2 -> x=+380
      - ball@2, c0 -> x=+380, c2 -> x=-380
      - ball@2, c0 -> x=-380, c2 -> x=+380

    2 no-swap trials: ball on robot 0 or robot 2, containers stay in place
    (containers_after left OFFARENA -> state machine skips the reposition).
    """
    start_xyz = {0: (0, -380, 50), 2: (0, 380, 50)}
    # Container yaw rotated so the gripper approach lands on the
    # non-rat-blocking perpendicular side for each robot. Robot 0 rotates
    # the opposite direction from robot 2 because they sit on opposite
    # sides of the arena.
    container_rz = {0: np.deg2rad(0), 2: np.deg2rad(0)}

    def _set_containers(t: Trial) -> None:
        for r in (0, 2):
            t.containers[r].state = ObjectState.ONARENA
            t.containers[r].xyz = Vec3(*start_xyz[r])
            t.containers[r].rz = container_rz[r]

    def _set_balls(t: Trial, ball_robot: int) -> None:
        fake_robot = 2 if ball_robot == 0 else 0
        t.balls[ball_robot].state = ObjectState.ONCONTAINER
        t.balls[ball_robot].xyz = Vec3(0.0, 0.0, 250.0)
        t.balls[ball_robot].rz = container_rz[ball_robot]
        t.balls[fake_robot].state = ObjectState.ONCONTAINERFAKE
        t.balls[fake_robot].xyz = Vec3(0.0, 0.0, 250.0)
        t.balls[fake_robot].rz = container_rz[fake_robot]

    trials: list[Trial] = []
    trial_id = 0

    # 4 swap trials
    for ball_robot in (0, 2):
        for c0_new_x, c2_new_x in ((380, -380), (-380, 380)):
            t = Trial(name=f"swap_{trial_id}", is_close_loop=True)
            _set_containers(t)
            _set_balls(t, ball_robot)

            t.containers_after[0].state = ObjectState.ONARENA
            t.containers_after[0].xyz = Vec3(c0_new_x, -380, 50)
            t.containers_after[0].rz = container_rz[0]

            t.containers_after[2].state = ObjectState.ONARENA
            t.containers_after[2].xyz = Vec3(c2_new_x, 380, 50)
            t.containers_after[2].rz = container_rz[2]

            trials.append(t)
            trial_id += 1

    # 2 no-swap trials
    for ball_robot in (0, 2):
        t = Trial(name=f"noswap_{trial_id}", is_close_loop=True)
        _set_containers(t)
        _set_balls(t, ball_robot)
        # containers_after left at OFFARENA defaults -> no reposition
        trials.append(t)
        trial_id += 1

    if randomize:
        if seed is not None:
            random.seed(seed)
        random.shuffle(trials)

    return trials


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
                t.containers[0].xyz = Vec3(b_x_value, container_y[0], 50)
                t.containers[0].rz = np.deg2rad(90)

                t.containers[2].state = ObjectState.ONARENA
                t.containers[2].xyz = Vec3(g_x_value, container_y[2], 50)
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


def one_ball_task_4(
    number_of_trials,
    is_close_loop=False,
    randomize: bool = False,
    seed: int | None = None,
):
    ball_grids = [
        [0, 600, 100],
        [0, -600, 100],
        [-600, 600, 100],
        [600, 600, 100],
    ]
    ball_robot = [0, 0, 2, 2]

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

        if not first_block_done:
            # Force first block to always start with [0, 1, ...]
            first_two = [0, 1]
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


def one_ball_task4_interleave(
    number_of_trials,
    randomize: bool = False,
    seed: int | None = None,
):
    ball_grids = [
        [0, 600, 100],
        [0, -600, 100],
        [-600, 600, 100],
        [-600, -600, 100],
    ]
    ball_robot = [0, 2, 0, 2]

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

    n_grids = len(per_grid)  # 4
    n_base = 2 * n_grids  # 8

    # ---------- NON-RANDOMIZED ----------
    if not randomize:
        base_trials = []
        for i in range(n_grids):
            base_trials.extend([per_grid[i]["OL"], per_grid[i]["CL"]])
        reps = (number_of_trials + n_base - 1) // n_base
        return (base_trials * reps)[:number_of_trials]

    # ---------- RANDOMIZED (8-trial blocks) ----------
    trials = []
    first_block_done = False

    while len(trials) < number_of_trials:
        # start with full set of 8 trials
        remaining = []
        for i in range(n_grids):
            remaining.extend([per_grid[i]["OL"], per_grid[i]["CL"]])

        if not first_block_done:
            # Force first two trials to be grid 0 then grid 1,
            # but mode for each is randomly OL or CL.
            mode1 = rng.choice(["OL", "CL"])
            mode4 = rng.choice(["OL", "CL"])
            first_two = [per_grid[0][mode1], per_grid[1][mode4]]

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
    is_close_loop=True,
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
    return base_trials


def get_ramp_unique_trials():
    """
    [robot_idx, x, y, angle, ball_drop_height]
    """
    unique_trials = []
    unique_trials.append([2, 0, 700, -60, 55])
    unique_trials.append([0, 0, -700, 60, 55])
    unique_trials.append([2, 0, 700, -60, 90])
    unique_trials.append([0, 0, -700, 60, 90])

    unique_trials.append([2, -400, 700, -60, 55])
    unique_trials.append([0, -400, -700, 60, 55])
    unique_trials.append([2, -400, 700, -60, 90])
    unique_trials.append([0, -400, -700, 60, 90])

    unique_trials.append([2, -400, 700, -89, 55])
    unique_trials.append([0, -400, -700, 89, 55])
    unique_trials.append([2, -400, 700, -89, 90])
    unique_trials.append([0, -400, -700, 89, 90])

    unique_trials.append([2, 0, 700, -89, 55])
    unique_trials.append([0, 0, -700, 89, 55])
    unique_trials.append([2, 0, 700, -89, 90])
    unique_trials.append([0, 0, -700, 89, 90])

    unique_trials.append([2, 400, 700, -120, 55])
    unique_trials.append([0, 400, -700, 120, 55])
    unique_trials.append([2, 400, 700, -120, 90])
    unique_trials.append([0, 400, -700, 120, 90])

    unique_trials.append([2, 700, 450, -180, 55])
    unique_trials.append([0, 700, -450, 180, 55])
    unique_trials.append([2, 700, 450, -180, 90])
    unique_trials.append([0, 700, -450, 180, 90])

    unique_trials.append([1, -700, 450, 0, 55])
    unique_trials.append([1, -700, -450, 0, 55])
    unique_trials.append([1, -700, 450, 0, 90])
    unique_trials.append([1, -700, -450, 0, 90])

    unique_trials.append([1, -700, 0, 25, 55])
    unique_trials.append([1, -700, 0, -25, 55])
    unique_trials.append([1, -700, 0, 25, 90])
    unique_trials.append([1, -700, 0, -25, 90])
    unique_trials = np.asarray(unique_trials, dtype=float)
    unique_trials[:, 3] = np.deg2rad(unique_trials[:, 3])
    return unique_trials


def balanced_sampler_equal_low_high(
    unique_trials,
    num_days,
    per_day=20,
    low_height=55,
    high_height=90,
    seed=None,
):
    """
    Samples `per_day` trials each day with (as close as possible to) equal low vs high,
    and balances usage counts across trials over days.

    Guarantees (when possible):
      - per day: n_low = per_day//2, n_high = per_day - n_low
      - no repeats within a day if per_day <= n_trials
    """
    rng = np.random.default_rng(seed)
    n = len(unique_trials)
    assert n > 0
    assert per_day >= 1

    heights = unique_trials[:, 4]
    low_pool = np.where(heights == low_height)[0]
    high_pool = np.where(heights == high_height)[0]
    assert (
        len(low_pool) > 0 and len(high_pool) > 0
    ), "Need both low and high trials present."

    # daily quotas
    n_low_target = per_day // 2
    n_high_target = per_day - n_low_target

    counts = np.zeros(n, dtype=int)
    schedule_idx = []

    allow_within_day_repeats = per_day > n

    def pick_from_pool(pool, day_set):
        """Pick an index from pool with lowest global count, random tie-break."""
        if allow_within_day_repeats:
            candidates = pool
        else:
            candidates = np.array(
                [i for i in pool if i not in day_set], dtype=int
            )
            if candidates.size == 0:
                # if forced, allow repeats within day
                candidates = pool

        cand_counts = counts[candidates]
        tie = rng.random(len(candidates))
        order = np.lexsort((tie, cand_counts))
        return int(candidates[order[0]])

    for d in range(num_days):
        day = []
        day_set = set()

        # pick lows
        for _ in range(n_low_target):
            pick = pick_from_pool(low_pool, day_set)
            day.append(pick)
            day_set.add(pick)
            counts[pick] += 1

        # pick highs
        for _ in range(n_high_target):
            pick = pick_from_pool(high_pool, day_set)
            day.append(pick)
            day_set.add(pick)
            counts[pick] += 1

        # optional: shuffle order within day so it's not "all lows then all highs"
        rng.shuffle(day)

        schedule_idx.append(day)

    schedule_idx = np.array(schedule_idx, dtype=int)
    schedule = unique_trials[schedule_idx]
    return schedule_idx, schedule, counts


def single_ramp_with_repeats(
    repeats,
    is_close_loop=True,
    randomize: bool = False,
    seed: int | None = None,
):
    unique_trials = get_ramp_unique_trials()

    # Build base trials (stable indices 0..n-1)
    base_trials = []
    for idx, task_vars in enumerate(unique_trials):
        t = Trial(name=str(idx), is_close_loop=is_close_loop)
        which_robot = int(task_vars[0])

        ramp_xyz = [task_vars[1], task_vars[2], 50.0]
        t.ramps[which_robot].state = ObjectState.ONARENA
        t.ramps[which_robot].xyz = Vec3(*ramp_xyz)
        t.ramps[which_robot].rz = task_vars[3]

        ball_xyz = [0, 0, task_vars[4]]
        t.balls[which_robot].state = ObjectState.ONRAMP
        t.balls[which_robot].xyz = Vec3(*ball_xyz)

        base_trials.append(t)

    # Build blocks: each base trial repeated contiguously
    blocks = [[deepcopy(tr) for _ in range(repeats)] for tr in base_trials]

    if randomize:
        rng = np.random.default_rng(seed)

        # Force the FIRST TWO BLOCKS to be one of these pairs
        allowed_starters = [(0, 1), (1, 0)]
        a, b = allowed_starters[rng.integers(0, len(allowed_starters))]

        first_two = [blocks[a], blocks[b]]

        # Shuffle the rest of the blocks
        remaining_idx = [i for i in range(len(blocks)) if i not in (a, b)]
        rng.shuffle(remaining_idx)
        remaining = [blocks[i] for i in remaining_idx]

        blocks = first_two + remaining

    # Flatten
    all_trials = [trial for block in blocks for trial in block]
    return all_trials


def single_ramp_with_repeats_low_height_first(
    repeats,
    is_close_loop=True,
    randomize: bool = False,
    seed: int | None = None,
):
    unique_trials = get_ramp_unique_trials()

    # Build base trials (stable indices 0..n-1)
    base_trials = []
    for idx, task_vars in enumerate(unique_trials):
        t = Trial(name=str(idx), is_close_loop=is_close_loop)
        which_robot = int(task_vars[0])

        ramp_xyz = [task_vars[1], task_vars[2], 50.0]
        t.ramps[which_robot].state = ObjectState.ONARENA
        t.ramps[which_robot].xyz = Vec3(*ramp_xyz)
        t.ramps[which_robot].rz = task_vars[3]

        ball_xyz = [0, 0, task_vars[4]]
        t.balls[which_robot].state = ObjectState.ONRAMP
        t.balls[which_robot].xyz = Vec3(*ball_xyz)

        base_trials.append(t)

    # If not randomizing, preserve original order
    if not randomize:
        ordered_indices = list(range(len(base_trials)))
    else:
        rng = np.random.default_rng(seed)

        # Force the FIRST TWO unique indices to be one of these pairs (0 and 1), order randomized
        allowed_starters = [(0, 1), (1, 0)]
        a, b = allowed_starters[int(rng.integers(0, len(allowed_starters)))]
        first_two_indices = [a, b]

        # Remaining indices (exclude the starters)
        remaining_idx = [
            i for i in range(len(base_trials)) if i not in first_two_indices
        ]

        # Group remaining indices by (robot_idx, x, y, angle)
        groups = {}
        for idx in remaining_idx:
            key = tuple(unique_trials[idx, :4].tolist())
            groups.setdefault(key, []).append(idx)

        # --- sample groups WITHOUT replacement using a loop ---
        remaining_order = []
        groups_remaining = {k: v.copy() for k, v in groups.items()}

        # Pre-sort each group's indices so low height is always first
        for k, idxs in groups_remaining.items():
            idxs.sort(key=lambda i: unique_trials[i, 4])

        # Keep sampling until all groups exhausted:
        while groups_remaining:
            keys_list = list(groups_remaining.keys())
            # pick a random index into keys_list (guaranteed hashable tuple)
            k_idx = int(rng.integers(0, len(keys_list)))
            key = keys_list[k_idx]
            idxs = groups_remaining[key]

            # Pop one element from the group (first element is the low-height due to pre-sort)
            remaining_order.append(idxs.pop(0))

            # Only remove the group key when it's exhausted
            if not idxs:
                groups_remaining.pop(key)

        # Final ordered indices: starters first, then the sampled groups (each group's internal order respected)
        ordered_indices = first_two_indices + remaining_order

    # Build blocks (repeat each trial contiguously) - done last
    blocks = [
        [deepcopy(base_trials[i]) for _ in range(repeats)]
        for i in ordered_indices
    ]

    # Flatten and return
    all_trials = [trial for block in blocks for trial in block]
    return all_trials


def get_obstacle_unique_trials():
    """
    [robot_idx, x, y, angle, ball_drop_height, obs_x, obs_y, angle, collide_flag]
    """
    ramp_obs = []
    ramp_obs.append([2, 0, 700, -60, 90, 0, 0, 0, 0])
    ramp_obs.append([0, 0, -700, 60, 90, 0, 0, 0, 0])

    ramp_obs.append([2, -400, 700, -60, 90, 0, 0, 0, 1])
    ramp_obs.append([0, -400, -700, 60, 90, 0, 0, 0, 1])

    ramp_obs.append([2, -400, 700, -89, 90, 0, 0, 0, 0])
    ramp_obs.append([0, -400, -700, 89, 90, 0, 0, 0, 0])

    ramp_obs.append([2, 0, 700, -89, 90, 0, 0, 0, 1])
    ramp_obs.append([0, 0, -700, 89, 90, 0, 0, 0, 1])

    ramp_obs.append([2, 400, 700, -120, 90, 0, 0, 0, 1])
    ramp_obs.append([0, 400, -700, 120, 90, 0, 0, 0, 1])

    ramp_obs.append([2, 0, 700, -60, 90, 400, 0, 0, 1])
    ramp_obs.append([0, 0, -700, 60, 90, 400, 0, 0, 1])

    ramp_obs.append([2, -400, 700, -60, 90, 400, 0, 0, 0])
    ramp_obs.append([0, -400, -700, 60, 90, 400, 0, 0, 0])

    ramp_obs.append([2, -400, 700, -89, 90, 400, 0, 0, 0])
    ramp_obs.append([0, -400, -700, 89, 90, 400, 0, 0, 0])

    ramp_obs.append([2, 0, 700, -89, 90, 400, 0, 0, 0])
    ramp_obs.append([0, 0, -700, 89, 90, 400, 0, 0, 0])

    ramp_obs.append([2, 400, 700, -120, 90, 400, 0, 0, 0])
    ramp_obs.append([0, 400, -700, 120, 90, 400, 0, 0, 0])

    ramp_obs = np.asarray(ramp_obs, dtype=float)
    ramp_obs[:, 3] = np.deg2rad(ramp_obs[:, 3])
    ramp_obs[:, 7] = np.deg2rad(ramp_obs[:, 7])

    # there are actually 4 kinds of warmup trials
    warmup_trials = []
    warmup_trials.append(
        [0, -88, -531, np.deg2rad(65.3), 55, 0, 0, np.deg2rad(0), 0]
    )
    warmup_trials.append(
        [2, -88, 531, np.deg2rad(-65.3), 55, 0, 0, np.deg2rad(0), 0]
    )
    warmup_trials.append(
        [0, -88, -531, np.deg2rad(65.3), 55, 400, 0, np.deg2rad(0), 0]
    )
    warmup_trials.append(
        [2, -88, 531, np.deg2rad(-65.3), 55, 400, 0, np.deg2rad(0), 0]
    )
    warmup_trials = np.asarray(warmup_trials)
    return ramp_obs, warmup_trials


def random_order_obstacle_trials(ramp_obs, tol=1.0, max_tries=1000, seed=None):
    """
    Reorder trials randomly subject to:
      1) Colliding trials (flag 1) spread as evenly as possible
         (prefix collision count stays within 'tol' of the expected count).
      2) obs_x is allowed to change (0 <-> 400) between trial i-1 and i
         ONLY if robot_idx[i-1] == robot_idx[i] == 2.

    Returns:
        order: list of indices (permutation of range(N))
        shuffled: ramp_obs[order]
    """
    if seed is not None:
        random.seed(seed)

    N = ramp_obs.shape[0]
    collide = ramp_obs[:, 8].astype(int)
    robot = ramp_obs[:, 0].astype(int)
    obsx = ramp_obs[:, 5].astype(int)

    total_collide = int(collide.sum())
    expected_ratio = total_collide / N

    indices = list(range(N))

    def search(prefix, remaining, c_so_far):
        k = len(prefix)
        if k == N:
            return prefix

        cand_list = list(remaining)
        random.shuffle(cand_list)

        for idx in cand_list:
            # Constraint 2: obs_x change rule
            if k > 0 and obsx[idx] != obsx[prefix[-1]]:
                # obs_x can change only if both are robot_idx == 2
                if not (robot[idx] == 2 and robot[prefix[-1]] == 2):
                    continue

            # Constraint 1: keep collisions evenly distributed
            c_new = c_so_far + collide[idx]
            pos = k + 1
            expected = pos * expected_ratio
            if abs(c_new - expected) > tol:
                continue

            # Try this choice
            prefix.append(idx)
            remaining.remove(idx)

            res = search(prefix, remaining, c_new)
            if res is not None:
                return res

            # Backtrack
            prefix.pop()
            remaining.add(idx)

        return None

    for _ in range(max_tries):
        order = search([], set(indices), 0)
        if order is not None:
            shuffled = ramp_obs[np.array(order)]
            return order, shuffled

    raise RuntimeError(
        "Could not find a valid ordering with given constraints"
    )


def get_ramp_catchtrials():
    """
    [robot_idx, x, y, angle, ball_drop_height]
    """
    unique_trials = []
    unique_trials.append([2, -400, 700, -60, 90])
    unique_trials.append([0, -400, -700, 60, 90])

    unique_trials.append([2, -400, 700, -89, 90])
    unique_trials.append([0, -400, -700, 89, 90])

    unique_trials.append([2, 400, 700, -120, 90])
    unique_trials.append([0, 400, -700, 120, 90])

    unique_trials = np.asarray(unique_trials, dtype=float)
    unique_trials[:, 3] = np.deg2rad(unique_trials[:, 3])
    return unique_trials


def build_blocks_for_trial(trial):
    """
    Returns 3 blocks for a trial:
    - 3 reps with appended [1, 1, 1]
    - 4 reps with appended [0, 0, 1, 1]
    - 3 reps with appended [1, 1, 1]
    """
    blocks = []

    # 3-block
    blocks.append(
        np.column_stack(
            [
                np.repeat(trial[None, :], 3, axis=0),
                np.array([1, 1, 1], dtype=float),
            ]
        )
    )

    # 4-block
    blocks.append(
        np.column_stack(
            [
                np.repeat(trial[None, :], 4, axis=0),
                np.array([0, 0, 1, 1], dtype=float),
            ]
        )
    )

    # 3-block
    blocks.append(
        np.column_stack(
            [
                np.repeat(trial[None, :], 3, axis=0),
                np.array([1, 1, 1], dtype=float),
            ]
        )
    )

    return blocks


def random_shuffle_catch_trials(
    unique_trials, rng=None, min_zero_gap=6, max_tries=1000
):
    """
    Shuffle catch-trial blocks with constraints.

    Parameters
    ----------
    unique_trials : np.ndarray
        Shape (n_trials, 5), each row is one unique trial.
    rng : None, int, or np.random.Generator
        Random seed or generator.
    min_zero_gap : int
        Minimum number of rows between the last catch row (0) of one 4-block
        and the first catch row (0) of the next 4-block.
    max_tries : int
        Number of restart attempts before giving up.

    Returns
    -------
    order : list[int]
        Length 60. For each expanded row, the original index in unique_trials.
    shuffled_trials : np.ndarray
        Shape (60, 6). Expanded shuffled trial matrix.
    """
    if rng is None:
        rng = np.random.default_rng()
    elif isinstance(rng, int):
        rng = np.random.default_rng(rng)

    n_trials = len(unique_trials)

    for _ in range(max_tries):
        trial_blocks = [
            build_blocks_for_trial(trial) for trial in unique_trials
        ]
        all_blocks = []
        order = []

        current_row = 0
        last_zero_row = None
        success = True

        for round_idx in range(3):
            trial_order = rng.permutation(n_trials)

            for pos_in_round, t_idx in enumerate(trial_order):
                remaining_blocks = trial_blocks[t_idx]

                valid_choices = []
                for i, blk in enumerate(remaining_blocks):
                    block_len = len(blk)
                    is_four_block = block_len == 4

                    # Constraint 1: never start entire sequence with a 4-block
                    if round_idx == 0 and pos_in_round == 0 and is_four_block:
                        continue

                    # Constraint 2: keep 4-blocks separated in expanded row space
                    if is_four_block and last_zero_row is not None:
                        first_new_zero_row = current_row
                        if first_new_zero_row - last_zero_row < min_zero_gap:
                            continue

                    valid_choices.append(i)

                if not valid_choices:
                    success = False
                    break

                choice = rng.choice(valid_choices)
                block = remaining_blocks.pop(choice)

                all_blocks.append(block)
                order.extend([int(t_idx)] * len(block))

                # update zero-row tracker
                if len(block) == 4:
                    # 4-block is [0,0,1,1], so its zero rows are current_row and current_row+1
                    last_zero_row = current_row + 1

                current_row += len(block)

            if not success:
                break

        if success:
            return order, np.vstack(all_blocks)

    raise RuntimeError(
        f"Could not generate a valid shuffle after {max_tries} attempts. "
        f"Try reducing min_zero_gap."
    )
