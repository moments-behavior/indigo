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
    seed: int | None = None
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

    # Build unique base trials
    base_trials = []
    for idx, ball_xyz in enumerate(ball_grids):
        t = Trial(name=str(idx), is_close_loop=is_close_loop)
        which_ball = ball_robot[idx]
        t.balls[which_ball].state = ObjectState.ONARENA
        t.balls[which_ball].xyz = Vec3(*ball_xyz)
        base_trials.append(t)

    if randomize:
        if seed is not None:
            random.seed(seed)

        trials = []
        # Keep adding randomly shuffled blocks until long enough
        while len(trials) < number_of_trials:
            block = base_trials[:]     # copy
            random.shuffle(block)
            trials.extend(block)

        # Cut to exact number
        trials = trials[:number_of_trials]

    else:
        # No randomization → repeat in fixed order
        reps = (number_of_trials + len(base_trials) - 1) // len(base_trials)
        trials = (base_trials * reps)[:number_of_trials]

    return trials

