from trial_structure import Trial, ObjectState, ObjectVariables, Vec3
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
