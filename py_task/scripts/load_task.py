from py_task import load_trials_from_file, trials_to_flatbuffer
from py_task import Trial, ObjectState, ObjectVariables
from typing import List, Optional, Tuple
import pandas as pd

curr = (
    "/nfs/exports/ratlv/exp_2025_03/indigo_data_10_30/curriculum/ramp_day2.bin"
)
trials = load_trials_from_file(curr)


def _active_item(objs, *, predicate=None) -> Optional[object]:
    """Return first object matching predicate (default: state != OFFARENA)."""
    if predicate is None:
        predicate = lambda o: o.state != ObjectState.OFFARENA
    for o in objs:
        if predicate(o):
            return o
    return None


def trials_to_active_ramp_df(trials):
    rows = []
    for t_idx, trial in enumerate(trials):
        # active ramp
        active_ramp = _active_item(trial.ramps)
        if active_ramp is None:
            # if you're certain there is always exactly one, you could raise instead
            rows.append(
                {
                    "trial_idx": t_idx,
                    "trial_name": trial.name,
                    "robot_id": None,
                    "ramp_x": None,
                    "ramp_y": None,
                    "ramp_angle": None,
                    "ball_height": None,
                    "ramp_state": "OFFARENA",
                }
            )
            continue

        # which robot owns that ramp?
        rid = next(i for i, r in enumerate(trial.ramps) if r is active_ramp)

        # pick a ball for the same robot_id (active one if present)
        active_ball = _active_item(trial.balls)
        # if you want the ball for the *same robot_id*, do:
        # active_ball = _active_item(trial.balls, predicate=lambda o: o.state != ObjectState.OFFARENA) \
        #               or trial.balls[rid]
        # But since you didn’t specify, we’ll default to any active ball; fall back to robot slot.
        if active_ball is None:
            active_ball = trial.balls[rid]

        # extract values
        rx, ry, rrz = active_ramp.xyz.x, active_ramp.xyz.y, active_ramp.rz
        bh = active_ball.xyz.z

        rows.append(
            {
                "trial_idx": t_idx,
                "trial_name": trial.name,
                "robot_id": rid,
                "ramp_x": rx,
                "ramp_y": ry,
                "ramp_angle": rrz,
                "ball_height": bh,
                "ramp_state": active_ramp.state.name,
            }
        )

    df = pd.DataFrame(rows)

    # Optional: normalize floats before factorizing to avoid micro-diffs
    # Adjust rounding to your units/precision needs
    df["ramp_x_q"] = df["ramp_x"].round(1)
    df["ramp_y_q"] = df["ramp_y"].round(1)
    df["ramp_angle_q"] = df["ramp_angle"].round(4)
    df["ball_height_q"] = df["ball_height"].round(1)

    cols = ["ramp_x_q", "ramp_y_q", "ramp_angle_q", "ball_height_q"]
    df["task_id"] = pd.factorize(pd.MultiIndex.from_frame(df[cols]))[0]

    return df.drop(
        columns=["ramp_x_q", "ramp_y_q", "ramp_angle_q", "ball_height_q"]
    )


# ---- usage ----
df = trials_to_active_ramp_df(trials)
print(df.head())

# If you specifically want only the four columns plus task_id:
# df_view = df[["ramp_x","ramp_y","ramp_angle","ball_height","task_id"]]
