# TODO: let's do the plotting ramp task currciculum first, and then later generalize to other tasks
import matplotlib.pyplot as plt
import numpy as np
import py_task as pt


def ramp_corners_from_marker(x, y, theta):
    """
    theta is in rad
    """
    c, s = np.cos(theta), np.sin(theta)

    # Offsets from marker to corners (local frame)
    # Order: BL, BR, TL, TR
    offsets = np.array(
        [
            [138.0, -75.5],  # BL
            [138.0, 75.5],  # BR
            [-107.0, -75.5],  # TL
            [-107.0, 75.5],  # TR
        ]
    )

    # Rotation matrix (CCW)
    R = np.array([[c, -s], [s, c]])

    # Rotate offsets and translate by marker world position
    corners = offsets @ R.T + np.array([x, y])
    z = np.asarray([[5, 5, 130, 130]]).T
    corners_3d = np.concatenate([corners, z], axis=1)
    return corners_3d


def get_arena_corners():
    size = 914
    corners = [
        (-size, size, 0),
        (size, size, 0),
        (size, 73, 0),
        (1485, 73, 182),
        (1648, 121, 216),
        (1648, -121, 216),
        (1485, -73, 182),
        (size, -73, 0),
        (size, -size, 0),
        (-size, -size, 0),
    ]
    return np.asarray(corners)


def get_ball_drop_ramp_world(ball_height, ramp_xyz, ramp_rz):
    ramp_marker_height = 75.05
    ramp_angle_in_radian = np.deg2rad(26.57)
    fx_to_marker = -(ball_height - ramp_marker_height) / np.tan(
        ramp_angle_in_radian
    )
    fz_to_marker = ball_height - ramp_marker_height
    marker_to_drop = np.asarray([fx_to_marker, 0.0, fz_to_marker])
    ramp_rotation_matrix = np.array(
        [
            [np.cos(ramp_rz), -np.sin(ramp_rz), 0],
            [np.sin(ramp_rz), np.cos(ramp_rz), 0],
            [0, 0, 1],
        ]
    )
    ball_drop_xyz = ramp_xyz + ramp_rotation_matrix @ marker_to_drop
    height_offset = 19.5 + 15
    ball_drop_xyz[2] += height_offset
    return ball_drop_xyz


def plot_tasks(trials, show=False, save_path=None):
    fig, ax = plt.subplots(figsize=(12, 12))
    # draw rig
    corners = get_arena_corners()
    arena_closed_corners = np.vstack([corners[:, :2], corners[0, :2]])
    ax.plot(
        arena_closed_corners[:, 0],
        arena_closed_corners[:, 1],
        color="black",
        linewidth=2,
        label="Arena",
    )

    # draw ramp configuration use the first trial
    robot_colors = [
        ("gold", "yellow"),
        ("red", "pink"),
        ("green", "lightgreen"),
    ]

    for trial in trials:
        for which_robot in range(3):
            if trial.ramps[which_robot].state == pt.ObjectState.ONARENA:
                ramp_corners = ramp_corners_from_marker(
                    trial.ramps[which_robot].xyz.x,
                    trial.ramps[which_robot].xyz.y,
                    trial.ramps[which_robot].rz,
                )

                bl, br, tl, tr = ramp_corners
                plt.plot(
                    [br[0], tr[0]],
                    [br[1], tr[1]],
                    linewidth=3,
                    color=robot_colors[which_robot][0],
                )
                plt.plot(
                    [tr[0], tl[0]],
                    [tr[1], tl[1]],
                    linewidth=3,
                    color=robot_colors[which_robot][0],
                )
                plt.plot(
                    [tl[0], bl[0]],
                    [tl[1], bl[1]],
                    linewidth=3,
                    color=robot_colors[which_robot][0],
                )
                plt.plot(
                    [bl[0], br[0]],
                    [bl[1], br[1]],
                    linewidth=3,
                    color=robot_colors[which_robot][1],
                )

                # draw ball dropping locations
                if trial.balls[which_robot].state == pt.ObjectState.ONRAMP:
                    ramp_marker_xyz_np = np.array(
                        [
                            trial.ramps[which_robot].xyz.x,
                            trial.ramps[which_robot].xyz.y,
                            75.05,
                        ]
                    )
                    ball_drop_xyz_world_np = get_ball_drop_ramp_world(
                        trial.balls[which_robot].xyz.z,
                        ramp_marker_xyz_np,
                        trial.ramps[which_robot].rz,
                    )
                    plt.scatter(
                        ball_drop_xyz_world_np[0],
                        ball_drop_xyz_world_np[1],
                        color="red",
                        s=10,
                        marker="o",
                    )

            if trial.balls[which_robot].state == pt.ObjectState.ONARENA:
                ball_x = trial.balls[which_robot].xyz.x
                ball_y = trial.balls[which_robot].xyz.y

                plt.scatter(
                    ball_x,
                    ball_y,
                    color=robot_colors[which_robot][0],
                    s=10,
                    marker="o",
                )

    ax.legend(loc="best", frameon=False)
    ax.set_axis_off()
    ax.axis("equal")

    if save_path:
        fig.savefig(save_path, bbox_inches="tight", pad_inches=0)
    if show:
        plt.show()
    else:
        plt.close(fig)
