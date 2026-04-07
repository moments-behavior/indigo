# TODO: let's do the plotting ramp task currciculum first, and then later generalize to other tasks
import matplotlib.pyplot as plt
import numpy as np
import py_task as pt


def get_box_corners(center, half_size, theta):
    """
    center: (x, y, z) array-like
    half_size: scalar (square) or (half_width, half_height) for rectangle
    angle_deg: rotation about Z (positive = counter-clockwise)
    Returns corners ordered CLOCKWISE starting at top-left.
    """
    center = np.asarray(center, dtype=float)

    # square vs rectangle
    if np.isscalar(half_size):
        hx = hy = float(half_size)
    else:
        hx, hy = map(float, half_size)

    # Local (unrotated) corners around origin, **clockwise from top-left**
    local_corners = np.array(
        [
            [-hx, hy],  # top-left
            [hx, hy],  # top-right
            [hx, -hy],  # bottom-right
            [-hx, -hy],  # bottom-left
        ],
        dtype=float,
    )

    # Rotation (about Z)
    R = np.array(
        [[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]],
        dtype=float,
    )

    # Rotate in XY, then translate; preserve Z from center (or 0 if missing)
    rotated_xy = local_corners @ R.T
    corners_xy = rotated_xy + center[:2]
    z = center[2] if center.size >= 3 else 0.0
    corners = np.column_stack([corners_xy, np.full(4, z)])

    return corners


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
    )

    # draw ramp configuration use the first trial
    robot_colors = [
        ("gold", "yellow"),
        ("red", "pink"),
        ("green", "lightgreen"),
    ]

    for trial in trials:
        for which_robot in range(3):
            if (
                trial.long_containers[which_robot].state
                == pt.ObjectState.ONARENA
            ):
                long_container_xyz = [
                    trial.long_containers[which_robot].xyz.x,
                    trial.long_containers[which_robot].xyz.y,
                    trial.long_containers[which_robot].xyz.z,
                ]
                long_container_orien = trial.long_containers[which_robot].rz
                long_container_corners = get_box_corners(
                    long_container_xyz, [100, 50], long_container_orien
                )

                box0_closed_corners = np.vstack(
                    [
                        long_container_corners[:, :2],
                        long_container_corners[0, :2],
                    ]
                )
                plt.plot(
                    box0_closed_corners[:, 0],
                    box0_closed_corners[:, 1],
                    color=robot_colors[which_robot][0],
                    linewidth=3,
                )

            if trial.containers[which_robot].state == pt.ObjectState.ONARENA:
                container_xyz = [
                    trial.containers[which_robot].xyz.x,
                    trial.containers[which_robot].xyz.y,
                    trial.containers[which_robot].xyz.z,
                ]
                container_orien = trial.containers[which_robot].rz
                container_corners = get_box_corners(
                    container_xyz, 60, container_orien
                )

                box0_closed_corners = np.vstack(
                    [container_corners[:, :2], container_corners[0, :2]]
                )
                plt.plot(
                    box0_closed_corners[:, 0],
                    box0_closed_corners[:, 1],
                    color=robot_colors[which_robot][0],
                    linewidth=3,
                )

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

    # ax.legend(loc="best", frameon=False)
    ax.set_axis_off()
    ax.axis("equal")

    if save_path:
        fig.savefig(save_path, bbox_inches="tight", pad_inches=0)
    if show:
        plt.show()
    else:
        plt.close(fig)
