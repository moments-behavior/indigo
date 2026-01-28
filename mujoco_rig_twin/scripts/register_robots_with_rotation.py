#!/usr/bin/env python3
import argparse
import csv
import json
import os
import numpy as np
import matplotlib.pyplot as plt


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


def load_jarvis_3d_ball_csv(file_name: str, num_keypoints: int) -> np.ndarray:
    """
    Loads Jarvis 3D keypoints CSV. Expects keypoints in columns row[2:].
    Returns array shaped (num_frames, num_keypoints, 3).
    Filters out rows containing the string "NaN".
    """
    frames = []
    with open(file_name, newline="") as csv_file:
        csv_reader = csv.reader(csv_file, delimiter=",")
        for line_idx, row in enumerate(csv_reader):
            if line_idx == 0:
                continue  # header
            if "NaN" in row:
                continue

            vals = [float(x) for x in row[2:]]
            vals = np.asarray(vals, dtype=float)
            if vals.size != num_keypoints * 3:
                raise ValueError(
                    f"Row {line_idx} has {vals.size} floats, expected {num_keypoints*3}."
                )
            frames.append(vals.reshape((num_keypoints, 3)))

    if not frames:
        raise ValueError(
            "No valid rows found (all rows filtered or file empty)."
        )

    return np.stack(frames, axis=0)  # (F, K, 3)


def fit_rigid_transform_kabsch(
    X: np.ndarray, Y: np.ndarray, allow_reflection: bool = False
):
    """
    Fit R,t such that: Y ≈ (R @ X.T).T + t
    X, Y: (N,3) arrays of corresponding 3D points.
    Returns:
      R: (3,3) rotation
      t: (3,) translation
      rmse: scalar fit error (same units as X/Y)
    """
    X = np.asarray(X, dtype=float)
    Y = np.asarray(Y, dtype=float)

    if X.shape != Y.shape or X.ndim != 2 or X.shape[1] != 3:
        raise ValueError(
            f"X and Y must be the same shape (N,3). Got X={X.shape}, Y={Y.shape}"
        )

    muX = X.mean(axis=0)
    muY = Y.mean(axis=0)
    Xc = X - muX
    Yc = Y - muY

    H = Xc.T @ Yc
    U, S, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T

    if not allow_reflection and np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T

    t = muY - R @ muX

    Y_hat = (R @ X.T).T + t
    rmse = np.sqrt(np.mean(np.sum((Y - Y_hat) ** 2, axis=1)))
    return R, t, rmse


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-l",
        "--label",
        type=str,
        required=True,
        help="Path to Jarvis CSV label file",
    )
    parser.add_argument(
        "-s",
        "--save_folder",
        type=str,
        required=True,
        help="Folder to save JSON configs",
    )
    parser.add_argument(
        "--robots",
        type=int,
        default=3,
        help="Number of robots (default: 3: bumblebee, grimlock, optimus)",
    )
    parser.add_argument(
        "--points_per_robot",
        type=int,
        default=9,
        help="Number of calibration points per robot (default: 9)",
    )
    parser.add_argument(
        "--allow_reflection",
        action="store_true",
        help="Allow det(R)=-1 reflections (usually keep false)",
    )
    args = parser.parse_args()

    label_file = args.label
    save_folder = args.save_folder
    os.makedirs(save_folder, exist_ok=True)

    ball_calibration = np.array(
        [
            [-0.7, -0.55, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.7, -0.55, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.5, -0.55, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.5, -0.55, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.2, -0.55, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.2, -0.55, 0.18, 0.167904, -2.79283, 1.3026],
            [0.2, -0.55, 0.08, 0.167904, -2.79283, 1.3026],
            [0.2, -0.55, 0.18, 0.167904, -2.79283, 1.3026],
            [0.5, -0.55, 0.08, 0.167904, -2.79283, 1.3026],
            [0.5, -0.55, 0.18, 0.167904, -2.79283, 1.3026],
            [0.7, -0.55, 0.08, 0.167904, -2.79283, 1.3026],
            [0.7, -0.55, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.7, -0.7, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.7, -0.7, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.5, -0.7, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.5, -0.7, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.2, -0.7, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.2, -0.7, 0.18, 0.167904, -2.79283, 1.3026],
            [0.2, -0.7, 0.08, 0.167904, -2.79283, 1.3026],
            [0.2, -0.7, 0.18, 0.167904, -2.79283, 1.3026],
            [0.5, -0.7, 0.08, 0.167904, -2.79283, 1.3026],
            [0.5, -0.7, 0.18, 0.167904, -2.79283, 1.3026],
            [0.7, -0.7, 0.08, 0.167904, -2.79283, 1.3026],
            [0.7, -0.7, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.7, -0.9, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.7, -0.9, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.5, -0.9, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.5, -0.9, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.2, -0.9, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.2, -0.9, 0.18, 0.167904, -2.79283, 1.3026],
            [0.2, -0.9, 0.08, 0.167904, -2.79283, 1.3026],
            [0.2, -0.9, 0.18, 0.167904, -2.79283, 1.3026],
            [0.5, -0.9, 0.08, 0.167904, -2.79283, 1.3026],
            [0.5, -0.9, 0.18, 0.167904, -2.79283, 1.3026],
            [0.7, -0.9, 0.08, 0.167904, -2.79283, 1.3026],
            [0.7, -0.9, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.7, -1.2, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.7, -1.2, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.5, -1.2, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.5, -1.2, 0.18, 0.167904, -2.79283, 1.3026],
            [-0.2, -1.2, 0.08, 0.167904, -2.79283, 1.3026],
            [-0.2, -1.2, 0.18, 0.167904, -2.79283, 1.3026],
            [0.2, -1.2, 0.08, 0.167904, -2.79283, 1.3026],
            [0.2, -1.2, 0.18, 0.167904, -2.79283, 1.3026],
            [0.5, -1.2, 0.08, 0.167904, -2.79283, 1.3026],
            [0.5, -1.2, 0.18, 0.167904, -2.79283, 1.3026],
            [0.7, -1.2, 0.08, 0.167904, -2.79283, 1.3026],
            [0.7, -1.2, 0.18, 0.167904, -2.79283, 1.3026],
            [0.301352, -1.07313, 0.134367, 0.167904, -2.79283, 1.3026],
            [-0.0672337, -0.879768, 0.0951054, 0.167904, -2.79283, 1.3026],
            [0.394458, -0.927521, 0.15621, 0.167904, -2.79283, 1.3026],
            [0.217105, -0.593941, 0.140533, 0.167904, -2.79283, 1.3026],
            [-0.446405, -0.763681, 0.150647, 0.167904, -2.79283, 1.3026],
            [0.523185, -0.656343, 0.118362, 0.167904, -2.79283, 1.3026],
            [0.287254, -0.883951, 0.167656, 0.167904, -2.79283, 1.3026],
            [0.314671, -1.01366, 0.16145, 0.167904, -2.79283, 1.3026],
        ]
    )

    ball_calibration = 1000.0 * ball_calibration[:, :3]

    # # --- Known calibration points (mm) ---
    # ball_calibration = 1000.0 * np.asarray(
    #     [
    #         [-0.6, -0.6, 0.08],
    #         [0.0, -0.6, 0.08],
    #         [0.6, -0.6, 0.08],
    #         [0.6, -1.2, 0.08],
    #         [-0.0, -1.2, 0.08],
    #         [-0.6, -1.2, 0.08],
    #         [-0.6, -1.2, 0.18],
    #         [-0.6, -1.2, 0.28],
    #         [-0.6, -1.2, 0.38],
    #     ],
    #     dtype=float,
    # )

    if ball_calibration.shape != (args.points_per_robot, 3):
        raise ValueError(
            f"ball_calibration must be ({args.points_per_robot},3); got {ball_calibration.shape}"
        )

    # --- Load labels ---
    # load as (F,1,3), flatten to (F,3), then reshape to (robots, points, 3).
    frames = load_jarvis_3d_ball_csv(label_file, num_keypoints=1)  # (F,1,3)
    labels_flat = frames.reshape((-1, 3))  # (F,3)

    expected = args.robots * args.points_per_robot
    if labels_flat.shape[0] != expected:
        raise ValueError(
            f"Expected exactly {expected} points in file (robots*points_per_robot), "
            f"but got {labels_flat.shape[0]}. "
            f"If your CSV has multiple time frames, you likely need different grouping logic."
        )

    labels = labels_flat.reshape(
        (args.robots, args.points_per_robot, 3)
    )  # (R, P, 3)

    # Precompute inter-point distances in calibration (translation-invariant sanity check)
    ball_diff = np.linalg.norm(
        ball_calibration[1:] - ball_calibration[:-1], axis=1
    )

    # --- Fit per-robot transforms ---
    r_matrix_all = np.zeros((args.robots, 3, 3), dtype=float)
    t_vector_all = np.zeros((args.robots, 3), dtype=float)

    robot_names_default = ["bumblebee", "grimlock", "optimus"]
    robot_names = (
        robot_names_default[: args.robots]
        if args.robots <= len(robot_names_default)
        else [f"robot_{i}" for i in range(args.robots)]
    )

    for robot_idx in range(args.robots):
        X = labels[robot_idx]  # measured
        Y = ball_calibration  # ground truth

        R, t, rmse = fit_rigid_transform_kabsch(
            X, Y, allow_reflection=args.allow_reflection
        )
        r_matrix_all[robot_idx] = R
        t_vector_all[robot_idx] = t

        detR = np.linalg.det(R)
        Y_hat = (R @ X.T).T + t
        per_point_err = np.linalg.norm(Y - Y_hat, axis=1)

        print(f"\n=== {robot_names[robot_idx]} (idx={robot_idx}) ===")
        print(f"det(R): {detR:.6f}")
        print(f"Fit RMSE: {rmse:.3f} (same units as inputs)")
        print(
            f"Per-point error: mean {per_point_err.mean():.3f}, std {per_point_err.std():.3f}"
        )

        # Distance-difference check (translation-invariant)
        X_rot = (R @ X.T).T
        labels_diff = np.linalg.norm(X_rot[1:] - X_rot[:-1], axis=1)
        calib_results_per_robot = np.abs(ball_diff - labels_diff)

        print(
            f"Distance-step abs error (per segment): {calib_results_per_robot}"
        )
        print(
            "Distance-step abs error: mean {:.3f}mm, std {:.3f}mm".format(
                calib_results_per_robot.mean(),
                calib_results_per_robot.std(),
            )
        )

    # --- Save configs ---
    for robot_idx in range(args.robots):
        data = {
            # Keep your original convention: save R^T
            "rotation_matrix": r_matrix_all[robot_idx].T.tolist(),
            "tvec": t_vector_all[robot_idx].tolist(),
        }
        out_path = os.path.join(save_folder, f"{robot_names[robot_idx]}.json")
        with open(out_path, "w") as f:
            json.dump(data, f, indent=4, sort_keys=True)
        print(f"Saved: {out_path}")

    fig = plt.figure()
    ax = fig.add_subplot(111, projection="3d")
    colors = ["y", "g", "r"]
    for robot_idx in range(args.robots):
        ax.scatter(
            labels[robot_idx, :, 0],
            labels[robot_idx, :, 1],
            labels[robot_idx, :, 2],
            s=30,
            color=colors[robot_idx],
        )

    arena_points = get_arena_corners()
    ax.scatter(
        arena_points[:, 0],
        arena_points[:, 1],
        arena_points[:, 2],
        s=30,
        color="b",
    )

    arena_closed = np.vstack([arena_points, arena_points[0]])
    ax.plot(
        arena_closed[:, 0], arena_closed[:, 1], arena_closed[:, 2], linewidth=2
    )

    ax.set_xlabel("X")
    ax.set_ylabel("Y")
    ax.set_zlabel("Z")
    ax.set_title("3D Scatter of labels_flat")

    def set_axis_equal_3d(ax, xlim, ylim, zlim):
        x_mid = np.mean(xlim)
        y_mid = np.mean(ylim)
        z_mid = np.mean(zlim)

        # Compute max half-range
        half_range = 0.5 * max(
            xlim[1] - xlim[0],
            ylim[1] - ylim[0],
            zlim[1] - zlim[0],
        )

        # Apply equal limits
        ax.set_xlim3d([x_mid - half_range, x_mid + half_range])
        ax.set_ylim3d([y_mid - half_range, y_mid + half_range])
        ax.set_zlim3d([z_mid - half_range, z_mid + half_range])

    # Desired original limits
    xlim = (-1500, 1700)
    ylim = (-1500, 1500)
    zlim = (-50, 500)
    set_axis_equal_3d(ax, xlim, ylim, zlim)

    def draw_robot_xyz(
        rotation, tvec, ax, axis_len, show_reference_frame=False
    ):
        """
        R: (3,3) rotation matrix (robot -> world)
        tvec: (3,) translation (robot origin in world)
        axis_len: mm
        """
        x_axis = rotation[:, 0]
        y_axis = rotation[:, 1]
        z_axis = rotation[:, 2]

        # Robot axes
        ax.quiver(
            tvec[0],
            tvec[1],
            tvec[2],
            x_axis[0],
            x_axis[1],
            x_axis[2],
            length=axis_len,
            normalize=True,
            color="r",
        )
        ax.quiver(
            tvec[0],
            tvec[1],
            tvec[2],
            y_axis[0],
            y_axis[1],
            y_axis[2],
            length=axis_len,
            normalize=True,
            color="g",
        )
        ax.quiver(
            tvec[0],
            tvec[1],
            tvec[2],
            z_axis[0],
            z_axis[1],
            z_axis[2],
            length=axis_len,
            normalize=True,
            color="b",
        )

        if show_reference_frame:
            # Optional: world axes at origin (for reference)
            ax.quiver(
                0, 0, 0, 1, 0, 0, length=axis_len, normalize=True, color="r"
            )
            ax.quiver(
                0, 0, 0, 0, 1, 0, length=axis_len, normalize=True, color="g"
            )
            ax.quiver(
                0, 0, 0, 0, 0, 1, length=axis_len, normalize=True, color="b"
            )

        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.set_zlabel("Z")
        ax.set_title("Robot axes in world frame")

    def draw_robot_xyz_flat(
        rotation, tvec, ax, axis_len, label, show_reference_frame=False
    ):
        """
        R: (3,3) rotation matrix (robot -> world)
        tvec: (3,) translation (robot origin in world)
        axis_len: mm
        """
        x_axis = rotation[:, 0]
        y_axis = rotation[:, 1]
        z_axis = rotation[:, 2]

        # Robot axes
        ax.quiver(
            tvec[0],
            tvec[1],
            tvec[2],
            x_axis[0],
            x_axis[1],
            x_axis[2],
            length=axis_len[0],
            normalize=False,
            arrow_length_ratio=0.00,
            color="r",
        )
        ax.quiver(
            tvec[0],
            tvec[1],
            tvec[2],
            y_axis[0],
            y_axis[1],
            y_axis[2],
            length=axis_len[1],
            normalize=False,
            arrow_length_ratio=0.00,
            color="g",
        )
        ax.quiver(
            tvec[0],
            tvec[1],
            tvec[2],
            z_axis[0],
            z_axis[1],
            z_axis[2],
            length=axis_len[2],
            normalize=False,
            arrow_length_ratio=0.0,
            color="b",
        )

        ax.scatter(
            tvec[0], tvec[1], tvec[2], s=50, color="darkgray", label=label
        )

        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.set_zlabel("Z")

    def draw_plane(ax, rotation, tvec, plane_size, color, label, alpha=0.25):
        rotation = np.asarray(rotation)
        tvec = np.asarray(tvec)

        x_axis = rotation[:, 0]
        y_axis = rotation[:, 1]

        resolution = 25
        u = np.linspace(-plane_size, plane_size, resolution)
        v = np.linspace(-plane_size, plane_size, resolution)
        uu, vv = np.meshgrid(u, v)

        plane_pts = (
            tvec[None, None, :]
            + uu[..., None] * x_axis[None, None, :]
            + vv[..., None] * y_axis[None, None, :]
        )

        Xp, Yp, Zp = plane_pts[..., 0], plane_pts[..., 1], plane_pts[..., 2]
        ax.plot_surface(Xp, Yp, Zp, alpha=alpha, color=color, label=label)

        # outline (helps a lot)
        corners_uv = np.array(
            [
                [-plane_size, -plane_size],
                [plane_size, -plane_size],
                [plane_size, plane_size],
                [-plane_size, plane_size],
                [-plane_size, -plane_size],
            ]
        )
        outline = (
            tvec + corners_uv[:, 0:1] * x_axis + corners_uv[:, 1:2] * y_axis
        )
        ax.plot(
            outline[:, 0],
            outline[:, 1],
            outline[:, 2],
            linewidth=2,
            color=color,
        )
        return [np.min(outline[:, 2]), np.max(outline[:, 2])]

    for robot_idx in range(args.robots):
        R_inv = r_matrix_all[robot_idx].T
        t_inv = -R_inv @ t_vector_all[robot_idx]
        print(robot_names[robot_idx])
        print("t", t_vector_all[robot_idx])
        print("t_inv", t_inv)
        draw_robot_xyz(R_inv, t_inv, ax, 200, True)
        ax.scatter(
            t_inv[0],
            t_inv[1],
            t_inv[2],
            s=100,
            color=colors[robot_idx],
        )

    for robot_idx in range(args.robots):
        fig = plt.figure()
        ax = fig.add_subplot(111, projection="3d")
        xlim = (-914, 914)
        ylim = (-914, 914)
        R_inv = r_matrix_all[robot_idx].T
        # World XY plane: Z = 0
        # x = np.linspace(-plane_size, plane_size, 30)
        # y = np.linspace(-plane_size, plane_size, 30)
        # xx, yy = np.meshgrid(x, y)
        # zz = np.zeros_like(xx)
        # ax.plot_surface(xx, yy, zz, alpha=0.25)
        _ = draw_plane(ax, np.eye(3), np.zeros(3), 1000, "b", "world")
        z_range = draw_plane(
            ax,
            R_inv,
            np.zeros(3),
            1000,
            colors[robot_idx],
            robot_names[robot_idx],
        )
        print(z_range)
        draw_robot_xyz_flat(
            np.eye(3),
            np.zeros(3),
            ax,
            [300, 300, (z_range[1] - z_range[0]) / 3.0],
            "world cooridnate",
        )
        ax.set_xlim(xlim)
        ax.set_ylim(ylim)
        ax.set_zlim(z_range)
        ax.set_title("zoom into z to see tilt")
        plt.legend()
    plt.show()


if __name__ == "__main__":
    main()
