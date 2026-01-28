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


def Rx(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(theta):
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=float)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "-c",
        "--config_dir",
        type=str,
        required=True,
        help="Path to robot config json file",
    )
    parser.add_argument(
        "-s",
        "--save_folder",
        type=str,
        required=True,
        help="Folder to save JSON configs",
    )

    args = parser.parse_args()
    r_matrix_all = np.zeros((3, 3, 3), dtype=float)
    t_vector_all = np.zeros((3, 3), dtype=float)

    robot_names = ["bumblebee", "grimlock", "optimus"]
    for i, robot_name in enumerate(robot_names):
        robot_config_file = os.path.join(args.config_dir, robot_name + ".json")
        with open(robot_config_file, "r") as f:
            robot_config = json.load(f)
        r_matrix_all[i] = np.asarray(robot_config["rotation_matrix"]).T
        t_vector_all[i] = np.asarray(robot_config["tvec"])

    # add manual rotation
    #
    height_diff_mm = [0, 12.0, -6]
    baseline_mm = 1828.0

    for i, robot_name in enumerate(robot_names):
        theta_rad = np.arctan(height_diff_mm[i] / baseline_mm)
        rotation = r_matrix_all[i]
        if robot_name == "optimus":
            rotation_new = rotation @ Rx(theta_rad)
        elif robot_name == "grimlock":
            rotation_new = rotation @ Ry(theta_rad)
        else:
            rotation_new = rotation
        r_matrix_all[i] = rotation_new

    # --- Save configs ---
    save_folder = args.save_folder
    os.makedirs(save_folder, exist_ok=True)
    for robot_idx in range(3):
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

    for robot_idx in range(3):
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

    for robot_idx in range(3):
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
