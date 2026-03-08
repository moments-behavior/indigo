import numpy as np


def print_cpp_array(name, arr, precision=15):
    """
    Print a 2D numpy array as a C++ double array initializer.

    name: variable name in C++
    arr: numpy array of shape (N, M)
    precision: number of significant digits
    """
    n, m = arr.shape
    fmt = f"{{:.{precision}g}}"

    print(f"double {name}[{n}][{m}] = {{")
    for i, row in enumerate(arr):
        row_str = ", ".join(fmt.format(v) for v in row)
        if i < n - 1:
            print(f"    {{{row_str}}},")
        else:
            print(f"    {{{row_str}}}")
    print("};")


x_vals = np.array([-0.7, -0.5, -0.2, 0.2, 0.5, 0.7], dtype=float)
y_vals = np.array([-0.55, -0.7, -0.9, -1.2], dtype=float)
z_vals = np.array([0.08, 0.18], dtype=float)

X, Y, Z = np.meshgrid(x_vals, y_vals, z_vals, indexing="xy")
grid_pts = np.stack([X.ravel(), Y.ravel(), Z.ravel()], axis=1)  # (40,3)

rng = np.random.default_rng(42)  # fixed seed for reproducibility

n_random = 8  # 5–10 is plenty

x_min, x_max = -0.55, 0.55
y_min, y_max = -1.15, -0.55
z_min, z_max = 0.09, 0.17

rand_pts = np.column_stack(
    [
        rng.uniform(x_min, x_max, n_random),
        rng.uniform(y_min, y_max, n_random),
        rng.uniform(z_min, z_max, n_random),
    ]
)


ball_calibration = np.vstack([grid_pts, rand_pts])  # (N, 3)

fixed_orientation = np.array(
    [0.16790360611837316, -2.792832972913285, 1.3026035655937596],
    dtype=float,
)

# Repeat orientation for each row
orientations = np.tile(fixed_orientation, (ball_calibration.shape[0], 1))

# Concatenate -> (N, 6): [x, y, z, rx, ry, rz]
ball_calibration_6d = np.hstack([ball_calibration, orientations])
print_cpp_array("ball_calibration", ball_calibration_6d, precision=6)
