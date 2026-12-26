from dm_control import mjcf
import re
import math
import json
import numpy as np
import argparse

parser = argparse.ArgumentParser()
parser.add_argument("-c", "--calibration_file", type=str, required=True)

ur10e_files = [
    "ur10e_bumblebee.xml",
    "ur10e_optimus.xml",
    "ur10e_grimlock.xml",
]
num_robots = 3
robot_names = ["bumblebee", "optimus", "grimlock"]
ur10e_config_files = []

args = parser.parse_args()


def rig2mujoco_transform(coord):
    ## TODO: fit rotation matric, is there a better way to measure rig2mujoco_tv
    rig2mujoco_r = np.asarray([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    rig2mujoco_r = rig2mujoco_r.T  # c to python
    rig2mujoco_tv = np.asarray([0, 0, 352])
    new_coord = np.matmul(rig2mujoco_r, coord) + rig2mujoco_tv
    return list(new_coord / 1000)


for i in range(num_robots):
    ur10e_config_files.append(
        args.calibration_file + "/{}.json".format(robot_names[i])
    )

robots = []
for i in range(num_robots):
    with open(ur10e_files[i]) as f:
        robot = mjcf.from_file(f)
    robots.append(robot)

robot_configs = []
for i in range(num_robots):
    with open(ur10e_config_files[i]) as f:
        robot_config = json.load(f)
    robot_configs.append(robot_config)

robot_rig_coords = []
robot_mj_coords = []
# get rig space tvec
for i in range(num_robots):
    robot_rotation_matrix = np.asarray(robot_configs[i]["rotation_matrix"]).T
    rig_robot = np.matmul(
        robot_rotation_matrix.T, robot_configs[i]["tvec"]
    ) * (-1.0)
    robot_rig_coords.append(list(rig_robot))
    robot_mj_coords.append(rig2mujoco_transform(rig_robot))


class create_rig_2c349(object):
    def __init__(self):
        self.mjcf_model = mjcf.RootElement()
        # self.mjcf_model.worldbody.add(
        #     'geom', name='floor', size=[0.0, 0.0, 0.05], type="plane", rgba="1 0.9 0.7 1")
        # self.mjcf_model.worldbody.add(
        #     'geom', name='arena', pos=[0.0, 0.0, -0.381], type='box')

        bumblebee_site = self.mjcf_model.worldbody.add(
            "site",
            name="bumblebee_site",
            size=[1e-6] * 3,
            pos=robot_mj_coords[0],
            axisangle=[0, 0, 1, math.pi],
        )
        optimus_site = self.mjcf_model.worldbody.add(
            "site",
            name="optimus_site",
            size=[1e-6] * 3,
            pos=robot_mj_coords[1],
            axisangle=[0, 0, 1, math.pi / 2],
        )
        grimlock_site = self.mjcf_model.worldbody.add(
            "site",
            name="grimlock_site",
            size=[1e-6] * 3,
            pos=robot_mj_coords[2],
        )

        self.bumblebee = robots[0]
        self.optimus = robots[1]
        self.grimlock = robots[2]
        bumblebee_site.attach(self.bumblebee)
        optimus_site.attach(self.optimus)
        grimlock_site.attach(self.grimlock)


myrig = create_rig_2c349()
my_rig_string = myrig.mjcf_model.to_xml_string()


def obj_trim(matchobj):
    return matchobj.group(0).split("-")[0] + ".obj"


trimmed_rig_string = re.sub(r"file=.*obj", obj_trim, my_rig_string)

all_lines = trimmed_rig_string.split("\n")
which_line = []

line_idx = 0
for line in all_lines:
    if "keyframe" in line:
        which_line.append(line_idx)
    line_idx = line_idx + 1
# print(which_line)

all_lines[0] = '<mujoco model="three_robots">'
rm_keyframes = all_lines[0 : which_line[0]] + all_lines[which_line[1] + 1 :]
final_strings = []

for line in rm_keyframes:
    if "radian" in line:
        line = (
            '  <compiler autolimits="true" meshdir="assets" angle="radian"/>'
        )
    final_strings.append(line)
final_strings = "\n".join(final_strings)

# Disable each robot's wrist-tracking spotlight: they create bright hotspots
# in renders. Keep the element (active="false") so it's easy to re-enable.
final_strings = re.sub(
    r'<light\b[^>]*\bspotlight\b[^>]*?/>',
    lambda m: m.group(0)
    if "active=" in m.group(0)
    else m.group(0)[:-2] + ' active="false"/>',
    final_strings,
)

with open("three_robots.xml", "w") as f:
    f.write(final_strings)
