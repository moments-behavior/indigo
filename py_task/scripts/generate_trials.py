from datetime import datetime
from trial_sampler import *
from py_task import trials_to_flatbuffer
import os


# # have been using 42, now changed to 21, 63
# trials = one_ball_task_16(80, is_close_loop=True, randomize=True, seed=63)
# trials = one_ball_task_optimus_only(
#     60, is_close_loop=True, randomize=True, seed=42
# )
#
# trials = one_ball_task(
#     90, is_easy=False, is_close_loop=True, randomize=True, seed=63
# )

# trials = one_ball_task_interleave_open_close(
#     90, is_easy=False, randomize=True, seed=42
# )
#

# trials = single_ramp_first_day(60, is_close_loop=True, randomize=False) # update this function todo
# trials = single_ramp_with_repeats_low_height_first(3, randomize=True, seed=22)
# trials = single_ramp_with_repeats(1, randomize=False)

trials = one_ball_task4_interleave(56, randomize=True, seed=63)
buf = trials_to_flatbuffer(trials)

now = datetime.now()
filename = now.strftime("%Y_%m_%d")
file_path = os.path.expanduser(
    "~/indigo_data/curriculum/{}.bin".format(filename)
)
print(file_path)
with open(file_path, "wb") as file:
    file.write(buf)
