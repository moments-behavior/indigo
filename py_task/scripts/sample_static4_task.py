from datetime import datetime
from trial_sampler import *
from py_task import trials_to_flatbuffer
import os

seeds = [63, 64]

for i, seed_i in enumerate(seeds):
    trials = one_ball_task4_interleave(56, randomize=True, seed=seed_i)
    buf = trials_to_flatbuffer(trials)

    now = datetime.now()
    filename = now.strftime("static4/day_{}".format(i))
    file_path = os.path.expanduser(
        "~/indigo_data/curriculum/{}.bin".format(filename)
    )
    print(file_path)
    with open(file_path, "wb") as file:
        file.write(buf)

