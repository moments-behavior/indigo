import os
import sys
from datetime import datetime
from fb_loader import load_trials_from_file
from fb_writer import trials_to_flatbuffer
import random

random.seed(42)  # any fixed integer works
    
path = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser("~/indigo_data/curriculum/tube_3.bin")
print(f"Reading: {path}")
trials = load_trials_from_file(path)
print(f"Loaded {len(trials)} trial(s).")

random_left_right = []

repeat = 10
for repeat_id in range(10):
    random_left_right.append(trials[0])
    random_left_right.append(trials[0])
    left_first = random.randint(0, 1)
    if left_first:
        random_left_right.append(trials[1])
        random_left_right.append(trials[1])
        random_left_right.append(trials[2])
        random_left_right.append(trials[2])
    else:
        random_left_right.append(trials[2])
        random_left_right.append(trials[2])
        random_left_right.append(trials[1])
        random_left_right.append(trials[1])

buf = trials_to_flatbuffer(random_left_right)

now = datetime.now()
filename = now.strftime("%Y_%m_%d")
file_path = os.path.expanduser(
    "~/indigo_data/curriculum/{}.bin".format(filename)
)
print(file_path)
with open(file_path, "wb") as file:
    file.write(buf)


