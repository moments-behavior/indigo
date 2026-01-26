from plot_utils import plot_tasks
from py_task import load_trials_from_file
import argparse
import os

parser = argparse.ArgumentParser(description="Show curriculum")
parser.add_argument(
    "--curr", "-c", type=str, required=True, help="Path to curriculum file"
)
parser.add_argument("--save_path", "-s", type=str, default="")

args = parser.parse_args()
curr = args.curr

trials = load_trials_from_file(curr)
# get the curriculum name
curr_name = os.path.splitext(os.path.basename(curr))[0] + ".png"
if args.save_path:
    save_path = os.path.join(args.save_path, curr_name)
else:
    save_path = ""
plot_tasks(trials, show=True, save_path=save_path)
