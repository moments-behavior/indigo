from plot_utils import plot_ramp_tasks
from py_task import load_trials_from_file
import argparse

parser = argparse.ArgumentParser(description="Show curriculum")
parser.add_argument(
    "--curr", "-c", type=str, required=True, help="Path to curriculum file"
)

args = parser.parse_args()
curr = args.curr

trials = load_trials_from_file(curr)
plot_ramp_tasks(trials, show=True)
