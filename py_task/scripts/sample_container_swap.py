import os
import random
from copy import deepcopy

from trial_sampler import container_swap_task
from py_task import trials_to_flatbuffer


NUM_DAYS = 4
REPEATS = 10               # each unique trial repeated 10 times
WARMUP_INPLACE_COUNT = 10  # first 10 trials are in-place only


def build_day_curriculum(seed: int):
    rng = random.Random(seed)

    unique_trials = container_swap_task(randomize=False)
    inplace_trials = [t for t in unique_trials if t.name.startswith("noswap_")]
    swap_trials = [t for t in unique_trials if t.name.startswith("swap_")]

    if WARMUP_INPLACE_COUNT % len(inplace_trials) != 0:
        raise ValueError(
            f"WARMUP_INPLACE_COUNT ({WARMUP_INPLACE_COUNT}) must be divisible "
            f"by number of in-place trials ({len(inplace_trials)})"
        )
    per_inplace_warmup = WARMUP_INPLACE_COUNT // len(inplace_trials)

    warmup_pool = []
    for t in inplace_trials:
        for _ in range(per_inplace_warmup):
            warmup_pool.append(deepcopy(t))
    rng.shuffle(warmup_pool)

    remaining_pool = []
    for t in inplace_trials:
        for _ in range(REPEATS - per_inplace_warmup):
            remaining_pool.append(deepcopy(t))
    for t in swap_trials:
        for _ in range(REPEATS):
            remaining_pool.append(deepcopy(t))
    rng.shuffle(remaining_pool)

    return warmup_pool + remaining_pool


def main():
    home_dir = os.path.expanduser("~")
    curr_folder = os.path.join(home_dir, "curr", "container_swap")
    os.makedirs(curr_folder, exist_ok=True)

    expected_total = REPEATS * 6
    for day in range(NUM_DAYS):
        trials = build_day_curriculum(seed=day)
        assert len(trials) == expected_total, (
            f"expected {expected_total} trials, got {len(trials)}"
        )

        buf = trials_to_flatbuffer(trials)
        filename = f"container_swap_day{day}.bin"
        file_path = os.path.join(curr_folder, filename)
        with open(file_path, "wb") as f:
            f.write(buf)
        print(f"[day {day}] wrote {file_path} ({len(trials)} trials)")


if __name__ == "__main__":
    main()
