import csv
import math
from pathlib import Path

project = Path(__file__).resolve().parents[2]

path = (
    project
    / "results"
    / "nufr"
    / "NU_all_bags_half_speed"
    / "vins_result_no_loop.csv"
)

with path.open() as f:
    positions = [
        tuple(map(float, row[1:4]))
        for row in csv.reader(f) if row
    ]

steps = [
    math.dist(a, b)
    for a, b in zip(positions, positions[1:])
]

print("Consecutive pose pairs:", len(steps))
print("Jumps exceeding 1 m:", sum(s > 1 for s in steps))
print("Largest position jump:", max(steps), "m")
print("Mean position step:", sum(steps) / len(steps), "m")
