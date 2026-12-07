"""
Compares two vertex-position files written by perf_test.py and prints the largest difference.

    python compare_positions.py <file_a.json> <file_b.json>

0 = identical.  Below ~1e-9 = the same result up to floating-point rounding
(e.g. after reordering the same maths).
"""

import json
import math
import sys

tolerance = float(sys.argv[3]) if len(sys.argv) > 3 else 1e-9
if not math.isfinite(tolerance) or tolerance < 0:
    sys.exit("Tolerance must be finite and nonnegative.")

with open(sys.argv[1]) as f:
    a = json.load(f)
with open(sys.argv[2]) as f:
    b = json.load(f)

if len(a) != len(b):
    print(f"different vertex counts: {len(a)} vs {len(b)}")
    sys.exit(1)

largest = 0.0
for k in range(len(a)):
    for axis in range(3):
        difference = abs(a[k][axis] - b[k][axis])
        if not math.isfinite(difference):
            sys.exit(f"Nonfinite coordinate difference at vertex {k}, axis {axis}")
        largest = max(largest, difference)

print(f"{len(a)} vertices, largest difference: {largest:.3e}")

sys.exit(largest > tolerance)
