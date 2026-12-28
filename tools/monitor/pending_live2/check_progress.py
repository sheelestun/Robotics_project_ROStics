import csv
import sys
from track_full_core import bend_fault

assert bend_fault(-0.12, 0, 0.11, 0.9) is None
assert bend_fault(-0.12, -1, 0.11, 0.9) == "opposite_yaw"
assert bend_fault(-0.12, 1.6, 0.11, 0.9) == "yaw_overspeed"
assert bend_fault(float("nan"), 0, 0.11, 0.9) == "invalid_bend_feedback"
for path in sys.argv[1:]:
    with open(path) as stream:
        rows = [r for r in csv.DictReader(stream) if r["state"] in ("ROADWORKS", "BUMPS_ZIGZAG")]
    assert rows
    for r in rows:
        assert bend_fault(*(float(r[k]) for k in ("v", "w", "v_des", "w_des"))) is None, r
    print(len(rows), "recorded samples")
