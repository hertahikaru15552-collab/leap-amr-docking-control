"""Verify the published comparisons on the reference Linux toolchain."""
from common import D, read

rows = read(D / "ablation.csv")
scores = {(r["group"], r["arm"]): r for r in rows}
assert len(rows) == len(scores) == 48
assert len(read(D / "trials.csv")) == 1440
for group, before, after in [("B", 27, 28), ("Cneg", 26, 20)]:
    for arm, expected in (("P", before), ("DFL", after)):
        assert int(scores[group, arm]["passed"]) == expected
for arm, expected in [("P", 2.61), ("DFL", 1.32)]:
    assert round(float(scores["B", arm]["peak_coupling_deg"]), 2) == expected
pairs = [r for r in read(D / "paired.csv") if r["group"] == "B"]
assert len(pairs) == 30 and all(float(r["delta_peak_coupling_deg"]) < 0 for r in pairs)
assert round(float(read(D / "a01_open_loop.csv")[-1]["r_mm"]), 2) == 26.03
print("PASS | 48 arms, B and Cneg outcomes, 30 paired reductions, A01 open-loop residual")
