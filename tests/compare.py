"""Compares two probe.tsv files (tests/rig.py), Havok against havok-shim.

    python3 tests/compare.py <havok>/probe.tsv <shim>/probe.tsv

Per scenario: when the grid first hit something (its speed fell by more than 30% in one
sample), the highest point it reached after that, when it came to rest (speed below
0.05 m/s from then on), and the final height, speed and distance moved.
"""

import sys
from collections import defaultdict


def load(path):
    rows = defaultdict(list)
    with open(path) as f:
        next(f)
        for line in f:
            s, *v = line.split("\t")
            rows[s].append(tuple(map(float, v)))
    return rows


def summary(rows):
    t, h, sp, ang, moved = zip(*rows)
    hit = next(
        (i for i in range(1, len(sp)) if sp[i - 1] > 1 and sp[i] < 0.7 * sp[i - 1]),
        None,
    )
    peak = max(h[hit:]) - h[-1] if hit is not None else 0
    rest = next((t[i] for i in range(len(sp)) if all(x < 0.05 for x in sp[i:])), None)
    return {
        "hit_s": t[hit] if hit is not None else None,
        "bounce_m": peak,
        "rest_s": rest,
        "height_m": h[-1],
        "speed": sp[-1],
        "moved_m": moved[-1],
    }


def fmt(v):
    return "-" if v is None else f"{v:.2f}" if isinstance(v, float) else str(v)


def main():
    a, b = load(sys.argv[1]), load(sys.argv[2])
    keys = ["hit_s", "bounce_m", "rest_s", "height_m", "speed", "moved_m"]
    print("scenario\t" + "\t".join(f"{k} havok\t{k} shim" for k in keys))
    for s in a:
        if s not in b:
            continue
        x, y = summary(a[s]), summary(b[s])
        print(s + "\t" + "\t".join(f"{fmt(x[k])}\t{fmt(y[k])}" for k in keys))


if __name__ == "__main__":
    main()
