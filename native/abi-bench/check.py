"""Regression check of the havok-shim against stored ABI bench results (CI, no game).

    python3 check.py BENCH SHIM_DIR [--update] [SCENE ...]

Runs each scene of the ABI bench (BENCH, built against a libHavok.so) with the shim in
SHIM_DIR and compares its output with expected/<scene>.txt: the same lines, numbers
within an absolute or relative tolerance, pointer values ignored, and lines of the same
time (event order) in any order. --update rewrites the expected files from this run.
Prints PASS or FAIL per scene and exits 1 on any failure.

The real Havok can't run here (it needs the game's Havok.dll), so the expected files come
from a shim build that was compared with Havok on a machine with the game.
"""

import os
import re
import subprocess
import sys
from pathlib import Path

SCENES = [
    "ugrid_api", "voxel_drop_small", "voxel_drop_large", "voxel_slab", "voxel_slide",
    "grid_slide", "voxel_invalidate", "contact_api", "character", "breakable", "malleable",
    "rotor", "wheels", "restitution", "masschanger", "queries", "detector", "phantom",
]  # fmt: skip

# (absolute, relative) tolerance per scene; voxel_slab's big grid comes out of the slope
# a little differently from run to run (its voxel cells are built concurrently)
TOLERANCE = {"voxel_slab": (1.0, 0.3)}
DEFAULT = (0.02, 0.02)
EXPECTED = Path(__file__).resolve().parent / "expected"
NUMBER = re.compile(r"-?\d+\.\d+|-?\d+")


def run(bench: str, shim: str, scene: str) -> list[str]:
    env = {**os.environ, "LD_LIBRARY_PATH": shim}
    out = subprocess.run(
        [bench, "x", "/dev/null", scene],
        env=env,
        capture_output=True,
        text=True,
        timeout=300,
    ).stdout
    lines = [re.sub(r"0x[0-9a-f]+", "P", l) for l in out.splitlines()]
    return [l for l in lines if not l.startswith("[havok-shim]")]


def close(a: str, b: str, tol: tuple[float, float]) -> bool:
    if NUMBER.sub("#", a) != NUMBER.sub("#", b):
        return False
    for x, y in zip(NUMBER.findall(a), NUMBER.findall(b)):
        x, y = float(x), float(y)
        if abs(x - y) > max(tol[0], tol[1] * max(abs(x), abs(y))):
            return False
    return True


def same(got: list[str], want: list[str], tol: tuple[float, float]) -> str | None:
    """None when the outputs match, else the first difference"""
    if len(got) != len(want):
        return f"{len(got)} lines, expected {len(want)}"
    i = 0
    while i < len(want):
        # Lines that start with the same time are events of one step: any order
        key = want[i].split("\t", 1)[0]
        j = i
        while j < len(want) and want[j].split("\t", 1)[0] == key and "\t" in want[j]:
            j += 1
        j = max(j, i + 1)
        left = list(got[i:j])
        for w in want[i:j]:
            match = next((g for g in left if close(g, w, tol)), None)
            if match is None:
                return f"line {i + 1}: expected '{w}', got '{got[i]}'"
            left.remove(match)
        i = j
    return None


def main() -> None:
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    bench, shim, scenes = args[0], args[1], args[2:] or SCENES
    update = "--update" in sys.argv
    failed = 0
    for scene in scenes:
        got = run(bench, shim, scene)
        path = EXPECTED / f"{scene}.txt"
        if update:
            path.write_text("\n".join(got) + "\n")
            print(f"{scene}: updated")
            continue
        want = path.read_text().splitlines() if path.exists() else []
        problem = same(got, want, TOLERANCE.get(scene, DEFAULT))
        print(f"{scene}: {'PASS' if problem is None else 'FAIL ' + problem}")
        failed += problem is not None
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
