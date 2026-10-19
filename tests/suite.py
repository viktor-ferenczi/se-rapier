"""Functional suite: the havok-shim, loaded by the RapierPhysics client plugin, against the
game's Havok in the same in-game scenarios (SE1-0292 step 12).

    SLOT=10 SHIM_SO=native/havok-shim/target/release/libHavok.so OUT=<dir> \\
        python3 tests/suite.py [--jobs 4] [CASE ...]

Runs each case's scenarios twice through rig.py (ENGINE=havok and ENGINE=plugin), as
parallel headless clients of one slot, and compares each scenario's end values: PASS when
the shim's are within the tolerances below of Havok's, KNOWN for differences with a ticket.
Prints one line per scenario and exits 1 on a FAIL. The environment rig.py needs on a host
without the workspace (PARALLEL, NEW_INSTANCE, BASE_PULSAR, REMOTE_REPO, PLUGIN_REPO,
EXTRA_ARGS) passes through.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
import threading
from pathlib import Path

HERE = Path(__file__).resolve().parent

# name: (first spot, scenarios, renders: injected input needs frames)
CASES = {
    "drops": (16, "crash_small,drop_large,drop_small,throw_small", False),
    "rest": (24, "wake,rest_small,drill", False),
    "characters": (27, "char_walk,char_platform,char_jetpack,char_ramp", True),
    "connector": (62, "connector", False),
    "rotor": (60, "rotor", False),
    "rover": (52, "rover_0.6_60", True),
    "parked": (52, "rover_park", True),
    "bump": (66, "bump", False),
    "mechanical": (68, "piston,door", False),
    "sensor": (69, "sensor", False),
    "warhead": (70, "warhead", False),
    "seat_ladder": (71, "char_seat,char_ladder", True),
}

# Allowed shim-Havok difference per end value, (absolute, relative); a value not listed
# must match exactly
TOLERANCE = {
    "height": (0.1, 0.001),
    "speed": (0.1, 0.0),
    "integrity": (10.0, 0.0),
    "deformed": (8, 0.0),
    "moved": (1.0, 0.0),
    "peak": (0.1, 0.0),
    "position": (0.1, 0.0),
    "travel": (0.1, 0.0),
    "half": (0.05, 0.0),
    "ratio": (0.05, 0.0),
    "seen": (0.2, 0.0),
    "climbed": (0.3, 0.0),
    "launch": (1.0, 0.05),
}

# Per scenario: the rover's drive ends on other terrain, so its height there differs
SCENARIO_TOLERANCE = {("rover_0.6_60", "height"): (0.5, 0.0)}

# Differences tracked in their own tickets: (scenario, value) -> ticket
KNOWN = {
    ("rover_park", "moved"): "#1153",
    ("rover_park", "speed"): "#1153",
    ("rover_park", "asleep"): "#1153",
    ("connector", "height"): "#1164",
    ("char_ramp", "speed"): "#1165",
    ("sensor", "height"): "#1170",
}


def end_values(text: str) -> dict:
    """Ordered scenario end lines of a probe.log: [(scenario, {name: value})]"""
    out = []
    for line in text.splitlines():
        m = re.match(r"\S+ end (\S+): (.*)", line)
        if not m:
            continue
        values = {
            k: v
            for k, v in re.findall(
                r"\b(height|speed|health|integrity|deformed|moved|ground|peak|position|travel"
                r"|half|status|ratio|switches|climbed|sitting|ladder|launch) (-?[\d.]+|\w+)",
                m.group(2),
            )
        }
        blocks = re.search(r"blocks (\d+)/(\d+)", m.group(2))
        if blocks:
            values["blocks"] = blocks.group(1)
        seen = re.search(r"seen (never|at ([\d.]+) s)", m.group(2))
        if seen:
            values["seen"] = seen.group(2) or "never"
        asleep = re.search(r"asleep (never|at [\d.]+ s)", m.group(2))
        if asleep:
            values["asleep"] = "never" if asleep.group(1) == "never" else "yes"
        out.append((m.group(1), values))
    return out


def compare(scenario: str, havok: dict, shim: dict) -> tuple[str, list[str]]:
    status, notes = "PASS", []
    for key, want in havok.items():
        got = shim.get(key)
        try:
            x, y = float(got), float(want)
            tol = SCENARIO_TOLERANCE.get((scenario, key)) or TOLERANCE.get(
                key, (0.0, 0.0)
            )
            ok = abs(x - y) <= max(tol[0], tol[1] * max(abs(x), abs(y)))
        except (TypeError, ValueError):
            ok = got == want
        if ok:
            continue
        ticket = KNOWN.get((scenario, key))
        notes.append(f"{key} {got} vs {want}" + (f" ({ticket})" if ticket else ""))
        if ticket:
            status = "KNOWN" if status == "PASS" else status
        else:
            status = "FAIL"
    return status, notes


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument(
        "--compare", action="store_true", help="only compare the results already in OUT"
    )
    parser.add_argument("cases", nargs="*", default=list(CASES))
    args = parser.parse_args()
    out = Path(os.environ["OUT"])
    jobs = [(c, e) for c in args.cases for e in ("havok", "plugin")]
    lock = threading.Lock()

    def worker(client: int) -> None:
        while True:
            with lock:
                if not jobs:
                    return
                case, engine = jobs.pop(0)
            spot, scenarios, render = CASES[case]
            env = {
                **os.environ,
                "CLIENT": str(client),
                "ENGINE": engine,
                "OUT": str(out / case / engine),
                "SCENARIOS": scenarios,
                "RAPIER_PROBE_FIRST_SPOT": str(spot),
            }
            if not render:
                env["NO_RENDER"] = "1"
            print(f"[suite] {case} {engine} on client {client}", flush=True)
            with open(out / f"{case}-{engine}.out", "w") as log:
                subprocess.run(
                    [sys.executable, str(HERE / "rig.py")],
                    env=env,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                )

    out.mkdir(parents=True, exist_ok=True)
    if args.compare:
        jobs.clear()
    threads = [threading.Thread(target=worker, args=(c,)) for c in range(args.jobs)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()

    failed = 0
    for case in args.cases:
        logs = {e: out / case / e / "probe.log" for e in ("havok", "plugin")}
        texts = {e: p.read_text() if p.exists() else "" for e, p in logs.items()}
        if "engine mismatch" in texts["havok"] + texts["plugin"]:
            print(f"FAIL  {case}: a client didn't run the engine it was meant to")
            failed += 1
            continue
        havok, shim = end_values(texts["havok"]), end_values(texts["plugin"])
        if not havok or len(havok) != len(shim):
            print(f"FAIL  {case}: {len(havok)} Havok and {len(shim)} shim results")
            failed += 1
            continue
        for (scenario, h), (_, s) in zip(havok, shim):
            status, notes = compare(scenario, h, s)
            failed += status == "FAIL"
            print(
                f"{status:5} {case}/{scenario}"
                + (f": {'; '.join(notes)}" if notes else "")
            )
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
