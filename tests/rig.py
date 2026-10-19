"""In-game comparison rig for havok-shim (SE1-0292).

Runs an isolated headless Pulsar client (slot rules of the workspace's
testing/parallel-test-work) on the Remote suite's Earth planet world, with either the
game's Havok (LinuxCompat's own libHavok.so) or a havok-shim build swapped into the
instance's LinuxCompat copy, and lets the RapierProbe test plugin (tests/probe) run its
scenarios. Results land in OUT: probe.tsv, probe.log, the game log and the launch log.

    SLOT=10 ENGINE=shim SHIM_SO=native/havok-shim/target/release/libHavok.so \\
        SCENARIOS=drop_small,drop_large OUT=<dir> \\
        ~/ws/se/se1/plugins/remote/skills/se-remote/.venv/bin/python tests/rig.py

ENGINE=havok runs the real Havok. ENGINE=plugin leaves LinuxCompat's libHavok.so alone and
enables the RapierPhysics client plugin from PLUGIN_REPO (this repository by default), whose
preloader loads SHIM_SO (passed as RAPIER_SHIM): the plugin's own packaging (step 9). A
SHIM_SO that doesn't exist checks the fallback to Havok. On a host without the workspace, PARALLEL, NEW_INSTANCE,
BASE_PULSAR and REMOTE_REPO point at copies of the slot scripts, the instance script, a
Pulsar folder to copy and the Remote plugin. The client renders headless (injected input needs
frames) unless NO_RENDER=1. Built from the SE1-0056 spike 1 rig.
"""

from __future__ import annotations

import os
import re
import shutil
import signal
import subprocess
import sys
import time
import traceback
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

HOME = Path.home()
HERE = Path(__file__).resolve().parent
WORKSPACE = Path(os.environ.get("SE_WORKSPACE", HOME / "ws/se"))
PARALLEL = Path(os.environ.get("PARALLEL", WORKSPACE / "testing/parallel-test-work"))
NEW_INSTANCE = Path(
    os.environ.get(
        "NEW_INSTANCE",
        WORKSPACE / "testing/pulsar-dev-instances/new-pulsar-instance.sh",
    )
)
BASE_PULSAR = Path(os.environ.get("BASE_PULSAR", HOME / ".config/Pulsar"))
REMOTE_REPO = Path(os.environ.get("REMOTE_REPO", WORKSPACE / "se1/plugins/remote"))
PLUGIN_REPO = Path(os.environ.get("PLUGIN_REPO", HERE.parent))
PLUGIN_ID = "95E6048F-6DC8-4821-B36F-E277952CBC51"  # RapierPhysicsClient.xml
EXTRA_ARGS = os.environ.get("EXTRA_ARGS", "").split()

sys.path.insert(0, str(REMOTE_REPO / "skills/se-remote"))
from se_remote import RemoteAPI  # noqa: E402

SLOT = int(os.environ["SLOT"])
TASK = (HOME / f".se-test/slots/{SLOT}/owner").read_text().strip()
CLIENT = int(os.environ.get("CLIENT", "0"))
PULSAR = HOME / f".se-test/{TASK}-c{CLIENT}"
APPDATA = HOME / f".se-test/{TASK}-c{CLIENT}-data"
PORT = 25000 + 10 * SLOT + CLIENT
CLIENT_ID = 76561199500010000 + 10 * SLOT + CLIENT
LAUNCHER = PULSAR / "RapierInterim.bin"
WORLD = APPDATA / "Saves/tests/RapierProbe"
ENGINE = os.environ.get("ENGINE", "shim")
OUT = Path(os.environ["OUT"])
SCENARIOS = os.environ.get("SCENARIOS", "drop_small")
TIMEOUT = float(os.environ.get("TIMEOUT", "900"))


def register_source(sources: Path, name: str, folder: Path, file: str) -> None:
    tree = ET.parse(sources)
    local = tree.getroot().find("LocalPluginSources")
    if local is None:
        local = ET.SubElement(tree.getroot(), "LocalPluginSources")
    for plugin in local.findall("LocalPlugin"):
        if plugin.findtext("Name") == name:
            local.remove(plugin)
    plugin = ET.SubElement(local, "LocalPlugin")
    for tag, value in (
        ("Name", name),
        ("Folder", str(folder)),
        ("File", file),
        ("Enabled", "true"),
    ):
        ET.SubElement(plugin, tag).text = value
    tree.write(sources, encoding="utf-8", xml_declaration=True)


def write_profile(folder: Path, ids: list[str]) -> None:
    folders = "".join(
        f"<LocalFolderConfig><Id>{i}</Id><DebugBuild>false</DebugBuild></LocalFolderConfig>"
        for i in ids
    )
    (folder / "Profiles").mkdir(exist_ok=True)
    (folder / "Profiles/Current.xml").write_text(
        '<?xml version="1.0" encoding="utf-8"?>\n'
        '<Profile xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" '
        'xmlns:xsd="http://www.w3.org/2001/XMLSchema">'
        f"<Name>Current</Name><GitHub /><DevFolder>{folders}</DevFolder>"
        "<Local /><Mods /></Profile>\n",
        encoding="utf-8",
    )


def make_world(target: Path) -> None:
    if target.exists():
        shutil.rmtree(target)
    target.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(
        REMOTE_REPO / "Worlds/RemoteAPITestEarthPlanet.zip"
    ) as archive:
        archive.extractall(target.parent)
    (target.parent / "RemoteAPITestEarthPlanet").rename(target)
    for name in ("Sandbox.sbc", "Sandbox_config.sbc"):
        path = target / name
        text = path.read_text(encoding="utf-8")
        for key, value in {
            "SessionName": "RapierProbe",
            "GameMode": "Creative",
            "OnlineMode": "OFFLINE",
            "AutoSaveInMinutes": "0",
            "TrashRemovalEnabled": "false",
            "EnableSunRotation": "false",
        }.items():
            text = re.sub(rf"<{key}>[^<]*</{key}>", f"<{key}>{value}</{key}>", text)
        path.write_text(text, encoding="utf-8")


def alive(pid_file: Path) -> int | None:
    try:
        pid = int(pid_file.read_text().strip())
        cmdline = Path(f"/proc/{pid}/cmdline").read_bytes()
    except (OSError, ValueError):
        return None
    return pid if str(APPDATA).encode() in cmdline else None


def stop(pid_file: Path) -> None:
    pid = alive(pid_file)
    if pid is not None:
        os.killpg(pid, signal.SIGTERM)
        deadline = time.monotonic() + 60
        while alive(pid_file) and time.monotonic() < deadline:
            time.sleep(1)
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    pid_file.unlink(missing_ok=True)


def setup() -> None:
    if not LAUNCHER.exists():
        subprocess.run(
            [
                str(NEW_INSTANCE),
                str(PULSAR),
                str(BASE_PULSAR),
            ],
            check=True,
            stdout=subprocess.DEVNULL,
        )
        shutil.copy2(PULSAR / "Interim.bin", LAUNCHER)
    legacy = PULSAR / "Legacy"
    register_source(legacy / "Sources/sources.xml", "remote", REMOTE_REPO, "Remote.xml")
    register_source(
        legacy / "Sources/sources.xml",
        "rapier-probe",
        HERE / "probe",
        "RapierProbe.xml",
    )
    plugins = ["remote", "rapier-probe"]
    if ENGINE == "plugin":
        register_source(
            legacy / "Sources/sources.xml",
            "rapier-physics",
            PLUGIN_REPO,
            "RapierPhysicsClient.xml",
        )
        plugins.append(PLUGIN_ID)
    write_profile(legacy, plugins)
    bins = list(legacy.glob("GitHub/LinuxCompat-*/Bin"))
    if len(bins) != 1:
        raise SystemExit(f"expected one LinuxCompat copy, found {bins}")
    havok = bins[0] / "libHavok.so"
    original = bins[0] / "libHavok.so.havok"
    if not original.exists():
        shutil.copy2(havok, original)
    shutil.copy2(original if ENGINE != "shim" else Path(os.environ["SHIM_SO"]), havok)

    APPDATA.mkdir(parents=True, exist_ok=True)
    # RAPIER_PARAMS="MotorGain=1000,AxleFriction=2": the plugin's settings (ClientPlugin/Config.cs)
    storage = APPDATA / "Storage/RapierPhysics.cfg"
    storage.unlink(missing_ok=True)
    if ENGINE == "plugin" and os.environ.get("RAPIER_PARAMS"):
        storage.parent.mkdir(parents=True, exist_ok=True)
        fields = (kv.split("=", 1) for kv in os.environ["RAPIER_PARAMS"].split(","))
        storage.write_text(
            '<?xml version="1.0" encoding="utf-8"?>\n<Config>'
            + "".join(f"<{k}>{v}</{k}>" for k, v in fields)
            + "</Config>\n",
            encoding="utf-8",
        )
    (APPDATA / "Remote.cfg").write_text(
        '<?xml version="1.0" encoding="utf-8"?>\n<PluginConfig xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" '
        'xmlns:xsd="http://www.w3.org/2001/XMLSchema">\n  <Enabled>true</Enabled>\n  <ListenIP>127.0.0.1</ListenIP>\n'
        f"  <ListenPort>{PORT}</ListenPort>\n  <AdminPassword>SpaceEngineers</AdminPassword>\n</PluginConfig>\n",
        encoding="utf-8",
    )
    game_cfg = APPDATA / "SpaceEngineers.cfg"
    if not game_cfg.exists():
        shutil.copy(HOME / ".config/SpaceEngineers/SpaceEngineers.cfg", game_cfg)
    # The world has experimental settings; with ExperimentalMode off the game stops at a prompt
    text = game_cfg.read_text(encoding="utf-8")
    game_cfg.write_text(
        re.sub(
            r"(<Key>ExperimentalMode</Key>\s*<Value>\s*<Value[^>]*>)False",
            r"\1True",
            text,
        ),
        encoding="utf-8",
    )
    make_world(WORLD)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    setup()
    pid_file = APPDATA / "game.pid"
    stop(pid_file)
    for name in ("probe.tsv", "probe.log"):
        (OUT / name).unlink(missing_ok=True)
    game_log = APPDATA / "SpaceEngineers.log"
    game_log.unlink(missing_ok=True)
    args = [
        "-multiInstance", "-lazySteam", "-noprompt", "-noupdate", "-nosplash", "-stablelogs", "-sources",
        "--no-steam", "-appdata", str(APPDATA), "--quality", "minimal", "--resolution", "640x480",
        "--no-audio", "--headless", "--client-id", str(CLIENT_ID), *EXTRA_ARGS,
    ]  # fmt: skip
    env = {
        **os.environ,
        "RAPIER_PROBE_OUT": str(OUT),
        "RAPIER_PROBE_SCENARIOS": SCENARIOS,
        "RAPIER_SHIM": os.environ.get("SHIM_SO", "") if ENGINE == "plugin" else "",
    }
    if os.environ.get("NO_RENDER") == "1":
        args.append("--no-render")
        env["PULSAR_NO_RENDER"] = "true"
    need = "3.7" if os.environ.get("NO_RENDER") == "1" else "5.5"
    # RIG_BENCH=1: started by run-bench.sh, which holds the exclusive test lock and checked
    # the RAM already; run-test.sh would wait for that lock forever, and nice skews timings
    if os.environ.get("RIG_BENCH") == "1":
        wrapper = []
    else:
        wrapper = ["nice", "-n", "10", str(PARALLEL / "run-test.sh"), need, "--"]
    # bash -ic: the interactive profile exports the GitHub token Pulsar uses for downloads
    command = " ".join(["exec"] + wrapper + [str(LAUNCHER)] + [f"'{a}'" for a in args])
    pulsar_log = PULSAR / "Legacy/info.log"
    log_start = (
        len(pulsar_log.read_text(errors="replace")) if pulsar_log.exists() else 0
    )

    def build_failed() -> bool:
        text = pulsar_log.read_text(errors="replace") if pulsar_log.exists() else ""
        # Pulsar may start a new log
        return "Failed to build" in text[log_start if len(text) >= log_start else 0 :]

    process = subprocess.Popen(
        ["bash", "-ic", command],
        cwd=PULSAR,
        env=env,
        stdout=open(OUT / "launch.log", "w"),
        stderr=subprocess.STDOUT,
        stdin=subprocess.DEVNULL,
        start_new_session=True,
    )
    pid_file.write_text(str(process.pid))
    try:
        api = RemoteAPI(
            f"http://127.0.0.1:{PORT}", username="admin", password="SpaceEngineers"
        )
        deadline = time.monotonic() + 2400
        while True:
            if build_failed():
                raise SystemExit("a plugin failed to build, see Legacy/info.log")
            if process.poll() is not None:
                raise SystemExit("client exited before the Remote API came up")
            if time.monotonic() > deadline:
                raise SystemExit("timeout waiting for the Remote API")
            try:
                if api.ping():
                    break
            except Exception:  # noqa: BLE001
                time.sleep(3)
        time.sleep(5)
        try:
            api.load(str(WORLD))
        except Exception:  # noqa: BLE001 -- the load outlives the HTTP timeout
            pass
        log = OUT / "probe.log"
        deadline = time.monotonic() + TIMEOUT
        while time.monotonic() < deadline:
            if build_failed():
                print("[rig] a plugin failed to build, see Legacy/info.log", flush=True)
                break
            if process.poll() is not None:
                print(f"[rig] client exited ({process.returncode})", flush=True)
                break
            if log.exists() and "DONE" in log.read_text():
                break
            time.sleep(3)
        else:
            print("[rig] timeout waiting for the probe", flush=True)
    except BaseException:  # noqa: BLE001
        traceback.print_exc()
    finally:
        stop(pid_file)
        if game_log.exists():
            shutil.copy(game_log, OUT / "SpaceEngineers.log")
        check_engine()


def check_engine() -> None:
    """Notes in probe.log when the client didn't run the engine it was meant to: the shim
    prints "[havok-shim]" when it loads, the game's Havok doesn't."""
    launch = OUT / "launch.log"
    loaded = launch.exists() and "[havok-shim]" in launch.read_text(errors="replace")
    expected = ENGINE == "shim" or (
        ENGINE == "plugin" and Path(os.environ.get("SHIM_SO", "")).is_file()
    )
    if loaded != expected:
        message = f"engine mismatch: ENGINE={ENGINE}, shim loaded {loaded}"
        print(f"[rig] {message}", flush=True)
        with open(OUT / "probe.log", "a") as f:
            f.write(message + "\n")


if __name__ == "__main__":
    main()
