"""Multiplayer rig (SE1-0292 step 8): an isolated Magnetar dedicated server and headless
game clients that join it over DirectTransport, each process on its own physics engine,
to count how often the server corrects what a client predicts.

The server's Magnetar config and dedicated data live in ~/.se-test/<task>-ds0 (slot
rules of the workspace's testing/parallel-test-work); it runs the shared Magnetar
install's launcher read-only, with the world of rig.py and DirectTransport as a dev
folder. Client i is the slot's Pulsar instance ~/.se-test/<task>-c<i> with Remote, the
RapierProbe and DirectTransport; it joins, respawns and runs the probe's scenarios,
whose summaries add the client's prediction corrections (Corrections in the probe).

Environment, besides rig.py's (SLOT, OUT, SHIM_SO, REMOTE_REPO, BASE_PULSAR, ...):
    SERVER_ENGINE   havok, shim, or plugin (the RapierPhysics plugin's preloader loads the
                    shim, LinuxCompat keeps Havok's libHavok.so; CLIENT_ENGINES too)
    CLIENT_ENGINES  one per client, comma separated, e.g. shim,havok
    SCENARIOS       the probe's scenarios each client runs
    SERVER_SCENARIOS  the probe's scenarios the server runs once a client plays (none:
                    the server runs no probe)
    MAGNETAR        Magnetar install (~/.config/Magnetar)
    DS64            DedicatedServer64 of the Steam install
    DT_REPO         DirectTransport working copy (~/ws/se/se1/direct-transport)
Results: OUT/server.log, OUT/server/ and OUT/c<i>/ (probe.log and probe.tsv).
"""

import os
import shutil
import signal
import subprocess
import time
import traceback
from pathlib import Path

os.environ.setdefault("CLIENT", "0")
import rig  # noqa: E402 -- reads the slot and OUT from the environment

HOME = Path.home()
MAGNETAR = Path(os.environ.get("MAGNETAR", HOME / ".config/Magnetar"))
STEAM = HOME / ".steam/steam/steamapps/common"
DS64 = Path(
    os.environ.get("DS64", STEAM / "SpaceEngineersDedicatedServer/DedicatedServer64")
)
DT_REPO = Path(os.environ.get("DT_REPO", rig.WORKSPACE / "se1/direct-transport"))
SERVER_ENGINE = os.environ.get("SERVER_ENGINE", "shim")
CLIENT_ENGINES = os.environ.get("CLIENT_ENGINES", "shim").split(",")
SHIM = Path(os.environ["SHIM_SO"])
SERVER_SCENARIOS = os.environ.get("SERVER_SCENARIOS", "")
ROOT = HOME / f".se-test/{rig.TASK}-ds0"
SERVER_PORT = 28000 + 10 * rig.SLOT
STEAM_PORT = 29000 + 10 * rig.SLOT
WORLD_NAME = "RapierMP"


def alive(pid_file: Path, marker: str) -> int | None:
    try:
        pid = int(pid_file.read_text().strip())
        cmdline = Path(f"/proc/{pid}/cmdline").read_bytes()
    except (OSError, ValueError):
        return None
    return pid if marker.encode() in cmdline else None


def stop(pid_file: Path, marker: str, timeout: float = 120) -> None:
    pid = alive(pid_file, marker)
    if pid is not None:
        os.killpg(pid, signal.SIGTERM)
        deadline = time.monotonic() + timeout
        while alive(pid_file, marker) and time.monotonic() < deadline:
            time.sleep(1)
        try:
            os.killpg(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    pid_file.unlink(missing_ok=True)


def use_engine(loader_folder: Path, engine: str) -> None:
    """Puts the engine's libHavok.so into the loader's LinuxCompat copy"""
    bins = list(loader_folder.glob("GitHub/LinuxCompat-*/Bin"))
    if len(bins) != 1:
        raise SystemExit(
            f"expected one LinuxCompat copy in {loader_folder}, found {bins}"
        )
    havok = bins[0] / "libHavok.so"
    original = bins[0] / "libHavok.so.havok"
    if not original.exists():
        shutil.copy2(havok, original)
    shutil.copy2(SHIM if engine == "shim" else original, havok)


def use_plugin(sources: Path, plugins: list, engine: str, xml: str) -> None:
    """Enables the RapierPhysics plugin in a loader's config for the plugin engine"""
    if engine == "plugin":
        rig.register_source(sources, "rapier-physics", rig.PLUGIN_REPO, xml)
        plugins.append(rig.PLUGIN_ID)


def launch(command: list, cwd: Path, env: dict, log: Path, pid_file: Path, need: str):
    """Starts a game process under run-test.sh (shared test lock, RAM guard)"""
    wrapper = ["nice", "-n", "10", str(rig.PARALLEL / "run-test.sh"), need, "--"]
    line = " ".join(["exec"] + wrapper + [f"'{a}'" for a in command])
    process = subprocess.Popen(
        ["bash", "-ic", line],
        cwd=cwd,
        env={**os.environ, **env},
        stdout=open(log, "w"),
        stderr=subprocess.STDOUT,
        stdin=subprocess.DEVNULL,
        start_new_session=True,
    )
    pid_file.write_text(str(process.pid))
    return process


class Server:
    def __init__(self):
        self.config = ROOT / "magnetar"
        self.data = ROOT / "data"
        self.pid_file = ROOT / "server.pid"
        self.log = rig.OUT / "server.log"
        self.world = self.data / "Saves" / WORLD_NAME

    def prepare(self, admins: list[int]) -> None:
        if not (self.config / "Sources").exists():
            self.config.mkdir(parents=True, exist_ok=True)
            template = MAGNETAR / "Magnetar"
            shutil.copytree(template / "Sources", self.config / "Sources")
            shutil.copy(template / "config.xml", self.config / "config.xml")
            if (template / "GitHub").exists():
                shutil.copytree(template / "GitHub", self.config / "GitHub")
        rig.register_source(
            self.config / "Sources/sources.xml",
            "direct-transport",
            DT_REPO,
            "DirectTransportServer.xml",
        )
        plugins = ["direct-transport"]
        if SERVER_SCENARIOS:
            rig.register_source(
                self.config / "Sources/sources.xml",
                "rapier-probe",
                rig.HERE / "probe",
                "RapierProbe.xml",
            )
            plugins.append("rapier-probe")
        use_plugin(
            self.config / "Sources/sources.xml",
            plugins,
            SERVER_ENGINE,
            "RapierPhysicsServer.xml",
        )
        rig.write_profile(self.config, plugins)
        use_engine(self.config, SERVER_ENGINE)
        rig.make_world(self.world)
        for name in ("Sandbox.sbc", "Sandbox_config.sbc"):
            path = self.world / name
            path.write_text(
                path.read_text(encoding="utf-8").replace(
                    "<OnlineMode>OFFLINE</OnlineMode>",
                    "<OnlineMode>PUBLIC</OnlineMode>",
                ),
                encoding="utf-8",
            )
        admins_xml = "".join(f"<unsignedLong>{a}</unsignedLong>" for a in admins)
        (self.data / "SpaceEngineers-Dedicated.cfg").write_text(
            '<?xml version="1.0" encoding="utf-8"?>\n'
            '<MyConfigDedicated xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" '
            'xmlns:xsd="http://www.w3.org/2001/XMLSchema">'
            f"<IP>127.0.0.1</IP><SteamPort>{STEAM_PORT}</SteamPort>"
            f"<ServerPort>{SERVER_PORT}</ServerPort>"
            f"<Administrators>{admins_xml}</Administrators><Banned />"
            f"<ServerName>Rapier MP {rig.TASK}</ServerName>"
            f"<WorldName>{WORLD_NAME}</WorldName>"
            "<PauseGameWhenEmpty>false</PauseGameWhenEmpty>"
            "<AutoRestartEnabled>false</AutoRestartEnabled>"
            "<IgnoreLastSession>true</IgnoreLastSession>"
            "<RemoteApiEnabled>false</RemoteApiEnabled>"
            f"<LoadWorld>{self.world}</LoadWorld>"
            "</MyConfigDedicated>\n",
            encoding="utf-8",
        )

    def start(self, timeout: float = 2400) -> None:
        stop(self.pid_file, str(self.config))
        (rig.OUT / "server").mkdir(parents=True, exist_ok=True)
        for old in self.data.glob("SpaceEngineersDedicated*.log"):
            old.unlink()
        process = launch(
            [
                MAGNETAR / "MagnetarInterim.bin",
                "-multiInstance",
                "-stableLogs",
                "-noimplicitmod",
                "-consent",
                "deny",
                "-config",
                self.config,
                "-ds64",
                DS64,
                "-path",
                self.data,
            ],
            MAGNETAR,
            {
                "SE_DIRECT_TRANSPORT": "1",
                "RAPIER_PROBE_OUT": str(rig.OUT / "server"),
                "RAPIER_PROBE_SCENARIOS": SERVER_SCENARIOS,
                "RAPIER_SHIM": str(SHIM) if SERVER_ENGINE == "plugin" else "",
            },
            self.log,
            self.pid_file,
            "6",
        )
        deadline = time.monotonic() + timeout
        while "Game ready" not in self.log.read_text(errors="replace"):
            if process.poll() is not None:
                raise SystemExit(f"the server exited, see {self.log}")
            if time.monotonic() > deadline:
                raise SystemExit(f"the server did not get ready, see {self.log}")
            time.sleep(3)

    def stop(self) -> None:
        stop(self.pid_file, str(self.config), timeout=180)


class Client:
    def __init__(self, index: int, engine: str):
        self.index = index
        self.engine = engine
        self.pulsar = HOME / f".se-test/{rig.TASK}-c{index}"
        self.appdata = HOME / f".se-test/{rig.TASK}-c{index}-data"
        self.launcher = self.pulsar / "RapierInterim.bin"
        self.port = 25000 + 10 * rig.SLOT + index
        self.steam_id = 76561199500010000 + 10 * rig.SLOT + index
        self.out = rig.OUT / f"c{index}"
        self.pid_file = self.appdata / "game.pid"

    def prepare(self) -> None:
        if not self.launcher.exists():
            subprocess.run(
                [str(rig.NEW_INSTANCE), str(self.pulsar), str(rig.BASE_PULSAR)],
                check=True,
                stdout=subprocess.DEVNULL,
            )
            shutil.copy2(self.pulsar / "Interim.bin", self.launcher)
        legacy = self.pulsar / "Legacy"
        sources = legacy / "Sources/sources.xml"
        rig.register_source(sources, "remote", rig.REMOTE_REPO, "Remote.xml")
        rig.register_source(
            sources, "rapier-probe", rig.HERE / "probe", "RapierProbe.xml"
        )
        rig.register_source(
            sources, "direct-transport", DT_REPO, "DirectTransportClient.xml"
        )
        plugins = ["remote", "rapier-probe", "direct-transport"]
        use_plugin(sources, plugins, self.engine, "RapierPhysicsClient.xml")
        rig.write_profile(legacy, plugins)
        use_engine(legacy, self.engine)
        self.appdata.mkdir(parents=True, exist_ok=True)
        (self.appdata / "Remote.cfg").write_text(
            '<?xml version="1.0" encoding="utf-8"?>\n<PluginConfig><Enabled>true</Enabled>'
            f"<ListenIP>127.0.0.1</ListenIP><ListenPort>{self.port}</ListenPort>"
            "<AdminPassword>SpaceEngineers</AdminPassword></PluginConfig>\n",
            encoding="utf-8",
        )
        game_cfg = self.appdata / "SpaceEngineers.cfg"
        if not game_cfg.exists():
            shutil.copy(HOME / ".config/SpaceEngineers/SpaceEngineers.cfg", game_cfg)
        self.out.mkdir(parents=True, exist_ok=True)
        for name in ("probe.tsv", "probe.log"):
            (self.out / name).unlink(missing_ok=True)

    def start(self) -> None:
        stop(self.pid_file, str(self.appdata))
        args = [
            "-multiInstance", "-lazySteam", "-noprompt", "-noupdate", "-nosplash",
            "-stablelogs", "-sources", "--no-steam", "-appdata", self.appdata,
            "--quality", "minimal", "--resolution", "640x480", "--no-audio",
            "--headless", "--no-render", "--client-id", self.steam_id,
            "--client-name", f"probe{self.index}",
            "--connect", f"127.0.0.1:{SERVER_PORT}", *rig.EXTRA_ARGS,
        ]  # fmt: skip
        self.process = launch(
            [self.launcher, *args],
            self.pulsar,
            {
                "RAPIER_PROBE_OUT": str(self.out),
                "RAPIER_PROBE_SCENARIOS": rig.SCENARIOS,
                "RAPIER_SHIM": str(SHIM) if self.engine == "plugin" else "",
                # Each client walks its own spots, 10 spots (800 m) apart
                "RAPIER_PROBE_FIRST_SPOT": str(
                    int(os.environ.get("RAPIER_PROBE_FIRST_SPOT", "0"))
                    + 10 * self.index
                ),
                "PULSAR_NO_RENDER": "true",
            },
            self.out / "launch.log",
            self.pid_file,
            "3.7",
        )
        self.api = rig.RemoteAPI(
            f"http://127.0.0.1:{self.port}", username="admin", password="SpaceEngineers"
        )

    def respawn(self) -> None:
        """Clicks Respawn on the medical screen until the client has a live character"""
        try:
            character = self.api.get_character()
            if character.get("state") not in (None, "dead"):
                return
        except Exception:  # noqa: BLE001 -- no character yet
            pass
        try:
            screens = self.api.list_screens()
            for i, screen in enumerate(screens):
                if "Medical" in screen.get("type", ""):
                    for button in ("Respawn", "Join"):
                        try:
                            self.api.control_click(text=button, screen=i)
                            break
                        except Exception:  # noqa: BLE001 -- the other page
                            continue
                elif screen.get("type") == "MyGuiScreenMessageBox":
                    self.api.control_click(text="OK", screen=i)
        except Exception:  # noqa: BLE001 -- the API is slow while the world loads
            pass

    def done(self) -> bool:
        log = self.out / "probe.log"
        return log.exists() and "DONE" in log.read_text(errors="replace")

    def stop(self) -> None:
        stop(self.pid_file, str(self.appdata))
        log = self.appdata / "SpaceEngineers.log"
        if log.exists():
            shutil.copy(log, self.out / "SpaceEngineers.log")


def main() -> None:
    rig.OUT.mkdir(parents=True, exist_ok=True)
    server = Server()
    clients = [Client(i, e) for i, e in enumerate(CLIENT_ENGINES)]
    server.prepare([c.steam_id for c in clients])
    for c in clients:
        c.prepare()
    try:
        server.start()
        for c in clients:
            c.start()
        deadline = time.monotonic() + rig.TIMEOUT
        while time.monotonic() < deadline:
            for c in clients:
                if c.process.poll() is not None and not c.done():
                    raise SystemExit(f"client {c.index} exited, see {c.out}/launch.log")
                if not c.done():
                    c.respawn()
            if all(c.done() for c in clients):
                break
            time.sleep(3)
        else:
            print("[mp] timeout waiting for the probes", flush=True)
    except BaseException:  # noqa: BLE001
        traceback.print_exc()
    finally:
        for c in clients:
            c.stop()
        server.stop()
        for log in server.data.glob("SpaceEngineersDedicated*.log"):
            shutil.copy(log, rig.OUT / log.name)


if __name__ == "__main__":
    main()
