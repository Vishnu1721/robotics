#!/usr/bin/env python3
"""Environment verification for the RB Labs humanoid hackathon workspace.

Run:  uv run python scripts/verify_env.py [--json logs/verify_report.json]

Simulation-only: this script never connects to a robot and never sends motor commands.
DDS checks run on domain 1 bound to loopback (lo0) using a private self-test topic.
"""

# Note: no `from __future__ import annotations` (cyclonedds IDL types need real annotations).
import argparse
import importlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SIM_DOMAIN = 1
MIN_FREE_GIB = 10.0  # below this: warn
STOP_FREE_GIB = 6.0  # below this: fail, no further large downloads


@dataclass
class Check:
    name: str
    status: str  # PASS | WARN | FAIL | SKIP
    detail: str = ""


@dataclass
class Report:
    checks: list[Check] = field(default_factory=list)
    disk: dict = field(default_factory=dict)
    remaining: list[str] = field(default_factory=list)

    def add(self, name: str, status: str, detail: str = "") -> None:
        self.checks.append(Check(name, status, detail))


def run(cmd: list[str], timeout: int = 20) -> tuple[int, str]:
    try:
        p = subprocess.run(
            cmd, check=False, capture_output=True, text=True, timeout=timeout, cwd=ROOT
        )
        return p.returncode, (p.stdout or p.stderr).strip()
    except (FileNotFoundError, subprocess.TimeoutExpired) as e:
        return 127, str(e)


def du_bytes(path: Path) -> int:
    rc, out = run(["du", "-sk", str(path)], timeout=60)
    return int(out.split()[0]) * 1024 if rc == 0 and out else 0


def gib(n: float) -> str:
    return f"{n / 1024**3:.2f} GiB" if n >= 1024**3 else f"{n / 1024**2:.0f} MiB"


# ---------------------------------------------------------------- checks
def check_host(r: Report) -> None:
    arch = platform.machine()
    r.add("host.arch", "PASS" if arch == "arm64" else "WARN", f"{platform.system()} {arch}")
    rc, mem = run(["sysctl", "-n", "hw.memsize"])
    if rc == 0:
        r.add("host.memory", "PASS", gib(int(mem)))


def check_tools(r: Report) -> None:
    tools = {
        "brew": ["brew", "--version"],
        "uv": ["uv", "--version"],
        "git": ["git", "--version"],
        "docker": ["docker", "--version"],
        "node": ["node", "--version"],
        "ffmpeg": ["ffmpeg", "-version"],
        "clang": ["clang", "--version"],
        "cmake": ["cmake", "--version"],
        "ninja": ["ninja", "--version"],
    }
    for name, cmd in tools.items():
        if not shutil.which(cmd[0]):
            r.add(f"tool.{name}", "FAIL", "not found on PATH")
            continue
        rc, out = run(cmd)
        r.add(f"tool.{name}", "PASS" if rc == 0 else "FAIL", out.splitlines()[0] if out else "")
    rc, out = run(
        ["docker", "info", "--format", "{{.ServerVersion}} {{.OSType}}/{{.Architecture}}"]
    )
    if rc == 0:
        r.add("docker.daemon", "PASS", out)
    else:
        r.add("docker.daemon", "WARN", "daemon not running (needed for the ROS 2 Jazzy container)")
        r.remaining.append("Start Docker Desktop and the containers: `scripts/hackathon.sh up`.")


def check_python(r: Report) -> None:
    v = sys.version_info
    r.add("python.version", "PASS" if v[:2] == (3, 11) else "FAIL", platform.python_version())
    venv = (ROOT / ".venv").resolve()
    in_venv = Path(sys.prefix).resolve() == venv
    r.add("python.project_venv", "PASS" if in_venv else "FAIL", sys.prefix)
    pin = (
        (ROOT / ".python-version").read_text().strip()
        if (ROOT / ".python-version").exists()
        else "?"
    )
    r.add("python.pin", "PASS" if pin.startswith("3.11") else "FAIL", f".python-version={pin}")
    rc, out = run(["uv", "lock", "--check"])
    r.add(
        "uv.lock", "PASS" if rc == 0 else "FAIL", "lockfile up to date" if rc == 0 else out[-200:]
    )


def _version(mod: str) -> str:
    m = importlib.import_module(mod)
    return getattr(m, "__version__", getattr(m, "VERSION", "ok"))


def check_packages(r: Report) -> None:
    core = [
        "numpy",
        "scipy",
        "anyio",
        "httpx",
        "websockets",
        "tenacity",
        "pydantic",
        "pydantic_settings",
        "dotenv",
        "pytest",
        "pytest_asyncio",
        "robotics",
    ]
    for mod in core:
        try:
            r.add(f"pkg.core.{mod}", "PASS", str(_version(mod)))
        except Exception as e:  # noqa: BLE001
            r.add(f"pkg.core.{mod}", "FAIL", repr(e)[:150])

    extras = {
        "sim": ["mujoco"],
        "viz": ["matplotlib"],
        "unitree": ["cyclonedds", "unitree_sdk2py"],
        "vision": ["cv2", "PIL"],
        "voice": ["sounddevice", "soundfile"],
    }
    for extra, mods in extras.items():
        for mod in mods:
            try:
                r.add(f"pkg.{extra}.{mod}", "PASS", str(_version(mod)))
            except ImportError:
                r.add(f"pkg.{extra}.{mod}", "SKIP", f"optional extra '{extra}' not installed")
            except Exception as e:  # noqa: BLE001
                r.add(f"pkg.{extra}.{mod}", "FAIL", repr(e)[:150])


def check_safety_config(r: Report) -> None:
    try:
        from robotics.config import Settings

        s = Settings()
        ok = s.robot_mode == "sim" and s.unitree_domain_id != 0
        r.add(
            "safety.settings",
            "PASS" if ok else "FAIL",
            f"robot_mode={s.robot_mode} domain={s.unitree_domain_id}",
        )
    except Exception as e:  # noqa: BLE001
        r.add("safety.settings", "FAIL", f"settings rejected: {str(e)[:150]}")


def check_cyclonedds(r: Report) -> None:
    home = Path(os.environ.get("CYCLONEDDS_HOME", ROOT / ".local/cyclonedds"))
    lib = home / "lib" / "libddsc.dylib"
    r.add("dds.c_library", "PASS" if lib.exists() else "FAIL", str(lib))
    try:
        import cyclonedds  # noqa: F401
    except ImportError:
        r.add("dds.loopback_pubsub", "SKIP", "unitree extra not installed")
        return
    # Must be set before the first DomainParticipant is created.
    os.environ["CYCLONEDDS_URI"] = (ROOT / "simulation/cyclonedds_lo0.xml").as_uri()
    try:
        from dataclasses import dataclass as dc

        from cyclonedds.domain import DomainParticipant
        from cyclonedds.idl import IdlStruct
        from cyclonedds.pub import DataWriter
        from cyclonedds.sub import DataReader
        from cyclonedds.topic import Topic

        @dc
        class VerifyPing(IdlStruct, typename="rbl_verify.Ping"):
            n: int

        dp = DomainParticipant(SIM_DOMAIN)
        topic = Topic(dp, "rbl_verify_selftest", VerifyPing)
        reader, writer = DataReader(dp, topic), DataWriter(dp, topic)
        writer.write(VerifyPing(42))
        got: list[int] = []
        for _ in range(20):
            got += [s.n for s in reader.take()]
            if got:
                break
            time.sleep(0.05)
        r.add(
            "dds.loopback_pubsub",
            "PASS" if got == [42] else "FAIL",
            f"domain={SIM_DOMAIN} iface=lo0 received={got}",
        )
    except Exception as e:  # noqa: BLE001
        r.add("dds.loopback_pubsub", "FAIL", repr(e)[:200])

    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize  # noqa: F401
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_  # noqa: F401

        r.add(
            "unitree.sdk_import",
            "PASS",
            "unitree_sdk2py + unitree_hg IDL import (no channel opened)",
        )
    except Exception as e:  # noqa: BLE001
        r.add("unitree.sdk_import", "FAIL", repr(e)[:200])


def check_mujoco(r: Report) -> None:
    try:
        import mujoco
    except ImportError:
        r.add("sim.mujoco_models", "SKIP", "sim extra not installed")
        return
    base = ROOT / "sdk/unitree_mujoco/unitree_robots"
    for robot in ["g1/scene_29dof.xml", "h1/scene.xml", "h1_2/scene.xml"]:
        f = base / robot
        if not f.exists():
            r.add(f"sim.load.{robot}", "FAIL", "model file missing (run scripts/fetch_sdks.sh)")
            continue
        try:
            m = mujoco.MjModel.from_xml_path(str(f))
            d = mujoco.MjData(m)
            t0 = time.perf_counter()
            for _ in range(500):  # passive physics: ctrl left at zero, no actuation
                mujoco.mj_step(m, d)
            dt = time.perf_counter() - t0
            rtf = (500 * m.opt.timestep) / dt
            r.add(f"sim.load.{robot}", "PASS", f"nq={m.nq} nu={m.nu} realtime_factor={rtf:.0f}x")
        except Exception as e:  # noqa: BLE001
            r.add(f"sim.load.{robot}", "FAIL", repr(e)[:200])


def check_sdks(r: Report) -> None:
    lock = ROOT / "sdk/versions.tsv"
    if not lock.exists():
        r.add("sdk.lock", "FAIL", "sdk/versions.tsv missing")
        return
    rows = [ln.split("\t") for ln in lock.read_text().splitlines()[1:] if ln.strip()]
    for name, _url, ref, commit, _date in rows:
        d = ROOT / "sdk" / name
        if not (d / ".git").exists():
            r.add(f"sdk.{name}", "FAIL", "not cloned (scripts/fetch_sdks.sh)")
            continue
        _rc, head = run(["git", "-C", str(d), "rev-parse", "HEAD"])
        r.add(
            f"sdk.{name}",
            "PASS" if head == commit else "WARN",
            f"{ref} @ {head[:12]}" + ("" if head == commit else f" (pinned {commit[:12]})"),
        )
    r.add(
        "sdk.unitree_sdk2_native",
        "SKIP",
        "not supported on macOS (Linux ELF libs); built in rbl-humble/rbl-jazzy containers",
    )


SECRET_PATTERNS = [
    re.compile(rb"sk-(ant-|proj-)?[A-Za-z0-9_\-]{20,}"),
    re.compile(rb"hf_[A-Za-z0-9]{30,}"),
    re.compile(rb"AKIA[0-9A-Z]{16}"),
    re.compile(rb"-----BEGIN [A-Z ]*PRIVATE KEY-----"),
]


def check_git_and_secrets(r: Report) -> None:
    rc, _ = run(["git", "rev-parse", "--is-inside-work-tree"])
    r.add("git.repo", "PASS" if rc == 0 else "FAIL", str(ROOT))
    rc, out = run(["git", "ls-files", "--cached", "--others", "--exclude-standard"])
    files = out.splitlines() if rc == 0 else []
    env_tracked = [
        f
        for f in files
        if Path(f).name == ".env" or Path(f).name.startswith(".env.") and f != ".env.example"
    ]
    r.add(
        "git.env_ignored",
        "PASS" if not env_tracked else "FAIL",
        "no .env files committable" if not env_tracked else f"committable: {env_tracked}",
    )
    rc, _ = run(["git", "check-ignore", "-q", ".env"])
    r.add("git.env_rule", "PASS" if rc == 0 else "FAIL", ".env matched by .gitignore")
    hits = []
    for f in files:
        p = ROOT / f
        if p.is_file() and p.stat().st_size < 2_000_000:
            data = p.read_bytes()
            if any(pat.search(data) for pat in SECRET_PATTERNS):
                hits.append(f)
    r.add(
        "git.secret_scan",
        "PASS" if not hits else "FAIL",
        f"{len(files)} committable files scanned" + (f"; suspicious: {hits}" if hits else ""),
    )
    big = [f for f in files if (ROOT / f).is_file() and (ROOT / f).stat().st_size > 5_000_000]
    r.add("git.no_large_files", "PASS" if not big else "WARN", ", ".join(big) or "none > 5 MB")


def check_disk(r: Report) -> None:
    usage = shutil.disk_usage(ROOT)
    free_gib = usage.free / 1024**3
    r.disk = {
        "volume_total": gib(usage.total),
        "volume_used": gib(usage.used),
        "volume_free": gib(usage.free),
        "volume_used_pct": f"{usage.used / usage.total:.0%}",
        "project_total": gib(du_bytes(ROOT)),
        "breakdown": {
            p: gib(du_bytes(ROOT / p))
            for p in [".venv", "sdk", ".local", ".git", "src", "tests", "docs", "models"]
            if (ROOT / p).exists()
        },
    }
    raw = Path.home() / "Library/Containers/com.docker.docker/Data/vms/0/data/Docker.raw"
    if raw.exists():  # sparse file: report blocks actually allocated
        r.disk["docker_vm_disk_actual"] = gib(raw.stat().st_blocks * 512)
    if free_gib >= MIN_FREE_GIB:
        status = "PASS"
    elif free_gib >= STOP_FREE_GIB:
        status = "WARN"
    else:
        status = "FAIL"
    r.add(
        "disk.free",
        status,
        f"{free_gib:.1f} GiB free (warn < {MIN_FREE_GIB:.0f}, stop large downloads < "
        f"{STOP_FREE_GIB:.0f} GiB)",
    )
    if status != "PASS":
        r.remaining.append(
            f"Free disk is {free_gib:.1f} GiB. No large downloads below {STOP_FREE_GIB:.0f} GiB; "
            "free space before adding vendor (LimX/AgiBot) or x86 environments."
        )


ROS_CONTAINERS = {
    # distro: (base image digest pinned in docker/<distro>/Dockerfile)
    "humble": "sha256:491afb71bdb1c8c024b06e3b70acda5fa6d33a012c17a70c642cd3703b58e4dc",
    "jazzy": "sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c",
}


def check_ros_container(r: Report, distro: str, run_selftest: bool = True) -> None:
    """Checks for the persistent rbl-<distro> dev container (see scripts/rosdev.sh)."""
    ctr, image, p = f"rbl-{distro}", f"rbl/{distro}-dev:0.1", distro
    up_cmd = f"`scripts/rosdev.sh {distro} up`"
    rc, _ = run(["docker", "info"])
    if rc != 0:
        r.add(f"{p}.container", "WARN", f"Docker daemon not running: {up_cmd}")
        return
    rc, out = run(["docker", "image", "inspect", image, "--format", "{{.Architecture}}"])
    if rc != 0:
        r.add(f"{p}.image", "WARN", f"{image} not built: `scripts/rosdev.sh {distro} build`")
        r.remaining.append(f"Build the {distro} image: `scripts/rosdev.sh {distro} build`.")
        return
    r.add(f"{p}.image", "PASS" if out == "arm64" else "FAIL", f"{image} arch={out}")
    digest = ROS_CONTAINERS[distro]
    dockerfile = (ROOT / f"docker/{distro}/Dockerfile").read_text()
    r.add(
        f"{p}.base_pinned",
        "PASS" if digest in dockerfile else "WARN",
        f"ros:{distro}-ros-base@{digest[:19]}…",
    )
    fmt = "{{.State.Running}}|{{.HostConfig.NetworkMode}}|{{.HostConfig.RestartPolicy.Name}}"
    rc, out = run(["docker", "inspect", ctr, "--format", fmt])
    if rc != 0:
        r.add(f"{p}.container", "WARN", f"container missing: {up_cmd}")
        r.remaining.append(f"Start the {distro} container: {up_cmd}.")
        return
    running, netmode, restart = out.split("|")
    r.add(
        f"{p}.container",
        "PASS" if running == "true" else "WARN",
        f"{ctr} running={running} restart={restart}",
    )
    r.add(
        f"{p}.network_none",
        "PASS" if netmode == "none" else "FAIL",
        f"network_mode={netmode} (no route to physical robots)",
    )
    if running != "true":
        r.remaining.append(f"Start the {distro} container: {up_cmd}.")
        return
    rc, _ = run(["docker", "exec", ctr, "sh", "-c", "touch /ws/.rw_probe"])
    r.add(
        f"{p}.repo_readonly",
        "PASS" if rc != 0 else "FAIL",
        "/ws mounted read-only (macOS .venv/sdk protected)",
    )
    artifacts = {
        f"{p}.unitree_sdk2_built": "/opt/rbl/unitree_sdk2/lib/libunitree_sdk2.a",
        f"{p}.interop_probe_built": "/opt/rbl/build/interop/rbl_lowstate_probe",
        f"{p}.unitree_ros2_built": "/opt/rbl/colcon/install/unitree_hg/share/unitree_hg/package.xml",
    }
    missing = False
    for name, path in artifacts.items():
        rc, _ = run(["docker", "exec", ctr, "test", "-e", path])
        missing |= rc != 0
        r.add(name, "PASS" if rc == 0 else "FAIL", path if rc == 0 else "missing")
    if missing:
        r.remaining.append(f"Build the workspace: `scripts/rosdev.sh {distro} build-ws`.")
    if not run_selftest:
        r.add(f"{p}.selftest", "SKIP", "--no-selftest")
        return
    rc, out = run(
        [
            "docker",
            "exec",
            ctr,
            "bash",
            "-c",
            "source /etc/rbl/rbl_env.sh && python3 /ws/docker/common/ros2_selftest.py",
        ],
        timeout=300,
    )
    try:
        report = json.loads(out.strip().splitlines()[-1])
    except (ValueError, IndexError):
        r.add(f"{p}.selftest", "FAIL", f"no JSON summary (rc={rc}): {out[-200:]}")
        return
    for res in report["results"]:
        r.add(f"{p}.{res['name']}", res["status"], res["detail"])


# ---------------------------------------------------------------- main
def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", type=Path, help="write a JSON report to this path")
    ap.add_argument("--no-container", action="store_true", help="skip ROS 2 container checks")
    ap.add_argument(
        "--distro",
        choices=["humble", "jazzy", "all"],
        default="all",
        help="which ROS 2 container(s) to check (default: all)",
    )
    ap.add_argument("--no-selftest", action="store_true", help="skip in-container ROS 2 self-test")
    args = ap.parse_args()

    r = Report()
    checks = [
        check_host,
        check_tools,
        check_python,
        check_packages,
        check_safety_config,
        check_cyclonedds,
        check_mujoco,
        check_sdks,
        check_git_and_secrets,
    ]
    if not args.no_container:
        for distro in ROS_CONTAINERS if args.distro == "all" else [args.distro]:
            checks.append(
                lambda rep, d=distro: check_ros_container(rep, d, run_selftest=not args.no_selftest)
            )
    checks.append(check_disk)
    for fn in checks:
        try:
            fn(r)
        except Exception as e:  # noqa: BLE001
            r.add(getattr(fn, "__name__", "check"), "FAIL", f"checker crashed: {e!r}"[:200])

    r.remaining += [
        (
            "LimX Oli: not installed (by request). limxsdk aarch64 wheel imports in Humble; full sim "
            "is x86_64-only. See docs/HACKATHON_SETUP.md §3."
        ),
        (
            "AgiBot A3: not installed (by request). Native sim needs Humble + Rust + CMake>=3.28; "
            "pins mujoco-core 4.0.1; SONIC is x86. See docs/HACKATHON_SETUP.md §3."
        ),
        "unitree_mujoco C++ simulator not built (Linux GUI); use the Python sim on macOS.",
        (
            "Optional extras vision/voice are locked but not installed: "
            "`uv sync --extra sim --extra unitree --extra viz --extra vision --extra voice`."
        ),
    ]

    icon = {"PASS": "✅", "WARN": "⚠️ ", "FAIL": "❌", "SKIP": "⏭️ "}
    width = max(len(c.name) for c in r.checks)
    print(f"\nEnvironment verification: {ROOT}\n" + "-" * 80)
    for c in r.checks:
        print(f"{icon[c.status]} {c.status:<4} {c.name:<{width}}  {c.detail}")
    counts = {s: sum(c.status == s for c in r.checks) for s in icon}
    print("-" * 80)
    print("Summary: " + "  ".join(f"{k}={v}" for k, v in counts.items()))
    print("\nDisk usage:")
    for k, v in r.disk.items():
        if k != "breakdown":
            print(f"  {k:<16} {v}")
    for k, v in r.disk.get("breakdown", {}).items():
        print(f"    {k:<14} {v}")
    print("\nRemaining requirements:")
    for item in r.remaining:
        print(f"  - {item}")

    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(
            json.dumps(
                {
                    "checks": [asdict(c) for c in r.checks],
                    "disk": r.disk,
                    "remaining": r.remaining,
                    "summary": counts,
                },
                indent=2,
            )
        )
        print(f"\nJSON report: {args.json}")
    return 1 if counts["FAIL"] else 0


if __name__ == "__main__":
    sys.exit(main())
