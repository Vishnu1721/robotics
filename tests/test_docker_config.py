"""Static safety checks for the ROS 2 dev containers (rbl-humble, rbl-jazzy).

Text checks need no Docker. When the docker CLI is available, the *effective* compose config
(after YAML anchors/merges) is checked too.
"""

import json
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
COMPOSE_FILE = ROOT / "docker/compose.yaml"
COMPOSE = COMPOSE_FILE.read_text()
DISTROS = ["humble", "jazzy"]


def dockerfile(distro: str) -> str:
    return (ROOT / f"docker/{distro}/Dockerfile").read_text()


def test_shared_anchor_is_network_none_and_both_services_use_it():
    anchor = COMPOSE.split("services:")[0]
    assert re.search(r"^\s*network_mode:\s*none\s*$", anchor, re.MULTILINE)
    assert "platform: linux/arm64" in anchor
    assert COMPOSE.count("<<: *ros-common") == len(DISTROS)


def test_repo_mounted_read_only_for_each_service():
    assert len(re.findall(r"^\s*-\s*\.\.:/ws:ro\s*$", COMPOSE, re.MULTILINE)) == len(DISTROS)


@pytest.mark.parametrize("distro", DISTROS)
def test_base_image_pinned_by_digest(distro):
    assert re.search(
        rf"^FROM ros:{distro}-ros-base@sha256:[0-9a-f]{{64}}$", dockerfile(distro), re.MULTILINE
    )


@pytest.mark.parametrize("distro", DISTROS)
def test_sim_only_ros_env(distro):
    df = dockerfile(distro)
    assert "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" in df
    assert re.search(r"ROS_DOMAIN_ID=1\b", df)
    assert "ROBOT_MODE=sim" in df
    assert f"ros-{distro}-rmw-cyclonedds-cpp" in df
    assert "COPY common/cyclonedds_lo.xml" in df and "COPY common/rbl_env.sh" in df
    code = "\n".join(ln for ln in df.splitlines() if not ln.lstrip().startswith("#"))
    assert "libboost-all-dev" not in code  # only Boost.ProgramOptions is needed


def test_compose_domain_env():
    assert re.search(r'ROS_DOMAIN_ID:\s*"1"', COMPOSE)


def test_cyclonedds_container_config_is_loopback():
    xml = (ROOT / "docker/common/cyclonedds_lo.xml").read_text()
    assert '<NetworkInterface name="lo"/>' in xml
    assert "127.0.0.1" in xml


def test_interop_probe_refuses_domain_0_and_never_sends_lowcmd():
    src = (ROOT / "docker/common/interop/lowstate_probe.cpp").read_text()
    assert "domain == 0" in src
    assert "LowCmd_" not in src  # no motor-command type referenced at all
    assert "rt/lowcmd" not in src


def test_env_script_is_distro_agnostic():
    env = (ROOT / "docker/common/rbl_env.sh").read_text()
    assert "/opt/ros/${ROS_DISTRO" in env and "jazzy" not in env.split("\n", 2)[2]


@pytest.mark.skipif(shutil.which("docker") is None, reason="docker CLI not installed")
def test_effective_compose_config_per_service():
    r = subprocess.run(
        ["docker", "compose", "-f", str(COMPOSE_FILE), "config", "--format", "json"],
        capture_output=True,
        text=True,
        timeout=60,
        check=False,
    )
    if r.returncode != 0:
        pytest.skip(f"docker compose config unavailable: {r.stderr[:200]}")
    services = json.loads(r.stdout)["services"]
    assert set(services) == set(DISTROS)
    for name, svc in services.items():
        assert svc["network_mode"] == "none", name
        assert svc["container_name"] == f"rbl-{name}"
        assert svc["environment"]["ROS_DOMAIN_ID"] == "1"
        ws = next(v for v in svc["volumes"] if v["target"] == "/ws")
        assert ws["read_only"] is True, name
