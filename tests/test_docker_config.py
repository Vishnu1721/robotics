"""Static safety checks for the ROS 2 Jazzy container configuration (no Docker needed)."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
COMPOSE = (ROOT / "docker/compose.yaml").read_text()
DOCKERFILE = (ROOT / "docker/jazzy/Dockerfile").read_text()


def test_container_has_no_network():
    assert re.search(r"^\s*network_mode:\s*none\s*$", COMPOSE, re.MULTILINE)


def test_repo_mounted_read_only():
    assert re.search(r"^\s*-\s*\.\.:/ws:ro\s*$", COMPOSE, re.MULTILINE)


def test_base_image_pinned_by_digest_arm64():
    assert re.search(r"^FROM ros:jazzy-ros-base@sha256:[0-9a-f]{64}$", DOCKERFILE, re.MULTILINE)
    assert "platform: linux/arm64" in COMPOSE


def test_sim_only_ros_env():
    assert "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" in DOCKERFILE
    assert re.search(r"ROS_DOMAIN_ID=1\b", DOCKERFILE)
    assert "ROBOT_MODE=sim" in DOCKERFILE
    assert re.search(r'ROS_DOMAIN_ID:\s*"1"', COMPOSE)


def test_cyclonedds_container_config_is_loopback():
    xml = (ROOT / "docker/jazzy/cyclonedds_lo.xml").read_text()
    assert '<NetworkInterface name="lo"/>' in xml
    assert "127.0.0.1" in xml


def test_interop_probe_refuses_domain_0_and_never_sends_lowcmd():
    src = (ROOT / "docker/jazzy/interop/lowstate_probe.cpp").read_text()
    assert "domain == 0" in src
    assert "LowCmd_" not in src  # no motor-command type referenced at all
    assert "rt/lowcmd" not in src
