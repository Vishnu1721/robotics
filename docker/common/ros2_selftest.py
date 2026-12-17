#!/usr/bin/env python3
"""ROS 2 + Cyclone DDS self-test. Runs INSIDE rbl-jazzy or rbl-humble (Python >= 3.10).

    docker exec rbl-humble bash -lc 'source /etc/rbl/rbl_env.sh && python3 /ws/docker/common/ros2_selftest.py'

Checks (all on DDS domain 1, loopback only, simulation-only):
  safety       container has no network except loopback; ROS_DOMAIN_ID != 0
  rmw          RMW is rmw_cyclonedds_cpp
  nodes        C++ node discovered by a Python node
  pub/sub      C++ talker → Python subscriber, Python publisher → C++ listener
  service      Python client → C++ add_two_ints_server
  action       Python action client ↔ Python action server in a separate process (Fibonacci)
  unitree msgs unitree_go / unitree_hg / unitree_api Python + C++ typesupport present
  interop      unitree_sdk2 C++ (bundled CycloneDDS 0.10.2) publishes a synthetic LowState_
               (state only, never LowCmd) → ROS 2 subscriber receives /lowstate

Last stdout line is a JSON summary. Exit code 1 if any check fails.
"""

import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

PROBE = "/opt/rbl/build/interop/rbl_lowstate_probe"
RESULTS: list[dict] = []


def record(name: str, ok: bool | None, detail: str = "") -> None:
    status = "PASS" if ok else ("SKIP" if ok is None else "FAIL")
    RESULTS.append({"name": name, "status": status, "detail": detail})
    print(f"{status:<4} {name:<28} {detail}", flush=True)


def spawn(cmd: list[str], env: dict | None = None) -> subprocess.Popen:
    return subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env=env or os.environ.copy(),
        start_new_session=True,
    )


def stop(p: subprocess.Popen) -> str:
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    return p.stdout.read() if p.stdout else ""


def env_without_ros_libs() -> dict:
    """Unitree SDK binaries must use their bundled CycloneDDS 0.10.2, not ROS's 0.10.5."""
    env = os.environ.copy()
    env.pop("LD_LIBRARY_PATH", None)
    return env


def cli_lists(kind: str, name: str) -> tuple[bool, str]:
    """`ros2 <kind> list` (the CLI you'd use while debugging) contains `name`?

    `--no-daemon` avoids a stale ros2 daemon cache; `ros2 action list` doesn't accept it.
    """
    cmd = ["ros2", kind, "list"] + ([] if kind == "action" else ["--no-daemon"])
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=30, check=False)
    return (
        name in r.stdout.split(),
        f"ros2 {kind} list → {name} {'found' if name in r.stdout.split() else 'MISSING'}",
    )


# ------------------------------------------------------------------ action server role
def run_action_server() -> None:
    import rclpy
    from example_interfaces.action import Fibonacci
    from rclpy.action import ActionServer
    from rclpy.node import Node

    class FibServer(Node):
        def __init__(self):
            super().__init__("rbl_fib_server")
            self._srv = ActionServer(self, Fibonacci, "rbl_fibonacci", self.execute)

        def execute(self, goal_handle):
            seq = [0, 1]
            fb = Fibonacci.Feedback()
            for i in range(1, goal_handle.request.order):
                seq.append(seq[i] + seq[i - 1])
                fb.sequence = seq
                goal_handle.publish_feedback(fb)
                time.sleep(0.05)
            goal_handle.succeed()
            res = Fibonacci.Result()
            res.sequence = seq
            return res

    rclpy.init()
    node = FibServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


# ------------------------------------------------------------------ main test
def spin_until(node, predicate, timeout: float) -> bool:
    import rclpy

    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if predicate():
            return True
    return False


def main() -> int:
    # ---- safety
    up = sorted(  # interfaces with IFF_UP set (kernel tunnel stubs exist but are down)
        p.name
        for p in Path("/sys/class/net").iterdir()
        if (p / "flags").is_file() and int((p / "flags").read_text(), 16) & 0x1
    )
    record("safety.network_loopback_only", up == ["lo"], f"interfaces up: {up}")
    dom = os.environ.get("ROS_DOMAIN_ID", "0")
    record("safety.domain_not_0", dom not in ("", "0"), f"ROS_DOMAIN_ID={dom}")
    record(
        "safety.robot_mode",
        os.environ.get("ROBOT_MODE") == "sim",
        f"ROBOT_MODE={os.environ.get('ROBOT_MODE')}",
    )

    import rclpy
    from example_interfaces.srv import AddTwoInts
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String

    rclpy.init()
    node = Node("rbl_selftest")

    # ---- rmw
    rmw = rclpy.get_rmw_implementation_identifier()
    record("rmw.cyclonedds", rmw == "rmw_cyclonedds_cpp", rmw)

    # ---- C++ talker → Python subscriber, + node discovery
    got: list[str] = []
    sub = node.create_subscription(String, "chatter", lambda m: got.append(m.data), 10)
    talker = spawn(["ros2", "run", "demo_nodes_cpp", "talker"])
    ok = spin_until(node, lambda: len(got) >= 3, 20)
    record("pubsub.cpp_to_py", ok, f"received {len(got)} msgs, last={got[-1] if got else None!r}")
    names = node.get_node_names()
    record("nodes.discovery", "talker" in names, f"nodes={sorted(names)}")
    record("cli.topic_list", *cli_lists("topic", "/chatter"))
    record("cli.node_list", *cli_lists("node", "/talker"))
    stop(talker)
    node.destroy_subscription(sub)

    # ---- Python publisher → C++ listener
    listener = spawn(["ros2", "run", "demo_nodes_cpp", "listener"])
    pub = node.create_publisher(String, "chatter", 10)
    msg = String(data="rbl-selftest-py")
    end = time.monotonic() + 15
    while time.monotonic() < end and pub.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
    matched = pub.get_subscription_count()
    for _ in range(10):
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.1)
    time.sleep(0.5)
    out = stop(listener)
    record(
        "pubsub.py_to_cpp",
        "rbl-selftest-py" in out,
        f"subscribers_matched={matched} listener_heard={'rbl-selftest-py' in out}",
    )
    node.destroy_publisher(pub)

    # ---- service: Python client → C++ server
    server = spawn(["ros2", "run", "demo_nodes_cpp", "add_two_ints_server"])
    cli = node.create_client(AddTwoInts, "add_two_ints")
    if cli.wait_for_service(timeout_sec=15):
        fut = cli.call_async(AddTwoInts.Request(a=2, b=3))
        spin_until(node, fut.done, 10)
        res = fut.result().sum if fut.done() and fut.result() else None
        record("service.add_two_ints", res == 5, f"2 + 3 = {res}")
        record("cli.service_list", *cli_lists("service", "/add_two_ints"))
    else:
        record("service.add_two_ints", False, "service not available")
    stop(server)
    node.destroy_client(cli)

    # ---- action: separate-process Python server
    from example_interfaces.action import Fibonacci

    asrv = spawn([sys.executable, __file__, "--action-server"])
    ac = ActionClient(node, Fibonacci, "rbl_fibonacci")
    feedback: list[list[int]] = []
    if ac.wait_for_server(timeout_sec=15):
        record("cli.action_list", *cli_lists("action", "/rbl_fibonacci"))
        gfut = ac.send_goal_async(
            Fibonacci.Goal(order=6),
            feedback_callback=lambda f: feedback.append(list(f.feedback.sequence)),
        )
        spin_until(node, gfut.done, 10)
        gh = gfut.result()
        if gh and gh.accepted:
            rfut = gh.get_result_async()
            spin_until(node, rfut.done, 15)
            seq = list(rfut.result().result.sequence) if rfut.done() else None
            record(
                "action.fibonacci",
                seq == [0, 1, 1, 2, 3, 5, 8] and len(feedback) > 0,
                f"result={seq} feedback_msgs={len(feedback)}",
            )
        else:
            record("action.fibonacci", False, "goal rejected")
    else:
        record("action.fibonacci", False, "action server not available")
    stop(asrv)
    ac.destroy()

    # ---- Unitree ROS 2 message packages
    try:
        import unitree_api.msg  # noqa: F401
        import unitree_go.msg  # noqa: F401
        from unitree_hg.msg import LowCmd, LowState  # noqa: F401

        n_motor = len(LowState().motor_state)
        record(
            "unitree_ros2.py_msgs", True, f"unitree_go/hg/api import; hg LowState motors={n_motor}"
        )
    except Exception as e:  # noqa: BLE001
        record("unitree_ros2.py_msgs", False, repr(e)[:150])
    r = subprocess.run(
        ["ros2", "interface", "show", "unitree_hg/msg/LowState"],
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )
    record(
        "unitree_ros2.interface_show",
        r.returncode == 0 and "motor_state" in r.stdout,
        "ros2 interface show unitree_hg/msg/LowState",
    )

    # ---- interop: unitree_sdk2 C++ (CycloneDDS 0.10.2) → ROS 2 (Jazzy 0.10.5 / Humble 0.10.x)
    if not Path(PROBE).exists():
        record("interop.unitree_sdk2_to_ros2", None, "probe not built (build_workspace.sh interop)")
    else:
        from unitree_hg.msg import LowState

        for label, env in (
            ("isolated_libs", env_without_ros_libs()),
            ("mixed_libs_ros_sourced", os.environ.copy()),
        ):
            samples: list[tuple[int, int]] = []
            s = node.create_subscription(
                LowState,
                "lowstate",
                lambda m, acc=samples: acc.append((m.tick, m.mode_machine)),
                qos_profile_sensor_data,
            )
            probe = spawn([PROBE, "1", "100"], env=env)
            spin_until(node, lambda acc=samples: len(acc) >= 5, 15)
            out = stop(probe)
            ok = len(samples) >= 5 and all(mm == 42 for _, mm in samples)
            detail = f"received={len(samples)} marker_ok={ok}"
            if label == "isolated_libs":
                record("interop.unitree_sdk2_to_ros2", ok, detail)
            else:  # informational: documents behaviour when ROS's libddsc is preloaded
                record(
                    "interop.mixed_libs_info",
                    True,
                    detail + f" (probe rc={probe.returncode}; {out.strip()[-60:]!r})",
                )
            node.destroy_subscription(s)
            time.sleep(0.5)

    node.destroy_node()
    rclpy.try_shutdown()

    counts = {k: sum(r["status"] == k for r in RESULTS) for k in ("PASS", "FAIL", "SKIP")}
    print(json.dumps({"summary": counts, "results": RESULTS}))
    return 1 if counts["FAIL"] else 0


if __name__ == "__main__":
    if "--action-server" in sys.argv:
        run_action_server()
    else:
        sys.exit(main())
