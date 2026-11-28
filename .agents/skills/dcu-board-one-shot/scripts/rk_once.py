"""RK side of a bounded WG3 production DriverModule single shot."""

import contextlib
import fcntl
import hashlib
import json
import os
import re
import shlex
import signal
import socket
import struct
import subprocess as sp
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

CLI = "/opt/etherlab/bin/ethercat"
CFG = Path("src/module/driver_module/cfg/wg3.yaml")
CONTRACT = Path("build/src/module/driver_module/generator/generated/protocol/ethercat")
LAYOUT = "\u5468\u671f\u5e03\u5c40.json"
ESI = "HPM_ENCOS_4CAN_28AXIS_IMU.xml"
RUNTIME = {
    "aimrt_main": "build/install/bin/aimrt_main",
    "libaimrt_ros2_plugin.so": "build/install/bin/libaimrt_ros2_plugin.so",
    "libpkg.so": "build/libpkg.so",
}


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def emit(key, value):
    print(key, json.dumps(value, ensure_ascii=False), flush=True)


def ec(*args, timeout=3):
    return sp.check_output([CLI, *args], timeout=timeout)


def require_idle(slaves=1):
    master = ec("master").decode()
    print(master, flush=True)
    require(re.search(r"(?m)^\s*Phase: Idle\s*$", master)
            and re.search(r"(?m)^\s*Active: no\s*$", master)
            and re.search(rf"(?m)^\s*Slaves: {slaves}\s*$", master),
            f"RK master is not Idle/inactive with {slaves} slaves")
    if not slaves:
        require(re.search(r"(?m)^\s*Link: DOWN\s*$", master), "expected halted HPM link to be down")


def slave_al():
    state = ec("slaves", "-p0").decode().strip()
    require(re.match(r"^0\s+\d+:\d+\s+\w+\s+\+\s+HPM_28AXIS(?:\s|$)", state),
            f"unexpected EtherCAT slave: {state}")
    return state.split()[2]


def wait_preop():
    until = time.monotonic() + 12
    while time.monotonic() < until:
        try:
            if slave_al() == "PREOP":
                return
        except (RuntimeError, sp.SubprocessError):
            pass  # Read-only polling during the AL transition.
        time.sleep(0.25)
    raise RuntimeError("slave did not reach PREOP")


def upload(index, subindex, kind, *, timeout=3):
    raw = ec("upload", "-p0", "-t", kind, hex(index), str(subindex), timeout=timeout)
    return raw.hex() if kind == "octet_string" else int(raw.split()[0], 0)


def epoch():
    return [upload(0x2103, 5, "uint64"), upload(0x2103, 2, "uint32")]


def counters(axes):
    return [upload(0x2400 + 16 * axis["slot"], 2, "uint32") for axis in axes]


def preflight(manifest):
    import yaml

    require_idle()
    for name, digest in manifest.items():
        require(Path(name).name == name, f"invalid contract filename: {name}")
        actual = hashlib.sha256((CONTRACT / name).read_bytes()).hexdigest()
        require(actual == digest, f"RK contract differs: {name}")
    for path in RUNTIME.values():
        require(Path(path).is_file(), f"missing RK production runtime: {path}")
    layout = json.loads((CONTRACT / LAYOUT).read_bytes())
    if layout["modes"][1]["tx"]["blocks"][-1]["bytes"] == 8:
        # Loading the Python class alone cannot detect a stale native ROS converter.
        # Run it before opening the master, in a child that can fail independently.
        check = """
from my_ros2_proto.msg import MotorState, MotorStates
from rclpy.serialization import serialize_message, deserialize_message
motors = [MotorState(name=str(i), position_rad=i + 0.25, velocity_rad_s=-0.125, current_a=-1.5) for i in range(13)]
msg = MotorStates(motors=motors)
assert deserialize_message(serialize_message(msg), MotorStates) == msg
"""
        sp.run([sys.executable, "-X", "faulthandler", "-Bc", check], timeout=6, check=True)
        emit("ros_motor_states_round_trip", 13)
    cfg = yaml.safe_load(CFG.read_bytes())
    routes = [(bus["channel"], m["id"], m["name"])
              for bus in cfg["wg3"] for m in bus.get("motor", [])]
    axes = layout["axes"]
    require([(b, i) for b, i, _ in routes] == [(a["bus"], a["can_id"]) for a in axes],
            "RK YAML routes differ from the generated layout")
    require([sum(b == bus for b, _, _ in routes) for bus in (1, 2, 3)] == [3, 5, 5]
            and len(routes) == 13 and len({n for _, _, n in routes}) == 13,
            "this skill only drives the WG3 CAN1/2/3 3+5+5 topology")
    require(cfg["can_passthrough"] is False and cfg["pdo"]["period_us"] == 2000
            and cfg["pdo"]["sync0_shift_us"] == 375 and cfg["pdo"]["arrival_before_sync0_us"] == 218,
            "expected production motor PDO, 500 Hz, +375 us Sync0 and 218 us LRW target")
    emit("rk_runtime_timing", {"config": str(CFG.resolve(strict=True)), **cfg["pdo"]})
    emit("rk_contract", [layout["profile_id"], layout["profile_revision"], layout["sha256"]])
    return cfg, layout, routes


def verify_preop(layout):
    def number(element, label):
        return int(element.findtext(label).replace("#x", "0x"), 0)

    wait_preop()
    # On a cold slave the IgH scan and dictionary upload can queue the first
    # userspace request. Issue it once; the kernel's CoE reply timeout is unchanged.
    start = time.monotonic()
    profile_id = upload(0x2100, 4, "uint32", timeout=12)
    emit("first_profile_read_ms", round(1000 * (time.monotonic() - start), 2))
    actual = [profile_id, upload(0x2100, 5, "uint32"),
              upload(0x2102, 1, "octet_string")]
    require(actual == [layout["profile_id"], layout["profile_revision"], layout["sha256"]],
            "online Profile identity does not match the build contract")
    emit("online_contract", actual)
    device = ET.parse(CONTRACT / ESI).find(".//Devices/Device")
    for sm, tag, index in ((2, "RxPdo", 0x1C12), (3, "TxPdo", 0x1C13)):
        groups = device.findall(f"{tag}[@Sm='{sm}']")
        require(groups and len(groups) == upload(index, 0, "uint8"),
                f"SM{sm} assignment count differs")
        for subindex, group in enumerate(groups, 1):
            mapping = number(group, "Index")
            require(upload(index, subindex, "uint16") == mapping,
                    f"SM{sm} assignment {subindex} differs")
            expected = [(number(e, "Index") << 16) | (number(e, "SubIndex") << 8)
                        | number(e, "BitLen") for e in group.findall("Entry")]
            require(upload(mapping, 0, "uint8") == len(expected),
                    f"PDO {mapping:#x} entry count differs")
            actual = [upload(mapping, i, "uint32") for i in range(1, len(expected) + 1)]
            require(actual == expected, f"PDO {mapping:#x} entries differ")
        emit(f"preop_sm{sm}", len(groups))
    require(slave_al() == "PREOP", "slave left PREOP during contract verification")


def stop_driver(proc):
    for sig, timeout in ((signal.SIGINT, 6), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        if proc.poll() is not None:
            break
        with contextlib.suppress(ProcessLookupError):
            os.killpg(proc.pid, sig)
        try:
            proc.wait(timeout=timeout)
        except sp.TimeoutExpired:
            continue
    require(proc.poll() is not None, "could not stop the production DriverModule")


def publish_one(node, proc, cfg, routes, run, shot, gate):
    import rclpy
    from my_ros2_proto.msg import JointCommand, MotorStates
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    command_topic = cfg["topics"]["motor_command"]
    pub = node.create_publisher(JointCommand, command_topic, 1)
    states = []

    def observe(msg):
        states[:] = [msg]

    sub = node.create_subscription(
        MotorStates, cfg["topics"]["motor_states"], observe,
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
    )
    command = JointCommand()
    command.name = [name for _, _, name in routes]
    for field in ("position", "velocity", "stiffness", "damping", "effort"):
        setattr(command, field, [0.0] * len(routes))
    until = time.monotonic() + 25
    first_sequence = None
    armed = ready = False
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.012)
        require(proc.poll() is None, "production process exited before publication")
        require(node.count_publishers(command_topic) <= 1, "another motor command publisher is present")
        if pub.get_subscription_count() != 1 or node.count_publishers(command_topic) != 1 or not states:
            continue
        state = states[0]
        values = state.motors
        require([(m.can, m.can_id, m.name) for m in values] == routes, "online motor routes differ")
        require(not any(m.motor_fault or m.bridge_fault for m in values), "motor or bridge fault before firing")
        age = time.time_ns() - (state.header.stamp.sec * 10**9 + state.header.stamp.nanosec)
        if not 0 <= age < 10_000_000:
            continue
        if first_sequence is None:
            first_sequence = values[0].publish_seq
            continue
        if values[0].publish_seq == first_sequence:
            continue
        if not armed:
            if slave_al() != "OP":
                continue
            gate.sendall(b"A")
            armed = True
        if not ready:
            try:
                msg = gate.recv(8, socket.MSG_DONTWAIT)
            except BlockingIOError:
                continue
            require(msg == b"R", "no realtime ten-cycle acknowledgement")
            ready = True
        (run / "submission-started").touch(exist_ok=False)
        command.header.stamp = node.get_clock().now().to_msg()
        shot[0] = 1  # From here an exception is an unknown outcome, not permission to retry.
        pub.publish(command)
        time.sleep(0.12)
        gate.settimeout(1)
        data = gate.recv(1024)
        require(len(data) == 320, "no ten-cycle evidence at actual MIT submission; do not retry")
        emit("warmup_before_mit", list(struct.iter_unpack("<8I", data)))
        if globals().get("CAPTURE_SM3"):
            data = gate.recv(65536)
            require(len(data) > 4, "no returned N+1 PDO bytes; do not retry")
            emit("wire_sm3", [struct.unpack_from("<I", data)[0], data[4:].hex()])
        return
    node.destroy_subscription(sub)
    if armed and not ready:
        raise RuntimeError("OP observed but no realtime ten-cycle acknowledgement; no command was published")
    raise RuntimeError("no fresh production motor PDO in OP; no command was published")


WIRE_CALLS = ("ecrt_master_send", "ecrt_domain_process", "ecrt_slave_config_reg_pdo_entry_pos", "ecrt_domain_data", "ecrt_domain_state",
              "ecrt_slave_config_state", "ecrt_domain_queue")


def build_observed_package(run, source):
    # Reuse production objects and their CMake link recipe. A byte-identical
    # baseline proves we did not silently pick up a stale or different build.
    work = Path("build/src/pkg")
    recipe = work / "CMakeFiles/wg3_deploy_pkg.dir/link.txt"
    link = shlex.split(recipe.read_text())
    require(link.count("-o") == 1, "unexpected RK link recipe")
    target = link.index("-o") + 1
    installed = Path(RUNTIME["libpkg.so"]).resolve(strict=True)
    require((work / link[target]).resolve() == installed, "unexpected RK package target")
    package = run / "libpkg.so"
    require(not package.exists() and not package.is_symlink(), "private package already exists")
    link[target] = str(package)
    sp.run(link, cwd=work, check=True, timeout=45)
    digest = hashlib.sha256(package.read_bytes()).hexdigest()
    require(digest == hashlib.sha256(installed.read_bytes()).hexdigest(), "RK production relink SHA mismatch")
    emit("rk_baseline_sha256", digest)
    obj = run / "warmup_gate.o"
    sp.run(["g++", "-x", "c++", "-", "-std=c++20", "-O2", "-Wall", "-Wextra", "-Werror",
            "-fPIC", "-I/opt/etherlab/include", "-I" + str(CONTRACT), "-Isrc/protocols/dcu/include",
            "-c", "-o", str(obj)], input=source.encode(), timeout=30, check=True)
    sp.run(link + [str(obj), *["-Wl,--wrap=" + name for name in WIRE_CALLS]], cwd=work, check=True, timeout=45)
    relocs = sp.check_output(["readelf", "-rW", package], text=True)
    require(all("__wrap_" + name in relocs for name in WIRE_CALLS), "missing RK realtime probe binding")
    emit("rk_observer_bindings", len(WIRE_CALLS))


def shot(cfg, layout, routes):
    import rclpy
    if layout["modes"][1]["tx"]["blocks"][-1]["bytes"] == 8:
        from my_ros2_proto.msg import MotorState
        require(hasattr(MotorState(), "position_rad") and hasattr(MotorState(), "velocity_rad_s"),
                "compact MotorState must be loaded from the current RK build")

    verify_preop(layout)
    axes = layout["axes"]
    initial = epoch()
    require(initial[0] != 0, "invalid boot identity")
    before = counters(axes)
    emit("preop_epoch", initial)
    emit("before", before)
    run = Path(tempfile.mkdtemp(prefix="dcu-board-one-shot-"))
    emit("rk_evidence", str(run))
    (run / "cfg").mkdir()
    (run / "cfg/wg3.yaml").symlink_to(CFG.resolve(strict=True))
    for name, path in RUNTIME.items():
        if name != "libpkg.so":
            (run / name).symlink_to(Path(path).resolve(strict=True))
    sent = [0]
    driver_log = run / "driver.log"
    rclpy.init()
    node = rclpy.create_node("dcu_board_one_shot")
    try:
        source = globals().get("WARMUP_SOURCE")
        if source is None:
            source = Path(__file__).with_name("warmup_gate.cc").read_text()
        build_observed_package(run, source)
        with driver_log.open("wb") as log, contextlib.ExitStack() as sockets:
            gate, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            sockets.enter_context(gate)
            sockets.enter_context(child)
            env = dict(os.environ, DCU_WARMUP_FD=str(child.fileno()))
            proc = sp.Popen(["./aimrt_main", "--cfg_file_path=./cfg/wg3.yaml"], cwd=run,
                            stdout=log, stderr=sp.STDOUT, start_new_session=True, env=env,
                            pass_fds=(child.fileno(),))
            child.close()
            try:
                publish_one(node, proc, cfg, routes, run, sent, gate)
            finally:
                stop_driver(proc)
                emit("process_exit", proc.returncode)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        emit("application_publications", sent[0])
        if driver_log.exists():
            with driver_log.open(errors="replace") as log:
                for line in log:
                    if any(tag in line for tag in ("Motor MIT:", "PDO timing:", "warmup_", "Driver start failed:")):
                        print(line.rstrip(), flush=True)
    require_idle()
    wait_preop()
    after = counters(axes)
    emit("after", after)
    emit("final_epoch", epoch())
    emit("deltas", [(new - old) & 0xFFFFFFFF for old, new in zip(before, after)])


def interrupted(signum, _frame):
    raise InterruptedError(f"interrupted by signal {signum}")


def main():
    mode, manifest = sys.argv[1:]
    require(mode in ("halted", "check", "map", "shot", "state"), "unknown RK one-shot action")
    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, interrupted)
    with Path("build/.dcu-board-one-shot.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if mode == "halted":
            require_idle(slaves=0)
            return
        if mode == "state":
            require_idle()
            wait_preop()
            emit("final_al_state", "PREOP")
            return
        if mode == "map":
            wait_preop()
        cfg, layout, routes = preflight(json.loads(manifest))
        if mode == "map":
            verify_preop(layout)
        if mode == "shot":
            shot(cfg, layout, routes)


if __name__ == "__main__":
    try:
        main()
    except (KeyError, OSError, RuntimeError, ValueError, sp.SubprocessError) as error:
        print(f"RK one-shot stopped: {error}", file=sys.stderr, flush=True)
        sys.exit(2)
