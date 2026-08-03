# sensors.launch.py
#
#   ros2 launch load_cell_bridge sensors.launch.py
#   ros2 launch load_cell_bridge sensors.launch.py output_dir:=~/calib_data visualize:=true
#
# PORT ASSIGNMENT
# CH340 clones carry no unique USB serial number, so /dev/ttyUSB0 and
# ttyUSB1 can swap between reboots or replugs. Rather than make you fix
# the arguments each time, this launch probes every candidate port at
# startup and reads the identity line each sketch prints:
#
#     #ID,A,4,0      board A: 4 load cells, no encoders
#     #ID,B,2,2      board B: 2 load cells, 2 encoders
#
# and assigns the namespaces accordingly. Pass auto_detect:=false to use
# port_a and port_b exactly as given instead.
#
# Probing opens each port, which resets that Nano, so the boards restart
# once more when the nodes attach. That is why each node still waits out
# startup_delay_ms before trusting what it reads.

import glob
import os
import termios
import threading
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ------------------------------------------------------------------
#  port probing
# ------------------------------------------------------------------
def read_identity(port, timeout=6.0):
    """Open a port and return its board letter, or None.

    Uses termios directly rather than pyserial, which is not guaranteed
    to be installed alongside ROS2.
    """
    try:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError:
        return None

    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0                                   # iflag: raw
        attrs[1] = 0                                   # oflag: raw
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0                                   # lflag: no echo, no canon
        attrs[4] = termios.B115200                     # ispeed
        attrs[5] = termios.B115200                     # ospeed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)

        buf = b""
        deadline = time.time() + timeout
        asked = False
        while time.time() < deadline:
            try:
                chunk = os.read(fd, 256)
            except BlockingIOError:
                chunk = b""
            except OSError:
                break

            if chunk:
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode("utf-8", "replace").strip()
                    if text.startswith("#ID,"):
                        parts = text.split(",")
                        if len(parts) >= 2 and parts[1] in ("A", "B"):
                            return parts[1]
            else:
                time.sleep(0.02)

            # The boot banner may already have passed if the board was
            # not reset by our open; ask directly once we have waited a
            # moment for the bootloader.
            if not asked and time.time() > deadline - timeout + 2.5:
                try:
                    os.write(fd, b"i\n")
                except OSError:
                    pass
                asked = True
        return None
    finally:
        os.close(fd)


def resolve_ports(fallback_a, fallback_b):
    """Probe every serial port in parallel and map letters to devices."""
    candidates = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    if not candidates:
        print("[launch] no serial ports found, using the given arguments")
        return fallback_a, fallback_b, False

    found = {}
    lock = threading.Lock()

    def worker(dev):
        letter = read_identity(dev)
        if letter:
            with lock:
                found.setdefault(letter, dev)

    threads = [threading.Thread(target=worker, args=(d,)) for d in candidates]
    for t in threads:
        t.start()
    for t in threads:
        t.join()

    port_a = found.get("A")
    port_b = found.get("B")

    for letter, dev in sorted(found.items()):
        print(f"[launch] board {letter} detected on {dev}")

    ok = True
    if port_a is None:
        print(f"[launch] board A not found, falling back to {fallback_a}")
        port_a, ok = fallback_a, False
    if port_b is None:
        print(f"[launch] board B not found, falling back to {fallback_b}")
        port_b, ok = fallback_b, False

    return port_a, port_b, ok


# ------------------------------------------------------------------
#  launch
# ------------------------------------------------------------------
def launch_setup(context, *args, **kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    auto = cfg("auto_detect").lower() in ("true", "1", "yes")
    port_a, port_b = cfg("port_a"), cfg("port_b")

    if auto:
        print("[launch] probing serial ports for board identity...")
        port_a, port_b, _ = resolve_ports(port_a, port_b)
    print(f"[launch] board A -> {port_a}")
    print(f"[launch] board B -> {port_b}")

    def board(ns, port, cells, encoders):
        return Node(
            package="load_cell_bridge", executable="sensor_node",
            name="sensor_node", namespace=ns, output="screen",
            parameters=[{
                "port": port,
                "baud": ParameterValue(LaunchConfiguration("baud"), value_type=int),
                "num_cells": cells,
                "num_encoders": encoders,
                # Both sketches always send millis, so state it rather than let the
                # node infer it - inference needs three lines to settle and
                # those lines have to be discarded.
                "millis_field": "yes",
                "frame_id": ns,
                "publish_continuous": ParameterValue(
                    LaunchConfiguration("publish_continuous"), value_type=bool),
            }])

    recorder = Node(
        package="load_cell_bridge", executable="recorder_node",
        name="recorder_node", namespace="recorder", output="screen",
        parameters=[{
            "boards": ["board_a", "board_b"],
            "output_dir": LaunchConfiguration("output_dir"),
            "file_prefix": LaunchConfiguration("file_prefix"),
            "session_note": LaunchConfiguration("session_note"),
            "record_rate_hz": ParameterValue(
                LaunchConfiguration("record_rate_hz"), value_type=float),
            "moment_arm_m": ParameterValue(
                LaunchConfiguration("moment_arm_m"), value_type=float),
            "force_scale_n_per_kg": ParameterValue(
                LaunchConfiguration("force_scale_n_per_kg"), value_type=float),
            "wrench_board": "board_b",
        }])

    kb_params = [{"boards": ["board_a", "board_b"], "recorder_ns": "recorder"}]

    kb_xterm = Node(
        package="load_cell_bridge", executable="keyboard_node",
        name="keyboard_node", output="screen",
        prefix='xterm -geometry 100x30 -title "sensor capture" -e',
        parameters=kb_params,
        condition=IfCondition(LaunchConfiguration("use_xterm")))

    kb_plain = Node(
        package="load_cell_bridge", executable="keyboard_node",
        name="keyboard_node", output="screen",
        parameters=kb_params,
        condition=UnlessCondition(LaunchConfiguration("use_xterm")))

    visualizer = Node(
        package="load_cell_bridge", executable="visualizer_node.py",
        name="visualizer_node", output="screen",
        condition=IfCondition(LaunchConfiguration("visualize")))

    # Separate window, separate keys. Enter in the xterm toggles
    # RECORDING; Enter in the validation window toggles COMPARING. They
    # are independent on purpose, so a validation run can be recorded.
    validator = Node(
        package="load_cell_bridge", executable="validate_calibration.py",
        name="validate_calibration", output="screen",
        parameters=[{
            "calibration_file": LaunchConfiguration("calibration_file"),
            "search_dir": LaunchConfiguration("output_dir"),
        }],
        condition=IfCondition(LaunchConfiguration("validate")))

    return [
        board("board_a", port_a, 4, 0),
        board("board_b", port_b, 2, 2),
        recorder, kb_xterm, kb_plain, visualizer, validator,
    ]


def generate_launch_description():
    args = [
        DeclareLaunchArgument("auto_detect", default_value="true",
                              description="Probe the ports and map boards by their #ID line"),
        DeclareLaunchArgument("port_a", default_value="/dev/ttyUSB0",
                              description="Board A, used only if auto_detect is false or fails"),
        DeclareLaunchArgument("port_b", default_value="/dev/ttyUSB1",
                              description="Board B, used only if auto_detect is false or fails"),
        DeclareLaunchArgument("baud", default_value="115200"),
        DeclareLaunchArgument("output_dir", default_value="~/Desktop/calib_assets/calib_data"),
        DeclareLaunchArgument("file_prefix", default_value="calib_data"),
        DeclareLaunchArgument("session_note", default_value=""),
        DeclareLaunchArgument("record_rate_hz", default_value="10.0"),
        DeclareLaunchArgument("moment_arm_m", default_value="0.108",
                              description="Ground truth moment arm r, in metres"),
        DeclareLaunchArgument("force_scale_n_per_kg", default_value="9.80665",
                              description="kg to N; set 1.0 to keep the wrench in kgf"),
        DeclareLaunchArgument("publish_continuous", default_value="true"),
        DeclareLaunchArgument("use_xterm", default_value="true"),
        DeclareLaunchArgument("visualize", default_value="true"),
        DeclareLaunchArgument("validate", default_value="false",
                              description="Also open the calibration validation plot"),
        DeclareLaunchArgument("calibration_file", default_value="",
                              description="Calibration to validate against; "
                                          "empty picks the newest in output_dir"),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])