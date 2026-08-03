# validate.launch.py
#
# The validation session: everything sensors.launch.py brings up, plus the
# apparatus visualizer and the calibration comparison plot.
#
#     ros2 launch load_cell_bridge validate.launch.py
#     ros2 launch load_cell_bridge validate.launch.py output_dir:=~/calib_data
#     ros2 launch load_cell_bridge validate.launch.py \
#         calibration_file:=~/calib_data/cal_20260803.yaml
#
# This is a thin wrapper around sensors.launch.py rather than a copy of
# it, so the two can never drift apart. Every argument that file accepts
# is accepted here and passed straight through; only the defaults for
# visualize and validate differ.
#
# You get four windows:
#
#     xterm              Enter starts / stops RECORDING to YAML
#     apparatus view     live arrows and the collected-sample cloud
#     validation plot    Enter starts / stops COMPARING
#
# The two Enter keys are independent on purpose: a validation run can
# itself be recorded, and the resulting file feeds straight back into
# fit_calibration.py as more training data.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# Passed through untouched. Keep in step with sensors.launch.py if you add
# arguments there.
PASSTHROUGH = [
    ("auto_detect", "true"),
    ("port_a", "/dev/ttyUSB0"),
    ("port_b", "/dev/ttyUSB1"),
    ("baud", "115200"),
    ("output_dir", "~/Desktop/calib_assets/calib_data"),
    ("file_prefix", "calib"),
    ("session_note", ""),
    ("record_rate_hz", "10.0"),
    ("moment_arm_m", "0.108"),
    ("force_scale_n_per_kg", "9.80665"),
    ("publish_continuous", "true"),
    ("use_xterm", "true"),
    ("calibration_file", ""),
    # differ from sensors.launch.py: this launch exists to show both
    ("visualize", "true"),
    ("validate", "true"),
]


def generate_launch_description():
    args = [DeclareLaunchArgument(name, default_value=default)
            for name, default in PASSTHROUGH]

    sensors = os.path.join(
        get_package_share_directory("load_cell_bridge"),
        "launch", "sensors.launch.py")

    return LaunchDescription(args + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(sensors),
            launch_arguments=[(name, LaunchConfiguration(name))
                              for name, _ in PASSTHROUGH]),
    ])