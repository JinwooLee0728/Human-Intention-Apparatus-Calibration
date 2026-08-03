#!/usr/bin/env python3
"""
Validate a fitted calibration against live ground truth.

Loads M and w0 from a calibration YAML, predicts the wrench from board A's
four load cells, and plots it against board B's ground truth in a rolling
window.

    ros2 run load_cell_bridge validate_calibration.py
    ros2 run load_cell_bridge validate_calibration.py --ros-args \
        -p calibration_file:=/path/to/calibration.yaml

With no file given it takes the most recently modified calibration*.yaml
found in search_dir (default: the current directory).

KEYS - press them with the plot window focused
    Enter   start / stop comparing
    t       tare all six load cells
    z       zero both encoders
    c       clear the collected error statistics
    q       quit

The recorder node must be running: its /recorder/ground_truth_wrench is
the reference. Using the recorder's own output rather than recomputing the
wrench here guarantees the comparison uses exactly the definition the
calibration was fitted against - moment arm, force scale, sign convention
and all. A local reimplementation could drift from it silently.

WHAT TO LOOK FOR
The red line should sit on the green dots. Systematic offset means w0 is
stale, usually because the rig was not tared before recording the training
data. A slope error - red consistently under- or over-shooting the peaks -
means a gain is off. Scatter that grows with speed of motion is the timing
skew between the boards, not a fault in the calibration.
"""

import glob
import math
import os
import threading
import time
from collections import deque

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from std_srvs.srv import Trigger
from load_cell_bridge.msg import SensorSample

# ============================================================
#  DISPLAY
# ============================================================
WINDOW_S = 5.0              # rolling horizon, seconds
REDRAW_MS = 50              # plot refresh period
MAX_POINTS = 4000           # ring buffer cap per series

LABELS = ["Fx", "Fy", "tau"]
UNITS = ["N", "N", "N*m"]
# ============================================================


def find_calibration(explicit, search_dir):
    # A leading "~" only means home when a shell expands it; passed as a
    # launch argument it arrives here literally. output_dir defaults to a
    # "~" path in this workspace, so this matters.
    explicit = os.path.expanduser(explicit or "")
    search_dir = os.path.expanduser(search_dir or ".")
    if explicit:
        return explicit
    cands = glob.glob(os.path.join(search_dir, "calibration*.yaml"))
    cands += glob.glob(os.path.join(search_dir, "cal_*.yaml"))
    if not cands:
        return None
    return max(cands, key=os.path.getmtime)


def load_calibration(path):
    """Return (M 3x4, w0 3, metadata dict)."""
    with open(path) as f:
        doc = yaml.safe_load(f)
    c = doc.get("calibration", doc)

    if "M_row_major" in c:
        M = np.array(c["M_row_major"], dtype=float).reshape(3, 4)
    else:
        M = np.array([c["M"][k] for k in ("fx", "fy", "tau")], dtype=float)

    if "w0_vector" in c:
        w0 = np.array(c["w0_vector"], dtype=float)
    else:
        w0 = np.array([c["w0"][k] for k in ("fx", "fy", "tau")], dtype=float)

    if M.shape != (3, 4) or w0.shape != (3,):
        raise ValueError(f"expected a 3x4 M and a 3-vector w0, got "
                         f"{M.shape} and {w0.shape}")
    return M, w0, c


class State:
    """Shared between the ROS thread and the draw loop."""

    def __init__(self):
        self.lock = threading.Lock()
        self.active = False
        self.t0 = None

        self.pred = deque(maxlen=MAX_POINTS)   # (t, fx, fy, tau)
        self.truth = deque(maxlen=MAX_POINTS)

        self.last_truth = None                 # most recent ground truth
        self.have_truth = False
        self.have_a = False

        self.err_sum = np.zeros(3)             # running error stats
        self.err_n = 0
        self.err_max = np.zeros(3)


class Validator(Node):
    def __init__(self, state, M, w0):
        super().__init__("validate_calibration")
        self.state = state
        self.M = M
        self.w0 = w0

        self.declare_parameter("board_a_ns", "board_a")
        self.declare_parameter("board_b_ns", "board_b")
        self.declare_parameter("recorder_ns", "recorder")
        ns_a = self.get_parameter("board_a_ns").value
        ns_b = self.get_parameter("board_b_ns").value
        ns_r = self.get_parameter("recorder_ns").value

        self.create_subscription(
            SensorSample, f"/{ns_a}/sample", self.on_board_a, 20)
        self.create_subscription(
            WrenchStamped, f"/{ns_r}/ground_truth_wrench", self.on_truth, 20)

        self.tare_clients = [
            self.create_client(Trigger, f"/{ns_a}/tare"),
            self.create_client(Trigger, f"/{ns_b}/tare")]
        self.zero_client = self.create_client(Trigger, f"/{ns_b}/zero_encoders")

        self.get_logger().info(
            f"comparing /{ns_a}/sample against /{ns_r}/ground_truth_wrench")

    # ---------- callbacks ----------
    def on_board_a(self, msg):
        a = np.array(msg.load_cells, dtype=float)
        if a.size != 4 or np.isnan(a).any():
            return                       # a nan means that channel failed
        w = self.M @ a + self.w0

        s = self.state
        with s.lock:
            s.have_a = True
            if not s.active:
                return
            t = self._elapsed(s)
            s.pred.append((t, *w))

            # Pair against the most recent ground truth for the error
            # statistics. The two streams are not synchronised, so this
            # is an estimate - it is the same few-tens-of-milliseconds
            # skew that limits the fit itself.
            if s.have_truth:
                e = np.abs(w - s.last_truth)
                s.err_sum += e ** 2
                s.err_n += 1
                s.err_max = np.maximum(s.err_max, e)

    def on_truth(self, msg):
        w = np.array([msg.wrench.force.x, msg.wrench.force.y,
                      msg.wrench.torque.z], dtype=float)
        s = self.state
        with s.lock:
            s.last_truth = w
            s.have_truth = True
            if s.active:
                s.truth.append((self._elapsed(s), *w))

    def _elapsed(self, s):
        now = self.get_clock().now().nanoseconds * 1e-9
        if s.t0 is None:
            s.t0 = now
        return now - s.t0

    # ---------- actions ----------
    def call_all(self, clients, label):
        for c in clients:
            if not c.service_is_ready():
                self.get_logger().warn(f"{label}: {c.srv_name} unavailable")
                continue
            c.call_async(Trigger.Request())
        self.get_logger().info(f"{label} sent")

    def do_tare(self):
        self.call_all(self.tare_clients, "tare")

    def do_zero(self):
        self.call_all([self.zero_client], "zero encoders")


def main():
    rclpy.init()

    probe = rclpy.create_node("validate_calibration_probe")
    probe.declare_parameter("calibration_file", "")
    probe.declare_parameter("search_dir", ".")
    explicit = probe.get_parameter("calibration_file").value
    search_dir = probe.get_parameter("search_dir").value
    probe.destroy_node()

    path = find_calibration(explicit, search_dir)
    if not path:
        print(f"no calibration*.yaml found in {os.path.abspath(search_dir)}")
        print("run fit_calibration.py first, or pass "
              "--ros-args -p calibration_file:=<path>")
        rclpy.shutdown()
        return

    try:
        M, w0, meta = load_calibration(path)
    except Exception as e:
        print(f"could not read {path}: {e}")
        rclpy.shutdown()
        return

    print(f"using {os.path.abspath(path)}")
    if "created" in meta:
        print(f"  fitted {meta['created']} from {meta.get('n_samples','?')} samples")
    r2 = (meta.get("fit_quality") or {}).get("r_squared")
    if r2:
        print("  fit R²: " + "  ".join(f"{k} {v:.4f}" for k, v in r2.items()))

    state = State()
    node = Validator(state, M, w0)
    threading.Thread(target=lambda: rclpy.spin(node), daemon=True).start()

    # ---------------- figure ----------------
    fig, axes = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True)
    fig.canvas.manager.set_window_title("calibration validation")

    truth_art, pred_art = [], []
    for j, ax in enumerate(axes):
        t_a = ax.scatter([], [], s=16, c="green", alpha=0.6,
                         label="ground truth (board B)", zorder=3)
        (p_a,) = ax.plot([], [], c="red", lw=1.4,
                         label="fitted from board A", zorder=2)
        truth_art.append(t_a)
        pred_art.append(p_a)
        ax.set_ylabel(f"{LABELS[j]}  [{UNITS[j]}]")
        ax.grid(alpha=0.25)
        if j == 0:
            ax.legend(loc="upper left", fontsize=9)
    axes[-1].set_xlabel("time  [s]")

    status = fig.text(0.5, 0.965, "", ha="center", fontsize=11,
                      fontweight="bold")
    stats = fig.text(0.5, 0.022, "", ha="center", family="monospace",
                     fontsize=9.5, linespacing=1.4)
    fig.tight_layout(rect=[0, 0.065, 1, 0.945])

    # ---------------- keys ----------------
    def on_key(event):
        s = state
        if event.key == "enter":
            with s.lock:
                s.active = not s.active
                if s.active:
                    s.t0 = None
                    s.pred.clear()
                    s.truth.clear()
                    s.err_sum[:] = 0
                    s.err_n = 0
                    s.err_max[:] = 0
            print("comparing" if s.active else "stopped")
        elif event.key in ("t", "T"):
            node.do_tare()
        elif event.key in ("z", "Z"):
            node.do_zero()
        elif event.key in ("c", "C"):
            with s.lock:
                s.err_sum[:] = 0
                s.err_n = 0
                s.err_max[:] = 0
            print("statistics cleared")
        elif event.key in ("q", "Q"):
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)

    # ---------------- draw ----------------
    def redraw():
        s = state
        with s.lock:
            active = s.active
            pred = np.array(s.pred) if s.pred else np.empty((0, 4))
            truth = np.array(s.truth) if s.truth else np.empty((0, 4))
            n = s.err_n
            rms = np.sqrt(s.err_sum / n) if n else None
            emax = s.err_max.copy()
            have_a, have_t = s.have_a, s.have_truth

        if not active:
            missing = []
            if not have_a:
                missing.append("board A")
            if not have_t:
                missing.append("ground truth (is the recorder running?)")
            status.set_text("PAUSED - press Enter to compare"
                            + ("   waiting for: " + ", ".join(missing)
                               if missing else ""))
            status.set_color("grey")
        else:
            status.set_text("COMPARING - Enter stops")
            status.set_color("darkgreen")

        # rolling horizon, anchored on the newest sample from either stream
        tmax = 0.0
        for arr in (pred, truth):
            if len(arr):
                tmax = max(tmax, arr[-1, 0])
        tmin = max(0.0, tmax - WINDOW_S)

        for j in range(3):
            m = truth[:, 0] >= tmin if len(truth) else np.zeros(0, bool)
            tw = truth[m] if len(truth) else np.empty((0, 4))
            truth_art[j].set_offsets(
                np.column_stack([tw[:, 0], tw[:, j + 1]])
                if len(tw) else np.empty((0, 2)))

            m = pred[:, 0] >= tmin if len(pred) else np.zeros(0, bool)
            pw = pred[m] if len(pred) else np.empty((0, 4))
            pred_art[j].set_data(pw[:, 0], pw[:, j + 1])

            axes[j].set_xlim(tmin, tmin + WINDOW_S)

            vals = np.concatenate([
                tw[:, j + 1] if len(tw) else np.zeros(0),
                pw[:, j + 1] if len(pw) else np.zeros(0)])
            if vals.size:
                lo, hi = float(vals.min()), float(vals.max())
                lo, hi = min(lo, 0.0), max(hi, 0.0)
                pad = max((hi - lo) * 0.15, 0.5 if j < 2 else 0.05)
                axes[j].set_ylim(lo - pad, hi + pad)

        if rms is not None:
            stats.set_text(
                f"paired samples {n:5d}          "
                + "     ".join(
                    f"{LABELS[j]}  RMS {rms[j]:7.3f}  max {emax[j]:7.3f} {UNITS[j]}"
                    for j in range(3)))
        else:
            stats.set_text("no paired samples yet")

        fig.canvas.draw_idle()

    timer = fig.canvas.new_timer(interval=REDRAW_MS)
    timer.add_callback(redraw)
    timer.start()

    print("\nplot window: Enter compares, t tares, z zeroes, "
          "c clears stats, q quits\n")
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()