#!/usr/bin/env python3
"""
Live visualizer for the calibration rig.

  Top panel     3D scatter of (Fx, Fy, tau). Every recorded sample is
                added as a point, so you can see the coverage of the
                calibration set as it fills in. The live value is drawn
                larger and in red.

  Bottom panel  Top-down view of the apparatus. Orange arrows are board
                A's load cells, blue arrows are board B's two cells at
                the angles its encoders report, red is the ground truth
                wrench. Arrow length is proportional to magnitude; a
                negative reading flips the arrow.

                The blue arrows are drawn negated - see SIGN CONVENTION
                below - so they show the force applied TO the apparatus
                and sum to the red arrow.

  Footer        Numeric readouts, forces in newtons and angles in
                degrees.

SIGN CONVENTION
The load cells read COMPRESSION as positive and tension as negative.
A positive reading is a push into the apparatus, so the blue arrows draw
the raw value along the encoder direction, and they sum exactly to the
red wrench arrow under the recorder's compression-positive wrench:

    F1*(cos t1, -sin t1) + F2*(cos t2, -sin t2) = (Fx, Fy)

If the two blue arrows do not visibly add up to the red one, something
is wrong upstream.

FRAME CONVENTION
The apparatus frame has +x toward the top of the screen and +y toward
the left, as specified. Screen coordinates are therefore
(horizontal, vertical) = (-y, +x), which is what apparatus_to_screen()
below does. Every geometry constant is written in apparatus coordinates,
not screen coordinates, so the two never have to be held in mind at once.

WHY PYTHON
The data path stays C++ - this node only reads topics and draws. A 3D
scatter plus a live 2D schematic is a few hundred lines with matplotlib
and considerably more with Qt3D or VTK, and this is the piece you are
most likely to want to tweak.

    ros2 run load_cell_bridge visualizer_node.py
"""

import math
import threading

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Arc, FancyArrow, Rectangle
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401  (registers '3d')

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
from load_cell_bridge.msg import SensorSample

# ============================================================
#  GEOMETRY AND MAPPING  -  edit here
# ============================================================
#
# All coordinates are in the APPARATUS frame:
#     +x  toward the top of the screen
#     +y  toward the left of the screen
#
# Distances are arbitrary drawing units; only their ratios matter.

BAR_HALF_LENGTH = 1.00      # the bar runs from y = -1 to y = +1
BAR_HALF_WIDTH = 0.045      # bar thickness on screen
MOUNT_SIZE = 0.62           # side of the two square mounts
MOUNT_CENTRE_Y = 1.34       # |y| of each mount's centre

# Board A's four load cells. Each entry is:
#     (anchor_x, anchor_y, dir_x, dir_y, label)
# where (dir_x, dir_y) is the unit direction drawn for a POSITIVE
# reading. A negative reading draws the same arrow reversed.
#
# The default below reads the sketch as: at each mount, one cell pulls
# along the bar and one pulls across it. Confirm against your rig - see
# the notes in the chat, the sketch labels only two of these four.
# Each entry is (anchor_x, anchor_y, dir_x, dir_y, label), where the
# direction is the way the arrow points for a POSITIVE (compression)
# reading. A negative reading draws the same arrow reversed.
#
# A1 and A4 sit on the TOP EDGE of their mounts - top edge is
# x = +MOUNT_SIZE/2, since +x is up the screen - and point down.
BOARD_A_CELLS = [
    (MOUNT_SIZE / 2,  MOUNT_CENTRE_Y, -1.0, 0.0, "A1"),  # left mount, top edge, down
    (0.0,             0.86,            0.0, 1.0, "A2"),  # left mount, along the bar
    (0.0,            -0.86,            0.0, -1.0, "A3"),  # right mount, along the bar
    (MOUNT_SIZE / 2, -MOUNT_CENTRE_Y, -1.0, 0.0, "A4"),  # right mount, top edge, down
]

# Board B's two cells. Each is anchored on the bar and its direction
# comes from the matching encoder, so only the anchor is fixed here.
BOARD_B_ANCHORS = [
    (0.0, 0.42, "B1 / F1"),
    (0.0, -0.42, "B2 / F2"),
]

# theta is measured from the +x axis (straight up the screen), positive
# turning toward the screen's right. Set this to -1.0 if your encoders
# increase the other way.
THETA_SENSE = +1.0

# SIGN CONVENTION: the cells read COMPRESSION as positive, tension as
# negative. With that convention a positive reading already points the
# force INTO the apparatus, so board B draws the raw value and board A
# is flipped relative to its configured directions. The footer keeps
# printing the raw measurements either way. The blue arrows still sum to
# the red wrench arrow, since the recorder's wrench carries the same
# negation.
DRAW_NEGATED_BOARD_B = False
DRAW_NEGATED_BOARD_A = False    # directions are encoded in BOARD_A_CELLS

# Arrow length per newton, in the drawing units above. Raise it if the
# arrows are too short to read at your typical loads.
ARROW_SCALE = 0.035
MAX_ARROW_LEN = 1.1         # clamp, so a large reading cannot fill the panel

# The ground truth arrow gets its own scale so it stays readable even
# when it is the sum of partially-cancelling cell forces. A nonzero
# wrench is never drawn shorter than WRENCH_MIN_LEN.
WRENCH_ARROW_SCALE = 0.035
WRENCH_MIN_LEN = 0.25

# Torque arc radius per newton-metre.
TORQUE_SCALE = 1.6
TORQUE_MIN_R = 0.10
TORQUE_MAX_R = 0.55

G = 9.80665                 # kg -> N for the raw cell readouts

MAX_SCATTER_POINTS = 5000   # ring buffer, so a long session cannot grow forever

# 3D plot axis limits. None = auto-scale to the data (origin always kept
# in view). Set a (min, max) tuple to pin an axis, e.g. FX_LIM = (-50, 50).
FX_LIM = None               # newtons
FY_LIM = None               # newtons
TAU_LIM = None              # newton-metres
# ============================================================


def apparatus_to_screen(x, y):
    """(+x up, +y left) -> matplotlib (horizontal, vertical)."""
    return -y, x


class VizState:
    """Everything the ROS callbacks write and the draw loop reads.

    Guarded by a lock because rclpy spins in its own thread while
    matplotlib redraws in the main one.
    """

    def __init__(self):
        self.lock = threading.Lock()
        self.board_a = []          # kg
        self.board_b_cells = []    # kg
        self.board_b_enc = []      # degrees
        self.wrench = (0.0, 0.0, 0.0)
        self.have_wrench = False
        self.points = []           # recorded (fx, fy, tau)
        self.recording = False
        self.last_merged_t = 0.0


class VisualizerNode(Node):
    def __init__(self, state):
        super().__init__("visualizer_node")
        self.state = state

        self.declare_parameter("board_a_ns", "board_a")
        self.declare_parameter("board_b_ns", "board_b")
        self.declare_parameter("recorder_ns", "recorder")
        ns_a = self.get_parameter("board_a_ns").value
        ns_b = self.get_parameter("board_b_ns").value
        ns_r = self.get_parameter("recorder_ns").value

        self.create_subscription(SensorSample, f"/{ns_a}/sample", self.on_a, 20)
        self.create_subscription(SensorSample, f"/{ns_b}/sample", self.on_b, 20)
        self.create_subscription(
            WrenchStamped, f"/{ns_r}/ground_truth_wrench", self.on_wrench, 20)
        # merged only publishes while a session is recording, so its
        # arrival is what marks a sample as "collected".
        self.create_subscription(
            SensorSample, f"/{ns_r}/merged", self.on_merged, 20)

        self.get_logger().info(
            f"visualizing {ns_a}, {ns_b}, wrench from {ns_r}")

    def on_a(self, msg):
        with self.state.lock:
            self.state.board_a = list(msg.load_cells)

    def on_b(self, msg):
        with self.state.lock:
            self.state.board_b_cells = list(msg.load_cells)
            self.state.board_b_enc = list(msg.encoders)

    def on_wrench(self, msg):
        with self.state.lock:
            self.state.wrench = (msg.wrench.force.x,
                                 msg.wrench.force.y,
                                 msg.wrench.torque.z)
            self.state.have_wrench = True

    def on_merged(self, msg):
        with self.state.lock:
            if self.state.have_wrench:
                self.state.points.append(self.state.wrench)
                if len(self.state.points) > MAX_SCATTER_POINTS:
                    self.state.points.pop(0)
            self.state.recording = True
            self.state.last_merged_t = self.get_clock().now().nanoseconds * 1e-9


def draw_arrow(ax, ax_pt, ay_pt, dx, dy, magnitude, colour, label=None):
    """Draw one arrow. A negative magnitude reverses it."""
    if magnitude is None or math.isnan(magnitude):
        return
    length = min(abs(magnitude) * ARROW_SCALE, MAX_ARROW_LEN)
    if length < 1e-4:
        return
    sign = 1.0 if magnitude >= 0 else -1.0
    ux, uy = dx * sign, dy * sign

    sx, sy = apparatus_to_screen(ax_pt, ay_pt)
    ex, ey = apparatus_to_screen(ax_pt + ux * length, ay_pt + uy * length)

    ax.add_patch(FancyArrow(
        sx, sy, ex - sx, ey - sy,
        width=0.012, head_width=0.075, head_length=0.10,
        length_includes_head=True, color=colour, alpha=0.9))

    if label:
        ax.text(ex, ey, f" {label}", color=colour, fontsize=7,
                va="center", ha="left")


def draw_torque(ax, tau):
    """Circular arc at the origin; radius scales with |tau|, sense with sign."""
    if tau is None or math.isnan(tau) or abs(tau) < 1e-9:
        return
    r = min(max(abs(tau) * TORQUE_SCALE, TORQUE_MIN_R), TORQUE_MAX_R)
    ccw = tau >= 0
    t1, t2 = (20, 320) if ccw else (40, 340)
    ax.add_patch(Arc((0, 0), 2 * r, 2 * r, angle=0, theta1=t1, theta2=t2,
                     color="crimson", lw=2.0, alpha=0.9))
    # arrowhead at one end of the arc
    a = math.radians(t2 if ccw else t1)
    hx, hy = r * math.cos(a), r * math.sin(a)
    tang = (-math.sin(a), math.cos(a)) if ccw else (math.sin(a), -math.cos(a))
    ax.add_patch(FancyArrow(hx, hy, tang[0] * 0.12, tang[1] * 0.12,
                            width=0.005, head_width=0.07, head_length=0.09,
                            length_includes_head=True, color="crimson"))


def main():
    rclpy.init()
    state = VizState()
    node = VisualizerNode(state)

    spin_thread = threading.Thread(
        target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    fig = plt.figure(figsize=(9, 10))
    fig.canvas.manager.set_window_title("calibration rig")
    ax3d = fig.add_subplot(2, 1, 1, projection="3d")
    ax2d = fig.add_subplot(2, 1, 2)
    fig.subplots_adjust(bottom=0.16, hspace=0.22)
    footer = fig.text(0.02, 0.02, "", family="monospace", fontsize=9,
                      va="bottom", ha="left")

    def redraw(_frame):
        with state.lock:
            a_cells = list(state.board_a)
            b_cells = list(state.board_b_cells)
            b_enc = list(state.board_b_enc)
            fx, fy, tau = state.wrench
            have_wrench = state.have_wrench
            pts = list(state.points)
            recording = state.recording
            last_merged = state.last_merged_t

        # a session that has stopped leaves merged silent
        now_s = node.get_clock().now().nanoseconds * 1e-9
        if recording and now_s - last_merged > 1.0:
            recording = False
            with state.lock:
                state.recording = False

        # ---------------- top: 3D scatter ----------------
        ax3d.clear()
        ax3d.set_xlabel("Fx  [N]")
        ax3d.set_ylabel("Fy  [N]")
        ax3d.set_zlabel("tau  [N·m]")
        ax3d.set_title(
            f"collected samples: {len(pts)}"
            + ("   ● RECORDING" if recording else ""),
            fontsize=10)

        if pts:
            arr = np.array(pts)
            ax3d.scatter(arr[:, 0], arr[:, 1], arr[:, 2],
                         s=14, c="green", alpha=0.6, depthshade=True)
        if have_wrench:
            ax3d.scatter([fx], [fy], [tau], s=70, c="crimson",
                         marker="o", edgecolors="k", linewidths=0.5)

        # Pinned limits from the constants at the top win; otherwise
        # auto-scale with the origin always kept in view so the sign of a
        # reading stays obvious.
        fixed = ((ax3d.set_xlim, FX_LIM), (ax3d.set_ylim, FY_LIM),
                 (ax3d.set_zlim, TAU_LIM))
        allp = (pts + [(fx, fy, tau)]) if have_wrench else pts
        arr = np.array(allp) if allp else None
        for col, (setlim, lim) in enumerate(fixed):
            if lim is not None:
                setlim(lim[0], lim[1])
            elif arr is not None:
                lo, hi = float(arr[:, col].min()), float(arr[:, col].max())
                lo, hi = min(lo, 0.0), max(hi, 0.0)
                pad = 1.0 if col < 2 else 0.1
                m = max((hi - lo) * 0.15, pad)
                setlim(lo - m, hi + m)

        # ---------------- bottom: top-down view ----------------
        ax2d.clear()
        ax2d.set_aspect("equal")
        ax2d.axis("off")
        ax2d.set_xlim(-2.1, 2.1)
        ax2d.set_ylim(-1.5, 1.5)

        # the bar, drawn in screen coords
        bx0, by0 = apparatus_to_screen(BAR_HALF_WIDTH, BAR_HALF_LENGTH)
        ax2d.add_patch(Rectangle((bx0, by0 - 2 * BAR_HALF_WIDTH),
                                 2 * BAR_HALF_LENGTH, 2 * BAR_HALF_WIDTH,
                                 fill=False, ec="black", lw=1.4))
        for sgn in (+1, -1):
            mx, my = apparatus_to_screen(0.0, sgn * MOUNT_CENTRE_Y)
            ax2d.add_patch(Rectangle((mx - MOUNT_SIZE / 2, my - MOUNT_SIZE / 2),
                                     MOUNT_SIZE, MOUNT_SIZE,
                                     fill=False, ec="black", lw=1.4))

        # board A, orange
        sign_a = -1.0 if DRAW_NEGATED_BOARD_A else 1.0
        for i, (ax_p, ay_p, dx, dy, lab) in enumerate(BOARD_A_CELLS):
            val = a_cells[i] * G * sign_a if i < len(a_cells) else None
            draw_arrow(ax2d, ax_p, ay_p, dx, dy, val, "darkorange", lab)

        # board B, blue, direction from the encoders
        for i, (ax_p, ay_p, lab) in enumerate(BOARD_B_ANCHORS):
            if i >= len(b_cells) or i >= len(b_enc):
                continue
            # negated so the arrow shows the force applied to the
            # apparatus rather than the tension the cell measures
            sign_b = -1.0 if DRAW_NEGATED_BOARD_B else 1.0
            val = b_cells[i] * G * sign_b
            th = math.radians(b_enc[i] * THETA_SENSE)
            # theta from +x, turning toward screen-right (which is -y)
            dx, dy = math.cos(th), -math.sin(th)
            # the dotted reference line theta is measured from
            rx, ry = apparatus_to_screen(ax_p, ay_p)
            tx, ty = apparatus_to_screen(ax_p + 0.55, ay_p)
            ax2d.plot([rx, tx], [ry, ty], ls=":", color="steelblue",
                      lw=1.0, alpha=0.7)
            draw_arrow(ax2d, ax_p, ay_p, dx, dy, val, "royalblue", lab)

        # ground truth wrench, red, from the centre, as sketched:
        # the force resultant as an arrow, tau as a circular arrow.
        if have_wrench:
            mag = math.hypot(fx, fy)
            if mag > 1e-6:
                length = max(min(mag * WRENCH_ARROW_SCALE, MAX_ARROW_LEN),
                             WRENCH_MIN_LEN)
                ex_a = fx / mag * length
                ey_a = fy / mag * length
                sx, sy = apparatus_to_screen(0.0, 0.0)
                ex, ey = apparatus_to_screen(ex_a, ey_a)
                ax2d.add_patch(FancyArrow(
                    sx, sy, ex - sx, ey - sy,
                    width=0.018, head_width=0.10, head_length=0.13,
                    length_includes_head=True, color="crimson"))
                ax2d.text(ex, ey,
                          f"  F=[{fx:.1f}, {fy:.1f}] N",
                          color="crimson", fontsize=8, va="center")
            draw_torque(ax2d, tau)

        ax2d.text(0.0, 1.42,
                  "blue arrows show force applied to the apparatus "
                  "(-F); they should sum to the red arrow",
                  ha="center", fontsize=7, color="grey")
        ax2d.text(0.0, 1.28, "+x", ha="center", fontsize=8, color="grey")
        ax2d.text(-2.0, 0.0, "+y", va="center", fontsize=8, color="grey")

        # ---------------- footer ----------------
        def fmt(vals, scale=1.0, unit=""):
            if not vals:
                return "  --"
            return "  ".join(
                f"{v * scale:8.3f}{unit}" if not math.isnan(v) else "     nan"
                for v in vals)

        note_a = " (arrows negated)" if DRAW_NEGATED_BOARD_A else ""
        note_b = " (arrows negated)" if DRAW_NEGATED_BOARD_B else ""
        lines = [
            f"board A  [N, compression +]{note_a}   {fmt(a_cells, G)}",
            f"board B  [N, compression +]{note_b}   {fmt(b_cells, G)}",
            f"encoders [deg]                    {fmt(b_enc)}",
        ]
        if have_wrench:
            lines.append(
                f"ground truth                      "
                f"Fx {fx:8.3f} N   Fy {fy:8.3f} N   tau {tau:8.4f} N·m")
        else:
            lines.append(
                "ground truth                      "
                "waiting for /recorder/ground_truth_wrench "
                "(is the recorder running?)")
        footer.set_text("\n".join(lines))

    timer = fig.canvas.new_timer(interval=100)
    timer.add_callback(lambda: (redraw(None), fig.canvas.draw_idle()))
    timer.start()

    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()