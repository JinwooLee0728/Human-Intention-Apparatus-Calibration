# calib_assets — load cell + encoder calibration rig

Two Arduino Nanos read six load cells and two absolute encoders. ROS2
records synchronised samples plus a ground truth wrench to YAML, an
offline script fits the mapping from board A's four cells to that wrench,
and a validation node checks that mapping against live ground truth.

| Board | Sensors | Sketch | Namespace |
|---|---|---|---|
| A | 4 load cells | `loadcells_arduino/` | `/board_a` |
| B | 2 load cells + 2 encoders | `encoder_arduino/` | `/board_b` |

Board B carries the calibration module: its two cells and two encoders
produce the ground truth wrench that board A is fitted against.

**The three stages:**

```
  1. COLLECT     sensors.launch.py    ->  calib_data_<timestamp>.yaml
  2. FIT         fit_calibration.py   ->  calibration.yaml + calibration_fit.png
  3. VALIDATE    validate.launch.py   ->  live comparison plot
```

---

## 1. One-time setup

### Dependencies

```bash
sudo apt install xterm python3-matplotlib python3-tk python3-numpy
```

`python3-tk` is needed by the TkAgg backend; without it the plot windows
fail at import. `xterm` hosts the keyboard node.

### Serial port permission

```bash
groups | grep dialout || sudo usermod -aG dialout $USER
```

If that adds you, **log out and back in**. A new terminal is not enough —
group membership is only picked up at login.

### brltty

Ubuntu's braille driver claims CH340 chips, because they share a USB ID
with certain braille displays. The port appears for a moment and vanishes.

```bash
dpkg -l | grep brltty && sudo apt remove brltty
```

Unplug and replug both boards afterwards.

### Script permissions

`install(PROGRAMS ...)` preserves the executable bit but cannot add one.
If a script is not executable, launch fails with *"executable not found on
the libexec directory"* even though the file is plainly there.

```bash
chmod +x load_cell_bridge/scripts/*.py
```

Worth re-running after pasting files in from an editor, which usually
drops the bit.

### Flash the boards

```bash
export PATH=$PATH:$HOME/Desktop/calib_assets/bin      # arduino-cli lives here
arduino-cli core install arduino:avr
arduino-cli lib install "HX711 Arduino Library"

ls /dev/ttyUSB*

arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old loadcells_arduino
arduino-cli upload -p /dev/ttyUSB0 --fqbn arduino:avr:nano:cpu=atmega328old loadcells_arduino

arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old encoder_arduino
arduino-cli upload -p /dev/ttyUSB1 --fqbn arduino:avr:nano:cpu=atmega328old encoder_arduino
```

Drop `:cpu=atmega328old` if upload fails with `stk500_recv(): programmer
is not responding`.

Both sketches announce themselves with `#ID` after reset and answer `i` on
request, which is what lets the launch file work out which board is on
which port. **Flash both before relying on auto-detection.**

---

## 2. Build

```bash
source /opt/ros/humble/setup.bash
cd ~/Desktop/calib_assets
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` symlinks the Python scripts and launch files rather
than copying them, so edits to those take effect on the next launch. C++
changes still need `colcon build`.

Source `install/setup.bash` in every new terminal.

**If a build finishes suspiciously fast** (under a second) after adding a
file, the cache is stale:

```bash
rm -rf build install log && colcon build --symlink-install
```

---

## 3. Collect data

```bash
ros2 launch load_cell_bridge sensors.launch.py
```

Defaults in this workspace: data to `~/Desktop/calib_assets/calib_data`,
prefix `calib_data`, visualizer on, ports auto-detected.

### Check the startup output before touching anything

```
[launch] board A detected on /dev/ttyUSB0
[launch] board B detected on /dev/ttyUSB1
[board_a.sensor_node]: board A confirmed: 4 cell(s), 0 encoder(s)
[board_a.sensor_node]: raw line 1: "DATA,7435,..." -> cell1=... cell2=...
[recorder.recorder_node]: subscribing to /board_a/sample
[recorder.recorder_node]: ground truth from board_b: r = 0.108000 m
```

| What you see | What it means |
|---|---|
| `board A not found, falling back to ...` | that board runs an older sketch — re-flash |
| `PORT MISMATCH` | boards crossed; relaunch, or set ports by hand |
| an angle appearing in a `cell` slot | ports crossed |
| `never sent an identity line` | old sketch on that board |

To pin the ports yourself:

```bash
ros2 launch load_cell_bridge sensors.launch.py \
  auto_detect:=false port_a:=/dev/ttyUSB1 port_b:=/dev/ttyUSB0
```

Six fields after `DATA` is board A, five is board B.

### Keys, in the xterm

| Key | Effect |
|---|---|
| `t` | tare all six load cells |
| `z` | zero both encoders at their current position |
| `l` | label the next session |
| Enter | start recording; press again to stop |
| `q` | quit |

**Tare and zero before you start recording.** Doing either mid-session
leaves the rows either side referenced to different zeros, with nothing in
the file marking the change. Have the rig unloaded when you press `t`.

Each Enter-to-Enter cycle writes its own file:
`calib_data_20260803_102151.yaml`.

### Watch the visualizer

Bottom panel: orange arrows are board A's cells, blue are board B's at the
encoder angles, red is the ground truth wrench. **The blue arrows should
visibly sum to the red one.** If they do not, a sign or an encoder zero is
wrong — far cheaper to catch now than after a session.

Top panel: recorded samples appear as green dots in (Fx, Fy, tau) space.
Fill the volume rather than repeating one direction.

### Collecting good data

The fit is limited by motion, not by the sensors. Board A and board B are
sampled a few tens of milliseconds apart, which matters only while things
are moving.

- **Set a load, let it settle, hold a few seconds, then move on.** Static
  points are worth several times their number in swept ones.
- Cover all three axes. Pure `tau` needs equal and opposite forces, so
  confirm the module can push as well as pull.
- Include high-magnitude points; they carry the leverage.
- Several shorter sessions are fine — the fitting script takes many files.

### Launch arguments

| Argument | Default | Purpose |
|---|---|---|
| `output_dir` | `~/Desktop/calib_assets/calib_data` | where YAML files go |
| `file_prefix` | `calib_data` | filename stem |
| `visualize` | `true` | apparatus visualizer |
| `validate` | `false` | calibration validation plot |
| `calibration_file` | `""` | which calibration to validate; empty picks the newest in `output_dir` |
| `record_rate_hz` | `10.0` | rows per second while recording |
| `moment_arm_m` | `0.108` | ground truth moment arm `r` |
| `force_scale_n_per_kg` | `9.80665` | set `1.0` to keep the wrench in kgf |
| `use_xterm` | `true` | `false` if you have no xterm |
| `auto_detect` | `true` | probe ports and map boards by `#ID` |

No xterm? The keyboard node needs a real TTY:

```bash
ros2 launch load_cell_bridge sensors.launch.py use_xterm:=false
# elsewhere, after sourcing:
ros2 run load_cell_bridge keyboard_node
```

---

## 4. Fit the data

```bash
cd ~/Desktop/calib_assets/calib_data
ros2 run load_cell_bridge fit_calibration.py calib_data_*.yaml
```

Outputs land in the current directory, so `cd` to the data first. Multiple
files are concatenated, which is how to combine sessions taken at
different loading configurations.

Produces:

- **`calibration.yaml`** — the fitted matrix, offsets and fit quality
- **`calibration_fit.png`** — three panels of time vs Fx, Fy, tau, with
  ground truth as green dots and the model's prediction as a red curve.
  The matrix and R² are printed in the figure footer, so a plot can never
  be separated from the numbers that produced it.

It saves a PNG rather than opening a window (Agg backend), so it works
over SSH. Open it with `xdg-open calibration_fit.png`.

Rename the outputs to keep sessions apart:

```bash
ros2 run load_cell_bridge fit_calibration.py calib_data_*.yaml \
  -o cal_$(date +%Y%m%d).yaml -p fit_$(date +%Y%m%d).png
```

`--no-plot` skips the image. The script needs no ROS2, so this works too:

```bash
python3 ../load_cell_bridge/scripts/fit_calibration.py calib_data_*.yaml
```

### Reading the output

```
        train RMS     CV RMS   CV %span      R^2
  Fx       4.0370     4.2200      3.93%   0.9366
  Fy       4.7715     4.9729      4.20%   0.9332
  tau      0.9547     0.9894      4.62%   0.9115
```

`CV RMS` is cross-validated over eight **contiguous** blocks. Contiguous
matters: at 10 Hz consecutive samples are near-duplicates, so a random
split leaks neighbours across the fold boundary and reports an error far
below the truth.

Three checks the script prints, and what to do about each:

- **`QUADRATIC`** — if the quadratic cross-validates worse, linear is
  right and the extra terms only fit noise. That is the expected result:
  a rigid bar with linear-elastic gauges obeys superposition.
- **`STATIC vs DYNAMIC`** — if the error falls on the slower subsets, the
  limit is motion during sampling, not the model. Collect static points.
- **`wrench conditioning`** — a ratio above about 20 means one direction
  is barely represented and its gains are unreliable. Add loadings there.

---

## 5. Validate the fit

```bash
ros2 launch load_cell_bridge validate.launch.py
```

Brings up everything the collection launch does, plus the validation plot:
the xterm, the apparatus visualizer, and a three-panel rolling comparison.

It loads the newest `calibration*.yaml` from `output_dir`. To pin one:

```bash
ros2 launch load_cell_bridge validate.launch.py \
  calibration_file:=~/Desktop/calib_assets/calib_data/cal_20260803.yaml
```

Or run the validator alone against an already-running session:

```bash
ros2 run load_cell_bridge validate_calibration.py \
  --ros-args -p search_dir:=~/Desktop/calib_assets/calib_data
```

### Using it

Keys act with the **plot window focused**:

| Key | Effect |
|---|---|
| Enter | start / stop comparing |
| `t` | tare all six load cells |
| `z` | zero both encoders |
| `c` | clear the error statistics |
| `q` | quit |

Two independent Enter keys, which is deliberate:

| Window | Enter does |
|---|---|
| xterm | start / stop **recording** to YAML |
| validation plot | start / stop **comparing** |

So a validation run can itself be recorded, and the resulting file feeds
straight back into `fit_calibration.py` as more training data.

Green dots are board B's ground truth, the red line is board A's
prediction through `M`. The window shows the last 5 seconds. The recorder
must be running: its `/recorder/ground_truth_wrench` is the reference.
Using the recorder's own output rather than recomputing the wrench in the
validator guarantees the comparison uses exactly the definition the
calibration was fitted against.

### Reading the comparison

The red line should sit on the green dots.

| What you see | Likely cause |
|---|---|
| constant offset between red and green | `w0` is stale — the rig was not tared before the training data was recorded |
| red under- or over-shooting the peaks | a gain is off; re-fit with more data at that magnitude |
| scatter that grows when things move fast | timing skew between the boards, not a calibration fault |
| good on some directions, poor on others | the training set did not excite that direction |

The footer shows running RMS and worst-case error per axis. Compare those
against `cv_rms` in the calibration file: **materially worse live than in
cross-validation means the calibration does not generalise**, usually
because the validation loading differs from anything in the training set.

The y-axis auto-scales to the visible window, so a quiet stretch will zoom
in and make small errors look dramatic. Trust the RMS in the footer rather
than the apparent gap.

### Using the calibration elsewhere

```yaml
calibration:
  M:
    fx: [9.2543, -2.5578, -2.8212, 8.8946]
    fy: [0.4943, -8.2356, 10.2656, 0.7954]
    tau: [-3.5684, -0.1909, -0.2806, 3.2885]
  w0: {fx: -0.3738, fy: 0.2495, tau: 0.2829}
  M_row_major: [9.2543, ...]        # same matrix, flattened
```

Apply as `w = M @ a + w0`, with `a` the four board A cells in kg and `w`
in N, N, N*m. In C++:

```cpp
Eigen::Map<const Eigen::Matrix<double, 3, 4, Eigen::RowMajor>> M(flat.data());
```

`fit_quality` carries R² and both error figures, so a node loading the
file can tell how much to trust it. `consistency_vector` is a bonus: four
sensors span a three dimensional wrench, so one direction carries no
information. Compute `c . a` live — a drift from its usual value means a
cell has shifted or a mount has loosened.

---

## 6. Data format

```yaml
session:
  created: "2026-08-03T10:21:51+0900"
  rate_hz: 10.0
  boards: [board_a, board_b]
  ground_truth:
    moment_arm_m: 0.108
    force_scale_n_per_kg: 9.80665
    formula:
      sign_convention: compression positive
      fx: "F1*cos(theta1) + F2*cos(theta2)"
      fy: "-F1*sin(theta1) - F2*sin(theta2)"
      tau: "-r*F1*cos(theta1) + r*F2*cos(theta2)"
samples:
  - t: 0.100000
    ros_time: 1785720111.624299
    iso_time: "2026-08-03T10:21:51+0900"
    complete: true
    stamp_spread_ms: 37.064
    load_cells_kg: [c1, c2, c3, c4, c5, c6]
    encoders_deg: [333.721, 8.350]
    age_ms: {board_a: 48.9, board_b: 11.8}
    boards:
      board_a: {received: true, stamp: ..., board_millis: 2568865, load_cells_kg: [...], encoders_deg: []}
      board_b: {received: true, stamp: ..., board_millis: 85684,  load_cells_kg: [...], encoders_deg: [...]}
    ground_truth: {valid: true, F1_kg: ..., F2_kg: ..., theta1_deg: ..., theta2_deg: ..., fx: ..., fy: ..., tau: ...}
```

Notes for anyone writing their own reader:

- **Both boards are stamped by one clock**, the PC's, taken the instant
  each serial line finishes parsing. The boards' own `millis()` values
  cannot be compared with each other — two crystals drift — but they are
  carried through so that drift stays measurable.
- **`stamp_spread_ms`** is the gap between the two boards' stamps. It is
  the number that says whether a row taken during motion is trustworthy.
- **`.nan`** is YAML's own spelling and loads as `float('nan')`. It means
  that channel did not answer. Drop such rows when fitting rather than
  treating them as zero.
- **`ground_truth` stores its inputs** alongside its outputs, so if the
  moment arm or a sign turns out wrong later you can recompute from the
  same file instead of re-running the experiment.

---

## 7. Topics and services

```
/board_a/sample                 load_cell_bridge/SensorSample   stamped, continuous
/board_b/sample                 load_cell_bridge/SensorSample
/board_a/load_cells             std_msgs/Float32MultiArray
/board_b/encoders               std_msgs/Float32MultiArray
/recorder/merged                load_cell_bridge/SensorSample   while recording
/recorder/ground_truth_wrench   geometry_msgs/WrenchStamped     always

/board_a/tare                   std_srvs/Trigger
/board_b/tare                   std_srvs/Trigger
/board_b/zero_encoders          std_srvs/Trigger
/recorder/start                 std_srvs/Trigger
/recorder/stop                  std_srvs/Trigger
/recorder/toggle                std_srvs/Trigger
/recorder/label                 std_msgs/String
```

Everything the keyboard does is scriptable:

```bash
ros2 service call /board_b/zero_encoders std_srvs/srv/Trigger
ros2 topic pub --once /recorder/label std_msgs/msg/String "{data: '20 kg'}"
ros2 service call /recorder/start std_srvs/srv/Trigger
ros2 topic echo /recorder/ground_truth_wrench
```

---

## 8. Operational notes

**Opening a port resets the board.** DTR toggles on open, so each node
waits `startup_delay_ms` (2500) before trusting what it reads.
Auto-detection probes the ports first, resetting them once more — expect a
few seconds before data appears.

**Both boards auto-tare 3 s after reset.** Have the rig unloaded at
launch, or press `t` afterwards.

**Port numbers drift** across replugs and suspends. Auto-detection handles
it, but for a permanent fix the two CH340 chips carry different firmware
revisions, which is a stable discriminator:

```bash
udevadm info -a -n /dev/ttyUSB0 | grep -m1 bcdDevice
```

```
# /etc/udev/rules.d/99-arduino.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", ATTRS{bcdDevice}=="0264", SYMLINK+="arduino_a"
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", ATTRS{bcdDevice}=="8134", SYMLINK+="arduino_b"
```

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

**`validate.launch.py` shadows the defaults in `sensors.launch.py`.** It
declares its own copies in order to pass them through, so if you change
`output_dir` or `file_prefix` in one, change it in the other — otherwise
the two launches write to different places without saying so.

**Load cell calibration factors live in the sketches.** For a Curiotec
CSBA-50L the theoretical figure at HX711 gain 128 is
`2147483 x 3.0 mV/V / 50 kg = 128849` counts per kg. Calibrate each
channel against a known mass, paste the factor in, re-flash. A measured
value within a few percent confirms the wiring; wildly off usually means
the cell wiring is wrong — the CSBA map is
`RED=EX+, WHITE=EX-, GREEN=SIG+, BLUE=SIG-`, with **white as excitation
minus, not signal**.

**Encoder timing is load-bearing.** In `encoder_arduino`, the 9 us half
period, the two-frame `0xFFFF` then `0x0000` sequence with CS released
between, and the mode-1 edge timing are what make the SE360A respond.
Hardware SPI cannot clock that slowly on a 16 MHz AVR. Do not "tidy" it.

**Diagnostics on board B.** Send `d` for a raw encoder dump, `s` to stop,
`i` for the identity line:

```bash
stty -F /dev/ttyUSB1 115200 raw -echo -hupcl
cat /dev/ttyUSB1 &
echo -n 'd' > /dev/ttyUSB1
```

`0x0000` while rotating means nothing is arriving over SPI; a changing
value means the encoder is alive.

**If `recorder_node` segfaults in libfastrtps**, switch middleware:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```