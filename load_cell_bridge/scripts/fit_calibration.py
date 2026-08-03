#!/usr/bin/env python3
"""
Fit a mapping from board A's four load cells to the ground truth wrench.

    python3 fit_calibration.py calib_data_*.yaml
    python3 fit_calibration.py calib_data_*.yaml -o my_cal.yaml --no-plot

Fits  w = M @ a + w0,  where a is the four board A readings in kg and w is
(Fx, Fy, tau) in N and N*m.

Produces:
  calibration.yaml   the fitted matrix, offsets and fit quality, in a form
                     a ROS2 node can load directly
  calibration_fit.png  three panels of time vs Fx, Fy, tau: ground truth as
                     green dots, the model's prediction as a red curve

Several files can be given at once; they are concatenated, which is how to
combine sessions taken at different loading configurations. Each file's
time axis is offset so the plot reads continuously, and the boundaries are
marked.
"""

import argparse
import datetime
import sys

import numpy as np
import yaml

NAMES = ["fx", "fy", "tau"]
LABELS = ["Fx", "Fy", "tau"]
UNITS = ["N", "N", "N*m"]


# ------------------------------------------------------------------
def load(paths):
    A, W, T, src = [], [], [], []
    t_offset = 0.0
    bounds = []
    for p in paths:
        d = yaml.safe_load(open(p))
        n_before = len(A)
        tmax = 0.0
        for r in d.get("samples", []):
            if not r.get("complete"):
                continue
            g = r.get("ground_truth") or {}
            if not g.get("valid"):
                continue
            a = r["boards"]["board_a"]["load_cells_kg"]
            if len(a) != 4:
                continue
            w = [g["fx"], g["fy"], g["tau"]]
            if np.isnan(a).any() or np.isnan(w).any():
                continue          # a nan means that channel did not answer
            A.append(a)
            W.append(w)
            T.append(r["t"] + t_offset)
            src.append(p)
            tmax = max(tmax, r["t"])
        if len(A) > n_before:
            bounds.append(t_offset)
            t_offset += tmax + 1.0        # 1 s gap between sessions
    return (np.array(A), np.array(W), np.array(T), np.array(src), bounds)


def design(A, quad=False):
    cols = [np.ones(len(A))] + list(A.T)
    if quad:
        for i in range(4):
            for j in range(i, 4):
                cols.append(A[:, i] * A[:, j])
    return np.column_stack(cols)


def blocked_cv(A, W, quad=False, k=8):
    """Contiguous folds.

    Samples arrive at 10 Hz and are heavily autocorrelated, so a random
    split puts near-duplicate rows on both sides of the boundary and
    reports an error far below the truth.
    """
    n = len(A)
    idx = np.arange(n)
    err = np.zeros((0, 3))
    for f in np.array_split(idx, k):
        tr = np.setdiff1d(idx, f)
        M, *_ = np.linalg.lstsq(design(A[tr], quad), W[tr], rcond=None)
        err = np.vstack([err, design(A[f], quad) @ M - W[f]])
    return np.sqrt((err ** 2).mean(0))


# ------------------------------------------------------------------
def write_yaml(path, M, w0, r2, rms, cv, span, n, paths, cons, quad_cv):
    """Emit the calibration in a form a ROS2 node can consume.

    Both a per-output mapping and a flat row-major array are given: the
    first is readable, the second drops straight into an Eigen matrix or a
    std::vector<double> parameter without any per-key plumbing.
    """
    flat = [float(v) for row in M for v in row]     # 3x4, row major

    doc = {
        "calibration": {
            "created": datetime.datetime.now().astimezone().isoformat(
                timespec="seconds"),
            "source_files": [str(p) for p in paths],
            "n_samples": int(n),
            "model": "linear",
            "equation": "w = M @ a + w0",
            "inputs": ["board_a_cell_1", "board_a_cell_2",
                       "board_a_cell_3", "board_a_cell_4"],
            "input_unit": "kg",
            "outputs": ["fx", "fy", "tau"],
            "output_units": {"fx": "N", "fy": "N", "tau": "N*m"},

            # M[output][input]
            "M": {NAMES[j]: [float(x) for x in M[j]] for j in range(3)},
            "M_row_major": flat,
            "M_shape": [3, 4],
            "w0": {NAMES[j]: float(w0[j]) for j in range(3)},
            "w0_vector": [float(x) for x in w0],

            "fit_quality": {
                "r_squared": {NAMES[j]: float(r2[j]) for j in range(3)},
                "train_rms": {NAMES[j]: float(rms[j]) for j in range(3)},
                "cv_rms": {NAMES[j]: float(cv[j]) for j in range(3)},
                "cv_rms_percent_of_span": {
                    NAMES[j]: float(100 * cv[j] / span[j]) for j in range(3)},
                "cv_method": "8 contiguous blocks",
                "quadratic_cv_rms": {
                    NAMES[j]: float(quad_cv[j]) for j in range(3)},
            },

            # Four sensors span a three dimensional wrench, so one
            # direction carries no information. c . a stays near constant
            # in normal operation; drift means a cell has shifted or a
            # mount has loosened.
            "consistency_vector": [float(x) for x in cons],
        }
    }

    with open(path, "w") as f:
        f.write("# Load cell to wrench calibration.\n")
        f.write("# Apply as:  w = M @ a + w0\n")
        f.write("#   a  = board A load cells 1..4, in kg\n")
        f.write("#   w  = (fx, fy, tau) in N, N, N*m\n")
        f.write("# M_row_major is the same matrix flattened row major,\n")
        f.write("# for loading straight into an Eigen::Matrix<double,3,4>.\n\n")
        yaml.safe_dump(doc, f, default_flow_style=False, sort_keys=False)


def fit_summary_text(M, w0, r2):
    """The fitted model as a fixed-width block for the figure footer.

    Kept in the image itself so a plot can never be separated from the
    numbers that produced it.
    """
    lines = [
        "w = M a + w0        a = board A cells 1..4 [kg]"
        "        w = (Fx, Fy, tau) [N, N, N*m]",
        "",
        f"{'':>6}{'a1':>11}{'a2':>11}{'a3':>11}{'a4':>11}"
        f"{'w0':>13}{'R²':>11}",
    ]
    for j in range(3):
        lines.append(
            f"{LABELS[j]:>6}"
            + "".join(f"{M[j, i]:11.4f}" for i in range(4))
            + f"{w0[j]:13.4f}{r2[j]:11.4f}")
    return "\n".join(lines)


def make_plot(path, T, W, P, bounds, r2, cv, M, w0):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 1, figsize=(12, 10.6), sharex=True)
    for j, ax in enumerate(axes):
        ax.scatter(T, W[:, j], s=14, c="green", alpha=0.55,
                   label="ground truth (board B)", zorder=2)
        ax.plot(T, P[:, j], c="red", lw=1.2,
                label="fitted from board A", zorder=3)

        for b in bounds[1:]:
            ax.axvline(b, color="grey", ls=":", lw=0.8, zorder=1)

        ax.set_ylabel(f"{LABELS[j]}  [{UNITS[j]}]")
        ax.grid(alpha=0.25)
        ax.set_title(
            f"{LABELS[j]}      R² = {r2[j]:.4f}      "
            f"cross-validated RMS = {cv[j]:.3f} {UNITS[j]}",
            fontsize=10, loc="left")
        if j == 0:
            ax.legend(loc="upper right", fontsize=9)

    axes[-1].set_xlabel("time  [s]")
    fig.suptitle("Linear fit: board A load cells to ground truth wrench",
                 fontsize=12)

    # Reserve the bottom strip before laying out, so the footer cannot
    # overlap the axes at any figure size.
    fig.tight_layout(rect=[0, 0.145, 1, 1])
    fig.text(0.5, 0.075, fit_summary_text(M, w0, r2),
             family="monospace", fontsize=9.5,
             ha="center", va="center", linespacing=1.5,
             bbox=dict(boxstyle="round,pad=0.6", facecolor="#f5f5f5",
                       edgecolor="#bbbbbb"))

    fig.savefig(path, dpi=130)
    plt.close(fig)


# ------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", help="calib_data_*.yaml")
    ap.add_argument("-o", "--out", default="calibration.yaml")
    ap.add_argument("-p", "--plot", default="calibration_fit.png")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    A, W, T, src, bounds = load(args.files)
    if len(A) < 20:
        sys.exit(f"only {len(A)} usable rows - not enough to fit")

    span = W.max(0) - W.min(0)
    print(f"{len(A)} usable rows from {len(set(src))} file(s)")
    print("wrench span:  " + "   ".join(
        f"{LABELS[j]} {W[:,j].min():.1f} to {W[:,j].max():.1f} {UNITS[j]}"
        for j in range(3)))

    # excitation: can all twelve gains actually be identified?
    sw = np.linalg.svd(W - W.mean(0), compute_uv=False)
    print(f"\nwrench conditioning: singular values {np.round(sw,1)}, "
          f"ratio {sw[0]/sw[-1]:.1f}")
    if sw[0] / sw[-1] > 20:
        print("  ** poorly excited: one direction is barely represented,")
        print("  ** so gains along it will be unreliable. Add loadings there.")

    X = design(A)
    Mfull, *_ = np.linalg.lstsq(X, W, rcond=None)
    w0 = Mfull[0]
    M = Mfull[1:].T                       # 3x4, M[output][input]
    P = X @ Mfull                         # predictions
    R = P - W
    rms = np.sqrt((R ** 2).mean(0))
    cv = blocked_cv(A, W)
    r2 = np.array([
        1 - (R[:, j] ** 2).sum() / ((W[:, j] - W[:, j].mean()) ** 2).sum()
        for j in range(3)])

    print("\nLINEAR MODEL   w = M @ a + w0")
    print(f"      {'':>6} {'Fx':>10} {'Fy':>10} {'tau':>10}")
    for i in range(4):
        print(f"      a{i+1:<5} {M[0,i]:10.4f} {M[1,i]:10.4f} {M[2,i]:10.4f}")
    print(f"      {'w0':<6} {w0[0]:10.4f} {w0[1]:10.4f} {w0[2]:10.4f}")

    print(f"\n  {'':4} {'train RMS':>10} {'CV RMS':>10} {'CV %span':>10} {'R^2':>8}")
    for j in range(3):
        print(f"  {LABELS[j]:4} {rms[j]:10.4f} {cv[j]:10.4f} "
              f"{100*cv[j]/span[j]:9.2f}% {r2[j]:8.4f}")

    cvq = blocked_cv(A, W, quad=True)
    worse = sum(cvq[j] > cv[j] for j in range(3))
    print("\nQUADRATIC (adds 10 cross terms)")
    for j in range(3):
        print(f"  {LABELS[j]:4} CV {cvq[j]:8.4f}   "
              f"change vs linear {100*(cvq[j]-cv[j])/cv[j]:+6.1f}%")
    print("  -> " + ("linear is the right model; the extra terms only fit noise"
                     if worse >= 2 else
                     "curvature is real; consider keeping the quadratic terms"))

    _, sa, va = np.linalg.svd(A - A.mean(0), full_matrices=False)
    cons = va[-1]
    print(f"\nREDUNDANCY CHECK  (4 sensors, 3 DOF)")
    print(f"  singular values {np.round(sa,2)}   smallest/largest {sa[-1]/sa[0]:.3f}")
    print(f"  consistency vector c = {np.round(cons,4)}")

    dW = np.gradient(W, T, axis=0)
    speed = np.abs(dW).max(1)
    print("\nSTATIC vs DYNAMIC  (RMS as % of the span each subset covers)")
    for lab, q in [("all rows", 1.0), ("slowest 50%", 0.5), ("slowest 25%", 0.25)]:
        m = speed <= np.quantile(speed, q)
        Mm, *_ = np.linalg.lstsq(X[m], W[m], rcond=None)
        Rm = X[m] @ Mm - W[m]
        rr = np.sqrt((Rm ** 2).mean(0))
        sp = W[m].max(0) - W[m].min(0)
        print(f"  {lab:>12} n={m.sum():4d}  " + "  ".join(
            f"{LABELS[j]} {100*rr[j]/sp[j]:5.2f}%" for j in range(3)))
    print("  -> if the error falls on the slower subsets, the limit is motion")
    print("     during sampling, not the model. Collect static points.")

    write_yaml(args.out, M, w0, r2, rms, cv, span, len(A),
               args.files, cons, cvq)
    print(f"\nwrote {args.out}")

    if not args.no_plot:
        make_plot(args.plot, T, W, P, bounds, r2, cv, M, w0)
        print(f"wrote {args.plot}")


if __name__ == "__main__":
    main()