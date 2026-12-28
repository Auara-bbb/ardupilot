# AP_FLAKE8_CLEAN
"""Render Gazebo ground truth, without substituting EKF coordinates."""
import csv

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def render(root):
    with (root / "summary.csv").open() as stream:
        records = list(csv.DictReader(stream))
    fig, (plan, profile) = plt.subplots(1, 2, figsize=(12, 6), layout="constrained")
    dots, ax = plt.subplots(figsize=(7, 7), layout="constrained")
    for group, color in [("stock", "#1363a6"), ("rtk", "#c34b21")]:
        errors = []
        passes = 0
        rows = [r for r in records if r["group"] == group]
        for row in rows:
            if not row["error_m"]:
                continue
            path = root / (row["pair"] + "_" + group) / "pose.csv"
            with path.open() as stream:
                poses = list(csv.DictReader(stream))
            origin = next(i for i, p in enumerate(poses) if p["phase"] == "arm") - 1
            pad, landed = poses[origin], poses[-1]
            if (path.parent / "endpoints.csv").exists():
                with (path.parent / "endpoints.csv").open() as stream:
                    pad, landed = csv.DictReader(stream)
            delta = np.array([float(landed[k]) - float(pad[k]) for k in "xy"])
            recorded = [float(row["dx_m"]), float(row["dy_m"]), float(row["error_m"])]
            if not np.allclose([*delta, np.linalg.norm(delta)], recorded, atol=1e-5, rtol=0):
                raise ValueError(f"Gazebo coordinates disagree with summary for {path.parent}")
            xyz = np.array([[float(p[k]) for k in "xyz"] for p in poses[origin:]])
            x, y, z = (xyz - [float(pad[k]) for k in "xyz"]).T
            plan.plot(x, y, color=color, alpha=0.6, label=group if not errors else None)
            profile.plot(np.hypot(x, y), z, color=color, alpha=0.6)
            passed = row["status"] == "PASS"
            passes += passed
            errors.append(float(row["error_m"]) * 100)
            ax.scatter(float(row["dx_m"]) * 100, float(row["dy_m"]) * 100,
                       marker=("o" if group == "stock" else "^") if passed else "x",
                       color=color, s=60, alpha=0.8)
        label = f"{group}  pass {passes}/{len(rows)}"
        if errors:
            label += f"   mean {np.mean(errors):.2f}   P95 {np.percentile(errors, 95):.2f} cm"
        ax.scatter([], [], color=color, label=label)
        print(label)
    plan.set(title="Flight path", xlabel="Gazebo X (m)", ylabel="Gazebo Y (m)")
    plan.set_aspect("equal", adjustable="datalim")
    if plan.lines:
        plan.legend()
    profile.set(title="Height profile", xlabel="Horizontal distance to pad (m)", ylabel="Height (m)")
    ax.add_patch(plt.Circle((0, 0), 15, color="gray", fill=False, linestyle="--"))
    ax.scatter(0, 0, marker="+", color="black", label="Pad   /   dashed circle: 15 cm   /   x: failed")
    ax.set(title="Gazebo landing offsets", xlabel="X offset (cm)", ylabel="Y offset (cm)")
    extent = max([17] + [115 * float(r["error_m"]) for r in records if r["error_m"]])
    ax.set(xlim=(-extent, extent), ylim=(-extent, extent))
    ax.set_aspect("equal")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1))
    for axis in (plan, profile, ax):
        axis.grid(alpha=0.2)
    fig.savefig(root / "trajectory.png", dpi=160)
    dots.savefig(root / "landing_scatter.png", dpi=160)
    plt.close(fig)
    plt.close(dots)
