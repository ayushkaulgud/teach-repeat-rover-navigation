"""Render the report figures from the Freiburg benchmark CSV files."""

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

OUT = Path(__file__).resolve().parents[1] / "results/recovery"
CREAM = "#fbf9f0"
TEAL = "#147a73"
GRAY = "#68716d"
RUST = "#ad4438"
GOLD = "#b47c31"

plt.rcParams.update({
    "figure.facecolor": CREAM, "axes.facecolor": CREAM, "font.size": 15,
    "axes.spines.right": False, "axes.spines.top": False,
})


def read(name):
    with (OUT / name).open(newline="", encoding="utf-8") as source:
        return list(csv.DictReader(source))


def save(fig, name):
    fig.savefig(OUT / name, dpi=145)
    plt.close(fig)


def audit_figures():
    rows = read("map_audit.csv")
    _, ax = plt.subplots(figsize=(12, 5.4))
    scans = [r["route_scans"].split("-")[0] for r in rows]
    fine = [float(r["miner_minimum_m"]) for r in rows]
    coarse = [float(r["original_repeat_minimum_m"]) for r in rows]
    x = np.arange(len(rows))
    ax.bar(x - .18, fine, .35, color=TEAL, label="Route selection, 10 cm cells")
    ax.bar(x + .18, coarse, .35, color=RUST, label="Original repeat, 25 cm cells")
    for pos, values in ((x-.18, fine),(x+.18, coarse)):
        for p, value in zip(pos, values):
            ax.text(p, value + (.02 if value >= 0 else -.02), f"{value:.2f}",
                    va="bottom" if value >= 0 else "top", ha="center", weight="bold")
    ax.axhline(.15, linestyle="--", color=GRAY, linewidth=1.2, label="Original planning margin")
    ax.axhline(0, color=GRAY, linewidth=.9)
    ax.set(xticks=x, xticklabels=[f"Route {v}" for v in scans],
           ylabel="Minimum model clearance (m)", ylim=(-.53,.43))
    ax.legend(loc="upper center", bbox_to_anchor=(.5,1.13), ncol=3,
              frameon=False, fontsize=12)
    ax.figure.subplots_adjust(left=.12, right=.98, bottom=.12, top=.84)
    save(ax.figure, "map_audit.png")

    rows = read("localization_audit.csv")[1:]
    metrics = [("median_drive_median_m", "Typical position error"),
               ("median_drive_p95_m", "95th-percentile position error")]
    fig, axs = plt.subplots(1, 2, figsize=(12, 5.4))
    for ax, (key, title) in zip(axs, metrics):
        values = [float(r[key]) for r in rows]
        bars = ax.barh([0, 1], values, height=.46, color=[GOLD, TEAL])
        ax.set(yticks=[0,1], yticklabels=["Wheel odometry","Odometry + ICP"],
               xlim=(0,max(values)*1.29), xlabel="Position error (m)")
        ax.set_title(title, loc="left", fontsize=15, weight="bold")
        ax.invert_yaxis()
        ax.grid(axis="x", alpha=.25)
        for bar, val in zip(bars, values):
            ax.text(val + max(values)*.035, bar.get_y()+bar.get_height()/2,
                    f"{val:.2f} m", va="center", weight="bold")
    fig.subplots_adjust(left=.18,right=.98,bottom=.17,top=.86,wspace=.76)
    save(fig, "localization_audit.png")



def results_figure():
    base = [r for name in ("development.csv", "holdout.csv") for r in read(name)]
    calibrated = read("calibrated.csv")
    fallback = read("fallback.csv")
    floor = read("residual_floor.csv")
    fixture = lambda r, method, mode: r["method"] == method and r["mode"] == mode
    variants = [
        ("25 cm + original A* + ICP", [r for r in base if r["grid_m"] == "0.25"
                                     and fixture(r, "Local A*", "closed-loop ICP")]),
        ("10 cm + original A* + ICP", [r for r in base if r["grid_m"] == "0.1"
                                     and fixture(r, "Local A*", "closed-loop ICP")]),
        ("10 cm + original A* + calibrated ICP", [r for r in calibrated
                                                if r["method"] == "Local A*"]),
        ("10 cm + fallback A* + calibrated ICP", fallback),
        ("10 cm + fallback A* + ICP residual floor", floor),
    ]
    _, ax = plt.subplots(figsize=(12, 5.2))
    splits = ["development", "holdout"]
    x = np.arange(len(variants))
    for i, split in enumerate(splits):
        for j, (_, rows) in enumerate(variants):
            cases = [r for r in rows if r["split"] == split]
            n = sum(r["stop_reason"] == "goal" for r in cases)
            assert len(cases) == (6 if i == 0 else 4)
            y = x[j] + (i - .5) * .32
            ax.barh(y, n / len(cases), height=.27, color=[TEAL, GOLD][i],
                    label=["Development starts", "Holdout starts"][i] if j == 0 else None)
            ax.text(n / len(cases) + .023, y, f"{n}/{len(cases)}",
                    ha="left", va="center", weight="bold")
    ax.set(yticks=x, yticklabels=[n for n, _ in variants], xlim=(0, 1.14),
           xticks=[0,.25,.5,.75,1], xticklabels=["0%","25%","50%","75%","100%"],
           xlabel="Reached the goal within 0.25 m")
    ax.invert_yaxis()
    ax.grid(axis="x", alpha=.22)
    ax.legend(loc="lower center", bbox_to_anchor=(.5,1.01), ncol=2, frameon=False, fontsize=12)
    ax.figure.subplots_adjust(left=.43, right=.98, bottom=.18, top=.84)
    save(ax.figure, "completion.png")


def trace_figure():
    from recorded_demo import RecordedMap, read_log

    start, stop = 7700, 8110
    poses, points = read_log(map_start=start-60, map_stop=stop+60)
    world = RecordedMap(poses, points, start, stop, resolution=.1)
    show = lambda r: (r["route"] == "7700-8109" and r["grid_m"] == "0.1"
                      and float(r["offset_m"]) == .8)
    before = [r for r in read("development_traces.csv") if show(r)
              and r["method"] == "Local A*" and r["mode"] == "closed-loop ICP"]
    after = [r for r in read("fallback_traces.csv") if show(r)]
    assert before and after
    fig, ax = plt.subplots(figsize=(12,5.4))
    ax.scatter(*world.obstacle_xy.T, s=4, c="#aaaba3", alpha=.6, label="Recorded laser cells")
    ax.plot(*world.reference.T, "--", c=GRAY, lw=2, label="Taught line")
    for rows, color, label in ((before,RUST,"Original ICP: contact"),(after,TEAL,"Calibrated ICP + fallback: goal")):
        x = [float(r["x_m"]) for r in rows]
        y = [float(r["y_m"]) for r in rows]
        ax.plot(x,y,c=color,lw=2.7,label=label)
        ax.scatter(x[-1],y[-1],c=color,s=75,marker="X",zorder=5)
    ax.scatter(*world.reference[-1], s=110, marker="*", color="#151515", label="Goal", zorder=6)
    ax.set(xlabel="Freiburg map x (m)", ylabel="Freiburg map y (m)",
           xlim=(world.reference[:,0].min()-2,world.reference[:,0].max()+2),
           ylim=(world.reference[:,1].min()-2,world.reference[:,1].max()+2))
    ax.set_aspect("equal",adjustable="box")
    ax.legend(loc="center left", bbox_to_anchor=(1.01,.5), frameon=False, fontsize=12)
    fig.subplots_adjust(left=.1,right=.66,bottom=.16,top=.98)
    save(fig,"matched_trace.png")



def confirmation_figure():
    _, ax = plt.subplots(figsize=(12, 5.2))
    for i,(filename, label) in enumerate((
        ("confirmation_baseline.csv","Original A* and ICP"),
        ("confirmation_revised.csv","Revised repeat system"),
    )):
        rows = read(filename)
        assert len(rows) == 6
        goals = sum(r["stop_reason"]=="goal" for r in rows)
        contacts = sum(r["stop_reason"]=="bullet_contact" for r in rows)
        timeouts = sum(r["stop_reason"]=="time_limit" for r in rows)
        left = 0
        for n, color, desc in ((goals, TEAL, "Reached goal"), (contacts, RUST, "Contact"),
                               (timeouts, GRAY, "Timed out")):
            if n:
                ax.barh(i, n, left=left, color=color, height=.45)
                ax.text(left+n/2, i, f"{n} {desc.lower()}", color="white",
                        ha="center", va="center", weight="bold", fontsize=13)
            left += n
    ax.set(yticks=[0,1], yticklabels=["Original A* and ICP", "Revised repeat system"],
           xlim=(0,6), xticks=np.arange(7), xlabel="Matched starts on three unused route windows")
    ax.invert_yaxis()
    ax.grid(axis="x", alpha=.22)
    ax.figure.subplots_adjust(left=.27, right=.97, bottom=.19, top=.94)
    save(ax.figure, "confirmation.png")


if __name__ == "__main__":
    audit_figures()
    results_figure()
    trace_figure()
    confirmation_figure()
