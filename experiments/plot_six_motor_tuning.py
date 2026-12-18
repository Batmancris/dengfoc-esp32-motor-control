"""Create consistent, publication-style summaries from the six-motor PID records.

Reads only archived CSV files. It never connects to ODrive hardware.
Run from any directory with the configured Python 3.9 environment.
"""
from __future__ import annotations

import csv
import math
import re
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D


OUT = Path(__file__).resolve().parent
FIGURES = OUT / "figures"
PNG_DIR = FIGURES / "png"
SVG_DIR = FIGURES / "svg"
DATA_DIR = OUT / "data"
for folder in (PNG_DIR, SVG_DIR, DATA_DIR):
    folder.mkdir(parents=True, exist_ok=True)

MOTORS = [
    dict(key="m2006_a1", label="M2006 A1", board="M06-A", axis=0,
         p=(.008,), i=(.015,), pos=50., pos_step=5., family="m2006", persisted="RAM candidate; not Flash verified"),
    dict(key="m2006_a2", label="M2006 A2", board="M06-A", axis=1,
         p=(.0075,), i=(.010,), pos=40., pos_step=5., family="m2006", persisted="RAM candidate; not Flash verified"),
    dict(key="m2006_b1", label="M2006 B1", board="M06-B", axis=0,
         p=(.0038,), i=(.0075,), pos=2.7, pos_step=5., family="m2006", persisted="RAM candidate; not Flash verified"),
    dict(key="m2006_b2", label="M2006 B2", board="M06-B", axis=1,
         p=(.0038,), i=(.0005,), pos=2.6, pos_step=5., family="m2006", persisted="RAM candidate; not Flash verified"),
    dict(key="m3508_a0", label="M3508 A0", board="M08-S", axis=0,
         p=(.05,), i=(.01,), pos=2.15, pos_step=1., family="m3508_a0", persisted="Saved; reboot readback verified"),
    dict(key="m3508_b1", label="M3508 B1", board="M08-D", axis=1,
         p=(.075,), i=(.0125,), pos=1.9, pos_step=1., family="m3508_b1", persisted="Saved; reboot readback verified"),
]

COLORS = ["#2166ac", "#b2182b", "#1b7837", "#762a83", "#e08214", "#008c95"]
plt.rcParams.update({
    "font.family": "DejaVu Sans", "font.size": 9,
    "axes.titlesize": 10, "axes.labelsize": 9,
    "xtick.labelsize": 8, "ytick.labelsize": 8,
    "legend.fontsize": 8, "figure.titlesize": 15,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.alpha": .22, "grid.linewidth": .55,
    "savefig.facecolor": "white", "figure.facecolor": "white",
})


def read_csv(path: Path):
    if not path.exists():
        return []
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def num(row, *names, default=float("nan")):
    for name in names:
        value = row.get(name, "")
        if value not in (None, ""):
            try:
                return float(value)
            except (TypeError, ValueError):
                pass
    return default


def rawdir(motor):
    return OUT / "raw" / motor["board"]


def motor_raw_files(motor, stage):
    """The most informative broad-to-fine files; repeated copies are deduplicated by run key."""
    if motor["family"] == "m2006":
        board = motor["board"]
        if stage == "kp":
            if board == "M06-A":
                names = ["m2006_axis0_kp_0p0065.csv", "m2006_axis0_kp_0p013.csv",
                         "velocity_p_wide_long.csv", "velocity_p_wide_long_axis1.csv"]
            else:
                names = ["velocity_p_wide_long.csv", "velocity_p_wide_long_axis1.csv", "velocity_p_fine_long.csv"]
        elif stage == "ki":
            names = (["velocity_i_wide_long.csv", "velocity_pi_fine_long.csv", "velocity_pi_local_long.csv"]
                     if board == "M06-A" else ["velocity_pi_ultrafine.csv"])
        else:
            names = []
    elif motor["family"] == "m3508_a0":
        if stage == "kp":
            names = ["velocity_p_broad_20261211_164642.csv", "velocity_p_fine_20261211_165227.csv"]
        elif stage == "ki":
            names = ["velocity_i_wide_20261211_165653.csv", "velocity_i_fine_20261211_165918.csv"]
        else:
            names = []
    else:
        if stage == "kp":
            names = ["velocity_p_broad_m1_20261211_204810.csv", "velocity_p_broad_m1_20261211_210040.csv",
                     "velocity_p_fine_m1_20261211_211418.csv"]
        elif stage == "ki":
            names = ["velocity_i_broad_m1_20261211_212919.csv", "velocity_i_fine_m1_20261211_214600.csv"]
        else:
            names = []
    return [rawdir(motor) / x for x in names]


def velocity_trials(motor, stage):
    """Return one metric row per captured gain/target/trial, including stopped trials."""
    groups = defaultdict(list)
    for path in motor_raw_files(motor, stage):
        legacy = re.search(r"axis(\d+)_kp_([0-9p]+)(?:_ki_([0-9p]+))?", path.stem)
        legacy_axis = int(legacy.group(1)) if legacy else motor["axis"]
        legacy_kp = float(legacy.group(2).replace("p", ".")) if legacy else float("nan")
        legacy_ki = float(legacy.group(3).replace("p", ".")) if legacy and legacy.group(3) else 0.0
        for r in read_csv(path):
            if int(num(r, "axis", default=legacy_axis)) != motor["axis"]:
                continue
            phase = (r.get("phase") or "").lower()
            if phase and phase not in ("hold", "steady", "measure", "measurement") and not phase.startswith("step_"):
                continue
            kp = num(r, "vel_gain", default=legacy_kp)
            ki = num(r, "vel_integrator_gain", default=legacy_ki)
            target = num(r, "target_turn_s")
            feedback = num(r, "encoder_velocity_turn_s", "velocity_turn_s", "vel_turn_s")
            current = abs(num(r, "Iq_meas_A", "iq_measured_A"))
            if not all(math.isfinite(x) for x in (kp, ki, target, feedback)) or target <= 0:
                continue
            target = round(target, 3)
            repeat = r.get("repeat", "")
            trial_id = r.get("test_id") or (r.get("gain_id", "") + ":" + repeat)
            trial = path.name + ":" + (trial_id or "single")
            groups[(round(kp, 8), round(ki, 8), target, trial)].append((feedback, current, r.get("aborted", "False").lower() == "true"))
    trials = []
    for (kp, ki, target, trial), points in groups.items():
        errors = [abs(x[0] - target) / target * 100 for x in points]
        currents = [x[1] for x in points if math.isfinite(x[1])]
        trials.append(dict(kp=kp, ki=ki, target=target, trial=trial,
                           error_pct=sum(errors) / len(errors),
                           peak_iq=max(currents, default=float("nan")),
                           n=len(points), aborted=any(x[2] for x in points), source=trial.split(":", 1)[0]))
    return trials


def sweep_trials(motor, stage):
    trials = velocity_trials(motor, stage)
    selected_kp = motor["p"][0]
    out = []
    for t in trials:
        if stage == "kp":
            if abs(t["ki"]) > 1e-8:
                continue
            t["gain"] = t["kp"]
        else:
            if abs(t["kp"] - selected_kp) > max(abs(selected_kp) * .08, 1e-5):
                continue
            t["gain"] = t["ki"]
        t["selected"] = abs(t["gain"] - (motor["p"][0] if stage == "kp" else motor["i"][0])) < 1e-7
        out.append(t)
    return out


def position_trials(motor):
    files = []
    if motor["family"] == "m2006":
        if motor["board"] == "M06-A":
            names = ["position_5turn_wide_final.csv", "position_5turn_fine.csv", "position_5turn_repeat_confirm.csv"]
        else:
            names = ["position_5turn_lowgain_sweep.csv", "position_5turn_lowgain_fine.csv",
                     "position_5turn_wide_final.csv", "position_5turn_axis0_edge.csv",
                     "position_5turn_axis1_edge.csv", "position_5turn_axis1_high.csv",
                     "position_5turn_repeat_confirm.csv"]
        files = [rawdir(motor) / n for n in names]
    elif motor["family"] == "m3508_a0":
        files = [rawdir(motor) / n for n in ["position_one_turn_20261211_170537.csv", "position_one_turn_repeat_20261211_170659.csv",
                                                "position_one_turn_repeat_3A_20261211_171529.csv",
                                                "position_one_turn_fine_3A_20261211_172023.csv", "position_one_turn_refine_3A_20261211_172230.csv",
                                                "position_one_turn_final_confirm_3A_20261211_172735.csv"]]
    else:
        files = [rawdir(motor) / n for n in ["position_one_turn_broad_m1_20261211_220158.csv",
                                                "position_one_turn_broad_m1_20261211_220259.csv",
                                                "position_one_turn_fine_m1_20261211_221014.csv"]]
    groups = defaultdict(list)
    for path in files:
        for r in read_csv(path):
            if int(num(r, "axis", default=motor["axis"])) != motor["axis"]:
                continue
            pg = num(r, "pos_gain")
            err = num(r, "position_error_turn")
            if not math.isfinite(pg) or not math.isfinite(err):
                continue
            direction = (r.get("direction") or r.get("phase") or "unspecified").lower()
            repeat = r.get("repeat", "1")
            test_id = r.get("test_id") or r.get("gain_id", "")
            key = (round(pg, 5), direction, repeat, path.name, test_id)
            groups[key].append((abs(err), abs(num(r, "Iq_meas_A", "iq_measured_A")),
                                r.get("aborted", "False").lower() == "true"))
    rows = []
    for (pg, direction, repeat, filename, test_id), points in groups.items():
        currents = [p[1] for p in points if math.isfinite(p[1])]
        repeat_check = "repeat" in filename.lower() or "confirm" in filename.lower()
        rows.append(dict(gain=pg, direction=direction, repeat=repeat, source=filename,
                         test_id=test_id,
                         error=sum(p[0] for p in points) / len(points),
                         peak_iq=max(currents, default=float("nan")), samples=len(points),
                         aborted=any(p[2] for p in points), repeat_check=repeat_check,
                         selected=abs(pg-motor["pos"]) < 1e-6))
    return rows


def save_table(path, headers, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=headers)
        w.writeheader()
        for row in rows:
            w.writerow({k: row.get(k, "") for k in headers})


def grid_axes(title, xlabel, filename, stage, metric):
    all_rows = {m["key"]: sweep_trials(m, stage) for m in MOTORS}
    targets = sorted({r["target"] for rows in all_rows.values() for r in rows})
    cmap = plt.get_cmap("tab10")
    target_colors = {t: cmap(i % 10) for i, t in enumerate(targets)}
    fig, axes = plt.subplots(2, 3, figsize=(13.2, 8.2), sharey=False)
    fig.suptitle(title, y=.985, fontweight="bold")
    export = []
    for idx, (motor, ax) in enumerate(zip(MOTORS, axes.flat)):
        rows = all_rows[motor["key"]]
        value_key = "error_pct" if metric == "error" else "peak_iq"
        ylabel = "Normalized mean absolute speed error (%)" if metric == "error" else "Peak measured |Iq| (A)"
        grouped = defaultdict(list)
        for r in rows:
            if math.isfinite(r[value_key]):
                grouped[(r["target"], r["gain"])].append(r)
                export.append(dict(motor=motor["label"], board_id=motor["board"], axis=motor["axis"],
                                   gain_type=stage, gain=r["gain"], target_turn_s=r["target"], trial=r["trial"],
                                   metric_value=r[value_key], peak_measured_iq_A=r["peak_iq"], samples=r["n"],
                                   aborted=r["aborted"], selected_candidate=r["selected"], source=r["source"]))
        for target in sorted({k[0] for k in grouped}):
            points = sorted([(gain, rs) for (t, gain), rs in grouped.items() if t == target], key=lambda x: x[0])
            xs, means = [], []
            for gain, reps in points:
                complete = [r for r in reps if not r["aborted"]]
                stopped = [r for r in reps if r["aborted"]]
                if complete:
                    vals = np.asarray([r[value_key] for r in complete], dtype=float)
                    mean = float(np.mean(vals))
                    xs.append(gain); means.append(mean)
                    jitter = np.linspace(-.004, .004, len(vals)) * max(abs(gain), .001)
                    ax.scatter(np.asarray([gain] * len(vals)) + jitter, vals, color=target_colors[target],
                               s=10, alpha=.30, linewidths=0, zorder=2)
                    if len(vals) > 1:
                        sd = float(np.std(vals, ddof=1))
                        ax.errorbar([gain], [mean], yerr=[sd], fmt="none", ecolor=target_colors[target],
                                    elinewidth=1.0, capsize=2.5, zorder=4)
                if stopped:
                    # Show stopped captures separately; do not connect them to completed sweep points.
                    for r in stopped:
                        ax.scatter([gain], [r[value_key]], marker="x", s=48, color="#111111", zorder=5)
            if xs:
                ax.plot(xs, means, color=target_colors[target], marker="o", ms=3.5, lw=1.25,
                        label=f"{target:g} turn/s", zorder=3)
        selected = motor["p"][0] if stage == "kp" else motor["i"][0]
        ax.axvline(selected, color="#333333", ls="--", lw=.85)
        ax.set_title(f"{motor['label']}  |  Board {motor['board']} / axis {motor['axis']}", loc="left")
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
        ax.margins(x=.07)
        if metric == "error":
            ax.set_yscale("log")
            ax.margins(y=.15)
        else:
            ax.set_ylim(bottom=0)
    handles, labels = axes.flat[0].get_legend_handles_labels()
    if handles:
        target_handles = [Line2D([0], [0], color=target_colors[t], marker="o", lw=1.2,
                                 label=f"{t:g} turn/s") for t in targets]
        extras = [Line2D([0], [0], color="#333333", ls="--", label="Selected gain"),
                  Line2D([0], [0], color="#111111", marker="x", ls="None", label="Stopped/aborted capture")]
        fig.legend(target_handles + extras, [x.get_label() for x in target_handles + extras], ncol=4,
                   frameon=False, loc="lower center", bbox_to_anchor=(.5, .012))
    fig.text(.5, .115, "Error bars show mean ± 1 SD across independent trial means (n=1: no error bar); faint dots are individual trials.",
             ha="center", fontsize=8)
    fig.tight_layout(rect=(0, .19, 1, .95))
    save_figure(fig, filename)
    save_table(DATA_DIR / f"{filename}_metrics.csv",
               ["motor", "board_id", "axis", "gain_type", "gain", "target_turn_s", "trial", "metric_value",
                "peak_measured_iq_A", "samples", "aborted", "selected_candidate", "source"], export)


def save_figure(fig, stem):
    fig.savefig(PNG_DIR / f"{stem}.png", dpi=320, bbox_inches="tight")
    fig.savefig(SVG_DIR / f"{stem}.svg", bbox_inches="tight")
    plt.close(fig)


def plot_position(metric):
    is_error = metric == "error"
    filename = "position_gain_sweep" if is_error else "position_gain_peak_current"
    title = "Position gain sweep: tracking error by move direction" if is_error else "Position gain sweep: peak measured current by move direction"
    ylabel = "Mean absolute tracking error (turn)" if is_error else "Peak measured |Iq| (A)"
    fig, axes = plt.subplots(2, 3, figsize=(13.2, 8.2), sharey=False)
    fig.suptitle(title, y=.985, fontweight="bold")
    all_moves = {m["key"]: position_trials(m) for m in MOTORS}
    rows_export = []
    direction_styles = {"forward": ("#2166ac", "o", "Forward"), "outbound": ("#2166ac", "o", "Forward"),
                        "return": ("#d95f02", "s", "Return"), "backward": ("#d95f02", "s", "Return")}
    for idx, (motor, ax) in enumerate(zip(MOTORS, axes.flat)):
        moves = all_moves[motor["key"]]
        value_key = "error" if is_error else "peak_iq"
        grouped = defaultdict(list)
        for r in moves:
            if math.isfinite(r[value_key]):
                direction_key = r["direction"] if r["direction"] in direction_styles else "forward"
                grouped[(r["gain"], direction_key, r["repeat_check"])].append(r)
                rows_export.append(dict(motor=motor["label"], board_id=motor["board"], axis=motor["axis"],
                                         step_turn=motor["pos_step"], pos_gain=r["gain"], direction=direction_key,
                                         repeat=r["repeat"], source=r["source"], test_id=r["test_id"],
                                         mean_abs_tracking_error_turn=r["error"], peak_measured_iq_A=r["peak_iq"],
                                         samples=r["samples"], aborted=r["aborted"], repeat_check=r["repeat_check"],
                                         selected_candidate=r["selected"]))
        for direction_key in direction_styles:
            color, direction_marker, label = direction_styles[direction_key]
            for repeat_check in (False, True):
                entries = [(gain, reps) for (gain, d, is_repeat), reps in grouped.items()
                           if d == direction_key and is_repeat == repeat_check]
                if not entries:
                    continue
                entries.sort(key=lambda x: x[0])
                xs, means = [], []
                for gain, reps in entries:
                    complete = [r for r in reps if not r["aborted"]]
                    stopped = [r for r in reps if r["aborted"]]
                    if complete:
                        vals = np.asarray([r[value_key] for r in complete], dtype=float)
                        mean = float(np.mean(vals)); xs.append(gain); means.append(mean)
                        jitter = np.linspace(-.004, .004, len(vals)) * max(abs(gain), .001)
                        ax.scatter(np.asarray([gain] * len(vals)) + jitter, vals, color=color,
                                   s=10, alpha=.35 if repeat_check else .24, linewidths=0, zorder=2)
                        if len(vals) > 1:
                            sd = float(np.std(vals, ddof=1))
                            ax.errorbar([gain], [mean], yerr=[sd], fmt="none", ecolor=color,
                                        elinewidth=1, capsize=2.5, zorder=4)
                    for r in stopped:
                        ax.scatter([gain], [r[value_key]], marker="x", color="#111111", s=40, zorder=5)
                if xs:
                    marker = ("^" if direction_marker == "o" else "v") if repeat_check else direction_marker
                    ax.plot(xs, means, color=color, marker=marker, ms=3.8,
                            lw=1.0 if repeat_check else 1.25,
                            ls="--" if repeat_check else "-",
                            label=f"{label} repeat check" if repeat_check else label, zorder=3)
        ax.axvline(motor["pos"], color="#333333", ls="--", lw=.9)
        boundaries = {"m2006_a1": [145], "m2006_a2": [], "m2006_b1": [2.9], "m2006_b2": [2.8],
                      "m3508_a0": [2.5], "m3508_b1": [2.2, 2.5]}.get(motor["key"], [])
        for b in boundaries:
            ax.axvline(b, color="#b2182b", ls=":", lw=1.0)
        ax.set_title(f"{motor['label']}  |  {motor['pos_step']:g}-turn move", loc="left")
        ax.set_xlabel("Position gain, pos_gain")
        ax.set_ylabel(ylabel)
        ax.set_ylim(bottom=0)
        ax.margins(x=.07)
    extra = [Line2D([0], [0], color="#333333", ls="--", label="Selected gain"),
             Line2D([0], [0], color="#b2182b", ls=":", label="Logged guard / fault boundary"),
             Line2D([0], [0], marker="x", color="#111111", ls="None", label="Stopped/aborted capture")]
    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles + extra, labels + [x.get_label() for x in extra], ncol=3,
               frameon=False, loc="lower center", bbox_to_anchor=(.5, .015))
    fig.text(.5, .135, "Error bars show mean ± 1 SD across move-level results by direction (n=1: no error bar); faint dots are individual moves.",
             ha="center", fontsize=8)
    fig.tight_layout(rect=(0, .22, 1, .95))
    save_figure(fig, filename)
    save_table(DATA_DIR / f"{filename}_metrics.csv",
               ["motor", "board_id", "axis", "step_turn", "pos_gain", "direction", "repeat", "source", "test_id",
                "mean_abs_tracking_error_turn", "peak_measured_iq_A", "samples", "aborted", "repeat_check",
                "selected_candidate"], rows_export)


def final_velocity_files(motor):
    d = rawdir(motor)
    if motor["family"] == "m2006":
        return [d / "velocity_pi_final_5s.csv"]
    if motor["family"] == "m3508_a0":
        return [d / n for n in ["velocity_repeat_20261211_170146.csv", "velocity_high_repeat_20261211_170358.csv",
                                 "velocity_high_repeat_2p8A_20261211_170937.csv",
                                 "velocity_5_repeat_confirm_3A_20261211_171432.csv"]]
    return [d / "velocity_pi_confirm_m1_20261211_215743.csv"]


def final_velocity_summary(motor):
    groups = defaultdict(list)
    for path in final_velocity_files(motor):
        for r in read_csv(path):
            phase = (r.get("phase") or "").lower()
            if phase and phase != "hold":
                continue
            if int(num(r, "axis", default=motor["axis"])) != motor["axis"]:
                continue
            target = num(r, "target_turn_s")
            feedback = num(r, "encoder_velocity_turn_s", "velocity_turn_s")
            if not math.isfinite(target) or target <= 0 or not math.isfinite(feedback):
                continue
            trial = path.name + ":" + (r.get("test_id") or (r.get("gain_id", "") + ":" + r.get("repeat", "")))
            if not trial.strip(":"):
                trial = "single"
            current = abs(num(r, "Iq_meas_A", "iq_measured_A"))
            groups[(target, trial)].append((feedback, current, r.get("aborted", "False").lower() == "true"))
    out = []
    for (target, trial), points in groups.items():
        currents = [p[1] for p in points if math.isfinite(p[1])]
        out.append(dict(target=target, trial=trial,
                        error_pct=sum(abs(p[0]-target) for p in points)/len(points)/target*100,
                        peak_iq=max(currents, default=float("nan")), samples=len(points),
                        aborted=any(p[2] for p in points)))
    return out


def final_summary(metric):
    is_error = metric == "error"
    filename = "final_velocity_validation" if is_error else "final_velocity_peak_current"
    title = "Final velocity PI validation: tracking error" if is_error else "Final velocity PI validation: peak measured current"
    ylabel = "Normalized mean absolute speed error (%)" if is_error else "Peak measured |Iq| (A)"
    fig, axes = plt.subplots(2, 3, figsize=(13.2, 8.2), sharey=True)
    fig.suptitle(title, y=.985, fontweight="bold")
    export = []
    plotted = []
    for idx, (motor, ax) in enumerate(zip(MOTORS, axes.flat)):
        rows = final_velocity_summary(motor)
        value_key = "error_pct" if is_error else "peak_iq"
        grouped = defaultdict(list)
        for r in rows:
            if math.isfinite(r[value_key]):
                grouped[r["target"]].append(r)
                export.append(dict(motor=motor["label"], board_id=motor["board"], axis=motor["axis"],
                                   target_turn_s=r["target"], trial=r["trial"],
                                   mean_abs_tracking_error_pct=r["error_pct"], peak_measured_iq_A=r["peak_iq"],
                                   samples=r["samples"], aborted=r["aborted"], vel_gain=motor["p"][0],
                                   vel_integrator_gain=motor["i"][0]))
        xs, means = [], []
        for target, reps in sorted(grouped.items()):
            completed = [r for r in reps if not r["aborted"]]
            stopped = [r for r in reps if r["aborted"]]
            if completed:
                vals = np.asarray([r[value_key] for r in completed], dtype=float)
                mean = float(np.mean(vals))
                xs.append(target); means.append(mean); plotted.extend(vals.tolist())
                jitter = np.linspace(-.025, .025, len(vals)) if len(vals) > 1 else [0.0]
                ax.scatter(np.asarray([target] * len(vals)) + jitter, vals, color=COLORS[idx], s=11,
                           alpha=.30, linewidths=0, zorder=2)
                if len(vals) > 1:
                    sd = float(np.std(vals, ddof=1))
                    ax.errorbar([target], [mean], yerr=[sd], fmt="none", ecolor=COLORS[idx],
                                elinewidth=1.1, capsize=2.5, zorder=4)
            for r in stopped:
                ax.scatter([target], [r[value_key]], marker="x", s=44, color="#111111", zorder=5)
        if xs:
            ax.plot(xs, means, color=COLORS[idx], lw=1.6, marker="o", ms=4, zorder=3)
        ax.text(.98, .95, f"P={motor['p'][0]:g}   I={motor['i'][0]:g}\n{motor['persisted']}",
                transform=ax.transAxes, ha="right", va="top", fontsize=7,
                bbox=dict(boxstyle="round,pad=.3", fc="white", ec="#bbbbbb", alpha=.9))
        ax.set_title(f"{motor['label']}  |  Board {motor['board']} / axis {motor['axis']}", loc="left")
        ax.set_xlabel("Commanded speed (turn/s)")
        ax.set_ylabel(ylabel)
        ax.set_ylim(bottom=0)
    fig.text(.5, .042, "Error bars show mean ± 1 SD across independent trial means (n=1: no error bar); faint dots are individual trials.",
             ha="center", fontsize=8)
    fig.tight_layout(rect=(0, .075, 1, .95))
    save_figure(fig, filename)
    save_table(DATA_DIR / f"{filename}_metrics.csv",
               ["motor", "board_id", "axis", "target_turn_s", "trial", "mean_abs_tracking_error_pct",
                "peak_measured_iq_A", "samples", "aborted", "vel_gain", "vel_integrator_gain"], export)


def current_tracking_trials(motor):
    """Load unsmoothed Iq command/feedback samples from selected PI validation runs."""
    groups = defaultdict(list)
    for path in final_velocity_files(motor):
        for row in read_csv(path):
            axis = int(num(row, "axis", default=motor["axis"]))
            if axis != motor["axis"]:
                continue
            target = num(row, "target_turn_s")
            kp = num(row, "vel_gain", default=motor["p"][0])
            ki = num(row, "vel_integrator_gain", default=motor["i"][0])
            time_s = num(row, "sample_time_s", "time_s")
            iq_set = num(row, "Iq_set_A", "iq_set_A", "iq_setpoint_A")
            iq_meas = num(row, "Iq_meas_A", "iq_measured_A")
            if not all(math.isfinite(v) for v in (target, time_s, iq_set, iq_meas)) or target <= 0:
                continue
            if abs(kp - motor["p"][0]) > max(abs(motor["p"][0]) * .01, 1e-6):
                continue
            if abs(ki - motor["i"][0]) > max(abs(motor["i"][0]) * .01, 1e-6):
                continue
            target = round(target, 3)
            trial_id = row.get("test_id") or row.get("gain_id") or ""
            repeat = row.get("repeat", "")
            key = (path.name, axis, target, trial_id, repeat)
            groups[key].append(dict(time_s=time_s, iq_set=iq_set, iq_meas=iq_meas,
                                    phase=(row.get("phase") or "unlabeled").lower(),
                                    speed=num(row, "encoder_velocity_turn_s", "velocity_turn_s"),
                                    aborted=(row.get("aborted") or "False").lower() == "true"))

    trials = defaultdict(list)
    export = []
    for (source, axis, target, trial_id, repeat), points in groups.items():
        points.sort(key=lambda item: item["time_s"])
        t0 = points[0]["time_s"]
        trial = f"{source}:{trial_id or 'run'}:repeat_{repeat or '1'}"
        normalized = []
        for point in points:
            elapsed = point["time_s"] - t0
            normalized.append((elapsed, point["iq_set"], point["iq_meas"], point["phase"]))
            export.append(dict(motor=motor["label"], board_id=motor["board"], axis=axis,
                               vel_gain=motor["p"][0], vel_integrator_gain=motor["i"][0],
                               target_turn_s=target, trial=trial, source=source, phase=point["phase"],
                               elapsed_time_s=elapsed, iq_setpoint_A=point["iq_set"],
                               iq_measured_A=point["iq_meas"], measured_speed_turn_s=point["speed"],
                               aborted=point["aborted"]))
        trials[target].append(dict(trial=trial, source=source, repeat=repeat, points=normalized))
    return trials, export


def plot_current_tracking():
    """Per-motor Iq traces with repeat-level mean and SD error bars."""
    all_export = []
    for motor in MOTORS:
        target_trials, rows_export = current_tracking_trials(motor)
        all_export.extend(rows_export)
        targets = sorted(target_trials)
        fig, axes = plt.subplots(2, 3, figsize=(13.2, 7.8), sharey=True)
        fig.suptitle(f"{motor['label']} current response under selected velocity PI", y=.975, fontweight="bold")
        for ax, target in zip(axes.flat, targets):
            runs = target_trials[target]
            hold_starts = []
            # Summarize repeats in 100 ms bins. Each run contributes one bin
            # mean, so faster logged runs do not receive extra weight. Raw
            # samples remain in the accompanying CSV rather than overplotting.
            binned = defaultdict(lambda: {"set": [], "meas": []})
            for run in runs:
                pts = run["points"]
                times = [p[0] for p in pts]
                setpoints = [p[1] for p in pts]
                measured = [p[2] for p in pts]
                hold = [p[0] for p in pts if p[3] == "hold"]
                if hold:
                    hold_starts.append(min(hold))
                per_bin = defaultdict(lambda: {"set": [], "meas": []})
                for t, setpoint, actual, _phase in pts:
                    bin_index = int(math.floor(t / .1))
                    per_bin[bin_index]["set"].append(setpoint)
                    per_bin[bin_index]["meas"].append(actual)
                for bin_index, values in per_bin.items():
                    binned[bin_index]["set"].append(float(np.mean(values["set"])))
                    binned[bin_index]["meas"].append(float(np.mean(values["meas"])))
            centers = sorted(binned)
            x = [(idx + .5) * .1 for idx in centers]
            set_mean = [float(np.mean(binned[idx]["set"])) for idx in centers]
            meas_mean = [float(np.mean(binned[idx]["meas"])) for idx in centers]
            set_sd = [float(np.std(binned[idx]["set"], ddof=1)) if len(binned[idx]["set"]) > 1 else 0
                      for idx in centers]
            meas_sd = [float(np.std(binned[idx]["meas"], ddof=1)) if len(binned[idx]["meas"]) > 1 else 0
                       for idx in centers]
            ax.plot(x, set_mean, color="#b27600", ls="--", lw=1.8, label="Mean Iq setpoint")
            ax.plot(x, meas_mean, color="#1769aa", ls="-", lw=1.8, label="Mean measured Iq")
            if len(runs) > 1:
                error_idx = np.arange(0, len(x), 5)
                ax.errorbar(np.asarray(x)[error_idx], np.asarray(set_mean)[error_idx],
                            yerr=np.asarray(set_sd)[error_idx], fmt="none", ecolor="#d99000",
                            elinewidth=.7, capsize=1.8, alpha=.75)
                ax.errorbar(np.asarray(x)[error_idx], np.asarray(meas_mean)[error_idx],
                            yerr=np.asarray(meas_sd)[error_idx], fmt="none", ecolor="#2878b5",
                            elinewidth=.7, capsize=1.8, alpha=.8)
            if hold_starts:
                ax.axvline(float(np.median(hold_starts)), color="#555555", ls=":", lw=.9, alpha=.8)
            ax.axhline(0, color="#777777", lw=.6, alpha=.45)
            ax.set_title(f"Target speed {target:g} turn/s  |  n={len(runs)} run(s)", loc="left")
            ax.set_xlabel("Elapsed time within run (s)")
            ax.set_ylabel("Signed Iq current (A)")
            ax.grid(True, alpha=.22)
        for ax in list(axes.flat)[len(targets):]:
            ax.set_visible(False)
        axes.flat[0].plot([], [], color="#d99000", ls="--", lw=.8, alpha=.45, label="Individual setpoint traces")
        axes.flat[0].plot([], [], color="#2878b5", ls="-", lw=.8, alpha=.45, label="Individual measured traces")
        axes.flat[0].plot([], [], color="#b27600", ls="--", lw=1.8, label="Mean Iq setpoint")
        axes.flat[0].plot([], [], color="#1769aa", ls="-", lw=1.8, label="Mean measured Iq")
        if any(len(runs) > 1 for runs in target_trials.values()):
            axes.flat[0].errorbar([], [], yerr=[], fmt="none", ecolor="#2878b5",
                                  elinewidth=.7, capsize=1.8, label="Mean ±1 SD across runs")
        if any(any(p[3] == "hold" for p in run["points"])
               for group in target_trials.values() for run in group):
            axes.flat[0].plot([], [], color="#555555", ls=":", label="Logged hold begins")
        legend_handles = [
            Line2D([], [], color="#b27600", ls="--", lw=1.8, label="Mean Iq setpoint"),
            Line2D([], [], color="#1769aa", ls="-", lw=1.8, label="Mean measured Iq"),
            Line2D([], [], color="#2878b5", marker="_", ls="none", markersize=9,
                   label="±1 SD across runs"),
        ]
        if any(any(p[3] == "hold" for p in run["points"])
               for group in target_trials.values() for run in group):
            legend_handles.append(Line2D([], [], color="#555555", ls=":", label="Logged hold begins"))
        fig.legend(handles=legend_handles, frameon=False, loc="upper center",
                   bbox_to_anchor=(.5, .94), ncol=3, fontsize=7)
        fig.text(.5, .025,
                 f"Selected PI: P={motor['p'][0]:g}, I={motor['i'][0]:g}. Lines: 100 ms means; error bars: between-run ±1 SD every 0.5 s. Raw samples are in the accompanying CSV.",
                 ha="center", fontsize=8)
        fig.tight_layout(rect=(0, .06, 1, .87))
        save_figure(fig, f"current_tracking_{motor['key']}")
    save_table(DATA_DIR / "velocity_iq_tracking_time_series.csv",
               ["motor", "board_id", "axis", "vel_gain", "vel_integrator_gain", "target_turn_s",
                "trial", "source", "phase", "elapsed_time_s", "iq_setpoint_A", "iq_measured_A",
                "measured_speed_turn_s", "aborted"], all_export)


def final_parameters():
    rows = []
    for m in MOTORS:
        rows.append(dict(motor=m["label"], board_id=m["board"], axis=m["axis"],
                         vel_gain=m["p"][0], vel_integrator_gain=m["i"][0], pos_gain=m["pos"],
                         position_step_turn=m["pos_step"], persistence=m["persisted"]))
    save_table(DATA_DIR / "six_motor_selected_parameters.csv",
               ["motor", "board_id", "axis", "vel_gain", "vel_integrator_gain", "pos_gain", "position_step_turn", "persistence"], rows)


def main():
    final_parameters()
    grid_axes("Velocity P sweep: tracking error by target speed", "Velocity P, vel_gain", "velocity_kp_sweep", "kp", "error")
    grid_axes("Velocity P sweep: peak current by target speed", "Velocity P, vel_gain", "velocity_kp_peak_current", "kp", "current")
    grid_axes("Velocity I sweep: tracking error by target speed", "Velocity I, vel_integrator_gain", "velocity_ki_sweep", "ki", "error")
    grid_axes("Velocity I sweep: peak current by target speed", "Velocity I, vel_integrator_gain", "velocity_ki_peak_current", "ki", "current")
    plot_position("error")
    plot_position("current")
    final_summary("error")
    final_summary("current")
    plot_current_tracking()
    print(f"Created 14 PNG figures, 14 SVG figures, and 10 data tables under {OUT}")


if __name__ == "__main__":
    main()
