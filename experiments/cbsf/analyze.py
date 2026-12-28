"""Compare single-contact trials from mc_rtc binary logs or exported CSV.

For hardware trials the Bota wrench is the online signal that triggers
retraction. A CoboSafe-Vision CSV export passed with --cobosafe is the
offline ground truth: Bota and observer forces are then scored against it.
"""
import argparse
import csv
from pathlib import Path
import re
import subprocess
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

FORCES = {n: f"SMPLH_selected_point_{n}_force_N" for n in ("mujoco", "torque", "observer")}
TRIAL_FIELDS = ["Impact_" + k for k in
          "time trial state region link velocity clearance penetration binding target mass limit contacts spring damping displacement".split()]
HARDWARE_FORCES = {"bota": "Impact_bota_normal_N", "observer": FORCES["observer"]}
FIELDS = TRIAL_FIELDS + [*FORCES.values(), "SMPLH_selected_point_force_valid"]
HARDWARE_FIELDS = TRIAL_FIELDS + [*HARDWARE_FORCES.values(), "Impact_bota_sample_age_s", "Impact_bota_timestamp"]


def load(path, hardware=False):
    with tempfile.TemporaryDirectory() as tmp:
        if path.suffix == ".bin":
            dest = Path(tmp) / "trial.csv"
            fields = HARDWARE_FIELDS if hardware else FIELDS
            subprocess.run(["mc_bin_utils", "convert", path, dest, "--entries", *fields], check=True)
            path = dest
        with path.open() as stream:
            rows = list(csv.DictReader(stream, delimiter=";"))
    for trial in sorted({int(r["Impact_trial"]) for r in rows} - {0}):
        yield trial, [r for r in rows if int(r["Impact_trial"]) == trial]


def _number(cell):
    text = cell.strip()
    if "," in text:  # Decimal comma; dots are then thousands separators.
        text = re.sub(r"\.(?=\d{3}(\D|$))", "", text).replace(",", ".")
    return float(text)


def load_cobosafe(path):
    """Load a CoboSafe-Vision force CSV as (time in s, force in N).

    Accepts ';', ',' or tab delimiters, decimal commas, German or English
    headers (Zeit/Kraft, Time/Force) and headerless two-column traces.
    The CBSF samples at 1 kHz or more, so an unlabelled time column whose
    median step exceeds 20 ms is read as milliseconds.
    """
    lines = [line for line in Path(path).read_text().splitlines() if line.strip()]
    if len(lines) < 3:
        raise ValueError(f"CoboSafe trace in {path} has too few samples")
    try:
        dialect = csv.Sniffer().sniff("\n".join(lines[:5]), delimiters=";,\t")
    except csv.Error:
        dialect = None
    delimiter = dialect.delimiter if dialect else (";" if ";" in lines[0] else ",")
    rows = [row for row in csv.reader(lines, delimiter=delimiter) if len(row) >= 2]
    header = None
    try:
        _number(rows[0][0]), _number(rows[0][1])
    except ValueError:
        header, rows = [cell.strip().lower() for cell in rows[0]], rows[1:]
    time_col = force_col = None
    if header:
        for index, name in enumerate(header):
            if time_col is None and re.search(r"time|zeit|^t(\b|\s*[\[(])", name):
                time_col = index
            if force_col is None and re.search(r"force|kraft|^f(\b|\s*[\[(])", name):
                force_col = index
    time_col = 0 if time_col is None else time_col
    force_col = 1 if force_col is None else force_col
    samples = [(_number(row[time_col]), _number(row[force_col])) for row in rows]
    t = np.array([s[0] for s in samples])
    force = np.array([s[1] for s in samples])
    if len(t) < 3 or not np.all(np.isfinite(t)) or not np.all(np.isfinite(force)):
        raise ValueError(f"CoboSafe trace in {path} is incomplete or non-finite")
    if np.any(np.diff(t) <= 0):
        raise ValueError(f"CoboSafe timestamps in {path} are not increasing")
    header_text = " ".join(header) if header else ""
    if "ms" in header_text or ("[s]" not in header_text and "(s)" not in header_text
                               and np.median(np.diff(t)) > 0.02):
        t = t / 1000.0
    if force.max() <= 0:
        raise ValueError(f"CoboSafe trace in {path} has no positive force")
    return t, force


def align_cobosafe(t, force):
    """Shift a CoboSafe trace so its contact onset is at t = 0."""
    threshold = max(1.0, 0.05 * force.max())
    onset = int(np.flatnonzero(force >= threshold)[0])
    return t - t[onset], onset


def compare(rows, output, hardware=False, cobosafe=None):
    def values(key):
        return np.array([float(r[key]) for r in rows])

    t = values("Impact_time")
    count = values("Impact_contacts")
    hits = np.flatnonzero(count)
    if not len(hits) or not any(r["Impact_state"] == "Complete" for r in rows):
        raise ValueError(f"unfinished trial, last state {rows[-1]['Impact_state']}")
    if count.max() > 1 or np.any(t[hits[1:]] - t[hits[:-1]] > .005 + 1e-9):
        raise ValueError("multiple contacts, pointwise comparison invalid")
    if np.any(np.diff(t) <= 0) or hits[0] == 0:
        raise ValueError("missing pre-impact samples or nonmonotonic timestamps")
    start, end = hits[0], hits[-1]
    t -= t[start]
    speed = values("Impact_velocity")[start - 1]
    mass = values("Impact_mass")[start - 1]
    reference = "bota" if hardware else "mujoco"
    data = {k: values(v) for k, v in (HARDWARE_FORCES if hardware else FORCES).items()}
    if cobosafe is not None:
        if not hardware:
            raise ValueError("CoboSafe ground truth requires a hardware trial")
        cobosafe_t, _ = align_cobosafe(*cobosafe)
        data["cobosafe"] = np.interp(t, cobosafe_t, cobosafe[1], left=0.0, right=0.0)
        reference = "cobosafe"
    if hardware:
        ages = values("Impact_bota_sample_age_s")[hits]
        if not np.all(np.isfinite(ages)) or np.any(ages > .01):
            raise ValueError("stale or invalid Bota contact measurement")
    else:
        data["spring"] = values("Impact_spring")
        if any(rows[i]["SMPLH_selected_point_force_valid"].lower() not in ("1", "true") for i in hits):
            raise ValueError("missing matched contact")
    window = (t >= 0) & (t <= t[end] + .1)
    summary = dict(trial=output.name, region=rows[start]["Impact_region"], link=rows[start]["Impact_link"],
                   onset_s=float(rows[start]["Impact_time"]), speed_mps=speed, mass_kg=mass,
                   prediction_N=speed * np.sqrt(75000 * mass), duration_s=t[end + 1], contact_gap_samples=int(end-start+1-len(hits)))
    if "Impact_binding" in rows[0]:
        approach = [r for r in rows[:start] if r["Impact_state"] == "Approach"]
        summary.update(clearance_m=values("Impact_clearance")[start],
                       target_penetration_m=values("Impact_penetration")[start],
                       binding_ticks=sum(r["Impact_binding"].lower() in ("1", "true") for r in approach),
                       binding_before_contact=rows[start-1]["Impact_binding"],
                       limit_before_contact_mps=values("Impact_limit")[start-1])
    fig, ax = plt.subplots()
    for name, y in data.items():
        if not np.all(np.isfinite(y[hits])):
            raise ValueError(f"missing {name} force during impact")
        ids = np.flatnonzero(window) if name in ("observer", "cobosafe") else hits
        peak = ids[np.nanargmax(y[ids])]
        summary[name + "_peak_N"] = y[peak]
        summary[name + "_peak_s"] = t[peak]
        summary[name + "_contact_Ns"] = np.sum(y[hits] * np.diff(t)[hits])
        summary[name + "_rmse_N"] = np.sqrt(np.mean((y[hits] - data[reference][hits]) ** 2))
        ax.plot(t * 1000, y, label=name)
    summary["observer_peak_delay_s"] = summary["observer_peak_s"] - summary[reference + "_peak_s"]
    if cobosafe is not None:
        # The CBSF-75 calibrated measuring range is 20 N to 500 N.
        summary["cobosafe_in_calibrated_range"] = bool(20.0 <= summary["cobosafe_peak_N"] <= 500.0)
        summary["bota_to_cobosafe_peak_ratio"] = summary["bota_peak_N"] / summary["cobosafe_peak_N"]
        summary["bota_peak_delay_s"] = summary["bota_peak_s"] - summary["cobosafe_peak_s"]
    ax.set(xlim=(-20, t[end]*1000+100), xlabel="Time from first contact (ms)", ylabel="Force (N)")
    ax.legend()
    fig.savefig(str(output) + ".png")
    plt.close(fig)
    with open(str(output) + ".csv", "w") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], delimiter=";")
        writer.writeheader()
        writer.writerows(rows)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, default=Path("runs/cbsf"))
    parser.add_argument("--hardware", action="store_true", help="Use the Bota normal force as the contact reference")
    parser.add_argument("--cobosafe", action="append", type=Path, default=[],
                        help="CoboSafe-Vision CSV export, ground truth for one trial; repeat in trial order")
    args = parser.parse_args()
    if args.cobosafe and not args.hardware:
        parser.error("--cobosafe requires --hardware")
    args.out.mkdir(parents=True, exist_ok=True)
    trials = [(path, trial, rows) for path in args.logs for trial, rows in load(path, args.hardware)]
    if args.cobosafe and len(args.cobosafe) != len(trials):
        parser.error(f"{len(args.cobosafe)} CoboSafe traces for {len(trials)} trials")
    traces = [load_cobosafe(path) for path in args.cobosafe] or [None] * len(trials)
    results = [compare(rows, args.out / f"{path.stem}-{trial}", args.hardware, trace)
               for (path, trial, rows), trace in zip(trials, traces)]
    if not results:
        parser.error("no started trials")
    with (args.out / "summary.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
    peak_names = [*data_names(args.hardware), "prediction_N"]
    if args.cobosafe:
        peak_names.insert(0, "cobosafe_peak_N")
    for name in peak_names:
        plt.scatter([r["speed_mps"] for r in results], [r[name] for r in results], label=name)
    plt.xlabel("Measured approach speed (m/s)")
    plt.ylabel("Peak force (N)")
    plt.legend()
    plt.savefig(args.out / "peaks.png")


def data_names(hardware=False):
    return [name + "_peak_N" for name in (HARDWARE_FORCES if hardware else (*FORCES, "spring"))]


if __name__ == "__main__":
    main()
