"""Compare single-contact trials from mc_rtc binary logs or exported CSV."""
import argparse
import csv
from pathlib import Path
import subprocess
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

FORCES = {n: f"SMPLH_selected_point_{n}_force_N" for n in ("mujoco", "torque", "observer")}
FIELDS = ["Impact_" + k for k in
          "time trial state region link velocity clearance penetration binding target mass limit contacts spring damping displacement".split()]
FIELDS += [*FORCES.values(), "SMPLH_selected_point_force_valid"]


def load(path):
    with tempfile.TemporaryDirectory() as tmp:
        if path.suffix == ".bin":
            dest = Path(tmp) / "trial.csv"
            subprocess.run(["mc_bin_utils", "convert", path, dest, "--entries", *FIELDS], check=True)
            path = dest
        with path.open() as stream:
            rows = list(csv.DictReader(stream, delimiter=";"))
    for trial in sorted({int(r["Impact_trial"]) for r in rows} - {0}):
        yield trial, [r for r in rows if int(r["Impact_trial"]) == trial]


def compare(rows, output):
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
    data = {k: values(v) for k, v in FORCES.items()}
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
        ids = np.flatnonzero(window) if name == "observer" else hits
        peak = ids[np.nanargmax(y[ids])]
        summary[name + "_peak_N"] = y[peak]
        summary[name + "_peak_s"] = t[peak]
        summary[name + "_contact_Ns"] = np.sum(y[hits] * np.diff(t)[hits])
        summary[name + "_rmse_N"] = np.sqrt(np.mean((y[hits] - data["mujoco"][hits]) ** 2))
        ax.plot(t * 1000, y, label=name)
    summary["observer_peak_delay_s"] = summary["observer_peak_s"] - summary["mujoco_peak_s"]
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
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    results = [compare(rows, args.out / f"{path.stem}-{trial}")
               for path in args.logs for trial, rows in load(path)]
    if not results:
        parser.error("no started trials")
    with (args.out / "summary.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=results[0])
        writer.writeheader()
        writer.writerows(results)
    for name in [*data_names(), "prediction_N"]:
        plt.scatter([r["speed_mps"] for r in results], [r[name] for r in results], label=name)
    plt.xlabel("Measured approach speed (m/s)")
    plt.ylabel("Peak force (N)")
    plt.legend()
    plt.savefig(args.out / "peaks.png")


def data_names():
    return [name + "_peak_N" for name in (*FORCES, "spring")]


if __name__ == "__main__":
    main()
