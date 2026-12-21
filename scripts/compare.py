"""Aggregate every runs/<config>/seed_*/summary.json into one table + coverage plot.

    python scripts/compare.py         -> prints a Markdown table, writes runs/coverage.png

Reports mean +- std over seeds. With 3 seeds, differences smaller than about
two standard deviations are NOT evidence that one method is better.
"""

import csv
import json
from pathlib import Path

import numpy as np

RUNS = Path(__file__).resolve().parents[1] / "runs"


def main():
    rows, curves = [], {}
    for cfg_dir in sorted(p for p in RUNS.iterdir() if p.is_dir()):
        sums = [json.loads(f.read_text()) for f in sorted(cfg_dir.glob("seed_*/summary.json"))]
        if not sums:
            continue

        def stat(key, sums=sums):
            vals = [s[key] for s in sums if s[key] is not None]
            if not vals:
                return "n/a"
            fmt = ".3f" if key == "final_coverage" else ".1f"
            return f"{np.mean(vals):{fmt}} ± {np.std(vals):{fmt}}" + ("" if len(vals) == len(sums) else f" ({len(vals)}/{len(sums)})")

        rows.append((cfg_dir.name, len(sums), stat("final_coverage"), stat("t95"), stat("d95"), stat("collisions"), stat("goals_failed")))
        curves[cfg_dir.name] = [list(csv.DictReader(f.open())) for f in sorted(cfg_dir.glob("seed_*/timeseries.csv"))]

    print("| config | seeds | final coverage | time to 95% (s) | distance to 95% (m) | collision steps | failed goals |")
    print("|---|---|---|---|---|---|---|")
    for r in rows:
        print("| " + " | ".join(str(v) for v in r) + " |")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(7, 4))
    for name, runs in curves.items():
        for i, run in enumerate(runs):
            ax.plot([float(r["distance_m"]) for r in run], [float(r["coverage"]) for r in run],
                    color=f"C{list(curves).index(name)}", alpha=0.7, label=name if i == 0 else None)
    ax.set_xlabel("distance travelled (m)")
    ax.set_ylabel("coverage of reachable free space")
    ax.axhline(0.95, ls=":", c="gray")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RUNS / "coverage.png", dpi=110)


if __name__ == "__main__":
    main()
