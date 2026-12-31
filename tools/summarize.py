"""Prints the results of a benchmark CSV as a Markdown table.

Usage: summarize.py results/benchmark.csv
"""
import csv
import math
import sys
from statistics import mean, median

NAMES = {
    "scan_matching": "Wheels + laser (normal mode)",
    "wheels_only": "Wheels only",
    "truth": "True position (cheating)",
}

ROWS = ["Rooms", "Goals reached", "95 % confidence interval", "Collisions",
        "Stopped at the wrong place", "Timeouts (180 s)",
        "Driven / shortest path, median *", "Driven / shortest path, worst *",
        "Time to goal, median *", "Position error, average", "Position error, worst moment",
        "Mapped wall cells within 10 cm of a real surface"]


def wilson(successes, total, z=1.96):
    """95 % confidence interval for a success rate, in percent (Wilson score)."""
    p = successes / total
    center = (p + z * z / (2 * total)) / (1 + z * z / total)
    half = z / (1 + z * z / total) * math.sqrt(p * (1 - p) / total + z * z / (4 * total * total))
    return 100 * max(0.0, center - half), 100 * min(1.0, center + half)


def column(runs):
    """The table cells for one way of knowing the position, in the order of ROWS."""
    total = len(runs)
    outcomes = [r["outcome"] for r in runs]
    reached = outcomes.count("reached")
    low, high = wilson(reached, total)
    good = [r for r in runs if r["outcome"] == "reached"]
    ratios = [float(r["driven_m"]) / float(r["shortest_m"]) for r in good]
    times = [float(r["seconds"]) for r in good]
    return [
        str(total),
        f"**{reached}** ({100 * reached / total:.1f} %)",
        f"{low:.1f} to {high:.1f} %",
        str(outcomes.count("collision")),
        str(outcomes.count("wrong_place")),
        str(outcomes.count("timeout")),
        f"{median(ratios):.2f}" if good else "-",
        f"{max(ratios):.2f}" if good else "-",
        f"{median(times):.1f} s" if good else "-",
        f"{100 * mean(float(r['mean_position_error_m']) for r in runs):.1f} cm",
        f"{100 * max(float(r['max_position_error_m']) for r in runs):.1f} cm",
        f"{100 * mean(float(r['wall_accuracy']) for r in runs):.1f} %",
    ]


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    groups = {}
    with open(sys.argv[1], newline="") as file:
        for row in csv.DictReader(file):
            groups.setdefault(row["position_source"], []).append(row)

    columns = [column(runs) for runs in groups.values()]
    print("| | " + " | ".join(NAMES[name] for name in groups) + " |")
    print("|---|" + "---|" * len(groups))
    for i, label in enumerate(ROWS):
        print(f"| {label} | " + " | ".join(c[i] for c in columns) + " |")
    print("\n\\* Only runs that reached the goal.")

    failed = [f"{r['seed']} ({r['outcome']})" for r in groups.get("scan_matching", [])
              if r["outcome"] != "reached"]
    print("\nFailed rooms in normal mode: " + (", ".join(failed) or "none") + ".")


if __name__ == "__main__":
    main()
