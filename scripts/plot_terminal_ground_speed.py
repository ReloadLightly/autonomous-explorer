"""Plot the three terminal speed audits without re-running the plant or audit."""

import csv
from pathlib import Path

from matplotlib.ticker import MaxNLocator

from autonomous_explorer.theme import AMBER, CYAN, MUTED, REFERENCE, TEXT, apply_theme, plt

ROOT = Path(__file__).resolve().parents[1]
TABLE = ROOT / "results/terminal-ground-speed/per-run.csv"
FIGURE = ROOT / "docs/figures/terminal-ground-speed.png"
SCENARIOS = {
    "nominal": "Nominal",
    "temporary_outage": "Temporary\noutage",
    "persistent_outage": "Persistent\noutage",
}
SPEEDS = (
    ("actual_final_speed_mps", "Stored speed |v|", "s", REFERENCE),
    ("terminal_ground_speed_mps", "Endpoint ground speed", "o", CYAN),
    (
        "final_interval_peak_ground_speed_mps",
        "Peak ground speed over the final interval",
        "^",
        AMBER,
    ),
)
VERDICTS = ("home_audit", "home_audit_terminal_ground_speed", "home_audit_final_interval_peak")


def main():
    with TABLE.open(newline="") as stream:
        rows = sorted(
            csv.DictReader(stream),
            key=lambda r: (list(SCENARIOS).index(r["scenario"]), int(r["seed"]), r["mode"]),
        )
    speed_limit = float(rows[0]["evaluation_stopped_speed_mps"])
    home_limit = float(rows[0]["evaluation_home_tolerance_m"])
    apply_theme()
    fig, (runs, speeds, results) = plt.subplots(
        1,
        3,
        sharey=True,
        figsize=(12, 8),
        gridspec_kw={"width_ratios": [2.1, 4.35, 3.6]},
    )
    fig.subplots_adjust(top=0.775, bottom=0.10, left=0.03, right=0.985, wspace=0.04)
    fig.suptitle(
        "Home arrival under three speed checks",
        x=0.03,
        y=0.98,
        ha="left",
        fontsize=19,
        fontweight="bold",
    )
    fig.text(
        0.03,
        0.913,
        f"A pass requires mission completion, actual home distance ≤ {home_limit:.2f} m "
        f"and speed ≤ {speed_limit:.2f} m/s.",
        fontsize=11,
        color=TEXT,
    )
    for ax in (runs, results):
        ax.set_xlim(0, 1)
        ax.axis("off")
    # Leave a half row between observation conditions to keep aligned labels legible.
    positions = [i + 0.65 * list(SCENARIOS).index(row["scenario"]) for i, row in enumerate(rows)]
    runs.set_ylim(positions[-1] + 0.55, -0.50)
    runs_x = [0.0, 0.43, 0.65]
    results_x = [0.105, 0.331, 0.55, 0.74, 0.925]
    for ax, xs, labels, align in (
        (runs, runs_x, ["Scenario", "Seed", "Mode"], "left"),
        (results, results_x, ["Complete", "Home [m]", "Stored", "End", "Peak"], "center"),
    ):
        for x, label in zip(xs, labels, strict=True):
            ax.text(
                x,
                1.013,
                label,
                transform=ax.transAxes,
                ha=align,
                color=TEXT,
                fontsize=10,
                fontweight="bold",
            )
    results.text(
        0.74,
        1.069,
        "Home verdict",
        transform=results.transAxes,
        ha="center",
        fontsize=10,
        color=MUTED,
    )
    previous_scenario = None
    for y, row in zip(positions, rows, strict=True):
        verdicts = [row[field] for field in VERDICTS]
        changed = len(set(verdicts)) > 1
        if changed:
            for ax in (runs, speeds, results):
                ax.axhspan(y - 0.46, y + 0.46, color=AMBER, alpha=0.12, linewidth=0)
        if row["scenario"] != previous_scenario:
            runs.text(
                runs_x[0],
                y - 0.22,
                SCENARIOS[row["scenario"]],
                va="top",
                fontsize=10,
                color=TEXT,
                fontweight="bold",
            )
            previous_scenario = row["scenario"]
        runs.text(runs_x[1], y, row["seed"], va="center", fontsize=9)
        runs.text(runs_x[2], y, row["mode"].capitalize(), va="center", fontsize=9)
        results.text(
            results_x[0],
            y,
            "Yes" if row["mission_status"] == "complete" else "No",
            ha="center",
            va="center",
            fontsize=9,
        )
        results.text(
            results_x[1],
            y,
            f"{float(row['actual_home_error_m']):.3f}",
            ha="center",
            va="center",
            fontsize=9,
        )
        for x, verdict in zip(results_x[2:], verdicts, strict=True):
            results.text(
                x,
                y,
                {"True": "Pass", "False": "Fail", "": "—"}[verdict],
                ha="center",
                va="center",
                fontsize=9,
                fontweight="bold" if changed else "normal",
                color=AMBER if changed and verdict != verdicts[0] else TEXT,
            )
    for offset, (field, label, marker, color) in zip([-0.23, 0.0, 0.23], SPEEDS, strict=True):
        # The CSV retains the signed stored speed. All three audit thresholds use magnitudes.
        points = [
            (abs(float(row[field])), y + offset)
            for row, y in zip(rows, positions, strict=True)
            if row[field] != ""
        ]
        speeds.scatter(
            [p[0] for p in points],
            [p[1] for p in points],
            s=23,
            marker=marker,
            facecolors="none" if field == "actual_final_speed_mps" else color,
            edgecolors=color,
            linewidths=1.1,
            label=label,
            zorder=3,
        )
    speeds.axvline(speed_limit, color=TEXT, linestyle="--", linewidth=1.4)
    speeds.text(
        speed_limit,
        1.013,
        f"{speed_limit:.2f} m/s limit",
        transform=speeds.get_xaxis_transform(),
        ha="center",
        color=TEXT,
        fontsize=10,
    )
    speeds.set(xlabel="Speed magnitude [m/s]", yticks=[])
    speeds.xaxis.set_major_locator(MaxNLocator(nbins=6))
    speeds.spines["left"].set_visible(False)
    fig.legend(
        *speeds.get_legend_handles_labels(),
        loc="center left",
        bbox_to_anchor=(0.03, 0.862),
        borderaxespad=0,
        ncol=3,
        columnspacing=1.6,
        fontsize=10,
    )
    stored, end, peak = (sum(row[field] == "True" for row in rows) for field in VERDICTS)
    fig.text(
        0.03,
        0.026,
        f"{stored} of {len(rows)} pass using stored speed, {end} at the endpoint and {peak} "
        "over the full interval. Shading marks changed verdicts.",
        color=MUTED,
        fontsize=10,
    )
    FIGURE.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIGURE, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
