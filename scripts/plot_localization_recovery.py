"""Plot the stopped-rover regression from its saved before/after trace."""

import csv
from pathlib import Path

import numpy as np
from matplotlib.ticker import MultipleLocator

from autonomous_explorer.theme import AMBER, CYAN, MUTED, REFERENCE, apply_theme, plt

ROOT = Path(__file__).resolve().parents[1]
TRACE = ROOT / "docs/data/localization-recovery-trace.csv"
FIGURE = ROOT / "docs/figures/localization-recovery.png"


def main():
    with TRACE.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    # Use the same recovery interval and time scale in every panel.
    waiting = next(i for i, row in enumerate(rows) if row["after_state"] == "waiting")
    rows = rows[max(0, waiting - 1) :]
    time = np.array([float(row["time_s"]) for row in rows])
    apply_theme()
    fig, (packets, age, states) = plt.subplots(
        3, 1, sharex=True, figsize=(9, 5.8), gridspec_kw={"height_ratios": [1.05, 1.45, 1.05]}
    )
    fig.subplots_adjust(top=0.80, bottom=0.10, left=0.24, right=0.96, hspace=0.22)
    fig.suptitle(
        "Which landmark packets let the rover resume?",
        x=0.04,
        y=0.98,
        ha="left",
        fontsize=19,
        fontweight="bold",
    )
    fig.text(
        0.04,
        0.905,
        "Stopped-rover regression   /   One symbol per packet in each applicable row",
        fontsize=10,
        color=MUTED,
    )
    for level, fields, marker, color in (
        (1, ["new_ids"], "s", REFERENCE),
        (0, ["updated_ids", "revisited_ids"], "D", CYAN),
    ):
        mask = [any(row[key].strip() for key in fields) for row in rows]
        packets.scatter(
            time[mask],
            np.full(sum(mask), level),
            marker=marker,
            s=60,
            facecolors="none" if level == 1 else color,
            edgecolors=color,
            linewidths=1.8,
        )
        if level == 0:
            for row, tick in zip(rows, time, strict=True):
                count = sum(len(row[key].split()) for key in fields)
                if count > 1:
                    packets.annotate(
                        f"{count} corrections",
                        (tick, level),
                        xytext=(9, 5),
                        textcoords="offset points",
                        color=CYAN,
                        fontsize=9,
                    )
    packets.set(
        yticks=[0, 1], yticklabels=["Accepted reobservation", "First sighting"], ylim=(-0.5, 1.5)
    )
    for version, color, style, label in (
        ("after", CYAN, "-", "After repair"),
        ("before", AMBER, "--", "Before repair"),
    ):
        ages = np.array([float(row[f"{version}_age_s"]) for row in rows])
        # Age advances with the clock and can reset at the instant a packet arrives.
        at_tick = np.repeat(time, 2)[1:]
        health_age = np.empty_like(at_tick)
        health_age[::2] = ages
        health_age[1::2] = ages[:-1] + np.diff(time)
        age.plot(at_tick, health_age, style, color=color, lw=2.3, label=label)
        levels = [{"waiting": 0, "exploring": 1}[row[f"{version}_state"]] for row in rows]
        states.step(time, levels, where="post", linestyle=style, color=color, lw=2.3)
        resumed = np.flatnonzero(np.diff(levels) == 1) + 1
        states.scatter(time[resumed], np.ones(len(resumed)), s=28, color=color, zorder=4)
    age.set_ylabel("Time since health\nrefresh [s]")
    states.set(
        yticks=[0, 1], yticklabels=["Waiting", "Exploring"], ylim=(-0.28, 1.28), xlabel="Time [s]"
    )
    states.xaxis.set_major_locator(MultipleLocator(0.2))
    handles, labels = age.get_legend_handles_labels()
    fig.legend(handles[::-1], labels[::-1], loc="lower left", bbox_to_anchor=(0.227, 0.804), ncol=2)
    FIGURE.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIGURE, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
