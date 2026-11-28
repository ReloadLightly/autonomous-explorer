"""Render the held-speed braking regression from the recorded supervisor ticks."""

import csv
from pathlib import Path

from autonomous_explorer.theme import AMBER, CYAN, MUTED, REFERENCE, TEXT, apply_theme, plt

ROOT = Path(__file__).resolve().parents[1]
TRACE = ROOT / "docs/data/localization-deadline-trace.csv"
FIGURE = ROOT / "docs/figures/localization-deadline.png"


def main():
    with TRACE.open(newline="") as stream:
        rows = [row for row in csv.DictReader(stream) if row["scenario"] == "held-moving"]
    time = [float(row["time_s"]) for row in rows]
    deadline = float(rows[0]["deadline_s"])
    stopped = float(rows[0]["stopped_speed_mps"])
    apply_theme()
    fig, (speed, states) = plt.subplots(2, 1, sharex=True, figsize=(9, 4.7))
    fig.subplots_adjust(top=0.76, bottom=0.12, left=0.16, right=0.965, hspace=0.20)
    fig.suptitle(
        "A localization timeout while braking",
        x=0.045,
        y=0.975,
        ha="left",
        fontsize=19,
        fontweight="bold",
    )
    fig.text(
        0.045,
        0.865,
        f"Braking starts at {time[0]:.2f} s. The regression supplies the same speed estimate on every tick.",
        color=MUTED,
        fontsize=10,
    )
    for ax in (speed, states):
        ax.axvline(deadline, color=TEXT, linestyle=":", linewidth=1.5)
    speed.annotate(
        f"{deadline:.2f} s deadline",
        xy=(deadline, 1),
        xycoords=("data", "axes fraction"),
        xytext=(0, 5),
        textcoords="offset points",
        ha="right",
        color=TEXT,
        fontsize=10,
    )
    speed.plot(time, [float(row["estimated_speed_mps"]) for row in rows], color=REFERENCE)
    speed.axhline(stopped, color=MUTED, linestyle="--", linewidth=1)
    speed.annotate(
        f"Stopped threshold  {stopped:.2f} m/s",
        (time[0], stopped),
        xytext=(6, 5),
        textcoords="offset points",
        color=MUTED,
        fontsize=9,
    )
    speed.set(ylabel="Estimated speed\n[m/s]", ylim=(0, 0.24), yticks=[0, 0.1, 0.2])
    levels = {"braking": 1, "aborted": 0}
    for field, color, style, label in (
        ("after_state", CYAN, "-", "After repair"),
        ("before_state", AMBER, "--", "Before repair"),
    ):
        # End the plotted mission at its first terminal tick. The CSV retains later probes.
        last = next((i for i, row in enumerate(rows) if row[field] == "aborted"), len(rows) - 1)
        states.step(
            time[: last + 1],
            [levels[row[field]] for row in rows[: last + 1]],
            where="post",
            color=color,
            linestyle=style,
            lw=2.4,
            label=label,
        )
        states.scatter(time[last], levels[rows[last][field]], color=color, s=32, zorder=4)
    states.set(
        xlabel="Time [s]",
        yticks=[0, 1],
        yticklabels=["Aborted", "Braking"],
        ylim=(-0.28, 1.25),
        xticks=[3, 5, 7, 9, 11, 13, 15, 17, 18],
        xlim=(time[0] - 0.15, time[-1] + 0.15),
    )
    handles, labels = states.get_legend_handles_labels()
    states.legend(handles[::-1], labels[::-1], loc="lower left", ncol=2)
    FIGURE.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIGURE, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
