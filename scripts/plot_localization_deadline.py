"""Render both localization deadline regressions from recorded supervisor samples."""

import csv
from pathlib import Path

from matplotlib.lines import Line2D

from autonomous_explorer.theme import AMBER, CYAN, MUTED, REFERENCE, TEXT, apply_theme, plt

ROOT = Path(__file__).resolve().parents[1]
TRACE = ROOT / "docs/data/localization-deadline-trace.csv"
GRID_TRACE = ROOT / "docs/data/localization-deadline-grid-trace.csv"
FIGURE = ROOT / "docs/figures/localization-deadline.png"


def state_history(ax, rows, key, levels):
    """End a history at its terminal decision. Subsequent probes remain in the CSV."""
    for field, color, style in (("after_state", CYAN, "-"), ("before_state", AMBER, "--")):
        x, y = [], []
        for row in rows:
            x.append(float(row[key]))
            y.append(levels[row[field]])
            if row[field] == "aborted":
                break
        ax.step(x, y, where="post", color=color, linestyle=style, lw=2.6)
        if y[-1] == levels.get("aborted"):
            ax.scatter(x[-1], y[-1], color=color, s=27, zorder=4)
    ax.set_yticks(list(levels.values()), [name.capitalize() for name in levels])
    ax.set_ylim(min(levels.values()) - 0.34, max(levels.values()) + 0.34)


def original_case(speed, states):
    with TRACE.open(newline="") as stream:
        rows = [row for row in csv.DictReader(stream) if row["scenario"] == "held-moving"]
    time = [float(row["time_s"]) for row in rows]
    deadline = float(rows[0]["deadline_s"])
    stopped = float(rows[0]["stopped_speed_mps"])
    for ax in (speed, states):
        ax.axvline(deadline, color=TEXT, linestyle=":", linewidth=1.4)
    speed.set_title("Injected speed estimate", loc="left", fontsize=11)
    speed.plot(time, [float(row["estimated_speed_mps"]) for row in rows], color=REFERENCE)
    speed.axhline(stopped, color=MUTED, linestyle="--", linewidth=1)
    speed.annotate(
        f"Stopped threshold  {stopped:.2f} m/s",
        (time[0], stopped),
        xytext=(4, 5),
        textcoords="offset points",
        color=MUTED,
        fontsize=9,
    )
    speed.set(ylabel="Speed [m/s]", ylim=(0, 0.24), yticks=[0, 0.1, 0.2])
    speed.tick_params(labelbottom=False)
    states.set_title("Held at +0.20 m/s", loc="left", fontsize=11)
    state_history(states, rows, "time_s", {"aborted": 0, "braking": 1})
    states.set(
        xlabel="Time [s]",
        xticks=[3, 6, 9, 12, 15, 17, 18],
        xlim=(time[0] - 0.25, time[-1] + 0.25),
    )


def grid_cases(axes):
    with GRID_TRACE.open(newline="") as stream:
        rows = [row for row in csv.DictReader(stream) if int(row["tick"]) >= 635]
    for ax, (scenario, title, levels) in zip(
        axes,
        (
            ("held-moving", "Held at +0.20 m/s", {"aborted": 0, "braking": 1}),
            (
                "third-before-deadline",
                "Stopped · third correction at 644",
                {"waiting": 0, "exploring": 1},
            ),
            (
                "third-on-deadline",
                "Stopped · third correction at 648",
                {"aborted": -1, "waiting": 0, "exploring": 1},
            ),
        ),
        strict=True,
    ):
        samples = [row for row in rows if row["scenario"] == scenario]
        ax.axvline(648, color=TEXT, linestyle=":", linewidth=1.4)
        state_history(ax, samples, "tick", levels)
        packets = [int(row["tick"]) for row in samples if row["localization_corrected"] == "True"]
        if packets:
            ax.set_ylim(bottom=min(levels.values()) - 0.65)
            ax.scatter(
                packets,
                [0.08] * len(packets),
                transform=ax.get_xaxis_transform(),
                marker="^",
                color=REFERENCE,
                s=28,
            )
        ax.set_title(title, loc="left", fontsize=11)
        ax.tick_params(labelbottom=ax is axes[-1])
    axes[-1].set(
        xlabel="Control tick (0.05 s)", xticks=[636, 640, 644, 648, 649], xlim=(634.7, 649.6)
    )
    axes[-1].tick_params(axis="x", labelsize=9)


def main():
    apply_theme()
    fig = plt.figure(figsize=(12, 6.3))
    columns = fig.add_gridspec(1, 2, left=0.09, right=0.97, top=0.71, bottom=0.10, wspace=0.30)
    left = columns[0].subgridspec(2, 1, hspace=0.49)
    speed = fig.add_subplot(left[0])
    original_case(speed, fig.add_subplot(left[1], sharex=speed))
    right = columns[1].subgridspec(3, 1, hspace=0.64)
    first = fig.add_subplot(right[0])
    grid_cases(
        [first, fig.add_subplot(right[1], sharex=first), fig.add_subplot(right[2], sharex=first)]
    )
    fig.suptitle(
        "Braking and recovery at the localization deadline",
        x=0.045,
        y=0.98,
        ha="left",
        fontsize=19,
        fontweight="bold",
    )
    fig.text(
        0.045,
        0.885,
        "Recorded supervisor decisions at 20 Hz   •   Dotted line marks the 14 s deadline",
        color=MUTED,
        fontsize=11,
    )
    for x, title, labels in (
        (0.09, "Intervention at 3.00 s   /   Deadline at 17.00 s", ["PR #1", "PR #2"]),
        (
            first.get_position().x0,
            "Intervention at 18.40 s   /   Deadline at 32.40 s",
            ["c024291", "Grid repair", "Accepted correction"],
        ),
    ):
        fig.text(x, 0.813, title, fontsize=12, color=TEXT, fontweight="bold")
        handles = [
            Line2D([], [], color=AMBER, linestyle="--"),
            Line2D([], [], color=CYAN),
            Line2D([], [], color=REFERENCE, marker="^", linestyle="none"),
        ]
        fig.legend(
            handles[: len(labels)],
            labels,
            loc="center left",
            bbox_to_anchor=(x, 0.774),
            borderaxespad=0,
            ncol=len(labels),
            columnspacing=1.2,
            handlelength=1.8,
        )
    FIGURE.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIGURE, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
