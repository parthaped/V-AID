"""The two charts on the Round I deck's backup slides, drawn from the capstan study's own result files.

    .venv/Scripts/python docs/assignments/round1/make_charts.py      # writes media/payload.png and media/margins.png
"""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DOCS = os.path.normpath(os.path.join(HERE, "..", "..", "chase-dog"))
MEDIA = os.path.join(HERE, "media")
INK, GREY, MID, LINE, SCARLET = "#23262B", "#5F6670", "#9AA1AB", "#D5D8DD", "#CC0033"
plt.rcParams.update({"font.family": "Segoe UI", "font.size": 11, "axes.edgecolor": LINE, "axes.linewidth": 0.8,
                     "xtick.color": GREY, "ytick.color": GREY, "text.color": INK, "axes.labelcolor": GREY})


def payload():
    s = json.load(open(os.path.join(DOCS, "capstan_strength_knees_back.json"), encoding="utf-8"))      # the knees-back dog, the main layout
    w = s["if_the_rewind_gives_four_fifths_of_the_torque"]
    rows = [("Stands", s["heaviest_load_it_stands_with_kg"], w["heaviest_load_it_stands_with_kg"]),
            ("Gets up from its\nlowest crouch", s["heaviest_load_it_gets_up_with_kg"], w["heaviest_load_it_gets_up_with_kg"]),
            ("Trots on the spot", s["heaviest_load_it_trots_on_the_spot_with_kg"], w["heaviest_load_it_trots_on_the_spot_with_kg"])]
    fig, ax = plt.subplots(figsize=(5.6, 3.3), dpi=300)
    h = 0.34
    for i, (name, full, weak) in enumerate(rows):
        y = len(rows) - 1 - i
        ax.barh(y + h / 2 + 0.02, full, h, color=INK, label="motor torque as drawn" if i == 0 else None)
        ax.barh(y - h / 2 - 0.02, weak, h, color=MID, label="with four-fifths of that torque" if i == 0 else None)
        ax.text(full + 0.5, y + h / 2 + 0.02, f"{full:g} kg", va="center", fontsize=11, fontweight="bold")
        ax.text(weak + 0.5, y - h / 2 - 0.02, f"{weak:g} kg", va="center", fontsize=10, color=GREY)
    own = s["mass_kg"]
    # the own-weight line, broken where it would run through a bar's number
    cuts = []
    for i, (name, full, weak) in enumerate(rows):
        y = len(rows) - 1 - i
        for v, yc in ((full, y + h / 2 + 0.02), (weak, y - h / 2 - 0.02)):
            if v + 0.2 < own < v + 6.5:
                cuts.append((yc - h / 2, yc + h / 2))
    y0 = -0.6
    for a, b in sorted(cuts) + [(len(rows) - 0.25, None)]:
        ax.plot([own, own], [y0, a], color=GREY, lw=0.9, ls=(0, (4, 3)), zorder=0)
        y0 = b
    ax.text(own + 0.4, -0.58, f"the robot's own weight, {own:g} kg", fontsize=9, color=GREY, va="bottom")
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([r[0] for r in rows][::-1], fontsize=11, color=INK)
    ax.set_xlim(0, 36)
    ax.set_ylim(-0.6, len(rows) - 0.25)
    ax.set_xlabel("heaviest load on its back, on top of the arm (kg, simulated)", fontsize=9.5)
    ax.xaxis.grid(True, color=LINE, lw=0.6)
    ax.set_axisbelow(True)
    for sp in ("top", "right", "left"):
        ax.spines[sp].set_visible(False)
    ax.tick_params(length=0)
    ax.legend(loc="lower left", bbox_to_anchor=(-0.02, 1.0), ncol=2, frameon=False, fontsize=9, handlelength=1.2, columnspacing=1.4)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "payload.png"), transparent=True)
    plt.close(fig)


def margins():
    L = json.load(open(os.path.join(DOCS, "capstan_loads.json"), encoding="utf-8"))
    rows = sorted(((c["safety_factor"] / c["asked"], c) for c in L["checks"]), key=lambda r: r[0])
    vals = [min(v, 8.0) for v, _ in rows]
    fig, ax = plt.subplots(figsize=(5.6, 3.0), dpi=300)
    ax.bar(range(len(vals)), vals, width=0.72, color=[MID if v < 1 else INK for v, _ in rows])       # grey, not red: under our own margin, inside the maker's rating
    ax.axhline(1.0, color=GREY, lw=0.9, ls=(0, (4, 3)))
    low = rows[0][1]
    ax.annotate(f"hip and knee rope: {low['safety_factor']:.1f} times its load\n(we set {low['asked']:g}; inside its maker's rating)", xy=(0, vals[0]), xytext=(3.2, 3.3),
                fontsize=9.5, color=INK, arrowprops=dict(arrowstyle="-", color=GREY, lw=0.9))
    ax.text(1.0, 7.3, f"{L['passing']} of {len(rows)} checks meet the margin we set", ha="left", fontsize=10.5, fontweight="bold")
    ax.set_xlim(-0.8, len(vals) - 0.2)
    ax.set_ylim(0, 8.3)
    ax.set_xticks([])
    ax.set_yticks([0, 1, 2, 4, 6, 8])
    ax.set_yticklabels(["0", "set: 1", "2", "4", "6", "8+"])
    ax.set_xlabel(f"the {len(rows)} load checks, weakest first: rope, pins, bearings, printed sections, springs", fontsize=9.5)
    ax.set_ylabel("strength over the margin we set", fontsize=9.5)
    ax.yaxis.grid(True, color=LINE, lw=0.6)
    ax.set_axisbelow(True)
    for sp in ("top", "right", "left"):
        ax.spines[sp].set_visible(False)
    ax.tick_params(length=0)
    fig.tight_layout()
    fig.savefig(os.path.join(MEDIA, "margins.png"), transparent=True)
    plt.close(fig)


def torque():
    """What each joint is designed to give, what requirement PR-3 asks (sim/capstan/capstan_checks.py), and what the trained
    walk kbr_trote2_1r takes at 0.4 m/s on the typical non-ideal drive (sim/capstan/capstan_real.py)."""
    T = json.load(open(os.path.join(DOCS, "capstan_checks_knees_back.json"), encoding="utf-8"))["strength"]
    have, pr3 = T["what_the_joints_have"], T["requirement_PR3"]
    used = json.load(open(os.path.join(DOCS, "capstan_real_kbr_trote2_1r.json"), encoding="utf-8"))["worlds"]["typical"]["cases"]["forward_0.4"]
    names = ["abduction", "hip", "knee"]
    fig, axes = plt.subplots(1, 2, figsize=(5.8, 4.6), dpi=300, sharey=False)
    panels = (("Peak torque (N·m)", "peak_Nm", "peak_Nm", "peak_Nm"), ("Continuous torque (N·m)", "continuous_Nm_estimated", "continuous_Nm", "rms_Nm"))
    for ax, (title, kh, ka, ku) in zip(axes, panels):
        w = 0.36
        for i, n in enumerate(names):
            h, a, u = have[n][kh], pr3[n]["asked"][ka], used[n][ku]
            ax.bar(i - w / 2 - 0.02, h, w, color=INK, label="designed to give" if i == 0 else None)
            ax.bar(i + w / 2 + 0.02, u, w, color=MID, label=f"trained walk takes ({used['speed_m_s']:.2f} m/s)" if i == 0 else None)
            ax.plot([i - 0.46, i + 0.46], [a, a], color=SCARLET, lw=2.0, solid_capstyle="butt", label="requirement PR-3" if i == 0 else None)
            ax.text(i - w / 2 - 0.02, h + 0.35, f"{h:g}", ha="center", va="bottom", fontsize=9.5, fontweight="bold", color=INK)
            ax.text(i + 0.46, a + 0.35, f"{a:g}", ha="right", va="bottom", fontsize=9, color=SCARLET)
        ax.set_title(title, fontsize=10.5, color=INK, loc="left", pad=8)
        ax.set_xticks(range(3))
        ax.set_xticklabels(names, fontsize=10, color=INK)
        ax.set_ylim(0, max(max(have[n][kh] for n in names), max(pr3[n]["asked"][ka] for n in names)) * 1.16)
        ax.yaxis.grid(True, color=LINE, lw=0.6)
        ax.set_axisbelow(True)
        for sp in ("top", "right", "left"):
            ax.spines[sp].set_visible(False)
        ax.tick_params(length=0)
    hs, ls = axes[0].get_legend_handles_labels()
    fig.legend(hs, ls, loc="lower center", ncol=3, frameon=False, fontsize=8.8, handlelength=1.3, columnspacing=1.2, bbox_to_anchor=(0.5, 0.0))
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    fig.savefig(os.path.join(MEDIA, "torque.png"), transparent=True)
    plt.close(fig)


if __name__ == "__main__":
    payload()
    margins()
    torque()
    print("wrote payload.png, margins.png and torque.png")
