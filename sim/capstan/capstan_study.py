"""First sizing of a capstan (rope) drive for the CHASE leg joints, with the motor already chosen.

    .venv/Scripts/python sim/capstan/capstan_study.py      # writes docs/chase-dog/capstan_study.json and capstan_study.png

A capstan drive is two smooth drums and a rope: the rope is wrapped a few turns round the small drum on the motor and
both its ends are fixed to the large drum on the output. Nothing here is drawn in CAD or simulated yet; this is hand
arithmetic to see whether the idea carries the loads, how big a joint comes out and what it does to the robot.

The ratio is taken on the rope's centre line, as it has to be:
    ratio = (D_large + d_rope) / (D_small + d_rope)
Sizing the drums by their groove diameters alone gives the wrong ratio (see `ratio_if_rope_ignored` in the output).

What is known and what is assumed
  motor            Eaglepower LA8308 KV90: 92 mm across, 28.5 mm long, 336 g (seller). Kt = 8.27 / KV.
                   Peak motor torque 2.08 N.m: the figure revision A already relies on (25 N.m at 12:1), 22.7 A. NOT MEASURED.
  rope             Dyneema DM20, 2 mm: the rope in Aaed Musa's capstan test stand (its bill of materials).
                   Breaking load of the 2 mm size was not found in a datasheet. It is scaled by area from two published
                   figures: Liros D-Pro Static 3 mm, 900 daN (low) and Marlow 2.5 mm DM20, 902 kg average (high). ESTIMATE.
                   Creep: Marlow quotes 0.01 percent a year for DM20 at 20 percent of its breaking load, 16 C.
                   Stretch: about 1 percent at 30 percent of breaking load for a used rope (Marlow's curve). APPROXIMATE.
  friction         rope on a printed drum, mu = 0.08. ASSUMED (slippery fibre; published values run 0.05 to 0.10).
  efficiency       0.95 for the capstan. ASSUMED. Revision A's planetary is 0.86 in the model (24 against 28 rad/s).
"""
import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Rectangle, Wedge  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.normpath(os.path.join(HERE, "..", "..", "docs", "chase-dog"))
INK, INK2, GRID, ACCENT, SOFT = "#191919", "#666666", "#e4e4e4", "#2a78d6", "#c9d3df"

KV, V_BUS = 90.0, 24.0
KT = 8.27 / KV                                   # N.m per amp
T_MOTOR_PEAK = 25.0 / 12.0                       # N.m, the peak revision A already counts on
MOTOR = dict(d=92.0, h=28.5, mass=336.0)
BOARD = dict(length=63.0, width=58.0, height=27.8, mass=66.0)
ROPE_D = 2.0
ROPE_BREAK = dict(low=9000.0 * (ROPE_D / 3.0) ** 2, high=902 * 9.81 * (ROPE_D / 2.5) ** 2)       # N
WORK_FRACTION = 0.20                             # the load share at which the creep figure is quoted
STRAIN_PER_LOAD_FRACTION = 0.01 / 0.30
MU = 0.08
EFF_CAPSTAN, EFF_PLANETARY = 0.95, 24.0 / 28.0
PITCH = 3.5                                      # mm between turns of the helical groove: measured on the test stand's small drum
PLA = 1.24e-3                                    # g per mm3

REV_A = dict(hip=dict(ratio=8.0, peak=15.0, mass=965.0, length=126.5, od=103.0, printed_pieces=15),
             knee=dict(ratio=12.0, peak=25.0, mass=1186.0, length=126.5, od=151.0, printed_pieces=15))
# travel of each joint: the leg search (capstan_leg_ik.py) uses 77 degrees at the hip and 83 at the knee for walking, a
# 100 mm step and folding to the floor, so both get the test stand's 120 degrees. MEVIUS2's hip turns 210 degrees.
JOINTS = dict(collar=dict(ratio=8.0, range_deg=90.0), hip=dict(ratio=8.0, range_deg=120.0), knee=dict(ratio=12.0, range_deg=120.0))
# measured on Aaed Musa's released test stand parts (cad/capstan_ref/, not committed): what the 8:1 stand really is
TEST_STAND = dict(small_drum_groove_mm=14.0, small_drum_land_mm=17.0, groove_pitch_mm=3.5, groove_turns=8, small_drum_length_mm=43.0,
                  big_drum_groove_mm=125.3, big_drum_thickness_mm=28.0, big_drum_rim_deg=258, big_drum_pla_g=149, rope_mm=2.0,
                  output_travel_deg=120, current_limit_A=36)
SMALL_ROOT = 14.0                                # groove diameter of the motor drum, mm: seven rope diameters


def large_root(ratio, small_root=SMALL_ROOT, d=ROPE_D):
    """Groove diameter of the output drum that gives `ratio` on the rope's centre line."""
    return ratio * (small_root + d) - d


def preload_needed(force, wraps, mu=MU):
    """Smallest pretension (N) that neither lets the slack side go loose nor lets the rope slip on the motor drum."""
    k = math.exp(mu * 2 * math.pi * wraps)       # capstan equation: tight / slack <= k
    return max(force / 2 * 1.2, force / 2 * (k + 1) / (k - 1))


def joint(name, ratio, range_deg, wraps=4):
    r_s = (SMALL_ROOT + ROPE_D) / 2              # centre-line radii, mm
    d_l = large_root(ratio)
    r_l = (d_l + ROPE_D) / 2
    torque = T_MOTOR_PEAK * ratio * EFF_CAPSTAN
    force = T_MOTOR_PEAK / (r_s / 1000.0)        # N in the rope from the motor's peak torque
    pre = preload_needed(force, wraps)
    tight = pre + force / 2
    travel_turns = ratio * range_deg / 360.0
    drum_len = (travel_turns + wraps + 1) * PITCH
    gap = 6.0                                    # between the drums
    centre = r_l + r_s + gap
    span = math.sqrt(max(centre ** 2 - (r_l - r_s) ** 2, 0.0))
    stretch = span * STRAIN_PER_LOAD_FRACTION * (force / ROPE_BREAK["low"])          # mm, from the drive force
    arc = min(range_deg + 50.0, 360.0)           # the large drum is a sector: its travel plus room for the two anchors
    t_drum = drum_len + 4.0
    printed = dict(large_drum=arc / 360.0 * math.pi * (r_l ** 2) * t_drum * 0.35 * PLA,          # rim, web and hub: 35 percent of the solid
                   small_drum=math.pi * ((SMALL_ROOT / 2 + 1.5) ** 2) * drum_len * PLA,
                   frame=90000.0 * PLA, tensioner=8.0)
    bought = dict(motor=MOTOR["mass"], board=BOARD["mass"], bearings=2 * 22.0 + 12.0, screws_inserts=30.0, rope=1.0)
    mass = sum(printed.values()) + sum(bought.values())
    return dict(
        joint=name, ratio=ratio, range_deg=range_deg,
        small_drum_groove_mm=SMALL_ROOT, large_drum_groove_mm=round(d_l, 1), large_drum_radius_mm=round(d_l / 2, 1),
        ratio_if_rope_ignored=round(d_l / SMALL_ROOT, 3),
        ratio_if_drums_sized_without_rope=round((ratio * SMALL_ROOT + ROPE_D) / (SMALL_ROOT + ROPE_D), 3),
        output_peak_torque_Nm=round(torque, 1), output_no_load_speed_rad_s=round(KV * V_BUS * 2 * math.pi / 60 / ratio, 1),
        rope_force_at_peak_N=round(force), wraps_on_motor_drum=wraps, preload_N=round(pre), tight_side_N=round(tight),
        strength_over_load=dict(low=round(ROPE_BREAK["low"] / tight, 1), high=round(ROPE_BREAK["high"] / tight, 1)),
        share_of_breaking_load=round(tight / ROPE_BREAK["low"], 3), within_low_creep_share=bool(tight / ROPE_BREAK["low"] <= WORK_FRACTION),
        load_on_motor_drum_bearings_N=round(2 * pre),
        motor_turns_over_range=round(travel_turns, 2), motor_drum_length_mm=round(drum_len, 1),
        centre_distance_mm=round(centre, 1), rope_stretch_at_peak_mm=round(stretch, 3),
        output_give_at_peak_deg=round(math.degrees(stretch / r_l), 3),
        thickness_mm=round(MOTOR["h"] + drum_len + 8.0, 1),                                       # motor, drum on its bell, an outboard bearing plate
        footprint_mm=[round(r_l + centre + MOTOR["d"] / 2), round(max(2 * r_l if arc > 180 else r_l + 30, MOTOR["d"]))],
        large_drum_arc_deg=arc, printed_g={k: round(v) for k, v in printed.items()}, mass_g=round(mass), printed_pieces=4)


def arm_on_a_lighter_dog(robot_kg, half_track=0.173, arm_kg=0.9, arm_com_out=0.25, load_kg=0.08, reach=0.41):
    """Sideways shift of the centre of mass with the arm stretched out to the side holding the load, as a share of the
    distance from the centre line to the feet."""
    shift = (arm_kg * arm_com_out + load_kg * reach) / robot_kg
    limit_load = (robot_kg * half_track - arm_kg * arm_com_out) / max(reach - half_track, 1e-6)       # load that brings it to the feet
    return dict(robot_kg=robot_kg, com_shift_mm=round(shift * 1000, 1), share_of_half_track=round(shift / half_track, 3),
                load_at_reach_that_tips_it_kg=round(limit_load, 1))


def study():
    joints = {k: joint(k, v["ratio"], v["range_deg"]) for k, v in JOINTS.items()}
    knee8 = joint("knee at 8:1", 8.0, JOINTS["knee"]["range_deg"])
    ratios = [dict(ratio=r, large_drum_groove_mm=round(large_root(r), 1), ratio_if_rope_ignored=round(large_root(r) / SMALL_ROOT, 3),
                   wrong_ratio_from_groove_sizes=round((r * SMALL_ROOT + ROPE_D) / (SMALL_ROOT + ROPE_D), 3)) for r in (8.0, 10.0, 12.0)]
    # torque the knee has to give: from the walking model at 17.9 kg (sim/mujoco/play_chase.py, 0.6 m/s), scaled with mass
    knee_18 = dict(mass=17.9, peak=20.8, rms=12.6)
    need = {f"{m:.0f} kg": dict(peak_Nm=round(knee_18["peak"] * m / knee_18["mass"], 1), rms_Nm=round(knee_18["rms"] * m / knee_18["mass"], 1))
            for m in (14.0, 16.0, 18.0, 23.0)}
    leg_now = 3 * 0 + REV_A["hip"]["mass"] * 2 + REV_A["knee"]["mass"]
    leg_cap = joints["collar"]["mass_g"] + joints["hip"]["mass_g"] + joints["knee"]["mass_g"]
    return dict(
        inputs=dict(motor="Eaglepower LA8308 KV90", kt_Nm_per_A=round(KT, 4), motor_peak_torque_Nm=round(T_MOTOR_PEAK, 3),
                    motor_peak_current_A=round(T_MOTOR_PEAK / KT, 1), rope="Dyneema DM20, 2 mm",
                    rope_breaking_load_N={k: round(v) for k, v in ROPE_BREAK.items()}, friction=MU, wraps=4,
                    efficiency=dict(capstan_assumed=EFF_CAPSTAN, planetary_rev_a=round(EFF_PLANETARY, 2))),
        ratio_table=ratios, joints=joints, knee_at_8_to_1=knee8, knee_torque_needed=need,
        rev_a=REV_A,
        actuators_per_leg_g=dict(rev_a=round(leg_now), capstan_estimate=round(leg_cap), saved=round(leg_now - leg_cap)),
        twelve_actuators_kg=dict(rev_a=round(4 * leg_now / 1000, 2), capstan_estimate=round(4 * leg_cap / 1000, 2)),
        references=dict(cara=dict(mass_kg=14.25, size_mm=[630.55, 456.81, 427.51], joints=12, ratio="8:1", motor="Eaglepower 90KV", cost_usd=3300),
                        capstan_test_stand=dict(mass_g=852, ratio_stated="8.55:1 on the web page, 8:1 in the build guide", rope="Dyneema DM20 2 mm", output_range_deg=120,
                                                ratio_from_its_drums_on_the_rope_centre_line=round((TEST_STAND["big_drum_groove_mm"] + ROPE_D) / (TEST_STAND["small_drum_groove_mm"] + ROPE_D), 3),
                                                measured=TEST_STAND, hardware_usd_without_motor_and_driver=round(241.57 - 149 - 61, 2)),
                        peak_at_the_test_stands_current=dict(current_A=TEST_STAND["current_limit_A"], motor_Nm=round(KT * TEST_STAND["current_limit_A"], 2),
                                                             output_Nm_8_to_1=round(KT * TEST_STAND["current_limit_A"] * 8 * EFF_CAPSTAN, 1),
                                                             output_Nm_12_to_1=round(KT * TEST_STAND["current_limit_A"] * 12 * EFF_CAPSTAN, 1),
                                                             rope_tight_side_N=round(preload_needed(KT * TEST_STAND["current_limit_A"] / 0.008, 4) + KT * TEST_STAND["current_limit_A"] / 0.008 / 2),
                                                             note="short bursts only; the motor's heating at this current is not measured")),
        arm=[arm_on_a_lighter_dog(m) for m in (16.0, 23.0)])


def figure(rep, path):
    plt.rcParams["font.family"] = "Arial"
    fig, axes = plt.subplots(1, 3, figsize=(15, 6.2), dpi=150, gridspec_kw=dict(width_ratios=[0.9, 1.5, 0.95]))
    fig.subplots_adjust(left=0.03, right=0.985, top=0.76, bottom=0.10, wspace=0.30)
    k, h = rep["joints"]["knee"], rep["joints"]["hip"]

    ax = axes[0]                                 # how far a joint sticks out along its own axis
    ax.set_title("Depth along the joint's axis (to scale, mm)", fontsize=11.5, color=INK, loc="left")
    ax.add_patch(Rectangle((0, 62), 126.5, 103, facecolor=SOFT, edgecolor=INK, linewidth=1.0))
    ax.text(63, 113, "now: printed planetary\n126.5 deep, 103 across\n0.97 kg hip, 1.19 kg knee", ha="center", va="center", fontsize=10, color=INK)
    t = h["thickness_mm"]
    ax.add_patch(Rectangle((0, -95), t, 2 * h["large_drum_radius_mm"], facecolor="white", edgecolor=ACCENT, linewidth=1.6))
    ax.text(t + 6, -95 + h["large_drum_radius_mm"], f"capstan hip joint\n(estimate)\n{t:.0f} deep,\n{2 * h['large_drum_radius_mm']:.0f} drum,\nabout {h['mass_g'] / 1000:.2f} kg",
            ha="left", va="center", fontsize=10, color=INK)
    ax.set_xlim(-8, 190)
    ax.set_ylim(-110, 178)
    ax.set_aspect("equal")
    ax.axis("off")

    ax = axes[1]                                 # face view of the capstan joints
    ax.set_title("Seen along the joint's axis (to scale): the unit now, an 8:1 hip, a 12:1 knee", fontsize=11.5, color=INK, loc="left")
    ax.add_patch(Circle((51.5, 0), 51.5, facecolor=SOFT, edgecolor=INK, linewidth=1.0))
    ax.text(51.5, -84, "now: planetary unit\n103 across, 126.5 deep", ha="center", va="top", fontsize=9.5, color=INK)
    x0 = 150.0
    for j, label in ((h, "capstan hip, 8:1"), (k, "capstan knee, 12:1")):
        R, c = j["large_drum_radius_mm"], j["centre_distance_mm"]
        arc = j["large_drum_arc_deg"]
        ax.add_patch(Wedge((x0 + R, 0), R, 90 - arc / 2, 90 + arc / 2, facecolor="white", edgecolor=ACCENT, linewidth=1.6))
        ax.add_patch(Circle((x0 + R, c), MOTOR["d"] / 2, facecolor=SOFT, edgecolor=INK, linewidth=1.0, alpha=0.85))
        ax.add_patch(Circle((x0 + R, c), SMALL_ROOT / 2, facecolor=ACCENT, edgecolor=INK, linewidth=0.8))
        ax.add_patch(Circle((x0 + R, 0), 4, facecolor=INK))
        ax.text(x0 + R, -84, f"{label}\ndrum radius {R:.0f}, {j['thickness_mm']:.0f} deep\n{j['output_peak_torque_Nm']:.1f} N·m peak, about {j['mass_g'] / 1000:.2f} kg",
                ha="center", va="top", fontsize=9.5, color=INK)
        x0 += 2 * R + 45
    ax.set_xlim(-10, x0 - 20)
    ax.set_ylim(-150, 185)
    ax.set_aspect("equal")
    ax.axis("off")

    ax = axes[2]                                 # rope load against rope strength
    ax.set_title("Rope load at the motor's peak, 2 mm DM20", fontsize=11.5, color=INK, loc="left")
    names = ["drive force", "tight side,\nwith preload", "20 % of breaking\n(low-creep share)", "breaking load,\nlow estimate"]
    vals = [k["rope_force_at_peak_N"], k["tight_side_N"], WORK_FRACTION * rep["inputs"]["rope_breaking_load_N"]["low"], rep["inputs"]["rope_breaking_load_N"]["low"]]
    cols = [ACCENT, ACCENT, SOFT, SOFT]
    ax.barh(range(4), vals, color=cols, height=0.55, edgecolor="white")
    for i, v in enumerate(vals):
        ax.text(v + 60, i, f"{v:,.0f} N", va="center", fontsize=10, color=INK)
    ax.set_yticks(range(4))
    ax.set_yticklabels(names, fontsize=10, color=INK)
    ax.invert_yaxis()
    ax.set_xlim(0, vals[-1] * 1.25)
    ax.xaxis.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(length=0, labelsize=9.5, colors=INK2)
    ax.set_xlabel("newtons", fontsize=10, color=INK2, loc="left")

    fig.text(0.03, 0.94, "Capstan drive with the same motor: flatter joints, rope loaded to about a tenth of its strength", fontsize=16, fontweight="bold", color=INK)
    fig.text(0.03, 0.905, f"Hand sizing, not yet drawn or built. Rope strength for the 2 mm size is scaled from published 2.5 and 3 mm figures; friction {MU} and the masses are estimates. "
             f"Ratios are on the rope's centre line.\n"
             "Grey: the motor (92 mm across) and the unit we have. Blue outline: the rope drums; the large one is a sector covering the joint's 120 degrees of travel.",
             fontsize=10.5, color=INK2, va="top", linespacing=1.4)
    fig.savefig(path, facecolor="white")


def main():
    rep = study()
    os.makedirs(OUT, exist_ok=True)
    json.dump(rep, open(os.path.join(OUT, "capstan_study.json"), "w", encoding="utf-8"), indent=1)
    figure(rep, os.path.join(OUT, "capstan_study.png"))
    for name, j in list(rep["joints"].items()) + [("knee at 8:1", rep["knee_at_8_to_1"])]:
        print(f"{name:12s} {j['ratio']:.0f}:1  drums {j['small_drum_groove_mm']:.0f} / {j['large_drum_groove_mm']:.0f} mm groove   peak {j['output_peak_torque_Nm']:.1f} N.m   "
              f"{j['output_no_load_speed_rad_s']:.1f} rad/s   rope {j['rope_force_at_peak_N']} N drive, {j['preload_N']} N preload, {j['tight_side_N']} N tight side   "
              f"strength/load {j['strength_over_load']['low']} to {j['strength_over_load']['high']}   give {j['output_give_at_peak_deg']} deg   "
              f"{j['thickness_mm']} mm deep, {j['mass_g']} g")
    print("ratio table", rep["ratio_table"])
    print("knee torque needed", rep["knee_torque_needed"])
    print("actuators per leg", rep["actuators_per_leg_g"], "twelve", rep["twelve_actuators_kg"])
    print("arm", rep["arm"])


if __name__ == "__main__":
    main()
