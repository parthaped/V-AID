"""The cost table for the capstan dog as it is drawn now (fifth draft, all four knees back), as one PDF.

Every figure is taken from the capstan study's own cost file (docs/chase-dog/capstan_compare.json, written by
capstan_compare.py) and split into phases the way the Round I deck does (docs/assignments/round1/build_deck.py), so
the totals here are the deck's: Phase 1 USD 1,188, Phase 2 USD 486. The arm, the control and power parts and the
owned equipment are the cost assignment's lines (docs/assignments/project-cost/, left as submitted). The leg layout
does not change the parts: the front legs are copies of the rear legs.

    .venv/Scripts/python sim/capstan/capstan_cost_table.py      # writes docs/chase-dog/CHASE_cost_table.html and .pdf

The PDF is printed from the HTML by Microsoft Edge, headless.
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(ROOT, "docs", "chase-dog")
EDGE = [r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe", r"C:\Program Files\Microsoft\Edge\Application\msedge.exe"]
IN_HAND = 1000.0
ROPE_SPOOL = 48.95          # Mastrant-M 1 mm, 100 m, randl.com on 2026-12-03 (cad/capstan_dog.py)
LOT = 35.0                  # heat-set inserts, body fasteners, tie rods, silicone for the feet: the cost assignment's lot
LISTED, EST = "listed", "estimate"


def rows():
    """Sections of (item, what it is, quantity, unit price or None, total, Phase 1, Phase 2, basis)."""
    c = json.load(open(os.path.join(OUT, "capstan_compare.json"), encoding="utf-8"))["cost"]
    p = c["prices"]
    hw = p["capstan_bought_hardware_one_leg_usd"]
    motor, driver, wire = p["motor_usd"]["fourth_draft"], p["driver_usd"], p["motor_usd"]["rewinding_wire_for_twelve_estimate"]
    robot = c["twelve_joints_legs_and_body_usd"]["capstan"]
    grams = c["printed_g"]

    def split(total, share_1):
        return total, total * share_1, total * (1 - share_1)

    def leg(key, name, what, qty, basis):               # one line of leg hardware, for four legs; two thirds of it is Phase 1
        return (name, what, qty, None, *split(4 * hw[key], 2 / 3), basis)

    packs = 4 * (hw["in_whole_packs"] - hw["total"])
    joints = ("Leg joints: 12 rope drives (8 in Phase 1, the 4 abduction joints in Phase 2)", [
        ("Motor: TYI 5008 hobby outrunner", "335 KV as sold; the team rewinds each by hand to 90 KV", "12", motor, *split(12 * motor, 8 / 12), LISTED),
        ("Magnet wire for the rewinding", "enough for all twelve motors", "1 lot", wire, wire, wire, 0.0, EST),
        ("Driver: MKS XDrive Mini", "one behind every motor; the angle sensor is on the board", "12", driver, *split(12 * driver, 8 / 12), LISTED),
    ])
    hardware = ("Leg hardware for four legs (bought parts of the rope drives)", [
        leg("bearings_30x42x7_seven", "Thin bearings 30 x 42 x 7 mm", "the abduction, hip and knee-sector axes", "28", LISTED),
        leg("rope_roller_bearings_three_joints", "Small bearings 3 x 10 x 4 mm", "rollers that guide the rope on to each motor drum", "48", LISTED),
        leg("screws_nuts_standoffs_three_joints", "Screws, nuts and standoffs", "one set a joint", "12 sets", LISTED),
        leg("bearings_6x19x6_three_estimate", "Bearings 6 x 19 x 6 mm", "the far end of each motor drum", "12", EST),
        leg("knee_bearings_two_estimate", "Knee bearings", "two a knee", "8", EST),
        leg("rod_flat_bar_and_pins_estimate", "Knee rods and their pins", "aluminium flat bar from the knee sector to the shank", "4 sets", EST),
        leg("two_steel_bushes_for_the_rod_pins_estimate", "Steel bushes for the rod pins", "so the pins do not wear the plastic", "8", EST),
        leg("hardened_dowels_through_three_motor_drums_estimate", "Hardened steel pins through the motor drums", "carry the rope's pull across each printed drum", "12", EST),
        leg("carriage_standoffs_three_estimate", "Carriage standoffs", "tie each leg's motor carriage together", "12", EST),
        leg("knee_spring_its_cord_and_two_pins_estimate", "Knee helper springs", "one steel spring, its cord and two pins a leg", "4 sets", EST),
        ("Left over from buying whole packs", "bearings and screws come in packs larger than the count", "", None, *split(packs, 2 / 3), EST),
        ("Rope: Mastrant-M 1 mm, Dyneema DM20", "low-creep rope, one 100 m spool for every joint and spares", "1 spool", ROPE_SPOOL, ROPE_SPOOL, ROPE_SPOOL, 0.0, LISTED),
    ])
    structure = ("Printed structure", [
        ("PLA filament", f"four legs with their drums and sectors {4 * grams['capstan_one_leg'] / 1000:.1f} kg, body {grams['capstan_body'] / 1000:.1f} kg",
         f"{robot['filament_kg']:.1f} kg", p["filament_usd_per_kg"], robot["filament"], robot["filament"], 0.0, LISTED),
        ("Inserts, body fasteners, tie rods, silicone", "heat-set inserts, two aluminium tie rods, a kit to cast the feet", "1 lot", LOT, LOT, LOT, 0.0, EST),
    ])
    arm = ("Arm (SO-101 pattern, links printed)", [
        ("Bus servo, Feetech STS3215 class, 12 V", "six joints of the arm and gripper; multi-pack price", "6", 20.0, 120.0, 120.0, 0.0, LISTED),
        ("Servo bus adapter and mounting hardware", "", "1", 10.0, 10.0, 10.0, 0.0, EST),
    ])
    control = ("Control, power and safety", [
        ("Safety controller: STM32 Nucleo, 2 CAN transceivers", "owns the limits, the emergency stop and the watchdog", "1 set", 30.0, 30.0, 30.0, 0.0, EST),
        ("E-stop, fuse, power distribution, converters, wiring", "12 V and 5 V; Phase 1 runs from a lab bench supply on a tether", "1 lot", 40.0, 40.0, 40.0, 0.0, EST),
        ("Battery: 6S 5 Ah lithium pack, charger, fuse, alarm", "takes the robot off the tether", "1 set", 110.0, 110.0, 0.0, 110.0, EST),
        ("Charging dock contacts and wiring", "", "1 lot", 15.0, 15.0, 0.0, 15.0, EST),
    ])
    other = ("Shipping and sales tax", [
        ("Shipping and New Jersey sales tax", "on parts bought personally; department orders are tax exempt", "", None, 50.0, 50.0, 0.0, EST),
    ])
    return [joints, hardware, structure, arm, control, other], c


def money(x, cents=True):
    return f"{x:,.2f}" if cents else f"{x:,.0f}"


def html():
    sections, c = rows()
    tot = [sum(r[4] for _, rs in sections for r in rs), sum(r[5] for _, rs in sections for r in rs), sum(r[6] for _, rs in sections for r in rs)]
    listed = sum(r[4] for _, rs in sections for r in rs if r[7] == LISTED)
    joint = c["one_joint_usd"]["capstan"]
    body = []
    for name, rs in sections:
        sub = [sum(r[k] for r in rs) for k in (4, 5, 6)]
        body.append(f'<tr class="sec"><td colspan="3">{name}</td><td class="n">{money(sub[0])}</td><td class="n">{money(sub[1])}</td><td class="n">{money(sub[2]) if sub[2] else ""}</td><td></td></tr>')
        for item, what, qty, unit, total, p1, p2, basis in rs:
            body.append(f'<tr><td><b>{item}</b>{"<br><span>" + what + "</span>" if what else ""}</td><td class="c">{qty}</td><td class="n">{money(unit) if unit else ""}</td>'
                        f'<td class="n">{money(total)}</td><td class="n">{money(p1) if p1 else ""}</td><td class="n">{money(p2) if p2 else ""}</td><td class="c b">{basis}</td></tr>')
    body.append(f'<tr class="tot"><td colspan="3">Total to buy</td><td class="n">{money(tot[0])}</td><td class="n">{money(tot[1])}</td><td class="n">{money(tot[2])}</td><td></td></tr>')
    gap1 = tot[1] - IN_HAND
    return f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><title>CHASE cost table</title>
<style>
@page {{ size: Letter; margin: 12mm 15mm 11mm 15mm; }}
* {{ box-sizing: border-box; }}
body {{ font-family: "Segoe UI", Arial, sans-serif; color: #23262B; font-size: 9.2pt; line-height: 1.26; margin: 0; }}
h1 {{ font-size: 19pt; font-weight: 600; margin: 0 0 2pt 0; }}
h2 {{ font-size: 11pt; margin: 9pt 0 4pt 0; }}
p {{ margin: 0 0 5pt 0; }}
.sub {{ color: #5F6670; font-size: 9.6pt; margin-bottom: 9pt; }}
.cards {{ display: flex; gap: 7pt; margin: 8pt 0 4pt 0; }}
.card {{ flex: 1; background: #F2F3F5; border-radius: 6pt; padding: 5pt 9pt; }}
.card .big {{ font-size: 16pt; font-weight: 700; }}
.card .lab {{ font-size: 8.4pt; color: #5F6670; }}
.card.short {{ background: #FBE9ED; }}
.card.short .big {{ color: #CC0033; }}
table {{ width: 100%; border-collapse: collapse; }}
th {{ font-size: 8.2pt; color: #5F6670; text-align: left; font-weight: 600; padding: 3pt 5pt; border-bottom: 1.2pt solid #23262B; }}
td {{ padding: 1.7pt 5pt; border-bottom: 0.6pt solid #D5D8DD; vertical-align: top; }}
td span {{ color: #5F6670; font-size: 8pt; }}
td b {{ font-weight: 600; }}
.n {{ text-align: right; white-space: nowrap; font-variant-numeric: tabular-nums; }}
.c {{ text-align: center; white-space: nowrap; }}
th.n {{ text-align: right; }} th.c {{ text-align: center; }}
.b {{ font-size: 8.2pt; color: #5F6670; }}
tr.sec td {{ background: #F2F3F5; font-weight: 700; border-bottom: 0.6pt solid #9AA1AB; padding-top: 2.6pt; padding-bottom: 2.6pt; }}
tr.tot td {{ font-weight: 700; border-top: 1.2pt solid #23262B; border-bottom: none; font-size: 10.5pt; padding-top: 4pt; }}
tr {{ break-inside: avoid; }}
ul {{ margin: 0; padding-left: 13pt; }}
li {{ margin-bottom: 1.6pt; }}
.two {{ display: flex; gap: 16pt; }}
.two > div {{ flex: 1; }}
.foot {{ color: #5F6670; font-size: 8pt; margin-top: 5pt; }}
</style></head><body>
<h1>CHASE: what it costs to build</h1>
<div class="sub">The rope-drive robot dog as it is drawn now: fifth draft, all four knees pointing back, twelve joints, SO-101 arm. Team <span style="white-space:nowrap">SP27-26</span>.
Prices in US dollars as found between 29 November and 3 December 2026. Nothing has been ordered.</div>

<h2>Everything to buy</h2>
<table>
<tr><th style="width:44%">Item</th><th class="c">Qty</th><th class="n">Each</th><th class="n">Total</th><th class="n">Phase 1</th><th class="n">Phase 2</th><th class="c">Price is</th></tr>
{chr(10).join(body)}
</table>
<p class="foot">"Listed": a price read from a shop page or from a published parts list. "Estimate": our own figure, not yet looked up.
$ {money(listed, False)} of the $ {money(tot[0], False)} is listed, the rest is estimated. Leg hardware is split two thirds to Phase 1 (hip and knee) and one third to Phase 2 (abduction).</p>

<div class="two">
<div>
<h2>Already owned or on loan: no cash</h2>
<table>
<tr><th>Item</th><th class="n">Worth</th></tr>
<tr><td><b>Jetson Orin Nano Super with SSD</b><br><span>the robot's computer; loan requested</span></td><td class="n">275</td></tr>
<tr><td><b>OAK-D Lite depth camera</b><br><span>finds people and objects; owned</span></td><td class="n">149</td></tr>
<tr><td><b>Microphone and speaker</b><br><span>owned</span></td><td class="n">25</td></tr>
<tr><td><b>Printer, test cart, bench supplies, GPU time</b><br><span>the team's, the lab's or the university's; software is open source</span></td><td class="n">0</td></tr>
<tr class="tot"><td>Total</td><td class="n">449</td></tr>
</table>
</div>
<div>
<h2>Not in the total</h2>
<ul>
<li><b>Contingency: none.</b> Nothing is set aside for a part that fails or a price that rises.</li>
<li><b>Rewinding by hand:</b> the hours for twelve motors, a winding jig, motors spoiled while learning.</li>
<li><b>Spares:</b> no spare motor or driver board (about $ {motor_spare(c):.0f} for one of each).</li>
<li><b>Import duty</b> on marketplace parts: can add 20 to 30 percent to those lines.</li>
<li><b>The kit to cast the silicone feet</b> is not priced yet; it sits inside the $ {LOT:.0f} lot.</li>
<li><b>A battery management system:</b> the Phase 2 line is a hobby pack with a balance charger, fuse and alarm.</li>
</ul>
</div>
</div>

<h2>Where it stands</h2>
<ul>
<li><b>Phase 1 is $ {money(gap1, False)} over the $ {money(IN_HAND, False)} in hand</b>, not settled. Options: move the arm ($ 130) to Phase 2, or ask for more seed money in February.</li>
<li><b>Phase 2 ($ {money(tot[2], False)}) has no money yet:</b> the seed-money request due the third week of February. Without it the Expo robot walks on eight joints, tethered.</li>
<li><b>Least certain lines:</b> the leg hardware, priced from the parts list of the rope-drive test stand this design started from, not yet from quotes for our own drawing.</li>
<li><b>The motor price depends on the rewind working.</b> If the hand-rewound $ {joint['motor']:.2f} motor falls short on the bench, the motor we priced before it is $ {c['prices']['motor_usd']['planetary_and_third_draft']:.2f} each.</li>
</ul>
</body></html>"""


def motor_spare(c):
    return c["prices"]["motor_usd"]["fourth_draft"] + c["prices"]["driver_usd"]


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    sections, _ = rows()
    page = os.path.join(OUT, "CHASE_cost_table.html")
    pdf = os.path.join(OUT, "CHASE_cost_table.pdf")
    with open(page, "w", encoding="utf-8", newline="\n") as f:
        f.write(html())
    edge = next((e for e in EDGE if os.path.exists(e)), None)
    if edge is None:
        print("wrote", page, "(Microsoft Edge not found: print it to PDF by hand)")
        return
    subprocess.run([edge, "--headless", "--disable-gpu", "--no-pdf-header-footer", f"--print-to-pdf={pdf}", "file:///" + page.replace("\\", "/")],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=120)
    for name, rs in sections:
        print(f"{name[:50]:52s} {sum(r[4] for r in rs):9.2f} {sum(r[5] for r in rs):9.2f} {sum(r[6] for r in rs):9.2f}")
    print(f"{'total':52s} {sum(r[4] for _, rs in sections for r in rs):9.2f} {sum(r[5] for _, rs in sections for r in rs):9.2f} {sum(r[6] for _, rs in sections for r in rs):9.2f}")
    print("wrote", pdf)


if __name__ == "__main__":
    main()
