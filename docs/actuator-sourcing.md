# Actuator Sourcing: Salvaged Hoverboard Motors and Other Used Robotics

**Question from the team:** can we salvage hoverboard motors for the quadruped's joints, or pull motors from other used robots, to get 17 actuators (12 leg, 5 arm) within a USD 300 department budget plus whatever we raise?

**Short answer:** hoverboard hub motors are the wrong shape and mass for leg joints on a 20 kg dog, but they are an excellent free source for the **January rolling testbed** and for a **wheel-leg variant** if the mass budget is relaxed. For the leg joints, a November 2026 price survey (section 4) shows integrated Chinese quasi-direct-drive actuators at USD 140 to 165 each and a DIY joint from a new 8308-class outrunner at about USD 90. With the budget set at USD 1,000 to 2,000 on 2026-11-04, **the DIY joint is the baseline** (about USD 1,080 for twelve) and integrated units are the upgrade if funding allows. Salvaged motors save little, because the motors you would salvage are already cheap new. Salvage still pays for the testbed, the arm's serial servos, and drill-derived arm joints. Numbers below are catalog values and should be re-measured on the units we actually get.

---

## 1. What the joints need

From the vision board sizing (20 kg on four feet, 49 N per foot, 0.2 m knee moment arm) and PR-3:

| Joint (x4 legs) | Continuous torque | Peak torque | Speed | Notes |
|---|---|---|---|---|
| Knee | 10 N·m | 25 N·m | 20 rad/s at the joint | highest load, needs extra reduction or belt |
| Hip pitch | 8 N·m | 20 N·m | 20 rad/s | |
| Hip abduction | 5 N·m | 12 N·m | 10 rad/s | |
| Arm shoulder / elbow | 6 N·m | 12 N·m | 3 rad/s | 1 kg payload at 0.45 m plus arm mass |
| Arm wrist (x2) and yaw | 1 to 2 N·m | 4 N·m | 5 rad/s | position control is enough |

Two more things legs need that arms do not: **backdrivability** (a stiff, non-backdrivable joint breaks itself or the floor on impact) and **torque control** at 500 Hz or better (IR-2). Both push legs toward low-ratio brushless actuators with field-oriented control (FOC), and away from brushed motors with high-ratio gearboxes.

Mass budget for actuators: with a 15 kg robot and roughly 5 kg of frame, battery, compute, arm structure and shells, the 17 actuators get about **8 to 9 kg total**, so **0.5 to 0.7 kg per leg actuator** and under 0.5 kg per arm actuator.

---

## 2. Hoverboard hub motors

Typical self-balancing-scooter wheel motor (6.5 in): 36 V brushless outrunner, 250 to 350 W rated, 15 pole pairs, built-in Hall sensors, no encoder, direct drive. **Mass 2.5 to 3.0 kg with tire, about 2.0 kg without.** Rated torque about 5 to 7 N·m, short-term peak about 12 to 16 N·m, no-load speed about 400 to 600 rpm at 36 V. Price USD 0 to 25 each from dead hoverboards; the mainboard can be reflashed with the open-source EFeru FOC firmware for position, speed or torque control over UART, or the motors can be driven by a VESC or ODrive (Hall-only sensing, so add an encoder for joint use).

| Criterion | Verdict for leg joints |
|---|---|
| Torque | Peak 12 to 16 N·m is enough for hips and marginal for knees without a 2:1 belt |
| Mass | **12 motors x 2 kg = 24 kg**, more than the whole robot budget; fails C-1 by itself |
| Shape | 160 mm diameter, 45 mm wide disk; a hip of that size makes a 0.5 m wide dog |
| Control | No encoder; Halls give 90 electrical degrees, too coarse for joint position; needs an added magnetic encoder |
| Backdrivability | Good (direct drive) |
| Cost | Excellent |

**Conclusion:** not for the legs of a 20 kg quadruped. Hoverboard motors are hub motors; they are at their best turning a wheel.

Where they do fit:

1. **Rolling testbed (Phase I, January).** Two hoverboard motors, the original hoverboard mainboard with EFeru firmware, a plywood or aluminum chassis, the Jetson, the OAK-D, the mic array and the bench arm. This lets the identity, memory, voice, navigation and arm stacks be demonstrated at Round II while the legs are still on the single-leg rig. Cost under USD 60, mass irrelevant. This is the single best use of the team's hoverboard.
2. **Wheel-leg variant (design option C').** Four hub motors as wheels at the end of shorter legs (the Unitree Go2-W / Diablo pattern): 4 x 2.7 kg of wheels on top of 8 leg actuators. Mass lands near 28 to 32 kg, so it breaks the 20 kg target but gives fast, quiet indoor travel and far easier balance than trotting. Keep as the fallback if walking is not reliable by mid-March; it needs the advisor's agreement to relax C-1.
3. **Dock conveyor or charging-pad alignment:** not worth it.

---

## 3. Other used sources, ranked for the leg joints

| Source | Typical unit | Mass | Peak torque after reduction | Cost (used) | Suitability |
|---|---|---|---|---|---|
| **E-skateboard / e-bike mid-drive outrunners** (6354, 6374, 6384 class, Kv 150 to 190) + 3D-printed 6:1 to 8:1 planetary | 0.6 to 0.9 kg motor | 0.7 to 1.1 kg actuator | 15 to 25 N·m | USD 25 to 60 per motor; eBay, Facebook Marketplace, e-skate forums sell dead-board motor pairs | **Best salvage option for knees and hips.** Open designs exist (OpenTorque, Mini Cheetah actuator clones, SimpleFOC community). Needs a FOC driver with an encoder (MKS ESC, ODrive S1 clone, moteus-class) at USD 30 to 80 each |
| **Large drone / gimbal outrunners** (5010, 5208, 8108, 8318 class) + printed 8:1 to 10:1 planetary | 0.2 to 0.6 kg | 0.5 to 0.9 kg actuator | 8 to 18 N·m | USD 15 to 40 from crashed agriculture or cinema drones | Good for hip abduction and arm shoulder; the 8108 to 8318 class can do knees at 20 N·m peak with a 10:1 gearbox |
| **Cordless drill / impact driver motor + planetary gearbox** (18 V brushless or brushed, 2-speed gearbox) | 0.4 to 0.6 kg | 0.5 kg | 30 to 50 N·m at low speed | USD 10 to 30 from dead tools | Non-backdrivable, brushed units have poor torque control: **arm shoulder and elbow only**, where position control suffices and holding torque is free |
| **Used Dynamixel XM430 / XL430** from robotics-club kits | 0.08 kg | 0.08 kg | 3 to 4 N·m | USD 40 to 100 | **Arm wrist, wrist yaw, pan/tilt head, gripper**. Serial bus, position and current control, well supported in ROS 2 |
| **Robot vacuum wheel motors** (brushed with gearbox) | 0.1 kg | | 0.5 N·m | USD 5 | Too weak except for the hand's finger drives |
| **E-scooter hub motors** (8 to 10 in) | 3 to 5 kg | | 20+ N·m | USD 30 | Same problem as hoverboard, heavier |
| **Used commercial quadruped parts** (Unitree Go1 motors, Xiaomi CyberDog) | 0.5 kg per Go1 motor | 0.5 kg | 23.7 N·m (Go1) | none found used; new GO-M8010-6 USD 439, A1 motor USD 550 to 800 | Ideal spec, but a November 2026 search found no used listings at all. Do not plan on it |
| **New budget integrated actuators** (see section 4) | 0.32 to 0.46 kg | | 12 to 27 N·m | USD 140 to 180 new | Now cheap enough to be the baseline rather than the benchmark |

**What salvage is actually worth (price survey, 2026-11-03).** New generic C6374 170KV e-skate motors sell for USD 40 to 59 on eBay, and new Eaglepower 8308 KV90 motors (the Mini Cheetah clone motor) quote at USD 43 to 56. Used 6374s offered on the e-skate builder forums run about USD 65, more than new. A salvaged motor therefore saves USD 15 to 30 per joint at best, and only if the donor board is free. Salvage is still worth it for the hoverboard testbed, for Dynamixels from retired club kits, and for the arm; it is not a meaningful lever on the leg budget.

---

## 4. Integrated actuators that changed the plan (price survey, 2026-11-03)

Chinese integrated quasi-direct-drive units (motor, planetary, encoder, FOC driver, CAN, all in one housing) have dropped to the price of a DIY build. Prices are retailer listings on the survey date, before tariffs and shipping; add 20 to 30 percent for a US delivery and expect backorders.

| Unit | Price | Peak / rated torque | Mass | Verdict |
|---|---|---|---|---|
| **Damiao DM-J4340-2EC** (24 V, CAN) | USD 155 | 27 / 9 N·m | 362 g | **Knee.** Meets PR-3 (25 N·m peak) at a third of the per-joint mass budget. One reseller lists 40 N·m peak; the Damiao 2025 catalog says 27, use 27 |
| **RobStride 01** (7.75:1, 36 V, CAN) | USD 139 to 165 | 17 / about 6 N·m | 380 g | **Hip pitch and abduction.** Best torque per dollar found. RobStride 02 adds a second encoder for USD 189 |
| RobStride 03 | USD 224 | 60 N·m peak | 880 g | Overkill and too heavy for V-AID; noted for a 30 kg class |
| Xiaomi CyberGear | USD 179 US reseller; 499 CNY (about USD 70) at launch in China | 12 / 4 N·m | 317 g | Hips only. One EU seller marks it end-of-life, so supply is a risk |
| Steadywin GIM6010-8 | USD 70 to 85, about 105 with driver | advertised 11 N·m; one builder measured about 3 N·m stall | 460 g | Cheapest, but weaker than its sheet. An earlier draft of this document listed it at 21 N·m; that was wrong. Hips at best, verify on the rig |
| Damiao DM-J4310P-2EC | USD 155 | 12.5 / 3.5 N·m | about 300 g | Arm shoulder or elbow |
| CubeMars AK60-6 v3 / AK70-10 | USD 299 / USD 399 to 499 | 9 / 25 N·m | 368 / 521 g | Well documented reference units; too expensive for twelve |
| DJI RoboMaster M3508 P19 + C620 | USD 99 + about 45 | 3 N·m continuous through 19:1 | 365 g | Not backdrivable enough for legs; skip |
| Open-source DIY: new 6374 or 8308 + printed 8:1 planetary + MT6701 encoder + half an MKS XDrive Mini (dual axis, USD 33 to 35) | USD 90 to 100 | 15 to 20 N·m expected | 0.6 to 1.0 kg | Saves about USD 60 per joint against RobStride 01, costs about three weeks of build and tuning. Hips only, if the team wants the build experience |
| Caden Kraft ironless printed QDD (MIT license) | about USD 40, 70 with controller | 29.4 N·m holding, power-supply limited; no continuous or thermal data published | not published | Fall experiment only; the author warns the printed rotor creeps in PLA |

Driver note for any DIY unit: the MKS XDrive Mini runs legacy ODrive 0.5.1 firmware, a firmware upgrade bricks it, and every board ships with the same CAN IDs, which must be reassigned before several share one bus.

---

## 5. Recommended plan (revised 2026-11-04 for a USD 1,000 to 2,000 budget)

Figure: [Figure 7, leg actuator unit](diagrams/fig7-leg-actuator.svg).

1. **Baseline leg set: twelve DIY quasi-direct-drive joints.** New 8308-class outrunner (Eaglepower 8308 KV90 or similar, about USD 45; a salvaged 6374 where one is free), printed 8:1 planetary in Nylon-CF with a steel sun shaft (about USD 15), MT6701 encoder on the output (about USD 5), bearings and fasteners (about USD 8), one axis of an MKS XDrive Mini (about USD 17). About USD 90 and 0.65 kg per joint; about USD 1,080 and 7.8 kg for twelve. Expected 20 to 25 N·m peak and about 7.5 N·m continuous at 8:1, which meets PR-3 for the 15 kg target; knees add a 1.5:1 belt from a hip-mounted joint so the lower leg stays light.
2. **Buses:** the XDrive Mini speaks CAN 2.0B, not CAN FD, so the twelve joints run on two buses of six (left and right) from the STM32G474's CAN controllers, at 400 to 500 Hz per joint. Reassign every board's CAN IDs before they share a bus, and never run the ODrive firmware upgrade on these boards.
3. **Single-leg rig in Fall:** buy the parts for one joint first (about USD 90) and measure peak and continuous torque, backdrive friction, bandwidth and temperature rise. Price the other eleven from what that joint actually cost. If the DIY joint misses 15 N·m peak by mid-December, buy integrated knees (Damiao DM-J4340, about USD 155 each) and keep DIY hips; that change costs about USD 260 more for four.
4. **Lean option, if seed money is short:** salvaged hoverboard hub motors at the four abduction joints (direct drive, about 5 to 7 N·m continuous, free), eight DIY joints for hip pitch and knee. Saves about USD 360 and adds about 6 kg, so the robot lands near 19 kg against the 20 kg ceiling. Validate one hub motor on the rig with an encoder and a ten-minute standing-load test first.
5. **Arm:** SO-101 pattern from the LeRobot community: six Feetech STS3215 12 V serial bus servos, a bus adapter and printed links, about USD 130 for the non-printed parts. Use the 12 V servo variant and a 2:1 belt at the shoulder if the 0.3 kg payload sags at full reach. The quick-change wrist and the second and third hands are stretch goals.
6. **Rolling test cart:** the hoverboard, as-is, with EFeru firmware. Start it in the first week of January so the software team has a moving robot by Round II.

### Where salvage still helps (in order)

Dead hoverboards from family, friends and the department for the testbed; Rutgers makerspaces and robotics clubs for retired Dynamixels; dead cordless drills for arm shoulder and elbow units if the arm budget is cut; e-skate forum for-sale threads and crashed-drone listings only when a motor is free or under USD 25. Record donor, condition and measured Kv and resistance for every motor in a BOM sheet, since the final report must cost the prototype.

### What to tell the advisor

At a USD 1,000 to 2,000 budget, twelve integrated actuators (about USD 1,900 before shipping) do not fit, so the legs are built from about USD 90 DIY joints, about USD 1,080 for twelve. That adds about three weeks of mechanical and firmware work in Fall, which the single-leg rig front-loads. Seed money is the line that pays for the legs; the department's USD 300 covers the first joint, the safety MCU and the battery.

### Sources for the survey

eBay C6374 listings; Eaglepower 8308 quotes on Accio; Steadywin GIM6010-8 at OpenELAB and the GIM6010-8 vs CyberGear bench log on Hackaday.io; RobStride 01, 02 and 03 at rcdrone.top and Pakronics; Damiao DM-J4340-2EC at rcdrone.top and the Damiao 2025 selection manual; CyberGear guide at OpenELAB; CubeMars store; Unitree GO-M8010-6 and A1 motor listings; MKS XDrive Mini setup guide on Hackaday.io; Caden Kraft Ironless-QDD-Actuator on GitHub; DJI RoboMaster store. Full URLs in [references.md](references.md), entries 29 to 38.
