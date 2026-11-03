# Actuator Sourcing: Salvaged Hoverboard Motors and Other Used Robotics

**Question from the team:** can we salvage hoverboard motors for the quadruped's joints, or pull motors from other used robots, to get 17 actuators (12 leg, 5 arm) within a USD 300 department budget plus whatever we raise?

**Short answer:** hoverboard hub motors are the wrong shape and mass for leg joints on a 20 kg dog, but they are an excellent free source for the **January rolling testbed** and for a **wheel-leg variant** if the mass budget is relaxed. For the leg joints, the realistic salvage path is **used e-skateboard or drone outrunner motors plus 3D-printed planetary gearboxes** (quasi-direct-drive, the MIT Mini Cheetah pattern), and for the arm, **used Dynamixel servos** and **cordless-drill motor-gearbox units**. Numbers below are typical catalog values and should be re-measured on the units we actually get.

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
| **Used commercial quadruped parts** (Unitree Go1 motors, Xiaomi CyberDog) | 0.5 kg per Go1 motor | 0.5 kg | 23.7 N·m (Go1) | USD 150 to 300 each when they appear; rare | Ideal spec, but availability is luck. Watch eBay and university surplus; two or three would cover the knees |
| **New budget QDD actuators** (MyActuator RMD-X6, CubeMars AK60-6, Steadywin GIM6010-8) | 0.4 to 0.6 kg | | 9 to 18 N·m | USD 180 to 400 new | The benchmark the salvage build is measured against; buy one as the reference for the single-leg rig |

---

## 4. Recommended plan

Figure: [Figure 7, leg actuator unit](diagrams/fig7-leg-actuator.svg).

1. **Single-leg rig in Fall.** Build one knee actuator two ways: a salvaged 6374 outrunner with a printed 8:1 planetary and an MKS or ODrive-class FOC driver, and one purchased reference QDD (AK60-6 class, about USD 300, the one big line item to request from seed money). Measure torque, bandwidth, backdrive friction and thermal limits. Pick the design for the other 11 joints by December.
2. **Standard leg actuator (target):** salvaged 6374-class outrunner, 8:1 printed planetary (Nylon-CF or resin gears, steel sun shaft), 14-bit magnetic encoder on the output, FOC driver on CAN, 0.8 kg, 20 N·m peak, about USD 90 each all-in. Twelve of them: about USD 1,100 and 9.6 kg. Knees get a 1.5:1 belt from a hip-mounted actuator so the lower leg stays light.
3. **Arm:** two drill-derived or 8108-class units for shoulder and elbow, three used Dynamixels for wrist pitch, wrist roll and yaw, one Dynamixel for the wrist lock and hand drives. About USD 350.
4. **Rolling testbed:** the hoverboard, as-is, with EFeru firmware. Start it in the first week of January so the software team has a moving robot by Round II.
5. **Wheel-leg fallback:** keep the four hub motors and a CAD sketch of C' in the back pocket; decide by March 15 based on the single-leg rig and gait training results.

### Where to look for salvage (in order)

Dead hoverboards from family, friends and the department (many are thrown out for battery faults with perfect motors); e-skate forums and Facebook Marketplace for motor pairs; crashed drone listings for 8108-class motors; Rutgers makerspaces and robotics clubs for retired Dynamixels; university surplus and eBay saved searches for "Unitree motor", "Go1 motor", "CyberDog". Record donor, condition and measured Kv and resistance for every motor in a BOM sheet, since the final report must cost the prototype.

### What to tell the advisor

The salvage route saves about USD 2,500 against new QDD actuators but adds about three weeks of mechanical and driver work in Fall. The single-leg rig is the checkpoint: if the salvaged actuator cannot hit 15 N·m peak and 500 Hz torque control by mid-December, switch the knees to purchased QDD units and keep salvage for hips and the arm.
