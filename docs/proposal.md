# CHASE Project Proposal

**CHASE: a legged robot dog with an arm and a personal memory**
Rutgers ECE Senior Capstone Design, 14:332:449 / 448, 2026 to 2027
Team SP27-26 | Members: Partha Pediredla (point of contact), Shiv Patel, Ved Patel, Tirth Patel | Advisor: Prof. Zhao Zhang | Date: 2026-11-03, revised 2026-11-29

CHASE is named for the five subsystems it is built from: Compliant actuation (the leg joints the team builds), Human identification (face and voice), Articulated manipulation (the arm), Semantic memory (what it retains about each person) and Edge inference (speech, vision and language models on the computer it carries). The name replaced the working title V-AID on 2026-11-29.

**Design change 2026-12-04.** The robot is now the capstan-drive dog described in the repository's [README](../README.md) and [cad/README.md](../cad/README.md): its own body with all twelve motors inside, rope-drive joints (a hand-rewound TYI 5008 motor, 1 mm low-creep Dyneema rope, 21:1 at hip and knee and 12:1 at abduction, one MKS XDrive Mini driver a joint), all four knees pointing back, 17.1 kg with the arm, 1.04 m long. It replaces the printed-gearbox joints on a MEVIUS2 frame that the text below was written for. The purpose, the capabilities, the compute, identity, memory and safety design and the schedule stand; where the text below describes the frame, the leg joints, their cost or the gait's starting point, the README and the Round I deck are current. Open against this document: PR-2 asks a footprint of 0.90 m and the dog is 1.04 m long; PR-3's knee continuous torque of 10 N·m is met by an estimated 9. At December prices Phase 1 costs USD 1,188 against USD 1,000 in hand and Phase 2 about USD 486.

**Design change 2026-11-29.** The budget is fixed at USD 1,000: USD 300 from the department, USD 200 from the advisor and USD 500 contributed personally. The platform is still a PLA-printed build of MEVIUS2 (JSK Lab, University of Tokyo, MIT licence) with its parallel-rod knees, but its twelve RobStride03 actuators, about USD 2,700 on their own, are replaced by joints the team builds for about USD 74 each. The USD 4,100 to 4,400 estimate of 2026-11-12 is superseded. USD 1,000 buys a first phase with eight driven leg joints, the arm and the electronics, running on a tether; a USD 415 seed-money request completes the robot (section 7).

## Abstract (for the conceptual design report, under 250 words)

CHASE is a quadruped robot of about 18 kg with a 5-degree-of-freedom arm that fetches, carries and finds household objects for the people it knows. It identifies enrolled users by face and voice, keeps a per-person memory of preferences, object names and locations, and uses that memory to interpret spoken requests without a remote control or any programming. Request understanding runs on an on-robot NVIDIA Jetson Orin Nano Super, constrained to a fixed menu of tested skills; balance, braking, force limits and the emergency stop run on a separate safety microcontroller. The platform follows the open-source MEVIUS2 quadruped (parallel-rod knees, released CAD, URDF and walking policy), with the metal structure re-made in PLA and the commercial actuators replaced by joints the team builds from hobby brushless motors, printed planetary gearboxes and open-source motor drivers, at about USD 74 each against USD 224 bought. Software is open source: ROS 2, Whisper, InsightFace, SpeechBrain and a 3B-parameter language model with retrieval-augmented memory. USD 1,000 pays for a first phase on a tether with eight driven leg joints; a USD 415 seed-money request adds the last four joints, the battery and the dock. At the Spring 2027 Capstone Expo the prototype will demonstrate live: recognizing a person and greeting them by name; fetching a requested object from its remembered location and handing it over the way that person prefers; and learning a correction and applying it on the next request. Docking to charge is shown if the second phase is funded.

## 1. The problem

Older adults and people with limited mobility want help with small physical tasks at home: picking up a dropped phone, carrying bags, finding keys. Service dogs do this but cost USD 20k to 50k and have multi-year waitlists. Consumer robot dogs walk but cannot pick anything up and do not know their owners. Industrial legged manipulators can do the task but cost six figures and are driven from a tablet. No affordable robot combines legs, an arm, and memory of its users.

## 2. What we will build

A robot that:

1. **Walks** indoors on flat floors at 0.5 m/s, crouches for floor pick-ups, and docks itself. The first phase walks on a tether; the battery and the dock come with the second phase.
2. **Manipulates** with a 5-DOF servo arm, 0.3 kg at full reach, and a soft fin-ray hand (a quick-change wrist with two more hands is a stretch goal).
3. **Knows who is asking.** Face recognition (ArcFace) and speaker recognition (ECAPA-TDNN) are fused into one identity with a confidence. People are enrolled only by the owner, with a relationship (owner, family, caregiver, guest) that sets permissions. Unknown people are guests.
4. **Remembers.** Every task writes structured memories (preferences, corrections, object locations) tagged with who they are about and who may hear them. Before each request, the relevant memories for that speaker are retrieved and placed in the language model's context (retrieval-augmented generation). Nothing is retrained; learning is instant and deletable.
5. **Stays safe.** The language model can only choose from a fixed skill menu (go_to, find, pick, place, hand_over, follow, watch, dock, answer). A separate microcontroller owns gait, arm control, force limits, geofence and the E-stop, and stops the robot if the main computer's heartbeat is lost.
6. **Connects.** Wi-Fi at home to a caregiver app and an optional edge node for harder plans; Verizon 5G only if sponsored. Biometric data never leaves the robot.

## 3. How it is different

| | Unitree Go2 | Spot + Arm | Sony aibo | CHASE |
|---|---|---|---|---|
| Walks | yes | yes | yes | yes |
| Picks up and hands over | no | yes | no | yes |
| Recognizes users | no | no | yes | yes, face + voice |
| Remembers preferences and object places | no | no | limited | yes, per person |
| Takes spoken requests, no app | no | no | partly | yes |
| Price | USD 1.6k | six figures | USD 2.9k | about USD 1.4k in parts (revised 2026-11-29) |

## 4. System design

Figures: [system block diagram](diagrams/fig1-system-block.svg), [electrical and bus diagram](diagrams/fig2-electrical-power.svg), [spoken-request data flow](diagrams/fig3-voice-request-pipeline.svg), [fetch flowchart](diagrams/fig4-fetch-flowchart.svg); all seven are indexed in [block-diagrams.md](block-diagrams.md).

```
Home edge node / cloud   optional larger planner, caregiver app, vision-language search
        | Wi-Fi (5G if sponsored)
On-robot computer         Jetson Orin Nano Super 8 GB: wake word, Whisper ASR, 3B LLM + skill menu,
                          face + speaker ID, memory (SQLite + vector index), SLAM, ROS 2;
                          object and face detection run on the OAK-D's own chip
        | CAN / UART heartbeat
Safety + real-time MCU    gait and arm controllers, E-stop, speed and force limits, geofence
        | CAN
Actuators and sensors     12 leg joints built by the team on dual-axis FOC drivers (CAN; 8 joints in Phase 1), 6 arm servos, OAK-D Lite, mic array, IMU, ToF, bumpers, BMS
```

Mechanics (decided 2026-11-12): MEVIUS2's geometry exactly (0.30 m thigh and calf, collar joints 406 mm apart in x and 160 mm in y, standing base height 0.41 m), its parallel-rod knee driven from a motor at the hip, its sheet-metal body and machined links printed in PLA with 5 mm walls and the same bolt patterns, the LiDARs replaced by the OAK-D Lite on the front boom, the SO-101 arm on a boss on the top cover, and a physical E-stop on the tail. The CAD, fit check and print files are in the repository's `cad/` folder. The gait is trained in Isaac Lab on Rutgers Amarel starting from MEVIUS2's published policy and checked in MuJoCo before it goes on the robot (`sim/`). Since 2026-11-29 the joints are built by the team (8308-class outrunner, printed planetary gearbox, magnetic encoder, one channel of a two-channel driver), so the motor supports are redrawn for them and the gait is retrained for their torque limit and, in the first phase, with the abduction joints fixed.

Compute choice (Raspberry Pi 5 vs Jetson Orin Nano vs M1 Mac mini) is argued in [compute-host-selection.md](compute-host-selection.md): the Jetson Orin Nano Super is the on-robot computer, because a Raspberry Pi 5 cannot run speech, identity and a useful language model within the 2 s response target; a Mac mini only makes sense as a home server. Memory and identity design is in [memory-and-user-recognition.md](memory-and-user-recognition.md). The actuator study, including why hoverboard motors fit the rolling testbed but not the legs and how the built joint is sized and costed, is in [actuator-sourcing.md](actuator-sourcing.md). Full numbered requirements are in [requirements.md](requirements.md).

## 5. Deliverables and milestones

| When | Milestone | Evidence |
|---|---|---|
| Dec 2026 | Conceptual design report, Round I presentation, MEVIUS2 geometry adopted, PLA body printed, gait trained in simulation, first built joint measured on the bench | Report approved by advisor |
| End Jan 2027 | Rolling testbed (hoverboard base) runs voice to LLM to memory to arm on a bench; remaining seven joints ordered | Video |
| Mid Feb 2027 | Identity and memory end to end on the testbed; Round II; seed-money application for the second phase | Live demo |
| Mid Mar 2027 | Quadruped walks on eight driven joints, on a tether, with the arm mounted; Round III | Live demo |
| Mid Apr 2027 | Three use cases pass five consecutive runs; poster, pitch video, final report | Test log |
| Late Apr 2027 | Capstone Expo | Live demo |

Expo demo, live: greet a recognized person; fetch and hand over a known object the preferred way; learn a correction and apply it; dock (only if the second phase is funded).

## 6. Work plan

| Workstream | Owner | Deliverable |
|---|---|---|
| Legs and gait | Member 1 | PLA MEVIUS2 legs on joints the team builds (8 in Phase 1, 12 after Phase 2), sim-trained gait, walking by mid-March |
| Arm and hand | Member 2 | SO-101-style servo arm with a fin-ray hand, 80 percent grasp success on five objects |
| Compute, safety, power | Member 3 | Jetson + safety MCU + CAN + tethered power; battery and dock in Phase 2 |
| Perception and identity | Member 4 | OAK-D pipeline, SLAM map, face + voice ID at 95 / 90 percent true-accept |
| Agent, memory, app | shared, to assign | wake word to skill call under 2 s, RAG memory, caregiver app |

The team has four members and five workstreams, so the fifth is shared until an owner is named. Detail by semester in [statement-of-work.md](statement-of-work.md), section 6.

## 7. Budget

Revised 2026-11-29. The team has USD 1,000: USD 300 from the department, USD 200 from the advisor and USD 500 contributed personally by a team member. The complete prototype needs about USD 1,415 in purchased parts, so the build is split in two.

| | Covers | USD |
|---|---|---|
| Phase 1, funded | Eight leg joints built by the team 588; structure 80; control and safety electronics 70; arm 130; shipping and tax 50; contingency 82 | 1,000 |
| Phase 2, seed-money request | Four abduction joints 210; battery and charger 110; dock 15; spare motor and driver 80 | 415 |
| Owned or on loan, no cash | OAK-D Lite 149; microphone and speaker 25; Jetson Orin Nano Super with SSD, on a loan request, 275 | 449 |

The joints are built because buying them does not fit: twelve RobStride03 are about USD 2,690 before shipping, twelve built joints about USD 800. Printing the structure in PLA replaces the USD 6,150 of metal in the original MEVIUS2. Department money is spent through the department order system from approved vendors and is never reimbursed, so the motors, which come from overseas sellers, are paid for personally. The second phase is requested as department seed money by the third week of February; if it is not funded, the Expo robot is the first-phase robot, walking on a tether with the abduction joints locked and with the arm, recognition and memory working. Itemized budget and narrative: [assignments/project-cost/](assignments/project-cost/project-cost.html); summary tables in requirements.md, section 4.5.

## 8. Risks and how we handle them

| Risk | Response |
|---|---|
| Legged control takes longer than planned | Start from MEVIUS2's released URDF, controller and walking policy; gait trained in Isaac Lab on Amarel from month 1 and checked in MuJoCo; rolling testbed carries the voice, memory and arm demo; wheel-leg fallback decided by March 15 |
| The built joint falls short of its torque | Build and measure one complete joint in December before ordering the other seven; a higher printed gear ratio at the knee costs print time, not money; in simulation the gait still walks with every joint capped at 15 N·m |
| The second phase is not funded | The first phase is a complete demonstration on a tether; the seed-money application carries the measured results of the first joints |
| PLA structure flexes or cracks | Stiffness-driven sizing (5 mm walls, plates printed flat at 100 percent fill), indoor use only; thicker calf plates or carbon-fibre nylon for any link that flexes in testing |
| Compute cost | Borrow a Jetson before buying one; detection on the OAK-D frees Jetson memory; 3B model locally |
| Wrong identity leaks another user's memories | Fusion thresholds, guest by default, audience tag on every memory |
| Biometric privacy | On-device only, opt-in enrollment, "forget me", no cloud biometrics |

## 9. Standards and constraints to be addressed

ROS 2 on Ubuntu (POSIX, open source); CAN 2.0B (ISO 11898); IEEE 802.11 and 3GPP 5G NR through FCC-certified modules; battery BMS to UL 2271 / IEC 62133 intent; collaborative-robot force limits guided by ISO/TS 15066; biometric privacy (Illinois BIPA as reference); 18 kg target and 20 kg ceiling (revised 2026-11-29); USD 1,000 budget, about USD 1,415 for the complete prototype (revised 2026-11-29).

## 10. Success criteria

The project succeeds if, at Expo, the robot completes the live demo tasks in section 5 (docking only if the second phase is funded) without a remote control, on five consecutive attempts during rehearsal, and if the measured identity accuracy, grasp success and response latency meet the targets in requirements.md section 3.
