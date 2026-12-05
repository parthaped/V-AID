# CHASE Statement of Work (SOW)

Format follows the ECE Capstone Handbook, section 2, "Framing your project scope of work": team project number, title, members, advisor; background; proposed solution and why it differs from existing solutions; tentative work plan. Submit through the "Project SOW Submission" assignment on Canvas (worth 20 percent of the 449 grade). The version for submission, on the department's template, is kept in [assignments/sow/](assignments/sow/); this file is the longer working version.

| Field | Value |
|---|---|
| Team project number | SP27-26 |
| Project title | CHASE: a legged robot dog with an arm and a personal memory. The name lists the five subsystems the robot is built from: Compliant actuation (the leg joints the team builds), Human identification (face and voice), Articulated manipulation (the arm), Semantic memory (what it retains about each person) and Edge inference (speech, vision and language models on the computer it carries) |
| Team members | Partha Pediredla (point of contact), Shiv Patel, Ved Patel, Tirth Patel |
| Advisor(s) | Prof. Zhao Zhang, Rutgers ECE |
| Industry contact (target) | Verizon (5G connectivity and edge compute sponsorship) |
| Date | 2026-11-03, revised 2026-11-12 (MEVIUS2-based design) and 2026-11-29 (named CHASE; USD 1,000 budget; joints built by the team) |

**Design change 2026-12-04.** The robot is now the capstan-drive dog described in the repository's [README](../README.md) and [cad/README.md](../cad/README.md): its own body with all twelve motors inside, rope-drive joints (a hand-rewound TYI 5008 motor, 1 mm low-creep Dyneema rope, 21:1 at hip and knee and 12:1 at abduction, one MKS XDrive Mini driver a joint), all four knees pointing back, 17.1 kg with the arm, 1.04 m long. It replaces the printed-gearbox joints on a MEVIUS2 frame that the text below was written for. The purpose, the capabilities, the compute, identity, memory and safety design and the schedule stand; where the text below describes the frame, the leg joints, their cost or the gait's starting point, the README and the Round I deck are current. Open against this document: PR-2 asks a footprint of 0.90 m and the dog is 1.04 m long; PR-3's knee continuous torque of 10 N·m is met by an estimated 9. At December prices Phase 1 costs USD 1,188 against USD 1,000 in hand and Phase 2 about USD 486.

## 1. Background

Roughly one in three US adults aged 50 to 80 do not own a pet, citing cost, allergies and health. Among older adults surveyed about home robots, fetching items from the floor or another room, carrying things, and finding lost objects rank highest; personal care ranks lowest. Trained service dogs meet the fetch-and-carry need but cost USD 20k to 50k and have multi-year waitlists. Consumer robot dogs walk but cannot pick anything up and do not remember their owners. Industrial legged manipulators can do the task but are driven by a tablet and cost six figures.

Two technologies have matured enough for a student team to close part of this gap: open-weight language models that run on a 25 W embedded GPU, and robot memory systems that let a robot answer "where" and "when" questions from its own history. Nobody has yet combined them on an affordable legged platform with an arm.

## 2. Proposed solution

CHASE is a quadruped robot of about 18 kg with a 5-degree-of-freedom servo arm and a soft fin-ray hand, an OAK-D Lite depth camera, a microphone array, and an NVIDIA Jetson Orin Nano Super as the on-robot computer. A separate safety microcontroller owns balance, braking, force limits and the E-stop. The mechanical platform (decided 2026-11-12) is the open-source MEVIUS2 quadruped from JSK Lab, University of Tokyo (MIT licence): its geometry and parallel-rod knees, with the metal parts printed in PLA and the body adapted to the project's electronics and arm. Its twelve RobStride03 actuators are replaced (2026-11-29) by joints the team builds from hobby brushless motors, printed planetary gearboxes and open-source motor drivers.

What makes it different:

1. **It knows who is asking.** Face and speaker recognition identify enrolled people and their relationship to the owner (owner, family, caregiver, guest). Permissions and memories follow the person, not the command.
2. **It remembers.** A per-person memory (preferences, names for objects, where things usually are, how hand-overs went) is retrieved with retrieval-augmented generation before every task and updated after it. Telling it once ("hand me things handle first") is enough.
3. **Smart in the cloud, safe on the robot.** Request understanding runs on the robot against a fixed menu of tested skills; an optional larger model on a home edge node can plan harder requests; nothing off the robot can move a motor.
4. **Built from open source, on USD 1,000.** The MEVIUS2 design with its released CAD, URDF, controller and walking policy, printed in PLA; leg joints built by the team for about USD 74 each against USD 224 bought; an open-source servo arm; owned and loaned parts. The complete prototype needs about USD 1,415 in purchased parts (revised 2026-11-29): USD 1,000 is funded and USD 415 is a seed-money request.

Three body concepts were studied in October (A Scout, B Hunter, C Pack) and concept B "Hunter" was the reference build until 2026-11-12. The build now follows MEVIUS2: about 0.88 x 0.41 x 0.57 m standing with the front boom, 0.30 m thigh and calf, about 18 kg in PLA with the built joints (22.9 kg as the authors built it in aluminium with RobStride03 actuators), 20 kg ceiling.

## 3. Objectives and success criteria

By the Spring 2027 Capstone Expo the prototype shall, live and without a remote control:

1. Recognize an enrolled person by face and voice and greet them by name.
2. Take a spoken request ("bring me the 10 mm wrench") from that person, confirm it aloud, trot to the object's remembered location, pick it up, and hand it over the way that person prefers.
3. Learn a correction ("I keep the remote on the couch now") and apply it next time.
4. Return to its dock and charge. This one needs the battery and dock of the second phase (section 7).

Measured targets are in [requirements.md](requirements.md) section 3 (identification accuracy, grasp success, latency, mass, endurance).

## 4. Scope

**In scope:** indoor flat-floor locomotion (on a tether with the abduction joints locked until the second phase is funded); one servo arm with a soft hand; six demonstrated use cases (phone pick-up for a wheelchair user, carry while walking, find keys, greet, remote check-in, dock), three of which run live at Expo; on-device identity and memory; safety MCU; caregiver check-in over Wi-Fi (5G only if sponsored).

**Out of scope:** stairs and outdoors; payload above 1 kg; medical functions; unsupervised operation around children or pets; learning new motor skills from demonstration (stretch).

## 5. Deliverables (department schedule, confirm dates on Canvas)

| Deliverable | Course | Target date |
|---|---|---|
| Team and advisor information submission | 449 | Nov 2026 |
| This SOW | 449 | Nov 30, 2026 |
| Round I presentation (7 min + 3 min Q&A, peer graded) | 449 | Dec 2026 |
| Conceptual design report (IEEE format, 3 to 6 pages) | 449 | Dec 2026, final by end of Feb 2027 |
| Bill of materials and budget approval, seed-money application | 448 | by 3rd week of Feb 2027 |
| Round II presentation (progress, 10 min + 2 min) | 448 | Feb 2027 |
| Updated conceptual design report | 448 | after Round II |
| Round III presentation with demo | 448 | Mar 2027 |
| Elevator pitch video (under 5 min), poster draft (44 x 34 in, PDF) | 448 | Apr 2027 |
| Final poster, Project at a Glance abstract, final report, Expo demo | 448 | late Apr 2027 |
| Capstone team evaluation form, exit survey | 448 | end of Apr 2027 |

## 6. Work plan and task allocation

Five workstreams and four members: each member owns one and backs up another, and workstream E is shared until an owner is named. Replace the role placeholders with names.

| Workstream | Owner | Backup | Fall 2026 (449) | Spring 2027 (448) |
|---|---|---|---|---|
| A. Legs and gait | Member 1 | Member 2 | Actuator trade study, MEVIUS2 geometry adopted, PLA parts printed and fit-checked, gait trained in Isaac Lab on Amarel from the MEVIUS2 policy, first built joint measured on the bench | Eight joints built, four legs assembled, standing by early Mar, trotting on a tether by mid Mar; abduction joints and dock maneuver if the second phase is funded |
| B. Arm and hand | Member 2 | Member 1 | Arm kinematics, SO-101-style servo arm assembled, fin-ray hand printed | Bench grasp tests Jan to Feb, mounted on robot Mar, hand-over tuning; tool changer only if ahead of schedule |
| C. Compute, safety and power | Member 3 | to assign | Compute selection, safety MCU design, CAN bus, tethered power and E-stop loop, order long-lead parts | Rolling testbed Jan, safety tests, power integration; battery and dock electronics in the second phase |
| D. Perception and identity | Member 4 | Member 3 | OAK-D on-camera detection, face and speaker enrollment prototype on the Jetson | SLAM map of demo room, identity fusion tuning, accuracy tests |
| E. Agent, memory and app | shared, to assign | Member 4 | Wake word + ASR + local LLM on the Jetson, memory schema, RAG prototype | Skill executor on ROS 2, learning from corrections, caregiver app over Wi-Fi |
| Shared | POC | all | SOW, report, Round I slides, sponsor asks | Rounds II and III, poster, video, final report |

Milestones: M1 rolling testbed does voice-to-fetch with the arm on a bench (end of Jan). M2 identity and memory end to end on the testbed (mid Feb, Round II). M3 quadruped walks on eight driven joints, on a tether, with arm mounted (mid Mar, Round III). M4 three live use cases pass five consecutive runs (mid Apr). M5 Expo.

## 7. Resources and budget

- Money in hand: USD 1,000. Department USD 300 (handbook 5.2), advisor USD 200, personal contribution USD 500. Department money is spent through the department order system from approved vendors with advisor approval and is never reimbursed to students, so parts from other sellers are paid for personally.
- Phase 1, USD 1,000, funded: eight leg joints built by the team (USD 588), structure (USD 80), control and safety electronics (USD 70), arm (USD 130), shipping and tax (USD 50), contingency (USD 82). The robot walks on a tether with the abduction joints locked.
- Phase 2, USD 415, seed-money application by the third week of February: four abduction joints (USD 210), battery and charger (USD 110), dock (USD 15), spare motor and driver (USD 80). If it is not funded, the Expo robot is the Phase 1 robot.
- Owned or on loan, about USD 449: OAK-D Lite, microphone and speaker, and a Jetson Orin Nano Super with an SSD on a loan request (a department Raspberry Pi plus a team laptop is the fallback). EE 109 lab access and safety training in January.
- Itemized budget and narrative: [assignments/project-cost/](assignments/project-cost/project-cost.html); summary tables in requirements.md section 4.5. The RobStride03 estimate of 2026-11-12 (about USD 4,140 to 4,440) is superseded.
- Sponsorship asks (Fall): Verizon (5G module, data plan, edge compute), NVIDIA education program (Jetson), Luxonis (OAK-D educational discount), local makerspaces (used hoverboards and e-skate motors for salvage).
- Mass-production estimate for the final report: under USD 2,500 at 1,000 units given volume actuator pricing and injection-molded structure.

## 8. Constraints, standards and regulatory items to address in the report

Mass 18 kg target, 20 kg ceiling (revised 2026-11-29); budget USD 1,000, complete prototype about USD 1,415 (revised 2026-11-29); Ubuntu and ROS 2 (POSIX, open source); CAN 2.0B / CAN FD (ISO 11898); IEEE 802.11 and 3GPP 5G NR through certified modules (FCC Part 15); Bluetooth for the app (IEEE 802.15.1); battery UL 2271 / IEC 62133 intent; collaborative-robot force limits guided by ISO/TS 15066; biometric privacy (Illinois BIPA as the strictest US reference, on-device processing, opt-in); accessibility framing per WCAG for the app.

## 9. Risks

Top risks and mitigations are tracked in [requirements.md](requirements.md) section 4.4: legged control schedule, the built joint's torque, an unfunded second phase, price changes, tethered power, compute cost, misidentification and biometric privacy.

## 10. Advisor agreement

Advisor review of this SOW: ______________________ Date: __________
