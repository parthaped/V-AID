# V-AID Statement of Work (SOW)

Format follows the ECE Capstone Handbook, section 2, "Framing your project scope of work": team project number, title, members, advisor; background; proposed solution and why it differs from existing solutions; tentative work plan. Submit through the "Project SOW Submission" assignment on Canvas (worth 20 percent of the 449 grade).

| Field | Value |
|---|---|
| Team project number | S27-__ |
| Project title | V-AID: a legged robot dog with an arm and a personal memory |
| Team members | [Member 1, point of contact], [Member 2], [Member 3], [Member 4], [Member 5] |
| Advisor(s) | [Advisor name], [Co-advisor name] |
| Industry contact (target) | Verizon (5G connectivity and edge compute sponsorship) |
| Date | 2026-11-03 |

## 1. Background

Roughly one in three US adults aged 50 to 80 do not own a pet, citing cost, allergies and health. Among older adults surveyed about home robots, fetching items from the floor or another room, carrying things, and finding lost objects rank highest; personal care ranks lowest. Trained service dogs meet the fetch-and-carry need but cost USD 20k to 50k and have multi-year waitlists. Consumer robot dogs walk but cannot pick anything up and do not remember their owners. Industrial legged manipulators can do the task but are driven by a tablet and cost six figures.

Two technologies have matured enough for a student team to close part of this gap: open-weight language models that run on a 25 W embedded GPU, and robot memory systems that let a robot answer "where" and "when" questions from its own history. Nobody has yet combined them on an affordable legged platform with an arm.

## 2. Proposed solution

V-AID is a quadruped robot of about 13 kg with a 5-degree-of-freedom servo arm and a soft fin-ray hand, an OAK-D Lite depth camera on a pan/tilt head, a microphone array, and a Raspberry Pi 5 as the on-robot computer (a Jetson Orin Nano Super if loaned or sponsored), with a larger language model on a home edge node. A separate safety microcontroller owns balance, braking, force limits and the E-stop.

What makes it different:

1. **It knows who is asking.** Face and speaker recognition identify enrolled people and their relationship to the owner (owner, family, caregiver, guest). Permissions and memories follow the person, not the command.
2. **It remembers.** A per-person memory (preferences, names for objects, where things usually are, how hand-overs went) is retrieved with retrieval-augmented generation before every task and updated after it. Telling it once ("hand me things handle first") is enough.
3. **Smart off the robot, safe on the robot.** Request understanding is limited to a fixed menu of tested skills; a larger model on a home edge node plans harder requests; nothing off the robot can move a motor.
4. **Built to a student price.** Target BOM USD 1,000 to 2,000, using do-it-yourself quasi-direct-drive leg joints, an open-source servo arm, owned and loaned parts, and 3D-printed shells.

Three body concepts were studied (A Scout, B Hunter, C Pack). Concept B "Hunter" is the reference build: light gray shell, OAK-D on a pan/tilt head, about 0.59 x 0.39 x 0.45 m, about 13 kg, 15 kg target with payload.

## 3. Objectives and success criteria

By the Spring 2027 Capstone Expo the prototype shall, live and without a remote control:

1. Recognize an enrolled person by face and voice and greet them by name.
2. Take a spoken request ("bring me the 10 mm wrench") from that person, confirm it aloud, trot to the object's remembered location, pick it up, and hand it over the way that person prefers.
3. Learn a correction ("I keep the remote on the couch now") and apply it next time.
4. Return to its dock and charge.

Measured targets are in [requirements.md](requirements.md) section 3 (identification accuracy, grasp success, latency, mass, endurance).

## 4. Scope

**In scope:** indoor flat-floor locomotion; one servo arm with a soft hand; six demonstrated use cases (phone pick-up for a wheelchair user, carry while walking, find keys, greet, remote check-in, dock), three of which run live at Expo; on-device identity and memory; safety MCU; caregiver check-in over Wi-Fi (5G only if sponsored).

**Out of scope:** stairs and outdoors; payload above 1 kg; medical functions; unsupervised operation around children or pets; learning new motor skills from demonstration (stretch).

## 5. Deliverables (department schedule, confirm dates on Canvas)

| Deliverable | Course | Target date |
|---|---|---|
| Team and advisor information submission | 449 | Nov 2026 |
| This SOW | 449 | Dec 2026 |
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

Five workstreams; each member owns one and backs up another. Replace the role placeholders with names.

| Workstream | Owner | Backup | Fall 2026 (449) | Spring 2027 (448) |
|---|---|---|---|---|
| A. Legs and gait | Member 1 | Member 2 | Actuator trade study, single-actuator build and test, sim environment and gait training started | Four legs built, standing by early Mar, trotting by mid Mar, dock maneuver |
| B. Arm and hand | Member 2 | Member 1 | Arm kinematics, SO-101-style servo arm assembled, fin-ray hand printed | Bench grasp tests Jan to Feb, mounted on robot Mar, hand-over tuning; tool changer only if ahead of schedule |
| C. Compute, safety and power | Member 3 | Member 5 | Compute selection, safety MCU design, CAN bus, battery and BMS spec, order long-lead parts | Rolling testbed Jan, safety tests, power integration, dock electronics |
| D. Perception and identity | Member 4 | Member 3 | OAK-D on-camera detection, face and speaker enrollment prototype on the Pi 5 | SLAM map of demo room, identity fusion tuning, accuracy tests |
| E. Agent, memory and app | Member 5 | Member 4 | Wake word + ASR on the Pi 5, planner on a laptop edge node, memory schema, RAG prototype | Skill executor on ROS 2, learning from corrections, caregiver app over Wi-Fi |
| Shared | POC | all | SOW, report, Round I slides, sponsor asks | Rounds II and III, poster, video, final report |

Milestones: M1 rolling testbed does voice-to-fetch with the arm on a bench (end of Jan). M2 identity and memory end to end on the testbed (mid Feb, Round II). M3 quadruped walks with arm mounted (mid Mar, Round III). M4 three live use cases pass five consecutive runs (mid Apr). M5 Expo.

## 7. Resources and budget

- Department budget USD 300 (handbook 5.2); seed-money grant application by the third week of February; department loan of a Jetson or Raspberry Pi if available; EE 109 lab access and safety training in January.
- Sponsorship asks (Fall): Verizon (5G module, data plan, edge compute), NVIDIA education program (Jetson), Luxonis (OAK-D educational discount), local makerspaces (used hoverboards and e-skate motors for salvage).
- Prototype BOM USD 1,000 to 2,000 delivered: baseline about USD 1,850, lean about USD 1,500 (requirements.md section 4.5). Mass-production estimate for the final report: under USD 1,200 at 1,000 units given injection-molded shells and volume motor pricing.

## 8. Constraints, standards and regulatory items to address in the report

Mass 15 kg target, 20 kg ceiling; BOM USD 1–2k; Ubuntu and ROS 2 (POSIX, open source); CAN 2.0B / CAN FD (ISO 11898); IEEE 802.11 and 3GPP 5G NR through certified modules (FCC Part 15); Bluetooth for the app (IEEE 802.15.1); battery UL 2271 / IEC 62133 intent; collaborative-robot force limits guided by ISO/TS 15066; biometric privacy (Illinois BIPA as the strictest US reference, on-device processing, opt-in); accessibility framing per WCAG for the app.

## 9. Risks

Top risks and mitigations are tracked in [requirements.md](requirements.md) section 4.4: legged control schedule, actuator cost and mass, compute on a USD 1-2k budget, misidentification, biometric privacy, and the USD 300 budget.

## 10. Advisor agreement

Advisor review of this SOW: ______________________ Date: __________
