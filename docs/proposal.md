# V-AID Project Proposal

**V-AID: a legged robot dog with an arm and a personal memory**
Rutgers ECE Senior Capstone Design, 14:332:449 / 448, 2026 to 2027
Team S27-__ | Members: [names] | Advisor(s): [names] | Date: 2026-11-03

## Abstract (for the conceptual design report, under 250 words)

V-AID is a 20 kg quadruped robot with a 5-degree-of-freedom arm that fetches, carries and finds household objects for the people it knows. It identifies enrolled users by face and voice, keeps a per-person memory of preferences, object names and locations, and uses that memory to interpret spoken requests without a remote control or any programming by the user. Request understanding is constrained to a fixed menu of tested skills, with a small model on a Raspberry Pi 5 on the robot and a larger planner on a home edge node; balance, braking, force limits and the emergency stop run on a separate safety microcontroller that can veto any command. Wi-Fi links the robot to the edge node and a caregiver check-in app. The team will build the platform from do-it-yourself quasi-direct-drive leg joints, an open-source servo arm, 3D-printed structure, an OAK-D Lite depth camera, and open-source software (ROS 2, Whisper, InsightFace, SpeechBrain, a 3B-parameter open-weight language model with retrieval-augmented memory). The target bill of materials is USD 1,000 to 2,000. By the Spring 2027 Capstone Expo the prototype will demonstrate live: recognizing a person and greeting them by name; taking a spoken fetch request, confirming it, retrieving the object from its remembered location and handing it over the way that person prefers; learning a correction and applying it on the next request; and docking to charge.

## 1. The problem

Older adults and people with limited mobility want help with small physical tasks at home: picking up a dropped phone, carrying bags, finding keys. Service dogs do this but cost USD 20k to 50k and have multi-year waitlists. Consumer robot dogs walk but cannot pick anything up and do not know their owners. Industrial legged manipulators can do the task but cost six figures and are driven from a tablet. No affordable robot combines legs, an arm, and memory of its users.

## 2. What we will build

A robot that:

1. **Walks** indoors on flat floors at 0.5 m/s, crouches for floor pick-ups, and docks itself.
2. **Manipulates** with a 5-DOF servo arm, 0.3 kg at full reach, and a soft fin-ray hand (a quick-change wrist with two more hands is a stretch goal).
3. **Knows who is asking.** Face recognition (ArcFace) and speaker recognition (ECAPA-TDNN) are fused into one identity with a confidence. People are enrolled only by the owner, with a relationship (owner, family, caregiver, guest) that sets permissions. Unknown people are guests.
4. **Remembers.** Every task writes structured memories (preferences, corrections, object locations) tagged with who they are about and who may hear them. Before each request, the relevant memories for that speaker are retrieved and placed in the language model's context (retrieval-augmented generation). Nothing is retrained; learning is instant and deletable.
5. **Stays safe.** The language model can only choose from a fixed skill menu (go_to, find, pick, place, hand_over, follow, watch, dock, answer). A separate microcontroller owns gait, arm control, force limits, geofence and the E-stop, and stops the robot if the main computer's heartbeat is lost.
6. **Connects.** Wi-Fi at home to an edge node for planning and to a caregiver app; Verizon 5G only if sponsored. Biometric data never leaves the robot.

## 3. How it is different

| | Unitree Go2 | Spot + Arm | Sony aibo | V-AID |
|---|---|---|---|---|
| Walks | yes | yes | yes | yes |
| Picks up and hands over | no | yes | no | yes |
| Recognizes users | no | no | yes | yes, face + voice |
| Remembers preferences and object places | no | no | limited | yes, per person |
| Takes spoken requests, no app | no | no | partly | yes |
| Price | USD 1.6k | six figures | USD 2.9k | USD 1–2k BOM |

## 4. System design

Figures: [system block diagram](diagrams/fig1-system-block.svg), [electrical and bus diagram](diagrams/fig2-electrical-power.svg), [spoken-request data flow](diagrams/fig3-voice-request-pipeline.svg), [fetch flowchart](diagrams/fig4-fetch-flowchart.svg); all seven are indexed in [block-diagrams.md](block-diagrams.md).

```
Home edge node / cloud   laptop LLM planner (Ollama), caregiver app, vision-language search
        | Wi-Fi (5G if sponsored)
On-robot computer         Raspberry Pi 5 8 GB (Jetson if loaned): wake word, Whisper ASR, small LLM fallback
                          + skill menu, face + speaker ID, memory (SQLite + vector index), SLAM, ROS 2;
                          object and face detection run on the OAK-D's own chip
        | CAN / UART heartbeat
Safety + real-time MCU    gait and arm controllers, E-stop, speed and force limits, geofence
        | CAN
Actuators and sensors     12 DIY QDD leg joints, 6 arm servos, OAK-D Lite, mic array, IMU, ToF, bumpers, BMS
```

Compute choice (Raspberry Pi 5 vs Jetson Orin Nano vs M1 Mac mini) is argued in [compute-host-selection.md](compute-host-selection.md): the Jetson wins technically, but the USD 1–2k budget makes a Raspberry Pi 5 plus a laptop edge node the baseline, with a Jetson fitted only if loaned or sponsored; a Mac mini only makes sense as a home server. Memory and identity design is in [memory-and-user-recognition.md](memory-and-user-recognition.md). Actuator sourcing, including why hoverboard motors fit the rolling testbed but not the legs, is in [actuator-sourcing.md](actuator-sourcing.md). Full numbered requirements are in [requirements.md](requirements.md).

## 5. Deliverables and milestones

| When | Milestone | Evidence |
|---|---|---|
| Dec 2026 | Conceptual design report, Round I presentation, actuator and compute decisions, single-leg rig measured | Report approved by advisor |
| End Jan 2027 | Rolling testbed (hoverboard base) runs voice to LLM to memory to arm on a bench | Video |
| Mid Feb 2027 | Identity and memory end to end on the testbed; Round II | Live demo |
| Mid Mar 2027 | Quadruped walks with arm mounted; Round III | Live demo |
| Mid Apr 2027 | Three use cases pass five consecutive runs; poster, pitch video, final report | Test log |
| Late Apr 2027 | Capstone Expo | Live demo |

Expo demo, live: greet a recognized person; fetch and hand over a known object the preferred way; learn a correction and apply it; dock.

## 6. Work plan

| Workstream | Owner | Deliverable |
|---|---|---|
| Legs and gait | Member 1 | 12 actuators, sim-trained gait, walking by mid-March |
| Arm and hand | Member 2 | SO-101-style servo arm with a fin-ray hand, 80 percent grasp success on five objects |
| Compute, safety, power | Member 3 | Pi 5 + edge node + safety MCU + CAN + battery and dock |
| Perception and identity | Member 4 | OAK-D pipeline, SLAM map, face + voice ID at 95 / 90 percent true-accept |
| Agent, memory, app | Member 5 | wake word to skill call under 2 s, RAG memory, caregiver app |

Detail by semester in [statement-of-work.md](statement-of-work.md), section 6.

## 7. Budget

Target USD 1,000 to 2,000 delivered. Baseline parts about USD 1,655 to 1,775, about USD 1,820 to 1,950 delivered; lean option with hoverboard abduction joints about USD 1,420 to 1,560 (itemized in requirements.md, section 4.5). Twelve leg joints are about USD 1,080 of that. Already owned or loanable: OAK-D Lite, Raspberry Pi 5, hoverboard, team laptop as edge node. Department funds USD 300; the seed-money grant (apply by the third week of February) covers the rest. Sponsor asks, not budgeted: NVIDIA (Jetson), Verizon (5G). All purchases go through the department order form.

## 8. Risks and how we handle them

| Risk | Response |
|---|---|
| Legged control takes longer than planned | Gait trained in simulation from month 1; rolling testbed carries the voice, memory and arm demo; wheel-leg fallback decided by March 15 |
| Actuator cost and mass | DIY quasi-direct-drive joints at about USD 90 each, about USD 1,080 for twelve; the single-leg rig in Fall verifies torque before the rest are built; hoverboard abduction joints are the lean option |
| Compute on a USD 1–2k budget | Detection on the OAK-D, planner on a laptop edge node, small local fallback model; Jetson if loaned |
| Wrong identity leaks another user's memories | Fusion thresholds, guest by default, audience tag on every memory |
| Biometric privacy | On-device only, opt-in enrollment, "forget me", no cloud biometrics |

## 9. Standards and constraints to be addressed

ROS 2 on Ubuntu (POSIX, open source); CAN FD (ISO 11898); IEEE 802.11 and 3GPP 5G NR through FCC-certified modules; battery BMS to UL 2271 / IEC 62133 intent; collaborative-robot force limits guided by ISO/TS 15066; biometric privacy (Illinois BIPA as reference); 15 kg target and 20 kg ceiling; USD 1–2k BOM.

## 10. Success criteria

The project succeeds if, at Expo, the robot completes the four live demo tasks in section 5 without a remote control, on five consecutive attempts during rehearsal, and if the measured identity accuracy, grasp success and response latency meet the targets in requirements.md section 3.
