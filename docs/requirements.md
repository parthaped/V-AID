# CHASE Requirements Specification

**Project:** CHASE, a legged robot dog with an arm and a memory. The name lists the five subsystems the robot is built from: Compliant actuation (the leg joints the team builds), Human identification (face and voice), Articulated manipulation (the arm), Semantic memory (what it retains about each person) and Edge inference (speech, vision and language models on the computer it carries). It replaced the working name V-AID on 2026-11-29.
**Course:** Rutgers ECE Senior Capstone Design, 14:332:449 (Fall 2026) and 14:332:448 (Spring 2027)
**Team:** SP27-26. Partha Pediredla (point of contact), Shiv Patel, Ved Patel, Tirth Patel. Advisor: Prof. Zhao Zhang.
**Document status:** Draft 0.7, 2026-11-29. On-robot compute is a Jetson Orin Nano Super (decided 2026-11-06, a Raspberry Pi 5 is too slow). Source of truth for *what* CHASE must do; the vision board summarizes it.

**Design change 2026-12-04.** The robot is now the capstan-drive dog described in the repository's [README](../README.md) and [cad/README.md](../cad/README.md): its own body with all twelve motors inside, rope-drive joints (a hand-rewound TYI 5008 motor, 1 mm low-creep Dyneema rope, 21:1 at hip and knee and 12:1 at abduction, one MKS XDrive Mini driver a joint), all four knees pointing back, 17.1 kg with the arm, 1.04 m long. It replaces the printed-gearbox joints on a MEVIUS2 frame that the text below was written for. The purpose, the capabilities, the compute, identity, memory and safety design and the schedule stand; where the text below describes the frame, the leg joints, their cost or the gait's starting point, the README and the Round I deck are current. Open against this document: PR-2 asks a footprint of 0.90 m and the dog is 1.04 m long; PR-3's knee continuous torque of 10 N·m is met by an estimated 9. At December prices Phase 1 costs USD 1,188 against USD 1,000 in hand and Phase 2 about USD 486.

**Design change 2026-11-29.** Two things changed. The project is named CHASE. And the budget is fixed at USD 1,000 (USD 300 department allocation, USD 200 from the advisor, USD 500 personal contribution), so the twelve RobStride03 actuators of the 2026-11-12 plan, about USD 2,700 on their own, are replaced by joints the team builds: a hobby brushless outrunner, a printed planetary gearbox, a magnetic encoder and one channel of a two-channel driver board, about USD 74 per joint. MEVIUS2's geometry, its parallel-rod knees and the PLA structure stay. USD 1,000 pays for Phase 1: eight driven joints (hip pitch and knee on four legs), the arm, the structure and the electronics, with the four abduction joints locked at neutral and power from a bench supply on a tether. Phase 2 (USD 415, a seed-money request due the third week of February) adds the four abduction joints, the battery, the dock and spares. Consequences are recorded below with this date: mass (C-1, PR-1), joint torque (PR-3), endurance (PR-4), interfaces (IR-2), cost (C-2, section 4.5), schedule (4.1, 4.6). The itemized budget with its narrative is in [assignments/project-cost/](assignments/project-cost/project-cost.html).

**Design change 2026-11-12 (actuator and cost parts superseded 2026-11-29).** The mechanical design follows MEVIUS2 (JSK Lab, University of Tokyo, MIT licence): its geometry and its parallel-rod knee, with the welded and machined metal parts re-made in PLA and the body adapted to the project's electronics and arm. That revision also adopted MEVIUS2's twelve RobStride03 actuators at about USD 4,100 to 4,400 delivered for the robot; the actuator choice and that estimate no longer hold. The "Hunter" body and the hoverboard abduction option of the 2026-11-04 plan remain superseded; its do-it-yourself joint is the plan again.

This document follows the four-part structure the department asks for in the conceptual design report (Recognize the need, Define the scope, Preliminary design, Plan the project) so it can be condensed straight into the 3 to 6 page IEEE-format report. Companion documents: [statement-of-work.md](statement-of-work.md), [compute-host-selection.md](compute-host-selection.md), [memory-and-user-recognition.md](memory-and-user-recognition.md), [actuator-sourcing.md](actuator-sourcing.md), [references.md](references.md).

---

## 1. Recognize the need

### 1.1 Problem

People who want everyday physical help at home (fetching a dropped phone, carrying bags, finding keys, checking on the house) have two options today: a service animal, which costs USD 20k to 50k to train and has one-to-three-year waitlists, or a commercial robot. Consumer robot dogs (Unitree Go2, Sony aibo) can walk and charm but cannot pick anything up and do not remember who you are or how you like things done. Industrial platforms (Boston Dynamics Spot with arm) can manipulate but cost six figures and are driven by a tablet.

The gap CHASE targets is a robot that is **capable enough to fetch and carry**, **cheap enough for a household**, and **personal enough that nobody has to program it**: it learns the people it serves by face and voice, remembers their names for things and their preferences, and adjusts its behavior to who is asking.

### 1.2 State of the art (summary; citations in [references.md](references.md))

| System | Legs | Arm | Learns the user | Price class |
|---|---|---|---|---|
| Unitree Go2 / A2 | yes | optional on A2, none on Go2 | no | USD 1.6k to 100k |
| Boston Dynamics Spot + Arm | yes | yes | no | six figures |
| Sony aibo | yes (toy scale) | no | recognizes faces, no tasks | USD 2.9k + cloud fee |
| Service dog | yes | mouth | yes | USD 20k to 50k, waitlist |
| **CHASE (target)** | **yes** | **yes, soft hand (3 swappable hands stretch)** | **yes, face + voice + memory** | **about USD 1.4k in parts, USD 1.0k of it funded (revised 2026-11-29)** |

Enabling trends: open-source quadruped platforms with released CAD, URDF and trained gaits (MEVIUS2, the base of this design), open-source quadruped controllers trained in simulation, small open-weight language models that run on a 25 W embedded GPU, robot memory research (NVIDIA ReMEmbR and similar long-horizon memory agents), and cheap stereo depth cameras (OAK-D Lite).

### 1.3 Comparable Rutgers ECE capstone projects

From the 2023 to 2025 ECE Capstone "Project at a Glance" lists and award pages (useful for scoping and for the Round I background slide):

- S25-36 PetPal: Intelligent Robotic Caretaker for Pets (7th place, 2025), advisor Kristin Dana. Closest in spirit: a home robot that acts for a user.
- S24-06 AI-Based Campus Patrol Robot: Raspberry Pi + Arduino robot car using GPT-4 and OpenCV crowd density.
- S24-14 AgriSense NPK: autonomous ground robot with computer vision mapping, advisors Dana and Haghani.
- S24-15 IoT Mobile Application for Alzheimer's Disease Caregivers: includes facial recognition and caregiver workflows.
- S24-40 Visage: home security with biometric (face) authentication on embedded hardware.
- S23-34 HouseholdAI: gesture control and facial-recognition security for a smart home.
- S23-21 Affordable Virtual Reality Robot Avatars: low-cost teleoperated robot platform.
- S24-07 RINSIGHT and S24-24 Accessible Video Game Controller: assistive-technology projects that placed well, showing the judges reward accessibility framing.

None of these combined legged mobility, manipulation and personal memory. That combination is CHASE's differentiator and also its main risk (see section 4.4).

### 1.4 Target users

Primary: adults aging in place and people with limited reach or mobility (wheelchair users, people recovering from surgery). Secondary: busy households, and caregivers who want a remote check-in. Tertiary (demo and stretch): workshops and labs where a tool runner is useful.

---

## 2. Define the scope of the project

### 2.1 Goal statement

Build and demonstrate, by the Spring 2027 Capstone Expo, a quadruped on MEVIUS2's geometry (about 18 kg, revised 2026-11-29) with a 5-DOF arm that (a) recognizes enrolled people by face and voice, (b) accepts a spoken request from a recognized person, (c) retrieves relevant memories about that person and the requested object, (d) plans and executes a fetch-and-hand-over in a mapped room, and (e) records what it learned so the next request goes better.

### 2.2 In scope (must have for the Expo demo)

- Legged locomotion on flat indoor floors: stand, trot at 0.5 m/s, turn, crouch, sit, and dock. Phase 1 does this on a tether with the abduction joints locked, turning by differential stride (to be confirmed in simulation with those joints fixed); sidestepping and docking need Phase 2.
- One 5-DOF arm (open-source SO-101 pattern on serial bus servos) with a soft fin-ray hand. The quick-change wrist and the other two hands are stretch goals.
- Perception: OAK-D Lite depth camera on a pan/tilt head, microphone array, IMU, bumpers or time-of-flight sensors.
- Agentic software stack on the robot: wake word, speech-to-text, LLM-based request understanding with a fixed skill menu, text-to-speech.
- Personal memory: multi-user profiles, episodic task log, preference store, retrieval-augmented generation (RAG) for context, learning from corrections.
- Identity: face recognition and speaker recognition with opt-in enrollment, fused into one identity decision, with a relationship-to-owner field (owner, family, caregiver, guest).
- Safety: independent safety microcontroller with E-stop, speed and force limits, geofence, and a dead-man watchdog on the main computer.
- Connectivity: Wi-Fi on the home network for the caregiver app and an optional home edge node (a team laptop) for harder multi-step plans; a Verizon 5G module only if sponsored.
- Six demo use cases from the vision board, of which the Expo demo must show at least three live: fetch a known object, greet and recognize a person, dock and charge. Docking needs the Phase 2 battery and dock; if Phase 2 is not funded the third live case is learning a correction.

### 2.3 Out of scope (explicitly)

- Stairs, outdoor terrain, carrying more than 1 kg in the arm.
- Learning new motor skills from demonstration (stretch goal only).
- Medical or clinical functions, medication handling, fall response.
- Autonomous operation around children or pets without a supervising adult present.
- Replacing a trained service animal. CHASE is help for people who cannot keep a dog, not a legal equivalent.

### 2.4 Design constraints

| ID | Constraint | Source |
|---|---|---|
| C-1 | Standing mass about 18 kg target including payload, 20 kg hard ceiling (changed 2026-11-29 from 21 / 25 kg: twelve built joints at about 0.65 kg each replace twelve 0.88 kg RobStride03, and the battery is smaller). Phase 1, with eight joints and no battery, is about 13 kg | Mass estimate in section 4.5, to be replaced by weighed parts |
| C-2 | Prototype budget USD 1,000 in hand (changed 2026-11-29): USD 300 department, USD 200 advisor, USD 500 personal contribution. The complete prototype needs about USD 1,415 in purchased parts; the USD 415 difference is Phase 2, requested as seed money (see 4.5). Owned and loaned equipment worth about USD 449 is used wherever possible | Team decision 2026-11-29; ECE Capstone Handbook section 5.2 |
| C-3 | Department money is spent only through the department order system (ECE Apps), from approved vendors, with advisor approval; student purchases are not reimbursed. Parts from sellers outside that list, the motors above all, are paid for personally and not claimed | Handbook section 5.2 FAQ; department ordering notice |
| C-4 | Prototype complete for Round III presentation (late March 2027) and Expo (late April 2027) | Handbook section 3 |
| C-5 | Biometric data (face and voice embeddings) stays on the robot; enrollment is opt-in; "forget me" must work | Illinois BIPA and similar biometric privacy laws; social-impact section of the report |
| C-6 | Battery system meets UL 2271 / IEC 62133 intent: BMS with cell balancing, over-current and thermal cutoff | Standards section of the final report |
| C-7 | Radio modules (Wi-Fi, 5G) must be FCC-certified modules used within their grant conditions | FCC Part 15 |
| C-8 | Software under permissive open-source licenses where possible; all figures in reports must be the team's own | Handbook section 4.3 |

---

## 3. Preliminary design: requirements

Requirement IDs: **FR** functional, **PR** performance, **IR** interface, **SR** safety, **NR** non-functional. Priority: **M** must (Expo demo), **S** should (strong preference), **C** could (stretch). Each requirement has a verification method: T test, D demonstration, A analysis, I inspection.

### 3.1 Locomotion and body

| ID | Requirement | Pri | Verify |
|---|---|---|---|
| FR-1 | The robot shall stand up from a lying position and lie down on command. | M | D |
| FR-2 | The robot shall trot on flat hard floor and low carpet at 0.5 m/s and turn in place. | M | T |
| FR-3 | The robot shall crouch to lower the arm base by at least 0.10 m for floor pick-ups. | M | T |
| FR-4 | The robot shall back onto its dock and charge without human help. | M | D |
| PR-1 | Standing mass including battery, arm and payload: 18 kg target, 20 kg ceiling (changed 2026-11-29 from 21 / 25 kg, see C-1). | M | T |
| PR-2 | Footprint (L x W) at or under 0.90 x 0.42 m (changed 2026-11-12 from 0.65 x 0.40 m: MEVIUS2 stands 0.88 m long with its front boom and 0.41 m wide). Doorways are 0.76 m or wider, so the width margin holds; the boom may be shortened later. | M | I |
| PR-3 | Leg joints shall deliver at the output, at 6 rad/s or faster: knee 10 N·m continuous and 25 N·m peak; hip pitch 5 and 15 N·m; abduction 3 and 8 N·m (changed 2026-11-29 for the 18 kg build; basis below the table). The built joint has to prove this on the single-joint rig in December; the knee is the tight one. | M | A, T |
| PR-4 | Battery endurance (Phase 2): 20 minutes of mixed walking and standing, or 1 hour standing-and-talking, per charge. Proposed 2026-11-29 for the 6S 5 Ah pack (about 110 Wh, a third of the 330 Wh pack the earlier 45 minute and 2 hour targets assumed); to confirm from measured joint current. Phase 1 runs from a bench supply on a tether. | S | T |
| PR-5 | Gait shall be trained in simulation (Isaac Lab on Rutgers Amarel, checked in MuJoCo, warm-started from MEVIUS2's published policy) and transferred to hardware with no more than one week of on-robot tuning. Changed 2026-11-29: retrain for the built joints (25 N·m limit, the lighter mass) and, for Phase 1, with the abduction joints fixed. | S | A |

Basis for PR-3 (2026-11-29). The flat-floor gait already trained (`sim/policies/flat_r2_policy.pt`) was replayed in MuJoCo at a commanded 0.5 m/s with every body mass scaled uniformly from MEVIUS2's 22.9 kg to 18 kg, and joint torque was logged from 2 to 10 s (`sim/mujoco/torque_stats.py`):

| Joint | RMS torque | Peak torque | Speed, 99th percentile |
|---|---|---|---|
| Knee | 9.9 N·m | 22.7 N·m | 5.2 rad/s |
| Hip pitch | 4.6 N·m | 13.7 N·m | 4.1 rad/s |
| Abduction | 2.9 N·m | 7.8 N·m | 1.5 rad/s |

At the unscaled 22.9 kg the knee needs 12.4 N·m RMS and 29.2 N·m peak. With every joint capped at 15 N·m the 18 kg robot still covers 4.3 m in 10 s, against 4.6 m uncapped, so the gait degrades gradually when torque is short. Two limits on this evidence: uniform scaling is not the real mass distribution, and the policy was trained for the 22.9 kg model with 60 N·m joints. The 2026-11-04 estimate for the built joint at 8:1 was 20 to 25 N·m peak and about 7.5 N·m continuous, which covers the hip and falls short of the knee's continuous load, so the knee gearbox is drawn at a higher ratio (about 12:1; an 8308 at 24 V through 12:1 still has about 19 rad/s of no-load speed against the 5 to 6 rad/s the gait uses).

### 3.2 Manipulation

| ID | Requirement | Pri | Verify |
|---|---|---|---|
| FR-5 | The arm shall reach from floor level (0.0 m) to table height (0.75 m) in front of the robot. | M | T |
| FR-6 | The wrist shall swap among the stored hands without human help in under 15 s. | C | T |
| FR-7 | The robot shall grasp at least five known household objects (phone, keys, TV remote, 10 mm wrench, water bottle) from a flat surface. | M | T |
| FR-8 | The robot shall hand an object to a person and release only on a gentle tug or a spoken "got it". | M | D |
| PR-6 | Arm payload: 0.3 kg at full reach; 0.5 kg close to the body. | M | T |
| PR-7 | Grasp success rate on the five known objects: at least 80 percent over 20 trials each. | S | T |

### 3.3 Perception and identity

| ID | Requirement | Pri | Verify |
|---|---|---|---|
| FR-9 | The robot shall detect people and known objects in its camera view at 10 fps or better. | M | T |
| FR-10 | The robot shall enroll a new person on the owner's instruction, capturing face and voice samples, a name, and a relationship to the owner. | M | D |
| FR-11 | The robot shall identify an enrolled person from face alone, voice alone, or both, and report a confidence. | M | T |
| FR-12 | The robot shall treat an unrecognized person as a guest with the guest permission tier. | M | D |
| FR-13 | The robot shall delete all biometric data and memories about a person on the owner's "forget" command, and confirm. | M | T |
| PR-8 | Face identification: true-accept at least 95 percent and false-accept at most 1 percent on the enrolled set at 1 to 3 m indoors. | S | T |
| PR-9 | Speaker identification: true-accept at least 90 percent on 3 s utterances in a quiet room. | S | T |
| PR-10 | Identity decision latency under 1 s after a face is in view. | S | T |

### 3.4 Agentic behavior and memory

| ID | Requirement | Pri | Verify |
|---|---|---|---|
| FR-14 | The robot shall wake on a wake word and transcribe spoken requests on the robot (no cloud required). | M | T |
| FR-15 | The robot shall map a spoken request to one of a fixed menu of skills (go_to, find, pick, place, hand_over, follow, watch, dock, answer) with arguments, using an LLM constrained to that menu. | M | T |
| FR-16 | The robot shall confirm the interpreted request aloud before moving. | M | D |
| FR-17 | The robot shall keep a per-person profile (name, relationship, preferences, nicknames for objects, usual locations) and an episodic log of tasks. | M | I, T |
| FR-18 | Before planning, the robot shall retrieve the memories relevant to the speaker and the request (RAG) and include them in the LLM context. | M | T |
| FR-19 | After a task, the robot shall extract new facts (where the object was found, how the hand-over went, corrections the user gave) and store them with a timestamp and a confidence. | M | T |
| FR-20 | Memories shall be scoped: a memory has a subject (who it is about) and an audience (who may hear it). The owner can see all; guests only what they said themselves. | M | T |
| FR-21 | Where the 5G or Wi-Fi link is up, the robot may offload hard multi-step planning to a cloud model; where it is down, it shall still handle the skill menu locally. | S | T |
| PR-11 | Time from end of speech to spoken confirmation: under 2 s on the Jetson, with no network needed. | S | T |
| PR-12 | Memory retrieval under 200 ms with 10,000 stored memory chunks. | S | T |
| PR-13 | Preference recall: after being told a preference once (for example "hand me things handle first"), the robot applies it on the next request at least 9 times out of 10. | S | T |
| FR-22 | The robot shall learn a new object name by being shown the object and told the name, and later find it by that name. | C | D |

### 3.5 Safety (always on, independent of the main computer)

| ID | Requirement | Pri | Verify |
|---|---|---|---|
| SR-1 | A physical E-stop on the tail shall cut motor power within 50 ms, independent of software. | M | T |
| SR-2 | The safety MCU shall limit joint speed and torque when a person is closer than 0.5 m (from ToF or camera), and stop locomotion when closer than 0.3 m. | M | T |
| SR-3 | If the main computer stops sending heartbeats for 200 ms, the safety MCU shall bring the robot to a safe crouch and hold. | M | T |
| SR-4 | Hand-over force shall never exceed 15 N at the fingertips. | M | T |
| SR-5 | The robot shall say what it is about to do before moving near a person. | M | D |
| SR-6 | A geofence (rooms the robot may enter) shall be enforced locally. | S | T |
| SR-7 | The battery shall have a BMS with cell balancing, over-current, over-temperature and under-voltage cutoffs. | M | I |

### 3.6 Interfaces

| ID | Requirement | Pri | Verify |
|---|---|---|---|
| IR-1 | Main computer to safety MCU: CAN bus or UART with heartbeat and checksummed frames. | M | I |
| IR-2 | Leg joints (built by the team; one single-channel MKS XDrive Mini FOC driver on the back of each joint, reading the motor shaft's magnet with its own encoder chip; corrected 2026-12-02, the board has one channel, not two) on two CAN 2.0B buses from the safety MCU, left legs and right legs, at 400 Hz or better; arm servos on a serial servo bus. Changed 2026-11-29: the RobStride03 units and the two CAN-USB adapters are gone. Every driver board ships with the same CAN IDs, which are reassigned before boards share a bus. | M | T |
| IR-3 | Camera over USB 3 (OAK-D Lite), microphone array over USB or I2S. | M | I |
| IR-4 | Caregiver app over the 5G link: live view and status, with consent shown on the robot's LEDs. | S | D |
| IR-5 | Software framework: ROS 2 Humble or Jazzy; messages and services documented. | M | I |

### 3.7 Non-functional

| ID | Requirement | Pri | Verify |
|---|---|---|---|
| NR-1 | Main computer power draw at or under 25 W sustained (Jetson Orin Nano Super, 25 W mode); whole robot idle under 40 W. | S | T |
| NR-2 | Boot to ready in under 90 s. | S | T |
| NR-3 | All code in the team GitHub organization with CI for simulation tests. | M | I |
| NR-4 | Wipe-clean shell; no exposed pinch points on the arm within reach of fingers. | M | I |

### 3.8 System architecture (block level)

Full-size figures: [Figure 1, system block diagram](diagrams/fig1-system-block.svg); [Figure 2, electrical power and buses](diagrams/fig2-electrical-power.svg); [Figure 3, spoken-request data flow](diagrams/fig3-voice-request-pipeline.svg); [Figure 4, fetch flowchart](diagrams/fig4-fetch-flowchart.svg). Index and Mermaid sources in [block-diagrams.md](block-diagrams.md).

```
                 Home edge node or cloud (optional, over Wi-Fi; 5G if sponsored)
   [Larger planner, optional] [Caregiver app] [Vision-language search]
                 |                 |                  |
   ------------------------------------------------------------------
                 On-robot computer: Jetson Orin Nano Super 8 GB
   [Wake word + ASR] -> [On-robot agent: 3B local LLM, skill menu] -> [Skill executor]
   [Face + speaker ID] -> [Identity fusion] -> [Memory: SQLite + vector index, RAG]
   [Perception: detection on the OAK-D's own chip, depth, people, SLAM map]
                 |  heartbeat + skill commands (CAN / UART)
   ------------------------------------------------------------------
                 Real-time + safety MCU (always on)
   [Gait controller] [Arm controller] [Safety supervisor: E-stop, limits, geofence]
                 |  CAN
   [12 built leg joints, each with its own FOC driver board; 8 joints in Phase 1] [6 arm servos] [IMU, ToF, bumpers, BMS]
```

The rule that governs the split: nothing in the top band can move a motor directly. The LLM picks from a fixed menu of tested skills; the bottom band can veto anything. Compute selection for the middle band is argued in [compute-host-selection.md](compute-host-selection.md); the memory and identity design in [memory-and-user-recognition.md](memory-and-user-recognition.md).

### 3.9 Core versus nice to have

Core (the Expo demo fails without them): FR-1 to FR-4, FR-7, FR-8, FR-10 to FR-20, SR-1 to SR-5, SR-7.
Nice to have: FR-6 (tool changer), FR-21 (cloud planner), FR-22 (learn new objects), PR-4 endurance, IR-4 caregiver app.

Phase dependence (2026-11-29): FR-4 (dock), PR-4 (endurance) and SR-7 (battery protection) need the Phase 2 battery and dock. If Phase 2 is not funded they are not demonstrated, and the Expo robot walks on a tether.

---

## 4. Plan the project

### 4.1 Phases (aligned to the handbook's three phases)

| Phase | Window | Objective | Exit criterion |
|---|---|---|---|
| 0, Fall 2026 (449) | Oct to Dec 2026 | SOW, conceptual design report, Round I presentation, compute decision, MEVIUS2 geometry adopted (2026-11-12), USD 1,000 budget and built joints (2026-11-29), PLA parts printed, gait trained in Isaac Lab on Amarel, first joint built and bench-tested | Conceptual design report approved by advisor |
| I, early Spring 2027 | Jan to Feb 2027 | Rolling testbed running the full software stack; department order placed; remaining seven joints ordered once the first passes its torque and temperature tests; one leg on the bench; arm on bench; seed-money application for Phase 2 | Round II presentation: live voice-to-fetch demo on the testbed |
| II, mid Spring | Mar 2027 | Legged platform walking on eight driven joints on a tether; arm mounted; memory and identity integrated end to end; Phase 2 order if funded | Round III presentation: prototype demo |
| III, late Spring | Apr 2027 | Abduction joints, battery and dock if funded; debug, reliability runs, poster, pitch video, final report | Expo demo with three live use cases |

### 4.2 Hardware and software needed

Hardware (revised 2026-11-29): Jetson Orin Nano Super Developer Kit 8 GB with an NVMe SSD (on a loan request, not in the cash budget); safety MCU (STM32G474 Nucleo) with two CAN transceivers; leg joints built by the team, eight in Phase 1 and twelve after Phase 2, each an 8308-class 90 KV outrunner, a printed planetary gearbox (about 8:1 at the hip, about 12:1 at the knee), and its own single-channel MKS XDrive Mini driver board, whose encoder chip reads a magnet on the motor shaft (corrected 2026-12-02); MEVIUS2's body, covers, hip links, thighs and calves printed in PLA from the released STEP files (cad/), with the motor supports redrawn for the built joint; SO-101-style arm on six Feetech STS3215 servos; OAK-D Lite (owned); microphone and speaker (owned); a 24 V bench supply on a tether in Phase 1 and a 6S 5 Ah lithium pack with a balance charger in Phase 2; Wi-Fi (5G module only if sponsored); 3D printers (EE 109 lab, Adventurer 5M); dock with contacts (Phase 2); hoverboard for the January test cart.

Software: Ubuntu 22.04 + JetPack 6 on the Jetson; ROS 2; Isaac Lab 2.3 + Isaac Sim 5.1 on Rutgers Amarel for gait training (SLURM jobs only), MuJoCo on a laptop for sim-to-sim checks, MEVIUS2's released URDF, MuJoCo model, controller and walking policy as the starting point; llama.cpp (CUDA) or TensorRT-LLM for the local model, Ollama on an optional edge node; DepthAI for on-camera detection; faster-whisper, openWakeWord, Piper; InsightFace and SpeechBrain for identity; SQLite + sqlite-vec for memory; Python and C++.

### 4.3 Knowledge the team needs

Legged control and sim-to-real; brushless motor control with field-oriented control over CAN (the ODrive protocol the XDrive Mini speaks); printed gearbox design; mechanical design for PLA parts and the quick-change wrist; embedded safety design; LLM tool-calling and RAG; face and speaker recognition; ROS 2; battery systems.

### 4.4 Risks and mitigations (top six)

| Risk | Why it matters | Mitigation |
|---|---|---|
| Legged control is its own project | A trained gait can eat the whole timeline | Start from MEVIUS2's released URDF and walking policy; train in Isaac Lab on Amarel from month 1; rolling testbed carries the rest of the demo if legs slip |
| The built joint falls short | The knee needs about 10 N·m continuous and 25 N·m peak (PR-3); a first hand-built joint may miss that or run hot | Build and measure one complete joint in December (about USD 95 with shipping) before ordering the other seven; a higher printed ratio at the knee costs print time and not money; integrated knee actuators (about USD 620 for four) do not fit this budget |
| Structure in PLA | PLA is a tenth as strong as the 7075 links MEVIUS2 uses | Stiffness, not strength, sizes the parts: 5 mm walls match 2 mm sheet; print the leg plates flat at 100 percent fill; indoor use only; thicker calf plates or carbon-fibre nylon if a link flexes in testing |
| Compute cost and memory | A Jetson adds about USD 250 and has only 8 GB of shared memory | Borrow one before buying; run detection on the OAK-D to free memory; 3B model locally; measure the memory budget in week 1 |
| Face or voice misidentification | A wrong identity leaks another user's memories | Fusion with thresholds, guest-by-default, audience scoping on every memory |
| Privacy and biometric law | Rutgers IRB and state biometric statutes | On-device only, opt-in enrollment, forget command, no cloud biometrics |
| Budget: USD 1,000 in hand, about USD 1,415 needed for the complete robot | Phase 2 (abduction joints, battery, dock, spares) is not funded | Seed-money application by the third week of February with the measured results of the first joints as evidence; if it fails, the Expo robot is the Phase 1 robot on a tether with the arm, recognition and memory working |
| Prices move | Every price is a retail listing: the driver board is USD 35 at one seller and USD 60 or more at others; import duty and shipping can add 20 to 30 percent to marketplace prices | USD 82 contingency; each USD 10 rise on the board costs USD 40 in Phase 1; requote every line when its order is placed |
| Tethered power in Phase 1 | A bench supply limits current and cannot absorb the energy the joints return when they brake | Fit the driver boards' brake resistors; measure walking current on one leg in January; a 24 V switching supply from the contingency if the bench supply sags |

### 4.5 Cost estimate (revised 2026-11-29: USD 1,000 budget, joints built by the team, two phases)

The 2026-11-12 table (twelve RobStride03, about USD 4,140 to 4,440 delivered) is superseded, and so is the 2026-11-06 table (USD 1,820 to 2,095), which bought twelve joints, a battery and a Jetson at once. The itemized budget, the funding source for every line and the narrative are in [assignments/project-cost/](assignments/project-cost/project-cost.html); this section is its summary. Prices are retail listings from the November survey. The servo, battery and driver board prices were rechecked on 2026-11-29; the 8308 motor price was not.

Money in hand: USD 1,000. Department USD 300 (through ECE Apps), advisor USD 200, personal contribution USD 500.

**Phase 1, funded**

| Item | Qty | USD | Note |
|---|---|---|---|
| Leg joints built by the team: 8308-class 90 KV outrunner (USD 45), one channel of a dual-axis MKS XDrive Mini (USD 35 per board), MT6701 encoder (USD 3), bearings, pins and sun shaft (USD 8); the gearbox is printed | 8 | 588 | About USD 74 per joint; hip pitch and knee on four legs. The 2026-11-04 figure of USD 90 costed the gearbox material separately and a dearer encoder |
| Structure: 3 kg of PLA; heat-set inserts, fasteners, pivot bearings, knee rods, silicone and a printed mould for the feet (changed 2026-12-02 from flexible filament; kit price to confirm) | 1 | 80 | Abduction joints held at neutral by printed brackets |
| Control and safety: STM32 Nucleo and two CAN transceivers; E-stop switch, fuse, power distribution, 12 V and 5 V converters, wiring | 1 | 70 | Power from a bench supply on a tether |
| Arm: six Feetech STS3215-class 12 V bus servos (multi-pack price), bus adapter | 1 | 130 | SO-101 pattern, links printed |
| Shipping and sales tax | | 50 | |
| Contingency | | 82 | About 9 percent of parts |
| **Phase 1 total** | | **1,000** | |

**Phase 2, not funded: seed-money request, third week of February**

| Item | Qty | USD | Without it |
|---|---|---|---|
| Abduction joints: smaller motor, same driver and encoder | 4 | 210 | Walks on flat floors with those joints locked; no sidestep, no uneven ground |
| Battery: 6S 5 Ah lithium pack, balance charger, pack fuse and alarm | 1 | 110 | Runs from a bench supply on a tether |
| Dock contacts and wiring | 1 | 15 | No self-docking |
| Spare motor and spare driver board | 1 | 80 | A failed part stops testing until a replacement ships |
| **Phase 2 total** | | **415** | |

**Owned or on loan, about USD 449, no cash:** OAK-D Lite (owned, USD 149); microphone and speaker (owned, USD 25); Jetson Orin Nano Super with an SSD (loan requested, USD 275 if bought; the fallback is a Raspberry Pi borrowed from the department on the robot with a team laptop doing the heavy computing over Wi-Fi). Also at no charge: the 3D printer, the hoverboard test cart, the EE 109 bench supplies, GPU time on Amarel, and all software, which is open source.

For comparison, twelve bought RobStride03 are about USD 2,690 before shipping; twelve built joints are about USD 800.

One open point: SR-7 asks for a battery management system with cell balancing and cutoffs, and the Phase 2 line is a hobby lithium pack with a balance charger, a fuse and a low-voltage alarm, which is less. The 36 V pack in the team's hoverboard has its own protection board and costs nothing; it is the alternative to evaluate before the Phase 2 order.

Mass estimate (revised 2026-11-29): twelve built joints 7.8 kg (0.65 kg each, the 2026-11-04 estimate, to be weighed in December), PLA body and covers 1.8 kg, PLA leg links about 1.9 kg, knee rods, bearings and feet 1.0 kg, battery 0.8 kg, arm 1.2 kg, electronics and head 1.0 kg, wiring 0.5 kg: about 16 kg itemized, about 18 kg with a 10 percent margin and a 0.3 kg payload. Phase 1, with eight joints, four locking brackets and no battery, is about 13 kg itemized.

### 4.6 Preliminary schedule (Gantt in text; dates follow the 2024 handbook pattern, confirm on Canvas)

```
Oct 26  |████ SOW, requirements, compute + actuator trade studies
Nov 26  |████ Round I slides, report draft, MEVIUS2 geometry adopted (12 Nov), PLA CAD + fit check, gait training on Amarel, USD 1,000 budget and built joints (29 Nov)
Dec 26  |███  Report final, first joint built and bench-tested (USD 95), motor supports redrawn for it, PLA body printed
Jan 27  |████ Department order (USD 300); remaining seven joints ordered after the first passes (USD 523); rolling testbed: voice -> LLM -> memory -> arm on bench
Feb 27  |████ Round II demo on testbed; eight joints built, four legs assembled; seed-money application for Phase 2
Mar 27  |████ Walking on eight driven joints on a tether; arm mounted; end-to-end fetch; Round III; Phase 2 order by about 1 March if funded
Apr 27  |████ Abduction joints, battery and dock if funded; reliability runs, poster, pitch video, final report, Expo
```

Task allocation by member is in the [statement of work](statement-of-work.md#6-work-plan-and-task-allocation).
