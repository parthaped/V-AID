# V-AID Requirements Specification

**Project:** V-AID, a legged robot dog with an arm and a memory
**Course:** Rutgers ECE Senior Capstone Design, 14:332:449 (Fall 2026) and 14:332:448 (Spring 2027)
**Team project number:** S27-__ (assign when issued on Canvas)
**Document status:** Draft 0.3, 2026-11-03. Supersedes the vision board V1.1 as the source of truth for *what* V-AID must do.

This document follows the four-part structure the department asks for in the conceptual design report (Recognize the need, Define the scope, Preliminary design, Plan the project) so it can be condensed straight into the 3 to 6 page IEEE-format report. Companion documents: [statement-of-work.md](statement-of-work.md), [compute-host-selection.md](compute-host-selection.md), [memory-and-user-recognition.md](memory-and-user-recognition.md), [actuator-sourcing.md](actuator-sourcing.md), [references.md](references.md).

---

## 1. Recognize the need

### 1.1 Problem

People who want everyday physical help at home (fetching a dropped phone, carrying bags, finding keys, checking on the house) have two options today: a service animal, which costs USD 20k to 50k to train and has one-to-three-year waitlists, or a commercial robot. Consumer robot dogs (Unitree Go2, Sony aibo) can walk and charm but cannot pick anything up and do not remember who you are or how you like things done. Industrial platforms (Boston Dynamics Spot with arm) can manipulate but cost six figures and are driven by a tablet.

The gap V-AID targets is a robot that is **capable enough to fetch and carry**, **cheap enough for a household**, and **personal enough that nobody has to program it**: it learns the people it serves by face and voice, remembers their names for things and their preferences, and adjusts its behavior to who is asking.

### 1.2 State of the art (summary; citations in [references.md](references.md))

| System | Legs | Arm | Learns the user | Price class |
|---|---|---|---|---|
| Unitree Go2 / A2 | yes | optional on A2, none on Go2 | no | USD 1.6k to 100k |
| Boston Dynamics Spot + Arm | yes | yes | no | six figures |
| Sony aibo | yes (toy scale) | no | recognizes faces, no tasks | USD 2.9k + cloud fee |
| Service dog | yes | mouth | yes | USD 20k to 50k, waitlist |
| **V-AID (target)** | **yes** | **yes, 3 swappable hands** | **yes, face + voice + memory** | **under USD 5k BOM** |

Enabling trends: open-source quadruped controllers trained in simulation, small open-weight language models that run on a 25 W embedded GPU, robot memory research (NVIDIA ReMEmbR and similar long-horizon memory agents), and cheap stereo depth cameras (OAK-D Lite).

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

None of these combined legged mobility, manipulation and personal memory. That combination is V-AID's differentiator and also its main risk (see section 4.4).

### 1.4 Target users

Primary: adults aging in place and people with limited reach or mobility (wheelchair users, people recovering from surgery). Secondary: busy households, and caregivers who want a remote check-in. Tertiary (demo and stretch): workshops and labs where a tool runner is useful.

---

## 2. Define the scope of the project

### 2.1 Goal statement

Build and demonstrate, by the Spring 2027 Capstone Expo, a sub-20 kg quadruped with a 5-DOF arm that (a) recognizes enrolled people by face and voice, (b) accepts a spoken request from a recognized person, (c) retrieves relevant memories about that person and the requested object, (d) plans and executes a fetch-and-hand-over in a mapped room, and (e) records what it learned so the next request goes better.

### 2.2 In scope (must have for the Expo demo)

- Legged locomotion on flat indoor floors: stand, trot at 0.5 m/s, turn, crouch, sit, and dock.
- One arm with a quick-change wrist and at least two of the three hands (soft fin-ray, precision pincer; octopus tentacle is stretch).
- Perception: OAK-D Lite depth camera on a pan/tilt head, microphone array, IMU, bumpers or time-of-flight sensors.
- Agentic software stack on the robot: wake word, speech-to-text, LLM-based request understanding with a fixed skill menu, text-to-speech.
- Personal memory: multi-user profiles, episodic task log, preference store, retrieval-augmented generation (RAG) for context, learning from corrections.
- Identity: face recognition and speaker recognition with opt-in enrollment, fused into one identity decision, with a relationship-to-owner field (owner, family, caregiver, guest).
- Safety: independent safety microcontroller with E-stop, speed and force limits, geofence, and a dead-man watchdog on the main computer.
- Connectivity: Wi-Fi on the home network; Verizon 5G module for remote check-in and optional cloud LLM calls.
- Six demo use cases from the vision board, of which the Expo demo must show at least three live: fetch a known object, greet and recognize a person, dock and charge.

### 2.3 Out of scope (explicitly)

- Stairs, outdoor terrain, carrying more than 1 kg in the arm.
- Learning new motor skills from demonstration (stretch goal only).
- Medical or clinical functions, medication handling, fall response.
- Autonomous operation around children or pets without a supervising adult present.
- Replacing a trained service animal. V-AID is help for people who cannot keep a dog, not a legal equivalent.

### 2.4 Design constraints

| ID | Constraint | Source |
|---|---|---|
| C-1 | Total standing mass including payload at or under 20 kg | Vision board sizing; one-person liftable |
| C-2 | Bill of materials at or under USD 5,000; department budget is USD 300 plus seed money and sponsorships, so most hardware must be salvaged, loaned or sponsored | ECE Capstone Handbook section 5.2 |
| C-3 | All purchases through the department order form; no student reimbursements | Handbook section 5.2 FAQ |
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
| PR-1 | Standing mass including battery, arm and payload: at or under 20 kg. | M | T |
| PR-2 | Footprint (L x W) at or under 0.65 x 0.40 m so it fits a standard hallway and doorway with margin. | M | I |
| PR-3 | Knee actuators shall deliver at least 10 N·m continuous and 25 N·m peak (49 N per foot, 0.2 m moment arm, 2.5x dynamic factor). | M | A, T |
| PR-4 | Battery endurance: 45 minutes of mixed walking and standing, or 2 hours standing-and-talking, per charge. | S | T |
| PR-5 | Gait shall be trained in simulation (Isaac Lab or MuJoCo) and transferred to hardware with no more than one week of on-robot tuning. | S | A |

### 3.2 Manipulation

| ID | Requirement | Pri | Verify |
|---|---|---|---|
| FR-5 | The arm shall reach from floor level (0.0 m) to table height (0.75 m) in front of the robot. | M | T |
| FR-6 | The wrist shall swap among the stored hands without human help in under 15 s. | S | T |
| FR-7 | The robot shall grasp at least five known household objects (phone, keys, TV remote, 10 mm wrench, water bottle) from a flat surface. | M | T |
| FR-8 | The robot shall hand an object to a person and release only on a gentle tug or a spoken "got it". | M | D |
| PR-6 | Arm payload: 0.5 kg at full reach; 1.0 kg close to the body. | M | T |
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
| PR-11 | Time from end of speech to spoken confirmation: under 2 s locally. | S | T |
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
| IR-2 | Joint actuators on CAN (CAN FD preferred) at 500 Hz or better. | M | T |
| IR-3 | Camera over USB 3 (OAK-D Lite), microphone array over USB or I2S. | M | I |
| IR-4 | Caregiver app over the 5G link: live view and status, with consent shown on the robot's LEDs. | S | D |
| IR-5 | Software framework: ROS 2 Humble or Jazzy; messages and services documented. | M | I |

### 3.7 Non-functional

| ID | Requirement | Pri | Verify |
|---|---|---|---|
| NR-1 | Main computer power draw at or under 25 W sustained; whole robot idle under 40 W. | S | T |
| NR-2 | Boot to ready in under 90 s. | S | T |
| NR-3 | All code in the team GitHub organization with CI for simulation tests. | M | I |
| NR-4 | Wipe-clean shell; no exposed pinch points on the arm within reach of fingers. | M | I |

### 3.8 System architecture (block level)

Full-size figures: [Figure 1, system block diagram](diagrams/fig1-system-block.svg); [Figure 2, electrical power and buses](diagrams/fig2-electrical-power.svg); [Figure 3, spoken-request data flow](diagrams/fig3-voice-request-pipeline.svg); [Figure 4, fetch flowchart](diagrams/fig4-fetch-flowchart.svg). Index and Mermaid sources in [block-diagrams.md](block-diagrams.md).

```
                 Cloud / edge (optional, over Verizon 5G or Wi-Fi)
   [Cloud LLM planner] [Remote caregiver app] [Vision-language search]
                 |                 |                  |
   ------------------------------------------------------------------
                 On-robot computer: Jetson Orin Nano Super (8 GB)
   [Wake word + ASR] -> [On-robot agent: local LLM, skill menu] -> [Skill executor]
   [Face + speaker ID] -> [Identity fusion] -> [Memory: SQLite + vector index, RAG]
   [Perception: OAK-D depth, YOLO objects, people, SLAM map]
                 |  heartbeat + skill commands (CAN / UART)
   ------------------------------------------------------------------
                 Real-time + safety MCU (always on)
   [Gait controller] [Arm controller] [Safety supervisor: E-stop, limits, geofence]
                 |  CAN
   [12 leg actuators] [5 arm actuators + wrist lock] [IMU, ToF, bumpers, BMS]
```

The rule that governs the split: nothing in the top band can move a motor directly. The LLM picks from a fixed menu of tested skills; the bottom band can veto anything. Compute selection for the middle band is argued in [compute-host-selection.md](compute-host-selection.md); the memory and identity design in [memory-and-user-recognition.md](memory-and-user-recognition.md).

### 3.9 Core versus nice to have

Core (the Expo demo fails without them): FR-1 to FR-4, FR-7, FR-8, FR-10 to FR-20, SR-1 to SR-5, SR-7.
Nice to have: FR-6 (tool changer), FR-21 (cloud planner), FR-22 (learn new objects), PR-4 endurance, IR-4 caregiver app.

---

## 4. Plan the project

### 4.1 Phases (aligned to the handbook's three phases)

| Phase | Window | Objective | Exit criterion |
|---|---|---|---|
| 0, Fall 2026 (449) | Oct to Dec 2026 | SOW, conceptual design report, Round I presentation, sponsor and seed-money requests, actuator and compute decisions, order long-lead parts | Conceptual design report approved by advisor |
| I, early Spring 2027 | Jan to Feb 2027 | Rolling testbed (see [actuator-sourcing.md](actuator-sourcing.md)) running the full software stack; legs in simulation; arm on bench | Round II presentation: live voice-to-fetch demo on the testbed |
| II, mid Spring | Mar 2027 | Legged platform walking; arm mounted; memory and identity integrated end to end | Round III presentation: prototype demo |
| III, late Spring | Apr 2027 | Debug, reliability runs, poster, pitch video, final report | Expo demo with three live use cases |

### 4.2 Hardware and software needed

Hardware: Jetson Orin Nano Super dev kit; safety MCU (Teensy 4.1 or STM32 Nucleo with CAN); 12 leg actuators and 5 arm actuators (see actuator study); OAK-D Lite; USB mic array (ReSpeaker class); 6S Li-ion pack with BMS; 5G module (Verizon-certified) and Wi-Fi; 3D printers and aluminum stock (EE 109 lab); dock with contacts.

Software: Ubuntu 22.04 + JetPack 6 on the Jetson; ROS 2; Isaac Lab or MuJoCo for gait training; llama.cpp or TensorRT-LLM for the local model; faster-whisper, openWakeWord, Piper; InsightFace and SpeechBrain for identity; SQLite + sqlite-vec (or LanceDB) for memory; Python and C++.

### 4.3 Knowledge the team needs

Legged control and sim-to-real; FOC motor control and CAN; mechanical design for actuators and the quick-change wrist; embedded safety design; LLM tool-calling and RAG; face and speaker recognition; ROS 2; battery systems.

### 4.4 Risks and mitigations (top six)

| Risk | Why it matters | Mitigation |
|---|---|---|
| Legged control is its own project | A trained gait can eat the whole timeline | Train in sim from month 1; buy or borrow a known-good leg design; rolling testbed carries the rest of the demo if legs slip |
| Actuator cost and mass | 17 actuators dominate BOM and the 20 kg budget | Salvage and QDD builds per the actuator study; sponsor requests in Fall |
| 8 GB memory on the Jetson | LLM + vision + ASR + embeddings compete for RAM | 4B-class model locally, cloud for hard planning; measured memory budget in the compute study |
| Face or voice misidentification | A wrong identity leaks another user's memories | Fusion with thresholds, guest-by-default, audience scoping on every memory |
| Privacy and biometric law | Rutgers IRB and state biometric statutes | On-device only, opt-in enrollment, forget command, no cloud biometrics |
| Budget: USD 300 department funds | Not enough for a single actuator | Seed money application by third week of February; sponsorships; loaned Jetson and Pi from the department |

### 4.5 Cost estimate (rough, to verify)

| Item | Qty | Est. USD | Note |
|---|---|---|---|
| Jetson Orin Nano Super dev kit | 1 | 249 | Or department loan |
| Leg actuators (QDD, salvaged outrunner + printed gearbox + driver) | 12 | 1,200 to 1,800 | See actuator study |
| Arm actuators and wrist | 5 + 1 | 400 to 700 | Mix of used Dynamixel and QDD |
| OAK-D Lite | 1 | 150 | |
| Mic array, speaker, LEDs | 1 | 80 | |
| Safety MCU, CAN transceivers, wiring | 1 | 80 | |
| 6S Li-ion pack + BMS + charger + dock | 1 | 250 | |
| 5G module + antenna | 1 | 150 to 250 | Verizon sponsorship target |
| Frame, prints, fasteners, shells | 1 | 300 | |
| **Total** | | **2,900 to 3,800** | Within the USD 5k ceiling, far above USD 300 department funds |

### 4.6 Preliminary schedule (Gantt in text; dates follow the 2024 handbook pattern, confirm on Canvas)

```
Oct 26  |████ SOW, requirements, compute + actuator trade studies
Nov 26  |████ Round I slides, conceptual design report draft, seed money + sponsor asks
Dec 26  |███  Report final, long-lead orders, gait sim setup
Jan 27  |████ Rolling testbed: voice -> LLM -> memory -> arm on bench; identity enrollment
Feb 27  |████ Round II demo on testbed; legs: actuators built, single-leg test rig
Mar 27  |████ Walking on four legs; arm mounted; end-to-end fetch; Round III
Apr 27  |████ Reliability runs, poster, pitch video, final report, Expo
```

Task allocation by member is in the [statement of work](statement-of-work.md#6-work-plan-and-task-allocation).
