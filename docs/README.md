# V-AID Capstone Documents

Planning documents for V-AID, a legged robot dog with an arm and a personal memory. Rutgers ECE Senior Capstone Design, 14:332:449 (Fall 2026) and 14:332:448 (Spring 2027). Vision board with the 3D digital twins: https://parthaped.github.io/V-AID/

"V-AID" is the working name. If the quadruped is renamed, search and replace the name across this folder and the diagram titles in `diagrams/make_diagrams.py`.

| File | What it is | Feeds which deliverable |
|---|---|---|
| [proposal.md](proposal.md) | One-document pitch: problem, what we build, how it differs, system, milestones, budget, risks | Conceptual design report abstract and body; Round I slides |
| [block-diagrams.md](block-diagrams.md) | Seven preliminary block diagrams and flowcharts (SVG in `diagrams/`, Mermaid sources, generator script) | Report preliminary design figures; Round I slide 4 |
| [requirements.md](requirements.md) | Numbered requirements (functional, performance, interface, safety), constraints, architecture, phases, cost, schedule | Conceptual design report sections I to IV; test plan for the final report |
| [statement-of-work.md](statement-of-work.md) | SOW in the handbook's format: background, solution, scope, deliverables, work plan and task allocation, budget, standards | "Project SOW Submission" on Canvas (20 percent of the 449 grade) |
| [compute-host-selection.md](compute-host-selection.md) | Raspberry Pi 5 vs Jetson Orin Nano Super vs M1 Mac mini for the agentic stack; decision matrix; memory budget | Report preliminary design; Q&A backup slide |
| [memory-and-user-recognition.md](memory-and-user-recognition.md) | Face + voice identity fusion, enrollment, permission tiers, RAG memory schema, write and read paths, privacy, tests | Report preliminary design and test plan |
| [actuator-sourcing.md](actuator-sourcing.md) | Hoverboard motors and other salvaged motors vs the joint torque and mass budget; recommended actuator plan | Report preliminary design, BOM, Fall single-leg rig |
| [round1-presentation-outline.md](round1-presentation-outline.md) | Slide-by-slide content for the six-slide Round I template with timing | Round I presentation |
| [references.md](references.md) | Program documents, past projects, hardware and software sources, standards | Report references section |

## Key decisions recorded here

1. On-robot computer: Raspberry Pi 5 8 GB for the USD 1–2k budget, with detection on the OAK-D and the larger planner on a laptop edge node over Wi-Fi; Jetson Orin Nano Super if loaned or sponsored. A Mac mini only as a home edge node.
2. Memory: no model retraining. Structured memories in SQLite plus a vector index, retrieved per speaker before each request, with subject and audience tags for multi-user privacy.
3. Identity: ArcFace faces plus ECAPA-TDNN voices, fused; guest by default; owner-only enrollment; "forget me" deletes everything.
4. Actuators: leg joints are DIY quasi-direct-drive units (8308-class motor, printed 8:1 planetary, MT6701 encoder, MKS XDrive Mini) at about USD 90 each, verified on a single-leg rig in Fall. Hoverboard hub motors drive the January test cart and are the lean option for the abduction joints. Integrated units (Damiao, RobStride) only if funding allows. The arm is an SO-101-style servo arm.
5. Safety: a separate microcontroller owns gait, arm limits, geofence and E-stop; the LLM only selects from a fixed skill menu.
6. Budget: USD 1,000 to 2,000 delivered; baseline about USD 1,850, lean about USD 1,500 (requirements.md section 4.5).

## Program facts that shape the plan (from the January 2024 handbook; confirm current dates on Canvas)

- Fall (449): team and advisor submission, SOW, Round I presentation (7 + 3 min), conceptual design report (IEEE format, 3 to 6 pages). Grading: 10 percent Round I, 30 percent participation, 20 percent SOW, 20 percent report, 20 percent assignments.
- Spring (448): Round II (progress), updated report, Round III (demo), pitch video under 5 min, poster 44 x 34 in PDF, final report, Project at a Glance abstract, Expo.
- Budget: USD 300 per project through the department order form, no reimbursements; seed-money applications by the third week of February; Arduino, Raspberry Pi and sensors available to borrow; EE 109 lab with safety training in January.

## Still to fill in

Team number, member names and workstream owners, advisor names, current Canvas deadlines, and the figures marked "verify" in references.md.
