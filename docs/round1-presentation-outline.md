# Round I Presentation Outline

Maps to the six slides in the department's "Round I Presentation Template" and the handbook's Round I guidelines: 7 minutes plus 3 minutes Q&A, peer graded, slides uploaded to the "Presentation Material Submission" assignment on Canvas before the session, at least half the team present, sign in within the first 10 minutes.

Rubric the peers grade against: team, advisor and title presented clearly; slide organization and visuals; motivation clearly explained; creative and easy to follow; sound understanding of the technical material.

| # | Template slide | Content | Time |
|---|---|---|---|
| 1 | Title of the project; group number, members, advisor(s) | "V-AID: a legged robot dog with an arm and a personal memory". Team S27-__, names, advisor(s). One image: the Hunter concept render from the vision board. | 0:20 |
| 2 | Background information | Need: fetch, carry and find rank highest among older adults' wants from a home robot; service dogs cost USD 20k to 50k with waitlists; one in three adults 50 to 80 cannot keep a pet. Existing systems: Go2 walks but has no hands; Spot + arm costs six figures; aibo recognizes you but cannot help. Gap: legs + arm + memory under USD 2k. Mention comparable Rutgers projects (PetPal 2025, Campus Patrol Robot 2024) in one line. | 1:30 |
| 3 | Proposed solution | What V-AID does: recognizes you by face and voice, remembers your preferences and where your things are, takes spoken requests, fetches and hands over. Why different: the four-row comparison table from proposal.md section 3. The one-sentence rule: smart in the cloud, safe on the robot. | 1:30 |
| 4 | Scope of work and conceptual design | Block diagram: `diagrams/fig1-system-block.svg` (three bands: cloud/edge, Jetson, safety MCU); fetch flowchart `diagrams/fig4-fetch-flowchart.svg` as a backup slide. In scope: indoor flat floor, one arm with two hands, six use cases with three live at Expo. Out of scope: stairs, outdoors, medical, more than 1 kg. Key decisions: Pi 5 on the robot plus a laptop edge node for the budget, Jetson if loaned; DIY quasi-direct-drive leg joints, open-source servo arm, hoverboard test cart; RAG memory with per-person scoping. | 2:00 |
| 5 | General work plan | The seven-month bar chart from requirements.md section 4.6 and the five milestones M1 to M5. Budget: about USD 1.85k delivered (lean USD 1.5k) against USD 300 department funds; seed money covers the rest. Top three risks with mitigations. | 1:00 |
| 6 | Task allocations | Five workstreams with owner and backup (statement-of-work.md section 6) and what each delivers by Round II. | 0:40 |

Backup slides for Q&A: compute decision matrix; actuator torque table and mass budget; identity fusion thresholds; privacy rules; cost table.

Demo material to show if time allows: 20-second clip of the vision board's 3D twin (hosted at https://parthaped.github.io/V-AID/).
