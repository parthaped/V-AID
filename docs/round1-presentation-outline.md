# Round I Presentation Outline

Maps to the six sections of the department's "Round I Presentation Template" and the handbook's Round I guidelines: 7 minutes plus 3 minutes Q&A, peer graded, slides uploaded to the "Presentation Material Submission" assignment on Canvas before the session, at least half the team present, sign in within the first 10 minutes.

Rubric the peers grade against: team, advisor and title presented clearly; slide organization and visuals; motivation clearly explained; creative and easy to follow; sound understanding of the technical material.

Revised 2026-12-04: the deck shows the capstan (rope-drive) robot dog with all four knees pointing back, walking on a trained gait. The C of CHASE reads "Capstan actuation". The deck is built by `assignments/round1/build_deck.py` and finished in PowerPoint by `finish_deck.ps1`; speaker notes with timings are in the file.

| # | Template section | Content | Time |
|---|---|---|---|
| 1 | Title of the project; group number, members, advisor(s) | "CHASE: A Next-Generation Assistive Robot Dog" (Capstan actuation, Human identification, Articulated manipulation, Semantic memory, Edge inference). Team SP27-26: Partha Pediredla (point of contact), Shiv Patel, Ved Patel, Tirth Patel; advisor Prof. Zhao Zhang. One image: the simulation model of the rope-drive dog with the arm. | 0:15 |
| 2 | Background information | Need: fetching, carrying and finding things. Service dog USD 20k to 50k with a waitlist; consumer robot dogs walk but have no arm; Spot with an arm costs six figures. Gap: no affordable robot combines legs, an arm and a memory of the people it serves. Why now: open printed rope drives (Aaed Musa's CARA), a 25 W embedded GPU, research on robots answering from their own history. | 0:50 |
| 3, 4 | Proposed solution | The five subsystems behind the letters, then the comparison table (Go2, aibo, Spot + arm, CHASE). Price row: about USD 1,700 of parts still to buy for the complete prototype; the USD 449 computer, camera and audio the team already has are not in it. | 1:15 |
| 5 | Proposed solution, demonstrated | One continuous 56 s MuJoCo run, played as a 40 s video: spoken request, walk to the shelf, grab the bottle, identify the person, carry it, set it down. Say what is not simulated: the walk is a scripted trot and not yet a trained gait, the ropes are ideal ratios, perception and speech are drawn on. | 0:45 |
| 6, 7, 8 | Scope of work and conceptual design | Four core capabilities and their pass marks; the system block diagram (language model picks one of nine tested skills, a separate safety controller can always stop the motors); the preliminary mechanical design and what simulating it found. Say plainly: every joint now meets the peak torque requirement PR-3 asks (knee 25 N·m, after the hip and knee drums were enlarged, which made the body 12 cm longer); the knee's continuous torque is an estimated 9 N·m against 10 required because the motor is rewound by hand and nobody rates it; a slow walk uses about 78 percent of that estimate; the arm does not reach the floor. | 2:20 |
| 9 | General work plan | Ten dated milestones on two tracks (legs; test cart) that meet in March. First gate, December 20: one rope-drive joint on the bench and a rope sample pulled to breaking. Budget: USD 1,000 in hand; Phase 1 is USD 1,188 (eight joints, arm, structure, electronics, tethered), USD 188 over and open; Phase 2 is about USD 490 (four abduction joints, battery, dock). | 0:50 |
| 10 | Task allocations | Five workstreams, two or three owners each, and what each delivers by Round II. | 0:30 |
| 11 | Close | What the Expo demonstration commits to; questions. | 0:15 |

Backup slides for Q&A (12 to 17): risks and what we do about them; budget by subsystem; how the simulation was checked; the rope-drive joint; the legs and rope drives under load; did we meet the strength requirement.

Numbers on the slides come from result files, so rerun before rebuilding if the design changes: `sim/capstan/capstan_demo.py`, `capstan_verify.py`, `capstan_shots.py` (then `--join`, `--cards`), `capstan_checks.py`, `capstan_stills.py`, then `assignments/round1/make_charts.py`, `build_deck.py` and `finish_deck.ps1`.
