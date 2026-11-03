# V-AID

A legged robot dog with an arm and a personal memory. Rutgers ECE Senior Capstone Design, 14:332:449 (Fall 2026) and 14:332:448 (Spring 2027). "V-AID" is the working name.

## Vision board

Live page with the 3D digital twins: https://parthaped.github.io/V-AID/

`index.html` is the self-contained vision board (embedded three.js). It is served by GitHub Pages from this branch. Open it locally or use "Present full screen" for slideshow mode (arrow keys to move, Esc to exit).

## Documentation

All planning documents are in [docs/](docs/README.md):

| File | What it is |
|---|---|
| [docs/proposal.md](docs/proposal.md) | One-document pitch: problem, what we build, how it differs, system, milestones, budget, risks |
| [docs/requirements.md](docs/requirements.md) | Numbered requirements, constraints, architecture, phases, cost, schedule |
| [docs/statement-of-work.md](docs/statement-of-work.md) | SOW in the capstone handbook format |
| [docs/block-diagrams.md](docs/block-diagrams.md) | Seven preliminary block diagrams and flowcharts (SVG in `docs/diagrams/`, generator script, Mermaid sources) |
| [docs/compute-host-selection.md](docs/compute-host-selection.md) | Raspberry Pi 5 vs Jetson Orin Nano Super vs M1 Mac mini for the agentic stack |
| [docs/memory-and-user-recognition.md](docs/memory-and-user-recognition.md) | Face + voice identity, permission tiers, RAG memory design, privacy, tests |
| [docs/actuator-sourcing.md](docs/actuator-sourcing.md) | Hoverboard and other salvaged motors vs the joint torque and mass budget |
| [docs/round1-presentation-outline.md](docs/round1-presentation-outline.md) | Slide-by-slide content for the Round I template |
| [docs/references.md](docs/references.md) | Program documents, past projects, hardware and software sources, standards |

Regenerate the diagrams with:

```bash
python docs/diagrams/make_diagrams.py
```
