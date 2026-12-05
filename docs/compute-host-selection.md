# Compute Host Selection for the Agentic Stack

**Decision:** which computer runs CHASE's agentic capability on the robot: wake word and speech recognition, the local language model with its skill menu, retrieval-augmented memory for several users, face and speaker recognition, object detection and depth, and the ROS 2 skill executor.

**Candidates named by the team:** Raspberry Pi 5, NVIDIA Jetson Nano, Apple M1 Mac mini.

**Recommendation (summary):** put the **Jetson Orin Nano Super Developer Kit (8 GB)** on the robot. The 2019 "Jetson Nano" is not a candidate anymore; Orin Nano is its current replacement, and the Super firmware upgrade (December 2024) raised it to the performance class we need at the same USD 249 price. Keep a **Raspberry Pi 5** as the engineering fallback and as the rolling-testbed brain in January. Use an **M1 (or newer) Mac mini**, if the team already owns one, as a *home edge node* on the Wi-Fi network for a larger model and nightly memory consolidation, never on the robot.

## Decision update, 2026-11-06

On 2026-11-04 the budget was set at USD 1,000 to 2,000 and the plan briefly moved to a Raspberry Pi 5 with the planner on a laptop. On 2026-11-06 the team rejected that: a Pi 5 runs a 1.5B model at about 8 to 15 tokens/s, so speech, identity and a useful local language model cannot meet the 2 s response target, and depending on a laptop over Wi-Fi breaks the "works offline" requirement. **The Jetson Orin Nano Super is the on-robot computer.**

Jetson-class options checked on 2026-11-06:

| Option | Price | Local LLM | Verdict |
|---|---|---|---|
| **Jetson Orin Nano Super Developer Kit 8 GB** | about USD 249 (Amazon, mid-2026; some retailers higher) plus about USD 25 for an NVMe SSD | NVIDIA reports Llama 3.2 3B at about 43 tokens/s and Qwen 2.5 7B at about 22 tokens/s (INT4, Super mode) | **Chosen.** Best tokens per dollar, full CUDA and ROS 2 support |
| Raspberry Pi 5 + AI HAT+ 2 (Hailo-10H) | about USD 210 | Hailo model zoo lists every LLM under 10 tokens/s; about 1.7B ceiling, 2,048-token context | Not equivalent |
| Jetson Orin NX 16 GB module + carrier | about USD 600 or more | Twice the memory | Over budget; upgrade path only |

Budget effect (revised 2026-11-29): the Jetson is not in the USD 1,000 budget. It is on a loan request, and buying the kit with an SSD would add about USD 275, which would go to the top of the seed-money request (requirements.md section 4.5). If no loan comes through, the no-cost fallback is a Raspberry Pi borrowed from the department on the robot with a team laptop doing the heavy computing over Wi-Fi; that is the arrangement set aside on 2026-11-06 for the 2 s response target, so the target has to be measured again if it comes to that. Borrow before buying: ask the department and capstone advisors, since the 2025 wildfire-detection drone capstone ran on a Jetson Orin Nano. Keep the OAK-D running object and face detection on its own chip so the Jetson's 8 GB stays free for speech, the language model and SLAM.

Figures below are from vendor datasheets and published community benchmarks as of late 2026 and are marked where they should be re-verified before the final report.

---

## 1. What the host has to do

| Workload | Model class | Budget per request | Why it matters |
|---|---|---|---|
| Wake word | openWakeWord, tiny CNN | always on, under 1 percent CPU | battery life |
| Speech to text | Whisper small or base (faster-whisper / whisper.cpp) | under 0.7 s for a 4 s utterance | PR-11 2 s response |
| Request understanding | 4B to 8B instruction LLM, 4-bit, constrained to the skill menu | first token under 0.5 s, 15+ tokens/s | PR-11 |
| Memory retrieval (RAG) | 384-d or 768-d sentence embedding + vector search over 10k chunks | under 200 ms | PR-12 |
| Face recognition | RetinaFace / SCRFD detector + ArcFace embedding | under 100 ms per frame at 10 fps | PR-10 |
| Speaker recognition | ECAPA-TDNN embedding on 3 s audio | under 300 ms | PR-9 |
| Object detection + depth | YOLOv8n/11n on OAK-D RGB, depth from OAK-D's own chip | 10 fps | FR-9 |
| SLAM + navigation | RTAB-Map or Nav2 with depth | continuous, 1 to 2 CPU cores | FR-2 |
| Text to speech | Piper | under 300 ms | PR-11 |

Everything above must fit in memory at the same time. A rough resident-set budget: OS and ROS 2 1.5 GB, LLM 4B at Q4 about 3 GB (8B at Q4 about 5.5 GB), Whisper small 0.5 GB, face and speaker models 0.4 GB, YOLO 0.2 GB, SLAM 0.8 GB, embeddings and vector index 0.3 GB. **About 6.7 GB with a 4B model, about 9 GB with an 8B model.** That number decides most of the trade.

Real-time gait and arm control are not on this host. They run on the safety MCU, so the host's job is "think and perceive", not "balance".

---

## 2. The candidates

### 2.1 Raspberry Pi 5 (16 GB) with AI HAT+

| Item | Value |
|---|---|
| CPU | 4x Arm Cortex-A76 at 2.4 GHz |
| GPU / accelerator | VideoCore VII (no general ML use); AI HAT+ adds a Hailo-8 (26 TOPS INT8) or, on the newer AI HAT+ 2, a Hailo-10H (about 40 TOPS, can run small LLMs) over PCIe 2.0 x1 |
| Memory | 16 GB LPDDR4X, about 17 GB/s |
| Power | 5 to 12 W typical, 25 W max with HAT |
| Price | USD 120 (16 GB) + USD 70 to 130 for an AI HAT+; department has Pis to loan |
| OS / ecosystem | Raspberry Pi OS or Ubuntu, ROS 2 fine, huge community, GPIO and CSI camera on board |

Where it falls short: LLM inference on the A76 cores runs a 4B Q4 model at roughly 3 to 5 tokens/s and an 8B at about 2 tokens/s, so a 40-token confirmation takes 8 to 20 s against a 2 s target. The Hailo-8 is a vision accelerator and does not run LLMs; the Hailo-10H does, but public numbers for 4B-class models are in the 5 to 10 tokens/s range and the toolchain is young (re-verify). Whisper small on CPU is 2 to 3x slower than real time. Face recognition on the Hailo is fine. The memory bandwidth (17 GB/s) is the structural limit: LLM decode speed is bandwidth-bound.

What it is good for: the January rolling testbed, the dock controller, or as a second board handling microphone, LEDs and the 5G modem if the Jetson's USB and PCIe lanes run out.

### 2.2 NVIDIA Jetson Orin Nano Super Developer Kit (8 GB)

| Item | Value |
|---|---|
| CPU | 6x Arm Cortex-A78AE at up to 1.7 GHz |
| GPU | 1024-core Ampere with 32 Tensor Cores, 67 INT8 TOPS (sparse) in Super mode |
| Memory | 8 GB LPDDR5, 102 GB/s |
| Power | 7 to 25 W configurable |
| Price | USD 249 dev kit; NVIDIA education discount and loaner programs exist |
| OS / ecosystem | Ubuntu 22.04 + JetPack 6, CUDA, TensorRT, TensorRT-LLM, Isaac ROS, ROS 2 Humble official; CSI x2, USB 3.2, PCIe M.2 for NVMe and 5G modem, 40-pin GPIO |

Measured class of performance (NVIDIA Jetson AI Lab and community, re-verify on our unit): Llama 3.1 8B at INT4 about 19 tokens/s; 3B to 4B models 30 to 45 tokens/s; Whisper small via TensorRT faster than real time by 5x or more; YOLOv8n at 100+ fps; ArcFace and ECAPA embeddings in tens of milliseconds. ROS 2 and Isaac ROS give us visual SLAM and Nav2 with GPU acceleration.

Where it falls short: **8 GB unified memory** is shared between CPU and GPU, and about 1 GB goes to the OS. The 8B-model stack (about 9 GB) does not fit; the 4B-model stack (about 6.7 GB) fits with margin only if we are disciplined (no desktop GUI, swap on NVMe for spikes). The CPU is weaker than the Pi 5's per core, so pure-CPU ROS nodes need care. No Wi-Fi on the board itself (M.2 card included in the dev kit).

Upgrade path with the same software: Jetson Orin NX 16 GB module (about USD 600 to 700 with carrier, re-verify) if memory becomes the wall. That is the only reason to keep the budget line open.

### 2.3 Apple Mac mini M1 (16 GB)

| Item | Value |
|---|---|
| CPU / GPU / NPU | 8-core CPU, 8-core GPU (about 2.6 TFLOPS FP32), 16-core Neural Engine (11 TOPS) |
| Memory | 8 or 16 GB unified, 68 GB/s |
| Power | about 7 W idle, up to 39 W; **internal 100 to 240 V AC power supply only** |
| Price | discontinued; used 16 GB units USD 300 to 450; a new M4 Mac mini 16 GB is USD 599 |
| Size and mass | 197 x 197 x 36 mm, 1.2 kg |
| OS / ecosystem | macOS; llama.cpp and MLX run 8B Q4 models at about 20 to 25 tokens/s; Whisper fast; no CUDA; ROS 2 on macOS is unsupported in practice; no GPIO, CSI, CAN or PCIe; Asahi Linux runs but without GPU or Neural Engine acceleration |

Where it falls short on the robot: it needs an inverter or a risky internal DC conversion mod to run from a 6S battery; it is a 1.2 kg aluminum brick with no mounting features and no vibration rating; the sensor and bus interfaces we need (CSI, CAN, GPIO) do not exist, so a second board is required anyway; and ROS 2, Isaac, and the whole perception toolchain are Linux-first. Its LLM throughput is good, slightly better than the Orin Nano Super for 8B models, which is exactly why it makes a good home edge node rather than a robot brain.

Where it is strong: as a **house server** on Wi-Fi. A 14B model at Q4 fits in 16 GB and gives better multi-step planning than anything on the robot; nightly memory consolidation (dedupe, summarize, decay) and the caregiver app backend can run there. If the team already owns one, this costs USD 0.

---

## 3. Weighted decision matrix

Scores 1 (poor) to 5 (excellent). Weights reflect the Expo demo and the 7-month schedule.

| Criterion | Weight | Pi 5 + AI HAT+ | Jetson Orin Nano Super | M1 Mac mini (on robot) |
|---|---|---|---|---|
| LLM response time (PR-11) | 20 | 2 | 4 | 5 |
| Memory headroom for the full stack | 15 | 5 (16 GB) | 3 (8 GB) | 4 (16 GB, but a second board still needed) |
| Vision and speech acceleration | 15 | 3 | 5 | 3 |
| Robot integration: power, mass, buses, mounting | 15 | 5 | 5 | 1 |
| ROS 2 and robotics software ecosystem | 15 | 4 | 5 | 1 |
| Cost against the budget | 10 | 5 | 4 | 3 |
| Schedule risk and team familiarity | 10 | 4 | 4 | 2 |
| **Weighted total (max 500)** | | **380** | **430** | **275** |

Weighted scoring: Pi 5 = 2x20 + 5x15 + 3x15 + 5x15 + 4x15 + 5x10 + 4x10 = 40 + 75 + 45 + 75 + 60 + 50 + 40 = 385 (rounded above). Jetson = 80 + 45 + 75 + 75 + 75 + 40 + 40 = 430. Mac mini = 100 + 60 + 45 + 15 + 15 + 30 + 20 = 285 (rounded above).

The Jetson wins on the criteria that decide whether the demo feels responsive; the Pi wins only on memory and price; the Mac mini loses on everything that makes it a robot part.

---

## 4. Recommended architecture

```
On the robot
  Jetson Orin Nano Super 8 GB  ........ agent, memory, identity, perception, ROS 2 skills
      |  CAN/UART heartbeat
  Safety + real-time MCU (Teensy 4.1 / STM32)  ........ gait, arm, E-stop, limits
  (optional) Raspberry Pi 5  ........ mic array, LEDs, 5G modem, dock logic, if Jetson I/O runs short

In the home (optional, Wi-Fi)
  Edge node: any Linux box or the team's Mac mini  ........ 14B planner, nightly memory consolidation, caregiver app backend

Cloud (optional, Verizon 5G)
  Hosted LLM API for hard multi-step plans when the edge node is unreachable; never receives biometrics
```

Model choices on the Jetson (swap freely, the skill menu is the stable interface): Qwen2.5-3B-Instruct or Llama-3.2-3B-Instruct at Q4 for request understanding; bge-small-en-v1.5 for embeddings; Whisper small (TensorRT); SCRFD + ArcFace (InsightFace) for faces; ECAPA-TDNN (SpeechBrain) for voices; YOLO11n for objects; Piper for speech.

## 5. Memory budget on the Jetson (to be measured in week 1)

| Component | Target RSS |
|---|---|
| Ubuntu (no GUI) + ROS 2 core + Nav2 | 1.5 GB |
| LLM 3B to 4B at Q4 (TensorRT-LLM or llama.cpp CUDA) | 2.5 to 3.0 GB |
| Whisper small (TensorRT) | 0.5 GB |
| Face + speaker models | 0.4 GB |
| YOLO11n (TensorRT) | 0.2 GB |
| RTAB-Map / SLAM | 0.8 GB |
| Embeddings + vector index + SQLite | 0.3 GB |
| Headroom | 0.5 to 1.0 GB |
| **Total** | **6.7 to 7.7 GB of 8 GB** |

If the measured total exceeds 7.5 GB: drop to a 1.5B to 2B model for the local skill menu, push planning to the edge node, or move SLAM to the Pi. If that is still not enough, the Orin NX 16 GB swap keeps all software unchanged.

## 6. Things to verify before the final report

1. Tokens per second for the chosen model on our Jetson in Super mode (25 W) and at 15 W.
2. Whether JetPack 6.2+ and the dev kit's M.2 slot accept the Verizon-certified 5G module we get (likely a USB module instead).
3. Hailo-10H LLM numbers on the Pi 5, in case the Pi fallback has to carry the demo.
4. Real idle and active power of the Jetson in our enclosure for the 45-minute endurance target (PR-4).
5. Whether a department-loaned Jetson is available (handbook section 5.2 FAQ 3 lists Arduino, Raspberry Pi and sensors; ask about Jetson).
