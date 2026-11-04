# Personal Memory and User Recognition Design

How V-AID knows who is talking, what it knows about them, and how it remembers tasks and preferences for several people in one household. Satisfies FR-10 to FR-22 and PR-8 to PR-13 in [requirements.md](requirements.md). Runs on the host chosen in [compute-host-selection.md](compute-host-selection.md).

Figures: [Figure 5, identity fusion and enrollment](diagrams/fig5-identity-fusion.svg); [Figure 6, memory stores and read/write paths](diagrams/fig6-memory-architecture.svg); [Figure 3, spoken-request data flow](diagrams/fig3-voice-request-pipeline.svg).

Design rule from the vision board: **the LLM itself does not retrain.** Learning means writing structured memories that are retrieved into the model's context on the next request. This keeps learning instant, inspectable, and deletable.

---

## 1. Identity: who is asking

### 1.1 Signals

| Signal | Model (on robot) | Output | When used |
|---|---|---|---|
| Face | SCRFD detector + ArcFace embedding (InsightFace), 512-d | cosine similarity to enrolled templates | whenever a face is in the OAK-D view, 1 to 3 m |
| Voice | ECAPA-TDNN speaker embedding (SpeechBrain), 192-d, on the 2 to 4 s after the wake word | cosine similarity to enrolled voiceprints | every spoken request |
| Context priors | who was recognized in the last 60 s, who is usually home at this hour, which room | small bonus to the matching candidate | tie-breaking only |

### 1.2 Fusion

Each enrolled person has several face templates (different angles, glasses on and off) and several voiceprints. For a request:

1. Compute face score `f` (best template match) and voice score `v` (best voiceprint match) for each person; missing signals count as 0.
2. Combined score `s = 0.6 f + 0.4 v` when both are present; the single available score otherwise, with a stricter threshold.
3. Decide: `s >= 0.70` and the margin to the runner-up `>= 0.10` means **identified**; `0.55 <= s < 0.70` means **probable**, the robot asks ("Is that you, Maria?"); below means **guest**.
4. Thresholds are calibrated on the enrolled set to hit PR-8 (95 percent true accept, 1 percent false accept) and PR-9; they are stored per deployment, not hard-coded.

Guest is the safe default. A guest can ask for simple things ("what time is it", "where is the owner") but gets no memories about anyone else and cannot change the owner's preferences.

### 1.3 Enrollment (opt-in, owner-initiated)

Owner says: "V-AID, this is my daughter Maria." The robot: asks Maria to look at it and turn her head slightly (captures 5 to 8 face templates), asks her to say two sentences (captures 2 voiceprints), stores a person record with `relationship_to_owner = daughter`, `tier = family`, and says it aloud so both can object. Enrollment is refused if the person says no. Tiers: **owner**, **family**, **caregiver**, **guest**. Caregivers get check-in and task rights but not owner preferences.

### 1.4 Privacy rules

- Embeddings and samples never leave the robot; the cloud planner receives names and tiers only, never images or audio.
- "V-AID, forget Maria" deletes templates, voiceprints, the person record, and every memory whose subject is Maria, then confirms (FR-13).
- Raw enrollment images and audio are deleted after templates are computed; only embeddings are kept.
- LED pattern shows when the camera stream is being shared with the caregiver app (IR-4).
- Report section on social impact should cite Illinois BIPA and the NIST face-recognition vendor test as the strictest reference points.

---

## 2. Memory: what it knows

### 2.1 Stores

Two stores on the main computer's SSD, both plain files so the team can inspect them:

**Structured store (SQLite).** Tables:

| Table | Key fields |
|---|---|
| `people` | id, name, relationship_to_owner, tier, enrolled_at, face_templates (blob), voiceprints (blob) |
| `objects` | id, canonical_name, aliases (per person: "my blue mug"), last_seen_pose, last_seen_at, usual_place |
| `places` | id, name, map_pose, room_type |
| `preferences` | id, person_id, key (hand_over_side, hand_over_orientation, approach_distance, speech_rate, ...), value, confidence, source_memory_id, updated_at |
| `tasks` | id, person_id, request_text, skill, args, outcome (success / failed / corrected), started_at, ended_at |
| `memories` | id, subject_person_id, audience (owner / family / caregiver / self / all), text, kind (fact / preference / episode / correction), confidence, source, created_at, last_used_at, embedding_id |

**Vector index (sqlite-vec or LanceDB).** One row per memory chunk: 384-d bge-small embedding of the memory text, filtered by `subject_person_id` and `audience` at query time. Ten thousand chunks is about 15 MB; retrieval is a few milliseconds (PR-12 has 200 ms of margin for the embedding step).

### 2.2 Write path (after every task and every conversational turn)

1. The task record is written regardless.
2. A small extraction prompt runs on the local LLM over the transcript and task result: "List new facts, preferences, corrections, and object locations as JSON with subject, kind, confidence." Example outputs: `{"kind":"preference","subject":"Maria","text":"Prefers objects handed over handle first","confidence":0.9}`, `{"kind":"fact","subject":"owner","text":"TV remote now kept on the couch","confidence":0.8}`.
3. Each item becomes a `memories` row with an embedding; preferences also update the `preferences` table; object locations update `objects.usual_place`.
4. Conflicts: a newer correction with confidence at or above the old value replaces it; the old row is kept with a `superseded_by` link so "why do you think that" can be answered.
5. Audience defaults: a memory is visible to its subject and to the owner; family memories are visible to family; guest statements are visible to the guest and the owner only.

### 2.3 Read path (RAG before planning)

Given speaker `P` (from identity) and request text `R`:

1. Build the query: `R` plus the speaker's name and tier.
2. Retrieve: top 8 memories by hybrid score (BM25 over text + vector similarity) with filter `audience allows P`, boosted by recency and `last_used_at`; plus all `preferences` for `P`; plus `objects` rows whose aliases match words in `R`.
3. Assemble the LLM context in a fixed template: system rules, skill menu, speaker card (name, tier, relationship), retrieved preferences, retrieved memories with dates, current map summary (rooms, robot pose), then the request.
4. The LLM returns one skill call as JSON (FR-15). The executor validates arguments against the map and object tables before anything moves; the robot speaks the interpreted request (FR-16).

Example context for "bring me the 10 mm wrench" from the owner:

```
Speaker: Owner (tier owner)
Preferences: hand_over_orientation=handle_first (0.9, 2027-02-03); approach_distance=0.6 m (0.8)
Memories:
  [2027-02-10] 10 mm wrench last seen on the workbench, pegboard side (0.85)
  [2027-01-28] Owner calls the small combination wrench "the ten"
  [2027-02-09] Fetch of the wrench succeeded; owner said "thanks"
Objects: wrench_10mm aliases {"the ten"}; usual_place = workbench
Request: "bring me the 10 mm wrench"
-> {"skill":"fetch","object":"wrench_10mm","deliver_to":"speaker","handover":"handle_first"}
```

### 2.4 Consolidation (nightly on the dock, or on the edge node)

- Deduplicate near-identical memories (cosine above 0.95).
- Summarize episodes older than 30 days into one fact per object and person.
- Decay confidence of unused facts slowly; delete below 0.2.
- Rebuild the vector index.

### 2.5 Multi-user behavior to demonstrate

| Scenario | Expected behavior |
|---|---|
| Maria (family) asks for "my mug" | resolves to Maria's alias, not the owner's mug |
| Owner tells the robot the remote moved | next request from anyone with access uses the new place |
| Guest asks "what does the owner like" | "I can't share that" |
| Caregiver checks in over 5G | robot announces it, LEDs show streaming, memory logs the check-in with subject = owner, audience = caregiver + owner |
| Owner says "forget Maria" | everything about Maria is gone; a later visit treats her as a guest |

---

## 3. Models and resources (Raspberry Pi 5 baseline; Jetson if fitted)

| Function | Model | Size | Latency target |
|---|---|---|---|
| Wake word | openWakeWord | 1 MB | always on |
| ASR | Whisper base on the Pi 5 CPU (small, TensorRT, on a Jetson) | 0.2 GB | about 1 s per 4 s, verify |
| Face | SCRFD detection on the OAK-D's own chip; ArcFace embedding on the OAK-D or the Pi 5 | 0.1 GB | under 100 ms per face |
| Voice | ECAPA-TDNN | 0.1 GB | under 300 ms |
| Embeddings | bge-small-en-v1.5 | 0.1 GB | under 30 ms |
| LLM, planner | Qwen2.5-7B-Instruct Q4 on the edge node (laptop, Ollama) | on laptop | first token under 0.5 s |
| LLM, on-robot fallback | Qwen2.5-1.5B-Instruct Q4 on the Pi 5 (3B on a Jetson) | 1.5 GB | 8 to 15 tokens/s, verify |
| TTS | Piper | 0.1 GB | under 300 ms |

Cloud or edge planner (optional, FR-21): a larger hosted or edge-node model receives the same context minus biometrics, for requests the local model marks as "needs_plan" (multi-step, ambiguous). The local executor still validates every step.

---

## 4. Tests that prove it

1. **Identity accuracy:** 5 enrolled people, 3 distances, glasses on and off, 2 lighting levels, 20 trials each; report true-accept and false-accept (PR-8, PR-9).
2. **Guest default:** 3 unenrolled people; 0 of 60 trials may be identified as anyone.
3. **Preference recall:** tell a preference once, run 10 fetches; at least 9 apply it (PR-13).
4. **Scoping:** guest asks 10 questions about the owner; 0 memories leak (FR-20).
5. **Forget:** enroll, create 20 memories, forget, verify tables and index are empty for that person (FR-13).
6. **Latency:** 50 requests, measure speech-end to confirmation-start (PR-11) and retrieval time at 10k chunks (PR-12).

---

## 5. Open questions for the advisor

- IRB: does an Expo demo with enrolled teammates need a human-subjects protocol? (Likely exempt, but ask in Fall.)
- Whether the caregiver app may store any video off-robot, or only live-view.
- Whether to support a second language in ASR for the demo audience.
