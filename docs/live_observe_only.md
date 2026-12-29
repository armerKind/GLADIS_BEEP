# P1: Canonical live observe-only seam

This is host-verified source, not a powered test or a deployment. The CLI has
no motion, posture, mission bias, start/cancel, or audio write path. The local
bridge and its independently scoped operator remain responsible for motion.

## State and recovery

- **Stationary:** valid boot/map/LiDAR and no active lease. If the bridge reports
  a prior mission, it must be stopped and have a verified terminal receipt.
- **Attached:** exact reported mission and lease match the active bridge lease.
  This is observation of an existing local owner, not admission of a skill.
- **Awaiting release:** the exact bound mission is still reported, but the
  active slot is empty and readback says stopped. The observer retains its
  binding until it sees a terminal result, `stop_confirmed`, and the exact
  `release_id`. If a terminal receipt is already present on entry, the next
  read must match it. Polling again never sends a stop or restarts the gait.
- **Hold:** unresolved owner replacement, missing or inconsistent readback,
  unverified sensors/map, map revision/epoch or boot change, or inconsistent
  storage. The CLI reports `hold_unverified` and exits nonzero. An occupancy
  snapshot refresh alone is not a map revision change. Do not repair/rebind a
  torn session by deleting a journal tail or overwriting its checkpoint.

Use a dedicated local output directory. A process fence permits one observer
writer per directory. The `ObserveOnlySupervisor` writes the existing
`EventEnvelope` journal and `CombinedCheckpoint` (including live phase, map,
pending receipt and journal seal). `AgentSession` and `GoalCoordinator` are
saved together; the journal and checkpoint are **not** one atomic transaction.
Restart reloads the same session and reconciles before writing anything. A
missing prior owner is not a release. Pending producer work is not replayed.
Legacy fixture and moving-eyes checkpoint formats are not silently migrated.

## Optional producers (host composition only)

The CLI starts with no camera or model provider. LiDAR summaries are passive
and distinct from perception, and the CLI has no microphone or speaker path.
Host callers can inject consented, unowned speech evidence as an `EventEnvelope`
(no raw audio or transcript) and use `ProducerFactories` for optional producers.
A camera factory receives only a bounded JPEG GET capability with local
brightness/variance validation; camera request timing is approximate and no
metric pose is inferred. `--no-cloud-vision` prevents constructing camera and
vision-strategy producers; a separately injected nonvision strategy does not
receive restored visual world data. Factories are trusted composition hooks,
not a sandbox for third-party code or permission to upload images.

- `--hermes-strategy` uses an isolated, tool-free `hermes chat` one-shot turn
  with `openai-codex`, not a resumed Telegram chat or a second durable goal
  store. The default Codex model is `gpt-6.2-sol`; `--hermes-model` and
  `--hermes-profile` select the turn only and do not rewrite Hermes settings.
  The text prompt uses bounded journal-linked evidence, and goal admission
  stays with the supervisor. `--memory-file` optionally sends a bounded
  excerpt of confirmed speech memory; no visual-trait fields are sent and
  the file is not written. An ambiguous Hermes exit quarantines that adapter
  for the run, rather than retrying a potentially active remote turn.
- `--gemini-er2-camera` permits one locally screened JPEG per snapshot to the
  Gemini `generateContent` inference API. This is separate from BEEP's read-only
  HTTP interface. It uses `gemini-robotics-er-2-preview`, honors a compatible
  `BEEP_EYES_MODEL` override, and resolves `GEMINI_API_KEY` or `GOOGLE_API_KEY`
  only when the camera factory is enabled. No tools or action intent are
  accepted. The streaming preview is not a REST override; a future Live API
  analyzer can implement the same `analyze_frame` contract.
- The flags are independent. `--no-cloud-vision` rejects the camera flag and
  leaves Codex with LiDAR, consented speech and optionally speech memory.
  Opting in to the camera does **not** make a lens visibility check a consent
  check. Only enable image transfer in an authorized setting under applicable
  [provider terms](https://ai.google.dev/gemini-api/terms). Neither provider was
  called during offline verification.

Workers only return data; they never read or write the session or mission
lifecycle. At most one strategic request runs at a time; the newest pending
window replaces older ones. A timed-out job keeps its slot until it exits,
without blocking the observation polls. Completion is admitted on the canonical
writer only after checking current ownership, boot/map, journal evidence, goal
revision, window age, and duplicate identity. Producer errors are counted
without including media or provider error contents in status output.
