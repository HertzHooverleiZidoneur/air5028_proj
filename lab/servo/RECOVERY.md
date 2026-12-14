# Tool-drop recovery prototype (not a general-purpose recovery controller)

This branch implements one physical failure class: a temporary loss of gripper
closure during supply-arm tool transport. It does **not** add randomized arm
initial poses, another student's sensing fault, or recovery for rotor/lockring
parts. The base seven-stage runner remains the default.

## Run

With the existing simulation environment (MuJoCo 3.12.0):

```sh
# macOS: MUJOCO_GL=glfw PYOPENGL_PLATFORM=darwin
# Linux: use the project's normal EGL configuration
python lab/servo/recovery_run.py runs/recovered --seed 30
python lab/servo/recovery_run.py runs/disabled --seed 30 --no-recovery
python lab/servo/recovery_run.py runs/no-fault --seed 30 --no-fault
python tools/test_tool_recovery.py
python tools/check_recovery_batch.py runs/recovery-batch --seeds 30 31 32
```

The entry point refuses to overwrite existing output. Non-success exits 1.
`drop` in the old runner still means image dropout, not tool drop.

## Implementation and interface

- `drop_fault.py`: plant-side actuator command override for 0.72 s, with a seeded
  delay in [0.48, 0.78] s after transport begins. Only the gripper command changes;
  tool qpos/qvel, gravity, friction and collision are never reset. This models
  closure loss, **not** a physically detailed motor or friction failure.
- `recovery_run.py`: opt-in station adapter, continuous 20 ms pad sampling during
  the monitored transport leg. Bilateral contact loss persisting 100 ms interrupts
  the motion and holds encoder position. The policy never reads the injector flag.
- `tool_recovery.py`: sensor-only state machine: retreat, bounded visual search,
  confirm separation, enumerate handle grasps, approach, close, lift verification,
  turn upright, return `RECOVERED` to the assembly workflow. Missing vision alone
  is not classified as a drop. Two attempts and finite search timeout.
- `recovery_vision.py`: RGB-D neutral-metal geometry fit when the socket is upside
  down and its coloured top markers are hidden. Ring rim estimates position;
  handle PCA estimates direction. The lift-only position check keeps the previous
  observed orientation as a hint; it does not independently remeasure that angle.
- `flow.py`: optional hooks for tool transport and post-recovery handoff. Normal
  `Station` instances still execute the original path. Recovery uses the actual
  tool yaw when handing over, withdraws the inverted donor along the handle,
  re-levels the receiver and resets the empty donor arm physically before bracing.
- `observe.py`: preserves RGB on Frame and allows an explicit tilt limit only for
  re-leveling; normal socket acceptance remains 0.980 and fitting residual 0.6 mm.

`RecoveryResult`: status, holder, estimated position, attempts, reason. The saved
result returns `UNRECOVERABLE` on a pre-recovery failure. If recovery succeeds but
later assembly fails, `RECOVERED` describes only the subtask; the overall `passed`
and independent settled-state check still determine task success.

There is an explicit 3-D recovery bay and calibrated clearance/verification
regions. Grasp positions are calculated from fresh RGB-D, not a hard-coded drop
position. Approach candidates are sampled for IK and static/robot collisions.
**This is not continuous collision-free planning for every recovery segment.**
The fault injector is simulator-side; the policy sees only poses fitted from
rendered RGB-D, encoder kinematics and pad-normal loads. Ground truth is reserved
for dynamics and the post-run auditor.

## Acceptance and limitations

Development failures are retained under `runs/tool-recovery/`: inverted-tool
recognition, tool-rest clearance, wrist winding, donor withdrawal and
landing-yaw-dependent transfer all required corrections. The final controller
normalizes heading in a high clearance region, uses the measured 3-D tool plane
for upright grasps, withdraws the donor along the handle, and returns the empty
supply arm to a ready posture physically (not by rewriting qpos).

Final source-matched comparison is in `runs/tool-recovery/accepted/`. Seeds
30–32 are development/regression cases, **not an unseen-set success guarantee**.
The source and asset assumptions remain calibrated to this workbench.

Seed-30 demonstration: physical release ~64.19 s, pad detection ~64.29 s,
visual drop confirmation ~66.75 s, lift verified ~72.59 s, orientation recovery
~91.78 s, ready to brace ~121.61 s, seven-stage completion ~168.57 s. The free
body falls about 116 mm; post-run position error at relocalization is ~0.23 mm.
The recovery subsystem takes ~27.48 s; full run adds ~46.29 s versus no fault.

Seven sensor-policy unit tests cover recovery, disabled control, bounds, missing
vision, unreachable path, retry cap and a command-only fault. Original archived
verifier, 48-command sensor replay and a fresh seed-30/drop base-controller run
pass. These are not evidence of general drop robustness.

Additional timing stress cases use seed 30 at delay 0.50 / 0.76 s: early release
fails the stationary/visible search timeout, later release completes. All are
reported, not silently discarded. A more general landing-pose search and
collision-checked recovery planner remain future work. This implementation is
not certified for physical robots. Recovery is only monitored on the scoped
supply-tool transport leg, not arbitrary stages or new losses during flipping.

## Videos

Install `imageio-ffmpeg` only for video export (not required for robot control):

```sh
python tools/render_recovery.py runs/recovered runs/recovered.mp4
```

Local deliverables in `runs/tool-recovery/deliverables/`:
- `tool-drop-recovery-full.mp4`: full uninterrupted seed-30 trajectory, 1x,
  ~2 min 49 s, no robot-state reset or successful-fragment stitching.
- `tool-drop-recovery-highlight.mp4`: clearly separate excerpt, simulation
  t=61–124 s, showing drop, regrasp, flip, handoff and readiness to resume.
- `tool-drop-no-recovery.mp4`: same seed/fault, recovery disabled, excerpt.

Video is re-rendered from actual saved simulation states at 12 Hz, not screen
capture or re-executed dynamics; event/time overlays come from the same run.
No AI narration is included. This remains AI-assisted prototype/reference work,
not content to submit directly in violation of the course's authorship rules.

### Final measured comparison (2026-12-14)

| Condition | Seed 30 | Seed 31 | Seed 32 |
|---|---|---|---|
| No injected fault | PASS | PASS | FAIL at S7 ring-pose consistency |
| Same physical release, recovery disabled | STOP after detection | STOP after detection | STOP after detection |
| Same physical release, recovery enabled | PASS | PASS | PASS |

All three recovery-enabled runs passed independent settled-state, turn and
axial-travel checks. They are tuned regression seeds, not a formal ten-trial or
unseen benchmark. Recovery subsystem duration: 27.48 / 10.78 / 27.48 s. No-fault
runs raised no drop alarms; three injected releases were detected with ~108 ms
pad-loss latency. Post-run optical relocalization errors were ~0.23 / 0.07 /
0.21 mm. Whole-task success and successful failure detection are reported
separately: recovery-disabled runs are **not** task successes.

Sampled collision review: zero inter-arm collision frames in all three successful
runs; zero non-gripper/wheel frames for seeds 30 and 31. Seed 32 has one frame
with approximately 0.0083 mm wrist/tire penetration while entering the
verification region. Thus do not claim strict zero-contact safety across all
seeds. The seed-30 demo has zero such contacts in its recorded states.

A 0.50 s release-delay stress case fails the stationary-landing search timeout;
a 0.76 s delay completes the task. This is a bounded prototype, not arbitrary
pose/fault-time recovery. All exploratory failures remain saved. A no-fault
seed-32 downstream failure is also retained, rather than changing unrelated
assembly acceptance thresholds to obtain a perfect table.

Final manifest: `runs/tool-recovery/accepted/manifest.json`.
Independent audit: `runs/tool-recovery/deliverables/acceptance-audit.json`.
