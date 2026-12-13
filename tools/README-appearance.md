# Lighting / texture A/B acceptance

The optical fixture now defaults to `BIKE_APPEARANCE=workshop`. Set
`BIKE_APPEARANCE=legacy` for the original appearance. This switch is inherited by
`run.sh`, batch subprocesses, replay and the Studio viewer. The old standalone
`lab/experiment.py` benchmark remains unchanged.

Scope: render-only XML changes (headlight, one key light + neutral fill, shadow
resolution, materials and four local albedo textures). RGB-D cameras now render
workshop shadows, rather than beautifying only the presentation video. Marker
colours, camera extrinsics/intrinsics, image noise, perception thresholds,
controllers, geometry, mass, inertia, joints, collision masks, friction and
actuators are not changed. Studio and replay no longer override the new headlight.

## Reproduction

Use the existing simulation dependencies and Python 3.12+; no network is needed
for textures. This branch was tested using MuJoCo 3.12.0 on macOS arm64, with the
GLFW renderer. On Linux use the existing EGL setup. Example for macOS:

```sh
export MUJOCO_GL=glfw PYOPENGL_PLATFORM=darwin
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
python tools/check_appearance.py --all-seeds
python tools/check_visual_runs.py runs/visual-paired --jobs 2
python tools/check_visual_runs.py runs/visual-cases --seeds 30 --cases normal offset
```

`check_appearance.py` compares all exposed non-render model arrays and all numeric
physics options, checks model object names, steps identical states, renders
four pairs of images from exactly the same archived qpos and camera, and feeds
454 newly rendered wrist observations to the **unchanged** estimator. This is
saved-state perception coverage, not a fresh autonomous trial.

`check_visual_runs.py` runs both profiles from loose parts, without checkpoint
input, for seeds 40–49 under the offset + two-frame dropout case. It checks seven
completed stages, independent settled-state acceptance and at least one audited
turn. Each fresh test directory has logs, results, states and a source/asset hash
manifest. It refuses to overwrite previous trials. Outputs are ignored by Git.

The source/asset manifest includes the new appearance module and textures; old
archived schedule hashes are not rewritten to pretend that old experiments were
run with new visuals. Use the paired acceptance runner for the new experiments.

## Limits

MuJoCo's raster renderer is not a path tracer: shadows are hard-edged and metal
highlights are an approximation, not ray-traced reflections. No new sensor
failure model, lighting randomization or physics simplification is introduced.
Different render backends can alter depth precision and thus numerical results;
the macOS driver reports limited reversed-Z depth precision. Compare before and
after on the same backend. A passing finite suite is not a proof for all seeds.

Local S5/S6 controls (these deliberately restart from the supplied S4 checkpoints):

```sh
python tools/check_visual_controls.py runs/visual-local-controls
python lab/servo/verify_optical.py
python lab/servo/sensor_replay.py lab/servo/evidence/sensor_40
```

`normal`, `offset` and `drop` should succeed. `opaque` must stop on missing visual
evidence; `free` must stop on no matching ring motion. A successful detection of
these deliberately introduced faults is not an end-to-end success trial.

After the paired runs finish, recompute the saved-state checks and sampled
inter-arm / non-gripper-wheel collisions rather than trusting only the controller
success flag:

```sh
python tools/audit_visual_runs.py runs/visual-paired runs/visual-cases
```

This collision review samples recorded states at approximately 12 Hz; it is not
continuous swept-volume collision certification. Headless `studio_scene.py`
checks replay compilation/interpolation under MuJoCo 4.1 separately from the
3.12 dynamics tests; it does not by itself test all native Studio UI controls.

On macOS, the existing caption compositor in `report.py` references a Linux-only
Noto CJK font path. The unchanged command-line caption export therefore needs
that font installation. Its six-stage image compositor was additionally tested
with a **test-only** substitution of a macOS CJK font; this branch deliberately
does not change the unrelated font-loading implementation.

## Verified local results (2026-12-13)

- Final paired fresh trials, seeds 40–49, offset + two-frame dropout: legacy
  **10/10**, workshop **10/10**, mean simulated duration 120.552 s / 120.433 s.
- Seed 30 normal / offset / drop: **3/3 per profile**.
- All 26 fresh final runs passed the independent saved-state assembly checks;
  sampled inter-arm and non-gripper/ wheel contact counts were zero.
- Five local controls per profile: normal/offset/drop succeed; opaque/free stop
  with the original expected error. **10/10 expected outcomes**.
- 419 non-render model arrays and numeric physics options unchanged. Seven
  matched states stepped for 20 steps each give exactly equal qpos and qvel.
- 454 re-rendered wrist observations across 11 recorded layouts: no marker-fit
  failures; maximum lateral offset error against the engine state < 0.074 mm.
- Original archived verifier passes; sensor-only replay matches all 48 commands.
- MuJoCo 4.1 replay check: all 1438 saved frames interpolate with zero saved-frame
  position error. No claim is made that native UI buttons were exercised.
- Legacy profile compared directly to main: 483 model arrays identical; nine
  RGB-D views had identical depth and RGB differences at most 1/255 from raster
  rounding. No camera or noise changes.

The first lighting candidate failed seed 42 at the existing final ring-pose
check. It was **not** accepted: ambient/fill light was revised, no controller or
threshold was changed, and the final entire paired suite was rerun. Exploratory
and failed records remain under `runs/visual-acceptance/`; they are not counted
as successful final trials. Finite regression coverage cannot guarantee all
possible random initial states or other renderer/driver versions.

Final paired logs and manifests: `runs/visual-acceptance/final-paired/`.
Additional cases: `runs/visual-acceptance/final-cases/`.
Final comparison images: `runs/visual-acceptance/v2-appearance/` (identical qpos,
camera, dimensions and framing in each pair; no image colour retouching).
