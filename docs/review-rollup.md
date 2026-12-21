# LabAvatar rollup review

Task: `r-rec-rollup` (colleague, final rollup of project `p-reconcile`)

## Delivered

- **LabAvatar library** (C++20, CMake project `LabAvatar`,
  target `LabAvatar::LabAvatar`):
  - `RcsfMapping` + generated `RcsfMappingData.inc` from
    `reference/LabRCSF` commit `f6c3ea8a00d4901496326b4a6fe6a24913a563c6`
    (94 canonical rows; 56 VRM / 70 Momentum mappings; stdlib-only generator
    with `--check`; CC BY-SA 4.0 attribution/share-alike).
  - `RigModel` deterministic classification: anatomical VRM humanoid bones
    (including VRM 0.x thumb-intermediate aliases) → Momentum anatomical
    `Character` (skeleton/limits/contacts/collision/masses, 22 body controls /
    66 params); rigid extras (`_end`, `J_Adj_*`) and structural nodes rigidly
    parented; accessory roots (`J_Sec_*`/`HairJoint*`) and descendants grouped
    into Hair/Skirt/Sleeve/Bust/Other chains with rest-relative driver links;
    fail-safe unknown nodes → `RigidExtra`.
  - `ReconciledPose`: base/target `PoseBuffer` + live composite over
    source-VRM-indexed transforms; Momentum anatomical transforms authoritative;
    accessory roots explicitly driven `MomentumDriver * rootRestRelative`;
    Kawaii outputs accepted only for accessory descendants (roots/anatomical
    rejected/counted).
  - `AccessoryPhysics`: one Kawaii `PhysicsNode` per accessory group with
    `rootBone`/`additionalRootBones`, per-group profiles, ground collision,
    fixed substepping; deterministic stepping; `--no-physics` base-only compare.
  - `Diagnostics`: counts/chains/regions/invariants/probe formatter covering
    anatomical authority, root follow (translation/rotation), face/eye and
    anatomical rigidity, accessory root motion, rejected outputs.
- **LabGL demo** `rig_demo_gl` / `rig_demo_mtl` (examples): reuses
  `MomentumLib/examples/vrm_character.*`/`vrm_renderer.*` by source path;
  modes `rest`, `pose`, `balance`, `motion`, `--no-physics`, deterministic
  `--time` pre-roll, `--still` captures, `--probe` text report; diagnostic
  overlay (category colors, driver→root links, rest ghost, workspace
  targets/CoM/contacts; `V/B/X/G/0–3/M` controls, no new font dependency).
- **Tests:** 6/6 CTest pass (`test_rcsf`, `test_rig`, `test_physics`,
  `test_diagnostics`, `test_regression`, optional `test_rcsf_drift`).
- **Docs/provenance:** user-facing docs (charter, architecture, abstraction,
  demo, test report, phase reviews, `README.md`), plus
  `PROVENANCE.md`, `THIRD_PARTY/LabRCSF.md`, `LICENSE`; historical survey,
  layout, audit, verification, and original docs index records retained in the
  todo9 review ropes (`r-rec-survey`, `r-rec-verify`, `r-rec-rollup`); root
  `README.md` updated with LabAvatar index and measured results; 10 reference
  captures including clean/overlay grids under `docs/captures/`.

## Verification evidence

- Reference VRM (`Victoria_Rubin.vrm`, not committed): 167 nodes → 54
  anatomical (22 parameterized), 14 rigid extras, 6 structural, 25 accessory
  roots, 68 simulated accessory descendants, 25 chains (13 hair/6 skirt/4
  sleeve/2 bust), 74 Momentum joints, 66 params.
- All 7 diagnostic invariants PASS in rest/pose/balance/motion and
  `--no-physics`; anatomical authority/root-follow/face-eye rigidity errors ≤
  ~3e-16 (root follow = 0); accessory motion ~0.14–0.15 m with physics, 0 with
  `--no-physics`; rejected outputs 0. Prior facial/eye melt/droop regression is
  structurally prevented (regression test + captures).
- Pose solve 0.35 ms/8 iters/0.0463 m; balance 0.46 ms/7 iters/0.0983 m,
  contacts=2, CoM error 0.0347 m, support error 0.0042 m.
- Repeated captures byte-identical; 1–5 s pre-roll stable/bounded; fresh core
  and standalone examples builds warning-free; MomentumLib 6/6 and
  KawaiiPhysicsLib 8/8 tests pass unchanged; no new runtime dependencies,
  machine-specific paths, or committed VRM; LabRCSF checkout clean and drift
  check OK.

## Reviews

- `review-survey`: pass
- `review-create`: pass (follow-ups addressed in demo/verification)
- `review-demo`: pass (verification follow-ups addressed)
- `review-verify`: pass

## Residual/deferred (documented, non-blocking)

- Overlay labels are color/line/cross + terminal probe (~no font dep); Metal
  readback caveat inherited from LabGL; headless timings only.
- Accessory naming policy configurable later; non-uniform VRM rest scale
  averaged; full-body rigid-body ragdoll and Ozz binding out of scope.
- VRM asset is supplied at runtime (`--vrm` / `LABAVATAR_DEMO_VRM`); not
  redistributed.

## Verdict

**ship** — `p-reconcile` reconciles KawaiiPhysicsLib and MomentumLib as
specified, fixes the melt/eye-droop ownership failure, and provides a verified
diagnostic overlay and evidence trail.

## Post-rollup extension (user-requested tuning and interaction)

- Added VRM spring-bone metadata parsing (`examples/vrm_spring.*`, stdlib-only
  reader for `VRM.secondaryAnimation` and basic `VRMC_springBone`) mapped per
  accessory group to Kawaii stiffness/damping/radius, replacing hard-coded-only
  profiles; reference VRM 16 spring groups → Hair 0.198, Skirt 0.175, Sleeve
  0.175, Bust 0.262 Kawaii stiffness.
- Added `AccessoryPhysics` live group stiffness/damping/radius setters and
  seeded procedural wind strength (`setWindStrength`), verified by new
  `test_physics` case + headless probes.
- Added LabGL physics panel (wind strength, hair stiffness, skirt stiffness
  sliders using LabGL Slug font + immediate-mode helpers adapted from Sankey's
  UI kit) and view-plane click-drag of the reach constraint target in
  pose/balance modes (LabCamera ray/plane intersection, live re-solve; same
  re-solve path verified headlessly via `--target`).
- Re-verified all modes at 1–5 s pre-roll (7/7 invariants PASS, 0 FAIL), wind
  sweep, stiffness overrides, moved target, deterministic captures (12 stored
  captures including wind/target overlay examples); updated `demo.md`,
  `test-report.md`, `architecture.md`, `PROVENANCE.md`,
  `README.md`, root `README.md`, captures and grids; historical
  verification/audit records updated in the `r-rec-verify` todo9 review rope.

