# LabAvatar demonstration and diagnostic UI

Tasks: `rec-demo-overlay`, `rec-demo-pipeline`, `rec-demo-docs-captures`
(extended with VRM spring-rate mapping, physics sliders, wind, and constraint
dragging).

## Pipeline demonstrated

1. VRM skeleton → `RigSource` → `RigModel` using `RcsfMapping` (VRM/Momentum/
   canonical mapping) with deterministic anatomical/rigid/structural/accessory
   classification and chain/root/driver discovery.
2. VRM spring-bone metadata (`VRM.secondaryAnimation` for VRM 0.x,
   `VRMC_springBone` for VRM 1.0) is parsed by `examples/vrm_spring.*` and
   mapped per accessory group to Kawaii stiffness/damping/radius (fallback:
   library defaults). Reference VRM: 16 spring groups / 12 collider groups /
   28 colliders → Hair stiffness 0.198, damping 0.300, radius 0.0199; Skirt
   0.175/0.178/0.020; Sleeve 0.175/0.177/0.020; Bust 0.262/0.177/0.020
   (VRM stiffness 0.566/0.500/0.500/0.750 respectively).
3. Momentum anatomical rig: 54 anatomical humanoid bones + 14 rigid extras +
   6 structural nodes = 74 Momentum joints, 66 body rotation parameters
   (22 controls × 3) with MHR-derived anatomical limits/contacts/collision/masses. Eyes/face/jaw/fingers
   and `_end`/`J_Adj` helpers are Momentum FK only, never Kawaii-simulated.
4. Kawaii accessory chains: 25 accessory chains (`Hair`, `Skirt`, `Sleeve`,
   `Bust`) / 25 driven roots / 68 simulated descendants total
   (`36 J_Sec_*` + `57 HairJoint-*` = 93 accessory nodes). One Kawaii
   `PhysicsNode` per group, roots driven each frame from Momentum anatomical
   bones (`driverComponent * rootRestRelative`), only accessory descendants
   receive physics outputs. Seeded procedural wind is attached per group
   (`--wind` / UI slider 0..1).
5. `ReconciledPose` holds base PoseBuffer vs live composite: anatomical nodes
   always Momentum; accessories root-driven + physics responses; renderer gets
   source-VRM-indexed transforms.
6. Diagnostics compute counts/invariants/regions; overlay/panel visualize them
   and expose live tuning.

## Modes

- `rest` — initial arms-down Momentum pose + accessories settle under physics.
- `pose` — Gumby reach target solved by Momentum + accessory physics.
- `balance` — reach + auto-balance (planted feet, projected CoM over support) +
  accessory physics.
- `motion` — sinusoidal anatomical sway/reach procedural pose driving accessory
  roots to demonstrate physics response; deterministic with `--time`.
- `--no-physics` compare: accessories stay rest-rigid under driven roots
  (`accessoryMotionMax=0`, all invariants still PASS).

## Diagnostic overlay and physics panel

Toggle `V` master, `B` rest/ghost skeleton, `X` workspace markers, `L` joint
limit arcs. Colors:
- cyan: anatomical Momentum bones (body-parameterized)
- green: rigid anatomical extras/face/eyes/jaw/tips/helpers
- gray: structural scene roots
- yellow: accessory roots; magenta: accessory simulated bones
- red lines: driver anatomical bone → accessory root links
- dim blue-gray: rest/ghost skeleton (`B`)
- red cross: pose target/CoM (white on hover, amber while dragging); orange:
  projected CoM; green: CoM target; cyan: support centroid; white: contacts (`X`)
- limit arcs (`L`): centered at each MHR-limited anatomical joint in the plane
  perpendicular to its local rotation axis, transformed by the parent joint's
  current transform; pink/yellow/blue = X/Y/Z axis, end ticks = min/max limit,
  white tick = current parameter angle (red if outside its limit). For example
  the knee arc spans straight-leg extension to maximum flexion behind the
  tibia, and the flexed tibia points into the arc.

**Physics panel** (visible while overlay is enabled; uses LabGL Slug font and
immediate-mode rect/circle/slider helpers adapted from the sibling Sankey
UI patterns):
- Wind strength slider 0..1 (default 0; Strong preset scaled `0.10*strength`)
- Hair stiffness slider 0..1 (initialized from VRM-mapped Kawaii stiffness)
- Skirt stiffness slider 0..1 (initialized from VRM-mapped Kawaii stiffness)
- status lines show VRM spring source, mode and current target coordinates;
  slider changes apply live via `AccessoryPhysics::setGroupStiffness/setWindStrength`
  and print on release. CLI equivalents: `--wind`, `--hair-stiffness`,
  `--skirt-stiffness`.

**Constraint drag**: in `pose`/`balance` modes, left-click-drag the red target
cross. The target moves on the camera view-aligned plane through the click
point (LabCamera ray/plane hit test + per-pixel projection hit test); the
pose/balance solver re-solves live and updates the workspace overlay. `--target
X,Y,Z` sets the same constraint headlessly for probes/captures.

Terminal `--probe` prints counts, full chain list (root, group, driver, nodes,
simulated), VRM spring groups/profiles, physics controls, invariant
PASS/FAIL/value/tolerance, errors, region max displacements, solve/pre-roll
timing. `--no-overlay` hides overlay + panel for clean visual captures.

## Reference probe observations (Victoria_Rubin.vrm)

Model/reconciliation:

```
rig_demo: reconciled Victoria_Rubin: bones=167 anatomical=54 (bodyParams=22)
  rigidExtra=14 structural=6 accessoryRoots=25 accessorySimulated=68 chains=25
  momentumJoints=74 momentumParams=66
rig_demo: VRM spring data format=VRM0.secondaryAnimation groups=16
  colliderGroups=12 colliders=28
rig_demo: RCSF mapping commit=e53d4adc86e0b47dc80506f9c23a18bf40808135
  canonical=94 vrmMapped=56 momentumMapped=70
```

Chains include: 6 skirt chains (4 bones each, drivers hips/upper legs), 2 bust
chains (2 bones, driver upperChest), 4 sleeve chains (2 bones, driver lower arms),
13 hair chains (2–6 bones, driver head): 25 roots + 68 simulated descendants.

Mode results (`--probe`, VRM spring-mapped profiles, wind=0):

| Mode/time | Solver / balance | Physics / invariants |
|---|---|---|
| rest 0.5s | solveMs=0 | preRollMs=0.65; accessoryMotionMax=0.2536 m; all invariants PASS |
| pose 1.0s | error=0.00794, 8 iters converged, maxTarget=0.0463 m, solveMs=0.34 | preRollMs=1.28; accessoryMotionMax=0.2619 m; all invariants PASS |
| balance 1.0s | error=0.0149, 7 iters converged, maxTarget=0.0983 m, solveMs=0.47; contacts=2, comError=0.0347 m, supportError=0.0042 m | preRollMs=1.21; accessoryMotionMax=0.2556 m; all invariants PASS |
| motion 1.5s | procedural sinusoidal anatomical motion (no solve) | preRollMs=2.94; accessoryMotionMax=0.2513 m; all invariants PASS |
| motion 1.5s `--no-physics` | procedural motion | accessoryMotionMax=0 (roots follow Momentum; face/eye rigidity ~1e-17; all invariants PASS) |
| rest 1.0s `--wind 0/0.25/0.5/1.0` | static pose | hair max displacement 0.0175/0.0229/0.0402/0.0787 m; all invariants PASS |
| motion 1.5s `--wind 0.75 --hair-stiffness 0.05 --skirt-stiffness 0.45` | procedural motion | all invariants PASS; sliders/wind visibly drive hair/skirt |
| pose/balance `--target -0.22,1.28,-0.45` | moved constraint | solver converges, all invariants PASS |

Invariant errors on reference runs: `anatomical_authority` ≤ ~2.5e-16,
`root_follow_translation/rotation` = 0, `face_eye_rigidity` ≤ ~2.4e-16,
`anatomical_rigidity` ≤ ~3.3e-16, `accessory_root_motion` = 0,
`rejected_physics_outputs` = 0. Face/eyes stay rigid relative to anatomical
parents; accessories move while roots follow Momentum.

## Captures (`docs/captures/`)

- `demo-rest.png`, `demo-pose.png`, `demo-balance.png`, `demo-motion.png` — clean
  OpenGL visual reference captures (`--no-overlay`).
- `demo-motion-no-physics.png` — rigid accessories on driven roots comparison.
- `demo-overlay-rest.png`, `demo-overlay-balance.png`,
  `demo-overlay-rest-ghost.png` — diagnostic overlay + physics panel captures.
- `demo-overlay-wind.png` — motion with wind=0.75, hair=0.05, skirt=0.45 sliders.
- `demo-overlay-target.png` — balance with moved constraint target
  `(-0.22, 1.28, -0.45)`.
- `demo-scenarios-grid.png` — 2×2 clean rest/pose/balance/motion grid.
- `demo-diagnostics-grid.png` — 2×3 overlay/panel/wind/target/no-physics grid.

Commands are in `examples/README.md`; deterministic hashes/pre-roll
stability are retained in the p-reconcile todo9 review record (`r-rec-verify`).

## Notes / limitations

- Overlay uses color/line/cross encodings and the font panel/terminal probe
  (font is LabGL's OFL `CascadiaMono.ttf`, copied at configure time from the
  LabGL source `fonts/` dir; no new dependency and no font committed).
- `J_Sec_*`/`HairJoint*` accessory root naming policy matches the reference
  VRM; unknown non-canonical nodes fail safe to rigid extras.
- VRM spring values are aggregated per accessory group because Kawaii
  `PhysicsNode` applies one settings profile per node; collider groups are
  parsed/counted but not instantiated as collision bodies.
- VRM 0.x `leftThumbIntermediate`/`rightThumbIntermediate` humanoids have no
  RCSF VRM row (VRM 1.0 naming) and remain fixed anatomical bones.
- Unlit LabGL renderer/Metal screenshot caveat inherited from sibling demo;
  OpenGL captures are visual reference; headless FPS caveat noted in the
  verification review record.
