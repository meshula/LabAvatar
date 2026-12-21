# LabAvatar architecture and contracts

Task: `rec-arch` (inceptor)

## 1. System responsibility

LabAvatar is the reconciliation/integration layer (outside either core
library) that connects:

```
VRM / glTF skeleton (or source rig)
        │
        ▼
RCSF canonical mapping  ──►  classification (anatomical / rigid / structural / accessory)
        │                                    │
        ▼                                    ▼
MomentumLib anatomical rig              KawaiiPhysicsLib accessory chains
(Character/Skeleton/params/limits/      (one PhysicsNode per accessory group;
 pose/balance/support contacts)          roots driven from Momentum bones;
        │                                only accessory descendants simulate)
        │                                    │
        └──────────────► ReconciledPose ◄─────┘
                (Momentum anatomical transforms + Kawaii accessory transforms)
                                │
                                ▼
                 VRM node-indexed renderer transforms
                     + Diagnostics / LabGL overlay
```

Core boundaries remain: `KawaiiPhysicsLib` and `MomentumLib` own their engines;
LabAvatar owns mapping/classification/root-driven orchestration/diagnostics;
the LabGL demo owns rendering/overlay/UI.

## 2. RCSF mapping layer (`RcsfMapping`)

- Data derived from `reference/LabRCSF` commit
  `e53d4adc86e0b47dc80506f9c23a18bf40808135`: canonical row table (94 rows)
  with canonical name, VRM humanoid name or `-`, Momentum joint name(s) or `-`.
  Grouped Momentum values split on `/` or comma for lookup (trimming whitespace). No runtime TOML dependency:
  a checked-in generated C++ table is produced by a stdlib-only generator
  `tools/gen_rcsf_mapping.py` and checked against `skels/` in tests when the
  reference checkout is available.
- Attribution: generated/derived mapping data carries LabRCSF CC BY-SA 4.0
  notice; see `THIRD_PARTY/LabRCSF.md` and `PROVENANCE.md`.
- API:
  - canonical rows in pivot order; lookup canonical→VRM, VRM→canonical,
    canonical→Momentum, Momentum→canonical;
  - `mapped` vs `-` flags; canonical name metadata; validation/error reporting.
- VRM semantic mapping uses VRM humanoid names (the VRM extension's
  `humanoidName`, not arbitrary glTF node names). Momentum lookup is provided
  for validation/probe/future Momentum-authored rigs; the reference demo builds
  Momentum's anatomical rig from the VRM skeleton using RCSF VRM canonical
  classification.

## 3. Classification and rig model (`RigModel`)

Generic source input so tests need no VRM loader:

```cpp
struct SourceBone {
  std::string name;
  int parent = -1;                      // source index, parent<child enforced
  Momentum::Vec3 translation;           // rest local
  Momentum::Quat rotation;              // rest local
  Momentum::Scalar scale = 1;           // average/uniform if source has scale
  std::string humanoidName;             // VRM humanoid semantic mapping (optional)
  bool isSkinJoint = false;
  bool hasMesh = false;
};
struct RigSource { std::string name; std::vector<SourceBone> bones; };
```

Deterministic classification, applied parent-before-child in topological order:

1. **Accessory propagation:** if parent is `AccessoryRoot` or
   `AccessorySimulated` → `AccessorySimulated` (entire accessory subtree belongs
   to Kawaii; catches `J_Sec_*_end`, hair chain descendants).
2. **Accessory root:** non-humanoid (or unmapped humanoid) node whose name
   matches the accessory-root naming policy:
   - default prefixes `J_Sec_` (secondary cloth/body accessories) and
     `HairJoint-`/`HairJoint` (hair spring chains); extensible rule configuration
     for other rigs. Fail-safe: unknown non-canonical nodes default to
     `RigidExtra`, not accessory, preventing accidental melt.
3. **Anatomical:** `humanoidName` maps through RCSF VRM mapping to a canonical
   joint.
4. **Structural:** parentless scene/transform/mesh-group node or non-humanoid
   mesh node not in an accessory subtree (reference: `Face`, `Body`, `Root`,
   `Hairs`, `Hair001`, `secondary`).
5. **RigidExtra:** remaining non-canonical nodes (reference: `J_Adj_*_FaceEyeSet`
   between head and eyes, anatomical finger/toe `*_end` tips). These are rigidly
   parented to the Momentum anatomical rig and never physics-modified.

Reference asset result: `167` VRM nodes → `74` Momentum anatomical/rigid/
structural nodes (`54` canonical/humanoid anatomical including eyes/fingers/
VRM 0.x `ThumbIntermediate` aliases + `12` `_end` tips + `2` `J_Adj_*` + `6`
structural), `93` accessory nodes → `36` `J_Sec_*` + `57` `HairJoint-*`,
grouped into 25 accessory chains (13 hair, 6 skirt, 4 sleeve, 2 bust) with
25 driven roots and 68 simulated descendants. All reference accessory roots
are direct children of anatomical bones; the general code computes
`rootRestRelative = restComponent[driver]^-1 * restComponent[root]` for the
nearest non-accessory ancestor driver.

VRM 0.x naming note: `leftThumbIntermediate`/`rightThumbIntermediate` are not
present in LabRCSF `VRM.toml` (VRM 1.0 uses `*ThumbMetacarpal` primary and
`*ThumbProximal`/`*ThumbDistal`); classification treats every non-empty VRM
humanoid semantic bone as anatomical, so those two remain fixed anatomical
bones with no canonical RCSF row and no Momentum body parameters. VRM 1.0
`jaw` and `root` rows also have no humanoid entry in the reference VRM.

`RigModel::build` produces:

- **Momentum anatomical `Character`**: skeleton of all non-accessory source
  nodes (mapped by VRM source index), parameter transform with 3 local rotation
  parameters (rx/ry/rz) for the 22 body humanoid controls (same body list as
  MomentumLib demo: hips/spine/chest/upperChest/neck/head, shoulders, upper/lower
  arms, hands, upper/lower legs, feet, toes), MHR-derived anatomical per-axis
  `MinMaxJoint` limits (see `JointLimits`; knee/elbow hinges, locked non-anatomical
  axes, spine ranges partitioned over `spine`/`chest`/`upperChest`), with `hips`
  retaining generic ±2.2 rad global-orientation bounds because MHR's root is
  unconstrained,
  initial relaxed arms (`leftUpperArm_rz=1.1`, `rightUpperArm_rz=-1.1`),
  `FloorL`/`FloorR` locators projected to y=0, collision shape approximations,
  physical masses (84.5 kg reference). Face/eyes/jaw/fingers/`_end`/`J_Adj_*`
  have no Momentum parameters and are rigidly FK-driven by their parents.
- **Bone metadata per source node:** `BoneInfo { vrmBone, name, humanoidName,
  canonicalJoint, category, parentVrm, momentumJoint (-1 for accessory),
  hasMomentumParams, chainId, chainSegment, driverVrmBone, accessoryGroup }`.
- **Accessory chains:** `AccessoryChain { id, name, group (Hair/Skirt/Sleeve/
  Bust/Other), rootVrmBone, driverVrmBone, nodes in root→leaf order,
  rootRestRelative }`. Accessory nodes are not in the Momentum skeleton.
- **Rest transforms** for all source nodes (local + component) for parity,
  driving roots, and diagnostics.

## 4. Reconciled pose and root-driven Kawaii physics

### 4.0 Runtime spring tuning, VRM spring data, and demo UI (extension)

- `AccessoryPhysics` exposes `setGroupStiffness/Damping/Radius` (clamped,
  applied live to the group `PhysicsNode::physicsSettings`, which Kawaii
  re-copies to modify bones each evaluate), `setWindStrength(0..1)` (seeded
  `ExternalForceProceduralWind` per group, Strong preset scaled by
  `0.10 * strength` in meters; `reset()` resets wind time), and
  `groupSummaries()` reports active stiffness/damping/radius/limit.
- The examples layer (`examples/vrm_spring.*`, stdlib-only JSON reader for the
  GLB JSON chunk, no new dependency) parses VRM 0.x
  `extensions.VRM.secondaryAnimation` (`boneGroups`/`colliderGroups`) and basic
  VRM 1.0 `VRMC_springBone` springs, then aggregates matched chain values per
  accessory group (`Hair`, `Skirt`, `Sleeve`, `Bust`) because Kawaii applies
  one settings struct per `PhysicsNode`. Calibrated mapping:
  `kawaiiStiffness = clamp(vrmStiffness*0.35, .02, .90)`,
  `kawaiiDamping = clamp(0.16 + 0.35*vrmDragForce, .05, .75)`,
  `kawaiiRadius = clamp(vrmHitRadius, .005, .06)`; limits stay per-group and
  gravity stays `(0,-9.8,0)`. Missing data falls back to built-in defaults.
- Demo UI (`examples/ui_kit.*`, patterns adapted from the sibling Sankey UI kit: LabGL Slug
  font text + top-left orthographic rect/circle/slider helpers) shows a panel
  with Wind strength, Hair stiffness and Skirt stiffness sliders; panel is
  toggled with overlay (`V`/`--no-overlay`). CLI equivalents `--wind`,
  `--hair-stiffness`, `--skirt-stiffness` support headless verification.
- Constraint dragging: in `pose`/`balance` modes, target screen hit test via
  `lc_camera_project_to_viewport`; drag moves target on the camera-facing view
  plane through `lc_camera_hit_test` + grab offset (LabCamera), then calls the
  same `solveCurrentMode()` pose/balance re-solve used by mode configuration.
  `--target X,Y,Z` overrides the constraint headlessly.

### 4.1 `ReconciledPose` (Kawaii `SkeletonView` + `PoseBuffer` over all source nodes)

Maintains base pose and live composite transforms indexed by **source VRM node
index** (same indexing as `VrmRenderer`):

- `baseLocal_`, `baseComponent_` (all source nodes):
  - non-accessory nodes: copied from Momentum `SkeletonState` (`localTransform`,
    `transform`) after Momentum solve;
  - accessory nodes: local rest transforms; component for each chain root
    explicitly computed as `MomentumComponent[diver] * rootRestRelative`
    (equivalently rest local under Momentum parent), and descendant base
    components recursively from parent component × rest local.
  - Kawaii receives this **base/target pose** every frame (not previous physics
    outputs), so physics responds relative to animated base/rest chain shape.
- `liveComponent_`: composite output for renderer/diagnostics. Non-accessory
  nodes always equal Momentum components (anatomical authority). Accessory
  descendants receive Kawaii `BoneTransform` outputs; root live transform is
  always the driven base (root outputs ignored/validated).

### 4.2 `AccessoryPhysics` (one `KawaiiPhysics::PhysicsNode` per group)

- For each accessory group (`Hair`, `Skirt`, `Sleeve`, `Bust`, `Other`) with
  chains: create a Kawaii `PhysicsNode` with `rootBone` = first chain root,
  `additionalRootBones` = remaining chain roots, no anatomical descendants
  included (accessory subtrees only), `SimulationSpace::ComponentSpace`,
  `targetFramerate=60`, fixed substepping up to 4, gravity `(0,-9.8,0)`,
  simple-world/ground collision, and per-group `PhysicsSettings`:
  - Hair: damping `0.25`, stiffness `0.35`, radius `0.015`, cone limit `35°`
  - Skirt: damping `0.18`, stiffness `0.12`, radius `0.015`, cone limit `45°`
  - Sleeve/Bust: damping `0.20`, stiffness `0.30`, radius `0.010`, cone `30°`
  - Other fallback: damping `0.2`, stiffness `0.2`, radius `0.015`, cone `40°`
- `step(pose, live, time, dt, outDiagnostics)`:
  1. `pose` base already updated from Momentum solve/procedural pose;
  2. for each group node: `preUpdate` then `evaluate` with shared
     `SimulationSettings`/`Services`/`FlatGroundProvider`; collect outputs;
  3. start `live = base`; for each output, ignore/warn if bone not an accessory
     non-root node; apply accessory descendant transform into `live` (VRM node
     index); roots stay driven base; never touch anatomical/rigid/structural;
  4. compute diagnostics snapshot.
- Deterministic ordering by sorted node indices/group names; repeated runs
  produce identical transforms.
- Units: VRM/glTF meters, +Y up, −Z forward; gravity m/s²; same coordinate frame
  end-to-end (no hidden scaling).
- `AccessoryPhysics` public API avoids exposing Kawaii headers where practical
  or includes only needed Integration/Library types; LabAvatar target links
  `MomentumLib::MomentumLib` and `KawaiiPhysics::KawaiiPhysics`. Core libraries
  remain untouched/independent.

## 5. Diagnostics (`ReconciliationDiagnostics`)

Built from `RigModel`, `ReconciledPose` (base/Momentum/live), optional solve
result/balance diagnostics/timings:

- counts: anatomical (parameterized/fixed), rigid extra, structural, accessory
  root, accessory simulated; group/chain counts; total VRM nodes.
- per-bone: category, canonical name, hasMomentumParams, chain id/segment,
  driver, live displacement from rest; `momentumJoint`.
- invariants:
  - `anatomicalAuthority`: max difference between live and Momentum transforms
    over all non-accessory nodes (`<=1e-9`).
  - `rootFollow`: max translation/quaternion error between each chain root live
    transform and `MomentumDriver * rootRestRelative` (`<=1e-6`).
  - `faceEyeRigidity`: max relative-to-parent transform drift for non-parameterized
    rigid anatomical bones (eyes/`J_Adj_*`/jaw if present/fingers/`_end`/rigid
    extras) vs rest relative transform (`<=1e-6`; face/eye subset separately
    reported).
  - `accessoryOnlyMotion`: max live-vs-base movement outside accessory
    descendants (`==0`).
  - plus chains configured/simulated counts, root-follow max error, face/eye
    max error, region displacement (face/eyes, head, torso, arms, legs, hair,
    skirt, sleeve, bust, structural), solve/bridge timings, contacts/CoM.
- `formatProbeText` deterministic report (used by `--probe` and tests) with
  explicit PASS/FAIL lines; `formatProbeJson` optional if needed (simple text
  is enough for tests/demo; overlay consumes structured snapshot).
- Invariant failure includes offending bone names/counts/tolerance.

## 6. Diagnostic overlay UI (LabGL demo)

Controls (new demo `rig_demo_gl`, no conflicts with existing host controls):
- `V` toggle overlay master; `L` cycle labels/legend? labels (terminal legend
  plus on-screen colored markers; optional text via terminal/probe); `B` toggle
  rest/ghost skeleton; `X` toggle physics/contacts/targets overlay; `G` ground
  toggle; `0/1/2/3` modes rest/pose/balance/motion; `Space` pause; `T` spin;
  camera keys O/D/C/P, arrows yaw, R reset, Q/Esc quit.
CLI: `--overlay` (on by default in demo? choose on for inspection; `--no-overlay`
disables), `--mode`, `--time`, `--vrm`, `--probe`, `--no-physics`,
`--no-animation`, `--still`, `--ground-height`, `--no-ground`, `--help`.

Visual encodings:
- anatomical body joints/bones: **cyan**; anatomical rigid extras/face/eyes:
  **green**; structural nodes: gray/dim;
- accessory chain roots: **yellow/orange** large markers; accessory simulated
  descendants: **magenta**; accessory chains lines;
- driver links: **red/orange** line from Momentum anatomical driver joint to
  accessory root;
- rest ghost skeleton: dim gray/blue lines (toggle B);
- physics/workspace overlay: support contacts (white/yellow markers), CoM
  (red point), projected CoM/support centroid/target (markers/lines), pose
  target cross/line, collision spheres/capsules/locators optional;
- HUD/terminal: counts, per-chain root/driver/simulated count, invariant
  PASS/FAIL, max errors, region displacement, solver/bridge times. Demo prints
  probe summary on mode change and `--probe` prints full deterministic report;
  overlay renders readable visual categories/links/markers in LabGL immediate
  mode (no new deps; depth-test disabled for visibility, rest ghost softened).

## 7. Demo pipeline/modes

Modes:
- `rest`: initial relaxed anatomical pose; accessories physics (settle) unless
  `--no-physics`.
- `pose`: Momentum Gumby reach solve (one target on left hand, prior weight
  0.03) + accessory physics.
- `balance`: Momentum auto-balance reach (support contacts/feet planted/projected
  CoM) + accessory physics.
- `motion`: deterministic sinusoidal anatomical sway/reach procedural pose
  (spine/chest/arms/legs params) + accessory physics to visibly show root-driven
  accessory response with face/eyes rigid.
`--time` fixed 1/60 s pre-roll; deterministic captures; `--no-physics` uses
base pose (accessories rigidly follow roots) for comparison.
Probe reports mode, solver/balance metrics, diagnostic counts/invariants,
max errors, region displacement, timings (headless; interactive FPS caveat).

## 8. Deferred/limits

- Accessory-root naming policy is configurable; reference VRM uses `J_Sec_`/
  `HairJoint` defaults. More complex rigs may need user-provided classification
  overrides; dynamic rigid-by-constraint accessories (spring chains with
  skeleton children) are not required by reference asset.
- Non-uniform VRM rest scale is averaged/scalar-converted in Momentum (reference
  asset is unit-scale; probe reports parity); full nonuniform scale support
  deferred.
- Full-body ragdoll/rigid-body complementarity is out of scope for this
  reconciliation; anatomical pose remains Momentum kinematic/auto-balanced,
  accessories Kawaii physics.
- Ozz binding/new dependencies/interactive FPS measurement remain deferred.
