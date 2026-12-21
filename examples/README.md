# LabAvatar LabGL demo

Demonstrates the reconciled KawaiiPhysics + MomentumLib avatar pipeline:

- **Momentum anatomical rig** drives all canonical anatomical bones (body, face,
  eyes, jaw, fingers/toes and rigid anatomical helpers).
- **KawaiiPhysics accessory chains** simulate hair/skirt/sleeve/bust/etc.
  descendants; each chain root is driven every frame by its Momentum anatomical
  driver bone (`driver momentum component * rootRestRelative`).
- **VRM spring-bone rates**: spring settings are read from the VRM's
  secondary-animation/spring-bone data (`VRM.secondaryAnimation` for VRM 0.x,
  `VRMC_springBone` for VRM 1.0) and mapped to Kawaii stiffness/damping/radius
  per accessory group (falling back to built-in defaults if absent).
- **Diagnostic overlay** visualizes anatomical vs rigid vs accessory bones,
  chain-root driver links, rest ghost, targets/contacts/CoM, and the terminal
  `--probe` prints counts/chains/invariants/regions/spring profiles/timings.
- **Interactive physics panel** (LabGL Slug font + immediate-mode rect/slider
  helpers adapted from the sibling Sankey UI patterns): Wind strength, Hair
  stiffness and Skirt stiffness sliders.
- **Constraint dragging**: in `pose`/`balance` modes, click-drag the red reach
  target cross to move the constraint on the view-aligned plane; the pose/
  balance solver re-solves live.

## Build

From the repository root:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DLABAVATAR_BUILD_TESTS=ON -DLABAVATAR_BUILD_EXAMPLES=ON \
  -DLABAVATAR_DEMO_VRM=/path/to/character.vrm
cmake --build build -j
```

`LabAvatar` builds sibling `MomentumLib`/`KawaiiPhysicsLib` from the
repository if targets are not already provided. The demo reuses
`MomentumLib/examples/vrm_character.*` and `vrm_renderer.*` by source path and
uses `MomentumLib/cmake/{labgl,labcamera,labgeomvoxsplat}.cmake` discovery:

1. standard packages (`CMAKE_PREFIX_PATH`, `<Pkg>_DIR`);
2. local source checkouts (`LABGL_SOURCE_DIR`, `LABCAMERA_SOURCE_DIR`,
   `LABGEOMVOXSPLAT_SOURCE_DIR`);
3. FetchContent fallback (`LABAVATAR_OFFLINE_DEPS=ON` default,
   `LABAVATAR_FROZEN_DEPS=OFF` default).

LabGL showcase/vendor headers and LabGVS `cgltf` headers are not installed by
packages: provide local source checkouts (or LabGL build-tree package). The
demo UI font (`CascadiaMono.ttf`, SIL OFL) is copied from the LabGL source
`fonts/` directory into `<build>/fonts/` at configure time when available
(`LABAVATAR_FONTS_DIR` overrides); no machine-specific path is baked into
source/CMake and no VRM asset is committed. `LABAVATAR_DEMO_VRM` defaults
empty and `--vrm PATH` may be used at runtime.

Targets: `rig_demo_gl` (OpenGL) and, on Apple, `rig_demo_mtl` (Metal).

## Run

```sh
./build/bin/rig_demo_gl --vrm /path/to/character.vrm
```

Options:
- `--mode rest|pose|balance|motion` (`motion` alias `sway`; default `balance`)
- `--time SEC` deterministic 1/60 s pre-roll before first frame/probe
- `--no-physics` keep accessories rigid on their Momentum-driven roots (compare)
- `--no-animation` disable time stepping/auto-orbit/spin (deterministic stills)
- `--overlay` / `--no-overlay` diagnostic overlay + physics panel (default on)
- `--rest-ghost` show rest/ghost skeleton (or press `B`)
- `--no-workspace` hide target/contact/CoM markers (or press `X`)
- `--limits` / `--no-limits` show joint limit arcs at startup (or press `L`)
- `--wind F` procedural wind strength 0..1 (default 0; also UI slider)
- `--hair-stiffness F` override Kawaii hair stiffness 0..1 (default from VRM)
- `--skirt-stiffness F` override Kawaii skirt stiffness 0..1 (default from VRM)
- `--target X,Y,Z` override initial reach constraint target in VRM meters
- `--still PATH` render first frame to PNG and exit
- `--probe` load/build/solve/pre-roll, print reconciliation diagnostics/chains/
  spring profiles/invariants/regions/timings, exit
- `--probe-vrm` print VRM statistics only
- `--no-ground`, `--ground-height Y` ground collision/display
- `--yaw DEG`, `--spin DEG/SEC`
- `--vrm PATH`, `--no-vrm`, `--help`

Controls:
- left-drag camera, scroll dolly, `O/D/C/P` Orbit/Dolly/Crane/PanTilt
- **drag red target cross** in `pose`/`balance` modes: moves constraint on the
  view-aligned plane (re-solves live; target cross turns white on hover,
  amber while dragging)
- **UI panel sliders**: Wind strength, Hair stiffness, Skirt stiffness
  (drag knob/track; values apply live and print to console on release)
- Left/Right yaw ±15°, `T` turntable spin
- `0/1/2/3` modes rest/pose/balance/motion, `M` cycle modes
- `V` toggle diagnostic overlay + physics panel, `B` toggle rest ghost,
  `X` toggle workspace markers, `L` toggle joint limit arcs, `G` toggle ground
- `Space` pause, `R` reset camera/yaw, `Esc/Q` quit

## VRM spring-bone mapping

The demo parses the VRM JSON chunk with a small stdlib-only JSON reader
(`examples/vrm_spring.cpp`) to read spring bone groups (`VRM.secondaryAnimation`
for VRM 0.x: `comment`, `stiffiness`, `dragForce`, `gravityPower`, `gravityDir`,
`hitRadius`, `bones`, `colliderGroups`; VRM 1.0 `VRMC_springBone` springs/joints
are also parsed). Per-chain/group values are aggregated per LabAvatar
accessory group (`Hair`, `Skirt`, `Sleeve`, `Bust`, etc.; Kawaii `PhysicsNode`
applies one settings struct per node):

```
kawaiiStiffness = clamp(vrmStiffness * 0.35, 0.02, 0.90)
kawaiiDamping   = clamp(0.16 + 0.35 * vrmDragForce, 0.05, 0.75)
kawaiiRadius    = clamp(vrmHitRadius, 0.005, 0.06)
```

Limits stay per-group (Hair 35°, Skirt 45°, Sleeve/Bust 30°); gravity remains
engine gravity `(0,-9.8,0)` with VRM `gravityPower`/`gravityDir` reported for
reference (collider groups are counted/reported, not simulated as Kawaii
collision bodies). For `Victoria_Rubin.vrm`: 16 VRM groups / 12 collider groups
/ 28 colliders →
Hair (13 groups): VRM stiffness 0.566, drag 0.400, hitRadius 0.0199 →
Kawaii stiffness 0.198, damping 0.300, radius 0.0199;
Skirt: 0.500/0.050/0.020 → 0.175/0.178/0.020;
Sleeve: 0.500/0.050/0.020 → 0.175/0.177/0.020;
Bust: 0.750/0.050/0.020 → 0.262/0.177/0.020.
`--hair-stiffness`/`--skirt-stiffness` and the UI sliders override the mapped
stiffness values live.

Wind uses Kawaii's seeded `ExternalForceProceduralWind` on every accessory
group (direction `{1, 0.05, -0.35}`, seed 17); slider strength 0..1 scales the
Strong preset by `0.10 * strength` in VRM meters (0 = off, ~0.25 gentle breeze,
1 = strong).

For the reference VRM asset, the probe reports:
`bones=167 anatomical=54 (bodyParams=22) rigidExtra=14 structural=6
accessoryRoots=25 accessorySimulated=68 chains=25 momentumJoints=74
momentumParams=66`; RCSF commit `e53d4ad...`, 94 canonical rows, 56 VRM/70
Momentum mappings. Two VRM 0.x thumb aliases (`leftThumbIntermediate`,
`rightThumbIntermediate`) are classified anatomical but have no RCSF row
(handled as fixed anatomical helpers).

## Diagnostic overlay legend

- **cyan** lines/crosses: Momentum anatomical body bones (body parameters)
- **green** lines/crosses: rigid anatomical extras/face/eyes/jaw/finger-tip
  helpers (`_end`, `J_Adj_*`) — no Kawaii simulation
- **gray**: structural scene/mesh roots (`Root`, `Face`, `Body`, `Hairs`,
  `Hair001`, `secondary`)
- **yellow**: accessory chain roots (driven kinematic roots)
- **magenta**: accessory simulated descendants (KawaiiPhysics)
- **red lines**: Momentum driver bone → accessory chain root links
- **dim blue-gray**: rest/ghost skeleton (toggle `B`)
- **red cross**: pose target and CoM (white on target hover, amber while
  dragging); **orange cross/line**: projected CoM; **green cross**: CoM target;
  **cyan cross**: support centroid; **white**: support contacts (workspace
  overlay, toggle `X`)
- **joint limit arcs** (toggle `L`): centered at each MHR-limited anatomical
  joint in the plane perpendicular to its local rotation axis, transformed by
  the parent joint's current transform. Pink = X axis, yellow = Y axis, blue =
  Z axis; short end ticks mark the min/max range limits. The white radial tick
  shows the current parameter angle (red if the current parameter is outside
  its limit). For the knee, the arc spans from straight-leg extension to maximum
  flexion behind the tibia; flexing the knee moves the tibia into the arc.
  `hips` has no MHR anatomical bounds (root is free) and is omitted.

## Reference captures / commands

`VRM=/path/to/character.vrm`, `BIN=build/bin/rig_demo_gl`:

```sh
$BIN --vrm "$VRM" --mode rest    --time 0.5 --no-animation --no-overlay --still docs/captures/demo-rest.png
$BIN --vrm "$VRM" --mode pose    --time 1.0 --no-animation --no-overlay --still docs/captures/demo-pose.png
$BIN --vrm "$VRM" --mode balance --time 1.0 --no-animation --no-overlay --still docs/captures/demo-balance.png
$BIN --vrm "$VRM" --mode motion  --time 1.5 --no-animation --no-overlay --still docs/captures/demo-motion.png
$BIN --vrm "$VRM" --mode motion  --time 1.5 --no-animation --no-overlay --no-physics --still docs/captures/demo-motion-no-physics.png
$BIN --vrm "$VRM" --mode rest    --time 0.5 --no-animation --overlay --still docs/captures/demo-overlay-rest.png
$BIN --vrm "$VRM" --mode balance --time 1.0 --no-animation --overlay --still docs/captures/demo-overlay-balance.png
$BIN --vrm "$VRM" --mode balance --time 1.0 --no-animation --overlay --rest-ghost --still docs/captures/demo-overlay-rest-ghost.png
$BIN --vrm "$VRM" --mode motion  --time 1.5 --no-animation --overlay --wind 0.75 --hair-stiffness 0.05 --skirt-stiffness 0.45 --still docs/captures/demo-overlay-wind.png
$BIN --vrm "$VRM" --mode balance --time 1.0 --no-animation --overlay --target '-0.22,1.28,-0.45' --still docs/captures/demo-overlay-target.png
$BIN --vrm "$VRM" --mode balance --time 1.0 --probe
```

Observed probe (reference asset, `--time 1.0`, physics on, VRM spring profiles):
pose solve `0.34 ms`, 8 iters, max target error `0.0463 m`; balance solve
`0.47 ms`, 7 iters, target error `0.0983 m`, contacts=2, CoM error `0.0347 m`,
support error `0.0042 m`; accessory motion max ~`0.25–0.26 m`; all 7 invariants
PASS. With `--no-physics`, `accessoryMotionMax=0` while roots still follow and
all invariants pass. Wind strength 0/0.25/0.5/1.0 gives hair max displacement
`0.0175 / 0.0229 / 0.0402 / 0.0787 m` in rest. Full historical numbers/capture hashes are
retained in the p-reconcile todo9 review record (`r-rec-verify` rope).

## Limits

- Accessory root naming defaults to `J_Sec_*`/`HairJoint*`; unknown non-canonical
  nodes fail safe to rigid extras. Other rigs may need configurable naming rules.
- Kawaii `PhysicsNode` applies one settings profile per accessory group, so VRM
  per-chain/per-bone spring values are aggregated per accessory group (Hair /
  Skirt / Sleeve / Bust) rather than per chain; collider groups are reported but
  not instantiated as collision shapes.
- VRM 0.x thumb intermediate aliases are anatomical fixed bones; RCSF VRM mapping
  follows VRM 1.0 names; mapping gap documented.
- Demo renderer uses unlit compatibility rendering; Metal target builds but
  OpenGL captures are the visual reference (LabGL Metal readback caveat);
  interactive GPU/display FPS not measured headlessly.
- No full-body rigid-body ragdoll in this reconciliation; anatomical pose remains
  Momentum kinematic/auto-balanced, accessories Kawaii bone dynamics.
