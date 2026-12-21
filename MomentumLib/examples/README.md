# MomentumLib LabGL showcase demo

Optional LabGL showcase demo for MomentumLib. It loads a VRM character, builds a
MomentumLib parametric character model from the VRM skeleton/humanoid mapping,
and demonstrates:

- **rest** — initial relaxed model pose;
- **pose** — target-driven Gumby-style pose solve (reach hand target);
- **balance** — auto-balance solve keeping planted foot contacts and center of
  mass over the support centroid while reaching;
- **ragdoll** — deterministic whole-descendant KawaiiPhysics bone simulation
  under gravity/ground collision;
- **physics-aware** — auto-balanced Momentum pose held with physics response
  (moderate Kawaii stiffness/damping).

## Build

From the repository root:

```sh
cmake -S MomentumLib -B MomentumLib/build -DCMAKE_BUILD_TYPE=Release \
  -DMOMENTUMLIB_BUILD_EXAMPLES=ON \
  -DMOMENTUMLIB_DEMO_VRM=/path/to/character.vrm
cmake --build MomentumLib/build -j
```

`MOMENTUMLIB_BUILD_EXAMPLES=ON` enables the optional `MomentumKawaiiBridge`
target automatically. By default it looks for a sibling
`../KawaiiPhysicsLib` checkout; override with
`-DKAWAIIPHYSICS_SOURCE_DIR=/path/to/KawaiiPhysicsLib` if needed. The core
library and core tests can still be configured/built without examples or
KawaiiPhysics (`-DMOMENTUMLIB_BUILD_EXAMPLES=OFF`).

Or configure the examples standalone:

```sh
cmake -S MomentumLib/examples -B MomentumLib/examples/build
cmake --build MomentumLib/examples/build -j
```

### Optional LabGL/LabCamera/LabGeomVoxSplat discovery

The examples' `cmake/labgl.cmake`, `labcamera.cmake`, and
`labgeomvoxsplat.cmake` helpers mirror the sibling Kawaii/LabGL pattern:

1. `find_package(LabGL CONFIG QUIET)` / `find_package(LabCamera CONFIG QUIET)`
   / `find_package(LabGVS CONFIG QUIET)` (honours `CMAKE_PREFIX_PATH` and
   `<Pkg>_DIR`);
2. local checkouts via `-DLABGL_SOURCE_DIR=...`,
   `-DLABCAMERA_SOURCE_DIR=...`, `-DLABGEOMVOXSPLAT_SOURCE_DIR=...`;
3. FetchContent from upstream `dev` branches (`MOMENTUMLIB_OFFLINE_DEPS=ON`
   default, `MOMENTUMLIB_FROZEN_DEPS=OFF` default).

No machine-specific paths are baked in. `MOMENTUMLIB_DEMO_VRM` defaults to
empty; pass a VRM at configure time or with `--vrm PATH` at runtime.

LabGL's showcase host headers (`showcase_host.h`, `labgl_demo_trace.h`) and
vendored `stb_image.h`, and LabGeomVoxSplat's `cgltf`/`cgltf_vrm` headers, are
not part of installed packages: supply `LABGL_SOURCE_DIR` and
`LABGEOMVOXSPLAT_SOURCE_DIR` (or matching `*_SHOWCASE_DIR`/build-tree package)
as in the Kawaii demo. `--vrm` requires a configured asset path.

Targets: `momentum_demo_gl` (OpenGL) and, on Apple, `momentum_demo_mtl` (Metal,
`LABGL_BACKEND_METAL`).

## Run and capture

```sh
./MomentumLib/build/bin/momentum_demo_gl --vrm /path/to/character.vrm
./MomentumLib/build/bin/momentum_demo_gl --vrm /path/to/character.vrm \
  --mode balance --no-animation --still MomentumLib/docs/captures/demo-balance.png
```

Options:

- `--mode NAME` — `rest`, `pose`, `balance` (default), `ragdoll`, `physics-aware`
  (`physics` accepted as alias).
- `--still PATH` — render one frame to PNG and exit.
- `--no-animation` — disable camera auto-orbit, spin and fallback cube rotation
  (deterministic stills).
- `--vrm PATH`, `--no-vrm` — load/skip VRM character.
- `--time SEC` — deterministic pre-roll at fixed 1/60 s steps before the first
  frame (used for ragdoll/physics-aware response).
- `--no-ground` — disable ground collision/display; `--ground-height Y` — set
  ground-plane height in VRM meters (default `0.0`).
- `--probe` — load/build/solve the selected mode, pre-roll, print diagnostics
  (model, targets, solver, balance, physics), and exit.
- `--probe-vrm` — load the VRM, print character statistics, and exit.
- `--yaw DEG`, `--spin DEG/SEC` — initial yaw / turntable spin.
- `--help`, `-h` — usage.

Controls: left-drag camera interact; scroll dolly; `O/D/C/P` camera modes;
Left/Right yaw; `T` toggle spin; `0/1/2/3/4` select rest/pose/balance/ragdoll/
physics-aware; `M` cycle modes; `G` toggle ground; `Space` pause; `R` reset
camera/yaw; `Esc`/`Q` quit.

## VRM-to-MomentumLib model adapter (`vrm_model.*`)

- `VrmModelAdapter` builds a MomentumLib `Character` from the demo
  `VrmCharacter`. It maps **all VRM bones (167 for the reference VRoid asset)**
  into a topological `Skeleton` with rest `translationOffset`/`preRotation`
  from `localRest`, so hair/skirt/accessory bones follow FK even though only
  body joints are optimized.
- Model parameters: **3 local rotation parameters (rx, ry, rz) for 22 body
  humanoid bones** (`hips`, `spine`, `chest`, `upperChest`, `neck`, `head`,
  shoulders/upper/lower arms/hands, upper/lower legs/feet/toes; fingers/eyes
  excluded), mapped by sparse `ParameterTransform` rows to joint rotation
  parameters (`jointParams = transform * pose + offsets`). Total 66 params.
  Initial parameters lower arms (`leftUpperArm_rz=1.1`, `rightUpperArm_rz=-1.1`).
- Limits: per body rotation `MinMaxJoint` `[-2.2, 2.2]` rad (66 limits).
- Locators: `FloorL`/`FloorR` attached to humanoid feet and projected down to
  ground plane `y=0` at rest; used as support contacts by `BalanceSolver`.
- Collision geometry: 10 approximate spheres/capsules (hips/head spheres, leg/
  arm capsules) with radii/heights for probe/reporting/future bridge use.
- Physical properties: 22 humanoid body masses (total 84.5 kg) with zero CoM
  offsets; `BalanceSolver` uses these for center-of-mass computation.
- Inverse bind pose: 167 transforms populated from the first VRM skin's inverse
  bind matrices (skinning in the demo renderer still uses the original VRM data
  through `VrmRenderer`).
- Coordinates/units: VRM/glTF meters, +Y up, right-handed, character facing −Z,
  preserved end-to-end (core is unit-agnostic). `VrmRenderer` expects transforms
  indexed by VRM bone order; `demo_main` maps Momentum joint components through
  `vrmBoneToJoint` and converts via `KawaiiBridge::toKawaii` each update.
- `--probe` prints the model summary: for the reference asset
  `joints=167 humanoidJoints=54 modelParams=66 limits=66 locators=2
  collisionShapes=10 physicalProperties=22 inverseBindPose=167` and
  `FloorL@(-0.044,0.000,0.031) FloorR@(0.045,0.000,0.031)`.

## Scenario details and observed results (reference VRM)

Reach target: left hand from initial `(-0.295, 0.988, -0.016)` to
`(-0.455, 1.308, -0.436)`, i.e. a forward/up/outward reach-for-cup goal.
`PoseSolveOptions`: GN `maxIterations=60`, `threshold=1e-4`,
`regularization=1e-4`, line search on, `limitWeight=0.5`, quadratic pose prior
weight `0.03` toward initial parameters (keeps unconstrained joints natural).

- **rest**: initial arms-down pose; no solve.
- **pose**: error `0.00794323`, 8 iterations, converged, max target error
  `0.0463 m`; ~0.5 ms solve.
- **balance**: `BalanceSettings` support plane normal `(0,1,0)` offset `0`,
  `contactHeight=0.12`, support joints left/right feet, plant contacts weight
  `3.0`, CoM weight `6.0`, target CoM at support-contact centroid projected
  onto support plane (`projectComToSupportCenter=true`,
  `projectComToSupportPlane=true`). Error `0.01487`, 7 iterations, converged,
  max target error `0.0983 m`; contacts `2`; CoM `(-0.017, 1.054, 0.001)`,
  projected CoM `(-0.017, 0, 0.001)`, target `(0, 0, 0.031)`, support centroid
  `(0.003, 0, 0.033)`, CoM error `0.0347 m`, foot plant drift `0.0042 m`; ~0.6 ms
  solve.
- **ragdoll** (`--time 1.0`): `KawaiiPhysics::PhysicsNode` root `J_Bip_C_Hips`
  (kinematic root), `161` descendants simulated; damping `0.18`, stiffness
  `0.02`, cone limit `75°`, radius `0.02 m`, gravity `(0, -9.8, 0)` m/s²,
  fixed substepping 60 fps up to 4 substeps, ground collision on,
  `maxJointDelta=0.8368 m` after 1 s; deterministic and stable over multi-second
  pre-roll (probe `--time 3.0` finite, `maxJointDelta ~1.50 m`).
- **physics-aware** (`--time 1.0`): first solves the balance scenario (same
  solver/balance metrics), then runs the bridge around the solved pose with
  damping `0.35`, stiffness `0.75`, cone limit `30°`; `maxJointDelta=0.4434 m`
  after 1 s showing physics response around the balanced reaching pose.

Capture set under `MomentumLib/docs/captures/`:
`demo-rest.png`, `demo-pose.png`, `demo-balance.png`, `demo-ragdoll.png`,
`demo-physics-aware.png`, and 2x2 `demo-scenarios-grid.png` (pose / balance /
physics-aware / ragdoll). Reference captures are OpenGL.

## Physics bridge (`integration/KawaiiPhysics`)

`MomentumKawaiiBridge` is separate from the MomentumLib core and links
`MomentumLib::MomentumLib` + `KawaiiPhysics::KawaiiPhysics` only when enabled.
`PoseAdapter` implements Kawaii `SkeletonView` + `PoseBuffer` over a Momentum
`Character`/`SkeletonState` (rest local transforms from joint offsets/
pre-rotations, current local/component transforms, component output apply,
write-back). `PhysicsBridge` owns a `KawaiiPhysics::PhysicsNode` + services/
ground provider, configures root/exclude/additional roots/physics settings/
gravity/limits/ground, and provides deterministic `step(pose, time, dt)` through
`preUpdate` + `evaluate` and applies component outputs back to the adapter.

Limitations:

- The bridge is a bone-dynamics pseudo-physics integration; the ragdoll demo
  anchors the hips as a kinematic root and simulates descendants. It is not a
  full rigid-body complementarity ragdoll.
- The demo uses a single VRM humanoid mapping and authored mass/limit/contact
  defaults; other rigs may need adapter/fixture tuning.
- Skinning in the demo renderer uses the original VRM loader data (unlit
  compatibility path); `VrmCharacter`/`VrmRenderer` patterns are adapted from
  the sibling Kawaii demo with attribution in `PROVENANCE.md`.
- Metal target builds; LabGL Metal screenshot readback remains
  white/overexposed (OpenGL captures are the visual reference). Interactive
  GPU/display FPS is not measured headlessly.
