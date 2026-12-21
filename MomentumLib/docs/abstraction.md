# Abstraction, dependency boundary, and extraction map

Task: `mom-arch` (inceptor)  
Inputs: historical survey records retained in the `r-mom-survey` todo9 rope, `docs/architecture.md`.

## 1. Goal of the abstraction

Separate MomentumLib's portable pose-solver core from every incidental
environment of upstream Momentum (Eigen/drjit/math containers, Python bindings,
file loaders, rasterizers, GUI/apps) and from every host/demo environment
(LabGL, LabCamera, LabGeomVoxSplat, VRM loading, KawaiiPhysics bone dynamics).
The core exposes a neutral C++20 API and self-contained model; optional
integration layers depend on the core, never the reverse.

## 2. Dependency boundary

```
┌──────────────────────────── Optional host/demo layer ─────────────────────────────┐
│ MomentumLib/examples (LabGL showcase demo)                                        │
│   VRM loader (LabGeomVoxSplat cgltf_vrm)  →  VrmModelAdapter → Momentum Character  │
│   LabCamera/showcase host + skinned renderer + scenarios/captures                  │
│                                                                                    │
│ Optional bridge: MomentumKawaiiBridge (integration/KawaiiPhysics)                  │
│   implements Kawaii SkeletonView/PoseBuffer over Momentum state; maps physics,      │
│   ragdoll/physics-aware step/handoff                                              │
└───────────────┬───────────────────────────────────────────┬────────────────────────┘
                │ allowed: demo links MomentumLib,        │ allowed: bridge links
                │ LabGL/LabCamera/LabGVS, optional        │ MomentumLib + KawaiiPhysics
                │ bridge; bridge links KawaiiPhysics      │
                ▼                                          ▼
┌──────────────────────────── MomentumLib core ─────────────────────────────────────┐
│ include/MomentumLib/{Common,Math,Model,Solver,Pose,Integration?}                  │
│   Math neutral types/transform/sparse matrix/RNG/linear algebra                   │
│   Model skeleton/joint/parameter transform/limits/character/state/FK/skinning     │
│   Solver options/interface/GN/GD/skeleton solver function/error-function base     │
│   Pose constraints/error functions/support contacts/pose+balance facade           │
│ Dependencies: C++20 standard library only (Threads only if ever needed)           │
│ No Eigen, drjit, Dispenso, pybind11, nlohmann_json, fmt/spdlog, file loaders,     │
│ CUDA/SIMD, LabGL/LabCamera/LabGVS, KawaiiPhysics, UE/Jolt.                        │
└───────────────────────────────────────────────────────────────────────────────────┘
                 ▲                                          ▲
                 │ independent core; no LabGL/Kawaii headers│
       ┌─────────┴─────────┐                       ┌──────────┴──────────┐
       │ KawaiiPhysicsLib  │                       │ reference/momentum  │
       │ (sibling core)    │                       │ (provenance/ref)    │
       └───────────────────┘                       └─────────────────────┘
```

Hard rules checked in verification:

1. Core target compiles/tests without optional examples/bridge and without any
   third-party include/link dependency beyond standard library/Threads.
2. Public core headers under `MomentumLib/include/MomentumLib/` and core sources
   contain no includes/references to Eigen/drjit/Dispenso/pybind/nlohmann,
   LabGL/LabCamera/LabGeomVoxSplat, `KawaiiPhysics/` or momentum `io`/
   `momentum/rasterizer` paths.
3. `KawaiiPhysicsLib` core/demo are not modified to depend on MomentumLib; the
   bridge is a MomentumLib optional integration target using Kawaii's public
   `include/KawaiiPhysics/Integration/` contracts (and public `Library/` API).
4. Demo asset paths are cache/CLI provided, never baked machine paths.

## 3. Module responsibilities and upstream correspondence

| MomentumLib module | Responsibility | Upstream conceptual source | Rewrite/split notes |
|---|---|---|---|
| `Common/` | Error/check/diagnostic helpers, string/span utilities | `momentum/common/{exception,checks,log,string}.h` | Replace fmt/spdlog/Dispenso with standard library; drop parallel/progress/profile/aligned unless required |
| `Math/` | Vec/Quat/Transform/Mat, angle/Euler helpers, sparse row matrix, small dense linear algebra/solver primitives, seeded RNG | `momentum/math/{types,transform,constants,utility,random,span_compat}.h`, solver normal-equation math | Rewrite Eigen aliases/templates to concrete `Scalar=double` types; preserve transform composition/rotation conventions used by FK/derivatives |
| `Model/` | Skeleton/joint/parameter transform/limits/character/state/FK/derivatives/locators/collision geometry/skinning/physical properties/builder | `momentum/character/{joint,skeleton,parameter_transform,parameter_limits,character,character_state,skeleton_state,joint_state,locator*,collision_geometry*,skin_weights,linear_skinning}.h/.cpp`, `JointPhysicalProperties` | Strip IO/remap/simplify/blend-shape/pose-shape/face/texture/marker code; neutral containers; programmatic builder instead of loaders; double storage |
| `Solver/` | Solver options/interface, dense Gauss-Newton with enabled-parameter subset/regularization/line search, gradient descent baseline, skeleton solver function, error-function base | `momentum/solver/{solver,solver_function,gauss_newton_solver,subset_gauss_newton_solver,gradient_descent_solver}.h/.cpp`, `momentum/character_solver/{skeleton_solver_function,skeleton_error_function,skeleton_derivative}.h/.cpp` | Dense neutral matrix/vector math; explicit finite/error checks; defer sparse/QR/trust-region; deterministic order |
| `Pose/` | Constraint/error-function implementations (position, orientation, aim, fixed-axis, distance/joint-to-joint, limits, CoM, support contacts, floor/plane), support-contact utilities, new `PoseSolver`, `BalanceSolver` facade | `momentum/character_solver/{position,orientation,aim,fixed_axis,limit,center_of_mass,support_contacts,floor,plane*,distance,joint_to_joint*,error_function_types}.h/.cpp`, `transform_pose` concepts | Rewrite selected functions; drop camera/vertex/SDF/skinned-locator families initially; PoseSolver/BalanceSolver are project-owned orchestration over constraints/CoM/contacts |
| `integration/KawaiiPhysics/` (optional) | Map Momentum state/pose ↔ Kawaii `SkeletonView`/`PoseBuffer`/physics/ragdoll step/handoff | none in Momentum upstream; host contracts from `KawaiiPhysicsLib/include/KawaiiPhysics/Integration/` | Not linked into core; optional bridge target; deterministic meters/seconds mapping |
| `examples/` (optional) | VRM loader/adapter, LabGL showcase host/renderer, scenario/CLI/capture harness | Kawaii demo patterns (`examples/vrm_*`, `demo_main`, `recorded_animation`, CMake helpers) | Adapted/copy into MomentumLib examples with attribution/notes; no Kawaii/LabGL headers in core |

Names in the public headers use `namespace Momentum` and `PascalCase` types;
source files follow upstream-ish `snake_case` basenames or module grouping
documented in `PROVENANCE.md`. Upstream algorithm names/conventions retained
where practical for comparison. `Character` stores `double` instead of upstream
`float`; this is an intentional documented divergence made possible by the
rewrite, while joint transform order, parameter transform mapping, derivative
axis conventions, CoM/support math, and limit semantics remain faithful.

## 4. Host contracts and adapter boundary

The core has no dependency on a host scene/asset system. Host-facing seams are
plain C++ data/APIs:

- **Model/pose adapter:** host constructs a `Character` (via `CharacterBuilder`
  or its own adapter) with skeleton, parameter transform, limits, locators,
  collision geometry, skinning/inverse binds, optional physical properties. It
  reads `SkeletonState::jointStates[i].transform` (and skinning helpers) to
  drive rendering/physics.
- **Solver/pose targets:** host supplies `PoseTarget`/constraint data in world
  units; reads residuals/diagnostics; advances model parameters with
  deterministic solve steps.
- **Support/balance:** host supplies `SupportPlane`, contact locators/joints,
  CoM masses/settings; reads `BalanceDiagnostics`/`SupportContact` list.
- **Physics bridge:** optional bridge implements Kawaii's public host
  contracts (`SkeletonView`, `PoseBuffer`, optionally ground/collision/wind
  providers) over Momentum state, with explicit coordinate/unit mapping. The
  core only needs to expose skeleton names/hierarchy/rest transforms, current
  local/component transforms and setters/readers via its public model API; it
  does not include Kawaii headers.

### 4.1 Demo-specific mapping policy (VRM)

- Extend the existing Kawaii demo's VRM loading/rendering patterns in a new
  `MomentumLib/examples` tree; `VrmModelAdapter` creates a Momentum model:
  - skeleton joints from VRM bones in parent-before-child order, with
    `translationOffset`/`preRotation` derived from rest local transforms;
  - model parameters via `ParameterTransform` sparse rows: per-joint rotation
    controls for selected/humanoid joints plus root translation (and optional
    scale) mapped to joint-parameter rows; document name mapping;
  - limits authored as fixture defaults for humanoid joints plus root/translation
    ranges;
  - locators for targets and `Floor*` support contacts on feet/hands from
    humanoid bone rest offsets; collision spheres/capsules approximating
    humanoid segments; default masses/CoM/inertia from body segments in
    `PhysicalProperties` (optional, documented demo defaults);
  - mesh vertices/indices/skin weights/inverse bind matrices for renderer and
    optional skinning checks.
- Coordinate/unit policy: core is unit-agnostic; demo stays in VRM/glTF meters,
  +Y up, right-handed, facing −Z. No hidden scaling in the bridge; all settings
  (gravity, radii, ground height, masses) use matching units.

## 5. Extraction/rewrite principles

1. Preserve behavior where relied on by the solver: joint transform order
   (`Parent * T * Rpre * Rz * Ry * Rx * S`), scale `exp2(sc)`, sparse
   parameter transform application/offsets, FK derivative axes, CoM residual
   and projection-plane semantics, support-contact/floor-locator conventions,
   limit types/weights, and Gauss-Newton update structure.
2. Replace infrastructure, not algorithms: remove Eigen/drjit/Dispenso/
   pybind/nlohmann/loaders; use portable `double` math/containers and a
   programmatic model builder; keep hot loops straightforward and deterministic.
3. Defer nonessential surface: sequence/differentiable/SIMD solvers, vertex/
   SDF/camera error functions, blend shapes/shape IO, Python bindings, Ozz.
4. Keep optional coupling one-way: demo/bridge can include core and external
   libs; core never includes them. KawaiiPhysicsLib stays an independent sibling.
5. Provenance is part of the abstraction: every upstream module/file area maps
   to hoist/rewrite/drop in `PROVENANCE.md` with commit id, reason, and
   destination; MIT notice preserved.

## 6. Risks handled by this boundary

- **Eigen-heavy upstream vs no new dependencies:** addressed by neutral math
  rewrite with concrete API and finite-difference/invariant verification.
- **Momentum model loaders/Python vs VRM demo:** addressed by programmatic
  builder/fixture and VRM→model adapter; no Momentum IO or JSON dependency.
- **Physics/ragdoll scope:** addressed by optional bridge around KawaiiPhysics
  host contracts; core stays kinematic-only; ragdoll approximations documented.
- **Precision/units drift:** addressed by single double core scalar, unit-agnostic
  core, explicit demo meter/Y-up/-Z conventions and conversion tests.
- **Build/asset complexity:** addressed by optional examples/bridge, package/
  local/FetchContent discovery helpers, empty asset defaults, asset-free core
  tests, clean dependency audit in verification.
