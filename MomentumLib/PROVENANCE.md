# MomentumLib provenance

## Upstream source

- Upstream checkout: `reference/momentum` (facebookresearch/momentum)
- Commit: `f7f3f99b1996c065bad57d90e61e8027f8d485b3`
- Describe: `v0.1.116-10-gf7f3f99b19`
- License: MIT License, Copyright (c) Meta Platforms, Inc. and affiliates
  (`reference/momentum/LICENSE`). The upstream license is copied verbatim to
  `MomentumLib/LICENSE`; this project is not endorsed by or affiliated with
  Meta.

MomentumLib is a selective C++20 rewrite/extraction of the functional pose core
of Momentum. It does not copy upstream Python bindings, file loaders, build
packaging, generated forward-declaration machinery, or excluded modules. The
portable core uses standard-library C++20 only (`Scalar = double`); no Eigen,
drjit, Dispenso, pybind11, nlohmann_json, file loaders, or visualization/backend
dependencies are present in core headers, sources, or the installed package.

## Disposition legend

- **rewrite** — algorithm/behavior/names modeled on upstream, reimplemented in
  neutral C++20 without upstream third-party dependencies.
- **defer** — considered relevant but intentionally omitted from the current
  release.
- **drop** — out of scope for MomentumLib.
- **project-owned** — new design/code with no upstream Momentum source file.

## Upstream mapping (landed files)

| Upstream area (`reference/momentum/momentum/...`) | Disposition | Landed MomentumLib destination / notes |
|---|---|---|
| `common/{exception,checks,string,span_compat}.h` | rewrite | `include/MomentumLib/Common/{Error.h,Checks.h}`, `src/MomentumLib/Common/Error.cpp` — std-only error/check helpers; no fmt/spdlog/Dispenso |
| `common/{log,parallel,progress_bar,profile,aligned,maybe_atomic}.h`, `common/*.cpp` | drop/defer | no logging/thread-pool/progress subsystem in core |
| `math/{types,transform,constants,utility,random*}.h` | rewrite | `include/MomentumLib/Math/{Types.h,Random.h}` — concrete `Scalar=double` Vec/Quat/Mat/Transform, uniform scalar scale, deterministic splitmix64 `Random` |
| `math/{online_householder_qr,scratch_matrix,sparse_online_householder_qr}.h` / normal-equation solver usage | rewrite | `include/MomentumLib/Math/LinearAlgebra.h` — dense matrix/vector helpers + Gaussian-elimination linear solver; no Eigen |
| `math/support_polygon.*`, `math/generalized_loss.*`, `math/mppca.*`, `math/covariance_matrix.*`, `math/intersection.h`, `math/mesh.*`, `math/coordinate_system.*` | defer/drop | not required by the selected pose/balance slice; mesh container minimal in `Model/Character.h` |
| `character/joint.h` (`JointT`, `JointPhysicalProperties`) | rewrite | `include/MomentumLib/Model/Joint.h` — double scalar, physical properties retained |
| `character/skeleton.{h,cpp}` | rewrite | `include/MomentumLib/Model/Skeleton.h`, `src/MomentumLib/Model/Skeleton.cpp` — hierarchy validation, lookup, ancestor/common-ancestor/children queries |
| `character/parameter_transform.{h,cpp}`, `character/types.h` | rewrite | `include/MomentumLib/Model/ParameterTransform.h`, `src/MomentumLib/Model/ParameterTransform.cpp` — `SparseRowMatrix`, `ParameterSet`, model/joint params, identity/empty builders, `apply`, active-joint computation; loader/remap/simplify/blendshape helpers omitted |
| `character/parameter_limits.{h,cpp}` | rewrite | `include/MomentumLib/Model/ParameterLimits.h`, `src/MomentumLib/Model/ParameterLimits.cpp` — `MinMax`, `MinMaxJoint`, `MinMaxJointPassive`, `Linear`, `LinearJoint`, `HalfPlane`, ellipsoid data/helpers; passive clamping. (`Ellipsoid` constraint rows in `LimitErrorFunction` are currently deferred = 0 rows.) |
| `character/joint_state.{h,cpp}`, `character/skeleton_state.{h,cpp}`, `character/skeleton_utility.h` | rewrite | `include/MomentumLib/Model/SkeletonState.h`, `src/MomentumLib/Model/SkeletonState.cpp` — FK order `World = Parent * T * Rpre * Rz * Ry * Rx * S`, `S = exp2(sc)`, derivative axes, `transformAtoB`; validated by finite-difference tests |
| `character/{character,character_state}.{h,cpp}` | rewrite | `include/MomentumLib/Model/Character.h`, `src/MomentumLib/Model/Character.cpp` — Character, CharacterParameters/State, locators, collision geometry, minimal mesh/skin weights, inverse bind pose, physical properties, linear skinning (`computeSkinningTransforms`/`applySSD`) |
| `character/{locator,locator_state,collision_geometry,collision_geometry_state,skin_weights,linear_skinning}.{h,cpp}` | rewrite | consolidated into `Model/Character.h/.cpp` for the selected API; support/contact helpers in `Pose/SupportContacts.*` |
| `character/{blend_shape*,pose_shape*,marker*,texture_classification*,character_utility*,inverse_parameter_transform*,sdf_collision_geometry.h}` | defer/drop | not needed for first pose/balance/ragdoll release |
| `solver/{solver,solver_function}.h` | rewrite | `include/MomentumLib/Solver/Solver.h`, `src/MomentumLib/Solver/Solver.cpp` — options/results/function interface/enabled parameter subset; no Eigen |
| `solver/{gauss_newton_solver,subset_gauss_newton_solver}.{h,cpp}` | rewrite | `include/MomentumLib/Solver/GaussNewtonSolver.h`, `src/MomentumLib/Solver/GaussNewtonSolver.cpp` — dense damped GN with enabled subset, regularization retry, line search, deterministic history |
| `solver/gradient_descent_solver.{h,cpp}` | rewrite | `include/MomentumLib/Solver/GradientDescentSolver.h`, `src/MomentumLib/Solver/GradientDescentSolver.cpp` |
| `solver/{gauss_newton_solver_sparse,gauss_newton_solver_qr,online_qr_accumulation,trust_region_qr,jtj_accumulator}.*` | defer/drop | dense solver meets measured demo budget (~0.5–0.6 ms solves); extensible later |
| `character_solver/{skeleton_error_function,skeleton_solver_function,skeleton_derivative}.{h,cpp}` | rewrite | `Solver/SkeletonErrorFunction.h`, `Solver/SkeletonSolverFunction.h/.cpp`, `Pose/Constraints.h` — residual/Jacobian interface + direct sparse parameter mapping in constraint implementations; no Eigen block machinery |
| `character_solver/{position,orientation,aim,fixed_axis}_error_function.{h,cpp}` | rewrite | `Pose/Constraints.h`, `src/MomentumLib/Pose/ConstraintsJoint.cpp` |
| `character_solver/{joint_to_joint_distance,distance}_error_function.{h,cpp}` | rewrite | `Pose/Constraints.h`, `src/MomentumLib/Pose/ConstraintsJoint.cpp` |
| `character_solver/{limit,center_of_mass}_error_function.{h,cpp}` | rewrite | `Pose/Constraints.h`, `src/MomentumLib/Pose/ConstraintsBalance.cpp` |
| `character_solver/{support_contacts,plane_collision_query}.{h,cpp}` (concepts) | rewrite | `Pose/SupportContacts.h/.cpp` — `SupportPlane`, floor-locator (`Floor*`) contacts; collision-shape contact query deferred; `PlaneErrorFunction` in `ConstraintsBalance.cpp` |
| `character_solver/{floor,plane,plane_collision,pose_prior,state}_error_function.{h,cpp}` concepts | rewrite/partial | `PlaneErrorFunction`/`FloorErrorFunction`/`PlaneCollisionErrorFunction` in `Pose/Constraints.*`; project-owned `ParameterPriorErrorFunction` for quadratic parameter priors; full pose-prior/state functions and vertex/SDF/camera families deferred |
| `character_solver/{error_function_types,error_function_utils,...}` | rewrite/partial | constraint structs live with each error function; no vertex-constraint enum machinery |
| `character_solver/{camera_*,collision_error_function*,projection_error_function*,skinned_locator_*,vertex_*,normal_error_function*,model_parameters_error_function*,sdf_collision*,transform_pose*,height_error_function*}` | defer/drop | not needed for first release |
| `character_solver_simd/**`, `character_sequence_solver/**`, `diff_ik/**`, `simd/**` | drop | future optimization/sequence/differentiable features |
| `io/**`, `marker_tracking/**`, `rasterizer/**`, `camera/**`, `gui/**`, `examples/**`, `tutorials/**`, `website/**`, `test/**` | drop/reference | no Momentum IO/loaders/bindings; upstream tests remain behavioral reference only |
| `pymomentum/**`, `axel/**`, `scripts/**`, root pixi/pyproject/CI files | drop | not part of library |
| Generated `fwd.h` pointer alias macros | replace | standard containers/types in MomentumLib |

## Project-owned work

These are new project work, not upstream Momentum source:

- `include/MomentumLib/Math/LinearAlgebra.h`, `Random.h` additions and concrete
  neutral math implementation.
- `include/MomentumLib/Model/ParameterTransform.h/.cpp` concrete serialized
  sparse API (`SparseRowMatrix` / `ParameterSet` defined in `Math/SparseMatrix.h`).
- `include/MomentumLib/Pose/PoseSolver.h/.cpp` (`PoseTarget`/target factory,
  per-target error reporting, solve options/prior hookup) — Gumby-style pose
  facade.
- `include/MomentumLib/Pose/BalanceSolver.h/.cpp` (`BalanceSettings`,
  `BalanceDiagnostics`, `computeCenterOfMass`, support-contact planting,
  support-plane-projected CoM auto-balance) — project-owned orchestration over
  the ported CoM/support/limit primitives.
- `include/MomentumLib/Pose/Constraints.h` (`ParameterPriorErrorFunction`,
  unified constraint structs/APIs) and `Pose/SupportContacts.h/.cpp`
  (`SupportPlane`/`SupportContactList` API).
- `include/MomentumLib/Model/CharacterBuilder.h/.cpp` — programmatic model
  builder with validation (no file loaders).
- `integration/KawaiiPhysics/{CMakeLists.txt,KawaiiBridge.h,KawaiiBridge.cpp}` —
  optional `MomentumKawaiiBridge` target: conversions, `PoseAdapter`
  (`SkeletonView`/`PoseBuffer` over Momentum state), `FlatGroundProvider`,
  `BridgeConfig`, `PhysicsBridge` deterministic `step` over
  `KawaiiPhysicsLib`'s public `PhysicsNode`/Integration contracts. No Kawaii
  code was moved into MomentumLib core.
- `cmake/MomentumLibConfig.cmake.in`; `cmake/{labgl,labcamera,labgeomvoxsplat}.cmake`
  are adapted from the sibling `KawaiiPhysicsLib/cmake/` helper patterns
  (renamed functions/cache variables; demo-only discovery).
- `examples/{vrm_character.h,vrm_character.cpp,vrm_renderer.h,vrm_renderer.cpp}`
  are copied/adapted from `KawaiiPhysicsLib/examples/` (same project
  attribution) and continue to use the Kawaii demo's math types in the optional
  example layer. `examples/vrm_model.h/.cpp` (VRM-to-MomentumLib parametric
  model adapter + probe) and `examples/demo_main.cpp` (LabGL host/scenarios/
  modes/captures, adapted from the Kawaii demo host/camera patterns) are new
  work.
- `tests/*`, `docs/*` (user-facing architecture, abstraction, demo, usage
  documentation, and captures), `CMakeLists.txt`, `PROVENANCE.md`, `README.md`
  (with attributed upstream README excerpts), and `LICENSE` (verbatim copy of
  `reference/momentum/LICENSE`). Historical charter, survey, layout,
  install/verification, test, and review records are retained in the
  `p-momentum` todo9 review ropes.

## Audit and deviations

- Core dependency audit (verification): grep of
  `include/MomentumLib/` and `src/MomentumLib/` finds no Eigen, drjit,
  Dispenso, pybind11, nlohmann, LabGL/LabCamera/LabGeomVoxSplat,
  KawaiiPhysics/KawaiiBridge, momentum IO, torch/CUDA tokens; includes are
  standard library + MomentumLib headers only. `libMomentumLib.a` has no core
  `target_link_libraries` third-party dependency; installed config has no
  `find_dependency` entries. Optional bridge/demo link KawaiiPhysics/LabGL only
  in their own optional targets.
- Precision deviation: upstream `Character` stores float model data with
  templated solvers; MomentumLib intentionally uses `Scalar=double` throughout
  core. FK order, `exp2(sc)` scale, parameter transform mapping, derivative
  axis conventions, CoM projection, and limit semantics follow upstream.
- Auto-balance/pose facade and parameter prior are project-owned composition
  over ported primitives; they do not claim upstream Momentum classes.
- `Ellipsoid` parameter limit carries data/factory and is accepted by builder,
  but `LimitErrorFunction` emits zero residual rows for it in this release
  (deferred; tests assert current row count).
- Demo/scene limitations are documented in `examples/README.md` and
  `docs/demo.md`: body-only 66 rotation parameters, authored limits/masses/
  locator/collision defaults, hips-anchored pseudo-physics ragdoll via optional
  bridge, unlit VRM renderer, OpenGL reference captures.

## Change log

- Survey/layout baseline created from upstream commit
  `f7f3f99b1996c065bad57d90e61e8027f8d485b3`.
- Create phase: landed Common/Math/Model/Solver/Pose core and optional
  `integration/KawaiiPhysics` bridge; core built/test-verified without bridge.
- Demo phase: landed LabGL/VRM adapter/harness/poser/ragdoll/physics-aware demo,
  docs/captures; adapted Kawaii demo sources attributed.
- Verification phase: test suite expanded to 6 CTest targets (5 core + optional
  bridge); clean core install/consumer and standalone examples builds verified;
  dependency/provenance mapping audited against landed files.
