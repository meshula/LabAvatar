# MomentumLib architecture and public API

Task: `mom-arch` (inceptor)  
Inputs: historical charter and survey records retained in the `r-mom-survey` todo9 rope.

## 1. Purpose

MomentumLib is a standalone C++20 library for a universal kinematic and
physically aware character pose solver. It factors the functional model/solver
core out of Momentum and pairs it with a sibling LabGL demonstration and an
optional `KawaiiPhysicsLib` bridge. This document is the design contract for the
create/demo/verification tasks; public headers and `docs/usage.md` become the
source of truth once implemented.

## 1.1 Implementation status (release)

This document was authored as a forward-looking design contract. The shipped
implementation follows the decisions below with these concrete status notes:

- **Core library**: `MomentumLib` static library builds with C++20 standard
  library only (no Eigen/drjit/pybind/nlohmann/LabGL/Kawaii includes or third-party
  core links) and installs/export `MomentumLib::MomentumLib` with a clean
  downstream consumer (`docs/usage.md`; historical audit retained in the `r-mom-verify` todo9 rope).
- **Modules delivered**: Common error/checks; Math concrete `Scalar=double`
  Vec/Quat/Mat/Transform, sparse row matrix/`ParameterSet`, dense linear algebra,
  deterministic `Random`; Model skeleton/joint/parameter transform/limits/FK/
  derivative axes/skinning/character/builder; Solver interface + dense damped
  Gauss-Newton (enabled subset/regularization/line search) + gradient descent +
  `SkeletonSolverFunction`; Pose constraints (position, orientation, aim,
  fixed-axis, point/joint-to-joint distance, limits, center of mass with
  projection plane, plane/floor clearance, project-owned quadratic
  `ParameterPriorErrorFunction`), support contacts, `PoseSolver` facade, and
  `BalanceSolver` with planted contacts/orientations and support-plane-projected
  CoM target/diagnostics.
- **Tests**: 6 CTest targets when bridge enabled (5 core-only:
  `test_smoke`, `test_math`, `test_model`, `test_solver`, `test_pose_balance`;
  plus optional `test_physics_bridge`), including finite-difference Jacobian
  checks, derivative-axis finite differences, determinism/negative cases
  (historical test report retained in the `r-mom-verify` todo9 rope).
- **Optional integration**: `MomentumKawaiiBridge` is a separate target over
  `KawaiiPhysicsLib` public `PhysicsNode`/Integration contracts (`PoseAdapter`,
  `FlatGroundProvider`, `PhysicsBridge`); core builds/tests remain independent
  with bridge off.
- **Demo**: `MomentumLib/examples` builds `momentum_demo_gl` (+ Metal target on
  Apple) with VRM-to-model adapter (`167` joints, `66` body rotation params,
  `66` limits, `FloorL/R` locators, `10` collision shapes, `22` mass
  properties), LabGL/LabCamera host, and `rest`/`pose`/`balance`/`ragdoll`/
  `physics-aware` modes with deterministic captures
  (`MomentumLib/docs/demo.md`; historical verification retained in the `r-mom-verify` todo9 rope).
- **Deferred/deviations**: `Ellipsoid` limit data/factory exists but
  `LimitErrorFunction` emits zero rows in this release; full pose-prior/state
  functions, vertex/SDF/camera/skinned-locator error functions, sequence/SIMD/
  differentiable solvers, sparse/QR/trust-region solvers, blend/pose shapes, IO
  loaders, Python bindings, Ozz binding, and full rigid-body complementarity
  dynamics remain deferred. Core scalar is `double` (upstream float Character);
  auto-balance/pose facade/prior and demo physics bridge are project-owned
  composition over ported primitives. Demo values/limits/masses/collision/root
  anchoring are authored fixture defaults; see `PROVENANCE.md` and demo docs.

## 2. Core decisions

| Decision | Choice |
|---|---|
| Library/package | `MomentumLib` static library, alias `MomentumLib::MomentumLib`, CMake package `MomentumLib`, config `MomentumLibConfig.cmake` |
| Namespace | `namespace Momentum` in public headers/sources |
| Language/build | C++20, CMake ≥ 3.20, warnings enabled, optional tests/examples/bridge, install/export |
| Core dependencies | C++20 standard library only; `Threads::Threads` only if needed. **No Eigen, drjit, pybind11, nlohmann_json, Dispenso, fmt/spdlog, file loaders, LabGL/Kawaii includes, or new third-party libraries** |
| Scalar type | `using Scalar = double` throughout the core for simplicity/accuracy; model data stores `double`. Demo/renderer converts to float where its renderer requires it. Document divergence from upstream's float-stored `Character` in `PROVENANCE.md` |
| Units/frames | Unit-agnostic core; all offsets, skeleton translations, limits, collision/contact values use the caller's chosen length unit. Demo uses VRM/glTF meters, +Y up, right-handed, character facing −Z |
| Model source | Programmatic `CharacterBuilder`/C++ fixtures; no model file loaders in core. Demo constructs the model from the existing VRM loader |
| Solver | Dense Gauss-Newton with enabled-parameter subset + regularization/line search; Gradient descent as a simple fallback/baseline. Optional sparse/QR later |
| Pose/balance | Project-owned `PoseSolver` facade over the solver/error-function layer; auto-balance orchestrated from CoM + support contacts + planted foot constraints + limits |
| Physics | Core has no physics dependency; optional separate `MomentumKawaiiBridge` target over `KawaiiPhysicsLib` host contracts, plus demo-level VRM/renderer adaptation |
| Provenance | Upstream file/algorithm mapping and MIT attribution in `MomentumLib/PROVENANCE.md`; preserve upstream class/algorithm names where practical |

## 3. Module and repository layout

```
MomentumLib/
  CMakeLists.txt
  cmake/
    MomentumLibConfig.cmake.in
    labgl.cmake, labcamera.cmake, labgeomvoxsplat.cmake   # demo-only discovery helpers
  include/MomentumLib/
    Common/         Error.h, Checks.h                      # std-only diagnostics
    Math/           Types.h, SparseMatrix.h, Random.h      # Vec/Quat/Transform/Mat, SparseRowMatrix, seeded RNG
    Model/          Joint.h, Skeleton.h, ParameterTransform.h, ParameterLimits.h,
                    SkeletonState.h, Character.h, CharacterBuilder.h
    Solver/         Solver.h, GaussNewtonSolver.h, GradientDescentSolver.h,
                    SkeletonSolverFunction.h, SkeletonErrorFunction.h
    Pose/           Constraints.h, SupportContacts.h, PoseSolver.h, BalanceSolver.h
    Integration/    (optional pure host/bridge-facing contract types if needed)
  src/MomentumLib/  implementations mirroring the module directories
  integration/
    KawaiiPhysics/  optional bridge target sources (not part of core target)
  tests/            portable CTest targets using plain C++20 test harness
  examples/         optional LabGL showcase demo (MomentumLib core + LabGL/VRM + optional bridge)
  docs/             architecture, abstraction, demo, usage, captures, README
  PROVENANCE.md
  LICENSE / NOTICE (MIT attribution)
```

Include style: public headers use `<MomentumLib/Module/Header.h>`; implementation
files include their own header first, then MomentumLib headers, then standard
library headers. No SDK/LabGL/Kawaii headers in core public headers or sources.

## 4. Public API sketch (target shape)

Names below are illustrative but the responsibilities and data flow are
binding on create tasks. Exact parameter/struct refinements may be made by
implementation without changing the boundaries.

### 4.1 Math and model

```cpp
namespace Momentum {

using Scalar = double;
struct Vec2 { Scalar x, y; };
struct Vec3 { Scalar x, y, z; };
struct Vec4 { Scalar x, y, z, w; };
struct Quat { Scalar x, y, z, w; };          // Hamilton, identity (0,0,0,1)
struct Mat3 { ... }; struct Mat4 { ... };
struct Transform {
  Vec3 translation{};
  Quat rotation{0, 0, 0, 1};
  Scalar scale = 1;                          // uniform scale matches upstream Transform
};
// quaternion/axis-angle/Euler helpers, transform compose/inverse/point transform
// SparseRowMatrix: row-wise (column, value) sparse map + apply/transpose helpers

struct ParameterSet { /* dynamic/bit vector over model parameters */ };
using ModelParameters = std::vector<Scalar>;
using JointParameters = std::vector<Scalar>;  // 7 * numJoints, tx ty tz rx ry rz sc
using ModelParameters = std::vector<Scalar>;  // numModelParameters

struct Joint {
  std::string name;
  int parent = -1;                            // root = -1; parent index < child index
  Quat preRotation{0, 0, 0, 1};
  Vec3 translationOffset{};
};
struct Skeleton {
  std::vector<Joint> joints;
  void validate() const;                      // throws on hierarchy cycle/order violations
  int findJoint(std::string_view name) const; // -1 if absent
  int findJointOrThrow(...) const;
  bool isAncestor(int joint, int ancestor) const;
};

struct ParameterTransform {
  std::vector<std::string> names;
  SparseRowMatrix transform;                  // rows = 7*numJoints, cols = numModelParameters
  std::vector<Scalar> offsets;
  std::vector<bool> activeJointParams;
  std::map<std::string, ParameterSet> parameterSets; // optional named groups
  static ParameterTransform identity(const std::vector<std::string>& jointNames);
  static ParameterTransform empty(int numJointParameters);
  JointParameters apply(const ModelParameters& modelParams) const;
  JointParameters apply(const CharacterParameters& params) const;
  // computeActiveJointParams(enabled)
};

enum class LimitType { MinMax, MinMaxJoint, MinMaxJointPassive,
                       Linear, LinearJoint, Ellipsoid, HalfPlane };
struct ParameterLimit { LimitType type; ...; Scalar weight = 1; };
using ParameterLimits = std::vector<ParameterLimit>;

struct JointPhysicalProperties {
  std::string jointName; int jointIndex = -1;
  Scalar mass = 0; Vec3 centerOfMassOffset{}; Mat3 inertia{}; Quat inertiaRotation{};
};

struct Locator { std::string name; int parent = -1; Vec3 offset; };
struct CollisionGeometry { /* sphere/capsule/box approximations with parent joint */ };
struct Mesh { std::vector<Vec3> vertices; std::vector<uint32_t> indices; ... };
struct SkinWeights { /* per-vertex joint indices + weights, up to 4 */ };

struct Character {
  Skeleton skeleton;
  ParameterTransform parameterTransform;
  ParameterLimits parameterLimits;
  std::vector<Locator> locators;
  CollisionGeometry collision;
  Mesh mesh;
  SkinWeights skinWeights;
  std::vector<Transform> inverseBindPose;
  std::vector<JointPhysicalProperties> physicalProperties;
  std::string name;
};

struct JointState {
  Transform localTransform, transform;        // world = parent * local
  Mat3 translationAxis, rotationAxis;         // derivative axes (valid if !derivDirty)
  bool derivDirty = true;
  Vec3 getRotationDerivative(int axis, const Vec3& ref) const;
  Vec3 getTranslationDerivative(int axis) const;
  Vec3 getScaleDerivative(const Vec3& ref) const;
};

struct SkeletonState {
  JointParameters jointParameters;
  std::vector<JointState> jointStates;
  void set(const JointParameters&, const Skeleton&, bool computeDerivatives = true);
  // toTransforms, state comparison, transformAtoB, etc.
};

class CharacterBuilder {                      // programmatic, no file loaders
  CharacterBuilder& setSkeleton(Skeleton);
  CharacterBuilder& setParameterTransform(ParameterTransform);
  CharacterBuilder& addLocation(...); addLimit(...); addCollisionShape(...);
  CharacterBuilder& setMesh(...); setSkinWeights(...); setInverseBindPose(...);
  Character build() const;
};
```

At least one built-in test fixture (small humanoid skeleton/model/contacts)
lives in tests/examples helpers, not in core; the class `Character` is generic.

### 4.2 Solver and error functions

```cpp
struct SolverOptions {
  int minIterations = 1;
  int maxIterations = 20;                     // selected defaults tuned in create
  Scalar threshold = 1e-4;                    // relative error change
  Scalar regularization = 1e-3;
  bool lineSearch = true;
};

class SkeletonErrorFunction {
public:
  virtual ~SkeletonErrorFunction() = default;
  void setWeight(Scalar); Scalar weight() const;
  virtual int jacobianSize() const = 0;       // residual rows
  // Evaluate residual rows (size jacobianSize) and optional dense Jacobian block
  // over full model parameters (or active columns); SkeletonSolverFunction maps blocks.
  virtual Scalar evaluate(const ModelParameters& params,
                          const SkeletonState& state,
                          const Character& character,
                          std::span<Scalar> residuals,
                          JacobianWriter* jacobian) const = 0;
};

struct SolverResult {
  Scalar error = 0; int iterations = 0; std::vector<Scalar> finalErrorHistory;
  bool converged = false;
};

class SolverFunction { /* error, jacobian/residual access, updateParameters,
                           enabled parameters, parameter count */ };
class SkeletonSolverFunction : public SolverFunction { /* owns error functions,
  updates SkeletonState and evaluates each */ };
class GaussNewtonSolver { /* dense JtJ + regularization + line search,
  enabled-parameter subset support; solve(params) */ };
class GradientDescentSolver { /* steepest descent baseline */ };
```

Selected concrete error functions in `Pose/Constraints.h` (all expose
constraint structs with joint/local offset/target/weight/name and can be added
to `SkeletonSolverFunction`):

- `PositionErrorFunction` — 3 residuals per constraint, local point offset on a
  parent joint → world target.
- `OrientationErrorFunction` — 3 residual orientation difference between local
  orientation offset and world target quaternion.
- `AimErrorFunction` — aim local point/direction toward global target (direction
  and distance variants or a single practical implementation).
- `FixedAxisErrorFunction` — align local axis to global axis/angle.
- `JointToJointDistanceErrorFunction` / `DistanceErrorFunction` — distance
  goals between joints/points.
- `LimitErrorFunction` — penalizes ParameterLimits violations (MinMax,
  MinMaxJoint/Passive, Linear/LinearJoint, HalfPlane, Ellipsoid semantics as
  implemented; weights honored; passive clamps available).
- `CenterOfMassErrorFunction` — `CenterOfMassConstraint` with joint indices,
  masses, local CoM offsets, target, optional projection plane (normal/offset),
  weight; validates positive total mass; residual projected CoM − target.
- `FloorErrorFunction` / `PlaneErrorFunction` / `PlaneCollisionErrorFunction` —
  keep points/vertices/contacts on/above a support plane (support plane normal +
  offset), contact margins; use locators/collision shapes/support contact data.
- `SupportContacts` utilities — `SupportPlane { normal, offset }`,
  `SupportContact { parentJoint, position, parentOffset }`,
  `computeSupportContacts(character, state, contactHeight, supportPlane, ...)`,
  floor-locator (`"Floor"` prefix) and collision-geometry contact queries,
  plane projection helpers.
- Optional state/pose-prior regularization term if needed by balance solve
  (small weighted residual toward rest/previous parameters).

Derivative convention: joint transform order exactly matches upstream
`World = Parent * T * Rpre * Rz * Ry * Rx * S`, with `S = exp2(sc)`. Analytic
FK axes and Jacobian mapping through `ParameterTransform` are required; tests
compare against finite differences and upstream-derived invariants. Active
joint/parameter filtering is used to skip zero columns. Enabled/disabled model
parameters are held fixed by the solver.

### 4.3 Pose and balance facade (project-owned)

```cpp
enum class TargetKind { Position, Orientation, Aim, FixedAxis };
struct PoseTarget {
  TargetKind kind; int joint; Vec3 localOffset{}; Vec3 localDirection{};
  Vec3 targetPosition{}; Quat targetRotation{}; Vec3 targetDirection{};
  Scalar weight = 1; std::string name;
};
struct PoseSolveOptions { SolverOptions solver; bool warmStart = true; ... };
struct PoseSolveResult {
  SolverResult solver; std::vector<Scalar> maxTargetError; // per target residual norm
  Scalar totalError;
};
class PoseSolver {
public:
  explicit PoseSolver(const Character&);
  PoseSolveResult solve(ModelParameters& params,
                        std::span<const PoseTarget> targets,
                        const PoseSolveOptions& = {}) const;
  // convenience target/solve helpers + diagnostics
};

struct BalanceSettings {
  SupportPlane supportPlane;                 // world support/ground plane
  Scalar contactHeight = 0;                   // floor-locator contact margin
  std::vector<int> supportJoints;             // feet/legs planted contacts (or use Floor* locators)
  Scalar comWeight = 1.0;
  Scalar supportPlantWeight = 1.0;
  bool projectComToSupportCenter = true;      // target CoM over support contact centroid/projection
  Vec3 explicitComTarget{};                   // optional override
};
struct BalanceDiagnostics {
  Vec3 centerOfMass, comTarget;
  std::vector<SupportContact> contacts;
  Vec3 supportCentroid;                       // projected onto support plane
  Scalar comError = 0, supportError = 0, maxTargetError = 0;
};
class BalanceSolver {
public:
  explicit BalanceSolver(const Character&);
  PoseSolveResult solve(ModelParameters& params,
                        std::span<const PoseTarget> poseTargets,
                        const BalanceSettings&,
                        const PoseSolveOptions& = {},
                        BalanceDiagnostics* outDiagnostics = nullptr) const;
  BalanceDiagnostics diagnose(const ModelParameters& params,
                              const BalanceSettings&) const;
};
```

Auto-balance behavior: `BalanceSolver` builds a combined solve with the user
pose goals (for example hand/head targets), foot/support contact position and
orientation constraints derived from current/rest foot plant targets, a
`CenterOfMassErrorFunction` targeting the support centroid (or explicit target)
with configurable weight, and `LimitErrorFunction`/floor constraints. The
counterbalance emerges because CoM is kept over support while limits/feet plant
constrain hip/leg/torso motion. Diagnostics expose CoM, contacts, support
centroid, and residuals so the demo can show pose-only vs auto-balance. The
facade uses deterministic warm starts/iterations and supports stepping.

### 4.4 Physics bridge and ragdoll contract

- Core `MomentumLib` builds with no Kawaii/LabGL dependency. Optional bridge
  target `MomentumKawaiiBridge` (under `integration/KawaiiPhysics/`) links
  `MomentumLib` + `KawaiiPhysics::KawaiiPhysics` only when enabled/examples and
  Kawaii target/package are available.
- Bridge responsibilities:
  - implement Kawaii `SkeletonView`/`PoseBuffer` over a Momentum `Character` +
    `SkeletonState`/`ModelParameters` (bone names/parents/rest/local/component
    transforms; coordinate/unit conversion explicit);
  - map Momentum model joints/locators/physical properties/collision volumes
    into Kawaii physics configuration (`CharacterPhysics`-style chains/bones/
    colliders/constraints, ground/wind/gravity) or provide a thin adapter API
    that the demo/host configures;
  - deterministic step/handoff API for posed, auto-balanced, ragdoll, and
    physics-aware modes, including setting/retrieving poses and blending
    transitions without leaking Kawaii headers into MomentumLib core.
- Exact ragdoll implementation approach is finalized in `mom-core-physics`:
  either a whole-body/humanoid bone-chain ragdoll profile driven through
  Kawaii `PhysicsNode`, or a close host adapter around Kawaii's documented
  per-bone simulation semantics. It must be deterministic, stable over
  multi-second runs, and document any pseudo-physics limitations.

## 5. Runtime/data flow

### 5.1 Kinematic pose solve (Gumby)

```
PoseTarget[] + limits
  -> PoseSolver builds SkeletonSolverFunction over Character
  -> enabled model parameters from ParameterTransform (+ optional fixed root)
  -> iterate GaussNewtonSolver:
       apply ParameterTransform + passive limits -> JointParameters
       FK SkeletonState (derivative axes) -> error functions evaluate
       residuals/Jacobian mapped from joint parameters to model parameters
       solve regularized JtJ delta = -Jtr, line search -> update model params
  -> updated ModelParameters, SkeletonState, residual diagnostics
  -> renderer/adapter reads joint world transforms (or skinning transforms)
```

### 5.2 Auto-balance

```
pose targets (hand/head/...) + support/plant contacts + CoM target
  -> BalanceSolver composes error functions with weights
  -> GaussNewtons solve; diagnostics compute CoM, contacts, support centroid,
     residuals; optional two-stage (pose then balance) warm-started solve
```

### 5.3 Physics-aware/ragdoll loop

```
Momentum pose solve (model params -> SkeletonState)
  -> bridge maps Momentum world/local transforms -> Kawaii SkeletonView/PoseBuffer
  -> Kawaii PhysicsNode preUpdate/evaluate (gravity, colliders, constraints,
     ground/wind, external forces) with fixed substep/deterministic clock
  -> bridge returns authored/simulated bone transforms (or exposes pose buffer)
  -> demo renders simulated character; posed<->ragdoll handoff blends/transfers
     targets/poses via documented mode API
```

## 6. Determinism, threading, errors, real-time rules

- Single-threaded deterministic core. No threads in core unless explicitly
  added later; solver/iteration order and sparse matrix iteration order are
  stable. Seeded `Random` for fixtures/scenarios; no unseeded entropy.
- Errors: invalid hierarchy (cycle/parent order), dimension mismatches,
  non-finite inputs, invalid masses/support/mesh data throw `std::invalid_argument`
  /`std::runtime_error` through `Common/Error.h` helpers with clear messages.
  Solver detects non-finite residuals and fails safely rather than propagating
  NaN. Degenerate enabled parameter sets or zero weights handled gracefully.
- Real-time:
  - expose `SolverOptions` iteration/regularization controls and optionally
    subset solve for only pose parameters;
  - avoid heavy allocations in core inner loops where practical (pre-size
    buffers; small matrices on stack/vectors; sparse parameter transform
    row-wise apply);
  - measure solver step time and demo frame timing in verification; document
    headless vs interactive FPS honestly.
- Units/frames: core performs no hidden unit conversion. Demo/VRM adapter uses
  meters, Y-up, −Z forward; documentation of each adapter/fixture mapping is
  explicit.

## 7. Demonstration architecture

- `MomentumLib/examples/` builds optional demo target(s) (`momentum_demo_gl`,
  plus Metal variant if LabGL targets support it cleanly) using its own copied/
  adapted CMake dependency helpers following Kawaii's package/local/FetchContent
  pattern; no machine-specific paths; `MOMENTUMLIB_DEMO_VRM` empty default plus
  `--vrm PATH`.
- Demo sources:
  - VRM loader (adapt `vrm_character` / LabGeomVoxSplat cgltf_vrm pattern) and
    `VrmModelAdapter` building a Momentum `Character`: topological skeleton with
    rest offsets/pre-rotations, sparse model parameter transform (per-joint
    rotation parameters for selected/humanoid joints + root translation, using
    `ParameterTransform` sparse rows/identity-style mapping), default limits,
    foot/hand support/target locators (`Floor*` for support), collision capsules/
    spheres, mesh/skin weights/inverse binds, default `PhysicalProperties`.
    `--probe` reports skeleton/model parameters/limits/locators/collision/
    physics setup.
  - Renderer adapted from Kawaii `VrmRenderer` CPU skinning (Momentum transform
    types or conversion) with LabGL/LabCamera controls/captures.
  - Demo modes/scenarios: `--mode pose|balance|ragdoll|physics-aware` (names
    finalized in demo tasks), target/scenario controls, deterministic `--still`
    and `--time` pre-roll, recorded/synthetic scenario playback, probe output.
  - Gumby posing scenario drives PoseTargets; auto-balance scenario reaches for
    a cup while BalanceSolver keeps CoM over foot support and plants feet
    (hips/legs visibly counterbalance); ragdoll/physics-aware modes use optional
    Kawaii bridge.
- Documentation/captures: example README with build/run/controls/scenario
  matrix; reference OpenGL stills/grids under `MomentumLib/docs/`; note Metal
  readback and headless-FPS caveats.

## 8. Deferred items / non-goals for this release

- Ozzanimation binding (later if a need is demonstrated).
- Momentum `io` loaders/writers, Python bindings/packaging, marker tracking,
  rasterizer, camera/GUI apps, SIMD/AVX2, CUDA/torch/diff IK/sequence solvers.
- Vertex/SDF/collision-mesh/skinned-locator/camera-projection error functions
  and blend shapes/pose shapes/face expressions unless a concrete demo need
  appears.
- Full rigid-body complementarity dynamics; the ragdoll/physics-aware demo uses
  the documented Kawaii bone-dynamics bridge and states its approximations.
- Windows/Linux packaging and UE integration (local macOS LabGL demo is the
  verification target; CMake remains portable).

## 9. Exit / handoff

This architecture plus `docs/abstraction.md` were reviewed by `r-mom-survey`;
the historical layout plan is retained in the `r-mom-survey` todo9 rope. Create
tasks implement `Math -> Model -> Solver/Constraints -> Pose/Balance -> optional
bridge`; demo tasks implement VRM adapter/harness/scenarios; verification
confirms behavior, dependencies, provenance, captures, and performance, feeding
`r-mom-rollup`. Implementation status and deferred items are summarized in
section 1.1 and `PROVENANCE.md`.
