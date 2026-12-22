# GumbyPose implementation note (live LabAvatar)

Task: `t-gumby-labavatar-ports`, `t-gumby-core-solver`, `t-gumby-contacts-impl`
in LabGL `p-gumby` (implemented in the live `~/lab/LabAvatar` package).

## Files

- `include/LabAvatar/GumbyPose.h` — public target/contact/mode state, solve
  result diagnostics, stateless `GumbyPoseSolver` and stateful
  `GumbyPoseState`.
- `src/LabAvatar/GumbyPose.cpp` — constraint assembly, contact seeding/modes,
  warm-start solve, diagnostics, reset/apply.
- `tests/test_gumby_pose.cpp` — head aim, hand reach/unreachable/failure
  retention, elbow/knee pole side, all contact modes, state lifecycle,
  placement-aware world targets, determinism, `ReconciledPose::apply` +
  LabAvatar invariants (`ctest`: `test_gumby_pose`).

## Port decision re-validation (`t-gumby-labavatar-ports`)

Re-checked the port/defer matrix in
`LabGL/showcase/manipula_avatar/docs/gumby-solver-design.md` against live
`MomentumLib` during implementation:

- Existing live `SkeletonSolverFunction`, `GaussNewtonSolver`,
  `PositionErrorFunction`, `OrientationErrorFunction`, `AimErrorFunction`,
  `FixedAxisErrorFunction`, `LimitErrorFunction`,
  `ParameterPriorErrorFunction`, `CenterOfMassErrorFunction` (with
  `projectToPlane`), `PlaneErrorFunction`, `computeSupportContacts` and
  `computeCenterOfMass` cover all first-cut targets and contact modes.
- `GumbyPoseSolver` builds one `SkeletonSolverFunction` per solve with
  explicit tiered weights, soft limits and optional prior.
- **Result: zero Momentum/Kawaii components need porting for the first cut.**
  No reference source was copied or edited. Deferred port triggers remain as
  documented (e.g. relative joint constraints or surface-locator contacts only
  if a concrete contract test fails).

## Implementation decisions / tuning notes

- **Weights:** tier-2/3 defaults from the design are kept (`handWeight=1.5`,
  `footWeight=1.5`, `footOrientationWeight=2.0`, `elbow/kneePoleWeight=0.4`,
  `hipWeight=0.35`, `chestWeight=0.25`, `comWeight=6.0`, `planeWeight=4.0`,
  `limitWeight=0.5`, `contact positionWeight=3.0`, `facingWeight=2.5`).
  Tier-1 balance support weights were tuned up to `supportPlantWeight=100.0`,
  `supportOrientationWeight=75.0` because with 4.0/3.0 a conflicting far
  hip/chest stance guide dragged planted feet ~3 cm off their targets
  (violating the contract that tier-3 guides relax first). With 100/75 planted
  contacts stay within ~1 cm even under an extreme conflicting guide while CoM
  error is reported as off-balance instead of moving the feet.
- **Prior:** default `priorWeight` tuned from 0.02 to **0.002** (all model
  parameters are regularized; 0.02 visibly biased reachable hand targets
  beyond the 0.01 m position tolerance on the test fixture). `GumbyPoseState`
  uses the baseline pose as the prior when `priorTargets` is empty; direct
  `GumbyPoseSolver` calls skip the prior when empty.
- **Pole hints:** elbow/knee pole targets become weighted position hints on a
  point lying on the reachable bend circle (derived from rest bone lengths and
  the shoulder/hip→hand/foot chord) toward the requested pole side. Pole
  diagnostics report the angle between actual and requested bend-side
  directions; acceptance uses `poleTolerance = 0.35 rad` (tier-3 directional
  guides), separate from `angleTolerance = 0.05 rad` for aim/orientation/facing.
- **Toe contact offset:** `GumbyContacts` now has `hasToeOffset`/`toeOffset`.
  When unset, the solver derives a rest-grounded toe contact offset from the
  model (the point below the toe joint at the rest support plane), analogous
  to `RigModel`'s `FloorL`/`FloorR` locators, so default `ToePlant` starts from
  current/rest toe contacts with no teleport. `toeOffset` is a local offset on
  the toe joint and can be overridden with `hasToeOffset=true`.
- **Contact seeding:** for active sides without explicit targets, contacts are
  seeded from the support plane projection of the current foot floor locator
  (or foot-joint fallback) for balance modes, or the current toe contact point
  for `ToePlant`. Seeded targets are cached by `GumbyPoseState` within a mode;
  explicit targets are preserved across mode switches. Sources are reported in
  diagnostics (`explicit`, `floor-locator`, `foot-joint-fallback`, `toe-joint`).
- **Mode ownership:** `GumbyContacts::mode` is the single source of truth;
  `GumbyPoseState::setContactMode` mutates it and clears seeded default
  contacts.
- **Placement dirty tracking:** `GumbyPoseState` compares `options.placement`
  against the last seen placement and only re-dirties for enabled World-space
  targets/contacts or a changed component-space support plane, so horizontal
  path translation/yaw does not force unnecessary solves for component-space
  targets.
- **Failure retention:** solves run on a candidate parameter copy; parameters
  are committed only when finite diagnostics are produced. Otherwise the last
  valid parameters remain and `result.valid=false` with a message.
- **Apply path:** `GumbyPoseState::apply(const RigModel&, ReconciledPose&)` calls
  `ReconciledPose::applyMomentumState(model, evaluateMomentumState(model,
  parameters()))`. No skeleton or accessory transform is written directly.
