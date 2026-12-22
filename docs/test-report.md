# LabAvatar test report

Task: `rec-verify-tests`

## Environment

- Host: macOS (AppleClang 21, Release `-O3`), C++20.
- Build: `cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DLABAVATAR_BUILD_TESTS=ON`.
- Command: `ctest --test-dir build --output-on-failure`.
- No VRM asset, LabGL, or network access is required for any test target.

## Result: 8/8 LabAvatar CTest targets pass (21/21 including MomentumLib + KawaiiPhysicsLib)

| Target | Type | Cases / scope | Result |
|---|---|---|---|
| `test_rcsf` | unit | 94 canonical rows, 56 VRM / 70 Momentum mappings, commit pin, VRM `-` gaps (`leftThumbTip`, eyelid row), grouped Momentum names (`Spine1/2/etc` → `c_spine1/c_spine2`), lookup/negative cases | 1 passed, 0 failed |
| `test_rcsf_drift` | tool check (optional, when `reference/LabRCSF` present + Python 3) | Runs `tools/gen_rcsf_mapping.py --check`; generated `RcsfMappingData.inc` must byte-match table regenerated from `reference/LabRCSF/skels/{_canonical,VRM,Momentum}.toml` | passed |
| `test_rig` | unit | synthetic classification/counts/chains/drivers/rest-relative metadata, Momentum joint/parameter counts, invalid parent ordering and empty-rig errors, fail-safe unknown node → `RigidExtra`, VRM 0.x `leftThumbIntermediate` alias remains anatomical without an RCSF row, canonical names for mapped thumb bones | 3 passed, 0 failed |
| `test_joint_limits` | unit | MHR-derived anatomical limit coverage for all 22 body humanoid controls, spine totals partitioned over `spine`/`chest`/`upperChest`, knee/elbow/foot/toe hinge and locked axes, initial arms-down pose inside shoulder bounds, and `RigModel::build` populating `Character::parameterLimits` from the anatomical table | 3 passed, 0 failed |
| `test_physics` | integration | root-driven Kawaii stepping with synthetic accessory chains (Hair/Skirt/Sleeve), anatomical/face-eye rigidity, root-follow error, accessory-only motion, deterministic repeated stepping (bitwise same transforms), base-only `--no-physics` path, per-group simulated counts, runtime group stiffness/damping/radius and procedural wind strength updates (deterministic + invariants preserved, reset restores state), and avatar `ComponentMotion` world movement/rotation with wind | 4 passed, 0 failed |
| `test_vrm_spring` | unit | stdlib JSON/VRM0 spring parsing (`boneGroups`/`colliderGroups`), mapping aggregation to Hair/Skirt Kawaii stiffness/damping/radius profiles, missing/invalid file rejection | 2 passed, 0 failed |
| `test_diagnostics` | unit | probe text counts/chains/invariant PASS lines, rejected eye/root physics outputs do not modify anatomical bones and fail rejected-output invariant, no-accessory rig fails root-follow invariants instead of silently passing, `AccessoryPhysics::initialize` error | 2 passed, 0 failed |
| `test_regression` | regression | old all-descendants melt scenario impossible: eyes/FaceEye/helpers never accessory, accessories absent from Momentum skeleton, head rotation + 30 physics steps still gives face/eye and anatomical rigidity ≤1e-6 (measured ~1e-17..1e-16), root follow 0, accessory motion >1e-5 | 1 passed, 0 failed |
| `test_gumby_pose` | unit/integration | Gumby target solving (head aim, hand reach, unreachable/failure retention, prior), elbow/knee pole sides, all contact modes (free/toe-plant/balance-left/right/both), contact seeding/transitions, reset/determinism, World-target placement conversion, `GumbyPoseState::apply` + `ReconciledPose`/`Diagnostics` invariants, stance nuance and contact-priority conflict, simultaneous multi-target composition | 6 passed, 0 failed |

CTest output:

```text
1/8 Test #1: test_rcsf ........................   Passed
2/8 Test #2: test_rig .........................   Passed
3/8 Test #3: test_physics .....................   Passed
4/8 Test #4: test_diagnostics .................   Passed
5/8 Test #5: test_regression ..................   Passed
6/8 Test #6: test_joint_limits ................   Passed
7/8 Test #7: test_vrm_spring ..................   Passed
8/8 Test #8: test_rcsf_drift ..................   Passed
100% tests passed, 0 tests failed out of 8
```

The umbrella `LabAvatar` root build (MomentumLib 6 + KawaiiPhysicsLib 8 +
LabAvatar 8) passes 21/21 CTest targets; see
`docs/manipula-avatar/verification.md`.

## Additional coverage from demo probes

The headless demo `--probe` path was also exercised on the reference VRM
(`Victoria_Rubin.vrm`) in `rest`, `pose`, `balance`, `motion`,
`--no-physics`, wind/stiffness overrides, and moved `--target` runs; all 7
diagnostic invariants passed in every run (see the `r-rec-verify` todo9 review record).

## Notes / residual gaps

- `test_rcsf_drift` is skipped automatically when the optional
  `reference/LabRCSF` checkout or Python 3 is absent, so the core build has no
  new dependency; the generator remains a dev-time stdlib-only script.
- Reference-asset structural counts (167 nodes → 54/14/6/25/68) are verified
  by the demo probes with the local VRM asset (the same VRoid sample was later
  added to `LabGL/assets/Victoria_Rubin.vrm` for the Manipula Avatar showcase);
  synthetic fixtures cover the same classification paths.
- Interactive GPU/display FPS is not covered by automated tests; headless
  probe timings are reported separately.


## GumbyPose additions (`test_gumby_pose`)

- Added `include/LabAvatar/GumbyPose.h`, `src/LabAvatar/GumbyPose.cpp`, and
  `tests/test_gumby_pose.cpp` (6 cases; see `showcase/manipula_avatar/docs/
  gumby-tests.md` in LabGL for the detailed case matrix).
- No MomentumLib/KawaiiPhysics components were ported; live Momentum
  constraints/solver cover all first-cut Gumby targets/contacts
  (`docs/gumby-impl.md`).
- Current full CTest run (`~/lab/LabAvatar/build`): **21/21 passed**
  (`test_gumby_pose` included; MomentumLib + KawaiiPhysicsLib targets remain
  green).
