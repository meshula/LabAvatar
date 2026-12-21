# Demonstration notes and captures

Tasks: `mom-demo-adapter`, `mom-demo-harness`, `mom-demo-poser`,
`mom-demo-ragdoll`, `mom-demo-docs-captures`.

## Scenario matrix

| Mode | What it shows | Deterministic capture command |
|---|---|---|
| `rest` | Initial MomentumLib model pose (arms-down VRM rest) rendered through LabGL | `momentum_demo_gl --vrm "$VRM" --mode rest --no-animation --still docs/captures/demo-rest.png` |
| `pose` | Gumby-style target solve: left hand reaches `(-0.455,1.308,-0.436)` | `... --mode pose --no-animation --still docs/captures/demo-pose.png` |
| `balance` | Same reach with planted foot contacts + CoM centered over support contacts | `... --mode balance --no-animation --still docs/captures/demo-balance.png` |
| `ragdoll` | Whole-descendant Kawaii bone simulation collapses from relaxed pose under gravity/ground | `... --mode ragdoll --time 1.0 --no-animation --still docs/captures/demo-ragdoll.png` |
| `physics-aware` | Auto-balanced reach held with moderate physics stiffness/damping response | `... --mode physics-aware --time 1.0 --no-animation --still docs/captures/demo-physics-aware.png` |

`$VRM` is a local VRoid VRM asset path (reference validation used
`Victoria_Rubin.vrm`; not committed). No machine-specific paths are baked into
CMake/docs.

Reference captures (OpenGL):
- `captures/demo-rest.png`
- `captures/demo-pose.png`
- `captures/demo-balance.png`
- `captures/demo-ragdoll.png`
- `captures/demo-physics-aware.png`
- `captures/demo-scenarios-grid.png` — 2x2 comparison (pose / balance /
  physics-aware / ragdoll).

## Probe output summary (reference asset)

```
=== mode=rest ===
momentum_demo: mode=rest solveMs=0.00 reachHandJoint=89 targets=1
  reach: handStart=(-0.295,0.988,-0.016) target=(-0.455,1.308,-0.436)
=== mode=pose ===
momentum_demo: mode=pose solveMs=0.47 reachHandJoint=89 targets=1
  solver: error=0.00794323 iterations=8 converged=1 maxTargetError=0.0462911
=== mode=balance ===
momentum_demo: mode=balance solveMs=0.57 reachHandJoint=89 targets=1
  solver: error=0.0148663 iterations=7 converged=1 maxTargetError=0.0982569
  balance: contacts=2 com=(-0.017,1.054,0.001) projectedCom=(-0.017,0.000,0.001)
  comTarget=(0.000,0.000,0.031) supportCentroid=(0.003,0.000,0.033)
  comError=0.034685 supportError=0.00418914
=== mode=ragdoll time=1.0 ===
momentum_demo: mode=ragdoll solveMs=0.00 reachHandJoint=89 targets=1
  physics: rootBone=J_Bip_C_Hips modifyBones=161 sceneTime=1.000 maxJointDelta=0.836811
=== mode=physics-aware time=1.0 ===
momentum_demo: mode=physics-aware solveMs=0.58 reachHandJoint=89 targets=1
  solver: error=0.0148663 iterations=7 converged=1 maxTargetError=0.0982569
  balance: contacts=2 com=(-0.017,1.054,0.001) projectedCom=(-0.017,0.000,0.001)
  comTarget=(0.000,0.000,0.031) supportCentroid=(0.003,0.000,0.033)
  comError=0.034685 supportError=0.00418914
  physics: rootBone=J_Bip_C_Hips modifyBones=161 sceneTime=1.000 maxJointDelta=0.443369
```

## Notes / limitations

- `VrmModelAdapter` is a demo-level parametric model construction: body
  humanoid rotations only (22 bones × 3 = 66 model params), limits ±2.2 rad,
  `Floor*` support locators projected to `y=0`, authored masses and
  capsule/sphere collision approximations. Fingers/face/hair/skirt remain at
  rest rotations and follow FK as descendants.
- `PoseSolver`/`BalanceSolver` use a quadratic parameter prior
  (`priorWeight=0.03`) toward the initial pose to keep the unconstrained
  solution natural; without it the single hand target can be met by extreme
  torso/leg configurations.
- `BalanceSolver` constrains the CoM component in the support plane (horizontal
  balance) to the support-contact centroid and plants foot contacts and foot
  orientations at their initial world transforms; balance diagnostics report
  CoM, projected CoM, support centroid, CoM error, and foot-plant drift.
- Physics modes use the optional `MomentumKawaiiBridge` over the sibling
  `KawaiiPhysicsLib` bone-dynamics engine; see `examples/README.md` for tuning
  and pseudo-physics limitations. `--time` pre-roll is deterministic at 1/60 s.
- Metal target builds; OpenGL captures are the visual reference (LabGL Metal
  readback limitation). Headless solver solve times are milliseconds-scale on
  the reference asset; interactive GPU FPS is measured in verification notes.
