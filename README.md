# LabAvatar

LabAvatar is a C++20 avatar rig library that joins [KawaiiPhysicsLib](KawaiiPhysicsLib/README.md) and [MomentumLib](MomentumLib/README.md) into one pipeline using the Reference Canonical Skeletal Framework (RCSF) as the anatomical pivot.

- **Anatomical rig (MomentumLib):** canonical humanoid bones, face/eyes/jaw, fingers/toes, rigid helpers, and structural nodes are posed and solved by MomentumLib. They are never simulated by KawaiiPhysics.
- **Accessory rig (KawaiiPhysicsLib):** non-anatomical extension bones (hair, skirt, sleeves, bust, cloth, etc.) are grouped into accessory chains and simulated by KawaiiPhysicsLib.
- **Bridge contract:** each accessory chain root is driven every frame by its Momentum anatomical driver bone (`driver transform * rootRestRelative`); Kawaii modifies only accessory descendants, and anatomical transforms remain authoritative.
- **Diagnostics:** the library exposes classification, chain/root/driver metadata, invariants, region displacement, and probe reporting; the optional LabGL demo renders a diagnostic overlay.

## Core modules

| Module | Responsibility |
|---|---|
| `RcsfMapping` | Canonical/VRM/Momentum lookup tables generated from `reference/LabRCSF` (commit `e53d4ad`; 94 canonical rows, 56 VRM / 70 Momentum mappings), with a stdlib-only generator and drift check (`tools/gen_rcsf_mapping.py --check`). |
| `RigModel` | Deterministic classification of source VRM bones into anatomical, rigid extra, structural, and accessory-chain categories; discovers chain roots, descendants, and Momentum driver attachments. |
| `ReconciledPose` | Base/target `PoseBuffer` and live composite over VRM-indexed transforms; applies Momentum anatomical output and accepts Kawaii output only for accessory descendants. |
| `AccessoryPhysics` | One `KawaiiPhysics::PhysicsNode` per accessory group (`Hair`, `Skirt`, `Sleeve`, `Bust`, `Other`) with driven roots, per-group settings, ground collision, fixed substepping, and optional procedural wind. |
| `JointLimits` | MHR-derived anatomical per-axis rotation limits for the 22 VRM body humanoid controls, remapped into VRM T-pose local axes with explicit hinge/locked axes, spine range partitioning, and A-pose-to-T-pose shoulder compensation. |
| `Diagnostics` | Invariant checks (anatomical authority, root follow, face/eye rigidity, accessory motion, rejected outputs), region metrics, and text probe formatting. |
| `VrmSpring` | Stdlib-only VRM spring/secondary-animation metadata parsing, mapped per accessory group to Kawaii stiffness/damping/radius profiles. |
| `GumbyPose` | Reusable constraint-based ("Gumby") posing over Momentum constraints: head aim, hand+elbow pole, foot+knee pole, hip/chest stance targets, contact modes (`free`, `toe-plant`, `balance-left`, `balance-right`, `balance-both`), weights/priorities, soft limits, warm-start `GumbyPoseState` with dirty tracking/reset, contact seeding, and deterministic diagnostics. See [`docs/gumby-impl.md`](docs/gumby-impl.md). |

On the reference VRM (`Victoria_Rubin.vrm`), the probe reports 167 nodes mapped to 54 anatomical bones (22 body-parameterized controls, 66 parameters), 14 rigid extras, 6 structural nodes, 25 accessory roots, and 68 simulated accessory descendants across 25 chains (13 hair, 6 skirt, 4 sleeve, 2 bust), giving 74 Momentum joints.

## Build and test

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DLABAVATAR_BUILD_TESTS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

The root build builds the sibling `MomentumLib` and `KawaiiPhysicsLib` dependencies and LabAvatar. With tests enabled it runs 21 CTest targets (5 MomentumLib + 8 KawaiiPhysics + 8 LabAvatar including `test_gumby_pose`; the optional `test_rcsf_drift` target runs when `reference/LabRCSF` and Python 3 are available).

## Consuming LabAvatar

Installed package consumers link the single alias target; MomentumLib and KawaiiPhysics are propagated transitively:

```cmake
find_package(LabAvatar CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE LabAvatar::LabAvatar)
```

Public headers are included as `<LabAvatar/...>` and symbols live in `namespace LabAvatar`. The installed package config resolves `MomentumLib` and `KawaiiPhysics` from the same prefix and includes the exported `LabAvatar::LabAvatar` target.

## Optional LabGL demo

Build and run instructions, options, controls, overlay legend, and capture commands are in [`examples/README.md`](examples/README.md). In brief:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DLABAVATAR_BUILD_TESTS=ON -DLABAVATAR_BUILD_EXAMPLES=ON \
  -DLABAVATAR_DEMO_VRM=/path/to/character.vrm
cmake --build build -j
./build/bin/rig_demo_gl --vrm /path/to/character.vrm
```

Modes: `rest`, `pose`, `balance`, `motion` (`sway`). The demo supports deterministic `--time` pre-roll, `--still` capture, `--probe` diagnostics, `--no-physics` comparison, wind/stiffness overrides and sliders, and interactive target dragging. Reference captures are in [`docs/captures/`](docs/captures/).

## Documentation

- [`docs/charter.md`](docs/charter.md) — purpose, rig invariants, acceptance criteria, non-goals.
- [`docs/abstraction.md`](docs/abstraction.md) — ownership rules, dependency map, licensing boundary.
- [`docs/architecture.md`](docs/architecture.md) — module/API contracts, classification rules, root-driven physics, diagnostics, overlay UI.
- [`docs/demo.md`](docs/demo.md) — demonstrated pipeline, modes, overlay legend, reference probe observations, captures.
- [`docs/gumby-impl.md`](docs/gumby-impl.md) — GumbyPose API/module note, port decision (zero Momentum/Kawaii ports for the first cut), weights/contact-seeding/tuning decisions and tests. The LabGL showcase usage is documented in `LabGL/showcase/manipula_avatar/README.md` and `docs/gumby-verification.md` there.
- [`docs/test-report.md`](docs/test-report.md) — test targets, coverage, and results.
- [`docs/review-*.md`](docs/review-rollup.md) — phase gate reviews and follow-ups.
- Historical provenance records (RCSF survey, current-state audit, layout plan, build/dependency audit, demo verification, and the original docs index) are retained in the `p-reconcile` todo9 review ropes (`r-rec-survey`, `r-rec-verify`, `r-rec-rollup`).

## Upstream components

- **LabRCSF** — https://github.com/meshula/LabRCSF (CC BY-SA 4.0). Surveys major skeletal formats and defines the canonical joint set used to bridge KawaiiPhysics, Momentum, and VRM.
- **KawaiiPhysics** — https://github.com/pafuhana1213/KawaiiPhysics (MIT License). Pseudo-physics for secondary character animation; factored free of Unreal Engine in `KawaiiPhysicsLib/`.
- **Momentum** — https://github.com/facebookresearch/momentum (MIT License). Human kinematic motion and numerical optimization; factored free of its research dependencies in `MomentumLib/`.
- **CGLTF / CGLTF_VRM** — single-file glTF 2.0 and VRM 1.0 loaders used by the optional demos.

## Provenance and license

[`PROVENANCE.md`](PROVENANCE.md) records project-owned code, reused sibling code, and LabRCSF-derived material.

LabAvatar is MIT-licensed, Copyright (c) 2026 Nick Porcino; see [`LICENSE`](LICENSE). The root license covers the project except where a module carries its own sub-license:

- `MomentumLib/` retains the upstream Momentum MIT license (Copyright (c) Meta Platforms, Inc. and affiliates); see [`MomentumLib/LICENSE`](MomentumLib/LICENSE).
- `KawaiiPhysicsLib/` retains the upstream KawaiiPhysics MIT license (Copyright (c) 2019-2026 pafuhana1213); see [`KawaiiPhysicsLib/LICENSE`](KawaiiPhysicsLib/LICENSE).
- LabRCSF-derived mapping data/generator/docs are CC BY-SA 4.0 with attribution and share-alike notices in [`THIRD_PARTY/LabRCSF.md`](THIRD_PARTY/LabRCSF.md).
