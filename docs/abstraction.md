# LabAvatar abstraction and dependency map

Task: `rec-arch` (inceptor)

```
┌──────────────────────────── Optional LabGL demo ──────────────────────────────┐
│ examples/rig_demo_gl (GL; MTL on Apple)                                       │
│  reuses MomentumLib/examples/vrm_character.* + vrm_renderer.* (adapted demo)   │
│  LabGL host/camera + diagnostic overlay (skeleton categories/root links/etc.) │
│  CLI/modes/probe/captures                                                     │
└───────────────┬───────────────────────────────────────────┬──────────────────┘
                │ links LabAvatar + LabGL/LabCamera/     │
                │ LabGeomVoxSplat (examples only)           │
                ▼                                           ▼
┌──────────────────────────── LabAvatar library ─────────────────────────────┐
│ include/LabAvatar/{RcsfMapping,RigModel,ReconciledPose,          │
│   AccessoryPhysics,Diagnostics,VrmSpring}.h + src/LabAvatar/                  │
│  - RCSF canonical/VRM/Momentum mapping data (CC BY-SA attributed)             │
│  - Source rig classification: anatomical/rigid/structural/accessory chains   │
│  - Momentum anatomical Character builder + pose/balance inputs                │
│  - Root-driven Kawaii accessory PhysicsNodes (accessory-only simulation)      │
│  - Composite transforms indexed by VRM node + diagnostics/invariants          │
│  - Deterministic, meter/Y-up/-Z units, no new third-party deps                │
│ Links: MomentumLib::MomentumLib + KawaiiPhysics::KawaiiPhysics                │
│ Does NOT modify either core; no LabGL headers in library core.                │
└───────────────┬───────────────────────────────────────────┬──────────────────┘
                ▼                                           ▼
┌────────────────────────────┐                 ┌────────────────────────────────┐
│ MomentumLib (anatomical)   │                 │ KawaiiPhysicsLib (accessory)   │
│ Character/Skeleton/FK/     │                 │ PhysicsNode root/additional    │
│ PoseSolver/BalanceSolver/  │                 │ roots, limits, ground, forces  │
│ SupportContacts/Parameter  │                 │ (no Momentum/Kawaii core       │
│ Prior/etc.                 │                 │ changes; roots kinematic)      │
└────────────────────────────┘                 └────────────────────────────────┘
```

## Ownership rules

- **Anatomical bones** (canonical RCSF VRM mapping + rigid anatomical helpers):
  Momentum skeleton/Character/FK/solver only.
- **Accessory bones** (`J_Sec_*`/`HairJoint-*` reference naming policy, configurable):
  Kawaii chains; not in Momentum skeleton; root transform driven from its
  nearest Momentum anatomical/rigid ancestor driver + rest-relative offset.
- **Structural/mesh-group nodes** (`Face`, `Body`, `Root`, `Hairs`, `Hair001`,
  `secondary`) remain rigid/structural in Momentum skeleton (rest transforms),
  never accessory physics.
- **Renderer contract:** `ReconciledPose::liveComponentTransforms()` returns
  `Momentum::Transform` (uniform scale, translation/rotation) indexed by VRM
  source node index (`VrmCharacter.bones` order/node index), converted to
  `KawaiiPhysics::Transform` for the reused `VrmRenderer`.
- **No leakage:** `LabAvatar` public headers depend on Momentum types and
  (for pose contracts) Kawaii integration/skeleton types only as needed; LabGL/
  VRM loader/asset details stay in `examples/`. Neither core includes the other's
  headers or LabAvatar internals.

## Licensing boundary

- `MomentumLib`, `KawaiiPhysicsLib`, and demo code retain their existing
  attribution/license notices.
- RCSF-derived mapping table/generator/docs are CC BY-SA 4.0 (Nick Porcino /
  LabRCSF commit `e53d4ad`) with attribution, change indication and share-alike
  notice in `THIRD_PARTY/LabRCSF.md` and `PROVENANCE.md`.
