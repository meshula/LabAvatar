# Provenance and upstream mapping

Upstream source: `reference/KawaiiPhysics` at git commit `5a2d0c2` (2026-12-13), KawaiiPhysics plugin version 1.22.1.

This file records how every file from the upstream runtime module `Plugins/KawaiiPhysics/Source/KawaiiPhysics/{Public,Private}` (80 `.h`/`.cpp` files) maps into the portable layout. Architecture decisions are in `docs/abstraction.md`; the historical hoist/layout plan and source survey are retained in the `r-survey` todo9 rope.

## How to read the mapping

- **hoist**: move the file into `Library/` under its upstream basename (flattened from `ExternalForces/`) and apply only the mechanical/contract adaptation required by `docs/abstraction.md`. Core algorithm order and section structure stay recognizable.

- **split**: upstream file contains both portable engine logic and UE host integration. Portable portion goes to `Library/` under the upstream basename (or noted contract/header); UE-specific host integration is not ported.

- **omit**: UE-only host code (module bootstrap, notifies, Blueprint library, UObject/asset/config/tag wrappers, world subsystem, editor/debug/caches). Not ported; not part of the portable library build.

- Paths are relative to the repository root. `include/KawaiiPhysics/Library/` is the public core header root; `src/KawaiiPhysics/Library/` holds core implementations and private internal headers; `include/KawaiiPhysics/Integration/` holds portable host contracts.

- **Flattening rule**: `Public/ExternalForces/*.h` and `Private/ExternalForces/*.cpp` are hoisted flat into the `Library/` roots. `Public/AnimNotifies/*` and `Private/AnimNotifies/*` are UE-only and not part of the portable engine.

- `reference/` itself and all non-runtime content (editor/Sequencer modules, `KawaiiPhysicsDev` tests, Python tooling, content/config, sample project scaffolding, C#/plugins/editor glue) are excluded from the library hoist. Upstream runtime tests under `Plugins/KawaiiPhysicsDev/Source/KawaiiPhysicsTests` are noted in the `r-survey` todo9 survey rope as behavioral reference only.

Counts across the 80 upstream runtime files: **hoist** 13, **split** 39, **omit** 28.

New files not present upstream and owned by this project (scaffold from `t-core-scaffold`, recorded here for provenance):

- `include/KawaiiPhysics/Library/CoreTypes.h`, `src/KawaiiPhysics/Library/CoreTypes.cpp`: neutral core math/type vocabulary implementing the abstraction decision (no upstream file; used by all hoisted/split ports).
- `src/KawaiiPhysics/Library/KawaiiPhysicsTypes.cpp`: new implementation unit holding the pure gust-envelope helpers (`resolveWindGustEnvelope`, `evaluateEnvelopeAlpha01`) extracted from upstream `Private/KawaiiPhysicsLibrary.cpp` and declared alongside upstream `KawaiiPhysicsTypes.h`; no upstream `.cpp` of this name exists. The core type ports (`KawaiiPhysicsTypes.h`, `KawaiiPhysicsAngleLimit.h/.cpp`, `KawaiiPhysicsCollisionLimits.h`, `KawaiiPhysicsRuntimeInfoTypes.h`, `KawaiiPhysicsSharedCollisionTypes.h`) are hoisted under their upstream basenames with neutral names/enums and editor-only fields stripped; `KawaiiPhysicsSimpleWorldCollision.h` is started with its shared enums and completed by `t-core-collision`.
- `include/KawaiiPhysics/Integration/*.h` (`Skeleton.h`, `Pose.h`, `Evaluation.h`, `CollisionWorld.h`, `Ground.h`, `Wind.h`, `Curves.h`, `ExternalForce.h`, `SharedCollision.h`, `Diagnostics.h`): portable host contracts replacing upstream UE/service types; no host SDK includes.
- `CMakeLists.txt`, `cmake/KawaiiPhysicsConfig.cmake.in`, `cmake/labgl.cmake`, `cmake/labcamera.cmake`, `cmake/labgeomvoxsplat.cmake` (dependency find/FetchContent helpers mirroring LabGL's cmake pattern), `tests/CMakeLists.txt`, `tests/test_common.h`, `tests/test_core.cpp`, `tests/test_types.cpp`, `tests/test_limits.cpp`, `tests/test_angle_limit.cpp`, `tests/test_external_forces.cpp`, `tests/test_simulation.cpp`, `tests/test_collision_constraints.cpp`, `tests/test_invariants.cpp`, `tests/fakes/fake_services.h`, `tests/fakes/fake_skeleton.h`: project build/test scaffolding and fakes.
- Demo and project-owned example files (no upstream counterpart): `examples/CMakeLists.txt`, `examples/demo_main.cpp`, `examples/vrm_character.{h,cpp}`, `examples/vrm_renderer.{h,cpp}`, `examples/vrm_physics.{h,cpp}`, `examples/recorded_animation.{h,cpp}`, `examples/README.md`, `examples/animations/skirt_sway.anim` (recorded clip, format in `docs/recorded-animation.md`). `examples/` links LabGL/LabCamera/LabGeomVoxSplat only for the optional demo; the core library target does not depend on them.
- `README.md`, `LICENSE`, user-facing `docs/` (`abstraction.md`, `architecture.md`, `usage.md`, `recorded-animation.md`, and OpenGL demo captures), and this file: project README with attributed excerpts from the upstream README, a verbatim copy of the upstream MIT `LICENSE`, architecture/usage/format documentation, verified OpenGL demo captures, and provenance records. Historical survey, layout, physics-verification, test-report, and review records are retained in the `p-kawaii` todo9 review ropes.

Any later pure helper implementations extracted from split upstream files remain under the upstream basename (`KawaiiPhysicsLibrary.cpp`, etc.); new helper `.cpp` files added during the core port are recorded here as they are created.

**Naming exception for mergeability:** retained upstream basenames in `Library/` that contain upstream concepts (e.g. `AnimNode_KawaiiPhysics*.cpp`, `*DataAsset.h`) are provenance/merge identifiers only. Portable C++ types, namespaces, macros and public headers use neutral `KawaiiPhysics::` identifiers and contain no UE types or API references; UE-named upstream wrappers/classes are not ported.

When updating from upstream, diff the upstream commit range against the last recorded commit, map changed files through the tables below, and record the new commit/version here. UE-only host integration from upstream is not ported.

## Public headers

| Upstream file | Action | Portable destination | Notes |
|---|---|---|---|
| `Public/AnimNode_KawaiiPhysics.h` | split | `include/KawaiiPhysics/Library/AnimNode_KawaiiPhysics.h` (portable node settings/state/simulation API, neutral types) | Split by concern; preserve section/name order and keep algorithm-facing declarations in core. |
| `Public/AnimNode_KawaiiPhysicsSharedPublisher.h` | split | `include/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsSharedPublisher.h` (portable shared-publisher helper/state, if kept) | Portable publish helper protocol in core; UE node lifecycle/tags not ported. |
| `Public/AnimNotifies/AnimNotifyState_KawaiiPhysicsAddExternalForce.h` | omit | — | UE UAnimNotify/UAnimNotifyState; omits entirely from portable core. |
| `Public/AnimNotifies/AnimNotifyState_KawaiiPhysicsSetAlpha.h` | omit | — | UE UAnimNotify/UAnimNotifyState; omits entirely from portable core. |
| `Public/AnimNotifies/AnimNotifyState_KawaiiPhysicsSettingsMultiplier.h` | omit | — | UE UAnimNotify/UAnimNotifyState; omits entirely from portable core. |
| `Public/AnimNotifies/AnimNotify_KawaiiPhysicsAddExternalForce.h` | omit | — | UE UAnimNotify/UAnimNotifyState; omits entirely from portable core. |
| `Public/AnimNotifies/AnimNotify_KawaiiPhysicsSettingsMultiplier.h` | omit | — | UE UAnimNotify/UAnimNotifyState; omits entirely from portable core. |
| `Public/AnimNotifies/AnimNotify_KawaiiPhysicsTriggerGust.h` | omit | — | UE UAnimNotify/UAnimNotifyState; omits entirely from portable core. |
| `Public/ExternalForces/KawaiiPhysicsExternalForce.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsExternalForce.h` (portable base force, filters, space conversion) | Replace FComponentSpacePoseContext/FInstancedStruct/TObjectPtr<UObject> with EvaluationContext/Services/ownerTag contracts. |
| `Public/ExternalForces/KawaiiPhysicsExternalForce_Basic.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Basic.h` (flat hoist, neutral types/contracts) | Constant/interval force. Portable force math in core; curve evaluates via Curve1D contract. |
| `Public/ExternalForces/KawaiiPhysicsExternalForce_Curve.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Curve.h` (flat hoist, neutral types/contracts) | Curve-driven force. Portable math; FRuntimeFloatCurve replaced by Curve1D contract. |
| `Public/ExternalForces/KawaiiPhysicsExternalForce_Gravity.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Gravity.h` (flat hoist, neutral types/contracts) | Gravity force. Portable math; character gravity/scale reads become injected service values; host adapter not ported. |
| `Public/ExternalForces/KawaiiPhysicsExternalForce_ProceduralWind.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_ProceduralWind.h` (flat hoist, neutral types/contracts) | Largest force. Portable wind math/params/gust/shared-wind protocol in core; tags/subsystem/debug adapters supplied via contracts; UE-specific adapters not ported. |
| `Public/ExternalForces/KawaiiPhysicsExternalForce_Wind.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Wind.h` (flat hoist, neutral types/contracts) | Scene-wind wrapper in core consuming injected WindProvider samples/curves; UE scene-wind sampling service not ported. |
| `Public/KawaiiPhysics.h` | omit | — | UE module interface and log category; portable logging contract is `Integration/Diagnostics.h`. |
| `Public/KawaiiPhysicsAngleLimit.h` | hoist | `include/KawaiiPhysics/Library/KawaiiPhysicsAngleLimit.h` | Pure geometry over neutral Vec3/Quat/Vec2; direct mechanical port. |
| `Public/KawaiiPhysicsBoneConstraintTypes.h` | hoist | `include/KawaiiPhysics/Library/KawaiiPhysicsBoneConstraintTypes.h` | Constraint data portable; FBoneReference becomes BoneReference and initialization uses SkeletonView. |
| `Public/KawaiiPhysicsBoneConstraintsDataAsset.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsBoneConstraintsDataAsset.h` (plain constraint-data/plain conversion if kept) | UE asset/reflection/regex editor helpers not ported. |
| `Public/KawaiiPhysicsCollisionLimits.h` | hoist | `include/KawaiiPhysics/Library/KawaiiPhysicsCollisionLimits.h` | Portable limit shape structs/caches; mechanical replacement of UE types/macros; editor GUID blocks stripped. |
| `Public/KawaiiPhysicsCustomExternalForce.h` | split | `include/KawaiiPhysics/Integration/ExternalForce.h` (portable custom-force contract) | Replace UCLASS/UFUNCTION callback with portable external-force interface. |
| `Public/KawaiiPhysicsDeveloperSettings.h` | split | `include/KawaiiPhysics/Integration/Evaluation.h` (`SimulationSettings` value struct) | Strip MCP/editor placement fields; portable subset drives portable core. |
| `Public/KawaiiPhysicsGroundProvider.h` | split | `include/KawaiiPhysics/Integration/Ground.h` (`GroundHit`/`GroundProvider`) | UINTERFACE/UPrimitiveComponent pointers replaced by opaque componentId/contract. |
| `Public/KawaiiPhysicsLibrary.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsLibrary.h` (pure helper declarations only) | Core keeps `ResolveWindGustEnvelope`/`EvaluateEnvelopeAlpha01`/runtime-info builder declarations; Blueprint API not ported. |
| `Public/KawaiiPhysicsLimitsDataAsset.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsLimitsDataAsset.h` (plain limits-data container if needed) | Limit shape types live in core `KawaiiPhysicsCollisionLimits.h`. |
| `Public/KawaiiPhysicsMirrorUtils.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsMirrorUtils.h` (mirror math over neutral skeleton/transform types) | Templates use FName/TFunctionRef replaced with portable names/spans/functions. |
| `Public/KawaiiPhysicsPresetDataAsset.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsPresetDataAsset.h` (plain preset data/copy/apply logic where kept) | Property classification/reflection is UE-only. |
| `Public/KawaiiPhysicsRuntimeInfoTypes.h` | hoist | `include/KawaiiPhysics/Library/KawaiiPhysicsRuntimeInfoTypes.h` | Diagnostic snapshot structs; mechanical type/macro replacement; FGameplayTag field becomes neutral tag/string or removed from core snapshot. |
| `Public/KawaiiPhysicsSharedCollisionSubsystem.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionSubsystem.h` (portable registry/entry/slot/protocol + debug info structs) | Opaque group keys/source IDs replace AActor/FGameplayTag; WEAK object keys not ported. |
| `Public/KawaiiPhysicsSharedCollisionTypes.h` | hoist | `include/KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionTypes.h` | Data container of limit arrays; mechanical port. |
| `Public/KawaiiPhysicsSharedPublisherTypes.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsSharedPublisherTypes.h` (shared settings/state/gust protocol data) | Replace FRWLock/FCriticalSection with std::mutex/shared_mutex and FGameplayTag/UE enums with portable equivalents. |
| `Public/KawaiiPhysicsSharedTags.h` | omit | — | Native GameplayTag declaration; group keys become opaque SharedGroupKey in core. |
| `Public/KawaiiPhysicsSimpleWorldCollision.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsSimpleWorldCollision.h` (merge/ordering/transform/ground-box pure helpers + neutral desc) | Split pure helpers from UE gather/asset shapes. |
| `Public/KawaiiPhysicsSyncBone.h` | hoist | `include/KawaiiPhysics/Library/KawaiiPhysicsSyncBone.h` | Portable sync settings/data; FRuntimeFloatCurve becomes Curve1D contract/portable curve; strip editor preview fields. |
| `Public/KawaiiPhysicsTypes.h` | hoist | `include/KawaiiPhysics/Library/KawaiiPhysicsTypes.h` | Core enums/settings/bone state/transient structs/envelope helpers; replace UScriptStruct GC check with portable service if needed. |
| `Public/KawaiiPhysicsWindPresetDataAsset.h` | split | `include/KawaiiPhysics/Library/KawaiiPhysicsWindPresetDataAsset.h` (plain wind-preset data/defaults) | Preset values portable; asset wrapper/tags not ported. |
| `Public/KawaiiPhysicsWindPresetTags.h` | omit | — | Native GameplayTag declarations; preset lookup uses neutral key/string in core. |

## Private implementation

| Upstream file | Action | Portable destination | Notes |
|---|---|---|---|
| `Private/AnimNode_KawaiiPhysics.cpp` | split | `src/KawaiiPhysics/Library/AnimNode_KawaiiPhysics.cpp` (transient queues/handles, reinit state, core init/reset/update paths) | Keep upstream method order; move UE service calls into contract adapters. |
| `Private/AnimNode_KawaiiPhysicsCollision.cpp` | split | `src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsCollision.cpp` (collision resolution, constraints, bridge dummies, portable limit data application) | Core collision loop uses injected CollisionWorld/GroundProvider/SharedCollisionService; UE asset conversion not ported. |
| `Private/AnimNode_KawaiiPhysicsDebug.cpp` | omit | — | UE DrawDebug/PDI debug rendering; portable optional hooks via `DebugRenderer`. |
| `Private/AnimNode_KawaiiPhysicsInternal.h` | hoist | `src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsInternal.h` | Internal shared declarations; profiling/stat macros become neutral hooks or compile-time no-ops. |
| `Private/AnimNode_KawaiiPhysicsModifyBones.cpp` | split | `src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsModifyBones.cpp` (chain/subdivision/dummy pose logic) | Core uses SkeletonView/PoseBuffer/BoneReference; preserve upstream algorithms. |
| `Private/AnimNode_KawaiiPhysicsSharedPublisher.cpp` | split | `src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsSharedPublisher.cpp` (portable publish helper/state/request protocol if separated) | Split helper protocol into core; UE node lifecycle not ported. |
| `Private/AnimNode_KawaiiPhysicsSharedPublisherInternal.h` | omit | — | Internal UE node helper state/tags/weak component pointers; portable protocol state lives in core shared publisher header. |
| `Private/AnimNode_KawaiiPhysicsSimulation.cpp` | split | `src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsSimulation.cpp` (substep plan/settings multipliers/transient forces/Verlet/constraints/wind application/teleport/output interpolation) | Core physics loop uses contracts; `Services` supplies wind/gravity/settings/random; keep upstream file/function layout. |
| `Private/AnimNode_KawaiiPhysicsSyncBone.cpp` | hoist | `src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsSyncBone.cpp` | Portable sync-bone logic on SkeletonView/PoseBuffer/BoneReference and Curve1D. |
| `Private/AnimNotifies/AnimNotifyState_KawaiiPhysicsAddExternalForce.cpp` | omit | — | UE notify implementation; omits from portable core. |
| `Private/AnimNotifies/AnimNotifyState_KawaiiPhysicsSetAlpha.cpp` | omit | — | UE notify implementation; omits from portable core. |
| `Private/AnimNotifies/AnimNotifyState_KawaiiPhysicsSettingsMultiplier.cpp` | omit | — | UE notify implementation; omits from portable core. |
| `Private/AnimNotifies/AnimNotify_KawaiiPhysicsAddExternalForce.cpp` | omit | — | UE notify implementation; omits from portable core. |
| `Private/AnimNotifies/AnimNotify_KawaiiPhysicsSettingsMultiplier.cpp` | omit | — | UE notify implementation; omits from portable core. |
| `Private/AnimNotifies/AnimNotify_KawaiiPhysicsTriggerGust.cpp` | omit | — | UE notify implementation; omits from portable core. |
| `Private/ExternalForces/KawaiiPhysicsExternalForce.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce.cpp` (base filter cache/space conversion/lifecycle over contracts) | Replace pose context/instanced traversal/UObject debug hooks via contracts. |
| `Private/ExternalForces/KawaiiPhysicsExternalForce_Basic.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Basic.cpp` (flat hoist, contract-based) | Portable force evaluation; Curve1D contract for rate curve. |
| `Private/ExternalForces/KawaiiPhysicsExternalForce_Curve.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Curve.cpp` (flat hoist, contract-based) | Portable curve sampling; FRichCurve behind Curve1D/Curve3D contract. |
| `Private/ExternalForces/KawaiiPhysicsExternalForce_Gravity.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Gravity.cpp` (flat hoist, contract-based) | Portable gravity math; character gravity/scale supplied through Services/gravity provider; UE Character adapter not ported. |
| `Private/ExternalForces/KawaiiPhysicsExternalForce_ProceduralWind.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_ProceduralWind.cpp` (flat hoist, contract-based) | Portable wind generator/noise/gust/shared-state protocol; GameplayTag/subsystem/UE debug adapters via contracts; UE-specific adapters not ported. |
| `Private/ExternalForces/KawaiiPhysicsExternalForce_Wind.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Wind.cpp` (flat hoist, contract-based) | Portable wind-force application from injected WindProvider samples; UE scene-wind sampling not ported. |
| `Private/KawaiiPhysics.cpp` | omit | — | UE module/CSV profiler bootstrap; not part of portable library. |
| `Private/KawaiiPhysicsAngleLimit.cpp` | hoist | `src/KawaiiPhysics/Library/KawaiiPhysicsAngleLimit.cpp` | Pure math; direct mechanical port. |
| `Private/KawaiiPhysicsBoneConstraintsDataAsset.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsBoneConstraintsDataAsset.cpp` (portable plain-data constraint generation if retained) | Asset/editor reflection not ported; plain constraint data core. |
| `Private/KawaiiPhysicsCollisionBuffer.h` | hoist | `src/KawaiiPhysics/Library/KawaiiPhysicsCollisionBuffer.h` | Capacity-reusing collision snapshot writer; neutral containers/types. |
| `Private/KawaiiPhysicsCustomExternalForce.cpp` | omit | — | Include anchor for UE UObject class; portable contract lives in `Integration/ExternalForce.h`. |
| `Private/KawaiiPhysicsDeveloperSettings.cpp` | omit | — | Include anchor for UE settings class; portable settings struct in `Integration/Evaluation.h`. |
| `Private/KawaiiPhysicsExternalForcePostApply.h` | hoist | `src/KawaiiPhysics/Library/KawaiiPhysicsExternalForcePostApply.h` | Portable one-shot/post-apply traversal adapted to owned force container; keep algorithm. |
| `Private/KawaiiPhysicsGroundProvider.cpp` | omit | — | Include anchor for UE UINTERFACE; portable contract in `Integration/Ground.h`. |
| `Private/KawaiiPhysicsLibrary.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsLibrary.cpp` (pure helpers: gust envelope, envelope evaluation, runtime-info builder, settings request helper) | Keep pure helper code in core; UE Blueprint API not ported. |
| `Private/KawaiiPhysicsLimitsDataAsset.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsLimitsDataAsset.cpp` (portable plain-data conversion if retained) | Asset wrapper not ported; plain limits data core. |
| `Private/KawaiiPhysicsMirrorTableCache.cpp` | omit | — | Editor-only UMirrorDataTable/USkeleton/FBoneContainer cache; not portable. |
| `Private/KawaiiPhysicsMirrorTableCache.h` | omit | — | Editor-only cache declaration; not portable. |
| `Private/KawaiiPhysicsMirrorUtils.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsMirrorUtils.cpp` (mirror offset/rotation and ref-transform helpers using neutral math/skeleton view) | Provide mirror-vector/quat primitive in core/Integration; UE UMirrorDataTable adapter not ported. |
| `Private/KawaiiPhysicsNodeWarning.h` | omit | — | UE log macro/cached context strings; core uses `Logger` contract with own context formatting. |
| `Private/KawaiiPhysicsPresetDataAsset.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsPresetDataAsset.cpp` (plain preset apply/match/copy if retained) | Reflection-based copy/compare is UE-only; plain preset data logic core. |
| `Private/KawaiiPhysicsPropertyCompare.h` | omit | — | FProperty deep comparison; UE-only. |
| `Private/KawaiiPhysicsSharedCollisionSubsystem.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionSubsystem.cpp` (registry/entry/slot/expiry/merge/publish/read protocol, neutral keys/locks) | Largest split: keep registry protocol core; UE world gather/tick not ported. |
| `Private/KawaiiPhysicsSharedPublisherTypes.cpp` | omit | — | 3-line include anchor; protocol types are header-only in core `KawaiiPhysicsSharedPublisherTypes.h` if needed. No separate core .cpp required. |
| `Private/KawaiiPhysicsSharedTags.cpp` | omit | — | Native GameplayTag definitions; UE-only. |
| `Private/KawaiiPhysicsSimpleWorldCollision.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsSimpleWorldCollision.cpp` (pure sort/merge/transform/ground-box/local-limit math) | Portable geometry conversions accept neutral shape/bounds structs; UE asset conversion not ported. |
| `Private/KawaiiPhysicsSyncBone.cpp` | hoist | `src/KawaiiPhysics/Library/KawaiiPhysicsSyncBone.cpp` | Portable sync application; curve evaluation via Curve1D contract. |
| `Private/KawaiiPhysicsWindPresetDataAsset.cpp` | split | `src/KawaiiPhysics/Library/KawaiiPhysicsWindPresetDataAsset.cpp` (portable built-in preset values/defaults/plain lookup if retained) | Tag/asset wrapper not ported; preset values portable. |
| `Private/KawaiiPhysicsWindPresetTags.cpp` | omit | — | Native GameplayTag definitions; UE-only. |

## Excluded / related upstream content

These are intentionally outside the portable library and are not mapped as library files:

- `Plugins/KawaiiPhysicsSequencer/`: Sequencer track integration, editor/runtime UE module.
- `Plugins/KawaiiPhysics/Source/KawaiiPhysicsEd/`: Unreal editor module, graph nodes, details panels, editing modes.
- `Plugins/KawaiiPhysics/Source/KawaiiPhysics/Content/Python/kawaii_physics_toolset/`: Python/MCP editor tooling and skills.
- `Plugins/KawaiiPhysicsDev/Source/KawaiiPhysicsTests/`: ~40k lines of UE automation/golden tests (behavioral reference only; not compiled without UE).
- Sample project files (`KawaiiPhysicsSample.uproject`, `Source/KawaiiPhysicsSample*`, `Config/`, `Content/`, `Tools/Verification/`).
- Plugin resources/localization/descriptors (`Content/Localization/`, `.uplugin`, `.Build.cs`, resources/config) beyond the runtime sources listed above.
- Reference checkout `reference/` is ignored by this repo and never built into the library.
