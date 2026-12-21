# Review: create reconciliation layer

Task: `r-rec-create` (colleague, review of `ph-rec-create`)

## Inputs reviewed

- `{CMakeLists.txt,LICENSE,PROVENANCE.md,THIRD_PARTY/LabRCSF.md}`
- `include/LabAvatar/{RcsfMapping,RigModel,ReconciledPose,AccessoryPhysics,Diagnostics}.h`
- `src/LabAvatar/*.cpp`, `RcsfMappingData.inc`, `tools/gen_rcsf_mapping.py`
- `tests/*`
- Build/test evidence: Release build + `5/5` CTest targets pass; `gen_rcsf_mapping.py --check`
  matches reference; optional demo build/probes confirm reference-VRM classification
  (54 anatomical, 14 rigid extra, 6 structural, 25 accessory roots, 68 accessory
  simulated, 25 chains, 74 Momentum joints, 66 body params) and all diagnostic
  invariants PASS.

## Findings

- **RCSF mapping:** generated table covers 94 canonical rows with 56 VRM / 70
  Momentum mappings; lookups/`-`/grouped names implemented; generator stdlib-only
  and drift-checked against `reference/LabRCSF`; CC BY-SA 4.0 notice in
  generated file/tool/third-party/provenance docs. Reference commit pinned.
- **Rig model:** deterministic classification handles anatomical humanoid bones
  (including VRM 0.x `ThumbIntermediate` alias and rigid face/eyes/finger tips),
  structural roots/mesh groups, rigid extras (`_end`/`J_Adj_*`), accessory roots
  (`J_Sec_*`/`HairJoint*` policy, configurable fail-safe), accessory propagation,
  chain discovery, rest-relative driver attachment, Momentum anatomical Character
  builder (66 body params, limits, contacts, collision, masses), and rest parity.
- **Root-driven physics:** `ReconciledPose` separates base/target pose from live
  composite; non-accessory transforms come from Momentum; accessory roots driven
  from `MomentumComponent[driver] * rootRestRelative`; `AccessoryPhysics` uses one
  Kawaii `PhysicsNode` per accessory group with root/additionalRoots and
  accessory-only roots; outputs filtered to accessory descendants only; rejected
  anatomical/root outputs impossible; deterministic repeated stepping verified.
- **Diagnostics:** structured counts/chains/regions/invariants and text probe
  format cover anatomical authority, root-follow translation/rotation,
  face/eye rigidity, anatomical rigidity, root motion and rejected outputs;
  tests verify pass detection and failure detection (no-accessories/rejected
  outputs).
- **Boundaries/license:** new sibling layer links MomentumLib and KawaiiPhysicsLib
  without modifying cores; no new runtime dependencies; LabRCSF attribution/
  share-alike documented; reused demo sources by path will be attributed in
  verification/provenance audit.

## Verdict

**pass with non-blocking follow-ups** — create layer satisfies reconciliation
contract and enables demo/overlay work.

## Follow-ups for demo/verification

1. Integrate pipeline into new LabGL demo (`rig_demo_gl`/`rig_demo_mtl`) with
   overlay legend/controls, modes rest/pose/balance/motion, no-physics compare,
   and deterministic captures proving no melt/eye droop plus accessory motion.
2. Baseline demo probe on reference VRM asset; document per-mode probe numbers,
   capture determinism/stability/perf and overlay appearance.
3. Add `docs/test-report.md`, demo README/docs, update root README index; keep
   existing MomentumLib/KawaiiPhysicsLib cores/tests untouched and audit clean
   builds/dependency/license during verification.
4. Minor doc polish: reference VRM classification count currently 25 hair/skirt/
   sleeve/bust chains (not 13 hair roots as earlier rough estimate); update
   survey/architecture notes to match measured probe (25 chains, 68 simulated).
