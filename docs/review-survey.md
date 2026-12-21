# Review: survey & reconciliation design

Task: `r-rec-survey` (colleague, review of `ph-rec-survey`)

## Inputs reviewed

`docs/{charter,architecture,abstraction}.md`,
`THIRD_PARTY/LabRCSF.md`, `PROVENANCE.md`.
The historical RCSF survey, current-state audit, and layout plan are retained
in this review's todo9 rope (`r-rec-survey`).

## Findings

- **Charter/invariants:** explicit anatomical-Momentum vs accessory-Kawaii split,
  accessory-root-driven-by-Momentum-bone contract, strict face/eye rigidity,
  diagnostic UI acceptance criteria, no new deps, RCSF license constraints.
- **RCSF survey:** documents commit `f6c3ea8`, 94-row canonical pivot, 56/38 VRM
  and 70/24 Momentum mapped/missing counts, grouped values (`c_spine1/c_spine2`),
  RCSF non-standard/accessory joint rules, missing/extended/twist/facial mapping
  gaps, and CC BY-SA 4.0 attribution/share-alike obligations.
- **Current-state audit:** correctly pins prior melt on all-161-descendant single
  `PhysicsNode` rooted at hips, face/eye inclusion, global per-bone settings,
  output overwrite; records reference VRM structure (167 nodes, 54 humanoid, 5
  roots, 93 `J_Sec_`/`HairJoint-*` accessories, 12 `_end` + 2 `J_Adj` + 6
  structural non-accessory nodes), reusable seams, scale/rest parity and
  renderer-indexing risks.
- **Architecture:** concrete modules/APIs for `RcsfMapping`, `RigModel`,
  `ReconciledPose`, `AccessoryPhysics`, `Diagnostics`; deterministic
  classification (with fail-safe rigid default and accessory prefixes), chain
  discovery/rest-relative driver attachment, per-group Kawaii nodes (roots
  driven kinematically, accessory-only simulation), base-vs-live compositing,
  diagnostics invariants, overlay visual legend/controls, demo modes, deferred
  limitations.
- **Layout/license:** LabAvatar with CMake, tests, example
  reusing MomentumLib VRM loader/renderer by source path, generated mapping
  table/drift check, separate `THIRD_PARTY/LabRCSF.md` CC BY-SA notice and MIT/
  other attributions, existing cores untouched.

## Verdict

**pass** — survey and reconciliation design are sufficient to start creation.

## Non-blocking follow-ups carried into create/verification

1. Implement generator/drift check and keep mapping table license notice in
   generated file; verify `reference/LabRCSF` stays unmodified.
2. Validate baseline classification on reference VRM: expect 74 non-accessory
   (54 anatomical + 12 rigid `_end` + 2 `J_Adj` + 6 structural) and 93 accessory
   nodes in chains (36 `J_Sec_` + 57 `HairJoint-*`); verify per-group root
   driving/allowed outputs with Kawaii 1.22.1 `PhysicsNode`.
3. Verify `ReconciledPose` base/live separation: PoseBuffer supplies animated
   base/rest accessory pose, outputs never feed anatomical nodes, `--no-physics`
   base-only path works, and renderer VRM node indexing matches.
4. Document any deviations (e.g. scale handling, extra structural nodes, naming
   policy, overlay labels without GL text) in docs/PROVENANCE during verification.

## Fact record

A workflow fact is recorded on `r-rec-survey` with the pass verdict and these
follow-ups for the create phase.
