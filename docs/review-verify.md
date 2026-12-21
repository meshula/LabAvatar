# Review: verification and release

Task: `r-rec-verify` (colleague, review of `ph-rec-verify`)

## Inputs reviewed

- `docs/test-report.md`, `PROVENANCE.md` (verification audit section)
- Updated `docs/{architecture.md,abstraction.md,demo.md}` and `README.md`
- Historical verification/audit records are retained in this review's todo9 rope (`r-rec-verify`)
- Test/build/probe evidence summarized in the reports.

## Findings

- **Tests:** 6/6 CTest targets pass from a clean core-only build (5 portable
  unit/integration/regression suites plus optional `test_rcsf_drift` invoking
  `tools/gen_rcsf_mapping.py --check`). New coverage confirms VRM 0.x
  `leftThumbIntermediate` stays anatomical without an RCSF row; regression test
  proves eyes/face cannot enter accessory simulation and remain rigid under
  head motion + accessory physics.
- **Demo verification:** repeated captures are byte-identical (4 captures
  checked, matching stored capture hashes); 1/3/5 s pre-roll passes 7/7
  invariants in all modes (0 failures); accessory motion bounded and steady in
  static modes; `--no-physics` zeroes accessory motion while preserving root
  follow and rigidity; probe numbers recorded (pose/balance solve timings,
  contacts/CoM/errors, region displacements); overlay captures and grids present
  and documented; timing/overlay/Metal caveats stated.
- **Build/dependency/license audit:** fresh core-only and standalone examples
  builds are warning-free; sibling MomentumLib (6/6) and fresh KawaiiPhysicsLib
  (8/8) tests pass untouched and do not reference LabAvatar; no new
  third-party runtime deps, machine-specific paths, or committed VRM asset;
  `reference/LabRCSF` clean at `f6c3ea8`, generator drift check passes, CC BY-SA
  4.0 attribution/share-alike preserved in generated data/notices/provenance.
- **Docs/status:** root `README.md` now indexes LabAvatar with measured
  counts and links; `README.md` indexes the user-facing docs
  (charter, architecture, abstraction, demo, test report, reviews, captures and
  example guide); historical survey/layout/audit/verification provenance is
  retained in the todo9 review ropes; architecture/design records updated with
  measured 25 chains/68 simulated and VRM 0.x thumb alias mapping gap; all local
  Markdown links resolve; `PROVENANCE.md` change log updated.

## Verdict

**pass** — verification gates satisfied; release-ready for rollup.

## Residual/deferred items (non-blocking)

- Overlay uses color/line/cross markers plus terminal probe legend (no font
  dependency); Metal screenshot readback caveat inherited from LabGL;
  interactive GPU FPS not benchmarked headlessly.
- Accessory root naming policy defaults to `J_Sec_*`/`HairJoint*` (configurable
  later); non-uniform rest scale averaged; full-body rigid-body ragdoll and
  Ozz binding out of scope per charter.
- Reference-VRM structural counts are probe-verified only (VRM asset not
  committed/redistributed).
