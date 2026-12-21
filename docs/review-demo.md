# Review: demonstration and diagnostics

Task: `r-rec-demo` (colleague, review of `ph-rec-demo`)

## Inputs reviewed

- `examples/{rig_demo_main.cpp,overlay.h,overlay.cpp,CMakeLists.txt,README.md}`
- `docs/{demo.md,review-create.md}`
- `docs/captures/*.png` (10 captures including the two 2×2 grids)
- Build/probe evidence: `rig_demo_gl` and `rig_demo_mtl` build; reference-VRM
  probes for `rest`, `pose`, `balance`, `motion`, `--no-physics`; clean and
  overlay captures.

## Findings

- **Demo pipeline:** the LabGL demo loads a VRM through the reused
  `MomentumLib/examples/vrm_character.*`/`vrm_renderer.*`, builds `RigSource`,
  `RigModel`, `ReconciledPose` and `AccessoryPhysics`, solves Momentum anatomical
  poses (rest / pose / balance / procedural motion), steps Kawaii accessory
  groups, composites into source-VRM-indexed renderer transforms, and refreshes
  diagnostics/invariants.
- **Modes:** `rest`, `pose`, `balance`, `motion/sway`, plus `--no-physics` base
  comparison; deterministic `--time` pre-roll; `--still` capture; `--probe`
  text report; `--no-overlay`/`--overlay`/`--rest-ghost`/`--no-workspace`;
  `--ground`/`--ground-height`; camera/yaw/spin options.
- **Diagnostic overlay:** color/line/cross encodings for anatomical Momentum
  bones (cyan), rigid/face/eye helpers (green), structural nodes (gray),
  accessory roots (yellow), accessory simulated descendants (magenta),
  driver→root links (red), rest ghost (dim blue-gray), and workspace
  targets/CoM/projection/CoM target/support centroid/contacts. Toggles:
  `V` overlay, `B` rest ghost, `X` workspace, `G` ground, `0/1/2/3` modes,
  `M` cycle, `Space` pause, camera keys. Legend documented in
  `examples/README.md`/`docs/demo.md`; no new font/third-party dependency.
- **Reference VRM result:** 167 nodes → 54 anatomical (22 body-parameterized,
  66 params), 14 rigid extra, 6 structural, 25 accessory roots, 68 accessory
  simulated, 25 chains, 74 Momentum joints. Measured probes: pose
  ~0.35 ms/8 iters/0.0463 m error; balance ~0.46 ms/7 iters/0.0983 m, 2
  contacts, CoM error 0.0347 m, support error 0.0042 m; all 7 diagnostic
  invariants PASS in all modes; `face_eye_rigidity` ≤ ~1e-16 with accessories
  moving up to ~0.15 m; `--no-physics` gives `accessoryMotionMax=0` with all
  invariants PASS. Clean captures visibly show anatomical body deformation and
  accessory hair/skirt response without facial/eye droop or melting.
- **Docs/captures:** `examples/README.md` and `docs/demo.md` record build,
  options, controls, legend, commands, measured outputs, captures and limits;
  10 PNG captures including clean scenarios and overlay/diagnostic grids are
  present.

## Verdict

**pass** — demo and diagnostic overlay satisfy the demonstration/diagnostic
acceptance criteria; invariant and capture evidence confirm the reconciliation
contract and fix of the prior melt/eye-droop regression.

## Non-blocking follow-ups for verification

1. Record deterministic repeated-capture hashes and pre-roll stability
   (1–5 s) and timing/perf caveats in the verification record (retained in the
   `r-rec-verify` todo9 review rope).
2. Ensure overlay captures and grid images are referenced correctly from docs
   and that no machine-specific VRM path is committed.
3. Note overlay label limitation (color/terminal legend, no in-framebuffer
   text) and Metal readback caveat in verification.
