# LabAvatar charter and rig invariants

Task: `rec-frame` (inceptor)  
Project: `p-reconcile`

## Purpose

Reconcile `KawaiiPhysicsLib` and `MomentumLib` into a single avatar rig
pipeline with a clean separation of responsibilities, using the Reference
Canonical Skeletal Framework (`reference/LabRCSF`) as the anatomical pivot:

- **Momentum owns the anatomical rig.** Canonical anatomical bones (body,
  fingers, face/eyes/jaw, anatomical tip helpers, structural transform nodes)
  are represented in the Momentum `Character`/`Skeleton` and posed/solved by
  MomentumLib. Anatomical bones and rigid facial attachments are never simulated
  by Kawaii.
- **Kawaii owns accessory chains.** Non-anatomical extension bones (hair,
  skirt, sleeves/bust, cloth, tails, appendages) are grouped into accessory
  chains, each rooted at the topmost accessory bone under an anatomical parent,
  and simulated by `KawaiiPhysicsLib`.
- **The bridge contract is chain-root drive.** Every accessory chain root is
  driven each frame by its Momentum anatomical parent bone transform (world
  transform composed with the root's rest-local offset). Kawaii simulates only
  the accessory descendants below that driven root. Outputs are composited:
  Momentum anatomical transforms + Kawaii accessory transforms → VRM renderer.
- **Diagnostic UI makes it inspectable.** A LabGL overlay and structured probe
  output must show anatomical vs accessory bones, chain roots and Momentum
  driver links, simulated vs rigid bones, rest/live parity, collision/limits,
  workspace targets/CoM/contacts, counts, displacement metrics, and invariant
  pass/fail status. This exists because the previous demo simulated all VRM
  descendants and caused facial/eye bones to “melt”/droop.

## Invariants (acceptance criteria)

1. **Anatomical authority:** all anatomical/rigid VRM bones take their
   transforms from Momentum FK/pose output; Kawaii outputs never modify an
   anatomical bone or its parent chain.
2. **Accessory isolation:** only accessory chain descendants are modified by
   Kawaii simulation; accessory roots are kinematic driven roots, not free
   physics bodies.
3. **Root-drive accuracy:** for every accessory chain root, its live component
   transform equals `MomentumDriverComponent * RootRestRelativeToDriver` within
   numerical tolerance.
4. **Facial/eye rigidity:** anatomical non-parameterized rigid bones (eyes, jaw,
   face attachments, `_end` helpers) preserve their rest transform relative to
   their anatomical parent; face/eye droop displacement error ~0. The old
   all-161-descendants melt regression must be structurally impossible.
5. **Accessory response:** accessory descendants respond to gravity/ground/
   wind/motion via Kawaii physics while their roots follow Momentum motion;
   deterministic stepping/pre-roll.
6. **Canonical reconciliation:** VRM ↔ canonical ↔ Momentum mapping comes from
   `reference/LabRCSF/skels/{_canonical,VRM,Momentum}.toml`; unknown/missing
   mappings are handled explicitly and reported.
7. **Diagnostic visibility:** overlay/probe visibly exposes categories, chain
   roots/driver links, simulated vs rigid, limits/contacts/targets, rest parity,
   counts, displacement, timings and invariant failures.
8. **Boundaries/licensing:** Kawaii and Momentum cores remain independent; no
   new third-party runtime dependencies; LabRCSF CC BY-SA 4.0 attribution and
   share-alike obligations are honored for derived mapping data/docs.

## Non-goals

- Replacing Momentum's solver/balance or Kawaii's dynamics engine.
- Ozzanimation binding, new physics engine, or whole-body rigid-body ragdoll
  beyond anatomical/accessory reconciliation.
- New external dependencies, machine-specific paths, or committing the VRM asset.

## Exit

Unblocks survey (`rec-survey-rcsf`, `rec-survey-rig`), architecture
(`rec-arch`), and layout (`rec-layout`).
