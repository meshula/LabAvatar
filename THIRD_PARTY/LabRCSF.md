# Third-party notice: LabRCSF (Reference Canonical Skeletal Framework)

Source: `reference/LabRCSF` (upstream `git@github.com:meshula/LabRCSF.git`)
Commit: `e53d4adc86e0b47dc80506f9c23a18bf40808135` (`e53d4ad Reconcile Momentum skeleton versus latest release`)

Copyright 2025 Nick Porcino.

Licensed under Creative Commons Attribution-ShareAlike 4.0 International
(CC BY-SA 4.0):
https://creativecommons.org/licenses/by-sa/4.0/

LabAvatar uses LabRCSF's canonical skeletal pivot and its VRM and Momentum
joint mappings from `skels/_canonical.toml`, `skels/VRM.toml`, and
`skels/Momentum.toml`.

Changes made for LabAvatar:
- Extracted a compact canonical/VRM/Momentum mapping subset into a generated
  C++ lookup table (`src/LabAvatar/RcsfMappingData.inc`) for offline use
  without a runtime TOML dependency.
- Added derived classification/lookup APIs and documentation describing how
  canonical anatomical mappings distinguish anatomical bones from non-standard
  accessory extensions.
- Did not modify the upstream `reference/LabRCSF` checkout.

The derived mapping table/data and adaptation are distributed under the same
CC BY-SA 4.0 terms, with attribution to LabRCSF and Nick Porcino. This notice
is kept separate from the MIT-licensed MomentumLib/KawaiiPhysicsLib code.
