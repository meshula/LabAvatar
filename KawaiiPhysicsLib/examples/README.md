# KawaiiPhysics LabGL demo

Minimal showcase demo scaffold following the LabGL showcase integration pattern and the `tron_demo` / LabCamera interaction style.

## Build

From the repository root (builds core + tests + demo):

```sh
cmake -S . -B build -DKAWAIIPHYSICS_BUILD_EXAMPLES=ON
cmake --build build -j
```

Or standalone from this directory:

```sh
cmake -S examples -B examples/build
cmake --build examples/build -j
```

### Dependencies

No machine-specific paths are baked into the build. Dependency discovery mirrors LabGL's own `cmake/*.cmake` pattern (helpers in `../cmake/{labgl,labcamera,labgeomvoxsplat}.cmake`): each dependency is first looked up with standard `find_package(... CONFIG QUIET)` (honouring `CMAKE_PREFIX_PATH` and `<Pkg>_DIR`), and if unavailable falls back to a local checkout (`-DLABGL_SOURCE_DIR=...`, `-DLABCAMERA_SOURCE_DIR=...`, `-DLABGEOMVOXSPLAT_SOURCE_DIR=...`) or FetchContent from the upstream Codeberg `dev` branch. `KAWAIIPHYSICS_OFFLINE_DEPS` (default `ON`) skips FetchContent update checks on reconfigure; `KAWAIIPHYSICS_FROZEN_DEPS` (default `OFF`) disables network access entirely once dependencies are populated.

```sh
# Using installed packages on CMAKE_PREFIX_PATH:
cmake -S . -B build -DKAWAIIPHYSICS_BUILD_EXAMPLES=ON \
  -DCMAKE_PREFIX_PATH=/path/to/lab/install \
  -DKAWAIIPHYSICS_DEMO_VRM=/path/to/character.vrm

# Using local dependency checkouts (fetches/builds only what is missing otherwise):
cmake -S . -B build -DKAWAIIPHYSICS_BUILD_EXAMPLES=ON \
  -DLABGL_SOURCE_DIR=$HOME/lab/LabGL \
  -DLABCAMERA_SOURCE_DIR=$HOME/lab/LabCamera \
  -DLABGEOMVOXSPLAT_SOURCE_DIR=$HOME/lab/LabGeomVoxSplat \
  -DKAWAIIPHYSICS_DEMO_VRM=$HOME/assets/VRM/vrm-samples/vroid/beta/Victoria_Rubin.vrm
```

- LabGL's showcase host headers (`showcase_host.h`, `labgl_demo_trace.h`) and `vendor/stb_image.h` are not part of the installed LabGL package. A build-tree package is auto-probed from its exported include directories; for an installed package supply `LABGL_SOURCE_DIR` (or `LABGL_SHOWCASE_DIR`). `kawaii_find_labgl` sets `KAWAIIPHYSICS_LABGL_SHOWCASE_DIR`/`KAWAIIPHYSICS_LABGL_VENDOR_DIR` automatically.
- LabCamera is discovered via `find_package(LabCamera CONFIG QUIET)` (e.g. from a LabGL build tree's `LabCamera_DIR` or an install prefix) or fetched from `https://codeberg.org/meshula/LabCamera.git`.
- LabGeomVoxSplat is discovered as `find_package(LabGVS CONFIG QUIET)` (`LabGVS::LabGeomVoxSplat`) or from `LABGEOMVOXSPLAT_SOURCE_DIR`/FetchContent (built with tools/tests/geodesic/USD disabled). Its vendored `cgltf`/`cgltf_vrm` headers are found under the source checkout's `third_party/`; if only an installed LabGVS package is present, the source tree headers are populated via FetchContent (or pass `LABGEOMVOXSPLAT_SOURCE_DIR`), since the installed package does not export private third_party headers.
- `KAWAIIPHYSICS_DEMO_VRM` defaults to empty: no user-specific asset path is baked in. Provide a VRM at configure time with `-DKAWAIIPHYSICS_DEMO_VRM=/path/to/character.vrm`, or at runtime with `--vrm /path/to/character.vrm`. When neither is set, the demo reports that no VRM is configured and falls back to the scaffold cube (`--probe-vrm` exits non-zero).

Targets: `kawaii_demo_gl` (OpenGL) and, on Apple, `kawaii_demo_mtl` (Metal, `LABGL_BACKEND_METAL`).

## Run and capture

```sh
./build/bin/kawaii_demo_gl
./build/bin/kawaii_demo_gl --still build/captures/demo.png
./build/bin/kawaii_demo_mtl --still build/captures/demo_mtl.png
```

Options: `--still PATH` renders the first frame to PNG and exits; `--no-animation` disables camera auto-orbit, character spin and cube rotation (deterministic stills); `--vrm PATH` loads a VRM character (default from `KAWAIIPHYSICS_DEMO_VRM` when configured); `--no-vrm` skips loading; `--no-physics` runs the skeleton animation without skirt/dress physics; `--time SEC` pre-rolls animation + physics for deterministic stills; `--recorded` plays the built-in recorded clip; `--anim PATH` plays a recorded clip from `PATH`; `--no-loop` starts recorded playback non-looping; `--wind off|breeze|strong|storm` selects the procedural wind preset (default `breeze`); `--gust STRENGTH` requests a wind gust at scene start (pre-rolled; requires wind enabled); `--no-ground` disables ground-plane collision; `--ground-height Y` sets the flat ground-plane height in VRM meters (default `0.0`); `--probe-vrm` loads the VRM, prints mesh/skeleton/skin/humanoid/physics statistics and exits; `--yaw DEG` sets initial character yaw about the vertical axis; `--spin DEG/SEC` sets continuous turntable spin; `--help` prints usage.

## Camera controls (tron_demo / LabCamera)

- Left mouse drag: interact in the current mode (Orbit / Turntable by default); a hit-test picks the orbit anchor when available.
- Mouse scroll: dolly zoom along the view axis.
- `O` / `D` / `C` / `P`: Camera Turntable (Orbit), Dolly, Crane, PanTilt interaction modes.
- Left / Right arrows: spin the character about the vertical axis by 15° per press (yaw shown in captures; 0° = front/face, 180° = back/hair-back).
- `T`: toggle character turntable spin (60°/s).
- `W`: cycle wind preset (off / breeze / strong / storm).
- `B`: trigger a wind gust (strength 8.0).
- `G`: toggle ground-plane collision.
- `L`: toggle recorded clip looping (when a recorded clip is active).
- `Enter`: replay recorded clip from the start.
- `Space`: pause/resume auto-orbit and animation.
- `R`: reset camera, character yaw and spin.
- `Esc` / `Q`: quit.

The camera uses `Lab::LabCamera` (`lc_camera`, `InteractionController`, `DefaultHitTester`) and projects with `lc_camera_perspective` + `lc_mount_gl_view_transform`, matching LabGL's `showcase/tron_demo.cpp`. RGFW cursor positions are reported in window points while LabCamera gestures/hit-testing use framebuffer pixels, so `demo_main.cpp` scales cursor coordinates by `fbW/winW`, `fbH/winH` (correct on Retina displays) and tunes gesture speeds per viewport size (`orbitSpeed=2.0`, `panTiltSpeed=1.0`, `craneSpeed=2.5`, `dollySpeed=0.1`).

## VRM character loader

`vrm_character.cpp` loads a VRM via the LabGeomVoxSplat-vendored `cgltf`/`cgltf_vrm` parsers into `demo::VrmCharacter`:

- submeshes with positions/normals/UVs and `JOINTS_0`/`WEIGHTS_0` skin data, indices, node and skin indices
- materials (base-color factors/textures, normal/emissive maps, double-sided/unlit/alpha flags)
- textures with embedded PNG/JPEG bytes (or external URI file data)
- skeleton node hierarchy with local/component rest transforms and skin-joint flags
- skins with inverse-bind matrices and the VRM humanoid bone mapping

Use `kawaii_demo_gl --probe-vrm` (with a configured `KAWAIIPHYSICS_DEMO_VRM` or `--vrm PATH`) to verify loading without opening a window (currently reports 77 submeshes, 773,966 vertices, 28,928 triangles, 16 materials, 28 textures, 167 bones, 54 humanoid bones, 162 skin joints, and 24 skirt bones for the Victoria Rubin asset).

## Character scene rendering (t-demo-scene)

The demo now renders the loaded VRM character in its rest pose in place of the scaffold cube:

- `vrm_renderer.cpp` computes rest-pose skinning matrices (`joint world rest * inverse bind`) from the character's skins/bones and skins every vertex on CPU.
- Embedded VRM textures are decoded with `stb_image` and uploaded via LabGL (`glTexImage2D`, linear filtering/repeat); material base-color factors, texture bindings, alpha-mask (`alphaMode` mask/blend), double-sided/unlit flags are applied during draw.
- Geometry is submitted through LabGL's compatibility triangle path with per-vertex position, normal, UV and material/texture state.
- The LabCamera framing automatically fits the character bounds; the ground grid is placed at the character's min-Y.
- Textured character captures: OpenGL `./build/bin/kawaii_demo_gl --still build/captures/scene_gl.png --no-animation` and Metal `kawaii_demo_mtl --still ...`. A verified reference capture is stored at `docs/demo-scene.png` (the Metal LabGL readback currently renders a white background/overexposed capture, a pre-existing Metal screenshot behavior; the GL capture is the verified visual reference).

## Skirt/dress physics and procedural animation (t-phys-bones)

`vrm_physics.cpp` bridges the VRM skeleton and the portable KawaiiPhysics engine:

- `demo::VrmPose` implements `KawaiiPhysics::SkeletonView` + `PoseBuffer` over the VRM skeleton. It keeps local rest/current transforms, lazily computes component-space transforms up the parent chain, and exposes the current component-transform array for skinning. Coordinates stay in VRM/glTF units (meters, Y-up, character facing -Z).
- `demo::CharacterPhysics` discovers the skirt chains: the 24 bones whose names contain `Skirt` form 6 four-bone chains (`L/R` × `Side/Front/Back`). The chain roots (Skirt*0, parented to hips/upper legs) become kinematic roots via `rootBone` + `additionalRootBones`; their children simulate.
- Current tuning (meters/seconds): gravity `(0, -9.8, 0)`, damping `0.12`, stiffness `0.10`, cone angle limit `45°`, bone collision radius `0.02 m`; fixed substepping at 60 fps with up to 4 substeps.
- Body collision/constraints (`t-phys-collision`): pelvis spherical limit (`0.125 m` radius on hips); upper-leg capsules (`0.075 m` radius, `0.34 m` length) and lower-leg capsules (`0.055 m` radius, `0.34 m` length) attached to the left/right upper/lower leg bones with offsets authored in each driving bone's local frame. Capsules have their long axis on local Z, so a `-90°` X-axis offset rotation maps that axis onto VRM local Y/up. Skirt bones collide with radius `0.02 m` added by the engine. Twelve leather distance constraints connect neighboring skirt chains at the mid (`*2`) and terminal (`*_end`) bones around the hem ring (chain order derived from rest-pose root angle around hips in the XZ plane) to keep the skirt ring coherent and prevent chains crossing/inverting.
- Procedural animation (2.4 s cycle): hips sway/bob/yaw/roll, alternating upper-leg swing with light knee bend (moves the front/back skirt roots attached to the upper legs), counter-rotating spine/chest/head, and relaxed lowered arms with a gentle counter-swing.
- Per-frame order: procedural animation writes the pose -> `PhysicsNode::preUpdate` -> `PhysicsNode::evaluate` -> output component transforms applied back to the pose -> `VrmRenderer::updateSkinning` rebuilds skinning matrices and re-skins compacted triangle-referenced vertices -> draw.
- `VrmRenderer` now retains inverse-bind matrices/source vertices and supports `updateSkinning(componentTransforms)` for live animation; the rest-pose capture still works because init skins from the VRM rest transforms.

### Coordinate mapping

VRM/glTF space is preserved end-to-end in the demo adapter: meters, +Y up, character facing -Z. The portable core is unit-agnostic, so the demo configures gravity as `(0, -9.8, 0)` m/s², collision radii/lengths/offsets in meters, and angle limits in degrees (core setting convention). Transform composition uses `parent * local` in both adapter and renderer; collision limit `offsetLocation` is in the driving bone's local frame and `offsetRotation` is composed onto the posed bone rotation.

### Verification

```sh
# Physics-driven pose at a deterministic time (skirt visibly swings/twists):
./build/bin/kawaii_demo_gl --still build/captures/phys_t06.png --no-animation --time 0.6
# Same skeleton animation with physics disabled (rigid skirt for comparison):
./build/bin/kawaii_demo_gl --still build/captures/nophys_t12.png --no-animation --no-physics --time 1.2
```

Verified captures: `docs/demo-physics.png` (`--time 0.6`), `docs/demo-physics-grid.png` (top-left t=0, top-right t=0.6, bottom-left t=1.2 with physics, bottom-right t=1.2 without physics), `docs/demo-collision-grid.png` (t=0/t=0.6/t=1.2 with collision+constraints and t=0.6 before), and `docs/demo-collision-yaw-grid.png` (side/back views at t=0.6 and t=1.2 checking thigh/pelvis clearance). `--probe-vrm` reports `physics configured for 6 skirt chains (24 bones), 5 collision shapes, 12 bone constraints, wind=breeze, ground=on@0.00m`. Repeated pre-roll captures are byte-identical (deterministic), and the simulation stays stable over multi-second pre-roll (checked at 5 s). The Metal target builds/runs/captures as well (same pre-existing LabGL white-background readback caveat; OpenGL captures are the visual reference).

## Wind, external forces and ground collision (t-phys-forces)

`CharacterPhysics` owns a portable `KawaiiPhysics::ExternalForceProceduralWind` added through `PhysicsNode::addExternalForce` and drives it with the core `WindPresetLibrary`:

- Presets: `off` (force disabled), `breeze`, `strong`, `storm` (built-in core preset values). Wind direction is `(1.0, 0.05, -0.35)` with deterministic seed `17`; the demo applies a `0.03` meter-space force scale to the upstream preset magnitudes so Breeze is gentle and Strong/Storm saturate the cone/flare progressively. Wind preset changes apply immediately via `applyDynamicParams` (the engine skips `preApply()` on a disabled force, so a queued off->on request would not be consumed).
- Gusts: `requestGust(strength, rise=0.25s, hold=0.4s, decay=0.8s)` drives the core trapezoid gust envelope; `--gust STRENGTH` requests one at scene start and `B` requests one at runtime (wind must be on for a gust to be evaluated).
- Runtime controls: `W` cycles off -> breeze -> strong -> storm -> off; `B` triggers a gust; CLI `--wind NAME` / `--gust STRENGTH` provide deterministic pre-roll equivalents.
- Ground: `demo::FlatGroundProvider` implements the core `GroundProvider` contract for a flat VRM/glTF plane at `(0, groundHeight, 0)` with normal `+Y`; it is wired through `Services::groundProvider`, `PhysicsNode::preUpdate` samples it, and `useSimpleWorldCollision` + `simpleWorldCollisionGroundCollision` project simulated skirt bones to `y >= groundHeight + boneRadius`. Default height is `0.0 m` (the character's feet), which is below the skirt hem (~0.74 m) in normal poses; `--ground-height 0.78` raises a diagnostic plane to the hem, and `--no-ground` / `G` toggles the plane to compare. The debug ground grid is drawn at the active ground height when ground collision is on.
- Captures and verification:
  - `docs/demo-wind-grid.png`: off / breeze / strong / storm at `--time 1.0 --no-animation` (top-left off, top-right breeze, bottom-left strong, bottom-right storm) showing visible hem flare/response.
  - `docs/demo-gust-grid.png`: strong at t=0.5 without (left) and with `--gust 9` (right), showing the gust lifting the hem.
  - `docs/demo-ground-grid.png`: `--ground-height 0.78 --time 0.2 --wind off` with ground collision on (left, hem stopped/flattened on the plane) vs `--no-ground` (right, hem hangs through/below the plane).
  - Deterministic pre-roll captures with wind/gust are byte-identical across runs, and storm pre-roll remains stable at 5 s. `--probe-vrm` prints the configured wind prefix/ground state; `--wind` accepts only `off|breeze|strong|storm` (unknown names fail).

See the OpenGL captures under `docs/` and the historical verification record retained in the `r-phys` todo9 review rope for the full capture set, stability/determinism/jitter checks, tuning notes (collision radii, wind scale, raised-ground diagnostic), pre-roll performance measurements, and residual risks.

## Recorded animation playback (t-anim-record)

`--recorded` plays the built-in `examples/animations/skirt_sway.anim` clip; `--anim PATH` loads another clip in the documented text format; `--no-loop` starts non-looping. Recorded poses go through the same `CharacterPhysics` chains/colliders/constraints/wind/ground path via `CharacterPhysics::stepPosed(pose, time, dt)`, so physics deforms the skirt deterministically from recorded motion. Per-frame order: clip pose -> preUpdate -> evaluate -> apply outputs -> skinning -> draw. Runtime `L` toggles looping, `Enter` replays from time 0, `Space` pauses/resumes. Format, interpolation/loop semantics, controls and verification are documented in `docs/recorded-animation.md`; captures are `docs/demo-recorded.png` and `docs/demo-recorded-grid.png`.
