# KawaiiPhysicsLib

KawaiiPhysicsLib is a standalone C++20 port of [KawaiiPhysics](https://github.com/pafuhana1213/KawaiiPhysics), a simple pseudo-physics engine for secondary character animation: hair, skirts, accessories, and other swaying elements.

## Upstream

Derived from KawaiiPhysics (MIT License), upstream commit `5a2d0c2` / plugin version `1.22.1`.

Excerpts from the [original README](https://github.com/pafuhana1213/KawaiiPhysics/blob/master/README.md):

> Kawaii Physics is a simple pseudo-physics plugin for Unreal Engine.
> It allows you to easily and cutely animate things that sway, such as hair, skirts, and breasts.

> - Drives your sway bones from the character's animation and movement
> - Keeps bone lengths fixed, so bones never stretch or collapse even if the simulation breaks down
> - Uses a simple, PhysX-free algorithm, so it stays light at runtime
> - Apply not just wind and gravity, but also custom forces for artistic effect
> - Limit the bending angle with a cone, or per local axis of the parent bone to build hinges and one-way bends (Per Axis)
> - Constrain the distance between bones to keep skirts from clipping through the legs (BoneConstraint)
> - Add natural, time-varying wind with Procedural Wind

## This Port

The original library is coupled to Unreal Engine. Here the dynamics engine is factored into a host-agnostic core with portable integration contracts (`SkeletonView`, `PoseBuffer`, `EvaluationContext`/`Services`, collision/ground/wind providers, and diagnostics). Upstream file and algorithm layout is preserved where practical for future upstream merges. UE-only host integration (anim node wrapper, Blueprint library, DataAssets, notifies, editor/debug code) is not ported.

The core library has no external dependencies beyond the C++ standard library and `Threads::Threads`. An optional LabGL showcase demo lives in `examples/`.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

See [docs/usage.md](docs/usage.md) for the usage guide, [docs/architecture.md](docs/architecture.md) for the architecture and implementation status, and [docs/recorded-animation.md](docs/recorded-animation.md) for the recorded clip format. Historical review and verification records are retained in the `p-kawaii` todo9 review ropes.

## Provenance

[PROVENANCE.md](PROVENANCE.md) records the file-by-file mapping from all 80 upstream runtime `.h`/`.cpp` files to the portable layout, with each file marked `hoist`, `split`, or `omit`, along with upstream notes and project-owned additions. Consult it when updating from upstream or tracing a file's origin. Additional design context is in [docs/abstraction.md](docs/abstraction.md). Historical survey, layout, review, and verification records are retained in the `p-kawaii` todo9 review ropes.

## License

MIT License. See [LICENSE](LICENSE), a verbatim copy of the upstream KawaiiPhysics license (Copyright (c) 2019-2026 pafuhana1213). This port is derived from KawaiiPhysics and preserves the upstream copyright and license notice.
