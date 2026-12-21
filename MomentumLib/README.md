# MomentumLib

MomentumLib is a standalone C++20 library for kinematic and physically aware character posing. It extracts and adapts the functional pose-solver core of [Momentum](https://github.com/facebookresearch/momentum) into a host-agnostic library suitable for real-time animation and games.

## Upstream

Derived from Momentum (MIT License), upstream commit `f7f3f99b1996c065bad57d90e61e8027f8d485b3` (`v0.1.116-10-gf7f3f99b19`).

Excerpts from the [original README](https://github.com/facebookresearch/momentum/blob/main/README.md):

> Momentum provides foundational algorithms for human kinematic motion and numerical optimization solvers to apply human motion in various applications.

> Momentum is licensed under the MIT License.

The upstream project includes Python bindings, multiple packages and applications, a differentiable geometry stack, and several backends. MomentumLib selectively extracts the C++ model/solver/pose slice; it does not include the upstream Python bindings, file loaders, differentiable rendering/geometry, visualization applications, or third-party dependencies such as Eigen, drjit, Dispenso, pybind11, nlohmann_json, or spdlog.

## This Port

MomentumLib is the kinematic/physical character-posing sibling to KawaiiPhysicsLib's bone-dynamics engine. The core uses the C++20 standard library only and `Scalar = double` throughout, with no dependency on Python, file loaders, Unreal Engine, LabGL, or a physics engine.

Core capabilities:

- **Model**: parametric skeleton and character model with joint hierarchy, sparse parameter transform, parameter limits, forward kinematics and derivative axes, locators, collision geometry, physical properties, and linear skinning; `CharacterBuilder` constructs models programmatically.
- **Solvers**: dense damped Gauss-Newton with an enabled-parameter subset, regularization, line search, and deterministic history, plus gradient descent and the `SkeletonSolverFunction` interface.
- **Pose solving**: position, orientation, aim, fixed-axis, point/joint-to-joint distance, limit, center-of-mass, plane/floor clearance, and quadratic parameter-prior constraints behind the `PoseSolver` facade.
- **Auto-balance**: support contacts, planted foot contacts/orientations, and support-plane-projected center-of-mass solving in `BalanceSolver` with diagnostics.
- **Optional physics bridge**: a separate `MomentumKawaiiBridge` target over KawaiiPhysicsLib's public `PhysicsNode` and integration contracts (`PoseAdapter`, `FlatGroundProvider`, `PhysicsBridge`) for ragdoll and physics-aware posing. The core builds and tests without it.
- **Optional demo**: `examples/` builds a LabGL showcase (`momentum_demo_gl`, plus a Metal target on Apple) with VRM-to-model adaptation and `rest`, `pose`, `balance`, `ragdoll`, and `physics-aware` modes with deterministic captures.

Deferred upstream scope and deliberate deviations (including the `Ellipsoid` limit rows currently emitted as zero, the dense-only solver choice, project-owned pose/balance facades, and the hips-anchored pseudo-physics ragdoll scope) are documented in [PROVENANCE.md](PROVENANCE.md) and [docs/architecture.md](docs/architecture.md); historical review records are retained in the `p-momentum` todo9 review ropes.

### Build and test

```sh
cmake -S MomentumLib -B MomentumLib/build -DCMAKE_BUILD_TYPE=Release
cmake --build MomentumLib/build -j
ctest --test-dir MomentumLib/build --output-on-failure   # 5 core CTest targets
```

CMake options: `MOMENTUMLIB_BUILD_TESTS`, `MOMENTUMLIB_BUILD_EXAMPLES`, and `MOMENTUMLIB_ENABLE_KAWAII_BRIDGE` (adds the optional `test_physics_bridge` target; tests then total 6). Enabling examples also enables the bridge and defaults to the sibling `../KawaiiPhysicsLib` checkout when present.

Installed package consumption:

```cmake
find_package(MomentumLib CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE MomentumLib::MomentumLib)
```

See [docs/usage.md](docs/usage.md) for a complete minimal pose-solve example and install instructions, [docs/architecture.md](docs/architecture.md) for the module/API design, [docs/abstraction.md](docs/abstraction.md) for the dependency/extraction boundary, and [docs/demo.md](docs/demo.md) / [examples/README.md](examples/README.md) for demo modes/controls/captures. Historical verification and solver-timing records are retained in the `r-mom-verify` todo9 review rope.

## Provenance

[PROVENANCE.md](PROVENANCE.md) maps the landed MomentumLib modules back to upstream `reference/momentum` areas with dispositions (`rewrite`, `defer`, `drop`, `project-owned`), records the upstream commit and license, and lists project-owned additions, adapted sibling demo/CMake files, dependency audits, and deviations. Historical source, model, host, charter, and layout surveys are retained in the `r-mom-survey` todo9 review rope.

## License

MIT License. See [LICENSE](LICENSE), a verbatim copy of the upstream Momentum license (Copyright (c) Meta Platforms, Inc. and affiliates.). This port is derived from Momentum and preserves the upstream copyright and license notice. Portions of the optional demo and CMake discovery helpers adapted from the sibling KawaiiPhysicsLib project, and project-owned additions, are noted in [PROVENANCE.md](PROVENANCE.md). MomentumLib is not endorsed by or affiliated with Meta.
