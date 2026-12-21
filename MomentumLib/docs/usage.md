# MomentumLib usage

## Build and test (core library)

Requirements: CMake ≥ 3.20, C++20 compiler, standard library only (no
third-party dependencies for the core).

```sh
cmake -S MomentumLib -B MomentumLib/build -DCMAKE_BUILD_TYPE=Release
cmake --build MomentumLib/build -j
ctest --test-dir MomentumLib/build --output-on-failure   # 5 core CTest targets
cmake --install MomentumLib/build --prefix /path/to/momentum-install
```

This produces static library `libMomentumLib.a` and the installed CMake package
`MomentumLib::MomentumLib` with headers under `include/MomentumLib/`. Core
configure/build/tests require no LabGL, KawaiiPhysics, or VRM asset; optional
bridge/demo targets are off by default.

## Downstream consumer

`CMakeLists.txt`:

```cmake
cmake_minimum_required(VERSION 3.20)
project(MomentumConsumer LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
find_package(MomentumLib CONFIG REQUIRED)
add_executable(momentum_consumer main.cpp)
target_link_libraries(momentum_consumer PRIVATE MomentumLib::MomentumLib)
```

Build against an install prefix:

```sh
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/momentum-install
cmake --build build -j
./build/momentum_consumer
```

`main.cpp` (minimal chain model + target-driven pose solve):

```cpp
#include <MomentumLib/Model/CharacterBuilder.h>
#include <MomentumLib/Model/SkeletonState.h>
#include <MomentumLib/Pose/PoseSolver.h>
#include <cstdio>
#include <vector>

using namespace Momentum;

int main() {
  Skeleton skeleton;
  skeleton.joints.push_back(Joint{"root", -1, Quat::identity(), Vec3{0, 0, 0}});
  skeleton.joints.push_back(Joint{"j1", 0, Quat::identity(), Vec3{0, 1, 0}});
  skeleton.joints.push_back(Joint{"j2", 1, Quat::identity(), Vec3{0, 1, 0}});

  ParameterTransform transform = ParameterTransform::empty(21);
  transform.transform.resize(21, 6);
  transform.names = {"j1_rx", "j1_ry", "j1_rz", "j2_rx", "j2_ry", "j2_rz"};
  for (int joint = 1; joint < 3; ++joint) {
    for (int axis = 0; axis < 3; ++axis) {
      transform.transform.set(joint * 7 + static_cast<int>(RX) + axis,
                              (joint - 1) * 3 + axis, Scalar(1));
    }
  }
  transform.offsets.assign(21, 0);
  transform.rebuildActiveJointParams();

  const Character character = CharacterBuilder()
                                  .setName("usage_chain")
                                  .setSkeleton(skeleton)
                                  .setParameterTransform(transform)
                                  .build();
  const int nParams = character.parameterTransform.numModelParameters();
  ModelParameters params(static_cast<size_t>(nParams), 0);

  JointParameters jp = character.parameterTransform.apply(params);
  SkeletonState state;
  state.set(jp, character.skeleton, true);
  const Vec3 tipRest = state.jointStates[2].transform.transformPoint(Vec3{0, 1, 0});
  const Vec3 target = tipRest + Vec3{0.4, -0.2, 0.3};

  PoseSolver solver(character);
  PoseSolveOptions options;
  options.solver.maxIterations = 60;
  options.solver.threshold = 1e-8;
  options.solver.regularization = 1e-5;
  const std::vector<PoseTarget> targets{
      PoseTarget::position(2, target, Vec3{0, 1, 0}, 1.0, "reach")};
  const PoseSolveResult result =
      solver.solve(params, targets, options);

  state.set(character.parameterTransform.apply(params), character.skeleton, true);
  const Vec3 tipSolved = state.jointStates[2].transform.transformPoint(Vec3{0, 1, 0});
  std::printf("tip rest=(%.4f, %.4f, %.4f)\n", tipRest.x, tipRest.y, tipRest.z);
  std::printf("tip solved=(%.4f, %.4f, %.4f)\n", tipSolved.x, tipSolved.y, tipSolved.z);
  std::printf("maxTargetError=%.3e iterations=%d converged=%d\n", result.maxTargetError,
              result.solver.iterations, result.solver.converged ? 1 : 0);
  return 0;
}
```

Observed output from the verified clean install/consumer:

```
tip rest=(0.0000, 3.0000, 0.0000)
tip solved=(0.4000, 2.8000, 0.3000)
maxTargetError=2.243e-10 iterations=5 converged=1
```

## Optional bridge and demo

Enable the optional `MomentumKawaiiBridge` target with
`-DMOMENTUMLIB_ENABLE_KAWAII_BRIDGE=ON`, supplying a
`KawaiiPhysics::KawaiiPhysics` target or
`-DKAWAIIPHYSICS_SOURCE_DIR=/path/to/KawaiiPhysicsLib`. Building examples
(`-DMOMENTUMLIB_BUILD_EXAMPLES=ON`) enables the bridge automatically and
defaults to the sibling `../KawaiiPhysicsLib` checkout when present. See
`MomentumLib/examples/README.md` for demo build/run/capture commands, modes,
controls, model mapping, and limitations.
