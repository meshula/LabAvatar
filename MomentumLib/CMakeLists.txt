cmake_minimum_required(VERSION 3.20)
project(MomentumLib VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(_momentum_top_level ON)
else()
  set(_momentum_top_level OFF)
endif()

option(MOMENTUMLIB_BUILD_TESTS "Build MomentumLib tests" ${_momentum_top_level})
option(MOMENTUMLIB_BUILD_EXAMPLES "Build LabGL showcase demo examples" OFF)
option(MOMENTUMLIB_ENABLE_KAWAII_BRIDGE "Build optional KawaiiPhysics bridge target" OFF)

if(MOMENTUMLIB_BUILD_EXAMPLES AND NOT MOMENTUMLIB_ENABLE_KAWAII_BRIDGE)
  set(MOMENTUMLIB_ENABLE_KAWAII_BRIDGE ON CACHE BOOL "Build optional KawaiiPhysics bridge target" FORCE)
endif()

if(MOMENTUMLIB_BUILD_EXAMPLES)
  set(MOMENTUMLIB_OFFLINE_DEPS "Skip FetchContent git update checks on reconfigure" ON CACHE BOOL "")
  set(MOMENTUMLIB_FROZEN_DEPS "Never contact the network for FetchContent deps" OFF CACHE BOOL "")
  set(MOMENTUMLIB_DEMO_VRM "" CACHE FILEPATH "Optional default VRM character loaded by the demo (empty: use --vrm)")
endif()

function(momentum_enable_warnings target_name)
  if(MSVC)
    target_compile_options(${target_name} PRIVATE /W4)
  else()
    target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()

# --- Portable core library ---------------------------------------------------
set(MOMENTUMLIB_CORE_SOURCES
  src/MomentumLib/Common/Error.cpp
  src/MomentumLib/Model/Skeleton.cpp
  src/MomentumLib/Model/ParameterTransform.cpp
  src/MomentumLib/Model/ParameterLimits.cpp
  src/MomentumLib/Model/SkeletonState.cpp
  src/MomentumLib/Model/Character.cpp
  src/MomentumLib/Model/CharacterBuilder.cpp
  src/MomentumLib/Solver/Solver.cpp
  src/MomentumLib/Solver/GaussNewtonSolver.cpp
  src/MomentumLib/Solver/GradientDescentSolver.cpp
  src/MomentumLib/Solver/SkeletonSolverFunction.cpp
  src/MomentumLib/Pose/ConstraintsJoint.cpp
  src/MomentumLib/Pose/ConstraintsBalance.cpp
  src/MomentumLib/Pose/SupportContacts.cpp
  src/MomentumLib/Pose/PoseSolver.cpp
  src/MomentumLib/Pose/BalanceSolver.cpp
)

add_library(MomentumLib STATIC ${MOMENTUMLIB_CORE_SOURCES})
add_library(MomentumLib::MomentumLib ALIAS MomentumLib)

target_include_directories(MomentumLib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_compile_features(MomentumLib PUBLIC cxx_std_20)
momentum_enable_warnings(MomentumLib)

# --- Install/export ----------------------------------------------------------
install(TARGETS MomentumLib
  EXPORT MomentumLibTargets
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/MomentumLib DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT MomentumLibTargets
  FILE MomentumLibTargets.cmake
  NAMESPACE MomentumLib::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/MomentumLib
)
configure_package_config_file(
  cmake/MomentumLibConfig.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/MomentumLibConfig.cmake"
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/MomentumLib
)
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/MomentumLibConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/MomentumLibConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/MomentumLibConfigVersion.cmake"
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/MomentumLib
)

# --- Optional KawaiiPhysics bridge ------------------------------------------
if(MOMENTUMLIB_ENABLE_KAWAII_BRIDGE)
  set(KAWAIIPHYSICS_SOURCE_DIR "" CACHE PATH "Optional local KawaiiPhysicsLib source checkout for the bridge")
  if(NOT KAWAIIPHYSICS_SOURCE_DIR AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../KawaiiPhysicsLib/CMakeLists.txt")
    set(KAWAIIPHYSICS_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../KawaiiPhysicsLib")
  endif()
  if(NOT TARGET KawaiiPhysics::KawaiiPhysics)
    if(KAWAIIPHYSICS_SOURCE_DIR AND EXISTS "${KAWAIIPHYSICS_SOURCE_DIR}/CMakeLists.txt")
      set(KAWAIIPHYSICS_BUILD_TESTS OFF CACHE BOOL "" FORCE)
      set(KAWAIIPHYSICS_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
      add_subdirectory("${KAWAIIPHYSICS_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/_deps/kawaiiphysics-build")
    else()
      message(FATAL_ERROR
        "MomentumLib: MOMENTUMLIB_ENABLE_KAWAII_BRIDGE=ON requires a KawaiiPhysics::KawaiiPhysics target "
        "or -DKAWAIIPHYSICS_SOURCE_DIR=/path/to/KawaiiPhysicsLib.")
    endif()
  endif()
  add_subdirectory(integration/KawaiiPhysics)
endif()

# --- Tests -------------------------------------------------------------------
include(CTest)
if(MOMENTUMLIB_BUILD_TESTS AND BUILD_TESTING)
  add_subdirectory(tests)
endif()

# --- Examples ----------------------------------------------------------------
if(MOMENTUMLIB_BUILD_EXAMPLES)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/examples/CMakeLists.txt")
    add_subdirectory(examples)
  else()
    message(WARNING "MomentumLib: MOMENTUMLIB_BUILD_EXAMPLES is ON but examples/ is not present yet.")
  endif()
endif()
