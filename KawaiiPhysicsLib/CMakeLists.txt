cmake_minimum_required(VERSION 3.20)
project(KawaiiPhysicsLib VERSION 1.22.1 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(_kawaii_top_level ON)
else()
  set(_kawaii_top_level OFF)
endif()

option(KAWAIIPHYSICS_BUILD_TESTS "Build KawaiiPhysics tests" ${_kawaii_top_level})
option(KAWAIIPHYSICS_BUILD_LABGL_INTEGRATION "Build optional LabGL integration adapters" OFF)
option(KAWAIIPHYSICS_BUILD_EXAMPLES "Build LabGL showcase demo examples" OFF)
option(KAWAIIPHYSICS_USE_JOLT "Enable optional JoltPhysics contingency dependency (placeholder)" OFF)

function(kawaii_enable_warnings target_name)
  if(MSVC)
    target_compile_options(${target_name} PRIVATE /W4)
  else()
    target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()

find_package(Threads REQUIRED)

# --- Portable core library ---------------------------------------------------
set(KAWAIIPHYSICS_CORE_SOURCES
  src/KawaiiPhysics/Library/CoreTypes.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsTypes.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsAngleLimit.cpp
  src/KawaiiPhysics/Library/AnimNode_KawaiiPhysics.cpp
  src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsModifyBones.cpp
  src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsSimulation.cpp
  src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsCollision.cpp
  src/KawaiiPhysics/Library/AnimNode_KawaiiPhysicsSyncBone.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsSyncBone.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsMirrorUtils.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsBoneConstraintsDataAsset.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsSimpleWorldCollision.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsSharedCollisionSubsystem.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Basic.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Curve.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Gravity.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_Wind.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsExternalForce_ProceduralWind.cpp
  src/KawaiiPhysics/Library/KawaiiPhysicsWindPresetDataAsset.cpp
)

add_library(KawaiiPhysics STATIC ${KAWAIIPHYSICS_CORE_SOURCES})
add_library(KawaiiPhysics::KawaiiPhysics ALIAS KawaiiPhysics)

target_include_directories(KawaiiPhysics
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE
    src/KawaiiPhysics/Library
)
target_compile_features(KawaiiPhysics PUBLIC cxx_std_20)
target_link_libraries(KawaiiPhysics PUBLIC Threads::Threads)
kawaii_enable_warnings(KawaiiPhysics)

# --- Install/export basics ---------------------------------------------------
install(TARGETS KawaiiPhysics
  EXPORT KawaiiPhysicsTargets
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/KawaiiPhysics DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT KawaiiPhysicsTargets
  FILE KawaiiPhysicsTargets.cmake
  NAMESPACE KawaiiPhysics::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/KawaiiPhysics
)
configure_package_config_file(
  cmake/KawaiiPhysicsConfig.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/KawaiiPhysicsConfig.cmake"
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/KawaiiPhysics
)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/KawaiiPhysicsConfig.cmake"
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/KawaiiPhysics
)

# --- Optional integration targets -------------------------------------------
if(KAWAIIPHYSICS_BUILD_LABGL_INTEGRATION)
  message(STATUS "KawaiiPhysics: LabGL integration enabled; adapter target sources not yet present (optional demo adapters live in examples/).")
endif()

if(KAWAIIPHYSICS_USE_JOLT)
  message(WARNING "KawaiiPhysics: JoltPhysics contingency is not wired in this scaffold; core pseudo-physics is the only required solver.")
endif()

# --- Tests -------------------------------------------------------------------
include(CTest)
if(KAWAIIPHYSICS_BUILD_TESTS AND BUILD_TESTING)
  add_subdirectory(tests)
endif()

# --- Examples ----------------------------------------------------------------
if(KAWAIIPHYSICS_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()
