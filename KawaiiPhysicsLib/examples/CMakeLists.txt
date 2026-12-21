cmake_minimum_required(VERSION 3.20)
project(KawaiiPhysicsDemo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# --- Core library (root project or standalone examples build) ----------------
if(NOT TARGET KawaiiPhysics::KawaiiPhysics)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/.." "${CMAKE_CURRENT_BINARY_DIR}/kawaii_core")
endif()

# --- Dependency discovery: find_package first, FetchContent/local source fallback -
#
# Mirrors the dependency pattern used by the sibling LabGL/LabCamera CMake modules.
# Standard CMake package discovery honors CMAKE_PREFIX_PATH and per-package
# <Pkg>_DIR variables; local checkouts can be supplied with *_SOURCE_DIR.
include(FetchContent)
option(KAWAIIPHYSICS_OFFLINE_DEPS
    "Skip FetchContent git update checks on reconfigure (deps still download once)" ON)
option(KAWAIIPHYSICS_FROZEN_DEPS
    "Never contact the network for FetchContent deps (requires populated build/_deps)" OFF)
if(KAWAIIPHYSICS_OFFLINE_DEPS)
  set(FETCHCONTENT_UPDATES_DISCONNECTED ON CACHE BOOL "Skip FetchContent update step" FORCE)
endif()
if(KAWAIIPHYSICS_FROZEN_DEPS)
  set(FETCHCONTENT_FULLY_DISCONNECTED ON CACHE BOOL "Disable all FetchContent network access" FORCE)
endif()

include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/labgl.cmake")
include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/labcamera.cmake")
include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/labgeomvoxsplat.cmake")
kawaii_find_labgl()
kawaii_find_labcamera()
kawaii_find_labgeomvoxsplat()

# Optional default character asset. No machine-specific path is baked in:
# pass -DKAWAIIPHYSICS_DEMO_VRM=/path/to/character.vrm at configure time or
# --vrm /path/to/character.vrm at runtime.
set(KAWAIIPHYSICS_DEMO_VRM "" CACHE FILEPATH
    "Optional default VRM character loaded by the demo (empty: use --vrm)")

set(KAWAIIPHYSICS_DEMO_SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/demo_main.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/recorded_animation.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/vrm_character.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/vrm_physics.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/vrm_renderer.cpp
)

function(kawaii_add_demo name)
  add_executable(${name} ${KAWAIIPHYSICS_DEMO_SOURCES})
  target_include_directories(${name} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    "${KAWAIIPHYSICS_LABGL_SHOWCASE_DIR}"
    "${KAWAIIPHYSICS_LABGL_VENDOR_DIR}"
    "${KAWAIIPHYSICS_CGLTF_VRM_INCLUDE_DIR}"
  )
  target_link_libraries(${name} PRIVATE
      KawaiiPhysics::KawaiiPhysics Lab::LabCamera LabGVS::LabGeomVoxSplat ${ARGN})
  target_compile_definitions(${name} PRIVATE
      KAWAIIPHYSICS_DEMO_VRM_PATH="${KAWAIIPHYSICS_DEMO_VRM}"
      KAWAIIPHYSICS_DEMO_ANIM_PATH="${CMAKE_CURRENT_SOURCE_DIR}/animations/skirt_sway.anim")
  if(NOT MSVC)
    target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()

kawaii_add_demo(kawaii_demo_gl LabGL::labgl_rgfw LabGL::labgl)

if(APPLE)
  kawaii_add_demo(kawaii_demo_mtl
      LabGL::labgl_rgfw_metal LabGL::labgl_metal_window LabGL::labgl_metal)
  target_compile_definitions(kawaii_demo_mtl PRIVATE LABGL_BACKEND_METAL)
endif()
