cmake_minimum_required(VERSION 3.20)
project(MomentumLibDemo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# --- Core library (root project or standalone examples build) ----------------
if(NOT TARGET MomentumLib::MomentumLib)
  set(MOMENTUMLIB_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(MOMENTUMLIB_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(MOMENTUMLIB_ENABLE_KAWAII_BRIDGE ON CACHE BOOL "" FORCE)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/.." "${CMAKE_CURRENT_BINARY_DIR}/momentum_core")
endif()

if(NOT TARGET MomentumLib::KawaiiBridge)
  message(FATAL_ERROR
    "MomentumLib examples require MomentumLib::KawaiiBridge. Configure with "
    "-DMOMENTUMLIB_ENABLE_KAWAII_BRIDGE=ON and -DKAWAIIPHYSICS_SOURCE_DIR=/path/to/KawaiiPhysicsLib.")
endif()

include(FetchContent)
option(MOMENTUMLIB_OFFLINE_DEPS
    "Skip FetchContent git update checks on reconfigure (deps still download once)" ON)
option(MOMENTUMLIB_FROZEN_DEPS
    "Never contact the network for FetchContent deps (requires populated build/_deps)" OFF)
if(MOMENTUMLIB_OFFLINE_DEPS)
  set(FETCHCONTENT_UPDATES_DISCONNECTED ON CACHE BOOL "Skip FetchContent update step" FORCE)
endif()
if(MOMENTUMLIB_FROZEN_DEPS)
  set(FETCHCONTENT_FULLY_DISCONNECTED ON CACHE BOOL "Disable all FetchContent network access" FORCE)
endif()

include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/labgl.cmake")
include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/labcamera.cmake")
include("${CMAKE_CURRENT_SOURCE_DIR}/../cmake/labgeomvoxsplat.cmake")
momentum_find_labgl()
momentum_find_labcamera()
momentum_find_labgeomvoxsplat()

set(MOMENTUMLIB_DEMO_VRM "" CACHE FILEPATH
    "Optional default VRM character loaded by the demo (empty: use --vrm)")

set(MOMENTUMLIB_DEMO_SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/demo_main.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/vrm_character.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/vrm_model.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/vrm_renderer.cpp
)

function(momentum_add_demo name)
  add_executable(${name} ${MOMENTUMLIB_DEMO_SOURCES})
  target_include_directories(${name} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    "${MOMENTUMLIB_LABGL_SHOWCASE_DIR}"
    "${MOMENTUMLIB_LABGL_VENDOR_DIR}"
    "${MOMENTUMLIB_CGLTF_VRM_INCLUDE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../integration/KawaiiPhysics"
  )
  if(LABGL_SOURCE_DIR AND EXISTS "${LABGL_SOURCE_DIR}/include")
    target_include_directories(${name} PRIVATE "${LABGL_SOURCE_DIR}/include")
  endif()
  if(LABCAMERA_SOURCE_DIR AND EXISTS "${LABCAMERA_SOURCE_DIR}/include")
    target_include_directories(${name} PRIVATE "${LABCAMERA_SOURCE_DIR}/include")
  endif()
  target_link_libraries(${name} PRIVATE
      MomentumLib::KawaiiBridge Lab::LabCamera LabGVS::LabGeomVoxSplat ${ARGN})
  target_compile_definitions(${name} PRIVATE
      MOMENTUMLIB_DEMO_VRM_PATH="${MOMENTUMLIB_DEMO_VRM}")
  if(NOT MSVC)
    target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()

momentum_add_demo(momentum_demo_gl LabGL::labgl_rgfw LabGL::labgl)

if(APPLE)
  momentum_add_demo(momentum_demo_mtl
      LabGL::labgl_rgfw_metal LabGL::labgl_metal_window LabGL::labgl_metal)
  target_compile_definitions(momentum_demo_mtl PRIVATE LABGL_BACKEND_METAL)
endif()
