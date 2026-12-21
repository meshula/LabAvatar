cmake_minimum_required(VERSION 3.20)
project(LabAvatarDemo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

if(NOT TARGET LabAvatar::LabAvatar)
  set(LABAVATAR_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(LABAVATAR_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/.." "${CMAKE_CURRENT_BINARY_DIR}/labavatar_core")
endif()

include(FetchContent)
option(LABAVATAR_OFFLINE_DEPS "Skip FetchContent update checks on reconfigure" ON)
option(LABAVATAR_FROZEN_DEPS "Disable FetchContent network access" OFF)
if(LABAVATAR_OFFLINE_DEPS)
  set(FETCHCONTENT_UPDATES_DISCONNECTED ON CACHE BOOL "Skip FetchContent update step" FORCE)
endif()
if(LABAVATAR_FROZEN_DEPS)
  set(FETCHCONTENT_FULLY_DISCONNECTED ON CACHE BOOL "Disable all FetchContent network access" FORCE)
endif()

include("${CMAKE_CURRENT_SOURCE_DIR}/../MomentumLib/cmake/labgl.cmake")
include("${CMAKE_CURRENT_SOURCE_DIR}/../MomentumLib/cmake/labcamera.cmake")
include("${CMAKE_CURRENT_SOURCE_DIR}/../MomentumLib/cmake/labgeomvoxsplat.cmake")
momentum_find_labgl()
momentum_find_labcamera()
momentum_find_labgeomvoxsplat()

set(LABAVATAR_DEMO_VRM "" CACHE FILEPATH
    "Optional default VRM character loaded by the rig demo (empty: use --vrm)")
set(LABAVATAR_FONTS_DIR "" CACHE PATH
    "Optional LabGL fonts directory copied next to the demo for UI text (default: probe LABGL_SOURCE_DIR)")

if(NOT LABAVATAR_FONTS_DIR)
  if(LABGL_SOURCE_DIR AND EXISTS "${LABGL_SOURCE_DIR}/fonts/CascadiaMono.ttf")
    set(LABAVATAR_FONTS_DIR "${LABGL_SOURCE_DIR}/fonts")
  elseif(MOMENTUMLIB_LABGL_SHOWCASE_DIR)
    get_filename_component(_labavatar_labgl_parent "${MOMENTUMLIB_LABGL_SHOWCASE_DIR}" DIRECTORY)
    if(EXISTS "${_labavatar_labgl_parent}/fonts/CascadiaMono.ttf")
      set(LABAVATAR_FONTS_DIR "${_labavatar_labgl_parent}/fonts")
    endif()
  endif()
endif()
if(LABAVATAR_FONTS_DIR AND EXISTS "${LABAVATAR_FONTS_DIR}/CascadiaMono.ttf")
  file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/fonts")
  file(COPY "${LABAVATAR_FONTS_DIR}/CascadiaMono.ttf" DESTINATION "${CMAKE_BINARY_DIR}/fonts")
  message(STATUS "LabAvatar demo UI font: ${CMAKE_BINARY_DIR}/fonts/CascadiaMono.ttf")
else()
  message(STATUS "LabAvatar demo: optional UI font not found; panel text disabled")
endif()

set(LABAVATAR_DEMO_SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/rig_demo_main.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/overlay.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/ui_kit.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../MomentumLib/examples/vrm_character.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/../MomentumLib/examples/vrm_renderer.cpp
)

function(labavatar_add_demo name)
  add_executable(${name} ${LABAVATAR_DEMO_SOURCES})
  target_include_directories(${name} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../MomentumLib/examples
    "${MOMENTUMLIB_LABGL_SHOWCASE_DIR}"
    "${MOMENTUMLIB_LABGL_VENDOR_DIR}"
    "${MOMENTUMLIB_CGLTF_VRM_INCLUDE_DIR}"
  )
  if(LABGL_SOURCE_DIR AND EXISTS "${LABGL_SOURCE_DIR}/include")
    target_include_directories(${name} PRIVATE "${LABGL_SOURCE_DIR}/include")
  endif()
  if(LABCAMERA_SOURCE_DIR AND EXISTS "${LABCAMERA_SOURCE_DIR}/include")
    target_include_directories(${name} PRIVATE "${LABCAMERA_SOURCE_DIR}/include")
  endif()
  target_link_libraries(${name} PRIVATE
      LabAvatar::LabAvatar Lab::LabCamera LabGVS::LabGeomVoxSplat ${ARGN})
  target_compile_definitions(${name} PRIVATE
      LABAVATAR_DEMO_VRM_PATH="${LABAVATAR_DEMO_VRM}")
  if(NOT MSVC)
    target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()

labavatar_add_demo(rig_demo_gl LabGL::labgl_rgfw LabGL::labgl)

if(APPLE)
  labavatar_add_demo(rig_demo_mtl
      LabGL::labgl_rgfw_metal LabGL::labgl_metal_window LabGL::labgl_metal)
  target_compile_definitions(rig_demo_mtl PRIVATE LABGL_BACKEND_METAL)
endif()
