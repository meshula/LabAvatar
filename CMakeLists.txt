cmake_minimum_required(VERSION 3.21)
project(LabAvatar VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

# LabGeomVoxSplat enables OBJCXX inside its subdirectory on Apple; enable it at
# top level so Makefiles/Ninja generators have OBJCXX compile rules available.
if(APPLE)
  enable_language(OBJCXX)
endif()

# Match the sibling LabGL/LabCamera default on macOS so static archive objects
# link cleanly into centered LabGL showcases.
if(APPLE AND NOT CMAKE_OSX_DEPLOYMENT_TARGET)
  set(CMAKE_OSX_DEPLOYMENT_TARGET "26.0" CACHE STRING "Minimum macOS deployment target" FORCE)
endif()

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(_labavatar_top_level ON)
else()
  set(_labavatar_top_level OFF)
endif()

option(LABAVATAR_BUILD_TESTS "Build LabAvatar tests" ${_labavatar_top_level})
option(LABAVATAR_BUILD_EXAMPLES "Build LabAvatar LabGL showcase demo examples" OFF)

set(MOMENTUMLIB_BUILD_TESTS ${LABAVATAR_BUILD_TESTS} CACHE BOOL "" FORCE)
set(MOMENTUMLIB_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(MOMENTUMLIB_ENABLE_KAWAII_BRIDGE OFF CACHE BOOL "" FORCE)
set(KAWAIIPHYSICS_BUILD_TESTS ${LABAVATAR_BUILD_TESTS} CACHE BOOL "" FORCE)
set(KAWAIIPHYSICS_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)

function(labavatar_enable_warnings target_name)
  if(MSVC)
    target_compile_options(${target_name} PRIVATE /W4)
  else()
    target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endfunction()

# --- Sibling dependency libraries -------------------------------------------
add_subdirectory(MomentumLib)
add_subdirectory(KawaiiPhysicsLib)

# --- LabAvatar library -------------------------------------------------------
add_library(LabAvatar STATIC
  src/LabAvatar/RcsfMapping.cpp
  src/LabAvatar/RigModel.cpp
  src/LabAvatar/ReconciledPose.cpp
  src/LabAvatar/AccessoryPhysics.cpp
  src/LabAvatar/Diagnostics.cpp
  src/LabAvatar/JointLimits.cpp
  src/LabAvatar/VrmSpring.cpp
  src/LabAvatar/GumbyPose.cpp
)
add_library(LabAvatar::LabAvatar ALIAS LabAvatar)

target_include_directories(LabAvatar
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/LabAvatar
)
target_compile_features(LabAvatar PUBLIC cxx_std_20)
target_link_libraries(LabAvatar PUBLIC
  MomentumLib::MomentumLib
  KawaiiPhysics::KawaiiPhysics
)
labavatar_enable_warnings(LabAvatar)

# --- Install/export: LabAvatar package ---------------------------------------
install(TARGETS LabAvatar
  EXPORT LabAvatarTargets
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/LabAvatar DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT LabAvatarTargets
  FILE LabAvatarTargets.cmake
  NAMESPACE LabAvatar::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/LabAvatar
)
configure_package_config_file(
  cmake/LabAvatarConfig.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/LabAvatarConfig.cmake"
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/LabAvatar
)
write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/LabAvatarConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/LabAvatarConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/LabAvatarConfigVersion.cmake"
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/LabAvatar
)

# --- Tests -------------------------------------------------------------------
include(CTest)
if(LABAVATAR_BUILD_TESTS AND BUILD_TESTING)
  add_subdirectory(tests)
endif()

# --- Examples ----------------------------------------------------------------
if(LABAVATAR_BUILD_EXAMPLES)
  add_subdirectory(examples)
endif()
