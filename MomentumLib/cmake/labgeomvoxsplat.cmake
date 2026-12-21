# LabGeomVoxSplat — find or fetch the LabGeomVoxSplat (LabGVS) library and the
# vendored cgltf/cgltf_vrm headers used by the demo VRM loader.
#
# Resolution order:
#   1. an existing LabGVS::LabGeomVoxSplat / LabGeomVoxSplat target
#   2. explicit local source via -DLABGEOMVOXSPLAT_SOURCE_DIR=... (also supplies
#      the vendored third_party/cgltf and cgltf_vrm headers)
#   3. installed/build-tree package via find_package(LabGVS CONFIG QUIET)
#   4. pinned FetchContent fallback for the library and, when an installed
#      package omits the private cgltf headers, a separate headers-only fetch.
set(FETCHCONTENT_UPDATES_DISCONNECTED_LABGEOMVOXSPLAT ON)
set(FETCHCONTENT_UPDATES_DISCONNECTED_LABGEOMVOXSPLAT_HEADERS ON)
set(LABGEOMVOXSPLAT_GIT_TAG "aa366a7ff9aaa245babd63f0fd1bc390b53a735f" CACHE STRING "LabGeomVoxSplat git revision for FetchContent fallback")
set(LABGEOMVOXSPLAT_SOURCE_DIR "" CACHE PATH "Optional local LabGeomVoxSplat source checkout (takes precedence over find_package; also supplies vendored cgltf headers)")

function(_momentum_cgltf_headers_from_target out_var)
    if(TARGET LabGVS::LabGeomVoxSplat)
        set(_target LabGVS::LabGeomVoxSplat)
    elseif(TARGET LabGeomVoxSplat)
        set(_target LabGeomVoxSplat)
    else()
        set(${out_var} "" PARENT_SCOPE)
        return()
    endif()
    get_target_property(_include_dirs ${_target} INTERFACE_INCLUDE_DIRECTORIES)
    if(NOT _include_dirs)
        set(${out_var} "" PARENT_SCOPE)
        return()
    endif()
    foreach(_dir IN LISTS _include_dirs)
        if(_dir MATCHES "\\$<")
            # BUILD_INTERFACE generators cannot be expanded here; local-source
            # and FetchContent paths are already tracked explicitly below.
            continue()
        endif()
        if(EXISTS "${_dir}/cgltf/cgltf.h" AND EXISTS "${_dir}/cgltf_vrm/cgltf_vrm.h")
            set(${out_var} "${_dir}" PARENT_SCOPE)
            return()
        endif()
    endforeach()
    set(${out_var} "" PARENT_SCOPE)
endfunction()

function(_momentum_labgvs_git_shallow out_var)
    string(LENGTH "${LABGEOMVOXSPLAT_GIT_TAG}" _tag_len)
    if(_tag_len EQUAL 40 AND LABGEOMVOXSPLAT_GIT_TAG MATCHES "^[0-9a-fA-F]+$")
        set(${out_var} FALSE PARENT_SCOPE)
    else()
        set(${out_var} TRUE PARENT_SCOPE)
    endif()
endfunction()

function(_momentum_labgvs_lean_options)
    # Keep the dependency lean: the demo only needs the core loader.
    set(LabGeomVoxSplat_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
    set(LabGeomVoxSplat_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(LabGeomVoxSplat_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(LabGeomVoxSplat_BUILD_GEODESIC OFF CACHE BOOL "" FORCE)
    set(LabGeomVoxSplat_USE_USD OFF CACHE BOOL "" FORCE)
endfunction()

function(momentum_find_labgeomvoxsplat)
    set(_labgvs_source "")
    if(NOT TARGET LabGVS::LabGeomVoxSplat)
        if(TARGET LabGeomVoxSplat)
            add_library(LabGVS::LabGeomVoxSplat ALIAS LabGeomVoxSplat)
        elseif(LABGEOMVOXSPLAT_SOURCE_DIR)
            if(NOT EXISTS "${LABGEOMVOXSPLAT_SOURCE_DIR}/CMakeLists.txt")
                message(FATAL_ERROR
                    "momentum_find_labgeomvoxsplat: LABGEOMVOXSPLAT_SOURCE_DIR='${LABGEOMVOXSPLAT_SOURCE_DIR}' does not contain CMakeLists.txt")
            endif()
            message(STATUS "LabGeomVoxSplat: using local source ${LABGEOMVOXSPLAT_SOURCE_DIR}")
            _momentum_labgvs_lean_options()
            set(_labgvs_source "${LABGEOMVOXSPLAT_SOURCE_DIR}")
            add_subdirectory("${_labgvs_source}" "${CMAKE_BINARY_DIR}/_deps/labgeomvoxsplat-build" EXCLUDE_FROM_ALL)
            if(TARGET LabGeomVoxSplat)
                add_library(LabGVS::LabGeomVoxSplat ALIAS LabGeomVoxSplat)
            endif()
        else()
            find_package(LabGVS CONFIG QUIET)
            if(NOT TARGET LabGVS::LabGeomVoxSplat)
                if(TARGET LabGeomVoxSplat)
                    add_library(LabGVS::LabGeomVoxSplat ALIAS LabGeomVoxSplat)
                else()
                    if(FETCHCONTENT_FULLY_DISCONNECTED)
                        message(FATAL_ERROR
                            "momentum_find_labgeomvoxsplat: LabGVS package not found and FetchContent is disabled. "
                            "Set LabGVS_DIR/CMAKE_PREFIX_PATH or -DLABGEOMVOXSPLAT_SOURCE_DIR=/path/to/LabGeomVoxSplat.")
                    endif()
                    message(STATUS "LabGeomVoxSplat: package not found; fetching revision ${LABGEOMVOXSPLAT_GIT_TAG} via FetchContent")
                    _momentum_labgvs_git_shallow(_labgvs_shallow)
                    if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.28)
                        FetchContent_Declare(labgeomvoxsplat
                            GIT_REPOSITORY https://codeberg.org/meshula/LabGeomVoxSplat.git
                            GIT_TAG        "${LABGEOMVOXSPLAT_GIT_TAG}"
                            GIT_SHALLOW    ${_labgvs_shallow}
                            EXCLUDE_FROM_ALL)
                    else()
                        FetchContent_Declare(labgeomvoxsplat
                            GIT_REPOSITORY https://codeberg.org/meshula/LabGeomVoxSplat.git
                            GIT_TAG        "${LABGEOMVOXSPLAT_GIT_TAG}"
                            GIT_SHALLOW    ${_labgvs_shallow})
                    endif()
                    # Keep the fetched dependency lean too (options are cached before
                    # its CMakeLists runs).
                    _momentum_labgvs_lean_options()
                    FetchContent_MakeAvailable(labgeomvoxsplat)
                    if(DEFINED labgeomvoxsplat_SOURCE_DIR)
                        set(_labgvs_source "${labgeomvoxsplat_SOURCE_DIR}")
                    endif()
                    if(TARGET LabGeomVoxSplat AND NOT TARGET LabGVS::LabGeomVoxSplat)
                        add_library(LabGVS::LabGeomVoxSplat ALIAS LabGeomVoxSplat)
                    endif()
                endif()
            endif()
        endif()
    endif()
    if(NOT TARGET LabGVS::LabGeomVoxSplat)
        message(FATAL_ERROR "momentum_find_labgeomvoxsplat: LabGVS::LabGeomVoxSplat target is unavailable")
    endif()

    set(_third_party_dir "")
    if(LABGEOMVOXSPLAT_SOURCE_DIR AND
       EXISTS "${LABGEOMVOXSPLAT_SOURCE_DIR}/third_party/cgltf/cgltf.h" AND
       EXISTS "${LABGEOMVOXSPLAT_SOURCE_DIR}/third_party/cgltf_vrm/cgltf_vrm.h")
        set(_third_party_dir "${LABGEOMVOXSPLAT_SOURCE_DIR}/third_party")
    elseif(_labgvs_source AND
           EXISTS "${_labgvs_source}/third_party/cgltf/cgltf.h" AND
           EXISTS "${_labgvs_source}/third_party/cgltf_vrm/cgltf_vrm.h")
        set(_third_party_dir "${_labgvs_source}/third_party")
    else()
        _momentum_cgltf_headers_from_target(_third_party_dir)
    endif()
    if(NOT _third_party_dir)
        if(FETCHCONTENT_FULLY_DISCONNECTED)
            message(FATAL_ERROR
                "momentum_find_labgeomvoxsplat: cgltf/cgltf_vrm headers not found and FetchContent is disabled. "
                "Configure with -DLABGEOMVOXSPLAT_SOURCE_DIR=/path/to/LabGeomVoxSplat.")
        endif()
        # Installed LabGVS packages omit the private third_party headers; fetch
        # the source tree headers without adding its CMake project.
        message(STATUS "LabGeomVoxSplat: cgltf headers not provided by package; fetching revision ${LABGEOMVOXSPLAT_GIT_TAG} via FetchContent")
        _momentum_labgvs_git_shallow(_labgvs_headers_shallow)
        FetchContent_Declare(labgeomvoxsplat_headers
            GIT_REPOSITORY https://codeberg.org/meshula/LabGeomVoxSplat.git
            GIT_TAG        "${LABGEOMVOXSPLAT_GIT_TAG}"
            GIT_SHALLOW    ${_labgvs_headers_shallow}
            SOURCE_SUBDIR  do-not-build)
        FetchContent_MakeAvailable(labgeomvoxsplat_headers)
        if(DEFINED labgeomvoxsplat_headers_SOURCE_DIR)
            set(_third_party_dir "${labgeomvoxsplat_headers_SOURCE_DIR}/third_party")
        endif()
    endif()
    if(NOT _third_party_dir OR
       NOT EXISTS "${_third_party_dir}/cgltf/cgltf.h" OR
       NOT EXISTS "${_third_party_dir}/cgltf_vrm/cgltf_vrm.h")
        message(FATAL_ERROR
            "momentum_find_labgeomvoxsplat: cgltf/cgltf_vrm headers were not found. "
            "Configure with -DLABGEOMVOXSPLAT_SOURCE_DIR=/path/to/LabGeomVoxSplat.")
    endif()
    set(MOMENTUMLIB_CGLTF_VRM_INCLUDE_DIR "${_third_party_dir}" PARENT_SCOPE)
    message(STATUS "LabGeomVoxSplat: cgltf headers from ${_third_party_dir}")
endfunction()
