# LabCamera — find or fetch the LabCamera library.
#
# Resolution order:
#   1. an existing Lab::LabCamera target (from a parent project)
#   2. explicit local source via -DLABCAMERA_SOURCE_DIR=/path/to/LabCamera
#   3. installed/build-tree package via find_package(LabCamera CONFIG QUIET)
#      (CMAKE_PREFIX_PATH, LabCamera_DIR, or a LabGL build-tree package)
#   4. pinned FetchContent fallback when no package or local source is supplied.
set(FETCHCONTENT_UPDATES_DISCONNECTED_LABCAMERA ON)
set(LABCAMERA_GIT_TAG "6489064c08d6fcb49cf1b72f9aff5094871ad8c0" CACHE STRING "LabCamera git revision for FetchContent fallback")
set(LABCAMERA_SOURCE_DIR "" CACHE PATH "Optional local LabCamera source checkout (takes precedence over find_package and FetchContent)")

function(_momentum_labcamera_git_shallow out_var)
    string(LENGTH "${LABCAMERA_GIT_TAG}" _tag_len)
    if(_tag_len EQUAL 40 AND LABCAMERA_GIT_TAG MATCHES "^[0-9a-fA-F]+$")
        set(${out_var} FALSE PARENT_SCOPE)
    else()
        set(${out_var} TRUE PARENT_SCOPE)
    endif()
endfunction()

function(momentum_find_labcamera)
    if(NOT TARGET Lab::LabCamera)
        if(NOT TARGET LabCamera)
            if(LABCAMERA_SOURCE_DIR)
                if(NOT EXISTS "${LABCAMERA_SOURCE_DIR}/CMakeLists.txt")
                    message(FATAL_ERROR
                        "momentum_find_labcamera: LABCAMERA_SOURCE_DIR='${LABCAMERA_SOURCE_DIR}' does not contain CMakeLists.txt")
                endif()
                message(STATUS "LabCamera: using local source ${LABCAMERA_SOURCE_DIR}")
                add_subdirectory("${LABCAMERA_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/_deps/labcamera-build")
            else()
                find_package(LabCamera CONFIG QUIET)
                if(NOT TARGET Lab::LabCamera AND NOT TARGET LabCamera)
                    if(FETCHCONTENT_FULLY_DISCONNECTED)
                        message(FATAL_ERROR
                            "momentum_find_labcamera: LabCamera package not found and FetchContent is disabled. "
                            "Set LabCamera_DIR/CMAKE_PREFIX_PATH or -DLABCAMERA_SOURCE_DIR=/path/to/LabCamera.")
                    endif()
                    message(STATUS "LabCamera: package not found; fetching revision ${LABCAMERA_GIT_TAG} via FetchContent")
                    _momentum_labcamera_git_shallow(_labcamera_shallow)
                    FetchContent_Declare(labcamera
                        GIT_REPOSITORY https://codeberg.org/meshula/LabCamera.git
                        GIT_TAG        "${LABCAMERA_GIT_TAG}"
                        GIT_SHALLOW    ${_labcamera_shallow})
                    FetchContent_MakeAvailable(labcamera)
                endif()
            endif()
        endif()
        if(NOT TARGET Lab::LabCamera)
            if(TARGET LabCamera)
                add_library(Lab::LabCamera ALIAS LabCamera)
            else()
                message(FATAL_ERROR "momentum_find_labcamera: Lab::LabCamera target is unavailable")
            endif()
        endif()
    endif()
endfunction()
