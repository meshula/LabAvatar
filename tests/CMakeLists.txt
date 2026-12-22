function(labavatar_add_test target_name)
  add_executable(${target_name} ${ARGN})
  target_link_libraries(${target_name} PRIVATE LabAvatar::LabAvatar)
  labavatar_enable_warnings(${target_name})
  add_test(NAME ${target_name} COMMAND ${target_name})
endfunction()

labavatar_add_test(test_rcsf test_rcsf.cpp)
labavatar_add_test(test_rig test_rig.cpp)
labavatar_add_test(test_physics test_physics.cpp)
labavatar_add_test(test_diagnostics test_diagnostics.cpp)
labavatar_add_test(test_regression test_regression.cpp)
labavatar_add_test(test_joint_limits test_joint_limits.cpp)
labavatar_add_test(test_vrm_spring test_vrm_spring.cpp)
labavatar_add_test(test_gumby_pose test_gumby_pose.cpp)

# Optional drift check: generated RCSF table must match the local reference checkout.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../reference/LabRCSF/skels/VRM.toml")
  add_test(
    NAME test_rcsf_drift
    COMMAND "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/../tools/gen_rcsf_mapping.py" --check)
endif()
