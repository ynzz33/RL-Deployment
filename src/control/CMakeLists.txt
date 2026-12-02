find_package(Threads REQUIRED)
add_library(chassis_control
    lqr/lqr_controller.cpp
    rl/rl_controller.cpp
    ../robot/estimation/feedback_estimator.cpp
    ../robot/estimation/kinematics/leg_solver.cpp
    ../robot/estimation/kinematics/arm_sin_f32.cpp
    ../robot/estimation/kinematics/arm_cos_f32.cpp
    ../robot/estimation/kinematics/arm_sin_table_f32.cpp
    ../runtime/chassis_control.cpp
    ../runtime/motor_output.cpp
    ../runtime/policy_worker.cpp)
target_sources(chassis_control PRIVATE ../runtime/control_loop.cpp ../runtime/safety_supervisor.cpp ../diagnostics/async_recorder.cpp)
target_include_directories(chassis_control PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/..")
target_include_directories(chassis_control PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../robot/estimation/kinematics")
target_compile_features(chassis_control PUBLIC cxx_std_17)
target_compile_options(chassis_control PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)
target_link_libraries(chassis_control PUBLIC direct_feedback direct_motor_profile Threads::Threads)
add_executable(jetson_control_replay ../app/control_replay.cpp)
target_link_libraries(jetson_control_replay PRIVATE chassis_control)
if(DIRECT_BUILD_CONTROL_TESTS)
    add_executable(chassis_control_test ../../tests/chassis_control_test.cpp)
    target_link_libraries(chassis_control_test PRIVATE chassis_control)
    add_test(NAME chassis_control_regression COMMAND chassis_control_test)
    add_executable(chassis_safety_test ../../tests/chassis_safety_test.cpp)
    target_link_libraries(chassis_safety_test PRIVATE chassis_control)
    add_test(NAME chassis_safety_regression COMMAND chassis_safety_test)
    add_test(NAME chassis_replay_cli COMMAND ${CMAKE_COMMAND}
        "-DPROGRAM=$<TARGET_FILE:jetson_control_replay>" -P "${CMAKE_CURRENT_SOURCE_DIR}/../../tests/control_replay_test.cmake")
endif()
