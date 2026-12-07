# Independent source reference for differential tests only.
add_library(board_reference STATIC
    pid.cpp
    simple-function.cpp
    kalman.cpp
    rl_observation.cpp
    rl_torque.cpp
    slip.cpp
    pitch_world.cpp
    fallen_detection.cpp
    air_detection.cpp
    control_condition.cpp
    stair_detection.cpp
    fallen_process.cpp
    jump_process.cpp
    stair_process.cpp
    gas_spring.cpp
    gravity_comp.cpp
    leg_compensation.cpp
    lqr_balance.cpp
    lqr_gain_table.cpp
    lqr_gain_big.cpp
    leg_balance.cpp
    roll_height_balance.cpp
    roll_height_model.cpp
    motion_guard.cpp
    machine_config.c
)
target_include_directories(board_reference PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/../../src")
set_target_properties(board_reference PROPERTIES CXX_STANDARD 20 CXX_STANDARD_REQUIRED YES)
set_source_files_properties(machine_config.c PROPERTIES LANGUAGE CXX COMPILE_OPTIONS "-x;c;-std=c11")
target_compile_options(board_reference PRIVATE -ffp-contract=off)
target_link_libraries(board_reference PUBLIC direct_kinematics)
