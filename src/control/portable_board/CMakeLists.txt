add_library(portable_board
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
    ../../robot/config/board_parameters.cpp)
target_include_directories(portable_board PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../.." "${CMAKE_CURRENT_SOURCE_DIR}")
target_compile_options(portable_board PRIVATE -Wall -Wextra -Wpedantic -ffp-contract=off)
target_link_libraries(portable_board PUBLIC direct_kinematics)
target_include_directories(portable_board PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../../../include")
