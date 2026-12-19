// 独立配置快照：参数仅作为现有旧车迁移基线，上车前须核对实车。
#include "motor_feedback.hpp"
#include "robot_calibration.hpp"

namespace direct {
MotorProfile old_car_h7_profile() {
    MotorProfile p{};
    for (unsigned i = 0; i < p.hips.size(); ++i) {
        p.hips[i] = {ChassisCalibration::hip_position_max,
                     ChassisCalibration::hip_velocity_max,
                     ChassisCalibration::hip_mit_torque_max,
                     ChassisCalibration::hip_zero[i],
                     ChassisCalibration::hip_feedback_sign[i]};
    }
    for (unsigned i = 0; i < p.wheels.size(); ++i)
        p.wheels[i] = {ChassisCalibration::wheel_reduction, ChassisCalibration::wheel_feedback_sign[i]};
    return p;
}
}
