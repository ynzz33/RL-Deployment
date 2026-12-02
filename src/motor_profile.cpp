// 独立配置快照：参数仅作为现有旧车迁移基线，上车前须核对实车。
#include "motor_feedback.hpp"
namespace direct {
MotorProfile old_car_h7_profile() {
    MotorProfile p{};
    const float zero[] = {0.476998f, 1.974491f, 0.476998f, 1.974491f};
    const int sign[] = {1, 1, -1, -1};
    for (unsigned i=0; i<p.hips.size(); ++i) {
        p.hips[i] = {3.14159f, 45.0f, 40.0f, zero[i], sign[i]};
    }
    p.wheels[0] = {15.3333333f, -1};
    p.wheels[1] = {15.3333333f, 1};
    return p;
}
}
