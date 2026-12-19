// 验证 5500 跳跃策略选择及切换时序。
#include "control/rl/jump_policy_switch.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace direct::control;

int main() {
    JumpPolicySwitch state;
    JumpPolicyInput walk{};
    walk[6] = 2.0f;
    walk[8] = 1.5f;
    uint64_t time = 1000000;
    const auto require = [](bool pass, const char* message) {
        if (!pass)
            throw std::runtime_error(message);
    };
    const auto tick = [&](unsigned flags, float force, bool ready=true) {
        const bool active = state.update(flags, 1, time, force, ready);
        const auto x = state.input(walk);
        require(x[6] == 3.0f && x[8] == 0.26f * 5.0f, "5500 command scale and height");
        require(x[25 + 100 + 8] == x[8], "newest Jump history matches command height");
        time += 10000;
        return active;
    };
    const auto takeoff = [&] {
        tick(4, 80);
        require(!tick(5, 80), "Jump standby does not engage the model");
        require(!tick(7, 80) && state.phase == JumpPolicySwitch::Crouch, "first request must crouch in Walk");
        require(tick(7, 80) && state.phase == JumpPolicySwitch::Takeoff, "ready legs start Takeoff");
    };
    const auto flight = [&] {
        for (int i = 0; i < 4; ++i)
            tick(7, 0);
        require(state.phase == JumpPolicySwitch::Flight, "30ms continuous unloading required");
    };
    const auto landing = [&] {
        for (int i = 0; i < 5; ++i) {
            require(tick(7, 80) && state.phase == JumpPolicySwitch::Flight,
                    "five samples span only 40ms; touchdown not yet confirmed");
        }
        require(tick(7, 80) && state.phase == JumpPolicySwitch::Landing, "5500 touchdown requires 50ms");
    };
    try {
        require(JumpPolicyConfig{}.total_timeout_us == 5000000, "Jump total deadline is 5 seconds");
        tick(4,80);
        tick(5,80);
        require(!tick(7,80,false),"premature Jump");
        require(!tick(5,80,false) && state.phase==JumpPolicySwitch::Crouch,
                "centering must not cancel crouch");
        require(!tick(5,35) && !tick(5,0),"unloaded crouch launched");
        require(tick(5,80),"latched crouch did not launch on fresh loaded feedback");
        tick(4,80);
        tick(5,80);
        tick(7,80,false);
        require(!tick(4,80) && !tick(5,80) && state.phase==JumpPolicySwitch::Armed,
                "leaving standby must clear the pending crouch");
        takeoff();
        flight();
        tick(7, 35);
        require(state.phase == JumpPolicySwitch::Flight, "equal threshold is not loaded");
        landing();
        require(tick(7, 0) && state.phase == JumpPolicySwitch::Flight, "unloading during buffer returns to Flight");
        landing();
        for (int i = 0; i < 19; ++i)
            require(tick(7, 80) && state.phase == JumpPolicySwitch::Landing, "hold loaded through the landing buffer");
        require(!tick(7, 80) && state.phase == JumpPolicySwitch::Armed, "buffer completes after 200ms");
        require(!tick(7, 80), "held trigger cannot cause a second jump");

        takeoff();
        flight();
        landing();
        tick(7, std::numeric_limits<float>::quiet_NaN());
        require(state.phase == JumpPolicySwitch::Fault && !tick(7, 80), "invalid landing feedback latches fault");

        takeoff();
        const auto takeoff_begin = time - 10000;
        while (time < takeoff_begin + 5000000)
            require(tick(7, 80) && state.phase == JumpPolicySwitch::Takeoff,
                    "unconfirmed takeoff remains active before the 5s deadline");
        require(!tick(7, 80) && state.phase == JumpPolicySwitch::Fault,
                "unconfirmed takeoff faults exactly at 5 seconds");

        takeoff();
        const auto late_landing_begin = time - 10000;
        flight();
        while (time < late_landing_begin + 2000000)
            require(tick(7, 0) && state.phase == JumpPolicySwitch::Flight,
                    "flight can continue beyond the former 1.4s deadline");
        landing();
        for (int i = 0; i < 19; ++i)
            require(tick(7, 80) && state.phase == JumpPolicySwitch::Landing,
                    "late landing still observes the 200ms buffer");
        require(!tick(7, 80) && state.phase == JumpPolicySwitch::Armed,
                "late landing completes normally before 5 seconds");

        takeoff();
        const auto flight_begin = time - 10000;
        flight();
        while (time < flight_begin + 5000000)
            require(tick(7, 0) && state.phase == JumpPolicySwitch::Flight,
                    "flight remains active before the 5s deadline");
        require(!tick(7, 0) && state.phase == JumpPolicySwitch::Fault,
                "unconfirmed landing faults exactly at 5 seconds");

        takeoff();
        const auto landing_deadline_begin = time - 10000;
        flight();
        while (time < landing_deadline_begin + 4800000)
            tick(7, 0);
        landing();
        while (time < landing_deadline_begin + 5000000)
            require(tick(7, 80) && state.phase == JumpPolicySwitch::Landing,
                    "landing buffer shares the original jump deadline");
        require(!tick(7, 80) && state.phase == JumpPolicySwitch::Fault,
                "entering landing does not restart the total deadline");
        std::cout << "5500 jump transitions passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
