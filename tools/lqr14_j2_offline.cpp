// 本地实车日志重放：独立读入 J1 增益和一次观测，逐拍核对 MATLAB 的 27 路结果。
// 不链接 CAN、遥控、运行时控制入口或模型推理代码。
#include "control/lqr/lqr14_shadow.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using namespace direct::control::lqr14;
using Frame = std::array<double, 62>;
using Ref = std::array<double, 27>;
using Wrench = std::array<double, 6>;
constexpr double wheelLimit = 6. * (15.3333333 / 19.2);
constexpr double hipLimit = 40.;

struct TestMode {
    bool historical{}, origin{}, brakeYaw{}, allocate{}, captureYaw{};
    bool staged{}, projected{};
    double positionRate{}, speedLead{}, yawGain{}, yawRate{};
};

TestMode options(const std::string& mode) {
    TestMode c;
    if (mode == "J1")
        c.historical = true;  // 只用历史目标对照原始记录。
    else if (mode == "Zero")
        return c;
    else if (mode == "Alloc")
        c.allocate = true;
    else if (mode == "Merged" || mode == "MergedA" || mode == "MergedP" ||
             mode == "Rate1" || mode == "Brake" || mode == "PullBrake" || mode == "Pull" || mode == "Heading") {
        c.staged = true;
        c.allocate = mode != "Merged";
        c.projected = c.allocate && mode != "MergedA";
        c.positionRate = mode == "Pull" || mode == "PullBrake" ? .75 : .5;
        c.speedLead = mode == "Brake" || mode == "PullBrake" ? 1.2 : 1.;
        c.yawGain = mode == "Heading" ? .8 : .6;
        c.yawRate = mode.compare(0, 6, "Merged") == 0 ? .25 : 1.;
    } else if (mode == "CombinedA" || mode == "DampedHold" || mode == "HoldAlloc" || mode == "HoldCapture") {
        c.origin = true;
        c.speedLead = mode == "CombinedA" ? .35 : 1.;
        c.positionRate = mode == "CombinedA" ? 0. : .5;
        c.brakeYaw = mode == "CombinedA";
        c.yawGain = .6;
        c.yawRate = .25;
        c.captureYaw = mode == "HoldCapture";
        c.allocate = c.brakeYaw || mode == "HoldAlloc";
    } else
        throw std::invalid_argument("Unknown offline variant");
    return c;
}

struct History {
    bool motion{}, turning{}, yawCaptured{}, locked{}, moving{}, started{};
    double heading{}, at{};
    unsigned quiet{};
};

Input input(const Frame& f) {
    Input a{};
    std::copy_n(f.begin(), 14, a.x.begin());
    std::copy_n(f.begin() + 14, 14, a.target.begin());
    std::copy_n(f.begin() + 28, 2, a.length.begin());
    std::copy_n(f.begin() + 30, 2, a.support.begin());
    a.yawLimit = f[32];
    a.guardActive = true;
    a.speed = a.target[1];
    a.yawRate = a.target[3];
    a.lengthCommand = f[47];
    std::copy_n(f.begin() + 35, 4, a.forceMap.begin());
    std::copy_n(f.begin() + 39, 4, a.torqueMap.begin());
    std::copy_n(f.begin() + 43, 4, a.spring.begin()); // 归档中给的是两项补偿之和。
    return a;
}

void reference(Input& a, const Frame& f, History& s, const TestMode& c) {
    if (c.historical)
        return;
    a.target[0] = 0.;
    const bool turn = a.yawRate != 0., idle = !turn && a.speed == 0.;
    if (c.staged) {
        if (!s.started) {
            s.heading = a.x[2];
            s.started = true;
            a.x[0] = 0.;
        }
        if (!idle) {
            s.motion = true;
            s.locked = false;
            s.at = f[33];
            a.x[0] = 0.;
        } else if (s.motion) {
            if (!s.locked) {
                s.at = f[33];
                s.locked = std::abs(a.x[1]) < .15 && std::max(std::abs(a.x[4]),std::abs(a.x[6])) <= .15;
            }
            a.x[0] = f[33] - s.at;
            a.target[1] = -c.positionRate * a.x[0] - 2. * c.speedLead * .15 * std::atan(a.x[1] / .15);
        }
        if (turn || s.turning || (s.moving && a.speed == 0.)) {
            const double change = a.x[2] - s.heading;
            s.heading += std::atan2(std::sin(change),std::cos(change));
            s.yawCaptured = !turn;
        }
        s.turning = turn;
        s.moving = a.speed != 0.;
        a.target[2] = s.heading;
        if (s.yawCaptured) {
            const double change = a.x[2] - s.heading;
            a.target[3] = -c.yawGain * std::atan2(std::sin(change),std::cos(change)) - c.yawRate * a.x[3];
        }
        return;
    }
    if (!idle) {
        s.motion = true;
        s.locked = false;
        if (c.captureYaw)
            s.yawCaptured = false;
    }
    const bool apply = s.motion && idle;
    if (c.origin && s.motion) {
        if (apply && !s.locked && std::abs(a.x[1]) < .15 &&
            std::max(std::abs(a.x[4]), std::abs(a.x[6])) <= .15) {
            s.locked = true;
            s.at = f[33];
        }
        a.x[0] = s.locked ? f[33] - s.at : 0.;
        if (apply)
            a.target[1] = -c.positionRate * a.x[0] - c.speedLead * .15 * std::tanh(a.x[1] / .15);
    }
    if (c.captureYaw && apply) {
        if (!s.yawCaptured) {
            s.heading = a.x[2];
            s.yawCaptured = true;
        }
        a.target[2] = s.heading;
    } else if (turn) {
        s.turning = true;
        s.yawCaptured = false;
        s.quiet = 0;
    } else if (c.brakeYaw && s.turning) {
        s.quiet = std::abs(a.x[3]) <= .10 ? s.quiet + 1 : 0;
        a.target[2] = a.x[2];
        if (s.quiet >= 30) {
            s.heading = a.x[2];
            s.yawCaptured = true;
            s.turning = false;
        }
    } else if (c.brakeYaw && s.yawCaptured)
        a.target[2] = s.heading;
    if (apply) {
        const double delta = a.x[2] - a.target[2];
        const double error = std::atan2(std::sin(delta), std::cos(delta));
        a.target[3] = -c.yawGain * error - c.yawRate * a.x[3];
    }
}

struct Interval {
    double lo, hi;
    void add(double a, double b) {
        if (a > 0)
            hi = std::min(hi, b / a);
        else if (a < 0)
            lo = std::max(lo, b / a);
        else if (b < 0)
            throw std::runtime_error("Infeasible constant constraint");
    }
    double nearest(double value) const {
        if (hi + 1e-8 < lo)
            throw std::runtime_error("Infeasible physical limits");
        return std::max(lo, std::min(value, hi));
    }
};

void project(const Input& x, unsigned side, double& f, double& b) {
    std::array<double, 6> a{}, v{}, d{};
    for (unsigned j = 0; j < 2; ++j) {
        const unsigned k = 2 * side + j;
        const double comp = x.spring[k] + x.gravity[k];
        a[j] = x.forceMap[k]; a[j + 2] = -a[j];
        v[j] = -x.torqueMap[k]; v[j + 2] = -v[j];
        d[j] = hipLimit - comp; d[j + 2] = hipLimit + comp;
    }
    v[4] = 1.; v[5] = -1.; d[4] = d[5] = hipLimit;
    Interval force{-std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
    for (unsigned i = 0; i < 6; ++i) {
        if (v[i] == 0.)
            force.add(a[i], d[i]);
        if (v[i] > 0.)
            for (unsigned j = 0; j < 6; ++j)
                if (v[j] < 0.)
                    force.add(a[j] * v[i] - a[i] * v[j], d[j] * v[i] - d[i] * v[j]);
    }
    f = force.nearest(f);
    Interval swing{-hipLimit, hipLimit};
    for (unsigned j = 0; j < 4; ++j)
        if (v[j] != 0)
            swing.add(v[j], d[j] - a[j] * f);
    b = swing.nearest(b);
}

Ref evaluate(Shadow& controller, const Frame& f, History& s, const TestMode& c) {
    auto a = input(f);
    reference(a, f, s, c);
    const auto y = controller.step(a);
    if (y.phase == Phase::Invalid)
        throw std::runtime_error("Invalid J1 prediction");
    Ref result{};
    std::copy(y.raw.begin(), y.raw.end(), result.begin());
    Wrench z{y.wheels[0], y.wheels[1], -y.swing[0], -y.swing[1], y.axial[0], y.axial[1]};
    if (c.projected && y.wheelLimited) {
        const unsigned strong = std::abs(y.raw[0]) >= std::abs(y.raw[1]) ? 0 : 1;
        const unsigned weak = 1 - strong;
        const double ratio = std::abs(y.raw[strong]) / wheelLimit;
        const double factor = y.raw[weak] * y.raw[strong] > 0 ? ratio : 1. / ratio;
        z[strong] = std::copysign(wheelLimit,y.raw[strong]);
        z[weak] = std::clamp(y.raw[weak]*factor,-wheelLimit,wheelLimit);
    } else if (c.allocate && y.wheelLimited) {
        const double mean = std::clamp((y.raw[0] + y.raw[1]) * .5, -wheelLimit, wheelLimit);
        const double available = wheelLimit - std::abs(mean);
        const double delta = std::clamp((y.raw[0] - y.raw[1]) * .5, -available, available);
        z[0] = mean + delta; z[1] = mean - delta;
    }
    const auto hip = [&](unsigned j) {
        return a.forceMap[j] * z[4 + j / 2] - a.torqueMap[j] * z[2 + j / 2] + a.spring[j] + a.gravity[j];
    };
    bool collision = false;
    for (unsigned i = 0; i < 2; ++i) {
        if (std::max(std::abs(hip(2*i)),std::abs(hip(2*i+1))) > hipLimit) {
            collision = true;
            if (c.allocate)
                project(a, i, z[4+i], z[2+i]);
        }
    }
    std::copy(z.begin(), z.end(), result.begin()+6);
    for (unsigned i = 0; i < 4; ++i) {
        if (c.allocate && std::abs(hip(i)) > hipLimit + 1e-8)
            throw std::runtime_error("Hip beyond physical bound");
        result[12+i] = std::clamp(hip(i),-hipLimit,hipLimit);
    }
    result[16] = s.locked; result[17] = s.yawCaptured;
    result[18] = y.positionError; result[19] = y.velocityError;
    double err = a.x[2] - a.target[2];
    err = std::atan2(std::sin(err), std::cos(err));
    // 仅离线核对：用两个单位误差独立求该工作点的航向/转速增益比。
    // J1 是无历史的单页反馈，测试用副本不推动主求值器状态。
    auto audit = controller;
    auto probe = a;
    probe.guardActive = false;
    probe.x[2] = probe.x[3] = 0.;
    probe.target = probe.x;
    probe.target[2] = 1.;
    const auto kr = audit.step(probe);
    probe.target[2] = 0.;
    probe.target[3] = 1.;
    const auto kw = audit.step(probe);
    const double ratio = (kr.raw[0] - kr.raw[1]) / (kw.raw[0] - kw.raw[1]);
    const double scale = std::min(1., a.yawLimit / std::max(std::numeric_limits<double>::epsilon(),
                                                        std::abs(a.target[3] - ratio * err)));
    result[20] = scale * err;
    result[21] = a.x[3] - scale * a.target[3];
    result[23] = y.wheelLimited; result[24] = y.hipLimited;
    result[25] = y.floor; result[26] = c.allocate && collision;
    return result;
}
} // namespace

int main(int argc, char** argv) {
    try {
        if (argc != 5)
            throw std::invalid_argument("usage: lqr14_j2_offline joint14.bin j1-frames.dat mode ref_mode.dat");
        std::ifstream model(argv[1],std::ios::binary), src(argv[2],std::ios::binary), expected(argv[4],std::ios::binary);
        Bank bank(model);
        if (!bank.joint() || bank.id()!=0xdb35614cu || !src || !expected)
            throw std::runtime_error("Wrong offline fixture");
        Shadow controller(bank);
        const auto mode = options(argv[3]);
        std::size_t n=0, segments=0, projected=0;
        double last=-1., worst=0., rawDiff=0.;
        History s{};
        Frame f{};
        Ref r{};
        while (src.read(reinterpret_cast<char*>(f.data()),sizeof(f))) {
            if (!expected.read(reinterpret_cast<char*>(r.data()),sizeof(r)))
                throw std::runtime_error("Truncated reference");
            if (n==0 || f[61]!=last+1) {
                s={}; controller.reset(); ++segments;
            }
            last=f[61];
            const auto y=evaluate(controller,f,s,mode);
            for (unsigned j=0;j<r.size();++j) {
                const double err=std::abs(y[j]-r[j]);
                if (!std::isfinite(err) || err>1e-8) {
                    std::cerr<<"frame="<<n<<" field="<<j<<" expected="<<r[j]<<" got="<<y[j]<<'\n';
                    throw std::runtime_error("C++/MATLAB mismatch");
                }
                worst=std::max(worst,err);
            }
            if (mode.historical)
                for(unsigned j=0;j<6;++j)
                    rawDiff=std::max(rawDiff,std::abs(y[j]-f[48+j]));
            projected+=y[26]!=0; ++n;
        }
        if (!src.eof() || src.gcount()!=0 || expected.peek()!=std::char_traits<char>::eof() || n==0 || rawDiff>1e-4)
            throw std::runtime_error("Bad length or mismatch vs original recording");
        std::cout<<argv[3]<<" ticks="<<n<<" segments="<<segments<<" max_error="<<worst
                 <<" J1_reconstruction="<<rawDiff<<" hip_projections="<<projected<<'\n';
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
