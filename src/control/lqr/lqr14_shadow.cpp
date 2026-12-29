#include "lqr14_shadow.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <istream>
#include <fstream>
#include <filesystem>
#include <limits>
#include <stdexcept>

namespace direct::control::lqr14 {
namespace {
// WL14R301，小端。参数、3 项驻车参考、17 项静力、行驶 K、制动 K。
// 每页顺序为 [输出、状态、左长、右长、左摆、右摆]，最左下标变化最快。
enum Parameter : unsigned {
    Dt,
    WheelLimit,
    HipLimit,
    Support,
    Common,
    Differential,
    Window,
    Brake,
    Lag,
    Taper,
    HoldPosition,
    Integral,
    Correction,
    Capture,
    LockSpeed,
    LockWait,
    HoldSpeed,
    Cap,
    SpeedGain,
    Swing,
    Look,
    Pitch,
    Blend,
    Torque,
    Rise,
    Park,
    Force = Park + 3,
    Table = Force + 17
};

constexpr unsigned page = 9 * 9 * 9 * 9 * 84;
static_assert(Table == 45 && sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);

template <class Values> bool finite(const Values& values) noexcept {
    return std::all_of(values.begin(), values.end(), [](double x) {
        return std::isfinite(x);
    });
}

double unit(double x) noexcept {
    return std::clamp(x, 0., 1.);
}

double clip(double x, double limit) noexcept {
    return std::clamp(x, -limit, limit);
}

// 仅在启动时验证 MATLAB 导出的表，CRC32 用于发现文件损坏。
uint32_t checksum(const std::vector<double>& data) {
    uint32_t crc = 0xffffffffu;
    const auto* bytes = reinterpret_cast<const unsigned char*>(data.data());
    for (std::size_t i = 0; i < data.size() * sizeof(double); ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
    }
    return ~crc;
}

double parkingReference(const double* p, double h) noexcept {
    const double a = std::clamp((h - .19) / .05, -.4, 2.2);
    const unsigned j = a >= 1. ? 1 : 0;
    return p[Park + j] + (a - j) * (p[Park + j + 1] - p[Park + j]);
}
} // namespace

Bank::Bank(std::istream& file) {
    char magic[8]{};
    uint32_t count = 0;
    file.read(magic, 8);
    file.read(reinterpret_cast<char*>(&count), sizeof(count));
    file.read(reinterpret_cast<char*>(&id_), sizeof(id_));
    joint_ = std::memcmp(magic, "WL14J101", 8) == 0;
    const bool r3 = std::memcmp(magic, "WL14R301", 8) == 0;
    if (!file || !(joint_ || r3) || count != (joint_ ? 3 + page : Table + 2 * page))
        throw std::runtime_error("LQR14: invalid header or byte order");
    data_.resize(count);
    file.read(reinterpret_cast<char*>(data_.data()), count * sizeof(double));
    if (!file || file.peek() != std::char_traits<char>::eof() || checksum(data_) != id_ || !finite(data_))
        throw std::runtime_error("LQR14 shadow: invalid payload or checksum");
    const auto& p = data_;
    if (joint_) {
        if (p[Dt] != .001 || p[WheelLimit] <= 0 || p[HipLimit] <= 0)
            throw std::runtime_error("LQR14: invalid J1 header parameters");
        return;
    }
    if (p[Dt] != .001 || p[WheelLimit] <= 0 || p[HipLimit] <= 0 || p[Brake] <= 0 || p[Window] <= 0 ||
        p[Lag] < 0 || p[Taper] <= 0 || p[Correction] < 0 || p[Cap] < 0 || p[Swing] <= 0 || p[Pitch] <= 0 ||
        p[LockSpeed] < 0 || p[Capture] < p[LockSpeed] || p[LockWait] < 0 || p[Blend] != unit(p[Blend]) ||
        p[Torque] != unit(p[Torque]) || p[Support] != unit(p[Support]))
        throw std::runtime_error("LQR14 shadow: invalid R3 parameters");
}

const Bank& Bank::requireJoint() const {
    if (!joint_ || id_ != 0x4e4c78f6u)
        throw std::invalid_argument("Expected NORMAL C22 4E4C78F6");
    return *this;
}

const Bank& Bank::requireJ1() const {
    if (!joint_ || id_ != 0xdb35614cu)
        throw std::invalid_argument("Expected joint14-J1 DB35614C");
    return *this;
}

double Bank::wheelLimit() const noexcept {
    return data_[WheelLimit];
}

double Bank::hipLimit() const noexcept {
    return data_[HipLimit];
}

const Bank& Bank::installed() {
    static const Bank table = [] {
#ifdef DIRECT_JOINT14_BANK_PATH
        std::ifstream file(std::filesystem::u8path(DIRECT_JOINT14_BANK_PATH), std::ios::binary);
#else
        std::ifstream file("out/lqr14/joint/joint14.bin", std::ios::binary);
#endif
        if (!file)
            throw std::runtime_error("Cannot open joint14.bin");
        return Bank(file);
    }();
    return table.requireJoint();
}

const Bank& Bank::installedAir() {
    static const Bank table = [] {
#ifdef DIRECT_JOINT14_BANK_PATH
        const auto folder = std::filesystem::u8path(DIRECT_JOINT14_BANK_PATH).parent_path();
#else
        const std::filesystem::path folder("out/lqr14/joint");
#endif
        std::ifstream file(folder / "joint_0.7_3_0.01_0.4.bin", std::ios::binary);
        if (!file)
            throw std::runtime_error("Cannot open AIR J1 bank");
        return Bank(file);
    }();
    return table.requireJ1();
}

bool Bank::airSwing(const Input& in, double limit, float tp[2]) const noexcept {
    if (!finite(in.x) || !finite(in.target) || !finite(in.length) || !std::isfinite(limit) || limit < 0)
        return false;
    Gain k;
    lookup(in, 0., k);
    // 仍只使用腿角及角速度，虚拟摆矩 Tp 与联合表的 TB 反号。
    for (unsigned side = 0; side < 2; ++side) {
        double value = 0;
        for (unsigned j = 4; j < 8; ++j) {
            double error = in.x[j] - in.target[j];
            if (j % 2 == 0)
                error = std::remainder(error, 2. * std::acos(-1.));
            value += k[6 * j + 2 + side] * error;
        }
        if (!std::isfinite(value))
            return false;
        tp[side] = static_cast<float>(clip(value, std::min(limit, data_[HipLimit])));
    }
    return true;
}

double Bank::staticForce(double height) const noexcept {
    const double z = std::clamp((height - .15) * 100., 0., 16.);
    const unsigned j = std::min(15u, static_cast<unsigned>(z));
    return data_[Force + j] + (data_[Force + j + 1] - data_[Force + j]) * (z - j);
}

void Bank::lookup(const Input& in, double brakeWeight, Gain& gain) const noexcept {
    const double axes[] = {
        (in.length[0] - .15) / .02, (in.length[1] - .15) / .02, (in.x[4] + .4) / .1, (in.x[6] + .4) / .1};
    // 仅钳位查表坐标。几何量、力映射和实际高度仍来自原测量。
    unsigned index[16]{};
    double weight[16]{1.};
    unsigned stride = 1;
    for (unsigned axis = 0; axis < 4; ++axis) {
        const double value = std::clamp(axes[axis], 0., 8.);
        const unsigned cell = std::min(7u, static_cast<unsigned>(value));
        const double part = value - cell;
        for (unsigned i = 0; i < (1u << axis); ++i) {
            const unsigned opposite = i + (1u << axis);
            index[i] += cell * stride;
            index[opposite] = index[i] + stride;
            weight[opposite] = weight[i] * part;
            weight[i] *= 1. - part;
        }
        stride *= 9;
    }
    gain.fill(0.);
    for (unsigned i = 0; i < 16; ++i) {
        if (weight[i] == 0)
            continue;
        const auto* a = data_.data() + (joint_ ? 3u : static_cast<unsigned>(Table)) + 84 * index[i];
        if (joint_ || brakeWeight == 0 || brakeWeight == 1) {
            const auto* values = joint_ || brakeWeight == 0 ? a : a + page;
            for (unsigned k = 0; k < 84; ++k)
                gain[k] += weight[i] * values[k];
        } else {
            const auto* b = a + page;
            for (unsigned k = 0; k < 84; ++k)
                gain[k] += weight[i] * (a[k] + brakeWeight * (b[k] - a[k]));
        }
    }
    if (joint_)
        return; // J1 直接使用联合求解的整张 K，不进行交叉块缩放。
    // 仅 R3 回放应用运动状态到轴力的共模、差模倍率。
    for (unsigned k = 4; k < 60; k += 6) {
        const double common = .5 * data_[Common] * (gain[k] + gain[k + 1]);
        const double diff = .5 * data_[Differential] * (gain[k] - gain[k + 1]);
        gain[k] = common + diff;
        gain[k + 1] = common - diff;
    }
}

void Shadow::reset() noexcept {
    history_ = {};
}

Prediction Shadow::step(const Input& in) noexcept {
    const auto invalid = [this]() {
        reset();
        return Prediction{};
    };
    if (!finite(in.x) || !finite(in.length) || !finite(in.reference) || !finite(in.rate) ||
        !finite(in.forceMap) || !finite(in.torqueMap) || !finite(in.spring) || !finite(in.gravity) ||
        !std::isfinite(in.speed) || !std::isfinite(in.yawRate) || !std::isfinite(in.lengthCommand) ||
        in.length[0] <= 0 || in.length[1] <= 0)
        return invalid();

    Prediction y;
    const double* p = bank_.data_.data();
    auto& s = history_;
    const auto& x = in.x;
    const double v = x[1], speed = std::abs(v);
    const double height = .5 * (in.reference[0] + in.reference[1]);
    auto error = x;
    if (bank_.joint()) {
        // 同一工作点的完整联合反馈 u = [0,0,0,0,F0L,F0R] - K14 * (x - xref)。
        // 转向预算仍按原车公式，增益比取自本次联合解。零速不切换增益表。
        Bank::Gain K;
        bank_.lookup(in, 0., K);
        y.outsideGrid = in.length[0] < .15 || in.length[1] < .15 || in.length[0] > .31 || in.length[1] > .31 ||
                        std::abs(x[4]) > .4 || std::abs(x[6]) > .4;
        for (unsigned j = 0; j < 14; ++j)
            error[j] -= in.target[j];
        error[1] = error[1] * in.velocityWeight + in.stopDamping + in.stopBias;
        // 车速突变时斜坡可能暂时落后，零参考补偿也计入窗口。只限制实际参与 -K e 的列。
        if (in.velocityErrorLimit > 0.)
            error[1] = std::clamp(error[1], -in.velocityErrorLimit, in.velocityErrorLimit);
        error[2] = std::atan2(std::sin(error[2]), std::cos(error[2]));
        const double rateReference = in.target[3] + in.yawReturnRate;
        if (in.guardActive) {
            const double ratio = (K[12] - K[13]) / (K[18] - K[19]);
            const double wanted = rateReference - ratio * error[2];
            if (!std::isfinite(wanted) || !std::isfinite(in.yawLimit))
                return invalid();
            const double demand = std::max(std::numeric_limits<double>::epsilon(), std::abs(wanted));
            y.yawScale = std::min(1., in.yawLimit / demand);
            error[2] *= y.yawScale;
        }
        // 预算只缩放参考，不削弱实测转速阻尼。停车修正不写入驾驶指令。
        error[3] = x[3] * in.yawRateWeight - rateReference * y.yawScale;
        y.yawError = error[2];
        y.yawRateError = error[3];
        y.phase = in.speed != 0 ? Phase::Drive : in.phase;
        y.positionError = error[0];
        y.velocityError = error[1];
        y.relative = x[0];
        y.raw[4] = in.support[0];
        y.raw[5] = in.support[1];
        for (unsigned j = 0; j < 14; ++j)
            for (unsigned i = 0; i < 6; ++i)
                y.raw[i] -= K[6 * j + i] * error[j];
        if (!finite(y.raw) || !std::isfinite(in.parkShare) || !std::isfinite(in.relativeWheelSpeed))
            return invalid();
        if (y.phase == Phase::Hold && in.parkShare > 0.) {
            // 只修正两轮共同分量，保留转向差。原请求已触限时交给原 D2，不追加冲突。
            constexpr double rateReduction = .20, wheelDamping = 1., maxCorrection = .30;
            const double legRate = -.5 * ((K[30] + K[31]) * error[5] + (K[42] + K[43]) * error[7]);
            const double change = -rateReduction * legRate - wheelDamping * in.relativeWheelSpeed;
            const double lo = -bank_.wheelLimit() - std::min(y.raw[0], y.raw[1]);
            const double hi = bank_.wheelLimit() - std::max(y.raw[0], y.raw[1]);
            if (lo <= 0. && hi >= 0.) {
                y.parkWheel = std::clamp(in.parkShare * std::clamp(change, -maxCorrection, maxCorrection), lo, hi);
                y.raw[0] += y.parkWheel;
                y.raw[1] += y.parkWheel;
            }
        }
        return finish(in, y);
    }
    if (!s.started || in.yawRate != 0)
        s.yaw = x[2];
    y.outsideGrid = in.length[0] < .15 || in.length[1] < .15 || in.length[0] > .31 || in.length[1] > .31 ||
                    std::abs(x[4]) > .4 || std::abs(x[6]) > .4;
    if (in.speed == 0 && !s.locked)
        y.blend = unit((speed - p[Capture]) / .30);
    Bank::Gain gain;
    bank_.lookup(in, y.blend, gain);

    // 局部朝向保持与偏航预算。
    const double h = std::max({in.length[0], in.length[1], in.lengthCommand}) + .07113;
    const double limit = std::min(5., 9.81 * .42551 * .7 / (2. * h * std::max(speed, .05)));
    s.yawLimit = s.started ? std::min(limit, s.yawLimit + 3. * p[Dt]) : limit;
    s.started = true;
    const double rateDiff = gain[18] - gain[19];
    if (rateDiff == 0)
        return invalid();
    const double ratio = (gain[12] - gain[13]) / rateDiff;
    const double yawError = std::atan2(std::sin(x[2] - s.yaw), std::cos(x[2] - s.yaw));
    const double wanted = in.yawRate - ratio * yawError;
    if (!std::isfinite(wanted))
        return invalid();
    const double scale = std::min(1., s.yawLimit / std::max(2.220446049250313e-16, std::abs(wanted)));
    error[2] = scale * yawError;
    error[3] -= scale * in.yawRate;
    const double left = .5 * std::clamp(in.length[0], .15, .31) - .1045;
    const double right = .627 * std::clamp(in.length[1], .15, .31) - .1208;
    error[4] -= left;
    error[6] -= right;
    const double projection = .5 * (std::cos(left) + std::cos(right));
    const double heightGoal = height * projection;
    error[12] -= heightGoal;
    error[13] -= .5 * (in.rate[0] + in.rate[1]) * projection;

    if (in.speed != 0) {
        y.phase = Phase::Drive;
        s.age = s.ready = s.relative = s.integral = 0;
        s.locked = false;
        const double gap = in.speed - v;
        const int direction = (gap > 0) - (gap < 0);
        const double bound = p[Window] + (p[Brake] - p[Window]) * unit(-direction * v / p[Brake]);
        const bool near = std::abs(gap) <= bound;
        const double plan = clip(near ? in.speed : v + clip(gap, bound), 3.);
        error[0] = s.drive;
        error[1] = v - plan;
        if (near) {
            const double z = gap / p[Taper];
            s.drive = clip(s.drive + p[Dt] * error[1] / (1 + z * z), p[Lag]);
        }
    } else {
        s.drive = 0;
        if (!s.locked) {
            if (speed <= p[Capture] && std::max(std::abs(x[4]), std::abs(x[6])) <= .15) {
                if (speed <= p[LockSpeed] || s.ready >= p[LockWait])
                    s.locked = true;
                s.ready += p[Dt];
            } else {
                s.ready = 0;
            }
        }
        error[0] = -parkingReference(p, height);
        if (s.locked) {
            y.phase = Phase::Hold;
            error[0] += p[HoldPosition] * s.relative + s.integral;
            error[1] = p[HoldSpeed] * v;
            s.integral = clip(s.integral + p[Dt] * p[Integral] * s.relative, p[Correction]);
            s.relative += p[Dt] * v;
        } else {
            y.phase = Phase::Brake;
            const double leg = std::max(std::abs(x[4] + p[Look] * x[5]), std::abs(x[6] + p[Look] * x[7]));
            const double pitch = std::abs(x[8] + p[Look] * x[9]);
            const double risk = std::max(leg / p[Swing], pitch / p[Pitch]);
            s.age += p[Dt];
            y.fraction = 1 - p[Blend] * unit((risk - .90) / .10);
            y.speedCap = p[Cap] * y.fraction * unit(s.age / std::max(p[Rise], p[Dt]));
            error[1] = clip(p[SpeedGain] * v, y.speedCap);
            double factor = 1;
            for (unsigned i = 0; i < 2; ++i) {
                const double step = -gain[6 + i] * error[1];
                if (std::abs(step) <= 1e-10)
                    continue;
                double other = 0;
                for (unsigned j = 0; j < 14; ++j)
                    if (j != 1)
                        other -= gain[6 * j + i] * error[j];
                const double available = p[Torque] * p[WheelLimit] - (step > 0 ? other : -other);
                factor = std::min(factor, unit(available / std::abs(step)));
            }
            error[1] *= factor;
            y.fraction *= factor;
        }
    }
    y.relative = s.relative;
    y.integral = s.integral;
    y.positionError = error[0];
    y.velocityError = error[1];
    for (unsigned j = 0; j < 14; ++j)
        for (unsigned i = 0; i < 6; ++i)
            y.raw[i] -= gain[6 * j + i] * error[j];

    // 历史支撑和转弯前馈的标定常数沿用 MATLAB，不能替换为动力学总质量。
    const double trim = 25.544 * 9.81 / 2. - 70. + 62. * unit((heightGoal - .14) / .19);
    const double support = trim + p[Support] * (bank_.staticForce(height) - trim);
    const double turn = .2 * 25.544 * (.5 * (in.length[0] + in.length[1]) + .07113) * v * x[3] / .42551;
    y.raw[4] += support - turn;
    y.raw[5] += support + turn;
    if (!finite(y.raw) || !std::isfinite(s.relative) || !std::isfinite(s.drive))
        return invalid();

    return finish(in, y);
}

Prediction Shadow::finish(const Input& in, Prediction y) noexcept {
    const auto* p = bank_.data_.data();
    // F 不设固定上下界，也不为一腿改变另一腿的请求。沿用 Tp = -TB 和同拍补偿。
    for (unsigned i = 0; i < 2; ++i) {
        y.wheels[i] = clip(y.raw[i], p[WheelLimit]);
        y.wheelLimited |= y.wheels[i] != y.raw[i];
        y.axial[i] = y.raw[4 + i];
        y.swing[i] = -clip(y.raw[2 + i], p[HipLimit]);
        y.hipLimited |= -y.swing[i] != y.raw[2 + i];
    }
    for (unsigned j = 0; j < 4; ++j) {
        const double torque =
            in.forceMap[j] * y.axial[j / 2] + in.torqueMap[j] * y.swing[j / 2] + in.spring[j] + in.gravity[j];
        if (!std::isfinite(torque)) {
            reset();
            return {};
        }
        y.hips[j] = clip(torque, p[HipLimit]);
        y.hipLimited |= y.hips[j] != torque;
    }
    return y;
}
} // namespace direct::control::lqr14
