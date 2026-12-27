// 仅本地数学回归。输入为联合表、合成姿态及固定随机序列，不链接 CAN 或电机运行时。
#include "control/lqr/lqr14_d2.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>

namespace {
using namespace direct::control::lqr14;
using Command = std::array<double, 6>;
constexpr double W = 6. * (15.3333333 / 19.2), T = 40.;

void check(bool ok, const char* msg) {
    if (!ok)
        throw std::runtime_error(msg);
}

Input pose() {
    Input in{};
    in.phase = Phase::Hold;
    in.x[12] = .235;
    in.length = {.235, .235};
    in.forceMap = {-.125, .125, -.125, .125};
    in.torqueMap.fill(-.5);
    in.spring = {4., -4., 4., -4.};
    in.target = in.x;
    return in;
}

// 用每侧两条方程恢复实际虚拟输入，避免把独立限矩前的轴力当成实现值。
Command effective(const Input& in, const Prediction& y) {
    Command result{y.wheels[0], y.wheels[1]};
    for (unsigned s = 0; s < 2; ++s) {
        const unsigned j = 2 * s;
        auto tau = [&](unsigned k) { return y.hips[k] - in.spring[k] - in.gravity[k]; };
        result[2 + s] = tau(j) + tau(j + 1);
        result[4 + s] = (tau(j) - tau(j + 1)) / (2 * in.forceMap[j]);
    }
    return result;
}

void compare(const D2Response& map, const Command& u, const Command& base, const Command& d2,
             const Input& in) {
    Command swing = base;
    for (unsigned j = 0; j < 2; ++j) {
        swing[j + 2] = std::clamp(u[j + 2], -T, T);
        swing[j + 4] = u[j + 4];
        for (unsigned k = 2 * j; k < 2 * j + 2; ++k) {
            const double bias = in.spring[k] + in.gravity[k] - in.torqueMap[k] * swing[j + 2];
            const double a = (-T - bias) / in.forceMap[k], b = (T - bias) / in.forceMap[k];
            swing[j + 4] = std::clamp(swing[j + 4], std::min(a, b), std::max(a, b));
        }
    }
    for (unsigned row : {4u, 5u, 6u}) {
        double a = 0., b = 0., h = 0.;
        for (unsigned j = 0; j < 6; ++j) {
            a += map[row][j] * (base[j] - u[j]);
            b += map[row][j] * (d2[j] - u[j]);
            if (row == 6)
                h += map[row][j] * (swing[j] - u[j]);
        }
        check(std::abs(b) <= std::max(std::abs(a), std::abs(h)) + 1e-7, "body task regressed");
    }
}

void symmetry(const Input& in, const Prediction& original, const Prediction& expected) {
    auto swapped = in;
    std::swap(swapped.x[4], swapped.x[6]);
    std::swap(swapped.x[5], swapped.x[7]);
    swapped.x[10] *= -1.;
    std::swap(swapped.length[0], swapped.length[1]);
    auto mirrored = original;
    for (unsigned i = 0; i < 2; ++i) {
        std::swap(swapped.forceMap[i], swapped.forceMap[i + 2]);
        std::swap(swapped.torqueMap[i], swapped.torqueMap[i + 2]);
        std::swap(swapped.spring[i], swapped.spring[i + 2]);
        std::swap(swapped.gravity[i], swapped.gravity[i + 2]);
        std::swap(mirrored.hips[i], mirrored.hips[i + 2]);
    }
    std::swap(mirrored.wheels[0], mirrored.wheels[1]);
    std::swap(mirrored.swing[0], mirrored.swing[1]);
    std::swap(mirrored.axial[0], mirrored.axial[1]);
    for (unsigned i = 0; i < 6; i += 2)
        std::swap(mirrored.raw[i], mirrored.raw[i + 1]);
    check(allocateD2(swapped, W, T, mirrored).status == D2Result::Status::Allocated, "mirror fallback");
    const auto reversed = [](auto& values) {
        for (double& x : values)
            x = -x;
    };
    auto opposite = in;
    auto negative = original;
    reversed(opposite.spring);
    reversed(opposite.gravity);
    reversed(negative.raw);
    reversed(negative.wheels);
    reversed(negative.hips);
    reversed(negative.swing);
    reversed(negative.axial);
    check(allocateD2(opposite, W, T, negative).status == D2Result::Status::Allocated, "sign fallback");
    const auto a = effective(swapped, mirrored), b = effective(opposite, negative), c = effective(in, expected);
    for (unsigned i = 0; i < 6; ++i) {
        check(std::abs(a[i ^ 1] - c[i]) < 1e-6, "side asymmetry");
        check(std::abs(b[i] + c[i]) < 1e-6, "sign asymmetry");
    }
}

void exercise(Shadow& feedback) {
    std::mt19937 gen(20261227);
    const auto sym = [&]() { return 2. * double(gen()) / double(gen.max()) - 1.; };
    unsigned projected = 0, direct = 0, hip = 0, negative = 0, longLeg = 0, maxIterations = 0;
    for (unsigned i = 0; i < 6000; ++i) {
        auto in = pose();
        in.x[1] = 4. * sym();
        in.x[3] = 2. * sym();
        in.x[8] = .3 * sym();
        in.x[10] = .2 * sym();
        in.x[12] = .245 + .08 * sym();
        in.support = {100. + 460. * sym(), 100. + 460. * sym()};
        for (unsigned s = 0; s < 2; ++s) {
            in.x[4 + 2 * s] = .3 * sym();
            in.x[5 + 2 * s] = 6. * sym();
            in.length[s] = .25 + .105 * sym();
            in.forceMap[2 * s] = -.12 + .028 * sym();
            in.forceMap[2 * s + 1] = -in.forceMap[2 * s];
            in.gravity[2 * s] = in.gravity[2 * s + 1] = .4 * sym();
        }
        if (i < 500) {
            in.target = in.x;
            in.support = {-180., 90.};
        }
        const auto original = feedback.step(in);
        check(original.phase == Phase::Hold && !original.floor, "joint feedback invalid");
        auto y = original;
        auto result = allocateD2(in, W, T, y);
        const auto u = effective(in, y);
        check(y.raw == original.raw && y.wheelLimited == original.wheelLimited &&
                  y.hipLimited == original.hipLimited && !y.floor, "request mutated");
        check(std::isfinite(result.cost), "cost not finite");
        for (double t : y.wheels)
            check(std::abs(t) <= W, "wheel limit");
        for (double t : y.hips)
            check(std::abs(t) <= T, "hip limit");
        if (!(original.wheelLimited || original.hipLimited)) {
            ++direct;
            check(result.status == D2Result::Status::Direct && !result.iterations &&
                      y.wheels == original.wheels && y.swing == original.swing &&
                      y.axial == original.axial && y.hips == original.hips, "feasible request changed");
            if (y.axial[0] < -150.)
                ++negative;
            continue;
        }
        ++projected;
        hip += original.hipLimited;
        longLeg += std::max(in.length[0], in.length[1]) > .33;
        if (result.status != D2Result::Status::Allocated) {
            std::cerr << "sample=" << i << " iterations=" << result.iterations << '\n';
            throw std::runtime_error("unexpected fallback");
        }
        maxIterations = std::max(maxIterations, result.iterations);
        for (unsigned j = 0; j < 2; ++j)
            check(std::abs(y.swing[j]) <= T && std::abs(y.swing[j] + u[2 + j]) < 1e-7 &&
                      std::abs(y.axial[j] - u[4 + j]) < 1e-7, "inconsistent VMC output");
        D2Response a{}, b{};
        check(d2Responses(in, a, b), "invalid response");
        auto clip = effective(in, original);
        compare(a, y.raw, clip, u, in);
        compare(b, y.raw, clip, u, in);
        symmetry(in, original, y);
    }
    check(negative >= 500 && direct >= 500 && projected > 1000 && hip > 100 && longLeg > 100,
          "missing D2 boundary coverage");
    std::cout << "D2 direct=" << direct << " projected=" << projected << " hip=" << hip
              << " negative_below_minus150=" << negative << " length_above_033=" << longLeg
              << " max_iterations=" << maxIterations << '\n';
}

void boundary(Shadow& feedback) {
    auto in = pose();
    for (double f : {-288., -287.999999, -150., -10., 0., 150., 351.999999, 352.}) {
        in.support = {f, f};
        auto y = feedback.step(in);
        check(allocateD2(in, W, T, y).status == D2Result::Status::Direct && y.axial == in.support,
              "free axial range or exact boundary");
    }
    in.support = {-288.000001, 352.000001};
    auto y = feedback.step(in);
    check(allocateD2(in, W, T, y).status == D2Result::Status::Allocated &&
              std::abs(y.axial[0] + 288.) < 1e-4 && std::abs(y.axial[1] - 352.) < 1e-4,
          "discontinuous hip boundary");
    // 人为使几何退化，不能用数值异常替换已有的合法电机输出。
    in.forceMap.fill(0.);
    in.spring[0] = 42.;
    y = feedback.step(in);
    auto original = y;
    check(allocateD2(in, W, T, y).status == D2Result::Status::Fallback &&
              y.hips == original.hips && y.axial == original.axial && y.wheels == original.wheels,
          "degenerate map changed baseline");
}
} // namespace

int main(int argc, char** argv) {
    try {
        check(argc == 2, "expected joint14.bin");
        std::ifstream file(argv[1], std::ios::binary);
        const Bank bank(file);
        Shadow feedback(bank.requireJoint());
        boundary(feedback);
        exercise(feedback);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
