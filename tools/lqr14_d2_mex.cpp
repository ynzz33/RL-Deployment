// MATLAB 离线桥。正式驻车状态、联合反馈、两工作点动力学及分配器都执行本地 C++。
#include "control/lqr/lqr14_d2.hpp"
#include "control/lqr/lqr14_normal.hpp"
#ifdef _WIN32
#include "matrix.h"
extern "C" __declspec(dllexport) void mexFunction(int, mxArray*[], int, const mxArray*[]);
#endif
#include "mex.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
using namespace direct::control::lqr14;

struct Feedback {
    Bank bank;
    Shadow shadow;
    Parking parking;
    double anchor = 0.;
    bool fresh = true;
    explicit Feedback(std::istream& data) : bank(data), shadow(bank.requireJoint()) {}
};
std::unique_ptr<Feedback> controller;

void matrix(const mxArray* a, size_t n) {
    if (!mxIsDouble(a) || mxIsComplex(a) || mxIsSparse(a) || mxGetM(a) != n)
        throw std::invalid_argument("Unexpected D2 matrix");
}

const double* torqueLimits(const mxArray* limits) {
    matrix(limits, 2);
    const auto w = mxGetPr(limits);
    if (mxGetN(limits) != 1 || !std::isfinite(w[0]) || w[0] <= 0. || w[1] != 40.)
        throw std::invalid_argument("Expected physical torque limits");
    return w;
}

// [x14, ref14, L2, support2, yawLimit, force4, torque4, spring4, gravity4]，首拍须 reset。
void feedback(const mxArray* source, const double* limits, mxArray*& dest) {
    if (!controller)
        throw std::runtime_error("Load the joint bank first");
    auto& c = *controller;
    matrix(source, 49);
    const auto n = mxGetN(source);
    dest = mxCreateDoubleMatrix(17, n, mxREAL);
    for (size_t k = 0; k < n; ++k) {
        auto* v = mxGetPr(source) + 49 * k;
        Input in;
        std::copy_n(v, 14, in.x.begin());
        std::copy_n(v + 14, 14, in.target.begin());
        std::copy_n(v + 28, 2, in.length.begin());
        std::copy_n(v + 30, 2, in.support.begin());
        in.guardActive = true;
        in.yawLimit = v[32];
        in.lengthCommand = in.length[0];
        in.speed = in.target[1];
        in.yawRate = in.target[3];
        std::copy_n(v + 33, 4, in.forceMap.begin());
        std::copy_n(v + 37, 4, in.torqueMap.begin());
        std::copy_n(v + 41, 4, in.spring.begin());
        std::copy_n(v + 45, 4, in.gravity.begin());
        if (c.fresh || in.yawRate != 0.)
            c.anchor = in.x[2];
        c.fresh = false;
        in.target[2] = c.anchor;
        c.parking.prepare(in);
        auto y = c.shadow.step(in);
        if (y.phase == Phase::Invalid)
            throw std::runtime_error("Invalid joint feedback");
        if (in.yawCaptured)
            c.anchor = static_cast<float>(in.yawAnchor);
        const auto status = limits ? allocateD2(in, limits[0], limits[1], y) : D2Result{};
        auto* out = mxGetPr(dest) + k * 17;
        std::copy(y.raw.begin(), y.raw.end(), out);
        std::copy(y.hips.begin(), y.hips.end(), out + 6);
        out[10] = double(y.phase);
        out[11] = in.yawCaptured;
        out[12] = y.wheels[0];
        out[13] = y.wheels[1];
        out[14] = y.wheelLimited;
        out[15] = y.hipLimited;
        out[16] = double(status.status);
    }
}

// [x14, L2, force4, torque4, spring4, gravity4, u6]。记录的原始请求独立逐列，不跨缺口推进历史。
void allocate(const mxArray* data, const double* w, mxArray*& dest, mxArray** responses) {
    matrix(data, 38);
    const auto n = mxGetN(data);
    dest = mxCreateDoubleMatrix(14, n, mxREAL);
    if (responses)
        *responses = mxCreateDoubleMatrix(84, n, mxREAL);
    for (size_t k = 0; k < n; ++k) {
        const auto* row = mxGetPr(data) + k * 38;
        const auto* v = row + 32;
        Prediction y;
        Input in;
        std::copy_n(row, 14, in.x.begin());
        std::copy_n(row + 14, 2, in.length.begin());
        std::copy_n(row + 16, 4, in.forceMap.begin());
        std::copy_n(row + 20, 4, in.torqueMap.begin());
        std::copy_n(row + 24, 4, in.spring.begin());
        std::copy_n(row + 28, 4, in.gravity.begin());
        std::copy_n(v, 6, y.raw.begin());
        for (unsigned i = 0; i < 2; ++i) {
            y.wheels[i] = std::clamp(v[i], -w[0], w[0]);
            y.swing[i] = -std::clamp(v[i + 2], -w[1], w[1]);
            y.axial[i] = v[i + 4];
            y.wheelLimited |= v[i] != y.wheels[i];
            y.hipLimited |= v[i + 2] != -y.swing[i];
        }
        for (unsigned i = 0; i < 4; ++i) {
            const double t = in.forceMap[i] * y.axial[i / 2] + in.torqueMap[i] * y.swing[i / 2]
                             + in.spring[i] + in.gravity[i];
            y.hips[i] = std::clamp(t, -w[1], w[1]);
            y.hipLimited |= y.hips[i] != t;
        }
        const auto start = std::chrono::steady_clock::now();
        const auto r = allocateD2(in, w[0], w[1], y);
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now() - start).count();
        auto* out = mxGetPr(dest) + k * 14;
        for (unsigned i = 0; i < 2; ++i) {
            out[i] = y.wheels[i];
            out[i + 2] = -y.swing[i];
            out[i + 4] = y.axial[i];
        }
        std::copy(y.hips.begin(), y.hips.end(), out + 6);
        out[10] = double(r.status);
        out[11] = r.iterations;
        out[12] = r.cost;
        out[13] = double(ns);
        if (responses) {
            D2Response measured{}, geometry{};
            if (!d2Responses(in, measured, geometry))
                throw std::runtime_error("Invalid model response");
            auto* target = mxGetPr(*responses) + k * 84;
            for (unsigned i = 0; i < 7; ++i)
                for (unsigned j = 0; j < 6; ++j) {
                    target[7 * j + i] = measured[i][j];
                    target[42 + 7 * j + i] = geometry[i][j];
                }
        }
    }
}
} // namespace

extern "C" void mexFunction(int nlhs, mxArray* plhs[], int nrhs, const mxArray* prhs[]) {
    try {
        char mode[16]{};
        if (!nrhs || !mxIsChar(prhs[0]) || mxGetString(prhs[0], mode, sizeof(mode)))
            throw std::invalid_argument("D2 command expected");
        const std::string op(mode);
        if (op == "init" && nrhs == 2 && nlhs == 0 && mxIsUint8(prhs[1]) && !mxIsSparse(prhs[1])) {
            std::istringstream data(std::string(static_cast<const char*>(mxGetData(prhs[1])),
                                                mxGetNumberOfElements(prhs[1])));
            controller = std::make_unique<Feedback>(data);
        } else if (op == "reset" && nrhs == 1 && nlhs == 0 && controller) {
            controller->parking.reset();
            controller->shadow.reset();
            controller->fresh = true;
        } else if (op == "feedback" && (nrhs == 2 || nrhs == 3) && nlhs == 1) {
            feedback(prhs[1], nrhs == 3 ? torqueLimits(prhs[2]) : nullptr, plhs[0]);
        } else if (op == "allocate" && nrhs == 3 && (nlhs == 1 || nlhs == 2)) {
            allocate(prhs[1], torqueLimits(prhs[2]), plhs[0], nlhs == 2 ? &plhs[1] : nullptr);
        } else {
            throw std::invalid_argument("Bad D2 command or argument count");
        }
    } catch (const std::exception& e) {
        mexErrMsgIdAndTxt("wbr14:d2", "%s", e.what());
    }
}
