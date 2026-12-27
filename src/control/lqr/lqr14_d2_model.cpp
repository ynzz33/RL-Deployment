#include "lqr14_d2.hpp"
#include <algorithm>
#include <cmath>

namespace direct::control::lqr14 {
namespace {
#include "lqr14_d2_model.inc"

using Row = std::array<double, 7>;
using Mass = std::array<Row, 7>;

// 对应 wbr14_plant 的 J' diag(m) J，仅需当前位形的动能二次项。
void add(Mass& m, const Row& jacobian, double mass) noexcept {
    for (unsigned i = 0; i < 7; ++i)
        for (unsigned j = 0; j <= i; ++j)
            m[i][j] += mass * jacobian[i] * jacobian[j];
}

struct Leg {
    double d, derivative, inertia;
};

Leg legParameters(double length) noexcept {
    // 质心及惯量曲线在数据域外按端点切线延伸，保留真实几何。
    const double z = std::clamp(length, .15, .31);
    const unsigned k = std::min(15u, static_cast<unsigned>((z - .15) * 100.));
    const double t = z - (.15 + .01 * k);
    const auto slope = [t](const double* p) { return (3. * p[0] * t + 2. * p[1]) * t + p[2]; };
    const auto value = [&](const double* p) {
        return ((p[0] * t + p[1]) * t + p[2]) * t + p[3] + slope(p) * (length - z);
    };
    return {value(coef[2 * k]), slope(coef[2 * k]), value(coef[2 * k + 1])};
}

// 对称正定质量阵一次分解，六个输入列一起求解。只求响应，不反算重力或修改补偿。
bool solveMass(Mass& m, D2Response& g) noexcept {
    for (unsigned i = 0; i < 7; ++i) {
        for (unsigned j = 0; j <= i; ++j) {
            double v = m[i][j];
            for (unsigned k = 0; k < j; ++k)
                v -= m[i][k] * m[j][k];
            if (i == j) {
                if (!(v > 0.) || !std::isfinite(v))
                    return false;
                m[i][j] = std::sqrt(v);
            } else {
                m[i][j] = v / m[j][j];
            }
        }
        for (unsigned j = 0; j < 6; ++j) {
            for (unsigned k = 0; k < i; ++k)
                g[i][j] -= m[i][k] * g[k][j];
            g[i][j] /= m[i][i];
        }
    }
    for (unsigned row = 7; row > 0; --row) {
        const unsigned i = row - 1;
        for (unsigned j = 0; j < 6; ++j) {
            for (unsigned k = i + 1; k < 7; ++k)
                g[i][j] -= m[k][i] * g[k][j];
            g[i][j] /= m[i][i];
            if (!std::isfinite(g[i][j]))
                return false;
        }
    }
    return true;
}

bool response(const Input& in, double phi, double height, D2Response& g) noexcept {
    const double cf = std::cos(phi), sf = std::sin(phi), tf = sf / cf, sec2 = 1. / (cf * cf);
    const double cb = std::cos(in.x[8]), sb = std::sin(in.x[8]);
    Mass m{};
    m[1][1] = yaw;
    m[4][4] = pitch;
    m[5][5] = roll;
    add(m, {1., 0., 0., 0., c * cb, 0., 0.}, mb);
    add(m, {0., 0., 0., 0., c * sb * sf, -height * sec2 - (r + c * cb) * cf, -tf}, mb);
    add(m, {0., 0., 0., 0., -c * sb * cf, -(r + c * cb) * sf, 1.}, mb);
    g = {};
    for (unsigned i = 0; i < 2; ++i) {
        const unsigned k = 2 + i;
        const double side = i ? -b : b;
        const double theta = in.x[4 + 2 * i];
        const double ct = std::cos(theta), st = std::sin(theta);
        const double l = (height / cf + side * tf) / ct;
        if (!std::isfinite(l))
            return false;
        const auto leg = legParameters(l);
        m[k][k] += leg.inertia;
        Row dl{};
        dl[k] = l * st / ct;
        dl[5] = (height * tf / cf + side * sec2) / ct;
        dl[6] = 1. / (ct * cf);

        Row wx{}, wy{}, wz{}, lx{}, ly{}, lz{};
        for (unsigned j = 0; j < 7; ++j) {
            wx[j] = st * dl[j];
            lx[j] = leg.derivative * st * dl[j];
            const double dp = leg.derivative * ct * dl[j] - (j == k ? leg.d * st : 0.);
            ly[j] = sf * dp;
            lz[j] = -cf * dp;
        }
        wx[0] = lx[0] = 1.;
        wx[1] = lx[1] = -side;
        wx[k] = l / ct;
        wy[5] = side * tf / cf - r * cf;
        wz[5] = -r * sf;
        lx[k] += leg.d * ct;
        ly[5] += -height * sec2 - r * cf - side * sf + leg.d * ct * cf;
        ly[6] -= tf;
        lz[5] += -r * sf + side * cf + leg.d * ct * sf;
        lz[6] += 1.;
        add(m, wx, mu);
        add(m, wy, mw);
        add(m, wz, mw);
        add(m, lx, ml);
        add(m, ly, ml);
        add(m, lz, ml);

        // 虚功映射，TB 对本腿与机身俯仰的广义力系数均为 -1。
        for (unsigned j = 0; j < 7; ++j) {
            g[j][i] = wx[j] / r + (j == k ? 1. : 0.);
            g[j][4 + i] = dl[j];
        }
        g[k][2 + i] = g[4][2 + i] = -1.;
    }
    return solveMass(m, g);
}
} // namespace

bool d2Responses(const Input& in, D2Response& measured, D2Response& geometry) noexcept {
    const double left = in.length[0] * std::cos(in.x[4]);
    const double right = in.length[1] * std::cos(in.x[6]);
    const double phi = std::atan2(left - right, 2. * b);
    return response(in, in.x[10], in.x[12], measured) &&
           response(in, phi, .5 * (left + right) * std::cos(phi), geometry);
}

D2Result allocateD2(const Input& in, double wheelLimit, double hipLimit, Prediction& y) noexcept {
    if (!y.wheelLimited && !y.hipLimited)
        return {};
    D2Response measured{}, geometry{};
    if (!d2Responses(in, measured, geometry))
        return {D2Result::Status::Fallback};
    return allocateD2(in, measured, wheelLimit, hipLimit, y, &geometry);
}
} // namespace direct::control::lqr14
