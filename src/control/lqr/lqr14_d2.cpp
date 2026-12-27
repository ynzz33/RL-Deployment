#include "lqr14_d2.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace direct::control::lqr14 {
namespace {

using Vec = std::array<double, 6>;
using Matrix = std::array<Vec, 6>;

// 无量纲加速度误差的相对代价。按整行响应定标，避免单位和腿长决定优先级。
// s、yaw、左右腿、pitch、roll、H。只用于分配，绝不改联合反馈 K。
constexpr std::array<double, 7> taskWeight{.25, .125, 1., 1., 4., 4., .5};
constexpr Vec inputWeight{1., 1., 1., 1., .5, .5};
constexpr double tolerance = 1e-11; // 仅用于消元、可行性与乘子检查

double dot(const Vec& a, const Vec& b) noexcept {
    double result = 0.;
    for (unsigned i = 0; i < 6; ++i)
        result += a[i] * b[i];
    return result;
}

// 小规模正定系统，原地分解为下三角。主问题六维，活动约束子问题最多六维。
bool factor(Matrix& a, unsigned n) noexcept {
    for (unsigned i = 0; i < n; ++i) {
        for (unsigned j = 0; j <= i; ++j) {
            double x = a[i][j];
            for (unsigned k = 0; k < j; ++k)
                x -= a[i][k] * a[j][k];
            if (i == j) {
                if (!(x > tolerance) || !std::isfinite(x))
                    return false;
                a[i][j] = std::sqrt(x);
            } else {
                a[i][j] = x / a[j][j];
            }
        }
    }
    return true;
}

// 等式子问题在 H=LL' 的坐标下做 QR，避免两工作点接近时正规方程放大病态。
// q 按向量存储，r[i][j] 对应 R(j,i)。解出乘子和当前活动面的最优点。
bool equality(const Matrix& l, const Matrix& normals, const Vec& x, unsigned n,
              const Vec& u, Vec& target, Vec& lambda) noexcept {
    Matrix q{}, r{};
    Vec alpha{}, correction{}, displacement{};
    // x 已在活动面上。直接投影 L'*(u-x)，避免用几乎平行的边界反解交点。
    for (unsigned i = 0; i < 6; ++i)
        for (unsigned j = i; j < 6; ++j)
            displacement[i] += l[j][i] * (u[j] - x[j]);
    for (unsigned i = 0; i < n; ++i) {
        Vec v = normals[i];
        for (unsigned j = 0; j < 6; ++j) {
            for (unsigned k = 0; k < j; ++k)
                v[j] -= l[j][k] * v[k];
            v[j] /= l[j][j];
        }
        for (unsigned pass = 0; pass < 2; ++pass) {
            for (unsigned j = 0; j < i; ++j) {
                const double a = dot(q[j], v);
                r[i][j] += a;
                for (unsigned k = 0; k < 6; ++k)
                    v[k] -= a * q[j][k];
            }
        }
        r[i][i] = std::sqrt(dot(v, v));
        if (!(r[i][i] > tolerance))
            return false;
        for (unsigned k = 0; k < 6; ++k)
            q[i][k] = v[k] / r[i][i];
        alpha[i] = dot(q[i], displacement);
        for (unsigned k = 0; k < 6; ++k)
            correction[k] += q[i][k] * alpha[i];
    }
    for (unsigned j = n; j > 0; --j) {
        const unsigned i = j - 1;
        lambda[i] = alpha[i];
        for (unsigned k = i + 1; k < n; ++k)
            lambda[i] -= r[k][i] * lambda[k];
        lambda[i] /= r[i][i];
    }
    for (unsigned j = 6; j > 0; --j) {
        const unsigned i = j - 1;
        for (unsigned k = i + 1; k < 6; ++k)
            correction[i] -= l[k][i] * correction[k];
        correction[i] /= l[i][i];
        target[i] = u[i] - correction[i];
    }
    return true;
}

struct Face {
    Vec a{};
    double b = 0.; // a * x <= b
};

// 四个虚拟力矩和四个物理髋矩的双边不等式。轴力只进入髋映射，不单独设界。
using Faces = std::array<Face, 28>; // 16 条力矩不等式，每个工作点 6 条机身响应不等式

Faces limits(const Input& in, const Vec& scale, double hipLimit) noexcept {
    Faces rows{};
    for (unsigned i = 0; i < 4; ++i) {
        rows[i].a[i] = scale[i] / (i < 2 ? scale[i] : hipLimit);
        rows[i].b = 1.;
        rows[i + 8].b = 1.;
        const unsigned side = i / 2;
        const double bias = (in.spring[i] + in.gravity[i]) / hipLimit;
        auto& f = rows[4 + i];
        f.a[2 + side] = -in.torqueMap[i] * scale[2 + side] / hipLimit;
        f.a[4 + side] = in.forceMap[i] * scale[4 + side] / hipLimit;
        f.b = 1. - bias;
        rows[12 + i].b = 1. + bias;
    }
    for (unsigned i = 0; i < 8; ++i)
        for (unsigned j = 0; j < 6; ++j)
            rows[8 + i].a[j] = -rows[i].a[j];
    return rows;
}

Matrix objective(const D2Response& response, const Vec& scale) noexcept {
    Matrix h{};
    for (unsigned j = 0; j < 6; ++j)
        h[j][j] = inputWeight[j];
    for (unsigned i = 0; i < response.size(); ++i) {
        Vec row{};
        for (unsigned j = 0; j < 6; ++j)
            row[j] = response[i][j] * scale[j];
        const double squared = dot(row, row);
        if (squared == 0.)
            continue;
        const double weight = taskWeight[i] / squared;
        for (unsigned j = 0; j < 6; ++j)
            for (unsigned k = 0; k < 6; ++k)
                h[j][k] += weight * row[j] * row[k];
    }
    return h;
}

// 基准是同拍不加轴力下限的逐电机裁剪。若髋矩触限，需要由实际映射反算等效 F、TB。
bool initialPoint(const Input& in, const Prediction& y, const Vec& scale, const Faces& rows, Vec& x) noexcept {
    for (unsigned side = 0; side < 2; ++side) {
        x[side] = y.wheels[side] / scale[side];
        x[side + 2] = -y.swing[side] / scale[side + 2];
        x[side + 4] = y.axial[side] / scale[side + 4];
        const unsigned f = 2 * side, b = f + 1;
        const double a0 = in.forceMap[f], a1 = in.forceMap[b];
        const double b0 = -in.torqueMap[f], b1 = -in.torqueMap[b];
        const double t0 = y.hips[f] - in.spring[f] - in.gravity[f];
        const double t1 = y.hips[b] - in.spring[b] - in.gravity[b];
        if (std::abs(a0 * y.axial[side] - b0 * y.swing[side] - t0) <= tolerance &&
            std::abs(a1 * y.axial[side] - b1 * y.swing[side] - t1) <= tolerance)
            continue;
        const double det = a0 * b1 - a1 * b0;
        if (std::abs(det) <= tolerance)
            return false;
        x[side + 2] = (a0 * t1 - a1 * t0) / (det * scale[side + 2]);
        x[side + 4] = (t0 * b1 - t1 * b0) / (det * scale[side + 4]);
    }
    for (unsigned i = 0; i < 16; ++i)
        if (!(dot(rows[i].a, x) <= rows[i].b + tolerance))
            return false;
    return true;
}

// 仅用于估计允许让出的高度响应。固定各腿请求摆矩，求两髋约束下最近的轴力。
// 轮组单独超限时，结果等于独立裁剪。没有任何固定轴力上下界。
Vec retainSwing(const Faces& rows, const Vec& u, const Vec& baseline) noexcept {
    Vec v = baseline;
    for (unsigned side = 0; side < 2; ++side) {
        const unsigned ib = 2 + side, iz = 4 + side, j = 4 + 2 * side;
        const double swing = std::clamp(u[ib], -1. / rows[ib].a[ib], 1. / rows[ib].a[ib]);
        double hi = std::numeric_limits<double>::infinity(), lo = -hi;
        for (auto k : {j, j + 1, j + 8, j + 9}) {
            const double a = rows[k].a[iz], d = rows[k].b - rows[k].a[ib] * swing;
            if (a > 0.)
                hi = std::min(hi, d / a);
            else if (a < 0.)
                lo = std::max(lo, d / a);
            else if (d < 0.)
                return baseline;
        }
        if (lo > hi)
            return baseline;
        v[ib] = swing;
        v[iz] = std::clamp(u[iz], lo, hi);
    }
    return v;
}

// 俯仰和横滚分别不劣于独立裁剪。高度允许让到保摆矩方案所需的误差，
// 避免单纯为追赶超出轮组能力的请求而大幅卸载。
bool balancePriority(const D2Response& response, const Vec& scale, const Vec& u,
                     const Vec& x, const Vec& swing, Faces& rows, unsigned first) noexcept {
    for (unsigned i = 0; i < 3; ++i) {
        Vec axis{};
        for (unsigned j = 0; j < 6; ++j)
            axis[j] = response[4 + i][j] * scale[j];
        const double norm = std::sqrt(dot(axis, axis));
        if (!std::isfinite(norm))
            return false;
        if (norm == 0.)
            continue;
        for (auto& v : axis)
            v /= norm;
        const double goal = dot(axis, u);
        double error = std::abs(dot(axis, x) - goal);
        if (i == 2)
            error = std::max(error, std::abs(dot(axis, swing) - goal));
        rows[first + 2 * i] = {axis, goal + error};
        for (auto& v : axis)
            v = -v;
        rows[first + 2 * i + 1] = {axis, -goal + error};
    }
    return true;
}

// 最小化 (x-u)'H(x-u)。沿等式约束最优点方向移动，到边界就加入约束，
// 到达该点后释放负乘子的约束。无历史、无堆分配，迭代上限仅限制求解开销。
bool project(const Matrix& h, const Faces& rows, const Vec& u, Vec& x, unsigned& iterations) noexcept {
    Matrix l = h;
    if (!factor(l, 6))
        return false;
    std::array<unsigned, 6> active{};
    std::array<bool, std::tuple_size<Faces>::value> present{};
    Matrix normals{};
    unsigned n = 0;
    while (iterations < 32) {
        ++iterations;
        Vec lambda{}, target{};
        if (!equality(l, normals, x, n, u, target, lambda))
            return false;

        double fraction = 1.;
        unsigned hit = rows.size();
        for (unsigned i = 0; i < rows.size(); ++i) {
            if (present[i])
                continue;
            const auto& face = rows[i];
            const double excess = dot(face.a, target) - face.b;
            if (excess <= tolerance)
                continue;
            const double room = std::max(0., face.b - dot(face.a, x));
            const double step = room / (room + excess);
            if (step < fraction) {
                fraction = step;
                hit = i;
            }
        }
        if (hit < rows.size()) {
            if (n == active.size())
                return false;
            for (unsigned i = 0; i < 6; ++i)
                x[i] += fraction * (target[i] - x[i]);
            active[n] = hit;
            normals[n] = rows[hit].a;
            present[hit] = true;
            ++n;
            continue;
        }
        x = target;
        unsigned drop = n;
        for (unsigned i = 0; i < n; ++i)
            if (lambda[i] < -tolerance && (drop == n || lambda[i] < lambda[drop]))
                drop = i;
        if (drop == n) {
            for (const auto& face : rows)
                if (!(dot(face.a, x) <= face.b + 1e-9))
                    return false;
            return true;
        }
        present[active[drop]] = false;
        --n;
        active[drop] = active[n];
        normals[drop] = normals[n];
    }
    return false;
}

} // namespace

D2Result allocateD2(const Input& in, const D2Response& response, double wheelLimit,
                    double hipLimit, Prediction& y, const D2Response* alternate) noexcept {
    D2Result result;
    if (!y.wheelLimited && !y.hipLimited)
        return result;
    result.status = D2Result::Status::Fallback;
    // 18 N·m 和 100 N 沿用 wbr14_cost 的输入评价尺度，不裁剪这两项输入。
    const Vec scale{wheelLimit, wheelLimit, 18., 18., 100., 100.};
    Vec u{}, x{};
    for (unsigned i = 0; i < 6; ++i)
        u[i] = y.raw[i] / scale[i];
    const auto h = objective(response, scale);
    auto rows = limits(in, scale, hipLimit);
    if (!initialPoint(in, y, scale, rows, x))
        return result;
    const Vec swing = y.hipLimited ? retainSwing(rows, u, x) : x;
    if (!balancePriority(response, scale, u, x, swing, rows, 16) ||
        (alternate && !balancePriority(*alternate, scale, u, x, swing, rows, 22)) ||
        !project(h, rows, u, x, result.iterations))
        return result;

    Vec change{};
    for (unsigned i = 0; i < 6; ++i)
        change[i] = x[i] - u[i];
    for (unsigned i = 0; i < 6; ++i)
        result.cost += change[i] * dot(h[i], change);
    if (!std::isfinite(result.cost))
        return result;
    for (unsigned i = 0; i < 2; ++i) {
        y.wheels[i] = std::clamp(x[i] * scale[i], -wheelLimit, wheelLimit);
        y.swing[i] = -std::clamp(x[i + 2] * scale[i + 2], -hipLimit, hipLimit);
        y.axial[i] = x[i + 4] * scale[i + 4];
    }
    for (unsigned i = 0; i < 4; ++i) {
        const double tau = in.forceMap[i] * y.axial[i / 2] + in.torqueMap[i] * y.swing[i / 2] +
                           in.spring[i] + in.gravity[i];
        y.hips[i] = std::clamp(tau, -hipLimit, hipLimit);
    }
    result.status = D2Result::Status::Allocated;
    return result;
}

} // namespace direct::control::lqr14
