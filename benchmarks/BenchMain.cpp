#include <chrono>
#include <cstdio>

#include "cryo/math/Math.h"

namespace
{

/// 阻止编译器把整个循环优化掉。
volatile double gSink = 0.0;

template <typename Fn>
void run(const char* name, int iterations, Fn&& fn)
{
    // 预热
    for (int i = 0; i < iterations / 10; ++i)
    {
        fn(i);
    }

    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < iterations; ++i)
    {
        fn(i);
    }
    const auto end = std::chrono::steady_clock::now();

    const double totalNs = std::chrono::duration<double, std::nano>(end - start).count();
    const double nsPerOp = totalNs / static_cast<double>(iterations);

    std::printf("%-28s %10.2f ns/op  %12.2f Mops/s\n", name, nsPerOp, 1000.0 / nsPerOp);
}

} // namespace

int main()
{
    using namespace cryo;

    constexpr int kIterations = 2000000;

    std::printf("Cryonux math micro benchmarks (scalar = %s)\n\n",
                sizeof(Scalar) == sizeof(double) ? "double" : "float");

    run("Vec3 dot", kIterations, [](int i) {
        const Vec3 a(Scalar(i) * Scalar(1e-3), Scalar(2), Scalar(3));
        const Vec3 b(Scalar(4), Scalar(5), Scalar(6));
        gSink += dot(a, b);
    });

    run("Vec3 cross", kIterations, [](int i) {
        const Vec3 a(Scalar(i) * Scalar(1e-3), Scalar(2), Scalar(3));
        const Vec3 b(Scalar(4), Scalar(5), Scalar(6));
        gSink += cross(a, b).data[0];
    });

    run("Mat3 * Vec3", kIterations, [](int i) {
        static const Mat3 m = [] {
            Mat3 result = Mat3::identity();
            result(0, 1) = Scalar(0.5);
            result(1, 2) = Scalar(-0.25);
            return result;
        }();
        const Vec3 v(Scalar(i) * Scalar(1e-3), Scalar(1), Scalar(2));
        gSink += (m * v).data[0];
    });

    run("Mat3 * Mat3", kIterations / 4, [](int i) {
        // 输入必须依赖 i，否则编译器会把整个乘法常量折叠掉，测出来的只是循环开销
        static const Mat3 a = [] {
            Mat3 result = Mat3::identity();
            result(0, 1) = Scalar(0.5);
            return result;
        }();
        static const Mat3 b = [] {
            Mat3 result = Mat3::identity();
            result(2, 0) = Scalar(-1.5);
            return result;
        }();
        Mat3 left = a;
        left(1, 1) = Scalar(1) + Scalar(i & 0xFF) * Scalar(1e-3);
        const Mat3 c = left * b;
        gSink += c(0, 0);
    });

    run("Quat rotate", kIterations, [](int i) {
        static const Quat<> q = Quat<>::fromAxisAngle(Vec3::axis(2), Scalar(0.3));
        const Vec3 v(Scalar(i) * Scalar(1e-3), Scalar(1), Scalar(2));
        gSink += q.rotate(v).data[0];
    });

    run("Quat * Quat", kIterations, [](int i) {
        static const Quat<> a = Quat<>::fromAxisAngle(normalized(Vec3(1, 2, 3)), Scalar(0.3));
        static const Quat<> b = Quat<>::fromAxisAngle(normalized(Vec3(3, 1, 2)), Scalar(-0.7));
        Quat<> left = a;
        left.w += Scalar(i & 0xFF) * Scalar(1e-6);
        const Quat<> c = left * b;
        gSink += c.w;
    });

    run("Mat3 inverse", kIterations / 8, [](int i) {
        static const Mat3 base = [] {
            Mat3 result = Mat3::identity();
            result(0, 1) = Scalar(0.5);
            result(2, 0) = Scalar(-1.5);
            return result;
        }();
        Mat3 m = base;
        m(1, 1) = Scalar(1) + Scalar(i & 0xFF) * Scalar(1e-3);
        const Mat3 inv = inverse(m);
        gSink += inv(0, 0);
    });

    return 0;
}