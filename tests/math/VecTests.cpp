#include <cmath>

#include "cryo/math/Math.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

/// 2D 与 3D 跑同一套断言，验证维度模板没有分叉。
template <int N>
void testArithmetic()
{
    using V = Vec<N>;

    const V zero = V::zero();
    const V three(Scalar(3));

    for (int i = 0; i < N; ++i)
    {
        CRYO_CHECK_APPROX(zero.data[i], Scalar(0));
        CRYO_CHECK_APPROX(three.data[i], Scalar(3));
    }

    CRYO_CHECK_APPROX(length(three), Scalar(3) * std::sqrt(Scalar(N)));

    const V sum = zero + three;
    const V diff = three - three;
    for (int i = 0; i < N; ++i)
    {
        CRYO_CHECK_APPROX(sum.data[i], Scalar(3));
        CRYO_CHECK_APPROX(diff.data[i], Scalar(0));
    }

    // 坐标轴两两正交且为单位长度
    CRYO_CHECK_APPROX(dot(V::axis(0), V::axis(0)), Scalar(1));
    CRYO_CHECK_APPROX(dot(V::axis(0), V::axis(1)), Scalar(0));
    CRYO_CHECK_APPROX(length(V::axis(N - 1)), Scalar(1));

    // 3-4-5 直角三角形
    V v(Scalar(0));
    v.data[0] = Scalar(3);
    v.data[1] = Scalar(4);
    CRYO_CHECK_APPROX(length(v), Scalar(5));

    const Scalar originalLength = normalize(v);
    CRYO_CHECK_APPROX(originalLength, Scalar(5));
    CRYO_CHECK_APPROX(length(v), Scalar(1));
    CRYO_CHECK_APPROX(v.data[0], Scalar(0.6));
    CRYO_CHECK_APPROX(v.data[1], Scalar(0.8));

    // 零向量归一化不能产生 NaN
    V degenerate = V::zero();
    normalize(degenerate);
    CRYO_CHECK(isFinite(degenerate));
    CRYO_CHECK_APPROX(length(degenerate), Scalar(0));

    // 逐分量运算
    const V a = V::one() * Scalar(2);
    const V b = V::one() * Scalar(3);
    CRYO_CHECK_APPROX(dot(a, b), Scalar(6 * N));
    CRYO_CHECK_APPROX(minComponent(a), Scalar(2));
    CRYO_CHECK_APPROX(maxComponent(b), Scalar(3));
    CRYO_CHECK_APPROX(length(lerp(a, b, Scalar(0.5))), Scalar(2.5) * std::sqrt(Scalar(N)));
    CRYO_CHECK(approxEqual(hadamard(a, b), V(Scalar(6))));
    CRYO_CHECK(approxEqual(-(-a), a));
    CRYO_CHECK_APPROX(distance(a, b), std::sqrt(Scalar(N)));
    CRYO_CHECK_APPROX(length(normalized(V(Scalar(4)))), Scalar(1));

    // 带长度的坐标轴
    CRYO_CHECK_APPROX(V::axis(0, Scalar(5)).data[0], Scalar(5));
    CRYO_CHECK_APPROX(length(V::axis(0, Scalar(5))), Scalar(5));
}

} // namespace

CRYO_TEST(Vec, Arithmetic2D)
{
    testArithmetic<2>();
}

CRYO_TEST(Vec, Arithmetic3D)
{
    testArithmetic<3>();
}

CRYO_TEST(Vec, Cross2D)
{
    CRYO_CHECK_APPROX(cross(Vec2(1, 0), Vec2(0, 1)), Scalar(1));
    CRYO_CHECK_APPROX(cross(Vec2(0, 1), Vec2(1, 0)), Scalar(-1));
    CRYO_CHECK_APPROX(cross(Vec2(2, 0), Vec2(0, 3)), Scalar(6));

    // 2D 叉积等价于与逆时针垂直向量做点积（注意顺序：cross(a,b) = dot(perp(a), b)）
    const Vec2 d(Scalar(0.3), Scalar(0.7));
    const Vec2 other(Scalar(0.2), Scalar(-0.9));
    CRYO_CHECK_APPROX(cross(d, other), dot(perp(d), other));
    CRYO_CHECK_APPROX(cross(d, other), -dot(d, perp(other)));
    CRYO_CHECK(approxEqual(perp(Vec2(1, 0)), Vec2(0, 1)));
    CRYO_CHECK_APPROX(dot(d, perp(d)), Scalar(0));
}

CRYO_TEST(Vec, Cross3D)
{
    const Vec3 x = Vec3::axis(0);
    const Vec3 y = Vec3::axis(1);
    const Vec3 z = Vec3::axis(2);

    CRYO_CHECK(approxEqual(cross(x, y), z));
    CRYO_CHECK(approxEqual(cross(y, z), x));
    CRYO_CHECK(approxEqual(cross(z, x), y));
    CRYO_CHECK(approxEqual(cross(x, x), Vec3::zero()));
    CRYO_CHECK(approxEqual(cross(y, x), -z));

    // |a×b| = |a||b|sinθ
    const Vec3 a(Scalar(1), Scalar(2), Scalar(3));
    const Vec3 b(Scalar(-2), Scalar(0.5), Scalar(1));
    const Scalar sine = length(cross(a, b)) / (length(a) * length(b));
    const Scalar cosine = dot(a, b) / (length(a) * length(b));
    CRYO_CHECK_APPROX(sine * sine + cosine * cosine, Scalar(1));
}