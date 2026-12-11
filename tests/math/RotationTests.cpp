#include <cmath>

#include "cryo/math/Math.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

/// 各维度构造同一个"非平凡旋转"：2D 绕 z 轴转，3D 绕 z 轴转。
template <int N>
Rotation<N> makeRotation(Scalar radians)
{
    if constexpr (N == 2)
    {
        return Rotation<2>::fromAngle(radians);
    }
    else
    {
        return Rotation<3>::fromAxisAngle(Vec<3>::axis(2), radians);
    }
}

template <int N>
void testRotation()
{
    using R = Rotation<N>;
    using V = Vec<N>;

    const V x = V::axis(0);
    const V y = V::axis(1);

    const R identity = R::identity();
    CRYO_CHECK(approxEqual(identity.rotate(x), x));
    CRYO_CHECK(approxEqual(identity.toMatrix(), Mat<N>::identity()));

    // 绕 z 轴 90°：x → y
    const R quarter = makeRotation<N>(kHalfPi);
    const V rotated = quarter.rotate(x);
    CRYO_CHECK(approxEqual(rotated, y, Scalar(1e-5)));

    // 矩阵路径与直接旋转一致，且是正交阵
    const Mat<N> m = quarter.toMatrix();
    CRYO_CHECK(approxEqual(m * x, rotated, Scalar(1e-4)));
    CRYO_CHECK_APPROX(determinant(m), Scalar(1));
    CRYO_CHECK_APPROX(dot(m.column(0), m.column(1)), Scalar(0));
    CRYO_CHECK_APPROX(length(m.column(0)), Scalar(1));

    // 逆旋转还原
    CRYO_CHECK(approxEqual(quarter.inverse().rotate(rotated), x, Scalar(1e-5)));

    // 复合：两次 45° == 一次 90°
    const R eighth = makeRotation<N>(kHalfPi * Scalar(0.5));
    CRYO_CHECK(approxEqual((eighth * eighth).rotate(x), rotated, Scalar(1e-4)));

    // 旋转保长
    const V arbitrary = normalized(V(Scalar(1)));
    CRYO_CHECK_APPROX(length(quarter.rotate(arbitrary)), length(arbitrary));
}

} // namespace

CRYO_TEST(Rotation, Generic2D)
{
    testRotation<2>();
}

CRYO_TEST(Rotation, Generic3D)
{
    testRotation<3>();
}

CRYO_TEST(Rotation2D, AngleAccumulates)
{
    const Rotation2 a(Scalar(0.3));
    const Rotation2 b(Scalar(0.4));
    CRYO_CHECK_APPROX((a * b).angle, Scalar(0.7));
    CRYO_CHECK_APPROX((a.inverse() * a).angle, Scalar(0));

    // 长时间运行后角度需要规整
    const Scalar wrapped = wrapAngle(kPi + Scalar(0.5));
    CRYO_CHECK_APPROX(wrapped, -kPi + Scalar(0.5));
    CRYO_CHECK_APPROX(wrapAngle(Scalar(0)), Scalar(0));
}

CRYO_TEST(Rotation3D, AxisIsInvariant)
{
    const Vec3 axis = normalized(Vec3(1, 2, 3));
    const Rotation3 r = Rotation3::fromAxisAngle(axis, Scalar(0.7));

    CRYO_CHECK(approxEqual(r.rotate(axis), axis, Scalar(1e-4)));
    CRYO_CHECK(approxEqual(Rotation3::fromMatrix(r.toMatrix()).q, r.q, Scalar(1e-4)));

    // 旋转不改变与轴的夹角
    const Vec3 v = normalized(Vec3(3, -1, 2));
    CRYO_CHECK_APPROX(dot(r.rotate(v), axis), dot(v, axis));
}