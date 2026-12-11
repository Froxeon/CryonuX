#include <cmath>

#include "cryo/math/Math.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

const Vec3 kX = Vec3::axis(0);
const Vec3 kY = Vec3::axis(1);
const Vec3 kZ = Vec3::axis(2);

} // namespace

CRYO_TEST(Quat, IdentityRotatesNothing)
{
    const Quat<> identity = Quat<>::identity();
    CRYO_CHECK(approxEqual(identity * kX, kX));
    CRYO_CHECK(approxEqual(identity.rotate(Vec3(1, 2, 3)), Vec3(1, 2, 3)));
    CRYO_CHECK_APPROX(identity.norm(), Scalar(1));
}

CRYO_TEST(Quat, AxisAngleQuarterTurn)
{
    const Quat<> q = Quat<>::fromAxisAngle(kZ, kHalfPi);
    CRYO_CHECK(approxEqual(q * kX, kY, Scalar(1e-5)));
    CRYO_CHECK(approxEqual(q * kY, -kX, Scalar(1e-5)));
    CRYO_CHECK(approxEqual(q * kZ, kZ, Scalar(1e-5)));

    // 全周旋转回到原姿态（比较时容许 q 与 -q 等价）
    const Quat<> full = Quat<>::fromAxisAngle(kZ, kTwoPi);
    CRYO_CHECK(approxEqual(full, Quat<>::identity(), Scalar(1e-5)));
    CRYO_CHECK(approxEqual(full * kX, kX, Scalar(1e-5)));
}

CRYO_TEST(Quat, CompositionMatchesMatrixProduct)
{
    const Quat<> a = Quat<>::fromAxisAngle(normalized(Vec3(1, 2, 3)), Scalar(0.7));
    const Quat<> b = Quat<>::fromAxisAngle(normalized(Vec3(-2, 1, 0.5)), Scalar(-1.1));

    const Vec3 v(Scalar(0.4), Scalar(-1.3), Scalar(2.2));

    // q = a*b 表示先转 b 再转 a
    CRYO_CHECK(approxEqual((a * b) * v, a * (b * v), Scalar(1e-4)));
    CRYO_CHECK(approxEqual((a * b).toMat3() * v, a.toMat3() * (b.toMat3() * v), Scalar(1e-4)));
}

CRYO_TEST(Quat, RotationPreservesLength)
{
    const Quat<> q = Quat<>::fromAxisAngle(normalized(Vec3(0.3, -0.8, 0.5)), Scalar(2.1));
    const Vec3 v(Scalar(1), Scalar(-2), Scalar(3));
    CRYO_CHECK_APPROX(length(q * v), length(v));
    CRYO_CHECK_APPROX(dot(q * v, q * v), dot(v, v));
}

CRYO_TEST(Quat, InverseUndoesRotation)
{
    const Quat<> q = Quat<>::fromAxisAngle(normalized(Vec3(1, -1, 2)), Scalar(1.9));
    const Vec3 v(Scalar(0.5), Scalar(0.25), Scalar(-3));

    CRYO_CHECK(approxEqual(q.inverseRotate(q * v), v, Scalar(1e-4)));
    CRYO_CHECK(approxEqual(q.inverse() * q, Quat<>::identity(), Scalar(1e-4)));
    CRYO_CHECK(approxEqual(q.conjugate(), q.inverse(), Scalar(1e-5)));

    // 非单位四元数的逆要带上模长平方
    Quat<> scaled(Scalar(0.5) * q.x, Scalar(0.5) * q.y, Scalar(0.5) * q.z, Scalar(0.5) * q.w);
    CRYO_CHECK(approxEqual((scaled.inverse() * scaled), Quat<>::identity(), Scalar(1e-4)));
}

CRYO_TEST(Quat, MatrixRoundTrip)
{
    const Quat<> q = Quat<>::fromAxisAngle(normalized(Vec3(0.2, 0.9, -0.4)), Scalar(-2.6));

    const Mat3 m = q.toMat3();
    CRYO_CHECK_APPROX(determinant(m), Scalar(1));
    CRYO_CHECK_APPROX(dot(m.column(0), m.column(1)), Scalar(0));
    CRYO_CHECK_APPROX(dot(m.column(1), m.column(2)), Scalar(0));
    CRYO_CHECK_APPROX(length(m.column(2)), Scalar(1));

    const Quat<> back = Quat<>::fromMat3(m);
    CRYO_CHECK(approxEqual(back, q, Scalar(1e-4)));

    // 走一遍 180° 的分支（trace <= 0）
    const Quat<> halfTurn = Quat<>::fromAxisAngle(kX, kPi);
    CRYO_CHECK(approxEqual(Quat<>::fromMat3(halfTurn.toMat3()), halfTurn, Scalar(1e-4)));
}

CRYO_TEST(Quat, SlerpEndpointsAndMidpoint)
{
    const Quat<> a = Quat<>::identity();
    const Quat<> b = Quat<>::fromAxisAngle(kZ, kHalfPi);

    CRYO_CHECK(approxEqual(slerp(a, b, Scalar(0)), a, Scalar(1e-5)));
    CRYO_CHECK(approxEqual(slerp(a, b, Scalar(1)), b, Scalar(1e-5)));

    // 中点应为 45°
    const Quat<> mid = slerp(a, b, Scalar(0.5));
    const Quat<> expected = Quat<>::fromAxisAngle(kZ, kHalfPi * Scalar(0.5));
    CRYO_CHECK(approxEqual(mid, expected, Scalar(1e-5)));

    // 反向端点（dot < 0）应走最短弧，结果仍是同一姿态
    const Quat<> negativeB(-b.x, -b.y, -b.z, -b.w);
    CRYO_CHECK(approxEqual(slerp(a, negativeB, Scalar(1)), b, Scalar(1e-5)));
    CRYO_CHECK(approxEqual(slerp(a, negativeB, Scalar(0.5)), expected, Scalar(1e-5)));
}

CRYO_TEST(Quat, RenormalizeSuppressesDrift)
{
    Quat<> q(Scalar(0.01), Scalar(0.02), Scalar(0.03), Scalar(0.99));
    for (int i = 0; i < 1000; ++i)
    {
        q = q * q;
        q.renormalize();
    }
    CRYO_CHECK_APPROX(q.norm(), Scalar(1));

    // 退化输入不能产生 NaN
    Quat<> zero(Scalar(0), Scalar(0), Scalar(0), Scalar(0));
    zero.renormalize();
    CRYO_CHECK(approxEqual(zero, Quat<>::identity()));
}