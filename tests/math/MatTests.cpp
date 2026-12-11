#include <cmath>

#include "cryo/math/Math.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

template <int N>
void testMatrix()
{
    using M = Mat<N>;
    using V = Vec<N>;

    const M identity = M::identity();
    const V v(Scalar(1.5));

    CRYO_CHECK(approxEqual(identity * v, v));
    CRYO_CHECK(approxEqual(identity * identity, identity));
    CRYO_CHECK_APPROX(determinant(identity), Scalar(1));
    CRYO_CHECK(approxEqual(M::zero() * v, V::zero()));

    // 非对称矩阵，避免对角阵让断言碰巧成立
    M a = M::identity();
    a(0, 0) = Scalar(2);
    a(0, 1) = Scalar(1);
    if constexpr (N == 3)
    {
        a(1, 2) = Scalar(-3);
        a(2, 0) = Scalar(0.5);
    }

    M b = M::identity();
    b(0, 1) = Scalar(-2);
    b(1, 0) = Scalar(0.25);

    // 矩阵乘向量与逐列线性组合等价
    V manual = a.column(0) * v.data[0] + a.column(1) * v.data[1];
    if constexpr (N == 3)
    {
        manual += a.column(2) * v.data[2];
    }
    CRYO_CHECK(approxEqual(a * v, manual, Scalar(1e-4)));

    // 结合律
    CRYO_CHECK(approxEqual((a * b) * v, a * (b * v), Scalar(1e-4)));

    // 转置
    CRYO_CHECK(approxEqual(transpose(transpose(a)), a));
    CRYO_CHECK_APPROX((transpose(a))(1, 0), a(0, 1));

    // 行列式与逆
    const Scalar det = determinant(a);
    CRYO_CHECK(std::fabs(det) > Scalar(1e-3));

    Scalar reportedDet = Scalar(0);
    const M inv = inverse(a, &reportedDet);
    CRYO_CHECK_APPROX(reportedDet, det);
    CRYO_CHECK(approxEqual(inv * a, identity, Scalar(1e-4)));
    CRYO_CHECK(approxEqual(a * inv, identity, Scalar(1e-4)));

    // 外积：e0 ⊗ 1 的第 0 行全为 1，其余行为 0
    const M outer = outerProduct(V::axis(0), V::one());
    for (int j = 0; j < N; ++j)
    {
        CRYO_CHECK_APPROX(outer(0, j), Scalar(1));
    }
    if constexpr (N == 3)
    {
        CRYO_CHECK_APPROX(outer(1, 0), Scalar(0));
    }
    CRYO_CHECK_APPROX((outer * V::axis(1)).data[0], Scalar(1));

    // 行/列访问一致
    CRYO_CHECK_APPROX(a.row(0).data[1], a(0, 1));
    CRYO_CHECK_APPROX(a.column(0).data[1], a(1, 0));
}

} // namespace

CRYO_TEST(Mat, Generic2D)
{
    testMatrix<2>();
}

CRYO_TEST(Mat, Generic3D)
{
    testMatrix<3>();
}

CRYO_TEST(Mat, SingularInverseReturnsZero)
{
    // 奇异矩阵求逆不应产生 inf/NaN，而是返回零矩阵并由返回值暴露行列式
    Mat3 singular;
    singular.column(0) = Vec3(1, 2, 3);
    singular.column(1) = Vec3(2, 4, 6);
    singular.column(2) = Vec3(0, 1, 0);

    Scalar det = Scalar(1);
    const Mat3 inv = inverse(singular, &det);
    CRYO_CHECK_APPROX(det, Scalar(0));
    CRYO_CHECK(approxEqual(inv, Mat3::zero()));
}