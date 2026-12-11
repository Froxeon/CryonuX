#include <cmath>

#include "cryo/math/Math.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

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
void testTransform()
{
    using T2 = Transform<N>;
    using V = Vec<N>;

    // 先验证恒等变换
    const T2 identity = T2::identity();
    const V probe = V::axis(1, Scalar(3));
    CRYO_CHECK(approxEqual(identity.transformPoint(probe), probe));
    CRYO_CHECK(approxEqual(identity.inverseTransformPoint(probe), probe));

    T2 transform;
    transform.rotation = makeRotation<N>(Scalar(0.6));
    transform.position = V::axis(0, Scalar(2));

    const V world = transform.transformPoint(probe);
    CRYO_CHECK(approxEqual(transform.inverseTransformPoint(world), probe, Scalar(1e-4)));

    // 平移不参与向量变换
    CRYO_CHECK(approxEqual(transform.transformVector(probe), transform.rotation.rotate(probe), Scalar(1e-4)));

    // 与单位元复合不改变结果
    CRYO_CHECK(approxEqual((identity * transform).transformPoint(probe), world, Scalar(1e-4)));
    CRYO_CHECK(approxEqual((transform * identity).transformPoint(probe), world, Scalar(1e-4)));

    // 复合等价于连续两次变换：先右后左
    const T2 twice = transform * transform;
    CRYO_CHECK(approxEqual(twice.transformPoint(probe), transform.transformPoint(world), Scalar(1e-4)));

    // 逆变换复合回恒等
    CRYO_CHECK(approxEqual((transform.inverse() * transform).transformPoint(probe), probe, Scalar(1e-4)));
    CRYO_CHECK(approxEqual((transform * transform.inverse()).transformPoint(probe), probe, Scalar(1e-4)));

    // T * p 与 transformPoint 等价
    CRYO_CHECK(approxEqual(transform * probe, world, Scalar(1e-5)));
}

} // namespace

CRYO_TEST(Transform, Generic2D)
{
    testTransform<2>();
}

CRYO_TEST(Transform, Generic3D)
{
    testTransform<3>();
}

CRYO_TEST(Transform, TranslationOnlyShiftsPoints)
{
    Transform3 t;
    t.position = Vec3(1, 2, 3);

    CRYO_CHECK(approxEqual(t.transformPoint(Vec3(0, 0, 0)), Vec3(1, 2, 3)));
    CRYO_CHECK(approxEqual(t.transformVector(Vec3(1, 0, 0)), Vec3(1, 0, 0)));
    CRYO_CHECK(approxEqual(t.inverse().position, Vec3(-1, -2, -3)));
}