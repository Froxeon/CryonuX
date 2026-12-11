#include <cmath>

#include "cryo/math/Math.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

template <int N>
void testAabb()
{
    using V = Vec<N>;
    using B = Aabb<N>;

    B box = B::empty();
    CRYO_CHECK(box.isEmpty());

    box.expandToPoint(V::axis(0));
    box.expandToPoint(V::axis(0, Scalar(2)));
    CRYO_CHECK(!box.isEmpty());
    CRYO_CHECK_APPROX(box.lower.data[0], Scalar(1));
    CRYO_CHECK_APPROX(box.upper.data[0], Scalar(2));
    CRYO_CHECK(box.contains(V::axis(0, Scalar(1.5))));
    CRYO_CHECK(!box.contains(V::axis(0, Scalar(2.5))));

    // 贴面算相交：只沿第 0 轴挪开，其余轴保持重合
    B touching = box;
    touching.lower.data[0] = Scalar(2);
    touching.upper.data[0] = Scalar(3);
    CRYO_CHECK(box.overlaps(touching));

    const B overlapping(V(Scalar(-1)), V(Scalar(1.5)));
    CRYO_CHECK(box.overlaps(overlapping));
    CRYO_CHECK(!box.contains(overlapping));

    B combined = box;
    combined.combine(overlapping);
    CRYO_CHECK(combined.contains(box));
    CRYO_CHECK(combined.contains(overlapping));
    CRYO_CHECK_APPROX(combined.lower.data[0], Scalar(-1));
    CRYO_CHECK_APPROX(combined.upper.data[1], Scalar(1.5));

    // 中心、半径、外扩
    const B cube(V(Scalar(-1)), V(Scalar(1)));
    CRYO_CHECK(approxEqual(cube.center(), V::zero(), Scalar(1e-6)));
    CRYO_CHECK(approxEqual(cube.extents(), V(Scalar(1)), Scalar(1e-6)));
    CRYO_CHECK_APPROX(cube.volume(), std::pow(Scalar(2), Scalar(N)));

    B grown = cube;
    grown.expand(Scalar(0.5));
    CRYO_CHECK_APPROX(grown.volume(), std::pow(Scalar(3), Scalar(N)));
    CRYO_CHECK(grown.contains(cube));

    // fromPoint 退化为点盒
    const B point = B::fromPoint(V::axis(1, Scalar(4)));
    CRYO_CHECK(!point.isEmpty());
    CRYO_CHECK_APPROX(point.volume(), Scalar(0));

    // 表面积公式：2D 是周长，3D 是真实表面积
    CRYO_CHECK_APPROX(cube.surfaceArea(), Scalar(N == 2 ? 8 : 24));
}

} // namespace

CRYO_TEST(Aabb, Generic2D)
{
    testAabb<2>();
}

CRYO_TEST(Aabb, Generic3D)
{
    testAabb<3>();
}

CRYO_TEST(Aabb, EmptyAbsorbsNothing)
{
    Aabb3 empty = Aabb3::empty();
    Aabb3 other = Aabb3::fromPoint(Vec3(1, 2, 3));
    empty.combine(other);
    CRYO_CHECK(approxEqual(empty.lower, other.lower));
    CRYO_CHECK(approxEqual(empty.upper, other.upper));
    CRYO_CHECK(!empty.overlaps(Aabb3::fromPoint(Vec3(10, 10, 10))));
}