#include "cryo/dynamics/Dynamics.h"
#include "support/TestFramework.h"

using namespace cryo;

// ---------------------------------------------------------------------------
// 质量属性：全部对照解析解
// ---------------------------------------------------------------------------

CRYO_TEST(MassProperties, Box2D)
{
    // 2×1 的盒子，面密度 3 → 质量 6，I = m(w²+h²)/12 = 6·5/12 = 2.5
    const MassData2 data = boxMassData2D(Scalar(2), Scalar(1), Scalar(3));
    CRYO_CHECK_APPROX(data.mass, Scalar(6));
    CRYO_CHECK_APPROX(data.localInertia.value, Scalar(2.5));
    CRYO_CHECK(data.hasFiniteMass());
}

CRYO_TEST(MassProperties, Disc2D)
{
    // r = 2，面密度 1 → m = 4π，I = ½mr² = 8π
    const MassData2 data = discMassData2D(Scalar(2), Scalar(1));
    CRYO_CHECK_APPROX(data.mass, kPi * Scalar(4));
    CRYO_CHECK_APPROX(data.localInertia.value, kPi * Scalar(8));
}

CRYO_TEST(MassProperties, Box3D)
{
    // 半长 (1,2,3)，体密度 2 → 尺寸 2×4×6，体积 48，质量 96
    const MassData3 data = boxMassData3D(Vec3(1, 2, 3), Scalar(2));
    CRYO_CHECK_APPROX(data.mass, Scalar(96));

    const Mat3& tensor = data.localInertia.localTensor;
    CRYO_CHECK_APPROX(tensor(0, 0), Scalar(416)); // 96/12·(16+36)
    CRYO_CHECK_APPROX(tensor(1, 1), Scalar(320)); // 96/12·(4+36)
    CRYO_CHECK_APPROX(tensor(2, 2), Scalar(160)); // 96/12·(4+16)
    CRYO_CHECK_APPROX(tensor(0, 1), Scalar(0));
    CRYO_CHECK_APPROX(tensor(1, 2), Scalar(0));
}

CRYO_TEST(MassProperties, Sphere3D)
{
    const Scalar radius = Scalar(2);
    const MassData3 data = sphereMassData3D(radius, Scalar(1));

    const Scalar expectedMass = Scalar(4.0 / 3.0) * kPi * radius * radius * radius;
    CRYO_CHECK_APPROX(data.mass, expectedMass);
    CRYO_CHECK_APPROX(data.localInertia.localTensor(0, 0), Scalar(0.4) * expectedMass * Scalar(4));

    // 球是各向同性的，三个对角元必须相等
    CRYO_CHECK_APPROX(data.localInertia.localTensor(1, 1), data.localInertia.localTensor(0, 0));
    CRYO_CHECK_APPROX(data.localInertia.localTensor(2, 2), data.localInertia.localTensor(0, 0));
}

CRYO_TEST(MassProperties, Cylinder3D)
{
    // r = 1, h = 2, ρ = 1 → m = 2π
    const MassData3 data = cylinderMassData3D(Scalar(1), Scalar(2), Scalar(1));
    CRYO_CHECK_APPROX(data.mass, kPi * Scalar(2));
    CRYO_CHECK_APPROX(data.localInertia.localTensor(2, 2), Scalar(0.5) * data.mass);          // ½mr²
    CRYO_CHECK_APPROX(data.localInertia.localTensor(0, 0), data.mass / Scalar(12) * Scalar(7)); // m/12·(3r²+h²)
    CRYO_CHECK_APPROX(data.localInertia.localTensor(1, 1), data.localInertia.localTensor(0, 0));
}

// ---------------------------------------------------------------------------
// 刚体状态查询与冲量
// ---------------------------------------------------------------------------

CRYO_TEST(Body, VelocityAtPoint)
{
    Body2 body;
    body.linearVelocity = Vec2(1, 0);
    body.angularVelocity = Angular2(Scalar(2));

    // v_p = v + ω×r，r = (0,1) → ω×r = (-ω·ry, ω·rx) = (-2, 0)
    CRYO_CHECK(approxEqual(velocityAtPoint(body, Vec2(0, 1)), Vec2(-1, 0)));
    CRYO_CHECK(approxEqual(velocityAtPoint(body, Vec2::zero()), Vec2(1, 0)));
}

CRYO_TEST(Body, ImpulseAtPointProducesSpin)
{
    Body2 body;
    body.type = BodyType::Dynamic;
    body.massData = boxMassData2D(Scalar(2), Scalar(1), Scalar(1)); // m = 2, I = 5/6
    updateWorldInertia(body);

    // 在 (1,0) 处施加竖直冲量 (0,10)：Δv = J/m = 5，Δω = (r×J)/I = 10/I
    applyImpulseAtPoint(body, Vec2(0, 10), Vec2(1, 0));

    CRYO_CHECK_APPROX(body.linearVelocity.data[1], Scalar(5));
    CRYO_CHECK_APPROX(body.linearVelocity.data[0], Scalar(0));

    const Scalar expectedOmega = Scalar(10) / body.massData.localInertia.value;
    CRYO_CHECK_APPROX(body.angularVelocity.value, expectedOmega);
}

CRYO_TEST(Body, ImpulseAtCenterOfMassProducesNoSpin)
{
    Body2 body;
    body.type = BodyType::Dynamic;
    body.massData = discMassData2D(Scalar(1), Scalar(1));
    updateWorldInertia(body);

    applyImpulseAtPoint(body, Vec2(3, 4), Vec2::zero()); // 质心在原点

    // 质量 m = π（r 密度均为 1），冲量 (3,4) → Δv = J/m
    const Scalar mass = body.massData.mass;
    CRYO_CHECK_APPROX(body.linearVelocity.data[0], Scalar(3) / mass);
    CRYO_CHECK_APPROX(body.linearVelocity.data[1], Scalar(4) / mass);
    CRYO_CHECK_APPROX(body.angularVelocity.value, Scalar(0));
}

CRYO_TEST(Body, OffsetCenterOfMassShiftsLeverArm)
{
    Body2 body;
    body.type = BodyType::Dynamic;
    body.massData = boxMassData2D(Scalar(2), Scalar(2), Scalar(1));
    body.massData.localCenterOfMass = Vec2(1, 0); // 质心相对刚体原点偏到 +x
    updateWorldInertia(body);

    // 质心在 (1,0)，冲量作用在质心上 → 不产生转动
    applyImpulseAtPoint(body, Vec2(0, 2), Vec2(1, 0));
    CRYO_CHECK_APPROX(body.angularVelocity.value, Scalar(0));
    CRYO_CHECK_APPROX(body.linearVelocity.data[1], Scalar(0.5)); // 2 / m(=4)
    CRYO_CHECK(approxEqual(body.centerOfMass(), Vec2(1, 0)));
}

CRYO_TEST(Body, StaticBodyIgnoresForces)
{
    Body2 body;
    body.type = BodyType::Static;

    applyForce(body, Vec2(0, 100));
    integrateVelocities(body, World2::defaultGravity(), Scalar(0.01));

    CRYO_CHECK(approxEqual(body.linearVelocity, Vec2::zero()));
}

CRYO_TEST(Body, WorldInertiaFollowsRotation)
{
    Body3 body;
    body.massData = boxMassData3D(Vec3(1, 2, 3), Scalar(1));
    body.transform.rotation = Rotation3::fromAxisAngle(Vec3::axis(2), kHalfPi);
    updateWorldInertia(body);

    // 绕 z 转 90° 后，世界系 I_xx 应等于局部 I_yy
    CRYO_CHECK_APPROX_TOL(body.inertiaWorld.worldTensor(0, 0),
                          body.massData.localInertia.localTensor(1, 1),
                          Scalar(1e-3));
    CRYO_CHECK_APPROX_TOL(body.inertiaWorld.worldTensor(1, 1),
                          body.massData.localInertia.localTensor(0, 0),
                          Scalar(1e-3));
    // 惯量是标量不变量：迹不变
    CRYO_CHECK_APPROX_TOL(determinant(body.inertiaWorld.worldTensor),
                          determinant(body.massData.localInertia.localTensor),
                          Scalar(1e-3));

    // 逆张量必须真的能解出角速度
    const Angular3 omega = body.inertiaWorld.solve(Angular3(Vec3(1, 0, 0)));
    CRYO_CHECK(approxEqual(body.inertiaWorld.worldTensor * omega.value, Vec3(1, 0, 0), Scalar(1e-3)));
}