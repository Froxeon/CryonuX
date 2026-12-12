#include <cmath>

#include "cryo/dynamics/Dynamics.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

constexpr Scalar kH = Scalar(1.0 / 120.0);

constexpr Scalar toDegrees(Scalar radians) { return radians * Scalar(57.29577951308232); }

/// 两向量夹角，用于量"方向漂移了多少度"。
Scalar angleBetween(const Vec3& a, const Vec3& b)
{
    const Scalar denominator = length(a) * length(b);
    if (denominator <= Scalar(0))
    {
        return Scalar(0);
    }
    Scalar cosine = dot(a, b) / denominator;
    cosine = cosine > Scalar(1) ? Scalar(1) : (cosine < Scalar(-1) ? Scalar(-1) : cosine);
    return std::acos(cosine);
}

/// 自由翻滚探针：非对称长方体的无外力矩翻滚。
///
/// 选这个箱子是因为它的三个主惯量互不相同（约 10 / 19 / 26），
/// ω 与任何主轴都不重合，因此真有进动可看。
struct TumbleProbe
{
    Scalar lengthDrift{0};   ///< |L| 的最大相对漂移
    Scalar energyDrift{0};   ///< 转动动能的最大相对漂移
    Scalar momentumTurn{0};  ///< L 方向偏离初始方向的最大角度（弧度）
    Scalar omegaTurn{0};     ///< ω 方向偏离初始方向的最大角度（弧度）
    Scalar quatNorm{0};      ///< 结束时四元数模长
};

TumbleProbe runTumblingBox(bool gyroscopic, int steps, Scalar h = kH)
{
    World3 world;
    world.gravity = Vec3::zero();

    BodyDef3 def;
    def.type = BodyType::Dynamic;
    def.massData = boxMassData3D(Vec3(Scalar(0.5), Scalar(0.35), Scalar(0.15)), Scalar(1000));
    def.angularVelocity = Angular3(Vec3(Scalar(1), Scalar(3), Scalar(0.5)));
    def.enableGyroscopic = gyroscopic;
    const BodyHandle handle = world.createBody(def);

    const Body3* body = world.getBody(handle);
    const Vec3 momentum0 = body->inertiaWorld.worldTensor * body->angularVelocity.value;
    const Vec3 omega0 = body->angularVelocity.value;
    const Scalar energy0 = Scalar(0.5) * dot(omega0, momentum0);
    const Scalar length0 = length(momentum0);

    TumbleProbe probe;
    for (int i = 0; i < steps; ++i)
    {
        world.subStep(h);

        const Body3* current = world.getBody(handle);
        const Vec3 momentum = current->inertiaWorld.worldTensor * current->angularVelocity.value;
        const Scalar energy = Scalar(0.5) * dot(current->angularVelocity.value, momentum);

        const Scalar lengthDrift = std::fabs(length(momentum) / length0 - Scalar(1));
        const Scalar energyDrift = std::fabs(energy / energy0 - Scalar(1));
        if (lengthDrift > probe.lengthDrift)
        {
            probe.lengthDrift = lengthDrift;
        }
        if (energyDrift > probe.energyDrift)
        {
            probe.energyDrift = energyDrift;
        }

        const Scalar momentumTurn = angleBetween(momentum, momentum0);
        const Scalar omegaTurn = angleBetween(current->angularVelocity.value, omega0);
        if (momentumTurn > probe.momentumTurn)
        {
            probe.momentumTurn = momentumTurn;
        }
        if (omegaTurn > probe.omegaTurn)
        {
            probe.omegaTurn = omegaTurn;
        }
    }

    probe.quatNorm = world.getBody(handle)->transform.rotation.q.norm();
    return probe;
}

} // namespace

// ---------------------------------------------------------------------------
// 3D 质量属性
// ---------------------------------------------------------------------------

CRYO_TEST(MassProperties3D, BoxMatchesAnalyticFormula)
{
    const Vec3 halfExtents(Scalar(0.5), Scalar(0.25), Scalar(0.1));
    const Scalar density = Scalar(1000);
    const MassData3 data = boxMassData3D(halfExtents, density);

    const Scalar width = Scalar(2) * halfExtents[0];
    const Scalar height = Scalar(2) * halfExtents[1];
    const Scalar depth = Scalar(2) * halfExtents[2];

    CRYO_CHECK_APPROX_TOL(data.mass, width * height * depth * density, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(0, 0),
                          data.mass / Scalar(12) * (height * height + depth * depth),
                          Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(1, 1),
                          data.mass / Scalar(12) * (width * width + depth * depth),
                          Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(2, 2),
                          data.mass / Scalar(12) * (width * width + height * height),
                          Scalar(1e-6));

    // 长方体的惯量张量必须是对角的：非对角项留零，否则旋转变换会混进耦合项。
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(0, 1), Scalar(0), Scalar(1e-9));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(1, 2), Scalar(0), Scalar(1e-9));
}

CRYO_TEST(MassProperties3D, SphereIsIsotropic)
{
    const Scalar radius = Scalar(0.5);
    const Scalar density = Scalar(500);
    const MassData3 data = sphereMassData3D(radius, density);

    const Scalar expectedMass = Scalar(4.0 / 3.0) * Scalar(kPi) * radius * radius * radius * density;
    const Scalar expectedInertia = Scalar(0.4) * expectedMass * radius * radius;

    CRYO_CHECK_APPROX_TOL(data.mass, expectedMass, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(0, 0), expectedInertia, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(1, 1), expectedInertia, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(2, 2), expectedInertia, Scalar(1e-6));
}

CRYO_TEST(MassProperties3D, CylinderAxialIsSmallerThanRadial)
{
    const Scalar radius = Scalar(0.3);
    const Scalar height = Scalar(1.2);
    const Scalar density = Scalar(800);
    const MassData3 data = cylinderMassData3D(radius, height, density);

    const Scalar expectedMass = Scalar(kPi) * radius * radius * height * density;
    const Scalar axial = Scalar(0.5) * expectedMass * radius * radius;
    const Scalar radial = expectedMass / Scalar(12) * (Scalar(3) * radius * radius + height * height);

    CRYO_CHECK_APPROX_TOL(data.mass, expectedMass, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(0, 0), radial, Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(1, 1), radial, Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(data.localInertia.localTensor(2, 2), axial, Scalar(1e-5));
    CRYO_CHECK(axial < radial);
}

// ---------------------------------------------------------------------------
// 世界惯量随姿态旋转
// ---------------------------------------------------------------------------

CRYO_TEST(Integrator3D, WorldInertiaFollowsPose)
{
    World3 world;
    world.gravity = Vec3::zero();

    BodyDef3 def;
    def.type = BodyType::Dynamic;
    def.massData = boxMassData3D(Vec3(Scalar(0.5), Scalar(0.25), Scalar(0.1)), Scalar(1000));
    def.setRotation(Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(0), Scalar(1)), Scalar(kPi) / Scalar(4)));
    const BodyHandle handle = world.createBody(def);

    const Body3* body = world.getBody(handle);
    CRYO_REQUIRE(body != nullptr);

    const Scalar ixx = body->massData.localInertia.localTensor(0, 0);
    const Scalar iyy = body->massData.localInertia.localTensor(1, 1);
    const Scalar izz = body->massData.localInertia.localTensor(2, 2);

    // 绕 z 轴转 45°：I_xx' = (I_xx + I_yy)/2，I_xy' = (I_xx - I_yy)/2，I_zz 不变。
    const Scalar half = Scalar(0.5);
    CRYO_CHECK_APPROX_TOL(body->inertiaWorld.worldTensor(0, 0), half * (ixx + iyy), Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(body->inertiaWorld.worldTensor(1, 1), half * (ixx + iyy), Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(body->inertiaWorld.worldTensor(0, 1), half * (ixx - iyy), Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(body->inertiaWorld.worldTensor(2, 2), izz, Scalar(1e-5));

    // 世界逆张量与张量相乘应为单位阵：这是求解器 ω = I⁻¹·L 的正确性前提。
    const Mat3 product = body->inertiaWorld.invWorldTensor * body->inertiaWorld.worldTensor;
    for (int row = 0; row < 3; ++row)
    {
        for (int column = 0; column < 3; ++column)
        {
            CRYO_CHECK_APPROX_TOL(product(row, column), row == column ? Scalar(1) : Scalar(0), Scalar(1e-5));
        }
    }
}

// ---------------------------------------------------------------------------
// 自由落体与四元数
// ---------------------------------------------------------------------------

CRYO_TEST(Integrator3D, SphereFreeFallMatchesDiscreteSolution)
{
    World3 world;

    BodyDef3 def;
    def.type = BodyType::Dynamic;
    def.setPosition(Vec3(Scalar(0), Scalar(5), Scalar(0)));
    def.setMassData(sphereMassData3D(Scalar(0.4), Scalar(1000)));
    def.angularVelocity = Angular3(Vec3(Scalar(0), Scalar(0), Scalar(2)));
    const BodyHandle handle = world.createBody(def);

    constexpr int kSteps = 240; // 2 秒
    for (int i = 0; i < kSteps; ++i)
    {
        world.subStep(kH);
    }

    const Body3* body = world.getBody(handle);
    CRYO_REQUIRE(body != nullptr);

    // 半隐式欧拉的离散解：y = 5 - g·h²·n(n+1)/2。
    const Scalar discrete = Scalar(5) - Scalar(9.81) * kH * kH * Scalar(kSteps * (kSteps + 1)) / Scalar(2);
    CRYO_CHECK_APPROX_TOL(body->transform.position[1], discrete, Scalar(1e-4));
    CRYO_CHECK_APPROX_TOL(body->linearVelocity[1], Scalar(-9.81) * Scalar(2), Scalar(1e-4));

    // 球体惯量各向同性：ω 恒定，绕 z 转 θ = ω·t = 4 rad，q.w = cos(θ/2) = cos 2。
    CRYO_CHECK_APPROX_TOL(body->angularVelocity.value[2], Scalar(2), Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(body->transform.rotation.q.w, std::cos(Scalar(2)), Scalar(1e-4));
    CRYO_CHECK_APPROX_TOL(body->transform.rotation.q.norm(), Scalar(1), Scalar(1e-6));
}

CRYO_TEST(Integrator3D, QuaternionStaysNormalizedOverLongSpin)
{
    World3 world;

    BodyDef3 def;
    def.type = BodyType::Dynamic;
    def.massData = boxMassData3D(Vec3(Scalar(0.5), Scalar(0.35), Scalar(0.15)), Scalar(1000));
    def.angularVelocity = Angular3(Vec3(Scalar(1), Scalar(3), Scalar(0.5)));
    const BodyHandle handle = world.createBody(def);

    constexpr int kSteps = 1200; // 10 秒，约 32 rad
    for (int i = 0; i < kSteps; ++i)
    {
        world.subStep(kH);
        const Scalar norm = world.getBody(handle)->transform.rotation.q.norm();
        CRYO_CHECK_APPROX_TOL(norm, Scalar(1), Scalar(1e-5));
    }
}

// ---------------------------------------------------------------------------
// 陀螺项：动量守恒 + 真实进动
// ---------------------------------------------------------------------------

CRYO_TEST(Integrator3D, GyroscopicBodyConservesMomentumAndEnergy)
{
    const TumbleProbe probe = runTumblingBox(true, 1200);

    // 无外力矩的自由翻滚，L 是守恒量：模长与方向都不能漂。
    CRYO_CHECK_APPROX_TOL(probe.lengthDrift, Scalar(0), Scalar(1e-4));
    CRYO_CHECK(probe.momentumTurn < Scalar(2e-3));

    // 转动动能同样守恒（这一步验证的是半步中点，而不是"L 不动所以能量自动不动"）。
    CRYO_CHECK(probe.energyDrift < Scalar(5e-4));

    CRYO_CHECK_APPROX_TOL(probe.quatNorm, Scalar(1), Scalar(1e-5));
}

CRYO_TEST(Integrator3D, GyroscopicBodyPrecesses)
{
    const TumbleProbe probe = runTumblingBox(true, 1200);

    // ω 与主轴不重合时必须进动：10 秒里方向转过 30° 量级。
    CRYO_CHECK(toDegrees(probe.omegaTurn) > Scalar(10));

    // 反向对照：关掉陀螺项后 ω 变成"绕固定世界轴匀转"，方向一动不动。
    // 这是 2D 语义直接拷到 3D 的典型错误，也正是这个开关存在的理由。
    const TumbleProbe disabled = runTumblingBox(false, 1200);
    CRYO_CHECK(toDegrees(disabled.omegaTurn) < Scalar(1e-2));

    // 关掉时 |L| 与动能表面上也"守恒"——因为 ω 沿旋转轴，两者都成了常量。
    // 真正的错误体现在 L 的方向上：它随姿态被带着转，物理上却没有力矩。
    CRYO_CHECK(toDegrees(disabled.momentumTurn) > Scalar(5));
}

CRYO_TEST(Integrator3D, IsotropicBodyHasNoPrecession)
{
    World3 world;
    world.gravity = Vec3::zero();

    BodyDef3 def;
    def.type = BodyType::Dynamic;
    def.massData = boxMassData3D(Vec3(Scalar(0.3), Scalar(0.3), Scalar(0.3)), Scalar(1000));
    def.angularVelocity = Angular3(Vec3(Scalar(1), Scalar(3), Scalar(0.5)));
    const BodyHandle handle = world.createBody(def);

    const Vec3 omega0 = world.getBody(handle)->angularVelocity.value;

    constexpr int kSteps = 600;
    for (int i = 0; i < kSteps; ++i)
    {
        world.subStep(kH);
    }

    // 立方体的三个主惯量相等，I 与姿态无关，因此陀螺项恒为零、ω 严格不变。
    const Body3* body = world.getBody(handle);
    CRYO_CHECK(toDegrees(angleBetween(body->angularVelocity.value, omega0)) < Scalar(1e-2));
    CRYO_CHECK_APPROX_TOL(body->inertiaWorld.worldTensor(0, 0),
                          body->massData.localInertia.localTensor(0, 0),
                          Scalar(1e-5));
}

// ---------------------------------------------------------------------------
// 3D 的阻尼、点速度、静态体
// ---------------------------------------------------------------------------

CRYO_TEST(Integrator3D, AngularDampingAppliesPerAxis)
{
    World3 world;
    world.gravity = Vec3::zero();

    BodyDef3 def;
    def.type = BodyType::Dynamic;
    def.massData = sphereMassData3D(Scalar(0.5), Scalar(1000));
    def.angularVelocity = Angular3(Vec3(Scalar(2), Scalar(0), Scalar(0)));
    def.linearDamping = Scalar(0);
    def.angularDamping = Scalar(1);
    const BodyHandle handle = world.createBody(def);

    constexpr int kSteps = 120; // 1 秒
    for (int i = 0; i < kSteps; ++i)
    {
        world.subStep(kH);
    }

    // 离散阻尼因子 1/(1+h·d) 连乘 120 次 ≈ e⁻¹。
    const double factor = std::pow(1.0 + static_cast<double>(kH), static_cast<double>(kSteps));
    const Scalar expected = Scalar(Scalar(2) / factor);
    const Body3* body = world.getBody(handle);
    CRYO_CHECK_APPROX_TOL(body->angularVelocity.value[0], expected, Scalar(1e-3));
    CRYO_CHECK_APPROX_TOL(body->angularVelocity.value[1], Scalar(0), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(body->angularVelocity.value[2], Scalar(0), Scalar(1e-6));
}

CRYO_TEST(Integrator3D, PointVelocityUsesCrossProduct)
{
    World3 world;
    world.gravity = Vec3::zero();

    BodyDef3 def;
    def.type = BodyType::Dynamic;
    def.setPosition(Vec3(Scalar(0), Scalar(0), Scalar(0)));
    def.massData = sphereMassData3D(Scalar(0.5), Scalar(1000));
    def.angularVelocity = Angular3(Vec3(Scalar(0), Scalar(0), Scalar(2)));
    const BodyHandle handle = world.createBody(def);

    const Body3* body = world.getBody(handle);
    CRYO_REQUIRE(body != nullptr);

    // v = ω × r = (0,0,2) × (1,0,0) = (0,2,0)
    const Vec3 point = velocityAtPoint(*body, Vec3(Scalar(1), Scalar(0), Scalar(0)));
    CRYO_CHECK_APPROX_TOL(point[0], Scalar(0), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(point[1], Scalar(2), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(point[2], Scalar(0), Scalar(1e-6));
}

CRYO_TEST(Integrator3D, StaticBodyNeverMoves)
{
    World3 world;

    BodyDef3 def;
    def.type = BodyType::Static;
    def.setPosition(Vec3(Scalar(1), Scalar(2), Scalar(3)));
    def.setMassData(boxMassData3D(Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(1000)));
    def.setLinearVelocity(Vec3(Scalar(1), Scalar(1), Scalar(1)));
    def.angularVelocity = Angular3(Vec3(Scalar(1), Scalar(1), Scalar(1)));
    const BodyHandle handle = world.createBody(def);

    for (int i = 0; i < 240; ++i)
    {
        world.subStep(kH);
    }

    const Body3* body = world.getBody(handle);
    CRYO_CHECK_APPROX_TOL(body->transform.position[0], Scalar(1), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(body->transform.position[1], Scalar(2), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(body->transform.position[2], Scalar(3), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(body->angularVelocity.value[0], Scalar(1), Scalar(1e-6));
}

// ---------------------------------------------------------------------------
// 确定性：3D 也必须逐位可重放
// ---------------------------------------------------------------------------

CRYO_TEST(World3D, DeterministicReplay)
{
    auto build = [](World3& world) {
        for (int i = 0; i < 8; ++i)
        {
            BodyDef3 def;
            def.type = BodyType::Dynamic;
            const Scalar offset = Scalar(i) * Scalar(0.1);
            def.setPosition(Vec3(offset, Scalar(4) + offset, -offset));
            def.massData = boxMassData3D(Vec3(Scalar(0.2), Scalar(0.3), Scalar(0.1)), Scalar(900));
            def.angularVelocity =
                Angular3(Vec3(Scalar(1) + offset, Scalar(2) - offset, Scalar(0.5) + offset));
            world.createBody(def);
        }
    };

    World3 first;
    World3 second;
    build(first);
    build(second);

    for (int i = 0; i < 600; ++i)
    {
        first.subStep(kH);
        second.subStep(kH);
    }

    for (std::uint32_t index = 0; index < first.bodyCount(); ++index)
    {
        const Body3* a = first.getBody(BodyHandle{index, 1});
        const Body3* b = second.getBody(BodyHandle{index, 1});
        CRYO_REQUIRE(a != nullptr);
        CRYO_REQUIRE(b != nullptr);

        for (int axis = 0; axis < 3; ++axis)
        {
            CRYO_CHECK(a->transform.position[axis] == b->transform.position[axis]);
            CRYO_CHECK(a->linearVelocity[axis] == b->linearVelocity[axis]);
            CRYO_CHECK(a->angularVelocity.value[axis] == b->angularVelocity.value[axis]);
        }
        CRYO_CHECK(a->transform.rotation.q.x == b->transform.rotation.q.x);
        CRYO_CHECK(a->transform.rotation.q.y == b->transform.rotation.q.y);
        CRYO_CHECK(a->transform.rotation.q.z == b->transform.rotation.q.z);
        CRYO_CHECK(a->transform.rotation.q.w == b->transform.rotation.q.w);
    }
}