#include <cmath>
#include <cstring>
#include <vector>

#include "cryo/collision3/Shape3.h"
#include "cryo/soft/SoftBodySet3.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

void makeGround(Scene3& scene)
{
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(-0.5), Scalar(0)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeBox(Vec3(Scalar(10), Scalar(0.5), Scalar(10))));
}

BodyHandle addSphere(Scene3& scene, const Vec3& position, Scalar radius)
{
    const Shape3 shape = Shape3::makeSphere(radius);
    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(position)
        .setMassData(computeMass(shape, Scalar(300)))
        .setMaterial(Scalar(0.4), Scalar(0.3));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

BodyHandle addBox(Scene3& scene, const Vec3& position, const Vec3& halfExtents)
{
    const Shape3 shape = Shape3::makeBox(halfExtents);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(computeMass(shape, Scalar(300)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 把场景的体表快照成"槽位 → 位姿"的文本，用于逐位比较两次运行。
std::vector<Scalar> poseSignature(const Scene3& scene)
{
    std::vector<Scalar> values;
    scene.world().forEachBody([&](const Body3& body) {
        values.push_back(body.transform.position[0]);
        values.push_back(body.transform.position[1]);
        values.push_back(body.transform.position[2]);
        values.push_back(body.transform.rotation.q.x);
        values.push_back(body.transform.rotation.q.y);
        values.push_back(body.transform.rotation.q.z);
        values.push_back(body.transform.rotation.q.w);
    });
    return values;
}

/// 刚体 + 软体的全量签名：位姿、四元数、线/角速度、软体接触参数与全部粒子/杆。
/// 软体粒子是"状态"而不是派生量，所以必须逐位比较。
std::vector<Scalar> fullSignature(const Scene3& scene)
{
    std::vector<Scalar> values;
    scene.world().forEachBody([&values](const Body3& body) {
        values.push_back(body.transform.position[0]);
        values.push_back(body.transform.position[1]);
        values.push_back(body.transform.position[2]);
        values.push_back(body.transform.rotation.q.x);
        values.push_back(body.transform.rotation.q.y);
        values.push_back(body.transform.rotation.q.z);
        values.push_back(body.transform.rotation.q.w);
        values.push_back(body.linearVelocity[0]);
        values.push_back(body.linearVelocity[1]);
        values.push_back(body.linearVelocity[2]);
        values.push_back(body.angularVelocity.value[0]);
        values.push_back(body.angularVelocity.value[1]);
        values.push_back(body.angularVelocity.value[2]);
    });
    scene.softBodies().forEach([&values](const SoftBody3& soft) {
        values.push_back(soft.contactRadius);
        values.push_back(soft.friction);
        values.push_back(soft.contactMaxVelocity);
        values.push_back(soft.selfThickness);
        values.push_back(static_cast<Scalar>(soft.selfCollisionRings));
        values.push_back(static_cast<Scalar>(soft.config.subSteps));
        values.push_back(soft.config.damping);
        for (int i = 0; i < soft.particleCount(); ++i)
        {
            const SoftParticle3& particle = soft.particle(i);
            values.push_back(particle.position[0]);
            values.push_back(particle.position[1]);
            values.push_back(particle.position[2]);
            values.push_back(particle.velocity[0]);
            values.push_back(particle.velocity[1]);
            values.push_back(particle.velocity[2]);
            values.push_back(particle.inverseMass);
        }
        for (int i = 0; i < soft.constraintCount(); ++i)
        {
            values.push_back(soft.distance(i).restLength);
            values.push_back(soft.distance(i).compliance);
        }
    });
    return values;
}

void requireBitIdentical(const std::vector<Scalar>& lhs, const std::vector<Scalar>& rhs)
{
    CRYO_REQUIRE(lhs.size() == rhs.size());
    for (std::size_t i = 0; i < lhs.size(); ++i)
    {
        CRYO_CHECK(std::memcmp(&lhs[i], &rhs[i], sizeof(Scalar)) == 0);
    }
}

/// 平铺在 y = 0.06 的软垫：makeLattice 铺在前两个轴（X-Y），这里把 Y 换到 Z 上放平。
SoftBody3 makeHorizontalCushion()
{
    SoftBody3 sheet = SoftBody3::makeLattice(Vec3(Scalar(-1.2), Scalar(0), Scalar(0)),
                                             Vec3(Scalar(2.4), Scalar(0.6), Scalar(0)), 9, 4, Scalar(2.4), Scalar(0));
    for (int i = 0; i < sheet.particleCount(); ++i)
    {
        const Vec3 p = sheet.particlePosition(i);
        sheet.setParticlePosition(i, Vec3(p.data[0], Scalar(0.06), p.data[1]));
    }
    // 自碰撞参数也入档：给个非默认值，签名比对才真的证明它被写进去又读回来
    sheet.selfThickness = Scalar(0.04);
    sheet.selfCollisionRings = 1;
    return sheet;
}

} // namespace

CRYO_TEST(World3Snapshot, RoundTripRestoresSimulation)
{
    Scene3 source;
    source.enableSleeping = false;
    makeGround(source);
    addSphere(source, Vec3(Scalar(0), Scalar(4), Scalar(0)), Scalar(0.5));
    addBox(source, Vec3(Scalar(1.5), Scalar(6), Scalar(Scalar(0.3))), Vec3(Scalar(0.4), Scalar(0.4), Scalar(0.4)));

    // 先跑一会儿，让存档里装的是"运动中"的状态而不是初始状态
    for (int i = 0; i < 90; ++i)
    {
        source.subStep(kStep);
    }

    std::vector<std::uint8_t> bytes;
    source.saveSnapshot(bytes);
    CRYO_CHECK(!bytes.empty());

    Scene3 restored;
    restored.enableSleeping = false;
    CRYO_REQUIRE(restored.loadSnapshot(bytes.data(), bytes.size()));
    CRYO_CHECK(restored.world().bodyCount() == source.world().bodyCount());

    // 从同一份存档出发各跑 120 步，位姿必须逐位相同
    for (int i = 0; i < 120; ++i)
    {
        source.subStep(kStep);
        restored.subStep(kStep);
    }

    const std::vector<Scalar> lhs = poseSignature(source);
    const std::vector<Scalar> rhs = poseSignature(restored);
    CRYO_REQUIRE(lhs.size() == rhs.size());
    for (std::size_t i = 0; i < lhs.size(); ++i)
    {
        CRYO_CHECK(std::memcmp(&lhs[i], &rhs[i], sizeof(Scalar)) == 0);
    }
}

CRYO_TEST(World3Snapshot, RejectsBadInput)
{
    Scene3 scene;
    makeGround(scene);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(Vec3(Scalar(0), Scalar(5), Scalar(0)));
    const BodyHandle body = scene.createBody(def);
    scene.setShape(body, Shape3::makeSphere(Scalar(0.5)));

    const std::uint8_t garbage[8] = {'x', 'x', 'x', 'x', 'x', 'x', 'x', 'x'};
    CRYO_CHECK(!scene.loadSnapshot(garbage, sizeof(garbage)));
    CRYO_CHECK(!scene.loadSnapshot(nullptr, 0));

    // 非空场景拒绝装载：不替调用方清场
    Scene3 other;
    std::vector<std::uint8_t> bytes;
    other.saveSnapshot(bytes);
    CRYO_CHECK(!scene.loadSnapshot(bytes.data(), bytes.size()));
}

CRYO_TEST(World3Snapshot, KeepsSensorsJointsAndMaterials)
{
    Scene3 source;
    source.enableSleeping = false;
    makeGround(source);

    BodyDef3 sensorDef;
    sensorDef.setType(BodyType::Static)
        .setPosition(Vec3(Scalar(0), Scalar(2), Scalar(0)))
        .setSensor(true)
        .setCollisionLayer(1u << 3, 0xFFFFFFFFu);
    const BodyHandle sensor = source.createBody(sensorDef);
    source.setShape(sensor, Shape3::makeBox(Vec3(Scalar(1), Scalar(0.2), Scalar(1))));

    const BodyHandle left = addSphere(source, Vec3(Scalar(-1), Scalar(4), Scalar(0)), Scalar(0.4));
    const BodyHandle right = addSphere(source, Vec3(Scalar(1), Scalar(4), Scalar(0)), Scalar(0.4));

    JointDef3 joint;
    joint.setBodies(left, right).setLength(Scalar(2));
    source.addJoint(joint);

    std::vector<std::uint8_t> bytes;
    source.saveSnapshot(bytes);

    Scene3 restored;
    restored.enableSleeping = false;
    CRYO_REQUIRE(restored.loadSnapshot(bytes.data(), bytes.size()));
    CRYO_CHECK(restored.jointCount() == 1);

    const Body3* sensorBody = restored.getBody(sensor);
    CRYO_REQUIRE(sensorBody != nullptr);
    CRYO_CHECK(sensorBody->isSensor);
    CRYO_CHECK(sensorBody->categoryBits == (1u << 3));

    for (int i = 0; i < 60; ++i)
    {
        source.subStep(kStep);
        restored.subStep(kStep);
    }
    const std::vector<Scalar> lhs = poseSignature(source);
    const std::vector<Scalar> rhs = poseSignature(restored);
    CRYO_REQUIRE(lhs.size() == rhs.size());
    for (std::size_t i = 0; i < lhs.size(); ++i)
    {
        CRYO_CHECK(std::memcmp(&lhs[i], &rhs[i], sizeof(Scalar)) == 0);
    }
}

CRYO_TEST(World3Snapshot, KeepsAngularJointAxesAndWeldPose)
{
    // 铰链轴、焊接的参考姿态都是"创建时算出来"的量：存档不带上它们，
    // 重新 load 时会按重建后的姿态再算一遍，两条轨迹立刻分叉。
    Scene3 source;
    source.enableSleeping = false;
    makeGround(source);

    BodyDef3 postDef;
    postDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(2), Scalar(0)));
    const BodyHandle post = source.createBody(postDef);
    source.setShape(post, Shape3::makeBox(Vec3(Scalar(0.1), Scalar(1), Scalar(0.1))));

    const BodyHandle door = addBox(source, Vec3(Scalar(1), Scalar(2), Scalar(0)),
                                   Vec3(Scalar(1), Scalar(1), Scalar(0.05)));
    JointDef3 hinge;
    hinge.type = JointType3::Revolute;
    hinge.bodyA = post;
    hinge.bodyB = door;
    hinge.localAnchorB = Vec3(Scalar(-1), Scalar(0), Scalar(0));
    hinge.setAxis(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    hinge.setLimit(Scalar(-1.2), Scalar(1.2));
    source.addJoint(hinge);

    // 焊接那一对带 0.3 rad 的初始倾斜，参考姿态取的就是这份倾斜
    const BodyHandle arm = addBox(source, Vec3(Scalar(0), Scalar(5), Scalar(2)),
                                  Vec3(Scalar(1), Scalar(0.1), Scalar(0.1)));
    source.getBody(arm)->transform.rotation =
        Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(0), Scalar(1)), Scalar(0.3));
    const BodyHandle anchor = addBox(source,
                                     Vec3(Scalar(0) - std::cos(Scalar(0.3)),
                                          Scalar(5) - std::sin(Scalar(0.3)), Scalar(2)),
                                     Vec3(Scalar(0.1), Scalar(0.1), Scalar(0.1)));

    JointDef3 weld;
    weld.type = JointType3::Weld;
    weld.bodyA = arm;
    weld.bodyB = anchor;
    weld.localAnchorA = Vec3(Scalar(-1), Scalar(0), Scalar(0));
    weld.localAnchorB = Vec3(Scalar(0), Scalar(0), Scalar(0));
    source.addJoint(weld);

    for (int i = 0; i < 60; ++i)
    {
        source.subStep(kStep);
    }

    std::vector<std::uint8_t> bytes;
    source.saveSnapshot(bytes);

    Scene3 restored;
    restored.enableSleeping = false;
    CRYO_REQUIRE(restored.loadSnapshot(bytes.data(), bytes.size()));
    CRYO_CHECK(restored.jointCount() == source.jointCount());

    for (int i = 0; i < 120; ++i)
    {
        source.subStep(kStep);
        restored.subStep(kStep);
    }

    const std::vector<Scalar> lhsPoses = poseSignature(source);
    const std::vector<Scalar> rhsPoses = poseSignature(restored);
    CRYO_REQUIRE(lhsPoses.size() == rhsPoses.size());
    for (std::size_t i = 0; i < lhsPoses.size(); ++i)
    {
        CRYO_CHECK(std::memcmp(&lhsPoses[i], &rhsPoses[i], sizeof(Scalar)) == 0);
    }
}

CRYO_TEST(World3Snapshot, RestoresSoftBodies)
{
    Scene3 source;
    source.enableSleeping = false;
    makeGround(source);

    // 软垫 + 一根垂着的绳：一个和落球有接触，一个只有自重，两种状态都得活下来
    source.addSoftBody(makeHorizontalCushion());
    source.addSoftBody(
        SoftBody3::makeRope(Vec3(Scalar(2.0), Scalar(3.0), Scalar(0)), Vec3(Scalar(2.0), Scalar(1.4), Scalar(0)), 6,
                            Scalar(1), Scalar(0)));

    // 0.5 kg 的轻球：密度算出来的球会重好几公斤，把 2.4 kg 的垫子直接压散
    MassData3 lightMass;
    lightMass.mass = Scalar(0.5);
    const Scalar inertia = Scalar(0.4) * Scalar(0.5) * Scalar(0.3) * Scalar(0.3);
    lightMass.localInertia = Inertia3::fromDiagonal(Vec3(inertia, inertia, inertia));
    BodyDef3 ballDef;
    ballDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(1.8), Scalar(0.3)))
        .setMassData(lightMass)
        .setMaterial(Scalar(0.6), Scalar(0));
    const BodyHandle ball = source.createBody(ballDef);
    source.setShape(ball, Shape3::makeSphere(Scalar(0.3)));

    // 跑到球已经压在软垫上、绳子也垂开了，存档装的是"运动中"的状态
    for (int i = 0; i < 240; ++i)
    {
        source.subStep(kStep);
    }
    CRYO_REQUIRE(source.softContactCount() > 0);

    std::vector<std::uint8_t> bytes;
    source.saveSnapshot(bytes);
    CRYO_REQUIRE(!bytes.empty());

    Scene3 restored;
    restored.enableSleeping = false;
    CRYO_REQUIRE(restored.loadSnapshot(bytes.data(), bytes.size()));
    CRYO_CHECK(restored.softBodyCount() == source.softBodyCount());

    // 接触半径、摩擦、柔度、粒子位置与速度都要逐位相同：差一个末位，后面的接触就会分叉
    requireBitIdentical(fullSignature(source), fullSignature(restored));

    for (int i = 0; i < 180; ++i)
    {
        source.subStep(kStep);
        restored.subStep(kStep);
    }
    requireBitIdentical(fullSignature(source), fullSignature(restored));
}
