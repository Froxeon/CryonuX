#include <cstring>
#include <vector>

#include "cryo/collision3/Shape3.h"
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
