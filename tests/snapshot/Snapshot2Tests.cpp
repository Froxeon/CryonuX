#include <cstring>
#include <vector>

#include "cryo/collision/Shape.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

void makeGround(Scene2& scene)
{
    BodyDef2 def;
    def.setType(BodyType::Static).setPosition(Vec2(Scalar(0), Scalar(-0.5)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(Scalar(10), Scalar(0.5)));
}

BodyHandle addBox(Scene2& scene, const Vec2& position, Scalar halfWidth, Scalar halfHeight)
{
    const Shape shape = Shape::makeBox(halfWidth, halfHeight);
    BodyDef2 def;
    def.setType(BodyType::Dynamic)
        .setPosition(position)
        .setMassData(boxMassData2D(Scalar(2) * halfWidth, Scalar(2) * halfHeight, Scalar(300)))
        .setMaterial(Scalar(0.5), Scalar(0.2));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

BodyHandle addDisc(Scene2& scene, const Vec2& position, Scalar radius)
{
    const Shape shape = Shape::makeCircle(radius);
    BodyDef2 def;
    def.setType(BodyType::Dynamic)
        .setPosition(position)
        .setMassData(discMassData2D(radius, Scalar(300)))
        .setMaterial(Scalar(0.4), Scalar(0.3));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 位姿 + 速度的逐位签名：只比位姿的话，速度错了要等好几步才显形。
std::vector<Scalar> stateSignature(const Scene2& scene)
{
    std::vector<Scalar> values;
    scene.world().forEachBody([&](const Body2& body) {
        values.push_back(body.transform.position.data[0]);
        values.push_back(body.transform.position.data[1]);
        values.push_back(body.transform.rotation.angle);
        values.push_back(body.linearVelocity.data[0]);
        values.push_back(body.linearVelocity.data[1]);
        values.push_back(body.angularVelocity.value);
    });
    return values;
}

/// 刚体 + 软体的全量签名：软体的粒子位置/速度也进去，因为它们是"状态"而不是派生量。
std::vector<Scalar> fullSignature(const Scene2& scene)
{
    std::vector<Scalar> values = stateSignature(scene);
    scene.softBodies().forEach([&values](const SoftBody2& soft) {
        values.push_back(soft.contactRadius);
        values.push_back(soft.friction);
        values.push_back(soft.contactMaxVelocity);
        values.push_back(soft.selfThickness);
        values.push_back(static_cast<Scalar>(soft.selfCollisionRings));
        values.push_back(static_cast<Scalar>(soft.config.subSteps));
        values.push_back(soft.config.damping);
        for (int i = 0; i < soft.particleCount(); ++i)
        {
            const SoftParticle2& particle = soft.particle(i);
            values.push_back(particle.position.data[0]);
            values.push_back(particle.position.data[1]);
            values.push_back(particle.velocity.data[0]);
            values.push_back(particle.velocity.data[1]);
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

} // namespace

CRYO_TEST(World2Snapshot, RoundTripRestoresSimulation)
{
    Scene2 source;
    source.enableSleeping = false;
    makeGround(source);
    addBox(source, Vec2(Scalar(0), Scalar(4)), Scalar(0.5), Scalar(0.5));
    addBox(source, Vec2(Scalar(1.2), Scalar(6)), Scalar(0.4), Scalar(0.3));
    addDisc(source, Vec2(Scalar(-2), Scalar(5)), Scalar(0.45));
    addDisc(source, Vec2(Scalar(2.5), Scalar(8)), Scalar(0.3));

    // 先跑一会儿，让存档装的是"运动中"的状态
    for (int i = 0; i < 90; ++i)
    {
        source.subStep(kStep);
    }

    std::vector<std::uint8_t> bytes;
    source.saveSnapshot(bytes);
    CRYO_REQUIRE(!bytes.empty());

    Scene2 restored;
    restored.enableSleeping = false;
    CRYO_REQUIRE(restored.loadSnapshot(bytes.data(), bytes.size()));
    CRYO_CHECK(restored.bodyCount() == source.bodyCount());

    // 刚读回来的状态必须已经逐位相同，不能"跑几步才收敛"
    requireBitIdentical(stateSignature(source), stateSignature(restored));

    for (int i = 0; i < 120; ++i)
    {
        source.subStep(kStep);
        restored.subStep(kStep);
    }
    requireBitIdentical(stateSignature(source), stateSignature(restored));
}

CRYO_TEST(World2Snapshot, RestoresSoftBodies)
{
    Scene2 source;
    source.enableSleeping = false;
    makeGround(source);

    // 软垫 + 一根垂着的绳：一个和落箱有接触，一个只有自重，两种状态都得活下来
    SoftBody2 cushion = SoftBody2::makeLattice(Vec2(Scalar(-1.4), Scalar(0.06)), Vec2(Scalar(2.8), Scalar(0.8)), 11, 6,
                                               Scalar(6), Scalar(1e-3));
    // 自碰撞参数也入档：给个非默认值，签名比对才真的证明它被写进去又读回来
    cushion.selfThickness = Scalar(0.04);
    cushion.selfCollisionRings = 1;
    source.addSoftBody(cushion);
    source.addSoftBody(
        SoftBody2::makeRope(Vec2(Scalar(2.0), Scalar(3.0)), Vec2(Scalar(2.0), Scalar(1.4)), 6, Scalar(1), Scalar(0)));
    // 3 kg 的轻箱：密度算出来的箱子有上百公斤，会把 6 kg 的垫子直接压散
    MassData2 lightMass;
    lightMass.mass = Scalar(3);
    lightMass.localInertia = Inertia2::fromValue(Scalar(3) * (Scalar(0.36) + Scalar(0.36)) / Scalar(12));
    BodyDef2 boxDef;
    boxDef.setType(BodyType::Dynamic)
        .setPosition(Vec2(Scalar(0), Scalar(1.8)))
        .setMassData(lightMass)
        .setMaterial(Scalar(0.6), Scalar(0));
    const BodyHandle box = source.createBody(boxDef);
    source.setShape(box, Shape::makeBox(Scalar(0.3), Scalar(0.3)));

    // 跑到箱子已经压在软垫上、绳子也垂开了，存档装的是"运动中"的状态
    for (int i = 0; i < 240; ++i)
    {
        source.subStep(kStep);
    }
    CRYO_REQUIRE(source.softContactCount() > 0);

    std::vector<std::uint8_t> bytes;
    source.saveSnapshot(bytes);
    CRYO_REQUIRE(!bytes.empty());

    Scene2 restored;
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

CRYO_TEST(World2Snapshot, RejectsBadInput)
{
    Scene2 scene;
    makeGround(scene);
    addBox(scene, Vec2(Scalar(0), Scalar(5)), Scalar(0.5), Scalar(0.5));

    const std::uint8_t garbage[8] = {'x', 'x', 'x', 'x', 'x', 'x', 'x', 'x'};
    CRYO_CHECK(!scene.loadSnapshot(garbage, sizeof(garbage)));
    CRYO_CHECK(!scene.loadSnapshot(nullptr, 0));

    // 非空场景拒绝装载：不替调用方清场
    Scene2 other;
    std::vector<std::uint8_t> bytes;
    other.saveSnapshot(bytes);
    CRYO_CHECK(!scene.loadSnapshot(bytes.data(), bytes.size()));
}

CRYO_TEST(World2Snapshot, KeepsSensorsJointsAndMaterials)
{
    Scene2 source;
    source.enableSleeping = false;
    makeGround(source);

    BodyDef2 sensorDef;
    sensorDef.setType(BodyType::Static)
        .setPosition(Vec2(Scalar(0), Scalar(2)))
        .setSensor(true)
        .setCollisionLayer(1u << 3, 0xFFFFFFFFu);
    const BodyHandle sensor = source.createBody(sensorDef);
    source.setShape(sensor, Shape::makeBox(Scalar(1), Scalar(0.2)));

    const BodyHandle left = addBox(source, Vec2(Scalar(-1), Scalar(4)), Scalar(0.4), Scalar(0.4));
    const BodyHandle right = addBox(source, Vec2(Scalar(1), Scalar(4)), Scalar(0.4), Scalar(0.4));

    JointDef2 joint;
    joint.setBodies(left, right).setLength(Scalar(2));
    joint.enableLimit = true;
    joint.lowerLimit = Scalar(-0.4);
    joint.upperLimit = Scalar(0.4);
    joint.enableMotor = true;
    joint.motorSpeed = Scalar(1.5);
    joint.motorForce = Scalar(20);
    source.addJoint(joint);

    std::vector<std::uint8_t> bytes;
    source.saveSnapshot(bytes);

    Scene2 restored;
    restored.enableSleeping = false;
    CRYO_REQUIRE(restored.loadSnapshot(bytes.data(), bytes.size()));
    CRYO_CHECK(restored.jointCount() == 1);

    const Body2* sensorBody = restored.getBody(sensor);
    CRYO_REQUIRE(sensorBody != nullptr);
    CRYO_CHECK(sensorBody->isSensor);
    CRYO_CHECK(sensorBody->categoryBits == (1u << 3));
    CRYO_CHECK(restored.getShape(sensor) != nullptr);
    CRYO_REQUIRE(restored.getShape(sensor)->type == ShapeType::Polygon);
    CRYO_CHECK(restored.getShape(sensor)->polygon.count == 4);

    // 关节的限位/马达参数也要活下来
    bool foundJoint = false;
    bool limitSaved = false;
    bool motorSaved = false;
    restored.joints().forEach([&](const Joint2& candidate) {
        foundJoint = true;
        limitSaved = candidate.enableLimit;
        motorSaved = candidate.enableMotor;
    });
    CRYO_REQUIRE(foundJoint);
    CRYO_CHECK(limitSaved);
    CRYO_CHECK(motorSaved);

    for (int i = 0; i < 60; ++i)
    {
        source.subStep(kStep);
        restored.subStep(kStep);
    }
    requireBitIdentical(stateSignature(source), stateSignature(restored));
}

CRYO_TEST(World2Snapshot, PreservesPolygonVerticesExactly)
{
    Scene2 source;
    const Scalar points[6] = {Scalar(0), Scalar(0.6), Scalar(0.5), Scalar(-0.3), Scalar(-0.5), Scalar(-0.3)};
    Vec2 vertices[3];
    for (int i = 0; i < 3; ++i)
    {
        vertices[i] = Vec2(points[i * 2], points[i * 2 + 1]);
    }
    BodyDef2 def;
    def.setType(BodyType::Dynamic)
        .setPosition(Vec2(Scalar(3), Scalar(3)))
        .setMassData(boxMassData2D(Scalar(1), Scalar(1), Scalar(200)));
    const BodyHandle handle = source.createBody(def);
    source.setShape(handle, Shape::makePolygon(vertices, 3));

    std::vector<std::uint8_t> bytes;
    source.saveSnapshot(bytes);

    Scene2 restored;
    CRYO_REQUIRE(restored.loadSnapshot(bytes.data(), bytes.size()));
    const Shape* before = source.getShape(handle);
    const Shape* after = restored.getShape(handle);
    CRYO_REQUIRE(before != nullptr && after != nullptr);
    CRYO_REQUIRE(after->polygon.count == before->polygon.count);
    for (int i = 0; i < before->polygon.count; ++i)
    {
        CRYO_CHECK(std::memcmp(before->polygon.vertices[i].data, after->polygon.vertices[i].data,
                              sizeof(Scalar) * 2) == 0);
        CRYO_CHECK(std::memcmp(before->polygon.normals[i].data, after->polygon.normals[i].data,
                              sizeof(Scalar) * 2) == 0);
    }
    CRYO_CHECK(std::memcmp(&before->polygon.boundRadius, &after->polygon.boundRadius, sizeof(Scalar)) == 0);
}
