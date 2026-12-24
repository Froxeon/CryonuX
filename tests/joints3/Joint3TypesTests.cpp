// 3D 三种新关节（Revolute / Prismatic / Weld）的行为用例：
// 铰链只能绕轴转、滑轨只能沿轴滑、焊接把锚点与相对姿态一起钉死。

#include <cmath>

#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

void run(Scene3& scene, Scalar seconds)
{
    const int steps = static_cast<int>(seconds / kStep);
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kStep);
    }
}

BodyHandle addStaticBox(Scene3& scene, const Vec3& position, const Vec3& halfExtents)
{
    const Shape3 shape = Shape3::makeBox(halfExtents);
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(position);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

BodyHandle addDynamicBox(Scene3& scene, const Vec3& position, const Vec3& halfExtents, Scalar density,
                         const Rotation3& rotation = Rotation3::identity())
{
    const Shape3 shape = Shape3::makeBox(halfExtents);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setRotation(rotation).setMassData(
        computeMass(shape, density));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 门框 + 门：铰点在世界 (0,2,0)，轴取 +Y，门中心在 x=+1。
struct HingeHandles
{
    BodyHandle post{};
    BodyHandle door{};
};

void buildHinge(Scene3& scene, HingeHandles& handles)
{
    scene.enableSleeping = false;
    scene.world().gravity = Vec3::zero();

    handles.post = addStaticBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)),
                                Vec3(Scalar(0.1), Scalar(1), Scalar(0.1)));
    handles.door = addDynamicBox(scene, Vec3(Scalar(1), Scalar(2), Scalar(0)),
                                 Vec3(Scalar(1), Scalar(1), Scalar(0.05)), Scalar(300));

    JointDef3 hinge;
    hinge.type = JointType3::Revolute;
    hinge.bodyA = handles.post;
    hinge.bodyB = handles.door;
    hinge.localAnchorA = Vec3(Scalar(0), Scalar(0), Scalar(0));
    hinge.localAnchorB = Vec3(Scalar(-1), Scalar(0), Scalar(0));
    hinge.setAxis(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    scene.addJoint(hinge);
}

Scalar anchorGap(const Scene3& scene, BodyHandle a, const Vec3& localA, BodyHandle b, const Vec3& localB)
{
    const Body3* bodyA = scene.getBody(a);
    const Body3* bodyB = scene.getBody(b);
    if (bodyA == nullptr || bodyB == nullptr)
    {
        return Scalar(1e9);
    }
    return distance(bodyA->transform.transformPoint(localA), bodyB->transform.transformPoint(localB));
}

} // namespace

CRYO_TEST(Joints3Types, HingeSwingsAboutItsAxisOnly)
{
    Scene3 scene;
    HingeHandles rig;
    buildHinge(scene, rig);

    // 绕轴给一个 2 rad/s 的自转，门应该绕着铰点转下去
    scene.getBody(rig.door)->angularVelocity = Angular3(Vec3(Scalar(0), Scalar(2), Scalar(0)));

    run(scene, Scalar(1));

    const Body3* door = scene.getBody(rig.door);
    CRYO_REQUIRE(door != nullptr);

    // 铰点没散
    CRYO_CHECK(anchorGap(scene, rig.post, Vec3(Scalar(0), Scalar(0), Scalar(0)), rig.door,
                         Vec3(Scalar(-1), Scalar(0), Scalar(0))) < Scalar(0.05));

    // 绕 +Y 转 2 rad 后，门的局部 x 轴转到 (cos2, 0, -sin2)：z 分量应该是负的
    const Vec3 doorAxis = door->transform.rotation.rotate(Vec3(Scalar(1), Scalar(0), Scalar(0)));
    CRYO_CHECK(doorAxis.data[2] < Scalar(-0.3));

    // 自转没有被吃掉，但按绕铰点的角动量分配换了个转速：
    // I_y = m(w²+d²)/12 = 40.1，力臂 r=1、m=120，ω' = I_y·ω/(I_y + m·r²) = 0.5
    CRYO_CHECK(std::fabs(door->angularVelocity.value.data[1] - Scalar(0.5)) < Scalar(0.05));
    CRYO_CHECK(std::fabs(door->angularVelocity.value.data[0]) < Scalar(0.05));
    CRYO_CHECK(std::fabs(door->angularVelocity.value.data[2]) < Scalar(0.05));
}

CRYO_TEST(Joints3Types, HingeLocksOffAxisRotation)
{
    Scene3 scene;
    HingeHandles rig;
    buildHinge(scene, rig);

    // 绕 Z（垂直于铰轴）给转速：这一圈自由度被锁死，门不该转起来
    scene.getBody(rig.door)->angularVelocity = Angular3(Vec3(Scalar(0), Scalar(0), Scalar(3)));

    run(scene, Scalar(1));

    const Body3* door = scene.getBody(rig.door);
    CRYO_REQUIRE(door != nullptr);

    const Vec3 doorAxis = door->transform.rotation.rotate(Vec3(Scalar(1), Scalar(0), Scalar(0)));
    // 铰点到门槛：轴线偏差就是绕 Z 转过的角度
    CRYO_CHECK(std::fabs(doorAxis.data[2]) < Scalar(0.05));
    CRYO_CHECK(std::fabs(door->angularVelocity.value.data[2]) < Scalar(0.05));
    CRYO_CHECK(anchorGap(scene, rig.post, Vec3(Scalar(0), Scalar(0), Scalar(0)), rig.door,
                         Vec3(Scalar(-1), Scalar(0), Scalar(0))) < Scalar(0.05));
}

CRYO_TEST(Joints3Types, PrismaticSlidesAlongAxisOnly)
{
    Scene3 scene;
    scene.enableSleeping = false;
    scene.world().gravity = Vec3::zero();

    const BodyHandle rail = addStaticBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)),
                                         Vec3(Scalar(0.2), Scalar(0.2), Scalar(0.2)));
    const BodyHandle slider = addDynamicBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)),
                                           Vec3(Scalar(0.2), Scalar(0.2), Scalar(0.2)), Scalar(500));

    JointDef3 joint;
    joint.type = JointType3::Prismatic;
    joint.bodyA = rail;
    joint.bodyB = slider;
    joint.localAnchorA = Vec3(Scalar(0), Scalar(0), Scalar(0));
    joint.localAnchorB = Vec3(Scalar(0), Scalar(0), Scalar(0));
    joint.setAxis(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    scene.addJoint(joint);

    // 斜着推 + 给一个自转：只有沿 Y 的平移该生效
    Body3* body = scene.getBody(slider);
    body->linearVelocity = Vec3(Scalar(2), Scalar(1), Scalar(0));
    body->angularVelocity = Angular3(Vec3(Scalar(0), Scalar(0), Scalar(3)));

    run(scene, Scalar(0.5));

    CRYO_REQUIRE(body != nullptr);
    CRYO_CHECK(std::fabs(body->transform.position.data[0]) < Scalar(0.05));  // 横向被锁
    CRYO_CHECK(std::fabs(body->transform.position.data[2]) < Scalar(0.05));
    CRYO_CHECK(body->transform.position.data[1] > Scalar(0.3));              // 沿轴滑出去了

    // 转动被彻底锁死：局部 x 轴仍指向世界 x
    const Vec3 axis = body->transform.rotation.rotate(Vec3(Scalar(1), Scalar(0), Scalar(0)));
    CRYO_CHECK(axis.data[0] > Scalar(0.99));
}

CRYO_TEST(Joints3Types, WeldHoldsAnchorAndRelativePose)
{
    Scene3 scene;
    scene.enableSleeping = false;

    // 底座摆在"已经倾了 0.2 rad 的臂"的真实锚点位置上，初始就没有约束误差；
    // 否则一上来要同时把 0.2 m 的位置差和 0.2 rad 的姿态差掰回去，测的就不是"焊接守不守"了。
    const Rotation3 tilt = Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(0), Scalar(1)), Scalar(0.2));
    const BodyHandle base = addStaticBox(
        scene, Vec3(Scalar(1) - std::cos(Scalar(0.2)), Scalar(3) - std::sin(Scalar(0.2)), Scalar(0)),
        Vec3(Scalar(0.2), Scalar(0.2), Scalar(0.2)));
    const BodyHandle arm = addDynamicBox(scene, Vec3(Scalar(1), Scalar(3), Scalar(0)),
                                         Vec3(Scalar(1), Scalar(0.1), Scalar(0.1)), Scalar(400), tilt);

    JointDef3 weld;
    weld.type = JointType3::Weld;
    weld.bodyA = base;
    weld.bodyB = arm;
    weld.localAnchorA = Vec3(Scalar(0), Scalar(0), Scalar(0));
    weld.localAnchorB = Vec3(Scalar(-1), Scalar(0), Scalar(0));  // 臂的左端，和底座锚点重合
    scene.addJoint(weld);

    Body3* body = scene.getBody(arm);
    body->angularVelocity = Angular3(Vec3(Scalar(2), Scalar(0), Scalar(0)));

    run(scene, Scalar(2));

    CRYO_REQUIRE(body != nullptr);

    // 重力一直拉着，焊接不能让锚点跑掉
    CRYO_CHECK(anchorGap(scene, base, Vec3(Scalar(0), Scalar(0), Scalar(0)), arm,
                         Vec3(Scalar(-1), Scalar(0), Scalar(0))) < Scalar(0.05));

    // 相对姿态冻结在创建时刻：0.2 rad 的倾斜还在，多余的自转被吃掉
    const Vec3 up = body->transform.rotation.rotate(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    CRYO_CHECK(std::fabs(up.data[0] + Scalar(0.198)) < Scalar(0.05));
    CRYO_CHECK(std::fabs(body->angularVelocity.value.data[0]) < Scalar(0.05));
}
