// 3D 关节的限位与马达：铰链的转角区间、滑轨的行程区间，以及马达把两端拉到目标相对速度。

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

BodyHandle addDynamicBox(Scene3& scene, const Vec3& position, const Vec3& halfExtents, Scalar density)
{
    const Shape3 shape = Shape3::makeBox(halfExtents);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(computeMass(shape, density));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 两体绕 joint 轴的相对转角（rad），与求解器里的 jointAxisMeasure 同一口径。
Scalar twistAngle(const Scene3& scene, BodyHandle a, BodyHandle b, const Vec3& localAxis)
{
    const Body3* bodyA = scene.getBody(a);
    const Body3* bodyB = scene.getBody(b);
    if (bodyA == nullptr || bodyB == nullptr)
    {
        return Scalar(0);
    }
    const Rotation3 relative = bodyA->transform.rotation.inverse() * bodyB->transform.rotation;
    const Quat<Scalar>& q = relative.q;
    const Scalar sign = q.w < Scalar(0) ? Scalar(-1) : Scalar(1);
    const Vec3 vector(q.x * sign, q.y * sign, q.z * sign);
    return Scalar(2) * std::atan2(dot(vector, localAxis), q.w * sign);
}

/// 两体沿世界轴的相对位移（m），锚点取两体的质心。
Scalar axisTranslation(const Scene3& scene, BodyHandle a, BodyHandle b, const Vec3& axis)
{
    const Body3* bodyA = scene.getBody(a);
    const Body3* bodyB = scene.getBody(b);
    if (bodyA == nullptr || bodyB == nullptr)
    {
        return Scalar(0);
    }
    return dot(bodyB->transform.position - bodyA->transform.position, axis);
}

/// 门框 + 门：铰点在原点，轴取 +Z，门中心在 x=+1，重力正好把门往下拽。
struct HingeRig
{
    BodyHandle post{};
    BodyHandle door{};
};

void buildHinge(Scene3& scene, HingeRig& rig)
{
    scene.enableSleeping = false;
    rig.post = addStaticBox(scene, Vec3(Scalar(0), Scalar(0), Scalar(0)),
                            Vec3(Scalar(0.1), Scalar(0.1), Scalar(0.1)));
    rig.door = addDynamicBox(scene, Vec3(Scalar(1), Scalar(0), Scalar(0)),
                             Vec3(Scalar(1), Scalar(0.1), Scalar(0.1)), Scalar(400));
}

} // namespace

CRYO_TEST(Joints3Limit, HingeStopsAtLowerLimit)
{
    Scene3 scene;
    HingeRig rig;
    buildHinge(scene, rig);

    JointDef3 hinge;
    hinge.type = JointType3::Revolute;
    hinge.bodyA = rig.post;
    hinge.bodyB = rig.door;
    hinge.localAnchorB = Vec3(Scalar(-1), Scalar(0), Scalar(0));
    hinge.setAxis(Vec3(Scalar(0), Scalar(0), Scalar(1)));
    hinge.setLimit(Scalar(-0.4), Scalar(0.4));
    scene.addJoint(hinge);

    run(scene, Scalar(2));

    // 门被重力往下拽，转角该停在 -0.4 附近而不是一直转下去
    const Scalar angle = twistAngle(scene, rig.post, rig.door, Vec3(Scalar(0), Scalar(0), Scalar(1)));
    CRYO_CHECK(angle > Scalar(-0.45));
    CRYO_CHECK(angle < Scalar(-0.3));
    CRYO_CHECK(std::fabs(scene.getBody(rig.door)->angularVelocity.value.data[2]) < Scalar(0.1));
}

CRYO_TEST(Joints3Limit, HingeMotorDrivesToSpeed)
{
    Scene3 scene;
    HingeRig rig;
    buildHinge(scene, rig);
    scene.world().gravity = Vec3::zero();

    JointDef3 hinge;
    hinge.type = JointType3::Revolute;
    hinge.bodyA = rig.post;
    hinge.bodyB = rig.door;
    hinge.localAnchorB = Vec3(Scalar(-1), Scalar(0), Scalar(0));
    hinge.setAxis(Vec3(Scalar(0), Scalar(0), Scalar(1)));
    hinge.setMotor(Scalar(3), Scalar(2000));
    scene.addJoint(hinge);

    run(scene, Scalar(1));

    const Scalar omega = scene.getBody(rig.door)->angularVelocity.value.data[2];
    CRYO_CHECK(std::fabs(omega - Scalar(3)) < Scalar(0.15));

    const Scalar angle = twistAngle(scene, rig.post, rig.door, Vec3(Scalar(0), Scalar(0), Scalar(1)));
    CRYO_CHECK(angle > Scalar(2.7));
    CRYO_CHECK(angle < Scalar(3.3));
}

CRYO_TEST(Joints3Limit, PrismaticStopsAtLowerLimit)
{
    Scene3 scene;
    scene.enableSleeping = false;

    const BodyHandle rail = addStaticBox(scene, Vec3::zero(), Vec3(Scalar(0.1), Scalar(0.1), Scalar(0.1)));
    const BodyHandle slider = addDynamicBox(scene, Vec3::zero(), Vec3(Scalar(0.2), Scalar(0.2), Scalar(0.2)),
                                            Scalar(500));

    JointDef3 joint;
    joint.type = JointType3::Prismatic;
    joint.bodyA = rail;
    joint.bodyB = slider;
    joint.setAxis(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    joint.setLimit(Scalar(-0.6), Scalar(0.6));
    scene.addJoint(joint);

    run(scene, Scalar(2));

    // 滑块在重力下沿轴下滑，行程该停在 -0.6
    const Scalar translation = axisTranslation(scene, rail, slider, Vec3(Scalar(0), Scalar(1), Scalar(0)));
    CRYO_CHECK(translation > Scalar(-0.65));
    CRYO_CHECK(translation < Scalar(-0.5));
}

CRYO_TEST(Joints3Limit, PrismaticMotorDrivesToSpeed)
{
    Scene3 scene;
    scene.enableSleeping = false;
    scene.world().gravity = Vec3::zero();

    const BodyHandle rail = addStaticBox(scene, Vec3::zero(), Vec3(Scalar(0.1), Scalar(0.1), Scalar(0.1)));
    const BodyHandle slider = addDynamicBox(scene, Vec3::zero(), Vec3(Scalar(0.2), Scalar(0.2), Scalar(0.2)),
                                            Scalar(500));

    JointDef3 joint;
    joint.type = JointType3::Prismatic;
    joint.bodyA = rail;
    joint.bodyB = slider;
    joint.setAxis(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    joint.setMotor(Scalar(2), Scalar(800));
    scene.addJoint(joint);

    run(scene, Scalar(1));

    const Body3* body = scene.getBody(slider);
    CRYO_CHECK(std::fabs(body->linearVelocity.data[1] - Scalar(2)) < Scalar(0.2));
    CRYO_CHECK(axisTranslation(scene, rail, slider, Vec3(Scalar(0), Scalar(1), Scalar(0))) > Scalar(1.7));
}
