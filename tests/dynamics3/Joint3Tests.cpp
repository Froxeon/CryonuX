#include "cryo/dynamics/Joint3.h"
#include "support/TestFramework.h"

using namespace cryo;

CRYO_TEST(Dynamics3Joint, CreateGetDestroy)
{
    JointSet3 joints;

    JointDef3 def;
    def.type = JointType3::Spherical;
    def.bodyA = BodyHandle{0, 1};
    def.bodyB = BodyHandle{1, 1};
    def.length = Scalar(2);

    const JointHandle handle = joints.create(def);
    CRYO_CHECK(joints.liveCount() == 1);

    const Joint3* joint = joints.get(handle);
    CRYO_REQUIRE(joint != nullptr);
    CRYO_CHECK(joint->type == JointType3::Spherical);
    CRYO_CHECK(joint->bodyA.index == 0);

    CRYO_CHECK(joints.destroy(handle));
    CRYO_CHECK(joints.liveCount() == 0);
    CRYO_CHECK(joints.get(handle) == nullptr);
}

CRYO_TEST(Dynamics3Joint, ReuseBumpsGeneration)
{
    JointSet3 joints;
    JointDef3 def;
    def.bodyA = BodyHandle{0, 1};
    def.bodyB = BodyHandle{1, 1};

    const JointHandle first = joints.create(def);
    CRYO_CHECK(joints.destroy(first));
    const JointHandle second = joints.create(def);

    // 槽位复用，但代际必须变：旧 handle 不能命中新关节
    CRYO_CHECK(first.index == second.index);
    CRYO_CHECK(first.generation != second.generation);
    CRYO_CHECK(joints.get(first) == nullptr);
    CRYO_CHECK(joints.get(second) != nullptr);
}

CRYO_TEST(Dynamics3Joint, DestroyReferencingBody)
{
    JointSet3 joints;
    JointDef3 def;
    def.bodyA = BodyHandle{0, 1};
    def.bodyB = BodyHandle{1, 1};
    joints.create(def);
    joints.create(def);

    CRYO_CHECK(joints.destroyReferencing(BodyHandle{1, 1}) == 2);
    CRYO_CHECK(joints.liveCount() == 0);
}
