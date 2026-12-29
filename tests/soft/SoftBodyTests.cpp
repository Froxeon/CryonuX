// XPBD 软体：绳索与点阵的收敛、钉死点、柔度、确定性与场景接入。
// 断言都取"物理上必须成立"的量（静止长度、下垂方向、对称性），不钉具体数值。

#include <cmath>
#include <cstring>
#include <vector>

#include "cryo/debug/DebugDraw.h"
#include "cryo/soft/SoftBody2.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

const Vec2 kGravity(0, Scalar(-9.81));
const Scalar kStep = Scalar(1) / Scalar(120);

void run(SoftBody2& body, int steps, const Vec2& gravity = kGravity)
{
    for (int i = 0; i < steps; ++i)
    {
        body.step(kStep, gravity);
    }
}

struct RecordingSink2 final : DebugDrawSink2
{
    int lines{0};
    int points{0};

    void line(const Vec2&, const Vec2&, DebugColor) override { ++lines; }
    void point(const Vec2&, Scalar, DebugColor) override { ++points; }
};

} // namespace

CRYO_TEST(SoftBody, PinnedParticleNeverMoves)
{
    SoftBody2 rope = SoftBody2::makeRope(Vec2(0, Scalar(5)), Vec2(0, Scalar(2)), 7, Scalar(2));
    const Vec2 anchor = rope.particlePosition(0);
    CRYO_CHECK(rope.isPinned(0));
    CRYO_CHECK(!rope.isPinned(1));

    run(rope, 240);

    // 钉死点的位置必须逐位不变：它连位置积分都不参与
    CRYO_CHECK(rope.particlePosition(0) == anchor);
    CRYO_CHECK(rope.particleVelocity(0) == Vec2(Scalar(0), Scalar(0)));
}

CRYO_TEST(SoftBody, RopeHangsAtRestLength)
{
    SoftBody2 rope = SoftBody2::makeRope(Vec2(0, Scalar(5)), Vec2(0, Scalar(2)), 11, Scalar(2));
    const Scalar segment = Scalar(0.3);

    run(rope, 480);

    // 刚性杆在重力下仍然守住静止长度：相对拉伸不超过 3%
    CRYO_CHECK(rope.maxStretch() < Scalar(0.03));

    // 下垂：最后一节应该在首端下面整条绳长左右，而不是被拉长或缩成一团
    const Scalar length = rope.particleCount() > 1 ? Scalar(rope.particleCount() - 1) * segment : Scalar(0);
    const Scalar drop = rope.particlePosition(0).data[1] - rope.particlePosition(rope.particleCount() - 1).data[1];
    CRYO_CHECK(drop > length * Scalar(0.97));
    CRYO_CHECK(drop < length * Scalar(1.04));

    // 直线悬挂不该自己荡起来
    CRYO_CHECK(std::fabs(rope.particlePosition(rope.particleCount() - 1).data[0]) < Scalar(0.02));
}

CRYO_TEST(SoftBody, ComplianceSoftensTheRope)
{
    SoftBody2 stiff = SoftBody2::makeRope(Vec2(0, Scalar(5)), Vec2(0, Scalar(2)), 11, Scalar(4), Scalar(0));
    SoftBody2 soft = SoftBody2::makeRope(Vec2(0, Scalar(5)), Vec2(0, Scalar(2)), 11, Scalar(4), Scalar(5e-3));

    run(stiff, 480);
    run(soft, 480);

    // compliance 大了就该更松：同一个载荷下相对拉伸明显更大
    CRYO_CHECK(soft.maxStretch() > stiff.maxStretch() * Scalar(1.5));

    // 但仍然是有限变形：compliance · 载荷 ≈ 弹簧伸长的量级，不该失控
    CRYO_CHECK(soft.maxStretch() < Scalar(1.2));
}

CRYO_TEST(SoftBody, LatticeStaysStillWithoutGravity)
{
    SoftBody2 lattice =
        SoftBody2::makeLattice(Vec2(Scalar(-1), Scalar(0)), Vec2(Scalar(2), Scalar(1)), 5, 4, Scalar(3));

    std::vector<Vec2> before;
    for (int i = 0; i < lattice.particleCount(); ++i)
    {
        before.push_back(lattice.particlePosition(i));
    }

    run(lattice, 120, Vec2(0, 0));

    // 没有外力、初速为零：距离约束本来就已经满足，位置必须一步不动
    for (int i = 0; i < lattice.particleCount(); ++i)
    {
        CRYO_CHECK(distanceSquared(lattice.particlePosition(i), before[static_cast<std::size_t>(i)]) < Scalar(1e-10));
    }
    CRYO_CHECK(lattice.kineticEnergy() < Scalar(1e-8));
}

CRYO_TEST(SoftBody, LatticeHangsFromPinnedTopRow)
{
    const int cols = 5;
    const int rows = 4;
    SoftBody2 lattice =
        SoftBody2::makeLattice(Vec2(Scalar(-1), Scalar(0)), Vec2(Scalar(2), Scalar(1)), cols, rows, Scalar(3),
                               Scalar(0), /*pinTopRow=*/true);

    CRYO_CHECK(lattice.particleCount() == cols * rows);
    // 结构杆 + 双对角剪杆 + 隔点弯曲杆，一定比"每个点至少两根"多得多
    CRYO_CHECK(lattice.constraintCount() > cols * rows);

    const Scalar topY = lattice.particlePosition(cols * (rows - 1)).data[1];

    run(lattice, 480);

    // 顶行钉死、下面三排往下挂，但整块不会散架也不会被压扁
    CRYO_CHECK(lattice.maxStretch() < Scalar(0.12));
    const Scalar bottomY = lattice.particlePosition(0).data[1];
    CRYO_CHECK(bottomY < topY - Scalar(0.6));
    CRYO_CHECK(bottomY > topY - Scalar(1.6));

    // 左右对称：镜像点的 x 应当互为相反数（迟滞、顺序都不该引入偏置）
    for (int row = 0; row < rows; ++row)
    {
        for (int column = 0; column < cols / 2; ++column)
        {
            const Vec2 left = lattice.particlePosition(row * cols + column);
            const Vec2 right = lattice.particlePosition(row * cols + (cols - 1 - column));
            CRYO_CHECK(std::fabs(left.data[0] + right.data[0]) < Scalar(0.02));
            CRYO_CHECK(std::fabs(left.data[1] - right.data[1]) < Scalar(0.02));
        }
    }
}

CRYO_TEST(SoftBody, SameSetupGivesSameResult)
{
    const auto runOnce = []() {
        SoftBody2 lattice =
            SoftBody2::makeLattice(Vec2(Scalar(-1), Scalar(0)), Vec2(Scalar(2), Scalar(1)), 5, 4, Scalar(3),
                                   Scalar(1e-4), true);
        lattice.setParticleVelocity(1, Vec2(Scalar(1), Scalar(0)));
        run(lattice, 200);
        std::vector<Vec2> positions;
        for (int i = 0; i < lattice.particleCount(); ++i)
        {
            positions.push_back(lattice.particlePosition(i));
        }
        return positions;
    };

    const std::vector<Vec2> first = runOnce();
    const std::vector<Vec2> second = runOnce();

    CRYO_REQUIRE(first.size() == second.size());
    for (std::size_t i = 0; i < first.size(); ++i)
    {
        // 同一输入、同一顺序 → 逐位相同，不需要容差
        CRYO_CHECK(first[i] == second[i]);
    }
}

CRYO_TEST(SoftBody, SceneStepsSoftBodies)
{
    Scene2 scene;
    SoftBody2 rope = SoftBody2::makeRope(Vec2(0, Scalar(3)), Vec2(0, Scalar(1)), 6, Scalar(1));
    const SoftBodyHandle handle = scene.addSoftBody(rope);
    CRYO_CHECK(handle.isValid());
    CRYO_CHECK(scene.softBodyCount() == 1);
    CRYO_CHECK(scene.getSoftBody(handle) != nullptr);

    const Vec2 start = scene.getSoftBody(handle)->particlePosition(5);
    for (int i = 0; i < 120; ++i)
    {
        scene.subStep(kStep);
    }

    const SoftBody2* stepped = scene.getSoftBody(handle);
    CRYO_REQUIRE(stepped != nullptr);
    // 场景的重力把它往下拉，钉死点不动
    CRYO_CHECK(stepped->particlePosition(5).data[1] < start.data[1]);
    CRYO_CHECK(stepped->particlePosition(0) == rope.particlePosition(0));
    CRYO_CHECK(scene.softBodyMaxStretch() < Scalar(0.05));

    CRYO_CHECK(scene.destroySoftBody(handle));
    CRYO_CHECK(scene.softBodyCount() == 0);
    CRYO_CHECK(scene.getSoftBody(handle) == nullptr);

    // 旧句柄不能再删第二次，也不能通过它拿到软体
    CRYO_CHECK(!scene.destroySoftBody(handle));
}

CRYO_TEST(SoftBody, PinAfterBuildingHoldsTheCorner)
{
    const int cols = 5;
    const int rows = 4;
    SoftBody2 lattice =
        SoftBody2::makeLattice(Vec2(Scalar(-1), Scalar(0)), Vec2(Scalar(2), Scalar(1)), cols, rows, Scalar(2));

    const int left = (rows - 1) * cols;
    const int right = (rows - 1) * cols + (cols - 1);
    lattice.pin(left);
    lattice.pin(right);
    const Vec2 leftAnchor = lattice.particlePosition(left);
    const Vec2 rightAnchor = lattice.particlePosition(right);

    run(lattice, 240);

    CRYO_CHECK(lattice.particlePosition(left) == leftAnchor);
    CRYO_CHECK(lattice.particlePosition(right) == rightAnchor);
    // 只钉两角：中间被自重拽下去，最低一排掉到两角连线以下
    CRYO_CHECK(lattice.particlePosition(cols / 2).data[1] < leftAnchor.data[1] - Scalar(0.3));

    // 放开一个角，它就跟另一角一起往中间收
    lattice.unpin(right, Scalar(0.1));
    CRYO_CHECK(!lattice.isPinned(right));
    run(lattice, 240);
    CRYO_CHECK(lattice.particlePosition(right).data[1] < rightAnchor.data[1] - Scalar(0.05));
    CRYO_CHECK(lattice.particlePosition(left) == leftAnchor);
}

CRYO_TEST(SoftBody, DebugDrawCoversEveryParticleAndLink)
{
    Scene2 scene;
    SoftBody2 lattice =
        SoftBody2::makeLattice(Vec2(Scalar(-1), Scalar(0)), Vec2(Scalar(2), Scalar(1)), 4, 3, Scalar(2),
                               Scalar(0), true);
    const int particleCount = lattice.particleCount();
    const int constraintCount = lattice.constraintCount();
    const SoftBodyHandle handle = scene.addSoftBody(lattice);
    CRYO_REQUIRE(scene.getSoftBody(handle) != nullptr);

    RecordingSink2 sink;
    scene.debugDraw(sink, DebugDrawFlags::SoftBodies);

    CRYO_CHECK(sink.lines == constraintCount);
    CRYO_CHECK(sink.points == particleCount);

    // 不带这个标志就一条也不画
    RecordingSink2 quiet;
    scene.debugDraw(quiet, DebugDrawFlags::Shapes);
    CRYO_CHECK(quiet.lines == 0);
    CRYO_CHECK(quiet.points == 0);
}

CRYO_TEST(SoftBody3Draft, RopeAndSheetRunInThreeDimensions)
{
    // 同一份求解代码，换个 Vec 就是 3D：这里只验"模板真的能在 3D 实例化并跑对"，
    // 3D 与刚体的接触要等 SoftRigidCoupling3，不在这一条里。
    SoftBody<3> rope = SoftBody<3>::makeRope(Vec3(Scalar(0), Scalar(5), Scalar(2)), Vec3(Scalar(0), Scalar(2), Scalar(2)), 7,
                                             Scalar(2));
    const Scalar anchorY = rope.particlePosition(0).data[1];
    const Scalar planeZ = rope.particlePosition(0).data[2];
    CRYO_CHECK(rope.isPinned(0));

    for (int i = 0; i < 240; ++i)
    {
        rope.step(kStep, Vec3(Scalar(0), Scalar(-9.81), Scalar(0)));
    }

    // 钉死端一动不动，其余粒子在重力下垂下来，且始终留在 z = 2 的竖直平面里
    CRYO_CHECK(std::fabs(rope.particlePosition(0).data[1] - anchorY) < Scalar(1e-6));
    for (int i = 1; i < rope.particleCount(); ++i)
    {
        CRYO_CHECK(rope.particlePosition(i).data[1] < anchorY);
        CRYO_CHECK(std::fabs(rope.particlePosition(i).data[2] - planeZ) < Scalar(1e-6));
    }
    CRYO_CHECK(rope.maxStretch() < Scalar(0.05));

    // 3D 点阵就是一张平铺的布：四角钉死，中间被自重压下去
    SoftBody<3> sheet = SoftBody<3>::makeLattice(Vec3(Scalar(-1), Scalar(3), Scalar(-1)), Vec3(Scalar(2), Scalar(0), Scalar(2)),
                                                5, 5, Scalar(2));
    const int cols = 5;
    sheet.pin(0);
    sheet.pin(cols - 1);
    sheet.pin((cols - 1) * cols);
    sheet.pin(cols * cols - 1);
    const Scalar centerStart = sheet.particlePosition(12).data[1];
    for (int i = 0; i < 240; ++i)
    {
        sheet.step(kStep, Vec3(Scalar(0), Scalar(-9.81), Scalar(0)));
    }
    CRYO_CHECK(sheet.particlePosition(12).data[1] < centerStart - Scalar(0.05));
    CRYO_CHECK(sheet.maxStretch() < Scalar(0.05));

    // 同一输入两次跑，逐位相同
    SoftBody<3> again = SoftBody<3>::makeRope(Vec3(Scalar(0), Scalar(5), Scalar(2)), Vec3(Scalar(0), Scalar(2), Scalar(2)), 7,
                                              Scalar(2));
    for (int i = 0; i < 240; ++i)
    {
        again.step(kStep, Vec3(Scalar(0), Scalar(-9.81), Scalar(0)));
    }
    for (int i = 0; i < again.particleCount(); ++i)
    {
        CRYO_CHECK(std::memcmp(again.particlePosition(i).data, rope.particlePosition(i).data, sizeof(Scalar) * 3) == 0);
    }
}