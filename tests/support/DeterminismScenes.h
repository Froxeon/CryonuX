#pragma once

#include "cryo/collision/Shape.h"
#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/Joint.h"
#include "cryo/dynamics/Joint3.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"
#include "cryo/world/Scene3.h"

namespace cryo::test
{

/// 确定性用例与黄金回归共用的场景构建器。
///
/// 两处必须跑同一份场景：否则"黄金值没变"和"线程数无关"说的可能是两个世界。
/// 场景刻意做成多个互不相连的堆垛 + 一对关节体——只有多个岛才轮得到并行求解，
/// 单堆场景里并行单元恒为一个，测不出线程数是否真的没影响结果。

inline constexpr Scalar kDeterminismStep = Scalar(1.0) / Scalar(120.0);

// ---------------------------------------------------------------------------
// 3D
// ---------------------------------------------------------------------------

inline BodyHandle addStaticBox3(Scene3& scene, const Vec3& center, const Vec3& halfExtents)
{
    const Shape3 shape = Shape3::makeBox(halfExtents);
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(center);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

inline BodyHandle addDynamicBox3(Scene3& scene, const Vec3& center, const Vec3& halfExtents, Scalar density)
{
    const Shape3 shape = Shape3::makeBox(halfExtents);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(center).setMassData(computeMass(shape, density)).setMaterial(
        Scalar(0.6), Scalar(0));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

inline BodyHandle addDynamicSphere3(Scene3& scene, const Vec3& center, Scalar radius, Scalar density)
{
    const Shape3 shape = Shape3::makeSphere(radius);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(center).setMassData(computeMass(shape, density)).setMaterial(
        Scalar(0.4), Scalar(0.2));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

inline BodyHandle addDynamicCapsule3(Scene3& scene, const Vec3& center, Scalar radius, Scalar halfHeight,
                                     Scalar density)
{
    const Shape3 shape = Shape3::makeCapsule(radius, halfHeight);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(center).setMassData(computeMass(shape, density)).setMaterial(
        Scalar(0.5), Scalar(0));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 三堆 2×4 砖 + 六个下落球 + 一对距离关节吊着的箱 + 一根胶囊。
inline void buildDeterminismScene3(Scene3& scene)
{
    addStaticBox3(scene, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(16), Scalar(0.5), Scalar(16)));

    for (int stack = 0; stack < 3; ++stack)
    {
        const Scalar centerX = Scalar(-4) + Scalar(4) * Scalar(stack);
        for (int level = 0; level < 4; ++level)
        {
            for (int column = 0; column < 2; ++column)
            {
                const Scalar x = centerX + Scalar(0.52) * Scalar(column) - Scalar(0.26);
                const Scalar y = Scalar(0.5) + Scalar(1.04) * Scalar(level);
                addDynamicBox3(scene, Vec3(x, y, Scalar(0)), Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)),
                               Scalar(400));
            }
        }
    }

    for (int i = 0; i < 6; ++i)
    {
        addDynamicSphere3(scene,
                          Vec3(Scalar(-3) + Scalar(1.2) * Scalar(i), Scalar(5) + Scalar(0.4) * Scalar(i),
                               Scalar(0.3) * Scalar(i % 3) - Scalar(0.3)),
                          Scalar(0.35), Scalar(600));
    }

    const BodyHandle jointedA = addDynamicBox3(scene, Vec3(Scalar(7), Scalar(3), Scalar(0)),
                                               Vec3(Scalar(0.3), Scalar(0.3), Scalar(0.3)), Scalar(500));
    const BodyHandle jointedB = addDynamicBox3(scene, Vec3(Scalar(7), Scalar(1.6), Scalar(0)),
                                               Vec3(Scalar(0.3), Scalar(0.3), Scalar(0.3)), Scalar(500));
    JointDef3 joint;
    joint.type = JointType3::Distance;
    joint.setBodies(jointedA, jointedB).setAnchors(Vec3(Scalar(0), Scalar(-0.3), Scalar(0)),
                                                   Vec3(Scalar(0), Scalar(0.3), Scalar(0)));
    scene.addJoint(joint);

    addDynamicCapsule3(scene, Vec3(Scalar(-7), Scalar(2.4), Scalar(-2)), Scalar(0.25), Scalar(0.5), Scalar(500));
}

// ---------------------------------------------------------------------------
// 2D
// ---------------------------------------------------------------------------

inline BodyHandle addStaticBox2(Scene2& scene, const Vec2& center, Scalar halfWidth, Scalar halfHeight)
{
    const Shape shape = Shape::makeBox(halfWidth, halfHeight);
    BodyDef2 def;
    def.setType(BodyType::Static).setPosition(center);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

inline BodyHandle addDynamicBox2(Scene2& scene, const Vec2& center, Scalar halfWidth, Scalar halfHeight,
                                 Scalar density)
{
    const Shape shape = Shape::makeBox(halfWidth, halfHeight);
    BodyDef2 def;
    def.setType(BodyType::Dynamic)
        .setPosition(center)
        .setMassData(boxMassData2D(Scalar(2) * halfWidth, Scalar(2) * halfHeight, density))
        .setMaterial(Scalar(0.6), Scalar(0));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

inline BodyHandle addDynamicCircle2(Scene2& scene, const Vec2& center, Scalar radius, Scalar density)
{
    const Shape shape = Shape::makeCircle(radius);
    BodyDef2 def;
    def.setType(BodyType::Dynamic)
        .setPosition(center)
        .setMassData(discMassData2D(radius, density))
        .setMaterial(Scalar(0.4), Scalar(0.2));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 三堆 2D 砖 + 六个下落圆 + 一对铰链连接的箱。
inline void buildDeterminismScene2(Scene2& scene)
{
    addStaticBox2(scene, Vec2(Scalar(0), Scalar(-0.5)), Scalar(16), Scalar(0.5));

    for (int stack = 0; stack < 3; ++stack)
    {
        const Scalar centerX = Scalar(-4) + Scalar(4) * Scalar(stack);
        for (int level = 0; level < 4; ++level)
        {
            for (int column = 0; column < 2; ++column)
            {
                const Scalar x = centerX + Scalar(0.52) * Scalar(column) - Scalar(0.26);
                const Scalar y = Scalar(0.5) + Scalar(1.04) * Scalar(level);
                addDynamicBox2(scene, Vec2(x, y), Scalar(0.5), Scalar(0.5), Scalar(400));
            }
        }
    }

    for (int i = 0; i < 6; ++i)
    {
        addDynamicCircle2(scene, Vec2(Scalar(-3) + Scalar(1.2) * Scalar(i), Scalar(5) + Scalar(0.4) * Scalar(i)),
                          Scalar(0.35), Scalar(600));
    }

    const BodyHandle jointedA = addDynamicBox2(scene, Vec2(Scalar(7), Scalar(3)), Scalar(0.3), Scalar(0.3),
                                               Scalar(500));
    const BodyHandle jointedB = addDynamicBox2(scene, Vec2(Scalar(7), Scalar(1.6)), Scalar(0.3), Scalar(0.3),
                                               Scalar(500));
    JointDef2 joint;
    joint.type = JointType::Distance;
    joint.setBodies(jointedA, jointedB).setAnchors(Vec2(Scalar(0), Scalar(-0.3)), Vec2(Scalar(0), Scalar(0.3)));
    scene.addJoint(joint);
}

// ---------------------------------------------------------------------------
// 驱动
// ---------------------------------------------------------------------------

template <typename SceneType>
inline void runSubSteps(SceneType& scene, int steps)
{
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kDeterminismStep);
    }
}

} // namespace cryo::test
