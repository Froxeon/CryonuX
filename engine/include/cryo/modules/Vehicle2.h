#pragma once

#include <cstddef>
#include <vector>

#include "cryo/world/Scene2.h"

namespace cryo
{

/// 2D 车辆的一个轮子：位置在车体局部坐标里给。
struct Wheel2Def
{
    Vec2 localPosition{};
    Scalar radius{Scalar(0.3)};
    /// 这个轮子参与驱动。
    bool drive{true};
};

struct VehicleDef2
{
    Vec2 position{};
    Vec2 halfExtents{Vec2(Scalar(1.2), Scalar(0.3))};
    Scalar density{Scalar(400)};
    Scalar friction{Scalar(0.8)};
    Scalar restitution{Scalar(0)};

    /// 轮子的密度：轮子太轻会打滑，太重会把车头拽下去，800 左右比较稳。
    Scalar wheelDensity{Scalar(800)};
    /// 马达空转最大角速度（rad/s）。
    Scalar maxMotorSpeed{Scalar(24)};
    /// 每个驱动轮的最大驱动力矩（N·m）。
    Scalar maxMotorTorque{Scalar(900)};
    /// 刹车力矩（N·m）。
    Scalar maxBrakeTorque{Scalar(1600)};

    std::vector<Wheel2Def> wheels{};
};

/// 2D 关节车：一个盒形车身 + 若干圆轮，轮心用转动关节挂在车身上，驱动靠关节马达。
///
/// 为什么 2D 直接用关节而不是像 3D 那样做射线悬挂：2D 的悬挂只有上下两个自由度，
/// 真要软悬挂得再加滑块关节 + 弹簧，每轮 3 个约束起步；而平面上的车看的是
/// "轮子转得对不对、抓地够不够"，刚性轮轴 + 马达在观感和可控性上都够，
/// 也让这辆车顺带成为 Revolute 马达与摩擦的一个活的回归用例。
class Vehicle2
{
public:
    void build(Scene2& scene, const VehicleDef2& def);

    /// 拆车：先关节后刚体。
    void destroy(Scene2& scene);

    bool valid() const { return m_body.isValid(); }
    BodyHandle chassis() const { return m_body; }
    const VehicleDef2& def() const { return m_def; }

    std::size_t wheelCount() const { return m_wheels.size(); }
    BodyHandle wheel(std::size_t index) const { return index < m_wheels.size() ? m_wheels[index] : BodyHandle{}; }
    JointHandle wheelJoint(std::size_t index) const
    {
        return index < m_jointHandles.size() ? m_jointHandles[index] : JointHandle{};
    }

    /// 油门 [-1, 1]（正 = 向 +x 走）、刹车 [0, 1]。油门非零时刹车被忽略。
    void setThrottle(Scalar value) { m_throttle = value; }
    void setBrake(Scalar value) { m_brake = value; }

    /// 把油门/刹车翻译成每个驱动轮的马达参数。请在 scene.subStep(h) **之前**调用。
    void update(Scene2& scene);

    /// 轮心的场景坐标（渲染用）。
    Vec2 wheelWorldPosition(const Scene2& scene, std::size_t index) const;

private:
    BodyHandle m_body{};
    VehicleDef2 m_def{};
    std::vector<BodyHandle> m_wheels;
    std::vector<JointHandle> m_jointHandles;
    Scalar m_throttle{0};
    Scalar m_brake{0};
};

} // namespace cryo
