#pragma once

#include <vector>

#include "cryo/world/Scene3.h"

namespace cryo
{

/// 一个轮子。位置在车体局部坐标里给，轮心朝下打射线找地面。
struct WheelDef3
{
    Vec3 localPosition{};
    Scalar radius{Scalar(0.25)};
    /// 这个轮子参与转向（前轮）。
    bool steer{true};
    /// 这个轮子参与驱动（后驱 / 四驱）。
    bool drive{true};
};

struct VehicleDef3
{
    Vec3 position{};
    Vec3 halfExtents{Vec3(Scalar(0.9), Scalar(0.35), Scalar(1.8))};
    Scalar density{Scalar(400)};
    Scalar friction{Scalar(0.6)};
    Scalar restitution{Scalar(0)};

    /// 悬挂：静平衡时压缩量 ≈ 车重 / (轮数 * stiffness)。
    Scalar suspensionRest{Scalar(0.35)};
    Scalar stiffness{Scalar(22000)};
    Scalar damping{Scalar(2400)};
    /// 悬挂行程上限：压缩到这个比例就不再变硬，防止整车穿地。
    Scalar maxCompressionRatio{Scalar(0.8)};

    /// 每个驱动轮的最大驱动力（N）与最大制动力。
    Scalar maxEngineForce{Scalar(2600)};
    Scalar maxBrakeForce{Scalar(5000)};
    /// 轮胎侧向抓地系数（越大越不容易甩尾）。
    Scalar lateralGrip{Scalar(3.0)};
    Scalar maxSteerAngle{Scalar(0.55)};

    std::vector<WheelDef3> wheels{};
};

/// 射线悬挂载具（RaycastVehicle）。
///
/// 为什么不用关节拼悬挂：麦弗逊/双叉臂那种机构至少要 4 个约束 + 2 个刚体/轮，
/// 一台车 12 个约束起步，求解器每步多几万次运算，还容易抖。
/// 射线悬挂把"轮子"降级成一个力采样点：射线打到地面就算有接触，弹簧阻尼力直接
/// 施加在车体上，没有第二个刚体，也没有抗拉压死点——这是赛车游戏的标准做法。
class RaycastVehicle3
{
public:
    void build(Scene3& scene, const VehicleDef3& def);
    void destroy(Scene3& scene);

    bool valid() const { return m_body.isValid(); }
    BodyHandle chassis() const { return m_body; }
    const VehicleDef3& def() const { return m_def; }

    /// 油门 [-1, 1]、转向 [-1, 1]（右为正）、刹车 [0, 1]。
    void setThrottle(Scalar value) { m_throttle = value; }
    void setSteer(Scalar value) { m_steer = value; }
    void setBrake(Scalar value) { m_brake = value; }

    /// 推进一个物理子步：采样每个轮子的悬挂力与轮胎力，施加到车体上。
    /// 请在 scene.subStep(h) **之前**调用（力和冲量要吃进这一步的求解）。
    void update(Scene3& scene, Scalar h);

    /// 轮子是否着地（按上一次 update 的结果）。
    bool wheelOnGround(std::size_t index) const
    {
        return index < m_grounded.size() && m_grounded[index] != 0;
    }
    Scalar wheelCompression(std::size_t index) const
    {
        return index < m_compression.size() ? m_compression[index] : Scalar(0);
    }

    /// 轮心的场景坐标（按当前车体位姿推算，不含悬挂伸缩）。渲染画轮子用。
    Vec3 wheelWorldPosition(const Scene3& scene, std::size_t index) const;

private:
    BodyHandle m_body{};
    VehicleDef3 m_def{};
    Scalar m_throttle{0};
    Scalar m_steer{0};
    Scalar m_brake{0};
    std::vector<unsigned char> m_grounded;
    std::vector<Scalar> m_compression;
};

} // namespace cryo
