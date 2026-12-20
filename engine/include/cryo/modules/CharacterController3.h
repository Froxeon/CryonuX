#pragma once

#include "cryo/world/Scene3.h"

namespace cryo
{

struct CharacterDef3
{
    /// 胶囊中心（圆柱段中点）的初始位置。
    Vec3 position{Vec3::zero()};
    Scalar radius{Scalar(0.3)};
    /// 圆柱段的半高。整个人高 = 2 * (radius + halfHeight)。
    Scalar halfHeight{Scalar(0.6)};
    /// 能跨上去的台阶高度。
    Scalar stepHeight{Scalar(0.3)};
    /// 贴地检测的外扩量：避免浮点误差让"站在地上"被判成腾空。
    Scalar skin{Scalar(0.02)};
    Scalar gravity{Scalar(-9.81)};
    Scalar jumpSpeed{Scalar(5)};
    Scalar maxFallSpeed{Scalar(40)};
};

/// 胶囊角色控制器（kinematic body + 手动扫掠）。
///
/// 为什么不用动力学刚体加力：角色要的是"指哪走哪、不打滑、不抖"，
/// 而不是被摩擦力和求解器迭代牵着走的结果；kinematic + 显式滑动解除
/// 是这类控制器的通行做法，代价是它不会自动被别的物体推动（需要外部自己处理）。
///
/// 移动是"先试整步，撞了就分轴滑"：x 单独试、z 单独试，哪个方向干净走哪个。
/// 这比逐三角形做 sweep 简单一个数量级，对盒子/地形这种大面积平面足够，
/// 在斜面与墙角处会有轻微抖动——已知边界。
class CharacterController3
{
public:
    void build(Scene3& scene, const CharacterDef3& def);
    void destroy(Scene3& scene);

    bool valid() const { return m_body.isValid(); }
    BodyHandle body() const { return m_body; }

    /// 水平速度（m/s）。竖直分量由控制器自己按重力与跳跃算，这里给了也会被覆盖。
    void setInputVelocity(const Vec3& horizontalVelocity) { m_input = horizontalVelocity; }
    void jump() { m_jumpQueued = true; }

    /// 推进一个物理子步。请在 scene.subStep(h) **之前**调用，这样本步内所有查询
    /// 看到的都是角色已经站定的新位置。
    void update(Scene3& scene, Scalar h);

    Vec3 position(const Scene3& scene) const;
    Scalar verticalVelocity() const { return m_verticalVelocity; }
    bool grounded() const { return m_grounded; }

private:
    /// 这个胶囊位姿会不会和别的体重叠（不含自己）。overlapShape 用 margin=0，
    /// 所以"刚好贴着"不算重叠，只有真穿透才拦。
    bool blocked(const Scene3& scene, const Vec3& center) const;

    BodyHandle m_body{};
    CharacterDef3 m_def{};
    Vec3 m_input{Vec3::zero()};
    Scalar m_verticalVelocity{0};
    bool m_grounded{false};
    bool m_jumpQueued{false};
};

} // namespace cryo
