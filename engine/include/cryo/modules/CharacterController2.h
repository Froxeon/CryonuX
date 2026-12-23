#pragma once

#include "cryo/world/Scene2.h"

namespace cryo
{

struct CharacterDef2
{
    /// 盒形角色的中心位置。
    Vec2 position{Vec2::zero()};
    Scalar halfWidth{Scalar(0.3)};
    /// 整个人高 = 2 * halfHeight。
    Scalar halfHeight{Scalar(0.8)};
    /// 能跨上去的台阶高度。
    Scalar stepHeight{Scalar(0.3)};
    /// 贴地检测的外扩量：避免浮点误差把"站在地上"判成腾空。
    Scalar skin{Scalar(0.02)};
    Scalar gravity{Scalar(-9.81)};
    Scalar jumpSpeed{Scalar(7)};
    Scalar maxFallSpeed{Scalar(40)};
};

/// 2D 平台角色控制器（kinematic 盒体 + 手动分轴扫掠）。
///
/// 和 3D 版同一个思路：角色要"指哪走哪、不被摩擦力和求解器牵着走"，
/// 所以用 kinematic 体 + 显式位置修正，而不是动力学体加力。
///
/// 移动顺序是"先水平整步、再竖直"：水平撞墙就原地不动（2D 只有一维水平方向，
/// 没有 3D 那种分 x/z 滑动的余地），竖直下落撞地才把速度吃掉。
class CharacterController2
{
public:
    void build(Scene2& scene, const CharacterDef2& def);
    void destroy(Scene2& scene);

    bool valid() const { return m_body.isValid(); }
    BodyHandle body() const { return m_body; }
    const CharacterDef2& def() const { return m_def; }

    /// 水平速度（m/s，x 方向）。竖直分量由控制器自己算，这里给了也会被覆盖。
    void setInputVelocity(Scalar horizontalVelocity) { m_inputX = horizontalVelocity; }
    void jump() { m_jumpQueued = true; }

    /// 推进一个物理子步。请在 scene.subStep(h) **之前**调用。
    void update(Scene2& scene, Scalar h);

    Vec2 position(const Scene2& scene) const;
    Scalar verticalVelocity() const { return m_verticalVelocity; }
    bool grounded() const { return m_grounded; }

private:
    /// 这个盒体位姿会不会和别的体重叠（不含自己）。
    bool blocked(const Scene2& scene, const Vec2& center) const;

    BodyHandle m_body{};
    CharacterDef2 m_def{};
    Scalar m_inputX{0};
    Scalar m_verticalVelocity{0};
    bool m_grounded{false};
    bool m_jumpQueued{false};
};

} // namespace cryo
