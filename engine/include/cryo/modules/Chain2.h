#pragma once

#include <cstdint>
#include <vector>

#include "cryo/world/Scene2.h"

namespace cryo
{

enum class Chain2Mode : std::uint8_t
{
    /// 只钉住起点，另一端自由垂着：绳索、藤条、钟摆。
    Dangling,
    /// 两端都钉住：吊桥、晾衣绳。
    Bridge
};

struct ChainDef2
{
    /// 链条两端的关节位置（场景坐标）。段沿着这条直线排布。
    Vec2 start{Vec2(Scalar(-2), Scalar(3))};
    Vec2 end{Vec2(Scalar(2), Scalar(3))};

    /// 段数。至少 1；段越多越"软"，也越贵（每段一个刚体 + 一个关节）。
    int segmentCount{8};
    /// 松弛系数：链条总长 = 两端跨距 × slack。1 表示绷直，
    /// 1.5 表示多出 50% 长度可以垂下来。
    /// 只对 Dangling 生效——Bridge 的两端都被钉死，必须绷直才装得上。
    Scalar slack{Scalar(1)};
    /// 每段的半厚（垂直于链方向）。
    Scalar halfThickness{Scalar(0.06)};
    Scalar density{Scalar(400)};
    Scalar friction{Scalar(0.6)};
    Scalar restitution{Scalar(0)};

    Chain2Mode mode{Chain2Mode::Dangling};
    /// 相邻段之间是否还互相碰撞。默认关：贴着摆动的链条互撞只会抖。
    bool collideConnected{false};
};

/// 用"短刚体段 + 转动关节"拼出来的链条 / 吊桥。
///
/// 为什么用 Revolute 而不是 Distance：链条的视觉特征就是每节能绕着接缝转，
/// 但接缝不能拉开。Distance 只约束长度，段与段会像橡皮筋一样分开；
/// Revolute 把两个锚点钉在同一点，长度刚性、转动自由，正是链条的样子。
class Chain2
{
public:
    void build(Scene2& scene, const ChainDef2& def);

    /// 拆链：先关节后刚体（顺序反了会留下指向空槽的关节）。
    void destroy(Scene2& scene);

    bool valid() const { return !m_links.empty(); }
    const std::vector<BodyHandle>& links() const { return m_links; }
    const std::vector<JointHandle>& joints() const { return m_joints; }
    int linkCount() const { return static_cast<int>(m_links.size()); }

    /// 第 index 段的体句柄；越界返回空句柄。
    BodyHandle link(std::size_t index) const { return index < m_links.size() ? m_links[index] : BodyHandle{}; }

    /// 链条最低点（画出"垂了多少"用）。
    Scalar lowestY(const Scene2& scene) const;

private:
    std::vector<BodyHandle> m_links;
    std::vector<JointHandle> m_joints;
    /// 两端钉死用的静态锚点体（Dangling 只有一个）。
    std::vector<BodyHandle> m_anchors;
};

} // namespace cryo
