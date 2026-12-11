#pragma once

#include "cryo/collision/Manifold.h"
#include "cryo/collision/Shape.h"

namespace cryo
{

/// 窄相配置。
struct CollisionConfig
{
    /// 允许生成接触的最大间距。大于 0 才有"预测接触"（speculative contact）：
    /// 两个还没碰上的形状也能产生流形，求解器可以提前施加冲量，避免高速穿透。
    Scalar margin{kCollisionMargin};

    /// 选择参考面时的偏好偏置。参考面选得不对会让流形在临界角度来回跳。
    Scalar referenceBias{Scalar(1e-3)};
};

/// 统一入口：两个形状做窄相，成功时填充流形（normal 始终从 a 指向 b）。
///
/// 返回 false 表示间距大于 margin，没有生成任何接触点。
bool collide(ColliderId idA,
             const Shape& shapeA,
             const Transform2& transformA,
             ColliderId idB,
             const Shape& shapeB,
             const Transform2& transformB,
             Manifold& manifold,
             const CollisionConfig& config = CollisionConfig{});

/// 单独暴露的三个特化，便于测试直接打靶，也便于以后把 dispatch 换成分发表。
bool collideCircleCircle(ColliderId idA,
                         const Circle& circleA,
                         const Transform2& transformA,
                         ColliderId idB,
                         const Circle& circleB,
                         const Transform2& transformB,
                         Manifold& manifold,
                         const CollisionConfig& config = CollisionConfig{});

/// 圆 vs 多边形。法线从圆指向多边形。
bool collideCirclePolygon(ColliderId idCircle,
                          const Circle& circle,
                          const Transform2& transformCircle,
                          ColliderId idPolygon,
                          const ConvexPolygon& polygon,
                          const Transform2& transformPolygon,
                          Manifold& manifold,
                          const CollisionConfig& config = CollisionConfig{});

/// 多边形 vs 多边形（SAT 选轴 + 参考面/入射面裁剪）。
bool collidePolygonPolygon(ColliderId idA,
                           const ConvexPolygon& polygonA,
                           const Transform2& transformA,
                           ColliderId idB,
                           const ConvexPolygon& polygonB,
                           const Transform2& transformB,
                           Manifold& manifold,
                           const CollisionConfig& config = CollisionConfig{});

} // namespace cryo