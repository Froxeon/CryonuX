#pragma once

#include "cryo/collision3/Shape3.h"

namespace cryo
{

/// 一对凸形状的接触结果（**单个**接触点）。
///
/// 注意：盒-盒不走这里，走 SAT + 面裁剪拿 4 点流形。这里负责
/// 球/胶囊参与的配对——这类形状的接触面本来就退化成一个点。
struct ConvexContact
{
    Vec3 normal{};        ///< 从 a 指向 b 的单位向量
    Scalar separation{0}; ///< 沿法线的间距，负值即穿透深度
    Vec3 pointA{};        ///< 世界系，A 表面上的点
    Vec3 pointB{};        ///< 世界系，B 表面上的点
    bool valid{false};
};

/// GJK（求最近点）+ EPA（求穿透）。形状先各自缩到"骨架"
/// （球→点，胶囊→线段，盒→盒），GJK/EPA 在骨架上跑，
/// 最后把 coreRadius 撑回去。这样一套代码同时覆盖球、胶囊和盒，
/// 盒-盒的精度问题由流形层用 SAT 单独处理。
ConvexContact collideConvex(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb);

/// 只跑 GJK 距离，不出接触信息。测试和宽相剔除会直接用它。
Scalar convexDistance(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb);

} // namespace cryo