#pragma once

#include <cstdint>

#include "cryo/core/Types.h"
#include "cryo/math/Vec.h"

namespace cryo
{

/// 接触配对的生命周期阶段。
enum class ContactPhase : std::uint8_t
{
    Begin,   ///< 这一子步首次接触
    Persist, ///< 上一子步就在接触，这一子步仍在
    End      ///< 上一子步在接触，这一子步分开了
};

/// 一条接触事件。2D/3D 共用模板，法线与接触点按维度取 Vec<N, T>。
///
/// 事件在**每个固定子步**结束后按配对 key 升序派发（Begin/Persist 在前、End 在后，
/// 各自也按 key 升序），因此同一份输入在不同线程数下产生的事件序列逐条相同。
template <int N, typename T = Scalar>
struct ContactEvent
{
    ContactPhase phase{ContactPhase::Begin};
    BodyHandle bodyA{};
    BodyHandle bodyB{};
    /// 从 A 指向 B 的接触法线。
    Vec<N, T> normal = Vec<N, T>::zero();
    /// 第一个接触点的位置（场景局部坐标，与刚体位置同一坐标系）。
    Vec<N, T> point = Vec<N, T>::zero();
    int pointCount{0};
    /// 参与配对的任一方是传感器：这种配对照样报事件，但不产生任何冲量。
    bool sensor{false};

    bool isBegin() const { return phase == ContactPhase::Begin; }
    bool isEnd() const { return phase == ContactPhase::End; }
    bool isPersist() const { return phase == ContactPhase::Persist; }
};

using ContactEvent2 = ContactEvent<2, Scalar>;
using ContactEvent3 = ContactEvent<3, Scalar>;

} // namespace cryo
