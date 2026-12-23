#pragma once

#include <cstddef>
#include <cstdint>

#include "cryo/world/Scene2.h"
#include "cryo/world/Scene3.h"

namespace cryo::test
{

/// 场景确定性状态的 64 位指纹（FNV-1a）。
///
/// 只吃逻辑状态：体顺序（槽位升序）、类型、休眠标志、位姿、速度，外加关节数。
/// 刻意不吃宽相树、流形缓存、活动集这些运行期加速结构——它们的内部布局调整
/// 不该被当成物理回归，否则重构一次宽相就要重记一遍黄金值。
///
/// Scalar 按真实宽度入哈希，所以 float 与 double 构建得到的是两个不同的指纹，
/// 黄金常数必须按精度分别记录（见 tests/determinism/GoldenTests.cpp）。
class StateHasher
{
public:
    void bytes(const void* data, std::size_t size)
    {
        const auto* raw = static_cast<const unsigned char*>(data);
        for (std::size_t i = 0; i < size; ++i)
        {
            m_hash ^= static_cast<std::uint64_t>(raw[i]);
            m_hash *= 0x100000001B3ull;
        }
    }

    template <typename T>
    void scalar(const T& value)
    {
        bytes(&value, sizeof(T));
    }

    std::uint64_t value() const { return m_hash; }

private:
    std::uint64_t m_hash{0xCBF29CE484222325ull};
};

inline std::uint64_t hashScene3(const Scene3& scene)
{
    StateHasher hasher;
    const std::int32_t bodyCount = scene.bodyCount();
    const std::int32_t jointCount = scene.jointCount();
    hasher.scalar(bodyCount);
    hasher.scalar(jointCount);

    scene.world().forEachBody([&](const Body3& body) {
        hasher.scalar(body.id);
        const std::uint8_t type = static_cast<std::uint8_t>(body.type);
        const std::uint8_t awake = body.awake ? std::uint8_t(1) : std::uint8_t(0);
        hasher.scalar(type);
        hasher.scalar(awake);
        for (int axis = 0; axis < 3; ++axis)
        {
            hasher.scalar(body.transform.position.data[axis]);
            hasher.scalar(body.linearVelocity.data[axis]);
            hasher.scalar(body.angularVelocity.value.data[axis]);
        }
        hasher.scalar(body.transform.rotation.q.x);
        hasher.scalar(body.transform.rotation.q.y);
        hasher.scalar(body.transform.rotation.q.z);
        hasher.scalar(body.transform.rotation.q.w);
    });

    return hasher.value();
}

inline std::uint64_t hashScene2(const Scene2& scene)
{
    StateHasher hasher;
    const std::int32_t bodyCount = scene.bodyCount();
    const std::int32_t jointCount = scene.jointCount();
    hasher.scalar(bodyCount);
    hasher.scalar(jointCount);

    scene.world().forEachBody([&](const Body2& body) {
        hasher.scalar(body.id);
        const std::uint8_t type = static_cast<std::uint8_t>(body.type);
        const std::uint8_t awake = body.awake ? std::uint8_t(1) : std::uint8_t(0);
        hasher.scalar(type);
        hasher.scalar(awake);
        for (int axis = 0; axis < 2; ++axis)
        {
            hasher.scalar(body.transform.position.data[axis]);
            hasher.scalar(body.linearVelocity.data[axis]);
        }
        hasher.scalar(body.transform.rotation.angle);
        hasher.scalar(body.angularVelocity.value);
    });

    return hasher.value();
}

} // namespace cryo::test
