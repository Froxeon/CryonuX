#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "cryo/core/Types.h"
#include "cryo/math/Math.h"
#include "cryo/math/Vec.h"
#include "cryo/soft/SoftBodySet.h"

namespace cryo
{

/// 软体之间（不同块）的粒子级碰撞。口径与块内自碰撞一致：
/// 两块各自的 `selfThickness` 相加当接触距离（某一块设 0 就当它没有厚度，两块的碰撞随之关闭），
/// 中心距小于它就按逆质量份额对称推开，**只投影位置、不碰速度**。
///
/// 与块内自碰撞的分工：同一块软体里的粒子对由 `SoftBody::resolveSelfCollisions()` 处理，
/// 这里只处理跨块的对，所以不会出现同一对被推两次。
/// 每子步扫一次均匀网格（3^N 邻格、只处理编号更大的候选），遍历顺序是"软体槽位升序 × 粒子编号升序"，
/// 与线程数无关。
template <int N>
class SoftSoftCoupling
{
public:
    /// 上一次 resolve 里推开了多少对粒子（跨块）。没开厚度就是 0。
    int contactCount() const { return m_contactCount; }

    /// 解一次跨块粒子重叠：调用点在每块软体都走完本子步之后。
    void resolve(SoftBodySet<N>& bodies, Scalar hSub)
    {
        m_contactCount = 0;
        if (hSub <= Scalar(0))
        {
            return;
        }

        m_entries.clear();
        Scalar maxThickness = Scalar(0);
        bodies.forEach([&](SoftBody<N>& body) {
            if (body.selfThickness <= Scalar(0))
            {
                return;
            }
            const int count = body.particleCount();
            for (int i = 0; i < count; ++i)
            {
                m_entries.push_back(Entry{&body, i});
            }
            maxThickness = std::max(maxThickness, body.selfThickness);
        });

        if (m_entries.size() < 2 || maxThickness <= Scalar(0))
        {
            return;
        }

        const Scalar cellSize = maxThickness * Scalar(2);
        std::size_t bucketCount = 64;
        while (bucketCount < m_entries.size() * 2)
        {
            bucketCount <<= 1;
        }
        m_bucketHead.assign(bucketCount, -1);
        m_bucketNext.assign(m_entries.size(), -1);
        m_cellOf.resize(m_entries.size());

        const auto cellOf = [cellSize](const Vec<N>& position, std::array<int, N>& cell) {
            for (int axis = 0; axis < N; ++axis)
            {
                cell[static_cast<std::size_t>(axis)] =
                    static_cast<int>(std::floor(position.data[axis] / cellSize));
            }
        };
        const auto hashCell = [bucketCount](const std::array<int, N>& cell) {
            std::uint32_t hash = 2166136261u;
            for (int axis = 0; axis < N; ++axis)
            {
                hash = (hash ^ static_cast<std::uint32_t>(cell[static_cast<std::size_t>(axis)])) * 16777619u;
            }
            return static_cast<std::size_t>(hash) & (bucketCount - 1);
        };

        for (std::size_t i = 0; i < m_entries.size(); ++i)
        {
            std::array<int, N> cell{};
            cellOf(m_entries[i].body->particlePosition(m_entries[i].particle), cell);
            m_cellOf[i] = cell;
            const std::size_t bucket = hashCell(cell);
            m_bucketNext[i] = m_bucketHead[bucket];
            m_bucketHead[bucket] = static_cast<int>(i);
        }

        std::array<int, N> neighbourCell{};
        for (std::size_t i = 0; i < m_entries.size(); ++i)
        {
            const std::array<int, N> cell = m_cellOf[i];
            int offsets = 1;
            for (int axis = 0; axis < N; ++axis)
            {
                offsets *= 3;
            }
            for (int code = 0; code < offsets; ++code)
            {
                int remainder = code;
                for (int axis = 0; axis < N; ++axis)
                {
                    neighbourCell[static_cast<std::size_t>(axis)] =
                        cell[static_cast<std::size_t>(axis)] + (remainder % 3 - 1);
                    remainder /= 3;
                }

                for (int candidate = m_bucketHead[hashCell(neighbourCell)]; candidate >= 0;
                     candidate = m_bucketNext[static_cast<std::size_t>(candidate)])
                {
                    if (static_cast<std::size_t>(candidate) <= i)
                    {
                        continue;
                    }
                    if (m_cellOf[static_cast<std::size_t>(candidate)] != neighbourCell)
                    {
                        continue;
                    }

                    const Entry& entryA = m_entries[i];
                    const Entry& entryB = m_entries[static_cast<std::size_t>(candidate)];
                    if (entryA.body == entryB.body)
                    {
                        continue;
                    }

                    SoftBody<N>& bodyA = *entryA.body;
                    SoftBody<N>& bodyB = *entryB.body;
                    const Scalar thickness = bodyA.selfThickness + bodyB.selfThickness;
                    const Vec<N> delta = bodyB.particlePosition(entryB.particle) - bodyA.particlePosition(entryA.particle);
                    const Scalar distance = length(delta);
                    if (distance >= thickness)
                    {
                        continue;
                    }

                    const Scalar inverseMassA = bodyA.particleInverseMass(entryA.particle);
                    const Scalar inverseMassB = bodyB.particleInverseMass(entryB.particle);
                    const Scalar weightSum = inverseMassA + inverseMassB;
                    if (weightSum <= Scalar(0))
                    {
                        continue;
                    }

                    const Vec<N> normal = distance > kEpsilon ? delta / distance : soft_detail::fallbackDirection<N>();
                    const Scalar maxPush =
                        std::min(bodyA.contactMaxVelocity, bodyB.contactMaxVelocity) * hSub;
                    const Scalar push = std::min(thickness - distance, maxPush) / weightSum;
                    // 只平移位置、不动子步起点：这次推出量不会被回推成速度
                    bodyA.translateParticle(entryA.particle, -normal * (push * inverseMassA));
                    bodyB.translateParticle(entryB.particle, normal * (push * inverseMassB));
                    ++m_contactCount;
                }
            }
        }
    }

private:
    struct Entry
    {
        SoftBody<N>* body;
        int particle;
    };

    std::vector<Entry> m_entries;
    std::vector<int> m_bucketHead;
    std::vector<int> m_bucketNext;
    std::vector<std::array<int, N>> m_cellOf;
    int m_contactCount{0};
};

} // namespace cryo
