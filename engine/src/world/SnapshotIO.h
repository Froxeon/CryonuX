#pragma once

// 快照读写共用的小端字节流。内部格式：全部数值按 Scalar 的真实宽度写出
// （4 或 8 字节），所以同一构建写进去、读回来逐位一致；float 与 double 构建
// 之间不兼容，靠文件头的 magic/版本号拦住。
//
// 放在 engine/src/world/ 下而不在 include/：这是实现细节，不进公开头。

#include <cstdint>
#include <cstring>
#include <vector>

#include "cryo/math/Math.h"

namespace cryo
{
namespace snapshot_detail
{

class Writer
{
public:
    explicit Writer(std::vector<std::uint8_t>& buffer) : m_buffer(buffer) { m_buffer.clear(); }

    void raw(const void* data, std::size_t size)
    {
        const std::uint8_t* bytes = static_cast<const std::uint8_t*>(data);
        m_buffer.insert(m_buffer.end(), bytes, bytes + size);
    }

    void u8(std::uint8_t value) { m_buffer.push_back(value); }
    void u32(std::uint32_t value) { raw(&value, sizeof(value)); }
    void scalar(Scalar value) { raw(&value, sizeof(value)); }
    void vec2(const Vec2& value) { raw(value.data, sizeof(Scalar) * 2); }
    void vec3(const Vec3& value) { raw(value.data, sizeof(Scalar) * 3); }
    void angle(const Rotation2& value) { scalar(value.angle); }

    void quat(const Rotation3& value)
    {
        // 四元数按 (x, y, z, w) 写出，读回时原样填进 Rotation3::q
        const Scalar parts[4] = {value.q.x, value.q.y, value.q.z, value.q.w};
        raw(parts, sizeof(parts));
    }

private:
    std::vector<std::uint8_t>& m_buffer;
};

class Reader
{
public:
    Reader(const std::uint8_t* data, std::size_t size) : m_data(data), m_size(size) {}

    bool ok() const { return m_ok; }
    std::size_t offset() const { return m_offset; }

    bool raw(void* out, std::size_t size)
    {
        if (!m_ok || m_offset + size > m_size)
        {
            m_ok = false;
            return false;
        }
        std::memcpy(out, m_data + m_offset, size);
        m_offset += size;
        return true;
    }

    bool u8(std::uint8_t& value) { return raw(&value, sizeof(value)); }
    bool u32(std::uint32_t& value) { return raw(&value, sizeof(value)); }
    bool scalar(Scalar& value) { return raw(&value, sizeof(value)); }
    bool vec2(Vec2& value) { return raw(value.data, sizeof(Scalar) * 2); }
    bool vec3(Vec3& value) { return raw(value.data, sizeof(Scalar) * 3); }
    bool angle(Rotation2& value) { return scalar(value.angle); }

    bool quat(Rotation3& value)
    {
        Scalar parts[4] = {0, 0, 0, 0};
        if (!raw(parts, sizeof(parts)))
        {
            return false;
        }
        value.q.x = parts[0];
        value.q.y = parts[1];
        value.q.z = parts[2];
        value.q.w = parts[3];
        return true;
    }

private:
    const std::uint8_t* m_data{nullptr};
    std::size_t m_size{0};
    std::size_t m_offset{0};
    bool m_ok{true};
};

} // namespace snapshot_detail
} // namespace cryo
