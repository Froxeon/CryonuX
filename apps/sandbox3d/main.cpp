// 3D 沙盒：给"自己用鼠标玩"的窗口程序。
//
// 后端是正式的 Scene3（宽相 AABB 树、GJK/EPA、块解接触、关节、休眠、CCD 全在里面），
// 前端只有 Win32 + 一块自己写的 z-buffer 软件光栅化器 —— 全套零第三方依赖，
// 和引擎本身的取向一致。
//
// 操作：
//   左键拖动        轨道旋转
//   中键拖动        平移观察中心
//   滚轮            缩放（1.2 m ~ 60 m）
//   右键单击        在当前选中的形状/尺寸下，于鼠标指向的地面位置生成物体
//   1 / 2 / 3 / 4   切换 方块 / 球 / 胶囊 / 凸包
//   [ / ]           缩小 / 放大待生成物体
//   Space           往中心上方丢一把物体
//   S               软体：四角钉死的蹦床 + 落球 + 一根挂绳
//   E               从中心向外爆冲一次
//   C               清掉所有动态物体
//   R               重置成初始的砖堆
//   P               暂停 / 继续     N  暂停时单步
//   G               开关重力
//   F11             全屏
//   H               显示 / 隐藏帮助
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <windowsx.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <vector>

#include "cryo/collision3/Shape3.h"
#include "cryo/debug/DebugDraw.h"
#include "cryo/modules/Ragdoll3.h"
#include "cryo/modules/RaycastVehicle3.h"
#include "cryo/soft/SoftBodySet3.h"
#include "cryo/world/Scene3.h"

using namespace cryo;

namespace
{

// ---------------------------------------------------------------- 画布

struct Framebuffer
{
    int width{0};
    int height{0};
    std::vector<std::uint32_t> color; // 0x00RRGGBB
    std::vector<float> depth;         // 存 1/z，越大越近
};

Framebuffer gFramebuffer;

void resizeFramebuffer(int width, int height)
{
    if (width <= 0 || height <= 0)
    {
        return;
    }
    gFramebuffer.width = width;
    gFramebuffer.height = height;
    gFramebuffer.color.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0u);
    gFramebuffer.depth.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0.0f);
}

inline std::uint32_t packColor(float r, float g, float b)
{
    const auto clampByte = [](float v) {
        if (v < 0.0f) return 0.0f;
        if (v > 255.0f) return 255.0f;
        return v;
    };
    const std::uint32_t ri = static_cast<std::uint32_t>(clampByte(r));
    const std::uint32_t gi = static_cast<std::uint32_t>(clampByte(g));
    const std::uint32_t bi = static_cast<std::uint32_t>(clampByte(b));
    return (ri << 16) | (gi << 8) | bi;
}

void clearFramebuffer(std::uint32_t topColor, std::uint32_t bottomColor)
{
    const int height = gFramebuffer.height;
    const int width = gFramebuffer.width;
    for (int y = 0; y < height; ++y)
    {
        const float t = (height > 1) ? static_cast<float>(y) / static_cast<float>(height - 1) : 0.0f;
        const std::uint32_t r0 = (topColor >> 16) & 0xFFu;
        const std::uint32_t g0 = (topColor >> 8) & 0xFFu;
        const std::uint32_t b0 = topColor & 0xFFu;
        const std::uint32_t r1 = (bottomColor >> 16) & 0xFFu;
        const std::uint32_t g1 = (bottomColor >> 8) & 0xFFu;
        const std::uint32_t b1 = bottomColor & 0xFFu;
        const auto mix = [t](std::uint32_t a, std::uint32_t b) {
            return static_cast<std::uint32_t>(static_cast<float>(a) + (static_cast<float>(b) - static_cast<float>(a)) * t);
        };
        const std::uint32_t color = (mix(r0, r1) << 16) | (mix(g0, g1) << 8) | mix(b0, b1);
        std::uint32_t* row = gFramebuffer.color.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(width);
        for (int x = 0; x < width; ++x)
        {
            row[x] = color;
        }
    }
    std::fill(gFramebuffer.depth.begin(), gFramebuffer.depth.end(), 0.0f);
}

// ---------------------------------------------------------------- 相机

struct View
{
    Vec3 eye{};
    Vec3 right{};
    Vec3 up{};
    Vec3 forward{};
    float focal{500.0f};
    float centerX{0.0f};
    float centerY{0.0f};
    float nearZ{0.05f};
};

struct Camera
{
    Vec3 target{Scalar(0), Scalar(1.1), Scalar(0)};
    Scalar yaw{Scalar(0.75)};
    Scalar pitch{Scalar(0.34)};
    Scalar distance{Scalar(11)};
    Scalar fovY{Scalar(0.85)};
};

Camera gCamera;

View buildView()
{
    const Scalar cp = std::cos(gCamera.pitch);
    const Vec3 dir(cp * std::sin(gCamera.yaw), std::sin(gCamera.pitch), cp * std::cos(gCamera.yaw));

    View view;
    view.eye = gCamera.target + dir * gCamera.distance;
    view.forward = -dir;
    view.right = normalized(cross(view.forward, Vec3(Scalar(0), Scalar(1), Scalar(0))));
    view.up = cross(view.right, view.forward);
    view.centerX = static_cast<float>(gFramebuffer.width) * 0.5f;
    view.centerY = static_cast<float>(gFramebuffer.height) * 0.5f;
    const double halfFov = static_cast<double>(gCamera.fovY) * 0.5;
    view.focal = static_cast<float>(static_cast<double>(gFramebuffer.height) * 0.5 / std::tan(halfFov));
    return view;
}

struct ViewVertex
{
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};

ViewVertex toView(const View& view, const Vec3& p)
{
    const Vec3 relative = p - view.eye;
    return ViewVertex{static_cast<float>(dot(relative, view.right)),
                      static_cast<float>(dot(relative, view.up)),
                      static_cast<float>(dot(relative, view.forward))};
}

struct ScreenVertex
{
    float x{0.0f};
    float y{0.0f};
    float invZ{0.0f};
};

ScreenVertex toScreen(const View& view, const ViewVertex& v)
{
    const float invZ = 1.0f / v.z;
    return ScreenVertex{view.centerX + view.focal * v.x * invZ, view.centerY - view.focal * v.y * invZ, invZ};
}

// ---------------------------------------------------------------- 光栅化

void rasterizeTriangle(const View& view, const ViewVertex& a, const ViewVertex& b, const ViewVertex& c,
                       std::uint32_t color)
{
    // 近平面裁剪：一个三角形被近平面切掉时拆成 1~2 个，否则贴脸时整块会突然消失
    ViewVertex polygon[4];
    int count = 0;
    const ViewVertex* source[3] = {&a, &b, &c};
    for (int i = 0; i < 3; ++i)
    {
        const ViewVertex& current = *source[i];
        const ViewVertex& next = *source[(i + 1) % 3];
        const bool currentInside = current.z >= view.nearZ;
        const bool nextInside = next.z >= view.nearZ;
        if (currentInside)
        {
            polygon[count++] = current;
        }
        if (currentInside != nextInside)
        {
            const float t = (view.nearZ - current.z) / (next.z - current.z);
            polygon[count++] = ViewVertex{current.x + (next.x - current.x) * t, current.y + (next.y - current.y) * t,
                                          view.nearZ};
        }
        if (count >= 4)
        {
            break;
        }
    }
    if (count < 3)
    {
        return;
    }

    ScreenVertex screen[4];
    for (int i = 0; i < count; ++i)
    {
        screen[i] = toScreen(view, polygon[i]);
    }

    const float width = static_cast<float>(gFramebuffer.width);
    const float height = static_cast<float>(gFramebuffer.height);

    for (int fan = 1; fan + 1 < count; ++fan)
    {
        const ScreenVertex& v0 = screen[0];
        const ScreenVertex& v1 = screen[fan];
        const ScreenVertex& v2 = screen[fan + 1];

        const float area = (v1.x - v0.x) * (v2.y - v0.y) - (v2.x - v0.x) * (v1.y - v0.y);
        if (area == 0.0f)
        {
            continue;
        }


        int minX = static_cast<int>(std::floor(std::min(v0.x, std::min(v1.x, v2.x))));
        int maxX = static_cast<int>(std::ceil(std::max(v0.x, std::max(v1.x, v2.x))));
        int minY = static_cast<int>(std::floor(std::min(v0.y, std::min(v1.y, v2.y))));
        int maxY = static_cast<int>(std::ceil(std::max(v0.y, std::max(v1.y, v2.y))));
        minX = std::max(minX, 0);
        minY = std::max(minY, 0);
        maxX = std::min(maxX, static_cast<int>(width) - 1);
        maxY = std::min(maxY, static_cast<int>(height) - 1);
        if (minX > maxX || minY > maxY)
        {
            continue;
        }

        const float invArea = 1.0f / area;
        for (int y = minY; y <= maxY; ++y)
        {
            const float py = static_cast<float>(y) + 0.5f;
            std::uint32_t* colorRow = gFramebuffer.color.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(width);
            float* depthRow = gFramebuffer.depth.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(width);
            for (int x = minX; x <= maxX; ++x)
            {
                const float px = static_cast<float>(x) + 0.5f;
                const float w0 = ((v1.x - px) * (v2.y - py) - (v2.x - px) * (v1.y - py)) * invArea;
                const float w1 = ((v2.x - px) * (v0.y - py) - (v0.x - px) * (v2.y - py)) * invArea;
                const float w2 = 1.0f - w0 - w1;
                if (w0 < 0.0f || w1 < 0.0f || w2 < 0.0f)
                {
                    continue;
                }
                const float invZ = w0 * v0.invZ + w1 * v1.invZ + w2 * v2.invZ;

                if (invZ <= depthRow[x])
                {
                    continue;
                }
                depthRow[x] = invZ;
                colorRow[x] = color;
            }
        }

    }
}

void rasterizeLine(const View& view, const Vec3& worldA, const Vec3& worldB, std::uint32_t color, int thickness)
{
    ViewVertex a = toView(view, worldA);
    ViewVertex b = toView(view, worldB);

    // 近平面裁剪：线段一端跑到相机后面时按 z 求交，否则整条线直接消失
    float t0 = 0.0f;
    float t1 = 1.0f;
    const float dz = b.z - a.z;
    if (std::fabs(dz) < 1e-6f)
    {
        if (a.z < view.nearZ)
        {
            return;
        }
    }
    else
    {
        const float crossing = (view.nearZ - a.z) / dz;
        if (dz > 0.0f)
        {
            t0 = std::max(t0, crossing);
        }
        else
        {
            t1 = std::min(t1, crossing);
        }
    }
    if (t0 >= t1)
    {
        return;
    }
    if (t0 > 0.0f || t1 < 1.0f)
    {
        const ViewVertex originalA = a;
        a = ViewVertex{originalA.x + (b.x - originalA.x) * t0, originalA.y + (b.y - originalA.y) * t0,
                       originalA.z + (b.z - originalA.z) * t0};
        b = ViewVertex{originalA.x + (b.x - originalA.x) * t1, originalA.y + (b.y - originalA.y) * t1,
                       originalA.z + (b.z - originalA.z) * t1};
    }
    const ScreenVertex sa = toScreen(view, a);
    const ScreenVertex sb = toScreen(view, b);

    // 屏幕空间裁剪：贴着相机的那一端投影会被拉到几万像素外，
    // 先在二维上剪掉，既不会留下散点，也省掉无用的 DDA 步数
    float clipT0 = 0.0f;
    float clipT1 = 1.0f;
    const float clipDx = sb.x - sa.x;
    const float clipDy = sb.y - sa.y;
    const float maxX = static_cast<float>(gFramebuffer.width);
    const float maxY = static_cast<float>(gFramebuffer.height);
    // Liang-Barsky：每条边写成 p*t <= q
    const float p[4] = {-clipDx, clipDx, -clipDy, clipDy};
    const float q[4] = {sa.x + 1.0f, maxX + 1.0f - sa.x, sa.y + 1.0f, maxY + 1.0f - sa.y};
    for (int edge = 0; edge < 4; ++edge)
    {
        if (std::fabs(p[edge]) < 1e-6f)
        {
            if (q[edge] < 0.0f)
            {
                return;
            }
            continue;
        }
        const float boundary = q[edge] / p[edge];
        if (p[edge] < 0.0f)
        {
            clipT0 = std::max(clipT0, boundary);
        }
        else
        {
            clipT1 = std::min(clipT1, boundary);
        }
    }
    if (clipT0 >= clipT1)
    {
        return;
    }
    const float startX = sa.x + clipDx * clipT0;
    const float startY = sa.y + clipDy * clipT0;
    const float endX = sa.x + clipDx * clipT1;
    const float endY = sa.y + clipDy * clipT1;
    const float startInvZ = sa.invZ + (sb.invZ - sa.invZ) * clipT0;
    const float endInvZ = sa.invZ + (sb.invZ - sa.invZ) * clipT1;

    const float dx = endX - startX;
    const float dy = endY - startY;
    const int steps = static_cast<int>(std::max(std::fabs(dx), std::fabs(dy)));
    if (steps <= 0)
    {
        return;
    }

    const int width = gFramebuffer.width;
    const int height = gFramebuffer.height;
    for (int i = 0; i <= steps; ++i)
    {
        const float t = static_cast<float>(i) / static_cast<float>(steps);
        const float px = startX + dx * t;
        const float py = startY + dy * t;
        const float invZ = (startInvZ + (endInvZ - startInvZ) * t) * 1.01f;
        const int cx = static_cast<int>(px);
        const int cy = static_cast<int>(py);
        for (int oy = 0; oy < thickness; ++oy)
        {
            for (int ox = 0; ox < thickness; ++ox)
            {
                const int x = cx + ox;
                const int y = cy + oy;
                if (x < 0 || y < 0 || x >= width || y >= height)
                {
                    continue;
                }
                const std::size_t index = static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x);
                if (invZ <= gFramebuffer.depth[index])
                {
                    continue;
                }
                gFramebuffer.depth[index] = invZ;
                gFramebuffer.color[index] = color;
            }
        }
    }
}

// ---------------------------------------------------------------- 着色与三角形发射

const Vec3 kLightDirection = normalized(Vec3(Scalar(0.42), Scalar(0.86), Scalar(0.30)));

std::uint32_t shade(std::uint32_t baseColor, const Vec3& normal, const View& view, const Vec3& centroid)
{
    // 背面直接丢掉：我们的形状都是凸的封闭体，看不到背面
    if (dot(normal, view.eye - centroid) <= Scalar(0))
    {
        return 0u;
    }
    const Scalar lambert = std::max(Scalar(0), dot(normal, kLightDirection));
    const float intensity = 0.34f + 0.66f * static_cast<float>(lambert);
    const float r = static_cast<float>((baseColor >> 16) & 0xFFu) * intensity;
    const float g = static_cast<float>((baseColor >> 8) & 0xFFu) * intensity;
    const float b = static_cast<float>(baseColor & 0xFFu) * intensity;
    return packColor(r, g, b);
}

/// 法线由调用方给：形状本身就是它的法线来源，不用再从绕序里猜，
/// 也就不会有"某个面绕反了整块消失"这种调试地狱。
void emitTriangle(const View& view, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& normal,
                  std::uint32_t baseColor)
{
    const Vec3 centroid = (a + b + c) * Scalar(1.0 / 3.0);
    const std::uint32_t color = shade(baseColor, normal, view, centroid);
    if (color == 0u)
    {
        return;
    }
    rasterizeTriangle(view, toView(view, a), toView(view, b), toView(view, c), color);
}

void emitQuad(const View& view, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3& normal,
              std::uint32_t color)
{
    emitTriangle(view, a, b, c, normal, color);
    emitTriangle(view, a, c, d, normal, color);
}

// ---------------------------------------------------------------- 形状网格

constexpr Scalar kPiLocal = Scalar(3.14159265358979323846);
constexpr Scalar kTwoPiLocal = kPiLocal * Scalar(2);

void emitBoxMesh(const View& view, const Transform3& transform, const Vec3& halfExtents, std::uint32_t color)
{
    const Scalar x = halfExtents[0];
    const Scalar y = halfExtents[1];
    const Scalar z = halfExtents[2];
    const Vec3 local[8] = {Vec3(-x, -y, -z), Vec3(x, -y, -z), Vec3(x, y, -z), Vec3(-x, y, -z),
                           Vec3(-x, -y, z),  Vec3(x, -y, z),  Vec3(x, y, z),  Vec3(-x, y, z)};
    Vec3 world[8];
    for (int i = 0; i < 8; ++i)
    {
        world[i] = transform.transformPoint(local[i]);
    }

    struct Face
    {
        int corner[4];
        Vec3 normal;
    };
    static const Face faces[6] = {
        {{1, 2, 6, 5}, Vec3(Scalar(1), Scalar(0), Scalar(0))},  {{0, 3, 7, 4}, Vec3(Scalar(-1), Scalar(0), Scalar(0))},
        {{3, 2, 6, 7}, Vec3(Scalar(0), Scalar(1), Scalar(0))},  {{0, 1, 5, 4}, Vec3(Scalar(0), Scalar(-1), Scalar(0))},
        {{4, 5, 6, 7}, Vec3(Scalar(0), Scalar(0), Scalar(1))},  {{0, 1, 2, 3}, Vec3(Scalar(0), Scalar(0), Scalar(-1))},
    };

    for (const Face& face : faces)
    {
        const Vec3 worldNormal = transform.transformVector(face.normal);

        emitQuad(view, world[face.corner[0]], world[face.corner[1]], world[face.corner[2]], world[face.corner[3]],
                 worldNormal, color);
    }
}

void emitSphereMesh(const View& view, const Vec3& center, Scalar radius, std::uint32_t color)
{
    constexpr int kLatitudes = 10;
    constexpr int kLongitudes = 18;
    for (int i = 0; i < kLatitudes; ++i)
    {
        const Scalar theta0 = kPiLocal * Scalar(i) / Scalar(kLatitudes);
        const Scalar theta1 = kPiLocal * Scalar(i + 1) / Scalar(kLatitudes);
        for (int j = 0; j < kLongitudes; ++j)
        {
            const Scalar phi0 = kTwoPiLocal * Scalar(j) / Scalar(kLongitudes);
            const Scalar phi1 = kTwoPiLocal * Scalar(j + 1) / Scalar(kLongitudes);

            const Vec3 p00 = center + radius * Vec3(std::sin(theta0) * std::cos(phi0), std::cos(theta0),
                                                    std::sin(theta0) * std::sin(phi0));
            const Vec3 p10 = center + radius * Vec3(std::sin(theta1) * std::cos(phi0), std::cos(theta1),
                                                    std::sin(theta1) * std::sin(phi0));
            const Vec3 p11 = center + radius * Vec3(std::sin(theta1) * std::cos(phi1), std::cos(theta1),
                                                    std::sin(theta1) * std::sin(phi1));
            const Vec3 p01 = center + radius * Vec3(std::sin(theta0) * std::cos(phi1), std::cos(theta0),
                                                    std::sin(theta0) * std::sin(phi1));

            const Vec3 centroid = (p00 + p10 + p11 + p01) * Scalar(0.25);
            emitQuad(view, p00, p10, p11, p01, normalized(centroid - center), color);
        }
    }
}

/// 车削体：profile 是自下而上的一串 (y, 半径)，胶囊就是"半球 + 圆柱 + 半球"。
void emitLatheMesh(const View& view, const Transform3& transform, const Vec3& bodyCenter,
                   const std::vector<std::pair<Scalar, Scalar>>& profile, int longitudes, std::uint32_t color)
{
    for (std::size_t ring = 0; ring + 1 < profile.size(); ++ring)
    {
        const Scalar y0 = profile[ring].first;
        const Scalar r0 = profile[ring].second;
        const Scalar y1 = profile[ring + 1].first;
        const Scalar r1 = profile[ring + 1].second;

        for (int j = 0; j < longitudes; ++j)
        {
            const Scalar phi0 = kTwoPiLocal * Scalar(j) / Scalar(longitudes);
            const Scalar phi1 = kTwoPiLocal * Scalar(j + 1) / Scalar(longitudes);
            const Scalar c0 = std::cos(phi0);
            const Scalar s0 = std::sin(phi0);
            const Scalar c1 = std::cos(phi1);
            const Scalar s1 = std::sin(phi1);

            const Vec3 p00 = transform.transformPoint(Vec3(r0 * c0, y0, r0 * s0));
            const Vec3 p10 = transform.transformPoint(Vec3(r1 * c0, y1, r1 * s0));
            const Vec3 p11 = transform.transformPoint(Vec3(r1 * c1, y1, r1 * s1));
            const Vec3 p01 = transform.transformPoint(Vec3(r0 * c1, y0, r0 * s1));

            const Vec3 centroid = (p00 + p10 + p11 + p01) * Scalar(0.25);
            Vec3 normal = normalized(cross(p10 - p00, p01 - p00));
            if (dot(normal, centroid - bodyCenter) < Scalar(0))
            {
                normal = -normal;
            }
            emitQuad(view, p00, p10, p11, p01, normal, color);
        }
    }
}

void emitCapsuleMesh(const View& view, const Transform3& transform, Scalar radius, Scalar halfHeight,
                     std::uint32_t color)
{
    constexpr int kCapSteps = 3;
    std::vector<std::pair<Scalar, Scalar>> profile;
    profile.reserve(static_cast<std::size_t>(2 * kCapSteps + 3));
    for (int i = 0; i <= kCapSteps; ++i)
    {
        const Scalar angle = -kPiLocal * Scalar(0.5) + kPiLocal * Scalar(0.5) * Scalar(i) / Scalar(kCapSteps);
        profile.emplace_back(-halfHeight + radius * std::sin(angle), radius * std::cos(angle));
    }
    profile.emplace_back(halfHeight, radius);
    for (int i = 0; i <= kCapSteps; ++i)
    {
        const Scalar angle = kPiLocal * Scalar(0.5) * Scalar(i) / Scalar(kCapSteps);
        profile.emplace_back(halfHeight + radius * std::sin(angle), radius * std::cos(angle));
    }

    emitLatheMesh(view, transform, transform.position, profile, 12, color);
}

void emitHullMesh(const View& view, const Transform3& transform, const ConvexHull3& hull, std::uint32_t color)
{
    // 凸包只存支撑平面不存拓扑，所以每个面靠"顶点落在平面上"重新收集，
    // 再绕法线按极角排一圈扇形三角化——和窄相取面用的是同一套判据。
    const Scalar tolerance = std::max(Scalar(1e-4), hull.boundRadius * Scalar(1e-4));
    std::vector<Vec3> polygon;
    polygon.reserve(static_cast<std::size_t>(ConvexHull3::kMaxVertices));

    for (int faceIndex = 0; faceIndex < hull.faceCount; ++faceIndex)
    {
        const Vec3& localNormal = hull.faceNormals[faceIndex];
        const Scalar offset = hull.faceOffsets[faceIndex];

        polygon.clear();
        for (int v = 0; v < hull.vertexCount; ++v)
        {
            if (std::fabs(dot(hull.vertices[v], localNormal) - offset) <= tolerance)
            {
                polygon.push_back(transform.transformPoint(hull.vertices[v]));
            }
        }
        if (polygon.size() < 3)
        {
            continue;
        }

        const Vec3 normal = transform.rotation.rotate(localNormal);
        const Vec3 helper = std::fabs(normal[1]) < Scalar(0.9) ? Vec3(Scalar(0), Scalar(1), Scalar(0))
                                                              : Vec3(Scalar(1), Scalar(0), Scalar(0));
        const Vec3 u = normalized(cross(helper, normal));
        const Vec3 w = cross(normal, u);

        Vec3 center{};
        for (const Vec3& point : polygon)
        {
            center = center + point;
        }
        center = center / Scalar(polygon.size());

        std::sort(polygon.begin(), polygon.end(), [&](const Vec3& lhs, const Vec3& rhs) {
            return std::atan2(dot(lhs - center, w), dot(lhs - center, u)) <
                   std::atan2(dot(rhs - center, w), dot(rhs - center, u));
        });

        for (std::size_t i = 1; i + 1 < polygon.size(); ++i)
        {
            emitTriangle(view, polygon[0], polygon[i], polygon[i + 1], normal, color);
        }
    }
}

void emitBodyMesh(const View& view, const Body3& body, const Shape3& shape, std::uint32_t color)
{
    switch (shape.type)
    {
    case ShapeType3::Sphere:
        emitSphereMesh(view, body.centerOfMass(), shape.sphere.radius, color);
        break;
    case ShapeType3::Box:
        emitBoxMesh(view, body.transform, shape.box.halfExtents, color);
        break;
    case ShapeType3::Capsule:
        emitCapsuleMesh(view, body.transform, shape.capsule.radius, shape.capsule.halfHeight, color);
        break;
    case ShapeType3::Hull:
        emitHullMesh(view, body.transform, shape.hull, color);
        break;
    }
}

// ---------------------------------------------------------------- 地面

constexpr Scalar kGroundHalf = Scalar(200);
constexpr Scalar kGridHalf = Scalar(30);

void renderGround(const View& view)
{
    const std::uint32_t floorColor = 0x2c3546;
    constexpr int kGroundTiles = 16;
    const Scalar tileSize = (kGroundHalf * Scalar(2)) / Scalar(kGroundTiles);
    const Vec3 upNormal(Scalar(0), Scalar(1), Scalar(0));
    for (int ix = 0; ix < kGroundTiles; ++ix)
    {
        const Scalar x0 = -kGroundHalf + tileSize * Scalar(ix);
        const Scalar x1 = x0 + tileSize;
        for (int iz = 0; iz < kGroundTiles; ++iz)
        {
            const Scalar z0 = -kGroundHalf + tileSize * Scalar(iz);
            const Scalar z1 = z0 + tileSize;
            emitQuad(view, Vec3(x0, Scalar(0), z0), Vec3(x1, Scalar(0), z0), Vec3(x1, Scalar(0), z1),
                     Vec3(x0, Scalar(0), z1), upNormal, floorColor);
        }
    }

    const int gridLines = static_cast<int>(kGridHalf);
    for (int i = -gridLines; i <= gridLines; ++i)
    {
        const Scalar offset = Scalar(i);
        const bool major = (i % 5) == 0;
        const std::uint32_t color = major ? 0x8494b2u : 0x63718a;
        const int thickness = major ? 2 : 1;
        rasterizeLine(view, Vec3(offset, Scalar(0.001), -kGridHalf), Vec3(offset, Scalar(0.001), kGridHalf), color,
                      thickness);
        rasterizeLine(view, Vec3(-kGridHalf, Scalar(0.001), offset), Vec3(kGridHalf, Scalar(0.001), offset), color,
                      thickness);
    }
}

// ---------------------------------------------------------------- 场景

Scene3 gScene;
std::vector<BodyHandle> gBodies;
/// 软体不在 gBodies 里（它们不是刚体），清场与重建都得单独过一遍句柄。
std::vector<SoftBodyHandle> gSoftBodies;
/// 载具要每步施加悬挂力，所以必须在沙盒里活一份；
/// 布娃娃是纯刚体 + 关节，塞进 gBodies 就能渲染、能清场，不需要额外持有。
RaycastVehicle3 gVehicle;
bool gHasVehicle = false;
BodyHandle gGround{};
bool gGroundReady = false;
ShapeType3 gSpawnType = ShapeType3::Box;
Scalar gSpawnSize = Scalar(0.5);
bool gPaused = false;
bool gGravity = true;
bool gShowHelp = true;
float gStepMs = 0.0f;
float gFps = 0.0f;
std::uint32_t gRandomState = 0x20240117u;

Scalar nextRandom()
{
    gRandomState = gRandomState * 1664525u + 1013904223u;
    return static_cast<Scalar>(static_cast<int>((gRandomState >> 9) % 2001) - 1000) / Scalar(1000);
}

std::uint32_t paletteColor(int index)
{
    static const std::uint32_t colors[8] = {0x5ea6dcu, 0xe8945cu, 0x80c496u, 0xce7ebau,
                                           0xecc46cu, 0x9498e8u, 0x70c8ccu, 0xe27a80u};
    const int wrapped = ((index % 8) + 8) % 8;
    return colors[static_cast<std::size_t>(wrapped)];
}

const char* shapeName(ShapeType3 type)
{
    switch (type)
    {
    case ShapeType3::Box:
        return "box";
    case ShapeType3::Sphere:
        return "sphere";
    case ShapeType3::Capsule:
        return "capsule";
    case ShapeType3::Hull:
        return "hull";
    }
    return "?";
}

void ensureGround()
{
    if (gGroundReady)
    {
        return;
    }
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(-0.5), Scalar(0)));
    gGround = gScene.createBody(def);
    gScene.setShape(gGround, Shape3::makeBox(kGroundHalf, Scalar(0.5), kGroundHalf));
    gGroundReady = true;
}

BodyHandle spawnShape(ShapeType3 type, Scalar size, const Vec3& position, const Vec3& velocity, Scalar yaw = Scalar(0))
{
    Shape3 shape;
    switch (type)
    {
    case ShapeType3::Box:
        shape = Shape3::makeBox(size, size, size);
        break;
    case ShapeType3::Sphere:
        shape = Shape3::makeSphere(size * Scalar(1.1));
        break;
    case ShapeType3::Capsule:
        shape = Shape3::makeCapsule(size * Scalar(0.62), size);
        break;
    case ShapeType3::Hull:
        // 八棱柱：能滚、能立，还能一眼看出是多面体而不是圆柱
        shape = Shape3::makeHullCylinder(8, size * Scalar(0.9), size * Scalar(0.55));
        break;
    }

    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(position)
        .setRotation(Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(1), Scalar(0)), yaw))
        .setMassData(computeMass(shape, Scalar(700)))
        .setMaterial(Scalar(0.55), Scalar(0.12))
        .setLinearVelocity(velocity);

    const BodyHandle handle = gScene.createBody(def);
    gScene.setShape(handle, shape);
    gBodies.push_back(handle);
    return handle;
}

void clearSoftBodies()
{
    for (const SoftBodyHandle handle : gSoftBodies)
    {
        gScene.destroySoftBody(handle);
    }
    gSoftBodies.clear();
}

void clearDynamicBodies()
{
    // 载具的底盘也在 gBodies 里：先把它摘出来交给载具自己删，
    // 免得"底盘被删了但载具还拿着句柄"这种悬空状态。
    if (gHasVehicle)
    {
        const BodyHandle chassis = gVehicle.chassis();
        gBodies.erase(std::remove(gBodies.begin(), gBodies.end(), chassis), gBodies.end());
        gVehicle.destroy(gScene);
        gHasVehicle = false;
    }
    for (const BodyHandle handle : gBodies)
    {
        gScene.destroyBody(handle);
    }
    gBodies.clear();

    clearSoftBodies();
}

void applyGravitySetting()
{
    gScene.world().gravity = gGravity ? Vec3(Scalar(0), Scalar(-9.81), Scalar(0)) : Vec3(Scalar(0), Scalar(0), Scalar(0));
    gScene.wakeAll();
}

void resetScene()
{
    ensureGround();
    clearDynamicBodies();
    applyGravitySetting();

    // 3x3x4 的砖堆，每块留 3 mm 缝，落定后是一面干净的砖塔
    for (int layer = 0; layer < 4; ++layer)
    {
        for (int x = -1; x <= 1; ++x)
        {
            for (int z = -1; z <= 1; ++z)
            {
                spawnShape(ShapeType3::Box, Scalar(0.5),
                           Vec3(Scalar(x) * Scalar(1.03), Scalar(0.52) + Scalar(layer) * Scalar(1.03),
                                Scalar(z) * Scalar(1.03)),
                           Vec3(Scalar(0), Scalar(0), Scalar(0)));
            }
        }
    }

    // 塔顶再放两个球和一根胶囊，落上去能看出滚动和倾倒
    spawnShape(ShapeType3::Sphere, Scalar(0.45), Vec3(Scalar(0), Scalar(4.6), Scalar(0)), Vec3(Scalar(0), Scalar(0), Scalar(0)));
    spawnShape(ShapeType3::Capsule, Scalar(0.45), Vec3(Scalar(2.6), Scalar(1.4), Scalar(0.8)), Vec3(Scalar(0), Scalar(0), Scalar(0)));

    // 侧面放两个凸包：八棱柱躺下来会滚，立起来会倒，一眼能看出多面体的接触面
    spawnShape(ShapeType3::Hull, Scalar(0.5), Vec3(Scalar(-2.8), Scalar(1.2), Scalar(-1.6)), Vec3(Scalar(0), Scalar(0), Scalar(0)));
    spawnShape(ShapeType3::Hull, Scalar(0.4), Vec3(Scalar(-2.4), Scalar(3.0), Scalar(1.8)), Vec3(Scalar(0), Scalar(0), Scalar(0)));
    gScene.wakeAll();
}

void dropBurst()
{
    for (int i = 0; i < 14; ++i)
    {
        const ShapeType3 type = (i % 3 == 0) ? ShapeType3::Sphere : ((i % 5 == 0) ? ShapeType3::Capsule : ShapeType3::Box);
        const Scalar size = Scalar(0.3) + std::fabs(nextRandom()) * Scalar(0.25);
        const Vec3 position(nextRandom() * Scalar(1.6), Scalar(6.5) + std::fabs(nextRandom()) * Scalar(2.0),
                            nextRandom() * Scalar(1.6));
        spawnShape(type, size, position, Vec3(nextRandom() * Scalar(1.5), Scalar(0), nextRandom() * Scalar(1.5)),
                nextRandom() * Scalar(3));
    }
}

void spawnRagdoll()
{
    RagdollDef3 def;
    def.position = Vec3(Scalar(0), Scalar(2.6), Scalar(0));
    Ragdoll3 ragdoll;
    ragdoll.build(gScene, def);
    if (!ragdoll.valid())
    {
        return;
    }
    // 侧向一推：让它落地时有点动静，而不是笔直地掉下去
    ragdoll.applyImpact(gScene, ragdoll.centerOfMass(gScene), Vec3(Scalar(70), Scalar(30), Scalar(-45)));
    for (const BodyHandle handle : ragdoll.bodies())
    {
        gBodies.push_back(handle);
    }
    gScene.wakeAll();
}

void spawnVehicle()
{
    if (gHasVehicle)
    {
        return;
    }
    VehicleDef3 def;
    def.position = Vec3(Scalar(0), Scalar(1.2), Scalar(-6.5));
    def.wheels = {
        WheelDef3{Vec3(Scalar(-0.8), Scalar(-0.35), Scalar(1.2)), Scalar(0.32), true, false},
        WheelDef3{Vec3(Scalar(0.8), Scalar(-0.35), Scalar(1.2)), Scalar(0.32), true, false},
        WheelDef3{Vec3(Scalar(-0.8), Scalar(-0.35), Scalar(-1.2)), Scalar(0.32), false, true},
        WheelDef3{Vec3(Scalar(0.8), Scalar(-0.35), Scalar(-1.2)), Scalar(0.32), false, true},
    };
    gVehicle.build(gScene, def);
    if (!gVehicle.valid())
    {
        return;
    }
    gHasVehicle = true;
    gBodies.push_back(gVehicle.chassis());
    gScene.wakeAll();
}

void spawnPulley()
{
    // 一根绕过定滑轮的绳：两端各挂一个箱子，加权总绳长守恒，所以一边下、另一边就上
    const Vec3 groundA(Scalar(-2.2), Scalar(5.4), Scalar(0));
    const Vec3 groundB(Scalar(2.2), Scalar(5.4), Scalar(0));

    BodyDef3 post;
    post.setType(BodyType::Static).setPosition(groundA);
    const BodyHandle postLeft = gScene.createBody(post);
    gScene.setShape(postLeft, Shape3::makeBox(Scalar(0.12), Scalar(0.12), Scalar(0.12)));
    gBodies.push_back(postLeft);

    BodyDef3 postRight = post;
    postRight.setPosition(groundB);
    const BodyHandle postRightHandle = gScene.createBody(postRight);
    gScene.setShape(postRightHandle, Shape3::makeBox(Scalar(0.12), Scalar(0.12), Scalar(0.12)));
    gBodies.push_back(postRightHandle);

    const BodyHandle left = spawnShape(ShapeType3::Box, Scalar(0.45), Vec3(Scalar(-2.2), Scalar(4.2), Scalar(0)),
                                       Vec3(Scalar(0), Scalar(0), Scalar(0)));
    const BodyHandle right = spawnShape(ShapeType3::Hull, Scalar(0.5), Vec3(Scalar(2.2), Scalar(2.9), Scalar(0)),
                                        Vec3(Scalar(0), Scalar(0), Scalar(0)));

    JointDef3 def;
    def.type = JointType3::Pulley;
    def.setBodies(left, right).setAnchors(Vec3::zero(), Vec3::zero());
    // 左边方块比右边八棱柱重，绳子总长不变，所以左降右升
    def.setPulley(groundA, groundB, Scalar(1));
    gScene.addJoint(def);
    gScene.wakeAll();
}

void spawnGearTrain()
{
    // 一对"齿轮"：两根横杆各自钉在静态轴承上绕 Z 轴自转，齿轮关节 ratio = -1 把转速反向锁在一起。
    // 主动杆带马达，从动杆只能跟着反向转，画面上一眼能看出耦合。
    const Vec3 centerA(Scalar(-1.6), Scalar(2.4), Scalar(0));
    const Vec3 centerB(Scalar(1.6), Scalar(2.4), Scalar(0));
    const Vec3 axis(Scalar(0), Scalar(0), Scalar(1));

    const auto addBearing = [](const Vec3& position) {
        BodyDef3 def;
        def.setType(BodyType::Static).setPosition(position);
        const BodyHandle handle = gScene.createBody(def);
        gScene.setShape(handle, Shape3::makeSphere(Scalar(0.14)));
        gBodies.push_back(handle);
        return handle;
    };

    const auto addArm = [](const Vec3& position) {
        const Shape3 shape = Shape3::makeBox(Scalar(0.85), Scalar(0.09), Scalar(0.09));
        BodyDef3 def;
        def.setType(BodyType::Dynamic)
            .setPosition(position)
            .setMassData(computeMass(shape, Scalar(900)))
            .setMaterial(Scalar(0.4), Scalar(0.05));
        const BodyHandle handle = gScene.createBody(def);
        gScene.setShape(handle, shape);
        gBodies.push_back(handle);
        return handle;
    };

    const BodyHandle bearingA = addBearing(centerA);
    const BodyHandle bearingB = addBearing(centerB);
    const BodyHandle armA = addArm(centerA);
    const BodyHandle armB = addArm(centerB);

    JointDef3 revoluteA;
    revoluteA.type = JointType3::Revolute;
    revoluteA.setBodies(armA, bearingA).setAnchors(Vec3::zero(), Vec3::zero()).setAxis(axis);
    revoluteA.setMotor(Scalar(2.5), Scalar(280));
    gScene.addJoint(revoluteA);

    JointDef3 revoluteB;
    revoluteB.type = JointType3::Revolute;
    revoluteB.setBodies(armB, bearingB).setAnchors(Vec3::zero(), Vec3::zero()).setAxis(axis);
    gScene.addJoint(revoluteB);

    JointDef3 gear;
    gear.type = JointType3::Gear;
    gear.setBodies(armA, armB).setGear(axis, axis, Scalar(-1));
    gScene.addJoint(gear);
    gScene.wakeAll();
}

void spawnRackPinion()
{
    // 齿条-齿轮：齿轮由铰链钉在静态轴承上带马达，齿条被滑轨按住只能沿 X 滑，
    // 两者用 RackPinion 连起来，齿条位移 = 半径 · 齿轮转角。
    const Scalar radius = Scalar(0.55);
    const Vec3 pinionCenter(Scalar(0), Scalar(3.2), Scalar(0));
    const Vec3 rackCenter(Scalar(0), pinionCenter[1] - radius - Scalar(0.1), Scalar(0));
    // 圆柱工厂造出来的盘是"轴朝 +Y"的，绕 X 转 90° 让它立起来：轮面朝镜头，轴指向 +Z。
    const Rotation3 upright = Rotation3::fromAxisAngle(Vec3(Scalar(1), Scalar(0), Scalar(0)), kPi * Scalar(0.5));
    const Vec3 pinionAxis(Scalar(0), Scalar(1), Scalar(0));

    const auto addStatic = [](const Vec3& position, const Shape3& shape) {
        BodyDef3 def;
        def.setType(BodyType::Static).setPosition(position);
        const BodyHandle handle = gScene.createBody(def);
        gScene.setShape(handle, shape);
        gBodies.push_back(handle);
        return handle;
    };

    const BodyHandle bearing = addStatic(pinionCenter, Shape3::makeSphere(Scalar(0.12)));
    const BodyHandle rail = addStatic(rackCenter, Shape3::makeBox(Scalar(2.2), Scalar(0.02), Scalar(0.2)));

    const Shape3 pinionShape = Shape3::makeHullCylinder(16, radius, Scalar(0.12));
    BodyDef3 pinionDef;
    pinionDef.setType(BodyType::Dynamic)
        .setPosition(pinionCenter)
        .setRotation(upright)
        .setMassData(computeMass(pinionShape, Scalar(900)))
        .setMaterial(Scalar(0.4), Scalar(0.05));
    const BodyHandle pinion = gScene.createBody(pinionDef);
    gScene.setShape(pinion, pinionShape);
    gBodies.push_back(pinion);

    const Shape3 rackShape = Shape3::makeBox(Scalar(1.6), Scalar(0.12), Scalar(0.16));
    BodyDef3 rackDef;
    rackDef.setType(BodyType::Dynamic)
        .setPosition(rackCenter)
        .setMassData(computeMass(rackShape, Scalar(700)))
        .setMaterial(Scalar(0.4), Scalar(0.05));
    const BodyHandle rack = gScene.createBody(rackDef);
    gScene.setShape(rack, rackShape);
    gBodies.push_back(rack);

    JointDef3 hinge;
    hinge.type = JointType3::Revolute;
    hinge.setBodies(pinion, bearing).setAnchors(Vec3::zero(), Vec3::zero()).setAxis(pinionAxis);
    hinge.setMotor(Scalar(2.5), Scalar(320));
    gScene.addJoint(hinge);

    JointDef3 slide;
    slide.type = JointType3::Prismatic;
    slide.setBodies(rack, rail).setAnchors(Vec3::zero(), Vec3::zero()).setAxis(Vec3(Scalar(1), Scalar(0), Scalar(0)));
    // 给滑轨加行程，齿条滑到导轨端头就停住，不会一路跑出画面
    slide.setLimit(Scalar(-1.1), Scalar(1.1));
    gScene.addJoint(slide);

    JointDef3 mesh;
    mesh.type = JointType3::RackPinion;
    mesh.setBodies(rack, pinion).setRackPinion(Vec3(Scalar(1), Scalar(0), Scalar(0)), pinionAxis, radius);
    gScene.addJoint(mesh);
    gScene.wakeAll();
}

void spawnBreakable()
{
    // 可断关节：一块平台吊在四根"只能受 2500 N"的绳上，静置时每根约 1.25 kN 撑得住；
    // 一颗 600 kg 的铁球从平台上方砸下来，张力峰值把四根绳一起拉断，平台带着球落到地面。
    const Scalar beamY = Scalar(5.6);
    const Scalar platformY = Scalar(2.6);

    const auto addStatic = [](const Vec3& position, const Shape3& shape) {
        BodyDef3 def;
        def.setType(BodyType::Static).setPosition(position);
        const BodyHandle handle = gScene.createBody(def);
        gScene.setShape(handle, shape);
        gBodies.push_back(handle);
        return handle;
    };

    const Shape3 beamShape = Shape3::makeBox(Scalar(2), Scalar(0.06), Scalar(0.25));
    const BodyHandle beam = addStatic(Vec3(Scalar(0), beamY, Scalar(0)), beamShape);

    const Shape3 platformShape = Shape3::makeBox(Scalar(1.3), Scalar(0.1), Scalar(0.7));
    BodyDef3 platformDef;
    platformDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), platformY, Scalar(0)))
        .setMassData(computeMass(platformShape, Scalar(700)))
        .setMaterial(Scalar(0.6), Scalar(0));
    const BodyHandle platform = gScene.createBody(platformDef);
    gScene.setShape(platform, platformShape);
    gBodies.push_back(platform);

    // 四根绳：梁底四角连到平台四角，长度取创建时刻的实际间距
    for (int sx = -1; sx <= 1; sx += 2)
    {
        for (int sz = -1; sz <= 1; sz += 2)
        {
            const Vec3 anchorA(Scalar(sx) * Scalar(1.7), -Scalar(0.06), Scalar(sz) * Scalar(0.2));
            const Vec3 anchorB(Scalar(sx) * Scalar(1.2), Scalar(0.1), Scalar(sz) * Scalar(0.5));
            const Vec3 worldA = Vec3(Scalar(0), beamY, Scalar(0)) + anchorA;
            const Vec3 worldB = Vec3(Scalar(0), platformY, Scalar(0)) + anchorB;

            JointDef3 rope;
            rope.type = JointType3::Distance;
            rope.setBodies(beam, platform).setAnchors(anchorA, anchorB).setLength(length(worldB - worldA));
            rope.setBreakForce(Scalar(2500));
            gScene.addJoint(rope);
        }
    }

    const Shape3 ballShape = Shape3::makeSphere(Scalar(0.55));
    BodyDef3 ballDef;
    ballDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(4.6), Scalar(0)))
        .setMassData(computeMass(ballShape, Scalar(900)))
        .setMaterial(Scalar(0.4), Scalar(0.1));
    const BodyHandle ball = gScene.createBody(ballDef);
    gScene.setShape(ball, ballShape);
    gBodies.push_back(ball);

    gScene.wakeAll();
}

void explodeScene()

{
    const Vec3 center(Scalar(0), Scalar(1.3), Scalar(0));
    for (const BodyHandle handle : gBodies)
    {
        Body3* body = gScene.getBody(handle);
        if (body == nullptr || !body->isDynamic())
        {
            continue;
        }
        Vec3 direction = body->centerOfMass() - center;
        if (length(direction) < Scalar(0.3))
        {
            direction = Vec3(Scalar(0), Scalar(1), Scalar(0));
        }
        direction = normalized(direction);
        applyLinearImpulse(*body, direction * (body->massData.mass * Scalar(4.2)));
        applyAngularImpulse(*body, Angular3(direction * (body->massData.mass * Scalar(0.35))));
        body->awake = true;
        body->sleepTime = Scalar(0);
    }
}

// ---------------------------------------------------------------- 调试绘制

std::uint32_t packColor(DebugColor color)
{
    return (static_cast<std::uint32_t>(color.r) << 16) | (static_cast<std::uint32_t>(color.g) << 8) |
           static_cast<std::uint32_t>(color.b);
}

bool gShowAabb = false;
bool gShowContacts = false;
bool gShowCenters = false;

/// 引擎只吐线段与点，这里把点画成一个随相机距离放大缩小的三轴十字。
struct SandboxDebugSink final : DebugDrawSink3
{
    explicit SandboxDebugSink(const View& cameraView) : view(cameraView) {}

    const View& view;

    void line(const Vec3& a, const Vec3& b, DebugColor color) override
    {
        rasterizeLine(view, a, b, packColor(color), 2);
    }

    void point(const Vec3& position, Scalar size, DebugColor color) override
    {
        const std::uint32_t packed = packColor(color);
        const Scalar arm = std::max(size, gCamera.distance * Scalar(0.006));
        rasterizeLine(view, position - Vec3(arm, Scalar(0), Scalar(0)), position + Vec3(arm, Scalar(0), Scalar(0)), packed, 2);
        rasterizeLine(view, position - Vec3(Scalar(0), arm, Scalar(0)), position + Vec3(Scalar(0), arm, Scalar(0)), packed, 2);
        rasterizeLine(view, position - Vec3(Scalar(0), Scalar(0), arm), position + Vec3(Scalar(0), Scalar(0), arm), packed, 2);
    }
};

/// 关节线常开（否则吊着的东西看起来像在飞），软体连杆与粒子也常开；
/// AABB / 接触点 / 质心按开关叠加。
void renderDebugOverlay(const View& view)
{
    DebugDrawFlags flags = DebugDrawFlags::Joints | DebugDrawFlags::SoftBodies;
    if (gShowAabb)
    {
        flags = flags | DebugDrawFlags::Aabbs;
    }
    if (gShowContacts)
    {
        flags = flags | DebugDrawFlags::Contacts;
    }
    if (gShowCenters)
    {
        flags = flags | DebugDrawFlags::CentersOfMass;
    }

    SandboxDebugSink sink{view};
    gScene.debugDraw(sink, flags);
}

// ---------------------------------------------------------------- 拾取与交互

bool groundHit(const View& view, float screenX, float screenY, Vec3& hit)
{
    const float dx = (screenX - view.centerX) / view.focal;
    const float dy = -(screenY - view.centerY) / view.focal;
    const Vec3 direction = normalized(view.forward + view.right * Scalar(dx) + view.up * Scalar(dy));
    if (std::fabs(direction[1]) < Scalar(1e-4))
    {
        return false;
    }
    const Scalar t = -view.eye[1] / direction[1];
    if (t <= Scalar(0))
    {
        return false;
    }
    hit = view.eye + direction * t;
    hit[0] = std::max(-kGroundHalf + Scalar(1), std::min(kGroundHalf - Scalar(1), hit[0]));
    hit[2] = std::max(-kGroundHalf + Scalar(1), std::min(kGroundHalf - Scalar(1), hit[2]));
    hit[1] = Scalar(0);
    return true;
}

/// 球形关节的锥形限制：两根一样长的摆臂并排挂在静态支点上，左边限位 25°、右边不限。
/// 同样一脚踢出去，左边摆到 25° 就折不动了，右边会一路甩到 60° 以上。
void spawnConeLimit()
{
    const Scalar topY = Scalar(2.4);
    const Scalar halfHeight = Scalar(0.55);
    const Scalar radius = Scalar(0.07);
    const Shape3 armShape = Shape3::makeCapsule(radius, halfHeight);

    const auto addArm = [&](Scalar baseX, bool limited) {
        BodyDef3 anchorDef;
        anchorDef.setType(BodyType::Static).setPosition(Vec3(baseX, topY, Scalar(0)));
        const BodyHandle anchor = gScene.createBody(anchorDef);
        gScene.setShape(anchor, Shape3::makeSphere(Scalar(0.1)));
        gBodies.push_back(anchor);

        BodyDef3 armDef;
        armDef.setType(BodyType::Dynamic)
            .setPosition(Vec3(baseX, topY - halfHeight, Scalar(0)))
            .setMassData(computeMass(armShape, Scalar(300)))
            .setMaterial(Scalar(0.5), Scalar(0));
        const BodyHandle arm = gScene.createBody(armDef);
        gScene.setShape(arm, armShape);
        gBodies.push_back(arm);

        JointDef3 joint;
        joint.type = JointType3::Spherical;
        joint.setBodies(anchor, arm).setAnchors(Vec3::zero(), Vec3(Scalar(0), halfHeight, Scalar(0)));
        if (limited)
        {
            joint.setConeLimit(Vec3(Scalar(0), Scalar(-1), Scalar(0)), Vec3(Scalar(0), Scalar(-1), Scalar(0)), Scalar(0.4363));
        }
        gScene.addJoint(joint);

        // 末端一记横踢：能量一样，只是一个被锥体挡住、一个自由甩开
        Body3* body = gScene.getBody(arm);
        if (body != nullptr)
        {
            const Vec3 tip = body->transform.transformPoint(Vec3(Scalar(0), -halfHeight, Scalar(0)));
            applyImpulseAtPoint(*body, Vec3(Scalar(8), Scalar(0), Scalar(0)), tip);
            body->awake = true;
            body->sleepTime = Scalar(0);
        }
    };

    addArm(Scalar(-0.9), true);
    addArm(Scalar(0.9), false);
}

/// 球形关节的扭转限位：一片水平桨叶挂在静态支点上，绕竖轴自转被卡在 ±30°。
/// 给一记绕 +Y 的角冲量，右半边桨叶转到 30° 就被顶住，黄色轴与两条限位方位就是允许范围。
void spawnTwistLimit()
{
    const Scalar topY = Scalar(2.6);
    const Shape3 bladeShape = Shape3::makeBox(Vec3(Scalar(0.12), Scalar(0.06), Scalar(0.7)));

    BodyDef3 anchorDef;
    anchorDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), topY + Scalar(0.35), Scalar(0)));
    const BodyHandle anchor = gScene.createBody(anchorDef);
    gScene.setShape(anchor, Shape3::makeSphere(Scalar(0.1)));
    gBodies.push_back(anchor);

    BodyDef3 bladeDef;
    bladeDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), topY, Scalar(0)))
        .setMassData(computeMass(bladeShape, Scalar(400)))
        .setMaterial(Scalar(0.4), Scalar(0));
    const BodyHandle blade = gScene.createBody(bladeDef);
    gScene.setShape(blade, bladeShape);
    gBodies.push_back(blade);

    JointDef3 joint;
    joint.type = JointType3::Spherical;
    joint.setBodies(anchor, blade).setAnchors(Vec3(Scalar(0), Scalar(-0.35), Scalar(0)), Vec3::zero());
    joint.setAxis(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    joint.setTwistLimit(Scalar(-0.5236), Scalar(0.5236));
    gScene.addJoint(joint);

    // 绕竖轴的角冲量：桨叶转起来，撞到 30° 那颗"隐形的挡块"就停
    Body3* body = gScene.getBody(blade);
    if (body != nullptr)
    {
        applyAngularImpulse(*body, Angular3(Vec3(Scalar(0), Scalar(1.2), Scalar(0))));
        body->awake = true;
        body->sleepTime = Scalar(0);
    }
}

/// 软限位对照：两副锥形限位完全一样（25°），左边是硬限位、右边给了 3 Hz 的弹簧-阻尼。
/// 同样一脚横踢：左边贴住 25° 就折不动，右边会先陷进去一点、再弹回来慢慢收敛。
void spawnSoftLimit()
{
    const Scalar topY = Scalar(2.4);
    const Scalar halfHeight = Scalar(0.55);
    const Scalar radius = Scalar(0.07);
    const Shape3 armShape = Shape3::makeCapsule(radius, halfHeight);

    const auto addArm = [&](Scalar baseX, bool soft) {
        BodyDef3 anchorDef;
        anchorDef.setType(BodyType::Static).setPosition(Vec3(baseX, topY, Scalar(0)));
        const BodyHandle anchor = gScene.createBody(anchorDef);
        gScene.setShape(anchor, Shape3::makeSphere(Scalar(0.1)));
        gBodies.push_back(anchor);

        BodyDef3 armDef;
        armDef.setType(BodyType::Dynamic)
            .setPosition(Vec3(baseX, topY - halfHeight, Scalar(0)))
            .setMassData(computeMass(armShape, Scalar(300)))
            .setMaterial(Scalar(0.5), Scalar(0));
        const BodyHandle arm = gScene.createBody(armDef);
        gScene.setShape(arm, armShape);
        gBodies.push_back(arm);

        JointDef3 joint;
        joint.type = JointType3::Spherical;
        joint.setBodies(anchor, arm).setAnchors(Vec3::zero(), Vec3(Scalar(0), halfHeight, Scalar(0)));
        joint.setConeLimit(Vec3(Scalar(0), Scalar(-1), Scalar(0)), Vec3(Scalar(0), Scalar(-1), Scalar(0)), Scalar(0.4363));
        if (soft)
        {
            joint.setLimitSoftness(Scalar(3), Scalar(1));
        }
        gScene.addJoint(joint);

        Body3* body = gScene.getBody(arm);
        if (body != nullptr)
        {
            const Vec3 tip = body->transform.transformPoint(Vec3(Scalar(0), -halfHeight, Scalar(0)));
            applyImpulseAtPoint(*body, Vec3(Scalar(8), Scalar(0), Scalar(0)), tip);
            body->awake = true;
            body->sleepTime = Scalar(0);
        }
    };

    addArm(Scalar(-0.9), false);
    addArm(Scalar(0.9), true);
}

/// 软体：一张四角钉死的蹦床 + 一个从高处落下的球，旁边再挂一根绳。
/// 布在 X-Z 平面上铺开（`makeLattice` 铺的是前两个轴 X-Y，这里把 Y 换到 Z），四角钉死。
/// 14×14 而不是 10×10：格距太粗时球会从格子缝里陷进去半截。
void spawnSoftCloth()
{
    clearSoftBodies();

    const Scalar half = Scalar(1.5);
    const int cols = 14;
    const int rows = 14;
    SoftBody3 sheet = SoftBody3::makeLattice(Vec3(-half, -half, Scalar(0)), Vec3(Scalar(2) * half, Scalar(2) * half,
                                                                                  Scalar(0)),
                                             cols, rows, Scalar(2.5), Scalar(1e-5));
    for (int i = 0; i < sheet.particleCount(); ++i)
    {
        const Vec3 p = sheet.particlePosition(i);
        sheet.setParticlePosition(i, Vec3(p.data[0], Scalar(1.2), p.data[1]));
    }
    sheet.pin(0);
    sheet.pin(cols - 1);
    sheet.pin((rows - 1) * cols);
    sheet.pin(rows * cols - 1);
    gSoftBodies.push_back(gScene.addSoftBody(sheet));

    // 旁边挂一根绳：钉死的粒子换色，一眼能看出哪端固定
    gSoftBodies.push_back(gScene.addSoftBody(
        SoftBody3::makeRope(Vec3(Scalar(2.4), Scalar(3.2), Scalar(0)), Vec3(Scalar(2.4), Scalar(1.4), Scalar(0)), 8,
                            Scalar(0.6), Scalar(0))));

    // 0.8 kg 的球：球太重、布又太软时，球会像穿过帘子一样从网格里压下去
    const Scalar radius = Scalar(0.35);
    MassData3 ballMass;
    ballMass.mass = Scalar(0.8);
    const Scalar inertia = Scalar(0.4) * Scalar(0.8) * radius * radius;
    ballMass.localInertia = Inertia3::fromDiagonal(Vec3(inertia, inertia, inertia));
    BodyDef3 ballDef;
    ballDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(3.2), Scalar(0)))
        .setMassData(ballMass)
        .setMaterial(Scalar(0.5), Scalar(0));
    const BodyHandle ball = gScene.createBody(ballDef);
    gScene.setShape(ball, Shape3::makeSphere(radius));
    gBodies.push_back(ball);

    gScene.wakeAll();
}

void renderScene()
{
    const View view = buildView();
    clearFramebuffer(0x1a2233u, 0x0b0f16u);
    renderGround(view);

    for (const BodyHandle handle : gBodies)
    {
        const Body3* body = gScene.getBody(handle);
        const Shape3* shape = gScene.getShape(handle);
        if (body == nullptr || shape == nullptr)
        {
            continue;
        }
        emitBodyMesh(view, *body, *shape, paletteColor(static_cast<int>(handle.index)));
    }

    renderDebugOverlay(view);

    // 射线悬挂的轮子没有刚体，画成小球挂上去，方便看清车是怎么"站"在四条射线上的
    if (gHasVehicle)
    {
        for (std::size_t index = 0; index < gVehicle.def().wheels.size(); ++index)
        {
            emitSphereMesh(view, gVehicle.wheelWorldPosition(gScene, index), gVehicle.def().wheels[index].radius,
                           0x2a2f3au);
        }
    }
}

// ---------------------------------------------------------------- 窗口与 HUD

HWND gWindow = nullptr;
HDC gMemoryDc = nullptr;
HBITMAP gMemoryBitmap = nullptr;
HGDIOBJ gMemoryOldBitmap = nullptr;
HFONT gFont = nullptr;
int gViewWidth = 1180;
int gViewHeight = 760;
bool gRunning = true;
bool gFullscreen = false;
WINDOWPLACEMENT gSavedPlacement{};
LONG_PTR gSavedStyle = 0;

bool gOrbiting = false;
bool gPanning = false;
int gMouseX = 0;
int gMouseY = 0;
int gLastMouseX = 0;
int gLastMouseY = 0;
bool gMouseMoved = false;

void drawHud()
{
    SetBkMode(gMemoryDc, TRANSPARENT);
    SetTextColor(gMemoryDc, RGB(216, 226, 240));
    SelectObject(gMemoryDc, gFont);

    char buffer[256];
    const View view = buildView();
    (void)view;

    int y = 12;
    const auto line = [&](const char* text) {
        TextOutA(gMemoryDc, 14, y, text, static_cast<int>(std::strlen(text)));
        y += 17;
    };

    std::snprintf(buffer, sizeof(buffer), "CRYONUX 3D SANDBOX    bodies %d   pairs %d   contacts %d   awake %d",
                  gScene.bodyCount(), gScene.lastPairCount(), gScene.contactPointCount(), gScene.awakeBodyCount());
    line(buffer);

    std::snprintf(buffer, sizeof(buffer), "step %.2f ms    %.0f fps    camera %.1f m    spawn %s  size %.2f", static_cast<double>(gStepMs),
                  static_cast<double>(gFps), static_cast<double>(gCamera.distance), shapeName(gSpawnType),
                  static_cast<double>(gSpawnSize));
    line(buffer);

    std::snprintf(buffer, sizeof(buffer), "t %.2f s    gravity %s    %s", static_cast<double>(gScene.simulationTime),
                  gGravity ? "on" : "off", gPaused ? "PAUSED" : "running");
    line(buffer);

    if (gScene.softBodyCount() > 0)
    {
        std::snprintf(buffer, sizeof(buffer), "soft bodies %d   soft contacts %d   worst link stretch %.2f %%",
                      gScene.softBodyCount(), gScene.softContactCount(),
                      static_cast<double>(gScene.softBodyMaxStretch() * Scalar(100)));
        line(buffer);
    }

    if (gShowHelp)
    {
        y += 6;
        SetTextColor(gMemoryDc, RGB(140, 156, 178));
        line("LMB drag orbit   MMB drag pan   wheel zoom   RMB click spawn at cursor");
        line("1 box   2 sphere   3 capsule   4 hull   [ ] size   Space drop   E explode   S soft cloth");
        line("T ragdoll   V vehicle   U pulley   K gears   L rack   C clear   R reset   P pause   N step   G gravity");
        line("J breakable   X soft limit   Y cone limit   Z twist limit   B aabbs   O contacts   M centers of mass   F11 fullscreen   H help");
    }

    // 准星：让"右键在这个位置生成"有落点感
    SetTextColor(gMemoryDc, RGB(120, 200, 255));
    const int cx = gMouseX;
    const int cy = gMouseY;
    HBRUSH brush = CreateSolidBrush(RGB(120, 200, 255));
    RECT horizontal{cx - 7, cy, cx + 8, cy + 1};
    RECT vertical{cx, cy - 7, cx + 1, cy + 8};
    FillRect(gMemoryDc, &horizontal, brush);
    FillRect(gMemoryDc, &vertical, brush);
    DeleteObject(brush);
}

// ---------------------------------------------------------------- 呈现

void createBackBuffer(int width, int height)
{
    if (gMemoryDc == nullptr)
    {
        gMemoryDc = CreateCompatibleDC(nullptr);
    }
    if (gMemoryBitmap != nullptr)
    {
        SelectObject(gMemoryDc, gMemoryOldBitmap);
        DeleteObject(gMemoryBitmap);
        gMemoryBitmap = nullptr;
    }

    HDC screen = GetDC(nullptr);
    gMemoryBitmap = CreateCompatibleBitmap(screen, width, height);
    ReleaseDC(nullptr, screen);
    gMemoryOldBitmap = SelectObject(gMemoryDc, gMemoryBitmap);
    resizeFramebuffer(width, height);
}

void present()
{
    BITMAPINFO info{};
    info.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    info.bmiHeader.biWidth = gFramebuffer.width;
    info.bmiHeader.biHeight = -gFramebuffer.height;
    info.bmiHeader.biPlanes = 1;
    info.bmiHeader.biBitCount = 32;
    info.bmiHeader.biCompression = BI_RGB;
    SetDIBitsToDevice(gMemoryDc, 0, 0, static_cast<DWORD>(gFramebuffer.width),
                      static_cast<DWORD>(gFramebuffer.height), 0, 0, 0, static_cast<UINT>(gFramebuffer.height),
                      gFramebuffer.color.data(), &info, DIB_RGB_COLORS);
    drawHud();

    HDC windowDc = GetDC(gWindow);
    BitBlt(windowDc, 0, 0, gFramebuffer.width, gFramebuffer.height, gMemoryDc, 0, 0, SRCCOPY);
    ReleaseDC(gWindow, windowDc);
}

void toggleFullscreen()
{
    if (!gFullscreen)
    {
        gSavedStyle = GetWindowLongPtrA(gWindow, GWL_STYLE);
        gSavedPlacement.length = sizeof(WINDOWPLACEMENT);
        GetWindowPlacement(gWindow, &gSavedPlacement);

        MONITORINFO monitorInfo{};
        monitorInfo.cbSize = sizeof(MONITORINFO);
        GetMonitorInfoA(MonitorFromWindow(gWindow, MONITOR_DEFAULTTOPRIMARY), &monitorInfo);

        SetWindowLongPtrA(gWindow, GWL_STYLE, WS_POPUP | WS_VISIBLE);
        SetWindowPos(gWindow, HWND_TOP, monitorInfo.rcMonitor.left, monitorInfo.rcMonitor.top,
                     monitorInfo.rcMonitor.right - monitorInfo.rcMonitor.left,
                     monitorInfo.rcMonitor.bottom - monitorInfo.rcMonitor.top, SWP_FRAMECHANGED | SWP_SHOWWINDOW);
        gFullscreen = true;
    }
    else
    {
        SetWindowLongPtrA(gWindow, GWL_STYLE, gSavedStyle);
        SetWindowPlacement(gWindow, &gSavedPlacement);
        SetWindowPos(gWindow, nullptr, 0, 0, 0, 0,
                     SWP_NOMOVE | SWP_NOSIZE | SWP_NOZORDER | SWP_FRAMECHANGED | SWP_SHOWWINDOW);
        gFullscreen = false;
    }
}

void handleKeyDown(int key)
{
    switch (key)
    {
    case '1':
        gSpawnType = ShapeType3::Box;
        break;
    case '2':
        gSpawnType = ShapeType3::Sphere;
        break;
    case '3':
        gSpawnType = ShapeType3::Capsule;
        break;
    case '4':
        gSpawnType = ShapeType3::Hull;
        break;
    case '[':
        gSpawnSize = std::max(Scalar(0.15), gSpawnSize - Scalar(0.05));
        break;
    case ']':
        gSpawnSize = std::min(Scalar(1.2), gSpawnSize + Scalar(0.05));
        break;
    case 'P':
        gPaused = !gPaused;
        break;
    case 'N':
        if (gPaused)
        {
            gScene.subStep(Scalar(1.0) / Scalar(120.0));
        }
        break;
    case 'G':
        gGravity = !gGravity;
        applyGravitySetting();
        break;
    case 'C':
        clearDynamicBodies();
        break;
    case 'B':
        gShowAabb = !gShowAabb;
        break;
    case 'O':
        gShowContacts = !gShowContacts;
        break;
    case 'M':
        gShowCenters = !gShowCenters;
        break;
    case 'R':
        resetScene();
        break;
    case 'E':
        explodeScene();
        break;
    case 'T':
        spawnRagdoll();
        break;
    case 'V':
        spawnVehicle();
        break;
    case 'U':
        spawnPulley();
        break;
    case 'K':
        spawnGearTrain();
        break;
    case 'L':
        spawnRackPinion();
        break;
    case 'J':
        spawnBreakable();
        break;
    case 'Y':
        spawnConeLimit();
        break;
    case 'X':
        spawnSoftLimit();
        break;
    case 'Z':
        spawnTwistLimit();
        break;
    case 'S':
        spawnSoftCloth();
        break;
    case 'H':
        gShowHelp = !gShowHelp;
        break;
    case VK_SPACE:
        dropBurst();
        break;
    case VK_F11:
        toggleFullscreen();
        break;
    case VK_ESCAPE:
        gRunning = false;
        break;
    default:
        break;
    }
}

LRESULT CALLBACK windowProc(HWND window, UINT message, WPARAM wParam, LPARAM lParam)
{
    switch (message)
    {
    case WM_SIZE:
        gViewWidth = LOWORD(lParam);
        gViewHeight = HIWORD(lParam);
        if (gViewWidth > 0 && gViewHeight > 0)
        {
            createBackBuffer(gViewWidth, gViewHeight);
        }
        return 0;

    case WM_LBUTTONDOWN:
        gOrbiting = true;
        gMouseMoved = false;
        gLastMouseX = GET_X_LPARAM(lParam);
        gLastMouseY = GET_Y_LPARAM(lParam);
        gMouseX = gLastMouseX;
        gMouseY = gLastMouseY;
        SetCapture(window);
        return 0;

    case WM_MBUTTONDOWN:
        gPanning = true;
        gLastMouseX = GET_X_LPARAM(lParam);
        gLastMouseY = GET_Y_LPARAM(lParam);
        SetCapture(window);
        return 0;

    case WM_LBUTTONUP:
        gOrbiting = false;
        ReleaseCapture();
        return 0;

    case WM_MBUTTONUP:
        gPanning = false;
        ReleaseCapture();
        return 0;

    case WM_MOUSEMOVE:
    {
        const int x = GET_X_LPARAM(lParam);
        const int y = GET_Y_LPARAM(lParam);
        gMouseX = x;
        gMouseY = y;

        if (gOrbiting)
        {
            gCamera.yaw -= Scalar(x - gLastMouseX) * Scalar(0.007);
            gCamera.pitch = std::max(Scalar(-1.45), std::min(Scalar(1.45),
                                                            gCamera.pitch + Scalar(y - gLastMouseY) * Scalar(0.007)));
            gMouseMoved = true;
        }
        if (gPanning)
        {
            const Scalar scale = gCamera.distance * Scalar(0.0016);
            const View view = buildView();
            gCamera.target = gCamera.target - view.right * (Scalar(x - gLastMouseX) * scale) +
                             view.up * (Scalar(y - gLastMouseY) * scale);
            gMouseMoved = true;
        }

        gLastMouseX = x;
        gLastMouseY = y;
        return 0;
    }

    case WM_RBUTTONUP:
    {
        const int x = GET_X_LPARAM(lParam);
        const int y = GET_Y_LPARAM(lParam);
        const View view = buildView();
        Vec3 hit;
        if (groundHit(view, static_cast<float>(x), static_cast<float>(y), hit))
        {
            spawnShape(gSpawnType, gSpawnSize, Vec3(hit[0], gSpawnSize + Scalar(0.05), hit[2]),
                   Vec3(Scalar(0), Scalar(0), Scalar(0)), nextRandom() * Scalar(3));
        }
        return 0;
    }

    case WM_MOUSEWHEEL:
    {
        const int delta = GET_WHEEL_DELTA_WPARAM(wParam);
        const double factor = std::pow(1.14, -static_cast<double>(delta) / 120.0);
        gCamera.distance = std::max(Scalar(1.2), std::min(Scalar(60), gCamera.distance * Scalar(factor)));
        return 0;
    }

    case WM_KEYDOWN:
        handleKeyDown(static_cast<int>(wParam));
        return 0;

    case WM_ERASEBKGND:
        return 1;

    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;

    default:
        return DefWindowProcA(window, message, wParam, lParam);
    }
}

// ---------------------------------------------------------------- 离屏截图（--shot）

bool saveBmp(const char* path)
{
    const int width = gFramebuffer.width;
    const int height = gFramebuffer.height;
    const int rowBytes = (width * 3 + 3) & ~3;
    const int imageBytes = rowBytes * height;
    const int fileBytes = 14 + 40 + imageBytes;
    (void)fileBytes;

    BITMAPFILEHEADER fileHeader{};
    fileHeader.bfType = 0x4D42;
    fileHeader.bfOffBits = 14 + 40;
    fileHeader.bfSize = 14 + 40 + static_cast<DWORD>(imageBytes);

    BITMAPINFOHEADER infoHeader{};
    infoHeader.biSize = sizeof(BITMAPINFOHEADER);
    infoHeader.biWidth = width;
    infoHeader.biHeight = height;
    infoHeader.biPlanes = 1;
    infoHeader.biBitCount = 24;
    infoHeader.biCompression = BI_RGB;
    infoHeader.biSizeImage = static_cast<DWORD>(imageBytes);

    std::vector<unsigned char> row(static_cast<std::size_t>(rowBytes), 0u);
    FILE* file = nullptr;
    if (fopen_s(&file, path, "wb") != 0 || file == nullptr)
    {
        return false;
    }
    std::fwrite(&fileHeader, sizeof(BITMAPFILEHEADER), 1, file);
    std::fwrite(&infoHeader, sizeof(BITMAPINFOHEADER), 1, file);

    for (int y = height - 1; y >= 0; --y)
    {
        const std::uint32_t* source = gFramebuffer.color.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(width);
        for (int x = 0; x < width; ++x)
        {
            const std::uint32_t pixel = source[x];
            row[static_cast<std::size_t>(x) * 3 + 0] = static_cast<unsigned char>(pixel & 0xFFu);
            row[static_cast<std::size_t>(x) * 3 + 1] = static_cast<unsigned char>((pixel >> 8) & 0xFFu);
            row[static_cast<std::size_t>(x) * 3 + 2] = static_cast<unsigned char>((pixel >> 16) & 0xFFu);
        }
        std::fwrite(row.data(), static_cast<std::size_t>(rowBytes), 1, file);
    }

    std::fclose(file);
    return true;
}

int renderShot(const char* path, double seconds, const char* cameraSpec, const char* demo, bool wantStats)
{
    resizeFramebuffer(1400, 880);
    resetScene();

    if (demo != nullptr)
    {
        // 演示模式下把砖塔清掉：布娃娃和车才是画面主体
        clearDynamicBodies();
        if (std::strcmp(demo, "ragdoll") == 0)
        {
            spawnRagdoll();
        }
        else if (std::strcmp(demo, "vehicle") == 0)
        {
            spawnVehicle();
        }
        else if (std::strcmp(demo, "both") == 0)
        {
            spawnRagdoll();
            spawnVehicle();
        }
        else if (std::strcmp(demo, "pulley") == 0)
        {
            spawnPulley();
        }
        else if (std::strcmp(demo, "rack") == 0)
        {
            spawnRackPinion();
        }
        else if (std::strcmp(demo, "gears") == 0)
        {
            spawnGearTrain();
        }
        else if (std::strcmp(demo, "break") == 0)
        {
            spawnBreakable();
        }
        else if (std::strcmp(demo, "cone") == 0)
        {
            spawnConeLimit();
        }
        else if (std::strcmp(demo, "twist") == 0)
        {
            spawnTwistLimit();
        }
        else if (std::strcmp(demo, "soft") == 0)
        {
            spawnSoftLimit();
        }
        else if (std::strcmp(demo, "cloth") == 0)
        {
            spawnSoftCloth();
        }
    }

    // 可选：固定机位拍对比图，避免"每次截图角度都不一样"
    if (cameraSpec != nullptr)
    {
        const auto skipToNumber = [](const char*& cursor) {
            while (cursor != nullptr && *cursor != 0 && (*cursor < 48 || *cursor > 57) && *cursor != 45 && *cursor != 46)
            {
                ++cursor;
            }
        };
        const char* cursor = cameraSpec;
        skipToNumber(cursor);
        const double yaw = (cursor != nullptr) ? std::strtod(cursor, const_cast<char**>(&cursor)) : 0.0;
        skipToNumber(cursor);
        const double pitch = (cursor != nullptr) ? std::strtod(cursor, const_cast<char**>(&cursor)) : 0.0;
        skipToNumber(cursor);
        const double distance = (cursor != nullptr) ? std::strtod(cursor, nullptr) : 0.0;
        if (distance > 0.0)
        {
            gCamera.yaw = Scalar(yaw);
            gCamera.pitch = Scalar(pitch);
            gCamera.distance = Scalar(distance);
        }
    }

    const int steps = static_cast<int>(seconds * 120.0);
    gScene.setProfiling(wantStats);
    for (int i = 0; i < steps; ++i)
    {
        if (gHasVehicle)
        {
            gVehicle.update(gScene, Scalar(1.0) / Scalar(120.0));
        }
        gScene.subStep(Scalar(1.0) / Scalar(120.0));
    }

    renderScene();

    std::printf("bodies=%d pairs=%d contacts=%d awake=%d KE=%.1f\n", gScene.bodyCount(), gScene.lastPairCount(),
                gScene.contactPointCount(), gScene.awakeBodyCount(), static_cast<double>(gScene.kineticEnergy()));
    if (gScene.softBodyCount() > 0)
    {
        std::printf("soft bodies=%d soft contacts=%d stretch=%.2f%%\n", gScene.softBodyCount(),
                    gScene.softContactCount(), static_cast<double>(gScene.softBodyMaxStretch() * Scalar(100)));
    }

    if (wantStats)
    {
        gScene.refreshStats();
        std::printf("\n%s\n", gScene.stats().toString().c_str());
        std::printf("\n%-20s %12s %10s\n", "stage", "ms/substep", "calls");
        for (int i = 0; i < kProfileStageCount; ++i)
        {
            const ProfileStage stage = static_cast<ProfileStage>(i);
            const ProfileSample sample = gScene.profiler().sample(stage);
            if (sample.calls == 0)
            {
                continue;
            }
            std::printf("%-20s %12.4f %10d\n", profileStageName(stage),
                        sample.milliseconds / static_cast<double>(sample.calls), sample.calls);
        }
    }

    return saveBmp(path) ? 0 : 1;
}

} // namespace

int main(int argc, char** argv)
{
    const char* shotPath = nullptr;
    const char* cameraSpec = nullptr;
    const char* demoSpec = nullptr;
    const char* debugSpec = nullptr;
    double shotSeconds = 3.0;
    bool statsRequested = false;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--shot") == 0 && (i + 1) < argc)
        {
            shotPath = argv[++i];
        }
        else if (std::strcmp(argv[i], "--seconds") == 0 && (i + 1) < argc)
        {
            shotSeconds = std::atof(argv[++i]);
        }
        else if (std::strcmp(argv[i], "--camera") == 0 && (i + 1) < argc)
        {
            cameraSpec = argv[++i];
        }
        else if (std::strcmp(argv[i], "--demo") == 0 && (i + 1) < argc)
        {
            demoSpec = argv[++i];
        }
        else if (std::strcmp(argv[i], "--stats") == 0)
        {
            statsRequested = true;
        }
        else if (std::strcmp(argv[i], "--debug") == 0 && (i + 1) < argc)
        {
            debugSpec = argv[++i];
        }


    }

    // --debug aabb,contacts,com：和 B / O / M 三个键等价，方便离屏出对比图
    if (debugSpec != nullptr)
    {
        gShowAabb = std::strstr(debugSpec, "aabb") != nullptr;
        gShowContacts = std::strstr(debugSpec, "contacts") != nullptr;
        gShowCenters = std::strstr(debugSpec, "com") != nullptr;
    }

    if (shotPath != nullptr)
    {
        return renderShot(shotPath, shotSeconds, cameraSpec, demoSpec, statsRequested);
    }

    const HINSTANCE instance = GetModuleHandleA(nullptr);

    WNDCLASSA windowClass{};
    windowClass.style = CS_HREDRAW | CS_VREDRAW | CS_OWNDC;
    windowClass.lpfnWndProc = windowProc;
    windowClass.hInstance = instance;
    windowClass.hCursor = LoadCursorA(nullptr, IDC_ARROW);
    windowClass.lpszClassName = "CryonuxSandbox3D";
    if (RegisterClassA(&windowClass) == 0)
    {
        return 1;
    }

    RECT rect{0, 0, gViewWidth, gViewHeight};
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);
    gWindow = CreateWindowExA(0, windowClass.lpszClassName, "Cryonux 3D Sandbox - Scene3 + dynamic AABB tree",
                              WS_OVERLAPPEDWINDOW | WS_VISIBLE, CW_USEDEFAULT, CW_USEDEFAULT, rect.right - rect.left,
                              rect.bottom - rect.top, nullptr, nullptr, instance, nullptr);
    if (gWindow == nullptr)
    {
        return 1;
    }

    gFont = CreateFontA(-15, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE, DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                        CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY, FF_MODERN, "Consolas");

    resetScene();
    ShowWindow(gWindow, SW_SHOW);

    LARGE_INTEGER frequency;
    LARGE_INTEGER previous;
    QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&previous);

    double fpsAccumulator = 0.0;
    int fpsFrames = 0;

    while (gRunning)
    {
        MSG message;
        while (PeekMessageA(&message, nullptr, 0, 0, PM_REMOVE) != 0)
        {
            if (message.message == WM_QUIT)
            {
                gRunning = false;
                break;
            }
            TranslateMessage(&message);
            DispatchMessageA(&message);
        }
        if (!gRunning)
        {
            break;
        }

        LARGE_INTEGER now;
        QueryPerformanceCounter(&now);
        double deltaTime =
            static_cast<double>(now.QuadPart - previous.QuadPart) / static_cast<double>(frequency.QuadPart);
        previous = now;
        if (deltaTime > 0.25)
        {
            deltaTime = 0.25; // 拖动窗口或断点回来时不要一次性补几十秒的物理
        }
        if (deltaTime < 0.0)
        {
            deltaTime = 0.0;
        }

        if (!gPaused)
        {
            // 自己驱动固定子步而不是 gScene.step(dt)：载具的悬挂力必须**每个子步**施加一次，
            // 按帧施加等于把弹簧力按整帧积分，车会像踩在弹簧床上一样抖。
            Scalar accumulator = gScene.accumulator + Scalar(deltaTime);
            const Scalar fixedStep = gScene.fixedTimeStep;
            const Scalar maxTime = fixedStep * Scalar(gScene.maxSubSteps);
            accumulator = std::min(accumulator, maxTime);
            const Scalar epsilon = fixedStep * Scalar(1e-3);

            const auto start = std::chrono::steady_clock::now();
            int steps = 0;
            while (accumulator >= fixedStep - epsilon && steps < gScene.maxSubSteps)
            {
                if (gHasVehicle)
                {
                    gVehicle.update(gScene, fixedStep);
                }
                gScene.subStep(fixedStep);
                accumulator -= fixedStep;
                ++steps;
            }
            gScene.accumulator = std::max(accumulator, Scalar(0));
            gScene.lastSubStepCount = steps;
            const auto end = std::chrono::steady_clock::now();
            gStepMs = static_cast<float>(std::chrono::duration<double, std::milli>(end - start).count());
        }

        if (gFramebuffer.width == 0 || gFramebuffer.height == 0)
        {
            createBackBuffer(gViewWidth, gViewHeight);
        }

        renderScene();
        present();

        fpsAccumulator += deltaTime;
        ++fpsFrames;
        if (fpsAccumulator > 0.25)
        {
            gFps = static_cast<float>(static_cast<double>(fpsFrames) / fpsAccumulator);
            fpsAccumulator = 0.0;
            fpsFrames = 0;
        }

        Sleep(1);
    }

    if (gFont != nullptr)
    {
        DeleteObject(gFont);
    }
    if (gMemoryBitmap != nullptr)
    {
        SelectObject(gMemoryDc, gMemoryOldBitmap);
        DeleteObject(gMemoryBitmap);
    }
    if (gMemoryDc != nullptr)
    {
        DeleteDC(gMemoryDc);
    }
    return 0;
}

