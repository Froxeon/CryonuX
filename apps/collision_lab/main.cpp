#if defined(_MSC_VER) && !defined(_CRT_SECURE_NO_WARNINGS)
#define _CRT_SECURE_NO_WARNINGS // 截图只写本地 BMP
#endif

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#define UNICODE
#define _UNICODE

#include <windows.h>

#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <vector>

#include "cryo/collision/Collision.h"

namespace
{

using cryo::Scalar;
using cryo::Vec2;

constexpr int kWindowWidth = 1100;
constexpr int kWindowHeight = 720;
constexpr Scalar kPixelsPerMeter = Scalar(70);
constexpr int kOriginScreenX = kWindowWidth / 2;
constexpr int kGroundMargin = 120;

int toScreenX(Scalar x)
{
    return kOriginScreenX + static_cast<int>(x * kPixelsPerMeter);
}

int toScreenY(Scalar y)
{
    return kWindowHeight - kGroundMargin - static_cast<int>(y * kPixelsPerMeter);
}

const char* kDemoNames[5] = {"box stack", "circle vs polygon", "rotation sweep", "broad phase stress",
                             "sliding circle"};

struct Item
{
    cryo::BodyHandle body;
    cryo::Shape shape;
    COLORREF fill;
};

/// 碰撞实验室：不跑动力学（求解器是阶段四），刚体由脚本直接驱动，
/// 目的是把宽相、窄相、接触点的结果画出来看清楚。
class Lab
{
public:
    Lab() : m_world(cryo::World2::defaultGravity()), m_collision(m_world)
    {
        // 实验室里所有刚体都是静态的，需要显式打开静-静接触
        m_collision.collideStaticPairs = true;
        load(1);
    }

    void load(int demo)
    {
        m_demo = demo < 1 ? 1 : (demo > 5 ? 5 : demo);
        m_world = cryo::World2(cryo::World2::defaultGravity());
        m_collision.clear();
        m_items.clear();
        m_time = Scalar(0);

        switch (m_demo)
        {
        case 1:
            buildStack();
            break;
        case 2:
            buildCirclePolygon();
            break;
        case 3:
            buildRotationSweep();
            break;
        case 4:
            buildBroadPhaseStress();
            break;
        default:
            buildSlidingCircle();
            break;
        }
    }

    void singleStep(Scalar dt)
    {
        animate(dt);
        m_time += dt;
        m_collision.update();
    }

    void draw(HDC dc) const;

    int demoIndex() const { return m_demo; }
    const char* demoName() const { return kDemoNames[m_demo - 1]; }

    int manifoldCount() const { return static_cast<int>(m_collision.manifolds().size()); }

    int contactCount() const
    {
        int total = 0;
        for (const cryo::Manifold& manifold : m_collision.manifolds())
        {
            total += manifold.pointCount;
        }
        return total;
    }

    const cryo::CollisionWorld& collision() const { return m_collision; }
    int shapeCount() const { return m_collision.shapeCount(); }

private:
    cryo::BodyHandle addItem(const Vec2& position, Scalar angle, const cryo::Shape& shape, COLORREF fill)
    {
        cryo::BodyDef2 def;
        def.type = cryo::BodyType::Static;
        def.transform.position = position;
        def.transform.rotation = cryo::Rotation2(angle);

        const cryo::BodyHandle handle = m_world.createBody(def);
        m_collision.setShape(handle, shape);
        m_items.push_back(Item{handle, shape, fill});
        return handle;
    }

    void addGround(Scalar halfWidth)
    {
        addItem(Vec2(0, Scalar(-0.5)), Scalar(0), cryo::Shape::makeBox(halfWidth, Scalar(0.5)),
                RGB(62, 70, 86));
    }

    void buildStack()
    {
        addGround(Scalar(6));

        const cryo::Shape box = cryo::Shape::makeBox(Scalar(0.7), Scalar(0.5));
        addItem(Vec2(0, Scalar(0.45)), Scalar(0), box, RGB(88, 148, 220));
        addItem(Vec2(Scalar(0.05), Scalar(1.42)), Scalar(0.08), box, RGB(240, 176, 92));
        addItem(Vec2(Scalar(-0.04), Scalar(2.4)), Scalar(-0.06), box, RGB(190, 120, 210));
        addItem(Vec2(Scalar(0.1), Scalar(3.4)), Scalar(0.25), box, RGB(120, 200, 150));
    }

    void buildCirclePolygon()
    {
        addGround(Scalar(6));

        // 一个轴对齐盒子，分别在"面"和"角"上放圆，三种法线一眼能分清
        const cryo::Shape box = cryo::Shape::makeBox(Scalar(1.2), Scalar(0.8));
        addItem(Vec2(0, Scalar(1.3)), Scalar(0), box, RGB(96, 130, 200));

        const cryo::Shape circle = cryo::Shape::makeCircle(Scalar(0.45));
        // 顶面接触：法线竖直
        addItem(Vec2(0, Scalar(2.5)), Scalar(0), circle, RGB(230, 120, 120));
        // 右上角接触：法线沿 45°
        addItem(Vec2(Scalar(1.483), Scalar(2.383)), Scalar(0), circle, RGB(230, 170, 110));
        // 右侧面接触：法线水平
        addItem(Vec2(Scalar(1.6), Scalar(1.4)), Scalar(0), circle, RGB(140, 210, 160));
    }

    void buildRotationSweep()
    {
        addGround(Scalar(6));

        const cryo::Shape box = cryo::Shape::makeBox(Scalar(1), Scalar(1));
        addItem(Vec2(0, Scalar(2.2)), Scalar(0), box, RGB(120, 190, 230));
    }

    void buildBroadPhaseStress()
    {
        addGround(Scalar(6));

        const cryo::Shape small = cryo::Shape::makeBox(Scalar(0.28), Scalar(0.28));
        const COLORREF palette[3] = {RGB(90, 150, 220), RGB(220, 160, 90), RGB(180, 120, 210)};

        for (int row = 0; row < 5; ++row)
        {
            for (int column = 0; column < 8; ++column)
            {
                const Scalar x = (Scalar(column) - Scalar(3.5)) * Scalar(0.55);
                const Scalar y = Scalar(0.5) + Scalar(row) * Scalar(0.55);
                addItem(Vec2(x, y), Scalar(0), small, palette[(row + column) % 3]);
            }
        }
    }

    void buildSlidingCircle()
    {
        addGround(Scalar(6));

        const cryo::Shape hexagon = cryo::Shape::makeRegularPolygon(6, Scalar(0.8));
        for (int i = 0; i < 5; ++i)
        {
            addItem(Vec2((Scalar(i) - Scalar(2)) * Scalar(1.7), Scalar(0.68)), Scalar(0), hexagon,
                    RGB(90, 130, 190));
        }

        const cryo::Shape circle = cryo::Shape::makeCircle(Scalar(0.4));
        addItem(Vec2(Scalar(-4.4), Scalar(1.743)), Scalar(0), circle, RGB(235, 130, 130));
    }

    /// 脚本驱动：没有求解器，靠这里让场景动起来，好观察流形怎么变。
    void animate(Scalar dt)
    {
        if (m_demo == 3 && m_items.size() >= 2)
        {
            const Scalar phase = Scalar(0.5) - Scalar(0.5) * std::cos(m_time * Scalar(1.1));
            const Scalar angle = phase * cryo::kHalfPi * Scalar(0.5);
            const Scalar lowest = std::cos(angle) + std::sin(angle);

            cryo::Body2* body = m_world.getBody(m_items[1].body);
            if (body != nullptr)
            {
                body->transform.rotation = cryo::Rotation2(angle);
                body->transform.position = Vec2(Scalar(0), lowest - Scalar(0.03));
            }
        }
        else if (m_demo == 5 && m_items.size() >= 7)
        {
            const Scalar phase = Scalar(0.5) - Scalar(0.5) * std::cos(m_time * Scalar(0.5));
            const Scalar x = Scalar(-4.4) + phase * Scalar(8.8);

            cryo::Body2* body = m_world.getBody(m_items[6].body);
            if (body != nullptr)
            {
                body->transform.position = Vec2(x, Scalar(1.743));
            }
        }
        else if (m_demo == 4)
        {
            // 整组小方块缓慢旋转，逼宽相持续更新排序表
            const Scalar angle = m_time * Scalar(0.15);
            for (std::size_t i = 1; i < m_items.size(); ++i)
            {
                cryo::Body2* body = m_world.getBody(m_items[i].body);
                if (body == nullptr)
                {
                    continue;
                }
                body->transform.rotation = cryo::Rotation2(angle * Scalar(i % 3));
            }
        }

        (void)dt;
    }

    void drawShape(HDC dc, const Item& item, const cryo::Body2& body) const;
    void drawAabb(HDC dc, const Item& item, const cryo::Body2& body) const;
    void drawContacts(HDC dc) const;

    cryo::World2 m_world;
    cryo::CollisionWorld m_collision;
    std::vector<Item> m_items;
    int m_demo{1};
    Scalar m_time{0};
};

void Lab::drawShape(HDC dc, const Item& item, const cryo::Body2& body) const
{
    HBRUSH brush = CreateSolidBrush(item.fill);
    HPEN pen = CreatePen(PS_SOLID, 2, RGB(228, 236, 248));
    HGDIOBJ oldBrush = SelectObject(dc, brush);
    HGDIOBJ oldPen = SelectObject(dc, pen);

    if (item.shape.type == cryo::ShapeType::Circle)
    {
        const Vec2 center = body.transform.position;
        const int cx = toScreenX(center.data[0]);
        const int cy = toScreenY(center.data[1]);
        const int radius = static_cast<int>(item.shape.circle.radius * kPixelsPerMeter);
        Ellipse(dc, cx - radius, cy - radius, cx + radius, cy + radius);
    }
    else
    {
        const cryo::ConvexPolygon& polygon = item.shape.polygon;
        POINT points[cryo::ConvexPolygon::kMaxVertices];
        for (int i = 0; i < polygon.count; ++i)
        {
            const Vec2 world = body.transform.transformPoint(polygon.vertices[i]);
            points[i].x = toScreenX(world.data[0]);
            points[i].y = toScreenY(world.data[1]);
        }
        Polygon(dc, points, polygon.count);
    }

    SelectObject(dc, oldPen);
    SelectObject(dc, oldBrush);
    DeleteObject(pen);
    DeleteObject(brush);
}

void Lab::drawAabb(HDC dc, const Item& item, const cryo::Body2& body) const
{
    const cryo::Aabb2 bounds = cryo::computeAabb(item.shape, body.transform);

    HPEN pen = CreatePen(PS_DOT, 1, RGB(86, 104, 130));
    HGDIOBJ oldPen = SelectObject(dc, pen);
    HGDIOBJ oldBrush = SelectObject(dc, GetStockObject(NULL_BRUSH));

    Rectangle(dc, toScreenX(bounds.lower.data[0]), toScreenY(bounds.upper.data[1]),
              toScreenX(bounds.upper.data[0]) + 1, toScreenY(bounds.lower.data[1]) + 1);

    SelectObject(dc, oldBrush);
    SelectObject(dc, oldPen);
    DeleteObject(pen);
}

void Lab::drawContacts(HDC dc) const
{
    for (const cryo::Manifold& manifold : m_collision.manifolds())
    {
        const cryo::Body2* bodyA = m_world.getBody(cryo::BodyHandle{manifold.a.index, manifold.a.generation});
        if (bodyA == nullptr)
        {
            continue;
        }

        for (int i = 0; i < manifold.pointCount; ++i)
        {
            const Vec2 point =
                bodyA->transform.transformPoint(manifold.points[i].localAnchorA);
            const int cx = toScreenX(point.data[0]);
            const int cy = toScreenY(point.data[1]);

            // 法线
            HPEN normalPen = CreatePen(PS_SOLID, 2, RGB(110, 230, 150));
            HGDIOBJ oldPen = SelectObject(dc, normalPen);
            const Vec2 tip = point + manifold.normal * Scalar(0.35);
            MoveToEx(dc, cx, cy, nullptr);
            LineTo(dc, toScreenX(tip.data[0]), toScreenY(tip.data[1]));
            SelectObject(dc, oldPen);
            DeleteObject(normalPen);

            // 接触点
            HBRUSH brush = CreateSolidBrush(RGB(250, 90, 90));
            HPEN pen = CreatePen(PS_SOLID, 1, RGB(255, 200, 200));
            HGDIOBJ oldBrush = SelectObject(dc, brush);
            HGDIOBJ oldPointPen = SelectObject(dc, pen);
            Ellipse(dc, cx - 5, cy - 5, cx + 5, cy + 5);
            SelectObject(dc, oldPointPen);
            SelectObject(dc, oldBrush);
            DeleteObject(pen);
            DeleteObject(brush);
        }
    }
}

void Lab::draw(HDC dc) const
{
    // 背景
    RECT background{0, 0, kWindowWidth, kWindowHeight};
    HBRUSH backgroundBrush = CreateSolidBrush(RGB(26, 30, 38));
    FillRect(dc, &background, backgroundBrush);
    DeleteObject(backgroundBrush);

    // 地面参考线
    HPEN groundPen = CreatePen(PS_SOLID, 1, RGB(52, 60, 74));
    HGDIOBJ oldPen = SelectObject(dc, groundPen);
    MoveToEx(dc, 0, toScreenY(Scalar(0)), nullptr);
    LineTo(dc, kWindowWidth, toScreenY(Scalar(0)));
    SelectObject(dc, oldPen);
    DeleteObject(groundPen);

    for (const Item& item : m_items)
    {
        const cryo::Body2* body = m_world.getBody(item.body);
        if (body == nullptr)
        {
            continue;
        }
        drawAabb(dc, item, *body);
        drawShape(dc, item, *body);
    }

    drawContacts(dc);

    char buffer[256];

    std::snprintf(buffer, sizeof(buffer), "demo %d/5 : %s", m_demo, demoName());
    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, RGB(214, 222, 234));
    TextOutA(dc, 16, 14, buffer, static_cast<int>(std::strlen(buffer)));

    const cryo::ContactCache::Stats& stats = m_collision.contactCache().stats();

    std::snprintf(buffer, sizeof(buffer),
                  "shapes %d   proxies %d   sweep %s (%d probes)   broad pairs %d   narrow tests %d   manifolds %d   "
                  "contacts %d",
                  shapeCount(), m_collision.broadPhase().proxyCount(),
                  m_collision.broadPhase().sweepAxis() == 0 ? "x" : "y", m_collision.broadPhase().probeCount(),
                  m_collision.broadPhasePairCount(), m_collision.narrowPhaseTestCount(), manifoldCount(),
                  contactCount());
    SetTextColor(dc, RGB(180, 190, 206));
    TextOutA(dc, 16, 34, buffer, static_cast<int>(std::strlen(buffer)));

    std::snprintf(buffer, sizeof(buffer),
                  "cache: carried %d   fresh %d   dropped %d   warm points %d", stats.carried, stats.fresh,
                  stats.dropped, stats.matchedPoints);
    SetTextColor(dc, RGB(150, 160, 176));
    TextOutA(dc, 16, 54, buffer, static_cast<int>(std::strlen(buffer)));

    const char* hint = "1-5: switch demo   Space: pause   S: single step   R: reset   Esc: quit";
    SetTextColor(dc, RGB(110, 118, 132));
    TextOutA(dc, 16, kWindowHeight - 28, hint, static_cast<int>(std::strlen(hint)));
}

Lab* gLab = nullptr;
bool gPaused = false;
bool gForceRedraw = false;

LRESULT CALLBACK windowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam)
{
    switch (message)
    {
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    case WM_KEYDOWN:
        if (wParam == VK_ESCAPE)
        {
            PostQuitMessage(0);
            return 0;
        }
        if (gLab != nullptr && wParam >= '1' && wParam <= '5')
        {
            gLab->load(static_cast<int>(wParam - '0'));
            return 0;
        }
        if (gLab != nullptr && wParam == 'R')
        {
            gLab->load(gLab->demoIndex());
            return 0;
        }
        if (gLab != nullptr && wParam == VK_SPACE)
        {
            gPaused = !gPaused;
            return 0;
        }
        if (gLab != nullptr && wParam == 'S')
        {
            gLab->singleStep(Scalar(1) / Scalar(120));
            gForceRedraw = true;
            return 0;
        }
        break;
    default:
        break;
    }
    return DefWindowProcW(hwnd, message, wParam, lParam);
}

double nowSeconds()
{
    LARGE_INTEGER counter;
    LARGE_INTEGER frequency;
    QueryPerformanceCounter(&counter);
    QueryPerformanceFrequency(&frequency);
    return static_cast<double>(counter.QuadPart) / static_cast<double>(frequency.QuadPart);
}

int runHeadless(int steps)
{
    Lab lab;
    lab.load(1);

    const Scalar dt = Scalar(1) / Scalar(120);
    for (int i = 0; i < steps; ++i)
    {
        lab.singleStep(dt);
    }

    std::printf("headless: demo %d (%s), %d steps\n", lab.demoIndex(), lab.demoName(), steps);
    std::printf("  shapes        : %d\n", lab.shapeCount());
    std::printf("  sweep axis    : %s (%d probes)\n",
                lab.collision().broadPhase().sweepAxis() == 0 ? "x" : "y",
                lab.collision().broadPhase().probeCount());
    std::printf("  broad pairs   : %d\n", lab.collision().broadPhasePairCount());
    std::printf("  narrow tests  : %d\n", lab.collision().narrowPhaseTestCount());
    std::printf("  manifolds     : %d\n", lab.manifoldCount());
    std::printf("  contact points: %d\n", lab.contactCount());
    return 0;
}

bool writeBmp(const char* path, const void* pixels, int width, int height)
{
    const int rowBytes = width * 4;
    const int imageBytes = rowBytes * height;

    BITMAPFILEHEADER fileHeader{};
    fileHeader.bfType = 0x4D42;
    fileHeader.bfOffBits = static_cast<DWORD>(sizeof(BITMAPFILEHEADER) + sizeof(BITMAPINFOHEADER));
    fileHeader.bfSize = static_cast<DWORD>(fileHeader.bfOffBits + imageBytes);

    BITMAPINFOHEADER infoHeader{};
    infoHeader.biSize = sizeof(BITMAPINFOHEADER);
    infoHeader.biWidth = width;
    infoHeader.biHeight = -height;
    infoHeader.biPlanes = 1;
    infoHeader.biBitCount = 32;
    infoHeader.biCompression = BI_RGB;
    infoHeader.biSizeImage = static_cast<DWORD>(imageBytes);

    FILE* file = std::fopen(path, "wb");
    if (file == nullptr)
    {
        return false;
    }

    std::fwrite(&fileHeader, sizeof(fileHeader), 1, file);
    std::fwrite(&infoHeader, sizeof(infoHeader), 1, file);
    std::fwrite(pixels, static_cast<std::size_t>(imageBytes), 1, file);
    std::fclose(file);
    return true;
}

int runScreenshot(const char* path, int demo, int steps)
{
    Lab lab;
    lab.load(demo);

    const Scalar dt = Scalar(1) / Scalar(120);
    for (int i = 0; i < steps; ++i)
    {
        lab.singleStep(dt);
    }

    BITMAPINFO bitmapInfo{};
    bitmapInfo.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bitmapInfo.bmiHeader.biWidth = kWindowWidth;
    bitmapInfo.bmiHeader.biHeight = -kWindowHeight;
    bitmapInfo.bmiHeader.biPlanes = 1;
    bitmapInfo.bmiHeader.biBitCount = 32;
    bitmapInfo.bmiHeader.biCompression = BI_RGB;

    void* pixels = nullptr;
    HDC dc = CreateCompatibleDC(nullptr);
    HBITMAP bitmap = CreateDIBSection(dc, &bitmapInfo, DIB_RGB_COLORS, &pixels, nullptr, 0);
    if (bitmap == nullptr || pixels == nullptr)
    {
        std::printf("CreateDIBSection failed\n");
        return 1;
    }

    HGDIOBJ oldBitmap = SelectObject(dc, bitmap);
    lab.draw(dc);
    SelectObject(dc, oldBitmap);

    const bool ok = writeBmp(path, pixels, kWindowWidth, kWindowHeight);

    DeleteObject(bitmap);
    DeleteDC(dc);

    std::printf("screenshot demo %d after %d steps -> %s : %s\n", demo, steps, path, ok ? "ok" : "failed");
    return ok ? 0 : 1;
}

int runWindowed(int demo)
{
    Lab lab;
    lab.load(demo);
    gLab = &lab;

    WNDCLASSEXW windowClass{};
    windowClass.cbSize = sizeof(windowClass);
    windowClass.style = CS_HREDRAW | CS_VREDRAW;
    windowClass.lpfnWndProc = windowProc;
    windowClass.hInstance = GetModuleHandleW(nullptr);
    windowClass.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    windowClass.lpszClassName = L"CryonuxCollisionLab";

    if (RegisterClassExW(&windowClass) == 0)
    {
        std::printf("RegisterClassExW failed\n");
        return 1;
    }

    HWND window = CreateWindowExW(0, windowClass.lpszClassName, L"Cryonux collision lab",
                                  WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, kWindowWidth + 16,
                                  kWindowHeight + 39, nullptr, nullptr, windowClass.hInstance, nullptr);
    if (window == nullptr)
    {
        std::printf("CreateWindowExW failed\n");
        return 1;
    }

    ShowWindow(window, SW_SHOW);

    HDC windowDc = GetDC(window);
    HDC backDc = CreateCompatibleDC(windowDc);
    HBITMAP backBitmap = CreateCompatibleBitmap(windowDc, kWindowWidth, kWindowHeight);
    HGDIOBJ oldBitmap = SelectObject(backDc, backBitmap);

    double previous = nowSeconds();
    bool running = true;
    int renderedFrames = 0;

    while (running)
    {
        MSG message;
        while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE) != 0)
        {
            if (message.message == WM_QUIT)
            {
                running = false;
            }
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }
        if (!running)
        {
            break;
        }

        const double current = nowSeconds();
        const double frameTime = current - previous;
        previous = current;

        if (!gPaused)
        {
            const Scalar dt = static_cast<Scalar>(frameTime > 0.1 ? 0.1 : frameTime);
            lab.singleStep(dt);
            gForceRedraw = true;
        }

        if (gForceRedraw)
        {
            lab.draw(backDc);
            BitBlt(windowDc, 0, 0, kWindowWidth, kWindowHeight, backDc, 0, 0, SRCCOPY);
            ++renderedFrames;
            gForceRedraw = false;
        }

        Sleep(8);
    }

    SelectObject(backDc, oldBitmap);
    DeleteObject(backBitmap);
    DeleteDC(backDc);
    ReleaseDC(window, windowDc);
    return renderedFrames > 0 ? 0 : 1;
}

} // namespace

int main(int argc, char** argv)
{
    int demo = 1;
    int steps = 120;
    const char* screenshotPath = nullptr;

    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--headless") == 0 && i + 1 < argc)
        {
            steps = std::atoi(argv[++i]);
            demo = -1;
        }
        else if (std::strcmp(argv[i], "--screenshot") == 0 && i + 1 < argc)
        {
            screenshotPath = argv[++i];
        }
        else if (std::strcmp(argv[i], "--steps") == 0 && i + 1 < argc)
        {
            steps = std::atoi(argv[++i]);
        }
        else if (std::strcmp(argv[i], "--demo") == 0 && i + 1 < argc)
        {
            demo = std::atoi(argv[++i]);
        }
    }

    if (screenshotPath != nullptr)
    {
        return runScreenshot(screenshotPath, demo > 0 ? demo : 1, steps);
    }

    if (demo < 0)
    {
        return runHeadless(steps);
    }

    return runWindowed(demo);
}