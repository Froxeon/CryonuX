#if defined(_MSC_VER) && !defined(_CRT_SECURE_NO_WARNINGS)
#define _CRT_SECURE_NO_WARNINGS // std::fopen 在 MSVC 下被判为不安全，这里只做本地调试输出
#endif

#define WIN32_LEAN_AND_MEAN
// windows.h 的 min/max 宏会和 std::min/std::max 打架，必须显式关掉
#define NOMINMAX
#define UNICODE
#define _UNICODE

#include <windows.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "cryo/dynamics/Dynamics.h"

namespace
{

using cryo::Scalar;

constexpr int kWindowWidth = 1100;
constexpr int kWindowHeight = 720;
constexpr Scalar kPixelsPerMeter = Scalar(64);
constexpr int kGroundScreenY = kWindowHeight - 90;

// ---------------------------------------------------------------------------
// 场景
// ---------------------------------------------------------------------------

struct Shape
{
    enum class Kind : std::uint8_t
    {
        Box,
        Disc
    };

    Kind kind{Kind::Box};
    Scalar halfWidth{Scalar(0.5)};
    Scalar halfHeight{Scalar(0.5)};
    Scalar radius{Scalar(0.5)};
};

struct Actor
{
    cryo::BodyHandle handle;
    Shape shape;
    COLORREF color;
};

struct Contact
{
    cryo::Vec2 point;
    cryo::Vec2 r; ///< 接触点相对质心
    Scalar penetration{Scalar(0)};
    cryo::Body2* body{nullptr};
};

/// 阶段二的演示场景。
///
/// 注意：这里的"地面接触"是演示用的临时胶水（单平面 + 顺序冲量），
/// 不是引擎的接触系统。阶段三的窄相与阶段四的求解器会整体替换它。
class Scene
{
public:
    Scene() : m_world(cryo::World2::defaultGravity()) { reset(); }

    void reset()
    {
        m_world = cryo::World2(cryo::World2::defaultGravity());
        m_world.fixedTimeStep = Scalar(1) / Scalar(240);
        m_world.maxSubSteps = 16;

        m_actors.clear();
        m_contacts.clear();
        m_accumulator = Scalar(0);
        m_simulationTime = Scalar(0);
        m_subSteps = 0;

        // 布局刻意留出间隙：阶段二还没有体-体碰撞，重叠会被看成一团乱麻
        spawnBox(cryo::Vec2(Scalar(-4.2), Scalar(3.0)), Scalar(0.8), Scalar(0.8), RGB(88, 148, 220));
        spawnBox(cryo::Vec2(Scalar(-1.2), Scalar(4.6)), Scalar(0.9), Scalar(0.6), RGB(240, 176, 92));
        spawnBox(cryo::Vec2(Scalar(1.8), Scalar(6.2)), Scalar(0.7), Scalar(0.7), RGB(190, 120, 210));
        spawnDisc(cryo::Vec2(Scalar(-2.75), Scalar(7.4)), Scalar(0.5), RGB(120, 200, 140));
        spawnDisc(cryo::Vec2(Scalar(0.4), Scalar(8.8)), Scalar(0.45), RGB(230, 120, 120));
    }

    /// 单个固定子步（不含时间累加），headless 与窗口循环共用。
    void stepFixed()
    {
        m_world.subStep(m_world.fixedTimeStep);
        solveGroundContacts();
        m_simulationTime += m_world.fixedTimeStep;
        m_subSteps = 1;
    }

    void update(Scalar realTimeStep)
    {
        if (m_paused || realTimeStep <= Scalar(0))
        {
            return;
        }

        m_accumulator += realTimeStep;

        const Scalar fixed = m_world.fixedTimeStep;
        const Scalar maxTime = fixed * Scalar(m_world.maxSubSteps);
        if (m_accumulator > maxTime)
        {
            m_accumulator = maxTime;
        }

        int steps = 0;
        while (m_accumulator >= fixed && steps < m_world.maxSubSteps)
        {
            stepFixed();
            m_accumulator -= fixed;
            ++steps;
        }
        m_subSteps = steps;
    }

    void togglePause() { m_paused = !m_paused; }
    void restart() { reset(); }

    void draw(HDC dc) const
    {
        HBRUSH background = CreateSolidBrush(RGB(18, 20, 26));
        RECT full{0, 0, kWindowWidth, kWindowHeight};
        FillRect(dc, &full, background);
        DeleteObject(background);

        drawGrid(dc);
        drawGround(dc);

        for (const Actor& actor : m_actors)
        {
            const cryo::Body2* body = m_world.getBody(actor.handle);
            if (body == nullptr)
            {
                continue;
            }
            drawVelocity(dc, *body);
            drawActor(dc, actor, *body);
        }

        HBRUSH contactBrush = CreateSolidBrush(RGB(255, 70, 70));
        HGDIOBJ oldBrush = SelectObject(dc, contactBrush);
        for (const Contact& contact : m_contacts)
        {
            const int x = toScreenX(contact.point.data[0]);
            const int y = toScreenY(contact.point.data[1]);
            Ellipse(dc, x - 3, y - 3, x + 3, y + 3);
        }
        SelectObject(dc, oldBrush);
        DeleteObject(contactBrush);

        drawHud(dc);
    }

    Scalar kineticEnergy() const
    {
        Scalar energy = Scalar(0);
        for (const Actor& actor : m_actors)
        {
            const cryo::Body2* body = m_world.getBody(actor.handle);
            if (body == nullptr || !body->isDynamic())
            {
                continue;
            }
            energy += Scalar(0.5) * body->massData.mass * cryo::lengthSquared(body->linearVelocity);
            energy += Scalar(0.5) * body->massData.localInertia.value * body->angularVelocity.value *
                      body->angularVelocity.value;
        }
        return energy;
    }

    int subStepCount() const { return m_subSteps; }
    std::size_t bodyCount() const { return m_world.bodyCount(); }
    Scalar simulationTime() const { return m_simulationTime; }
    std::size_t contactCount() const { return m_contacts.size(); }
    Scalar lowestY() const
    {
        Scalar lowest = Scalar(1e9);
        for (const Actor& actor : m_actors)
        {
            const cryo::Body2* body = m_world.getBody(actor.handle);
            if (body != nullptr)
            {
                lowest = std::min(lowest, body->transform.position.data[1]);
            }
        }
        return lowest;
    }

private:
    void spawnBox(const cryo::Vec2& position, Scalar halfWidth, Scalar halfHeight, COLORREF color)
    {
        cryo::BodyDef<2> def;
        def.setType(cryo::BodyType::Dynamic)
            .setPosition(position)
            .setMassData(cryo::boxMassData2D(halfWidth * Scalar(2), halfHeight * Scalar(2), Scalar(1)));

        Actor actor;
        actor.handle = m_world.createBody(def);
        actor.shape.kind = Shape::Kind::Box;
        actor.shape.halfWidth = halfWidth;
        actor.shape.halfHeight = halfHeight;
        actor.color = color;
        m_actors.push_back(actor);
    }

    void spawnDisc(const cryo::Vec2& position, Scalar radius, COLORREF color)
    {
        cryo::BodyDef<2> def;
        def.setType(cryo::BodyType::Dynamic)
            .setPosition(position)
            .setMassData(cryo::discMassData2D(radius, Scalar(1)));

        Actor actor;
        actor.handle = m_world.createBody(def);
        actor.shape.kind = Shape::Kind::Disc;
        actor.shape.radius = radius;
        actor.color = color;
        m_actors.push_back(actor);
    }

    static Scalar inverseInertia(const cryo::Body2& body)
    {
        const Scalar inertia = body.massData.localInertia.value;
        return inertia > Scalar(cryo::kEpsilon) ? Scalar(1) / inertia : Scalar(0);
    }

    /// 收集与 y=0 平面的接触：盒取落到地面下的角点，圆取最低点。
    void collectContacts()
    {
        m_contacts.clear();

        for (const Actor& actor : m_actors)
        {
            cryo::Body2* body = m_world.getBody(actor.handle);
            if (body == nullptr || !body->isDynamic())
            {
                continue;
            }

            if (actor.shape.kind == Shape::Kind::Disc)
            {
                const cryo::Vec2 center = body->transform.position;
                const Scalar bottom = center.data[1] - actor.shape.radius;
                if (bottom < Scalar(0))
                {
                    pushContact(*body, cryo::Vec2(center.data[0], bottom), -bottom);
                }
                continue;
            }

            const Scalar hw = actor.shape.halfWidth;
            const Scalar hh = actor.shape.halfHeight;
            const cryo::Vec2 corners[4] = {
                body->transform.transformPoint(cryo::Vec2(-hw, -hh)),
                body->transform.transformPoint(cryo::Vec2(hw, -hh)),
                body->transform.transformPoint(cryo::Vec2(hw, hh)),
                body->transform.transformPoint(cryo::Vec2(-hw, hh)),
            };

            for (const cryo::Vec2& corner : corners)
            {
                if (corner.data[1] < Scalar(0))
                {
                    pushContact(*body, corner, -corner.data[1]);
                }
            }
        }
    }

    void pushContact(cryo::Body2& body, const cryo::Vec2& point, Scalar penetration)
    {
        Contact contact;
        contact.point = point;
        contact.r = point - body.centerOfMass();
        contact.penetration = penetration;
        contact.body = &body;
        m_contacts.push_back(contact);
    }

    /// 单平面 + 顺序冲量，只为让演示里能看到落体与滚动。
    void solveGroundContacts()
    {
        collectContacts();
        if (m_contacts.empty())
        {
            return;
        }

        const cryo::Vec2 normal(Scalar(0), Scalar(1));
        const cryo::Vec2 tangent(Scalar(1), Scalar(0));
        const Scalar friction = Scalar(0.6);
        constexpr int kIterations = 8;

        for (int iteration = 0; iteration < kIterations; ++iteration)
        {
            for (const Contact& contact : m_contacts)
            {
                cryo::Body2& body = *contact.body;
                const Scalar invMass = body.invMass();
                const Scalar invInertia = inverseInertia(body);

                const Scalar rn = cryo::cross(contact.r, normal);
                const Scalar kn = invMass + rn * rn * invInertia;
                if (kn <= Scalar(0))
                {
                    continue;
                }

                const Scalar vn = cryo::dot(cryo::velocityAtPoint(body, contact.point), normal);
                if (vn >= Scalar(0))
                {
                    continue;
                }

                const Scalar lambda = -vn / kn;
                cryo::applyImpulseAtPoint(body, normal * lambda, contact.point);

                // 库仑摩擦：切向冲量按本次法向冲量夹紧
                const Scalar rt = cryo::cross(contact.r, tangent);
                const Scalar kt = invMass + rt * rt * invInertia;
                if (kt > Scalar(0))
                {
                    const Scalar vt = cryo::dot(cryo::velocityAtPoint(body, contact.point), tangent);
                    const Scalar limit = friction * lambda;
                    const Scalar lambdaT = std::max(-limit, std::min(limit, -vt / kt));
                    cryo::applyImpulseAtPoint(body, tangent * lambdaT, contact.point);
                }
            }
        }

        // 位置修正：把仍嵌进地面的刚体整体推出（演示级做法）
        for (const Contact& contact : m_contacts)
        {
            const Scalar correction = contact.penetration - Scalar(0.001);
            if (correction > Scalar(0))
            {
                contact.body->transform.position.data[1] += correction;
            }
        }
    }

    int toScreenX(Scalar x) const
    {
        return static_cast<int>(Scalar(kWindowWidth) * Scalar(0.5) + x * kPixelsPerMeter);
    }

    int toScreenY(Scalar y) const
    {
        return static_cast<int>(Scalar(kGroundScreenY) - y * kPixelsPerMeter);
    }

    void drawGrid(HDC dc) const
    {
        HPEN pen = CreatePen(PS_SOLID, 1, RGB(34, 38, 46));
        HGDIOBJ oldPen = SelectObject(dc, pen);

        for (int meter = -12; meter <= 12; ++meter)
        {
            const int x = toScreenX(Scalar(meter));
            MoveToEx(dc, x, 0, nullptr);
            LineTo(dc, x, kWindowHeight);
        }
        for (int meter = 0; meter <= 12; ++meter)
        {
            const int y = toScreenY(Scalar(meter));
            MoveToEx(dc, 0, y, nullptr);
            LineTo(dc, kWindowWidth, y);
        }

        SelectObject(dc, oldPen);
        DeleteObject(pen);
    }

    void drawGround(HDC dc) const
    {
        HPEN pen = CreatePen(PS_SOLID, 3, RGB(120, 130, 150));
        HGDIOBJ oldPen = SelectObject(dc, pen);
        MoveToEx(dc, 0, kGroundScreenY, nullptr);
        LineTo(dc, kWindowWidth, kGroundScreenY);
        SelectObject(dc, oldPen);
        DeleteObject(pen);
    }

    void drawVelocity(HDC dc, const cryo::Body2& body) const
    {
        const cryo::Vec2 velocity = body.linearVelocity;
        if (cryo::lengthSquared(velocity) < Scalar(0.09))
        {
            return;
        }

        const cryo::Vec2 tail = body.transform.position;
        const cryo::Vec2 head = tail + velocity * Scalar(0.2);

        HPEN pen = CreatePen(PS_SOLID, 2, RGB(110, 230, 150));
        HGDIOBJ oldPen = SelectObject(dc, pen);
        MoveToEx(dc, toScreenX(tail.data[0]), toScreenY(tail.data[1]), nullptr);
        LineTo(dc, toScreenX(head.data[0]), toScreenY(head.data[1]));
        SelectObject(dc, oldPen);
        DeleteObject(pen);
    }

    void drawActor(HDC dc, const Actor& actor, const cryo::Body2& body) const
    {
        HBRUSH brush = CreateSolidBrush(actor.color);
        HPEN pen = CreatePen(PS_SOLID, 2, RGB(235, 240, 250));
        HGDIOBJ oldBrush = SelectObject(dc, brush);
        HGDIOBJ oldPen = SelectObject(dc, pen);

        if (actor.shape.kind == Shape::Kind::Disc)
        {
            const int cx = toScreenX(body.transform.position.data[0]);
            const int cy = toScreenY(body.transform.position.data[1]);
            const int radius = static_cast<int>(actor.shape.radius * kPixelsPerMeter);
            Ellipse(dc, cx - radius, cy - radius, cx + radius, cy + radius);

            // 半径线用来观察自旋
            const cryo::Vec2 spoke = body.transform.rotation.rotate(cryo::Vec2(actor.shape.radius, Scalar(0)));
            MoveToEx(dc, cx, cy, nullptr);
            LineTo(dc,
                   toScreenX(body.transform.position.data[0] + spoke.data[0]),
                   toScreenY(body.transform.position.data[1] + spoke.data[1]));
        }
        else
        {
            const Scalar hw = actor.shape.halfWidth;
            const Scalar hh = actor.shape.halfHeight;
            const cryo::Vec2 corners[4] = {
                body.transform.transformPoint(cryo::Vec2(-hw, -hh)),
                body.transform.transformPoint(cryo::Vec2(hw, -hh)),
                body.transform.transformPoint(cryo::Vec2(hw, hh)),
                body.transform.transformPoint(cryo::Vec2(-hw, hh)),
            };

            POINT points[4];
            for (int i = 0; i < 4; ++i)
            {
                points[i].x = toScreenX(corners[i].data[0]);
                points[i].y = toScreenY(corners[i].data[1]);
            }
            Polygon(dc, points, 4);
        }

        SelectObject(dc, oldPen);
        SelectObject(dc, oldBrush);
        DeleteObject(pen);
        DeleteObject(brush);
    }

    void drawHud(HDC dc) const
    {
        char buffer[256];
        std::snprintf(buffer,
                      sizeof(buffer),
                      "bodies %zu   contacts %zu   substeps %d   t = %.2fs   KE = %.1f J",
                      bodyCount(),
                      contactCount(),
                      subStepCount(),
                      static_cast<double>(simulationTime()),
                      static_cast<double>(kineticEnergy()));

        SetBkMode(dc, TRANSPARENT);
        SetTextColor(dc, RGB(210, 218, 230));
        TextOutA(dc, 16, 14, buffer, static_cast<int>(std::strlen(buffer)));

        const char* hint = "Space: pause/resume    R: reset    Esc: quit        phase 2: ground contact only, no body-body collision";
        SetTextColor(dc, RGB(120, 128, 140));
        TextOutA(dc, 16, 34, hint, static_cast<int>(std::strlen(hint)));
    }

    cryo::World2 m_world;
    std::vector<Actor> m_actors;
    std::vector<Contact> m_contacts;
    Scalar m_accumulator{Scalar(0)};
    Scalar m_simulationTime{Scalar(0)};
    int m_subSteps{0};
    bool m_paused{false};
};

Scene* gScene = nullptr;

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
        if (wParam == VK_SPACE && gScene != nullptr)
        {
            gScene->togglePause();
            return 0;
        }
        if (wParam == 'R' && gScene != nullptr)
        {
            gScene->restart();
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
    Scene scene;
    for (int i = 0; i < steps; ++i)
    {
        scene.stepFixed();
    }

    std::printf("headless: %d fixed steps (1/240 s each)\n", steps);
    std::printf("  sim time  : %.3f s\n", static_cast<double>(scene.simulationTime()));
    std::printf("  bodies    : %zu\n", scene.bodyCount());
    std::printf("  contacts  : %zu\n", scene.contactCount());
    std::printf("  lowest Y  : %.4f m\n", static_cast<double>(scene.lowestY()));
    std::printf("  kinetic E : %.3f J\n", static_cast<double>(scene.kineticEnergy()));
    return 0;
}

/// 把 32 位 DIB 像素写成 BMP（bottom-up 的 negative height 即 top-down）。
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
    infoHeader.biHeight = -height; // 负值 = 自上而下存储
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

int runScreenshot(const char* path, int steps)
{
    Scene scene;
    for (int i = 0; i < steps; ++i)
    {
        scene.stepFixed();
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
    scene.draw(dc);
    SelectObject(dc, oldBitmap);

    const bool ok = writeBmp(path, pixels, kWindowWidth, kWindowHeight);

    DeleteObject(bitmap);
    DeleteDC(dc);

    std::printf("screenshot after %d steps -> %s : %s\n",
                steps,
                path,
                ok ? "ok" : "failed");
    return ok ? 0 : 1;
}

int runWindowed()
{
    Scene scene;
    gScene = &scene;

    WNDCLASSEXW windowClass{};
    windowClass.cbSize = sizeof(windowClass);
    windowClass.style = CS_HREDRAW | CS_VREDRAW;
    windowClass.lpfnWndProc = windowProc;
    windowClass.hInstance = GetModuleHandleW(nullptr);
    windowClass.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    windowClass.lpszClassName = L"CryonuxSandbox2D";

    if (RegisterClassExW(&windowClass) == 0)
    {
        std::printf("RegisterClassExW failed\n");
        return 1;
    }

    RECT rect{0, 0, kWindowWidth, kWindowHeight};
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    HWND hwnd = CreateWindowExW(0,
                                windowClass.lpszClassName,
                                L"Cryonux Sandbox 2D  -  phase 2 (dynamics only, ground contact is demo glue)",
                                WS_OVERLAPPEDWINDOW,
                                CW_USEDEFAULT,
                                CW_USEDEFAULT,
                                rect.right - rect.left,
                                rect.bottom - rect.top,
                                nullptr,
                                nullptr,
                                windowClass.hInstance,
                                nullptr);
    if (hwnd == nullptr)
    {
        std::printf("CreateWindowExW failed\n");
        return 1;
    }

    ShowWindow(hwnd, SW_SHOW);
    UpdateWindow(hwnd);

    double previous = nowSeconds();
    bool running = true;

    while (running)
    {
        MSG message;
        while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE))
        {
            if (message.message == WM_QUIT)
            {
                running = false;
                break;
            }
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }

        if (!running)
        {
            break;
        }

        const double current = nowSeconds();
        const double deltaTime = std::min(current - previous, 0.1);
        previous = current;

        scene.update(static_cast<Scalar>(deltaTime));
        InvalidateRect(hwnd, nullptr, FALSE);

        Sleep(1);
    }

    gScene = nullptr;
    return 0;
}

} // namespace

int main(int argc, char** argv)
{
    std::printf("Cryonux Sandbox 2D (phase 2)\n");

    int headlessSteps = 0;
    const char* screenshotPath = nullptr;
    int screenshotSteps = 480;

    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--headless") == 0)
        {
            headlessSteps = 600;
            if (i + 1 < argc)
            {
                headlessSteps = std::atoi(argv[i + 1]);
            }
        }
        else if (std::strcmp(argv[i], "--screenshot") == 0 && i + 1 < argc)
        {
            screenshotPath = argv[i + 1];
        }
        else if (std::strcmp(argv[i], "--steps") == 0 && i + 1 < argc)
        {
            screenshotSteps = std::atoi(argv[i + 1]);
        }
    }

    if (screenshotPath != nullptr)
    {
        return runScreenshot(screenshotPath, screenshotSteps);
    }

    if (headlessSteps > 0)
    {
        return runHeadless(headlessSteps);
    }

    return runWindowed();
}