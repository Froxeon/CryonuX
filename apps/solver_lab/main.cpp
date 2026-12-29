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
#include <memory>
#include <vector>

#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"

namespace
{

using cryo::Scalar;
using cryo::Vec2;

constexpr int kWindowWidth = 1100;
constexpr int kWindowHeight = 720;
constexpr Scalar kPixelsPerMeter = Scalar(62);
constexpr int kOriginScreenX = kWindowWidth / 2;
constexpr int kGroundMargin = 120;
constexpr int kDemoCount = 12;

int toScreenX(Scalar x)
{
    return kOriginScreenX + static_cast<int>(x * kPixelsPerMeter);
}

int toScreenY(Scalar y)
{
    return kWindowHeight - kGroundMargin - static_cast<int>(y * kPixelsPerMeter);
}

const char* kDemoNames[kDemoCount] = {"box stack (sleeping)", "pyramid", "friction ramp", "restitution balls",
                                      "joint chain", "CCD bullet", "pulley", "gear train", "rack and pinion",
                                      "breakable ropes", "soft body (XPBD)", "soft cushion (2-way)"};

struct Item
{
    cryo::BodyHandle body;
    cryo::Shape shape;
    COLORREF fill;
};

COLORREF dim(COLORREF color, double factor)
{
    const int red = static_cast<int>(GetRValue(color) * factor);
    const int green = static_cast<int>(GetGValue(color) * factor);
    const int blue = static_cast<int>(GetBValue(color) * factor);
    return RGB(red, green, blue);
}

bool gShowAabb = false;
bool gShowContacts = false;
bool gShowCenters = false;

/// 调试绘制的 GDI 接收端：引擎只吐线段与点，这里换成 MoveToEx / LineTo 和一个小圆点。
struct LabDebugSink final : cryo::DebugDrawSink2
{
    explicit LabDebugSink(HDC target) : dc(target) {}

    HDC dc;

    void line(const Vec2& a, const Vec2& b, cryo::DebugColor color) override
    {
        HPEN pen = CreatePen(PS_SOLID, 1, RGB(color.r, color.g, color.b));
        HGDIOBJ oldPen = SelectObject(dc, pen);
        MoveToEx(dc, toScreenX(a[0]), toScreenY(a[1]), nullptr);
        LineTo(dc, toScreenX(b[0]), toScreenY(b[1]));
        SelectObject(dc, oldPen);
        DeleteObject(pen);
    }

    void point(const Vec2& position, Scalar, cryo::DebugColor color) override
    {
        HBRUSH brush = CreateSolidBrush(RGB(color.r, color.g, color.b));
        HGDIOBJ oldBrush = SelectObject(dc, brush);
        const int x = toScreenX(position[0]);
        const int y = toScreenY(position[1]);
        Ellipse(dc, x - 3, y - 3, x + 3, y + 3);
        SelectObject(dc, oldBrush);
        DeleteObject(brush);
    }
};

/// 求解器实验室：驱动 Scene2（动力学 + 碰撞 + 求解 + 休眠），把稳定性和休眠状态画出来。
class Lab
{
public:
    Lab() : m_scene(std::make_unique<cryo::Scene2>()) { load(1); }

    void load(int demo)
    {
        m_demo = demo < 1 ? 1 : (demo > kDemoCount ? kDemoCount : demo);
        m_scene = std::make_unique<cryo::Scene2>();
        m_scene->enableSleeping = true;
        m_items.clear();
        m_joints.clear();
        m_time = Scalar(0);

        switch (m_demo)
        {
        case 1:
            buildStack();
            break;
        case 2:
            buildPyramid();
            break;
        case 3:
            buildFrictionRamp();
            break;
        case 4:
            buildRestitutionBalls();
            break;
        case 5:
            buildJointChain();
            break;
        case 6:
            buildCcdBullet();
            break;
        case 7:
            buildPulley();
            break;
        case 8:
            buildGearTrain();
            break;
        case 9:
            buildRackPinion();
            break;
        case 10:
            buildBreakableRopes();
            break;
        case 11:
            buildSoftBody();
            break;
        default:
            buildSoftCushion();
            break;
        }
    }

    void step(Scalar dt)
    {
        m_scene->step(dt);
        m_time += dt;
    }

    /// 固定子步推进，headless 与截图用，结果可复现。
    void advance(int steps, Scalar h)
    {
        for (int i = 0; i < steps; ++i)
        {
            m_scene->subStep(h);
            m_time += h;
        }
    }

    void draw(HDC dc);

    int demoIndex() const { return m_demo; }
    const char* demoName() const { return kDemoNames[m_demo - 1]; }
    cryo::Scene2& scene() { return *m_scene; }

private:
    cryo::BodyHandle addShape(const Vec2& position,
                              Scalar angle,
                              const cryo::Shape& shape,
                              cryo::BodyType type,
                              Scalar mass,
                              Scalar inertia,
                              Scalar friction,
                              Scalar restitution,
                              COLORREF fill)
    {
        cryo::BodyDef2 def;
        def.type = type;
        def.transform.position = position;
        def.transform.rotation = cryo::Rotation2(angle);
        def.friction = friction;
        def.restitution = restitution;
        if (type == cryo::BodyType::Dynamic)
        {
            def.massData.mass = mass;
            def.massData.localInertia = cryo::Inertia2::fromValue(inertia);
        }

        const cryo::BodyHandle handle = m_scene->createBody(def);
        m_scene->setShape(handle, shape);
        m_items.push_back(Item{handle, shape, fill});
        return handle;
    }

    cryo::BodyHandle addBox(const Vec2& position,
                            Scalar angle,
                            Scalar halfWidth,
                            Scalar halfHeight,
                            Scalar friction,
                            Scalar restitution,
                            COLORREF fill)
    {
        const Scalar width = Scalar(2) * halfWidth;
        const Scalar height = Scalar(2) * halfHeight;
        const Scalar mass = width * height * Scalar(100);
        const Scalar inertia = mass * (width * width + height * height) / Scalar(12);
        return addShape(position, angle, cryo::Shape::makeBox(halfWidth, halfHeight), cryo::BodyType::Dynamic,
                        mass, inertia, friction, restitution, fill);
    }

    cryo::BodyHandle addBall(const Vec2& position,
                             Scalar radius,
                             Scalar friction,
                             Scalar restitution,
                             COLORREF fill)
    {
        const Scalar mass = cryo::kPi * radius * radius * Scalar(100);
        const Scalar inertia = Scalar(0.5) * mass * radius * radius;
        return addShape(position, Scalar(0), cryo::Shape::makeCircle(radius), cryo::BodyType::Dynamic, mass,
                        inertia, friction, restitution, fill);
    }

    void addGround(Scalar halfWidth)
    {
        addShape(Vec2(0, Scalar(-0.5)), Scalar(0), cryo::Shape::makeBox(halfWidth, Scalar(0.5)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(62, 70, 86));
    }

    /// 十层箱塔：静置后整塔入睡，画面上的颜色会变暗。
    void buildStack()
    {
        addGround(Scalar(8));

        const COLORREF palette[3] = {RGB(88, 148, 220), RGB(240, 176, 92), RGB(190, 120, 210)};
        for (int i = 0; i < 10; ++i)
        {
            addBox(Vec2(Scalar(0), Scalar(0.4) + Scalar(0.8) * Scalar(i)), Scalar(0), Scalar(0.4), Scalar(0.4),
                   Scalar(0.6), Scalar(0), palette[i % 3]);
        }
    }

    /// 六层金字塔：越靠下承受的载荷越大，是检验迭代次数够不够的经典场景。
    void buildPyramid()
    {
        addGround(Scalar(8));

        const int layers = 6;
        for (int layer = 0; layer < layers; ++layer)
        {
            const int count = layers - layer;
            for (int i = 0; i < count; ++i)
            {
                const Scalar x = (Scalar(i) - Scalar(count - 1) * Scalar(0.5)) * Scalar(1.02);
                const Scalar y = Scalar(0.5) + Scalar(layer) * Scalar(1.0);
                addBox(Vec2(x, y), Scalar(0), Scalar(0.5), Scalar(0.5), Scalar(0.7), Scalar(0),
                       layer % 2 == 0 ? RGB(120, 190, 230) : RGB(96, 160, 210));
            }
        }
    }

    /// 同一条 30° 斜坡上放三个不同摩擦系数的箱子：0.2 会滑到坡底，0.5 滑得慢，0.9 完全不动。
    /// 坡底接一条地面，滑下来的箱子会落到地面上再靠摩擦停住，不会一直往下掉。
    void buildFrictionRamp()
    {
        const Scalar angle = Scalar(30) * cryo::kPi / Scalar(180);
        const cryo::Rotation2 rotation(angle);
        const Vec2 base = Vec2(Scalar(0), Scalar(1.85)); // 坡面过这个点，低端的下沿正好落在地面上
        const Vec2 rampCenter = base - rotation.rotate(Vec2(Scalar(0), Scalar(0.4)));

        addShape(Vec2(Scalar(0), Scalar(-0.5)), Scalar(0), cryo::Shape::makeBox(Scalar(11), Scalar(0.5)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(62, 70, 86));

        addShape(rampCenter, angle, cryo::Shape::makeBox(Scalar(3), Scalar(0.4)), cryo::BodyType::Static,
                 Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(74, 84, 102));

        const Vec2 normal = rotation.rotate(Vec2(Scalar(0), Scalar(1)));
        const Vec2 tangent = rotation.rotate(Vec2(Scalar(1), Scalar(0)));
        const Scalar frictions[3] = {Scalar(0.2), Scalar(0.5), Scalar(0.9)};
        const COLORREF fills[3] = {RGB(235, 120, 120), RGB(235, 180, 90), RGB(130, 210, 150)};

        for (int i = 0; i < 3; ++i)
        {
            const Vec2 along = tangent * (Scalar(i - 1) * Scalar(1.6));
            const Vec2 position = base + along + normal * Scalar(0.41);
            addBox(position, angle, Scalar(0.4), Scalar(0.4), frictions[i], Scalar(0), fills[i]);
        }
    }

    /// 三个恢复系数不同的球：0.1 基本不弹、0.5 弹一半、0.9 弹回接近原高度。
    void buildRestitutionBalls()
    {
        addGround(Scalar(8));

        const Scalar restitutions[3] = {Scalar(0.1), Scalar(0.5), Scalar(0.9)};
        const COLORREF fills[3] = {RGB(235, 120, 120), RGB(235, 190, 100), RGB(140, 210, 170)};

        for (int i = 0; i < 3; ++i)
        {
            addBall(Vec2(Scalar(i - 1) * Scalar(2.4), Scalar(5.5)), Scalar(0.45), Scalar(0.4), restitutions[i],
                    fills[i]);
        }
    }

    /// 六节铰链摆链：顶端固定在静态锚点上，初速从下端踢一脚，整条链甩起来。
    /// 关节连接的两块之间不做碰撞过滤，所以这里让相邻节只靠关节相接、不重叠。
    void buildJointChain()
    {
        const Scalar linkLength = Scalar(0.6);
        const Scalar halfHeight = linkLength * Scalar(0.5);
        const Scalar topY = Scalar(5.0);
        const int linkCount = 6;

        addShape(Vec2(Scalar(0), topY), Scalar(0), cryo::Shape::makeBox(Scalar(0.15), Scalar(0.15)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.5), Scalar(0), RGB(80, 90, 108));
        const cryo::BodyHandle anchor = m_items.back().body;

        cryo::BodyHandle upper = anchor;
        for (int i = 0; i < linkCount; ++i)
        {
            const Scalar centerY = topY - Scalar(0.15) - halfHeight - linkLength * Scalar(i);
            const COLORREF fill = (i % 2 == 0) ? RGB(96, 168, 224) : RGB(150, 200, 240);
            const cryo::BodyHandle link = addBox(Vec2(Scalar(0), centerY), Scalar(0), Scalar(0.12), halfHeight,
                                                 Scalar(0.4), Scalar(0), fill);

            cryo::JointDef2 def;
            def.type = cryo::JointType::Revolute;
            def.setBodies(upper, link);
            // 铰链点 = 上一节的下端 = 本节的上端；锚点必须重合，否则第一帧会被硬拽到一起
            const Vec2 upperAnchor = (i == 0) ? Vec2(Scalar(0), Scalar(-0.15)) : Vec2(Scalar(0), -halfHeight);
            def.setAnchors(upperAnchor, Vec2(Scalar(0), halfHeight));
            def.referenceAngle = Scalar(0);
            m_joints.push_back(m_scene->addJoint(def));
            upper = link;
        }

        // 给最下一节一个横向初速，整条链立刻摆起来
        m_scene->getBody(upper)->linearVelocity = Vec2(Scalar(16), Scalar(0));
    }

    /// CCD：40 m/s 的弹丸朝一堵 10 cm 厚的墙飞。
    /// 一步位移 0.33 m，是自身厚度的 5 倍多；不开 CCD 必然穿墙（solver 测试里有对照组）。
    void buildCcdBullet()
    {
        addGround(Scalar(8));

        addShape(Vec2(Scalar(3), Scalar(1.5)), Scalar(0), cryo::Shape::makeBox(Scalar(0.05), Scalar(1.5)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(74, 84, 102));

        const cryo::BodyHandle bullet = addShape(Vec2(Scalar(-6), Scalar(1.5)), Scalar(0),
                                                 cryo::Shape::makeBox(Scalar(0.03), Scalar(0.3)),
                                                 cryo::BodyType::Dynamic, Scalar(2), Scalar(0.2), Scalar(0.5),
                                                 Scalar(0), RGB(235, 120, 120));
        m_scene->getBody(bullet)->linearVelocity = Vec2(Scalar(40), Scalar(0));

        // 对照：同样起点、慢速的弹丸，正常停在墙前
        const cryo::BodyHandle slow = addShape(Vec2(Scalar(-6), Scalar(0.4)), Scalar(0),
                                               cryo::Shape::makeBox(Scalar(0.03), Scalar(0.3)),
                                               cryo::BodyType::Dynamic, Scalar(2), Scalar(0.2), Scalar(0.5),
                                               Scalar(0), RGB(150, 200, 240));
        m_scene->getBody(slow)->linearVelocity = Vec2(Scalar(8), Scalar(0));
    }

    /// 滑轮：两只立柱当滑轮，左右各吊一块方块。左块重一倍（更宽），所以左降右升，直到右块撞到立柱。
    void buildPulley()
    {
        addGround(Scalar(8));

        const Scalar anchorY = Scalar(7.6);
        const Scalar leftX = Scalar(-2.6);
        const Scalar rightX = Scalar(2.6);

        addShape(Vec2(leftX, anchorY), Scalar(0), cryo::Shape::makeBox(Scalar(0.18), Scalar(0.18)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(80, 90, 108));

        addShape(Vec2(rightX, anchorY), Scalar(0), cryo::Shape::makeBox(Scalar(0.18), Scalar(0.18)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(80, 90, 108));

        const cryo::BodyHandle leftBox = addBox(Vec2(leftX, Scalar(4.2)), Scalar(0), Scalar(0.42), Scalar(0.42),
                                                Scalar(0.5), Scalar(0), RGB(120, 200, 140));
        const cryo::BodyHandle rightBox = addBox(Vec2(rightX, Scalar(2.9)), Scalar(0), Scalar(0.3), Scalar(0.3),
                                                 Scalar(0.5), Scalar(0), RGB(230, 150, 200));

        cryo::JointDef2 def;
        def.type = cryo::JointType::Pulley;
        def.setBodies(leftBox, rightBox);
        def.setPulley(Vec2(leftX, anchorY), Vec2(rightX, anchorY), Scalar(1));
        m_joints.push_back(m_scene->addJoint(def));
    }

    /// 齿轮：两只等径齿轮各由铰链钉在静态轴承上，左边加马达驱动，右边被齿轮约束反相带动。
    /// 两轮之间用 collideConnected = false 的齿轮关节连起来，所以轮齿不会真的相撞。
    void buildGearTrain()
    {
        addGround(Scalar(8));

        const Scalar radius = Scalar(1.0);
        const Scalar centerY = Scalar(4.4);
        const Scalar leftX = Scalar(-1.05);
        const Scalar rightX = Scalar(1.05);

        addShape(Vec2(leftX, centerY), Scalar(0), cryo::Shape::makeBox(Scalar(0.12), Scalar(0.12)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(80, 90, 108));
        const cryo::BodyHandle leftBearing = m_items.back().body;

        addShape(Vec2(rightX, centerY), Scalar(0), cryo::Shape::makeBox(Scalar(0.12), Scalar(0.12)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(80, 90, 108));
        const cryo::BodyHandle rightBearing = m_items.back().body;

        const cryo::BodyHandle leftGear =
            addBall(Vec2(leftX, centerY), radius, Scalar(0.5), Scalar(0), RGB(120, 190, 230));
        const cryo::BodyHandle rightGear =
            addBall(Vec2(rightX, centerY), radius, Scalar(0.5), Scalar(0), RGB(235, 180, 90));

        cryo::JointDef2 pinLeft;
        pinLeft.type = cryo::JointType::Revolute;
        pinLeft.setBodies(leftBearing, leftGear);
        pinLeft.setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
        pinLeft.setMotor(Scalar(3), Scalar(400));
        m_joints.push_back(m_scene->addJoint(pinLeft));

        cryo::JointDef2 pinRight;
        pinRight.type = cryo::JointType::Revolute;
        pinRight.setBodies(rightBearing, rightGear);
        pinRight.setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
        m_joints.push_back(m_scene->addJoint(pinRight));

        cryo::JointDef2 mesh;
        mesh.type = cryo::JointType::Gear;
        mesh.setBodies(leftGear, rightGear).setGear(Scalar(-1));
        m_joints.push_back(m_scene->addJoint(mesh));
    }

    /// 齿条-齿轮：齿轮被铰链钉在静态轴承上带马达，齿条被滑轨按住只能沿 X 滑，
    /// 两者用 RackPinion 连起来：齿轮一转，齿条就按"半径 · 转角"平移。
    void buildRackPinion()
    {
        addGround(Scalar(8));

        const Scalar radius = Scalar(0.8);
        const Scalar pinionY = Scalar(5.4);
        const Scalar rackY = pinionY - radius - Scalar(0.12);

        addShape(Vec2(Scalar(0), pinionY), Scalar(0), cryo::Shape::makeBox(Scalar(0.12), Scalar(0.12)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(80, 90, 108));
        const cryo::BodyHandle bearing = m_items.back().body;

        const cryo::BodyHandle gear = addBall(Vec2(Scalar(0), pinionY), radius, Scalar(0.6), Scalar(0),
                                             RGB(235, 180, 90));

        const cryo::BodyHandle rack = addBox(Vec2(Scalar(0), rackY), Scalar(0), Scalar(1.8), Scalar(0.12),
                                             Scalar(0.6), Scalar(0), RGB(120, 190, 230));

        // 导轨是一根薄静态条，和齿条同位置：两者由滑轨关节登记成"不碰撞配对"，所以不会互相顶开
        addShape(Vec2(Scalar(0), rackY), Scalar(0), cryo::Shape::makeBox(Scalar(1.9), Scalar(0.02)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.2), Scalar(0), RGB(70, 78, 94));
        const cryo::BodyHandle rail = m_items.back().body;

        cryo::JointDef2 pin;
        pin.type = cryo::JointType::Revolute;
        pin.setBodies(bearing, gear);
        pin.setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
        pin.setMotor(Scalar(3), Scalar(400));
        m_joints.push_back(m_scene->addJoint(pin));

        cryo::JointDef2 slide;
        slide.type = cryo::JointType::Prismatic;
        slide.setBodies(rack, rail);
        slide.setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
        slide.setAxis(Vec2(Scalar(1), Scalar(0)));
        // 行程给到导轨端头，齿条滑到尽头就停住，不会一路滑出画面
        slide.setLimit(Scalar(-1.2), Scalar(1.2));
        m_joints.push_back(m_scene->addJoint(slide));

        cryo::JointDef2 mesh;
        mesh.type = cryo::JointType::RackPinion;
        mesh.setBodies(rack, gear).setRackPinion(radius);
        m_joints.push_back(m_scene->addJoint(mesh));
    }

    /// 可断关节：木板吊在两根"只能受 1200 N"的绳上，静置时每根约 700 N 撑得住；
    /// 一颗重球从高处砸下来，张力的瞬间峰值直接把两根绳拉断，木板连同球一起掉到地上。
    void buildBreakableRopes()
    {
        addGround(Scalar(8));

        const Scalar beamY = Scalar(6);
        addShape(Vec2(Scalar(0), beamY), Scalar(0), cryo::Shape::makeBox(Scalar(2.4), Scalar(0.06)),
                 cryo::BodyType::Static, Scalar(0), Scalar(0), Scalar(0.6), Scalar(0), RGB(80, 90, 108));
        const cryo::BodyHandle beam = m_items.back().body;

        const Scalar plankY = Scalar(3);
        const cryo::BodyHandle plank = addBox(Vec2(Scalar(0), plankY), Scalar(0), Scalar(1.6), Scalar(0.125),
                                             Scalar(0.6), Scalar(0), RGB(200, 160, 80));

        // 绳：A 端挂在横梁下沿、B 端挂在木板顶角，长度取创建时刻的实际间距
        const Vec2 beamAnchorA(Scalar(1.5), -Scalar(0.06));
        const Vec2 plankAnchorB(Scalar(1.4), Scalar(0.125));
        const Vec2 worldA = Vec2(Scalar(0), beamY) + beamAnchorA;
        const Vec2 worldB = Vec2(Scalar(0), plankY) + plankAnchorB;
        const Scalar ropeLength = length(worldB - worldA);

        for (int side = 1; side >= -1; side -= 2)
        {
            const Scalar sign = Scalar(side);
            cryo::JointDef2 rope;
            rope.type = cryo::JointType::Distance;
            rope.setBodies(beam, plank)
                .setAnchors(Vec2(beamAnchorA[0] * sign, beamAnchorA[1]),
                            Vec2(plankAnchorB[0] * sign, plankAnchorB[1]));
            rope.setLength(ropeLength);
            rope.setBreakForce(Scalar(1200));
            m_joints.push_back(m_scene->addJoint(rope));
        }

        // 重球：半径 0.45、质量约 64 kg，从木板正上方 2 m 落下
        addBall(Vec2(Scalar(0), Scalar(5)), Scalar(0.45), Scalar(0.4), Scalar(0.1), RGB(225, 95, 120));
    }

    void buildSoftBody()
    {
        addGround(Scalar(8));

        // 顶行钉死的胶块：下沿会被自重拉长一点，剪杆让它不塌成平行四边形
        cryo::SoftBody2 jelly = cryo::SoftBody2::makeLattice(Vec2(Scalar(-1.05), Scalar(3.4)),
                                                             Vec2(Scalar(2.1), Scalar(1.7)), 6, 5, Scalar(2.5),
                                                             Scalar(0), /*pinTopRow=*/true);
        m_scene->addSoftBody(jelly);

        // 一根只有柔度的绳子：挂着自重在空气里荡，越荡越停
        cryo::SoftBody2 rope = cryo::SoftBody2::makeRope(Vec2(Scalar(2.2), Scalar(5.0)),
                                                        Vec2(Scalar(4.0), Scalar(4.2)), 16, Scalar(0.9),
                                                        Scalar(3e-4));
        m_scene->addSoftBody(rope);

        // 底下挂一条只钉两个上角的软带：中间被自重压出弧，两侧收窄
        const int cols = 7;
        const int rows = 5;
        cryo::SoftBody2 curtain = cryo::SoftBody2::makeLattice(Vec2(Scalar(-3.6), Scalar(4.2)),
                                                               Vec2(Scalar(2.2), Scalar(1.0)), cols, rows,
                                                               Scalar(0.9), Scalar(5e-3));
        curtain.pin((rows - 1) * cols);                     // 左上角
        curtain.pin((rows - 1) * cols + (cols - 1));        // 右上角
        m_scene->addSoftBody(curtain);
    }

    /// 双向耦合：软垫躺在地上，两只箱子先后砸下来——垫子把刚体顶住，刚体把垫子压出坑。
    void buildSoftCushion()
    {
        addGround(Scalar(8));

        // 22×9 的软垫（compliance = 1e-4 m/N）：格距 16 cm，粒子半径 8 cm，
        // 比箱子（0.8 m 见方）细得多——网格太粗时箱子会从格子缝里漏进去，
        // 而半径逼近格距时单点推出又会把连杆拉出几十个百分点。
        cryo::SoftBody2 cushion = cryo::SoftBody2::makeLattice(Vec2(Scalar(-1.7), Scalar(0.10)),
                                                               Vec2(Scalar(3.4), Scalar(0.8)), 22, 9, Scalar(8),
                                                               Scalar(1e-4));
        m_scene->addSoftBody(cushion);

        // 正中的重箱：砸在垫子上被顶住，垫子被压出凹坑
        addBox(Vec2(Scalar(-0.75), Scalar(2.2)), Scalar(0), Scalar(0.4), Scalar(0.4), Scalar(0.6), Scalar(0.5),
               RGB(200, 160, 80));

        // 偏右再放一只轻箱：两侧受压不同，能看出软体在重新分配载荷
        addBox(Vec2(Scalar(1.15), Scalar(1.7)), Scalar(0), Scalar(0.3), Scalar(0.3), Scalar(0.25), Scalar(0.5),
               RGB(225, 95, 120));
    }

    void drawShape(HDC dc, const Item& item, const cryo::Body2& body) const;
    void drawContacts(HDC dc) const;
    void drawDebugOverlay(HDC dc) const;
    void drawJoints(HDC dc) const;

    std::unique_ptr<cryo::Scene2> m_scene;
    std::vector<Item> m_items;
    std::vector<cryo::JointHandle> m_joints;
    int m_demo{1};
    Scalar m_time{0};
};

void Lab::drawShape(HDC dc, const Item& item, const cryo::Body2& body) const
{
    const double factor = body.awake ? 1.0 : 0.45;
    HBRUSH brush = CreateSolidBrush(dim(item.fill, factor));
    HPEN pen = CreatePen(PS_SOLID, 2, body.awake ? RGB(228, 236, 248) : RGB(120, 132, 150));
    HGDIOBJ oldBrush = SelectObject(dc, brush);
    HGDIOBJ oldPen = SelectObject(dc, pen);

    if (item.shape.type == cryo::ShapeType::Circle)
    {
        const Vec2 center = body.transform.position;
        const int cx = toScreenX(center.data[0]);
        const int cy = toScreenY(center.data[1]);
        const int radius = static_cast<int>(item.shape.circle.radius * kPixelsPerMeter);
        Ellipse(dc, cx - radius, cy - radius, cx + radius, cy + radius);

        // 画一条半径线，否则滚动看不出角速度
        MoveToEx(dc, cx, cy, nullptr);
        LineTo(dc, toScreenX(center.data[0] + std::cos(body.transform.rotation.angle) * item.shape.circle.radius),
               toScreenY(center.data[1] + std::sin(body.transform.rotation.angle) * item.shape.circle.radius));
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

void Lab::drawContacts(HDC dc) const
{
    for (const cryo::Manifold& manifold : m_scene->collision().manifolds())
    {
        const cryo::Body2* bodyA =
            m_scene->getBody(cryo::BodyHandle{manifold.a.index, manifold.a.generation});
        if (bodyA == nullptr)
        {
            continue;
        }

        for (int i = 0; i < manifold.pointCount; ++i)
        {
            const Vec2 point = bodyA->transform.transformPoint(manifold.points[i].localAnchorA);
            const int cx = toScreenX(point.data[0]);
            const int cy = toScreenY(point.data[1]);

            HBRUSH brush = CreateSolidBrush(RGB(250, 90, 90));
            HPEN pen = CreatePen(PS_SOLID, 1, RGB(255, 200, 200));
            HGDIOBJ oldBrush = SelectObject(dc, brush);
            HGDIOBJ oldPointPen = SelectObject(dc, pen);
            Ellipse(dc, cx - 3, cy - 3, cx + 3, cy + 3);
            SelectObject(dc, oldPointPen);
            SelectObject(dc, oldBrush);
            DeleteObject(pen);
            DeleteObject(brush);
        }
    }
}

void Lab::drawJoints(HDC dc) const
{
    HPEN pen = CreatePen(PS_SOLID, 2, RGB(250, 200, 120));
    HGDIOBJ oldPen = SelectObject(dc, pen);

    for (const cryo::JointHandle handle : m_joints)
    {
        const cryo::Joint2* joint = m_scene->getJoint(handle);
        if (joint == nullptr)
        {
            continue;
        }
        const cryo::Body2* bodyA = m_scene->getBody(joint->bodyA);
        const cryo::Body2* bodyB = m_scene->getBody(joint->bodyB);
        if (bodyA == nullptr || bodyB == nullptr)
        {
            continue;
        }

        const Vec2 pointA = bodyA->transform.transformPoint(joint->localAnchorA);
        const Vec2 pointB = bodyB->transform.transformPoint(joint->localAnchorB);

        if (joint->type == cryo::JointType::Pulley)
        {
            // 滑轮：两根绳各自从固定端连到悬挂体，固定端画个滑轮圈
            const int groundAx = toScreenX(joint->groundAnchorA.data[0]);
            const int groundAy = toScreenY(joint->groundAnchorA.data[1]);
            const int groundBx = toScreenX(joint->groundAnchorB.data[0]);
            const int groundBy = toScreenY(joint->groundAnchorB.data[1]);

            MoveToEx(dc, groundAx, groundAy, nullptr);
            LineTo(dc, toScreenX(pointA.data[0]), toScreenY(pointA.data[1]));
            MoveToEx(dc, groundBx, groundBy, nullptr);
            LineTo(dc, toScreenX(pointB.data[0]), toScreenY(pointB.data[1]));

            Ellipse(dc, groundAx - 6, groundAy - 6, groundAx + 6, groundAy + 6);
            Ellipse(dc, groundBx - 6, groundBy - 6, groundBx + 6, groundBy + 6);
            continue;
        }

        if (joint->type == cryo::JointType::Gear)
        {
            // 齿轮：两轮圆心连一条线表示"啮合"，不再从锚点画
            const Vec2 centerA = bodyA->transform.position;
            const Vec2 centerB = bodyB->transform.position;
            MoveToEx(dc, toScreenX(centerA.data[0]), toScreenY(centerA.data[1]), nullptr);
            LineTo(dc, toScreenX(centerB.data[0]), toScreenY(centerB.data[1]));
            continue;
        }

        if (joint->type == cryo::JointType::RackPinion)
        {
            // 齿条-齿轮：从齿轮圆心朝齿条拉一条法线，表示"齿条压在轮上"
            const Vec2 centerB = bodyB->transform.position;
            const Vec2 rackCenter = bodyA->transform.position;
            MoveToEx(dc, toScreenX(centerB.data[0]), toScreenY(centerB.data[1]), nullptr);
            LineTo(dc, toScreenX(rackCenter.data[0]), toScreenY(rackCenter.data[1]));
            const int cx = toScreenX(centerB.data[0]);
            const int cy = toScreenY(centerB.data[1]);
            Ellipse(dc, cx - 4, cy - 4, cx + 4, cy + 4);
            continue;
        }

        MoveToEx(dc, toScreenX(pointA.data[0]), toScreenY(pointA.data[1]), nullptr);
        LineTo(dc, toScreenX(pointB.data[0]), toScreenY(pointB.data[1]));

        // 关节销：两条锚点线重合时它就是一个点
        const int cx = toScreenX(pointA.data[0]);
        const int cy = toScreenY(pointA.data[1]);
        Ellipse(dc, cx - 4, cy - 4, cx + 4, cy + 4);
    }

    SelectObject(dc, oldPen);
    DeleteObject(pen);
}

void Lab::drawDebugOverlay(HDC dc) const
{
    // 软体没有别的画法，永远跟着调试层走；其余标志按开关加
    cryo::DebugDrawFlags flags = cryo::DebugDrawFlags::SoftBodies;
    if (gShowAabb)
    {
        flags = flags | cryo::DebugDrawFlags::Aabbs;
    }
    if (gShowContacts)
    {
        flags = flags | cryo::DebugDrawFlags::Contacts;
    }
    if (gShowCenters)
    {
        flags = flags | cryo::DebugDrawFlags::CentersOfMass;
    }

    LabDebugSink sink(dc);
    m_scene->debugDraw(sink, flags);
}

void Lab::draw(HDC dc)
{
    RECT background{0, 0, kWindowWidth, kWindowHeight};
    HBRUSH backgroundBrush = CreateSolidBrush(RGB(26, 30, 38));
    FillRect(dc, &background, backgroundBrush);
    DeleteObject(backgroundBrush);

    HPEN groundPen = CreatePen(PS_SOLID, 1, RGB(52, 60, 74));
    HGDIOBJ oldPen = SelectObject(dc, groundPen);
    MoveToEx(dc, 0, toScreenY(Scalar(0)), nullptr);
    LineTo(dc, kWindowWidth, toScreenY(Scalar(0)));
    SelectObject(dc, oldPen);
    DeleteObject(groundPen);

    for (const Item& item : m_items)
    {
        const cryo::Body2* body = m_scene->getBody(item.body);
        if (body == nullptr)
        {
            continue;
        }
        drawShape(dc, item, *body);
    }

    if (!gShowContacts)
    {
        drawContacts(dc);
    }
    drawJoints(dc);
    drawDebugOverlay(dc);

    char buffer[256];
    std::snprintf(buffer, sizeof(buffer), "demo %d/%d : %s      t = %.2f s", m_demo, kDemoCount, demoName(),
                  static_cast<double>(m_time));
    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, RGB(214, 222, 234));
    TextOutA(dc, 16, 14, buffer, static_cast<int>(std::strlen(buffer)));

    const cryo::ContactSolver::Stats& stats = m_scene->solver().stats();
    const int sleeping = m_scene->sleepManager().sleepingCount(m_scene->world());

    std::snprintf(buffer, sizeof(buffer),
                  "bodies %d   joints %d   awake %d   sleeping %d   islands %d   contacts %d", m_scene->bodyCount(),
                  m_scene->jointCount(), m_scene->awakeBodyCount(), sleeping,
                  m_scene->sleepManager().lastIslandCount(), m_scene->contactPointCount());
    SetTextColor(dc, RGB(180, 190, 206));
    TextOutA(dc, 16, 34, buffer, static_cast<int>(std::strlen(buffer)));

    std::snprintf(buffer, sizeof(buffer),
                  "constraints %d   max penetration %.1f mm   normal impulse %.3f   KE %.4f J   ccd sub-steps %d",
                  stats.constraints, static_cast<double>(stats.maxPenetration * Scalar(1000)),
                  static_cast<double>(stats.totalNormalImpulse), static_cast<double>(m_scene->kineticEnergy()),
                  m_scene->lastCcdSubSteps);
    SetTextColor(dc, RGB(150, 160, 176));
    TextOutA(dc, 16, 54, buffer, static_cast<int>(std::strlen(buffer)));

    if (m_scene->softBodyCount() > 0)
    {
        std::snprintf(buffer, sizeof(buffer), "soft bodies %d   soft contacts %d   worst link stretch %.2f %%",
                      m_scene->softBodyCount(), m_scene->softContactCount(),
                      static_cast<double>(m_scene->softBodyMaxStretch() * Scalar(100)));
        SetTextColor(dc, RGB(126, 214, 168));
        TextOutA(dc, 16, 74, buffer, static_cast<int>(std::strlen(buffer)));
    }

    const char* hint =
        "1-0: switch demo   , .: prev/next   Space: pause   S: single step   B/O/M: aabb, contacts, com   R: reset   Esc: quit";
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
        if (gLab != nullptr && ((wParam >= '1' && wParam <= '9') || wParam == '0'))
        {
            const int index = wParam == '0' ? 10 : static_cast<int>(wParam - '0');
            if (index <= kDemoCount)
            {
                gLab->load(index);
                gForceRedraw = true;
                return 0;
            }
        }
        if (gLab != nullptr && (wParam == VK_OEM_COMMA || wParam == VK_OEM_PERIOD))
        {
            const int count = kDemoCount;
            const int step = wParam == VK_OEM_PERIOD ? 1 : -1;
            // 首尾相接，11/12 号这种按数字键够不到的演示也能翻到
            const int next = ((gLab->demoIndex() - 1 + step + count) % count) + 1;
            gLab->load(next);
            gForceRedraw = true;
            return 0;
        }
        if (gLab != nullptr && wParam == 'R')
        {
            gLab->load(gLab->demoIndex());
            gForceRedraw = true;
            return 0;
        }
        if (gLab != nullptr && wParam == VK_SPACE)
        {
            gPaused = !gPaused;
            return 0;
        }
        if (gLab != nullptr && wParam == 'S')
        {
            gLab->advance(1, Scalar(1) / Scalar(120));
            gForceRedraw = true;
            return 0;
        }
        if (gLab != nullptr && (wParam == 'B' || wParam == 'O' || wParam == 'M'))
        {
            if (wParam == 'B')
            {
                gShowAabb = !gShowAabb;
            }
            else if (wParam == 'O')
            {
                gShowContacts = !gShowContacts;
            }
            else
            {
                gShowCenters = !gShowCenters;
            }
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
    const Scalar h = Scalar(1) / Scalar(120);

    for (int demo = 1; demo <= kDemoCount; ++demo)
    {
        Lab lab;
        lab.load(demo);
        lab.advance(steps, h);

        cryo::Scene2& scene = lab.scene();
        std::printf("demo %d (%s) after %d steps (%.2f s)\n", demo, lab.demoName(), steps,
                    static_cast<double>(steps) * static_cast<double>(h));
        std::printf("  bodies %d   joints %d   awake %d   sleeping %d   islands %d\n", scene.bodyCount(),
                    scene.jointCount(), scene.awakeBodyCount(), scene.sleepManager().sleepingCount(scene.world()),
                    scene.sleepManager().lastIslandCount());
        std::printf("  contacts %d   max penetration %.2f mm   kinetic energy %.6f J\n",
                    scene.contactPointCount(), static_cast<double>(scene.solver().stats().maxPenetration * Scalar(1000)),
                    static_cast<double>(scene.kineticEnergy()));
        if (scene.softBodyCount() > 0)
        {
            std::printf("  soft bodies %d   soft contacts %d   worst link stretch %.2f %%\n", scene.softBodyCount(),
                        scene.softContactCount(),
                        static_cast<double>(scene.softBodyMaxStretch() * Scalar(100)));
        }
    }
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
    lab.advance(steps, Scalar(1) / Scalar(120));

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
    windowClass.lpszClassName = L"CryonuxSolverLab";

    if (RegisterClassExW(&windowClass) == 0)
    {
        std::printf("RegisterClassExW failed\n");
        return 1;
    }

    HWND window = CreateWindowExW(0, windowClass.lpszClassName, L"Cryonux solver lab", WS_OVERLAPPEDWINDOW,
                                  CW_USEDEFAULT, CW_USEDEFAULT, kWindowWidth + 16, kWindowHeight + 39, nullptr,
                                  nullptr, windowClass.hInstance, nullptr);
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
            lab.step(dt);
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
    int steps = 240;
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
        else if (std::strcmp(argv[i], "--debug") == 0 && i + 1 < argc)
        {
            const char* spec = argv[++i];
            gShowAabb = std::strstr(spec, "aabb") != nullptr;
            gShowContacts = std::strstr(spec, "contacts") != nullptr;
            gShowCenters = std::strstr(spec, "com") != nullptr;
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