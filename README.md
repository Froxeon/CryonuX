# Cryonux

C++23 刚体物理引擎，同时支持 2D 与 3D，零第三方依赖。

不做两套引擎，而是**一套数值内核 + 维度特化**：数学层按维度参数化（`Vec<N>`、`Mat<N>`、`Rotation<N>`、`Angular<N>`、`Inertia<N>`、`Transform<N>`、`Body<N>`），
动力学、约束求解、建岛与并行在两种维度上共用同一套算法骨架，只在"零件"上按 `N` 分支——2D 用 `BroadPhase` / `collide` / `ContactSolver` / `Scene2`，
3D 用 `BroadPhase3` / `collide3` / `ContactSolver3` / `Scene3`。

当前版本 `0.1.0`，标量类型可编译期切换 `float`（默认）/ `double`。

## 四项硬指标

| 指标 | 含义 | 落地方式 |
|---|---|---|
| 稳定性 | 深塔、堆叠、关节链不抖不塌 | 块接触求解（多行同时求解）、按岛深度加码迭代、位置修正与速度迭代交替、休眠按关节建岛 |
| 确定性 | 固定步长、同输入、同线程数下逐位一致 | 全网唯一的浮点累加顺序（岛内串行、岛间并行，结果与线程数无关）、确定性哈希用例、fuzz 护栏 |
| 可观测性 | 性能与状态可读 | `Profiler`（11 段纯头、零分配）+ `SceneStats` 快照 + `Scene2/Scene3::stats()` 报表 |
| 性能预算 | 场景级耗时不得越线 | `cryo_scenebench --budget` 作为 CTest 用例（`-L perf`），越线即失败 |

## 快速开始

需要 CMake ≥ 3.25 与 C++23 编译器（MSVC 19.4x+ / GCC 13+ / Clang 17+）。

```powershell
cmake -S . -B build\vs2026 --preset vs2026
cmake --build build\vs2026 --config RelWithDebInfo --parallel

# 单元测试（333 条）
.\build\vs2026\tests\RelWithDebInfo\cryo_tests.exe

# 场景基准 + 预算判定
.\build\vs2026\benchmarks\RelWithDebInfo\cryo_scenebench.exe --budget --profile
```

也可以直接用 CMake Presets：`vs2026`（多配置，推荐）、`ninja-debug`、`ninja-release`、`ninja-double`（标量切 double 做精度回归）。

### 最小 3D 示例

```cpp
#include <cryo/cryonux.h>

int main()
{
    cryo::Scene3 scene;
    scene.setThreadCount(4);

    const cryo::Shape3 groundShape =
        cryo::Shape3::makeBox(cryo::Vec3(cryo::Scalar(8), cryo::Scalar(0.5), cryo::Scalar(8)));
    cryo::BodyDef3 ground;
    ground.setType(cryo::BodyType::Static)
        .setPosition(cryo::Vec3(cryo::Scalar(0), cryo::Scalar(-0.5), cryo::Scalar(0)));
    const cryo::BodyHandle floorHandle = scene.createBody(ground);
    scene.setShape(floorHandle, groundShape);

    const cryo::Shape3 boxShape = cryo::Shape3::makeBox(cryo::Scalar(0.5), cryo::Scalar(0.5), cryo::Scalar(0.5));
    cryo::BodyDef3 box;
    box.setType(cryo::BodyType::Dynamic)
        .setPosition(cryo::Vec3(cryo::Scalar(0), cryo::Scalar(1.2), cryo::Scalar(0)))
        .setMassData(cryo::computeMass(boxShape, cryo::Scalar(400)))
        .setMaterial(cryo::Scalar(0.6), cryo::Scalar(0));
    const cryo::BodyHandle boxHandle = scene.createBody(box);
    scene.setShape(boxHandle, boxShape);

    for (int i = 0; i < 600; ++i)
    {
        scene.step(cryo::Scalar(1.0) / cryo::Scalar(60));
    }
}
```

### 最小 2D 示例

```cpp
#include <cryo/cryonux.h>

int main()
{
    cryo::Scene2 scene;

    const cryo::Shape groundShape = cryo::Shape::makeBox(cryo::Scalar(8), cryo::Scalar(0.5));
    cryo::BodyDef2 ground;
    ground.setType(cryo::BodyType::Static)
        .setPosition(cryo::Vec2(cryo::Scalar(0), cryo::Scalar(-0.5)));
    const cryo::BodyHandle floorHandle = scene.createBody(ground);
    scene.setShape(floorHandle, groundShape);

    const cryo::Shape boxShape = cryo::Shape::makeBox(cryo::Scalar(0.5), cryo::Scalar(0.5));
    cryo::BodyDef2 box;
    box.setType(cryo::BodyType::Dynamic)
        .setPosition(cryo::Vec2(cryo::Scalar(0), cryo::Scalar(1.2)))
        .setMassData(cryo::boxMassData2D(cryo::Scalar(1), cryo::Scalar(1), cryo::Scalar(400)))
        .setMaterial(cryo::Scalar(0.6), cryo::Scalar(0));
    const cryo::BodyHandle boxHandle = scene.createBody(box);
    scene.setShape(boxHandle, boxShape);

    for (int i = 0; i < 600; ++i)
    {
        scene.step(cryo::Scalar(1.0) / cryo::Scalar(60));
    }
}
```

`step(h)` 接真实帧时间，内部按固定子步长切分（默认 120 Hz），所以物理结果不受帧率影响；需要逐子步手动驱动时用 `subStep(h)`。

铰链与滑轨都可以加限位和马达，2D / 3D 的接口同名同义：

```cpp
cryo::JointDef3 hinge;
hinge.type = cryo::JointType3::Revolute;
hinge.bodyA = baseHandle;                            // 静态底座
hinge.bodyB = doorHandle;                            // 门板
hinge.setAxis(cryo::Vec3(0, 1, 0));                  // 写在 A 的局部系里，零向量按 +Y
hinge.setLimit(cryo::Scalar(-1.2), cryo::Scalar(1.2));   // 转角限位（弧度），含端点
hinge.setMotor(cryo::Scalar(2.0), cryo::Scalar(40.0));   // 目标 2 rad/s，最大力 40
scene.addJoint(hinge);
```

限位是从创建时刻的转角/位移算起的相对量（`Scene3` 会把它记成零位并存进快照），马达的最大力按"力 × 子步长"换成每个子步的冲量上限。

球形关节没有"绕某根轴转多少度"这种标量行程，所以它的限位是锥形：B 侧轴只能在 A 侧轴的锥体内摆动，超了就被推回来（扭转不受限）：

```cpp
cryo::JointDef3 shoulder;
shoulder.type = cryo::JointType3::Spherical;
shoulder.setBodies(torsoHandle, armHandle).setAnchors(cryo::Vec3(0, 0.2, 0), cryo::Vec3(0, 0.55, 0));
shoulder.setConeLimit(cryo::Vec3(0, -1, 0), cryo::Vec3(0, -1, 0), cryo::Scalar(0.4363)); // 25°
scene.addJoint(shoulder);
```

两侧轴分别写在各自局部坐标系里，零向量按 +Y；只写一个角度时两侧都用 +Y（`shoulder.setConeLimit(cryo::Scalar(0.4363))`）。锥体是单边约束：摆到边界就停住，往回摆完全自由，摆出去的量由位置迭代推回，实测过冲在 2° 出头。

摆动之外还有自转这一个自由度，同样可以卡住，用扭转限位：

```cpp
shoulder.setTwistLimit(cryo::Scalar(-0.5236), cryo::Scalar(0.5236));  // 绕轴自转 ±30°
```

自转角是 B 相对 A 绕轴转过的角度，取在 \((-π, π]\) 上（摆动本身不算扭转），区间含端点；和锥形限位可以同时开，两者各管一项误差、互不干扰。

上面这些限位默认是硬的：撞上就停，只留一点点余量。想让限位像弹簧那样有缓冲，给它一个频率和阻尼比：

```cpp
hinge.setLimitSoftness(cryo::Scalar(3.0), cryo::Scalar(1.0));   // 3 Hz、临界阻尼
```

频率越低越软，`0` 退回硬限位。软限位只在真越界之后才开始使劲，区间内不做任何阻尼（不会拖着自由摆动）；越界量被换成目标速度交给弹簧-阻尼在速度层化解，位置修正不再插手，所以它既能留住"软"的手感，又不会被位置迭代顶死。2D 的铰链/滑轨、3D 的铰链/滑轨和球形关节的锥形、扭转限位都支持这一项，两个字段跟着快照一起存取（2D 格式升到 v2、3D 升到 v3），装载后手感不会突然变硬。

3D 还有一个滑轮关节：两边绳长按 `ratio` 加权之和守恒，所以一端下降多少、另一端就上升多少（按比例）：

```cpp
cryo::JointDef3 pulley;
pulley.type = cryo::JointType3::Pulley;
pulley.setBodies(leftHandle, rightHandle).setAnchors(cryo::Vec3(), cryo::Vec3());
pulley.setPulley(cryo::Vec3(-2, 5, 0), cryo::Vec3(2, 5, 0), cryo::Scalar(1));  // 两个固定端 + 绳长比
scene.addJoint(pulley);
```

滑轮只有一行约束，但两侧方向不同：求解器为此给每个约束行保留一支 `directionB`，等值行两支相同、浮点结果与原来逐位不变，只有滑轮按各自的模长算有效质量。目标绳长在创建时取当时的 `|anchorA-固定端A| + ratio·|anchorB-固定端B|`，固定端与比值都进快照。

2D 侧同名同义，只是 2D 的约束行本来就存显式 Jacobian，两侧方向不同不必特判：

```cpp
cryo::JointDef2 pulley2;
pulley2.type = cryo::JointType::Pulley;
pulley2.setBodies(leftBox, rightBox);
pulley2.setPulley(cryo::Vec2(-2.6, 7.6), cryo::Vec2(2.6, 7.6), cryo::Scalar(1));  // 目标绳长同样在创建时取
scene.addJoint(pulley2);
```

2D 的齿轮是一行角向约束，`θB - ratio·θA` 守恒，也就是 `ωB = ratio·ωA`；啮合齿轮取负的传动比：

```cpp
cryo::JointDef2 mesh;
mesh.type = cryo::JointType::Gear;
mesh.setBodies(leftGear, rightGear).setGear(cryo::Scalar(-1));  // 等径反相；-2 就是对方转两倍
scene.addJoint(mesh);
```

齿轮不做接触，两块之间由关节登记成"不碰撞配对"，所以轮齿不会真的互相顶开；目标值（`θB - ratio·θA`）在创建时按位姿取并进快照，装载后沿用存档值。

2D 的齿条-齿轮同义，只是少一根轴（平面内只有一个转动自由度）：

```cpp
cryo::JointDef2 rack2;
rack2.type = cryo::JointType::RackPinion;
rack2.setBodies(rackBody, pinionBody).setRackPinion(cryo::Scalar(0.4));  // 半径 m/rad，A 沿 localAxisA 滑
scene.addJoint(rack2);
```

2D 的齿轮与齿条-齿轮都维护一份**连续相位**（`Joint2::phaseA/phaseB`）：每步把刚体的绕回角度按"离相位最近的那一圈"续上，所以传过 `±π` 也不会打结，几圈之后齿条行程与轮转弧长仍然对得上。相位与零位一并进快照。

3D 的齿轮不做"引用两个铰链"的多体约束，而是两体 + 各自一根局部轴 + 一圈相位：`C = 相位B - ratio·相位A`，等价于两根传动轴同步转动：

```cpp
cryo::JointDef3 mesh3;
mesh3.type = cryo::JointType3::Gear;
mesh3.setBodies(driveShaft, drivenShaft)
     .setGear(cryo::Vec3(0, 0, 1), cryo::Vec3(0, 0, 1), cryo::Scalar(-1));  // 两根轴各写自己的局部系
scene.addJoint(mesh3);
```

相位是"相对创建时刻姿态、绕自身轴"的连续转角：四元数只能给出穿过 `±π` 会翻面的一圈角度，所以每个子步把新转角按"与上一步的差落在 `(-π, π]` 内"解卷绕再累加，60/120 Hz 下每步转角远小于 π，长时间自转也不会打结。相位、两侧零位姿态和 `localAxisB` 都进快照。

齿条-齿轮是唯一一种"一半平移、一半角向"的混合行：A 沿自身轴滑、B 绕自身轴转，位移与转角按半径耦合（弧长守恒）：

```cpp
cryo::JointDef3 rack;
rack.type = cryo::JointType3::RackPinion;
rack.setBodies(rackBody, pinionBody)                       // A 是齿条，B 是齿轮
    .setRackPinion(cryo::Vec3(1, 0, 0),                    // 齿条轴（A 的局部系）
                   cryo::Vec3(0, 0, 1),                    // 齿轮轴（B 的局部系）
                   cryo::Scalar(0.4));                     // 齿轮半径（m/rad）
scene.addJoint(rack);
```

齿条的零位取创建时刻 A 的位置，齿轮的零位角取创建时刻 B 的转角，两者都不用手填；齿条那一侧只有平移 Jacobian（不加力臂，按质心位移量算），齿轮那一侧只有角 Jacobian，有效质量把两项加在一起。

3D 除了球/盒/胶囊，还有通用凸多面体；顶点表在构造时就转成"支撑平面表"，运行期只查平面不查拓扑：

```cpp
cryo::Vec3 points[6] = {/* 任意点集，内部会求凸包并丢掉内部点 */};
cryo::Shape3 stone = cryo::Shape3::makeHull(points, 6);

// 常用形状有现成工厂：八棱柱（横截面是正多边形，sides 上限 12）
cryo::Shape3 pebble = cryo::Shape3::makeHullCylinder(8, cryo::Scalar(0.5), cryo::Scalar(0.3));
```

凸包的体积、质心、惯量张量由面多边形扇形分解算出，`computeMass` 按体积乘密度给质量；凸包参与的碰撞对走"分离轴 + 参考面裁剪"，所以能给出 4 点接触、能稳定堆叠，不靠 EPA 猜方向。

分离轴的候选集是两侧的面法线加上**棱-棱叉积轴**：构建期顺手把棱表（顶点下标对，按"两点同时落在恰好两个面上"判定）存进 `ConvexHull3`，碰撞时每侧只挑"最朝向对方"的 8 条棱去叉乘，所以 54 条棱的凸包也不会退化成 54×54 的穷举。棱-棱轴胜出时接触本来就是一点，直接给两条棱的最近点；为了避免平放堆叠的法线逐帧在面与棱之间跳，棱轴要比最浅的面轴再浅 1%（至少 1 mm）才算数。盒-盒那对本来就有 15 根轴（3+3+9），走的是另一条更快的专用路径。

2D 宽相是**双轴**扫描剪枝：x、y 各维护一条按 `lower` 升序的顺序表，两张表都靠插入排序增量维护（近有序序列上是 O(n)，相等元素保持原次序，所以是确定的），每帧只沿其中一条扫。扫哪条由代理中心点的**方差**决定——世界沿哪根轴摊得更开，那一轴上的 `lower` 之间才早早出现裂缝；换轴要过 10% 迟滞，所以接近方形的布局不会逐帧来回跳。于是"又高又窄的一摞箱子"沿 y 扫、"又扁又宽的地面"沿 x 扫，两种都不至于退化成 O(n²)。`sweepAxis()` 报当前轴，`probeCount()` 报扫描轴上真正判过的对数（判断退化就看这个数），`setAxisSelectionEnabled(false)` 可以把轴钉死在 x 做对照。

## 关节反作用力

每个关节都会报告它在上一个子步传给两侧刚体的力与力矩，单位直接是 N 与 N·m（求解器内部把速度迭代累积的冲量除以子步长）：

```cpp
const cryo::JointReaction2 hinge = scene2.jointReaction(hingeHandle);   // forceA / forceB 是 Vec2，torqueA / torqueB 是标量
const cryo::JointReaction3 lift = scene3.jointReaction(liftHandle);     // 四个都是 Vec3

// 超过阈值就把关节拆掉：吊索被拉断、螺栓被剪断
if (length(scene3.jointReaction(liftHandle).forceB) > cryo::Scalar(1500))
{
    scene3.removeJoint(liftHandle);
}
```

口径上有三条约定，用之前需要知道：

- **只含速度迭代**。位置修正改的是几何漂移，不是物理力，所以不计入；因此这个值可以放心当"载荷"用。
- **每子步覆盖**。`step` 内部会跑多个子步，读到的总是最后一个子步的值；要逐子步观察就自己调 `subStep`。
- **关节睡着就停更**。两端都休眠时求解器不建约束行，值会停在入睡前的最后一步。

若关节是等值约束（距离、铰链、焊接），两侧等大反向：`forceA ≈ -forceB`。传动关节则体现传动关系——齿轮满足 `torqueB ≈ -torqueA / ratio`，齿条-齿轮满足 `torqueB ≈ -半径 × (forceA 沿齿条轴的分量)`，滑轮两侧按 `ratio` 分力。`Joint2::impulse0..3` / `Joint3::impulse` 里存的仍是原始冲量（跨帧预热用），和这个力不是一回事。

## 可断关节

把上面的"读力、自己判断、自己拆"交给引擎：给关节设一对阈值，超了它自己断，并给你一条事件。

```cpp
cryo::JointDef3 rope;
rope.type = cryo::JointType3::Distance;
rope.setBodies(crane, hook).setAnchors(cryo::Vec3::zero(), cryo::Vec3::zero()).setLength(cryo::Scalar(4));
rope.setBreakForce(cryo::Scalar(1500), cryo::Scalar(800)); // 1500 N 的拉力、800 N·m 的力矩，任一项超了就断
// 只关心拉力：rope.setBreakForce(cryo::Scalar(1500))，力矩项保持 0 = 不判

const cryo::JointHandle ropeHandle = scene3.addJoint(rope);

scene3.step(dt);
for (const cryo::JointBreakEvent3& event : scene3.jointBreakEvents())
{
    spawnDebris(event.bodyA, event.bodyB);   // 断了：绳子的两端、断开时的受力都在事件里
}
```

口径与上面反作用力一节完全对齐，外加四条：

- **哪个超判哪个**。力阈值比两侧反作用力里较大的那个 `|F|`，力矩阈值比较大的 `|τ|`；任一项传 0（默认）表示该项不判，两个都传 0 等于永不折断。
- **子步末尾拆，不在迭代中间拆**。求解器手里还攥着这个关节的约束行，只打标记；场景在整岛休眠之后、接触事件之前统一拆除。所以断开的那一个子步它仍然参与求解，从下一个子步起彻底消失。
- **事件按子步派发**。`jointBreakEvents()` 每个子步重填，顺序是关节槽位升序；和接触事件一样，线程数不影响顺序。事件里的 `handle` 在那一刻已经失效——要查关节本身，请在事件里读 `type / bodyA / bodyB / reaction`。
- **阈值入档**。`breakForce / breakTorque` 随快照一起存取，装载后照样会断；`broken` 是瞬态标记，不入档。

`solver_lab` Demo 10 与 `sandbox3d` 的 `J` 键（`--demo break`）是用法的最小样本，`tests/joints2/Joint2BreakTests.cpp`、`tests/joints3/Joint3BreakTests.cpp` 覆盖阈值语义与入档。

## 调试绘制

引擎不碰任何图形 API，只把"该画什么"算出来，吐成线段和点，怎么画由接收端决定。你要做的就两件事：写一个 sink、选一组标志。

```cpp
class ConsoleSink3 final : public cryo::DebugDrawSink3
{
public:
    void line(const cryo::Vec3& a, const cryo::Vec3& b, cryo::DebugColor color) override
    {
        drawLine(a, b, color.r, color.g, color.b, color.a);   // 换成你自己的渲染器
    }

    void point(const cryo::Vec3& p, cryo::Scalar size, cryo::DebugColor color) override
    {
        drawCross(p, size, color.r, color.g, color.b, color.a);
    }
};

ConsoleSink3 sink;
scene3.debugDraw(sink, cryo::DebugDrawFlags::Joints | cryo::DebugDrawFlags::Contacts);
```

```cpp
enum class cryo::DebugDrawFlags : std::uint32_t
{
    None, Shapes, Aabbs, CentersOfMass, Contacts, Joints, SoftBodies, All
};
```

- **`Shapes` 是线框近似**。2D 圆画成 16 边形、多边形按边画；3D 盒 12 条棱、球画三圈正交大圆（48 段）、胶囊两圈 + 4 条母线、凸包按"两点共面"判边（不做预计算边表，凸包一帧几个时够用）。
- **`Contacts` 是接触点 + 法线箭头**。箭头长度固定 0.25 m（2D 世界单位），方向就是 `manifold.normal`，看穿模时最直接。
- **`Joints` 是锚点连线 + 两个锚点**；滑轮额外画固定端到悬挂体的两段绳，球形关节带锥形限位时从锚点沿锥面打一圈射线（锥体多大、皮筋绷到哪一目了然），带扭转限位时画轴 + 两条限位方位 + 中间一段圆弧，扇形就是允许的自转范围。铰链/滑轨/齿轮不画额外示意图，靠两块体的相对位姿就能看懂。
- **`SoftBodies` 把每条距离约束画成一根连杆、每个粒子画成一个点**，钉死的点用另一种颜色，所以"哪端固定、哪里绷得最狠"一眼可见。
- **`point` 的 `size` 是建议直径**，接收端该按自己相机距离放大，否则远处看不见、近处糊满屏。
- **只读**。`debugDraw` 是 `const`，不改场景，可以在暂停时每帧调；它自己走 `slotCount()` / `handleAt()` 遍历，不依赖 `forEachBody`。

`cryo_sandbox3d` 里 `B` 切 AABB、`O` 切接触点、`M` 切质心，关节线常开；离屏出图用 `--debug "aabb,contacts,com"`。2D 侧 `cryo_solver_lab` 同样用这三个键与 `--debug` 走 `Scene2::debugDraw`；`cryo_sandbox2d` 只用底层 `World2`（自己维护 Actor 列表与画刷），不接这一层。数字口径由 `tests/debug/DebugDrawTests.cpp` 锁住（盒 4/12 条、圆 16 段、球 48 段、标志过滤、接触法线朝向、关节 1 线 2 点）。

## 软体（XPBD）

刚体之外还有一套粒子管线："粒子 + 距离约束"，用 XPBD 投影求解。核心是模板 `SoftBody<N>`，`SoftBody2` / `SoftBody3` 的 2D 与 3D 实例共用同一份求解代码，差别只在粒子的位置与速度是 `Vec2` 还是 `Vec3`；`makeLattice` 在 3D 里就是一张平铺的布。两个维度都接进了各自的场景：2D 走 `Scene2` + `SoftRigidCoupling2`，3D 走 `Scene3` + `SoftRigidCoupling3`，吃同一个重力，在刚体的位置修正之后、整岛休眠之前推进。

```cpp
// 绳索：从 (0,3) 垂到 (0,1)，6 个粒子共 1 kg，首端钉死
cryo::SoftBody2 rope = cryo::SoftBody2::makeRope(cryo::Vec2(cryo::Scalar(0), cryo::Scalar(3)),
                                                cryo::Vec2(cryo::Scalar(0), cryo::Scalar(1)), 6,
                                                cryo::Scalar(1));

// 胶块：7×5 点阵铺满 2.2×1.0，结构杆 + 双对角剪杆（三角化后格子已不可剪）；顶行钉死
cryo::SoftBody2 jelly = cryo::SoftBody2::makeLattice(cryo::Vec2(cryo::Scalar(-1.1), cryo::Scalar(2)),
                                                     cryo::Vec2(cryo::Scalar(2.2), cryo::Scalar(1)), 7, 5,
                                                     cryo::Scalar(2.5), cryo::Scalar(0));
// 只钉两个上角：中间被自重压成弧（最高一行是 row = rows - 1）
jelly.pin(4 * 7);
jelly.pin(4 * 7 + 6);
jelly.unpin(4 * 7 + 3, cryo::Scalar(0.1));   // 想放开某个点就还它一个质量

const cryo::SoftBodyHandle handle = scene2.addSoftBody(rope);
scene2.step(dt);

const cryo::SoftBody2* body = scene2.getSoftBody(handle);
body->maxStretch();            // 最被拉长的那条杆的相对变形，判稳定就看它
scene2.softBodyMaxStretch();   // 全场最不守规矩的那条
```

口径：

- **`compliance` 是带量纲的柔度**，单位 m/N。`0` 就是刚性杆；同一个 `compliance` 在不同子步数下软硬基本一致，这就是 XPBD 相对 PBD 的全部价值。要"手感"不用猜系数，直接按"每牛顿伸几米"给。
- **多子步 × 每条约束一次投影**。`config.subSteps` 默认 12；每个子步都在最新位置上投影，比"一步里迭代 12 次"收敛快也稳。位置解完用 `(x − x_prev) / h` 回推速度，约束做的功自动变成速度变化，不用另算冲量。
- **双向耦合**。每个粒子当半径 `contactRadius` 的圆去和场景里的形状做窄相，位置与速度分开处理：位置只推粒子，按逆质量份额 `wP / Σw` 加权（钉死粒子、静态/运动学刚体的逆质量都是 0，谁重谁不动），刚体位置一动不动——给刚体瞬移会造出悬空与永不入睡的抖动；速度层把相对法向速度双向清零（`jn = −vn / Σw`，靠拢与分离一样吃，等效恢复系数 0），摩擦冲量 `clamp(vt / Σw, ±μ·jn)`，μ 取软体 `friction` 与刚体摩擦的几何平均；反作用当子步就 `applyImpulseAtPoint` 写回刚体，动量守恒、不攒批——攒满一个子步再施加会把同一个接近速度重复计入 12 次，动量放大成弹射。`contactMaxVelocity`（默认 2 m/s）钉住每子步的位置修正上限。
- **点阵自己的厚度**。`makeLattice` 把 `contactRadius` 自动设成格距的一半（`makeRope` 不推断，要多粗自己给）：粒子半径只是格距一个零头时，刚体会从格子缝里直接漏过去。半径逼近格距又会反过来把贴着接触点的连杆瞬间拽长十几个百分点，所以格子别做得比被托的刚体粗——网格边长远小于刚体尺度时才既不漏又拧不坏。
- **软体只与粒子点接触**，没有面-面流形：刚体压上去实际是被几个粒子顶住，落定后可能带一点倾斜，也不会自己滚平；要完全躺平得给软体做面级接触，这还在待办里。
- **接触在速度回推之后**。位置投影完才回推速度、回推完才解接触，所以接触推出去的量不会被子步频率放大成速度——顺序是刻意排的，前后调换整块软体会被自己踢飞。
- **对称即确定性**。约束按创建顺序解、粒子按编号扫；镜像布局在重力下保持镜像（用例锁的就是这条），同一输入两次跑逐位相同。
- **可观测量**：`maxStretch()`、`kineticEnergy()`、`centerOfMass()`；场景级 `softBodyCount()` / `softBodyMaxStretch()` / `softContactCount()` / `softRigidImpulse()`（后两者按"本子步各块软体各记一次再求和"，多块软体同场时不会只报最后一块）；性能计数器里有 `soft_bodies` 阶段。
- **进快照**：粒子状态、杆的静止长度与柔度、接触参数全部入档，存档读回后接着跑与不存档逐位一致（见「快照」一节）。
- **3D 是同一套语义**：`SoftRigidCoupling3` 与 2D 版逐条对齐（位置只推粒子、相对法向速度双向清零、冲量式摩擦、反作用即时写回、`contactMaxVelocity` 限幅），差异只有两处——等效逆质量要过世界惯量张量（`n·(I⁻¹(r×n)×r)`），摩擦切向取相对切向速度的方向（3D 没有唯一的一条切线），且分开（法向冲量不为正）时不给摩擦支撑冲量。3D 没有 `CollisionWorld` 这一层，所以形状来源是场景在构造后注入的宽相查询（`setShapeCollector`），软体层不反过来依赖 `Scene3`。
- **同一块软体可以自碰撞**。`selfThickness`（默认 0，关着不建网格、零开销）定厚度：两层粒子中心距小于两倍它就算重叠；`selfCollisionRings`（默认 2）把约束图上距离不远的粒子对留给弹簧，布面折回来时相邻点本来就近在咫尺，自碰撞去推它们只会跟约束互相对抗、抖成蜂窝。每子步在距离投影之后扫一次均匀网格（3^N 邻格 + 逆质量份额对称推开，单子步推开量封顶 `contactMaxVelocity × hSub`），**只投影位置、不回推速度**：推开量要是除以 h 变成速度，每个子步都会额外注入一份外扩速度，两层叠着的布会一路飞开停不住；逐对清零靠拢法向速度也不行，同一个粒子被六个对家连续清会自我放大。`selfCollisionCount()` / `Scene2::softSelfContactCount()` / `Scene3::softSelfContactCount()` 看得见解开了多少对。开启后布能自己撑开、不会第二层穿到第一层下面，代价是每子步多一次网格重建。

```cpp
// makeLattice 铺在前两个轴上（2D 是软垫、3D 是一张竖着的布），14×14 共 196 点、总重 2.5 kg，顶行钉死
cryo::SoftBody3 cloth = cryo::SoftBody3::makeLattice(cryo::Vec3(cryo::Scalar(0), cryo::Scalar(2), cryo::Scalar(0)),
                                                     cryo::Vec3(cryo::Scalar(2), cryo::Scalar(2), cryo::Scalar(0)), 14, 14,
                                                     cryo::Scalar(2.5), cryo::Scalar(1e-5), true);
cloth.selfThickness = cryo::Scalar(0.03);   // 约粒子半径的量级：薄了会互穿，厚了布面自己顶自己
cloth.selfCollisionRings = 2;
```

- **跨块也撑得开**。两块软体各自开着 `selfThickness` 时，场景每个全场子步解完它俩就做一次跨块粒子碰撞（`SoftSoftCoupling<N>`）：接触距离取两块厚度之和，按逆质量份额对称推开、同样只投影位置。任一块设 0 就当它没有厚度，跨块碰撞随之关闭——所以既有场景不改一行、结果逐位不变。为了让它在本子步的位置上解而不是攒一帧再推，软体阶段改成"一个全场子步里每块软体先走一步、走完再解跨块碰撞"：`SoftBody<N>` 因此多了 `subStep(hSub, gravity, contacts)`，子步数比全场少的软体按分布只在分到的 tick 上走、子步长度仍是 `h / 自己的子Steps`，单块软体的子步序列与单独 `step()` 逐位相同（有用例锁住）。读数是 `Scene2::softSoftContactCount()` / `Scene3::softSoftContactCount()`。

- **调试绘制**用 `DebugDrawFlags::SoftBodies`；`cryo_solver_lab` Demo 11（`--demo 11`）里一块钉顶行的胶块、一条只钉两角的软带、一根垂着的绳子同时在跑，Demo 12（`--demo 12`）是双向耦合：一块 22×9 的软垫躺在地上，0.6 kg 重箱和 0.25 kg 轻箱先后砸下来，垫子被压出坑、两只箱子被顶住，HUD 里 `soft contacts` 一直非零；无头汇总（`--headless N`）在场景含软体时多打一行 `soft bodies N   soft contacts N   worst link stretch x.xx %`。演示之间用 `1`–`0` 直选，`,` / `.` 前后翻。3D 侧同一个 flag 在 `cryo_sandbox3d` 里常开（`S` 键 / `--demo cloth`）：四角钉死的蹦床、挂绳与落球，粒子点用钉死色与自由色区分。

## 分层

| 层 | 目录 | 内容 |
|---|---|---|
| 核心 | `engine/include/cryo/core` | 标量、基础类型、线程池、性能计数器、版本 |
| 数学 | `cryo/math` | 向量、矩阵、四元数、旋转（2D 是角度、3D 是四元数）、变换、AABB |
| 碰撞 | `cryo/collision`、`cryo/collision3` | 形状、宽相（2D 双轴扫描剪枝 SAP，按中心点方差选轴 / 3D 动态 AABB 树 + 静态块流式）、窄相（2D 分离轴 / 3D GJK + EPA，凸包配对走面法线 + 棱-棱分离轴 + 面裁剪）、流形与接触缓存 |
| 动力学 | `cryo/dynamics` | 刚体、质量属性、积分器、2D/3D 关节 |
| 求解器 | `cryo/solver` | 接触求解（块求解 + 按岛深度加码）、关节求解、建岛与睡眠管理 |
| 软体 | `cryo/soft` | `SoftBody<N>`（XPBD 粒子 + 距离约束，`SoftBody2` / `SoftBody3` 是别名）、绳索/点阵工厂、自碰撞（`selfThickness` / `selfCollisionRings`，均匀网格）、`SoftBodySet<N>` 句柄容器（`SoftBodySet2` / `SoftBodySet3`）、软体↔刚体接触耦合 `SoftRigidCoupling2` / `SoftRigidCoupling3` |
| 世界 | `cryo/world` | `Scene2` / `Scene3`、接触事件、传感器、碰撞层、快照、统计 |
| 查询 | `cryo/query` | 射线、形状查询 |
| 调试 | `cryo/debug` | `DebugDrawFlags`、`DebugDrawSink2` / `DebugDrawSink3`、`Scene2::debugDraw` / `Scene3::debugDraw`（只算线段与点，不碰图形 API） |
| 高层组件 | `cryo/modules` | 2D：链条、角色控制器、车辆；3D：布娃娃、角色控制器、射线车轮车辆 |

对外只需 `#include <cryo/cryonux.h>`。

## 2D / 3D 共用什么、特化什么

同一份模板代码，靠 `N` 选类型：

```cpp
template <int N, typename T> struct Body;          // Body<2> / Body<3>
template <int N, typename T> struct Angular;       // 2D：标量；3D：Vec3
template <int N, typename T> struct Rotation;      // 2D：角度；3D：四元数
template <int N, typename T> struct Inertia;       // 2D：标量；3D：矩阵（更新世界惯量）
```

需要按维度分岔的地方全部集中在数学层与碰撞层，上层（积分、建岛、求解顺序、并行派发）只写一次。
`Scene3` 的驱动顺序刻意与 `Scene2` 完全一致：

```
检测（基于上一步位置）→ 唤醒 → 重力/阻尼 → (接触‖关节) 交替速度迭代
→ 位置积分 → (接触‖关节) 交替位置修正 → 休眠
```

这样 2D 上验证过的每一条"顺序理由"都能直接平移到 3D，也是两条线能共用一个测试框架的原因。

## 确定性

- 每个岛内部严格串行、岛与岛之间并行，浮点累加顺序只取决于岛的划分，不取决于线程调度，所以 `setThreadCount(1/2/4/8)` 的结果逐位相同。
- `tests/determinism` 用状态哈希在多种场景（堆叠、关节、CCD、传感器）上比对单线程与多线程的最终状态。
- 固定步长 + 固定子步切分，同输入同输出，可直接用于录像回放与快照对比。
- `tests/fuzz` 对退化几何（超大速度、深穿透、零面积多边形、共面接触）做随机轰炸，要求不崩、不出 NaN、不产生非法几何。

## 快照

`Scene2` / `Scene3` 都支持二进制快照：

```cpp
std::vector<std::uint8_t> blob;
scene3.saveSnapshot(blob);          // 体、形状、关节、层、传感器、速度全部写入
scene3.loadSnapshot(blob.data(), blob.size());   // 读回后仿真逐位继续
```

关节的轴、焊接的参考姿态、限位与马达参数、限位零位角、软限位的频率与阻尼、以及上一子步的预热冲量都在存档里，所以装载之后的第一步约束求解和存档前完全一样，轨迹不会分叉。

2D 与 3D 都存软体：粒子的位置/速度/逆质量、每条杆的静止长度与柔度、接触半径/摩擦/接触速度上限/子步数与阻尼、自碰撞的厚度与跳圈数；逆质量按原值写（折成质量再取倒数在 float 下会差末位），所以连刚体一起跑也逐位一致。2D 快照格式升到 v4、3D 升到 v5（更早的对应存档不再可读），`loadSnapshot` 对已含软体的场景同样拒绝装载。

2D 快照保留多边形顶点表原样（不做质心平移），因此 float 末位也不会漂移。

## 测试与基准

```powershell
# 四个配置全部为 388 条用例
.\build\vs2026\tests\RelWithDebInfo\cryo_tests.exe
.\build\vs2026\tests\Debug\cryo_tests.exe
.\build\gcc_tests.exe            # GCC float
.\build\gcc_tests_double.exe     # GCC double

# 性能预算（RelWithDebInfo 才登记）
ctest -C RelWithDebInfo -L perf --output-on-failure
```

场景基准覆盖五个典型负载，预算按"120 Hz 子步的单步耗时"计，实测约 2.5 倍留余量，double 再放宽 1.6 倍：

| 场景 | 体数 | 接触点 | 实际速度迭代 | 实测 ms/子步 | 预算 |
|---|---|---|---|---|---|
| `stack3d_4x4x12` | 193 | 788 | 30 | 4.94 | 10.00 |
| `mixed3d_48` | 49 | 116 | 10 | 0.27 | 0.50 |
| `joints3d_24x2` | 49 | 49 | 10 | 0.15 | 0.30 |
| `stack2d_20x10` | 201 | 403 | 10 | 0.32 | 0.60 |
| `bridge2d_120` | 123 | 0 | 10 | 0.09 | 0.25 |

`stack3d` 的 30 次迭代不是常数，而是按塔高加码的结果：岛越深，接触迭代越多次，用稳定性换时间。`--profile` 会打印 11 个阶段的耗时占比
（该场景下 `solve_vel` 约占 85%，与 788 接触点 × 30 轮的规模相符），阶段归因先看它，再决定优化方向。

## 沙盒

两个交互式沙盒，只用 Win32 GDI 画，不依赖任何第三方库：

```powershell
.\build\vs2026\apps\RelWithDebInfo\cryo_sandbox3d.exe
.\build\vs2026\apps\RelWithDebInfo\cryo_sandbox2d.exe
```

3D 沙盒操作：

| 操作 | 作用 |
|---|---|
| 左键拖动 / 中键拖动 / 滚轮 | 环绕 / 平移 / 缩放 |
| 空格 | 在光标处丢一批方块 |
| `1` `2` `3` `4` | 切换生成形状（盒 / 球 / 胶囊 / 凸包） |
| `[` `]` | 调生成尺寸 |
| `P` / `N` | 暂停 / 单步 |
| `G` / `E` / `C` / `R` | 关重力 / 爆炸 / 清空动态体 / 重置场景 |
| `T` / `V` / `U` / `K` / `L` | 生成布娃娃 / 生成车辆 / 生成滑轮组 / 生成齿轮传动 / 生成齿条传动 |
| `J` | 生成可断绳平台（四根 2500 N 的绳吊着平台，重球砸下来把绳拉断） |
| `Y` | 生成两根摆臂（左边球形关节限位 25°、右边不限），锥形限位连同锥面射线一起画出来 |
| `Z` | 生成一片水平桨叶（球形关节扭转限位 ±30°），给一记绕竖轴的角冲量，转到边界就被顶住 |
| `X` | 生成两根摆臂，锥形限位都是 25°，左边硬限位、右边 3 Hz 软限位（`--demo soft`），同一脚横踢看得出一个停在锥面、一个先陷再弹回 |
| `B` / `O` / `M` | 叠加显示 AABB / 接触点与法线 / 质心（关节线与软体常开） |
| `S` | 生成软体：四角钉死的 14×14 蹦床、旁边一根挂绳，再从 3.2 m 处落一个 0.8 kg 的球（`--demo cloth`），HUD 多出一行 `soft bodies / soft contacts / worst link stretch` |
| `F11` / `H` / `Esc` | 全屏 / 帮助 / 退出 |

`--shot <路径> --seconds N --camera "yaw,pitch,distance" --demo ragdoll|vehicle|both|pulley|gears|rack|break|cone|twist|soft|cloth [--stats] [--debug "aabb,contacts,com"]` 可离屏出图，用于无窗口截图与回归对比。关节线与软体连杆走 `Scene3::debugDraw` 常开，所以"吊着"的东西看得出绳在哪、布在哪；`--debug` 与 `B` / `O` / `M` 三个键等价。

2D 求解实验室（`cryo_solver_lab.exe`）是十个固定场景的循环，键 `1`–`9` `0` 切换，`B` / `O` / `M` 叠加 AABB / 接触点与法线 / 质心，`--demo N --steps M --screenshot <路径> [--debug "aabb,contacts,com"]` 离屏出图：

| 序号 | 场景 |
|---|---|
| 1–6 | 箱塔入睡 / 金字塔 / 摩擦斜坡 / 弹性球 / 关节链 / CCD 子弹 |
| 7–9 | 滑轮 / 齿轮传动 / 齿条-齿轮 |
| 10 | 可断绳：木板吊在两根 1200 N 的绳上，重球砸下来把绳拉断，木板连球一起落地 |

## 在外部项目中使用

前提：C++23 编译器（MSVC 19.4x+ / GCC 13+ / Clang 17+）与 CMake ≥ 3.25。引擎头文件按 C++23 编译，`cryo::engine` 把 `cxx_std_23` 作为接口要求一起导出，使用方不必自己对 `CMAKE_CXX_STANDARD`。

### 一、装一份 SDK

```powershell
cmake -S . -B build\vs2026 --preset vs2026
cmake --build build\vs2026 --config RelWithDebInfo --parallel
cmake --install build\vs2026 --config RelWithDebInfo --prefix C:\SDK\Cryonux\0.1.0
```

装出来的结构：

```
C:\SDK\Cryonux\0.1.0\
  include\cryo\...                     # 全部公开头文件，入口是 cryo\cryonux.h
  lib\cryo_engine.lib                  # 静态库（GCC/Clang 下是 libcryo_engine.a）
  lib\cmake\Cryonux\CryonuxConfig.cmake # find_package 的入口，连同 Targets / Version 文件
  share\doc\Cryonux\                   # README 与 LICENSE
```

`cryo::math` 是纯头文件目标，不产出 `.lib`，只随包导出 include 路径与标量宏。

单精度和双精度是两个 ABI 不兼容的包，各自装一个前缀，不要装进同一目录：

```powershell
cmake -S . -B build\double -G "Visual Studio 18 2026" -A x64 -DCRYO_DOUBLE_PRECISION=ON
cmake --build build\double --config RelWithDebInfo --parallel
cmake --install build\double --config RelWithDebInfo --prefix C:\SDK\Cryonux\0.1.0-double
```

静态库没有跨工具链的 ABI：MSVC 编出来的 `.lib` 不能用 MinGW/Clang 链接（反之亦然），混编会得到一堆 `undefined reference`。用哪套工具链，就用它从头编一份包。

### 二、find_package（推荐）

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_game LANGUAGES CXX)

find_package(Cryonux 0.1 CONFIG REQUIRED)

add_executable(my_game main.cpp)
target_link_libraries(my_game PRIVATE cryo::engine)
```

```powershell
cmake -S . -B build -DCMAKE_PREFIX_PATH=C:\SDK\Cryonux\0.1.0
cmake --build build --config Release
```

`cryo::engine` 会传递 `cryo::math`、include 目录、`Threads::Threads`、`cxx_std_23` 和 `CRYO_DOUBLE_PRECISION`（仅双精度包），所以使用方一行 `target_link_libraries` 就够，不用写任何 `-I` 或 `-D`。

`CryonuxConfig.cmake` 里额外写了 `Cryonux_SCALAR_TYPE`（`float` / `double`），需要时可在使用方工程里做断言，防止把两套包混链：

```cmake
if(Cryonux_SCALAR_TYPE STREQUAL "double")
    message(STATUS "linking Cryonux double-precision package")
endif()
```

### 三、完整的使用方程序

```cpp
#include <cstdint>
#include <cstdio>
#include <vector>

#include <cryo/cryonux.h>

int main()
{
    cryo::Scene3 scene;
    scene.setThreadCount(4);

    cryo::BodyDef3 ground;
    ground.setType(cryo::BodyType::Static)
        .setPosition(cryo::Vec3(cryo::Scalar(0), cryo::Scalar(-0.5), cryo::Scalar(0)));
    scene.setShape(scene.createBody(ground),
                   cryo::Shape3::makeBox(cryo::Vec3(cryo::Scalar(8), cryo::Scalar(0.5), cryo::Scalar(8))));

    const cryo::Shape3 boxShape = cryo::Shape3::makeBox(cryo::Scalar(0.5), cryo::Scalar(0.5), cryo::Scalar(0.5));
    cryo::BodyDef3 box;
    box.setType(cryo::BodyType::Dynamic)
        .setPosition(cryo::Vec3(cryo::Scalar(0), cryo::Scalar(1.2), cryo::Scalar(0)))
        .setMassData(cryo::computeMass(boxShape, cryo::Scalar(400)))
        .setMaterial(cryo::Scalar(0.6), cryo::Scalar(0));
    const cryo::BodyHandle boxHandle = scene.createBody(box);
    scene.setShape(boxHandle, boxShape);

    for (int i = 0; i < 300; ++i)
    {
        scene.step(cryo::Scalar(1.0) / cryo::Scalar(60));
    }

    const cryo::Vec3 position = scene.worldPosition(boxHandle);
    std::printf("box y = %.4f  contacts = %d\n", static_cast<double>(position[1]), scene.stats().contactPoints);

    std::vector<std::uint8_t> blob;
    scene.saveSnapshot(blob);   // 存档，下次装载后轨迹逐位继续
    std::printf("snapshot bytes = %zu\n", blob.size());
}
```

只需要 `#include <cryo/cryonux.h>` 这一个头；各子系统也可以单独包含（`cryo/math/Vec.h`、`cryo/world/Scene3.h` 等），伞形头只是为了省事。`Vec2` / `Vec3` 的份量用 `operator[]` 取（`[0]` / `[1]` / `[2]`），上面这段在 `RelWithDebInfo` 下输出：

```
box y = 0.4950  contacts = 4
snapshot bytes = 326
```

盒心停在 0.495 而不是半高 0.5，差的那 5 mm 就是接触余量。

### 四、不用 CMake 的裸链接

靠三个东西：include 目录、静态库、可选的标量宏。

```powershell
# MSVC（/std:c++latest 就是 C++23，MSVC 没有 /std:c++23）
cl /std:c++latest /EHsc /I C:\SDK\Cryonux\0.1.0\include main.cpp C:\SDK\Cryonux\0.1.0\lib\cryo_engine.lib

# GCC / Clang
g++ -std=c++23 -O2 -I C:/SDK/Cryonux/0.1.0/include main.cpp -L C:/SDK/Cryonux/0.1.0/lib -lcryo_engine -pthread
```

用的是双精度包时，编译使用方代码必须同时加 `/DCRYO_DOUBLE_PRECISION`（GCC 下 `-DCRYO_DOUBLE_PRECISION`）：这个宏决定头文件里 `cryo::Scalar` 的宽度，漏了就是编译期 ODR 不一致，症状是链接能过、运行算错。引擎内部自带线程池，除 `pthread` / `Threads` 之外没有其它外部依赖，也没有需要部署的运行时 DLL。

### 五、把源码作为子目录内嵌

不想装包、只想跟着仓库一起走时：

```cmake
set(CRYO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(CRYO_BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(CRYO_BUILD_APPS OFF CACHE BOOL "" FORCE)
set(CRYO_INSTALL OFF CACHE BOOL "" FORCE)

add_subdirectory(third_party/Cryonux)
target_link_libraries(my_game PRIVATE cryo::engine)
```

四个 `OFF` 只是关掉引擎自己的测试、基准、沙盒和安装规则；标量类型仍由 `CRYO_DOUBLE_PRECISION` 控制，整个工程必须取同一个值。

### 六、跑一遍冒烟工程验证

`cmake/package-test/` 是一个独立的"使用方"工程：不引用源码树，只 `find_package`、只 include 伞形头，2D/3D 各跑 120 帧并校验标量类型：

```powershell
cmake -S cmake\package-test -B build\pkgtest -DCMAKE_PREFIX_PATH=H:\Programming\Projects\CppProject\Cryonux\build\stage
cmake --build build\pkgtest --config RelWithDebInfo
.\build\pkgtest\RelWithDebInfo\package_smoke.exe
```

期望输出（返回 0 即头文件、静态库、标量定义全对得上）：

```
Cryonux 0.1.0 (float)
2D contacts=2  3D contacts=4
```

## 目录结构

```
engine/include/cryo/      公开头文件（core / math / collision / collision3 / dynamics / solver / world / query / modules）
engine/src/               实现
apps/sandbox2d|sandbox3d  交互式沙盒
apps/collision_lab        碰撞调试实验室（逐对几何可视化）
apps/solver_lab           求解器实验室（收敛过程可视化，Demo 7 是 2D 滑轮、Demo 8 是 2D 齿轮传动、Demo 9 是 2D 齿条传动）
tests/                    单元测试（333 条）
benchmarks/               场景基准与性能预算
cmake/                    警示选项、包配置、使用方冒烟工程
```

## 路线图

| 阶段 | 内容 | 状态 |
|---|---|---|
| 一 | 数学内核：标量、向量、矩阵、四元数、旋转、变换、AABB | 完成 |
| 二 | 2D 动力学与碰撞：刚体、质量属性、宽相窄相、接触求解、`Scene2` | 完成 |
| 三 | 2D 关节、CCD、完整管线：距离/铰链/滑轨/焊接、连续碰撞 | 完成 |
| 四 | 3D 形状、GJK + EPA、三维流形 | 完成 |
| 五 | 3D 接触求解器、`BroadPhase3`、`Scene3`、3D 关节 | 完成 |
| 六 | 3D 可交互沙盒与调试可视化 | 完成 |
| 七 | 稳定性与并行：块求解、按岛深度加码、活动集、世界级并行、削减串行段 | 完成 |
| 八 | 查询、接触事件、传感器、碰撞层、快照、2D/3D 高层组件 | 完成 |
| 九 | 工程化：确定性护栏、可观测性、安装导出与 CI、2D 补齐、性能预算、文档 | 完成 |
| 十 | 3D 关节补齐：铰链/滑轨/焊接与统一的约束行结构、限位与马达、轴与参考姿态入档 | 完成 |
| 十一 | 3D 通用凸多面体形状：支撑平面式凸包、质量属性、面裁剪流形、射线与快照 | 完成 |
| 十二 | 3D 滑轮关节：两侧绳长加权守恒、B 侧独立方向的不对称约束行、固定端与绳长比入档 | 完成 |
| 十三 | 2D 滑轮关节：同名同义的 `setPulley`、手填 Jacobian 的单行约束、固定端与比值入档、求解器实验室 Demo 7 | 完成 |
| 十四 | 2D 齿轮关节：`θB - ratio·θA` 守恒的一行角向约束、传动比与目标值入档、求解器实验室 Demo 8 | 完成 |
| 十五 | 3D 齿轮关节：两体各带局部轴、相位解卷绕的 `phaseB - ratio·phaseA` 约束、相位与零位姿态入档、沙盒 `K` 键传动演示 | 完成 |
| 十六 | 齿条-齿轮关节（2D/3D）：平移 + 角向的混合约束行、按弧长守恒、齿条零位与齿轮零位角入档、2D 齿轮改用连续相位、求解器实验室 Demo 9 与沙盒 `L` 键 | 完成 |
| 十七 | 关节反作用力：速度迭代冲量 ÷ 子步长写回 `Joint2/Joint3`、`Scene2/Scene3::jointReaction` 返回两侧力与力矩、等值约束与传动关节的关系式入文档 | 完成 |
| 十八 | 可断关节：`setBreakForce(力, 力矩)` 阈值、求解器打标记 + 子步末尾统一拆除、`jointBreakEvents()` 按子步派发、阈值入档、2D 求解实验室 Demo 10 | 完成 |
| 十九 | 调试绘制：`Scene2::debugDraw` / `Scene3::debugDraw` + sink 抽象，形状线框 / AABB / 质心 / 接触点与法线 / 关节，3D 沙盒 B、O、M 三个叠加开关 | 完成 |
| 二十 | 球形关节锥形限位：`setConeLimit(轴A, 轴B, 半角)`、单边行 + 位置回推、锥面射线可视化、参数入档（快照格式升到 v2）、3D 沙盒 `Y` 键对照演示 | 完成 |
| 二十一 | 球形关节扭转限位：`setTwistLimit(lower, upper)`、swing-twist 投影取自转角、单边行 + 位置回推、轴与扇形可视化、参数入档、3D 沙盒 `Z` 键演示 | 完成 |
| 二十二 | 软限位：`setLimitSoftness(频率, 阻尼比)` 的弹簧-阻尼配方、只在越界后激活、2D/3D 四处限位共用、参数入档（2D 快照升到 v2、3D 升到 v3）、3D 沙盒 `X` 键软硬对照演示 | 完成 |
| 二十三 | 凸包棱-棱分离轴：`ConvexHull3` 构建期求棱表、窄相每侧取最朝向对方的 8 条棱叉乘、棱轴胜出时给两条棱的最近点、面轴优先的 1% 偏置 | 完成 |
| 二十四 | 2D 宽相多轴：x/y 两条增量顺序表、按中心点方差选扫轴、10% 迟滞防抖、`sweepAxis()` / `probeCount()` 可观测、`setAxisSelectionEnabled(false)` 对照开关 | 完成 |
| 二十五 | XPBD 软体：`SoftBody2` 粒子 + 距离约束、`compliance` 带量纲柔度、内部多子步、绳索/点阵工厂、`pin`/`unpin`、接入 `Scene2`、`SoftBodies` 调试绘制、2D 实验室 Demo 11 | 完成 |
| 二十六 | 软体↔刚体双向耦合：粒子当圆走窄相、位置只推粒子（逆质量份额加权）、相对法向速度双向清零 + 冲量式摩擦、反作用即时写回、`makeLattice` 自动接触半径、`contactMaxVelocity` 限幅、`softContactCount()` / `softRigidImpulse()`、2D 实验室 Demo 12 | 完成 |
| 二十七 | 软体入快照：粒子位置/速度/逆质量、杆的静止长度与柔度、接触参数一并入档（2D 快照升到 v3）；`softContactCount()` 改成逐块软体各记一份再求和；软体+刚体连跑逐位一致的用例 | 完成 |
| 二十八 | 软体核心模板化：`SoftBody<N>` / `SoftParticle<N>` / `SoftContactResolver<N>` 头文件实现，`SoftBody2` 变成 `SoftBody<2>` 的别名，`makeLattice` 在 3D 即一张布；3D 绳索与布片的冒烟用例（`SoftBody3Draft`） | 完成 |
| 二十九 | 3D 软体接入：`SoftBodySet<N>` 模板化、`SoftRigidCoupling3`（世界惯量张量算等效逆质量、摩擦切向取相对切向速度）、`Scene3` 的 `addSoftBody` / `softBodyCount` / `softBodyMaxStretch` / `softContactCount` / `softRigidImpulse` 与软体阶段（7.5）、形状来源由场景注入宽相查询；3D 垫子承托球体与可复现性用例 | 完成 |
| 三十 | 3D 软体入快照：粒子与杆、接触参数一并入档（3D 快照升到 v4），`Scene3::loadSnapshot` 拒绝装载进已含软体的场景；软垫 + 垂绳 + 落球连跑逐位一致的数据 | 完成 |

## 变更记录

见 `CHANGELOG.md`。

## 许可

MIT，见 `LICENSE`。
