# 变更记录

本文记录 Cryonux 的对外可见变化。格式参考 Keep a Changelog，版本号遵循语义化版本。

## [0.1.0] - 2026-12-23

首个可用版本：2D / 3D 双模式的刚体物理引擎，C++23，零第三方依赖，标量可在编译期切换 `float` / `double`。

### 新增

**数学内核**

- `Vec<N>`、`Mat<N>`、`Quat`、`Rotation<N>`、`Transform<N>`、`Aabb<N>`，2D 旋转用角度、3D 用四元数
- `Angular<N>` / `Inertia<N>` 维度特化：2D 标量、3D 向量与矩阵（含世界惯量更新）

**2D 刚体管线**

- 形状：圆、盒、凸多边形（最多 8 顶点，构建时重算面积质心）
- 宽相 X 轴扫描剪枝（SAP，增量插入排序，天然稳定）、窄相分离轴定理、接触缓存与流形
- 块接触求解（多行同时求解）、按岛深度加码的速度迭代、位置修正与速度迭代交替
- 关节：距离、旋转（铰链，带限位与马达）、棱柱（滑轨）、焊接、滑轮、齿轮、齿条-齿轮；`JointSet2`。滑轮是一行「两侧绳长按 ratio 加权守恒」的约束，2D 的约束行本来就存显式 Jacobian，两侧方向不同不必特判，目标绳长在创建时按位姿取，固定端与比值入档；齿轮是一行角向约束 `θB - ratio·θA` 守恒（`ωB = ratio·ωA`，啮合取负传动比），目标值在创建时按位姿取，与传动比一并入档；齿条-齿轮是平移 + 角向的混合行（齿条沿轴位移 = 半径 · 齿轮转角），齿轮与齿条都维护连续相位，绕回角度每步按「离相位最近的一圈」续上，转几圈也不会在 ±π 打结，齿条零位与齿轮零位角入档
- 连续碰撞检测（CCD）、休眠与按关节建岛
- `Scene2`：逐子步驱动、材质与合成规则、碰撞层、传感器、接触事件

**3D 刚体管线**

- 形状：球、盒、胶囊，GJK / EPA 跑在支撑函数上；通用凸多面体 `ConvexHull3` 用同一套支撑函数接入（最多 24 顶点 / 32 面，构造时把点集求凸包并只保留支撑平面，运行期按平面打包面多边形、按带符号四面体累加体积/质心/二阶矩，`makeHull` / `makeHullCylinder` 两个工厂，质量按体积乘密度）；盒与凸包、凸包与凸包的配对走"两侧面法线 SAT + 参考面裁剪"，给出 4 点接触、可稳定堆叠，不经过 EPA
- GJK 距离 + EPA 穿透深度；EPA 采用无向边计数轮廓与三重终止护栏（面数 1024、顶点 256、重复顶点检测），避免深穿透时面数发散
- `BroadPhase3` 动态 AABB 树、三维接触流形、`ContactSolver3`（参数为矩阵形式的世界惯量）
- 关节：距离、球窝、旋转（铰链，轴可配）、棱柱（滑轨）、焊接、滑轮、齿轮、齿条-齿轮；前五种共用一套"平移行 + 角向行"的约束行结构，铰链放开绕轴自转、滑轨放开沿轴平移，其余自由度全部锁死；铰链与滑轨支持限位（含 2° / 5 mm 接触余量、零位角入档）与马达（目标速度 + 最大力），限位与马达走独立的单边行与 "±motorForce·h" 夹取行，等值行保持纯累加；滑轮是一行"两侧绳长按 ratio 加权守恒"的约束，两侧方向不同，为此约束行多带一支 B 侧方向（等值行两支相同，既有浮点结果逐位不变），固定端与绳长比一并入档；齿轮不做"引用两个铰链"的多体约束，而是两体各自一根局部轴加一圈相位（`相位B - ratio·相位A` 守恒），相位用四元数取一圈角度后按"与上一步的差落在 (-π, π] 内"解卷绕累加；齿条-齿轮是唯一一种平移 + 角向的混合行（齿条沿轴位移 = 半径 · 齿轮转角），两侧 Jacobian 各只出现一项，齿条零位、齿轮零位姿态与全部相位入档；`Scene3` 与 `Scene2` 保持完全一致的驱动顺序
- 静态块注册与流式加载（按块半径激活/停用）、世界原点平移与重心重定位

**查询与高层组件**

- 射线与形状查询（2D / 3D），`RayHit2` / `RayHit3`
- 2D：`Chain2`（悬垂链 / 吊桥，含松弛系数）、`CharacterController2`、`Vehicle2`
- 3D：`Ragdoll3`、`CharacterController3`、`RaycastVehicle3`

**工程化**

- 伞形头 `<cryo/cryonux.h>` 一次引入全部公开接口
- 语言基线 C++23；`cryo_math` 把 `cxx_std_23` 作为接口编译特性导出，使用方链接 `cryo::engine` 即自动按 C++23 编译，无需自己对齐 `CMAKE_CXX_STANDARD`
- CMake 安装与导出：`find_package(Cryonux 0.1 CONFIG REQUIRED)` + `cryo::engine`，标量类型随包传递
- 使用方接入文档：装 SDK、`find_package`、裸链接（`cl` / `g++` 命令行）、子目录内嵌四种接法，含单/双精度包不可混链的说明
- `cmake/package-test/` 使用方冒烟工程（只 include 伞形头，跑 2D/3D 各 120 帧）
- 二进制快照：`Scene2` / `Scene3` 的 `saveSnapshot` / `loadSnapshot`，读回后仿真逐位继续；关节的轴、焊接的参考姿态与预热冲量一并入档，装载后第一步的约束求解与存档前完全一致
- 关节反作用力反馈：`JointReaction2` / `JointReaction3` 与 `Scene2::jointReaction` / `Scene3::jointReaction`，把速度迭代累积的冲量除以子步长，直接给出关节传给两侧刚体的力（N）与力矩（N·m）；等值约束两侧等大反向，齿轮 `τB = -τA / ratio`、齿条-齿轮 `τB = -半径 × 推力`，可用于判破坏、驱音效、画受力箭头
- 可断关节：`JointDef2/JointDef3::setBreakForce(力, 力矩)` 设阈值（任一传 0 = 该项不判），求解器在写回反作用力时比 `max|F|` 与 `max|τ|`、只打标记，`Scene2::breakBrokenJoints` / `Scene3::breakBrokenJoints` 在子步末尾（整岛休眠之后、接触事件之前）统一拆除，避免在迭代中间销毁求解器还攥着的约束行；`Scene2::jointBreakEvents()` / `Scene3::jointBreakEvents()` 按子步派发 `JointBreakEvent2` / `JointBreakEvent3`（句柄、类型、两端、断开时的受力），顺序为关节槽位升序、与线程数无关；阈值随快照入档，`broken` 是瞬态不入档
- 可观测性：`Profiler`（11 段、纯头、零分配）与 `SceneStats` 快照
- 调试绘制：`DebugDrawFlags`（Shapes / Aabbs / CentersOfMass / Contacts / Joints / All）、`DebugColor` + 七个预设色、抽象 sink `DebugDrawSink2` / `DebugDrawSink3`（只收线段与点），`Scene2::debugDraw` / `Scene3::debugDraw` 是 `const`、不碰图形 API；线框口径为 2D 圆 16 段、多边形按边、3D 盒 12 棱、球三圈正交大圆共 48 段、胶囊两圈 + 4 母线、凸包按共面顶点判边；`Contacts` 画接触点与沿法线的 0.25 m 箭头，`Joints` 画锚点连线与锚点、滑轮额外两段绳
- 交互式沙盒：`cryo_sandbox2d`、`cryo_sandbox3d`，以及 `cryo_collision_lab`、`cryo_solver_lab`（Demo 7 是 2D 滑轮、Demo 8 是 2D 齿轮传动；3D 沙盒按 K 键生成齿轮传动演示、按 L 键生成齿条传动演示、按 J 键生成可断绳演示，`B` / `O` / `M` 切换 AABB、接触点与法线、质心，关节线改走 `Scene3::debugDraw` 常开并支持 `--debug "aabb,contacts,com"`；2D 求解实验室同样支持 `B` / `O` / `M` 与 `--debug`，走 `Scene2::debugDraw`，Demo 9 是 2D 齿条传动、Demo 10 是可断绳）

### 质量门槛

- 单元测试 325 条，四个配置全绿：MSVC RelWithDebInfo、MSVC Debug、GCC float、GCC double，均在 C++23 下编译
- 确定性用例：状态哈希比对单线程与 2/4/8 线程的最终状态，要求逐位一致
- fuzz 用例：退化几何（超大速度、深穿透、零面积多边形、共面接触）随机轰炸，要求不崩、不出 NaN
- 场景基准与性能预算：`cryo_scenebench --budget` 作为 CTest 用例（`ctest -L perf`），五个场景的预算按 120 Hz 子步计

### 已知限制

- 2D 宽相是单轴 SAP：存在一个横跨所有物体的巨大静态地面时，剪枝会退化成 O(n²)
- 凸多边形上限 8 顶点；3D 凸包上限 24 顶点 / 32 面，且只做面法线 SAT（没有棱-棱分离轴），极端棱角互插时按单点接触处理
- 2D 与 3D 关节各有八种（含齿条-齿轮）；3D 齿轮用"两体各带局部轴 + 相位解卷绕"实现，而不是引用两个已有关节的多体约束，所以它耦合的是两根轴的转速，不负责轮齿几何与接触
- EPA 有面数/顶点护栏，极端深穿透时会回退到近似穿透深度而不是精确解
- 不含软体、流体、布料与破碎
- 并行只在求解与逐体 pass 上，宽相与窄相的并行按世界坐标分段，不含 GPU 路径
