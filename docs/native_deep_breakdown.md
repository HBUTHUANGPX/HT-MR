# Native 深度诊断与 Newton IK / Warp 适用性（2026-12-03）

本轮基于 `32f9272`，只增加可关闭的诊断，不改变目标函数、约束、精度或 warm start。深度诊断通过 `UMR_DEEP_DIAGNOSTICS=ON` 编译，默认 OFF；运行时还需要 `UMR_BATCH_PROFILE=1 UMR_DEEP_PROFILE=1`。C++ 分配观察器仅链接到离线测试程序，不链接生产 CLI。

## 完整轨迹实测

沿用原 i9-12900K / RTX 4060 测试机、完整 LAFAN1 dance1_subject2、G1、3945 输出帧；单活动 worker、计算线程上限 1。原 bidirectional 顺序 warm start，对应 7890 次帧求解、7918 次 QP。每种模式先做一遍完整预热，再三组交替顺序测量。纯计时排除准备、读取、保存与渲染。

| 模式 | 三次纯重映射（秒） | 中位数（秒） | ms/输出帧（中位数折合） |
|---|---|---:|---:|
| 关闭深度计时 | 17.176028 / 16.647944 / 17.466047 | 17.176028 | 4.353873 |
| 开启深度计时 | 20.191334 / 19.396607 / 20.289661 | 20.191334 | 5.118209 |

深度诊断中位数增加 **17.56%**，三组配对差为 +17.56%、+16.51%、+16.17%。因此下方时间只用于定位诊断版本的内部成本，不能当作正常构建的精确成本占比，更不能算作加速结果。普通构建默认编译掉深度调用；本轮 clean 只是同一诊断二进制关闭运行时开关。

2 次预热和 6 次正式请求全部 12 字段与冻结原始 Python golden、各自预热结果严格一致。字段集合、shape、dtype 相同，普通数组逐字节比较，对象字段按值比较，没有容差放宽。三次深度测试的求解调用、缓存计数和 C++ 分配计数也完全一致。

13 项 CTest 与 prepare_npz、prepare_npy、cached、stream、invalid 五种计时契约检查通过。诊断动态库测量前后 SHA256 一致；本地与远端实际构建的关键源码指纹已核对。

### Clarabel 内部

实际后端选择计数：**QDLDL 7918，faer 0，其他 0**。由每次构造完成的 `solver.info.linsolver.name` 读取，不是根据自由度猜测。下面为三次诊断的独占时间均值，可相加；合计 7.358496 秒，覆盖内部 setup 与 solve，不包括外部 QP 矩阵装配及 C++ ABI 包装。

| 内部阶段 | 整轨迹均值（秒） | ms/输出帧 | 调用次数 |
|---|---:|---:|---:|
| QDLDL 数值分解 | 1.637309 | 0.415034 | 122421 |
| 首次回代 | 0.648636 | 0.164420 | 359345 |
| 迭代精化：残差、判断、修正（不含回代） | 1.418134 | 0.359476 | 359345 |
| 迭代精化中的回代 | 0.673814 | 0.170802 | 375098 |
| KKT 初始化：装配、符号分析、分配 | 0.990858 | 0.251168 | 7918 |
| 数据 equilibration | 0.299701 | 0.075970 | 7918 |
| KKT 求解上层处理（扣除嵌套内核） | 0.627998 | 0.159188 | 229006 |
| 其余初始化、内点循环、锥缩放与收尾 | 1.062046 | 0.269213 | — |

**精化总计 2.091948 秒，大于数值分解的 1.637309 秒。** 首次与精化回代合计 1.322450 秒。KKT update 114503 次，数值分解 122421 次包含每个 QP 的初始分解。优化不能只针对分解库，也不能通过关闭精化、放宽容差或改变停止条件来冒充等价工程加速。

### Jacobian、缓存与分配

| 诊断范围 | 整轨迹均值（秒） | ms/输出帧 | 拦截的 C++ new 次数 |
|---|---:|---:|---:|
| `mj_jac` 本体 | 0.167656 | 0.042498 | 0 |
| 点／角速度 Jacobian 缓存插入及两向量定长初始化 | 0.727930 | 0.184520 | 13293555 |
| 法向 Jacobian matmul 输出及写入缓存 | 0.947623 | 0.240209 | 6587776 |
| slot 按 geom 分组 | 0.598488 | 0.151708 | 6869886 |
| 点／法向／z 缓存写入 | 0.570876 | 0.144709 | 12472978 |
| 缓存输出向量拷贝 | 0.367045 | 0.093041 | 1135937 |

法向 matmul 输出及写入缓存之中，matmul（包括输出分配／清零）本身为 0.604491 秒、3293888 次 new；这是子阶段，不能再与其父项相加。以上各项仍含各自计时扰动，也没有把容器初始化时间当作纯 malloc 时间。`mj_jac` 内没有拦截到 C++ new，不代表它绝对没有直接 malloc 或 arena 使用。

精确计数：

- 点／角速度 Jacobian 请求 9295426 次，缓存未命中／实际 `mj_jac` 4431185 次。
- 每个未命中产生两个 binary64 的 3×35 向量，请求 payload 1680 字节；观测到每次缓存插入 3 次 new（一个 map 节点、两个向量）。
- 法向 Jacobian 请求与未命中均为 3293888 次；每个输出 840 字节，输出加缓存节点每次 2 次 new。
- 整个 trajectory 区域累计 **58347935 次 C++ new，38910982060 字节（38.911 GB）请求量**。这是反复申请再释放的累计量，不是峰值／常驻内存，也不含 Rust 内部分配。

当前证据支持优先减少节点和临时缓冲区的反复创建，不支持“解析 Jacobian 计算本体是主要瓶颈”。分配次数是可重复的事实；这些分配究竟能节省多少运行时间，仍需后续同口径配对验证。

## 建议的实施顺序

1. 保留 `mj_jac`、原矩阵乘和算术顺序，先复用 vector/scratch 容量和缓存存储；每次姿态变化仍使运动学缓存失效，不能跨帧复用旧值。逐层比较 Jacobian、QP 输入、步长和完整输出，再确认速度。
2. Clarabel 优先看精化残差／修正、回代及 KKT 初始化的内存访问和缓冲区复用；保留所有容差、精化次数决策、缩放及正则化规则。暂不以减少迭代或换 solver 宣称等价。
3. Warp 先做独立的 FP64 算子微实验，以相同输入检验误差并计入传输／同步，再测多条独立轨迹的批量收益；通过一致性验收后才能接入默认链路。
4. 现成 Newton IK 作为另一个算法后端讨论，不并入当前严格等价路径。

## 计时与计数语义

深度区域限定为 `solve_trajectory`，包括正反向求解与选择，不含准备阶段和 LQR。外层纯重映射计时仍包括 LQR，保持上轮口径。

- Clarabel：对锁定的 0.11.1 源码做隔离副本，校验原 crate 哈希及全部原文件后，只插入计时守卫。没有修改算术语句、执行顺序或求解设置。内部阶段为 **exclusive**，可相加；不会修改 cargo registry 原件。
- 数值分解：测实际后端 `refactor`，包括后端内部正则化／检查。
- 首次回代及精化回代：测后端 `solve`，包括 RHS 拷贝和排列，不只是三角矩阵内核。
- 迭代精化独占时间：残差计算、收敛判断、修正向量操作；回代子阶段另计。
- `kktinit`：KKT 装配、分配和符号初始化。不能将整段叫作数值分解。
- 运动学计时为 **inclusive**，父子不能重复相加。共享的分组／缓存子阶段服务多个上层调用，不能全部归于某一个父项。
- C++ 分配观察器统计当前线程成功拦截的 `operator new/new[]` 调用与请求字节，排除计时器记账本身。它不统计直接 malloc、Rust 分配、其他线程、释放、峰值或常驻内存，也不测纯 malloc 时间。父子阶段的分配计数也有重叠。
- 深度计时的时钟与记账有扰动；各阶段不减去一个假设的固定开销。配对测试的 clean 使用同一个诊断二进制、关闭运行时细分，不代表它和普通构建完全没有差别。

## 当前 Jacobian 已是解析形式

`native/src/kinematics.cpp` 调用 MuJoCo `mj_jac` 得到点平移和角速度 Jacobian；法向导数为 `-[n]× Jrot`。当前不存在需要通过“有限差分改解析”消除的逐自由度扰动循环。

所以后续工程优化应区分三个对象：实际解析导数计算；结果的缓存、分组、分配与拷贝；残差和 QP 行写入。替换容器、预分配及复用 scratch 可以保持原有算术顺序，仍需完整轨迹验证。改用同刚体共享 Jacobian 后平移到各点，数学上成立，但浮点运算顺序可能改变，不能未经验证宣称逐字节一致。

## Newton IK 是否可直接替换

这里按 `newton-physics/newton` 的 IK 理解。官方 `IKSolver` 提供 LM/LBFGS、批量问题、多初值，以及 ANALYTIC/AUTODIFF/MIXED Jacobian；可扩展自定义残差和解析导数。但现成 API 的 joint/J/residual 为 float32，关节限位 objective 是越界残差惩罚。它不等价于当前 binary64、硬上下界、线性不等式、slack、二阶锥步长约束的 Clarabel 子问题。

当前 native 解步长后还使用 `mj_integratePos`、限位钳制、正反向顺序 warm start 和原 LQR。MuJoCo free-joint 切空间、四元数顺序及角速度参考系也必须匹配。把法向向量差替换成完整姿态旋转误差会增加绕法向旋转的要求，同样改变目标。

因此 Newton IK 可作为另一个算法后端评测；在用户要求目标、约束、过程、精度和结果一致时，不应直接接管现有求解器。如果“Newton IK”指 Newton–Raphson 更新而不是该库，换成无约束 Newton 或伪逆 IK 也不保留原子问题。

官方依据：

- [IKSolver](https://newton-physics.github.io/newton/1.8.0/api/_generated/newton.ik.IKSolver.html)
- [自定义 IKObjective 与数据类型](https://newton-physics.github.io/newton/1.8.0/api/_generated/newton.ik.IKObjective.html)
- [JointLimit 残差目标](https://newton-physics.github.io/newton/latest/api/_generated/newton.ik.IKObjectiveJointLimit.html)
- [官方 IK 教程](https://newton-physics.github.io/newton/latest/tutorials/01_robotics.html)

## Warp 的可用边界

Warp 支持 float64 的 CPU/CUDA 数组和自定义 kernel，可尝试点变换、法向、解析 Jacobian 和残差组装；这不意味着现成 Newton IK 已支持端到端 FP64。即使同为 FP64，也需核对 FMA、归约树、累加顺序和线性求解误差；关闭 fast_math 或 FMA 不自动保证与当前 CPU 路径相同。

| 路线 | 单轨迹顺序 warm start | 多条独立轨迹 | 与当前语义关系 |
|---|---|---|---|
| 保留 MuJoCo/Clarabel，优化容器和缓冲区 | 优先验证 | 同样可用 | 最容易保持原计算顺序 |
| Warp FP64 算子 + 原 CPU Clarabel | launch、传输和同步可能抵消收益 | 可以跨轨迹攒 batch，更值得试验 | 数学形式可保持，数值路径需逐阶段验证 |
| Warp 移植完整 conic 迭代 | 工程量大，收益未知 | 批量更有机会 | 需重建求解器、精度和积分的一致性证据 |
| 直接 Newton IK LM/LBFGS | 非等价替换 | 适合另设 GPU 批量算法基线 | 改变精度、约束表达和更新规则 |

这些适用性判断来自依赖结构与官方 API，不是 HT_UMR 上的 Warp/Newton 性能实测。同一轨迹未来帧依赖上一帧输出，直接将所有帧作为独立 IK batch 会改变流程。保留 CPU QP 时应测 GPU→CPU→GPU 的完整往返，不能只报告 kernel 时间。

- [Warp 类型与运行时](https://github.com/NVIDIA/warp/blob/main/docs/user_guide/runtime.rst)
- [Warp 编译设置](https://nvidia.github.io/warp/v1.20/user_guide/configuration.html)

## 复现工具

- `native/clarabel_runtime/profiling/README.md`：锁定依赖与内部诊断构建。
- `scripts/benchmarks/native_workflow/measure_frame_breakdown.py --deep`：完整轨迹三组配对与严格结果检查。
- `scripts/benchmarks/native_workflow/summarize_deep_breakdown.py`：G1 nv=35、binary64 的层级汇总和计数断言。
- 原始证据保存到 `docs/native_full_evidence/deep_breakdown_20261203/`。

[原始三组配对结果](native_full_evidence/deep_breakdown_20261203/report.json)、[深度汇总](native_full_evidence/deep_breakdown_20261203/summary.json)、[CTest](native_full_evidence/deep_breakdown_20261203/ctest.txt)、[工作流检查](native_full_evidence/deep_breakdown_20261203/stage_parity.json)、[运行后动态库与源码指纹](native_full_evidence/deep_breakdown_20261203/provenance_after.txt)。
