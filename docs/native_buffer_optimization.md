# Native 缓存、QP 与 Warp 优化尝试（2026-12-03）

基线为 `ecc04e3`，工作分支 `codex/native-buffer-optimization`。按已批准的顺序尝试缓存／缓冲区、Clarabel 回代、Warp FP64。目标函数、硬约束、SOC、精度、warm start、积分和滤波不变；未通过严格一致性或收益验证的候选不进入默认路径。

## 缓存／缓冲区：完整 G1 对照

同一 i9-12900K / RTX 4060、同一完整 dance1_subject2、G1、3945 输出帧，单活动 worker、计算线程上限 1。正反向顺序 warm start、每方向首帧 15 次，其余 1 次，共 7890 次帧求解／7918 次 QP。两边深度诊断编译关闭、分配观察器关闭，使用同一个原始 Clarabel 动态库。各完整预热一次，再做三组交替顺序配对。纯计时含求解、方向选择、滤波及有限值检查；不含源准备、读取、保存、渲染。

| 版本 | 三次纯耗时（秒） | 中位数（秒） | ms/输出帧 |
|---|---|---:|---:|
| 冻结 baseline | 17.316317 / 16.590196 / 17.391051 | 17.316317 | 4.389434 |
| 缓存／缓冲区候选 | 12.862575 / 12.706834 / 12.926317 | 12.862575 | 3.260475 |

中位数耗时下降 **25.72%**，速度 **1.346×**；三组配对分别为 1.346×、1.306×、1.345×。2 次预热和 6 次正式输出的全部 12 字段均与冻结原始 Python golden 严格相同；字段集合、shape、dtype 相同，普通数组逐字节比较，对象字段按值比较，无容差或路径规范化。

实际改动：

1. `SlotKinematics` 的 slot 缓存由 map 节点改为按 slot ID 索引的固定存储及有效位，避免反复创建节点。
2. 每个轨迹方向持有一个 scratch；跨帧保留 Jacobian 向量容量。每次 `set_qpos` 后全部失效并重新求值，帧末最终 FK 后也失效，防止外部查询旧姿态。
3. 新增 `matmul_into` 复用输出容量，仍使用原来的清零、BLAS 分派和算术顺序；没有换解析导数、矩阵乘库或求解器。
4. 旧 `solve_frame` 调用方式仍可使用局部 scratch；外部 scratch 的 model/data/template/legacy 上下文必须匹配。

验证：现代、历史 legacy、legacy 混合 lazy/ensure 三组原 Python 差分共 60 案例逐字节一致。专项测试覆盖多姿态失效、重复／乱序 ID、z 查询优先级、legacy 行为、内存容量保留及独立期望矩阵乘结果。审查发现帧末 scratch 失效遗漏，新增测试先失败，补齐 reset 后通过；保留 red/green 证据。

另通过 64 个三次迭代完整帧对照、15 项 CTest、5 种工作流计时契约检查。PiPlus 完整 5771 帧保留原配置、prepared 局部区域与 source betas，全部 12 字段严格匹配原 Python `native_reference.npz`。PiPlus 本次仅做数值回归，不报告速度；离线驱动首次遗漏 CLI 自动注入的 constrained slots 参数，补齐相同参数后验证通过，未修改生产配置。

存储随模板 slot 总数增长，访问过的向量容量在一个轨迹方向内保留；本轮没有测量新的峰值 RSS，不能把减少申请次数直接当作峰值内存下降。模板与模型内容在 scratch 生命周期内须保持不变。

## Clarabel：隔离的 RHS 拷贝消除候选

源审查发现精化已复用 `x/b/work1/work2`，QDLDL 也已有排列 scratch，不能把现成复用再算作本轮改进。具体候选是移除 adapter 的 `x.copy_from(b)`：它后面立即把 x 排列到已有 scratch。新增 out-of-place 输入接口，保持原排列、三角求解和逆排列的顺序与算术。

该候选只修改经过 SHA 校验的隔离 Clarabel 源副本，不改 registry 或原始动态库。底层 9 组排列／重复 RHS／signed-zero／极值检查逐位一致；另有 **3964 个 QP** 的解、slack、dual、目标、残差、状态及迭代次数与原 Python 严格一致。

### 完整轨迹五组对照

以已经接受的缓存优化加原始 Clarabel 为对照，只替换隔离运行库。沿用相同 full G1 协议、各一遍预热与交替顺序；2 次预热和 10 次正式输出均严格匹配原 Python golden。

| 版本 | 五次纯耗时（秒） | 中位数（秒） |
|---|---|---:|
| 缓存优化 + 原始库 | 12.835196 / 12.811859 / 12.931310 / 12.731517 / 12.899272 | 12.835196 |
| 缓存优化 + 拷贝消除库 | 12.809549 / 12.691458 / 12.836152 / 12.667245 / 12.858245 | 12.809549 |

五组都小幅更快，配对耗时下降约 0.20%～0.94%；中位数下降 **0.20%（25.647 ms/整轨迹）**。这是小的正向观察结果，不能与缓存优化的 25.72% 混算。两库的 rustc 1.100.1 / LLD 23.1.5 一致，库文件与实际动态链接路径均记录。候选使用当前 runtime wrapper 重编，新增的诊断导出在普通构建为空操作；本实验没有进一步剥离编译布局等扰动，不把微小差值全归因于那一次拷贝。

**决策：保留可复现实验，不改变默认 Clarabel 依赖。** 候选满足本轮数值检查，收益很小，而默认化还需维护上游源码补丁及其构建流程。本轮交付的默认加速是缓存优化；要复现实验，使用 `native/clarabel_runtime/experiments/README.md` 中的隔离构建和显式 `UMR_SOLVER_LIBRARY` 选择。

## Warp：独立 FP64 算子实验范围

使用真实 G1 第 1000 帧及已绑定几何，均匀选取 416 个代表性 slot。它们不是实时捕获的活动约束集合。比较 `-[n]×Jrot` 与冻结 native BLAS 输出，禁用 FMA/fast_math；1／32 组表示独立算子输入的复制批次，不是把未来依赖帧并行求解。

CPU/GPU 都预分配缓冲区，分别记录初始化、冷编译、CPU BLAS、GPU kernel、驻留 launch/sync、完整往返传输/sync。CPU helper 必须先逐位匹配 native fixture；GPU 任何逐位差异都会阻止进入默认路径。该实验不能直接推出完整重映射加速倍数。

### RTX 4060 实测

Warp 1.19.0，FP64，`fuse_fp=False`、`fast_math=False`；每项 100 次，取中位数。初始化约 0.259 秒，使用新的空 cache 时模块编译／加载约 0.268 秒，均不计入下表。

| 独立复制批次 | slot 数 | CPU BLAS | GPU kernel events | GPU launch/sync（驻留） | GPU 完整往返/sync |
|---|---:|---:|---:|---:|---:|
| 1 | 416 | 103.592 µs | 12.224 µs | 16.135 µs | 111.856 µs |
| 32 | 13312 | 1618.431 µs | 79.264 µs | 81.066 µs | 2462.453 µs |

GPU 内核很快，但保留 CPU QP 的混合链路需要数据往返；两种规模的完整往返都慢于 CPU 算子。这里输入／输出每次都传输，是当前孤立替换的测量，不代表数据全程驻留 GPU 的另一种完整架构。CPU/GPU 测量按连续块执行，不能用微小差值支持采纳；32 批次也是重复算子数据，不是 32 条不同轨迹的端到端测速。

CPU helper 与冻结 native fixture 逐位相同。GPU 则不相同：单批 11034 个元素逐位不同，其中 8784 个仅 signed zero 不同；另有非零差异，最大绝对误差 **1.1102230246251565e-16**。32 批次按复制相应增加为 353088 个差异。往返输出也执行了同样检查。

**决策：不接入默认路径。** 本轮实现既未通过严格逐位一致性，也没有完整往返收益。没有放宽容差、没有将内核速度冒充完整流程速度。Newton IK 未替换现有求解器。

## 最终交付范围

默认 native 仅接受缓存／缓冲区优化；原 Clarabel、约束、精度、warm start、积分和滤波保留。新增 Python 文件只用于离线评测、测试数据导出与 Warp 原型，不进入默认 C++/Rust 工作流。未提交 main 合并请求。

## 证据

- [缓存三组完整轨迹](native_full_evidence/buffer_optimization_20261203/cache/report.json)
- [60 个运动学对照](native_full_evidence/buffer_optimization_20261203/cache/kinematics_parity.txt)
- [64 个完整帧对照](native_full_evidence/buffer_optimization_20261203/cache/frame_parity.txt)、[PiPlus 完整轨迹](native_full_evidence/buffer_optimization_20261203/cache/piplus_full.json)、[15 项 CTest](native_full_evidence/buffer_optimization_20261203/cache/ctest.txt)
- [帧末缓存测试 red](native_full_evidence/buffer_optimization_20261203/cache/frame_cache_red.txt) / [green](native_full_evidence/buffer_optimization_20261203/cache/frame_cache_green.txt)
- [3964 个 QP 对照](native_full_evidence/buffer_optimization_20261203/qp/captured_parity.json)
- [QP 五组完整轨迹](native_full_evidence/buffer_optimization_20261203/qp/report.json)
- [Warp 算子原始结果](native_full_evidence/buffer_optimization_20261203/warp/report.json)
- [实施计划](superpowers/plans/2026-12-03-native-buffer-optimization.md)
