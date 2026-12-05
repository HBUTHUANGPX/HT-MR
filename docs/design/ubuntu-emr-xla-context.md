# EMR Linux XLA preprocess 上下文诊断

> 后续主线更新（用户交接）：实际 compiled context 的 targets 已修正，12,900 个原始对象内核值逐位一致；独立 vmap 严格测试仍单列。下文 native 差异数是本调查当时的快照。

日期：2026-12-04。只读诊断，未修改生产代码。对象内核及外部脚本都在 `/home/ubuntu/HPX_LOCO_2/htmr-oracle/`。

## 结论与 native 建议

真实 `engine.retarget(motion, bucket=128)` 的默认单 CPU、单 clip 编译上下文不是 `jit(vmap(engine.preprocess))`。前者在 scan 中逐帧计算目标，初始帧也有独立编译路径。

**真实初始化与 scan 对象内核：旋转矩阵乘法三列全部使用 FMA；root XYZ 全部使用 FMA，最后单独减 floor drop。** 不应将100帧独立 vmap 的 vector/tail 模式写入 native。

当前 native checkpoint 可执行文件与真实内核重放相比：旋转有 **699/12600** 个 double 不同（最大绝对差 `1.1102230246251565e-16`）；root position **0/300** 不同。`targets.cpp` 的 Linux 前两列 unfused 特例匹配的是独立 vmap，未匹配真实 retarget。建议在主线下一次修复中以真实 retarget 为准重新审查该特例；本诊断没有替主线改动它。

定义 native 逐值语义时，应钉住：EMR/frax版本、机器人及任务配置、float64、JAX/jaxlib版本、CPU ISA、XLA选项、外层单clip batch、init/scan调用边界。不要把“Linux”本身当成足够的数值规范，也不要把纯 scalar 或独立 vmap 输出当成统一语义。

## 实际调用链

源码 `/home/ubuntu/HPX_LOCO_2/htmr-reference-emr/extreme_motion_retargeting/tasks/locomotion/engine.py`：

1. `retarget` → `retarget_many` → `frames` → `retarget_frames`。
2. `_precompile` 将输入重复末帧补齐至 `ceil(T/bucket)*bucket`，增加 clip batch 维。
3. frax `OfflineRetargeter.retarget` 是 `jit(device_vmap(retarget_clip))`；默认这里只有一个 clip。
4. `Retargeter.retarget_clip` 对首帧调用 init，然后以 `lax.scan` 逐帧调用 `AccelSmoothRetargeter.step`。
5. preprocess 的旋转 dot 在真实 HLO 中是 `f64[14,3,3]`；独立100帧 vmap 的 dot 是 `f64[14,300,3]`。这不是相同的CPU内核。

真实 HLO 中 scan 的 dot.5348 和初始化的 dot.104；对应 root 位置融合分别为 bitcast_dynamic-update-slice_fusion.406 与 .495。完整文件：
`/home/ubuntu/HPX_LOCO_2/htmr-oracle/xla-context-20261204/actual-dumped-128.hlo.txt`。

## 不同帧数与 bucket 验证

固定同一套 `engine.frames` 数组，截断或周期重复帧，避免把平滑窗口及 clip 参数变化混入 preprocess 编译测试。来源是100帧 synthetic SOMA fixture，不是录制动作全集。

真实未修改 OfflineRetargeter 共运行11个组合：

| 输入帧数 | bucket | 补齐帧数 |
|---:|---:|---:|
|100|128|128|
|96|128|128|
|99|128|128|
|127|128|128|
|128|128|128|
|100|64|128|
|100|100|100|
|100|256|256|
|129|128|256|
|256|128|256|
|257|128|384|

11组两两比较全部共同前缀：**55组比较，0个不同double**。直接调用公开 `engine.retarget` 的100帧结果也与该执行路径逐位相同。开启编译产物 dump 后再次执行，`q` 仍逐位相同。

100帧 `q` 的原始连续数组 SHA-256（不是 NPY 容器文件哈希）：
`efde4994accddd52da14321c61f347b257a211b051050dafbdda07c38853e5b6`。

证据目录内 `actual.json`、`all-prefix-pairs.json`、`public-api.json`、`dump-validation.json`、`actual-n*-b*-q.npy` 保存结果。

## 独立 vmap/scalar/scan 对照

外部 `/home/ubuntu/HPX_LOCO_2/htmr-oracle/xla_context_probe.py matrix` 检查29个长度：1,2,3,4,7,8,15,16,31,32,63,64,95,96,97,98,99,100,101,103,104,111,112,127,128,129,255,256,257；各自测试独立 vmap 与仅返回preprocess结果的 scan。

- 100帧 vmap 与 scalar/独立scan：frame_pos 46个不同，frame_rmat 699个不同。
- 独立 scalar 和独立scan 在测试共同前缀相同，但它们的 root 仍不等于真实retarget：相差65个double。
- vmap 100 对真实内核：root相差19个double，均在Z；旋转相差699个。
- vmap长度101、104、112、127、128、129等改变后，同样的前100帧可出现2个root位置差异；97/98/99还会出现旋转尾部差异。
- 因此仅将100帧的最后4帧分支一般化为取模规则也没有依据。独立scan可用来发现上下文变化，但仍不是实际solver编译上下文的金标准。

详细指标、首个差异索引、各算术候选的按轴统计在 `matrix.json`。索引均为零基。

## 无扰动对象内核重放

没有给原retarget添加返回值、callback或debug print；这些做法会改变融合。原始执行器只开启XLA dump，并先确认最终q没有改变。

从dump中直接链接原始 `.o`（未重新编译HLO、未重写LLVM）成外部诊断共享库，再按对象内核ABI提供64字节对齐输入/输出，依次重放原始norm、quat→matrix、rotation dot、offset dot、hip sum、root/upper位置融合。初始与scan路径分别测试100帧；scan使用原始127帧输入形状和实际逐帧索引。

init和scan的quat→matrix HLO经去除元数据、重编号后完全一致；XLA只输出一份该图的对象内核，重放使用该共享对象。诊断脚本显式断言两份图相同。此脚本绑定此次冻结的内核符号，不是生产实现，也不是通用XLA加载器。

root最后的floor减法在host单独执行；已额外核查实际scan的FrameTask消费内核，机器码保留 `target - drop`、`robot_position - target` 两次独立 `vsubsd`，然后乘gain。真实scan并没有必须对外物化的frame_pos buffer，后续验证仍应以整个QP消费者为准。

| 相对于真实对象内核 | 旋转不同值 | root不同值 |
|---|---:|---:|
| 三列顺序FMA累加 | 0 | — |
| 三列unfused |1082|—|
| 前两列unfused、末列FMA |699|—|
| root全FMA leg×hips+offset，Z再减dz |—|0|
| root全unfused |—|65（X25/Y19/Z21）|

初始化、scan两套对象重放输出完全一致。旋转数组 SHA-256 `405e5d9e5fb77094ee7df5e3d199e9b88b38c837a474f9f15a76ccda90e8ebde`；root数组 `e68ffb7f9047d15348643a13bde9b7966aa6683d486ddd9e3b7d3663b3ab5897`。

尤其不能仅凭LLVM文本的独立 `fmul`/`fadd` 推断最终舍入：真实dot对象反汇编含27条标量FMA指令；位置融合对象的root分支也明确使用FMA。证据：`selected-assembly/`。

更精确的root运算顺序为：hip_sum先求和，`half_leg=leg*0.5`，再 `fma(half_leg,hip_sum,offset_dot)`，最后减drop。本fixture的正常有限值下与 `fma(leg,hip_center,offset_dot)` 等价；尚未证明极小次正规数、溢出或不同hip个数时的普遍等价。offset dot本身也采用顺序FMA；此次配置offset仅Z非零。

## 可复现环境与证据

- EMR reference commit：`67ad41c3997b810b0a6b779155f7d9dd57928074`。
- JAX/jaxlib 0.9.1；frax 0.2.0；elastiqp 0.2.1；NumPy 2.5.5；SciPy 1.18.1。
- Linux 6.8.0-151-generic，glibc2.39，Intel Xeon w5-3435X，x86_64，CPU backend，float64。
- 基础XLA选项 `--xla_cpu_multi_thread_eigen=false intra_op_parallelism_threads=1`。OPENBLAS_NUM_THREADS未设置，没有为了消除提示而改算术环境。
- `EMR_ASSETS_DIR=/home/ubuntu/HPX_LOCO_2/htmr-oracle-assets`；专用外部cache；`EMR_JAX_CACHE=0`。
- dump选项须放在非 `--` 的 `intra_op_parallelism_threads=1` token之前：`--xla_dump_to=... --xla_dump_hlo_as_text --xla_dump_hlo_module_re=jit_batched`；最初放其后未产生dump，因此以最终实际产生的3816份产物及q验证为准。
- 外部脚本：`/home/ubuntu/HPX_LOCO_2/htmr-oracle/xla_context_probe.py`、`/home/ubuntu/HPX_LOCO_2/htmr-oracle/xla_object_replay.py`。
- 证据根：`/home/ubuntu/HPX_LOCO_2/htmr-oracle/xla-context-20261204`。
- `object-replay.json`、`actual-object-initial.npz`、`actual-object-scan.npz`、`native-vs-actual-object.json` 是主要数值证据。
- 本次检查的native executable SHA-256：`1379892f77a1a31f6354f707c9b75c13067d409c7161a6705cdf1c8955865ffa`；targets.cpp SHA-256：`00f488a38a5790b460ac572bb5de315b3b895bc9997b087fc0c12ef475804565`。

## 真实阻塞与后续边界

1. 当前native旋转特例对真实上下文仍有699个差异，需要主线修复并重新跑真实pipeline；root无须为这份vmap oracle增加尾部特例。
2. 本次证明的是默认G1/SOMA、单CPU单clip、固定准备帧的这些bucket/长度；未涵盖其他模型配置、clip并行设备数、CPU架构或JAX版本。
3. 未在此次诊断宣称完整QP/全轨迹native一致。目标一致只消除一个输入差异源，QP求解器、初始化收敛及之后的累计轨迹仍需独立逐值验证。
4. 不推荐通过关闭FMA或改XLA优化选项“制造一致”：这会改变原始oracle。若未来采用跨平台规范算术，应作为单独明确版本的行为契约，不能静默替换历史逐位目标。
