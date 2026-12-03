# CPU/GPU Batch Execution Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** 实现并评测 CPU 进程/线程池、GPU 单进程数据批量与 MPS 对照，严格保留 UMR 原过程和结果。
**Architecture:** 统一任务清单与独立轨迹上下文；CPU 双调度器；GPU 原生执行逐阶段迁移，MPS作为部署对照。先原始正确性，后内存/调度/融合优化，最终完整轨迹评测。
**Tech Stack:** C++20、现有Rust/Clarabel、MuJoCo、OpenBLAS、CUDA Driver API/CUDA C++、可选Warp构建期生成、离线Python评测。
**Spec:** ../specs/2026-12-03-cpu-gpu-batch-design.md

## Implementation checkpoint (2026-12-03, final matrix completed)

| 阶段 | 已实现与已验证 | 尚未完成或不在当前交付中的部分 |
| --- | --- | --- |
| T1 输入与基线 | 8动作38,793帧、32动作193,271帧；逐动作原Python oracle、内容/依赖hash冻结 | 实现提交11f246a，评测证据随报告归档 |
| T2 CPU执行 | 原生process/thread双执行器；1/2/4/8筛选；入围五轮；单GPU父进程源线程；取消与异常回归 | 源线程的致命故障隔离不同于子进程，已明确披露 |
| T3 CUDA算子 | 原生Driver+AOT CUBIN；匹配固定BLAS乘加次序；真实CUDA逐位门控 | 不外推任意BLAS/硬件的位一致性 |
| T4 GPU链路 | 完整G1 8/32动作、PiPlus5,771帧；v3因子缓存、v4融合精化、v5协作线程；完整3,964QP gate | QP Gram组装、完整设备驻留IPM、CUDA Graph未实现；v5/scalar/blocking最后full8均超时，未验收、不采用；对象回归仅13帧 |
| T5 部署对照 | 多stream1/2/4；MPS2/4/8开关筛选及2客户端五轮确认，真实客户端接入/正常清理 | 真实失败/父进程中断清理已通过；不外推致命GPU故障恢复 |
| T6 评测 | cached主表4配置×5轮；C_raw4配置×5轮；32动作单轮；独立资源采样及本地数据审查 | 候选失败记录已保留，最终18CTest及MPS清理通过；实现提交11f246a |

核心结果：cached B中位数 process1/process8/thread8/GPU8 为128.949/30.768/29.267/42.455秒；完整C_raw为173.063/107.096/115.162/115.757秒。两套口径独立，所有正式输出与源batch审计通过；完整报告见 `docs/parallel_execution_benchmark.md`。

T4暂停/恢复采用每轨迹独立宿主线程同步等待，保留原调用栈与全部求解状态；没有新增原设计中的coroutine frame_state文件。GPU混合完整链路不等于所有优化阶段在GPU驻留。未实现的研究子项不能记作完成，也没有用它们宣称生产提速。

原始复选项保留在下方，其中不少项把代码、多个门控和提交捆绑在一起；当前具体交付与限制以上表和证据为准，不以一次成功运行代替整项验收。

## Global Constraints

- 默认Clarabel、FP64、目标/SOC/容差/迭代/积分/方向选择/滤波不变；无时间域ADMM。
- 每轨迹顺序warm start；并行仅跨独立轨迹或数学上独立的算子。
- 生产运行无Python；离线golden/编译期生成可使用Python。
- 未通过逐位一致的GPU候选只能作为隔离实验，不能默认启用、静默回退后计作GPU。
- 全量测速独占任务资源，初始化与预热分开；不得创建main PR。

## Review Focus

- 不同长度/结构/首帧迭代导致状态错配：T3/T4验证独立ID和mask。
- 全局CLI状态/缓存跨线程污染：T2审计与并发差分、sanitizer。
- GPU异步返回提前结束计时或残留失败：T4/T6用完成事件和失败注入。
- MPS实际上未连接/不支持、泄漏服务：T5核验客户端并生命周期清理。
- 输出碰撞/失败半文件/取消/输入缓存污染：T1/T2/T6唯一ID和原子发布回归。

## 原始细分验收清单（历史设计）

以下保留原始设计条目，实际完成、替代实现及未实现研究项以顶部验收表为准，不将整组历史复选框冒充当前已完成项。

### T1 冻结基线与真实工作负载
Files: create scripts/benchmarks/native_workflow/measure_parallel_backends.py; create docs/native_full_evidence/parallel_execution_20261203/manifest.json.
Interfaces: manifest.jobs={id, robot, input_paths, config, slots, frames, golden, sha256}; report={backend,workers,batch_size,initialization,raw_trials,parity,hardware,hashes}.
- [ ] 盘点真实完整轨迹、建立至少8条不同输入和逐任务原Python golden；重名/不同内容/复制样本检测失败用例。
- [ ] 记录baseline二进制和库hash，4060驱动/CUDA/Warp/MPS能力；验证CUDA Driver AOT最小程序无需Python运行。
- [ ] 用单worker完整任务验证计时三边界、输出集合和所有字段；保存测试命令与结果，commit。

### T2 真正CPU双执行器
Files: modify native/src/batch.cpp, native/src/retarget.cpp; create native/include/umr/batch_executor.hpp, native/src/batch_executor.cpp, native/tests/batch_executor.cpp; modify native/CMakeLists.txt.
Interfaces: BatchJob{id,argv,output}; BatchJobResult{id,exit_code,output}; enum BatchExecutorKind{Process,Thread}; run_batch_jobs(jobs,kind,workers,on_result). 内部抽取RetargetContext，线程不直接调用有全局副作用CLI。
- [ ] 先为乱序完成、不同模型、异常、取消、同名输出拒绝写回归，确认未实现失败。
- [ ] 审计C++/Rust、第三方库全局状态，点名MuJoCo回调、BLAS初始化、profile reset/read、日志、Rust FFI静态状态和线程舍入环境；初始化锁只覆盖必要初始化；每worker独立模型/data/solver/cache。若库不能重入则隔离或明确阻塞，不能全局锁住整个求解后称并行。
- [ ] 复用持久进程路径，实现线程直接求解路径；有界队列和输出原子发布，保留现有失败合同。
- [ ] process/thread各1/2/4/8并发逐任务严格对比golden；小例ASan/TSan(可用时)及现有CTest；commit。

### T3 原生GPU算子与严格数值关卡
Files: create native/include/umr/gpu_batch.hpp, native/cuda/normal_jacobian.cu, native/src/gpu_batch.cpp, native/tests/gpu_operator.cpp; modify native/CMakeLists.txt.
Interfaces: GpuBatchContext owns stream/device buffers; submit_normal_jacobian(batch,completion_event); shape含problem offsets与nv，不共享可变输出。
- [ ] 捕获多条真实轨迹的不同姿态/约束，覆盖零值、signedzero、极值、尾部非满batch，固定现有BLAS oracle。
- [ ] C++ Driver加载CUBIN；固定设备架构/编译参数hash。先普通原生kernel，记录每个差异元素；禁止fastmath/默认FMA改变累加顺序。
- [ ] 检查BLAS实际求和/乘加与舍入顺序，制作匹配实现并重测；不宣称关闭FMA必然匹配。无法一致时记录原因，GPU仍可完成隔离全流程诊断但不得发布为等价版本。
- [ ] 构建不含Python运行依赖的二进制并重复执行，冷热计时分离；commit。

### T4 GPU完整混合链路及扩大驻留范围
Files: modify native/src/trajectory.cpp, native/src/frame.cpp; create native/src/gpu_trajectory_batch.cpp, native/tests/gpu_trajectory_batch.cpp; extend native/cuda/ with qp_assembly.cu, kkt_solve.cu as independent substeps.
Interfaces: TrajectoryLane{id,direction,frame,iteration,status}; BatchCoordinator advances only ready lanes; GPU backend configurable in isolated CLI, default CPU.
- [ ] 新增native/include/umr/frame_state.hpp、native/src/frame_state.cpp，定义TrajectoryState/FrameIterationState及prepare_iteration、batch_compute、solve_qp、commit_iteration边界，完整保存anchors/previous/previous2/qpos/局部区域状态。先以纯CPU后端对未拆分solve_frame逐步trace和全轨迹严格验证，随后才接CUDA。
- [ ] 先测试不同长度、约束尺寸/类型、初帧迭代、失败/退出lane和空batch，验证每轨迹事件序列与串行一致。
- [ ] GPU-Hybrid：接通CPU FK + GPU Jacobian/组装 + CPU Clarabel +原积分滤波，跑完整轨迹和不同输入批量；显式记录所有传输、同步和CPU阶段。
- [ ] 依次优化预分配/pinned staging、流间重叠、分桶/活动mask、动态补位；每项单独A/B与差分，不更改约束顺序。
- [ ] GPU-Resident子任务：捕获同一个KKT矩阵/排列/RHS/精化中间状态；先移植同序残差及回代，再分解；最后同内点法状态机设备驻留。每个子任务须3964 QP corpus逐位通过并保存状态/次数/残差对照，否则保留诊断实现且禁止晋级默认。
- [ ] 融合与CUDA Graph独立开关；GPU驻留大kernel检查共享内存/寄存器/占用，测试进度和取消；不得采用危险跨block自旋屏障。
- [ ] 完整G1/PiPlus及对象/局部区域回归；若后者尚未GPU支持明确报unsupported，用CPU回归但不得记成GPU通过；每个可独立验收子步骤commit。

### T5 MPS与并发部署对照
Files: create scripts/benchmarks/native_workflow/run_mps_matrix.py; extend measure_parallel_backends.py.
- [ ] 只使用实际580驱动支持命令，记录MPS不可用/连接失败测试；核验既有服务与活动任务。
- [ ] 创建本任务独占pipe/log目录，启动并验证2客户端测试；失败不伪装无MPS测试，不修改整卡模式。
- [ ] 先固定客户端数/每客户端batch/CPU预算仅切MPS on-off，生成作用归因表；再做架构独立调优吞吐表。显存统计含server和clients，off前核验本任务CUDA contexts退出。
- [ ] 同GPU实现测试单进程多stream、2/4/8客户端无MPS和有MPS。固定总任务、总batch容量、CPU核预算；分别记录每客户端batch。
- [ ] 验证成功/失败/中断后的客户端和本任务服务清理；commit。

### T6 公平性能评测与最终审查
Files: extend measure_parallel_backends.py; create docs/parallel_execution_benchmark.md and raw evidence directory.
- [ ] 固定8真实完整轨迹，CPU process/thread=1/2/4/8，GPU batch=1/2/4/8；入围后扩32轨迹。每worker/桶预热，至少5轮交替顺序，测量期间不并发其他实验。
- [ ] 主比较纯重映射批次墙钟+端到端导出；单独给初始化、算子驻留/传输、IO、延迟分位数和吞吐量。不以worker时间和代替墙钟。
- [ ] 峰值内存/显存/utilization由单独诊断轮采样，运行无诊断复测；失败率/实际GPU比例/回退单列。P/E核、SMT、OS缓存状态公开。
- [ ] 逐轨迹严格golden，3964 QP、60kinematics/64framecases和现有CTest保持；未过严格一致的性能只列实验区，不能并入生产加速表。
- [ ] 审查线程安全、GPU工作真实性、原始样本与表格算术、部署不依赖Python，给出采用/拒绝理由；通过后提交分支，不开PR。

## 自审记录

已纠正：把调度线程误认为求解线程；把复制输入当真实轨迹；把kernel性能当全链路；把MPS当自动数据批量；照搬论文ADMM；假定GPU逐位一致可保证；忽略nvcc/MPS版本和GPU异步计时。
所有要求映射到T1–T6；GPU-Resident明确为高风险研究子阶段，最终结果可为未达严格一致/无收益，不能以这些风险为由只交算子而称完整GPU线路已完成。

## 独立审查结果与修订

审查任务batch_design_review认为总体方向符合要求，提出4项缺口，均已纳入：可暂停CPU迭代状态机先验收；GPU四阶段分立；全局线程状态明确审计；MPS作用归因与最佳架构两表分开。自审再次确认阶段失败不得冒充实现完成，也不得因GPU风险取消CPU交付。这段为实施前审查结论；当前实施状态见上方 checkpoint，不能再以此句作为未执行判断。
