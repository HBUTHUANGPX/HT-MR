# CPU/GPU 批量执行评测

本文记录原先的共享阶段流水线。用户后续指定的“静态分配、每个 worker 独立完整 pipeline”已单独实现，见 [独立 pipeline 实现与验证](independent_pipeline_execution.md)；两种架构的结果不可混为同一组对照。

状态：缓存输入、完整生产导出和MPS五轮对照均已完成；32动作规模测试和独立资源诊断也已完成；GPU求解器候选的最后整轨迹门控已按预算结束，三候选超时未验收；最终清理与回归检查已通过。不同阶段结果分别列出，未完成项不计作交付。

实现提交：[11f246a](https://github.com/HighTorque-Locomotion/HT_UMR/commit/11f246a)。实现与评测证据分开提交，便于审查代码；未创建main合并请求。

## 不变的算法边界

每条轨迹仍顺序执行原始 warm start、Gauss–Newton/QP、方向选择、积分和 LQR。目标、约束、SOC、FP64、容差与停止规则不变。并行发生在独立轨迹之间。GPU 路径通过 C++ CUDA Driver API 加载离线 CUBIN；生产运行不启动 Python。原始 Python 只用于离线 oracle 和评测。

CPU 进程执行器和线程执行器都实际执行重映射。线程拥有独立模型、求解器、缓存、浮点环境与日志。GPU 混合执行器让每条轨迹在法向 Jacobian 请求处等待，共享协调器将不同轨迹的就绪请求合批；每条轨迹的帧序和迭代序不变。

GPU 混合链路已完整运行源动作到结果，但不等于全部计算驻留 GPU：FK、QP 组装、Clarabel 和积分仍在 CPU。隔离的 QDLDL GPU 实验另行记录，不混入主表。

## 已知不一样的地方

| 项目 | 保持的部分 | 执行上的差异与边界 |
| --- | --- | --- |
| 线程池 | 每轨迹独立状态、原帧序与求解运算 | 线程共享进程；致命原生崩溃或GPU上下文故障影响整个父进程，不能保留子进程级故障隔离 |
| 取消 | 停止新任务领取、清理缓存与未完成任务 | 线程消费者在计算边界协作取消；进程消费者保留原来的完成当前请求行为，可能留下一个已成功输出 |
| GPU normal | 当前固定BLAS版本的乘加顺序及FP64位模式 | 仅替换法向Jacobian算子；不证明任意BLAS版本或硬件都逐位等价 |
| 源线程 | 每动作原源计算顺序与显式batch120 | 共用CUDA分配器/上下文；自动探测或OOM缩批可能受并发影响，因此评测严格审计实际batch，默认源进程模式仍保留 |

这些运行边界不是输出数值漂移，但也不能用“结果相同”掩盖。正式一致性结论限定于实际通过的输入、配置、库版本和硬件。

## 数据和计时

RTX 4060、i9-12900K，固定 8 个 P 核的单个硬件线程：`0,2,4,6,8,10,12,14`。BLAS 单线程。8 条不同完整 LAFAN1 动作，共 38,793 帧；不是复制同一动作制造批量。系统页缓存不清空，计时前的输入校验也会读取文件；本评测未主动锁定CPU/GPU频率，也未在正式轮内采样温度或频率，不能据此推断热状态不变。五轮样本范围保留以显示波动。

| 动作 | 帧数 |
| --- | ---: |
| dance1_subject2 | 3,945 |
| push1_subject2 | 3,066 |
| fallAndGetUp3_subject1 | 3,066 |
| multipleActions1_subject4 | 4,587 |
| ground1_subject1 | 4,742 |
| walk4_subject1 | 4,918 |
| run1_subject2 | 7,135 |
| jumps1_subject2 | 7,334 |

对 B/C_cached，进程就绪、完整预热和正式计时分开。B 是计算阶段的批次墙钟，不是 worker 时间求和；每个波次全部任务完成计算后停止 B，再允许保存。C_cached 包含准备好的源特征读取和导出，不包含源人体特征生成。C_raw 使用真实生产批处理入口，从同一 SMPL-X 动作文件到最终导出；BVH 转 SMPL-X 的固定数据集准备不包含在内。C_raw 每轮新启生产进程，因此包含本轮初始化、源处理、审计写入、保存和清理；它的预热仅预热系统与文件缓存，不能称为持久进程热态。资源采样另开诊断轮，不干扰正式计时。

多 worker 的 B / 总帧数是批量吞吐对应的摊销每帧时间，不是单条轨迹每帧等待时间。单 worker 数字用于看串行延迟；多 worker 另报每任务完成延迟分位数，避免把吞吐提升描述为同一轨迹帧间依赖消失。

B/C_cached 驱动使用固定波次和计算前后 barrier 来隔离计时，因此其延迟是该评测调度下的完成延迟。生产 C_raw 使用实际有界队列和动态领取任务，不能用前者延迟代替生产调度延迟。

“CPU/GPU 配置”指重映射阶段的执行后端。C_raw 中的 SMPL-X 源人体计算保留原始配置的 CUDA 设备设置，所有配置采用同一源处理方式；因此 CPU 重映射配置的完整导出也可能使用 GPU 做源人体计算。更改源设备后重新生成不同源数组，不能混入这组严格一致对照。

先筛选 process/thread/GPU 各 1/2/4/8 共 12 个配置，每个配置均跑全部完整动作。入围配置做 5 轮交替顺序复测。输出必须逐轨迹满足全部 12 字段、形状、类型和数值位模式一致；含 signed zero，不修改路径元数据来通过检查。二进制、动态库、CUBIN、输入和配置前后 hash 不变才接受性能数据。

## 单轮初筛（已完成）

| 配置 | B 秒 | C_cached 秒 |
| --- | ---: | ---: |
| CPU process 1 | 128.801 | 140.727 |
| CPU process 8 | 30.707 | 32.483 |
| CPU thread 8 | 30.993 | 33.502 |
| GPU normal 8 | 41.781 | 44.112 |

12 个配置全部严格一致。GPU 8 路实际提交 77,810 个轨迹请求，合并为 47,435 个批次，该协调器生命周期内（含预热）峰值为每批 8 个请求，尚未记录本轮独立峰值；这不是 77,810 次 kernel launch。上述数字只用于选择复测配置，不据此宣称稳定速度提升。

## 已完成的五轮主对照

| 配置 | B 中位数（秒） | B 最小–最大（秒） | C_cached 中位数（秒） | B 配对加速比中位数 |
| --- | ---: | ---: | ---: | ---: |
| process 1 | 128.949 | 128.787–129.253 | 140.878 | 1.00× |
| process 8 | 30.768 | 30.665–31.145 | 32.532 | 4.19× |
| thread 8 | 29.267 | 29.180–29.391 | 31.691 | 4.41× |
| GPU normal 8 | 42.455 | 41.859–43.467 | 44.754 | 3.04× |

按 38,793 帧计算，以上 B 中位数对应：

| 配置 | 批量摊销毫秒/帧 | 批量吞吐帧/秒 |
| --- | ---: | ---: |
| process 1 | 3.3240 | 300.8 |
| process 8 | 0.7931 | 1260.8 |
| thread 8 | 0.7544 | 1325.5 |
| GPU normal 8 | 1.0944 | 913.7 |

多 worker 行仅表示整批吞吐，不能解释为单条轨迹的帧延迟。

这组硬件和工作负载下，优先采用 CPU 线程池。与同为8 worker的进程池相比，线程池的 B 中位数减少约4.9%；4.41×是相对单 worker 原生基线，不是相对旧 Python 的提速。GPU normal 的 3.04× 是相对单进程的并发吞吐提升；与同为 8 worker 的 CPU 线程池相比，纯重映射耗时反而增加约 45%，不能归为 GPU 算子的加速收益，因此保持显式实验选项。

每个配置 5 次、每次全部 8 条轨迹逐位匹配原 Python，已核对原始报告的 20 个全配置记录和运行依赖 hash。GPU 第五轮曾在存活检查时执行一次 `nvidia-smi`，该轮保留并标记为可能受干扰，已无采样重跑该配置作为替代；不是按耗时挑选样本。CPU 三项不受这次 GPU 查询影响。替代GPU样本仍配原第五轮CPU基线，两者并非紧邻测量；这一配对间隔已在JSON中标明。

汇总证据：[formal_confirm_5.json](native_full_evidence/parallel_execution_20261203/formal_confirm_5.json)，保留的原始记录：[formal_confirm_5_original.json](native_full_evidence/parallel_execution_20261203/formal_confirm_5_original.json)。这是 C_cached 对照，不是包含源特征生成的最终 C_raw 结果。

进程启动与预热也单独保留（五轮中位数）：

| 配置 | 启动至 ready 累加秒数 | 预热墙钟秒数 |
| --- | ---: | ---: |
| process 1 | 0.143 | 14.781 |
| process 8 | 1.138 | 29.873 |
| thread 8 | 0.157 | 32.470 |
| GPU normal 8 | 0.144 | 45.111 |

这里的 ready 只表示驱动就绪，不代表模型和 GPU 初始化完成；后者发生在预热内。进程按顺序启动，因此列出其 ready 时长之和。预热覆盖每个活跃 worker：单 worker 预热第一条完整动作，8 worker 预热全部8条，工作量不同，不能把预热时长用作后端速度比较。这些原生内核提前编译，正式计时内没有 Python/JIT 编译。

8 条轨迹长度不同，且不能拆开帧间依赖。因此 8 worker 的理想加速并非必然为 8×：若假设各帧成本相同，38,793 / 7,334 约为 5.29×。实际第一轮串行最长轨迹纯计算为 23.97 秒、总计 129.11 秒。以上仅说明尾部负载不均的边界，不把剩余差距直接归因于调度、内存或 GPU；这些因果仍需专门测量。

## 一致性调查与修复

旧源特征缓存曾在法向 transport 之前把旋转矩阵转成 FP32，而原始完整源路径在 transport 后才最终转换；地面处理顺序也不同。同一旧缓存下 CPU/GPU 彼此相同，却都偏离原始完整源结果。新 reference source cache 捕获原路径最终源数组和 resolved normal targets，并验证输入/绑定/参数 provenance。旧格式行为保留，新严格模式显式选择。

严格缓存校验实际读取的 SMPL-X 模型和 overlay 文件。普通 SOMA 包含 bind rig、实际采用的 wrap 网格和分段文件的 SHA-256。SOMA MHR identity 来源暂不支持严格缓存，因为当前进程内 rig layer 复用路径不足以证明其内存模型与文件版本一致。MHR identity 可继续使用原有运行模式。捕获设备仅记录来源，CPU 可以重放 CUDA 捕获的缓存。

最新 schema 2 已重新构建，通过 18 项 CTest、源动作/模型/复合物体/SOMA 同路径内容变化拒绝，以及实际生产入口 CPU process/thread/GPU 三后端回归。最新二进制的 8 条完整 G1 动作在 CPU thread8 和 GPU 1/2/4 stream 下全部严格一致；PiPlus 完整 5,771 帧在 schema2 CPU thread1 与双 GPU stream 下也全字段一致。对象交互验证目前只有 13 帧，不能称完整对象动作验证。证据在 [schema2_validation](native_full_evidence/parallel_execution_20261203/schema2_validation/)。

## 多 stream 与 MPS 的独立对照

以下使用最新冻结目录 `final_artifacts_audit.y7dnepn0`，与前述旧冻结五轮主表分开统计，不混用不同产物的样本。

最新冻结驱动的8动作单轮筛选：CPU thread8 为29.200秒；GPU 1/2/4 stream 分别为42.893、41.825、42.951秒，全部严格一致。2 stream相对1 stream约减少2.5%，未达到预设5%复测门槛，保留1 stream。该筛选期间重叠过一次很短的离线CPU单元检查，因此仅作探索性选择，不作为干净的正式速度证据；已有五轮主表不受影响。证据：[multistream_screen/report.json](native_full_evidence/parallel_execution_20261203/final_matrix/multistream_screen/report.json)。

MPS初筛固定同一GPU实现、每客户端batch1、总CPU核预算及完整8动作，只切换MPS。2/4/8客户端的单轮off/on纯计算比为1.022、1.021、1.004；所有MPS-on客户端均通过服务端列表确认实际接入，退出后客户端为空且私有服务已清理。按预先规则选择相对收益最大的2客户端做五轮复测；单轮约2%的差异尚不能证明稳定收益。证据：[mps_screen/report.json](native_full_evidence/parallel_execution_20261203/final_matrix/mps_screen/report.json)。

MPS的2客户端五轮确认已完成：关闭/开启时B中位数分别为85.969/84.610秒；纯计算off/on配对比中位数 **1.0155×**，范围1.0144–1.0178；C_cached配对比中位数1.0142×。五轮方向一致，但只有约1.5%的收益，不能解决当前GPU normal相对CPU线程池的整体劣势。每轮on/off交替顺序，10次完整8动作均通过，MPS私有服务均正常清理。证据：[mps_confirm/report.json](native_full_evidence/parallel_execution_20261203/final_matrix/mps_confirm/report.json)。

## 完整生产导出的源并发选择

在CPU thread8消费者固定时，2/4个父进程源线程的单轮完整导出分别为122.228、117.499秒，均含本轮初始化和导出。两者每个动作都通过实际CUDA设备、源batch120、正常尾块、零OOM/探测/缓存缩批审计，全部12输出字段逐位一致，依赖与输入hash不变。按预设单轮筛选规则，后续四种消费者统一使用4个源线程。这里的 process1 表示1个重映射消费者加4个源线程，不是整条生产工作流只有一个线程；约3.9%的筛选差异只用于选择，不能声称已有五轮证明的源并发收益。证据：[2源线程](native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_2/report.json)、[4源线程](native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_4/report.json)。

## 完整生产导出五轮结果

所有配置统一4个父进程源线程、原始CUDA源计算batch120和8条完整动作（38,793帧）。保留生产默认任务准入规则：process1最多5个在途任务，三种8消费者配置最多12个（本次实际总任务只有8个）。因此相对process1的C_raw倍数是完整流水线配置的提升，包含队列容量变化，不能单独归因于QP并行；三种8消费者之间准入上限相同。每轮重新启动生产进程，C_raw包含本轮初始化、源预处理、求解、保存、审计和清理。没有渲染。

| 重映射消费者 | C_raw中位秒数 | 最小–最大秒数 | 批量摊销毫秒/帧 | 配对加速比中位数 |
| --- | ---: | ---: | ---: | ---: |
| process_1 | 173.063 | 171.811–174.832 | 4.4612 | 1.000× |
| process_8 | 107.096 | 106.312–110.691 | 2.7607 | 1.615× |
| thread_8 | 115.162 | 114.073–116.640 | 2.9686 | 1.502× |
| gpu_8 | 115.757 | 109.621–116.832 | 2.9840 | 1.507× |

20次正式整批运行、每次8动作均满足12输出字段严格一致；每个动作还通过实际batch120、零OOM/探测/缓存缩批审计，运行前后输入与依赖hash不变。预热4次另行记录，不并入这20个样本。证据：[raw_confirm/report.json](native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/report.json)。

**使用已有源特征时选CPU线程池；从源动作开始完整导出时，本组实验选8进程消费者。** 后者C_raw中位数比8线程少约7.0%，相对1消费者的配对加速比约1.62×。GPU完整导出没有超过最佳CPU进程配置。源计算、缓存和消费者在流水线中重叠，不能用C_raw减B直接声称某一阶段耗时，也不能仅由这个排序推断是哪一个锁、分配器或存储环节导致差异。

## 32动作规模验证（单轮）

32条不同完整动作，共193,271帧；两种配置均8消费者。全部32动作的12字段严格一致，输入及依赖hash未变。这是扩规模的一轮验证，不是五轮稳定速度结论。

| 后端 | B秒 | C_cached秒 | 批量帧/秒 | 摊销毫秒/帧 |
| --- | ---: | ---: | ---: | ---: |
| cpu_thread_8 | 138.156 | 147.743 | 1398.9 | 0.7148 |
| gpu_stream_1 | 202.103 | 211.834 | 956.3 | 1.0457 |

本轮GPU用时约比CPU线程池增加46.3%，没有看到扩到32动作后反超。证据：[full32_screen/report.json](native_full_evidence/parallel_execution_20261203/final_matrix/full32_screen/report.json)。

## 独立资源诊断

以下另跑8动作完整导出、4源线程，资源采样没有混入正式计时。每0.2秒请求一次采样，读取PSS和GPU查询可能令实际间隔更长；峰值可能被漏采。统计范围是离线评测命令及其子进程，包含评测辅助进程，不是仅内核。PSS按共享页分摊，RSS会重复计算跨进程共享页。

| 配置 | 采样峰值RSS GiB | 采样峰值完整PSS GiB | 采样峰值GPU MiB | 观测CPU秒数下界 |
| --- | ---: | ---: | ---: | ---: |
| process_8 | 19.73 | 18.80 | 1264 | 434.21 |
| thread_8 | 17.33 | 17.19 | 1202 | 477.40 |
| gpu_8 | 18.46 | 18.44 | 1282 | 420.92 |

三轮诊断均正常退出，内部完整轨迹校验也通过。线程池本轮内存占用较低，但生产导出墙钟仍以无采样五轮为准。I/O保留每个PID的`rchar/wchar/read_bytes/write_bytes`原始记录，没有相加成“总I/O”：Linux可能把已等待子进程的I/O并入父进程，直接求和会重复计算；评测辅助进程还会读取oracle和资产校验，不能冒充纯生产读写量。证据：[process8](native_full_evidence/parallel_execution_20261203/final_matrix/resources_process_8.json)、[thread8](native_full_evidence/parallel_execution_20261203/final_matrix/resources_thread_8.json)、[GPU8](native_full_evidence/parallel_execution_20261203/final_matrix/resources_gpu_8.json)，计量规则见[资源说明](parallel_resources_notes.md)。

## GPU QP实验的验收与采用决定

| 候选 | 已通过证据 | 完整8动作状态 | 采用决定 |
| --- | --- | --- | --- |
| v3因子缓存 | 真实3,964 QP shadow/live逐位一致 | 未独立完成整轨迹性能对照 | 隔离实验 |
| 原v4融合回代/精化 | 3,964 QP、单动作及8动作全字段一致 | 完成；2768.167秒为并发正确性诊断，不能作正式倍数 | 不默认启用 |
| v5协作线程 | 真实3,964 QP及中间状态一致 | 600秒计算预算内未完成，外层615秒终止 | 未验收，不采用 |
| v4每QP独立block | 真实混合算子/5 QP一致 | 同上，超时 | 未验收，不采用 |
| v5阻塞事件等待 | 真实混合算子/5 QP一致 | 同上，超时 | 未验收，不采用 |

超时不是完成耗时，也不能证明完整轨迹输出一致；现有证据不区分所有可能的超时原因。这些失败记录保留，三个候选没有进入默认生产后端。GPU normal整条混合链路已通过完整8/32动作，但Clarabel、QP组装和FK仍在CPU。完整设备驻留IPM、GPU Gram组装和CUDA Graph尚未实现，不能说整个QP已经迁到GPU。

原始证据与实现细节见[GPU QP实验](gpu_qdldl_experiment.md)、[尾部门控](native_full_evidence/parallel_execution_20261203/gpu_tail/progress.json)。CPU执行、GPU normal、MPS及生产导出的采用依据来自上方已完成的正式评测，不用请求数减少或局部算子结果替代端到端收益。

相关实现说明：[CPU执行器](cpu_executor_implementation_notes.md)、[源线程](source_thread_execution_notes.md)、[GPU算子](gpu_native_implementation_notes.md)。最终18项CTest全部通过。真实MPS故障注入退出17、父进程SIGTERM退出143均通过清理门控，每项先确认两客户端真实CUDA工作与12字段一致；服务、进程及私有管道均清理。中断测试发生在已预热且仍接入服务的客户端上，不代表GPU kernel中途终止或致命设备故障恢复。证据：[最终CTest](native_full_evidence/parallel_execution_20261203/ctest_final.log)、[MPS异常清理](native_full_evidence/parallel_execution_20261203/mps_cleanup_gate/report.json)。

## 生产使用方式

下例对应本次完整导出更快的配置：8个CPU进程消费者、4个父进程源线程、源batch120和严格完整源缓存。机器人与动作等其余设置继续使用原文件：

```json
{
  "batch": {
    "cpu_executor": "process",
    "source_executor": "thread",
    "workers": 8,
    "retarget_cpu_threads": 1,
    "retarget_gpus": "0",
    "reference_source_cache": true
  },
  "retarget": {
    "decoupled_source_preprocess": true,
    "source_feature_cache_format": "npy",
    "source_feature_workers_per_gpu": 4,
    "smplx_batch_size": 120,
    "smplx_batch_size_max": 120
  }
}
```

这是叠加到现有配置的片段，保留实际 `motion_folder` 等输入设置。将 `cpu_executor` 改成 `thread` 即使用线程消费者；GPU normal也要求线程消费者。源线程模式需启用CUDA batch构建；若使用原默认源子进程模式，设 `source_executor="process"`，该完整导出配置不属于上表的五轮测试。启动前令 `OPENBLAS_NUM_THREADS`、`OMP_NUM_THREADS`、`MKL_NUM_THREADS`、`BLIS_NUM_THREADS`、`VECLIB_MAXIMUM_THREADS` 均为 `1`。原生命令仍为 `umr-native batch --root ... --config ... --batch-config ... --output-root ...`。

GPU 法向实验需要编译时启用 `UMR_ENABLE_GPU_BATCH=ON`，将 `batch.cpu_executor` 设为 `thread`，并在 `batch` 加入 `normal_jacobian_backend="gpu"`、`normal_jacobian_cubin="/absolute/path/normal_jacobian.cubin"`、`normal_jacobian_device=0`、`gpu_batch_size=8`、`gpu_batch_wait_us=100` 和 `gpu_streams=1`。设备编号是父进程可见 CUDA 空间中的逻辑序号。线程数仍由 `workers` 控制，GPU stream 数是另一个参数。实际 GPU 工作以 summary 中的请求/批次/每 stream 计数为准。

若要让源人体 CUDA 预处理也留在同一个父进程，可额外设置 `batch.source_executor="thread"`；默认仍是 `process`。此模式保持每条轨迹原有源计算批大小与顺序，不把不同动作的源 tensor 合并。源线程数由 `retarget.source_feature_workers_per_gpu` 控制，消费者数由 `batch.workers` 控制，两者必须分别报告。当前支持单个可见 GPU，并要求严格源缓存和 CUDA batch 构建。源线程与 GPU normal 消费线程共享 CUDA primary context；FK、QP 与外层优化仍在 CPU。

新增 `source_batch_audit` 汇总记录实际源批大小、尾块与 OOM 缩批。正式评测必须与原始 Python 的 batch120 一致，并拒绝隐藏缩批；只看到配置为120并不足以证明过程一致。源线程模式已通过四配置完整8动作的输出对照，实际批大小审计的新二进制已通过六组短轨迹及20次正式完整导出验证，每次均逐任务通过该审计。

严格缓存模式默认重新计算，显式设置 `skip_existing=true` 仍遵循旧输出复用合同，不能把这些跳过任务算作新后端验证。SOMA MHR identity 暂不支持严格缓存，返回明确错误；原入口保持可用。父进程取消会停止线程队列领取并在求解边界检查，但已运行的源预处理子进程需结束当前请求，不能承诺所有阶段立即中断。
