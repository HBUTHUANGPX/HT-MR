# UMR CPU/GPU 批量执行设计

状态：设计阶段；未实现新增线程池、GPU 完整链路或 MPS 测试。用户授权自行选择技术路线并审查。沿用已接受缓存优化，默认 Clarabel 不变。此前未提交的 Warp CPU 补测文件保留。

## 目标与不变量

交付 CPU 常驻多进程、真正进程内线程池、单卡单进程 GPU 数据批量及 GPU 多进程 MPS 对照的可执行实现、优化记录和匹配评测。主验收仍为语义、过程、结果一致：目标、硬约束/SOC、FP64、容差、正反向流程、逐轨迹顺序 warm start、初帧/后续迭代次数、积分、方向选择、滤波、失败行为不变。不把未来依赖帧并行，不采用轨迹级 ADMM、Newton IK 或降精度替代。GPU 不保证能达到逐位一致；失败必须保留隔离研究结果，禁止默认化或静默 CPU 回退后声称 GPU 成功。

## 当前事实与技术选择

- native/src/batch.cpp 的 jthread 消费者调度 ChildProcess；已有常驻 cpu-worker，但不是线程内求解池。
- solve_trajectory 的状态按轨迹持有。线程实现必须隔离 mjData、Solver、scratch、接触锚点、碰撞可变缓存与输出；初版 model/template 也独占，确认只读后再共享。
- 当前 GPU 原型只计算法向 Jacobian，同姿态复制批次，存在非零逐位差异，不能作为完整多轨迹实现。
- 4060 当前驱动 580.178.04，显存 8188 MiB；MPS control 可执行文件存在，nvcc 不在 PATH。MPS 能否实际服务该卡/驱动仍需测试，不能由文件存在推断支持；不套用最新 MPS v3 命令。
- 首选原生 C++ 主程序 + CUDA C++ kernel；构建时优先复用已有 Warp/NVRTC 工具生成 CUBIN，运行时 CUDA Driver API 加载，无 Python。直接 nvcc 构建作为工具链核实后的可选路径。Warp APIC 仅在实际版本支持所需动态形状且有收益时实验，不作为必要依赖。Rust 继续承载原 Clarabel，通过窄 C ABI 连接。

## 三条实现线

### CPU 两种调度

同一 BatchJob/独立求解核心，提供 process 与 thread executor。多进程使用持久 exec worker，不在 CUDA 初始化后 fork。线程池直接调用原生求解入口，禁止复用依赖 chdir、环境修改、全局信号/日志重定向的 CLI 封装。BLAS 线程数进程启动前设为 1；线程运行时不修改全局 BLAS 配置。使用有界任务队列、按任务 ID 返回结果、各任务唯一输出、临时文件成功后原子发布。失败/取消策略复用现有批处理合同，用事件日志验证，不擅自变更。

### GPU 单进程数据批量

每卡一进程，轨迹状态彼此独立。把已就绪的各轨迹当前帧按 robot/template/维度/精度/约束结构分桶；不修改有效约束顺序。初版固定桶/活动 mask，结束轨迹退出；优化阶段再加入动态补位。显式维护 trajectory_id/frame_id/direction/iteration，避免混入未完成前帧。不同轨迹长度和求解迭代次数用独立状态/mask处理，不统一迭代次数。

两级交付：GPU-Hybrid 是 CPU FK/Clarabel + GPU 原生算子批量的完整混合工作流；GPU-Resident 是在同一接口下扩大 GPU 驻留范围，依次覆盖 Jacobian 后处理、QP 组装、KKT 分解/回代/精化，最终尝试设备侧相同内点法状态机。GPU-Resident 不用新求解算法冒充迁移；每个子阶段必须通过记录的 P/q/A/b/cones 和 solver-state 差分。GPU-Hybrid 必须真实计入逐帧传输与 CPU QP，不能止于算子 microbenchmark。

先普通 kernels+streams建立正确性，再预分配/pinned memory/事件流水，再融合相邻算子与 CUDA Graph。GPU 设备驻留需包含迭代停止和错误状态的处理。持久 kernel 仅在资源/驻留可证明安全时尝试，优先每轨迹/问题独立 block；禁止任意跨 block 自旋屏障。用资源查询和超时测试防止过量 block 导致等待死锁。GPU 分解仅跨独立问题并行，问题内依赖/求和顺序需明确保留，若无法复现 BLAS舍入不得放宽验收。

### MPS 对照

比较相同 GPU 计算实现的单进程多 stream、多个客户端无 MPS、多个客户端有 MPS。每个客户端内部也可批量，保持总任务集合/总batch容量/CPU核预算一致。MPS 改善的是多上下文并发，不会把多个任务自动合并为批量矩阵运算。先做2客户端小试，核验 server/client连接和实际GPU kernel，再扩展2/4/8客户端。不改变整卡compute mode，不停止已有服务；独立 pipe/log目录，只有本任务拥有的服务才能清理。不支持则记录精确原因，保留无MPS结果。

## 论文借鉴边界

CUDAMPC采用时间域ADMM与GPU融合执行；本项目借鉴设备驻留、算子融合、CUDA Graph及局部同步思想，不移植ADMM/时间域拆分，不引用论文加速倍数作为UMR目标。其共享内存方案需按实际KKT尺寸与4060资源重新判断。

来源：https://arxiv.org/pdf/2608.03051
MPS：https://docs.nvidia.com/deploy/pdf/CUDA_Multi_Process_Service_Overview.pdf
Warp：https://github.com/NVIDIA/warp/blob/main/warp/examples/cpp/README.md

## 统一评测合同

冻结当前原生单worker为性能基线，同时保留原Python golden作正确性基准。固定代码/编译参数/库/模型/config/输入hash。先盘点真实输入，选至少8条不同完整轨迹（若不足则先生成/准备；复制数据只作独立标记的压力测试），覆盖长短、接触切换、不同活动约束。G1主测，PiPlus完整5771帧和对象/局部区域做回归，分别报告，不能跨机器人合并倍数。

先单轨迹单worker延迟，再固定8轨迹强扩展 CPU process/thread workers=1/2/4/8；GPU batch=1/2/4/8，数据充足再扩16/32；MPS client=1/2/4/8且保持全局任务一致。仅对入围配置跑32轨迹吞吐。各CPU配置保持相同核集合，记录P/E核与SMT，不强行等同worker与物理核。进程内BLAS=1作为主口径；内部多线程单独实验。

每活跃worker/形状桶完整预热；冷启动/初始化/编译另外计。至少5轮交替/轮换顺序，所有正式测速串行占用测试机；采样诊断与无诊断正式速度分开。报告原始试次、中位数、离散程度、配对比值；小差距不下稳定收益结论。源准备缓存固定，OS页缓存策略一致，披露warm cache，不擅自drop系统cache。

三个边界：A算子(含/不含传输分别列)；B纯重映射(输入已就绪至所有结果/滤波完成，GPU必须同步，含排队/必要传输/CPU求解，不含保存)；C完整导出(读入/准备/求解/保存，排除渲染)。C默认到文件关闭/原子发布，不声称物理持久化；fsync另测。初始化只在冷测计入。批次墙钟不能用各worker耗时求和替代。报告frames/s、trajectories/s、完成延迟P50/P95、RSS/PSS峰值、VRAM、CPU/GPU利用率、传输字节与同步数。32轨迹不足时不伪称多样本集。

正确性从算子→3964 QP corpus→单轨迹→混合多轨迹并发。普通数组字段/dtype/shape/字节严格一致，对象字段按值；保留signed zero检查。中间状态在诊断构建比较，正式构建关闭诊断后再验完整输出。阈值误差、残差、接触/限位等仅用于诊断，不能代替逐位门槛。记录实际CPU/GPU工作比例及回退次数。只允许通过正确性且复测有端到端收益的候选进入默认路径；其余可运行实验单独保留。

## 独立审查修订（已采纳）

1. 在接CUDA前抽取TrajectoryState/FrameIterationState，包含qpos、anchors、previous/previous2、direction、frame、iteration、局部区域状态；显式prepare_iteration→batch_compute→solve_qp→commit_iteration。纯CPU状态机先与未拆分路径逐步trace/输出严格相同。同步solve_frame保留为兼容包装，不更改外部失败行为。
2. GPU分四个可独立验收阶段：A原生加载+真实多轨迹混合；B QP组装驻留；C捕获KKT回代/精化；D分解+相同内点法移植。每阶段交付代码和数据，数值失败标明首次分歧，不阻断CPU交付，A不称全GPU。
3. 线程安全审计明确包括MuJoCo全局回调、BLAS初始化、日志/profile、Rust FFI静态状态和线程浮点舍入环境。诊断profile若非thread-local必须先隔离；速度构建关闭诊断。一个任务失败不得污染其他任务的错误和输出。
4. MPS作用归因表固定客户端数、各batch和CPU预算，仅切MPS on/off；架构最佳吞吐表才允许分别调优batch/streams/workers。显存包含server和clients；off前验证任务持有的CUDA contexts均已退出。
