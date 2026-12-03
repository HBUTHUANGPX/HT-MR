# G1 并行重映射工作负载

测试机的原始目录只找到一条 LAFAN1 BVH。已有批量样本 `clip_a`、`clip_b`、`clip_c` 的 SHA-256 相同。保留原 3,945 帧舞蹈基线，再从 Ubisoft 发布的完整 LAFAN1 归档取出七条独立录制。下载按 ZIP 数据区间提取，逐条核对解压长度与 CRC32。新增动作使用冻结版原生 LAFAN1 → SMPL-X 转换器处理，并核对 BVH 声明的帧数与转换结果。输入没有裁剪、跳帧或重复填充。[Ubisoft LAFAN1](https://github.com/ubisoft/ubisoft-laforge-animation-dataset)

| 录制 | 动作 | 帧数 |
|---|---|---:|
| dance1_subject2 | 舞蹈 | 3,945 |
| push1_subject2 | 推人 | 3,066 |
| fallAndGetUp3_subject1 | 倒地和起身 | 3,066 |
| multipleActions1_subject4 | 混合动作 | 4,587 |
| ground1_subject1 | 地面动作 | 4,742 |
| walk4_subject1 | 行走 | 4,918 |
| run1_subject2 | 跑步 | 7,135 |
| jumps1_subject2 | 跳跃 | 7,334 |
| **合计** | | **38,793** |

新增七条都用同一冻结版原 Python 脚本生成完整 golden。保留已经与未插桩原版复核过的舞蹈 golden。所有任务使用 G1、同一套 4,096 个对应点、相同的共享 SMPL-X template、双向 warm start、接触和关节约束，以及 LQR 轨迹滤波。Manifest 记录原始 BVH、转换结果、配置、slots、模型、共享绑定、程序与 golden 的哈希。

## 输入快照与严格一致

初次实验使用原生 `prepare-source-cache` 生成的批处理缓存。两条新动作在独立进程并发时都完整导出且通过 11 个字段，`qpos` 与原 Python 不一致。该缓存保存经过 float32 转换的面旋转，并在读取时重新计算法线目标。原 full-source 路径保存已经计算完成的法线目标，两路的地面距离计算也存在不同的归约顺序。

第二轮从冻结的 full-source 路径采集求解前的已解析数组，包含法线目标和地面距离。缓存封装保留所有采集数组的 dtype 与字节，只从既有批处理缓存补充缺失的版本与来源元数据。封装前要求冻结版全轨迹导出逐字段匹配原 Python。单独验收缓存回放的逐位一致性。

普通数组按键集合、dtype、shape 和原始字节比较，对象数组按值比较。每个任务使用能够原样匹配 golden 中 `robot_xml` 字段的结果文件名。比较时保留正负零以及元数据路径。重复任务 ID、重命名 BVH 副本、重新打包后内容相同的运动以及有误的内容哈希均被拒绝。

## 运行方法

测试机工作目录为 `/home/sunteng/HPXLoco_ht/native_full_20261201/parallel_execution_20261203`。实际动作、模型、缓存和结果存放在测试机。仓库记录 manifest 与验证结果。离线准备脚本可以复用原来的舞蹈基线，并为新样本生成冻结版 golden。

```bash
python scripts/benchmarks/native_workflow/measure_parallel_backends.py \
  --manifest MANIFEST --validate-only

python scripts/benchmarks/native_workflow/measure_parallel_backends.py \
  --manifest MANIFEST --binary NATIVE_DRIVER --root FROZEN_REPO \
  --cases CASES_JSON --out RUN_DIR --rounds 5
```

`CASES_JSON` 是配置数组。每个配置可指定 `name`、`backend`、`workers` 及 `executor`。使用原生进程协议时设 `executor: "process"`，GPU 配置传入 `cubin`、`batch_size` 和 `wait_us`。诊断时可指定 `--only` 选择任务，或用 `--rounds 0` 只跑全长正确性验证。样本数不足八条的诊断记录不纳入正式矩阵。

基准按轮轮换配置，一次只保留一个配置的进程池。每轮先用一组完整轨迹覆盖所有活跃 worker，再记录原始试次。进程的纯重映射边界从整组准备就绪后打开求解屏障开始，到最后一个完成滤波时结束，然后再释放导出屏障。线程用原生屏障取得同一边界。进程控制器轮询间隔为 2 ms。纯重映射时间累加各批次波次的墙钟。完整导出计入打开准备好的快照、求解及文件发布，快照的离线生成单独记录。诊断调用运行期间存在其它准备工作，因此只采用它们的正确性结果。

冻结版源码不需要修改即可生成中间快照。对每条任务运行以下命令，`OUT` 使用对应 golden 中 `robot_xml` 导出的 basename。完整输出及审计数组生成后，用第二条命令封装。

```bash
UMR_SOURCE_FEATURE_AUDIT=WORK/full_source_audit/CLIP.npz \
  FROZEN_UMR_NATIVE retarget --root FROZEN_REPO \
  --config CONFIG --slots SLOTS --out WORK/full_source_results/CLIP/OUT

python scripts/benchmarks/native_workflow/prepare_full_reference_cache.py \
  --work WORK --manifest INITIAL_MANIFEST --out-manifest EXACT_CACHE_MANIFEST
```

## 已验证的正确性

- 冻结原生 full-source 完整执行的 8 条结果逐条匹配原 Python，覆盖 38,793 帧与每条 12 个字段。
- 双进程回放通过舞蹈和倒地起身两条完整动作，两个进程均经过准备、求解完成和导出释放屏障。
- CUDA 法线 Jacobian 后端成功回放 8 条混合输入，逐字段全部一致。4 个 worker 和最多 4 个请求的 GPU 批次共产生 77,810 个 GPU 请求，合并为 53,520 批，处理 32,368,960 个 slot。该轮用于正确性验证。

## 正式 CPU、CUDA 和 MPS 配置

在独占测试机且相关构建完成后执行。CPU 与 CUDA 法线算子矩阵固定相同的 CPU affinity、输入缓存、输出和库。先用一轮完整工作负载筛查 12 个配置。每类选择纯重映射墙钟最短的合格配置。若完整导出墙钟的优胜配置不同，也保留该配置，与原生单进程基线一起进入 5 轮复测。复测按轮轮换配置顺序。CPU 进程和线程分别取 1、2、4、8 worker，CUDA 法线算子分别取 1、2、4、8 worker，并设置相同的最大 GPU 批容量。比较表按轮将通过逐位门槛的配置与 `process_1` 配对。

```bash
taskset -c "$CPU_SET" python scripts/benchmarks/native_workflow/measure_parallel_backends.py \
  --manifest "$EXACT_MANIFEST" --binary "$FROZEN_DRIVER" --root "$FROZEN_REPO" \
  --cases docs/native_full_evidence/parallel_execution_20261203/cpu_normal_gpu_cases.json \
  --cubin "$FROZEN_CUBIN" --out "$CPU_GPU_SCREEN" --rounds 1 --timeout 600 \
  --baseline process_1 --stop-on-failure

python scripts/benchmarks/native_workflow/select_parallel_confirmation.py \
  --screen "$CPU_GPU_SCREEN/report.json" --out-cases "$CONFIRM_CASES" --decision "$SELECTION"

taskset -c "$CPU_SET" python scripts/benchmarks/native_workflow/measure_parallel_backends.py \
  --manifest "$EXACT_MANIFEST" --binary "$FROZEN_DRIVER" --root "$FROZEN_REPO" \
  --cases "$CONFIRM_CASES" --cubin "$FROZEN_CUBIN" --out "$CPU_GPU_CONFIRM" \
  --rounds 5 --timeout 600 --baseline process_1 --stop-on-failure
```

MPS 对照固定同一 GPU UUID、CPU affinity、轨迹顺序和独立客户端数。每客户端最大 GPU 批容量固定为 1，批等待为 0。对照在同一轮用同一配置分别运行 MPS off 和 on，下一轮反向排列。两组使用私有本地 MPS pipe，只有 on 组启动守护进程。每组启用正式计时前检查全部预热进程的 PID。MPS on 必须出现在私有服务的客户端清单中，off 必须出现在直接 CUDA 客户端清单中。客户端全部退出后检查服务器状态，并确认守护进程和服务进程均退出。计时期间不轮询客户端和设备利用率，硬件采样使用额外诊断轮。[NVIDIA MPS 命令与设备 UUID](https://docs.nvidia.com/deploy/mps/latest/appendix-tools-and-interface-reference.html)

```bash
taskset -c "$CPU_SET" python scripts/benchmarks/native_workflow/run_mps_matrix.py \
  --manifest "$EXACT_MANIFEST" --binary "$FROZEN_DRIVER" --root "$FROZEN_REPO" \
  --cubin "$FROZEN_CUBIN" --out "$MPS_RUN" --gpu-uuid "$GPU_UUID" \
  --clients 2 4 8 --rounds 1 --timeout 600
```

MPS 筛查后，按通过严格一致门槛的完整导出配对比选一个客户端数，使用同一命令替换为单个 `--clients` 和 `--rounds 5`。探索轮的单次结果只用于决定复测对象。CPU/CUDA 筛查预计约 15–25 分钟，5 轮复测预计约 35–55 分钟。该估算依据此前单条轨迹与 4 并发诊断，实际时长取决于并发速度和 GPU 负载。

## 原生批处理完整导出

对输入动作到最终结果的生产计时使用 `C_raw`。原生批处理在每次调用中读取原始 SMPL-X 动作、构建对应的 source cache、求解、发布结果并退出。基准快照回放的 `C_cached` 从已经准备好的缓存开始。两个时间分别统计。

批处理输出名会在动作名后追加机器人名称。准备脚本让冻结原 Python 用这些输出名重跑完整动作，得到可以直接逐字段对比的 `robot_xml` 元数据。脚本同时确认两组 golden 的其他字段与生成的模型 XML 内容一致。生产结果的验证使用新生成的原 Python golden，验证时不改写字段。

```bash
python scripts/benchmarks/native_workflow/prepare_production_parallel_workload.py \
  --manifest "$EXACT_MANIFEST" --work "$PRODUCTION_WORK" --workers 2

taskset -c "$CPU_SET" python scripts/benchmarks/native_workflow/measure_production_parallel.py \
  --work "$PRODUCTION_WORK" --native "$FROZEN_NATIVE_CLI" --root "$FROZEN_REPO" \
  --cases "$CONFIRM_CASES" --cubin "$FROZEN_CUBIN" --out "$PRODUCTION_RUN" \
  --rounds 5 --baseline process_1
```

## 32 条扩展工作负载

扩展候选包含 24 条未经裁剪的独立 BVH。官方归档的 29 个动作 take 中，原 8 条已经覆盖 8 个。新增清单优先覆盖余下的 21 个 take，再从其中不同的 take 或既有 take 选择 3 名不同受试者的独立输入。每个文件的上游 CRC32 和大小已核对。新增文件的 BVH 头合计 154,478 帧，扩展后共 193,271 帧。完整运动用 SHA-256 与动作数组指纹排重。文件清单与此阶段的准备工具可复用；32 条实测需在 8 条正式阶段之后完成。

```bash
python scripts/benchmarks/native_workflow/fetch_lafan_parallel_clips.py \
  --manifest docs/native_full_evidence/parallel_execution_20261203/lafan_extension_24.json \
  --out "$EXTENSION_WORK"

python scripts/benchmarks/native_workflow/prepare_parallel_workload.py \
  --work "$EXTENSION_WORK" --root "$FROZEN_REPO" --python "$ORIGINAL_PYTHON" \
  --converter "$FROZEN_UMR_NATIVE" --conversion-model "$CONVERSION_MODEL" \
  --config "$ORIGINAL_CONFIG" --slots "$ORIGINAL_SLOTS" \
  --clip-list "$EXTENSION_WORK/downloaded_clips.json" --base-manifest "$EXACT_MANIFEST" \
  --source-caches "$EXTENSION_WORK/full_source_caches" --full-snapshots --workers 2
```

每条任务都生成原 Python golden，再验证冻结原生的完整运行与其严格一致。已解析数组原样封装到 NPY 后，删除本次准备的临时审计与普通缓存，保留两者的哈希及生成记录。随后使用 `combined_manifest.json` 对入围配置做一轮规模验证。该轮的单次吞吐用于验证 32 条调度规模。
