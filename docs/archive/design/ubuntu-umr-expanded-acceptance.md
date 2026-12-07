# Ubuntu UMR 扩展验收（2026-12-04）

本轮完成原八动作 CPU 全轨迹、cpp/cpp_core 后端，以及可用原始输入和冷流水线的扩展验证。
**不是整体 UMR 完成声明，也不是历史 CUDA 精确复现。** 使用已通过 19 CTests 的完整 root CPU build，
本轮未修改核心算法、容差或 native 源码；此前两段 native 后端结果未重复作为新增结果计数。

## 八动作：原 BVH → SMPL-X → G1 完整轨迹

| 输入 | 帧数 | 转换字段 | 完整结果字段 |
|---|---:|---|---|
| dance1_subject2 | 3945 | 5 exact | 12 exact |
| push1_subject2 | 3066 | 5 exact | 12 exact |
| fallAndGetUp3_subject1 | 3066 | 5 exact | 12 exact |
| multipleActions1_subject4 | 4587 | 5 exact | 12 exact |
| ground1_subject1 | 4742 | 5 exact | 12 exact |
| walk4_subject1 | 4918 | 5 exact | 12 exact |
| run1_subject2 | 7135 | 5 exact | 12 exact |
| jumps1_subject2 | 7334 | 5 exact | 12 exact |
| **合计** | **38793** | **8/8** | **8/8** |

原始 8 段 BVH 从公开 LAFAN1 归档按固定 ETag/归档 SHA256 下载；成员 CRC 验证后，
逐文件 SHA256 与 `docs/native_full_evidence/parallel_execution_20261203/manifest.json` 一致。
外部资产位于 `/home/ubuntu/HPX_LOCO_2/htmr-regression/cpu-expanded-20261204/lafan8/raw`。
转换器固定 `d465aa7202ddc94f2cd557b682854437573e0dca`，GMR 固定
`81ce42e72d6bb952d81dc8877ec208a8d63b10b3`。原 UMR oracle 来自冻结完整源码
`449a344689f32e5339ecd7dee1b9f6b9d73db4ca`，没有把 native 输出当原始基线。

LAFAN 转换专用环境使用本机 GMR 的未改动 SMPL-X fork（默认 16 betas），源码哈希已保存。
它与标准包都报告 `0.1.28`，不能仅凭版本号认为源码相同。标准包默认 10 betas 导致原转换器
26-vs-20 einsum 失败的日志保留；另外隔离了非必要 JAX/NumPy ABI 导入冲突。
UMR 原始重映射仍使用显式 10 betas 的标准包，未跟随转换器更换模型语义。
转换 NPZ 文件哈希不是历史转换 NPZ 哈希；当前原始/原生转换的五字段逐值一致。
raw dance 与此前 bundled dance 的来源差异已保留，未冒称同一输入。

全轨迹比较检查字段顺序、dtype、shape、数值 bytes，object 字段检查值。
参考与原生均固定 `OPENBLAS_CORETYPE=Haswell`、单线程及
`NPY_DISABLE_CPU_FEATURES=AVX512F`；该设置保留前轮已诊断的 NumPy portable 排序语义。
结果均使用相同已验证 G1 槽位和共享绑定，包含完整双向求解与轨迹滤波。

## cpp/cpp_core 后端

冻结原始 C++ 加速和 Rust core 在 `/home/ubuntu/HPX_LOCO_2/htmr-deps/legacy-oracle` 独立构建。
G1 3945 帧、PiPlus 5771 帧分别在 cpp、cpp_core 下通过 12 字段 exact，共 4 项全轨迹结果。
原 native 后端两段验收继续引用 `../evidence/ubuntu-umr-full-cpu/summary.json`，不重复计数。

## 其他输入与流水线

| 范围 | 本轮实际覆盖与结果 |
|---|---|
| NR 原始 FBX/BVH | 仓库真实 FBX 全字段、7 种通道序 FK/skinning、集合选择 exact；完整 5509 帧 12 字段 exact |
| NR 冷启动 | 128 点、3 epochs、13 帧，通用 pipeline 与 nr-pipeline 专用 wrapper 的 dataset/checkpoints/slots/result exact；wrapper 复用通过 |
| Character | 原始 PKL/YAML、78 帧 surface；256 点、2 epochs 冷流水线和缓存复用 exact；10 项 retarget 模式（切片为 35 帧，其余 78 帧）exact；异常关节分支双方拒绝 |
| SMPL-X 模型输入 | 真实 neutral 模型 NPZ、派生 PKL、overlay 各 6 项 CPU FK 用例 exact；不代替 SMPL/SMPLH 模型验收 |
| SMPL 模型/模板 | 本机真实 SMPL neutral 模型的 4 个 FK 用例 exact；SMPL/SMPL-X 8 个模板数据集用例（每项 31 字段）exact；派生 PKL 只序列化原 NPZ 字典，来源/哈希另记 |
| 模板标签 dispatch | `smpl`/`smplh` 两项 13 帧、12 字段 exact；原代码实际使用 SMPL-X，不冒充 SMPLH 模型 FK |
| Local regions | 4096 槽位 re-prepare，13 数组及 audit exact，6 类坏 mapping 的错误类别及 CLI 错误顺序 8 项通过；输入明确为已验证 constrained slots，未冒充缺失的原始训练 slots |
| Motion | dtype 42、集合 23、metadata 52；字段别名/平铺 NPY/缩放 off-local-world 7 项 exact |
| HSI | 无物体和合成物体各 37 帧、18 字段 exact；复用通过；config 5 项 exact |
| 物体项 | contact/soft penetration/hard constraint 三分支，各 37 帧、12 字段 exact；物体为合成 box |
| HiPHI batch | 2 workers，37/23 帧，两序列共享合成物体：结果 exact、对象准备去重和复用通过；不是大场景完整历史轨迹 |
| AdaPT | 同步预处理 10 项（含双方拒绝的 offset）、reuse/dry-run；256 点、3 epochs、13 帧冷流水线及 25 件产物通过原始比较器，包括 racket viewer；球拍轨迹为合成数据 |
| Base pipeline | 256 点、3 epochs、12 帧冷 build/train/retarget 的 6 件产物 exact，warm reuse 不改文件 |
| CLI | arguments、32 help 调用、22 backend 参数顺序组合通过；帮助选项覆盖不等于全部运行语义 |
| 原始解析附加 | pickle 12 项、LAFAN 六 Euler 序/缺尾帧/坏输入、GRAIL object motion 4 项通过 |

NR 与 AdaPT 强制重建/训练/求解另以 strace 跟踪：只执行原生 ELF，未发现 Python/Node 执行、
`.py/.pyc` 或 libpython 打开。NR 产物重新比较 exact。AdaPT 数值/模型/缓冲区重新比较 exact，
JSON 仍按原 AdaPT 比较器检查解析值（文件字节差异见下）。原始参考的 Python 仅在外部验证环境运行。

## 真实差异与未关闭项

1. **Batch summary schema 不完全兼容。** direct 2/4 workers、dry-run 的冻结严格比较均失败：
   原生比原始多出 `cpu_executor`、`source_executor`、`source_in_parent_process`、
   `source_batch_audit`、`reference_source_cache` 五个诊断字段。
   6 段结果（12/7 以及 12/7/9/5 帧）各 12 字段 exact；原始已有 summary 字段在原测试排除时间项后 exact，
   native warm reuse 不改 NPZ。保留原严格失败，不删除诊断字段，也不将 batch 整体标为 exact。
2. **AdaPT viewer manifest 文件字节不同。** 原始 pretty JSON 与原生 compact JSON 的解析值一致。
   原 AdaPT 比较器通过；另加的通用逐文件 byte 比较器会失败，日志保留，未改为“文件 byteexact”。
3. CUDA 精确复现、GPU batch/cache/调度和显卡环境限制仍沿用依赖报告；CPU Torch 2.15.0+cpu 不关闭这些项。
4. 原历史冻结 golden NPZ 仍缺少；现有结果来自可重跑冻结原始实现，历史 metadata 不是二进制 golden。
5. SOMA/BONES-SEED/MHR、SMPL/SMPLH 的完整 UMR 输入轨迹本轮未覆盖（上表 FK/模板数据集不等同于全轨迹），不借用主线 EMR 数值结果冒充。
6. 冷流水线为缩小训练用例；4096 点/500 epochs 全默认训练、真实多物体/球拍全轨迹尚未建立本轮证据。
7. 原始 22 入口的逐选项组合、交互 GLFW/Viser/EGL 和来源特定 viewer 仍未全部执行。
   `entrypoint-coverage.json` 是证据归属表，每项 `full_entrypoint_acceptance=false`。
8. 没有性能结论：多项测试并发，elapsed_seconds 仅是操作日志。

原 family FK 脚本在标准 SMPL-X 的默认 batch=1 模型上输入 batch=3，隐式手张量形状冲突，原始基线先失败。
该失败保留；单独 SMPL FK 和显式 batch 的 SMPL-X 用例均通过，未修改原始模型实现。

初始缺包/配置错误也留档：原始 Character 未安装 tqdm 导致 fallback 不能接收 total；安装 4.67.1 后通过。
HSI 缺 obj2mjcf；按原 requirements 安装 0.0.25、CoACD 1.0.5 后通过。
NR fixture 模板名与测试脚本固定 `nr_fbx` 不一致；只改测试配置后通过。

## 路径、命令与证据

- 完整构建：`/home/ubuntu/HPX_LOCO_2/htmr-deps/build-umr-cpu`；二进制 `native/umr-native`。
- ATEN_ROOT：`/home/ubuntu/HPX_LOCO_2/htmr-oracle-env/lib/python3.12/site-packages/torch`。
- 验证 Python：`/home/ubuntu/HPX_LOCO_2/htmr-deps/oracle-umr/bin/python`；LAFAN 转换隔离环境为 `oracle-lafan`。
- 大型结果与完整原始日志：`/home/ubuntu/HPX_LOCO_2/htmr-regression/cpu-expanded-20261204`。
- 仓库证据：`docs/evidence/ubuntu-umr-expanded/summary.json`、`artifact-manifest.json`（320 个产物的绝对路径/大小/SHA256）、
  `all-cpu-harness-adaptations.json`（CPU/路径适配逐行 diff）、`entrypoint-coverage.json`、`remaining-acceptance.json`。
- 所有外部 driver 留存为 evidence/offline-drivers/*.py.txt，未向仓库添加运行时 Python。

以下原始 harness 会要求全新输出目录；已生成目录不能直接覆盖重跑。新运行可复制 driver 并把 `w` 改为新目录，
保留固定的 reference/config/assets 路径。各实际执行命令和环境在 `jobs/*/provenance.json`，八动作记录在各子目录。

```bash
cd /home/ubuntu/HPX_LOCO_2
htmr-deps/oracle-umr/bin/python -B htmr-deps/reference-checks/run_lafan8_cpu.py convert
htmr-deps/oracle-umr/bin/python -B htmr-deps/reference-checks/run_lafan8_cpu.py retarget
htmr-deps/oracle-umr/bin/python -B htmr-deps/reference-checks/run_expanded_jobs.py backends
# 分组：inputs raw-components raw-components2 body-inputs branch-contracts
#       nr-retry nr-full nr-wrapper hsi-object-retry hiphi-batch
#       adapt-cold object-terms pipeline-cold batch-cpu
```

仍可直接汇总已有结果并更新证据，不会重跑测试：

```bash
cd /home/ubuntu/HPX_LOCO_2
htmr-deps/oracle-umr/bin/python -B htmr-deps/reference-checks/finish_expanded_evidence.py
htmr-deps/oracle-umr/bin/python -B htmr-deps/reference-checks/collect_expanded_evidence.py
```
