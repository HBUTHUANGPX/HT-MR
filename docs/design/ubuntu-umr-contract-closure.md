# Ubuntu UMR 输出契约与后续 CPU 验收

## 两项差异的契约结论

此前失败不删除。核对原始比较器与原生扩展文档后，两个项目均无需修改运行时代码；
关闭的是“是否违反现有契约”的疑点，不把不同的 JSON/schema 文件声称为逐字节相同。

- Batch：`docs/source_thread_execution_notes.md` 明确写出 **“New summary fields are additive.”**；
  `docs/cpu_executor_implementation_notes.md` 要求 summary 记录 executor；source audit 也被正式评测使用。
  因此不能为让旧 schema 比较器通过而删掉诊断字段。
  新离线比较器只允许 `cpu_executor`、`source_executor`、`source_in_parent_process`、
  `source_batch_audit`、`reference_source_cache` 五个确定扩展，逐项检查类型和值，
  其他所有原始字段仍按旧测试规则比较。未知字段、错误 executor、bool/int 混淆、原字段变化和缺 audit
  五个反例均被拒绝。Legacy/thread 各 1/2/4/8 workers 和 dry-run 共 10 次真实执行通过，
  结果逐字段 exact、复用和缓存清理通过。
- AdaPT：冻结的 `check_adapt_viewer.py` 明确规定 **“binaries, analysis arrays, JSON semantics”**；
  JSON 分支执行 `json.loads(...) == json.loads(...)`。六个 viewer 案例重新通过原比较器，
  缓冲区/脚本/HTML 比较 bytes、分析 NPZ 比较 dtype/shape/bytes，manifest 比较解析值。
  compact 与 pretty JSON 的文件字节差异仍记录，不把原比较器替换成更弱的数值容差。

证据：`docs/evidence/ubuntu-umr-closure/output-contract-decisions.json`，含契约原文、路径与 SHA256。
旧失败继续位于 `docs/evidence/ubuntu-umr-expanded/`。

## 本轮实际新增覆盖

- CPU independent process/thread × 1/2/4/8 workers：32 份原始短轨迹输出（每份 12 字段）exact；
  静态连续均衡分配、恰好一次执行、真实 worker PID/线程归属审计通过。
- Batch 4 个真实失败日志案例；NR 17 个 stage/force/dry-run/失败组合；HiPHI 4 个 stage/失败/dry-run 组合通过。
- Dataset 独立 CLI、模板配置边界、训练参数、Character 参数、复用名称语义、source cache 及训练随机序列/学习率检查通过。
- CPU 训练的 3 个 normalization/scheduler/batch 组合及其动态 surface resampling/dropout 变体通过。
- HSI 缺失/不兼容 slots 必须先于结果复用的 8 项顺序检查通过。
- Joblib 4 协议 × 7 压缩、NPZ member、Unicode/NUL/endian、对象 storage、HSI 结果 patch 等新增套件通过。

完整逐项状态以 `docs/evidence/ubuntu-umr-closure/summary.json` 为准，不将 component、短轨迹和全轨迹混为一类。

## 默认训练最终核验（2026-12-04）

1. Character：冻结 `check_character_pipeline.py --full`，不改脚本；原默认 4096 点、500 epochs，
   全部 78 帧，device=auto 在 CPU Torch 环境解析为 CPU。
2. Base G1：保留原配置 4096 点、500 epochs 和模型维数/损失/学习率/排序等超参，
   只将 device=cuda 改为 CPU、重定位输出、移除 smoke 帧限制；目标为训练后完整 3945 帧。

两个流程都先完整运行原始基线，再在相同输出路径运行原生、逐产物比较和复用检查。
两项作业均已结束（status.json exit_code=0），不再处于运行中。
本次在仓库外重新执行冻结 `check_artifact_tree.py`，两组四项产物均通过：
`dataset.npz`、`result.npz`、`train/checkpoint-final.pt`、`train/correspondence_slots_final.npz`。
NPZ 检查字段顺序、dtype、shape 和数值 bytes（object 字段按值）；checkpoint 递归检查
Tensor bytes、字典/序列和 metadata，不将容器文件 SHA 不同判为数值失败。
两侧 checkpoint 均实读 epoch=500；结果 qpos 实读为 78/3945 帧。
原日志证明训练到 epoch=00500；原报告记录 Character 两端 warm reuse 和 Base native warm reuse 未改产物。
本次未重跑训练或 warm reuse，未覆盖原始 reference。

新证据 `docs/evidence/ubuntu-umr-closure/training-final-revalidation.json` 包含原始完整命令、环境、
脚本校验值核验、重新比较命令、每项产物绝对路径/大小/SHA256、数组 shape/dtype 和日志校验值。
重验命令（在外部工作目录执行，`CASE` 分别为 `character-defaults`、`base-defaults-full-cpu`）：

```bash
/home/ubuntu/HPX_LOCO_2/htmr-deps/oracle-umr/bin/python -B \
  /home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/scripts/benchmarks/native_workflow/check_artifact_tree.py \
  "$CASE/reference" "$CASE/output"
```

这关闭上述两项 CPU 默认训练的产物逐值验收；参考为本次冻结代码运行生成，不是历史 golden，也不证明 CUDA。

## 新增 USD/MHR 报告核对

现有报告的命令、环境、退出码、日志末尾及 SHA256 收录于
`docs/evidence/ubuntu-umr-closure/usd-mhr-final-report-audit.json`，本次未重复运行这些套件。

- USD reader/assets 组件退出 0；NumPy 隔离后的 asset CLI 在 1/2/4 workers、各 3 项资产转换和复用报告 exact。
  此处是资产转换，不是三条完整人体轨迹。
- 真实 GRAIL 241 帧整链路仍未通过：首次参考端要求共享 SMPL-X 的 `smpl_template.source=motion`；
  shared 尝试参考端缺 `correspondence.shared_config`；cold 尝试原生端报 source 下没有 `.npz`/`.bvh`。
  后者是日志直接失败点，不能据此断言已定位底层代码根因。均无可据以关闭全链路的最终比较。
- MHR 首次 model 作业因错误 executable 路径不存在失败；correct-target 后 2 cases exact。
  identity mid 2 cases、body mid 两种 identities/poses 组合（各 10 fields）通过；
  source 1/0、8/0、64/1 作业退出 0。仅按组件/source 覆盖记录，不提升为完整训练/交互验收。

## 依赖与模型分支继续推进

- GRAIL USD：按 `native/deps/build_openusd.sh` 构建 OpenUSD 26.11.0，无 Python；tag 解引用为
  `5b3c21a1f20a77383fd6e7814ce6bde4e6c1895d`，oneTBB 2021.12.0 headers 与本机精确 native library。
  新 profile 将使用独立目录，当前训练使用的 `build-umr-cpu` 二进制不替换。
- SOMA：从官方公开 `nvidia/SOMA-X` 固定 revision
  `75acbe89a5082d2d36f1150bde8fb7d7b8d77f42` 获取文件；按 LFS SHA256 或 Git blob SHA1 校验。
  不使用凭据、不访问 gated BONES-SEED 数据。离线参考为 `py-soma-x==0.3.6`、`warp-lang==1.19.0`。
  这些资产不是历史 enriched `SOMA_neutral.npz`：当前模型没有 `bind_shape/bind_pose_world/t_pose_world/joint_names`，
  原旧 bind-T-pose helper 和原生旧分支均拒绝。不得把公共模型下载成功当作旧 bind 路径通过。
  public-rig / procedural / skinning / regressor / MHR 路径分别验证。

## 全分支矩阵的未关闭边界

### GRAIL 241 帧后续关闭（2026-12-04，独立冷启动重验）

上述旧失败报告保留。后续发现工作区 `native/src/hsi_pipeline.cpp` 已有未提交修复，
独立 `../htmr-deps/build-umr-cpu-usd/native/umr-native` 已包含该修复，本轮未重复编辑或重建。
根因不是 GRAIL 文件缺失：HSI 已识别 `recon/*.pkl` 与对应 USD；旧共享训练分支
调用 `run_pipeline(training, ...)`，由 `describe_pipeline(..., include_retarget=true)`
进入 `motion_info → select_smpl_motion`，错误地要求原始 GRAIL 目录含 `.npz/.bvh`。
旧 `native-stack.log` 保留此调用栈。修复直接调用 correspondence dataset/train helper，
与冻结 reference 的 `ensure_shared_smplx_correspondence` 一致，不解析无关 retarget motion。

新外部目录 `../htmr-regression/cpu-closure-20261204/grail-241-final-validation` 中，
重新运行冻结参考和独立原生的 cold all-stage：真实 slope 全部 **241 帧，qpos=(241,36)**，
明确使用 **256 points / 3 epochs / CPU**。四项 durable 产物
dataset、checkpoint、slots、result 经冻结比较器逐值 exact；预处理 motion 的 17 字段 exact。
runtime JSON 解析值 exact，但格式 bytes 不同；原严格整树比较仍 exit=1，不能称整树字节一致。
warm native 返回 0 并复用轨迹，重验四项数值仍 exact；result 的文件 hash/mtime 组合有变化，
因此不声称所有文件完全未写入（HSI reuse 后仍执行 result patch）。

额外原始/原生 dry-run 配置检查：无效 template.source 两侧均先拒绝；
缺 shared_config 两侧均在 shared preparation 拒绝；有效配置两侧 exit=0。
没有通过放宽无效配置来绕过错误。此处报错阶段/类型一致，不声称错误字符串逐字相同。
完整命令/环境、二进制 SHA256、产物绝对路径/大小/SHA256 和检查结果：
`grail-241-final-execution.json`、`grail-241-final-report.json`、`grail-241-error-order.json`
（均位于 `docs/evidence/ubuntu-umr-closure/`）。

本轮只新增验证证据及文档，保留现有 hsi_pipeline 修复；未修改 EMR/shared CMake，
未重建 main/ubuntu-emr-body/ubuntu-baseline，未 commit/push。
关闭的是此真实 GRAIL CPU 有限整链路数值验收，不是默认训练、CUDA、历史 golden 或 MHR 全链路。

### GRAIL 独立空目录冷跑复核（2026-12-04）

为避免前次 harness 的模型路径误配，在全新 `grail-assets-cold-20261204-153446/`
目录直接使用有效 overlay 指向 `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/smplx`；
启动前断言所有输出路径均位于本次 case 且不存在。两侧使用各自 cold 输出目录和显式
case-local shared config，reference/native 均 exit 0。241 帧 qpos shape 为 `(241,36)`。
冻结 artifact 比较器对 NPZ/PT 数值产物 exact；runtime config JSON 不同字节但解析语义相同。
严格整树检查仍 exit 1，现已分类为额外工作文件/JSON 序列化差异，不以整树失败抹去数值比较，
也不把数值通过写成整树通过。

GRAIL 对象资产的 manifest、metadata JSON 解析值相同；XML 仅标签格式空白有差异。
用 MuJoCo 3.15.0 分别载入两份 XML，nq/nv/body/joint/geom/mesh 数量相同；
body/joint/geom、mesh vertex/face 数组逐值相同。故本例 XML 字节差异没有改变编译模型结构或数值。
模型语义检查和每文件清单见 `grail-241-mjcf-semantic-check.json`；冷跑命令、环境、
输入资产哈希及产物 SHA256 见 `grail-241-independent-cold-run.json` 与
`grail-241-independent-cold-comparison.json`。这些是 CPU、256 点/3 epochs 的有限回归，
不代表默认训练、CUDA 或历史 golden。

CUDA、GPU decoupled source/cache/调度、真正 SMPLH 模型、历史 enriched SOMA bind 资产、
gated BONES-SEED 录制轨迹和 actor identities、真实长时多物体/球拍交互、来源特定 GUI/render，
以及 MHR 全链路和其他 USD 场景，均保留独立待验收状态；上述两项默认 CPU 训练及单条 GRAIL 241 帧已单独关闭。
此前 8 动作 38793 帧、3945/5771 的各 legacy backend、NR 5509 帧结果继续有效，
不重复算作本轮新增全轨迹。

外部工作目录：`/home/ubuntu/HPX_LOCO_2/htmr-regression/cpu-closure-20261204`。
命令、日志、来源和离线 driver 副本存于 `docs/evidence/ubuntu-umr-closure/`。
本轮尚未改动 native 算法或 root CMake，不涉及主线 EMR 文件；CPU 结果不是 CUDA 精确验收。
