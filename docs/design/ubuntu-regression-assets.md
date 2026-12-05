# Ubuntu UMR 回归资产搜索

搜索日期：2026-12-04。此报告是资产发现与完整性核验，不是 UMR 完整回归通过声明。

## 结论

- SMPL-X neutral NPZ、G1 correspondence slots、PiPlus prepared 标定及 mapping 已找到。中转仓库本地 HEAD 为 `3641b66c8753c193cbc96255aa1a748b55d3ceb9`，本任务没有下载或联网。
- 中转目录 `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets` 的 10 份 payload 全部匹配清单；`/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets` 的副本也独立重新计算了哈希，见表。
- 3945 帧 dance、5771 帧 soccer 输入均已找到，文件哈希与历史证据一致。G1 和 PiPlus 历史机器人 XML 也已匹配。
- **未找到历史 G1 3945 帧、PiPlus soccer 5771 帧完整冻结轨迹二进制；未找到历史失败前缀 poses/steps 二进制。** 当前找到的是配置、标定、映射、parity 元数据和历史日志；不能以这些文本替代逐值轨迹验证。
- PiPlus `history/prefix_validation.json` 明确为 FAILED：3945 输入仅完成 2080 帧，原始求解器报 PrimalInfeasible，不是完整成功输出。
- 本任务仅写此报告；没有修改或复制资产、代码，没有安装软件，没有读取凭据内容，没有访问远程主机。

## 挂载点与搜索范围

先运行 `findmnt -J -o TARGET,SOURCE,FSTYPE,OPTIONS`。根文件系统为 `/dev/nvme0n1p2` ext4。三个数据盘分别为：

| 挂载点 | 设备 | 检查结果 |
|---|---|---|
| /mnt/sda | /dev/sda，ext4 | 目录仅列出 lost+found；该子目录 Permission denied |
| /mnt/sdb | /dev/sdb，ext4 | 同上 |
| /mnt/sdc | /dev/sdc，ext4 | 同上 |
| /run/user/1000/gvfs | fuse.gvfsd-fuse | 当前为空 |
| /run/user/1000/doc | fuse.portal | 仅 by-app，无回归资产命中 |
| /tmp/fuse | fuse | findmnt 中存在，但路径查询及遍历均报 No such file or directory |
| /dev/shm | tmpfs | 已按资产名搜索，无历史轨迹命中 |

已递归按文件名搜索：`/home`、`/mnt`、`/media`、`/srv`、`/opt`、`/tmp`、`/var/tmp`、`/run/user/1000/gvfs`、`/run/user/1000/doc`、`/root`、`/dev/shm`。
另检查根目录后补查 `/sf`、`/sfos`、`/cdrom`、`/.local`；无 UMR 资产命中，`/sf` 是安全软件目录，部分子目录不可访问。
`/data`、`/workspace`、`/workspaces`、`/home/sunteng`、`/eailab-os` 不存在。
系统伪文件系统 /proc、/sys、/dev（除 /dev/shm）、只读 snap 软件映像及系统程序目录不作为数据存储根递归搜索。

使用 rg 获取仓库证据文件；find 不依赖 .gitignore，覆盖隐藏目录。精确资产名搜索没有整体跳过 caches、venv、Conda 或模型目录；仅剪枝 .git、.ssh、.gnupg、.aws、.azure。结果显示阶段过滤一般依赖噪声，不跳过命中的模型资产。
搜索组合包括 SMPLX_NEUTRAL.*、*slots*.npz、*piplus*、prepared、*result*.npz、历史工作目录名、mapping/frozen/golden 线索，并从 docs/native_full_evidence 的 JSON 递归提取历史 /home/sunteng 路径 basename 后定向搜索 110 个名称（附录列出）。

本次共检查 54062 个符号链接的目标路径。数据相关外部链接
`/home/ubuntu/HPX_LOCO_2/HFM/eval/data/HumanoidArena_v3_1`
指向不存在的 `/eailab-os/gpfs/yanghaoran/HumanoidArena_dataset_v3_1`，不是可访问挂载。
SMPLX 软件包缓存链接指向 /home 内已扫描区域。找到并核验的模型/标定文件均为普通文件，realpath 等于所列绝对路径。
不跟随系统程序循环链接；不能将权限拒绝、失效挂载或不存在的远程路径表述为已穷尽其中内容。

## SMPL-X、槽位、PiPlus prepared 核验

历史模型期望值来自
`/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/independent_pipeline_20261203/full8_two_workers/report.json`：
`376021446ddc86e99acacd795182bbef903e61d33b76b9d8b359c2b0865bd992`。
本机原有 GVHMR 和 PBHC 两份 NPZ 均与中转 NPZ 相同；PKL 两份彼此相同，但历史记录只有 NPZ 哈希，未将 PKL 宣称为历史等价模型。

G1 slots 期望 `13e4ed2add366056c71063ca74bc021129408d1a435a93ea9cce0f489a89563e` 来自 timing/g1_environment.txt；
PiPlus constrained slots 期望 `e30096aac39c31b14f87c3a77cb23d4ad1b10e327d2b90131433afb01766e7d8` 来自 timing/piplus_environment.txt。

PiPlus prepared 目录包含 constrained_slots.npz、regions.npz、region_audit.json；history 中的 piplus_mapping.npz 包含 source_joint_names、source_vertices、source_binding_face_ids、source_binding_bary、robot_body_names、robot_qpos、selected 等字段。
通过 ZIP/NPY 头读取字段与形状，没有执行 pickle。
mapping 文件不在 prepared 下且名称为 piplus_mapping.*；不要假定存在 prepared/mapping.*。

`SHA256SUMS` 有自引用错误：清单写自身期望 `352b07f43782b3d3cfe0aa562e7d3b53e7eafe87f056a3c75e9309adcb8e478f`，实际为 `9bbbb173c51b6a47314261e815ae177472c7cac99e476b30bb4e3bd7893a1fe9`。这不影响十份 payload 的匹配结果。本任务没有改写清单。
主代理证据：`/home/ubuntu/HPX_LOCO_2/HT-MR/docs/evidence/ubuntu-20261204/transfer-assets.json`。

## 3945/5771 输入与机器人资产

- 3945 输入：`/home/ubuntu/HPX_LOCO_2/HT-MR/sample_data/lafan1_smplx/dance1_subject2.npz`；trans=(3945,3)，poses=(3945,55,3)。哈希等于历史 clip_a.npz，两个名字指向同样内容。
- 5771 输入：`/home/ubuntu/HPX_LOCO_2/HT-MR/sample_data/omnicontact/soccer/case3_kick_right/20260330000586_1_1775269234/motion_actor.npz`；poses=(5771,165)，trans=(5771,3)。
- G1：`/home/ubuntu/HPX_LOCO_2/GMR/assets/unitree_g1/g1_mocap_29dof.xml`，同目录 meshes 存在。历史匹配依据为 docs/native_full_evidence/parallel_execution_20261203/formal_asset_gpu_gate.json 和 unified_backends/provenance.json。
- PiPlus：`/home/ubuntu/HPX_LOCO_2/HT-MR/assets/piplus_40v_0908/piplus_40v_260908_no_hyperextension.xml`，与 timing/piplus_environment.txt 哈希一致。
- 上述输入、机器人及标定路径已按用户明确要求发送 Boole chat `01a23edc-4663-7771-ac1a-e5903fb3f0a9`，未要求重新提供输入。

## 历史配置、命令、日志与真实缺失项

找到的配置/命令：

- `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/history/config.json` 是 PiPlus dance 旧配置，仍引用 /home/sunteng/...；不是 timing_full_piplus_1/config.json 的同文件副本。
- `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/unified_backends/config.json` 保留 G1 配置，但仍引用旧机器人、模型、输入及 shared_full_config/binding.npz。该 binding.npz 未找到。
- `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/2026-12-02-legacy-backends/legacy_piplus_core_provenance.json` 保留完整 argv：umr-native retarget-accelerated --root ... --backend cpp_core -- --config .../legacy_full_piplus_1/config.json --out .../result.npz --local-region-prepared .../prepared --local-region-audit-dir ...。
- `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/buffer_optimization_20261203/cache/piplus_request.json` 保留 --config、--out、--slots 及 local_region_prepared 参数。
- final_matrix 下的历史 run.log 真实存在，记录旧主机输出路径；副本在 htmr-deps/umr-reference-449a344/docs/native_full_evidence 同级目录。所有候选日志的绝对路径、大小、哈希列于附录。
- `piplus_soccer_protocol.json` 明确 5771 soccer 使用与既有 correspondence 一致的 dance-derived 固定模板；不能直接把 dance 配置 motion.data 换掉就声称复现完成。

未找到的关键文件：

1. 历史 G1 完整冻结输出
   `/home/sunteng/HPXLoco_ht/native_full_20261201/parallel_execution_20261203/raw_production_golden_8/golden/clip_a_unitree_g1.npz`。
   历史**文件** SHA-256：
   `227edb577fddc3dcb8191c70e89c88fe3e694efed606eafd22c996520744c04c`。
   同一 golden_manifest.json 的其他七个 *_unitree_g1.npz 亦无命中。
2. PiPlus 5771 冻结输出
   `/home/sunteng/HPXLoco_ht/native_full_20261201/piplus_soccer/trajectory_oracle_repeat/result.npz`
   和 `/home/sunteng/HPXLoco_ht/native_full_20261201/piplus_soccer/native_result.npz`。
   piplus_soccer_final_parity.json 的 `d0a32ac545f086720928647913729e6afa42486d8487efc22bca16f170a75880`
   是 qpos 字段数组哈希（shape 5771×29，float32），**不是整个 NPZ 的文件哈希**。
3. 3945 PiPlus 失败前缀 native_failure_poses.npy、cpp_failure_poses.npy、cpp_core_failure_poses.npy 及对应逐步轨迹二进制：未发现；中转只有失败元数据。
4. 原 timing_full_g1_2/config.json（历史 SHA-256 `5076cc8b8888da0475bca0721ff8f13a1f549e573dbf988a0dfc3edd94ed5ce2`）、
   timing_full_piplus_1/config.json（`d0dc0b0a5e14f7f0a2f90fb0009981ba96da48896f0ee020fca114e1dcfa2e85`）和 legacy_full_piplus_1/config.json 的原目录未出现。现有配置可作为重建依据，未宣称其文件身份相同。

同名候选已排除：RoboJuDo dance1_subject2.npz 和 whole_body_tracking motion.npz 都是6574帧；
GVHMR dance.npz 是1198帧；GR00T reference.npz 是117/200/217帧；
Kimodo motion.npz 为105–300帧的其他格式。全部见附录哈希，不能替代3945/5771 UMR冻结输出。

缺失结论限定于本次可访问目录、已知名称和历史路径搜索；未解包任意压缩档或扫描所有无关文件内容，不声称证明任意改名/加密/归档文件中绝不存在该数据。搜索期间主代理在添加中转/回归副本，本文另行定点复核了副本。

## 核心候选文件清单

“匹配”指该行明确关联的文件历史值或中转清单值；“无期望值”只记录当前文件指纹。所有数值均为实际文件内容哈希，除前文明确标出的历史 qpos 字段哈希。

| 绝对路径 | bytes | SHA-256 | 对照结果 |
|---|---:|---|---|
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/README.md` | 472 | `4a76625f56c13bef2114f7df81cc9d460a0c84a424134c3474d2924d2ce9f081` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/SHA256SUMS` | 1455 | `9bbbb173c51b6a47314261e815ae177472c7cac99e476b30bb4e3bd7893a1fe9` | 不匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/g1/correspondence_slots_final.npz` | 916061 | `13e4ed2add366056c71063ca74bc021129408d1a435a93ea9cce0f489a89563e` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/history/config.json` | 3602 | `2fa1241620b40186acc542efab6a4a07f415d81a84bf739fb46de2848166f5e0` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/history/feasibility.json` | 519 | `78af477d3b1f8654faff5f9fca6277c6711936fe864f4e8b3297eef6d6417a1a` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/history/piplus_mapping.json` | 4600 | `0d659df958d69c82b88f53ec7d9c9ea5b6901dad0e66376fe62a158433de9663` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/history/piplus_mapping.npz` | 439224 | `4e3d9cd2280d5dd68736872a87053d58561aeb90aaaf5e452bd158a4ca8c2efe` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/history/prefix_validation.json` | 26493 | `42b9f6130220906053a6f2178dffd45840ced8257645462e9f20392546c90157` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/piplus_prepared/constrained_slots.npz` | 184355 | `e30096aac39c31b14f87c3a77cb23d4ad1b10e327d2b90131433afb01766e7d8` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/piplus_prepared/region_audit.json` | 6979 | `f082ea80ebf37f41e8fae3bda2f29dcd24e0eee48af790bb16001ab398a501b4` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/piplus_prepared/regions.npz` | 224834 | `53cc86095954b91231e8ad761d39dab812ae11cf0af6ffafc1c2a6772d4fc809` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-transfer/umr_assets/smplx/SMPLX_NEUTRAL.npz` | 108752058 | `376021446ddc86e99acacd795182bbef903e61d33b76b9d8b359c2b0865bd992` | 匹配 |
| `/home/ubuntu/Code/GVHMR/inputs/checkpoints/body_models/smplx/SMPLX_NEUTRAL.npz` | 108752058 | `376021446ddc86e99acacd795182bbef903e61d33b76b9d8b359c2b0865bd992` | 匹配 |
| `/home/ubuntu/Code/PBHC/smpl_retarget/smpl_model/smplx/SMPLX_NEUTRAL.npz` | 108752058 | `376021446ddc86e99acacd795182bbef903e61d33b76b9d8b359c2b0865bd992` | 匹配 |
| `/home/ubuntu/Code/GMR/assets/body_models/models/smplx/SMPLX_NEUTRAL.pkl` | 544173380 | `381c808965deb4f5e845f8c3eddb0cd69930cc72e5774ce4f34c4ce3cf058361` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/body_models/smplx/SMPLX_NEUTRAL.pkl` | 544173380 | `381c808965deb4f5e845f8c3eddb0cd69930cc72e5774ce4f34c4ce3cf058361` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/sample_data/lafan1_smplx/dance1_subject2.npz` | 2652396 | `5abee53b15bd34723353d67b229fdd736bbea9355eb4d68f0a9647e4dffa35b3` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/sample_data/omnicontact/soccer/case3_kick_right/20260330000586_1_1775269234/motion_actor.npz` | 10006086 | `4562905ad390ef85f83641caa7f2a8c5e40187ddb199cfee1de4da4533b1a8fb` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/assets/piplus_40v_0908/piplus_40v_260908_no_hyperextension.xml` | 22898 | `505c5e469a5cf9190dcfc305b0634d1da82c595cdd29736e0ada393faa6ef0c0` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/unified_backends/config.json` | 6803 | `c77659d29c56efb7178e067dbfc663262d694588cd05a0f0b94373e70c69fccf` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/piplus_soccer_final_parity.json` | 3626 | `f3fa9417ee1287b8f18216d25a07beb5f7d6397063a068eb1389eae3638f43dd` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/piplus_soccer_protocol.json` | 455 | `c709c276b46edf3893461d3374d298b051e7dbfb25994ecde78196a9da0c2716` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/2026-12-02-legacy-backends/legacy_piplus_core_provenance.json` | 971 | `aaf5a240be25b043e63e0f57520608c2cbeab2f35cfadf6c9c454bbe03dd039a` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/buffer_optimization_20261203/cache/piplus_request.json` | 656 | `3469915afcb1b17733cc0cdb27a63e4d649326488fd933f29b34408d116e8722` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/raw_production/golden_manifest.json` | 3295 | `0ecce1e80fca52a22bdc7588819232ae1f9a0c1464a9ea1a1db9415cf0e92d8f` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/timing/g1_environment.txt` | 2713 | `127cf466714c1106776d11be990f858c04d874f2c0b9b2b9ff886ddab3125330` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/timing/piplus_environment.txt` | 839 | `c07373a117dfe259649be7c8556b56002c48fc35be4fa58dbfb252120e21a45c` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/robot_configs/local_regions/piplus_40v_0908.json` | 5445 | `280fa70509ce2901d768c1b60144cb57ed6e3a362c328f64d4740f37ddbb205f` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/robot_configs/local_regions/piplus_40v_0908_settings.json` | 2857 | `3cfee190372d0fbd782182431c82471f20d75b81b26a7d950beb7fb0b4337539` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/humanoid_retarget_defaults.json` | 5099 | `6d25c63520e25c88bfbe472312b9698f97032b1777b37e80d3f55521924173a2` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/Code/GMR/assets/unitree_g1/g1_mocap_29dof.xml` | 27122 | `85a25128d42ad3cc8dd071c089806a2773a59ee0689edcc646aeb0201ae8f4c8` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/GMR/assets/unitree_g1/g1_mocap_29dof.xml` | 27122 | `85a25128d42ad3cc8dd071c089806a2773a59ee0689edcc646aeb0201ae8f4c8` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/README.md` | 472 | `4a76625f56c13bef2114f7df81cc9d460a0c84a424134c3474d2924d2ce9f081` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/SHA256SUMS` | 1455 | `9bbbb173c51b6a47314261e815ae177472c7cac99e476b30bb4e3bd7893a1fe9` | 不匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/g1/correspondence_slots_final.npz` | 916061 | `13e4ed2add366056c71063ca74bc021129408d1a435a93ea9cce0f489a89563e` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/history/config.json` | 3602 | `2fa1241620b40186acc542efab6a4a07f415d81a84bf739fb46de2848166f5e0` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/history/feasibility.json` | 519 | `78af477d3b1f8654faff5f9fca6277c6711936fe864f4e8b3297eef6d6417a1a` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/history/piplus_mapping.json` | 4600 | `0d659df958d69c82b88f53ec7d9c9ea5b6901dad0e66376fe62a158433de9663` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/history/piplus_mapping.npz` | 439224 | `4e3d9cd2280d5dd68736872a87053d58561aeb90aaaf5e452bd158a4ca8c2efe` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/history/prefix_validation.json` | 26493 | `42b9f6130220906053a6f2178dffd45840ced8257645462e9f20392546c90157` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/piplus_prepared/constrained_slots.npz` | 184355 | `e30096aac39c31b14f87c3a77cb23d4ad1b10e327d2b90131433afb01766e7d8` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/piplus_prepared/region_audit.json` | 6979 | `f082ea80ebf37f41e8fae3bda2f29dcd24e0eee48af790bb16001ab398a501b4` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/piplus_prepared/regions.npz` | 224834 | `53cc86095954b91231e8ad761d39dab812ae11cf0af6ffafc1c2a6772d4fc809` | 匹配 |
| `/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/smplx/SMPLX_NEUTRAL.npz` | 108752058 | `376021446ddc86e99acacd795182bbef903e61d33b76b9d8b359c2b0865bd992` | 匹配 |


## 附录：同名候选、历史日志与副本

此表包含定向搜索的其他同名候选；并不意味着它们是 UMR 历史成功轨迹。
NPZ 仅检查 ZIP/NPY 头；日志仅对仓库内 UMR 日志读取少量内容，其他项目日志只计算文件指纹。

| 绝对路径 | bytes | SHA-256 | 对照结果 |
|---|---:|---|---|
| `/home/ubuntu/Code/GVHMR/outputs/demo/dance/dance.npz` | 1602188 | `7747cda4e3d232b828baae00b995e9661e71c51142e597fdd02a09cef3a5aa03` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/Code/RoboJuDo/assets/motions/g1/beyondmimic/dance1_subject2.npz` | 11782402 | `81a005c01b1abc3e3d1b81af1a5fddb3de49efc69c1165f321cc13751145a59f` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/Code/whole_body_tracking/artifacts/dance1_subject1:v0/motion.npz` | 11782402 | `f5e58277d0a0967905319cbb2058cbabafeb68f14f9a3b8b541f3cb3906ea381` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/GR00T-WholeBodyControl/outputs/groot_omg_test_20261007/generated_replay/reference.npz` | 15872 | `28b00d9672e1372d0f0f1e93e3f06e8124ed9972b6fda3b5cba2e664843d526e` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/GR00T-WholeBodyControl/outputs/groot_omg_test_20261007/ground_truth_replay/reference.npz` | 37720 | `654cb424042d79fab75ab1a18132ab5f4566dd553f9e33d6cd2ade7e06786cc5` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/GR00T-WholeBodyControl/outputs/groot_sim2sim_20261005/fresh_stand/reference.npz` | 13627 | `fcbbe021a6b3e869ae1088d66f6a6f48004c8fd864f811d7aaaacb5dbec52be9` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/GR00T-WholeBodyControl/outputs/groot_sim2sim_20261005/fresh_walk/reference.npz` | 13877 | `8a45835538769cc9191d179bb7829c3e0b5766bfb5ff4346d8d148f12b5139bf` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/GR00T-WholeBodyControl/outputs/groot_sim2sim_20261005/fresh_walk_lowered/reference.npz` | 13877 | `8a45835538769cc9191d179bb7829c3e0b5766bfb5ff4346d8d148f12b5139bf` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/GR00T-WholeBodyControl/outputs/groot_sim2sim_20261005/non_rtc_default/reference.npz` | 14708 | `6b3dfec22267e9e61d14b0d8146a04e57814f96d31d9d5cf329137e1767d3eb4` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/GR00T-WholeBodyControl/outputs/groot_sim2sim_20261005/non_rtc_long_hold/reference.npz` | 15028 | `dcf1985b21278230fbbb192b71a906bfbe33a72599754498e5435f425d8636c7` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/GR00T-WholeBodyControl/outputs/groot_sim2sim_20261005/rtc_long_hold/reference.npz` | 14647 | `0bd51ce8c362edfb4a53bbc744b4f57176b16a7cc727a9189286d5ad012f7886` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/GR00T-WholeBodyControl/outputs/groot_sim2sim_20261005/rtc_training_default/reference.npz` | 15180 | `7b3d9ba775f61787f8ec1e1e7fd0f7bac4780dfa33e8987c3866795954f09c0f` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-1-gpu_8/run.log` | 4016 | `e4e4b93e50378c5158452f3662725c108644019811b3f853aac3a87309e0e2e9` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-1-process_1/run.log` | 4084 | `c688a4046b3d4859291675ffc5b9751d63ed6c8f18aa03924090d60ca25c8ba3` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-1-process_8/run.log` | 4084 | `84d196f651148629e15b27e62fd4b9141d60302d1d637562b025fee3dd2e25f0` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-1-thread_8/run.log` | 4067 | `7ad63c91b9ecb89a9257dac2556a8d875afe017c8434b059aeafe79307c344da` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-2-gpu_8/run.log` | 4016 | `9ee3ce0ef4620d97d1b5357c175e558c3c72359f94868476a7daaca1e8b15207` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-2-process_1/run.log` | 4084 | `4e6a787488c78fceb4f46f01cf38ef9bf179b99eb4b4bc65ac96a1f1e0a9be0f` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-2-process_8/run.log` | 4084 | `72a6cc57cbfd923ca0368ee0d67de8facce4ecd8c3e0e22dd6bb0326382168a9` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-2-thread_8/run.log` | 4067 | `44f8e95e7f2a67bef8a4e76b56a9c4dd7521df6097cd7e876ff203d38bc03ace` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-3-gpu_8/run.log` | 4016 | `fe7189fed1c75c0e2cec34d501ee83af98994a0a68f0a5f3e165d139f12e889d` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-3-process_1/run.log` | 4084 | `4a460696106c790aad09a8b30a15ddd3efc3663fffda21760c160bac5d958f04` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-3-process_8/run.log` | 4084 | `20dc782b95b2dca9e115329bc045dd6052b67dc42778c2b3080a97509361704a` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-3-thread_8/run.log` | 4067 | `cff76c6f3052553aadc68b064f154c61e79c3c3d5e08dac20e947ed13a727321` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-4-gpu_8/run.log` | 4016 | `17c0b8a9fd830041e1afecc4208a6e968b0f97c01997cbcf41fcea33d4c7be03` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-4-process_1/run.log` | 4084 | `1014ef1cf9acdfe76c0c2444fec8321dd2731666ee0dd3c40373a9a349a2b968` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-4-process_8/run.log` | 4084 | `7ad3ca44ff8775e8ce52a00522d34b2351af754c7b375afc2995a92b197dd81b` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-4-thread_8/run.log` | 4067 | `b34b6c04ecd5211a55fd1a6f8b11487fdb1cc93b2b5bfe959bd456971a20da91` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-5-gpu_8/run.log` | 4016 | `dc9b72f6f289409bbacde944c33f1656e447fffe5085fb36ecaa4f588ea19834` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-5-process_1/run.log` | 4084 | `ab58fe3bdfff1b4e4b79d8b3392c81b839d2f6d22d7a977fa48c8dff0391cfa2` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-5-process_8/run.log` | 4084 | `df895ebcfcb5e8eae25ae1a32a4678344cbdbacd1764e0ee424eb6c83058615e` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-5-thread_8/run.log` | 4067 | `15d7f8dbe8d11dbb132f932c87931ce6c8e0ac8048d810b76de3d1eff3e43006` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/warmup-gpu_8/run.log` | 3999 | `45a30cd903340cf49dc8ff2a21789fde7efa57e2e895011690092112c4579b10` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/warmup-process_1/run.log` | 4067 | `09d6a1d89524691e6c60475bbfcf42cfd959df255c5328d25a9bf18a0938de43` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/warmup-process_8/run.log` | 4067 | `aa895ee25d72cbac98d1b3fc69d0b214232e93ba6d27e382540c20f655ad92d5` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/warmup-thread_8/run.log` | 4050 | `90ce0c3e4630ee5f0b4ffb0edf31ab0783515d0f0f10d04528cdd3e040534fc8` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_2/round-1-thread_8_source_2/run.log` | 4237 | `92e8c96d33b25e65569a166796454b080a355879c77ec8b0a2ad5f928a66e106` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_2/warmup-thread_8_source_2/run.log` | 4220 | `cdf5b029c8d97cd668f179ae5f9383998a02c7e4fc2887344fe15b161a3468e9` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_4/round-1-thread_8_source_4/run.log` | 4237 | `f8e91b86bd51ca1f29520a1273030f0fc2f1c4b086cc55e902c2d1626dd357e0` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_4/warmup-thread_8_source_4/run.log` | 4220 | `810fd2b65dd302f09d0ca48f340dd2f18a0e5ea3358293b35ea0c199d029aea4` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/resources_gpu_8/warmup-gpu_8/run.log` | 4067 | `54d722c515e5549a463a120d2b58bd516082174699ce310955963755a10b9c0b` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/resources_process_8/warmup-process_8/run.log` | 4203 | `aa53b1d4d6e53ec588a77f43d64d198ee828113cdc8d4c5f460a744d419b198c` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/HT-MR/docs/native_full_evidence/parallel_execution_20261203/final_matrix/resources_thread_8/warmup-thread_8/run.log` | 4169 | `cf91f22034669c55a41f303cbb15afd8f2fe29042b497dff79240f3e96c72939` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-1-gpu_8/run.log` | 4016 | `e4e4b93e50378c5158452f3662725c108644019811b3f853aac3a87309e0e2e9` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-1-process_1/run.log` | 4084 | `c688a4046b3d4859291675ffc5b9751d63ed6c8f18aa03924090d60ca25c8ba3` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-1-process_8/run.log` | 4084 | `84d196f651148629e15b27e62fd4b9141d60302d1d637562b025fee3dd2e25f0` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-1-thread_8/run.log` | 4067 | `7ad63c91b9ecb89a9257dac2556a8d875afe017c8434b059aeafe79307c344da` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-2-gpu_8/run.log` | 4016 | `9ee3ce0ef4620d97d1b5357c175e558c3c72359f94868476a7daaca1e8b15207` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-2-process_1/run.log` | 4084 | `4e6a787488c78fceb4f46f01cf38ef9bf179b99eb4b4bc65ac96a1f1e0a9be0f` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-2-process_8/run.log` | 4084 | `72a6cc57cbfd923ca0368ee0d67de8facce4ecd8c3e0e22dd6bb0326382168a9` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-2-thread_8/run.log` | 4067 | `44f8e95e7f2a67bef8a4e76b56a9c4dd7521df6097cd7e876ff203d38bc03ace` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-3-gpu_8/run.log` | 4016 | `fe7189fed1c75c0e2cec34d501ee83af98994a0a68f0a5f3e165d139f12e889d` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-3-process_1/run.log` | 4084 | `4a460696106c790aad09a8b30a15ddd3efc3663fffda21760c160bac5d958f04` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-3-process_8/run.log` | 4084 | `20dc782b95b2dca9e115329bc045dd6052b67dc42778c2b3080a97509361704a` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-3-thread_8/run.log` | 4067 | `cff76c6f3052553aadc68b064f154c61e79c3c3d5e08dac20e947ed13a727321` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-4-gpu_8/run.log` | 4016 | `17c0b8a9fd830041e1afecc4208a6e968b0f97c01997cbcf41fcea33d4c7be03` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-4-process_1/run.log` | 4084 | `1014ef1cf9acdfe76c0c2444fec8321dd2731666ee0dd3c40373a9a349a2b968` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-4-process_8/run.log` | 4084 | `7ad3ca44ff8775e8ce52a00522d34b2351af754c7b375afc2995a92b197dd81b` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-4-thread_8/run.log` | 4067 | `b34b6c04ecd5211a55fd1a6f8b11487fdb1cc93b2b5bfe959bd456971a20da91` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-5-gpu_8/run.log` | 4016 | `dc9b72f6f289409bbacde944c33f1656e447fffe5085fb36ecaa4f588ea19834` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-5-process_1/run.log` | 4084 | `ab58fe3bdfff1b4e4b79d8b3392c81b839d2f6d22d7a977fa48c8dff0391cfa2` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-5-process_8/run.log` | 4084 | `df895ebcfcb5e8eae25ae1a32a4678344cbdbacd1764e0ee424eb6c83058615e` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/round-5-thread_8/run.log` | 4067 | `15d7f8dbe8d11dbb132f932c87931ce6c8e0ac8048d810b76de3d1eff3e43006` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/warmup-gpu_8/run.log` | 3999 | `45a30cd903340cf49dc8ff2a21789fde7efa57e2e895011690092112c4579b10` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/warmup-process_1/run.log` | 4067 | `09d6a1d89524691e6c60475bbfcf42cfd959df255c5328d25a9bf18a0938de43` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/warmup-process_8/run.log` | 4067 | `aa895ee25d72cbac98d1b3fc69d0b214232e93ba6d27e382540c20f655ad92d5` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_confirm/warmup-thread_8/run.log` | 4050 | `90ce0c3e4630ee5f0b4ffb0edf31ab0783515d0f0f10d04528cdd3e040534fc8` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_2/round-1-thread_8_source_2/run.log` | 4237 | `92e8c96d33b25e65569a166796454b080a355879c77ec8b0a2ad5f928a66e106` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_2/warmup-thread_8_source_2/run.log` | 4220 | `cdf5b029c8d97cd668f179ae5f9383998a02c7e4fc2887344fe15b161a3468e9` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_4/round-1-thread_8_source_4/run.log` | 4237 | `f8e91b86bd51ca1f29520a1273030f0fc2f1c4b086cc55e902c2d1626dd357e0` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/raw_feeder_4/warmup-thread_8_source_4/run.log` | 4220 | `810fd2b65dd302f09d0ca48f340dd2f18a0e5ea3358293b35ea0c199d029aea4` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/resources_gpu_8/warmup-gpu_8/run.log` | 4067 | `54d722c515e5549a463a120d2b58bd516082174699ce310955963755a10b9c0b` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/resources_process_8/warmup-process_8/run.log` | 4203 | `aa53b1d4d6e53ec588a77f43d64d198ee828113cdc8d4c5f460a744d419b198c` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/docs/native_full_evidence/parallel_execution_20261203/final_matrix/resources_thread_8/warmup-thread_8/run.log` | 4169 | `cf91f22034669c55a41f303cbb15afd8f2fe29042b497dff79240f3e96c72939` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/HPX_LOCO_2/htmr-deps/umr-reference-449a344/sample_data/lafan1_smplx/dance1_subject2.npz` | 2652396 | `5abee53b15bd34723353d67b229fdd736bbea9355eb4d68f0a9647e4dffa35b3` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-g1-rp/01_single_text_prompt/motion.npz` | 246198 | `3e2f558a95c538b9a0230a156a0644f9a5d063fb5314c74d269adaecea41c566` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-g1-rp/02_multi_text_ee_constraint/motion.npz` | 373806 | `b970313a829200e2d224e8e699b3509ac0a812d1c92aac57c818a0e310b0b13d` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-g1-rp/04_ee_constraint/motion.npz` | 244562 | `6cad86faf99cd4d951371622ab3eba097a6210fc18950dadd1da578dc1e7cd73` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-g1-rp/05_root_path/motion.npz` | 296914 | `f0eaf2efd5d4120048ef56045c961af932ceb4f72f50034827182f310162164b` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-g1-rp/06_root_waypoints/motion.npz` | 395074 | `eda98d489984ac45289336207dafe3215757e7bc75b770a6a96239e093b4a0a9` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-g1-rp/07_text_terrain/motion.npz` | 172578 | `a1c2920338a8ecaa0f8c25a24f06bdca88db8b406c33a68930a459d64f6beda8` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-g1-rp/08_text_object/motion.npz` | 247834 | `23032acb7b0db2c194c5d967529ac76ac0dc63920903fb504375090b9b83aba1` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-soma-rp/01_single_text_prompt/motion.npz` | 217398 | `37b6f13ed9c9f55696a9f9c896e8770fbdbd622864b08cd075e4eaf3a6a21f95` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-soma-rp/02_multi_text_prompt/motion.npz` | 328586 | `7c7731d7e84fb0944fb23a71bff2086e766f2f7884bd26e1b1ce36710ff84537` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-soma-rp/03_full_body_keyframes/motion.npz` | 217398 | `d4c7f89c9fd5394a8b635625815add45acfda0bf568d8ce41f42892034a99cd2` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-soma-rp/04_ee_constraint/motion.npz` | 218842 | `40633fe04ac88b96ce8ce202d95870fa4012135721d32777cbb3e198e590c114` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-soma-rp/05_root_path/motion.npz` | 433998 | `f5878d7958c62f19163d5fc95b4111e8b4180590291bfb1ad5f2fa9ece0930e6` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-soma-rp/06_root_waypoints/motion.npz` | 262162 | `b9612c98041e35317fb89ed8821bb977abe044e5bc04e2232d6ba587dbeccb20` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-soma-rp/07_mixed_constraints/motion.npz` | 220286 | `2c120ec0d66f529b0c0d4e182868a28100f6b3fca619e36010b0a436b1ba0d5b` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/imports/Kimodo/kimodo/assets/demo/examples/kimodo-soma-rp/08_stylized_text/motion.npz` | 175522 | `0687bf3f1dd49edf5530f8fe10c41a8df10b9dcdf6c3c3cd9d111bbb686ac355` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/outputs/lab_cup_navigation_300/_run/debug_0004/run.log` | 9051 | `d31e552f3d6d7e5f7a99815f954084c47a2f9f4dc545b028ad5a783e276141f9` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/outputs/lab_cup_navigation_300/_run/debug_fresh/run.log` | 9149 | `0679340934d31f065490b0fa176052e47c3d4bb781256764e1f43e0b8df1c551` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/outputs/lab_cup_navigation_300/_run/debug_pair/run.log` | 9247 | `e52efbc480ac63bd9a4cda57e49a16987a40dbab6ed4e47509d27b6092faf7d5` | 无已确认的同文件历史期望值 |
| `/home/ubuntu/yanghr/HSDE/outputs/lab_cup_navigation_300/_run/run.log` | 23496 | `952fee2b815d22ac9b886ac3000c6e6505cfc21fd4db31ae75b70a240e789606` | 无已确认的同文件历史期望值 |


## 附录：定向搜索名称

```text
A.npz
B.npz
SMPLX_NEUTRAL.npz
a.npz
aiming1_subject1.npz
aiming2_subject3.npz
alias.npz
bad.npz
binding.npz
clip.npz
clip_0.npz
clip_0.source.log
clip_0_unitree_g1.npz
clip_1.npz
clip_1.source.log
clip_1_unitree_g1.npz
clip_a.npz
clip_a_unitree_g1.npz
command.txt
constrained_slots.npz
copy_0.npz
copy_1.npz
copy_2.npz
copy_3.npz
correspondence_slots_final.npz
correspondence_unitree_g1_nr_xuzeyan_seat09_nr_v3_nr_wrapper_cold1.npz
cpp_core_failure_poses.npy
cpp_core_golden.npz
cpp_failure_poses.npy
cpp_golden.npz
dance.npz
dance1_subject2.npz
dance1_subject3.npz
dance2_subject3.npz
dance_unitree_g1.npz
dataset.npz
fallAndGetUp1_subject4.npz
fallAndGetUp2_subject3.npz
fallAndGetUp3_subject1.npz
fallAndGetUp3_subject1_unitree_g1.npz
fight1_subject5.npz
fightAndSports1_subject4.npz
first.npz
first_unitree_g1.npz
full_native_golden.npz
full_reference.npz
golden_0.npz
ground1_subject1.npz
ground1_subject1_unitree_g1.npz
ground2_subject3.npz
i̇.npz
jumps1_subject2.npz
jumps1_subject2_unitree_g1.npz
lafan_native_cpu.npz
lafan_native_fk.npz
lafan_native_fk.npz.poses.npz
lafan_native_smpl_cpu.npz
lafan_oracle_fk.npz
lafan_oracle_fk.npz.poses.npz
lafan_original_cpu.npz
lafan_original_smpl_cpu.npz
mapping.json
mapping.npz
motion.npz
multipleActions1_subject1.npz
multipleActions1_subject4.npz
multipleActions1_subject4_unitree_g1.npz
native_failure_poses.npy
native_reference.npz
native_result.npz
obstacles1_subject1.npz
obstacles2_subject1.npz
obstacles3_subject3.npz
obstacles3_subject4.npz
obstacles4_subject2.npz
obstacles5_subject3.npz
obstacles6_subject1.npz
oracle.npz
push1_subject2.npz
push1_subject2_unitree_g1.npz
pushAndFall1_subject4.npz
pushAndStumble1_subject5.npz
python_golden.npz
reference.npz
reference_expected.npz
result.npz
run.log
run1_subject2.npz
run1_subject2_unitree_g1.npz
run2_subject1.npz
second.npz
second_unitree_g1.npz
soccer.npz
soccer_unitree_g1.npz
source_binding_audit.json
sprint1_subject4.npz
uninstrumented_golden.npz
walk1_subject1.npz
walk2_subject4.npz
walk3_subject3.npz
walk4_subject1.npz
walk4_subject1_unitree_g1.npz
Ä.npz
ä.npz
İ.npz
Ο'Σ.npz
ΟΣ.npz
ΟΣΑ.npz
οσ.npz
中文.npz
```

## 附录：访问限制

find 返回非零主要来自下列访问拒绝/消失路径；没有忽略后声称完整遍历。
此外 /sf/edr/agent 下多个安全软件子目录不可访问，仅枚举目录，没有读取其中凭据内容。

```text
find: ‘/home/ubuntu/Documents/Kit/shared/screenshots’: Permission denied
find: ‘/mnt/sda/lost+found’: Permission denied
find: ‘/mnt/sdb/lost+found’: Permission denied
find: ‘/mnt/sdc/lost+found’: Permission denied
find: ‘/opt/containerd’: Permission denied
find: ‘/opt/bytedance/feishu/vulcan’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-systemd-logind.service-uWhhzT’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-fwupd.service-D7KJGv’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-power-profiles-daemon.service-r52O0V’: Permission denied
find: ‘/tmp/todesk-ipc-0’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-systemd-timesyncd.service-rZARZF’: Permission denied
find: ‘/tmp/pulse-fanlqowWVdSu’: Permission denied
find: ‘/tmp/.4125F3AE’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-colord.service-JgVh0T’: Permission denied
find: ‘/tmp/snap-private-tmp’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-polkit.service-hx8WeO’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-ModemManager.service-hE5nU8’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-systemd-resolved.service-IZ76yn’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-systemd-oomd.service-a9UGwA’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-upower.service-g7k3Is’: Permission denied
find: ‘/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-switcheroo-control.service-XMLwCU’: Permission denied
find: ‘/tmp/fuse’: No such file or directory
find: ‘/tmp/epp’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-systemd-oomd.service-wsgtm6’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-upower.service-9HVTc4’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-polkit.service-5jW8QA’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-systemd-resolved.service-XO470U’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-systemd-logind.service-2rGXAw’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-colord.service-4CMC1I’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-power-profiles-daemon.service-DO3WpH’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-switcheroo-control.service-GwuenW’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-fwupd.service-CX4sED’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-systemd-timesyncd.service-60ukfo’: Permission denied
find: ‘/var/tmp/systemd-private-d7c2ba2f5a034b6dac06585af055f03a-ModemManager.service-ptN1q9’: Permission denied
find: ‘/root’: Permission denied
```

