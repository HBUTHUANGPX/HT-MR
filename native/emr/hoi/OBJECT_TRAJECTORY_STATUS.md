# Native HOI 对象轨迹子链路

2026-12-04，原始源固定为 `67ad41c3997b810b0a6b779155f7d9dd57928074`。
本模块接受原始 meshes/poses、已求解的双手 world palms、world hand vertices、接触标签，
完成对象几何预处理、初始放置、stage-3 palm targets、外部反馈变换及最终 rest hold。
**不是完整 HOI cascade；本子链路的原始严格逐字节 fixture 现已通过。**
生产 SMPLX HumanMotion 文件入口及 3945-frame 证明见 [HUMAN_OBJECT_STATUS.md](HUMAN_OBJECT_STATUS.md)。

## 文件与算法范围

- `object_geometry.hpp/.cpp`：`MeshClip` / `ObjectGeometry`，直接接受原始 mesh vertices，
  不要求 Python 预处理。reentrant Qhull 提取三维 convex hull，升序排列原始 vertex
  indices；退化 mesh 保留全部顶点、重复顶点和原 mesh order。空 hull 可返回 fallback，
  但需要 nearest tree/placement 的空 mesh 被显式拒绝。Qhull 错误输出捕获到临时流。
- nearest-hand-vertex tree 使用仓库现有 SciPy cKDTree native backend，缓存全部原始
  顶点（含 hull 内点），每四个 hand vertices 采一个。保留原始 box lower bound、
  首次 argmin、严格 upper bound、15 个 linear quantile cuts、分组查询及逐帧 minimum。
  被 mask 排除或 upper bound 外的帧返回 `+inf`。树拥有其数据，移动 geometry 不使指针失效。
- `object_motion.hpp/.cpp`：nearest Gaussian/truncate=4，quaternion 连续符号修正，
  NumPy norm 后再执行 SciPy quaternion normalization；复用 human 的原生 matrix
  projection，支持非正交矩阵。保留 rotvec geodesic blend 和独立 position/rotation
  smoothing；blend weights 不擅自 clamp 到 [0,1]。
- `object_trajectory.hpp/.cpp`：`object_trajectory()` 按原始 right/left 顺序组装
  contact/distance blend、near/free palm targets 和 palm weights；执行原始 placement，
  或接受上游 refined delta；按帧应用可选外部 `E`；用原始 human object translation
  判定 rest。若处理后的 object poses 与原始 human input 不同，可显式传入后者。
- 原始 `_stage4` 的 `stage1_parts = part_poses` 有别名：无 E 时 rest hold 原地更新两者；
  有 E 时 matrix multiplication 产生新数组，stage1_parts 不变。native 保留该输出行为。
- 复用 `object_stage` 的 floor/table support、原尺寸物体平移和 rest hold。最终 rest
  hold 后不擅自增加新的 support-lift 操作。
- `test_object_trajectory.cpp`：退化/mesh order、内点/stride、strict upper bound、mask、
  geometry move lifetime、pi 两侧 quaternion、独立 smoothing 开关、外插 rotation
  blend、错误输入、single frame、原始 human rest override 和反馈/无反馈别名分支。
- `test_object_reference.cpp`：固定原始 fixture 的完整中间值/终值对照，`--exact` 是
  独立失败门槛；不会因公式容差通过或最大误差很小而放行。

## 显式接入与依赖

仅修改本目录 CMake；主线在 human target 定义之后接入 hoi 即可。
新 target 为 `htmr-emr-hoi-object-trajectory`，公开链接已有 `htmr-emr-hoi` 和
`htmr-emr-human`。如果有 `umr-kdtree` 则复用；否则仅在本构建编译现有 vendored
`native/vendor/scipy-ckdtree/{build,query}.cxx`，不修改共享文件。
该 vendored backend 标记 SciPy 1.17.1，当前 oracle 为 SciPy 1.18.1；数值差异需实测，
不能因版本相近推定字节等价。已根据原始 einsum 布局修正局部变换归约，当前 nearest distance 逐字节一致。

对象轨迹默认 OFF，因此没有 Qhull 的已有 core 配置不应被新依赖阻断。
已有 CMake cache 中的 ON 不会被新默认覆盖；显式启用时必须传匹配路径：

```text
-DHTMR_HOI_BUILD_OBJECT_TRAJECTORY=ON
-DHTMR_HOI_QHULL_INCLUDE_DIR=/home/ubuntu/HPX_LOCO_2/htmr-deps/hoi-libs/qhull-2020.2/include
-DHTMR_HOI_QHULL_LIBRARY=/home/ubuntu/HPX_LOCO_2/htmr-deps/hoi-libs/qhull-2020.2/lib/libqhull_r.so.8.0.2
-DHTMR_HOI_SVD_PROFILE=oracle-numpy-2.5.5
-DHTMR_HOI_SVD_LIBRARY=/home/ubuntu/HPX_LOCO_2/htmr-deps/hoi-libs/oracle-numpy-2.5.5/numpy.libs/libscipy_openblas64_-4b78795a.so
```

human 的独立 `HTMR_EMR_NUMPY_LAPACK_LIBRARY` 也配置为同一 NumPy native library，
本子任务没有统一或改动其 cache。不可替换为任意 LAPACK 或 SciPy LP64 后端。

Qhull 头文件和库来自同一 `qhull-2020.2-h434a139_5` 包，已完整复制 reentrant headers、
库及相对 symlinks、COPYING 到上述交付目录，包含 SHA256SUMS 和 LDD.txt。库 SHA gate：
`278bf5e6c3496513b35f46b304cd1bc41a97e6bdd2de34ea8716cb972f9109ce`。
不需要 sudo、Conda runtime 或 Python。新 reference executable 的 `env -u LD_LIBRARY_PATH ldd`
全部解析，仅交付 NumPy/Qhull 与系统 C/C++/math/pthread/loader；无 oracle-env、site-packages
或 Python 路径。核心旧 BLAS profiles 见 [STATUS.md](STATUS.md)。

## 原始 oracle 与冻结输入

外部脚本 `/tmp/hoi_object_oracle.py` 直接加载原始 `object_stage.py`，并用 AST 编译
原封不动的 `_build_stage3_targets` / `_stage4` 方法。仅上游 solved palm/body/feedback
回调由测试输入提供；没有重写对象公式作为 oracle。非对象的 finger/body solve 禁用。
NumPy 2.5.5 / SciPy 1.18.1，随机种子 731244；源文件 SHA 和配置保存在 fixture。

1. `fixtures/object_trajectory_reference.json`：5 cases，37/19/11/1/33 帧，包含 cube/
   interior/duplicates、planar、collinear、single point、多部件、table、refined delta、
   feedback/rest、all/no contact、非正交矩阵。
2. `/tmp/hoi-object-recorded3945.json`：3945 帧完整对照。根位置/姿态来自真实录制的
   `htmr-regression/emr-recorded/dance3945-native.npz`；对象/手 mesh、contact labels、
   feedback 为构造输入。它验证长轨迹调用链，**不是实际 HOI 采集动作或完整 cascade**。

SHA256：

```text
oracle script: 3c4492bd08989bab086e880f5a8be6b7cdf2cc0fe6a7d8d8be1fef7dcbaad809
small fixture: a9302195b74aaf3d0c8fbffa0290c84e419a8af1f69b01c5d2eae8ef961e658a
3945 fixture:  8544a2e67e7012d4c54ee7ac1050ccb0ef73a7b57e10717c752d4f13946dfea1
recorded NPZ:  1765bbd1d05764ce3ac0dc1d904e340d89ac3a5c7c4c51c05958d8e846898e06
```

Python/C++ JSON parser 的 47,648 和 1,919,448 个数值分别逐字节一致。
所有 Python oracle/辅助脚本保留在 /tmp，生产和测试 target 不调用 Python。

## 验证结果与红门槛

独立 Release 构建 `/tmp/htmr-hoi-assets-build`；未写主线两处独占 build 目录。
wrapper `/tmp/hoi-asset-project` 只读取现有 storage/config 库，并在独立目录编译
human/kinematics。主线集成可直接使用自己的已有 targets。

默认新增的 CTests：

- `emr.hoi_object_trajectory_boundaries`
- `emr.hoi_object_trajectory_formula_reference`
- `emr.hoi_object_trajectory_exact_reference`

配置 `-DHTMR_HOI_OBJECT_MOTION_FIXTURE=/tmp/hoi-object-recorded3945.json` 后还注册
`emr.hoi_object_motion_formula_reference` 和 `emr.hoi_object_motion_exact_reference`。
exact tests 带 `hoi;exact;acceptance` 标签；没有 WILL_FAIL、disabled 或隐藏容差。

| 对照 | 总标量 | 不同标量 | 不同字节 | 最大绝对误差 | 公式 / 严格 |
|---|---:|---:|---:|---:|---|
| 5-case 对象轨迹 | 26794 | 0 | 0 | 0 | 通过 / 通过 |
| 3945-frame 对象轨迹 | 1077045 | 0 | 0 | 0 | 通过 / 通过 |
| feedback 与最终 rest 调用链 | 46406 | 0 | 0 | 0 | 通过 / 通过 |

新增 `object_feedback.hpp/.cpp` 完整实现原始 `none/shift`、多部件 bypass、held/dominant
hand 权重、可选 contact 权重、pivot 旋转平移及统计。`ObjectFeedbackInput` 接收真实
achieved body palms，`object_trajectory` 内部计算 E 再调用 rest hold；无需 prepared E。
`fixtures/object_feedback_reference.json` 与独立 formula/exact CTest 覆盖这些分支。
Fixture SHA256 `23549350d657449b43911cb710678faf54ff2fcbc12c4fe47a8109cd1042a888`。
外部脚本 `/tmp/hoi_feedback_oracle.py` SHA256
`b10c8e7918d2127a0ba1ffe48c7769b23c3abdd8f57a4e193b6f917b83735a0d`。

公式容差为 `2e-12 + 2e-12*abs(expected)`；所有 hull indices/degeneracy、shape 和 hold
activation 始终严格比较。距离的匹配 `+inf` 是合法 sentinel，NaN/不匹配的 infinity
均失败；逐字节仍区分 +0/-0。测试输出每阶段完整计数，首次差异和最终总计。
此前 2787/2822 和 115136/116169 的差异已经消除：NumPy 向量 exp 生成 kernel、
不同 einsum layout 的 012/021 归约不可混用。新 `htmr-emr-hoi-numeric` 复用固定 SVML
源代码及 nearest Gaussian，保留原始许可证，无 Python 依赖。逐阶段 exact 输出均为 0。

Release 复验日志 `/tmp/hoi-delivery-ctest.log`；ASan/UBSan 复验日志
`/tmp/hoi-delivery-asan.log`，覆盖 hull/tree lifetime、边界、小 fixture、feedback 和真实
SMPLX HumanMotion 入口。原始 foreign kinematics reference 仍由主线单独维护；没有删除、
WILL_FAIL 或放宽任何严格测试。

## 仍需上游接入与验收

1. 当前 exact 结论绑定 Linux x86_64 AVX512/SVML + 固定 NumPy ILP64 profile；其它平台未验收。
2. 真实 raw dataset/MANO loaders、floating/body solver 的生产接合仍需完成。
3. collision/head avoidance、pad/barrier rows 和真实 object/body/hand cascade 的全输入验证。
   `feedback E` 已由原始算法实现，body achieved palms 的求解仍由上游负责。
