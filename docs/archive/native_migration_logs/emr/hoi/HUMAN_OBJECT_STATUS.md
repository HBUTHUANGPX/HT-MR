# 生产 HumanMotion → HOI 目标与对象轨迹

2026-12-04，固定原始 EMR `67ad41c3997b810b0a6b779155f7d9dd57928074`。
入口不是 prepared target replay：`human_object_from_npz()` 直接调用主线
`load_motion_npz()`，读取原始 SMPLX pose/betas/translation，现场执行 native FK。
它使用真实 rest joints、rest ground、floor_z、world positions/rotations 生成 scene、
arm/head targets，并将 floating configs 转成 world palms，再执行对象轨迹。

## 文件与输入边界

- `human_object.hpp/.cpp`：生产文件入口与已有 `HumanMotion` 的 typed 入口。
- `HumanObjectRobot`：机器人真实 leg length、ankle height、human ankle names、左手
  local mirror。mirror 不填为 NaN，明确拒绝，不静默假定 identity。
- `HumanObjectHand`，right/left 顺序：原始 stage-2 `[T,6+n]` floating configs、
  原始 MANO world vertices、接触标签。内部执行 `palm_from_floating` 和左手 mirror。
- `ObjectGeometry`：原始 mesh vertices + per-part world poses、可选 table；内部 native
  Qhull/tree 提取，无 Python hull/nearest/target 预处理。
- `ObjectFeedbackInput`：可选 body solver 已达到的 right/left palm poses。
  mode=None 或 Shift。内部执行原始 `HOIPipeline.feedback`，不是要求预先算好的 E。
  也保留显式 E 入口，但同一次调用不可同时给 computed feedback 与 explicit E。
- `HumanObjectTargets` 返回 scene scale/floor offset、human leg/ankle height、world palms、
  left/right upper/lower unit arm directions、真实 neutral head landmarks 的 world targets，
  以及所有 object trajectory 中间/最终结果和 feedback statistics。

Scene map 严格执行 robot_leg / human_leg 及原始 rest ankle/floor drop 公式。arm directions
来自真实 shoulder/elbow/wrist FK。head scale 使用真实主体 rest eye-to-head distance，
neutral landmarks 由 native NPZ 加载提取。没有把腕关节当成 MANO mesh，也没有把人体腕姿态
伪装成 floating-hand solver 的结果；这些仍是独立的原始 solver/source 输入。

## 主线接入

主线创建 `htmr-emr-motion`、`htmr-emr-smplx`、`umr-storage` 后，本目录生成：

```cmake
target_link_libraries(your_target PRIVATE htmr-emr-hoi-human-object)
```

无需修改本模块以外的源码。模型测试配置：

```text
-DHTMR_HOI_BUILD_OBJECT_TRAJECTORY=ON
-DHTMR_HOI_QHULL_INCLUDE_DIR=/home/ubuntu/HPX_LOCO_2/htmr-deps/hoi-libs/qhull-2020.2/include
-DHTMR_HOI_QHULL_LIBRARY=/home/ubuntu/HPX_LOCO_2/htmr-deps/hoi-libs/qhull-2020.2/lib/libqhull_r.so.8.0.2
-DHTMR_HOI_SVD_PROFILE=oracle-numpy-2.5.5
-DHTMR_HOI_SVD_LIBRARY=/home/ubuntu/HPX_LOCO_2/htmr-deps/hoi-libs/oracle-numpy-2.5.5/numpy.libs/libscipy_openblas64_-4b78795a.so
-DHTMR_HOI_HUMAN_MODEL_ROOT=/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets
-DHTMR_HOI_HUMAN_MOTION_FIXTURE=/tmp/hoi-human-object-3945.json
```

模型目录用于 CTest；生产 API 自己传入 model_root。主线原有 `UMR_ENABLE_BODY_MODEL=ON`
才能生成 SMPLX target；本次检查 baseline 仍 OFF，body 构建已 ON，未擅自改变主线配置。
独立 wrapper 使用已交付 `/home/ubuntu/HPX_LOCO_2/htmr-deps/lafan-shared/torch` 的
ATen 2.15.0+cpu headers/libtorch_cpu/libc10/libgomp，并仅读取主线 body-model 静态库。
`ldd` 全部解析，无 libpython、oracle-env、site-packages。没有生产 Python。

纯数值公共 target `htmr-emr-hoi-numeric` 编译固定 NumPy SVML exp/acos 和 nearest Gaussian。
Linux x86_64 增加 GNU ASM 编译（在 hoi/CMakeLists 内启用），不增加新 .so；运行时检查
AVX512_SKX 所需指令集。其它 CPU 退回 scalar libm，仅保证公式行为，不声称该 Linux profile
的字节等价。测试打印实际选择的 elementary_math backend。原始供应源/许可证见 vendor/svml。

## 原始验证与范围

外部 `/tmp/hoi_human_object_oracle.py`：原始 SMPLX loader/FK + 原始对象函数与 pipeline
方法 AST。使用真实模型、真实 motion NPZ；meshes/contact/floating inputs 仍是构造的。
它不是 GRAB/ARCTIC/HUMOTO 的真实交互 capture，更不是 floating/body solver 端到端测试。

| 严格对照 | 输出标量 | 字节差异 | max abs |
|---|---:|---:|---:|
| 真实模型、5-frame SMPLX 文件 → 全目标/对象链 | 1786 | 0 | 0 |
| 真实 dance1_subject2 SMPLX、3945-frame → 全目标/对象链 | 1368981 | 0 | 0 |

3945 输入 `sample_data/lafan1_smplx/dance1_subject2.npz` 的 SHA256 为
`5abee53b15bd34723353d67b229fdd736bbea9355eb4d68f0a9647e4dffa35b3`。
5-frame fixture SHA256 `ffb812fae6a85db9b589802e6b8e8b6c2d2747c716fbc46a465f28b097fbb02f`。
3945-frame external fixture SHA256 `03b9569ed4d040811f99b5d78c71f1d931e9a243c8be934f136690824f8bb092`。
Oracle script SHA256 `4cc62f55fe6e9e92e6cd1d470d7587c24b1cd25af7a56ddcb3b05b65339e930c`。

CTest 分别注册 `emr.hoi_smplx_object_{boundaries,formula_reference,exact_reference}` 和
`emr.hoi_smplx_object_motion_{formula_reference,exact_reference}`；exact 的字节规则未改。
边界覆盖缺失 mirror、非法 robot scale、floating shape、surface frame mismatch、非有限
HumanMotion；object 边界还覆盖 explicit/computed feedback 冲突。

## 剩余完整 HOI 依赖

1. GRAB/ARCTIC/HUMOTO raw source/MANO model 到 world surfaces/contact anchors 的生产 loaders。
2. floating/mirrored hand solver、body solve、collision/head avoidance、pad/barrier rows 与本入口
   的真实调用接合。当前接收 solved floating q 和 achieved body palms，不伪造求解。
3. 真实 HOI capture 的全输入分支、对象/手/身体完整 cascade 与最终结果评估。

范围内代码、fixture、docs 均只写在 native/emr/hoi；未改共享 human/kinematics/locomotion/CMake，
未写主线独占 build，未 commit/push。主线的原有6项严格门槛没有降低或关闭。
