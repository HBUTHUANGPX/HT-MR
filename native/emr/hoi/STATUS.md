# 独立 HOI 核心：范围、接入和验证

原始实现固定在 `67ad41c3997b810b0a6b779155f7d9dd57928074`，来自
`extreme_motion_retargeting/tasks/hoi/{elbow_rows,leg_rows,head_fit,object_stage,scene}.py`。
这里实现独立几何/约束核心，不是可运行的 HOI cascade，也不代表整体 EMR 验收。

## 最新验收更新（2026-12-04）

固定 Linux NumPy/SVML profile 下，原始 HOI core 全部 **15018 值 / 120144 字节 exact**。
之前 828/835、759/765、106/106、2/2 差异均已通过原始归约次序、乘法括号和固定
exp/acos 内核消除，未修改 fixture 或容差。下方旧失败计数是历史记录，不代表当前结果。
对象轨迹、feedback 与生产 HumanMotion 入口已接入；详见
[OBJECT_TRAJECTORY_STATUS.md](OBJECT_TRAJECTORY_STATUS.md) 和
[HUMAN_OBJECT_STATUS.md](HUMAN_OBJECT_STATUS.md)。真实 SMPLX 3945-frame 目标/对象链
1368981 值 exact；所有构造输入与完整 cascade 的界限明确保留。

## 文件与接口

- `constraints.hpp/.cpp`：肘残差、长度导数、手掌 6×7 SVD 最后一个右零向量投影、
  左右臂活动列、torso 方向传递、接触/绑定权重、start/hold 调度；膝关节 sagittal
  flexion、退化 lateral 回退、nearest Gaussian、限位裁剪、度权重行；髋中心行及
  现有 `RobotKinematics` 上的髋中心位置/Jacobian。
- `object_stage.hpp/.cpp`：SceneMap、由最低凸包顶点确定的原尺寸物体放置、
  table/floor support、穿透 lift、刚体平移/旋转、rest-hold 与 contact/distance blend。
- `head_fit.hpp/.cpp`：原始 neck slice、SMPL-X neutral 数组上的头部提取、轴映射、
  bounding-box landmark fit、明确标签覆盖及 eye-distance 缩放后的 human head points。
- `head_asset.hpp/.cpp`：原生 NPZ selective read、C/F 存储顺序保留、float64 关节回归、
  中性头部资产提取；复用 `umr-storage` 和固定 NumPy 原生 BLAS，不调用 Python/Torch。
- `test_hoi.cpp`：边界、公式、激活/hold、左右顺序、穿透阈值、退化/错误输入和
  G1 全部 35 个髋中心活动速度列有限差分验证。
- `test_reference.cpp`、`fixtures/reference.json`：固定源算法生成的 Linux oracle 输入/输出。
  合成数据、源文件 SHA-256、随机种子和 NumPy/SciPy 版本均保存在 fixture。
- `reference_comparison.hpp`、`test_reference_comparison.cpp`：测试专用逐字节比较器，
  检查 signed-zero、ULP、字节/标量计数和非有限值。
- `test_real_head.cpp`、`fixtures/real_head_reference.json`：真实 SMPL-X neutral 文件
  的原始函数对照；模型本体保留在外部资产目录，不复制进仓库。

约定：`NormalBlock` 解 `H d = g`，函数向已有 H/g 累加。
arm/target/weight 数组为 left/right，只有 palm Jacobian 和输入 palm blend 为 right/left。
Jacobian 为 world-frame、按调用方 active velocity 排列。肘权重输入为每米；schedule
把 `weight_cm` 乘 100；膝权重每度转为每弧度。髋中心 weight 输入每米，调用方负责
将 `smooth_w_pelvis_mm` 乘 1000。调用方使用 `base_iterations + extra_iters`，传入
`add_scheduled_elbow_rows` 的 total_iterations；肘 residual norms 按帧返回，轨迹 median
由调度层汇总。静止 hold 只保留 stiffness，残差为零。

## 总 CMake 接入

本任务没有修改 `native/emr/CMakeLists.txt`。主代理在已有 `add_subdirectory(kinematics)`
之后添加：

```cmake
add_subdirectory(hoi)
# 实际 HOI 调用方 target 再链接：
# target_link_libraries(your_target PRIVATE htmr-emr-hoi)
```

模块也能直接独立 configure。推荐当前已对照 oracle 的 ILP64 配置：

```sh
cmake -S /home/ubuntu/HPX_LOCO_2/HT-MR/native/emr/hoi -B /tmp/htmr-hoi-build \
  -DCMAKE_BUILD_TYPE=Release \
  -DHTMR_HOI_SVD_PROFILE=oracle-numpy-2.5.5 \
  -DHTMR_HOI_SVD_LIBRARY=/home/ubuntu/HPX_LOCO_2/htmr-deps/hoi-libs/oracle-numpy-2.5.5/numpy.libs/libscipy_openblas64_-4b78795a.so
cmake --build /tmp/htmr-hoi-build -j 3
ctest --test-dir /tmp/htmr-hoi-build -R emr.hoi --output-on-failure
```

总工程 configure 使用相同两个 `-D` 参数。依赖为 C++20、Eigen3、现有 kinematics
（其 URDF loader 使用 Boost headers），以及下述显式 SVD 原生库。参考测试额外需要
`nlohmann/json.hpp`，生产库不依赖 JSON 或 Python。

总工程已有 `umr-storage` 时会另外生成 `htmr-emr-hoi-assets`，调用方链接此 target
后调用 `load_neutral_head(model_npz)`。为注册真实模型的严格/容差 CTest，再传：

```text
-DHTMR_HOI_SMPLX_NEUTRAL=/home/ubuntu/HPX_LOCO_2/htmr-regression/umr_assets/smplx/SMPLX_NEUTRAL.npz
```

模型测试 configure 检查 SHA-256
`376021446ddc86e99acacd795182bbef903e61d33b76b9d8b359c2b0865bd992`。
未提供模型时不注册资产测试；提供模型却没有 `umr-storage` target 时明确拒绝 configure。
本次用 `/tmp/hoi-asset-project/CMakeLists.txt` 导入 `build/ubuntu-baseline` 的现有
`umr-storage`/`umr-config` 做独立验证，构建目录为 `/tmp/htmr-hoi-assets-build`。
主工程不需要该临时 wrapper，也没有修改任何顶层 CMake。

## SVD 后端与交付依赖

不能任意选择系统 LAPACK：rank-deficient 6×7 block 的最后一个 SVD vector 不唯一，
不同后端改变 `n nᵀ`，会改变原始算法的 elbow rows。这里严格保留原始算法的一个
向量投影，不替换成整个 null space，不跳过退化帧。

CMake 必须传入现存库路径，验证下列固定 SHA-256，编译时固定符号和 LP64/ILP64。
失败即拒绝 configure；不会退回系统 LAPACK。构建目录生成 `svd_backend.txt`。

| profile | 相对于 `/home/ubuntu/HPX_LOCO_2/htmr-deps/hoi-libs` 的库 | ABI / 符号 |
|---|---|---|
| `oracle-numpy-2.5.5` | `oracle-numpy-2.5.5/numpy.libs/libscipy_openblas64_-4b78795a.so` | ILP64 / `scipy_dgesdd_64_` |
| `historical-scipy-lp64` | `historical-scipy-lp64/scipy.libs/libscipy_openblas-6cdc3b4a.so` | LP64 / `scipy_dgesdd_` |
| `oracle-scipy-1.18.1` | `oracle-scipy-1.18.1/scipy.libs/libscipy_openblas-5f890258.so` | LP64 / `scipy_dgesdd_` |

SHA-256 按上述顺序：

```
ad494a874a8241624183202c0313c67605d648c3b3d6807d899bd6b350347472
8fb864c29cac4b25f6e2c139491ea96f2724dde42d51394f84e9c4a622e34790
2a5b4c1a6311873c59132b2ceaaf3c26258a17350b7cd27ea8782a47e3322981
```

交付目录含 LP64 后端所需的同目录 gfortran/quadmath（原 RPATH=$ORIGIN 保留）、
各包许可证、完整 SHA256SUMS 和 `LDD.txt`。NumPy ILP64 库只依赖系统 C/math/pthread/loader，
不需要额外 gfortran。`env -u LD_LIBRARY_PATH ldd` 检查所有交付 ELF 均已解析，没有
Python、oracle-env 或 site-packages 路径。产品配置应引用交付目录，不引用 oracle 安装。
系统 glibc/libgcc/libz 仍使用 Ubuntu 自带版本。

## 验证性质与现有失败

- `emr.hoi_core` 为独立公式、边界和原生运动学有限差分测试。
- `emr.hoi_original_formula_reference` 对 16 个 elbow frame（含全零 Jacobian）、
  4 组 Gaussian knee 轨迹、4 组 knee/hip 正规方程、8 组多部件/表面/退化网格 placement
  及 rest-hold、neutral head extraction/fit/clip transfer、torso transfer 和 contact ramp
  逐值比较。一般几何绝对容差 2e-12，正规方程 1e-10 + 5e-13*abs(expected)。
- `emr.hoi_singular_svd_reference` 单独保留 rank-5 palm 的完整 H/g 原始对照；不会
  降低阈值、关闭或标为 expected failure。
- `emr.hoi_original_exact_reference` 使用 `--exact`，覆盖全部 17 个 elbow frame
  （包含 rank-5）和其它全部 fixture 输出；逐个比较 IEEE-754 double 的八个字节，
  区分 +0/-0，累计完整不同标量/字节数、nonfinite、最大误差，最后以非零状态失败。
  没有容差、WILL_FAIL 或 disabled 设置。可组合 `--exact --singular-only` 单独定位。
  当前固定 NumPy ILP64 实测：15018 标量 / 120144 字节，828 个标量 / 835 字节不同，
  max abs 1.1368683772161603e-13，**严格门槛保持红色**。
  原有三个容差/公式测试仍通过；`emr.hoi_reference_comparison` 专门验证 signed-zero、
  单 ULP 差异、完整计数与 nonfinite 检测。JSON fixture 的全部 63023 个数字经外部
  Python / C++ 双解析逐字节核对一致，不把 JSON 解析误差计为算法误差。
- 常规 oracle 当前使用 NumPy 2.5.5 / SciPy 1.18.1，直接执行固定源 Python 函数；
  常规头模型通过合成中性模型数组提供。真实模型验证见下面独立段落。
- 当前 NumPy ILP64 profile 的上述三项通过；是有界浮点误差验证，**不是逐位完全一致**。
  不含 rank-5 专门用例的常规 reference 比较 14466 个标量，796 个标量 / 803 字节不同，
  max abs 1.1368683772161603e-13；rank-5 H/g 另单独通过。
  已实测错误库/profile 组合会因 SHA-256 不匹配而拒绝 configure。
- 历史 SciPy LP64 与当前 SciPy LP64：core 和非降秩 oracle 通过，但与当前 NumPy oracle
  的 rank-5 参考不同：首次 H[6,6] 为 8.0465426355914786，oracle 为
  14.125723630349796，差 6.0791809947583175。历史 SciPy hash 相同本身不能证明
  原始 NumPy `linalg.svd` 的环境也相同；该 profile 的跨后端差异仍是明确未验收项。
- 主基线 `build/ubuntu-baseline` 全量 CTest 实测 60 项，54 通过、6 项原有严格参考失败：
  `emr.primitives_exact_reference`、`emr.qp_jax_reference`、`emr.soma_exact_reference`、
  `emr.soma_matrix_exact_reference`、`emr.targets_exact_reference`、
  `emr.kinematics_frax_exact_reference`。未修改其测试或阈值。
- 首次 standalone 验证的旧 kinematics 严格参考失败
  （655400 doubles，62281 个逐位不同值，max abs 4.44089e-16）；共享 Linux
  kinematics 修复后的最新结果见下节，不能继续用这个旧计数代表当前状态。

外部 oracle 脚本留在 `/tmp/hoi_oracle.py` 和 `/tmp/hoi_extend_oracle.py`，未写入生产树。
没有 commit/push。

## 真实 SMPL-X neutral 头部链路

已对照用户提供的 108752058-byte `SMPLX_NEUTRAL.npz`，包含 10475 顶点与 55 关节。
外部 oracle `/tmp/hoi_real_head_oracle.py` 原样执行固定源 `human/smplx.py` 的
`create_body_model`（`dtype=torch.float64`）及 `head_fit.py` 的 `smplx_head` /
`human_head_points`。使用真实模型，不用合成头部替代；9 帧姿态变换输入为确定性合成
测试姿态，不声称是真实交互动作轨迹。oracle Torch 为 2.15.0+cpu。

首次真实测试暴露 `J_regressor` 是 Fortran-order，`contiguous_array` 保持原存储顺序。
已修复 native reader 的索引，并保留 NumPy GEMM 的转置/leading-dimension 约定。
随后修复 NumPy 1D norm 的固定 BLAS dot 与 3 元素 einsum 顺序；未提高任何容差。

最新结果：

- 模型读取、55×3 joint regression、10 个 head landmarks、bounding box 和 eye distance：
  **202 个标量 / 1616 字节完全一致**。
- 加上 9 帧 head landmark world transfer：**472 个标量 / 3776 字节完全一致**，
  differing_values=0，differing_bytes=0，max_abs=0。
- `emr.hoi_smplx_head_formula_reference` 与 `emr.hoi_smplx_head_exact_reference` 均通过。
- 当前 HOI 范围 CTest 共 7 项：6 通过；只有 `emr.hoi_original_exact_reference`
  因前述 828 标量 / 835 字节差异失败。它继续作为红色验收门槛。
- native real-head test 的 `ldd` 指向交付 NumPy 库及已有原生存储库，无 Python 或
  oracle-env 路径；没有生产 Python。

HOI 保留独立 `HTMR_HOI_SVD_PROFILE` / `HTMR_HOI_SVD_LIBRARY`，没有修改主线 human
新增的 `HTMR_EMR_NUMPY_LAPACK_LIBRARY`，也没有混用 SciPy 后端。

## 共享 Linux kinematics 修复后的复验

主线更新 `robot.cpp` 的 Linux x86_64 4×4 sequential FMA 后，已重新编译共享
kinematics 并重新链接所有 HOI / real-head executables，执行：

```sh
cmake --build /tmp/htmr-hoi-assets-build -j 3
env -u LD_LIBRARY_PATH ctest --test-dir /tmp/htmr-hoi-assets-build --output-on-failure
```

最新完整独立测试集 **10 项，8 通过、2 失败**：

- `emr.kinematics_linux_exact_reference` 通过；100 配置、655400 个值逐字节一致。
- `emr.kinematics` 以及包含全部 35 列 G1 hip-centre 有限差分的 `emr.hoi_core` 通过。
- HOI 三项公式/比较器测试以及真实 head 严格/容差测试通过；真实 head 仍为
  472 个值、0 字节差异。
- `emr.hoi_original_exact_reference` 仍失败：15018 标量，828 个标量 / 835 字节不同，
  max abs 1.1368683772161603e-13，计数与运动学修复前一致。该 fixture 的行输入为
  冻结 Jacobian，不通过 FK 现场生成，因此共享 FK 修复不会消除它的归约顺序差异。
- 原有 `emr.kinematics_frax_exact_reference` 仍失败：655400 个值中 785 个值字节不同，
  max abs 1.11022e-16。原有门槛未修改、未关闭，和新增 Linux reference 分开报告。

这次只更新本目录验收记录，没有修改共享 kinematics、顶层 CMake 或 backend 配置。

## 尚未实现或接入

对象几何、对象轨迹、原始 shift feedback、生产 HumanMotion→scene/arm/head/object 目标链
已完成原始函数差分。剩余是 raw dataset/MANO loaders、floating/body solver 接合、
collision/head avoidance/pad/barrier 与真实 HOI capture 全 cascade 验收。
参见 [HUMAN_OBJECT_STATUS.md](HUMAN_OBJECT_STATUS.md)；不能把本模块字节一致当成整体 EMR 完成。
