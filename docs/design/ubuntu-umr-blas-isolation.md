# Ubuntu UMR 双 BLAS 装载隔离

2026-12-04，CPU profile，非 CUDA 验收。

完整 `umr-native prepare-grail-objects` 的 37 行 quaternion CSV 与原始输出末位不同，而同源 `umr-test-grail-assets` 通过。两者 DT_NEEDED 顺序不同。`LD_DEBUG=bindings` 确认 NumPy ILP64 OpenBLAS 0.3.23.dev 的 `dgemm_kernel_HASWELL` 被 SciPy LP64 OpenBLAS 0.3.30 抢占；优先预载 NumPy 后 CSV exact，但反向干扰 SciPy 的 499 个内部符号，所以仅换链接顺序不是最终修复。

设计：Linux 上将 SuperLU 当前使用的四个 double BLAS 调用透传到独立的 `RTLD_LOCAL|RTLD_DEEPBIND` SciPy handle；不把该库加入进程初始 DT_NEEDED。NumPy ILP64 维持原链接，SuperLU 和数学算法不变。其他平台保留原链接方式。动态库仍为原始 pinned 文件，禁止以另一 BLAS 替代。装载顺序：显式环境路径、bundle 的 `../lib/<pinned-name>`、构建时路径。构建生成 sidecar 供打包收集该动态依赖及其闭包。

验证：原完整 CLI 比较器已在旧链接上失败；新增同进程非正交矩阵→quaternion 与 SuperLU 解逐位检查（小程序在旧链接也通过，不能替代真实 CLI 的失败复现）。修复后运行完整 CLI 原始比较器（1/2/4 workers）、所有 CTest、数值/稀疏 oracle 和代表轨迹。旧失败保留。已运行的默认训练仍使用旧二进制，不用新构建覆盖它。

证据目录：`docs/evidence/ubuntu-umr-closure/grail-link-order/`。新 runtime 装载影响部署闭包，必须一起处理 packaging，不以仅链接成功宣称关闭。


进一步证据：仅隔离 SciPy 后完整 CLI 仍失败。`isolated-debug-bindings.txt` 证明 CLI 的 `dgesdd_64_` 被 ATen `libtorch_cpu.so` 内的 MKL 接管。小测试最初没有实际使用 ATen，故不能复现；加入真实 ATen tensor 后旧调用红灯（`torch-red-test.log`）。因此还将原生 NumPy 语义的 `dgesdd/dgesv/dgetrf` 重命名为 UMR 入口，透传至同一 pinned NumPy BLAS 的独立 glibc namespace。不能重命名或抢占 Torch 自己的 MKL 调用。CBLAS 原样链接，算法未改。NumPy 仍在 DT_NEEDED 中，打包既有闭包包含该文件及其依赖。
