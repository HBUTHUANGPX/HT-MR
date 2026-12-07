# 第 6A 批：HOI / dexterous 测试迁移

所有检查使用抛异常的 `require`，不受 NDEBUG 影响。
CTest 驱动是 C++；进程驱动使用 fork/execv、文件捕获、有限超时及进程组清理，
不使用 shell 或 Python。原版 oracle 路径和清单继续由调用方提供，没有生成
native golden，也没有修改外部参考文件。

## 原有断言映射

| 原入口 | C++ 入口 / target | 保留的检查 |
| --- | --- | --- |
| hoi/test_batch_cli.py | test_batch_cli.cpp / htmr-test-hoi-batch-cli | 默认三 clip 的次数/30 帧/6s/5FPS；列表及旧格式/内联窗口稳定去重到四 clip/40 帧/8s；恢复 JSON 字节不变；overwrite 失败；affinity 前两核和每进程两 clip；worker 汇总末行和直接 worker；失败批次停止而后批次执行；含空格绝对路径；全部九种无效参数 |
| hoi/test_decoupled_cli.py | test_decoupled_cli.cpp / htmr-test-hoi-decoupled-cli | 四种错误参数及 stderr；缺 convex parts 错误；唯一 JSON；双处 method；正帧数及上限/q 列数/唯一 joint names；所有数组有限且帧数一致；左右手 shape 和逐元素 finger assembly；timing frames/fps/三阶段求和；object/table scale/self_collision；可选独立原版 q 的 .001 度/.01mm、符号对齐四元数、三个 pose 数组 1e-8 |
| hoi/compare_cli_outputs.py | compare_cli_outputs.cpp / htmr-compare-hoi-cli | 全 key/shape/dtype；仅 JSON Unicode 宽度例外；非数值精确相等；数值有限；q 平移/关节/归一化四元数、floating q 旋转向量、4x4 pose、root/dof 的物理误差；其他数组 1e-12；JSON 递归 key/type/list 长度、数值差异及原容差、运行时字段有限性；sidecar meta/diagnostics 相对路径 |
| dexterous/test_bench_cli.py | test_bench_cli.cpp / htmr-test-emr-dexterous-batch-cli | PATH=/nonexistent 生产运行；双手两帧与 NPZ 存在；两次 resumed 且 JSON 字节不变；强制重跑；no-score 不写聚合、score_seconds=0、无 human_eq18、summary=null；queue/object 顺序、两个 claim、worker 聚合、重复 claim 不运行；无临时绝对路径泄漏 |
| dexterous/compare_cli_outputs.py | compare_cli_outputs.cpp / htmr-compare-dexterous-cli | key 差集、shape/dtype、JSON Unicode 宽度例外、有限性、最大/平均误差、逐值字节相同比；q_ 平移 .01mm/角度 .001 度和均值；metrics_ 1e-4/其他数值 1e-8；非数值相等；JSON schema 和 1e-4/1e-8 值容差、匹配 NaN、运行时/来源字段单列；聚合 passed |
| humoto_acceptance.cmake 中生成的 humoto_synthetic_acceptance.py | test_synthetic_acceptance.cpp / htmr-test-hoi-synthetic-acceptance humoto | 配置时及执行时清单 SHA256；全部文件 pin/所有五个输入目录完整覆盖/三种 oracle 必须 pin；清除仅本 clip 的旧产物；官方 raw CLI 成功；NPZ keys=reference+frames；所有参考数组 dtype/shape/有限/逐值字节相等；frames i8、输入 source_frames 相等及 full=[0,1,2,3]/window=[1,2]；820/410 个值；完整 JSON schema、format/method/scales、清单元数据、唯一 joints、part 数量；九个 stable meta 精确比较、原版额外两项显式 schema、mode/frames；timing/diagnostics object；comparison.json 在 strict mismatch 前写出 |
| grab_window_acceptance.cmake 中生成的 grab_window_synthetic_acceptance.py | 同上 / htmr-test-hoi-synthetic-acceptance grab | 上述共同 pin、raw CLI、字节相等与 metadata 检查；window stop=11；full=[0,4,8,12]/window=[1,5,9]；清单 values；原版 commit=67ad41c3997b810b0a6b779155f7d9dd57928074；loader dataset/source_fps=120/fps=30、source_frames、window_src、contact_both/window crop |
| grab_window_acceptance.cmake 中生成的 grab_window_cli_contract.py | test_grab_window_cli_contract.cpp / htmr-test-hoi-grab-window-cli-contract | 七种 no_input/missing_stop/missing_start/empty/negative/trailing/multiple_inputs；非零退出码及指定错误文本；每案日志和 results.json |

## 集成与接口

所有 CTest 驱动均已接入 C++ 目标，原有测试名称与夹具条件保留。
两种比较器保留 `ORIGINAL.npz NATIVE.npz --report comparison.json`。
Decoupled 驱动保留 `EXE COMMAND.json OUTPUT [MAX_FRAMES] [REFERENCE.npz]`。
SHA256 检查链接 OpenSSL::Crypto，NPZ 工具链接 umr-storage。
三个原先配置时生成的 Python 驱动也已由 C++ 替代。
完整执行证据见 `docs/evidence/batch6a-zero-python-and-cuda.json`。
