# Actual HOI input/cascade integration

用户授权继续实现，范围 hoi；Locke 负责 dexterous surfaces/bindings/filter/polish，已明确不重复 MANO loader。

1. NativeManoModel 支持原始 .pkl/.npz、Chumpy simple arrays/CSC/CSR、原始默认 ATen float32 MANO LBS（及显式注入 float64 profile）、mean/PCA、subject template；输出世界 vertices / 21 keypoints / faces / skinning part / flat rest。
2. Dataset层保存原始 source frame mapping，读取 HUMOTO converted NPZ 与 GRAB/ARCTIC 原始字段、模板、对象/部件和镜像；接触 anchors 与 observed labels 区分。
3. 与 Locke typed surface/anchor/complete hand pipeline 接合；HOI BodyStage 原始 weighted palm/active finger/body rows 采用现有 kinematics/solver/locomotion primitives，不将 plain locomotion 冒充 HOI BodyStage。
4. 外部原始 oracle + strict CTest；保留现有 verified fixtures。构造模型只用于 schema/LBS 算法对照，真实 MANO/HOI capture 另设有资产时的验收，不静默替代。

当前给定 umr_assets 没有 MANO_RIGHT/LEFT 和实际 HOI dataset clip；全 workspace 文件名检索也未发现。需持续核实外部路径，同时独立完成可验证代码。
