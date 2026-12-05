# HumanMotion → HOI object targets implementation plan

用户已授权沿原始设计持续执行；写范围仅 hoi，构建在独立 /tmp 目录，不 commit/push。

目标：直接从生产 SMPLX motion NPZ 经现有 dispatcher/FK，计算原始 scene map、body arm/head
目标；从实际 floating configurations 转 world palms，消费 raw mesh/hand surfaces/contact，
调用对象轨迹链。HumanMotion 不能替代 MANO surface；不伪造 floating solver 结果。

1. 复用 `htmr-emr-motion`，新增 `human_object.hpp/.cpp` 的 typed inputs/API：HumanMotion
   或文件入口、机器人腿长/踝高/左手镜像、raw world hands、solved floating q、mesh poses。
2. 外部原始 oracle 对真实 3945-frame SMPLX 执行 scene_map/palm_world/arm/head/object
   functions，保存独立 fixture；先证明新入口测试缺失/失败，再实现与复验。
3. 逐阶段诊断现有 exact：quaternion 已 exact，Gaussian 核 exp 存在末位差；独立核测试
   证实原因后再改。继续区分 einsum layout 和数学公式，严禁放宽 tolerance/strict 门槛。
4. 小 fixture/3945 的公式与字节计数独立注册 CTest；记录 CPU/backend、源 hash 与未接入
   的 MANO loader/floating/body solve，不宣称真实 HOI cascade 完成。

上述四项已执行，最新精确计数、sanitizer 和仍未实现的完整 cascade 依赖见 VALIDATION.json / HUMAN_OBJECT_STATUS.md。
