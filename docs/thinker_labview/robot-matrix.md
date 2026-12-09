# 四机型支持矩阵

| 机型 | profile | action 维度 | 手型 | 相机 | 成熟度 | 真机状态 |
| --- | --- | --- | --- | --- | --- | --- |
| Walker S2 | `walker_s2.json` | 31 / 19 / 10 | V4 7-DOF、PGC 夹爪 | head + 多相机，ZMQ 5563 | validated | 首个端到端验证 |
| TienKung Dex | `tienkung_dex.json` | 13 / 20 | BrainCo 6、Inspire 13/pico6 | head，ZMQ 5558 | dry_run | 13D BrainCo 数据集主线 |
| Walker C1 | `walker_c1.json` | 26 / 13 | C1 6 通道灵巧手 | head 640×512，ZMQ 5663 | sdk_pending | sdk_guard 门禁待联调 |
| TienKung Pro | `tienkung_pro.json` | 26 / 13 | Inspire 6 | head，ZMQ 5558 | dry_run | 夹爪/T.dex 映射待确认 |

## 关节映射来源

- Walker S2：`ubt_IL/walker_s2/.../constants.py` 的 `Walker_S2_31D_5Camera.joint_order`。
- Walker C1：`constants.py` 的 `RIGHT_ARM_JOINTS + C1_HAND_RIGHT_JOINTS`。
- TienKung Dex：`constants.py:877-902` 的 `TienKungDex13JointIndex`，右臂 7 + BrainCo 手 6。
- TienKung Pro：`constants.py` 的 `tienkung_13`，Inspire 手 6 通道。

## 限制

四机型均完成 profile 与 dry-run 适配；真机端到端按 S2 → TienKung Dex → C1 → Pro 成熟度推进。C1 的 `sdk_guard.sh` 仍由部署脚本执行，不受 LabView 绕过。
