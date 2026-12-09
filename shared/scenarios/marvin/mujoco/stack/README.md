# marvin/mujoco/stack

右臂将红色 4 cm `source` 方块堆放到蓝色 6 cm `target` 方块上，左臂保持安全初始姿态。每局复位到场景配方声明的固定方块位置和朝向，`seed` 用于标识运行。采集与评估衡量固定布局中的表现。

## 公开契约

- 控制轴顺序（16 维）：`left_joint1..left_joint7`、`left_gripper_width`、`right_joint1..right_joint7`、`right_gripper_width`。
- Teacher 动作块网格：`60 点 × 16 维`（`33.33 ms` 步长 @ `30 Hz`），能力标识 `marvin_teacher_api_msgs.teacher_chunk`。
- 相机名称：`cam_high`、`cam_left_wrist`、`cam_right_wrist`（均为 `640×480` RGB，摘要随 `configs/simulation/scene/marvin_stack.yaml` 同步哈希）。
- 臂关节限位来自源 URDF；夹爪总开度范围为 `0.0 .. 0.090 m`。

## 主要文件

| 路径 | 说明 |
| --- | --- |
| `binding.yaml` | 方案绑定与三端配方选择（`--robot marvin --backend mujoco --task stack`） |
| `../../../../robots/marvin/extensions/ros/marvin_teacher_api_msgs/` | Marvin 共享 `marvin_teacher_api_msgs` ROS 2 IDL 扩展 |
| `profiles/` | `profiles/robot/profile.json` 与本任务的连续流超时 |
| `configs/simulation/scene/marvin_stack.yaml` | 物理、Marvin 装配参数、桌块与三路相机声明 |
| `configs/simulation/scene/marvin_stack_task.yaml` | 14 项堆叠成功判据、阶段门禁与 Teacher 参数 |
| `configs/simulation/scene/stack_paths.yaml` | 右臂抓取、搬运与堆叠路径规划参数 |
| `configs/simulation/backend/` | `teacher` / `policy` / `teleop`（`backend_stack_teleop.yaml`）三类后端启动配方 |
| `configs/runtime/` | Teacher 采集、Policy 推理、评估配置（`evaluation.yaml`）与正式 campaign 配方（`stack_campaign.yaml`） |
| `configs/learning/` | ACT 数据转换（`fps: 30`，按 SHA-256 `validation_percent: 10` 整局划分）、静止锚点过滤（`act_sample_filter.yaml`）、ACT / Pi05 训练（`act_training.yaml`、`pi05_training.yaml`）与推理服务（`policy.yaml`）配置 |

堆叠与交接共用 Marvin 公共目录 `shared/robots/marvin/` 下的[观测档案](../../../../robots/marvin/profiles/observations/marvin_rgb_joint.json)、[动作档案](../../../../robots/marvin/profiles/actions/marvin_joint_position.json)、[运动限值](../../../../robots/marvin/profiles/control/marvin_control.yaml)、[Teacher 跟随参数](../../../../robots/marvin/profiles/control/marvin_follower.yaml)和[Policy 跟随参数](../../../../robots/marvin/profiles/control/marvin_follower_inference.yaml)。
