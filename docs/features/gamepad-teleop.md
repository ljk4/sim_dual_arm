# 手柄遥操采集

手柄遥操作为 Runtime 的 `teleop_gamepad` 控制源，通过公共 ROS 2 Robot API 获取观测、申请控制租约、提交轨迹并录制 MCAP。`marvin/mujoco/{stack,handover}` 与 `marvin/tianji/{stack,handover}` 共用输入、微分 IK、虚拟目标和采集入口；任务成功由操作者按键验收。

> 仅需无录制纯手柄操控（支持默认空桌与本电脑直连真机）或 Real2Sim 实时对照（Mirror 镜像 / Lockstep 双端同控 / Compare HUD），请见 [纯手柄遥操与 Real2Sim 实时对照](纯手柄遥操与Real2Sim实时对照.md)。

## 宿主机输入与容器准备

在宿主机连接手柄后，先构建并进入 `runtime` 容器：

```bash
# 宿主机仓库根目录
./env.sh build runtime
./env.sh runtime
```

在 `runtime` 容器内枚举已挂载的手柄设备：

```bash
# runtime 容器内
ros2 run joy joy_enumerate_devices
```

`env.sh` 检测宿主机 `/dev/input`，自动加载完整输入目录挂载、主设备号 `13` 的 cgroup 授权及宿主机 `input` 组 GID。可通过 `RUNTIME_INPUT_GID=<gid> ./env.sh up runtime` 显式指定输入组。连接手柄后重新执行 `./env.sh up runtime` 或重新 `./env.sh runtime` 进入容器，使设备挂载和组权限生效；完整目录挂载使重连后重新分配的 event 节点仍可见。

采集入口自动启动 ROS 2 `joy` 包的 `game_controller_node`，将输入发布到 `/teleop/joy`。按设备名称选择时传入 `--device-name '<枚举名称>'`，按编号选择时使用 `--device-id <id>`。输入采用 SDL 标准映射，默认 LT/RT 为松开 `0`、按下 `-1`；具体固件和连接模式通过话题实测核对。M1/M2 背键属于固件映射/宏键，其独立 Joy 索引取决于设备上报方式，按配置中的 LT 和右摇杆按键使用使能与精细档。[ROS joy 映射说明](https://github.com/ros-drivers/joystick_drivers/blob/ros2/joy/README.md)、[GameSir Nova 2 Lite 功能说明](https://gamesir.com/pages/faq-questions-about-nova-2-lite)

可在另一 `runtime` 容器终端（宿主机执行 `./env.sh runtime` 进入）观察自动启动的输入流：

```bash
# runtime 容器内
ros2 topic echo /teleop/joy
```

## MuJoCo 遥操采集

在独立终端分别进入对应容器运行后端、在宿主机打开只读视图，并在 `runtime` 容器运行采集入口：

```bash
# 宿主机新终端：进入 mujoco 容器
./env.sh mujoco

# mujoco 容器内（工作目录 /app）
scripts/backend.sh \
  --robot marvin --backend mujoco --task stack \
  --role teleop
```

```bash
# 宿主机新终端（可选）：打开只读 3D 视图
./env.sh viewer --robot marvin --backend mujoco --task stack
```

```bash
# runtime 容器内（工作目录 /app，宿主机先执行 ./env.sh runtime 进入）
scripts/record.sh teleop \
  --robot marvin --backend mujoco --task stack \
  --purpose pilot --episodes 5 --hud
```

在宿主机浏览器打开 [遥操 HUD](http://127.0.0.1:8766)，查看 `cam_high`、`cam_left_wrist`、`cam_right_wrist` 和当前激活臂、速度、使能及录制状态。终端显示合格局数与连续失败数；`--episodes 5` 表示持续采集至 5 个合格 episode，默认 `--purpose pilot`、连续失败 3 次（`--max-failures 3`）结束。`--hud-port` 可指定其他端口。

`handover` 使用相同命令并将 `--task` 改为 `handover`。`stack` 默认激活右臂，`handover` 默认激活左臂。

## 天机真机采集

操作者准备工作站、核对本体与设备配置，并手动摆好本局起始场景。进入硬件端容器后，显式启用设备运动：

```bash
# 宿主机新终端：进入 tianji 容器
./env.sh tianji

# tianji 容器内（工作目录 /app）
scripts/backend.sh \
  --robot marvin --backend tianji --task stack --enable-motion
```

在 `runtime` 容器内运行采集命令（仅切换后端选择）：

```bash
# runtime 容器内（工作目录 /app，宿主机先执行 ./env.sh runtime 进入）
scripts/record.sh teleop \
  --robot marvin --backend tianji --task stack \
  --purpose pilot --episodes 5 --hud
```

每局之间由操作者恢复物体和机器人起始状态。View 只丢弃录制，软停只制动并锁存；回 Home 由操作者另行安排。

## 按键与停止

启动后先释放 LT、摇杆归中，再按 Start 开始本局。每局最长 180 秒，成功和丢弃均先经过后端真实停止及稳定等待，再结束录制。

| 控件 | 操作 |
| :--- | :--- |
| Start | 开始录制；录制中再次按下，人工确认本局成功。仿真与真机使用相同判定。 |
| LT | 持续按住使能运动；松开触发 Stop。 |
| 左摇杆 | 默认平移 X/Y；按住 RB 时调整 Roll/Pitch。 |
| 右摇杆 | 调整 Z 与 Yaw。 |
| LB | 切换激活臂；随后释放 LT、摇杆归中，再次使能。 |
| RB | 姿态修饰键。 |
| RT | 按下边沿切换激活夹爪开合；操作时保持 LT 使能。 |
| 右摇杆按键 | 按住进入精细档。 |
| 十字键上/下 | 调整全局速度倍率。 |
| View | 丢弃本局。 |
| X + Y | 锁存软停并丢弃本局；下一局重新建立输入状态。 |

输入消息超过 200 ms 未更新时触发停止；独立于预测/提交调用的安全逻辑以 50 ms 周期检查输入并调用 Robot API Stop。停止完成依据后端反馈与稳定状态确认，软件周期与超时配置描述的是触发逻辑。

## 配置与动作语义

[`shared/robots/marvin/teleop.yaml`](../../shared/robots/marvin/teleop.yaml) 定义 URDF 链、TCP 偏移、输入映射、速度、虚拟目标偏差钳位和工作空间。工作空间使用机器人 root 坐标系；当前配置按桌面高度 `0.725 m` 设置 TCP 最低高度 `0.735 m`，真机使用前由操作者核对实际桌面与机器人坐标。AABB 约束限定 TCP 位置；整臂与环境碰撞需要结合现场布局和机器人运动检查。

控制目标是固定 20 Hz 的绝对 16 轴位置，臂关节单位 rad，夹爪总开度单位 m。Runtime 每块提交两个未来目标，覆盖 100 ms，通过公共 bounded follower 执行。末端虚拟目标持续积分，受工作空间与跟踪偏差约束；关节单步上限和夹爪死区由本体配置维护。

场景 `binding.yaml` 的 `teleop` 块提供激活臂、输入坐标旋转和速度等任务覆盖，`recipes.campaign` 提供采集种子与磁盘余量预算。产物目录按当前选择的机器人、后端和任务展开。

直接配置模式同时传入 `--runtime-config <runtime.yaml> --campaign-config <campaign.yaml>`：前者是包含 RobotProfile、观测/动作档案路径和全部必需字段的完整独立 Runtime 配方，后者提供采集预算。场景模式从 binding 读取预算；公共 `runtime_teleop.yaml` 由场景 binding 注入三个档案引用后消费。

在 `runtime` 容器内查看该方案的采集进度与来源分布（仿真与真机台账按 `backend` 自动隔离）：

```bash
scripts/record.sh status --robot marvin --backend tianji --task stack
```

## 录制与下游消费

采集沿用 `output/<robot>/<backend>/<task>/datasets/raw/` 和 `logs/collection/` 台账。只有通过人工成功确认、运行完整性与导出质量检查的录制保留在 raw 数据目录；失败尝试保留台账结果。`--purpose pilot` 用于试采，`--purpose formal` 用于正式采集。

每局保留既有 `raw/manifest.json`、`raw/task_result.json`、`raw/recording/*.mcap` 与 `export/` 结构。manifest 的 `control_source` 为 `teleop_gamepad`；任务 sidecar 写入 `evaluation_source: human` 与 `human_accepted`。MCAP 包含手柄输入和遥操状态，导出标签带 `is_active`；静止帧保留在连续采样时间线上。

标签从第一条有后端执行参考的观测开始，随后保留制动、锁位和恢复之间的完整时间线；准备阶段的原始观测保存在 MCAP。正式采集的合格结果会更新现有 `formal-select.json`，供 `convert.sh` 选择；标记 `test_only=true` 的 Fake 后端数据不能作为遥操训练来源。

`export/labels.json` 读取后端实际执行参考，将动作对齐到下一组 `30 Hz` 观测的后端时间戳。`observation_period_ns` 记录相邻观测的实际间隔。`export/raw_predictions.json` 在 60 点容器中存放实际执行的未来参考及末端填充，来源语义为 `executed_teleop_reference`。场景的 LeRobot 数据转换和 ACT 训练配方消费这套导出结构。

标签还包含每臂的 `measured_ee_pose_6d` 与 `action_ee_pose_6d`，由同一 URDF/TCP 定义计算的 root 系 `[x,y,z,rx,ry,rz]`，后三项为旋转向量、单位 rad。ACT 消费绝对 16 轴关节动作。真机三路 `640×480` 图像按 `30 Hz` 软件采样成束，要求源帧更新且读取年龄不超过 100 ms。共同采样时间戳表示软件快照时刻。遥操控制仍以 `50 ms` 为目标间隔，每块两个目标。

已有外部输入节点或测试发布器时，为采集入口增加 `--external-joy`，由该发布器向配置的 Joy 话题提供完整标准输入。默认话题为 `/teleop/joy`，录制端仍执行输入新鲜度、归中和使能检查。
