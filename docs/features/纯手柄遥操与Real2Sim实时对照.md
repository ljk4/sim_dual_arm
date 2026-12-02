# 纯手柄遥操与 Real2Sim 实时对照

本功能提供**无录制、无台账、无单局时长上限**的手柄遥操控制入口，以及真机（TianJi/APEX）与 MuJoCo 仿真之间的 **Real2Sim 实时对照**能力（支持 **Mirror 状态镜像** 与 **Lockstep 双端同控** 两种模式），配套三摄叠加与实时误差指标浏览器面板（Compare HUD）及只读 3D Viewer，支持本机直连真机直接运行。

> **状态区分**
> - **当前已落地**：本体级空桌标定仿真场景（无任务积木/盒子）、`scripts/teleop.sh` 单端/双端 Lockstep 纯手柄遥操、天机后端 `--read-only` 只读观测与本机串口直连覆盖参数、`scripts/mirror.sh` MuJoCo 零物理步进状态镜像、`scripts/backend.sh --sync-state-from` 启动位姿同步与运行时重对齐服务、`scripts/compare_hud.sh` 三摄多视图对照与一键抓拍、`./env.sh viewer` 支持空桌与自定义命名空间。
> - **后续期望落地**：Real2Sim 在线偏差回放录制导出、多后端实时参数热调与真机碰撞安全电子围栏扩展。

---

## 1. 功能定位与模式选择

| 使用场景 | 适用模式 | 特点与职责 |
| :--- | :--- | :--- |
| 仿真纯遥操（空桌或指定任务） | `teleop.sh --mode single` | 零 MCAP 录制、零台账写入、不限时连续操控；默认加载本体级空桌标定场景，传 `--task <stack\|handover>` 时加载对应任务道具与任务遥操覆盖 |
| 真机纯遥操（支持本电脑直连） | `teleop.sh --mode single` + `tianji/scripts/backend.sh --enable-motion` | 同一套手柄微分 IK、工作空间限制与死手开关安全逻辑直接驱动天机双臂与双 90C 夹爪 |
| Real2Sim 几何/外参/运动学视觉对齐（含手拖真机） | **Mirror 状态镜像**（`mujoco/scripts/mirror.sh`） | 订阅 `/real/state` 直接写入 MuJoCo 关节与四连杆夹爪位姿（仅 `mj_forward`，零物理步进），实时输出 `/sim` 三摄渲染、状态与 3D 视图；真机既可 `--read-only` 被动/拖动观测，也可 `--enable-motion` 手柄驱动 |
| Real2Sim 闭环动力学与跟踪延迟对照 | **Lockstep 双端同控**（`teleop.sh --mode lockstep`） | 仿真启动自动对齐真机当前位姿，手柄产生的同一 20 Hz 双目标指令流并发下发至 `/real` 与 `/sim` 两个独立执行器；任一端拒绝或故障时双端联动平滑 `Stop` |

> 需要录制训练数据并计入采集台账时，请使用 [手柄遥操采集](gamepad-teleop.md)（`scripts/record.sh teleop`）。

---

## 2. 本电脑直连真机准备（单机模式）

将天机 APEX 控制器网线（控制器 IP `172.16.100.2`，本机网口配置同网段静态 IP 如 `172.16.100.x/24`）、两只 90C 夹爪 USB-RS485 线、三路 RealSense 相机与游戏手柄直接接入本机后，无需跨机 DDS 组网即可在单机运行全部容器。

1. 确认并启动容器（接入新 USB 设备或手柄后重新执行 `./env.sh up <env>` 刷新设备节点权限）：

```bash
# 宿主机仓库根目录
./env.sh up tianji
./env.sh up runtime
./env.sh up mujoco
```

2. 在 `tianji` 容器内枚举当前连接的夹爪串口（查看 `/dev/ttyUSB*`、USB 拓扑与 FTDI 序列号），无需依赖工作站专属 `/dev/gripper_*` udev 规则：

```bash
# 宿主机进入 tianji 容器
./env.sh tianji

# tianji 容器内（工作目录 /app）
scripts/check_config.sh --list-serial
```

3. 启动真机后端时，可直接通过 CLI 覆盖夹爪串口或整份设备配置：
   - `--left-gripper-port /dev/ttyUSB0 --right-gripper-port /dev/ttyUSB1`（自动清除配置中原有的 `usb_port` 与 `serial_number`，按指定串口直连）
   - `--devices /data/_system/debug/my_laptop_devices.yaml`（使用本地定制的完整设备配置）

4. 在 `runtime` 容器内确认手柄已识别（详情见 [手柄遥操采集](gamepad-teleop.md)）：

```bash
# 宿主机进入 runtime 容器
./env.sh runtime

# runtime 容器内
ros2 run joy joy_enumerate_devices
```

---

## 3. 典型运行流程

所有场景遵循“宿主机 `./env.sh <env>` 进入各容器 → 容器内 `/app` 直接运行 `scripts/...`”范式，按独立终端依次启动。

### 3.1 仿真纯手柄遥操

```bash
# 终端 1：进入 mujoco 容器，启动默认空桌标定仿真后端（加载任务时同时传 --backend mujoco --task stack|handover）
./env.sh mujoco
scripts/backend.sh --robot marvin --role teleop --realtime-speed 1.0
```

```bash
# 终端 2（可选）：宿主机打开只读 3D Viewer（带任务时同步传 --backend mujoco --task <id>）
./env.sh viewer --robot marvin
```

```bash
# 终端 3：进入 runtime 容器，启动纯手柄控制与本地三摄 HUD（带任务时同步传 --task <id>）
./env.sh runtime
scripts/teleop.sh --robot marvin --backend mujoco --hud
```

在宿主机浏览器打开 `http://127.0.0.1:8766` 查看三路相机画面与遥操状态。

若需加载具体任务场景（以 `stack` 为例，传 `--task` 时必须配套 `--backend mujoco`）：

```bash
# 终端 1（mujoco 容器内）
scripts/backend.sh --robot marvin --backend mujoco --task stack --role teleop --realtime-speed 1.0

# 终端 2（可选，宿主机）
./env.sh viewer --robot marvin --backend mujoco --task stack

# 终端 3（runtime 容器内）
scripts/teleop.sh --robot marvin --backend mujoco --task stack --hud
```

### 3.2 真机纯手柄遥操

```bash
# 终端 1：进入 tianji 容器，显式使能真机运动（按 --list-serial 结果替换串口；若工作站 udev 已配置可省略串口参数）
./env.sh tianji
scripts/backend.sh \
  --robot marvin --enable-motion \
  --left-gripper-port /dev/ttyUSB0 --right-gripper-port /dev/ttyUSB1
```

```bash
# 终端 2：进入 runtime 容器，启动纯手柄控制与三摄 HUD
./env.sh runtime
scripts/teleop.sh --robot marvin --backend tianji --hud
```

> 如需加载具体任务（如 `stack` / `handover`）对应的激活臂、输入坐标系旋转或速度覆盖，在 `tianji` 后端追加 `--backend tianji --task stack`，并在 `teleop.sh` 同步追加 `--task stack`（或 `handover`）。

### 3.3 Real2Sim 实时对照：Mirror 状态镜像模式

Mirror 模式用 `/real` 承载真机、`/sim` 承载 MuJoCo 零物理步进镜像。

#### 方式 A：只读 / 手拖真机对比（不使能 APEX 运动控制）

```bash
# 终端 1：tianji 容器 — 只读发布真机 /real/state 与三路 RealSense 图像（拒绝所有控制服务）
./env.sh tianji
scripts/backend.sh \
  --robot marvin --namespace /real --read-only \
  --left-gripper-port /dev/ttyUSB0 --right-gripper-port /dev/ttyUSB1
```

```bash
# 终端 2：mujoco 容器 — 订阅 /real/state，零物理步进同步并发布 /sim 图像、状态与可视化快照
./env.sh mujoco
scripts/mirror.sh --robot marvin --source-namespace /real --namespace /sim
```

```bash
# 终端 3：runtime 容器 — 启动独立 Real2Sim Compare HUD（浏览器打开 http://127.0.0.1:8766）
./env.sh runtime
scripts/compare_hud.sh --robot marvin --real-namespace /real --sim-namespace /sim
```

```bash
# 终端 4（可选）：宿主机打开 /sim 命名空间的 3D Viewer
./env.sh viewer --robot marvin --namespace /sim
```

#### 方式 B：手柄控制真机 + MuJoCo 镜像对比

将终端 1 改为 `--enable-motion`，终端 3 改用 `teleop.sh` 并开启 `--compare-hud`（内嵌启动同一 Compare HUD，无需单独运行 `compare_hud.sh`）：

```bash
# 终端 1（tianji 容器）
scripts/backend.sh \
  --robot marvin --namespace /real --enable-motion \
  --left-gripper-port /dev/ttyUSB0 --right-gripper-port /dev/ttyUSB1

# 终端 2（mujoco 容器）
scripts/mirror.sh --robot marvin --source-namespace /real --namespace /sim

# 终端 3（runtime 容器）
scripts/teleop.sh \
  --robot marvin --backend tianji \
  --namespace /real --sim-namespace /sim --compare-hud
```

### 3.4 Real2Sim 实时对照：Lockstep 双端同控模式

Lockstep 模式让真机与物理仿真同时接收完全相同的手柄运动目标流，直接比较两者的响应延迟、轨迹跟踪误差与画面一致性。

```bash
# 终端 1：tianji 容器 — 启动真机后端于 /real
./env.sh tianji
scripts/backend.sh \
  --robot marvin --namespace /real --enable-motion \
  --left-gripper-port /dev/ttyUSB0 --right-gripper-port /dev/ttyUSB1
```

```bash
# 终端 2：mujoco 容器 — 启动物理仿真后端于 /sim，启动时自动等待 /real/state 对齐初始位姿
./env.sh mujoco
scripts/backend.sh \
  --robot marvin --role teleop --realtime-speed 1.0 \
  --namespace /sim --sync-state-from /real
```

```bash
# 终端 3：runtime 容器 — 启动双端同控与 Real2Sim Compare HUD（http://127.0.0.1:8766）
./env.sh runtime
scripts/teleop.sh \
  --robot marvin --mode lockstep \
  --real-namespace /real --sim-namespace /sim --hud
```

```bash
# 终端 4（可选）：宿主机打开 /sim 3D Viewer
./env.sh viewer --robot marvin --namespace /sim
```

> 若要在具体任务场景（如 `stack`）中运行 Mirror 或 Lockstep，各端传 `--task stack` 时须配套对应 `--backend`：`tianji` 后端、`teleop.sh --mode lockstep` 与 `compare_hud.sh` 传 `--backend tianji --task stack`，`mujoco` 后端、`mirror.sh` 与 `viewer` 传 `--backend mujoco --task stack`。

---

## 4. 按键映射与安全状态机

纯遥操进程启动后自动向目标后端申请控制租约并直接进入 **STANDBY（待机）** 状态，无需按 `Start` 开局，也没有 180 秒录制上限；待机空闲段会自动按周期轮转控制租约，避免长时间连续操控触及后端指令历史上限。

| 控件 | 行为说明 |
| :--- | :--- |
| **LT（左扳机）** | 持续按住使能运动（要求先归中摇杆再按下）；松开立即下发平滑有界 `Stop` |
| **左摇杆** | 默认控制激活臂末端平移 X / Y；按住 `RB` 时切换为调整 Roll / Pitch |
| **右摇杆** | 控制末端 Z 高度与 Yaw 偏航角 |
| **LB（左肩键）** | 切换激活臂（左臂 / 右臂）；切换后需释放 `LT`、摇杆归中后再使能 |
| **RB（右肩键）** | 姿态修饰键 |
| **RT（右扳机）** | 按下边沿切换当前激活夹爪开合（需在按住 `LT` 使能时操作） |
| **右摇杆按键** | 按住进入精细慢速档 |
| **十字键上 / 下** | 调节全局速度倍率 |
| **View 键** | 仅在松开 `LT` 且处于待机时有效：<br>• 仿真单端模式：触发仿真场景 `Reset`（可使用 `--seed` 指定种子）<br>• Lockstep 模式：调用 `/sim/sync_to_source`，将仿真瞬间重对齐到真机当前 `/real/state`（不移动真机）<br>• 真机单端模式：忽略 |
| **X + Y 组合键** | 锁存软停（E-Stop），立即停止所有控制端并拒绝后续运动，需重启 `teleop.sh` 进程解除 |

### 核心安全机制

- **输入看门狗**：`/teleop/joy` 超过 200 ms 未更新时自动触发 `Stop`。
- **Lockstep 联动 Fail-Closed**：并发向 `/real` 与 `/sim` 提交 20 Hz 双目标指令（基于各自后端时间锚点计算一致的 `+50 ms` / `+100 ms` 目标时间）；若任一后端拒绝提交、上报故障或异常退出，控制循环立即向双端同步下发平滑 `Stop` 并锁存错误。
- **天机 `--read-only` 强约束**：`--read-only` 与 `--enable-motion` 互斥；只读模式下不进入 APEX `ONLINE_TRACKING`、不下发任何关节/夹爪执行命令，后端发布只读能力声明并在服务端拒绝所有控制服务（错误码 `READ_ONLY_BACKEND`）。

---

## 5. Compare HUD 面板与抓拍产物

`scripts/compare_hud.sh`（或 `scripts/teleop.sh --compare-hud` / `--mode lockstep --hud`）在 `http://127.0.0.1:<hud-port>`（默认 `8766`）提供实时对照页面：

1. **三路相机视图（`cam_high`、`cam_left_wrist`、`cam_right_wrist`）**，支持实时切换三种对照渲染模式：
   - **并排（`side_by_side`）**：左真机（Real）右仿真（Sim），便于对比视角与标定对齐。
   - **透明混合（`blend`）**：可调滑块 `alpha`（`0.0` ~ `1.0`）将两路图像加权叠加，直接观察外参重投影贴合度。
   - **边缘叠加（`edge`）**：在真机画面上叠加绿色 MuJoCo 仿真 Canny 轮廓线，清晰定位机械臂、夹爪与桌面的像素偏差。
2. **实时定量误差面板**：
   - **臂关节误差**：14 维双臂关节最大绝对误差与 RMS 误差（单位 `deg`）及单关节明细。
   - **夹爪开度误差**：左右夹爪绝对误差（单位 `mm`）。
   - **末端 TCP 位姿误差**：基于同一本体 URDF 与 `teleop.yaml` TCP 定义实时计算左右臂正运动学（FK），输出位置误差（`mm`）与姿态旋转角误差（`deg`）。
   - **延迟与状态**：真机/仿真状态到达时间差（`ms`）、双端连接状态以及遥操状态摘要。
3. **一键抓拍（页面按钮或 `POST /snapshot`）**：
   - 保存当前时刻各相机 Real / Sim / Side-by-Side / Blend / Edge PNG 图像，以及包含关节角、夹爪开度、FK TCP 位姿与误差指标的 `metrics.json`。
   - **默认输出路径**：
     - 未传 `--task`：`output/_system/debug/real2sim_compare/<YYYYMMDD_HHMMSS>/`
     - 传入 `--backend <backend> --task <task>`：`output/<robot>/<backend>/<task>/debug/real2sim_compare/<YYYYMMDD_HHMMSS>/`
     - 可通过 `--snapshot-dir <dir>` 显式覆盖。

---

## 6. 架构组成与关键文件

| 模块 / 文件 | 职责说明 |
| :--- | :--- |
| [`shared/robots/marvin/robot.yaml`](../../shared/robots/marvin/robot.yaml) | 本体级清单元数据，指向无任务默认 Profile、空桌场景与遥操后端配方 |
| [`shared/robots/marvin/profiles/robot/profile.json`](../../shared/robots/marvin/profiles/robot/profile.json) | 本体级空桌机器人 Profile（`profile_id: marvin_table`，与任务场景共用标定关节/相机定义） |
| [`shared/robots/marvin/configs/simulation_scene.yaml`](../../shared/robots/marvin/configs/simulation_scene.yaml) | 空桌标定仿真场景配置（`environment: table`，含标定桌面高度 `0.725 m`、422 mm 肩宽 URDF 与三路标定相机，无任务物体） |
| [`shared/robots/marvin/configs/simulation_backend_teleop.yaml`](../../shared/robots/marvin/configs/simulation_backend_teleop.yaml) | 无任务默认 MuJoCo 遥操后端配方 |
| [`shared/common/python/contracts/src/robot_contracts/robot_manifest.py`](../../shared/common/python/contracts/src/robot_contracts/robot_manifest.py) | 方案无关的本体清单加载器 `load_robot_manifest` |
| [`simulation/mujoco/src/robot_backend_sim/marvin/table_scene.py`](../../simulation/mujoco/src/robot_backend_sim/marvin/table_scene.py) | Marvin 空桌场景装配器（`environment == "table"`） |
| [`simulation/mujoco/src/robot_backend_sim/marvin/io.py`](../../simulation/mujoco/src/robot_backend_sim/marvin/io.py) | `sync_positions()`：精确求解 55 mm 四连杆夹爪 `axial` 位移并同步伺服滤波状态 |
| [`simulation/mujoco/src/robot_backend_sim/common/ros/mirror_node.py`](../../simulation/mujoco/src/robot_backend_sim/common/ros/mirror_node.py) | MuJoCo 状态镜像节点（入口 [`simulation/mujoco/scripts/mirror.sh`](../../simulation/mujoco/scripts/mirror.sh)） |
| [`simulation/mujoco/src/robot_backend_sim/common/ros/node.py`](../../simulation/mujoco/src/robot_backend_sim/common/ros/node.py) | 支持 `--sync-state-from <ns>` 启动对齐与 `<namespace>/sync_to_source`（`std_srvs/Trigger`）运行时重对齐 |
| [`hardware/tianji/src/robot_backend_hardware/tianji/backend.py`](../../hardware/tianji/src/robot_backend_hardware/tianji/backend.py) | 天机后端可选 `--task`、`--read-only`、本机 `--devices` 与 `--left/right-gripper-port` 覆盖 |
| [`hardware/tianji/src/robot_backend_hardware/tianji/grippers/serial_ports.py`](../../hardware/tianji/src/robot_backend_hardware/tianji/grippers/serial_ports.py) | `/dev/ttyUSB*` 串口枚举（入口 `hardware/tianji/scripts/check_config.sh --list-serial`） |
| [`runtime/ros2/ros/dual_arm_runtime/dual_arm_runtime/teleop/control_node.py`](../../runtime/ros2/ros/dual_arm_runtime/dual_arm_runtime/teleop/control_node.py) | 无录制单端 / Lockstep 双端纯手柄控制节点（入口 [`runtime/ros2/scripts/teleop.sh`](../../runtime/ros2/scripts/teleop.sh)） |
| [`runtime/ros2/ros/dual_arm_runtime/dual_arm_runtime/teleop/compare_hud.py`](../../runtime/ros2/ros/dual_arm_runtime/dual_arm_runtime/teleop/compare_hud.py) | Real2Sim 三摄多视图对照与实时误差计算服务（入口 [`runtime/ros2/scripts/compare_hud.sh`](../../runtime/ros2/scripts/compare_hud.sh)） |

---

## 7. 离线测试与验证

各端对应回归测试用例均支持按 [测试执行方式](../../tests/README.md) 在容器内离线运行：

- **Shared 本体清单**：[`tests/unit/shared/test_robot_manifest.py`](../../tests/unit/shared/test_robot_manifest.py)（`runtime` 容器）
- **MuJoCo 空桌、位姿同步与 Viewer**：[`tests/unit/simulation/test_table_scene_and_sync.py`](../../tests/unit/simulation/test_table_scene_and_sync.py)、[`tests/unit/simulation/test_viewer.py`](../../tests/unit/simulation/test_viewer.py)（`mujoco` 容器）
- **TianJi 只读模式与串口覆盖**：[`hardware/tianji/tests/test_read_only_and_overrides.py`](../../hardware/tianji/tests/test_read_only_and_overrides.py)（`tianji` 容器）
- **Runtime 纯遥操、Lockstep 与 Compare HUD**：[`tests/unit/runtime/test_pure_teleop_and_compare.py`](../../tests/unit/runtime/test_pure_teleop_and_compare.py)（`runtime` 容器）

---

## 8. 常见问题速查

| 现象 | 原因与处理 |
| :--- | :--- |
| `backend.sh --sync-state-from /real` 启动一直等待后超时 | `/real/state` 尚未发布或 `ROS_DOMAIN_ID` 不一致；确认真机后端已启动并在同一 `ROS_DOMAIN_ID` 下，必要时增大 `--sync-timeout` |
| 按 `View` 无反应 | 必须先松开 `LT` 处于待机状态；真机单端模式本身不支持仿真复位，仅仿真单端执行 `Reset`、Lockstep 模式触发 `/sim/sync_to_source` |
| 触发 `X + Y` 后无法恢复运动 | 软停为安全锁存设计，需退出并重新启动 `scripts/teleop.sh` |
| Mirror 模式下 Compare HUD 无仿真画面 | 确认 `scripts/mirror.sh` 未传入 `--no-cameras` 且 `--source-namespace` 与真机后端 `--namespace` 一致 |
| 本机直连天机时报找不到 `/dev/gripper_left` | 运行 `scripts/check_config.sh --list-serial` 查看实际 `/dev/ttyUSB*`，在 `backend.sh` 传入 `--left-gripper-port` 与 `--right-gripper-port` |

---

目录导航：[功能说明索引](README.md) · [手柄遥操采集](gamepad-teleop.md) · [脚本入口与使用指南](脚本入口与使用指南.md) · [天机硬件后端](../../hardware/tianji/README.md)
