# 天机硬件后端

提供 TianJi/APEX 双臂、两只 Changingtek CTAG2F90-C 夹爪、RealSense RGB 与 UVC 视触觉相机的设备实现及独立 Docker 环境。设备装配通过同一份 YAML 配置构造各设备实例；导入、配置校验与对象构造均不连接设备。

## 目录结构

| 目录 | 职责 |
| --- | --- |
| `src/robot_backend_hardware/common/` | 设备生命周期接口、夹爪服务循环、相机采集与针孔重映射、配置基础，以及公共轨迹执行与 ROS 2 后端（`execution.py`、`ros_backend.py`） |
| `src/robot_backend_hardware/tianji/` | APEX 双臂、90C 夹爪、Robot API 后端与关节 I/O（`backend.py`、`robot_io.py`）、Real2Sim 标定与系统辨识、设备配置与装配 |
| `src/robot_backend_hardware/tianji/apex_sdk/` | 随包提供的 APEX 通信实现 |
| `configs/` | 已填入设备参数的 `devices.yaml` 与容器环境变量 |
| `docker/` | Dockerfile、Compose 与固定依赖 |
| `scripts/` | `backend.sh`、`check_config.sh`、Real2Sim 标定/辨识脚本与 `test.sh` |
| `tests/` | 使用测试替身的驱动、协议与配置回归测试 |
| `docs/` | SDK 协议与源码归属 |

机器人和任务无关的实现归入 `common/`，机器人专属实现归入 `tianji/`。跨后端复用资产位于 `shared/robots/<robot-id>/`，三层任务绑定位于 `shared/scenarios/<robot-id>/tianji/<task-id>/`。本包已提供设备 I/O 层与 `robot_api_msgs` ROS 2 后端（`scripts/backend.sh --enable-motion|--read-only`，完整参数见 [脚本入口与使用指南](../../docs/features/脚本入口与使用指南.md)）；待执行的现场上电核验见 [待办规划索引](../../docs/todo/README.md)。

## 启动环境

在宿主机仓库根目录构建并进入 `tianji` 容器：

```bash
./env.sh build tianji
./env.sh tianji
```

在 `tianji` 容器内（工作目录 `/app`）校验设备配置：

```bash
scripts/check_config.sh
```

镜像提供 ROS 2 Jazzy、Python 3.12、NumPy、Pydantic、PyYAML、MinimalModbus、PySerial、RealSense、OpenCV、FFmpeg 和 V4L2 工具。源码与配置只读挂载为 `/app`，公共代码挂载为 `/shared`，运行输出（`output/`）挂载为 `/data`，`output/build/` 只读挂载为 `/data/build`，`output/build/ros-dev/` 只读挂载为 `/opt/ros-dev`。容器使用宿主机网络并挂载 `/dev`、`/sys` 和 `/run/udev`，可访问 USB、串口和相机节点。容器启动后保持空闲，设备启动由驱动调用者管理。

## 设备配置

[configs/devices.yaml](configs/devices.yaml) 已包含现有设备参数，容器直接使用。`scripts/check_config.sh` 默认检查该文件并打印展开后的参数，也支持 `--config <path>`。

| 设备 | 当前配置 |
| --- | --- |
| APEX 双臂 | 控制器 `172.16.100.2`，臂名 `arm_left` / `arm_right`，启动不自动使能 |
| 左夹爪 | `/dev/gripper_left`，USB 物理口 `8-1.1` |
| 右夹爪 | `/dev/gripper_right`，USB 物理口 `1-3.3` |
| 夹爪协议 | Modbus RTU，115200 baud，ID 1，90 mm 行程，`invert_stroke=true` |
| RGB 相机 | `cam_high` / `cam_left_wrist` / `cam_right_wrist`，按配置中的 RealSense 序列号识别 |
| 视触觉 | 四路 V4L2 物理路径，自动曝光，每路独立 FFmpeg 进程 |
| 图像 | 原始采集 640×480@30 FPS；三路 RealSense 去畸变后重映射为 640×480 居中针孔，`cam_high` 的垂直视场为 42°，两路腕摄为 60° |

夹爪识别优先匹配 USB 物理端口，再使用现有设备链接，最后尝试序列号。更换接线或设备时修改同一份 `devices.yaml`。

在 `devices.yaml` 对应的 RealSense 相机条目中填写 `exposure` 或 `white_balance`，可分别锁定曝光或白平衡。驱动会关闭相应自动模式并核对设备回读。也可单独配置 `auto_exposure` 或 `auto_white_balance`。

## 设备装配与接口

```python
from robot_backend_hardware.tianji.config import load_config
from robot_backend_hardware.tianji.assembly import build_devices

settings = load_config('/app/configs/devices.yaml')
devices = build_devices(settings)
# devices.arms、devices.grippers['left'/'right']、devices.cameras
```

装配结果提供实际驱动对象。设备生命周期由调用者显式管理，`start()` / `start_all()` 打开设备，`stop()` / `stop_all()` 关闭资源。双臂启动默认不自动使能。

| 设备 | 命令和反馈 | I/O 约束 |
| --- | --- | --- |
| APEX 双臂 | 每臂 7 个关节，关节命令和反馈为度；笛卡尔为 `[x,y,z,qx,qy,qz,qw]`，XYZ 为米 | TCP 9100 命令、单一 UDP 9101 状态接收；跟踪模式显式选择 `JOINT` 或 `CART` |
| 90C 夹爪 | `leftarm/rightarm_gripper_cmd_pos` 与 `*_state_pos` 为开口米数；底层驱动使用毫米 | `send_cmd()` 写入目标邮箱，单一服务线程调用 `service_step()` 完成串口写入后读取；`invert_stroke=true` 映射天机安装方向 |
| 相机 | `get_frame()` / `get_frames()` 返回 RGB HWC 数组，默认 640×480、30 FPS | RealSense、OpenCV V4L2、FFmpeg V4L2 三种后端；每路视触觉独立 FFmpeg 进程 |

双臂驱动保留跟踪前停稳、反馈同步、单步限幅、失败退避、故障检测和状态流恢复。夹爪断线或读失败时返回空测量，双臂只报告实际支持的臂状态；`tianji/robot_io.py`、`common/execution.py` 与 `common/ros_backend.py` 将上述设备接口映射到跨端 `robot_api_msgs`（通过 `scripts/backend.sh` 启动）。

APEX 在线目标由控制器 OnlinePlanner 平滑。配置中的 `poll_hz` 用于状态流恢复请求；`scripts/backend.sh` 支持 `--enable-motion`（显式使能运动）与 `--read-only`（只读状态/相机发布）两种互斥模式。

## Real2Sim 标定与系统辨识

四项标定与辨识工具均支持离线测试数据（JSON）与真机只读/低速交互模式，结果默认保存至 `/data/_system/debug/tianji_calibration/`：

| 脚本 | 职责 | 默认输出 |
| --- | --- | --- |
| `scripts/reconcile_fk.sh` | URDF 链与 APEX 控制器正运动学（`forward_kinematics`）核对 | `fk_reconcile.json` |
| `scripts/probe_gripper_caliper.sh` | 90C 软垫空闭合零位 `pad_inward_offset_m` 与夹爪卡尺测宽 | `gripper_caliper.json` |
| `scripts/calibrate_handeye.sh` | 两步离线 ChArUco 手眼标定：第一步录制原始视频与关节动作流（`--record`），第二步离线提取静止关键帧、三路共板联合优化并执行留出 `< 3 px` 门禁验收（`--solve-session` / `--solve-captures`） | `handeye_result.json` |
| `scripts/run_sysid.sh` | 时延（`arm_delay_steps`、`gripper_delay_steps`）、步幅与夹爪死区辨识 | `sysid_result.json` |

手眼标定采用两步离线流程，所有原始录像、关节日志与求解结果归档于同一 `--session-dir`。在 `tianji` 容器内（工作目录 `/app`）执行：

```bash
SESSION=/data/_system/debug/tianji_calibration/session
# 第一步：分别录制物理同点裁决（可选）、胸部相机、左/右腕扫描与三路同步校验片段
scripts/calibrate_handeye.sh --record touch_common --session-dir "$SESSION"
scripts/calibrate_handeye.sh --record high --session-dir "$SESSION"
scripts/calibrate_handeye.sh --record left --session-dir "$SESSION"
scripts/calibrate_handeye.sh --record right --session-dir "$SESSION"
scripts/calibrate_handeye.sh --record dual_check --session-dir "$SESSION"

# 第二步：纯离线提取静止关键帧、三路共板联合优化并输出留出 < 3 px 门禁报告
scripts/calibrate_handeye.sh --solve-session "$SESSION"
```

## 离线测试

测试使用 Fake SDK、Modbus 寄存器和合成标定数据，并禁止网络连接。在仓库根目录将源码送入容器后执行：

```bash
tar -cf - hardware/tianji shared |
  ./env.sh exec tianji bash -ec '
    test_root=$(mktemp -d /tmp/tianji-device-tests.XXXXXXXX)
    trap '\''rm -rf -- "$test_root"'\'' EXIT
    tar -xf - -C "$test_root"
    export PROJECT_ROOT="$test_root"
    export SHARED_ROOT="$test_root/shared"
    bash "$test_root/hardware/tianji/scripts/test.sh" -q "$test_root/hardware/tianji/tests"
  '
```

来源与许可信息见 [sources.md](docs/sources.md)，APEX 通信格式见 [apex_protocol.md](docs/apex_protocol.md)。
