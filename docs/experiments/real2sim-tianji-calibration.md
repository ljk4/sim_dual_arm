# 天机（TianJi）真机 Real2Sim 标定、系统辨识与仿真对齐

本文记录 TianJi 真机双臂平台（控制器 `172.16.100.2`，双 Changingtek CTAG2F90-C 夹爪，3 路 RealSense + 4 路 V4L2 视触觉）面向 `marvin` MuJoCo 仿真场景（`stack` / `handover`）的 Real2Sim 第一阶段完整标定过程、定位到的关键问题与已生效修复、回填参数总表及量化对齐验收结果。

> 设计基线与指标门禁见[天机 Real2Sim 标定与实施方案](../features/天机Real2Sim标定与实施方案.md)。

---

## 1. 标定与验证流程总览

| 阶段 | 执行入口与方式 | 实测目的 |
| :--- | :--- | :--- |
| **Step A：FK 对齐** | `./env.sh exec tianji scripts/reconcile_fk.sh` | 多姿态只读比对 URDF 与 APEX 控制器正运动学，消除关节轴向与基座坐标系偏差 |
| **Step B：夹爪与指形实测** | `scripts/probe_gripper_caliper.sh --side both --mode empty` + 卡尺实测 | 获取 90C 空闭合软垫零位编码器读数 `pad_inward_offset_m` 与指座/硅胶尺寸 |
| **Step C：手眼、桌面与内参** | `scripts/calibrate_handeye.sh`（1:1 ChArUco PDF、`--auto-capture-arm`、实时 MJPEG+HUD 引导） | Eye-in-Hand 优先联合解算三路相机外参、桌面 `top_z`，并用双臂触地与尺度扫描互校 |
| **Step D：伺服系统辨识** | `scripts/run_sysid.sh --arm {left,right} --live` + MuJoCo 回放对比 | 辨识关节/夹爪传输延迟、单步限速与死区并在 MuJoCo 中同轨迹对比 |
| **仿真回填与叠加验证** | 更新 `assembly.py`、场景 YAML 与 `profile.json` 摘要，在同关节角抓拍真机与仿真 `320×240` 画面 | 验证视觉重投影 `< 3 px` 与全链路闭环回归 |

---

## 2. 关键问题、根因分析与已生效修复

### 2.1 URDF 关节轴向反转与肩部导出残差

- **现象**：首次执行 FK 核对时，URDF 与 APEX 正运动学在多组非零姿态下出现明显旋转与位置偏差。
- **根因**：[`Marvin_Stand_M6_2026.4.8.urdf`](../../shared/robots/marvin/urdf/Marvin_Stand_M6_2026.4.8.urdf) 中 `Arm_R3_Joint`、`Arm_R5_Joint`、`Arm_L3_Joint`、`Arm_L6_Joint` 的旋转轴方向为 `0 0 -1`，与真机 APEX 控制方向相反；同时 `Arm_L1_Joint` 存在 `-0.0013483 m` 的 CAD 导出残留，腕部 `Arm_{L,R}7_Joint` 的 `rpy` 存在低精度截断。
- **修复**：统一上述 4 个关节轴向为 `0 0 1`（同步取反 `marvin_stack.yaml` / `marvin_handover.yaml` / `stack_paths.yaml` / `profile.json` 中对应初始关节符号以维持物理姿态不变），清零 `Arm_L1_Joint` `x` 残差并补全 14 位 `π/2`；在 `fk_reconcile.py` 中补充 `Arm_*_gripper_base` 到 APEX 法兰旋转转换与 6 姿态自动核对。
- **结果**：左臂 `max_pos=0.004 mm / max_rot=0.0013°`，右臂 `max_pos=0.004 mm / max_rot=0.0017°`（门禁 `< 0.5 mm / < 0.05°`）。

### 2.2 机座肩宽 `401 mm` vs `349 mm` 假说排除

- **现象**：APEX `currentPose` 基于控制器内部肩宽 `±0.1745 m`（`349 mm`）报告末端位置，与 URDF 名义肩宽 `±0.2005 m`（`401 mm`）单边相差 `26.0 mm`。因手持 `150 mm` 钢尺无法跨胸腔直测，存在模型与实物肩宽不一致的风险。
- **判据设计**：分别由左腕 `cam_left_wrist`（18 帧）与右腕 `cam_right_wrist`（18 帧）独立通过 Eye-in-Hand 解算同一静止桌面 ChArUco 标定板在机器人基座系下的位姿 `T_base_board`。若真机物理肩宽为 `349 mm`，按 `401 mm` URDF 正运动学推算的两侧标定板 Y 向差值（`left - right`）应呈现约 `+0.052 m` 系统偏差；若为 `401 mm` 则接近 `0`。
- **实测证据与结论**：左臂解算板中心 `[0.6354, +0.1272, 0.7260] m`，右臂解算 `[0.6310, +0.1455, 0.7240] m`，`dual_arm_board_delta_y = -0.0183 m`（符号与 `+0.052 m` 相反），姿态仅差 `0.807°`，Z 仅差 `1.98 mm`。由此排除 `349 mm` 窄肩宽假说，确认物理机座符合 URDF 的 `401 mm`（`±0.2005 m`）。

### 2.3 `cam_high` 视野裁剪黑边与低分辨率角点丢失

- **现象**：`cam_high`（D435i，出厂原始 `640×480`）按原 `target_fovy_deg: 55.0°` 重映射至 `320×240` 时，画面边缘出现 `42.65%` 黑色无像素填充区；且标定时在 `640×480` 下仅稳定检测到 `8/24` 个 ChArUco 角点。
- **根因**：`55.0°` 垂直视场角超出 D435i 原始 `~42°` 有效垂直视场，导致 `cv2.remap` 在上下左右外圈填充黑边；标定远距离下 `640×480` 像素分辨率不足以亚像素识别全部 24 个角点（1280×720 与 640×480 共享同一物理 RGB 光学坐标系，仅像素缩放不同）。
- **修复**：在 [`devices.yaml`](../../hardware/tianji/configs/devices.yaml)、[`marvin_stack.yaml`](../../shared/scenarios/marvin/mujoco/stack/configs/simulation/scene/marvin_stack.yaml) 与 [`marvin_handover.yaml`](../../shared/scenarios/marvin/mujoco/handover/configs/simulation/scene/marvin_handover.yaml) 中统一将 `cam_high` 的 `fovy` 收紧至 `42.0°`（消除黑边），并将腕部 D405 统一设为 `60.0°`；`handeye_charuco.py` 采集 `cam_high` 时优先以 `1280×720` 采集，角点检出率提升至 `22–24/24`，PnP RMS `0.130–0.147 px`。此外因胸架视角斜视在 `transport`/`lower` 阶段会被右臂遮挡 `source`（`cam_right_wrist` 全程可见），同步在 [`stack_campaign.yaml`](../../shared/scenarios/marvin/mujoco/stack/configs/runtime/stack_campaign.yaml) 将该两阶段 `cam_high.source` 质量规则调整为 `record_only`。

### 2.4 Changingtek 90C 夹爪空闭合探测与左侧反装硬件异常

- **现象**：初始 `probe_gripper_caliper.sh` 发送闭合指令后立即提前退出；调整等待逻辑后，右爪平稳闭合至 `11.59 mm`，而左爪在 `70.35 mm` 处提前触发 `torque_reached`（无报警 `alarm=0`），且空载张开内距测得左 `73 mm` vs 右 `78 mm`。
- **根因**：
  1. `gripper_caliper.py` 读取到上一动作残留的 `is_holding` 标志位并缺少 `reopen` 完成等待。
  2. 现场核对确认**左爪固定手指安装方向装反**（`real_overlay_cam_left_wrist.png` 中塑料基座可见不对称偏位），导致左爪中程受机械限位阻力在 `25%` 闭合力度下提前触及力矩保护。
- **修复与结论**：在 [`gripper_caliper.py`](../../hardware/tianji/src/robot_backend_hardware/tianji/calibration/gripper_caliper.py) 中清理动作前状态、默认限制速度 `15%`/力度 `25%` 并等待回张到位；采信机械装配正常的右爪实测零位 `11.59 mm` → `pad_inward_offset_m = 0.0058 m`，左爪反装手指列为后续真机采数前必做的硬件复装项。

### 2.5 矩形指尖几何与桌面 `top_z` / ChArUco 尺度互校

- **现象**：真机指端装配 `20×39×15 mm` 3D 打印指座与前端平齐的 `20×23×5 mm` DeepTouch 硅胶软垫，无法闭合形成传统四点枢轴触碰尖端；按“指尖到法兰约 `220 mm`”的目测估距计算双臂平贴桌面触地采样（`table_plane_touches`）时，得到 `tip_z = 0.7713 m`（左）/ `0.7654 m`（右），比 ChArUco 视觉解算桌面 `top_z = 0.725–0.726 m` 高约 `42 mm`。
- **排查与互校**：
  1. 对 `cam_left_wrist` / `cam_right_wrist` 各 18 帧做标定板印刷尺度敏感度扫描（`0.90–1.06`），两侧手眼一致度在 `scale = 1.00` 时同时取得全局最小值（左 `1.62 mm`、右 `3.59 mm`），证明标定板为精确 1:1 打印且 `table.top_z = 0.725 m` 可信。
  2. 结合 150 mm 尺量程分段估算误差与四连杆物理特性：闭合过程中 55 mm 四连杆顺着 `-Y` 向外圆弧伸长 `Arm_L_axial1_Joint ≈ +17.4 mm`，因此 `Arm_*_gripper_base` 到硅胶前端真实张开长度为 **`0.244 m`**（全闭合态达到 **`~0.262 m`**），与桌面实测 `0.9875 - 0.725 ≈ 0.2625 m` 完全一致。
- **修复**：采用 Eye-in-Hand 优先联合解算架构（先求解 `cam_{left,right}_wrist`，再反推 `T_base_board`、`table.top_z` 与 `cam_high`）；在 [`assembly.py`](../../simulation/mujoco/src/robot_backend_sim/marvin/assembly.py) 中更新 `TCP_Y_OFFSET_M = -0.244` 及实测指座/硅胶几何，回填 `table.top_z: 0.725`。

### 2.6 系统辨识（Sys-ID）双臂追踪稳定性与阶跃限速过滤

- **现象**：单臂发送空中高频正弦追踪轨迹时，控制器报错或仅跟踪单臂不稳；此外，低速小幅值正弦片段的关节单步变化本来就小于真实限速，直接取全域最大变化会将“轨迹幅值”误拟合为 `max_joint_step_rad`。
- **修复**：[`sysid.py`](../../hardware/tianji/src/robot_backend_hardware/tianji/calibration/sysid.py) 改为双臂同步喂入（待测臂激励 + 另一臂原地保位）、增加 `0.5 s` 稳态过渡与夹爪复位、仅从饱和高速段（`act_step > 0.005 rad`）估计限速上限，并完整落盘原始实测轨迹以便仿真回放校验；同时因真机伺服传输延迟（臂 `34 ms` / 夹爪 `100 ms`）会使常规速度跟踪相对无延迟参考产生物理滞后，同步将 [`marvin_control.yaml`](../../shared/robots/marvin/profiles/control/marvin_control.yaml) 的流式跟随容差放宽为与延迟匹配的安全包络（位置 `0.060 rad / 0.006 m`，速度 `0.080 rad/s / 0.050 m/s`），避免示教期误报 `TRACKING_TIMEOUT`。
- **结果**：实测无任何报警（`robotState=2`），测得传输延迟 5 周期（`arm_delay_steps = 17` 对应 20 ms→2 ms 步展开，实际端到端延迟 `~100 ms`）、夹爪延迟 `gripper_delay_steps = 50`（含 deadband `0.0003 m`）、限速 `max_joint_step_rad = 0.0175`。MuJoCo 回放验证（[`sysid_sim_vs_real_verify.json`](../../output/_system/debug/tianji_calibration/sysid_sim_vs_real_verify.json)）：左/右臂 J6–J7 跟踪 RMSE `0.1263° / 0.1256°`，相位差 `+2 ms / +1 ms`（门禁 `< 10 ms`）。

### 2.7 工作站 UDP `:9101` 端口抢占、盲调反馈缺失与稳态窗窄 slit

- **现象**：运行 `--auto-capture-arm left` 时，第 1 帧完成后关节移动计数与位置差保持 `0.0`，不再触发第 2 帧；切换网页预览后确认实时画面与角点正常，但关节读数在 `~1.5 s` 后冻结；随后在 `table_touch` 阶段，虽然关节静止极差 `ptp = 0.0°`，脚本仍触发 `TimeoutError`。
- **根因**：
  1. `ss -lunp | grep 9101` 查明工作站后台原有 HAL 进程（`server/main.py`）持续占用 UDP `:9101`，`ApexClient` 默认绑定同一 UDP 端口导致内核投递被抢占、状态缓存停止刷新；而 TCP `get_state` 通道全程实时更新（`~55 ms` RTT）。
  2. `table_touch` 稳态判断原实现每轮耗时 `~155 ms`（`55 ms` RTT + `100 ms` sleep），却同时要求 `history` 剪枝窗口 `<= 0.8 s` 且首尾差 `>= 0.7 s`，导致时间窗口跨越 `0.8 s` 时首元素被剪掉而不断回落到 `< 0.7 s`。
- **修复**：
  1. 在 [`ApexClient`](../../hardware/tianji/src/robot_backend_hardware/tianji/apex_sdk/client.py) 增加 `enable_udp: bool = True` 参数及 `get_state_tcp()` / `get_joint_positions_tcp()`，`handeye_charuco.py` 全流程改为 `enable_udp=False` 纯 TCP 轮询，不与工作站既有服务冲突。
  2. 在 [`handeye_charuco.py`](../../hardware/tianji/src/robot_backend_hardware/tianji/calibration/handeye_charuco.py) 内置零外部依赖的 MJPEG + JSON HUD 网页引导服务（`--preview-port 8765`，实时显示进度条、角点、RMS、最近位姿差、稳定度及颜色状态栏），并把 `table_touch` 稳态历史窗放宽为 `now - t <= 1.5 s` 与 `>= 0.6 s`。

---

## 3. 已回填参数与量化验收结果

### 3.1 仿真核心回填参数总表

| 参数类别 | 目标文件 | 回填/修正值 |
| :--- | :--- | :--- |
| **URDF 轴向与残差** | `shared/robots/marvin/urdf/Marvin_Stand_M6_2026.4.8.urdf` | `Arm_L3/L6`、`Arm_R3/R5` 轴 `0 0 1`；`Arm_L1` `x=0`；`Arm_*7` 精确 `π/2` |
| **指端几何与 TCP** | `simulation/mujoco/src/robot_backend_sim/marvin/assembly.py` | `TCP_Y_OFFSET_M = -0.244`；指座 `size=[0.010, 0.0195, 0.0075]`（`20×39×15 mm`）；硅胶 `size=[0.010, 0.0115, 0.0025]`（`20×23×5 mm`） |
| **夹爪软垫零位** | `marvin_stack.yaml` / `marvin_handover.yaml` | `pad_inward_offset_m: 0.0058` |
| **伺服动力学** | `marvin_stack.yaml` / `marvin_handover.yaml` | `arm_delay_steps: 17`, `max_joint_step_rad: 0.0175`, `gripper_delay_steps: 50`, `gripper_deadband_m: 0.0003` |
| **延迟跟随容差** | `shared/robots/marvin/profiles/control/marvin_control.yaml` | `position_tolerances`: 臂 `0.060 rad` / 爪 `0.006 m`；`velocity_tolerances`: 臂 `0.080 rad/s` / 爪 `0.050 m/s` |
| **交接软垫垂度裕量** | `handover_paths.yaml` / `marvin_handover_task.yaml` | `handover.block_center_offset_m[2]: 0.112`、`success.box_bottom_tolerance_m: 0.003`（补偿 5 mm 硅胶夹持垂度与箱底压入） |
| **桌面高度** | `marvin_stack.yaml` / `marvin_handover.yaml` | `task.table.top_z: 0.725` |
| **`cam_high` 外参** | `marvin_stack.yaml` / `marvin_handover.yaml` | `camera_mount: [0.101645, 0.022997, 1.209233]`, `quat_wxyz: [0.620038, 0.335817, -0.3461, -0.618866]`, `fovy: 42.0` |
| **`cam_left_wrist` 外参** | `marvin_stack.yaml` / `marvin_handover.yaml` | `pos: [0.011935, -0.129929, 0.087466]`, `quat_wxyz: [0.00322, -0.007124, -0.494509, -0.869138]`, `fovy: 60.0` |
| **`cam_right_wrist` 外参** | `marvin_stack.yaml` / `marvin_handover.yaml` | `pos: [-0.002787, -0.112888, -0.087564]`, `quat_wxyz: [0.496711, -0.866922, -0.018394, -0.037224]`, `fovy: 60.0` |
| **档案相机摘要** | `stack/profiles/robot/profile.json` / `handover/profiles/robot/profile.json` | 随三路相机参数重算并同步更新 `calibration_digest` |

### 3.2 量化门禁与视觉叠加验收

- **FK 对齐**（`fk_reconcile.json`）：左 `0.004 mm / 0.0013°`，右 `0.004 mm / 0.0017°`（通过 `< 0.5 mm / < 0.05°`）。
- **伺服延迟对齐**（`sysid_sim_vs_real_verify.json`）：左臂相位差 `+2 ms`、右臂 `+1 ms`，J6–J7 RMSE `0.126°`（通过 `< 10 ms`）。
- **`320×240` 重投影与叠加对比**（`overlay_verify.json` 与 `overlay_compare_cam_*.png`）：
  - `cam_high`（5 视角）：`mean = 0.007 px`、`rms = 0.008 px`、`max = 0.016 px`
  - `cam_left_wrist`（18 视角）：`mean = 0.590 px`、`rms = 0.786 px`、`max = 2.328 px`
  - `cam_right_wrist`（18 视角）：`mean = 1.389 px`、`rms = 1.628 px`、`max = 3.820 px`
  - 全部满足均值/RMS `< 3.0 px` 门禁，同关节角 50/50 融合与轮廓叠加图贴合机械臂与指尖前端边缘。

---

## 4. 留存资产与后续现场待办

- **完整标定数据包**（共 24 项原始/结果文件 + 4 项叠加验证文件）：已同步留存在 `output/_system/debug/tianji_calibration/`，关键证据包括：
  - `fk_reconcile.json`、`gripper_caliper.json`
  - `handeye_captures.json`、`handeye_result.json`
  - `sysid_left.json`、`sysid_right.json`、`sysid_result.json`、`sysid_sim_vs_real_verify.json`
  - `real_overlay_snapshot.json`、`real_overlay_cam_*.png`、`sim_overlay_cam_*.png`、`overlay_compare_cam_*.png`、`overlay_verify.json`
- **现场后续待办**（开始真实任务数采前补齐）：
  1. 复装左侧夹爪反向安装的固定手指，使左右指基座与最大开度恢复机械对称；
  2. 实物堆叠/交接任务道具到位后，使用 `probe_gripper_caliper.sh --mode block` 实测压缩夹持宽度并测定实物表面尺寸、位置与质量回填对应场景配置。
