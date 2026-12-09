# 天机（TianJi）真机 Real2Sim 标定、系统辨识与仿真对齐

本文记录 TianJi 真机双臂平台（控制器 `172.16.100.2`，双 Changingtek CTAG2F90-C 夹爪，3 路 RealSense + 4 路 V4L2 视触觉）面向 `marvin` MuJoCo 仿真场景（`stack` / `handover`）的 Real2Sim 第一阶段完整标定过程、定位到的关键问题与已生效修复、回填参数总表及量化对齐验收结果。

> 设计基线与指标门禁见[天机 Real2Sim 标定与实施方案](../features/天机Real2Sim标定与实施方案.md)。

---

## 1. 标定与验证流程总览

| 阶段 | 执行入口与方式 | 实测目的 |
| :--- | :--- | :--- |
| **Step A：FK 对齐** | `scripts/reconcile_fk.sh`（`tianji` 容器内） | 多姿态只读比对 URDF 与 APEX 控制器正运动学，消除关节轴向与基座坐标系偏差 |
| **Step B：夹爪与指形实测** | `scripts/probe_gripper_caliper.sh --side both --mode empty` + 卡尺实测 | 获取 90C 空闭合软垫零位编码器读数 `pad_inward_offset_m` 与指座/硅胶尺寸 |
| **Step C：手眼、桌面与内参** | `scripts/calibrate_handeye.sh`（1:1 ChArUco PDF、`--record` 原始视频+关节流录制、`--solve-session` 离线共板联合优化与留出验证） | 先落盘原始视频与 TCP 关节动作流，再离线提取静止关键帧、三路共享同一 `T_base_board` 联合优化并执行留出 `< 3 px` 门禁 |
| **Step D：伺服系统辨识** | `scripts/run_sysid.sh --arm {left,right} --live` + MuJoCo 回放对比 | 辨识关节/夹爪传输延迟、单步限速与死区并在 MuJoCo 中同轨迹对比 |
| **仿真回填与叠加验证** | 更新 `assembly.py`、场景 YAML 与 `profile.json` 摘要，在同关节角抓拍真机与仿真画面（当前全仓基线 `640×480`；初版标定阶段曾使用 `320×240`） | 验证视觉重投影 `< 3 px` 与全链路闭环回归 |

---

## 2. 关键问题、根因分析与已生效修复

### 2.1 URDF 关节轴向反转与肩部导出残差

- **现象**：首次执行 FK 核对时，URDF 与 APEX 正运动学在多组非零姿态下出现明显旋转与位置偏差。
- **根因**：[`Marvin_Stand_M6_2026.4.8.urdf`](../../shared/robots/marvin/urdf/Marvin_Stand_M6_2026.4.8.urdf) 中 `Arm_R3_Joint`、`Arm_R5_Joint`、`Arm_L3_Joint`、`Arm_L6_Joint` 的旋转轴方向为 `0 0 -1`，与真机 APEX 控制方向相反；同时 `Arm_L1_Joint` 存在 `-0.0013483 m` 的 CAD 导出残留，腕部 `Arm_{L,R}7_Joint` 的 `rpy` 存在低精度截断。
- **修复**：统一上述 4 个关节轴向为 `0 0 1`（同步取反 `marvin_stack.yaml` / `marvin_handover.yaml` / `stack_paths.yaml` / `profile.json` 中对应初始关节符号以维持物理姿态不变），清零 `Arm_L1_Joint` `x` 残差并补全 14 位 `π/2`；在 `fk_reconcile.py` 中补充 `Arm_*_gripper_base` 到 APEX 法兰旋转转换与 6 姿态自动核对。
- **结果**：左臂 `max_pos=0.004 mm / max_rot=0.0013°`，右臂 `max_pos=0.004 mm / max_rot=0.0017°`（门禁 `< 0.5 mm / < 0.05°`）。

### 2.2 机座物理肩宽 `422 mm`（`±0.211 m`）定案

- **现象**：APEX `currentPose` 基于控制器内部肩宽 `±0.1745 m`（`349 mm`）报告末端位置，与原厂 URDF 名义肩宽 `±0.2005 m`（`401 mm`）单边相差 `26.0 mm`。在两批独立手眼标定数据（`v1` 与高质量 `session_v2`）中，按 `401 mm` URDF 正运动学分别由左右腕独立求解同一静止标定板时，均稳定出现 `Δy = left - right ≈ -18.3 ~ -24.95 mm` 的纯横向固定偏置（与 `349 mm` 假说预期的 `+52 mm` 符号相反，说明实物比原厂 URDF 更宽而非更窄）。
- **多路独立证据收敛到 `422 mm`（`±0.211 m`）**：
  1. **裸金属机座直尺实测**：拆开胸壳直测机座肩部安装段，中间黑色立柱架宽 `80 mm`（`±40 mm`），两侧银色 J1 定子端面各约 `90 mm`，左右 J1 固定端面总跨距约 `260 mm`（`±130 mm`），比 `ZJ_Robot_link.STL` 的 `239 mm`（`±119.5 mm`）宽 `21 mm`；加上 `Arm_L1_Link.STL` 端面至 J2 轴心的 `81 mm/侧`，物理肩宽为 `260 + 2×81 = 422 mm`（`±0.211 m`）。
  2. **`session_v2` 真实角点肩宽扫描**：在 `W = 401 mm` 下，左右单臂非线性重投影 LM 各自已达亚像素（`0.567 / 0.447 px`），但解出的同一块板 `y` 相差 `-20.18 mm`（`AX=XB` 差 `-24.95 mm`），联合留出最大误差 `4.30 px`（门禁失败）；将肩宽更新为 `W = 422 mm`（`±0.211 m`）后，左右单臂 LM 独立板位 `y` 差收敛至 **`0.82 mm`**（`-91.06` vs `-91.88 mm`），`AX=XB` 独立板差收敛至 `6.37 mm`（`Δy = -3.95 mm`，`v1` 上为 `+2.70 mm`，两批数据跨零分布），三路留出与未参与拟合的 `session_v3` 三相机同步 `dual_check` 全部通过 `< 3.0 px` 硬门禁。
  3. **`cam_high` 真机 vs 仿真叠图验证**：在双臂垂直姿态与 `real_overlay_snapshot` / `session_v3` 双臂画面中，`W = 401 mm` 时仿真右爪整体向内偏左约 `10 px`，改为 `W = 422 mm` 后左右两臂 90C 夹爪主体与指端边缘同时精准贴合真机图像。
- **修复**：在 [`Marvin_Stand_M6_2026.4.8.urdf`](../../shared/robots/marvin/urdf/Marvin_Stand_M6_2026.4.8.urdf) 中将 `Arm_L1_Joint` / `Arm_R1_Joint` 的原点 `y` 由 `±0.2005 m` 更新为 **`±0.211 m`**，并同步更新 [`fk_reconcile.py`](../../hardware/tianji/src/robot_backend_hardware/tianji/calibration/fk_reconcile.py) 的 `URDF_NOMINAL_SHOULDER_Y_M = 0.211`（APEX 对账偏置 `stand_shoulder_delta_y_mm = ±36.5 mm`，候选帧名 `urdf_stand_211mm`）。

### 2.3 `cam_high` 视野裁剪黑边与低分辨率角点丢失

- **现象**：`cam_high`（D435i，出厂原始 `640×480`）按原 `target_fovy_deg: 55.0°` 重映射至 `320×240` 时，画面边缘出现 `42.65%` 黑色无像素填充区；且标定时在 `640×480` 下仅稳定检测到 `8/24` 个 ChArUco 角点。
- **根因**：`55.0°` 垂直视场角超出 D435i 原始 `~42°` 有效垂直视场，导致 `cv2.remap` 在上下左右外圈填充黑边；标定远距离下 `640×480` 像素分辨率不足以亚像素识别全部 24 个角点（1280×720 与 640×480 共享同一物理 RGB 光学坐标系，仅像素缩放不同）。
- **修复**：在 [`devices.yaml`](../../hardware/tianji/configs/devices.yaml)、[`marvin_stack.yaml`](../../shared/scenarios/marvin/mujoco/stack/configs/simulation/scene/marvin_stack.yaml) 与 [`marvin_handover.yaml`](../../shared/scenarios/marvin/mujoco/handover/configs/simulation/scene/marvin_handover.yaml) 中统一将 `cam_high` 的 `fovy` 收紧至 `42.0°`（消除黑边），并将腕部 D405 统一设为 `60.0°`；`handeye_recorder.py` 采集 `cam_high` 时优先以 `1280×720` 采集，角点检出率提升至 `22–24/24`，PnP RMS `0.130–0.147 px`。此外因胸架视角斜视在 `transport`/`lower` 阶段会被右臂遮挡 `source`（`cam_right_wrist` 全程可见），同步在 [`stack_campaign.yaml`](../../shared/scenarios/marvin/mujoco/stack/configs/runtime/stack_campaign.yaml) 将该两阶段 `cam_high.source` 质量规则调整为 `record_only`。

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

### 2.7 工作站 UDP `:9101` 端口抢占与稳态窗配置

- **现象**：首次在线抓拍时关节读数在 `~1.5 s` 后冻结，查明工作站后台 HAL 进程（`server/main.py`）持续占用 UDP `:9101` 导致状态缓存停止刷新；而 TCP `get_state` 通道全程实时更新（`~55 ms` RTT）。
- **修复**：在 [`ApexClient`](../../hardware/tianji/src/robot_backend_hardware/tianji/apex_sdk/client.py) 增加 `enable_udp: bool = True` 参数及 `get_state_tcp()` / `get_joint_positions_tcp()`，标定工具全程采用 `enable_udp=False` 纯 TCP 轮询，并内置零外部依赖的 MJPEG + JSON HUD 网页引导服务（`--preview-port 8765`）。

### 2.8 双臂标定板 `~19–25 mm` 偏差排查与两步离线共板联合标定升级

- **现象与定位**：复查第一批采集数据时发现左右腕各自独立求解的静止桌面标定板位置相差 `18.94 mm`（`left - right = [+4.46, -18.30, +1.98] mm`，姿态差 `0.807°`）。旧求解器在差值 `>= 15 mm` 时选取波动更小的左腕板位作为全局基准，而原重投影报告却用右腕自己的板位评估右腕（`1.628 px`），掩盖了统一坐标系下右腕实际高达 `7.725 px` 的重投影误差。
- **排除假说与统计检验**：
  1. **排除 MuJoCo 模型加载误差**：36 帧腕部姿态逐帧对账，标定程序与 MuJoCo 场景算出的腕相机位置最大仅差 `0.00058 mm`。
  2. **排除角点漏检**：仅保留完整 24 角点帧（左右各 11 帧）重算，两侧板位仍相差 `18.49 mm`。
  3. **排除“少数坏帧拖累”假说**：对第一批 18+18 帧做 450 次随机丢帧抽样（每臂随机丢 3 / 6 / 9 帧）及 1～6 轮按残差迭代剔除最差帧，左右独立板位差始终锁死在 `15.2–26.1 mm`（中位数 `19.2–19.6 mm`，`Δy ≈ -18.5 mm`）；强行剔除每臂最差 6 帧虽能让剩余 12 帧留出降到 `2.4–2.7 px`，但会把右腕外参扭偏 `33.2 mm / 3.25°`（`z` 从 `-87.6 mm` 缩至 `-63.9 mm`，违背物理支架位置），且被剔除帧误差立刻反弹至 `3.95–4.74 px`。
  4. **排除出厂内参漂移并锁定真因**：新采集 `session_v2` 的出厂焦距自检偏差仅 `[-0.00%, -0.08%]`（左）/ `[+0.13%, +0.55%]`（右），旋转条件数由旧数据 `7.33` 改善至 `3.90 / 3.87`（`J1` 跨度 `161.1° / 131.5°`），排除内参与激励不足后结合裸机座直尺实测最终锁定真因为物理肩宽 `422 mm`（见 2.2 节）。
- **修复**：将标定流程重构为两步离线架构（[`handeye_recorder.py`](../../hardware/tianji/src/robot_backend_hardware/tianji/calibration/handeye_recorder.py) + [`handeye_charuco.py`](../../hardware/tianji/src/robot_backend_hardware/tianji/calibration/handeye_charuco.py)）：
  1. **第一步在线录制**（`--record {high,left,right,dual_check,touch_common,table_touch}`）：主循环连续落盘 MJPG 原始视频与帧单调时间戳（`RealSenseStream.get_frame_with_meta()`），独立线程持续记录 TCP 关节轨迹 `motion_*.jsonl`。
  2. **第二步离线提取与共板优化**（`--solve-session`）：按时间戳对齐插值并严格筛选静止平台（默认 `0.6 s` 内 `ptp <= 0.15°` + 帧间图像差分防拖影），落盘原始亚像素角点，使用纯 NumPy Levenberg-Marquardt 联合优化唯一共享 `T_base_board` 与三路相机外参，内置 3 折 `interleaved` / `contiguous` 留出验证、独立 `dual_check` 同步核验、出厂焦距自检与逐点 `< 3.0 px` + 双臂板差 `< 12 mm` 硬门禁；同时修复 [`camera_config.py`](../../simulation/mujoco/src/robot_backend_sim/common/config/camera_config.py) 中 `CameraConfig` 四元数在嵌套模型重校验时二次归一化产生的 1 ULP 偏差。

---

## 3. 已回填参数与量化验收结果

### 3.1 仿真核心回填参数总表

| 参数类别 | 目标文件 | 回填/修正值 |
| :--- | :--- | :--- |
| **URDF 轴向、肩宽与残差** | `shared/robots/marvin/urdf/Marvin_Stand_M6_2026.4.8.urdf` | `Arm_L3/L6`、`Arm_R3/R5` 轴 `0 0 1`；`Arm_L1_Joint` / `Arm_R1_Joint` `y = ±0.211 m`（`422 mm` 物理肩宽）；`Arm_L1` `x=0`；`Arm_*7` 精确 `π/2` |
| **指端几何与 TCP** | `simulation/mujoco/src/robot_backend_sim/marvin/assembly.py` | `TCP_Y_OFFSET_M = -0.244`；沿局部 `X` 轴开合；指座 `size=[0.0075, 0.0195, 0.010]`（`15×39×20 mm`）；硅胶 `size=[0.0025, 0.0115, 0.010]`（`5×23×20 mm`） |
| **夹爪软垫零位** | `marvin_stack.yaml` / `marvin_handover.yaml` | `pad_inward_offset_m: 0.0058` |
| **伺服动力学** | `marvin_stack.yaml` / `marvin_handover.yaml` | `arm_delay_steps: 17`, `max_joint_step_rad: 0.0175`, `gripper_delay_steps: 50`, `gripper_deadband_m: 0.0003` |
| **延迟跟随容差** | `shared/robots/marvin/profiles/control/marvin_control.yaml` | `position_tolerances`: 臂 `0.060 rad` / 爪 `0.006 m`；`velocity_tolerances`: 臂 `0.080 rad/s` / 爪 `0.050 m/s` |
| **交接软垫垂度裕量** | `handover_paths.yaml` / `marvin_handover_task.yaml` | `handover.block_center_offset_m[2]: 0.112`、`success.box_bottom_tolerance_m: 0.003`（补偿 5 mm 硅胶夹持垂度与箱底压入） |
| **桌面高度** | `marvin_stack.yaml` / `marvin_handover.yaml` | `task.table.top_z: 0.725`（`session_v2_final` 实测 `0.725391 m`，倾斜 `0.515°`） |
| **三摄外参** | [空桌](../../shared/robots/marvin/configs/simulation_scene.yaml) / [Stack](../../shared/scenarios/marvin/mujoco/stack/configs/simulation/scene/marvin_stack.yaml) / [Handover](../../shared/scenarios/marvin/mujoco/handover/configs/simulation/scene/marvin_handover.yaml) | 三场景使用同一组归档外参，俯视 FOV 为 `42.0°`，双腕 FOV 为 `60.0°`，分辨率为 `640×480` |
| **档案相机摘要** | 空桌、Stack 和 Handover 的 `profiles/robot/profile.json` | 按当前场景相机声明计算 `calibration_digest` |

### 3.2 原 Real2Sim 标定与验证

- **FK 对齐**（`fk_reconcile.json`）：左 `0.004 mm / 0.0013°`，右 `0.004 mm / 0.0017°`（通过 `< 0.5 mm / < 0.05°`）。
- **伺服延迟对齐**（`sysid_sim_vs_real_verify.json`）：左臂相位差 `+2 ms`、右臂 `+1 ms`，J6–J7 RMSE `0.126°`（通过 `< 10 ms`）。
- **`320×240` 共板留出与三相机同步复核**（`session_v2_final/handeye_result.json`，`W = 422 mm`，全部使用原始检测角点 `detected_corners`，**`VALIDATION GATE (<3.0 px): PASSED`**）：
  - **独立双臂板位一致度**：`gap = 6.37 mm`（`delta_xyz = [-4.82, -3.95, +1.29] mm`，`rot_diff = 0.315°`，门禁 `< 12.0 mm`），单臂 LM 板位 `y` 差 `0.82 mm`，桌面 `top_z = 0.725391 m`（倾角 `0.515°`）。
  - **`cam_high`**（`n = 8`）：`in_sample rms = 0.070 / max = 0.124 px`，`interleaved rms = 0.070 / max = 0.128 px`（`>=3px: 0/192`）；独立 `dual_check`（`n = 6`）：`rms = 0.224 / max = 0.345 px`（`0/144`）。
  - **`cam_left_wrist`**（`n = 12`，`cond = 3.90`，`dfocal = [-0.00%, -0.08%]`）：`in_sample rms = 0.639 / max = 1.192 px`，`interleaved rms = 0.762 / max = 1.495 px`，`contiguous rms = 0.953 / max = 1.624 px`（`>=3px: 0/274`）；独立 `dual_check`（`n = 6`）：`rms = 0.470 / max = 1.001 px`（`0/122`）。
  - **`cam_right_wrist`**（`n = 19`，`cond = 3.87`，`dfocal = [+0.13%, +0.55%]`）：`in_sample rms = 0.509 / max = 1.488 px`，`interleaved rms = 0.764 / max = 2.573 px`，`contiguous rms = 0.615 / max = 1.812 px`（`>=3px: 0/454`）；独立 `dual_check`（`n = 6`）：`rms = 1.518 / max = 1.690 px`（`0/54`）。
- **视觉叠加验收**（`session_v2_final/overlay_v1_422mm_closed.png`）：`cam_high` 视角下左右两臂 90C 夹爪主体与指端边缘均与仿真绿框精准重合（消除原 `401 mm` 下右臂向内偏约 `10 px` 的错位），左右腕相机指尖深度与真机一致。

### 3.3 640×480 归档候选

用原始 AVI、帧时间戳和关节时序重提取训练样本，恢复左腕 1 个和右腕 5 个稳态样本。两段原始双臂验证录像留作独立复验。同一段右腕录像的最大逐点误差从 `3.380 px` 降到 `3.204 px`，超限角点从 `1,067/1,746` 降到 `395/1,746`。空桌、Stack 和 Handover 使用这组外参，`640×480 <3 px` 门槛仍未通过。

---

## 4. 留存资产与后续现场待办

- **留存标定数据包**：最终定案产物位于 `output/_system/debug/tianji_calibration/session_v2_final/`（含 `handeye_result.json`、`extracted_captures.json` 与 `overlay_v1_422mm_closed.png`）；早期基线与偏差排查复算结果分别留存于 `output/_system/debug/tianji_calibration/` 与 `output/_system/debug/tianji_board_alignment/`。
- **现场后续待办**（开始真实任务数采前补齐）：
  1. 复装左侧夹爪反向安装的固定手指（仿真侧已在 `assembly.py` 与 URDF 中对齐 90C 局部 `X` 开合轴并闭合连杆/指座间隙）；
  2. 下次真机上电时在 `tianji` 容器内补跑一次在线 `scripts/reconcile_fk.sh`，记录 `URDF_NOMINAL_SHOULDER_Y_M = 0.211`（`stand_shoulder_delta_y_mm = ±36.5 mm`）下的实时对账档案；
  3. 首次现场只读核验需另获现场人工授权。确认两侧 90C 在保持禁用且不写使能寄存器的情况下，能否从 `0x060D` 读到有效、连续的新鲜开度；同时复核臂和夹爪无状态变更写入。若禁用态反馈无效或过期，停止核验，不以使能兜底。离线假寄存器的解码结果不是现场证据；
  4. 实物堆叠/交接任务道具到位后，使用 `probe_gripper_caliper.sh --mode block` 实测压缩夹持宽度并测定实物表面尺寸、位置与质量回填对应场景配置。
