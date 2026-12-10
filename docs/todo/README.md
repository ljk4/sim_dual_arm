# 待办规划索引（TODO）

本目录维护当前活跃的跨阶段架构规划与端到端实施总计划。每份计划包含定型架构共识、分阶段实施清单、进度跟踪表与定量验收门禁；各阶段落地并经实测收敛后，将定型说明同步沉淀到 [`docs/features/`](../features/README.md) 与 [`docs/experiments/`](../experiments/README.md)。

## 活跃计划列表

| 文档 | 主题 | 当前状态 |
| :--- | :--- | :--- |
| [pi05-RL与Sim2Real实施总计划.md](pi05-RL与Sim2Real实施总计划.md) | 面向新双臂强接触任务的 $\pi_{0.5}$ VLA + RL-as-Teacher + Sim2Real 完整实施总计划（整合原强化学习架构与 Real2Sim 协同设计共识） | 阶段三：`[x]` 工程开发与规范验收已合入 `main`（`3b0c561`），另合入活动侧特权观测投影与 DR 初始归一化标定（`7427907`）；合格 RL pilot 与完整训练归 §6.2；阶段四：`[ ]` M1～M4 离线工程已合入 `main`（`7249882`）；2026-12-09 已完成在线 `422 mm` FK 对账与三路 RealSense 曝光/白平衡锁定（见下方 5 项明细），左爪复装、90C 真正禁用态 `0x060D` 与右腕重投影（`3.204 px -> < 3.0 px`）待收口，正式采数/训练/闭环归 §6 |
| [实验多版本与推理链路组织方案.md](实验多版本与推理链路组织方案.md) | 第 1～4 期：配置与数据/模型变体、相机子集与策略后处理、Runtime 录制/归位/交互循环、评测对照汇总 | `[x]` 全 4 期已完成并合入 `main`（`350387b`、`dc978b4`、`22bcdf9`、`4dcae87`；另 `7168f79` 将 `AGENTS.md §3.5` 双任务四步闭环调整为按需参考） |

## 当前活跃焦点与暂停点（SSOT）

- **当前活跃任务**：优先基于工作站拖动示教数据集 `paixian1126`（`deeptouch_dualarm` LeRobot v3.0，100 条、`36,396` 原始帧 / `36,296` 转移帧、`30 Hz / 640×480` AV1）在天机真机上用 **ACT** 跑通 `marvin/tianji/paixian` 全链路（[场景说明](../../shared/scenarios/marvin/tianji/paixian/README.md)）：
  - `[x]` 只读复制原始数据集至 `output/marvin/tianji/paixian/datasets/external/paixian1126/`（`3.0G`）；
  - `[x]` 新增通用外部 LeRobot v3.0 导入器（`learning/lerobot/scripts/import_external_dataset.sh`）、原始未 remap 相机配置（`hardware/tianji/configs/devices_raw.yaml`，保持 `auto_exposure: true` / `auto_white_balance: true` 与采集一致）、`hardware/tianji` `--role {teleop,policy}` 阶段校验及 `shared/scenarios/marvin/tianji/paixian/` 配方；
  - `[x]` 完成全量 100 条多版本数据集转换：`paixian1126_cam2`（2 相机 `[cam_high, cam_right_wrist]`，`15G`）与 `paixian1126`（3 相机规范副本，`16G`），两者确定性划分完全一致（`train=86 条 / 31,308 帧`，`validation=14 条 / 4,988 帧`，验证集索引 `[5, 10, 25, 38, 41, 59, 60, 62, 65, 67, 77, 80, 88, 93]`）；
  - `[ ]` 在 `paixian1126_cam2` 上通过 **Google Colab**（[sync_drive_rclone.ipynb](../colab/sync_drive_rclone.ipynb) 第 4 节上传 + [train_act_colab.ipynb](../colab/train_act_colab.ipynb) 拉取训练）完成正式 ACT 训练并拉回模型；
  - `[ ]` 获用户安全授权并确认停用工作站 `TianJi_Robot`（释放 UDP `9101`）后，在真机执行 `--read-only` 观测与 `PolicyService` 2 相机握手，随后在低速限幅（`control_low_speed.yaml`）与 `max_chunks: 10` 边界下完成闭环联调。
- **当前主线基线**：本地 `main` 位于 `af306c2`（较 `origin/main` `6e2595e` 领先 1 个文档提交，待用户推送），已合入阶段一～三（`e47c9c9`、`81bcdd1`、`3b0c561`）、阶段四 M1～M4 离线工程（`7249882`）、实验多版本第 1～4 期（`350387b`、`dc978b4`、`22bcdf9`、`4dcae87`）、`AGENTS.md §3.5` 门禁调整（`7168f79`）、全仓文档同步（`c7c6abd`）、跨平台硬件自适应层（`cefa1c1`，含 `gradient_accumulation_steps` 与动态并行 worker；5090 D 实测 `gpu_32g` / `automatic_workers=15`）、RL 活动侧特权观测投影与 DR 初始归一化标定（`7427907`，留出种子首帧 `max_abs_z` `58.548σ -> 2.209σ`）及 Pi05 Colab 直下流程与天机 RealSense 锁定配置（`6e2595e`）。工作站（`magicbook`，`hy@192.168.5.75`）外部 ACT 项目验收已于 **2026-12-10** 完成；下次上机需将工作站仓库由 `7427907` 同步更新、确认 `TianJi_Robot` 已停用且 UDP `9101` 空闲，并清理根分区 `/`（2026-12-09 实测仅余 `61 GiB` / `94%`，驱动已对齐 `595.112.07`）。
- **【已搁置，待 `marvin/tianji/paixian` 真机链路跑通后恢复】天机 Sim2Real 现场上电核验（5 项，2026-12-09 实测更新，详见 [总计划 §1.2 与 §4.1](pi05-RL与Sim2Real实施总计划.md#12-总进度跟踪表每完成一阶段同步勾选与记录分支证据)）**：
  1. `[ ]` **左臂 90C 反装固定指复装**：尚未复装（断电拆装前注意双夹爪 `0x0100` 实测仍为 `[1]`，未执行夹爪使能/运动）；
  2. `[ ]` **首次 `--read-only` 核验 90C 禁用态 `0x060D` 读数（部分完成，未闭环）**：零写只读驱动验证通过（`modbus_write_calls=0`、`10/10` 有效、`pos_mm=90.0`、`alarm=0`、`enable/disable/set` 均抛 `PermissionError`），**但**获批单次写入 `0x0100=0`（FC `0x06`）返回正常后等待 `0.4 s` 回读仍为 `[1]`（`0x0604=1`、`0x060C=10`），且远程未人工拨动手指；因此尚未验证真正禁用态与人工位移下的 `0x060D` 刷新（需结合 90C 手册/现场断使能确认）；
  3. `[x]` **在线 `422 mm` FK 对账**：已通过纯 TCP `9100` 完成（每臂 6 姿态，`root_direct`）：左臂最大 `0.004306 mm / 0.001344°`，右臂最大 `0.003936 mm / 0.001704°`（[归档](../../output/_system/debug/tianji_calibration/fk_reconcile_20261209_tcp.json)）；
  4. `[x]` **三路 RealSense 曝光/白平衡锁定**：已完成扫参、30 帧频闪检测（`luma_std <= 0.07`）及生产 `RealSenseStream` 双轮并发冷/热重启回读验证（`30.0–30.8 Hz`），已回填 `hardware/tianji/configs/devices.yaml`：`cam_high` `170 / 6500`（D435I CCT 上限，`gain=64`）、`cam_left_wrist` `28000 / 5400`（`gain=16`）、`cam_right_wrist` `30000 / 5200`（`gain=16`）；更换实验室照明后需重测；
  5. `[ ]` **Compare HUD 与右腕重投影复核**：已完成锁定参数的纯 TCP 静态空桌 Real2Sim 叠加复核（[对比图](../../output/_system/debug/real2sim_compare/live_20261209_locked/compare_grid_real_sim_edge.png)，`mean_abs_diff` 由首帧冷启动 `96.87 / 51.39 / 48.83` 降至 `32.71 / 40.34 / 36.10`，双腕指尖轮廓贴合、左腕白指保留 B1 反装偏移）；**未闭环项**：工作站外部 ACT 验收已完成，确认 `TianJi_Robot` 停用、UDP `9101` 空闲后即可复核在线 ROS 实时 Compare HUD，并重采右腕 ChArUco（当前 `3.204 px`，目标 `< 3.0 px`）。
- **【已搁置】正式采数、训练与 Sim2Real 闭环（详见 [总计划 §6](pi05-RL与Sim2Real实施总计划.md)）**：
  - 使用已落地的实验多版本与硬件自适应工具链（`--hardware auto|<profile>`、`--variant`、`--dataset`、`--tag`、`./eval_parallel.sh`、`./eval_summary.sh`）开展正式 `30 Hz / 640×480` 数据采集；
  - 在工作站（5090 D，驱动 `595.112.07` 已对齐，注意 `/` 仅余 `61 GiB`）或 Colab（[`train_pi05_colab.ipynb`](../colab/train_pi05_colab.ipynb) 已切换为 GitHub `git clone`、按固定 `revision` 从 Hugging Face 直下权重/tokenizer 并弹窗掩码输入 `HF_TOKEN`、`HARDWARE="auto"`，Drive 仅传数据集与模型产物，默认 `marvin/mujoco/stack` `smoke` 试训）完成 ACT 与 $\pi_{0.5}$ 训练及 Sim2Sim 视觉 OOD 评测（Colab 端到端与 `t4_16g` `< sm_80` 待实机 GPU 验证）；
  - 待确定 **§6.0 新双臂强接触任务**（当前待定）并完成道具标定后，推进 §6.2 RL-as-Teacher 完整训练与规模化采数，以及 Co-training 与四步漏斗真机实测。

---

目录导航：[文档总索引](../README.md) · [功能说明索引](../features/README.md) · [实验与经验索引](../experiments/README.md) · [根 README](../../README.md) · [Agent 指导与规范](../../AGENTS.md)
