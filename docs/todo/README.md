# 待办规划索引（TODO）

本目录维护当前活跃的跨阶段架构规划与端到端实施总计划。每份计划包含定型架构共识、分阶段实施清单、进度跟踪表与定量验收门禁；各阶段落地并经实测收敛后，将定型说明同步沉淀到 [`docs/features/`](../features/README.md) 与 [`docs/experiments/`](../experiments/README.md)。

## 活跃计划列表

| 文档 | 主题 | 当前状态 |
| :--- | :--- | :--- |
| [pi05-RL与Sim2Real实施总计划.md](pi05-RL与Sim2Real实施总计划.md) | 面向新双臂强接触任务的 $\pi_{0.5}$ VLA + RL-as-Teacher + Sim2Real 完整实施总计划（整合原强化学习架构与 Real2Sim 协同设计共识） | 阶段三：[x] 工程开发与规范验收已确认，已合入 main；合格 RL pilot 与完整训练归 §6.2；阶段四：[ ] M1～M4 离线工程与规范验收已确认，已合入 `main`；现场硬件项（左爪复装、在线 FK、90C 禁用态 `0x060D` 只读核验、RealSense 锁定、Compare HUD / 右腕 3.204 px）待上电验收，正式采数/训练/闭环归 §6 |
| [实验多版本与推理链路组织方案.md](实验多版本与推理链路组织方案.md) | 第 1～4 期：配置与数据/模型变体、相机子集与策略后处理、Runtime 录制/归位/交互循环、评测对照汇总 | `[x]` 全 4 期已完成并合入 `main`（`350387b`、`dc978b4`、`22bcdf9`、`4dcae87`；另 `7168f79` 将 `AGENTS.md §3.5` 双任务四步闭环调整为按需参考） |

## 当前暂停点与下一步待办（SSOT）

- **基线同步（待推送）**：本地 `main` 已合入阶段一～三（`e47c9c9`、`81bcdd1`、`3b0c561`）、阶段四 M1～M4 离线工程（`7249882`）、实验多版本第 1～4 期（`350387b`、`dc978b4`、`22bcdf9`、`4dcae87`）与 `AGENTS.md §3.5` 门禁调整（`7168f79`）。`origin/main` 停在 `350387b`，需在确认后执行 `git push origin main` 推送本地领先提交（含本次文档同步提交）。
- **天机真机现场上电核验（5 项，详见 [总计划 §1.2 与阶段四](pi05-RL与Sim2Real实施总计划.md#12-总进度跟踪表每完成一阶段同步勾选与记录分支证据)）**：
  1. 左臂 90C 夹爪反装固定指复装；
  2. 首次 `--read-only` 上电核验 90C 禁用态 `0x060D` 读数；
  3. 在线运行 `hardware/tianji/scripts/reconcile_fk.sh` 完成 FK 对账；
  4. 锁定三路 RealSense 曝光与白平衡参数并回填 `hardware/tianji/configs/devices.yaml`；
  5. 复核 Compare HUD 实时对齐与右腕重投影误差（当前 `3.204 px`，目标 `< 3.0 px`）。
- **正式采数、训练与 Sim2Real 闭环（详见 [总计划 §6](pi05-RL与Sim2Real实施总计划.md)）**：
  - 使用已落地的实验多版本工具链（`--variant`、`--dataset`、`--tag`、`./eval_parallel.sh`、`./eval_summary.sh`）开展正式 `30 Hz / 640×480` 数据采集；
  - 在工作站（5090 D，注意总计划 §6.5 驱动/库更新后的重启核查）或 Colab 完成 ACT 与 $\pi_{0.5}$ 完整训练及 Sim2Sim 视觉 OOD 评测；
  - 按 §6.0 落地新双臂强接触任务与道具标定，推进 §6.2 RL-as-Teacher 完整训练与规模化采数，以及 Co-training 与四步漏斗真机实测。

---

目录导航：[文档总索引](../README.md) · [功能说明索引](../features/README.md) · [实验与经验索引](../experiments/README.md) · [根 README](../../README.md) · [Agent 指导与规范](../../AGENTS.md)
