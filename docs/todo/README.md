# 待办规划索引（TODO）

本目录维护当前活跃的跨阶段架构规划与端到端实施总计划。每份计划包含定型架构共识、分阶段实施清单、进度跟踪表与定量验收门禁；各阶段落地并经实测收敛后，将定型说明同步沉淀到 [`docs/features/`](../features/README.md) 与 [`docs/experiments/`](../experiments/README.md)。

## 活跃计划列表

| 文档 | 主题 | 当前状态 |
| :--- | :--- | :--- |
| [pi05-RL与Sim2Real实施总计划.md](pi05-RL与Sim2Real实施总计划.md) | 面向新双臂强接触任务的 $\pi_{0.5}$ VLA + RL-as-Teacher + Sim2Real 完整实施总计划（整合原强化学习架构与 Real2Sim 协同设计共识） | 阶段三：[x] 工程开发与规范验收已确认，已合入 main；合格 RL pilot 与完整训练归 §6.2；阶段四：[ ] M1～M4 离线工程与规范验收已确认，已合入 `main`；现场硬件项（左爪复装、在线 FK、90C 禁用态 `0x060D` 只读核验、RealSense 锁定、Compare HUD / 右腕 3.204 px）待上电验收，正式采数/训练/闭环归 §6 |
| [实验多版本与推理链路组织方案.md](实验多版本与推理链路组织方案.md) | 第 1～4 期：配置与数据/模型变体、相机子集与策略后处理、Runtime 录制/归位/交互循环、评测对照汇总 | `[x]` 全 4 期已完成并合入 main（第 1～3 期 `350387b`、`dc978b4`、`22bcdf9`；第 4 期已完成离线专项与双批次 GPU 真渲染 `eval_parallel.sh` + `eval_summary.sh` 血缘反查验收） |

---

目录导航：[文档总索引](../README.md) · [功能说明索引](../features/README.md) · [实验与经验索引](../experiments/README.md) · [根 README](../../README.md) · [Agent 指导与规范](../../AGENTS.md)
