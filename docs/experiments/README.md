# 重要实践与经验

本目录按技术领域归档项目研发过程中经实测验证的故障排查方法、关键根因分析与工程修复经验，仅保留对后续开发、调优与问题定位有长期参考价值的核心结论与边界条件。

## 领域文档导航

| 领域文档 | 覆盖模块 | 核心内容摘要 |
| --- | --- | --- |
| [全链路闭环排查方法](closed-loop-triage.md) | 全栈（`learning` / `runtime` / `simulation`） | 数据回放、模型离线输出、推理执行追踪、物理与评价器对齐，以及故障根因与验收流程 |
| [数据采集、并行录制与模型离线诊断](data-and-model-diagnostics.md) | `runtime`（录制）· `learning`（数据与模型） | 多容器隔离并行示教录制（4 路 3.2 倍吞吐）、Parquet/MCAP/Oracle Follower 100% 物理回放验证、阶段末等待静止帧（32%–47%）导致的单帧模型“近端等待、远端运动”分布特征、按轴有界输出准入（`max_prediction_corrections`）与绝对时间戳凸包融合 |
| [推理窗口调度、过渡重定时与轨迹跟随控制](inference-trajectory-execution.md) | `runtime` · `shared/trajectory` · `simulation/motion` | `target_count=30`（`1.0 s @ 30 Hz`）执行窗口与 `policy.wait_advance_applied` 静止推进、仅限 Policy 的全 16 轴显式过渡重定时与非最终块可刹停边界（`_stop_bounds`）、左右臂跟随偏差预算对称化、分段轨迹提交与本地制动、复位后 `3.0 s` 稳态等待与首次物理停止原因保留，以及长时手柄遥操排错 |
| [仿真接触物理、夹持跟踪与任务评价器](simulation-physics-and-evaluators.md) | `simulation/physics` · `tasks` · `runtime/offline` | 自由物体 `condim=4` 扭转摩擦修复（消除搬运 90° 翻转）与轻物体禁用 `noslip_iterations`、`efc_address >= 0` 有效接触过滤、双指有效夹持预载豁免与零速度容差统一、堆叠局部系 `R.T @ delta` 投影、交接任务箱底 geom 支撑与四阶段空中交接状态机（含离桌参考位姿锁死与左手释放移交修复） |
| [天机真机 Real2Sim 标定、系统辨识与仿真对齐](real2sim-tianji-calibration.md) | `hardware/tianji` · `simulation/marvin` · `shared/robots` | URDF 轴向反转与 `422 mm`（`±0.211 m`）物理肩宽修正、D435i `fovy=42.0°` 去黑边、90C 软垫零位与四连杆指长 `0.244/0.262 m`、UDP `:9101` 改用纯 TCP 轮询、Sys-ID（`+1/+2 ms`），以及两步离线共板联合标定 + 三相机留出 `< 3 px` 门禁验收 |

## 维护准则

- **按领域收敛**：新增实验结论或故障定位经验时，直接合入上述对应领域的文档中，保持知识体系无重复、无冲突。
- **高信噪比**：只记录问题现象、支撑证据、真实根因、已排除假说与最终生效的修复方案；不堆砌日常调试流水、临时备份路径或已废弃的中间过程提示词。
- **可追溯性**：如需查阅早期单次实验原始记录或阶段任务书全文，可通过 `git log -- docs/experiments/` 在 Git 历史中检索。

目录导航：[文档索引](../README.md) · [功能说明](../features/README.md) · [Agent 指导与规范](../../AGENTS.md) · [项目说明](../../README.md)
