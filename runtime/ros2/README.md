# ROS 2 运行端（Runtime ROS 2）

ROS 2 运行端负责连接仿真/真机后端（Robot API）与策略服务端（Policy API），完成观测同步、控制调度、示教录制与策略推理客户端。

## 常用入口

- **宿主机并行采集**：仓库根目录 [`./record_parallel.sh`](../../record_parallel.sh)（自动管理多个无界面仿真 worker，支持 `--source teacher|policy`）。
- **容器内脚本**（`scripts/`）：
  - `scripts/build_sdk.sh`：编译 ROS 2 接口包并生成 Policy SDK。
  - `scripts/record.sh`：统一单路数据采集与台账查询入口（子命令 `teacher` / `teleop` / `policy` / `status`）。
  - `scripts/teleop.sh`：无录制纯手柄遥操控制（支持单端与 Real2Sim Lockstep 双端同控）。
  - `scripts/compare_hud.sh`：独立 Real2Sim 实时对照浏览器面板（三摄对照、关节/TCP 误差与一键抓拍）。
  - `scripts/run_policy.sh`：单局（`--once`）或连续交互（`--loop -i`）策略闭环推理客户端（支持 `--variant`、`--record-mode` / `--no-record`、`--auto-home` / `--no-auto-home`）。
  - `scripts/test.sh`：运行容器内 `pytest` 测试。
- **宿主机并行评估与汇总**：仓库根目录 [`./eval_parallel.sh`](../../eval_parallel.sh)（支持 `--runtime-variant`、`--backend-variant`、`--record-mode` / `--no-record`）与 [`./eval_summary.sh`](../../eval_summary.sh)（离线汇总批量与交互 `report.json` 并反查模型血缘，输出 Markdown / CSV）。
- **宿主机录制转视频**：仓库根目录 [`./export_video.sh`](../../export_video.sh)（将单局或批量 MCAP 录制合成为多视角可视化 MP4，默认保存在同目录下）。

使用 `--robot <robot> --backend <backend> --task <task>`（可配 `--variant <name|path>` 叠加单层 `extends` 变体）从 `<shared>/scenarios/<robot>/<backend>/<task>/binding.yaml` 在内存中选择配方。完整参数说明见 [脚本入口与使用指南](../../docs/features/脚本入口与使用指南.md)。

MCAP 录制使用 `zstd_fast` 原生无损块压缩；消息字节、主题和时间戳保持完整，离线读取与审计入口相同。

示教、遥操与推理仿真后端均在 `mujoco` 容器通过 `scripts/backend.sh --role <teacher|teleop|policy>` 启动，用法见 [脚本入口与使用指南](../../docs/features/脚本入口与使用指南.md)。

手柄遥操采集使用 `scripts/record.sh teleop`，仿真与真机操作见 [手柄遥操采集](../../docs/features/gamepad-teleop.md)。

## 目录结构

- `ros/dual_arm_runtime/`：`dual_arm_runtime` 核心 Python 包。
- `configs/`：运行端环境变量 `container.env`。
- `docker/`：`Dockerfile` 与 `docker-compose.yml`。
- `scripts/`：容器内单职责入口脚本。
