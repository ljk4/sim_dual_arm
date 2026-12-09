# MuJoCo 物理仿真后端

实现双臂机器人在 MuJoCo 中的物理仿真（如 `marvin/mujoco/stack` 与 `marvin/mujoco/handover`）、EGL 离屏相机渲染、轨迹校验与跟随、状态发布和程序示教（Teacher）。运行端通过 ROS 2 Robot API 提交分段轨迹；仿真端校验后执行，并发布实际生效参考和反馈。URDF 与网格等机器人本体资产统一从 [`shared/robots/`](../../shared/robots/marvin/README.md) 加载。

## 目录结构

| 目录 | 说明 |
| :--- | :--- |
| `src/robot_backend_sim/` | 物理引擎封装、运动控制、渲染线程、`common/` 通用机制（含零 ROS `common/rl_env/`）与 `<robot>/<task>/` 对称任务插件（含 `rl_environment.py`、`collection_phases.py`） |
| `configs/` | 仿真端环境变量 `container.env` |
| `docker/` | `Dockerfile` 与 `docker-compose.yml` |
| `scripts/` | 容器内单职责脚本：`backend.sh`（支持 `--role teacher\|policy\|teleop`、`--variant`、`--sync-state-from`、`--no-visualization`）、`mirror.sh`（默认 `30.0 Hz` 状态镜像）、`viewer.sh`、`test.sh` |

## 快速使用

```bash
# 宿主机：启动并进入 MuJoCo 容器
./env.sh up mujoco
./env.sh mujoco

# 宿主机：打开实时只读 3D 视图（需先启动 backend）
./env.sh viewer --robot marvin --backend mujoco --task stack
```

更多用法见 [脚本入口与使用指南](../../docs/features/脚本入口与使用指南.md)。

使用 `--role teleop` 启动实时手柄后端，采集流程见 [手柄遥操采集](../../docs/features/gamepad-teleop.md)。

## 实景背景与分割掩码

在 Marvin 的场景 YAML 中配置 `background.views`。图片相对场景文件解析。固定相机可用 `aligned` 放入同机位同宽高比的空景图，腕部相机可用 `crop` 从实景取裁切。`scale` 和归一化的 `center_x`、`center_y` 可调整裁切位置。

```yaml
background:
  views:
    cam_high: {image: cam_high_empty.png, fit: aligned}
    cam_left_wrist: {image: room.png, fit: crop, scale: 1.1, center_x: 0.4}
```

若要在训练时替换背景，在后端使用的场景 YAML 中只配置 `background.mask_directory`，指向相应方案的 `debug/` 目录。后端保留原 RGB 并写出黑白 PNG，白色表示可替换背景。掩码路径依次为 `<backend_instance_id>/<clock_epoch>/<frame_seq>/<camera>.png`，可用录包 `manifest.json` 的运行身份和 `labels.json` 的相机帧号对齐。
