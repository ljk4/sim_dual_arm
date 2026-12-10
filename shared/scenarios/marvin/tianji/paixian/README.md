# `marvin/tianji/paixian`

天机真机右臂排线任务（基于外部 `deeptouch_dualarm` LeRobot v3.0 拖动示教数据集导入，使用原始未去畸变 RealSense 相机流 `/app/configs/devices_raw.yaml`）。

## 常用入口

- **导入 3 摄完整多版本数据集（`paixian1126`）**（`lerobot` 容器）：
  ```bash
  scripts/import_external_dataset.sh \
    --robot marvin --backend tianji --task paixian \
    --source-dir output/marvin/tianji/paixian/datasets/external/paixian1126 \
    --mapping shared/scenarios/marvin/tianji/paixian/configs/learning/external_mapping.yaml \
    --dataset paixian1126
  ```
- **导入 2 摄训练变体（`paixian1126_cam2`，剔除被遮挡的 `cam_left_wrist` 并共享划分）**（`lerobot` 容器）：
  ```bash
  scripts/import_external_dataset.sh \
    --robot marvin --backend tianji --task paixian \
    --variant shared/scenarios/marvin/tianji/paixian/configs/learning/variants/cam2.yaml \
    --source-dir output/marvin/tianji/paixian/datasets/external/paixian1126 \
    --mapping shared/scenarios/marvin/tianji/paixian/configs/learning/external_mapping.yaml \
    --dataset paixian1126_cam2
  ```
- **ACT 训练（本地容器）**（`lerobot` 容器）：
  ```bash
  scripts/train.sh --robot marvin --backend tianji --task paixian \
    --dataset paixian1126_cam2 --hardware auto --mode full --tag cam2
  ```
- **ACT 训练（Google Colab）**：在本机 [sync_drive_rclone.ipynb](../../../../../docs/colab/sync_drive_rclone.ipynb) 设置 `ROBOT="marvin"`、`BACKEND="tianji"`、`TASK="paixian"`、`DATASET_NAME="paixian1126_cam2"` 运行第 4 节上传，再在 [train_act_colab.ipynb](../../../../../docs/colab/train_act_colab.ipynb) 使用相同参数（配合 `CONVERT_MODE="fetch"`、`TAG="cam2"`）训练并回传。
- **策略服务**（`lerobot` 容器）：
  ```bash
  scripts/serve_policy.sh --robot marvin --backend tianji --task paixian
  ```
- **真机后端（先 `--read-only` 复核，现场确认安全后再切 `--enable-motion`）**（`tianji` 容器）：
  ```bash
  scripts/backend.sh --robot marvin --backend tianji --task paixian --role policy --read-only
  ```
- **Runtime 有界块推理**（`runtime` 容器）：
  ```bash
  scripts/run_policy.sh --robot marvin --backend tianji --task paixian
  ```
