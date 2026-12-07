"""Offline Pi05 adapter returning absolute joint/width chunks in physical SI."""

from __future__ import annotations

import json
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
from policy_serving.types import PolicyError

from dual_arm_learning.pi05_package import load_pi05_policy, pi05_config, pi05_processors
from dual_arm_learning.training.bundle import read_model_metadata


class Pi05Adapter:
    """Serialize stateful relative-action processors across concurrent RPC sessions."""

    policy_family = "pi05"

    def __init__(self, config: Any, *, tokenizer_dir: Path, **overrides: Any) -> None:
        started = time.monotonic()
        _, metadata = read_model_metadata(config.model_path)
        self.model_config = pi05_config(metadata, device=config.device, **overrides)
        self.policy = load_pi05_policy(config.model_path, self.model_config)
        self.preprocessor, self.postprocessor = pi05_processors(
            metadata,
            self.model_config,
            tokenizer_dir,
        )
        self.chunk_size = self.model_config.chunk_size
        self.action_dim = len(config.action_joint_names)
        self.camera_names = config.camera_names
        self.camera_width, self.camera_height = config.camera_width, config.camera_height
        profile = json.loads(config.robot_profile_path.read_text())
        self.initial_state = np.asarray(
            [joint["initial"] for joint in profile["joints"]], dtype=np.float32
        )
        self.task_text = config.task_text
        self.predictions = 0
        self._lock = threading.Lock()
        self.load_seconds = time.monotonic() - started
        self.warmup_seconds = 0.0

    def reset(self) -> None:
        with self._lock:
            self.policy.reset()
            self.preprocessor.reset()
            self.postprocessor.reset()

    def predict_raw_chunk(
        self,
        rgb_images: dict[str, np.ndarray],
        joint_positions: np.ndarray,
        *,
        task_text: str = "",
    ) -> np.ndarray:
        import torch

        sample = {"observation.state": torch.from_numpy(joint_positions), "task": task_text}
        sample.update(
            {
                f"observation.images.{name}": torch.from_numpy(image)
                for name, image in rgb_images.items()
            }
        )
        with self._lock, torch.inference_mode():
            batch = self.preprocessor(sample)
            normalized = self.policy.predict_action_chunk(batch)
            absolute = self.postprocessor(normalized)
            self.predictions += 1
            return absolute[0].detach().to(device="cpu", dtype=torch.float32).numpy()

    def warm_up(self) -> None:
        started = time.monotonic()
        images = {
            name: np.zeros((3, self.camera_height, self.camera_width), dtype=np.float32)
            for name in self.camera_names
        }
        result = self.predict_raw_chunk(images, self.initial_state, task_text=self.task_text)
        if result.shape != (self.chunk_size, self.action_dim) or not np.isfinite(result).all():
            raise PolicyError("PROVIDER_MISMATCH", "Pi05 warmup did not return a finite SI chunk")
        self.predictions = 0
        self.warmup_seconds = time.monotonic() - started

    def summary(self) -> dict[str, Any]:
        return {
            "policy": self.policy_family,
            "device": self.model_config.device,
            "chunk_size": self.chunk_size,
            "action_dim": self.action_dim,
            "dtype": self.model_config.dtype,
            "num_inference_steps": self.model_config.num_inference_steps,
            "load_seconds": self.load_seconds,
            "warmup_seconds": self.warmup_seconds,
        }


def load_pi05_adapter(config: Any, *, tokenizer_dir: Path, **overrides: Any) -> Pi05Adapter:
    adapter = Pi05Adapter(config, tokenizer_dir=tokenizer_dir, **overrides)
    adapter.warm_up()
    return adapter
