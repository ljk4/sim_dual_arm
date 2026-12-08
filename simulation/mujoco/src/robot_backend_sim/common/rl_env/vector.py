"""Use Gymnasium's process isolation and seed/reset semantics directly."""

from collections.abc import Callable, Sequence

import gymnasium as gym
from gymnasium.vector import AsyncVectorEnv, AutoresetMode, SyncVectorEnv, VectorEnv


def make_vector_env(
    factories: Sequence[Callable[[], gym.Env]],
    *,
    parallel: bool = True,
    max_concurrency: int | None = None,
) -> VectorEnv:
    """Create independent models, servo histories and optional EGL contexts.

    NEXT_STEP preserves terminal observations; training must skip the following
    reset-only transition. Spawn avoids inheriting EGL or PyTorch state.
    max_concurrency bounds simultaneous asynchronous reset/step calls while
    retaining one independent process per environment; synchronous calls stay serial.
    """
    if not factories:
        raise ValueError("at least one environment factory is required")
    kwargs = {"autoreset_mode": AutoresetMode.NEXT_STEP}
    if parallel:
        return AsyncVectorEnv(factories, context="spawn", max_concurrency=max_concurrency, **kwargs)
    return SyncVectorEnv(factories, **kwargs)
