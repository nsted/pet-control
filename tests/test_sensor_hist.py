"""STAGE_1_GATES 1.5: the stacked sensor history. Slot k (oldest first) holds the sensor block of k ticks ago; the last slot equals the previous tick's block; no time/phase feature is added."""
from __future__ import annotations

import numpy as np
import pytest

pytest.importorskip("gymnasium")
pytest.importorskip("mujoco")

from petctl.rl.config import EnvConfig  # noqa: E402
from petctl.rl.env import PetEnv  # noqa: E402

NJ, K = 10, 10
BLK = 9 + 3 * NJ


def test_history_slots_replay_the_past_observations() -> None:
    env = PetEnv(EnvConfig(task="loco_cmd", n_modules=11, episode_s=5.0, action_mode="delta_kp", history=10, task_params={"mit_frame": 1.0, "action_unbounded": 1.0, "sensor_hist": float(K)}))
    o, _ = env.reset(seed=0)
    obs = [o]
    for _ in range(12):
        o, *_ = env.step(np.random.default_rng(len(obs)).uniform(-1, 1, 2 * NJ))
        obs.append(o)
    tail = obs[-1][-K * BLK:].reshape(K, BLK)
    for k in range(1, 6):                                     # slot K - k = the block of k ticks ago; its first 26 entries (gravity, gyro, joint pos, joint vel) equal that tick's obs head
        assert np.allclose(tail[K - k][:26], obs[-1 - k][:26], atol=1e-6), k
    assert not np.array_equal(tail[-1], tail[-2])


def test_obs_size_grows_by_k_blocks_and_default_is_unchanged() -> None:
    mk = lambda k: PetEnv(EnvConfig(task="loco_cmd", n_modules=11, action_mode="delta_kp", task_params={"mit_frame": 1.0, "action_unbounded": 1.0, "sensor_hist": float(k)})).observation_space.shape[0]  # noqa: E731
    assert mk(K) - mk(0) == K * BLK
