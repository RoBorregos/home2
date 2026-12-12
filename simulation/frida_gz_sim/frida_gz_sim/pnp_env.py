"""Gymnasium env over the RL sim: one step = one whole pick-and-place episode with the chosen parameters.

    env = gymnasium.make("FridaPickAndPlace-v0", space={"/manipulation_core": {"pick_method": ["geometric", "gpd"]}})

Needs a sim started with --rl. The action picks one value per parameter of `space` (the episodes.py
--params format, lists only); reset() is /sim/episode/reset and the reward comes from the episode's RESULT line.
"""

import os
import re
import time

import gymnasium as gym
import numpy as np
import rclpy
from frida_gz_sim.episode_runner import DEFAULT_COMMAND, Runner, run_episode

# Reward weights: the knobs that decide what the policy learns
PLACED = 1.0  # per object placed
WASTED_ATTEMPT = -0.2  # per pick or place that failed
SIM_SECOND = -0.002  # per sim second the episode took


def score(result: str, sim_s: float) -> float:
    """Reward of one episode from its RESULT text, e.g. "success placed 3 attempts 3"."""
    found = re.search(r"placed (\d+) attempts (\d+)", result)  # none after a timeout
    placed, attempts = map(int, found.groups()) if found else (0, 0)
    return PLACED * placed + WASTED_ATTEMPT * (attempts - placed) + SIM_SECOND * sim_s


class PickAndPlaceEnv(gym.Env):
    # No observation, every episode starts from the saved scene; add scene features when the best parameters depend on it
    observation_space = gym.spaces.Box(0.0, 1.0, (1,), np.float32)

    def __init__(self, space: dict, command=DEFAULT_COMMAND, timeout=900.0, log_dir=""):
        self.choices = [
            (node, name, values)
            for node, names in space.items()
            for name, values in names.items()
        ]
        self.action_space = gym.spaces.MultiDiscrete(
            [len(values) for _, _, values in self.choices]
        )
        self.command, self.timeout, self.count = command, timeout, 0
        domain = os.environ.get("ROS_DOMAIN_ID", "0")
        self.log_dir = (
            log_dir
            or f"/workspace/sim_logs/gym/{time.strftime('%Y%m%d_%H%M%S')}_domain{domain}"
        )
        if not rclpy.ok():
            rclpy.init()
        self.runner = Runner()
        if not self.runner.sim_time_only():
            raise RuntimeError(
                "The sim is not on sim time only: start it with --rl (sim_time_only:=true)"
            )
        os.makedirs(self.log_dir, exist_ok=True)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        reply = self.runner.reset_episode()
        if reply is None or not reply.success:
            raise RuntimeError(
                f"episode reset failed: {reply.message if reply else 'no service'}"
            )
        return np.zeros(1, np.float32), {}

    def step(self, action):
        params = {}
        for (node, name, values), index in zip(self.choices, action):
            params.setdefault(node, {})[name] = values[index]
        for node, values in params.items():
            if not self.runner.set_params(node, values):
                raise RuntimeError(f"could not set {values} on {node}")
        log = os.path.join(self.log_dir, f"episode_{self.count:04d}.log")
        self.count += 1
        result, sim_s, wall_s = run_episode(
            self.runner, self.command, log, self.timeout
        )
        info = {"result": result, "params": params, "sim_s": sim_s, "wall_s": wall_s}
        return np.zeros(1, np.float32), score(result, sim_s), True, False, info

    def close(self):
        self.runner.destroy_node()
        rclpy.try_shutdown()


gym.register("FridaPickAndPlace-v0", entry_point=PickAndPlaceEnv)


if __name__ == "__main__":
    # python3 -m frida_gz_sim.pnp_env [space.json [steps]]: checks the reward, then runs a random policy
    import json
    import math
    import sys

    assert math.isclose(score("success placed 3 attempts 3", 100.0), 2.8)
    assert math.isclose(score("failure placed 2 attempts 5", 0.0), 1.4)
    assert math.isclose(score("failure (sim timeout)", 900.0), -1.8)
    if len(sys.argv) > 1:
        with open(sys.argv[1]) as f:
            env = gym.make("FridaPickAndPlace-v0", space=json.load(f))
        for _ in range(int(sys.argv[2]) if len(sys.argv) > 2 else 1):
            env.reset()
            _, reward, _, _, info = env.step(env.action_space.sample())
            print(
                f"reward {reward:.2f} | {info['result']} | {info['params']}", flush=True
            )
        env.close()
