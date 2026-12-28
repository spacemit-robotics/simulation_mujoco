# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""RoboCasa GR1 tabletop tasks with absolute arm, hand and waist targets."""

import hashlib
import random
from importlib.metadata import version

import numpy as np

# Stable IDs follow the robocasa-gr1-tabletop-tasks README, not Gym's global registry.
TASKS = (
    "PnPCupToDrawerClose",
    "PnPPotatoToMicrowaveClose",
    "PnPMilkToMicrowaveClose",
    "PnPBottleToCabinetClose",
    "PnPWineToCabinetClose",
    "PnPCanToDrawerClose",
    "PosttrainPnPNovelFromCuttingboardToBasketSplitA",
    "PosttrainPnPNovelFromCuttingboardToCardboardboxSplitA",
    "PosttrainPnPNovelFromCuttingboardToPanSplitA",
    "PosttrainPnPNovelFromCuttingboardToPotSplitA",
    "PosttrainPnPNovelFromCuttingboardToTieredbasketSplitA",
    "PosttrainPnPNovelFromPlacematToBasketSplitA",
    "PosttrainPnPNovelFromPlacematToBowlSplitA",
    "PosttrainPnPNovelFromPlacematToPlateSplitA",
    "PosttrainPnPNovelFromPlacematToTieredshelfSplitA",
    "PosttrainPnPNovelFromPlateToBowlSplitA",
    "PosttrainPnPNovelFromPlateToCardboardboxSplitA",
    "PosttrainPnPNovelFromPlateToPanSplitA",
    "PosttrainPnPNovelFromPlateToPlateSplitA",
    "PosttrainPnPNovelFromTrayToCardboardboxSplitA",
    "PosttrainPnPNovelFromTrayToPlateSplitA",
    "PosttrainPnPNovelFromTrayToPotSplitA",
    "PosttrainPnPNovelFromTrayToTieredbasketSplitA",
    "PosttrainPnPNovelFromTrayToTieredshelfSplitA",
)
JOINTS = {"left_arm": 7, "right_arm": 7, "left_hand": 6, "right_hand": 6, "waist": 3}


def joints(data, prefix=""):
    result = {}
    for name, width in JOINTS.items():
        values = np.asarray(data[prefix + name], dtype=np.float32)
        if values.shape != (width,) or not np.isfinite(values).all():
            raise ValueError(f"Invalid GR1 joint vector: {name}")
        # Raw elbow angles can exceed the nominal Gym Box bounds.
        result[name] = values.copy()
    return result


def observation(raw):
    rgb = raw["video.ego_view_bg_crop_pad_res256_freq20"]
    if rgb.shape != (256, 256, 3) or rgb.dtype != np.uint8:
        raise ValueError("Expected a 256x256 GR1 RGB8 frame")
    return {"instruction": raw["annotation.human.coarse_action"], "state": joints(raw, "state."),
            "cameras": {"ego_view": rgb}}


class RoboCasa:
    control = "robocasa/gr1/arms_waist_fourier_hands"

    def __init__(self, task_ids, episodes, max_steps, scene_seed=0):
        ids = list(range(len(TASKS))) if task_ids is None else task_ids
        if not ids or len(set(ids)) != len(ids) or any(i < 0 or i >= len(TASKS) for i in ids):
            raise ValueError(f"Expected distinct task IDs in [0, {len(TASKS)})")
        if episodes < 1 or scene_seed < 0 or scene_seed + episodes > 2**32:
            raise ValueError("Expected at least one episode and unsigned 32-bit scene seeds")
        self.cases = [
            {"id": f"tabletop/{tid}/{seed}", "task": tid, "name": TASKS[tid],
             "initial_state": seed, "reset_seed": seed}
            for tid in ids for seed in range(scene_seed, scene_seed + episodes)
        ]
        self.max_steps = max_steps
        self.info = {
            "env": "robocasa", "suite": "tabletop", "control": self.control, "task_ids": ids,
            "control_hz": 20, "max_steps": max_steps, "episodes_per_task": episodes, "scene_seed": scene_seed,
        }
        self.env = None

    def reset(self, case):
        import gymnasium as gym
        import robocasa.utils.gym_utils  # noqa: F401  Register gr1_unified environments.

        self.close()
        self.info["versions"] = {name: version(name) for name in ("gymnasium", "mujoco", "robosuite", "numpy")}
        seed = case["reset_seed"]
        env_id = f"gr1_unified/{case['name']}_GR1ArmsAndWaistFourierHands_Env"
        # The constructor samples scene attributes before the first reset.
        py_state, np_state = random.getstate(), np.random.get_state()
        try:
            random.seed(seed)
            np.random.seed(seed)
            self.env = gym.make(env_id, enable_render=True, seed=seed)
            raw, _ = self.env.reset(seed=seed)
        finally:
            random.setstate(py_state)
            np.random.set_state(np_state)
        obs = observation(raw)
        case["instruction"] = obs["instruction"]
        case["first_rgb_sha256"] = {"ego_view": hashlib.sha256(obs["cameras"]["ego_view"].tobytes()).hexdigest()}
        return obs

    def step(self, action):
        targets = {"action." + key: value for key, value in joints(action).items()}
        raw, _, done, truncated, info = self.env.step(targets)
        terminal = "success" if info["success"] else ("failure" if done or truncated else None)
        return observation(raw), terminal

    @staticmethod
    def views(obs):
        return {"GR1 ego view": obs["cameras"]["ego_view"]}

    def close(self):
        if self.env is not None:
            self.env.close()
            self.env = None
