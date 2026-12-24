# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""LIBERO task and Panda control adapter. Task assets belong to LIBERO."""

import hashlib
import random
from importlib.metadata import version

import numpy as np

SUITES = {"spatial": "libero_spatial", "object": "libero_object", "goal": "libero_goal",
          "long": "libero_10", "90": "libero_90"}
SETTLE_STEPS = 10
CONTROL_HZ = 20
NO_OP = np.array([0, 0, 0, 0, 0, 0, -1], dtype=np.float32)


def axis_angle(quat):
    """LIBERO returns end-effector orientation as (x, y, z, w)."""
    w = np.clip(quat[3], -1.0, 1.0)
    denominator = np.sqrt(max(1.0 - w * w, 0.0))
    if denominator < 1e-10:
        return np.zeros(3, dtype=np.float32)
    return (np.asarray(quat[:3]) / denominator * (2 * np.arccos(w))).astype(np.float32)


def observation(raw, instruction):
    state = np.concatenate((raw["robot0_eef_pos"], axis_angle(raw["robot0_eef_quat"]),
                            raw["robot0_gripper_qpos"][:2])).astype(np.float32)
    return {"instruction": instruction, "state": state,
            "cameras": {"agent": raw["agentview_image"], "wrist": raw["robot0_eye_in_hand_image"]}}


def make_cases(suite, task_ids, episodes):
    count = suite.get_num_tasks()
    ids = list(range(count)) if task_ids is None else task_ids
    if not ids or len(set(ids)) != len(ids) or any(i < 0 or i >= count for i in ids):
        raise ValueError(f"Expected distinct task IDs in [0, {count})")
    cases, states = [], {}
    for tid in ids:
        task = suite.get_task(tid)
        initial = suite.get_task_init_states(tid)
        if not 1 <= episodes <= len(initial):
            raise ValueError(f"Task {tid} has {len(initial)} initial states; requested {episodes} episodes")
        seen = set()
        for i in range(episodes):
            key = f"{suite.name}/{tid}/{i}"
            states[key] = np.asarray(initial[i]).copy()
            digest = hashlib.sha256(states[key].tobytes()).hexdigest()
            if digest in seen:
                raise ValueError(f"Duplicate initial state for task {tid} at index {i}")
            seen.add(digest)
            cases.append({"id": key, "task": tid, "name": task.name, "instruction": task.language,
                          "initial_state": i, "state_sha256": digest, "reset_seed": i})
    return cases, states


class Libero:
    control = "libero/panda/osc_pose"

    def __init__(self, suite, task_ids, episodes, max_steps):
        from libero.libero import benchmark

        self.suite = benchmark.get_benchmark_dict()[SUITES[suite]](task_order_index=0)
        self.cases, self.states = make_cases(self.suite, task_ids, episodes)
        self.max_steps = max_steps
        self.info = {
            "env": "libero", "suite": self.suite.name, "control": self.control, "task_order_index": 0,
            "task_ids": list(dict.fromkeys(case["task"] for case in self.cases)), "control_hz": CONTROL_HZ,
            "max_steps": max_steps, "settle_steps": SETTLE_STEPS, "episodes_per_task": episodes,
            "versions": {name: version(name) for name in ("hf_libero", "mujoco", "robosuite", "numpy")},
        }
        self.env = None

    def reset(self, case):
        from libero.libero.envs import OffScreenRenderEnv

        self.close()
        self.instruction = case["instruction"]
        # Restoring MuJoCo state does not undo appearance choices made during scene construction.
        # Keep LIBERO's global random generators separate from the policy's noise stream.
        py_state, np_state = random.getstate(), np.random.get_state()
        try:
            random.seed(case["reset_seed"])
            np.random.seed(case["reset_seed"])
            self.env = OffScreenRenderEnv(
                bddl_file_name=self.suite.get_task_bddl_file_path(case["task"]),
                robots=["Panda"], controller="OSC_POSE", control_freq=CONTROL_HZ,
                camera_heights=256, camera_widths=256,
            )
            self.env.reset()
        finally:
            random.setstate(py_state)
            np.random.set_state(np_state)
        self.env.set_init_state(self.states[case["id"]])
        for _ in range(SETTLE_STEPS):
            raw, _, done, _ = self.env.step(NO_OP.copy())
            if done:
                raise RuntimeError("LIBERO terminated during settling")
        obs = observation(raw, self.instruction)
        case["first_rgb_sha256"] = {
            name: hashlib.sha256(rgb.tobytes()).hexdigest() for name, rgb in obs["cameras"].items()
        }
        return obs

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (7,) or not np.isfinite(action).all():
            raise ValueError("Expected seven finite Panda controls")
        raw, _, done, _ = self.env.step(action)
        outcome = "success" if self.env.check_success() else ("failure" if done else None)
        return observation(raw, self.instruction), outcome

    @staticmethod
    def views(obs):
        """Display both cameras in policy orientation without changing the raw observation."""
        return {"External": obs["cameras"]["agent"][::-1, ::-1], "Wrist": obs["cameras"]["wrist"][::-1, ::-1]}

    def close(self):
        if self.env is not None:
            self.env.close()
            self.env = None
