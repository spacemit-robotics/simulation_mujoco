# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""LocoManiLab G1 episodes with the simulator's SONIC controller."""

import hashlib
from pathlib import Path

import numpy as np


def make_cases(tasks, ids, episodes, max_steps):
    cases = []
    if not ids or len(ids) != len(set(ids)) or any(i < 0 or i >= len(tasks) for i in ids):
        raise ValueError(f"Expected unique task IDs in [0, {len(tasks) - 1}]")
    for i in ids:
        t = tasks[i]
        if (t.robot, t.backend, t.sonic_ckpt, t.action_horizon) != ("G1FloatingBody", "sonic", "v1_1", 64):
            raise ValueError(f"Unsupported LocoManiLab controller or action space: {t.name}")
        for ep in range(episodes):
            cases.append({
                "id": f"atomic/seen/{i}/{ep}", "task": i, "name": t.name, "instruction": t.prompt,
                "initial_state": ep, "scene_id": t.scene_id, "scene_seed": t.scene_seed,
                "jitter_seed": t.jitter_seed + ep, "reset_jitter": t.reset_jitter,
                "reset_object_jitter": t.reset_object_jitter, "max_steps": max_steps or t.max_steps,
                "genuine_min_steps": t.genuine_min_steps,
            })
    return cases


class LocoManiLab:
    control = "locomanilab/g1/sonic_v1_1"

    def __init__(self, suite, task_ids, episodes, max_steps):
        if suite != "atomic/seen":
            raise ValueError("Expected LocoManiLab suite atomic/seen")
        import g1_bridge
        import mujoco
        import onnxruntime
        from locomanilab.benchmark import TASKS_FILE, select_tasks
        from locomanilab.runtime import sim_client

        self.sim = sim_client
        self.tasks = select_tasks(suite)
        ids = list(range(len(self.tasks))) if task_ids is None else task_ids
        self.cases = make_cases(self.tasks, ids, episodes, max_steps)
        self.info = {
            "env": "locomanilab", "suite": suite, "task_ids": ids, "episodes_per_task": episodes,
            "max_steps": max_steps, "control": self.control, "control_hz": 50, "controller_backend": "onnx-cpu",
            "tasks_sha256": hashlib.sha256(TASKS_FILE.read_bytes()).hexdigest(),
            "versions": {"mujoco": mujoco.__version__, "onnxruntime": onnxruntime.__version__, "numpy": np.__version__},
        }
        self.checkpoint = Path(g1_bridge.__file__).resolve().parents[1] / "checkpoints/sonic/v1_1/g1"
        for name in ("policy.yaml", "model_encoder.onnx", "model_decoder.onnx"):
            if not (self.checkpoint / name).is_file():
                raise FileNotFoundError(self.checkpoint / name)
        self.env = None
        self.current = None

    def _open(self, task):
        self.close()
        self.args = self.sim.parse_args([
            "--env", task.env, "--scene-id", str(task.scene_id), "--fixed-scene",
            "--scene-seed", str(task.scene_seed), "--robot", task.robot, "--backend", task.backend,
            "--inference-backend", "onnx-cpu", "--policy-config", str(self.checkpoint / "policy.yaml"),
            "--reset-jitter", str(task.reset_jitter), "--reset-object-jitter", str(task.reset_object_jitter),
            "--jitter-seed", str(task.jitter_seed), "--control-freq", str(self.info["control_hz"]),
        ])
        config = self.sim.build_controller_config(self.args)
        # GR00T supplies motion tokens directly; the joystick planner is not used.
        config["composite_controller_specific_configs"].pop("planner_path", None)
        self.env = self.sim.make_env(self.args, config)
        self.base = getattr(self.env, "unwrapped", self.env)
        self.zero = np.zeros(self.env.action_dim)
        self.current = task

    def reset(self, case):
        task = self.tasks[case["task"]]
        if task != self.current:
            self._open(task)
        self.max_steps = case["max_steps"]
        raw = self.env.reset()
        self.sim._apply_reset_jitter(self.env, self.base, self.args, raw, episode=case["initial_state"])
        # Jitter advances the physics state but robosuite still caches the pre-jitter camera frame.
        raw = self.base._get_observations(force_update=True)
        case["state_sha256"] = self.sim._initial_state_digest(self.base)["sha256"]
        self.controller = self.env.robots[0].composite_controller
        self.case = case
        return self._observation(raw)

    def _observation(self, raw):
        from sim2real.vla.observation import projected_gravity, split_state

        ego = np.ascontiguousarray(raw[f"{self.sim.EGO_CAMERA}_image"][::-1])
        obs = {"cameras": {"ego_view": ego}, "instruction": self.current.prompt}
        if not self.controller.accepts_vla_action:
            obs["settling"] = True
            return obs
        if "first_rgb_sha256" not in self.case:
            self.case["first_rgb_sha256"] = {"ego_view": hashlib.sha256(ego).hexdigest()}
        joints = self.sim.canonical_joint_pos(self.controller, raw)
        state = {name: v.reshape(-1) for name, v in split_state(joints).items()}
        state["projected_gravity"] = projected_gravity(self.sim.base_quat_wxyz(raw))
        obs["state"] = state
        return obs

    def step(self, action):
        # Settling consumes simulation steps, but neither actions nor policy RNG.
        if action is not None:
            self.controller.set_vla_action(action)
        raw = self.env.step(self.zero)[0]
        success = action is not None and self.base._check_success()
        return self._observation(raw), "success" if success else None

    @staticmethod
    def views(obs):
        return {"G1 head": obs["cameras"]["ego_view"]}

    def close(self):
        if self.env is not None:
            self.env.close()
            self.env = self.current = None
            self.base = self.controller = None
