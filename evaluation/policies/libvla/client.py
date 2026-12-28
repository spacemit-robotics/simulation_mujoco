# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""PC client for a single resident libvla policy over ZeroMQ TCP."""

import math
from collections import deque
from contextlib import ExitStack
from time import perf_counter

import msgpack
import numpy as np
import zmq


G1_CONTROL = "locomanilab/g1/sonic_v1_1"
G1_ACTIONS = {"motion_token": 64, "left_hand_joints": 7, "right_hand_joints": 7}
GR1_CONTROL = "robocasa/gr1/arms_waist_fourier_hands"
GR1_JOINTS = {"left_arm": 7, "right_arm": 7, "left_hand": 6, "right_hand": 6, "waist": 3}


def named_actions(fields, widths, horizon, steps):
    if not isinstance(fields, dict) or fields.keys() != widths.keys():
        raise ValueError("Missing or unexpected action fields")
    chunk = {}
    for name, width in widths.items():
        values = np.asarray(fields[name], dtype=np.float32)
        if values.shape != (horizon * width,) or not np.isfinite(values).all():
            raise ValueError(f"Invalid action field: {name}")
        chunk[name] = values.reshape(horizon, width)
    return [{name: values[i] for name, values in chunk.items()} for i in range(steps)]


class RemotePolicy:
    def __init__(self, endpoint, action_steps, timeout_ms, *, service=None):
        self.endpoint = endpoint
        self.service = service
        self.resources = ExitStack()
        self.action_steps = action_steps
        self.timeout_ms = timeout_ms
        self.socket = None
        self.request_id = 0
        self.actions = deque()
        self.requests = []

    def connect(self, control):
        if control not in ("libero/panda/osc_pose", G1_CONTROL, GR1_CONTROL):
            raise ValueError(f"Unsupported libvla controller: {control}")
        if self.service is not None:
            self.endpoint = self.resources.enter_context(self.service)
        print(f"Connecting to policy server at {self.endpoint}", flush=True)
        self.socket = zmq.Context.instance().socket(zmq.REQ)
        self.resources.callback(self.socket.close, linger=0)
        self.socket.setsockopt(zmq.SNDTIMEO, self.timeout_ms)
        self.socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)
        self.socket.setsockopt(zmq.MAXMSGSIZE, 65536)
        self.socket.connect(self.endpoint)
        hello, _ = self._exchange("hello")
        self.info = hello["policy"]
        if not isinstance(self.info.get("instance_id"), str) or not self.info["instance_id"]:
            raise ValueError("Missing policy server instance ID")
        self.predictions = self.info.get("predictions")
        if type(self.predictions) is not int or self.predictions < 0:
            raise ValueError("Invalid initial prediction sequence")
        backend = self.info["backend"]
        self.g1 = control == G1_CONTROL
        self.gr1 = control == GR1_CONTROL
        # The same controller can serve policies with different chunk and replan lengths.
        if self.gr1:
            horizons = {"gr00t_n15_robocasa_gr1": (16, 16)}
        elif self.g1:
            horizons = {"gr00t_n17": (64, 20)}
        else:
            horizons = {"pi0_libero": (50, 10), "smolvla": (50, 10), "molmoact2_libero": (10, 10),
                        "gr00t_n17_libero": (16, 8)}
        if backend not in horizons:
            raise ValueError(f"Policy {backend} does not support {control}")
        self.horizon, default_steps = horizons[backend]
        if self.action_steps is None:
            self.action_steps = default_steps
        if not 1 <= self.action_steps <= self.horizon:
            raise ValueError(f"{backend}: --action-steps must be in [1, {self.horizon}]")
        self.info.update(adapter="libvla", action_steps=self.action_steps, endpoint=self.endpoint)
        self.camera_keys = ("camera1", "camera2") if backend == "smolvla" else ("agent", "wrist")

    def _exchange(self, kind, **data):
        self.request_id += 1
        packet = msgpack.packb(dict(id=self.request_id, type=kind, **data), use_bin_type=True)
        start = perf_counter()
        try:
            self.socket.send(packet)
            raw = self.socket.recv()
        except zmq.Again as exc:
            raise TimeoutError(f"No response to {kind} at {self.endpoint}") from exc
        elapsed = (perf_counter() - start) * 1000
        reply = msgpack.unpackb(raw, raw=False)
        if reply.get("id") != self.request_id:
            raise ValueError("Unexpected response ID")
        if "error" in reply:
            raise RuntimeError(reply["error"])
        if reply.get("type") != kind:
            raise ValueError("Unexpected response type")
        return reply, elapsed

    def reset(self, case):
        self.actions.clear()
        self.requests.clear()

    def _inputs(self, obs):
        if self.g1 or self.gr1:
            rgb = obs["cameras"]["ego_view"]
            width, height = (320, 240) if self.g1 else (256, 256)
            if rgb.dtype != np.uint8 or rgb.shape != (height, width, 3):
                raise ValueError("Bad ego_view RGB8 frame")
            return dict(cameras={"ego_view": rgb.tobytes()}, width=width, height=height,
                        state={key: values.tolist() for key, values in obs["state"].items()})
        cameras = {}
        for source, key in zip(("agent", "wrist"), self.camera_keys):
            rgb = obs["cameras"][source]
            if rgb.dtype != np.uint8 or rgb.shape != (256, 256, 3):
                raise ValueError(f"Bad {source} RGB8 frame")
            # The LIBERO images are upside down relative to the policy training inputs.
            cameras[key] = rgb[::-1, ::-1].tobytes()
        state = np.asarray(obs["state"], dtype=np.float32)
        if state.shape != (8,) or not np.isfinite(state).all():
            raise ValueError("Expected eight finite state values")
        return dict(cameras=cameras, width=256, height=256, state=state.tolist())

    def act(self, obs):
        if self.g1 and obs.get("settling"):
            return None
        if not self.actions:
            reply, rtt_ms = self._exchange("predict", instruction=obs["instruction"],
                                           predictions=self.predictions, **self._inputs(obs))
            if reply.get("instance_id") != self.info["instance_id"]:
                raise RuntimeError("Policy server instance changed or missing; restart the evaluation")
            count = reply.get("predictions")
            if type(count) is not int or count != self.predictions + 1:
                raise RuntimeError("Unexpected prediction sequence; restart the evaluation")
            self.predictions = count
            if reply["steps"] != self.horizon:
                raise ValueError("Invalid action horizon")
            if self.g1 or self.gr1:
                widths = G1_ACTIONS if self.g1 else GR1_JOINTS
                actions = named_actions(reply["action"], widths, self.horizon, self.action_steps)
            else:
                values = np.asarray(reply["action"], dtype=np.float32)
                if values.shape != (self.horizon * 7,) or not np.isfinite(values).all():
                    raise ValueError("Invalid action chunk")
                actions = values.reshape(self.horizon, 7)[:self.action_steps]
                if self.info["backend"] == "gr00t_n17_libero":
                    # GR00T uses 1 for open; Panda OSC uses -1 for open.
                    actions[:, 6] = np.sign(0.5 - actions[:, 6])
            ms = reply["predict_ms"]
            if not math.isfinite(ms) or ms < 0:
                raise ValueError("Invalid prediction time")
            self.requests.append({"id": self.request_id, "predict_ms": ms, "rtt_ms": rtt_ms})
            self.actions.extend(actions)
        return self.actions.popleft()

    def close(self):
        # Close the socket and wait for any managed server before publishing a score.
        self.resources.close()
        self.socket = None
