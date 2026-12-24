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
        if control != "libero/panda/osc_pose":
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
        self.horizon = {"pi0_libero": 50, "smolvla": 50, "molmoact2_libero": 10}[backend]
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

    def act(self, obs):
        if not self.actions:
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
            reply, rtt_ms = self._exchange(
                "predict", instruction=obs["instruction"], state=state.tolist(), cameras=cameras, width=256, height=256,
                predictions=self.predictions,
            )
            if reply.get("instance_id") != self.info["instance_id"]:
                raise RuntimeError("Policy server instance changed or missing; restart the evaluation")
            count = reply.get("predictions")
            if type(count) is not int or count != self.predictions + 1:
                raise RuntimeError("Unexpected prediction sequence; restart the evaluation")
            self.predictions = count
            actions = np.asarray(reply["action"], dtype=np.float32)
            if reply["steps"] != self.horizon or actions.shape != (self.horizon * 7,) or not np.isfinite(actions).all():
                raise ValueError("Invalid action chunk")
            ms = reply["predict_ms"]
            if not math.isfinite(ms) or ms < 0:
                raise ValueError("Invalid prediction time")
            self.requests.append({"id": self.request_id, "predict_ms": ms, "rtt_ms": rtt_ms})
            self.actions.extend(actions.reshape(self.horizon, 7)[:self.action_steps])
        return self.actions.popleft()

    def close(self):
        # Close the socket and wait for any managed server before publishing a score.
        self.resources.close()
        self.socket = None
