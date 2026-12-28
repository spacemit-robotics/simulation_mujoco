# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Optional SSH lifetime management. Observations and actions travel directly over TCP."""

import ipaddress
import os
import queue
import shlex
import subprocess
import threading
from collections import deque
from contextlib import contextmanager


BACKENDS = {
    "libero": {"smolvla": "smolvla", "pi0": "pi0_libero", "molmoact2": "molmoact2_libero",
               "gr00t-n1.7": "gr00t_n17_libero"},
    "locomanilab": {"gr00t-n1.7": "gr00t_n17"},
    "robocasa": {"gr00t-n1.5": "gr00t_n15_robocasa_gr1"},
}


def server_command(target, environment, model, port, seed):
    address = ipaddress.IPv4Address(target.split("@", 1)[-1])
    if address.is_unspecified or address.is_multicast or address.is_loopback:
        raise ValueError("--k3 requires [user@]board-IPv4")
    if not 1 <= port <= 65535 or not 0 <= seed <= 0xffffffff:
        raise ValueError("Expected a valid port and unsigned 32-bit seed")
    if model not in BACKENDS.get(environment, {}):
        raise ValueError(f"Unsupported evaluation policy: {environment} {model}")
    command = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "-o", "StrictHostKeyChecking=yes",
               "-o", "ClearAllForwardings=yes"]
    if alias := os.environ.get("EVALUATION_HOST_KEY_ALIAS"):
        command.extend(["-o", f"HostKeyAlias={alias}"])
    args = shlex.join([environment, model, "--bind", str(address),
                       "--port", str(port), "--seed", str(seed), "--exit-on-eof"])
    prefix = os.environ.get("EVALUATION_K3_PREFIX", "spacemit_robot/output/staging")
    launcher = prefix.rstrip("/") + "/bin/start_policy.sh"
    remote = f"exec flock -n -E 75 -F /tmp/k3-inference-bench.lock {shlex.quote(launcher)} {args}"
    return [*command, "--", target, remote], f"tcp://{address}:{port}"


@contextmanager
def managed_server(target, environment, model, port, seed):
    command, endpoint = server_command(target, environment, model, port, seed)
    backend = BACKENDS[environment][model]
    ready = f"{backend} ready on {endpoint} (".encode()
    events = queue.Queue()
    tail = deque(maxlen=8)

    # Drain verbose engine logs throughout the run, keeping just the most recent diagnostics.
    def drain(stream):
        for line in stream:
            tail.append(line[-512:])
            if line.startswith(ready):
                events.put(True)
        events.put(False)

    print(f"Starting {environment} {model} on {endpoint}", flush=True)
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, start_new_session=True) as proc:
        reader = threading.Thread(target=drain, args=(proc.stdout,))
        reader.start()
        try:
            try:
                started = events.get(timeout=60)
            except queue.Empty:
                raise TimeoutError("Timed out waiting for K3 policy_server") from None
            if not started:
                if proc.wait(timeout=5) == 75:
                    raise RuntimeError("K3 is busy: another inference process holds the lock")
                raise RuntimeError(f"K3 policy failed to start: {b''.join(tail).decode(errors='replace').strip()}")
            print(f"{environment} {model} ready on {endpoint}", flush=True)
            yield endpoint
        finally:
            # EOF reaches the server via this SSH session. Never kill an existing service by name or port.
            proc.stdin.close()
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                proc.kill()
                raise RuntimeError("SSH did not close cleanly; check the K3 policy process") from None
            finally:
                reader.join()
        if proc.returncode:
            raise RuntimeError(f"K3 policy SSH session exited with status {proc.returncode}")
