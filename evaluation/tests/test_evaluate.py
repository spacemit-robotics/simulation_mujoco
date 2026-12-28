# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Exercise the runner and wire contract without K3, LIBERO assets or a display."""

import importlib.util
import json
import os
import random
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import msgpack
import numpy as np
import zmq

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from envs.libero import Libero, make_cases, observation  # noqa: E402
from envs.locomanilab import LocoManiLab, make_cases as g1_cases  # noqa: E402
from envs.robocasa import JOINTS, RoboCasa  # noqa: E402
from evaluate import evaluate, main, timings  # noqa: E402
from policies.libvla.client import RemotePolicy  # noqa: E402
from policies.libvla.launch import managed_server, server_command  # noqa: E402


class LaunchTest(unittest.TestCase):
    def test_sdk_environments_are_selected_without_activation(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "SDK 1"
            evaluation = root / "components/simulation/mujoco/evaluation"
            evaluation.mkdir(parents=True)
            runner = shutil.copy(Path(__file__).resolve().parents[1] / "evaluate_policy.sh", evaluation)
            envs = root / "output/envs"
            for name in ("libero", "locomanilab", "robocasa"):
                python = envs / f"mujoco-{name}/bin/python"
                python.parent.mkdir(parents=True)
                python.write_text('#!/bin/sh\necho "$0|$PYTHONPATH|$LIBERO_CONFIG_PATH"\n')
                python.chmod(0o755)
            source = root / "LocoManiLab"
            for directory in ("src/locomanilab", "external/g1_backend/g1_bridge",
                              "external/humanoid_benchmark/robosuite_src/robosuite"):
                (source / directory).mkdir(parents=True)
            gr1 = root / "GR1 tabletop"
            (gr1 / "robocasa/models/assets/objects").mkdir(parents=True)
            (gr1 / "robocasa/utils/gym_utils").mkdir(parents=True)
            (gr1 / "robocasa/utils/gym_utils/gymnasium_groot.py").touch()
            (evaluation / "local.conf").write_text(f"locomanilab_root={source}\nrobocasa_root={gr1}\n")
            env = dict(os.environ, PYTHONPATH="/old/site-packages", LIBERO_CONFIG_PATH="/old/libero")
            libero = subprocess.check_output([runner], text=True, env=env).strip()
            self.assertEqual(libero, f"{envs}/mujoco-libero/bin/python||{envs}/mujoco-libero/libero")
            g1 = subprocess.check_output([runner, "--env=locomanilab"], text=True, env=env)
            self.assertTrue(g1.startswith(f"{envs}/mujoco-locomanilab/bin/python|{source}/src:"))
            self.assertNotIn("/old/site-packages", g1)
            tabletop = subprocess.check_output([runner, "--env", "robocasa"], text=True, env=env)
            self.assertTrue(tabletop.startswith(f"{envs}/mujoco-robocasa/bin/python|{gr1}|"))

    def test_missing_g1_environment_never_falls_back_to_libero(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            runner = shutil.copy(Path(__file__).resolve().parents[1] / "evaluate_policy.sh", root)
            (root / "local.conf").write_text("python=/bin/echo\n")
            result = subprocess.run([runner, "--env", "locomanilab"], capture_output=True, text=True)
            self.assertEqual(result.returncode, 2)
            self.assertIn("setup_env.sh locomanilab", result.stderr)

    def test_locomanilab_interpreter_is_selected_only_for_g1(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            runner = shutil.copy(Path(__file__).resolve().parents[1] / "evaluate_policy.sh", root)
            (root / "local.conf").write_text("python=/bin/false\nlocomanilab_python=/bin/echo\n")
            for args in (["--env", "locomanilab"], ["--env=locomanilab"]):
                output = subprocess.check_output([runner, *args], text=True)
                self.assertIn("evaluate.py", output)
                self.assertNotIn("--suite spatial", output)
            self.assertEqual(subprocess.run([runner]).returncode, 1)

    def test_pc_uses_configured_endpoint_unless_overridden(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            runner = shutil.copy(Path(__file__).resolve().parents[1] / "evaluate_policy.sh", root)
            (root / "local.conf").write_text("python=/bin/echo\nendpoint=tcp://192.0.2.2:28659\nk3=user@192.0.2.2\n")

            def target(*args):
                return subprocess.check_output([runner, *args], text=True).split()

            direct = target()
            self.assertIn("tcp://192.0.2.2:28659", direct)
            self.assertNotIn("--k3", direct)
            override = target("--endpoint", "tcp://192.0.2.3:8000")
            self.assertNotIn("tcp://192.0.2.2:28659", override)
            self.assertIn("tcp://192.0.2.3:8000", override)
            self.assertIn("user@192.0.2.2", target("--model", "pi0"))
            self.assertNotIn("--endpoint", target("--k3=user@192.0.2.3", "--model", "pi0"))

    def test_board_launcher_uses_staging_and_user_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp)
            root = home / "SDK 1/output/staging"
            env = dict(os.environ, HOME=tmp, XDG_CONFIG_HOME="", XDG_CACHE_HOME="", VLA_CACHE_DIR="/unused")
            script = Path(__file__).resolve().parents[1] / "policies/libvla/start_policy.sh"
            server = root / "bin/policy_server"
            server.parent.mkdir(parents=True)
            launcher = shutil.copy(script, server.parent)
            server.write_text('#!/bin/sh\necho "$GGML_SPACEMIT_BACKEND $GGML_SPACEMIT_WORKERS $LD_LIBRARY_PATH"\n'
                              'printf "%s\\n" "$@"\n')
            server.chmod(0o755)
            config = home / ".config/spacemit/mujoco/server.conf"
            config.parent.mkdir(parents=True)
            (home / "engine/lib").mkdir(parents=True)
            config.write_text(f"bind=192.0.2.2\nport=8000\nworkers=4\nmodel_root={home}/my models\n"
                              f"allow_ip=192.0.2.10\nengine_prefix={home}/engine\n")
            for environment, model, backend, directory in (
                ("libero", "smolvla", "smolvla", "smolvla_libero"),
                ("libero", "pi0", "pi0_libero", "pi0_libero"),
                ("libero", "molmoact2", "molmoact2_libero", "molmoact2_libero"),
                ("libero", "gr00t-n1.7", "gr00t_n17_libero", "gr00t_n17_libero"),
                ("locomanilab", "gr00t-n1.7", "gr00t_n17", "gr00t_n17"),
                ("robocasa", "gr00t-n1.5", "gr00t_n15_robocasa_gr1", "gr00t_n15_robocasa_gr1"),
            ):
                folder = home / "my models" / directory
                folder.mkdir(parents=True)
                for name in ("model.gguf", "mmproj.gguf"):
                    (folder / name).write_bytes(b"fixture")
                cmd = [launcher, environment, model]
                lines = subprocess.check_output(cmd, env=env, cwd=home, text=True).splitlines()
                self.assertTrue(lines[0].startswith(f"1 4 {root}/lib:{home}/engine/lib"))
                self.assertEqual(lines[1:], ["--backend", backend, "--model-dir", str(folder), "--bind", "192.0.2.2",
                                             "--port", "8000", "--allow-ip", "192.0.2.10"])
            conflict = subprocess.run([launcher, "libero", "pi0", "--exit-on-eof"], capture_output=True,
                                      env=dict(env, SSH_CONNECTION="192.0.2.11 1000 192.0.2.2 22"))
            self.assertNotEqual(conflict.returncode, 0)
            self.assertEqual(subprocess.run(
                [launcher, "--download", "smolvla"], env=env, capture_output=True).returncode, 2)

    def test_policy_requires_a_supported_environment_and_exact_model(self):
        script = Path(__file__).resolve().parents[1] / "policies/libvla/start_policy.sh"
        bare = subprocess.run([script, "smolvla"], capture_output=True, text=True)
        self.assertEqual(bare.returncode, 2)
        self.assertIn("libero smolvla", bare.stderr)
        for environment, model in (("robocasa", "smolvla"), ("libero", "gr00t"), ("libero", "gr00t-n1.5"),
                                   ("locomanilab", "gr00t-n1.5"), ("locomanilab", "pi0")):
            with self.subTest(environment=environment, model=model):
                result = subprocess.run([script, environment, model], capture_output=True, text=True)
                self.assertEqual(result.returncode, 2)
                self.assertIn(f"Unsupported evaluation policy: {environment} {model}", result.stderr)
                with self.assertRaisesRegex(ValueError, "Unsupported evaluation policy"):
                    server_command("user@192.0.2.2", environment, model, 29000, 0)

    def test_default_model_cache_is_outside_build_tree(self):
        with tempfile.TemporaryDirectory() as tmp:
            script = Path(__file__).resolve().parents[1] / "policies/libvla/start_policy.sh"
            env = dict(os.environ, HOME=tmp, XDG_CONFIG_HOME="", XDG_CACHE_HOME="", VLA_CACHE_DIR="")
            for cache in ("", f"{tmp}/shared cache"):
                env["XDG_CACHE_HOME"] = cache
                result = subprocess.run([script, "libero", "pi0"], env=env, capture_output=True, text=True)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(f"{cache or tmp + '/.cache'}/models/vla/pi0_libero", result.stderr)
                self.assertIn("scripts/download_model.sh Pi0-LIBERO", result.stderr)
            env["VLA_CACHE_DIR"] = f"{tmp}/shared models"
            result = subprocess.run([script, "libero", "smolvla"], env=env, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(f"{tmp}/shared models/smolvla_libero", result.stderr)
            self.assertIn("scripts/download_model.sh SmolVLA-LIBERO", result.stderr)
            result = subprocess.run([script, "libero", "gr00t-n1.7"], env=env, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("scripts/download_model.sh GR00T-N1.7-LIBERO", result.stderr)
            self.assertFalse(Path(env["VLA_CACHE_DIR"]).exists())

    @patch.dict(os.environ, EVALUATION_K3_PREFIX="spacemit_robot/output/staging")
    def test_managed_service_uses_direct_tcp(self):
        for model in ("smolvla", "pi0", "molmoact2", "gr00t-n1.7"):
            command, endpoint = server_command("user@192.0.2.2", "libero", model, 29000, 0)
            self.assertEqual(endpoint, "tcp://192.0.2.2:29000")
            self.assertNotIn("-L", command)
            self.assertIn("ClearAllForwardings=yes", command)
            self.assertIn(f"spacemit_robot/output/staging/bin/start_policy.sh libero {model} ", command[-1])
            self.assertIn("--bind 192.0.2.2 --port 29000 --seed 0 --exit-on-eof", command[-1])
        for target, port, seed in (("0.0.0.0", 1, 0), ("host", 1, 0), ("192.0.2.2", 65536, 0), ("192.0.2.2", 1, -1)):
            with self.assertRaises(ValueError):
                server_command(target, "libero", "pi0", port, seed)

    @patch.dict(os.environ, EVALUATION_K3_PREFIX="/data/my sdk; echo bad")
    def test_ssh_prefix_is_one_argument(self):
        command, _ = server_command("user@192.0.2.2", "libero", "pi0", 29000, 0)
        self.assertIn("/data/my sdk; echo bad/bin/start_policy.sh", shlex.split(command[-1]))

    def test_existing_endpoint_never_launches_ssh(self):
        with tempfile.TemporaryDirectory() as directory:
            endpoint = "tcp://192.0.2.2:28659"
            args = ["evaluate.py", "--env", "libero", "--policy", "libvla", "--suite", "spatial",
                    "--endpoint", endpoint, "--output", str(Path(directory) / "test")]
            with patch.object(sys, "argv", args), patch("envs.libero.Libero"), \
                    patch("policies.libvla.launch.managed_server") as launch, patch("evaluate.evaluate") as run:
                run.return_value = dict(successes=1, completed=1, success_rate=1.0)
                main()
                launch.assert_not_called()
                self.assertEqual(run.call_args.args[1].endpoint, endpoint)

    def test_interrupted_client_closes_only_its_child(self):
        endpoint = "tcp://192.0.2.2:28659"
        with tempfile.TemporaryDirectory() as directory:
            stopped = Path(directory) / "stopped"
            code = ("import sys, pathlib\n"
                    f"print('smolvla ready on {endpoint} (1 ms)', flush=True)\n"
                    "sys.stdin.read()\n"
                    "pathlib.Path(sys.argv[1]).touch()")
            child = [sys.executable, "-c", code, str(stopped)]
            with patch("policies.libvla.launch.server_command", return_value=(child, endpoint)):
                with self.assertRaises(KeyboardInterrupt):
                    with managed_server("192.0.2.2", "libero", "smolvla", 28659, 1) as address:
                        self.assertEqual(address, endpoint)
                        self.assertFalse(stopped.exists())
                        raise KeyboardInterrupt
            self.assertTrue(stopped.exists())

    def test_busy_board_does_not_start_an_evaluation(self):
        command = [sys.executable, "-c", "raise SystemExit(75)"]
        with patch("policies.libvla.launch.server_command", return_value=(command, "tcp://192.0.2.2:28659")):
            with self.assertRaisesRegex(RuntimeError, "busy"):
                with managed_server("192.0.2.2", "libero", "smolvla", 28659, 1):
                    self.fail("Should not connect to the existing service")


class EvaluationTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.output = Path(directory.name) / "results"
        self.env = Mock(control="joint", info={}, max_steps=2)
        self.env.cases = [{"task": i // 2, "id": str(i)} for i in range(3)]
        self.env.reset.return_value = 0
        self.env.step.side_effect = [(1, "success"), (1, "failure"), (1, None), (2, None)]
        self.policy = Mock(info={}, requests=[])
        self.policy.act.side_effect = lambda sensor: -sensor

    def test_non_language_policy_and_terminal_states(self):
        report = evaluate(self.env, self.policy, self.output)
        self.assertEqual(report["tasks"]["0"]["success_rate"], 0.5)
        self.assertEqual(report["tasks"]["1"]["success_rate"], 0)
        self.assertEqual(report["success_rate"], 1 / 3)
        self.assertEqual(self.policy.reset.call_count, 3)
        self.assertEqual([c.args[0] for c in self.policy.act.call_args_list], [0, 0, 0, 1])
        rows = [json.loads(line) for line in (self.output / "episodes.jsonl").read_text().splitlines()]
        self.assertEqual([r["outcome"] for r in rows], ["success", "failure", "timeout"])
        self.assertEqual([r["steps"] for r in rows], [1, 1, 2])
        with self.assertRaises(FileExistsError):
            evaluate(self.env, self.policy, self.output)

    def test_invalid_plans(self):
        for plan in ([], self.env.cases * 2):
            self.env.cases = plan
            with self.assertRaises(ValueError):
                evaluate(self.env, self.policy, self.output)
        self.policy.connect.assert_not_called()

    def test_genuine_score_excludes_early_success(self):
        for case in self.env.cases:
            case["genuine_min_steps"] = 2
        self.env.step.side_effect = [(1, "success"), (1, None), (2, "success"), (1, None), (2, None)]
        report = evaluate(self.env, self.policy, self.output)
        self.assertEqual(report["successes"], 2)
        self.assertEqual(report["genuine_success_rate"], 1 / 3)
        self.assertEqual(report["tasks"]["0"]["genuine_success_rate"], 0.5)
        rows = (self.output / "episodes.jsonl").read_text().splitlines()
        self.assertEqual([json.loads(line)["genuine"] for line in rows], [False, True, False])

    @unittest.skipUnless(importlib.util.find_spec("PIL"), "Pillow is optional")
    def test_g1_preview_uses_one_view_and_task_budget(self):
        self.prepare_views()
        self.env.info["max_steps"] = None
        for case in self.env.cases:
            case["max_steps"] = 2
        self.env.views.return_value = {"G1 head": np.full((240, 320, 3), 255, dtype=np.uint8)}
        with patch("visualization.Window") as window:
            window.return_value.closed = False
            evaluate(self.env, self.policy, self.output, render=True)
            frame = window.return_value.show.call_args.args[0]
            self.assertEqual(frame.getpixel((480, 300)), (255, 255, 255))

    def test_incomplete_run_is_not_a_score(self):
        self.policy.act.side_effect = [0, TimeoutError("offline")]
        with self.assertRaises(TimeoutError):
            evaluate(self.env, self.policy, self.output)
        self.policy.close.assert_called_once()
        self.env.close.assert_called_once()
        report = json.loads((self.output / "summary.json").read_text())
        self.assertEqual(report["status"], "incomplete")
        self.assertEqual(report["current_case"], "1")
        self.assertEqual(report["completed"], 1)
        self.assertNotIn("success_rate", report)
        self.assertNotIn("success_rate", report["tasks"]["0"])

    def test_managed_service_exit_controls_final_score(self):
        endpoint = "tcp://192.0.2.2:28659"
        self.env.control = Libero.control
        self.env.cases = self.env.cases[:1]
        self.env.step.side_effect = None
        self.env.step.return_value = (1, "success")
        hello = dict(id=1, type="hello", policy=dict(backend="smolvla", instance_id="a", predictions=0))
        for status in (1, 0):
            output = self.output / str(status)
            args = ["evaluate.py", "--env", "libero", "--policy", "libvla", "--suite", "spatial",
                    "--k3", "192.0.2.2", "--model", "smolvla", "--output", str(output)]
            child = [sys.executable, "-c", f"import sys; print('smolvla ready on {endpoint} (1 ms)', flush=True); "
                     f"sys.stdin.read(); sys.exit({status})"]
            with self.subTest(status=status), patch.object(sys, "argv", args), \
                    patch("envs.libero.Libero", return_value=self.env), \
                    patch("policies.libvla.launch.server_command", return_value=(child, endpoint)), \
                    patch("policies.libvla.client.zmq.Context") as context, \
                    patch.object(RemotePolicy, "act", return_value=0):
                context.instance.return_value.socket.return_value.recv.return_value = msgpack.packb(hello)
                if status:
                    with self.assertRaisesRegex(RuntimeError, "exited with status 1"):
                        main()
                else:
                    main()
                report = json.loads((output / "summary.json").read_text())
                self.assertEqual(report["completed"], 1)
                if status:
                    self.assertEqual(report["status"], "incomplete")
                    self.assertIn("exited with status 1", report["error"])
                    self.assertNotIn("success_rate", report)
                    self.assertNotIn("success_rate", report["tasks"]["0"])
                else:
                    self.assertEqual((report["status"], report["success_rate"]), ("complete", 1.0))

    def test_timing_excludes_first_and_uses_nearest_rank(self):
        calls = [{"predict_ms": i, "rtt_ms": i + 1} for i in [999, *range(1, 21)]]
        result = timings(calls)
        self.assertEqual(result["first"], calls[0])
        self.assertEqual(result["count"], 21)
        self.assertEqual(result["predict_ms"], {"mean": 10.5, "p95": 19})
        self.assertEqual(result["rtt_ms"], {"mean": 11.5, "p95": 20})
        self.assertNotIn("predict_ms", timings(calls[:1]))

    def prepare_views(self):
        self.env.info.update(control_hz=20, suite="test", max_steps=2)
        for i, case in enumerate(self.env.cases):
            case.update(initial_state=i % 2, name="test")
        pixels = np.zeros((4, 4, 3), dtype=np.uint8)
        self.env.views.return_value = {"External": pixels, "Wrist": pixels + 255}

    @unittest.skipUnless(importlib.util.find_spec("PIL"), "Pillow is optional")
    def test_preview_initial_terminal_and_cached_steps(self):
        self.prepare_views()
        with patch("visualization.Window") as window:
            window.return_value.closed = False
            report = evaluate(self.env, self.policy, self.output, render=True)
        self.assertEqual(report["success_rate"], 1 / 3)
        self.assertEqual([call.args[0] for call in self.env.views.call_args_list], [0, 1, 0, 1, 0, 1, 2])
        self.assertEqual(window.return_value.show.call_count, 7)
        window.return_value.close.assert_called_once()
        self.assertFalse((self.output / "videos").exists())

    @unittest.skipUnless(importlib.util.find_spec("PIL"), "Pillow is optional")
    def test_preview_closed_mid_episode_is_not_a_failure(self):
        self.prepare_views()
        with patch("visualization.Window") as window:
            window.return_value.show.side_effect = [None, None, KeyboardInterrupt()]
            window.return_value.closed = False
            with self.assertRaises(KeyboardInterrupt):
                evaluate(self.env, self.policy, self.output, render=True)
        report = json.loads((self.output / "summary.json").read_text())
        self.assertEqual((report["status"], report["completed"]), ("incomplete", 1))
        self.assertNotIn("success_rate", report)
        window.return_value.close.assert_called_once()
        self.env.close.assert_called_once()
        self.policy.close.assert_called_once()

    @unittest.skipUnless(importlib.util.find_spec("PIL") and shutil.which("ffmpeg") and shutil.which("ffprobe"),
                         "video integration requires Pillow, ffmpeg and ffprobe")
    def test_record_headless_per_episode(self):
        self.prepare_views()
        with patch("visualization.Window") as window:
            evaluate(self.env, self.policy, self.output, record=True)
            window.assert_not_called()
        rows = [json.loads(line) for line in (self.output / "episodes.jsonl").read_text().splitlines()]
        self.assertEqual([row["video"] for row in rows],
                         ["videos/0001-success.mp4", "videos/0002-failure.mp4", "videos/0003-timeout.mp4"])
        for row in rows:
            video = self.output / row["video"]
            stream = json.loads(subprocess.check_output([
                "ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0",
                "-show_entries", "stream=nb_read_frames,r_frame_rate", "-of", "json", video,
            ]))["streams"][0]
            self.assertEqual(int(stream["nb_read_frames"]), 1 + row["steps"])
            self.assertEqual(stream["r_frame_rate"], "20/1")

    @unittest.skipUnless(importlib.util.find_spec("PIL"), "Pillow is optional")
    def test_encoder_error_does_not_publish_a_score_or_video(self):
        self.prepare_views()
        with patch("visualization.shutil.which"), patch("visualization.subprocess.Popen") as proc:
            proc.return_value.returncode = 1
            with self.assertRaisesRegex(RuntimeError, "ffmpeg"):
                evaluate(self.env, self.policy, self.output, record=True)
        proc.return_value.wait.assert_called_once()
        report = json.loads((self.output / "summary.json").read_text())
        self.assertEqual(report["status"], "incomplete")
        self.assertNotIn("success_rate", report)
        self.assertFalse((self.output / "episodes.jsonl").read_text())


class LiberoTest(unittest.TestCase):
    def test_views_match_policy_orientation_without_modifying_the_input(self):
        image = np.arange(18, dtype=np.uint8).reshape(2, 3, 3)
        original = image.copy()
        views = Libero.views({"cameras": {"agent": image, "wrist": image + 1}})
        np.testing.assert_array_equal(views["External"], np.rot90(original, 2))
        np.testing.assert_array_equal(views["Wrist"], np.rot90(original + 1, 2))
        np.testing.assert_array_equal(image, original)

    def test_scene_seed_reproduces_frames_without_changing_policy_rng(self):
        env = Libero.__new__(Libero)
        env.env = None
        env.suite = Mock()
        env.states = {"test": np.zeros(2)}
        case = {"id": "test", "task": 0, "instruction": "pick", "reset_seed": 1}

        def scene(**kwargs):
            frame = np.random.randint(0, 256, (3, 3), dtype=np.uint8)
            frame[0, 0] = random.randrange(256)
            sim = Mock()
            sim.step.return_value = ({"cameras": {"agent": frame}}, 0, False, {})
            return sim

        with patch.dict(sys.modules, {"libero.libero.envs": SimpleNamespace(OffScreenRenderEnv=scene)}), \
                patch("envs.libero.observation", side_effect=lambda raw, _: raw):
            py_state, np_state = random.getstate(), np.random.get_state()
            env.reset(case)
            first = case["first_rgb_sha256"]
            env.reset(case)
            self.assertEqual(first, case["first_rgb_sha256"])
            self.assertEqual(py_state, random.getstate())
            np.testing.assert_equal(np_state, np.random.get_state())
            env.close()

    def test_plan_uses_first_distinct_indices_and_rejects_wraparound(self):
        suite = Mock()
        suite.name = "spatial"
        suite.get_num_tasks.return_value = 3
        suite.get_task.return_value = SimpleNamespace(name="pick", language="pick up")
        suite.get_task_init_states.return_value = np.arange(3)
        cases, states = make_cases(suite, [2, 0], 2)
        self.assertEqual(list(states), ["spatial/2/0", "spatial/2/1", "spatial/0/0", "spatial/0/1"])
        self.assertEqual(cases, make_cases(suite, [2, 0], 2)[0])
        self.assertNotEqual(cases[0]["state_sha256"], cases[1]["state_sha256"])
        for ids, count in (([3], 1), ([-1], 1), ([0, 0], 1), ([], 1), (None, 4)):
            with self.assertRaises(ValueError):
                make_cases(suite, ids, count)
        suite.get_task_init_states.return_value = np.zeros(2)
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            make_cases(suite, [0], 2)

    def test_done_is_not_success(self):
        env = Libero.__new__(Libero)
        env.instruction = "pick"
        env.env = Mock()
        env.env.step.return_value = ({}, 1.0, True, {})
        env.env.check_success.return_value = False
        with patch("envs.libero.observation"):
            self.assertEqual(env.step(np.zeros(7))[1], "failure")
        for bad in (np.zeros(6), np.full(7, np.nan)):
            with self.assertRaises(ValueError):
                env.step(bad)
        env.env.step.assert_called_once()


class LocoManiLabTest(unittest.TestCase):
    def test_reset_refreshes_cached_camera_after_jitter_without_a_step(self):
        env = LocoManiLab.__new__(LocoManiLab)
        env.current = object()
        env.tasks = [env.current]
        env.sim, env.args = Mock(), Mock()
        env.env = env.base = Mock()
        env.env.robots = [Mock()]
        env.sim._initial_state_digest.return_value = {"sha256": "after"}
        case = {"task": 0, "initial_state": 2, "max_steps": 469}
        with patch.object(env, "_observation", side_effect=lambda raw: raw):
            frame = env.reset(case)
        env.sim._apply_reset_jitter.assert_called_once_with(env.env, env.base, env.args, env.env.reset.return_value,
                                                          episode=2)
        env.base._get_observations.assert_called_once_with(force_update=True)
        self.assertIs(frame, env.base._get_observations.return_value)
        env.env.step.assert_not_called()
        self.assertEqual(case["state_sha256"], "after")

    def test_plan_follows_task_order_seeds_and_step_limits(self):
        task = SimpleNamespace(robot="G1FloatingBody", backend="sonic", sonic_ckpt="v1_1", action_horizon=64,
                               name="fridge", prompt="open", scene_id=13, scene_seed=0, jitter_seed=5,
                               reset_jitter=0.05, reset_object_jitter=0.02, max_steps=469, genuine_min_steps=66)
        cases = g1_cases([task], [0], 2, None)
        self.assertEqual([case["jitter_seed"] for case in cases], [5, 6])
        self.assertEqual(cases[0]["max_steps"], 469)
        self.assertEqual(g1_cases([task], [0], 1, 10)[0]["max_steps"], 10)
        for ids in ([], [0, 0], [-1], [1]):
            with self.assertRaises(ValueError):
                g1_cases([task], ids, 1, None)
        task.action_horizon = 32
        with self.assertRaises(ValueError):
            g1_cases([task], [0], 1, None)

    def test_settling_never_scores_or_commands_the_controller(self):
        env = LocoManiLab.__new__(LocoManiLab)
        env.controller, env.env, env.base = Mock(), Mock(), Mock()
        env.zero = np.zeros(5)
        env.env.step.return_value = ({}, 0, False, {})
        env.base._check_success.return_value = True
        with patch.object(env, "_observation", return_value={}):
            self.assertIsNone(env.step(None)[1])
            env.controller.set_vla_action.assert_not_called()
            env.base._check_success.assert_not_called()
            action = {"motion_token": np.zeros(64)}
            self.assertEqual(env.step(action)[1], "success")
            env.controller.set_vla_action.assert_called_once_with(action)


class RoboCasaTest(unittest.TestCase):
    def test_task_plan(self):
        env = RoboCasa(None, 2, 720, 42)
        self.assertEqual(len({case["id"] for case in env.cases}), 48)
        self.assertEqual(env.cases[11]["name"], "PnPCanToDrawerClose")
        self.assertEqual([case["reset_seed"] for case in env.cases], [42, 43] * 24)
        for ids in ([], [-1], [24], [0, 0]):
            with self.assertRaises(ValueError):
                RoboCasa(ids, 1, 720)
        with self.assertRaises(ValueError):
            RoboCasa([5], 2, 720, 2**32 - 1)

    def test_seed_and_joint_mapping(self):
        env = RoboCasa([5], 1, 720, 43)
        raw = {"state." + name: np.full(width, 2.1) for name, width in JOINTS.items()}
        rgb = np.zeros((256, 256, 3), dtype=np.uint8)
        raw["video.ego_view_bg_crop_pad_res256_freq20"] = rgb
        raw["annotation.human.coarse_action"] = "unlocked_waist: put the can away"
        gym = Mock()
        scene = gym.make.return_value
        scene.reset.return_value = raw, {}
        modules = {"gymnasium": gym, "robocasa": Mock(), "robocasa.utils": Mock(), "robocasa.utils.gym_utils": Mock()}
        with patch.dict(sys.modules, modules), patch("envs.robocasa.version", return_value="1"):
            obs = env.reset(env.cases[0])
        gym.make.assert_called_once_with("gr1_unified/PnPCanToDrawerClose_GR1ArmsAndWaistFourierHands_Env",
                                         enable_render=True, seed=43)
        scene.reset.assert_called_once_with(seed=43)
        self.assertIs(env.views(obs)["GR1 ego view"], rgb)
        self.assertAlmostEqual(float(obs["state"]["left_arm"][0]), 2.1, places=5)
        for done, truncated, success, expected in [(False, False, False, None), (True, False, False, "failure"),
                                                    (False, True, False, "failure"), (True, False, True, "success")]:
            scene.step.return_value = raw, 1, done, truncated, {"success": success}
            self.assertEqual(env.step(obs["state"])[1], expected)
            self.assertEqual(set(scene.step.call_args.args[0]), {"action." + k for k in JOINTS})
        with self.assertRaisesRegex(ValueError, "waist"):
            env.step(dict(obs["state"], waist=[0, np.nan, 1]))
        env.close()
        scene.close.assert_called_once()


class ClientTest(unittest.TestCase):
    def setUp(self):
        image = np.zeros((256, 256, 3), dtype=np.uint8)
        image[-1, -1] = [10, 20, 30]
        self.obs = observation({
            "agentview_image": image, "robot0_eye_in_hand_image": image + 1,
            "robot0_eef_pos": [1, 2, 3], "robot0_eef_quat": [0, 1, 0, 0],
            "robot0_gripper_qpos": [0.1, -0.1],
        }, "pick")

    def connect(self, backend, steps, control=Libero.control):
        policy = RemotePolicy("tcp://127.0.0.1:1234", steps, 100)
        self.addCleanup(policy.close)
        with patch("policies.libvla.client.zmq.Context") as context:
            self.socket = context.instance.return_value.socket.return_value
            self.socket.recv.return_value = msgpack.packb(
                dict(id=1, type="hello", policy=dict(backend=backend, instance_id="a", predictions=7))
            )
            policy.connect(control)
        return policy

    def test_g1_named_actions_and_head_camera(self):
        with self.assertRaises(ValueError):
            self.connect("pi0_libero", 20, LocoManiLab.control)
        with self.assertRaises(ValueError):
            self.connect("gr00t_n17", 20)
        policy = self.connect("gr00t_n17", 20, LocoManiLab.control)
        self.assertIsNone(policy.act({"settling": True}))
        self.assertEqual(self.socket.send.call_count, 1)
        rgb = np.zeros((240, 320, 3), dtype=np.uint8)
        rgb[0, 0] = [20, 30, 40]
        obs = {"cameras": {"ego_view": rgb}, "state": {"waist": np.zeros(3)}, "instruction": "open"}
        action = dict(motion_token=list(range(64 * 64)), left_hand_joints=[1] * 448, right_hand_joints=[2] * 448)
        reply = dict(type="predict", id=2, instance_id="a", predictions=8, steps=64, action=action, predict_ms=1)
        self.socket.recv.return_value = msgpack.packb(reply)
        for step in range(20):
            result = policy.act(obs)
            self.assertEqual(result["motion_token"][0], step * 64)
            self.assertEqual(result["right_hand_joints"].shape, (7,))
        self.assertEqual(len(policy.requests), 1)
        request = msgpack.unpackb(self.socket.send.call_args.args[0])
        self.assertEqual(request["cameras"], {"ego_view": rgb.tobytes()})
        self.assertEqual(request["state"]["waist"], [0, 0, 0])
        action["motion_token"] = [0] * 63
        self.socket.recv.return_value = msgpack.packb(dict(reply, id=3, predictions=9))
        with self.assertRaisesRegex(ValueError, "motion_token"):
            policy.act(obs)
        self.assertFalse(policy.actions)
        action["motion_token"] = [0] * (64 * 64)
        self.socket.recv.return_value = msgpack.packb(dict(reply, id=4, predictions=10))
        policy.act(obs)
        self.assertEqual(len(policy.actions), 19)
        policy.reset({})
        self.assertFalse(policy.actions)

    def test_gr1_protocol(self):
        backend = "gr00t_n15_robocasa_gr1"
        for name, steps, control in ((backend, 16, LocoManiLab.control), (backend, 16, Libero.control),
                                     ("gr00t_n17", 16, RoboCasa.control), (backend, 17, RoboCasa.control)):
            with self.assertRaises(ValueError):
                self.connect(name, steps, control)
        policy = self.connect(backend, 16, RoboCasa.control)
        rgb = self.obs["cameras"]["agent"]
        obs = {"cameras": {"ego_view": rgb}, "state": {k: np.zeros(n) for k, n in JOINTS.items()},
               "instruction": "unlocked_waist: put the can away"}
        fields = {k: list(range(n * 16)) for k, n in JOINTS.items()}
        reply = dict(type="predict", id=2, instance_id="a", predictions=8, steps=16, action=fields, predict_ms=1)
        self.socket.recv.return_value = msgpack.packb(reply)
        for i in range(16):
            action = policy.act(obs)
            for k, n in JOINTS.items():
                np.testing.assert_array_equal(action[k], np.arange(n) + i * n)
        self.assertEqual(len(policy.requests), 1)
        packet = msgpack.unpackb(self.socket.send.call_args.args[0])
        self.assertEqual(packet["cameras"], {"ego_view": rgb.tobytes()})
        self.assertEqual(packet["state"]["right_hand"], [0] * 6)
        fields["left_hand"].pop()
        self.socket.recv.return_value = msgpack.packb(dict(reply, id=3, predictions=9))
        with self.assertRaisesRegex(ValueError, "left_hand"):
            policy.act(obs)

    def test_replan_defaults_follow_the_connected_policy(self):
        for backend, control, steps in (
            ("pi0_libero", Libero.control, 10), ("smolvla", Libero.control, 10),
            ("molmoact2_libero", Libero.control, 10), ("gr00t_n17_libero", Libero.control, 8),
            ("gr00t_n17", LocoManiLab.control, 20), ("gr00t_n15_robocasa_gr1", RoboCasa.control, 16),
        ):
            with self.subTest(backend=backend):
                self.assertEqual(self.connect(backend, None, control).info["action_steps"], steps)
        self.assertEqual(self.connect("gr00t_n17_libero", 16).action_steps, 16)
        with self.assertRaisesRegex(ValueError, "action-steps"):
            self.connect("gr00t_n17_libero", 17)
        with self.assertRaisesRegex(ValueError, "does not support"):
            self.connect("gr00t_n17_libero", 8, LocoManiLab.control)

    def test_gr00t_libero_gripper_and_interval(self):
        policy = self.connect("gr00t_n17_libero", None)
        chunk = [[1, 2, 3, 4, 5, 6, x] for x in (0.0, 0.5, 1.0, 0.9)] * 4
        self.socket.recv.return_value = msgpack.packb(
            dict(type="predict", id=2, instance_id="a", predictions=8,
                 action=sum(chunk, []), steps=16, predict_ms=3.0))
        for gripper in (1, 0, -1, -1) * 2:
            np.testing.assert_equal(policy.act(self.obs), [1, 2, 3, 4, 5, 6, gripper])
        self.assertFalse(policy.actions)
        self.assertEqual(len(policy.requests), 1)

    def test_replanning_and_reset(self):
        for backend, interval in (("pi0_libero", 25), ("smolvla", 10)):
            policy = self.connect(backend, interval)
            self.socket.recv.side_effect = [
                msgpack.packb(dict(type="predict", id=i, instance_id="a", predictions=6 + i,
                                   action=[i] * 350, steps=50, predict_ms=3.0))
                for i in range(2, 5)
            ]
            for _ in range(interval):
                self.assertEqual(policy.act(self.obs)[0], 2)
            self.assertEqual(len(policy.requests), 1)
            request = msgpack.unpackb(self.socket.send.call_args.args[0])
            self.assertEqual(request["predictions"], 7)
            a, b = ("agent", "wrist") if backend == "pi0_libero" else ("camera1", "camera2")
            self.assertEqual(request["cameras"][a][:3], bytes([10, 20, 30]))
            self.assertEqual(request["cameras"][b][:3], bytes([11, 21, 31]))
            np.testing.assert_allclose(request["state"], [1, 2, 3, 0, np.pi, 0, 0.1, -0.1])
            self.assertEqual(policy.act(self.obs)[0], 3)
            policy.reset({})
            self.assertEqual(policy.act(self.obs)[0], 4)
            self.assertEqual(msgpack.unpackb(self.socket.send.call_args.args[0])["predictions"], 9)
            self.assertEqual(policy.info["predictions"], 7)
            self.assertEqual(len(policy.requests), 1)

    def test_server_restart_invalidates_score(self):
        self.check_discontinuity("b", 2, "instance changed")

    def test_interleaved_predictions_invalidate_score(self):
        self.check_discontinuity("a", 3, "prediction sequence")

    def check_discontinuity(self, instance, predictions, error):
        env = Mock(control=Libero.control, info={}, max_steps=2, cases=[{"task": 0, "id": "0"}])
        env.reset.return_value = self.obs
        env.step.return_value = (self.obs, None)
        chunk = dict(type="predict", action=[0] * 350, steps=50, predict_ms=1)
        with tempfile.TemporaryDirectory() as tmp, patch("policies.libvla.client.zmq.Context") as context:
            output = Path(tmp) / "results"
            context.instance.return_value.socket.return_value.recv.side_effect = [
                msgpack.packb(dict(id=1, type="hello", policy=dict(backend="smolvla", instance_id="a", predictions=0))),
                msgpack.packb(dict(id=2, instance_id="a", predictions=1, **chunk)),
                msgpack.packb(dict(id=3, instance_id=instance, predictions=predictions, **chunk)),
            ]
            with self.assertRaisesRegex(RuntimeError, error):
                evaluate(env, RemotePolicy("tcp://127.0.0.1:1234", 1, 100), output)
            report = json.loads((output / "summary.json").read_text())
            self.assertEqual((report["status"], report["completed"]), ("incomplete", 0))
            self.assertNotIn("success_rate", report)
            env.step.assert_called_once()

    def test_missing_server_identity(self):
        with patch("policies.libvla.client.zmq.Context") as context:
            policy = RemotePolicy("tcp://127.0.0.1:1234", 1, 100)
            self.addCleanup(policy.close)
            context.instance.return_value.socket.return_value.recv.return_value = msgpack.packb(
                dict(id=1, type="hello", policy=dict(backend="smolvla"))
            )
            with self.assertRaisesRegex(ValueError, "instance ID"):
                policy.connect(Libero.control)
        policy = self.connect("smolvla", 1)
        reply = dict(id=2, type="predict", action=[0] * 350, steps=50, predict_ms=1)
        self.socket.recv.return_value = msgpack.packb(reply)
        with self.assertRaisesRegex(RuntimeError, "instance changed"):
            policy.act(self.obs)

    def test_chunk_contract(self):
        with self.assertRaises(ValueError):
            self.connect("molmoact2_libero", 25)
        for override in ({"action": []}, {"steps": 9}, {"action": [float("nan")] * 70}, {"id": 7}, {"type": "hello"}):
            policy = self.connect("molmoact2_libero", 10)
            reply = dict(type="predict", id=2, instance_id="a", predictions=8, steps=10, action=[0] * 70, predict_ms=1)
            self.socket.recv.return_value = msgpack.packb({**reply, **override})
            with self.assertRaises(ValueError):
                policy.act(self.obs)
            self.assertFalse(policy.actions)

    def test_remote_failure_and_timeout(self):
        policy = self.connect("molmoact2_libero", 10)
        self.socket.recv.return_value = msgpack.packb({"id": 2, "error": "model error"})
        with self.assertRaisesRegex(RuntimeError, "model error"):
            policy.act(self.obs)
        self.socket.recv.side_effect = zmq.Again()
        with self.assertRaises(TimeoutError):
            policy.act(self.obs)
        self.assertFalse(policy.actions)
        self.assertFalse(policy.requests)
