#!/usr/bin/env python3
# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Run a closed-loop policy on a fixed set of simulation episodes."""

import argparse
import json
import math
import sys
from contextlib import ExitStack
from pathlib import Path
from statistics import fmean


def timings(requests):
    """Separate the first call; count actual predictions, not simulation steps."""
    result = {"count": len(requests), "first": requests[0] if requests else None}
    for key in ("predict_ms", "rtt_ms"):
        values = sorted(item[key] for item in requests[1:])
        if values:
            result[key] = {"mean": fmean(values), "p95": values[math.ceil(0.95 * len(values)) - 1]}
    return result


def write_summary(output, report):
    temp = output / "summary.json.tmp"
    temp.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(output / "summary.json")


def evaluate(env, policy, output, *, render=False, record=False):
    """A policy receives every observation, even if it executes a cached action."""
    cases = env.cases
    if not cases or len({case["id"] for case in cases}) != len(cases):
        raise ValueError("Expected a nonempty plan with unique case IDs")
    output.mkdir(parents=True, exist_ok=False)
    report = {
        "status": "incomplete", "environment": env.info, "planned": len(cases),
        "completed": 0, "successes": 0, "tasks": {},
    }
    requests = []
    write_summary(output, report)
    try:
        with ExitStack() as stack:
            stack.callback(policy.close)
            stack.callback(env.close)
            log = stack.enter_context((output / "episodes.jsonl").open("x", encoding="utf-8"))
            viewer = None
            if render or record:
                from visualization import Viewer

                viewer = Viewer(output, render, record, env.info["control_hz"])
                stack.callback(viewer.close)
                report.update(render=render, record=record)
            policy.connect(env.control)
            report["policy"] = policy.info
            for case in cases:
                report["current_case"] = case["id"]
                write_summary(output, report)
                obs = env.reset(case)
                policy.reset(case)
                if viewer:
                    viewer.begin(case, report)
                    viewer.frame(env.views(obs), 0)
                for step in range(1, env.max_steps + 1):
                    obs, terminal = env.step(policy.act(obs))
                    if terminal not in (None, "success", "failure"):
                        raise ValueError(f"Unexpected outcome: {terminal}")
                    outcome = terminal or ("timeout" if step == env.max_steps else None)
                    calls = getattr(policy, "requests", [])
                    if viewer:
                        viewer.frame(env.views(obs), step, calls[-1] if calls else None, outcome)
                    if outcome:
                        break

                row = dict(case, outcome=outcome, steps=step, requests=calls)
                if "genuine_min_steps" in case:
                    row["genuine"] = outcome == "success" and step >= case["genuine_min_steps"]
                if record:
                    row["video"] = viewer.finish_video(outcome)
                print(json.dumps(row, allow_nan=False), file=log, flush=True)
                requests.extend(calls)
                task = report["tasks"].setdefault(str(case["task"]), {"completed": 0, "successes": 0})
                for entry in (task, report):
                    entry["completed"] += 1
                    entry["successes"] += int(outcome == "success")
                    if "genuine" in row:
                        entry["genuine_successes"] = entry.get("genuine_successes", 0) + int(row["genuine"])
                print(f'{report["completed"]}/{len(cases)} {case["id"]}: {outcome} ({step} steps)', flush=True)
                del report["current_case"]
                if viewer:
                    viewer.hold_result(report["completed"] == len(cases))
    except (Exception, KeyboardInterrupt) as exc:
        report["error"] = f"{type(exc).__name__}: {exc}"
        write_summary(output, report)
        raise

    for entry in [report, *report["tasks"].values()]:
        entry["success_rate"] = entry["successes"] / entry["completed"]
        if "genuine_successes" in entry:
            entry["genuine_success_rate"] = entry["genuine_successes"] / entry["completed"]
    report.update(status="complete", timing=timings(requests))
    write_summary(output, report)
    return report


def positive(value):
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("expected a positive integer")
    return number


def main():
    from policies.libvla.launch import BACKENDS, managed_server

    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--env", required=True, choices=list(BACKENDS))
    parser.add_argument("--policy", required=True, choices=["libvla"])
    parser.add_argument("--suite",
                        help="LIBERO: spatial, object, goal, long, 90; LocoManiLab: atomic/seen; RoboCasa: tabletop")
    parser.add_argument("--task-ids", default="all", help="Comma-separated zero-based task IDs or all (default)")
    parser.add_argument("--episodes", type=positive, default=10, help="Initial states per task")
    parser.add_argument("--max-steps", type=positive,
                        help="Step limit (Spatial: 280; LocoManiLab: task table; RoboCasa: 720)")
    parser.add_argument("--action-steps", type=positive,
                        help="Replan interval (LIBERO: 10; LocoManiLab: 20; RoboCasa: 16)")
    parser.add_argument("--scene-seed", type=int, help="First RoboCasa scene seed per task (default: 0)")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--endpoint", default="tcp://127.0.0.1:28659", help="TCP address of an existing service")
    source.add_argument("--k3", help="Start a temporary service via SSH on [user@]board-IPv4")
    parser.add_argument("--model", choices=sorted({m for models in BACKENDS.values() for m in models}),
                        help="Model to start with --k3 in the selected environment")
    parser.add_argument("--port", type=positive, help="Service port with --k3 (default: 28659)")
    parser.add_argument("--seed", type=int, help="Policy seed with --k3 (default: 12345)")
    parser.add_argument("--timeout-ms", type=positive, default=30000)
    parser.add_argument("--render", action="store_true", help="Show live camera views on the PC")
    parser.add_argument("--record", action="store_true", help="Save one MP4 per episode in OUTPUT/videos")
    parser.add_argument("--output", type=Path, required=True, help="New directory for this run")
    args = parser.parse_args()
    if args.scene_seed is not None and args.env != "robocasa":
        parser.error("--scene-seed only applies to RoboCasa")
    if args.k3 and not args.model:
        parser.error("--k3 requires --model")
    if args.k3 and args.model not in BACKENDS[args.env]:
        parser.error(f"Unsupported evaluation policy: {args.env} {args.model}")
    if not args.k3 and (args.model or args.port or args.seed is not None):
        parser.error("--model, --port and --seed only apply to --k3; an existing service owns those settings")
    if args.output.exists():
        parser.error(f"output already exists: {args.output}")
    from policies.libvla.client import RemotePolicy

    ids = None if args.task_ids == "all" else [int(i) for i in args.task_ids.split(",")]
    if args.env == "robocasa":
        from envs.robocasa import RoboCasa

        if args.suite not in (None, "tabletop"):
            parser.error("RoboCasa supports --suite tabletop")
        env = RoboCasa(ids, args.episodes, args.max_steps or 720, args.scene_seed or 0)
        interval = 16
    elif args.env == "locomanilab":
        from envs.locomanilab import LocoManiLab

        env = LocoManiLab(args.suite or "atomic/seen", ids, args.episodes, args.max_steps)
        interval = 20
    else:
        from envs.libero import SUITES, Libero

        suite = args.suite or "spatial"
        if suite not in SUITES:
            parser.error(f"Unknown LIBERO suite: {suite}")
        if suite != "spatial" and args.max_steps is None:
            parser.error("specify --max-steps for this suite")
        env = Libero(suite, ids, args.episodes, args.max_steps or 280)
        interval = 10
    seed = args.seed if args.seed is not None else 12345
    service = managed_server(args.k3, args.env, args.model, args.port or 28659, seed) if args.k3 else None
    policy = RemotePolicy(args.endpoint, args.action_steps or interval, args.timeout_ms, service=service)
    result = evaluate(env, policy, args.output, render=args.render, record=args.record)
    print(f'Success: {result["successes"]}/{result["completed"]} ({result["success_rate"]:.1%})')
    if "genuine_successes" in result:
        print(f'Genuine: {result["genuine_successes"]}/{result["completed"]} ({result["genuine_success_rate"]:.1%})')
    print(args.output / "summary.json")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as error:
        sys.exit(f"{type(error).__name__}: {error}")
