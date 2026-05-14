#!/usr/bin/env python3
import argparse
import json
import math
import os
import queue
import random
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parent
DEFAULT_MISSION_PATH = REPO_ROOT / "src" / "mission.yaml"
DEFAULT_LOG_PATH = REPO_ROOT / "simulation.log"
ROBOT_TREE_PATH = REPO_ROOT / "src" / "RobotTree.xml"
DEFAULT_SEED = 12345
SANDBOX_STALL_TIMEOUT_EXIT_CODE = 124


@dataclass(frozen=True)
class Mission:
    text: str
    metadata: dict


@dataclass(frozen=True)
class WorkerPaths:
    worker_id: int
    root: Path
    mission_path: Path
    log_path: Path


def parse_args():
    parser = argparse.ArgumentParser(
        description="Generate and run randomized robot sandbox stress missions."
    )
    parser.add_argument("n", type=int, help="number of stress tests to run")
    parser.add_argument(
        "--seed",
        type=int,
        default=DEFAULT_SEED,
        help=f"seed for the mission generator; defaults to {DEFAULT_SEED}",
    )
    parser.add_argument(
        "--workers",
        type=int,
        help="number of parallel sandbox workers to run; defaults to CPU count capped by n",
    )
    parser.add_argument(
        "--timeout",
        type=int,
        default=300,
        help="ticks with no payload movement before treating a mission as timed out",
    )
    parser.add_argument(
        "--sandbox",
        type=Path,
        default=REPO_ROOT / "sandbox",
        help="path to the sandbox executable",
    )
    parser.add_argument(
        "--mission-path",
        type=Path,
        default=DEFAULT_MISSION_PATH,
        help="compatibility option; sandbox currently always loads src/mission.yaml",
    )
    parser.add_argument(
        "--log-path",
        type=Path,
        default=DEFAULT_LOG_PATH,
        help="compatibility option; sandbox currently always writes simulation.log in its working directory",
    )
    parser.add_argument(
        "--failure-dir",
        type=Path,
        default=REPO_ROOT / "stress_failures",
        help="directory where failed missions and run output are saved",
    )
    parser.add_argument(
        "--graphics",
        action="store_true",
        help="run sandbox with normal graphics, sleep, and logging instead of --stress-test",
    )
    parser.add_argument(
        "--no-close-window",
        action="store_true",
        help=(
            "accepted for compatibility; use --graphics to open the sandbox window"
        ),
    )
    return parser.parse_args()


def repo_relative(path):
    return path if path.is_absolute() else REPO_ROOT / path


def backup_file(path):
    if not path.exists():
        return None
    return path.read_bytes()


def restore_file(path, content):
    if content is None:
        path.unlink(missing_ok=True)
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(content)


def in_bounds(pos, size):
    row, col = pos
    return 0 <= row < size and 0 <= col < size


def neighbors(pos, size):
    row, col = pos
    for nxt in ((row - 1, col), (row + 1, col), (row, col - 1), (row, col + 1)):
        if in_bounds(nxt, size):
            yield nxt


def largest_component(size, terrain):
    open_cells = {
        (row, col)
        for row in range(size)
        for col in range(size)
        if (row, col) not in terrain
    }
    best = set()

    while open_cells:
        start = min(open_cells)
        open_cells.remove(start)
        component = {start}
        queue = deque([start])

        while queue:
            pos = queue.popleft()
            for nxt in neighbors(pos, size):
                if nxt in terrain or nxt not in open_cells:
                    continue
                open_cells.remove(nxt)
                component.add(nxt)
                queue.append(nxt)

        if len(component) > len(best) or (
            len(component) == len(best) and sorted(component) < sorted(best)
        ):
            best = component

    return best


def articulation_points(component, size):
    component = set(component)
    discovery = {}
    low = {}
    parent = {}
    points = set()
    time = 0

    def dfs(pos):
        nonlocal time
        time += 1
        discovery[pos] = time
        low[pos] = time
        child_count = 0

        for nxt in neighbors(pos, size):
            if nxt not in component:
                continue
            if nxt not in discovery:
                parent[nxt] = pos
                child_count += 1
                dfs(nxt)
                low[pos] = min(low[pos], low[nxt])

                if parent[pos] is None:
                    if child_count > 1:
                        points.add(pos)
                elif low[nxt] >= discovery[pos]:
                    points.add(pos)
            elif nxt != parent[pos]:
                low[pos] = min(low[pos], discovery[nxt])

    for start in sorted(component):
        if start in discovery:
            continue
        parent[start] = None
        dfs(start)

    return points


def line_with_gaps(size, orientation, fixed, gaps):
    terrain = set()
    for variable in range(1, size - 1):
        pos = (fixed, variable) if orientation == "horizontal" else (variable, fixed)
        if variable not in gaps:
            terrain.add(pos)
    return terrain


def pattern_chokepoint(size, rng):
    orientation = rng.choice(("horizontal", "vertical"))
    fixed = rng.randrange(size // 3, max(size // 3 + 1, (2 * size) // 3))
    gap_center = rng.randrange(2, size - 2)
    gap_width = rng.choice((1, 1, 2, 3))
    gaps = set(range(gap_center - gap_width // 2, gap_center - gap_width // 2 + gap_width))
    return line_with_gaps(size, orientation, fixed, gaps), {
        "pattern": "chokepoint",
        "orientation": orientation,
        "fixed": fixed,
        "gap_columns_or_rows": sorted(gaps),
    }


def pattern_cross(size, rng):
    mid_row = rng.randrange(size // 3, max(size // 3 + 1, (2 * size) // 3))
    mid_col = rng.randrange(size // 3, max(size // 3 + 1, (2 * size) // 3))
    row_gaps = {mid_col}
    col_gaps = {mid_row}

    for _ in range(rng.randint(1, 3)):
        row_gaps.add(rng.randrange(2, size - 2))
        col_gaps.add(rng.randrange(2, size - 2))

    terrain = set()
    terrain |= line_with_gaps(size, "horizontal", mid_row, row_gaps)
    terrain |= line_with_gaps(size, "vertical", mid_col, col_gaps)
    return terrain, {
        "pattern": "cross",
        "row": mid_row,
        "col": mid_col,
        "row_gaps": sorted(row_gaps),
        "col_gaps": sorted(col_gaps),
    }


def pattern_rooms(size, rng):
    terrain = set()
    room_count = rng.randint(1, 3)
    room_specs = []

    for _ in range(room_count):
        height = rng.randrange(5, max(6, min(10, size - 2)))
        width = rng.randrange(5, max(6, min(10, size - 2)))
        top = rng.randrange(1, max(2, size - height - 1))
        left = rng.randrange(1, max(2, size - width - 1))
        bottom = top + height - 1
        right = left + width - 1

        doors = {
            (top, rng.randrange(left + 1, right)),
            (bottom, rng.randrange(left + 1, right)),
            (rng.randrange(top + 1, bottom), left),
            (rng.randrange(top + 1, bottom), right),
        }

        for col in range(left, right + 1):
            terrain.add((top, col))
            terrain.add((bottom, col))
        for row in range(top, bottom + 1):
            terrain.add((row, left))
            terrain.add((row, right))
        terrain -= doors
        room_specs.append(
            {
                "top": top,
                "left": left,
                "height": height,
                "width": width,
                "doors": sorted({"%d,%d" % door for door in doors}),
            }
        )

    return terrain, {"pattern": "rooms", "rooms": room_specs}


def pattern_corridors(size, rng):
    terrain = set()
    orientation = rng.choice(("horizontal", "vertical"))
    gap_shift = rng.randrange(0, 4)
    spacing = rng.choice((3, 4, 5))
    wall_specs = []

    for fixed in range(3, size - 3, spacing):
        gap = 2 + ((fixed + gap_shift) % max(1, size - 4))
        gaps = {gap, min(size - 2, gap + 1)}
        terrain |= line_with_gaps(size, orientation, fixed, gaps)
        wall_specs.append({"fixed": fixed, "gaps": sorted(gaps)})

    return terrain, {
        "pattern": "corridors",
        "orientation": orientation,
        "spacing": spacing,
        "walls": wall_specs,
    }


def pattern_clusters(size, rng):
    terrain = set()
    cluster_count = rng.randint(3, 8)
    cluster_specs = []

    for _ in range(cluster_count):
        center = (rng.randrange(2, size - 2), rng.randrange(2, size - 2))
        pos = center
        steps = rng.randint(5, 18)
        cluster = {center}

        for _ in range(steps):
            pos = rng.choice(list(neighbors(pos, size)))
            if 0 < pos[0] < size - 1 and 0 < pos[1] < size - 1:
                cluster.add(pos)

        terrain |= cluster
        cluster_specs.append({"center": center, "cells": len(cluster)})

    return terrain, {"pattern": "clusters", "clusters": cluster_specs}


def pattern_maze_lite(size, rng):
    terrain = set()
    wall_count = rng.randint(4, 9)
    wall_specs = []

    for _ in range(wall_count):
        orientation = rng.choice(("horizontal", "vertical"))
        fixed = rng.randrange(2, size - 2)
        start = rng.randrange(1, size - 5)
        length = rng.randrange(4, min(size - start - 1, 12))
        gap = rng.randrange(start, start + length)
        wall_specs.append(
            {
                "orientation": orientation,
                "fixed": fixed,
                "start": start,
                "length": length,
                "gap": gap,
            }
        )

        for variable in range(start, start + length):
            if variable == gap:
                continue
            pos = (fixed, variable) if orientation == "horizontal" else (variable, fixed)
            terrain.add(pos)

    return terrain, {"pattern": "maze_lite", "walls": wall_specs}


PATTERNS = (
    pattern_chokepoint,
    pattern_cross,
    pattern_rooms,
    pattern_corridors,
    pattern_clusters,
    pattern_maze_lite,
)


def select_spaced_positions(candidates, count, rng, min_distance):
    candidates = sorted(candidates)
    rng.shuffle(candidates)
    selected = []

    for pos in candidates:
        if all(manhattan(pos, existing) >= min_distance for existing in selected):
            selected.append(pos)
            if len(selected) == count:
                return selected

    for pos in candidates:
        if pos not in selected:
            selected.append(pos)
            if len(selected) == count:
                return selected

    raise ValueError("not enough candidate positions")


def manhattan(lhs, rhs):
    return abs(lhs[0] - rhs[0]) + abs(lhs[1] - rhs[1])


def choose_robot_starts(component, size, robot_count, rng):
    blocked_chokepoints = articulation_points(component, size)
    safe_component = [pos for pos in component if pos not in blocked_chokepoints]
    if len(safe_component) < robot_count:
        raise ValueError("not enough non-chokepoint robot base positions")

    edge_weighted = [
        pos
        for pos in safe_component
        if pos[0] <= 2 or pos[1] <= 2 or pos[0] >= size - 3 or pos[1] >= size - 3
    ]
    candidates = edge_weighted if len(edge_weighted) >= robot_count else safe_component
    return select_spaced_positions(candidates, robot_count, rng, max(3, size // 4))


def choose_layered_slots(candidates, count, stacked, rng):
    candidates = list(candidates)
    slots = []
    stack_groups = []

    if stacked:
        remaining_payloads = count
        group_count = rng.randint(1, max(1, min(4, count // 2)))
        stack_positions = candidates[:group_count]
        del candidates[:group_count]

        for group_index, pos in enumerate(stack_positions):
            remaining_groups = group_count - group_index - 1
            max_group_size = min(6, remaining_payloads - remaining_groups * 2)
            min_group_size = 2
            group_size = rng.randint(min_group_size, max_group_size)
            stack_groups.append({"position": pos, "size": group_size})
            for layer in range(group_size):
                slots.append((pos, layer))
            remaining_payloads -= group_size
            if remaining_payloads <= 0:
                break

    used_slots = set(slots)
    for pos in candidates:
        if len(slots) == count:
            break
        slot = (pos, 0)
        if slot in used_slots:
            continue
        slots.append(slot)
        used_slots.add(slot)

    if len(slots) < count:
        raise ValueError("not enough layered positions")

    return slots, stack_groups


def choose_payloads(component, robot_starts, payload_count, stacked_goals, stacked_starts, rng):
    unavailable_starts = set(robot_starts)
    start_candidates = sorted(pos for pos in component if pos not in unavailable_starts)
    rng.shuffle(start_candidates)
    start_slots, start_stack_groups = choose_layered_slots(
        start_candidates, payload_count, stacked_starts, rng
    )
    start_positions = {pos for pos, _layer in start_slots}

    goal_candidates = sorted(
        pos for pos in component if pos not in unavailable_starts and pos not in start_positions
    )
    rng.shuffle(goal_candidates)

    goals, goal_stack_groups = choose_layered_slots(
        goal_candidates, payload_count, stacked_goals, rng
    )

    rng.shuffle(start_slots)
    rng.shuffle(goals)
    payloads = []
    for payload_id, (start_slot, goal_slot) in enumerate(zip(start_slots, goals)):
        start_pos, start_layer = start_slot
        goal_pos, goal_layer = goal_slot
        payloads.append(
            {
                "id": payload_id,
                "start": start_pos,
                "start_layer": start_layer,
                "goal": goal_pos,
                "goal_layer": goal_layer,
                "mass": rng.randint(1, 10),
            }
        )

    return payloads, goal_stack_groups, start_stack_groups


def random_network(rng):
    profile = rng.choice(("clean", "mild", "medium", "harsh"))
    profiles = {
        "clean": (0.0, 0.0, 0.0, 0.0),
        "mild": (0.10, 0.30, 0.50, 0.10),
        "medium": (0.20, 0.40, 0.75, 0.40),
        "harsh": (0.35, 0.5, 0.90, 0.50),
    }
    drop, duplicate, reorder, delay = profiles[profile]
    return {
        "profile": profile,
        "dropRate": drop,
        "duplicateRate": duplicate,
        "reorderRate": reorder,
        "delayRate": delay,
        "baseDelayTicks": rng.randint(1, 2),
        "minExtraDelayTicks": 1,
        "maxExtraDelayTicks": rng.randint(4, 25),
        "seed": rng.randrange(1, 2**31),
    }


def generate_mission(iteration, stacked_goals, stacked_starts, rng):
    for _ in range(200):
        robot_count = rng.randint(4, 8)
        payload_count = rng.randint(4, 25)
        size = rng.randint(16, 24)
        pattern = rng.choice(PATTERNS)
        terrain, pattern_metadata = pattern(size, rng)
        component = largest_component(size, terrain)

        needed_positions = robot_count + payload_count * 2
        if len(component) < needed_positions + 10:
            continue

        try:
            robot_starts = choose_robot_starts(component, size, robot_count, rng)
            payloads, goal_stack_groups, start_stack_groups = choose_payloads(
                component, robot_starts, payload_count, stacked_goals, stacked_starts, rng
            )
        except ValueError:
            continue

        network = random_network(rng)
        metadata = {
            "iteration": iteration,
            "grid_size": size,
            "robot_count": robot_count,
            "payload_count": payload_count,
            "stacked_goals": bool(goal_stack_groups),
            "stacked_starts": bool(start_stack_groups),
            "goal_stack_groups": goal_stack_groups,
            "start_stack_groups": start_stack_groups,
            "terrain": pattern_metadata,
            "terrain_cell_count": len(terrain),
            "network": network,
        }
        return Mission(
            text=render_mission(size, terrain, robot_starts, payloads, network),
            metadata=metadata,
        )

    raise RuntimeError("failed to generate a valid mission after 200 attempts")


def render_mission(size, terrain, robot_starts, payloads, network):
    lines = [
        "# Generated by stress_runner.py. This file is temporary.",
        "grid:",
        f"  rows: {size}",
        f"  cols: {size}",
        "",
        "network:",
        f"  dropRate: {network['dropRate']}",
        f"  duplicateRate: {network['duplicateRate']}",
        f"  reorderRate: {network['reorderRate']}",
        f"  delayRate: {network['delayRate']}",
        f"  baseDelayTicks: {network['baseDelayTicks']}",
        f"  minExtraDelayTicks: {network['minExtraDelayTicks']}",
        f"  maxExtraDelayTicks: {network['maxExtraDelayTicks']}",
        f"  seed: {network['seed']}",
        "",
        "robots:",
    ]

    for robot_id, pos in enumerate(robot_starts):
        lines.extend(
            [
                f"  - id: {robot_id}",
                "    start:",
                f"      row: {pos[0]}",
                f"      col: {pos[1]}",
                "",
            ]
        )

    lines.append("payloads:")
    for payload in payloads:
        lines.extend(
            [
                f"  - id: {payload['id']}",
                "    start:",
                f"      row: {payload['start'][0]}",
                f"      col: {payload['start'][1]}",
                f"      layer: {payload['start_layer']}",
                "    goal:",
                f"      row: {payload['goal'][0]}",
                f"      col: {payload['goal'][1]}",
                f"      layer: {payload['goal_layer']}",
                f"    mass: {payload['mass']}",
                "",
            ]
        )

    fuel_row, fuel_col = robot_starts[0]
    lines.extend(
        [
            "fuelStations:",
            "  - id: 1",
            f"    row: {fuel_row}",
            f"    col: {fuel_col}",
            "",
            "terrain:",
        ]
    )

    for terrain_id, pos in enumerate(sorted(terrain)):
        lines.extend(
            [
                f"  - id: {terrain_id}",
                f"    row: {pos[0]}",
                f"    col: {pos[1]}",
            ]
        )

    return "\n".join(lines) + "\n"


def run_sandbox(sandbox, stall_timeout_ticks, graphics, cwd, stop_event=None):
    command = [str(sandbox)]
    if not graphics:
        command.append("--stress-test")
    command.extend(["--stall-timeout-ticks", str(stall_timeout_ticks)])
    proc = subprocess.Popen(
        command,
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )

    while True:
        return_code = proc.poll()
        if return_code is not None:
            stdout, stderr = proc.communicate()
            return {
                "status": (
                    "success"
                    if return_code == 0
                    else "timeout"
                    if return_code == SANDBOX_STALL_TIMEOUT_EXIT_CODE
                    else "failed"
                ),
                "return_code": return_code,
                "stdout": stdout,
                "stderr": stderr,
            }

        if stop_event is not None and stop_event.is_set():
            proc.terminate()
            try:
                stdout, stderr = proc.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                stdout, stderr = proc.communicate()
            return {
                "status": "cancelled",
                "return_code": None,
                "stdout": stdout,
                "stderr": stderr,
            }

        time.sleep(0.2)


def save_failure(failure_dir, iteration, mission, run_result, mission_path, log_path):
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = failure_dir / f"{timestamp}_iter_{iteration:06d}_{run_result['status']}"
    run_dir.mkdir(parents=True, exist_ok=False)

    (run_dir / "mission.yaml").write_text(mission.text)
    (run_dir / "metadata.json").write_text(
        json.dumps(mission.metadata, indent=2, sort_keys=True) + "\n"
    )

    if log_path.exists():
        shutil.copy2(log_path, run_dir / "simulation.log")
    else:
        (run_dir / "simulation.log.disabled").write_text(
            "Sandbox logging is disabled during stress testing.\n"
        )

    (run_dir / "run_output.txt").write_text(
        "status: {status}\nreturn_code: {return_code}\n"
        "\n--- stdout ---\n{stdout}\n--- stderr ---\n{stderr}\n".format(**run_result)
    )

    if mission_path.exists():
        shutil.copy2(mission_path, run_dir / "temporary_mission_at_failure.yaml")

    return run_dir


def create_worker_paths(worker_root, mission_relpath, log_relpath, worker_id):
    worker_root.mkdir(parents=True, exist_ok=True)

    robot_tree_dest = worker_root / "src" / "RobotTree.xml"
    robot_tree_dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ROBOT_TREE_PATH, robot_tree_dest)

    mission_path = worker_root / mission_relpath
    mission_path.parent.mkdir(parents=True, exist_ok=True)

    log_path = worker_root / log_relpath
    log_path.parent.mkdir(parents=True, exist_ok=True)

    return WorkerPaths(worker_id, worker_root, mission_path, log_path)


def worker_loop(
    worker_paths,
    sandbox,
    stall_timeout_ticks,
    graphics,
    task_queue,
    result_queue,
    stop_event,
):
    while not stop_event.is_set():
        try:
            mission = task_queue.get_nowait()
        except queue.Empty:
            return

        worker_paths.mission_path.write_text(mission.text)
        worker_paths.log_path.unlink(missing_ok=True)

        run_result = run_sandbox(
            sandbox,
            stall_timeout_ticks,
            graphics,
            worker_paths.root,
            stop_event,
        )

        if run_result["status"] == "cancelled":
            return

        result_queue.put(
            {
                "worker_id": worker_paths.worker_id,
                "mission": mission,
                "run_result": run_result,
                "mission_path": worker_paths.mission_path,
                "log_path": worker_paths.log_path,
            }
        )

        if run_result["status"] != "success":
            return


def print_success_message(success_count, total_count, mission):
    print(
        "success test {test_number}/{test_count}: iteration={iteration}, pattern={pattern}, robots={robots}, "
        "payloads={payloads}, stacked_goals={stacked_goals}, "
        "stacked_starts={stacked_starts}, network={network}".format(
            test_number=success_count,
            test_count=total_count,
            iteration=mission.metadata["iteration"],
            pattern=mission.metadata["terrain"]["pattern"],
            robots=mission.metadata["robot_count"],
            payloads=mission.metadata["payload_count"],
            stacked_goals=mission.metadata["stacked_goals"],
            stacked_starts=mission.metadata["stacked_starts"],
            network=mission.metadata["network"]["profile"],
        ),
        flush=True,
    )


def generate_missions(n, seed):
    rng = random.Random(seed)
    stacked_goal_count = max(1, math.ceil(n * 0.25))
    stacked_start_count = max(1, math.ceil(n * 0.25))
    stacked_goal_iterations = set(rng.sample(range(n), stacked_goal_count))
    stacked_start_iterations = set(rng.sample(range(n), stacked_start_count))

    missions = []
    for iteration in range(n):
        missions.append(
            generate_mission(
                iteration,
                iteration in stacked_goal_iterations,
                iteration in stacked_start_iterations,
                rng,
            )
        )

    return missions, stacked_goal_iterations, stacked_start_iterations


def run_missions_in_parallel(args, missions):
    mission_relpath = Path("src/mission.yaml")
    log_relpath = Path("simulation.log")
    task_queue = queue.Queue()
    result_queue = queue.Queue()
    stop_event = threading.Event()
    worker_count = min(args.workers, len(missions))

    for mission in missions:
        task_queue.put(mission)

    with tempfile.TemporaryDirectory(prefix="stress_runner_") as temp_dir:
        workers_root = Path(temp_dir)
        worker_threads = []

        for worker_id in range(worker_count):
            worker_paths = create_worker_paths(
                workers_root / f"worker_{worker_id:02d}",
                mission_relpath,
                log_relpath,
                worker_id,
            )
            thread = threading.Thread(
                target=worker_loop,
                args=(
                    worker_paths,
                    args.sandbox,
                    args.timeout,
                    args.graphics,
                    task_queue,
                    result_queue,
                    stop_event,
                ),
                name=f"stress-worker-{worker_id}",
                daemon=True,
            )
            thread.start()
            worker_threads.append(thread)

        success_count = 0
        failure_result = None

        while success_count < len(missions):
            try:
                result = result_queue.get(timeout=0.2)
            except queue.Empty:
                if not any(thread.is_alive() for thread in worker_threads):
                    break
                continue

            if result["run_result"]["status"] != "success":
                failure_result = result
                stop_event.set()
                break

            success_count += 1
            print_success_message(success_count, len(missions), result["mission"])

        stop_event.set()
        for thread in worker_threads:
            thread.join()

        if failure_result is not None:
            run_dir = save_failure(
                args.failure_dir,
                failure_result["mission"].metadata["iteration"],
                failure_result["mission"],
                failure_result["run_result"],
                failure_result["mission_path"],
                failure_result["log_path"],
            )
            print(
                "Stopped at iteration {iteration}: {status}. Saved mission and run output to {run_dir}".format(
                    iteration=failure_result["mission"].metadata["iteration"],
                    status=failure_result["run_result"]["status"],
                    run_dir=run_dir,
                )
            )
            return 1

        if success_count != len(missions):
            raise RuntimeError(
                f"expected {len(missions)} completed missions but only saw {success_count} results"
            )

    print(f"Completed all {args.n} stress tests without failure.")
    return 0


def validate_args(args):
    args.sandbox = repo_relative(args.sandbox)
    args.mission_path = repo_relative(args.mission_path)
    args.log_path = repo_relative(args.log_path)
    args.failure_dir = repo_relative(args.failure_dir)

    if args.n < 1:
        raise ValueError("n must be at least 1")
    if args.timeout <= 0:
        raise ValueError("--timeout must be positive")
    if args.workers is None:
        default_workers = min(args.n, os.cpu_count() or 1)
        args.workers = 1 if args.graphics else max(1, default_workers)
    if args.workers < 1:
        raise ValueError("--workers must be at least 1")
    args.workers = min(args.workers, args.n)
    if args.graphics and args.workers != 1:
        raise ValueError("--graphics requires --workers 1")
    if args.mission_path != DEFAULT_MISSION_PATH:
        raise ValueError("--mission-path must remain src/mission.yaml because sandbox hardcodes it")
    if args.log_path != DEFAULT_LOG_PATH:
        raise ValueError("--log-path must remain simulation.log because sandbox hardcodes it")
    if not args.sandbox.exists():
        raise FileNotFoundError(
            f"{args.sandbox} does not exist. Build the simulator first, for example with make."
        )
    if not ROBOT_TREE_PATH.exists():
        raise FileNotFoundError(
            f"{ROBOT_TREE_PATH} does not exist. Build or restore the simulator assets first."
        )


def main():
    args = parse_args()
    validate_args(args)

    missions, stacked_goal_iterations, stacked_start_iterations = generate_missions(
        args.n,
        args.seed,
    )

    print(
        f"Running {args.n} stress tests with generator seed {args.seed}. "
        f"{len(stacked_goal_iterations)} missions will include stacked payload goals, "
        f"and {len(stacked_start_iterations)} missions will include stacked payload starts. "
        f"Using {args.workers} worker(s)."
    )

    return run_missions_in_parallel(args, missions)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"stress_runner.py: error: {exc}", file=sys.stderr)
        sys.exit(2)
