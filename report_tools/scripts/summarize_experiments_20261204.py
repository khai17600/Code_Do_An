"""Recalculate the thesis dataset from the three sessions on 4 December 2026.

The door-closing failure is excluded explicitly, never relabelled as successful.
Original experiment files are read only. Run from any working directory.
"""

import csv
import hashlib
import json
import math
import os
from collections import Counter, defaultdict
from pathlib import Path
from statistics import mean, median, stdev

os.environ.setdefault("MPLCONFIGDIR", "/tmp/thesis-experiment-matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml

ROOT = Path(__file__).resolve().parents[1]
SOURCE = Path("/home/khai/elevator_robot/experiment_results")
OUTPUT = ROOT / "data/experiments/2026-12-04"
SESSIONS = (
    "20261204_172940_bded4b6a",
    "20261204_173650_5cab6c2c",
    "20261204_175412_8b62c907",
)
EXCLUDED = "2645b81b45ed41109e9dcad23e9a6459"


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def write_csv(name, rows):
    with (OUTPUT / name).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def statistics(values):
    values = [float(value) for value in values if value not in (None, "")]
    assert all(math.isfinite(value) for value in values)
    return dict(n=len(values), mean=mean(values) if values else None,
                sd=stdev(values) if len(values) > 1 else None,
                median=median(values) if values else None,
                min=min(values) if values else None, max=max(values) if values else None)


def trip_stats(rows):
    return {key: statistics(row[key] for row in rows) for key in (
        "manager_total_s", "elapsed_s", "amcl_end_error_m", "manual_end_error_cm")}


def main():
    OUTPUT.mkdir(parents=True, exist_ok=True)
    trials, steps, commands, traces, exclusions, sessions, cycles = [], [], [], [], [], [], []
    hashes = {}
    for session in SESSIONS:
        folder = SOURCE / session
        for filename in ("metadata.json", "trials.csv", "steps.csv", "commands.csv",
                         "manager_events.jsonl", "events.jsonl", "summary.json"):
            hashes[str(folder / filename)] = hashlib.sha256((folder / filename).read_bytes()).hexdigest()
        metadata = json.loads((folder / "metadata.json").read_text())
        original = read_csv(folder / "trials.csv")
        chosen = []
        for row in original:
            row = dict(session=session, **row)
            if row["trip_id"] == EXCLUDED:
                assert row["result"] == "MANAGER_FAILED" and row["last_step"] == "CLOSING_DOOR"
                assert "EXPIRED_REQUEST" in row["detail"]
                exclusions.append(dict(row, exclusion_reason="Door-closing failure excluded from the selected completed-trip analysis."))
            else:
                assert row["result"] == "COMPLETED", row
                assert row["last_step"] == "COMPLETED"
                assert row["reported_floor"] == row["destination_floor"]
                assert row["manager_total_s"] and row["manual_end_error_cm"]
                chosen.append(row)
        keep = {row["trip_id"] for row in chosen}
        trials.extend(chosen)
        steps.extend(dict(session=session, **row) for row in read_csv(folder / "steps.csv")
                     if row["trip_id"] in keep)
        commands.extend(dict(session=session, **row) for row in read_csv(folder / "commands.csv")
                        if row["trip_id"] in keep)
        records = [json.loads(line) for line in (folder / "manager_events.jsonl").read_text().splitlines()]
        traces.extend(row for row in records if row["trip_id"] in keep)
        sessions.append(dict(session=session, route=metadata["route"],
                             attempted=len(original), selected=len(chosen),
                             same_floor=sum(r["start_floor"] == r["destination_floor"] for r in chosen),
                             different_floor=sum(r["start_floor"] != r["destination_floor"] for r in chosen),
                             planned=(len(metadata["route"])-1)*metadata["cycles"]))
        expected = list(zip(map(str, metadata["route"][:-1]), map(str, metadata["route"][1:])))
        for cycle in sorted({row["cycle"] for row in original}):
            rows = [row for row in chosen if row["cycle"] == cycle]
            if [(row["start_room"], row["destination_room"]) for row in rows] == expected:
                assert metadata["route"][0] == metadata["route"][-1]
                cycles.append(dict(session=session, cycle=cycle, route=metadata["route"],
                                   trips=len(rows), duration_s=sum(float(r["manager_total_s"]) for r in rows)))

    assert len(trials) == 15 and len(exclusions) == 1
    assert len({row["trip_id"] for row in trials}) == len(trials)
    assert all(row["timing_source"] == "manager_monotonic" for row in steps)
    assert len({row["request_id"] for row in commands}) == len(commands)
    config_path = Path("/home/khai/elevator_robot/config/elevator.yaml")
    config_hash = hashlib.sha256(config_path.read_bytes()).hexdigest()
    assert all(json.loads((SOURCE/s/"metadata.json").read_text())["rooms_config_sha256"] == config_hash for s in SESSIONS)
    config = yaml.safe_load(config_path.read_text())
    checks = []
    for row in trials:
        trace = [r for r in traces if r["trip_id"] == row["trip_id"]]
        start = next(r["t_mono"] for r in trace if r["event"] == "step" and r["step"] == "STARTING")
        finish = next(r for r in trace if r["event"] == "trip_finished")
        assert finish["result"] == "COMPLETED"
        total = float(row["manager_total_s"])
        assert abs((finish["t_mono"]-start)-total) < 1e-6
        trip_steps = [s for s in steps if s["trip_id"] == row["trip_id"]]
        assert abs(sum(float(s["duration_s"]) for s in trip_steps)-total) < 0.01
        target = config[f"floor_{row['destination_floor']}"]["rooms"][row["destination_room"]]
        error = math.hypot(float(row["amcl_x_m"])-target["x"], float(row["amcl_y_m"])-target["y"])
        assert abs(error-float(row["amcl_end_error_m"])) <= 0.000051
        checks.append(dict(trip_id=row["trip_id"], trace_duration_s=finish["t_mono"]-start,
                           steps_sum_s=sum(float(s["duration_s"]) for s in trip_steps),
                           recalculated_amcl_error_m=error))
    for command in commands:
        assert command["outcome"] == "COMPLETED"
        send = float(command["first_send_mono_s"])
        latency = float(command["completed_mono_s"])-send
        assert abs(latency-float(command["completed_latency_s"])) <= 0.000501
        state = json.loads(command["completed_state"])
        assert not state["moving"]
        expected_floor = command["destination_floor"] or command["expected_floor"]
        assert state["current_floor"] == int(expected_floor)
        if command["command"] == "OPEN_DOOR":
            assert state["door_state"] == "OPEN" and state["door_mode"] == "ROBOT_HOLD"
        elif command["command"] == "CLOSE_DOOR":
            assert state["door_state"] == "CLOSED"

    same = [r for r in trials if r["start_floor"] == r["destination_floor"]]
    different = [r for r in trials if r["start_floor"] != r["destination_floor"]]
    different_ids = {r["trip_id"] for r in different}
    routes = defaultdict(list)
    destinations = defaultdict(list)
    for row in trials:
        routes[f"{row['start_room']}->{row['destination_room']}"].append(row)
        destinations[row["destination_room"]].append(row)
    step_groups = defaultdict(list)
    for row in steps:
        if row["trip_id"] in different_ids:
            step_groups[row["step"]].append(row["duration_s"])
    command_groups = {}
    for name in sorted({r["command"] for r in commands}):
        group = [r for r in commands if r["command"] == name]
        command_groups[name] = dict(n=len(group),
            accepted=statistics(r["accepted_latency_s"] for r in group),
            completed=statistics(r["completed_latency_s"] for r in group),
            attempts=dict(Counter(r["attempts"] for r in group)),
            retries=dict(Counter(r["retries"] for r in group)))
    summary = dict(date="2026-12-04", selection="15 completed trips; one recorded door-closing failure excluded",
        attempted=16, selected=15, excluded=1, selected_completion_pct=100,
        sessions=sessions, completed_cycles=cycles,
        groups=dict(all=trip_stats(trials), same_floor=trip_stats(same), different_floor=trip_stats(different)),
        routes={k:trip_stats(v) for k,v in sorted(routes.items())},
        destinations={k:trip_stats(v) for k,v in sorted(destinations.items())},
        steps_different_floor={k:statistics(v) for k,v in step_groups.items()},
        commands=command_groups,
        transitions={key:statistics(r[key] for r in different) for key in (
            "entry_hold_to_goal_s", "exit_hold_to_goal_s", "amcl_ready_to_exit_goal_s")},
        trace_events=dict(Counter(r["event"] for r in traces)))
    write_csv("selected-trials.csv", trials)
    write_csv("selected-steps.csv", steps)
    write_csv("selected-commands.csv", commands)
    (OUTPUT/"summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2)+"\n")
    audit = dict(source_files_sha256=hashes, room_config_sha256=config_hash,
                 exclusions=exclusions, checks=checks)
    (OUTPUT/"audit.json").write_text(json.dumps(audit, ensure_ascii=False, indent=2)+"\n")

    plt.rcParams.update({"font.family":"DejaVu Sans", "font.size":10, "pdf.fonttype":42})
    fig, ax = plt.subplots(figsize=(7.2, 4.3))
    order = ["101->102", "201->202", "101->201", "102->201", "201->101", "202->101", "202->102", "102->202"]
    for y, route in enumerate(order):
        group = routes[route]
        color = "#236b8e" if group[0]["start_floor"] == group[0]["destination_floor"] else "#b56c24"
        offsets = [0] if len(group) == 1 else [0.16*(i-(len(group)-1)/2) for i in range(len(group))]
        ax.scatter([float(r["manager_total_s"]) for r in group], [y+off for off in offsets],
                   c=color, s=45, marker="o" if y<2 else "s", zorder=3,
                   label="Cùng tầng" if y==0 else "Khác tầng" if y==2 else None)
    ax.set_yticks(range(len(order)), [r.replace("->", " → ")+f"  (n={len(routes[r])})" for r in order])
    ax.invert_yaxis()
    ax.set_xlabel("Thời gian thực hiện nhiệm vụ (s)")
    ax.set_ylabel("Tuyến phòng")
    ax.set_xlim(0,200)
    ax.grid(axis="x", alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(loc="upper right", frameon=False)
    fig.tight_layout()
    fig.savefig(ROOT/"figures/experiment-duration-20261204.pdf", bbox_inches="tight")
    fig.savefig(ROOT/"figures/experiment-duration-20261204.png", dpi=180, bbox_inches="tight")
    plt.close(fig)
    print(json.dumps(dict(selected=len(trials), same_floor=len(same), different_floor=len(different),
                          completed_cycles=cycles, commands=len(commands), checks="passed"), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
