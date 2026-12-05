"""Summarize recorded experiments and optionally plot one robot–elevator trip."""

import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import statistics


def read_rows(path):
    if path.is_file():
        with path.open(encoding="utf-8", newline="") as source:
            yield from csv.DictReader(source)


def describe(rows, field):
    values = [float(row[field]) for row in rows if row.get(field) not in ("", None)]
    values = [value for value in values if math.isfinite(value)]
    if not values:
        return None
    return dict(count=len(values), median=round(statistics.median(values), 3),
                min=round(min(values), 3), max=round(max(values), 3))


def aggregate(folders):
    trials_by_route = defaultdict(list)
    commands_by_type = defaultdict(list)
    for folder in folders:
        if not (folder / "metadata.json").is_file():
            continue
        metadata = json.loads((folder / "metadata.json").read_text(encoding="utf-8"))
        network = metadata.get("network") or "unknown"
        broker = metadata.get("manager_broker_host") or metadata.get("broker_host") or "unknown"
        trials = {}
        for trial in read_rows(folder / "trials.csv"):
            route = f'{trial["start_room"]}->{trial["destination_room"]}'
            trials_by_route[network, broker, route].append(trial)
            trials[trial["trip_id"]] = trial["result"]
        for command in read_rows(folder / "commands.csv"):
            outcome = trials.get(command["trip_id"], "UNCONFIRMED")
            commands_by_type[network, broker, outcome, command["command"]].append(command)

    trial_stats = []
    for (network, broker, route), rows in sorted(trials_by_route.items()):
        counts = Counter(row["result"] for row in rows)
        eligible = len(rows) - counts["ABORTED_LINK"]
        completed = [row for row in rows if row["result"] == "COMPLETED"]
        fallback = [row for row in completed if not row.get("manager_total_s")]
        aborted = [row for row in rows if row["result"] == "ABORTED_LINK"]
        trial_stats.append(dict(
            network=network, broker_host=broker, route=route, attempted=len(rows),
            eligible=eligible, completed=len(completed), aborted_link=len(aborted), results=counts,
            completion_pct=round(100 * len(completed) / eligible, 2) if eligible else None,
            completed_metrics={
                field: describe(fallback if field == "elapsed_s" else completed, field)
                for field in ("manager_total_s", "elapsed_s", "amcl_end_error_m",
                              "manual_end_error_cm", "entry_hold_to_goal_s",
                              "exit_hold_to_goal_s", "amcl_ready_to_exit_goal_s")
            },
            link_loss_metrics={
                field: describe(aborted, field)
                for field in ("failure_heartbeat_age_s", "link_loss_to_goal_cancel_s")
            },
        ))

    command_stats = []
    for (network, broker, trip_result, command), rows in sorted(commands_by_type.items()):
        completed = [row for row in rows if row["outcome"] == "COMPLETED"]
        command_stats.append(dict(
            network=network, broker_host=broker, trip_result=trip_result, command=command,
            count=len(rows), outcomes=Counter(row["outcome"] for row in rows),
            retry_count=sum(int(row["retries"]) > 0 for row in rows),
            completed_first_attempt=sum(int(row["attempts"]) == 1 for row in completed),
            completed_after_retry=sum(int(row["attempts"]) > 1 for row in completed),
            accepted_latency_s=describe(rows, "accepted_latency_s"),
            completed_latency_s=describe(completed, "completed_latency_s"),
        ))
    return {"trials_by_route": trial_stats, "commands_by_type": command_stats}


def plot_trip(folders, trip_id, output):
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    records = []
    for folder in folders:
        trace = folder / "manager_events.jsonl"
        if not trace.is_file():
            continue
        with trace.open(encoding="utf-8") as source:
            matches = [record for line in source if (record := json.loads(line))["trip_id"] == trip_id]
        if matches:
            records = matches
            break
    start = next((record["t_mono"] for record in records
                  if record["event"] == "step" and record.get("step") == "STARTING"), None)
    if start is None:
        raise ValueError(f"Thiếu trace STARTING của chuyến {trip_id}")

    robot = []
    elevator = []
    actions = {"RPP entry": "Vào cabin", "RPP exit": "Ra cabin"}
    events = {"load_map_done": "Nạp bản đồ", "amcl_ready": "AMCL sẵn sàng",
              "goal_cancel_requested": "Yêu cầu hủy goal"}
    for record in records:
        event = record["event"]
        if event == "mqtt_request":
            label = record["command"]
            floor = record.get("destination_floor") or record.get("expected_floor")
            if floor is not None:
                label += f" T{floor}"
            for i, send in enumerate(record["sends"], start=1):
                suffix = f" #{i}" if i > 1 else ""
                elevator.append((send["t_mono"], f"Gửi {label}{suffix}", "tab:blue"))
            for result, reply in record["replies"].items():
                elevator.append((reply["t_mono"], f"{result} {label}", "tab:orange"))
        elif event == "goal_sent" and record.get("action") in actions:
            robot.append((record["t_mono"], actions[record["action"]], "tab:green"))
        elif event == "trip_finished":
            robot.append((record["t_mono"], record["result"], "tab:green"))
        elif event in events:
            robot.append((record["t_mono"], events[event], "tab:green"))

    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(15, 7), layout="constrained")
    try:
        for ax, title, marks in zip(axes, ("Robot", "Giao tiếp với thang"), (robot, elevator)):
            ax.set_ylabel(title)
            ax.set_yticks([])
            ax.grid(axis="x", alpha=0.25)
            recent = []
            for at, label, color in sorted(marks):
                x = at - start
                # Stagger nearby labels so consecutive sends/replies stay readable.
                recent = [(when, slot) for when, slot in recent if x - when < 12]
                occupied = {slot for _, slot in recent}
                slot = next(slot for slot in range(len(occupied) + 1) if slot not in occupied)
                recent.append((x, slot))
                level = slot + 1
                ax.vlines(x, 0, level, color=color, alpha=0.5)
                ax.scatter(x, 0, color=color, s=18)
                ax.annotate(label, (x, level), fontsize=8, rotation=20)
            ax.margins(x=0.13, y=0.20)
        axes[-1].set_xlabel("Thời gian từ STARTING (s)")
        axes[-1].xaxis.set_major_locator(MaxNLocator(nbins=12))
        fig.savefig(output, dpi=180)
    finally:
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, nargs="?", default=Path("experiment_results"))
    parser.add_argument("--timeline", metavar="TRIP_ID")
    parser.add_argument("--timeline-output", type=Path)
    args = parser.parse_args()
    if not args.root.is_dir():
        parser.error(f"Không tìm thấy thư mục {args.root}")
    folders = [args.root] if (args.root / "metadata.json").is_file() else sorted(
        folder for folder in args.root.iterdir() if folder.is_dir()
    )
    if args.timeline:
        try:
            plot_trip(folders, args.timeline, args.timeline_output or Path(f"{args.timeline}.png"))
        except (ImportError, OSError, ValueError) as error:
            parser.error(str(error))
    elif args.timeline_output:
        parser.error("--timeline-output cần --timeline")
    print(json.dumps(aggregate(folders), ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
