#!/usr/bin/env python3
"""Run room-to-room experiments through the existing elevator manager topics."""

import argparse
from contextlib import nullcontext
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import time
import uuid


COMMAND_TOPIC = "/elevator/set_destination"
STATUS_TOPIC = "/elevator/manager_status"
STATUS_TIMEOUT = 4.0
ESP_REPO = Path("/home/khai/Do_An/Laptop_Pi5/Esp32_CH340_2")
TRIAL_FIELDS = (
    "trial", "cycle", "start_room", "destination_room", "start_floor", "destination_floor",
    "trip_id", "result", "elapsed_s", "observed_acceptance_s", "last_step",
    "reported_floor", "amcl_x_m", "amcl_y_m", "amcl_end_error_m", "detail",
    "amcl_start_x_m", "amcl_start_y_m", "amcl_start_error_m",
    "failure_class", "manager_total_s", "manual_end_error_cm", "failure_heartbeat_age_s",
    "entry_hold_to_goal_s", "exit_hold_to_goal_s", "amcl_ready_to_exit_goal_s",
    "link_loss_to_goal_cancel_s",
)
COMMAND_FIELDS = (
    "trial", "trip_id", "request_id", "command", "command_seq", "destination_floor",
    "expected_floor", "attempts", "retries", "publish_calls", "first_send_mono_s",
    "accepted_mono_s", "completed_mono_s", "rejected_mono_s", "accepted_latency_s",
    "completed_latency_s", "accepted_state", "completed_state", "rejected_state",
    "outcome", "failure_class", "detail",
)
STEP_FIELDS = ("trial", "trip_id", "step", "observed_start_s", "observed_end_s", "duration_s",
               "timing_source")
REQUIRED_STATUS = {"trip_id", "task_state", "trip_active", "current_step", "robot_floor",
                   "destination_room", "robot_inside", "esp_online"}


class ExperimentStopped(RuntimeError):
    """The runner cannot continue reliably."""


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--route", nargs="+", required=True, type=int,
                        help="Phòng xuất phát và các phòng đích, ví dụ 101 201 101")
    parser.add_argument("--cycles", type=int, default=1)
    parser.add_argument("--rest", type=float, default=3.0, help="Số giây nghỉ giữa hai lượt")
    parser.add_argument("--trial-timeout", type=float, default=1200.0, help="Giây tối đa cho một lượt")
    parser.add_argument("--accept-timeout", type=float, default=10.0, help="Giây chờ thấy chuyến mới")
    parser.add_argument("--output", type=Path, default=Path("experiment_results"))
    parser.add_argument("--condition", required=True, help="Ghi chú mạng, vị trí xuất phát, môi trường thử")
    parser.add_argument("--network", required=True, choices=("campus", "private"),
                        help="Mạng được sử dụng trong phiên thực nghiệm")
    parser.add_argument("--broker-host", help="Broker dự kiến, đối chiếu với status của manager")
    parser.add_argument("--measure", action="store_true",
                        help="Nhập khoảng cách đo tại đích (cm) sau mỗi lượt hoàn thành")
    parser.add_argument("--start-tolerance", type=float, default=0.5,
                        help="Sai lệch vị trí tối đa tại phòng xuất phát, tính bằng mét")
    parser.add_argument("--manager-log", type=Path, default=os.environ.get("ELEVATOR_EXPERIMENT_LOG"),
                        help="File JSONL của manager trên máy này hoặc trên ổ đĩa dùng chung")
    parser.add_argument("--esp-repo", type=Path, default=ESP_REPO, help="Thư mục repo firmware ESP32")
    parser.add_argument("--rooms-config", type=Path,
                        default=Path(__file__).resolve().parents[3] / "config/elevator.yaml")
    args = parser.parse_args(argv)
    if len(args.route) < 2 or any(a == b for a, b in zip(args.route, args.route[1:])):
        parser.error("--route cần ít nhất hai phòng, các phòng liên tiếp phải khác nhau")
    if args.cycles < 1 or not 0 <= args.rest < float("inf"):
        parser.error("--cycles phải >= 1 và --rest phải hữu hạn, >= 0")
    if not 0 < args.accept_timeout < args.trial_timeout < float("inf"):
        parser.error("Cần 0 < --accept-timeout < --trial-timeout")
    if args.cycles > 1 and args.route[0] != args.route[-1]:
        parser.error("Muốn lặp nhiều chu trình, phòng cuối phải trùng phòng xuất phát")
    args.condition = args.condition.strip()
    if not args.condition:
        parser.error("--condition phải mô tả điều kiện thực nghiệm")
    if not 0 < args.start_tolerance < float("inf"):
        parser.error("--start-tolerance phải hữu hạn và lớn hơn 0")
    return args


def git_metadata(repo):
    def read(*args):
        return subprocess.check_output(
            ["git", "-C", str(repo), *args], text=True, stderr=subprocess.DEVNULL, timeout=3,
        ).strip()

    try:
        return dict(path=str(repo.resolve()), commit=read("rev-parse", "HEAD"),
                    dirty=bool(read("status", "--porcelain")))
    except (OSError, subprocess.SubprocessError):
        return dict(path=str(repo.resolve()), commit=None, dirty=None)


def trace_offset(path):
    if path:
        try:
            stat = path.stat()
            return (stat.st_dev, stat.st_ino), stat.st_size
        except OSError:
            pass
    return None, 0


def trace_started(records):
    return any(record.get("event") == "step" and record.get("step") == "STARTING"
               for record in records)


def read_trip_trace(path, checkpoint, trip_id):
    if not path or not trip_id:
        return []
    identity, offset = checkpoint
    try:
        with path.open("rb") as source:
            stat = os.fstat(source.fileno())
            if identity == (stat.st_dev, stat.st_ino) and offset <= stat.st_size:
                source.seek(offset)
            records = []
            for line in source:
                try:
                    record = json.loads(line)
                except (ValueError, UnicodeError):
                    continue
                if (isinstance(record, dict) and record.get("trip_id") == trip_id
                        and isinstance(record.get("event"), str)
                        and isinstance(record.get("t_mono"), (float, int))
                        and math.isfinite(record["t_mono"])):
                    records.append(record)
            return records
    except OSError:
        return []


def manager_marks(records):
    steps = [(record["t_mono"], record["step"]) for record in records
             if record["event"] == "step" and record["step"] != "COMPLETED"]
    finished = next((record for record in records if record["event"] == "trip_finished"), None)
    if not steps or steps[0][1] != "STARTING" or finished is None:
        return []
    return sorted(steps, key=lambda mark: mark[0]) + [(finished["t_mono"], "TERMINAL")]


def duration(start, end):
    if start is not None and end is not None and end >= start:
        return round(end - start, 3)
    return None


def manual_measurement():
    while True:
        try:
            value = input("Khoảng cách từ điểm chuẩn robot đến dấu đích (cm, Enter để bỏ qua): ").strip()
        except EOFError:
            return None
        if not value:
            return None
        try:
            measured = float(value.replace(",", "."))
            if 0 <= measured < math.inf:
                return measured
        except ValueError:
            pass
        print("Nhập khoảng cách hữu hạn, không âm, hoặc Enter để bỏ qua.", flush=True)


class Recorder:
    def __init__(self, folder, events, trials, steps, commands, trace, run_id):
        self.folder = folder
        self.events = events
        self.trials = csv.DictWriter(trials, fieldnames=TRIAL_FIELDS)
        self.steps = csv.DictWriter(steps, fieldnames=STEP_FIELDS)
        self.commands = csv.DictWriter(commands, fieldnames=COMMAND_FIELDS)
        self.trial_file, self.step_file, self.command_file = trials, steps, commands
        self.trace = trace
        self.run_id = run_id
        self.started = time.monotonic()
        self.active_trial = None
        self.results = []
        self.trials.writeheader()
        self.steps.writeheader()
        self.commands.writeheader()
        commands.flush()
        trials.flush()
        steps.flush()

    def event(self, kind, **fields):
        data = dict(run_id=self.run_id, trial=self.active_trial, timestamp_utc=utc_now(),
                    elapsed_s=round(time.monotonic() - self.started, 6), event=kind, **fields)
        self.events.write(json.dumps(data, ensure_ascii=False) + "\n")
        self.events.flush()

    def save_trial(self, trial):
        self.trials.writerow(trial)
        self.trial_file.flush()
        self.results.append(dict(trial))
        self.event("trial_finished", result=trial)

    def save_steps(self, trial, origin, transitions, timing_source):
        for (start, step), (end, _) in zip(transitions, transitions[1:]):
            self.steps.writerow(dict(
                trial=trial["trial"], trip_id=trial["trip_id"], step=step,
                observed_start_s=round(start - origin, 3), observed_end_s=round(end - origin, 3),
                duration_s=round(end - start, 3), timing_source=timing_source,
            ))
        self.step_file.flush()

    def save_manager_trace(self, row, records):
        hold = amcl_ready = None
        failure = next((record for record in records if record["event"] == "trip_failure"), {})
        cancelled_at = next((record["t_mono"] for record in records
                             if record["event"] == "goal_cancel_requested"), None)
        row["link_loss_to_goal_cancel_s"] = duration(failure.get("detected_at"), cancelled_at)
        for record in records:
            self.trace.write(json.dumps(record, ensure_ascii=False) + "\n")
            event = record["event"]
            if event == "mqtt_request":
                self.save_command(row, record)
            elif event == "door_hold_confirmed":
                hold = record["t_mono"]
            elif event == "amcl_ready":
                amcl_ready = record["t_mono"]
            elif event == "goal_sent" and record.get("action") in ("RPP entry", "RPP exit"):
                phase = "entry" if record["action"] == "RPP entry" else "exit"
                row[f"{phase}_hold_to_goal_s"] = duration(hold, record["t_mono"])
                if phase == "exit":
                    row["amcl_ready_to_exit_goal_s"] = duration(amcl_ready, record["t_mono"])
        self.trace.flush()
        self.command_file.flush()

    def save_command(self, row, record):
        fields = {key: record.get(key) for key in COMMAND_FIELDS if key in record}
        sends = record["sends"]
        sent = next((send["t_mono"] for send in sends if send["rc"] == 0), None)
        fields.update(trial=row["trial"], publish_calls=len(sends),
                      retries=max(0, record["attempts"] - 1), first_send_mono_s=sent)
        for result, reply in record["replies"].items():
            name = result.lower()
            fields[f"{name}_mono_s"] = reply["t_mono"]
            fields[f"{name}_state"] = json.dumps(reply["state"], ensure_ascii=False)
            if result in ("ACCEPTED", "COMPLETED"):
                fields[f"{name}_latency_s"] = duration(sent, reply["t_mono"])
        self.commands.writerow(fields)

    def summary(self, planned, reason):
        counts = {}
        by_route = {}
        durations = {}
        for row in self.results:
            result = row["result"]
            counts[result] = counts.get(result, 0) + 1
            route = f'{row["start_room"]}->{row["destination_room"]}'
            group = by_route.setdefault(route, {"attempted": 0, "completed": 0, "aborted_link": 0})
            group["attempted"] += 1
            group["completed"] += int(result == "COMPLETED")
            group["aborted_link"] += int(result == "ABORTED_LINK")
            if result == "COMPLETED":
                for key in ("manager_total_s", "elapsed_s"):
                    if row.get(key) is not None:
                        durations.setdefault((route, key), []).append(row[key])
                        break
        for route, group in by_route.items():
            eligible = group["attempted"] - group["aborted_link"]
            group["eligible"] = eligible
            group["completion_pct"] = (round(100 * group["completed"] / eligible, 2)
                                       if eligible else None)
            group["completed_duration_by_source"] = {}
            for key in ("manager_total_s", "elapsed_s"):
                values = durations.get((route, key))
                if values:
                    group["completed_duration_by_source"][key] = dict(
                        count=len(values), median_s=round(statistics.median(values), 3),
                        min_s=round(min(values), 3), max_s=round(max(values), 3),
                    )
        aborted_link = counts.get("ABORTED_LINK", 0)
        eligible = len(self.results) - aborted_link
        summary = dict(
            planned=planned, attempted=len(self.results), results=counts, by_route=by_route,
            completed=counts.get("COMPLETED", 0), aborted_link=aborted_link, eligible=eligible,
            completion_pct=round(100 * counts.get("COMPLETED", 0) / eligible, 2) if eligible else None,
            stop_reason=reason,
        )
        (self.folder / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2))
        return summary


class Runner:
    def __init__(self, node, rclpy, int_msg, string_msg, recorder, args, rooms):
        self.node, self.ros, self.int_msg = node, rclpy, int_msg
        self.recorder, self.args, self.rooms = recorder, args, rooms
        self.latest = None
        self.received = 0.0
        self.status_sub = node.create_subscription(string_msg, STATUS_TOPIC, self.on_status, 10)
        self.command_pub = node.create_publisher(int_msg, COMMAND_TOPIC, 10)

    def on_status(self, message):
        try:
            data = json.loads(message.data)
        except ValueError:
            return
        if isinstance(data, dict) and REQUIRED_STATUS <= data.keys():
            self.received = time.monotonic()
            self.latest = data
            self.recorder.event("manager_status", status=data)

    def spin(self):
        if not self.ros.ok():
            raise ExperimentStopped("ROS đã dừng")
        self.ros.spin_once(self.node, timeout_sec=0.1)

    def check_status(self):
        if self.latest is None or time.monotonic() - self.received > STATUS_TIMEOUT:
            raise ExperimentStopped("Mất dữ liệu manager_status")
        if self.node.count_publishers(STATUS_TOPIC) != 1:
            raise ExperimentStopped("Cần đúng một publisher manager_status")

    def wait_ready(self):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            self.spin()
            if self.latest is not None and self.command_pub.get_subscription_count():
                self.check_status()
                return
        raise ExperimentStopped("Chưa thấy manager hoặc subscriber nhận phòng đích")

    def check_ready(self, start_floor, target_floor, previous_trip=None):
        self.check_status()
        status = self.latest
        if previous_trip is not None and status["trip_id"] != previous_trip:
            raise ExperimentStopped("Phát hiện chuyến khác giữa hai lượt thực nghiệm")
        if (status["trip_active"] or status["robot_inside"] or
                status["task_state"] not in ("IDLE", "COMPLETED")):
            raise ExperimentStopped(f'Manager chưa sẵn sàng: {status["task_state"]}')
        if status["robot_floor"] != start_floor:
            raise ExperimentStopped(f'Manager báo tầng {status["robot_floor"]}, cần tầng {start_floor}')
        if start_floor != target_floor and not status["esp_online"]:
            raise ExperimentStopped("ESP chưa online cho lượt chuyển tầng")
        if not self.command_pub.get_subscription_count():
            raise ExperimentStopped("Mất subscriber nhận phòng đích")

    def run_trial(self, number, cycle, start_room, room, previous_trip):
        start_floor, start_pose = self.rooms[start_room]
        target_floor, target_pose = self.rooms[room]
        self.check_ready(start_floor, target_floor, previous_trip)
        start_x, start_y = self.latest.get("robot_x"), self.latest.get("robot_y")
        if not all(isinstance(value, (int, float)) and math.isfinite(value)
                   for value in (start_x, start_y)):
            raise ExperimentStopped(f"Chưa có pose AMCL để kiểm tra vị trí xuất phát phòng {start_room}")
        start_error = math.hypot(start_x - start_pose["x"], start_y - start_pose["y"])
        self.recorder.event("start_pose_checked", planned_trial=number, start_room=start_room,
                            amcl_x_m=start_x, amcl_y_m=start_y, distance_m=start_error,
                            within_tolerance=start_error <= self.args.start_tolerance)
        if start_error > self.args.start_tolerance:
            raise ExperimentStopped(
                f"Pose AMCL cách phòng {start_room} {start_error:.3f} m, "
                f"vượt ngưỡng {self.args.start_tolerance:g} m"
            )
        baseline = self.latest["trip_id"]
        checkpoint = trace_offset(self.args.manager_log)
        trace_deadline = None
        trace_missing = False
        row = dict(trial=number, cycle=cycle, start_room=start_room, destination_room=room,
                   start_floor=start_floor, destination_floor=target_floor,
                   amcl_start_x_m=start_x, amcl_start_y_m=start_y,
                   amcl_start_error_m=round(start_error, 4))
        self.recorder.active_trial = number
        self.recorder.event("destination_requested", destination_room=room, baseline_trip_id=baseline)
        sent = time.monotonic()
        transitions = []
        observed = None
        try:
            self.command_pub.publish(self.int_msg(data=room))
            while True:
                self.spin()
                self.check_status()
                status, now = self.latest, time.monotonic()
                trip_id = status["trip_id"]
                if not row.get("trip_id") and trip_id and trip_id != baseline:
                    if status.get("trip_destination_room", status["destination_room"]) != room:
                        raise ExperimentStopped(
                            "Thấy trip_id mới nhưng không ghép được với phòng yêu cầu"
                        )
                    row["trip_id"] = trip_id
                    row["observed_acceptance_s"] = round(self.received - sent, 3)
                    self.recorder.event("trip_observed", trip_id=trip_id)
                    if self.args.manager_log:
                        trace_deadline = self.received + 2.0
                if row.get("trip_id"):
                    if trip_id != row["trip_id"]:
                        raise ExperimentStopped("trip_id thay đổi khi lượt chưa kết thúc")
                    observed = status
                    if trace_deadline is not None and now >= trace_deadline:
                        records = read_trip_trace(self.args.manager_log, checkpoint, trip_id)
                        trace_missing = not trace_started(records)
                        if trace_missing:
                            print("Manager chưa ghi log cho chuyến này; sẽ dừng phiên sau lượt hiện tại.",
                                  flush=True)
                            self.recorder.event("manager_trace_unavailable", trip_id=trip_id)
                        trace_deadline = None
                    step = status["current_step"]
                    if not transitions or step != transitions[-1][1]:
                        transitions.append((self.received, step))
                    state = status["task_state"]
                    if not status["trip_active"] and state in ("COMPLETED", "RECOVERY_REQUIRED"):
                        if state == "COMPLETED" and (
                            status["robot_floor"] != target_floor or status["robot_inside"]
                        ):
                            raise ExperimentStopped("Trạng thái cuối không khớp tầng đích hoặc cabin")
                        cls = status.get("failure_class")
                        row["result"] = ("COMPLETED" if state == "COMPLETED"
                                         else "ABORTED_LINK" if cls == "LINK_LOSS" else "MANAGER_FAILED")
                        row["failure_class"] = cls
                        row["failure_heartbeat_age_s"] = status.get("failure_heartbeat_age_s")
                        row["manager_total_s"] = status.get("manager_total_s")
                        row["detail"] = status.get("last_error")
                        row["elapsed_s"] = round(self.received - sent, 3)
                        if transitions[-1][0] != self.received:
                            transitions.append((self.received, "TERMINAL"))
                        if state == "COMPLETED" and self.args.measure:
                            try:
                                row["manual_end_error_cm"] = manual_measurement()
                            except KeyboardInterrupt:
                                self.recorder.event("manual_measurement_interrupted")
                                raise
                        break
                elif now - sent >= self.args.accept_timeout:
                    raise ExperimentStopped("Không quan sát được xác nhận nhận chuyến")
                if now - sent >= self.args.trial_timeout:
                    raise ExperimentStopped("Hết thời gian quan sát lượt")
        except KeyboardInterrupt:
            if "result" not in row:
                row.update(result="INTERRUPTED", detail="Người vận hành dừng công cụ ghi")
            raise
        except Exception as error:
            row.update(result="UNCONFIRMED", detail=str(error))
            raise
        finally:
            row.setdefault("elapsed_s", round(time.monotonic() - sent, 3))
            if observed:
                x, y = observed.get("robot_x"), observed.get("robot_y")
                row.update(last_step=observed["current_step"], reported_floor=observed["robot_floor"],
                           amcl_x_m=x, amcl_y_m=y)
                if row["result"] == "COMPLETED" and x is not None and y is not None:
                    row["amcl_end_error_m"] = round(
                        ((x - target_pose["x"]) ** 2 + (y - target_pose["y"]) ** 2) ** 0.5, 4
                    )
            records = read_trip_trace(self.args.manager_log, checkpoint, row.get("trip_id"))
            if records:
                self.recorder.save_manager_trace(row, records)
            marks = manager_marks(records)
            if marks:
                origin = marks[0][0]
                self.recorder.save_steps(row, origin, marks, "manager_monotonic")
                if row.get("manager_total_s") is None:
                    row["manager_total_s"] = duration(origin, marks[-1][0])
            else:
                if self.args.manager_log and row.get("trip_id"):
                    self.recorder.event("manager_timing_incomplete", trip_id=row["trip_id"])
                    if not trace_started(records) and not trace_missing:
                        trace_missing = True
                        print("Manager chưa ghi log cho chuyến này. Dùng mốc nhận status.", flush=True)
                if transitions:
                    fallback = [(sent, "AWAITING_STATUS"), *transitions]
                    self.recorder.save_steps(row, sent, fallback, "manager_status_receipt")
            self.recorder.save_trial(row)
            self.recorder.active_trial = None
            timing = "manager_total_s" if row.get("manager_total_s") is not None else "elapsed_s"
            print(f"Lượt {number}: {start_room} → {room} | {row['result']} | "
                  f"{row[timing]:.3f} s ({timing})", flush=True)
        if trace_missing:
            raise ExperimentStopped("Manager chưa ghi log đúng tệp cho chuyến đã nhận")
        return row

    def run(self):
        previous_trip = self.latest["trip_id"]
        stops = list(zip(self.args.route, self.args.route[1:]))
        number = 0
        planned = len(stops) * self.args.cycles
        for cycle in range(1, self.args.cycles + 1):
            for start_room, room in stops:
                number += 1
                row = self.run_trial(number, cycle, start_room, room, previous_trip)
                if row["result"] != "COMPLETED":
                    raise ExperimentStopped(row["detail"] or "Manager báo lượt thất bại")
                previous_trip = row["trip_id"]
                if number < planned:
                    deadline = time.monotonic() + self.args.rest
                    while time.monotonic() < deadline:
                        self.spin()
                        self.check_status()
                        if self.latest["trip_active"] or self.latest["trip_id"] != previous_trip:
                            raise ExperimentStopped("Phát hiện chuyến khác trong thời gian nghỉ")


def main():
    args = parse_args()
    import rclpy
    from std_msgs.msg import Int32, String
    import yaml

    try:
        config = yaml.safe_load(args.rooms_config.read_text())
        rooms = {int(room): (int(floor.removeprefix("floor_")), pose)
                 for floor, section in config.items() if floor.startswith("floor_")
                 for room, pose in section["rooms"].items()}
        unknown = set(args.route) - rooms.keys()
        if unknown:
            raise ValueError(f"Phòng không có trong cấu hình: {sorted(unknown)}")
    except (OSError, ValueError, TypeError, KeyError, AttributeError, yaml.YAMLError) as error:
        raise SystemExit(f"Lỗi cấu hình: {error}") from error

    print(f"Tuyến {args.route}, {args.cycles} chu trình. Đặt robot tại phòng {args.route[0]}.")
    print("Giám sát robot, giữ lối đi trống và không gửi nhiệm vụ từ GUI/menu trong lúc thử.")
    try:
        if input("Nhập RUN để bắt đầu: ").strip() != "RUN":
            return 0
    except (KeyboardInterrupt, EOFError):
        return 0

    robot_git = git_metadata(Path(__file__).resolve().parents[3])
    esp_git = git_metadata(args.esp_repo)
    run_id = f"{datetime.now().strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:8]}"
    folder = args.output / run_id
    folder.mkdir(parents=True)
    metadata = dict(run_id=run_id, started_utc=utc_now(), route=args.route, cycles=args.cycles,
                    condition=args.condition, network=args.network, broker_host=args.broker_host,
                    manual_measurement=args.measure, rest_s=args.rest,
                    trial_timeout_s=args.trial_timeout, accept_timeout_s=args.accept_timeout,
                    rooms_config=str(args.rooms_config.resolve()),
                    rooms_config_sha256=hashlib.sha256(args.rooms_config.read_bytes()).hexdigest(),
                    start_tolerance_m=args.start_tolerance,
                    repositories={"robot": robot_git, "esp32": esp_git},
                    manager_log=str(args.manager_log.resolve()) if args.manager_log else None,
                    timing_sources={"manager_monotonic": "STARTING",
                                    "manager_status_receipt": "destination publish"})
    (folder / "metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
    print(f"Dữ liệu: {folder.resolve()}", flush=True)

    trace_output = ((folder / "manager_events.jsonl").open("w", encoding="utf-8")
                    if args.manager_log else nullcontext())
    with trace_output as trace, (folder / "events.jsonl").open("w", encoding="utf-8") as events, \
         (folder / "trials.csv").open("w", newline="", encoding="utf-8") as trials, \
         (folder / "steps.csv").open("w", newline="", encoding="utf-8") as steps, \
         (folder / "commands.csv").open("w", newline="", encoding="utf-8") as commands:
        recorder = Recorder(folder, events, trials, steps, commands, trace, run_id)
        planned = (len(args.route) - 1) * args.cycles
        node = None
        reason = None
        try:
            rclpy.init(args=[], signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
            node = rclpy.create_node(f"elevator_experiment_{run_id[-8:]}")
            runner = Runner(node, rclpy, Int32, String, recorder, args, rooms)
            runner.wait_ready()
            broker = runner.latest.get("broker_host")
            metadata["manager_broker_host"] = broker
            metadata["broker_host"] = args.broker_host or broker
            (folder / "metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
            if args.broker_host and broker and args.broker_host != broker:
                raise ExperimentStopped(f"Manager dùng broker {broker}, cần {args.broker_host}")
            runner.run()
        except KeyboardInterrupt:
            reason = "Dừng ghi bằng Ctrl+C"
        except Exception as error:
            reason = str(error)
        finally:
            recorder.event("experiment_finished", stop_reason=reason)
            summary = recorder.summary(planned, reason)
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    print(f"Đã ghi {summary['attempted']}/{planned} lượt tại {folder.resolve()}. "
          f"ABORTED_LINK: {summary['aborted_link']}.")
    if reason:
        print(f"Dừng: {reason}. Kiểm tra trạng thái manager trước khi gửi chuyến tiếp theo.")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
