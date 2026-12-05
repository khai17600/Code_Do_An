"""Correlated, bounded MQTT requests for the simulated elevator (protocol v2)."""
import json
import threading
import time
import uuid

from paho.mqtt.client import MQTT_ERR_NO_CONN


class ElevatorLinkLost(RuntimeError):
    """The manager has evidence of a lost connection or expired heartbeat."""

    def __init__(self, detail, heartbeat_age_s, detected_at):
        super().__init__(detail)
        self.failure_class = "LINK_LOSS"
        self.heartbeat_age_s = heartbeat_age_s
        self.detected_at = detected_at


class ElevatorStatusLinkTimeout(ElevatorLinkLost, TimeoutError):
    """A status request expired while the link was unhealthy."""


class ElevatorMqtt:
    VERSION = 2

    def __init__(self, publish, robot_id, retry_interval=2.0, max_attempts=4,
                 heartbeat_timeout=10.0, trace=None):
        self.trace = trace
        self.publish = publish
        self.robot_id = robot_id
        self.session_id = uuid.uuid4().hex
        self.retry_interval = retry_interval
        self.max_attempts = max_attempts
        self.heartbeat_timeout = heartbeat_timeout
        self.lock = threading.RLock()
        self.connected = False
        self.generation = 0
        self.sequence = 0
        self.snapshot = None
        self.received_at = 0.0
        self.received_since_connect = False
        self.pending = {}
        self.retired_boots = set()
        self.guard = False
        self.guard_failure = None
        self.expected_hold_floor = None

    def connection(self, connected):
        with self.lock:
            if self.connected != connected and not self.guard:
                self.generation += 1
            self.connected = connected
            if not connected:
                self.received_since_connect = False

    def receive(self, payload, retained=False):
        if retained:
            return False
        data = json.loads(payload)
        if not isinstance(data, dict) or data.get('protocol_version') != self.VERSION:
            return False
        if data.get('robot_id') != self.robot_id:
            return False
        if (not isinstance(data.get('boot_id'), str) or not data['boot_id'] or
                type(data.get('uptime_ms')) is not int or data['uptime_ms'] < 0 or
                type(data.get('status_seq')) is not int or data['status_seq'] <= 0 or
                type(data.get('current_floor')) is not int or data['current_floor'] not in (1, 2) or
                type(data.get('target_floor')) is not int or data['target_floor'] not in (1, 2) or
                type(data.get('moving')) is not bool or
                data.get('door_state') not in ('OPEN', 'CLOSED') or
                data.get('door_mode') not in ('AUTO', 'ROBOT_HOLD', 'CLOSED') or
                not isinstance(data.get('hold_session'), str) or
                data.get('result') not in ('STATUS', 'ACCEPTED', 'COMPLETED', 'REJECTED')):
            return False
        if ((data['door_state'] == 'CLOSED') != (data['door_mode'] == 'CLOSED') or
                (data['moving'] and data['door_state'] != 'CLOSED')):
            return False
        with self.lock:
            old = self.snapshot
            if data['boot_id'] in self.retired_boots:
                return False
            if old and old['boot_id'] != data['boot_id']:
                self.retired_boots.add(old['boot_id'])
                self.generation += 1
                if self.guard:
                    self.guard_failure = self.guard_failure or RuntimeError(
                        "ESP khởi động lại trong chuyến."
                    )
            # Match replies even when a newer heartbeat already updated the snapshot.
            pending = self.pending.get(data.get('request_id'))
            if pending and data['result'] in ('ACCEPTED', 'COMPLETED', 'REJECTED'):
                request = pending['request']
                keys = ('robot_id', 'session_id', 'trip_id', 'request_id', 'command', 'command_seq')
                same_boot = not request['boot_id'] or data['boot_id'] == request['boot_id']
                if same_boot and all(data.get(key) == request[key] for key in keys):
                    if self.trace is not None:
                        pending['replies'].setdefault(data['result'], (time.monotonic(), data))
                    # Do not replace a terminal response with a delayed ACCEPTED.
                    previous = pending['response']
                    if not previous or previous['result'] == 'ACCEPTED':
                        pending['response'] = data
            if old and old['boot_id'] == data['boot_id'] and data['status_seq'] <= old['status_seq']:
                return False
            now = time.monotonic()
            # A packet received after the deadline cannot revive the current trip.
            self._check_heartbeat_deadline(now)
            self.snapshot = data
            self.received_at = now
            self.received_since_connect = self.connected
            if self.guard and self.expected_hold_floor is not None and not self._held(data, self.expected_hold_floor):
                self.guard_failure = self.guard_failure or RuntimeError(
                    "ESP không còn giữ cửa tại tầng robot đang vào/ra."
                )
            return True

    def _held(self, data, floor):
        return (not data['moving'] and data['current_floor'] == floor and
                data['door_mode'] == 'ROBOT_HOLD' and
                data['hold_session'] == self.session_id)

    def healthy(self):
        with self.lock:
            return (self.connected and self.received_since_connect and
                    time.monotonic() - self.received_at < self.heartbeat_timeout)

    def fresh_snapshot(self, max_age):
        with self.lock:
            if self.healthy() and time.monotonic() - self.received_at <= max_age:
                return dict(self.snapshot)
            return None

    def _link_error(self, detail, kind=ElevatorLinkLost, now=None):
        now = time.monotonic() if now is None else now
        age = now - self.received_at if self.snapshot is not None else None
        return kind(detail, age, now)

    def begin_guard(self):
        with self.lock:
            if not self.healthy():
                raise self._link_error("Chưa có trạng thái ESP mới qua MQTT.")
            self.guard_failure = None
            self.expected_hold_floor = None
            self.guard = True

    def end_guard(self):
        with self.lock:
            self.guard = False
            self.expected_hold_floor = None

    def expect_hold(self, floor):
        with self.lock:
            self.expected_hold_floor = floor
            if floor is not None and (not self.snapshot or not self._held(self.snapshot, floor)):
                self.guard_failure = self.guard_failure or RuntimeError(
                    "Chưa xác nhận ESP giữ cửa đúng tầng."
                )
                raise self.guard_failure

    def _check_heartbeat_deadline(self, now):
        if self.guard and now - self.received_at >= self.heartbeat_timeout:
            self.guard_failure = self.guard_failure or self._link_error(
                f"Không nhận heartbeat ESP trong {self.heartbeat_timeout:g} giây.", now=now,
            )

    def assert_guard(self):
        with self.lock:
            if self.guard:
                self._check_heartbeat_deadline(time.monotonic())
                if self.guard_failure:
                    raise self.guard_failure

    def request(self, command, *, trip_id='', destination_floor=None,
                expected_floor=None, timeout=15.0, check=lambda: None, on_accepted=None,
                fresh_status_max_age=None):
        waiting_for_status = command == 'GET_STATUS' and fresh_status_max_age is not None
        if waiting_for_status:
            status_deadline = time.monotonic() + timeout
        check()
        with self.lock:
            guarded = self.guard
            if guarded:
                self.assert_guard()
            if waiting_for_status:
                snapshot = self.fresh_snapshot(fresh_status_max_age)
                if snapshot is not None:
                    return snapshot
            elif not guarded and not self.connected:
                raise self._link_error("MQTT chưa kết nối/subscribed.")
            if not guarded and command != 'GET_STATUS' and not self.healthy():
                raise self._link_error("Không gửi lệnh khi trạng thái ESP đã cũ.")
            self.sequence += 1
            request = {
                'protocol_version': self.VERSION, 'robot_id': self.robot_id,
                'session_id': self.session_id, 'trip_id': trip_id,
                'request_id': uuid.uuid4().hex, 'command_seq': self.sequence,
                'boot_id': self.snapshot['boot_id'] if self.snapshot else '',
                'command': command,
            }
            if command != 'GET_STATUS':
                request['expires_at_ms'] = int(
                    self.snapshot['uptime_ms'] +
                    (time.monotonic() - self.received_at + min(timeout, 10.0)) * 1000
                )
            if destination_floor is not None:
                request['destination_floor'] = destination_floor
            if expected_floor is not None:
                request['expected_floor'] = expected_floor
            generation = self.generation
            pending = {'request': request, 'response': None, 'replies': {}}
            self.pending[request['request_id']] = pending
        payload = json.dumps(request)
        deadline = status_deadline if waiting_for_status else time.monotonic() + timeout
        attempts, next_send = 0, 0.0
        accepted_reported = False
        sends = []
        outcome, detail, failure_class = "INTERRUPTED", None, None
        try:
            while True:
                check()
                with self.lock:
                    if guarded:
                        self.assert_guard()
                    if waiting_for_status:
                        # Either a heartbeat or GET_STATUS can provide a fresh snapshot.
                        snapshot = self.fresh_snapshot(fresh_status_max_age)
                        if snapshot is not None and self.received_at < deadline:
                            outcome = "STATUS_OBSERVED"
                            return snapshot
                        ready = self.connected
                        response = None
                    else:
                        if not guarded and not self.connected:
                            raise self._link_error("MQTT ngắt kết nối trong lúc chờ lệnh.")
                        if self.generation != generation:
                            raise RuntimeError("Phiên MQTT/ESP thay đổi trong lúc chờ lệnh; cần phục hồi.")
                        ready = not guarded or self.healthy()
                        response = pending['response'] if ready else None
                    if response and response['result'] == 'REJECTED':
                        outcome = "REJECTED"
                        raise RuntimeError(f"ESP từ chối {command}: {response.get('error', 'UNKNOWN')}")
                    if response and response['result'] == 'COMPLETED':
                        # Validate both correlated completion and latest actual state.
                        current = self.snapshot
                        if command != 'GET_STATUS' and response['boot_id'] != request['boot_id']:
                            raise RuntimeError("ESP đã đổi phiên khởi động.")
                        if command == 'CALL_ELEVATOR':
                            valid = not current['moving'] and current['current_floor'] == destination_floor
                        elif command == 'OPEN_DOOR':
                            valid = self._held(current, expected_floor)
                        elif command == 'CLOSE_DOOR':
                            valid = (not current['moving'] and current['current_floor'] == expected_floor
                                     and current['door_state'] == 'CLOSED')
                        else:
                            valid = True
                        if not valid:
                            raise RuntimeError(f"Trạng thái ESP không còn phù hợp với {command}.")
                        outcome = "COMPLETED"
                        return dict(current)
                if on_accepted is not None and not accepted_reported and response and response['result'] == 'ACCEPTED':
                    accepted_reported = True
                    on_accepted()
                now = time.monotonic()
                if now >= deadline:
                    if waiting_for_status:
                        detail = f"Không xác nhận được trạng thái thang tại vị trí chờ trong {timeout:g} giây."
                        with self.lock:
                            if not self.healthy():
                                raise self._link_error(detail, ElevatorStatusLinkTimeout, now=now)
                        raise TimeoutError(detail)
                    raise TimeoutError(f"Không nhận COMPLETED cho {command} trong {timeout}s.")
                if ready and now >= next_send and attempts < self.max_attempts:
                    published_at = time.monotonic()
                    info = self.publish(payload)
                    if self.trace is not None:
                        sends.append({"t_mono": published_at, "rc": int(info.rc)})
                    # Paho rc == 0 only means accepted for delivery, not executed by ESP.
                    if info.rc == 0:
                        attempts += 1
                        next_send = now + self.retry_interval
                    elif (guarded or waiting_for_status) and info.rc == MQTT_ERR_NO_CONN:
                        # Transport loss can be reported before on_disconnect runs.
                        next_send = now + self.retry_interval
                    elif info.rc == MQTT_ERR_NO_CONN:
                        with self.lock:
                            raise self._link_error(f"MQTT publish thất bại: rc={info.rc}")
                    else:
                        raise RuntimeError(f"MQTT publish thất bại: rc={info.rc}")
                time.sleep(min(0.05, max(0.0, deadline - now)))
        except Exception as error:
            detail = str(error)
            failure_class = getattr(error, "failure_class", None)
            if outcome != "REJECTED":
                outcome = "TIMEOUT" if isinstance(error, TimeoutError) else "FAILED"
            raise
        finally:
            with self.lock:
                self.pending.pop(request['request_id'], None)
            if self.trace is not None:
                self.trace(
                    "mqtt_request", trip_id=trip_id, request_id=request['request_id'],
                    command=command, command_seq=request['command_seq'],
                    destination_floor=destination_floor, expected_floor=expected_floor,
                    sends=sends, attempts=attempts, outcome=outcome, detail=detail,
                    failure_class=failure_class,
                    replies={result: {"t_mono": at, "state": {
                        key: status.get(key) for key in (
                            'boot_id', 'status_seq', 'uptime_ms', 'current_floor', 'target_floor',
                            'moving', 'door_state', 'door_mode', 'error',
                        )
                    }} for result, (at, status) in pending['replies'].items()},
                )
