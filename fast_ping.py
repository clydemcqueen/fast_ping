#!/usr/bin/env python3

"""
Path B fast_ping driver: streams `1300 profile` continuously from a Blue Robotics
Ping1D sonar via BlueOS Bridges, starts in Auto mode to acquire lock, switches to
Manual mode to track at high rate (--rate, default 20 Hz) while managing scan length
and gain, and forwards DISTANCE_SENSOR messages to BlueOS mavlink2rest.

Usage:
  fast_ping.py
  fast_ping.py --rate 20 --air
  fast_ping.py --rate 40 --mode track --verbose
"""

import argparse
import http.client
import json
import select
import socket
import sys
import threading
import time
import urllib.parse
from dataclasses import dataclass, field
from enum import Enum
from typing import Any

from brping import (
    COMMON_DEVICE_INFORMATION,
    COMMON_GENERAL_REQUEST,
    PING1D_CONTINUOUS_START,
    PING1D_CONTINUOUS_STOP,
    PING1D_GENERAL_INFO,
    PING1D_PROFILE,
    PING1D_SET_GAIN_SETTING,
    PING1D_SET_MODE_AUTO,
    PING1D_SET_PING_ENABLE,
    PING1D_SET_PING_INTERVAL,
    PING1D_SET_RANGE,
    PING1D_SET_SPEED_OF_SOUND,
    PING1D_SPEED_OF_SOUND,
    PingMessage,
    PingParser,
)

DEFAULT_HOST = "192.168.2.2"
DEFAULT_PORT = 9090
DEFAULT_RATE_HZ = 20.0
DEFAULT_STREAM_TIMEOUT_S = 1.0
DEFAULT_STATUS_INTERVAL_S = 1.0
DEFAULT_MAVLINK2REST_PORT = 6040
DEFAULT_HTTP_TIMEOUT_S = 0.5

MAV_SYSTEM_ID = 244  # Avoid 1 and 255
MAV_COMPONENT_ID = 25  # MAV_COMP_ID_USER1
DEFAULT_MIN_DISTANCE_CM = 20
DEFAULT_MAX_DISTANCE_CM = 12000

DEFAULT_WATER_SOS_MM_S = 1_500_000
AIR_SOS_MM_S = 343_000
CONFIG_APPLY_DELAY_S = 0.05
RECV_BUFFER_BYTES = 4096
WARNING_RATE_LIMIT_S = 2.0
RATE_WINDOW_S = 1.0

# Auto <-> Manual tracking controller tuning defaults
LOCK_CONFIDENCE_THRESHOLD = 95
LOCK_CONSECUTIVE_PINGS = 5
UNLOCK_CONFIDENCE_THRESHOLD = 50
UNLOCK_CONSECUTIVE_PINGS = 10
MIN_SCAN_LENGTH_MM = 1000
MAX_SCAN_LENGTH_MM = 50000
EXPAND_RATIO = 0.80
EXPAND_MARGIN = 1.50
SHRINK_RATIO = 0.45
SHRINK_MARGIN = 1.40
SHRINK_CONSECUTIVE_PINGS = 15
SHRINK_MIN_CHANGE = 0.15
GAIN_MIN = 0
GAIN_MAX = 6
GAIN_LOW_CONFIDENCE = 85
GAIN_SATURATION_THRESHOLD = 250
GAIN_SATURATION_FRACTION = 0.25
GAIN_WEAK_PEAK = 150
COMMAND_COOLDOWN_S = 0.20


class TrackingMode(Enum):
    """Tracking controller mode."""

    AUTO = "AUTO"
    MANUAL = "MANUAL"


def rate_hz_to_interval_ms(rate_hz: float) -> int:
    """Convert a target ping rate in Hz to Ping1D `ping_interval` in ms (0 = max speed)."""
    if rate_hz <= 0.0:
        return 0
    return max(1, min(65535, int(round(1000.0 / rate_hz))))


def build_general_request(request_id: int) -> bytes:
    """Build a Ping protocol `general_request` (ID 6) packet for `request_id`."""
    msg = PingMessage(COMMON_GENERAL_REQUEST)
    msg.requested_id = request_id
    msg.src_device_id = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def build_continuous_start(msg_id: int = PING1D_PROFILE) -> bytes:
    """Build a Ping1D `continuous_start` (ID 1400) packet for `msg_id`."""
    msg = PingMessage(PING1D_CONTINUOUS_START)
    msg.id = msg_id
    msg.src_device_id = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def build_continuous_stop(msg_id: int = PING1D_PROFILE) -> bytes:
    """Build a Ping1D `continuous_stop` (ID 1401) packet for `msg_id`."""
    msg = PingMessage(PING1D_CONTINUOUS_STOP)
    msg.id = msg_id
    msg.src_device_id = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def build_set_ping_interval(interval_ms: int) -> bytes:
    """Build a Ping1D `set_ping_interval` (ID 1004) packet in milliseconds."""
    msg = PingMessage(PING1D_SET_PING_INTERVAL)
    msg.ping_interval = interval_ms
    msg.src_device_id = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def build_set_ping_enable(enabled: bool = True) -> bytes:
    """Build a Ping1D `set_ping_enable` (ID 1006) packet."""
    msg = PingMessage(PING1D_SET_PING_ENABLE)
    msg.ping_enabled = 1 if enabled else 0
    msg.src_device_id = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def build_set_mode_auto(auto: bool = True) -> bytes:
    """Build a Ping1D `set_mode_auto` (ID 1003) packet."""
    msg = PingMessage(PING1D_SET_MODE_AUTO)
    msg.mode_auto = 1 if auto else 0
    msg.src_device_id = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def build_set_speed_of_sound(sos_mm_per_sec: int) -> bytes:
    """Build a Ping1D `set_speed_of_sound` (ID 1002) packet in mm/s."""
    msg = PingMessage(PING1D_SET_SPEED_OF_SOUND)
    msg.sos_mm_per_sec = sos_mm_per_sec
    msg.src_device_id = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def build_set_range(scan_start_mm: int, scan_length_mm: int) -> bytes:
    """Build a Ping1D `set_range` (ID 1001) packet in mm."""
    msg = PingMessage(PING1D_SET_RANGE)
    msg.scan_start = scan_start_mm
    msg.scan_length = scan_length_mm
    msg.src_device_id = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def build_set_gain_setting(gain_setting: int) -> bytes:
    """Build a Ping1D `set_gain_setting` (ID 1005) packet (index 0..6)."""
    msg = PingMessage(PING1D_SET_GAIN_SETTING)
    msg.gain_setting = gain_setting
    msg.src_device_id = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def build_distance_sensor_payload(
    time_boot_ms: int,
    distance_mm: int,
    confidence: int,
    device_id: int,
    sequence: int,
    system_id: int = MAV_SYSTEM_ID,
    component_id: int = MAV_COMPONENT_ID,
    min_distance_cm: int = DEFAULT_MIN_DISTANCE_CM,
    max_distance_cm: int = DEFAULT_MAX_DISTANCE_CM,
) -> dict[str, Any]:
    """Build a mavlink2rest DISTANCE_SENSOR JSON payload matching BlueOS ping1d_mavlink."""
    return {
        "header": {
            "system_id": system_id,
            "component_id": component_id,
            "sequence": sequence & 0xFF,
        },
        "message": {
            "type": "DISTANCE_SENSOR",
            "time_boot_ms": int(time_boot_ms),
            "min_distance": int(min_distance_cm),
            "max_distance": int(max_distance_cm),
            "current_distance": int(distance_mm // 10),
            "mavtype": {"type": "MAV_DISTANCE_SENSOR_ULTRASOUND"},
            "id": int(device_id),
            "orientation": {"type": "MAV_SENSOR_ROTATION_PITCH_270"},
            "covariance": 255,
            "horizontal_fov": 0.52,
            "vertical_fov": 0.52,
            "quaternion": [0, 0, 0, 0],
            "signal_quality": max(1, min(100, int(confidence))),
        },
    }


class Mavlink2RestSender:
    """Non-blocking background HTTP/1.1 keep-alive sender for mavlink2rest DISTANCE_SENSOR."""

    def __init__(
        self,
        url: str,
        timeout_s: float = DEFAULT_HTTP_TIMEOUT_S,
        system_id: int = MAV_SYSTEM_ID,
        component_id: int = MAV_COMPONENT_ID,
        min_distance_cm: int = DEFAULT_MIN_DISTANCE_CM,
        max_distance_cm: int = DEFAULT_MAX_DISTANCE_CM,
    ) -> None:
        parsed = urllib.parse.urlsplit(url)
        if parsed.scheme not in ("http", "https") or not parsed.hostname:
            raise ValueError(f"Invalid mavlink2rest URL: {url!r}")

        self.url = url
        self._scheme = parsed.scheme
        self._host = parsed.hostname
        self._port = parsed.port or (443 if self._scheme == "https" else 80)
        path = parsed.path or "/mavlink"
        self._path = f"{path}?{parsed.query}" if parsed.query else path

        self.timeout_s = timeout_s
        self.system_id = system_id
        self.component_id = component_id
        self.min_distance_cm = min_distance_cm
        self.max_distance_cm = max_distance_cm

        self._start_time = time.monotonic()
        self._cond = threading.Condition()
        self._pending: tuple[int, int, int] | None = None
        self._stop = False
        self._thread: threading.Thread | None = None
        self._conn: http.client.HTTPConnection | None = None
        self._sequence = 0

        self.sent_count = 0
        self.dropped_count = 0
        self.error_count = 0
        self.window_sent_count = 0
        self.post_rtt_sum_s = 0.0
        self.post_rtt_min_s: float | None = None
        self.post_rtt_max_s: float | None = None
        self.last_error: str | None = None
        self._last_warning_time = -WARNING_RATE_LIMIT_S

    def start(self) -> None:
        """Start the background sender thread."""
        if self._thread is not None:
            return
        self._stop = False
        self._start_time = time.monotonic()
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def stop(self, timeout_s: float = 1.0) -> None:
        """Stop the background sender thread and close the HTTP connection."""
        with self._cond:
            self._stop = True
            self._cond.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)
            self._thread = None
        self._close_conn()

    def submit(self, distance_mm: int, confidence: int, device_id: int) -> None:
        """Queue the latest measurement without blocking the Ping1D reader loop."""
        with self._cond:
            if self._pending is not None:
                self.dropped_count += 1
            self._pending = (distance_mm, confidence, device_id)
            self._cond.notify()

    def take_window_sent_count(self) -> int:
        """Return and reset the recent-window sent count for 1 Hz status lines."""
        with self._cond:
            count = self.window_sent_count
            self.window_sent_count = 0
            return count

    def reset_stats(self) -> None:
        """Reset all MAVLink forwarding counters and RTT metrics."""
        with self._cond:
            self.sent_count = 0
            self.dropped_count = 0
            self.error_count = 0
            self.window_sent_count = 0
            self.post_rtt_sum_s = 0.0
            self.post_rtt_min_s = None
            self.post_rtt_max_s = None
            self.last_error = None

    def get_stats_snapshot(self, elapsed_s: float) -> dict[str, Any]:
        """Return a thread-safe snapshot of MAVLink forwarding metrics."""
        with self._cond:
            sent_count = self.sent_count
            avg_rate_hz = sent_count / elapsed_s if elapsed_s > 0.0 else 0.0
            if sent_count > 0 and self.post_rtt_min_s is not None and self.post_rtt_max_s is not None:
                min_ms: float | None = self.post_rtt_min_s * 1000.0
                mean_ms: float | None = (self.post_rtt_sum_s / sent_count) * 1000.0
                max_ms: float | None = self.post_rtt_max_s * 1000.0
            else:
                min_ms = None
                mean_ms = None
                max_ms = None

            return {
                "url": self.url,
                "sent_count": sent_count,
                "avg_rate_hz": avg_rate_hz,
                "dropped_count": self.dropped_count,
                "error_count": self.error_count,
                "last_error": self.last_error,
                "post_rtt_min_ms": min_ms,
                "post_rtt_mean_ms": mean_ms,
                "post_rtt_max_ms": max_ms,
            }

    def _close_conn(self) -> None:
        if self._conn is not None:
            try:
                self._conn.close()
            except OSError:
                pass
            self._conn = None

    def _ensure_conn(self) -> http.client.HTTPConnection:
        if self._conn is None:
            cls = http.client.HTTPSConnection if self._scheme == "https" else http.client.HTTPConnection
            self._conn = cls(self._host, self._port, timeout=self.timeout_s)
        return self._conn

    def _post_once(self, body: bytes) -> None:
        conn = self._ensure_conn()
        headers = {
            "Content-Type": "application/json",
            "Connection": "keep-alive",
        }
        conn.request("POST", self._path, body=body, headers=headers)
        resp = conn.getresponse()
        resp.read()
        if resp.status < 200 or resp.status >= 300:
            raise RuntimeError(f"mavlink2rest HTTP {resp.status} {resp.reason}")

    def _send_measurement(self, distance_mm: int, confidence: int, device_id: int) -> None:
        time_boot_ms = int((time.monotonic() - self._start_time) * 1000.0)
        payload = build_distance_sensor_payload(
            time_boot_ms=time_boot_ms,
            distance_mm=distance_mm,
            confidence=confidence,
            device_id=device_id,
            sequence=self._sequence,
            system_id=self.system_id,
            component_id=self.component_id,
            min_distance_cm=self.min_distance_cm,
            max_distance_cm=self.max_distance_cm,
        )
        self._sequence = (self._sequence + 1) & 0xFF
        body = json.dumps(payload, separators=(",", ":")).encode("utf-8")

        t0 = time.monotonic()
        try:
            try:
                self._post_once(body)
            except (http.client.HTTPException, OSError):
                # Keep-alive socket may have been closed by peer; reconnect once
                self._close_conn()
                self._post_once(body)
        except Exception as exc:
            self._close_conn()
            now = time.monotonic()
            with self._cond:
                self.error_count += 1
                self.last_error = str(exc)
                if now - self._last_warning_time >= WARNING_RATE_LIMIT_S:
                    print(f"WARNING: mavlink2rest POST to {self.url} failed: {exc}", file=sys.stderr)
                    self._last_warning_time = now
            return

        rtt_s = time.monotonic() - t0
        with self._cond:
            self.sent_count += 1
            self.window_sent_count += 1
            self.post_rtt_sum_s += rtt_s
            self.post_rtt_min_s = rtt_s if self.post_rtt_min_s is None else min(self.post_rtt_min_s, rtt_s)
            self.post_rtt_max_s = rtt_s if self.post_rtt_max_s is None else max(self.post_rtt_max_s, rtt_s)
            self.last_error = None

    def _worker(self) -> None:
        while True:
            with self._cond:
                while self._pending is None and not self._stop:
                    self._cond.wait()
                if self._stop and self._pending is None:
                    break
                item = self._pending
                self._pending = None
                stopping = self._stop
            if item is not None:
                self._send_measurement(*item)
            if stopping:
                break
        self._close_conn()


class PingController:
    """Auto (acquire/recover) <-> Manual (fast-track gain & range) state machine."""

    def __init__(
        self,
        enabled: bool = True,
        lock_confidence: int = LOCK_CONFIDENCE_THRESHOLD,
        lock_pings: int = LOCK_CONSECUTIVE_PINGS,
        unlock_confidence: int = UNLOCK_CONFIDENCE_THRESHOLD,
        unlock_pings: int = UNLOCK_CONSECUTIVE_PINGS,
        min_scan_length_mm: int = MIN_SCAN_LENGTH_MM,
        max_scan_length_mm: int = MAX_SCAN_LENGTH_MM,
        command_cooldown_s: float = COMMAND_COOLDOWN_S,
    ) -> None:
        self.enabled = enabled
        self.lock_confidence = lock_confidence
        self.lock_pings = lock_pings
        self.unlock_confidence = unlock_confidence
        self.unlock_pings = unlock_pings
        self.min_scan_length_mm = min_scan_length_mm
        self.max_scan_length_mm = max_scan_length_mm
        self.command_cooldown_s = command_cooldown_s

        self.mode = TrackingMode.AUTO
        self.good_lock_streak = 0
        self.bad_lock_streak = 0
        self.shrink_streak = 0
        self.current_scan_start = 0
        self.current_scan_length = 0
        self.current_gain = 0
        self.last_command_time = -1e9

        self.transitions_to_manual = 0
        self.transitions_to_auto = 0
        self.range_updates = 0
        self.gain_updates = 0

    def reset_stats(self) -> None:
        """Reset transition and update counters without altering live tracking state."""
        self.transitions_to_manual = 0
        self.transitions_to_auto = 0
        self.range_updates = 0
        self.gain_updates = 0

    def reset_to_auto(self) -> None:
        """Return controller to AUTO acquisition mode and clear streak counters."""
        self.mode = TrackingMode.AUTO
        self.good_lock_streak = 0
        self.bad_lock_streak = 0
        self.shrink_streak = 0

    def update(
        self,
        distance_mm: int,
        confidence: int,
        scan_start_mm: int,
        scan_length_mm: int,
        gain_setting: int,
        profile_data: bytes | bytearray,
        now: float,
    ) -> list[tuple[str, bytes]]:
        """Evaluate the latest 1300 profile packet and return Ping1D commands to send."""
        if not self.enabled:
            return []

        if self.mode == TrackingMode.AUTO:
            if confidence >= self.lock_confidence and distance_mm > 0 and scan_length_mm > 0:
                self.good_lock_streak += 1
                if self.good_lock_streak >= self.lock_pings:
                    self.current_scan_start = scan_start_mm
                    self.current_scan_length = max(
                        self.min_scan_length_mm,
                        min(self.max_scan_length_mm, scan_length_mm),
                    )
                    self.current_gain = max(GAIN_MIN, min(GAIN_MAX, gain_setting))
                    self.mode = TrackingMode.MANUAL
                    self.transitions_to_manual += 1
                    self.good_lock_streak = 0
                    self.bad_lock_streak = 0
                    self.shrink_streak = 0
                    self.last_command_time = now
                    return [
                        ("mode_auto=0", build_set_mode_auto(False)),
                        (
                            f"range=[{self.current_scan_start}, {self.current_scan_length}]",
                            build_set_range(self.current_scan_start, self.current_scan_length),
                        ),
                        (f"gain={self.current_gain}", build_set_gain_setting(self.current_gain)),
                    ]
            else:
                self.good_lock_streak = 0
            return []

        # MANUAL mode: verify lock health first
        if confidence < self.unlock_confidence or distance_mm <= 0:
            self.bad_lock_streak += 1
            self.shrink_streak = 0
            if self.bad_lock_streak >= self.unlock_pings:
                self.mode = TrackingMode.AUTO
                self.transitions_to_auto += 1
                self.good_lock_streak = 0
                self.bad_lock_streak = 0
                self.last_command_time = now
                return [("mode_auto=1 (lock lost)", build_set_mode_auto(True))]
        else:
            self.bad_lock_streak = 0

        if (now - self.last_command_time) < self.command_cooldown_s:
            return []

        commands: list[tuple[str, bytes]] = []

        # 1. Scan length management on confident readings
        if confidence >= self.unlock_confidence and distance_mm > 0:
            rel_dist = max(0, distance_mm - self.current_scan_start)
            if rel_dist > EXPAND_RATIO * self.current_scan_length:
                new_len = max(
                    self.min_scan_length_mm,
                    min(self.max_scan_length_mm, int(rel_dist * EXPAND_MARGIN)),
                )
                if new_len > self.current_scan_length:
                    self.current_scan_length = new_len
                    self.shrink_streak = 0
                    self.range_updates += 1
                    commands.append(
                        (
                            f"range=[{self.current_scan_start}, {new_len}]",
                            build_set_range(self.current_scan_start, new_len),
                        )
                    )
            elif (
                rel_dist < SHRINK_RATIO * self.current_scan_length
                and self.current_scan_length > self.min_scan_length_mm
            ):
                self.shrink_streak += 1
                if self.shrink_streak >= SHRINK_CONSECUTIVE_PINGS:
                    target_len = max(
                        self.min_scan_length_mm,
                        min(self.max_scan_length_mm, int(rel_dist * SHRINK_MARGIN)),
                    )
                    if target_len <= self.current_scan_length * (1.0 - SHRINK_MIN_CHANGE):
                        self.current_scan_length = target_len
                        self.shrink_streak = 0
                        self.range_updates += 1
                        commands.append(
                            (
                                f"range=[{self.current_scan_start}, {target_len}]",
                                build_set_range(self.current_scan_start, target_len),
                            )
                        )
            else:
                self.shrink_streak = 0

        # 2. Gain management using profile_data when confidence dips
        if confidence < GAIN_LOW_CONFIDENCE and len(profile_data) > 0:
            start_bin = max(10, int(0.15 * len(profile_data)))
            tail = profile_data[start_bin:]
            if tail:
                peak = max(tail)
                sat_frac = sum(1 for v in tail if v >= GAIN_SATURATION_THRESHOLD) / len(tail)
                if sat_frac > GAIN_SATURATION_FRACTION and self.current_gain > GAIN_MIN:
                    self.current_gain -= 1
                    self.gain_updates += 1
                    commands.append((f"gain={self.current_gain}", build_set_gain_setting(self.current_gain)))
                elif peak < GAIN_WEAK_PEAK and self.current_gain < GAIN_MAX:
                    self.current_gain += 1
                    self.gain_updates += 1
                    commands.append((f"gain={self.current_gain}", build_set_gain_setting(self.current_gain)))

        if commands:
            self.last_command_time = now
        return commands


@dataclass
class LatestMeasurement:
    """Most recent distance/scan parameters observed from 1300 profile packets."""

    message_id: int = 0
    distance_mm: int = 0
    confidence: int = 0
    transmit_duration_us: int = 0
    ping_number: int = 0
    scan_start_mm: int = 0
    scan_length_mm: int = 0
    gain_setting: int = 0


@dataclass
class PingStats:
    """Tracks packet counts, unique acoustic pings, and windowed status metrics."""

    start_time: float | None = None
    msg_counts: dict[int, tuple[str, int]] = field(default_factory=dict)
    profile_count: int = 0
    unique_ping_count: int = 0
    last_ping_number: int | None = None
    latest: LatestMeasurement | None = None

    # Windowed counters reset each status print
    window_start_time: float | None = None
    window_packet_count: int = 0
    window_unique_ping_count: int = 0
    recent_pkt_hz: float = 0.0
    recent_ping_hz: float = 0.0
    recent_mav_hz: float | None = None

    def record_message(self, msg: Any, now: float) -> bool:
        """Record an incoming PingMessage.

        Returns True if this message carried a new `ping_number` (fresh acoustic ping).
        """
        if self.start_time is None:
            self.start_time = now
        if self.window_start_time is None:
            self.window_start_time = now

        msg_id = int(msg.message_id)
        msg_name = str(getattr(msg, "name", f"msg_{msg_id}"))
        prev_name, prev_count = self.msg_counts.get(msg_id, (msg_name, 0))
        self.msg_counts[msg_id] = (prev_name, prev_count + 1)
        self.window_packet_count += 1

        if msg_id == PING1D_PROFILE:
            self.profile_count += 1

        is_new_ping = False
        if msg_id == PING1D_PROFILE and hasattr(msg, "ping_number"):
            ping_number = int(msg.ping_number)
            if self.last_ping_number is None or ping_number != self.last_ping_number:
                is_new_ping = True
                self.unique_ping_count += 1
                self.window_unique_ping_count += 1
                self.last_ping_number = ping_number

            self.latest = LatestMeasurement(
                message_id=msg_id,
                distance_mm=int(getattr(msg, "distance", 0)),
                confidence=int(getattr(msg, "confidence", 0)),
                transmit_duration_us=int(getattr(msg, "transmit_duration", 0)),
                ping_number=ping_number,
                scan_start_mm=int(getattr(msg, "scan_start", 0)),
                scan_length_mm=int(getattr(msg, "scan_length", 0)),
                gain_setting=int(getattr(msg, "gain_setting", 0)),
            )

        return is_new_ping

    def update_rates(
        self,
        now: float,
        mav_sender: Mavlink2RestSender | None = None,
    ) -> tuple[float, float, float | None]:
        """Compute windowed packet, acoustic ping, and MAVLink rates and reset the window."""
        window_elapsed = now - self.window_start_time if self.window_start_time is not None else 0.0
        pkt_hz = self.window_packet_count / window_elapsed if window_elapsed > 0.0 else 0.0
        ping_hz = self.window_unique_ping_count / window_elapsed if window_elapsed > 0.0 else 0.0

        self.window_start_time = now
        self.window_packet_count = 0
        self.window_unique_ping_count = 0

        mav_hz: float | None = None
        if mav_sender is not None:
            mav_hz = mav_sender.take_window_sent_count() / window_elapsed if window_elapsed > 0.0 else 0.0

        self.recent_pkt_hz = pkt_hz
        self.recent_ping_hz = ping_hz
        self.recent_mav_hz = mav_hz
        return pkt_hz, ping_hz, mav_hz

    def reset(self, now: float | None = None) -> None:
        """Reset all accumulated message and ping counters."""
        self.start_time = None
        self.msg_counts.clear()
        self.profile_count = 0
        self.unique_ping_count = 0
        self.last_ping_number = None
        self.latest = None
        self.window_start_time = now
        self.window_packet_count = 0
        self.window_unique_ping_count = 0
        self.recent_pkt_hz = 0.0
        self.recent_ping_hz = 0.0
        self.recent_mav_hz = 0.0 if self.recent_mav_hz is not None else None

    def format_status_line(
        self,
        now: float,
        mode: TrackingMode,
        mav_sender: Mavlink2RestSender | None = None,
    ) -> str:
        """Format a compact 1 Hz status line and reset the status window."""
        pkt_hz, ping_hz, mav_hz = self.update_rates(now, mav_sender)

        mav_part = f" | mav={mav_hz:5.1f} Hz" if mav_hz is not None else ""

        if self.latest is None:
            return f"[{mode.value}] pkts={pkt_hz:5.1f} Hz | pings={ping_hz:5.1f} Hz{mav_part} | awaiting profile data"

        m = self.latest
        return (
            f"[{mode.value}] pkts={pkt_hz:5.1f} Hz | pings={ping_hz:5.1f} Hz{mav_part} | "
            f"dist={m.distance_mm:5d} mm conf={m.confidence:3d}% | "
            f"ping#={m.ping_number} gain={m.gain_setting} "
            f"scan=[{m.scan_start_mm}, {m.scan_start_mm + m.scan_length_mm}] mm "
            f"tx={m.transmit_duration_us} us"
        )

    def format_stats_report(
        self,
        elapsed: float,
        controller: PingController | None = None,
        mav_sender: Mavlink2RestSender | None = None,
    ) -> str:
        """Format the Ping message count, rate, controller, and MAVLink summary table."""
        lines = [
            "--- Ping Message Statistics ---",
            f"{'ID':<6} | {'Message Name':<26} | {'Count':>7} | {'Rate (Hz)':>9}",
            "-" * 57,
        ]

        for msg_id, (msg_name, count) in sorted(self.msg_counts.items()):
            rate = count / elapsed if elapsed > 0.0 else 0.0
            lines.append(f"{msg_id:<6} | {msg_name:<26} | {count:>7} | {rate:>9.2f}")

        total_messages = sum(count for _, count in self.msg_counts.values())
        total_rate = total_messages / elapsed if elapsed > 0.0 else 0.0
        unique_rate = self.unique_ping_count / elapsed if elapsed > 0.0 else 0.0

        lines.append("")
        lines.append(f"Elapsed time: {elapsed:.2f} s")
        lines.append(f"Total messages: {total_messages} ({total_rate:.2f} Hz)")
        lines.append(f"Unique acoustic pings (ping_number): {self.unique_ping_count} ({unique_rate:.2f} Hz)")

        if controller is not None:
            lines.append(
                f"Controller (final={controller.mode.value}): "
                f"auto->manual={controller.transitions_to_manual}, "
                f"manual->auto={controller.transitions_to_auto}, "
                f"range_updates={controller.range_updates}, "
                f"gain_updates={controller.gain_updates}"
            )

        if mav_sender is not None:
            mav_rate = mav_sender.sent_count / elapsed if elapsed > 0.0 else 0.0
            lines.append(
                f"DISTANCE_SENSOR ({mav_sender.url}): "
                f"sent={mav_sender.sent_count} ({mav_rate:.2f} Hz), "
                f"dropped={mav_sender.dropped_count}, "
                f"errors={mav_sender.error_count}"
            )
            if (
                mav_sender.sent_count > 0
                and mav_sender.post_rtt_min_s is not None
                and mav_sender.post_rtt_max_s is not None
            ):
                mean_ms = (mav_sender.post_rtt_sum_s / mav_sender.sent_count) * 1000.0
                lines.append(
                    f"mavlink2rest POST RTT (n={mav_sender.sent_count}): "
                    f"min={mav_sender.post_rtt_min_s * 1000.0:.2f} ms, "
                    f"mean={mean_ms:.2f} ms, "
                    f"max={mav_sender.post_rtt_max_s * 1000.0:.2f} ms"
                )

        return "\n".join(lines)


class FastPingDriver:
    """Streams Ping1D `1300 profile` via BlueOS Bridges and forwards DISTANCE_SENSOR."""

    def __init__(
        self,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        rate_hz: float = DEFAULT_RATE_HZ,
        stream_timeout_s: float = DEFAULT_STREAM_TIMEOUT_S,
        reset: bool = False,
        air: bool = False,
        auto_only: bool = False,
        mavlink2rest_url: str | None = None,
        send_mavlink: bool = True,
        status_interval_s: float = DEFAULT_STATUS_INTERVAL_S,
        verbose: bool = False,
    ) -> None:
        self.host = host
        self.port = port
        self.rate_hz = max(0.0, rate_hz)
        self.ping_interval_ms = rate_hz_to_interval_ms(self.rate_hz)
        self.stream_timeout_s = max(0.1, stream_timeout_s)
        self.reset = reset
        self.air = air
        self.auto_only = auto_only
        self.send_mavlink = send_mavlink
        self.mavlink2rest_url = (
            mavlink2rest_url if mavlink2rest_url is not None else f"http://{host}:{DEFAULT_MAVLINK2REST_PORT}/mavlink"
        )
        self.status_interval_s = max(0.0, status_interval_s)
        self.verbose = verbose

        self.stats = PingStats()
        self.parser = PingParser()
        self.controller = PingController(enabled=not auto_only)
        self.mav_sender = Mavlink2RestSender(self.mavlink2rest_url) if send_mavlink else None

        self.sock: socket.socket | None = None
        self._lock = threading.RLock()
        self.device_info_logged = False
        self.general_info_logged = False
        self.sos_logged = False
        self.device_info: dict[str, Any] | None = None
        self.general_info: dict[str, Any] | None = None
        self.speed_of_sound_mm_s: int | None = None
        self.session_start_time = 0.0
        self.last_profile_time: float | None = None
        self.last_stream_kick_time = 0.0
        self.last_status_time = 0.0
        self.last_rate_update_time = 0.0
        self.last_warning_time = -WARNING_RATE_LIMIT_S
        self.accumulated_elapsed_s = 0.0
        self.active_since: float | None = None

        # Pre-built command frames
        self._device_info_req = build_general_request(COMMON_DEVICE_INFORMATION)
        self._general_info_req = build_general_request(PING1D_GENERAL_INFO)
        self._sos_req = build_general_request(PING1D_SPEED_OF_SOUND)
        self._interval_cmd = build_set_ping_interval(self.ping_interval_ms)
        self._stream_start_cmd = build_continuous_start(PING1D_PROFILE)
        self._stream_stop_cmd = build_continuous_stop(PING1D_PROFILE)

    def _warn_rate_limited(self, message: str, now: float) -> None:
        if now - self.last_warning_time >= WARNING_RATE_LIMIT_S:
            print(f"WARNING: {message}", file=sys.stderr)
            self.last_warning_time = now

    def _send_bytes(self, payload: bytes, now: float) -> bool:
        sock = self.sock
        if sock is None:
            return False
        try:
            sock.sendall(payload)
            return True
        except (ConnectionRefusedError, BlockingIOError, OSError) as exc:
            self._warn_rate_limited(f"UDP send to {self.host}:{self.port} failed: {exc}", now)
            return False

    def handle_message(self, msg: Any, now: float) -> None:
        """Process a single decoded PingMessage."""
        with self._lock:
            msg_id = int(msg.message_id)
            self.stats.record_message(msg, now)

            if msg_id == COMMON_DEVICE_INFORMATION:
                self.device_info = {
                    "device_type": int(msg.device_type),
                    "device_revision": int(msg.device_revision),
                    "firmware_version": (
                        f"{msg.firmware_version_major}.{msg.firmware_version_minor}.{msg.firmware_version_patch}"
                    ),
                }
                if not self.device_info_logged:
                    self.device_info_logged = True
                    print(
                        "Connected Ping device: "
                        f"type={msg.device_type} rev={msg.device_revision} "
                        f"fw={self.device_info['firmware_version']}"
                    )
            elif msg_id == PING1D_GENERAL_INFO:
                self.general_info = {
                    "mode_auto": int(msg.mode_auto),
                    "ping_interval_ms": int(msg.ping_interval),
                    "gain_setting": int(msg.gain_setting),
                    "voltage_5_mv": int(msg.voltage_5),
                }
                if not self.general_info_logged:
                    self.general_info_logged = True
                    print(
                        "Ping settings: "
                        f"mode_auto={msg.mode_auto}, "
                        f"ping_interval={msg.ping_interval} ms, "
                        f"gain={msg.gain_setting}, "
                        f"voltage_5={msg.voltage_5} mV"
                    )
            elif msg_id == PING1D_SPEED_OF_SOUND:
                self.speed_of_sound_mm_s = int(msg.sos_mm_per_sec)
                if not self.sos_logged:
                    self.sos_logged = True
                    print(f"Ping speed of sound: {msg.sos_mm_per_sec / 1000.0:.1f} m/s ({msg.sos_mm_per_sec} mm/s)")
            elif msg_id == PING1D_PROFILE:
                self.last_profile_time = now
                distance_mm = int(getattr(msg, "distance", 0))
                confidence = int(getattr(msg, "confidence", 0))
                device_id = int(getattr(msg, "src_device_id", 1))

                if self.mav_sender is not None:
                    self.mav_sender.submit(distance_mm, confidence, device_id)

                prev_mode = self.controller.mode
                cmds = self.controller.update(
                    distance_mm=distance_mm,
                    confidence=confidence,
                    scan_start_mm=int(getattr(msg, "scan_start", 0)),
                    scan_length_mm=int(getattr(msg, "scan_length", 0)),
                    gain_setting=int(getattr(msg, "gain_setting", 0)),
                    profile_data=getattr(msg, "profile_data", b""),
                    now=now,
                )
                if cmds:
                    for _, frame in cmds:
                        self._send_bytes(frame, now)
                    summary = ", ".join(desc for desc, _ in cmds)
                    if self.controller.mode != prev_mode:
                        print(f"[CTRL -> {self.controller.mode.value}] {summary}")
                    elif self.verbose:
                        print(f"[CTRL {self.controller.mode.value}] {summary}")

            if self.verbose:
                msg_name = getattr(msg, "name", f"msg_{msg_id}")
                if msg_id == PING1D_PROFILE:
                    print(
                        f"[rx {msg_id} {msg_name}] "
                        f"dist={getattr(msg, 'distance', 0)} mm "
                        f"conf={getattr(msg, 'confidence', 0)}% "
                        f"ping#={getattr(msg, 'ping_number', 0)} "
                        f"gain={getattr(msg, 'gain_setting', 0)} "
                        f"scan=[{getattr(msg, 'scan_start', 0)}, "
                        f"{getattr(msg, 'scan_start', 0) + getattr(msg, 'scan_length', 0)}]"
                    )
                else:
                    print(f"[rx {msg_id} {msg_name}]")

    def feed_bytes(self, data: bytes, now: float) -> int:
        """Feed raw serial/UDP bytes into the persistent PingParser and dispatch complete frames."""
        decoded_count = 0
        for byte in data:
            try:
                if self.parser.parse_byte(byte) == PingParser.NEW_MESSAGE:
                    decoded_count += 1
                    self.handle_message(self.parser.rx_msg, now)
            except Exception as exc:
                self.parser.state = PingParser.WAIT_START
                self._warn_rate_limited(f"PingParser error: {exc}", now)
        return decoded_count

    def drain_socket(self, now: float) -> int:
        """Drain all pending UDP datagrams from the non-blocking socket."""
        if self.sock is None:
            return 0
        decoded_total = 0
        while True:
            try:
                data = self.sock.recv(RECV_BUFFER_BYTES)
            except BlockingIOError:
                break
            except (ConnectionRefusedError, OSError) as exc:
                self._warn_rate_limited(f"UDP recv from {self.host}:{self.port} failed: {exc}", now)
                break
            if not data:
                break
            decoded_total += self.feed_bytes(data, now)
        return decoded_total

    def next_select_timeout(self, now: float) -> float:
        """Compute bounded select timeout until the next watchdog or status deadline."""
        with self._lock:
            last_activity = self.last_profile_time if self.last_profile_time is not None else self.session_start_time
            next_watchdog = max(last_activity, self.last_stream_kick_time) + self.stream_timeout_s
            deadlines = [max(0.0, next_watchdog - now)]

            if self.status_interval_s > 0.0:
                deadlines.append(max(0.0, (self.last_status_time + self.status_interval_s) - now))
            else:
                deadlines.append(max(0.0, (self.last_rate_update_time + RATE_WINDOW_S) - now))

            return min(deadlines)

    def get_elapsed_s(self, now: float | None = None) -> float:
        """Return total active runtime in seconds across start/stop cycles."""
        with self._lock:
            if now is None:
                now = time.monotonic()
            active = max(0.0, now - self.active_since) if self.active_since is not None else 0.0
            return self.accumulated_elapsed_s + active

    def _send_init_commands(self, now: float, *, delay: bool, request_info: bool) -> None:
        """Send Ping1D startup configuration and start the continuous 1300 stream."""
        self._send_bytes(build_set_ping_enable(True), now)
        self._send_bytes(build_set_mode_auto(True), now)
        if self.air:
            self._send_bytes(build_set_speed_of_sound(AIR_SOS_MM_S), now)
        elif self.reset:
            self._send_bytes(build_set_speed_of_sound(DEFAULT_WATER_SOS_MM_S), now)
        self._send_bytes(self._interval_cmd, now)

        if delay:
            time.sleep(CONFIG_APPLY_DELAY_S)

        if request_info:
            self._send_bytes(self._device_info_req, now)
            self._send_bytes(self._general_info_req, now)
            self._send_bytes(self._sos_req, now)
        self._send_bytes(self._stream_start_cmd, now)
        with self._lock:
            self.last_stream_kick_time = now

    def start_session(self, now: float | None = None) -> None:
        """Open UDP socket, start mavlink2rest sender, configure Ping1D, and start 1300 stream."""
        if now is None:
            now = time.monotonic()

        if self.mav_sender is not None:
            self.mav_sender.start()

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setblocking(False)
        sock.connect((self.host, self.port))

        with self._lock:
            self.sock = sock
            self.session_start_time = now
            self.last_profile_time = None
            self.last_status_time = now
            self.last_rate_update_time = now
            self.stats.window_start_time = now
            self.active_since = now

        if self.air:
            print(f"Setting speed of sound to 343 m/s ({AIR_SOS_MM_S} mm/s) for in-air testing...")
        elif self.reset:
            print(f"Resetting speed of sound to 1500 m/s ({DEFAULT_WATER_SOS_MM_S} mm/s)...")

        self._send_init_commands(now, delay=True, request_info=True)

    def step(self, timeout_s: float | None = None) -> None:
        """Run one select/recv/watchdog/status iteration."""
        with self._lock:
            sock = self.sock
            if sock is None:
                raise RuntimeError("Socket is not open; call start_session() first.")
            now = time.monotonic()
            wait_s = self.next_select_timeout(now) if timeout_s is None else timeout_s

        try:
            readable, _, _ = select.select([sock], [], [], wait_s)
        except (ValueError, OSError):
            return
        now = time.monotonic()

        with self._lock:
            if self.sock is not sock:
                return

            if readable:
                self.drain_socket(now)

            # Re-kick init + continuous_start(1300) if stream stalls or Bridges restarted
            last_activity = self.last_profile_time if self.last_profile_time is not None else self.session_start_time
            if (now - last_activity) >= self.stream_timeout_s and (
                now - self.last_stream_kick_time
            ) >= self.stream_timeout_s:
                self._warn_rate_limited("1300 stream stalled; re-sending continuous_start(1300)", now)
                self.controller.reset_to_auto()
                need_info = self.device_info is None or self.general_info is None or self.speed_of_sound_mm_s is None
                self._send_init_commands(now, delay=False, request_info=need_info)

            if self.status_interval_s > 0.0:
                if (now - self.last_status_time) >= self.status_interval_s:
                    print(self.stats.format_status_line(now, self.controller.mode, self.mav_sender))
                    self.last_status_time = now
                    self.last_rate_update_time = now
            elif (now - self.last_rate_update_time) >= RATE_WINDOW_S:
                self.stats.update_rates(now, self.mav_sender)
                self.last_rate_update_time = now

    def close(self) -> None:
        """Stop 1300 continuous streaming, close UDP socket, and stop mavlink2rest sender."""
        now = time.monotonic()
        with self._lock:
            sock = self.sock
            if sock is not None:
                self._send_bytes(self._stream_stop_cmd, now)
                sock.close()
                self.sock = None
            if self.active_since is not None:
                self.accumulated_elapsed_s += max(0.0, now - self.active_since)
                self.active_since = None
        if self.mav_sender is not None:
            self.mav_sender.stop()

    def reset_stats(self, now: float | None = None) -> None:
        """Reset PingStats, controller counters, and MAVLink forwarding metrics."""
        with self._lock:
            if now is None:
                now = time.monotonic()
            running = self.sock is not None
            self.stats.reset(now if running else None)
            self.controller.reset_stats()
            if self.mav_sender is not None:
                self.mav_sender.reset_stats()
            self.accumulated_elapsed_s = 0.0
            self.active_since = now if running else None
            self.last_rate_update_time = now

    def get_status_snapshot(self, now: float | None = None) -> dict[str, Any]:
        """Return a thread-safe JSON-serializable snapshot of driver status and PingStats."""
        with self._lock:
            if now is None:
                now = time.monotonic()
            running = self.sock is not None
            elapsed_s = self.get_elapsed_s(now)
            last_activity = self.last_profile_time if self.last_profile_time is not None else self.session_start_time
            waiting_for_data = running and self.last_profile_time is None
            stalled = running and (now - last_activity) >= self.stream_timeout_s

            if not running or stalled:
                packet_hz = 0.0
                ping_hz = 0.0
                mavlink_hz: float | None = 0.0 if self.send_mavlink else None
            else:
                packet_hz = self.stats.recent_pkt_hz
                ping_hz = self.stats.recent_ping_hz
                mavlink_hz = self.stats.recent_mav_hz

            latest_data: dict[str, Any] | None = None
            if self.stats.latest is not None:
                m = self.stats.latest
                latest_data = {
                    "distance_mm": m.distance_mm,
                    "confidence": m.confidence,
                    "transmit_duration_us": m.transmit_duration_us,
                    "ping_number": m.ping_number,
                    "scan_start_mm": m.scan_start_mm,
                    "scan_length_mm": m.scan_length_mm,
                    "gain_setting": m.gain_setting,
                }

            messages = [
                {
                    "id": msg_id,
                    "name": msg_name,
                    "count": count,
                    "rate_hz": count / elapsed_s if elapsed_s > 0.0 else 0.0,
                }
                for msg_id, (msg_name, count) in sorted(self.stats.msg_counts.items())
            ]
            total_messages = sum(item["count"] for item in messages)

            return {
                "running": running,
                "waiting_for_data": waiting_for_data,
                "stalled": stalled,
                "elapsed_s": elapsed_s,
                "mode": self.controller.mode.value,
                "config": {
                    "host": self.host,
                    "port": self.port,
                    "rate_hz": self.rate_hz,
                    "ping_interval_ms": self.ping_interval_ms,
                    "configured_mode": "auto" if self.auto_only else "track",
                    "air": self.air,
                    "reset": self.reset,
                    "send_mavlink": self.send_mavlink,
                    "mavlink2rest_url": self.mavlink2rest_url,
                },
                "rates": {
                    "packet_hz": packet_hz,
                    "ping_hz": ping_hz,
                    "mavlink_hz": mavlink_hz,
                },
                "latest": latest_data,
                "stats": {
                    "total_messages": total_messages,
                    "total_rate_hz": total_messages / elapsed_s if elapsed_s > 0.0 else 0.0,
                    "profile_count": self.stats.profile_count,
                    "unique_ping_count": self.stats.unique_ping_count,
                    "unique_ping_rate_hz": self.stats.unique_ping_count / elapsed_s if elapsed_s > 0.0 else 0.0,
                    "messages": messages,
                },
                "controller": {
                    "enabled": self.controller.enabled,
                    "mode": self.controller.mode.value,
                    "transitions_to_manual": self.controller.transitions_to_manual,
                    "transitions_to_auto": self.controller.transitions_to_auto,
                    "range_updates": self.controller.range_updates,
                    "gain_updates": self.controller.gain_updates,
                },
                "mavlink": self.mav_sender.get_stats_snapshot(elapsed_s) if self.mav_sender is not None else None,
                "device": {
                    "info": dict(self.device_info) if self.device_info is not None else None,
                    "general_info": dict(self.general_info) if self.general_info is not None else None,
                    "speed_of_sound_mm_s": self.speed_of_sound_mm_s,
                },
            }

    def run(self) -> None:
        """Connect to BlueOS Bridges and stream until interrupted with Ctrl+C."""
        rate_desc = f"{self.rate_hz:g} Hz ({self.ping_interval_ms} ms)" if self.rate_hz > 0 else "max (0 ms)"
        mav_desc = self.mavlink2rest_url if self.send_mavlink else "disabled"
        print(
            f"Connecting to BlueOS Bridges at {self.host}:{self.port} | "
            f"rate={rate_desc} | mode={'auto' if self.auto_only else 'track'} | "
            f"mavlink2rest={mav_desc} (Ctrl+C to stop)..."
        )
        run_start = time.monotonic()
        self.start_session(run_start)

        try:
            while True:
                self.step()
        except KeyboardInterrupt:
            end_time = time.monotonic()
            elapsed = end_time - self.stats.start_time if self.stats.start_time is not None else end_time - run_start
            print(
                "\n\n"
                + self.stats.format_stats_report(
                    elapsed,
                    controller=self.controller,
                    mav_sender=self.mav_sender,
                )
            )
        finally:
            self.close()


def build_parser() -> argparse.ArgumentParser:
    """Build the CLI argument parser for fast_ping."""
    parser = argparse.ArgumentParser(
        description="Stream Ping1D `1300 profile` via BlueOS Bridges and forward DISTANCE_SENSOR to mavlink2rest."
    )
    parser.add_argument(
        "--host",
        default=DEFAULT_HOST,
        help=f"BlueOS host IP or hostname (default: {DEFAULT_HOST})",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=DEFAULT_PORT,
        help=f"BlueOS Bridges UDP port (default: {DEFAULT_PORT})",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=DEFAULT_RATE_HZ,
        help=f"Target ping rate in Hz; 0 requests max hardware rate (default: {DEFAULT_RATE_HZ})",
    )
    parser.add_argument(
        "--mode",
        choices=["track", "auto"],
        default="track",
        help="Controller mode: 'track' (Auto->Manual->Auto) or 'auto' (stay in Auto) (default: track)",
    )
    parser.add_argument(
        "--mavlink2rest-url",
        default=None,
        help=f"mavlink2rest POST endpoint URL (default: http://<host>:{DEFAULT_MAVLINK2REST_PORT}/mavlink)",
    )
    parser.add_argument(
        "--no-mavlink",
        action="store_true",
        help="Disable sending DISTANCE_SENSOR messages to mavlink2rest",
    )
    parser.add_argument(
        "--reset",
        action="store_true",
        help="Reset speed of sound to 1500 m/s on startup (unless --air is also passed)",
    )
    parser.add_argument(
        "--air",
        action="store_true",
        help="Set speed of sound to 343 m/s (343000 mm/s) for in-air testing",
    )
    parser.add_argument(
        "--stream-timeout",
        type=float,
        default=DEFAULT_STREAM_TIMEOUT_S,
        help=f"Seconds without 1300 packets before re-sending continuous_start (default: {DEFAULT_STREAM_TIMEOUT_S})",
    )
    parser.add_argument(
        "--status-interval",
        type=float,
        default=DEFAULT_STATUS_INTERVAL_S,
        help=f"Seconds between periodic status lines; 0 disables (default: {DEFAULT_STATUS_INTERVAL_S})",
    )
    parser.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="Print every decoded Ping message and controller command",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for fast_ping."""
    parser = build_parser()
    args = parser.parse_args(argv)

    driver = FastPingDriver(
        host=args.host,
        port=args.port,
        rate_hz=args.rate,
        stream_timeout_s=args.stream_timeout,
        reset=args.reset,
        air=args.air,
        auto_only=(args.mode == "auto"),
        mavlink2rest_url=args.mavlink2rest_url,
        send_mavlink=not args.no_mavlink,
        status_interval_s=args.status_interval,
        verbose=args.verbose,
    )
    driver.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())
