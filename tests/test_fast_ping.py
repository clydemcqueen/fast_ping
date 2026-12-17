"""Unit and loopback UDP/HTTP tests for fast_ping (Path B)."""

import json
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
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
    PingMessage,
    PingParser,
)

from fast_ping import (
    AIR_SOS_MM_S,
    DEFAULT_WATER_SOS_MM_S,
    MAV_COMPONENT_ID,
    MAV_SYSTEM_ID,
    SHRINK_CONSECUTIVE_PINGS,
    FastPingDriver,
    PingController,
    PingStats,
    TrackingMode,
    build_continuous_start,
    build_continuous_stop,
    build_distance_sensor_payload,
    build_general_request,
    build_set_gain_setting,
    build_set_mode_auto,
    build_set_ping_enable,
    build_set_ping_interval,
    build_set_range,
    build_set_speed_of_sound,
    rate_hz_to_interval_ms,
)


def parse_single_message(raw: bytes) -> Any:
    """Decode a single Ping frame from bytes using PingParser."""
    parser = PingParser()
    decoded = None
    for byte in raw:
        if parser.parse_byte(byte) == PingParser.NEW_MESSAGE:
            decoded = parser.rx_msg
    assert decoded is not None
    return decoded


def make_device_info_frame() -> bytes:
    """Build a Ping device_information (ID 4) response frame."""
    msg = PingMessage(COMMON_DEVICE_INFORMATION)
    msg.device_type = 1
    msg.device_revision = 1
    msg.firmware_version_major = 3
    msg.firmware_version_minor = 28
    msg.firmware_version_patch = 0
    msg.reserved = 0
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def make_profile_frame(
    ping_number: int,
    distance_mm: int = 700,
    confidence: int = 100,
    scan_start: int = 0,
    scan_length: int = 1040,
    gain_setting: int = 5,
    profile_data: bytes | bytearray | None = None,
) -> bytes:
    """Build a Ping1D profile (ID 1300) frame."""
    msg = PingMessage(PING1D_PROFILE)
    msg.src_device_id = 1
    msg.distance = distance_mm
    msg.confidence = confidence
    msg.transmit_duration = 121
    msg.ping_number = ping_number
    msg.scan_start = scan_start
    msg.scan_length = scan_length
    msg.gain_setting = gain_setting
    msg.profile_data = bytearray(profile_data if profile_data is not None else [10, 20, 200, 40] * 10)
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def test_rate_conversion_and_packet_builders() -> None:
    assert rate_hz_to_interval_ms(20.0) == 50
    assert rate_hz_to_interval_ms(50.0) == 20
    assert rate_hz_to_interval_ms(0.0) == 0

    req = parse_single_message(build_general_request(PING1D_GENERAL_INFO))
    assert req.message_id == COMMON_GENERAL_REQUEST
    assert req.requested_id == PING1D_GENERAL_INFO

    start_msg = parse_single_message(build_continuous_start(PING1D_PROFILE))
    assert start_msg.message_id == PING1D_CONTINUOUS_START
    assert start_msg.id == PING1D_PROFILE

    stop_msg = parse_single_message(build_continuous_stop(PING1D_PROFILE))
    assert stop_msg.message_id == PING1D_CONTINUOUS_STOP
    assert stop_msg.id == PING1D_PROFILE

    enable_msg = parse_single_message(build_set_ping_enable(True))
    assert enable_msg.message_id == PING1D_SET_PING_ENABLE
    assert enable_msg.ping_enabled == 1

    auto_msg = parse_single_message(build_set_mode_auto(False))
    assert auto_msg.message_id == PING1D_SET_MODE_AUTO
    assert auto_msg.mode_auto == 0

    interval_msg = parse_single_message(build_set_ping_interval(50))
    assert interval_msg.message_id == PING1D_SET_PING_INTERVAL
    assert interval_msg.ping_interval == 50

    range_msg = parse_single_message(build_set_range(0, 2000))
    assert range_msg.message_id == PING1D_SET_RANGE
    assert range_msg.scan_start == 0
    assert range_msg.scan_length == 2000

    gain_msg = parse_single_message(build_set_gain_setting(4))
    assert gain_msg.message_id == PING1D_SET_GAIN_SETTING
    assert gain_msg.gain_setting == 4

    sos_msg = parse_single_message(build_set_speed_of_sound(AIR_SOS_MM_S))
    assert sos_msg.message_id == PING1D_SET_SPEED_OF_SOUND
    assert sos_msg.sos_mm_per_sec == AIR_SOS_MM_S

    water_msg = parse_single_message(build_set_speed_of_sound(DEFAULT_WATER_SOS_MM_S))
    assert water_msg.message_id == PING1D_SET_SPEED_OF_SOUND
    assert water_msg.sos_mm_per_sec == DEFAULT_WATER_SOS_MM_S


def test_build_distance_sensor_payload() -> None:
    payload = build_distance_sensor_payload(
        time_boot_ms=1234,
        distance_mm=697,
        confidence=0,
        device_id=1,
        sequence=257,
    )
    assert payload["header"] == {"system_id": MAV_SYSTEM_ID, "component_id": MAV_COMPONENT_ID, "sequence": 1}
    msg = payload["message"]
    assert msg["type"] == "DISTANCE_SENSOR"
    assert msg["time_boot_ms"] == 1234
    assert msg["current_distance"] == 69
    assert msg["mavtype"] == {"type": "MAV_DISTANCE_SENSOR_ULTRASOUND"}
    assert msg["orientation"] == {"type": "MAV_SENSOR_ROTATION_PITCH_270"}
    assert msg["signal_quality"] == 1


def test_stats_unique_ping_number_and_report() -> None:
    stats = PingStats()
    p1 = parse_single_message(make_profile_frame(ping_number=10, distance_mm=710))
    p1_dup = parse_single_message(make_profile_frame(ping_number=10, distance_mm=710))
    p2 = parse_single_message(make_profile_frame(ping_number=11, distance_mm=720))

    assert stats.record_message(p1, now=1.0) is True
    assert stats.record_message(p1_dup, now=1.02) is False
    assert stats.record_message(p2, now=1.05) is True

    assert stats.profile_count == 3
    assert stats.unique_ping_count == 2
    assert stats.latest is not None
    assert stats.latest.distance_mm == 720
    assert stats.latest.ping_number == 11

    report = stats.format_stats_report(elapsed=2.0)
    assert "1300" in report
    assert "profile" in report
    assert "Unique acoustic pings (ping_number): 2 (1.00 Hz)" in report


def test_controller_auto_to_manual_and_recovery() -> None:
    ctrl = PingController(
        lock_confidence=95, lock_pings=5, unlock_confidence=50, unlock_pings=4, command_cooldown_s=0.1
    )
    profile = bytes([180] * 100)

    # First 4 confident pings keep us in AUTO
    for i in range(4):
        cmds = ctrl.update(700, 98, 0, 1500, 4, profile, now=float(i))
        assert cmds == []
        assert ctrl.mode == TrackingMode.AUTO

    # 5th confident ping transitions to MANUAL and pins range/gain
    cmds = ctrl.update(700, 98, 0, 1500, 4, profile, now=5.0)
    assert ctrl.mode == TrackingMode.MANUAL
    assert ctrl.transitions_to_manual == 1
    decoded = [parse_single_message(frame) for _, frame in cmds]
    assert [m.message_id for m in decoded] == [PING1D_SET_MODE_AUTO, PING1D_SET_RANGE, PING1D_SET_GAIN_SETTING]
    assert decoded[0].mode_auto == 0
    assert decoded[1].scan_start == 0
    assert decoded[1].scan_length == 1500
    assert decoded[2].gain_setting == 4

    # Single low-confidence glitch does NOT drop lock
    assert ctrl.update(0, 10, 0, 1500, 4, profile, now=5.5) == []
    assert ctrl.mode == TrackingMode.MANUAL

    # Good ping resets bad streak; then 4 consecutive bad pings drop back to AUTO
    assert ctrl.update(700, 95, 0, 1500, 4, profile, now=5.6) == []
    for i in range(3):
        assert ctrl.update(0, 20, 0, 1500, 4, profile, now=6.0 + i * 0.1) == []
        assert ctrl.mode == TrackingMode.MANUAL

    cmds = ctrl.update(0, 20, 0, 1500, 4, profile, now=6.5)
    assert ctrl.mode == TrackingMode.AUTO
    assert ctrl.transitions_to_auto == 1
    assert parse_single_message(cmds[0][1]).mode_auto == 1


def test_controller_range_expand_shrink_and_gain_adjustment() -> None:
    ctrl = PingController(lock_pings=2, command_cooldown_s=0.1)
    normal_profile = bytes([180] * 100)

    ctrl.update(2000, 100, 0, 3000, 3, normal_profile, now=0.0)
    ctrl.update(2000, 100, 0, 3000, 3, normal_profile, now=0.2)
    assert ctrl.mode == TrackingMode.MANUAL

    # Expand quickly when distance > 0.80 * 3000 = 2400
    cmds = ctrl.update(2600, 95, 0, 3000, 3, normal_profile, now=0.5)
    assert len(cmds) == 1
    rng = parse_single_message(cmds[0][1])
    assert rng.message_id == PING1D_SET_RANGE
    assert rng.scan_length == 3900

    # Cooldown blocks immediate follow-up
    assert ctrl.update(3500, 95, 0, 3900, 3, normal_profile, now=0.55) == []

    # Shrink slowly after SHRINK_CONSECUTIVE_PINGS when distance < 0.45 * 3900 = 1755
    for i in range(SHRINK_CONSECUTIVE_PINGS - 1):
        assert ctrl.update(1000, 95, 0, 3900, 3, normal_profile, now=1.0 + i * 0.2) == []
    cmds = ctrl.update(1000, 95, 0, 3900, 3, normal_profile, now=5.0)
    assert len(cmds) == 1
    rng = parse_single_message(cmds[0][1])
    assert rng.scan_length == 1400

    # High confidence keeps gain fixed even if profile hits 255
    saturated_profile = bytes([255] * 100)
    assert ctrl.update(1000, 95, 0, 1400, 3, saturated_profile, now=6.0) == []

    # Low confidence + broadly saturated tail -> step gain down (3 -> 2)
    cmds = ctrl.update(1000, 70, 0, 1400, 3, saturated_profile, now=6.5)
    assert len(cmds) == 1
    g_down = parse_single_message(cmds[0][1])
    assert g_down.message_id == PING1D_SET_GAIN_SETTING
    assert g_down.gain_setting == 2

    # Low confidence + weak tail -> step gain up (2 -> 3)
    weak_profile = bytes([40] * 100)
    cmds = ctrl.update(1000, 70, 0, 1400, 2, weak_profile, now=7.0)
    assert len(cmds) == 1
    g_up = parse_single_message(cmds[0][1])
    assert g_up.message_id == PING1D_SET_GAIN_SETTING
    assert g_up.gain_setting == 3


def test_loopback_udp_and_mavlink2rest_end_to_end() -> None:
    """Verify Path B startup commands, split/coalesced 1300 stream, AUTO->MANUAL, HTTP POST, and stop."""
    posted_payloads: list[dict[str, Any]] = []
    http_lock = threading.Lock()

    class MavHandler(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length)
            with http_lock:
                posted_payloads.append(json.loads(body.decode("utf-8")))
            self.send_response(200)
            self.send_header("Content-Length", "2")
            self.end_headers()
            self.wfile.write(b"ok")

        def log_message(self, format: str, *args: Any) -> None:
            return

    http_server = ThreadingHTTPServer(("127.0.0.1", 0), MavHandler)
    http_port = http_server.server_port
    http_thread = threading.Thread(target=http_server.serve_forever, daemon=True)
    http_thread.start()

    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_sock.bind(("127.0.0.1", 0))
    udp_sock.settimeout(0.05)
    udp_port = udp_sock.getsockname()[1]

    stop_event = threading.Event()
    udp_lock = threading.Lock()
    rx_commands: list[Any] = []
    client_addr_box: list[tuple[str, int]] = []
    stream_started = threading.Event()
    stream_stopped = threading.Event()

    def udp_server() -> None:
        parser = PingParser()
        while not stop_event.is_set():
            try:
                data, addr = udp_sock.recvfrom(4096)
            except TimeoutError:
                continue
            except OSError:
                break

            with udp_lock:
                if not client_addr_box:
                    client_addr_box.append(addr)

            for byte in data:
                if parser.parse_byte(byte) != PingParser.NEW_MESSAGE:
                    continue
                msg = parser.rx_msg
                with udp_lock:
                    rx_commands.append(msg)

                if msg.message_id == COMMON_GENERAL_REQUEST and msg.requested_id == COMMON_DEVICE_INFORMATION:
                    udp_sock.sendto(make_device_info_frame(), addr)
                elif msg.message_id == PING1D_CONTINUOUS_START and msg.id == PING1D_PROFILE:
                    stream_started.set()
                elif msg.message_id == PING1D_CONTINUOUS_STOP and msg.id == PING1D_PROFILE:
                    stream_stopped.set()

    udp_thread = threading.Thread(target=udp_server, daemon=True)
    udp_thread.start()

    driver = FastPingDriver(
        host="127.0.0.1",
        port=udp_port,
        rate_hz=20.0,
        stream_timeout_s=1.0,
        reset=True,
        air=True,
        mavlink2rest_url=f"http://127.0.0.1:{http_port}/mavlink",
        status_interval_s=0.0,
    )

    try:
        driver.start_session()
        assert stream_started.wait(timeout=1.0)

        # Verify startup command sequence
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            with udp_lock:
                if len(rx_commands) >= 8:
                    break
            time.sleep(0.01)

        with udp_lock:
            cmd_ids = [m.message_id for m in rx_commands]
            client_addr = client_addr_box[0]

        assert PING1D_SET_PING_ENABLE in cmd_ids
        assert PING1D_SET_MODE_AUTO in cmd_ids
        assert PING1D_SET_SPEED_OF_SOUND in cmd_ids
        assert PING1D_SET_PING_INTERVAL in cmd_ids
        assert PING1D_CONTINUOUS_START in cmd_ids
        sos_cmd = next(m for m in rx_commands if m.message_id == PING1D_SET_SPEED_OF_SOUND)
        int_cmd = next(m for m in rx_commands if m.message_id == PING1D_SET_PING_INTERVAL)
        assert sos_cmd.sos_mm_per_sec == AIR_SOS_MM_S
        assert int_cmd.ping_interval == 50

        # Stream 6 high-confidence 1300 frames: frame 1 split, frames 2+3 coalesced, frames 4..6 single
        f1 = make_profile_frame(ping_number=1, distance_mm=700, confidence=100)
        udp_sock.sendto(f1[: len(f1) // 2], client_addr)
        udp_sock.sendto(f1[len(f1) // 2 :], client_addr)
        f2 = make_profile_frame(ping_number=2, distance_mm=705, confidence=100)
        f3 = make_profile_frame(ping_number=3, distance_mm=710, confidence=100)
        udp_sock.sendto(f2 + f3, client_addr)
        for pn in (4, 5, 6):
            udp_sock.sendto(make_profile_frame(ping_number=pn, distance_mm=715, confidence=100), client_addr)

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            driver.step(timeout_s=0.02)
            with http_lock:
                mav_ok = len(posted_payloads) >= 1
            if driver.stats.profile_count >= 6 and driver.controller.mode == TrackingMode.MANUAL and mav_ok:
                break

        assert driver.device_info_logged is True
        assert driver.stats.profile_count == 6
        assert driver.stats.unique_ping_count == 6
        assert driver.controller.mode == TrackingMode.MANUAL
        assert driver.controller.transitions_to_manual == 1

        # Verify controller sent mode_auto=0, set_range, and set_gain
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            with udp_lock:
                if any(m.message_id == PING1D_SET_RANGE for m in rx_commands):
                    break
            time.sleep(0.01)

        with udp_lock:
            auto_cmds = [m for m in rx_commands if m.message_id == PING1D_SET_MODE_AUTO]
            assert any(m.mode_auto == 0 for m in auto_cmds)
            assert any(m.message_id == PING1D_SET_RANGE for m in rx_commands)
            assert any(m.message_id == PING1D_SET_GAIN_SETTING for m in rx_commands)

        with http_lock:
            assert len(posted_payloads) >= 1
            sample = posted_payloads[-1]
            assert sample["header"]["system_id"] == MAV_SYSTEM_ID
            assert sample["header"]["component_id"] == MAV_COMPONENT_ID
            assert sample["message"]["type"] == "DISTANCE_SENSOR"
            assert sample["message"]["orientation"] == {"type": "MAV_SENSOR_ROTATION_PITCH_270"}
            assert sample["message"]["signal_quality"] == 100

        # Close driver and verify continuous_stop(1300) was sent
        driver.close()
        assert stream_stopped.wait(timeout=1.0)
    finally:
        driver.close()
        stop_event.set()
        udp_sock.close()
        udp_thread.join(timeout=1.0)
        http_server.shutdown()
        http_server.server_close()
        http_thread.join(timeout=1.0)


def test_driver_snapshot_reset_and_stall_recovery() -> None:
    """Verify snapshot, windowed rates, reset_stats, and stall recovery re-sending init commands."""
    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_sock.bind(("127.0.0.1", 0))
    udp_sock.settimeout(0.05)
    udp_port = udp_sock.getsockname()[1]

    stop_event = threading.Event()
    udp_lock = threading.Lock()
    rx_commands: list[Any] = []
    client_addr_box: list[tuple[str, int]] = []

    def udp_server() -> None:
        parser = PingParser()
        while not stop_event.is_set():
            try:
                data, addr = udp_sock.recvfrom(4096)
            except TimeoutError:
                continue
            except OSError:
                break
            with udp_lock:
                if not client_addr_box:
                    client_addr_box.append(addr)
            for byte in data:
                if parser.parse_byte(byte) == PingParser.NEW_MESSAGE:
                    with udp_lock:
                        rx_commands.append(parser.rx_msg)

    udp_thread = threading.Thread(target=udp_server, daemon=True)
    udp_thread.start()

    driver = FastPingDriver(
        host="127.0.0.1",
        port=udp_port,
        rate_hz=20.0,
        stream_timeout_s=0.15,
        send_mavlink=False,
        status_interval_s=0.0,
    )

    try:
        driver.start_session()
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            with udp_lock:
                if len(rx_commands) >= 7:
                    break
            time.sleep(0.01)

        with udp_lock:
            client_addr = client_addr_box[0]

        for pn in range(1, 6):
            udp_sock.sendto(make_profile_frame(ping_number=pn, distance_mm=850, confidence=99), client_addr)

        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and driver.controller.mode != TrackingMode.MANUAL:
            driver.step(timeout_s=0.02)

        assert driver.controller.mode == TrackingMode.MANUAL
        driver.stats.update_rates(time.monotonic() + 0.5, None)
        snap = driver.get_status_snapshot()
        assert snap["running"] is True
        assert snap["mode"] == "MANUAL"
        assert snap["rates"]["ping_hz"] > 0.0
        assert snap["latest"]["distance_mm"] == 850
        assert snap["stats"]["profile_count"] == 5
        assert snap["controller"]["transitions_to_manual"] == 1

        driver.reset_stats()
        reset_snap = driver.get_status_snapshot()
        assert reset_snap["stats"]["profile_count"] == 0
        assert reset_snap["stats"]["total_messages"] == 0
        assert reset_snap["controller"]["transitions_to_manual"] == 0

        # Wait past stream_timeout_s so step() triggers stall recovery
        with udp_lock:
            before_count = len(rx_commands)
        time.sleep(0.2)
        driver.step(timeout_s=0.02)

        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            with udp_lock:
                recovered_ids = [m.message_id for m in rx_commands[before_count:]]
                if (
                    PING1D_SET_PING_ENABLE in recovered_ids
                    and PING1D_SET_MODE_AUTO in recovered_ids
                    and PING1D_CONTINUOUS_START in recovered_ids
                ):
                    break
            time.sleep(0.01)

        assert driver.controller.mode == TrackingMode.AUTO
        with udp_lock:
            recovered_ids = [m.message_id for m in rx_commands[before_count:]]
        assert PING1D_SET_PING_ENABLE in recovered_ids
        assert PING1D_SET_MODE_AUTO in recovered_ids
        assert PING1D_CONTINUOUS_START in recovered_ids
    finally:
        driver.close()
        stop_event.set()
        udp_sock.close()
        udp_thread.join(timeout=1.0)
