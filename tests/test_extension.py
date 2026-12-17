"""Integration and unit tests for the fast_ping BlueOS extension."""

import json
import re
import socket
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

from brping import (
    COMMON_DEVICE_INFORMATION,
    COMMON_GENERAL_REQUEST,
    PING1D_CONTINUOUS_START,
    PING1D_CONTINUOUS_STOP,
    PING1D_GENERAL_INFO,
    PING1D_PROFILE,
    PING1D_SPEED_OF_SOUND,
    PingMessage,
    PingParser,
)

from extension.server import ExtensionController, PingServiceMonitor, create_http_server
from fast_ping import FastPingDriver
from tests.test_fast_ping import make_device_info_frame, make_profile_frame

REPO_ROOT = Path(__file__).resolve().parent.parent


def _make_general_info_frame() -> bytes:
    msg = PingMessage(PING1D_GENERAL_INFO)
    msg.firmware_version_major = 3
    msg.firmware_version_minor = 28
    msg.voltage_5 = 5020
    msg.ping_interval = 50
    msg.gain_setting = 4
    msg.mode_auto = 1
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def _make_sos_frame(sos_mm_per_sec: int = 1500000) -> bytes:
    msg = PingMessage(PING1D_SPEED_OF_SOUND)
    msg.sos_mm_per_sec = sos_mm_per_sec
    msg.pack_msg_data()
    return bytes(msg.msg_data)


def _http_get_json(url: str) -> tuple[int, dict[str, Any]]:
    with urllib.request.urlopen(url, timeout=2.0) as resp:
        return resp.status, json.loads(resp.read().decode("utf-8"))


def _http_post_json(url: str, payload: dict[str, Any]) -> tuple[int, dict[str, Any]]:
    body = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=body,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=2.0) as resp:
            return resp.status, json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        return exc.code, json.loads(exc.read().decode("utf-8"))


def test_extension_http_lifecycle_and_ping_service_monitor() -> None:
    """Verify static routes, /status, /control start/stop/reset, and PingServiceMonitor."""
    posted_payloads: list[dict[str, Any]] = []
    http_lock = threading.Lock()
    ping_service_conflict = [True]

    class MockServerHandler(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length)
            with http_lock:
                posted_payloads.append(json.loads(body.decode("utf-8")))
            self.send_response(200)
            self.send_header("Content-Length", "2")
            self.end_headers()
            self.wfile.write(b"ok")

        def do_GET(self) -> None:
            sensors = [
                {
                    "ping_type": "Ping1D",
                    "device_id": 1,
                    "driver_status": {
                        "udp_port": 9090,
                        "mavlink_driver_enabled": ping_service_conflict[0],
                    },
                }
            ]
            data = json.dumps(sensors).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, format: str, *args: Any) -> None:
            return

    mock_http = ThreadingHTTPServer(("127.0.0.1", 0), MockServerHandler)
    mock_port = mock_http.server_port
    mock_http_thread = threading.Thread(target=mock_http.serve_forever, daemon=True)
    mock_http_thread.start()

    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_sock.bind(("127.0.0.1", 0))
    udp_sock.settimeout(0.05)
    udp_port = udp_sock.getsockname()[1]

    stop_event = threading.Event()
    udp_lock = threading.Lock()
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
                if msg.message_id == COMMON_GENERAL_REQUEST:
                    if msg.requested_id == COMMON_DEVICE_INFORMATION:
                        udp_sock.sendto(make_device_info_frame(), addr)
                    elif msg.requested_id == PING1D_GENERAL_INFO:
                        udp_sock.sendto(_make_general_info_frame(), addr)
                    elif msg.requested_id == PING1D_SPEED_OF_SOUND:
                        udp_sock.sendto(_make_sos_frame(), addr)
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
        mavlink2rest_url=f"http://127.0.0.1:{mock_port}/mavlink",
        status_interval_s=0.0,
    )
    monitor = PingServiceMonitor(url=f"http://127.0.0.1:{mock_port}/v1.0/sensors", poll_interval_s=0.2)
    controller = ExtensionController(driver=driver, ping_service_monitor=monitor)
    ext_http = create_http_server(controller=controller, host="127.0.0.1", port=0)
    ext_port = ext_http.server_port
    ext_thread = threading.Thread(target=ext_http.serve_forever, daemon=True)
    ext_thread.start()

    base_url = f"http://127.0.0.1:{ext_port}"

    try:
        controller.start()
        assert stream_started.wait(timeout=1.0)

        # Static routes and register_service
        with urllib.request.urlopen(f"{base_url}/", timeout=2.0) as resp:
            assert resp.status == 200
            html = resp.read().decode("utf-8")
            assert "<title>Fast Ping</title>" in html

        with urllib.request.urlopen(f"{base_url}/css/index.css", timeout=2.0) as resp:
            assert resp.status == 200
            assert "text/css" in resp.headers.get("Content-Type", "")

        with urllib.request.urlopen(f"{base_url}/js/index.js", timeout=2.0) as resp:
            assert resp.status == 200

        status_code, reg = _http_get_json(f"{base_url}/register_service")
        assert status_code == 200
        assert reg["name"] == "Fast Ping"
        assert reg["icon"] == "mdi-radar"

        # Path traversal must be rejected
        try:
            urllib.request.urlopen(f"{base_url}/../server.py", timeout=2.0)
            raise AssertionError("Expected 404 for path traversal attempt")
        except urllib.error.HTTPError as exc:
            assert exc.code == 404

        # Stream 6 confident 1300 profiles so controller transitions to MANUAL
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            with udp_lock:
                if client_addr_box:
                    client_addr = client_addr_box[0]
                    break
            time.sleep(0.01)
        else:
            raise AssertionError("UDP server never received client packet")

        for pn in range(1, 7):
            udp_sock.sendto(make_profile_frame(ping_number=pn, distance_mm=900, confidence=100), client_addr)

        deadline = time.monotonic() + 2.0
        snap: dict[str, Any] = {}
        while time.monotonic() < deadline:
            _, snap = _http_get_json(f"{base_url}/status")
            if (
                snap["mode"] == "MANUAL"
                and snap["stats"]["profile_count"] >= 6
                and snap["mavlink"]["sent_count"] >= 1
                and snap["device"]["info"] is not None
                and snap["ping_service"]["reachable"] is True
            ):
                break
            time.sleep(0.02)

        assert snap["running"] is True
        assert snap["mode"] == "MANUAL"
        assert snap["stats"]["profile_count"] >= 6
        assert snap["stats"]["unique_ping_count"] >= 6
        assert snap["controller"]["transitions_to_manual"] == 1
        assert snap["mavlink"]["sent_count"] >= 1
        assert snap["mavlink"]["post_rtt_mean_ms"] is not None
        assert snap["device"]["info"]["firmware_version"] == "3.28.0"
        assert snap["device"]["general_info"]["voltage_5_mv"] == 5020
        assert snap["device"]["speed_of_sound_mm_s"] == 1500000
        assert snap["ping_service"]["mavlink_driver_enabled"] is True

        # Flip Ping Service conflict off and confirm monitor picks it up
        ping_service_conflict[0] = False
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            _, snap = _http_get_json(f"{base_url}/status")
            if snap["ping_service"]["mavlink_driver_enabled"] is False:
                break
            time.sleep(0.05)
        assert snap["ping_service"]["mavlink_driver_enabled"] is False

        # Reset stats while running
        code, reset_snap = _http_post_json(f"{base_url}/control", {"action": "reset"})
        assert code == 200
        assert reset_snap["running"] is True
        assert reset_snap["stats"]["profile_count"] == 0
        assert reset_snap["mavlink"]["sent_count"] == 0
        assert reset_snap["controller"]["transitions_to_manual"] == 0

        # Stop driver -> sends continuous_stop(1300) and freezes elapsed_s
        code, stop_snap = _http_post_json(f"{base_url}/control", {"action": "stop"})
        assert code == 200
        assert stop_snap["running"] is False
        assert stream_stopped.wait(timeout=1.0)
        elapsed_stopped = stop_snap["elapsed_s"]
        time.sleep(0.15)
        _, stop_snap_later = _http_get_json(f"{base_url}/status")
        assert stop_snap_later["elapsed_s"] == elapsed_stopped

        # Start driver again
        stream_started.clear()
        code, start_snap = _http_post_json(f"{base_url}/control", {"action": "start"})
        assert code == 200
        assert start_snap["running"] is True
        assert stream_started.wait(timeout=1.0)

        # Invalid control requests
        code, err_payload = _http_post_json(f"{base_url}/control", {"action": "bogus"})
        assert code == 400
        assert "error" in err_payload
    finally:
        controller.shutdown()
        ext_http.shutdown()
        ext_http.server_close()
        ext_thread.join(timeout=1.0)
        stop_event.set()
        udp_sock.close()
        udp_thread.join(timeout=1.0)
        mock_http.shutdown()
        mock_http.server_close()
        mock_http_thread.join(timeout=1.0)


def test_dockerfile_labels_are_valid_json() -> None:
    """Verify JSON-valued Docker LABELs (especially permissions) parse cleanly."""
    dockerfile = (REPO_ROOT / "Dockerfile").read_text(encoding="utf-8")
    # Join backslash-continued lines just like Docker does
    unwrapped = re.sub(r"\\\n", "", dockerfile)

    json_labels = ("permissions", "authors", "company", "tags", "links")
    found: dict[str, Any] = {}
    for label in json_labels:
        match = re.search(rf"^LABEL\s+{label}='(.+?)'\s*$", unwrapped, flags=re.MULTILINE)
        assert match is not None, f"Missing LABEL {label} in Dockerfile"
        found[label] = json.loads(match.group(1))

    assert "8080/tcp" in found["permissions"]["ExposedPorts"]
    assert "host.docker.internal:host-gateway" in found["permissions"]["HostConfig"]["ExtraHosts"]
    assert found["permissions"]["HostConfig"]["PortBindings"]["8080/tcp"] == [{"HostPort": ""}]
