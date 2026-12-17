#!/usr/bin/env python3

"""BlueOS extension web server and controller for fast_ping."""

import argparse
import json
import mimetypes
import os
import signal
import sys
import threading
import time
import urllib.error
import urllib.request
from functools import partial
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

_REPO_ROOT = Path(__file__).resolve().parent.parent
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from extension import EXTENSION_VERSION  # noqa: E402
from fast_ping import DEFAULT_PORT, DEFAULT_RATE_HZ, FastPingDriver  # noqa: E402

DEFAULT_EXT_HOST = "host.docker.internal"
DEFAULT_EXT_MAVLINK2REST_URL = "http://host.docker.internal:6040/mavlink"
DEFAULT_PING_SERVICE_URL = "http://host.docker.internal:9110/v1.0/sensors"
DEFAULT_WEB_HOST = "0.0.0.0"
DEFAULT_WEB_PORT = 8080
STATIC_DIR = Path(__file__).resolve().parent / "static"


def _env_bool(name: str, default: bool) -> bool:
    raw = os.environ.get(name)
    if raw is None:
        return default
    return raw.strip().lower() in ("1", "true", "yes", "on")


def _env_int(name: str, default: int) -> int:
    raw = os.environ.get(name)
    return int(raw) if raw is not None and raw.strip() else default


def _env_float(name: str, default: float) -> float:
    raw = os.environ.get(name)
    return float(raw) if raw is not None and raw.strip() else default


class PingServiceMonitor:
    """Passively polls the BlueOS Ping Service API to detect MAVLink driver conflicts."""

    def __init__(
        self,
        url: str = DEFAULT_PING_SERVICE_URL,
        poll_interval_s: float = 5.0,
        timeout_s: float = 1.0,
    ) -> None:
        self.url = url.strip()
        self.poll_interval_s = max(0.2, poll_interval_s)
        self.timeout_s = max(0.1, timeout_s)
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._snapshot: dict[str, Any] = {
            "enabled": bool(self.url),
            "url": self.url,
            "reachable": False,
            "mavlink_driver_enabled": False,
            "detected_udp_port": None,
            "sensors_count": 0,
        }

    def poll_once(self) -> dict[str, Any]:
        """Query the Ping Service endpoint once and update the cached snapshot."""
        if not self.url:
            return self.get_snapshot()

        reachable = False
        mavlink_enabled = False
        detected_udp_port: int | None = None
        sensors_count = 0

        try:
            req = urllib.request.Request(self.url, headers={"Accept": "application/json"})
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                if 200 <= resp.status < 300:
                    payload = json.loads(resp.read().decode("utf-8"))
                    if isinstance(payload, list):
                        reachable = True
                        sensors_count = len(payload)
                        fallback_port: int | None = None
                        for sensor in payload:
                            if not isinstance(sensor, dict):
                                continue
                            driver_status = sensor.get("driver_status")
                            if not isinstance(driver_status, dict):
                                continue
                            if driver_status.get("mavlink_driver_enabled") is True:
                                mavlink_enabled = True
                            udp_port = driver_status.get("udp_port")
                            if isinstance(udp_port, int):
                                if "ping1d" in str(sensor.get("ping_type", "")).lower() and detected_udp_port is None:
                                    detected_udp_port = udp_port
                                elif fallback_port is None:
                                    fallback_port = udp_port
                        if detected_udp_port is None:
                            detected_udp_port = fallback_port
        except (urllib.error.URLError, TimeoutError, OSError, ValueError):
            pass

        snapshot = {
            "enabled": True,
            "url": self.url,
            "reachable": reachable,
            "mavlink_driver_enabled": mavlink_enabled,
            "detected_udp_port": detected_udp_port,
            "sensors_count": sensors_count,
        }
        with self._lock:
            self._snapshot = snapshot
        return dict(snapshot)

    def _run(self) -> None:
        while not self._stop_event.is_set():
            self.poll_once()
            self._stop_event.wait(self.poll_interval_s)

    def start(self) -> None:
        """Start the background Ping Service polling thread if enabled."""
        if not self.url:
            return
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def stop(self, timeout_s: float = 1.0) -> None:
        """Stop the background Ping Service polling thread."""
        self._stop_event.set()
        with self._lock:
            thread = self._thread
        if thread is not None:
            thread.join(timeout=timeout_s)
        with self._lock:
            if self._thread is thread:
                self._thread = None

    def get_snapshot(self) -> dict[str, Any]:
        """Return the latest Ping Service status snapshot."""
        with self._lock:
            return dict(self._snapshot)


class ExtensionController:
    """Manages FastPingDriver lifecycle, background loop, and PingServiceMonitor."""

    def __init__(
        self,
        driver: FastPingDriver,
        ping_service_monitor: PingServiceMonitor | None = None,
    ) -> None:
        self.driver = driver
        self.monitor = ping_service_monitor if ping_service_monitor is not None else PingServiceMonitor(url="")
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None

    def _driver_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                self.driver.step(timeout_s=0.1)
            except RuntimeError:
                break
            except Exception as exc:
                print(f"WARNING: driver loop error: {exc}", file=sys.stderr)
                time.sleep(0.2)

    def start(self) -> None:
        """Start Ping1D streaming and background driver thread (idempotent)."""
        self.monitor.start()
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            self.driver.controller.reset_to_auto()
            self.driver.start_session()
            self._thread = threading.Thread(target=self._driver_loop, daemon=True)
            self._thread.start()

    def stop(self) -> None:
        """Stop the driver loop and close the Ping1D session (idempotent)."""
        with self._lock:
            thread = self._thread
            self._stop_event.set()
        if thread is not None:
            thread.join(timeout=2.0)
        with self._lock:
            if self._thread is thread:
                self._thread = None
            self.driver.close()

    def reset_stats(self) -> None:
        """Reset running PingStats, controller, and MAVLink counters."""
        self.driver.reset_stats()

    def get_status(self) -> dict[str, Any]:
        """Return full status snapshot for the GUI."""
        snapshot = self.driver.get_status_snapshot()
        snapshot["version"] = EXTENSION_VERSION
        snapshot["ping_service"] = self.monitor.get_snapshot()
        return snapshot

    def shutdown(self) -> None:
        """Stop both the driver and the Ping Service monitor."""
        self.stop()
        self.monitor.stop()


class ExtensionRequestHandler(BaseHTTPRequestHandler):
    """HTTP handler serving the static GUI, /status, /control, and /register_service."""

    server_version = "FastPingExtension/0.1"

    def __init__(
        self,
        *args: Any,
        controller: ExtensionController,
        static_dir: Path,
        verbose: bool = False,
        **kwargs: Any,
    ) -> None:
        self.controller = controller
        self.static_dir = static_dir.resolve()
        self.verbose = verbose
        super().__init__(*args, **kwargs)

    def log_message(self, format: str, *args: Any) -> None:
        if self.verbose:
            super().log_message(format, *args)

    def _send_json(self, status: HTTPStatus, payload: dict[str, Any]) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _serve_file(self, file_path: Path, content_type: str | None = None) -> None:
        try:
            resolved = file_path.resolve()
        except OSError:
            self.send_error(HTTPStatus.NOT_FOUND)
            return

        if not resolved.is_relative_to(self.static_dir) or not resolved.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return

        if content_type is None:
            guessed, _ = mimetypes.guess_type(str(resolved))
            content_type = guessed or "application/octet-stream"
            if content_type.startswith("text/") or content_type in ("application/javascript", "application/json"):
                content_type = f"{content_type}; charset=utf-8"

        data = resolved.read_bytes()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self) -> None:
        path = self.path.split("?", 1)[0]
        if path == "/status":
            self._send_json(HTTPStatus.OK, self.controller.get_status())
            return
        if path == "/register_service":
            self._serve_file(self.static_dir / "register_service", content_type="application/json; charset=utf-8")
            return
        if path in ("/", "/index.html"):
            self._serve_file(self.static_dir / "index.html", content_type="text/html; charset=utf-8")
            return

        rel = path.lstrip("/")
        if not rel:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        self._serve_file(self.static_dir / rel)

    def do_POST(self) -> None:
        path = self.path.split("?", 1)[0]
        if path != "/control":
            self.send_error(HTTPStatus.NOT_FOUND)
            return

        try:
            content_length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Invalid Content-Length"})
            return

        raw_body = self.rfile.read(max(0, content_length))
        try:
            body = json.loads(raw_body.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Invalid JSON body"})
            return

        if not isinstance(body, dict):
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Expected JSON object"})
            return

        action = body.get("action")
        if action == "start":
            self.controller.start()
        elif action == "stop":
            self.controller.stop()
        elif action == "reset":
            self.controller.reset_stats()
        else:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": f"Unknown action: {action!r}"})
            return

        self._send_json(HTTPStatus.OK, self.controller.get_status())


def create_http_server(
    controller: ExtensionController,
    host: str = DEFAULT_WEB_HOST,
    port: int = DEFAULT_WEB_PORT,
    static_dir: Path = STATIC_DIR,
    verbose: bool = False,
) -> ThreadingHTTPServer:
    """Create a configured ThreadingHTTPServer for the BlueOS extension."""
    handler = partial(ExtensionRequestHandler, controller=controller, static_dir=static_dir, verbose=verbose)
    return ThreadingHTTPServer((host, port), handler)


def build_parser() -> argparse.ArgumentParser:
    """Build the CLI argument parser for the BlueOS extension server."""
    parser = argparse.ArgumentParser(description="Run the fast_ping BlueOS extension web server and driver.")
    parser.add_argument("--ping-host", default=os.environ.get("PING_HOST", DEFAULT_EXT_HOST))
    parser.add_argument("--ping-port", type=int, default=_env_int("PING_PORT", DEFAULT_PORT))
    parser.add_argument("--rate", type=float, default=_env_float("PING_RATE", DEFAULT_RATE_HZ))
    parser.add_argument(
        "--mode",
        choices=["track", "auto"],
        default=os.environ.get("PING_MODE", "track"),
    )
    parser.add_argument(
        "--mavlink2rest-url",
        default=os.environ.get("MAVLINK2REST_URL", DEFAULT_EXT_MAVLINK2REST_URL),
    )
    parser.add_argument("--no-mavlink", action="store_true", default=_env_bool("NO_MAVLINK", False))
    parser.add_argument("--air", action="store_true", default=_env_bool("PING_AIR", False))
    parser.add_argument("--reset", action="store_true", default=_env_bool("PING_RESET", False))
    parser.add_argument(
        "--ping-service-url",
        default=os.environ.get("PING_SERVICE_URL", DEFAULT_PING_SERVICE_URL),
    )
    parser.add_argument("--web-host", default=os.environ.get("WEB_HOST", DEFAULT_WEB_HOST))
    parser.add_argument("--web-port", type=int, default=_env_int("WEB_PORT", DEFAULT_WEB_PORT))
    parser.add_argument(
        "--no-auto-start",
        action="store_true",
        default=not _env_bool("AUTO_START", True),
        help="Start web server without immediately starting the Ping1D driver",
    )
    parser.add_argument("-v", "--verbose", action="store_true", default=_env_bool("VERBOSE", False))
    return parser


def main(argv: list[str] | None = None) -> int:
    """Entry point for the fast_ping BlueOS extension."""
    args = build_parser().parse_args(argv)

    driver = FastPingDriver(
        host=args.ping_host,
        port=args.ping_port,
        rate_hz=args.rate,
        reset=args.reset,
        air=args.air,
        auto_only=(args.mode == "auto"),
        mavlink2rest_url=args.mavlink2rest_url,
        send_mavlink=not args.no_mavlink,
        status_interval_s=0.0,
        verbose=args.verbose,
    )
    monitor = PingServiceMonitor(url=args.ping_service_url)
    controller = ExtensionController(driver=driver, ping_service_monitor=monitor)
    httpd = create_http_server(
        controller=controller,
        host=args.web_host,
        port=args.web_port,
        verbose=args.verbose,
    )

    def _request_shutdown(_signum: int, _frame: Any) -> None:
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, _request_shutdown)
    signal.signal(signal.SIGINT, _request_shutdown)

    print(
        f"Starting fast_ping extension {EXTENSION_VERSION} on http://{args.web_host}:{args.web_port} "
        f"(ping={args.ping_host}:{args.ping_port}, rate={args.rate:g} Hz, mode={args.mode})"
    )
    if args.no_auto_start:
        monitor.start()
    else:
        controller.start()

    try:
        httpd.serve_forever()
    finally:
        controller.shutdown()
        httpd.server_close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
