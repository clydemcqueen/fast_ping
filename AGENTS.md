# fast_ping

## Overview

`fast_ping` is a Python 3.12 workspace for prototyping high-rate Ping1D sonar polling and driver algorithms over the BlueOS Bridges UDP server (`192.168.2.2:9090`).

## Python Virtual Environment (.venv)

**CRITICAL RULE:** Never run bare system `python3` or `python`.
Always use the virtual environment for this project:
```bash
.venv/bin/python fast_ping.py
```

Set up or refresh the environment from `fast_ping/`:
```bash
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

`requirements.txt` contains `-e .[dev]`, installing runtime dependencies (`bluerobotics-ping`) and dev dependencies (`pytest`, `ruff`) from `pyproject.toml`.

## Linting, Formatting, and Testing

Configuration lives in [`pyproject.toml`](pyproject.toml):
- **Ruff**: `line-length = 120`, `target-version = "py312"`, `select = ["E", "F", "I"]`, `quote-style = "double"`.
- **Pre-commit**: [`.pre-commit-config.yaml`](.pre-commit-config.yaml) runs `ruff` and `ruff-format`.

Run locally from the repository root:
```bash
.venv/bin/ruff check .
.venv/bin/ruff format --check .
.venv/bin/pytest
```

## Files

- [`fast_ping.py`](fast_ping.py) (`fast-ping` entry point): Path B driver that streams `1300 profile` via `continuous_start`, runs the Auto ↔ Manual tracking controller at `--rate` (default `20 Hz`), forwards `DISTANCE_SENSOR` to BlueOS `mavlink2rest`, and sends `continuous_stop` on exit.
- [`extension/server.py`](extension/server.py) (`fast-ping-extension` entry point): Stdlib `ThreadingHTTPServer` backend, BlueOS Ping Service conflict monitor, and lifecycle wrapper around `FastPingDriver`.
- [`extension/static/`](extension/static/): Web GUI (`index.html`, `css/index.css`, `js/index.js`) and BlueOS `register_service` metadata.
- [`Dockerfile`](Dockerfile) and [`install.md`](install.md): Multi-arch (`linux/amd64`, `linux/arm/v7`, `linux/arm64`) Docker image and BlueOS Pirate Mode installation instructions.
- [`tests/test_fast_ping.py`](tests/test_fast_ping.py): Unit tests for builders/controller/stats/snapshots and loopback UDP + HTTP tests using `brping` frames.
- [`tests/test_extension.py`](tests/test_extension.py): Loopback HTTP/UDP integration tests for the BlueOS extension server, static UI, Ping Service monitor, and Dockerfile labels.
