"""Start the driver configuration GUI.

    python -m config_tool [--port /dev/ttyACM0]
"""
from __future__ import annotations

import argparse
import pathlib
import signal
import sys
import threading
import time
import webbrowser

if __package__ in (None, ""):  # started as a path rather than with -m
    sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from config_tool import profiles  # noqa: E402
from config_tool.server import ConfigServer, WorkerHandle  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="config_tool", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0", help="NLink serial port")
    ap.add_argument("--profile", default=profiles.DEFAULT_ID, help="motor profile selected at start")
    ap.add_argument("--http-port", type=int, default=8765)
    ap.add_argument("--no-browser", action="store_true")
    a = ap.parse_args(argv)

    stop: list[int] = []  # a plain list: taking a lock inside a signal handler can deadlock
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda signum, _frame: stop.append(signum))

    worker = WorkerHandle({"port": a.port, "profile_id": a.profile})
    try:
        try:
            server = ConfigServer(a.http_port, worker)
        except OSError as e:
            print(f"cannot listen on port {a.http_port}: {e}. Is the tool already running? Try --http-port.")
            return 1
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        print(f"config tool: {server.url}   Ctrl+C to quit", flush=True)
        if not a.no_browser:
            webbrowser.open(server.url)
        while not stop:
            time.sleep(0.2)
        print("stopping: idle, restore, close", flush=True)
        worker.close()  # the motor first, then the web server
        server.shutdown()
        server.server_close()
    finally:
        worker.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
