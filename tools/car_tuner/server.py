#!/usr/bin/env python3

import argparse
import json
import mimetypes
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse


WEB_ROOT = Path(__file__).resolve().parent / "web"


class CarLink:
    def __init__(self, host, port):
        self.host = host
        self.port = port
        self.lock = threading.RLock()
        self.send_lock = threading.Lock()
        self.socket = None
        self.connected = False
        self.last_error = "waiting"
        self.last_seen = 0.0
        self.latest = {}
        self.params = {}
        self.samples = deque(maxlen=1200)
        self.logs = deque(maxlen=120)
        self.sample_id = 0
        self.sequence = 0
        self.ack_count = 0
        self.reject_count = 0
        self.pending = {}
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_event.set()
        self._close("stopped")
        self.thread.join(timeout=2)

    def _log(self, kind, message):
        with self.lock:
            self.logs.append({"at": time.time(), "kind": kind, "message": message})

    def _close(self, reason):
        with self.lock:
            sock = self.socket
            self.socket = None
            self.connected = False
            self.last_error = reason
            pending = list(self.pending.values())
            self.pending.clear()
        if sock:
            try:
                sock.close()
            except OSError:
                pass
        for item in pending:
            item["result"] = {"ok": False, "error": "disconnected"}
            item["event"].set()

    def _connect(self):
        sock = socket.create_connection((self.host, self.port), timeout=3)
        sock.settimeout(1)
        with self.lock:
            self.socket = sock
            self.connected = True
            self.last_error = ""
        self._log("system", f"connected to {self.host}:{self.port}")
        self.send("$GET\n")
        return sock

    def _run(self):
        buffer = b""
        while not self.stop_event.is_set():
            try:
                sock = self._connect()
                while not self.stop_event.is_set():
                    try:
                        chunk = sock.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        raise OSError("connection closed")
                    buffer += chunk
                    while b"\n" in buffer:
                        raw, buffer = buffer.split(b"\n", 1)
                        line = raw.rstrip(b"\r").decode("ascii", "replace")
                        if line:
                            self._parse_line(line)
            except (OSError, socket.gaierror) as exc:
                self._close(str(exc))
                if not self.stop_event.wait(1):
                    continue

    def send(self, command):
        payload = command.encode("ascii")
        with self.send_lock:
            with self.lock:
                sock = self.socket
            if not sock:
                raise ConnectionError("car link offline")
            sock.sendall(payload)
        self._log("send", command.strip())

    def _parse_line(self, line):
        now = time.time()
        with self.lock:
            self.last_seen = now
        fields = line.split(",")
        try:
            if fields[0] == "$T" and len(fields) == 19:
                sample = {
                    "id": 0,
                    "received_at": now,
                    "car_ms": int(fields[1]),
                    "state": int(fields[2]),
                    "target_l": float(fields[3]),
                    "measured_l": float(fields[4]),
                    "output_l": float(fields[5]),
                    "target_r": float(fields[6]),
                    "measured_r": float(fields[7]),
                    "output_r": float(fields[8]),
                    "bias": float(fields[9]),
                    "turn": float(fields[10]),
                    "yaw": float(fields[11]),
                    "yaw_progress": float(fields[12]),
                    "distance": float(fields[13]),
                    "on_line": bool(int(fields[14])),
                    "corner": bool(int(fields[15])),
                    "completed_laps": int(fields[16]),
                    "target_laps": int(fields[17]),
                    "stop_reason": int(fields[18]),
                }
                with self.lock:
                    self.sample_id += 1
                    sample["id"] = self.sample_id
                    self.latest = sample
                    self.samples.append(sample)
                return
            if fields[0] == "$C" and len(fields) == 5:
                with self.lock:
                    self.params[fields[1]] = {
                        "value": float(fields[2]),
                        "min": float(fields[3]),
                        "max": float(fields[4]),
                    }
                return
            if fields[0] in ("$ACK", "$REJECT") and len(fields) >= 4:
                seq = int(fields[1])
                result = {
                    "ok": fields[0] == "$ACK",
                    "sequence": seq,
                    "name": fields[2],
                    "value": float(fields[3]),
                }
                with self.lock:
                    if result["ok"]:
                        self.ack_count += 1
                    else:
                        self.reject_count += 1
                    pending = self.pending.pop(seq, None)
                if pending:
                    pending["result"] = result
                    pending["event"].set()
                self._log("receive", line)
                return
            if fields[0] in ("$HELLO", "$CFGSTART", "$CFGEND", "$ACKCMD"):
                self._log("receive", line)
                return
            if fields[0] == "$ERR":
                self._log("error", line)
                return
        except (ValueError, IndexError):
            self._log("error", f"bad frame: {line}")
            return
        self._log("receive", line)

    def set_param(self, name, value, timeout=2.5):
        with self.lock:
            known = self.params.get(name)
            if not known:
                return {"ok": False, "error": "unknown_parameter"}
            if value < known["min"] or value > known["max"]:
                return {"ok": False, "error": "out_of_range"}
            self.sequence += 1
            seq = self.sequence
            pending = {"event": threading.Event(), "result": None}
            self.pending[seq] = pending
        try:
            self.send(f"$SET,{seq},{name},{value:.6f}\n")
        except (OSError, ConnectionError) as exc:
            with self.lock:
                self.pending.pop(seq, None)
            return {"ok": False, "error": str(exc)}
        if not pending["event"].wait(timeout):
            with self.lock:
                self.pending.pop(seq, None)
            return {"ok": False, "error": "ack_timeout", "sequence": seq}
        return pending["result"]

    def command(self, action):
        commands = {"start": "$START\n", "stop": "$STOP\n", "refresh": "$GET\n"}
        if action not in commands:
            return {"ok": False, "error": "bad_action"}
        try:
            self.send(commands[action])
            return {"ok": True, "action": action}
        except (OSError, ConnectionError) as exc:
            return {"ok": False, "error": str(exc)}

    def status(self):
        with self.lock:
            return {
                "connected": self.connected,
                "endpoint": f"{self.host}:{self.port}",
                "last_error": self.last_error,
                "last_seen": self.last_seen,
                "telemetry": dict(self.latest),
                "params": dict(self.params),
                "ack_count": self.ack_count,
                "reject_count": self.reject_count,
                "logs": list(self.logs)[-30:],
            }

    def samples_after(self, sample_id):
        with self.lock:
            return [dict(item) for item in self.samples if item["id"] > sample_id]


class DashboardHandler(BaseHTTPRequestHandler):
    server_version = "CarTuner/1.0"

    def log_message(self, fmt, *args):
        return

    def _json(self, code, payload):
        body = json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0 or length > 65536:
            raise ValueError("bad_body")
        return json.loads(self.rfile.read(length))

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == "/api/status":
            self._json(200, self.server.link.status())
            return
        if parsed.path == "/api/samples":
            try:
                after = int(parse_qs(parsed.query).get("after", ["0"])[0])
            except ValueError:
                after = 0
            self._json(200, {"samples": self.server.link.samples_after(after)})
            return
        relative = "index.html" if parsed.path == "/" else parsed.path.lstrip("/")
        target = (WEB_ROOT / relative).resolve()
        if WEB_ROOT not in target.parents and target != WEB_ROOT:
            self.send_error(403)
            return
        if not target.is_file():
            self.send_error(404)
            return
        body = target.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", mimetypes.guess_type(target.name)[0] or "application/octet-stream")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        try:
            payload = self._read_json()
            if self.path == "/api/set":
                result = self.server.link.set_param(str(payload["name"]), float(payload["value"]))
                self._json(200 if result.get("ok") else 409, result)
                return
            if self.path == "/api/apply":
                changes = payload.get("changes", [])
                results = []
                for change in changes:
                    result = self.server.link.set_param(
                        str(change["name"]), float(change["value"]))
                    results.append(result)
                    if not result.get("ok"):
                        break
                ok = len(results) == len(changes) and all(item.get("ok") for item in results)
                self._json(200 if ok else 409, {"ok": ok, "results": results})
                return
            if self.path == "/api/command":
                result = self.server.link.command(str(payload.get("action", "")))
                self._json(200 if result.get("ok") else 409, result)
                return
            self._json(404, {"ok": False, "error": "not_found"})
        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as exc:
            self._json(400, {"ok": False, "error": str(exc)})


class DashboardServer(ThreadingHTTPServer):
    def __init__(self, address, link):
        super().__init__(address, DashboardHandler)
        self.link = link


def parse_endpoint(value):
    host, separator, port = value.rpartition(":")
    if not separator or not host:
        raise argparse.ArgumentTypeError("endpoint must be HOST:PORT")
    return host, int(port)


def main():
    parser = argparse.ArgumentParser(description="2025 E car tuning dashboard")
    parser.add_argument("--endpoint", default="car-tune.local:3333")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8766)
    args = parser.parse_args()
    car_host, car_port = parse_endpoint(args.endpoint)
    link = CarLink(car_host, car_port)
    link.start()
    server = DashboardServer((args.host, args.port), link)
    print(f"dashboard: http://{args.host}:{args.port}", flush=True)
    print(f"car link: {car_host}:{car_port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        link.stop()


if __name__ == "__main__":
    main()
