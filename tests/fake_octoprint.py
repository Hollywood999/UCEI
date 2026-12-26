"""A stand-in for OctoPrint for the tests: a small HTTP server on 127.0.0.1
that answers the REST calls sprayer_controller.py makes and plays a printer
that takes a little while to run a job. Nothing here talks to a real
machine. Every request is kept in `requests` for the tests to compare."""
import json
import os
import re
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


def parse_multipart(body, content_type):
    """{field: text} and {field: (filename, bytes)} of a multipart/form-data body."""
    m = re.search(r"boundary=([^;]+)", content_type or "")
    fields, files = {}, {}
    if not m:
        return fields, files
    boundary = b"--" + m.group(1).strip().strip('"').encode()
    for part in body.split(boundary):
        if part.startswith(b"\r\n"):      # only the line breaks that belong to the multipart frame are taken off,
            part = part[2:]               # so a file arrives byte for byte
        if part.endswith(b"\r\n"):
            part = part[:-2]
        if not part or part.strip(b"\r\n") == b"--":
            continue
        head, _, data = part.partition(b"\r\n\r\n")
        head = head.decode("utf-8", "replace")
        name = re.search(r'name="([^"]*)"', head)
        fname = re.search(r'filename="([^"]*)"', head)
        if not name:
            continue
        if fname:
            files[name.group(1)] = (fname.group(1), data)
        else:
            fields[name.group(1)] = data.decode("utf-8", "replace")
    return fields, files


class FakeOctoPrint:
    def __init__(self, api_key="TEST-KEY", job_seconds=1.2, serial_log=None):
        self.api_key = api_key
        self.job_seconds = job_seconds
        self.serial_log = serial_log          # path of the serial.log to write M119 replies into, or None
        self.lock = threading.RLock()
        self.requests = []                    # every request, in order
        self.commands = []                    # every G-code line received through api/printer/command
        self.state = "Operational"
        self.files = {}                       # name -> bytes
        self.selected = None
        self.job = None                       # the running/finished job
        self.hold_at = None                   # a job stops advancing at this fraction until released (tests)
        self.fail = {}                        # (method, path) -> [status, times left]: answer with an error
        self.on_job_start = []                # callbacks(name, bytes)
        self.on_job_end = []                  # callbacks(name, how)   how: "done" | "cancelled" | "error"
        self.switches = {"x_min": "open", "y_min": "open"}
        self._until = None                    # (time, next state) for timed transitions
        fake = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, *a):
                pass

            def _reply(self, status, obj=None):
                data = b"" if obj is None else json.dumps(obj).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                if data:
                    self.wfile.write(data)

            def do_GET(self):
                self._reply(*fake.handle("GET", self.path, self.headers, b""))

            def do_POST(self):
                n = int(self.headers.get("Content-Length") or 0)
                self._reply(*fake.handle("POST", self.path, self.headers, self.rfile.read(n) if n else b""))

        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)   # 127.0.0.1 only; the system picks a free port
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        self.url = f"http://127.0.0.1:{self.port}/"
        threading.Thread(target=self.httpd.serve_forever, daemon=True, name="fake-octoprint").start()

    def close(self):
        self.httpd.shutdown()
        self.httpd.server_close()

    # ---------- the pretend printer ----------
    def _advance(self):
        """Moves timed things forward; called with the lock held on every request."""
        now = time.time()
        if self._until and now >= self._until[0]:
            self.state, self._until = self._until[1], None
        j = self.job
        if j and j["active"] and self.state == "Printing":
            frac = (now - j["t0"] - j["paused_s"]) / max(j["seconds"], 1e-6)
            if self.hold_at is not None:
                frac = min(frac, self.hold_at)
            j["frac"] = max(j["frac"], min(1.0, frac))
            if j["frac"] >= 1.0:
                j["active"] = False
                self.state = "Operational"
                self._ended(j["name"], "done")

    def _ended(self, name, how):
        for cb in list(self.on_job_end):
            try:
                cb(name, how)
            except Exception:
                pass

    def release(self):
        """Lets a held job run on from where it is."""
        with self.lock:
            j = self.job
            if j and j["active"] and self.hold_at is not None:
                j["t0"] = time.time() - j["paused_s"] - j["frac"] * j["seconds"]
            self.hold_at = None

    def progress(self):
        with self.lock:
            self._advance()
            j = self.job
            return None if j is None else j["frac"]

    def flags(self):
        s = self.state
        return {"operational": s in ("Operational", "Printing", "Paused", "Cancelling", "Pausing"),
                "printing": s == "Printing", "paused": s == "Paused", "pausing": s == "Pausing",
                "cancelling": s == "Cancelling", "resuming": False, "finishing": False,
                "error": s.startswith("Error") or s.startswith("Offline after error"),
                "closedOrError": s in ("Closed", "Offline") or s.startswith("Error") or s.startswith("Offline after error"),
                "ready": s == "Operational", "sdReady": False}

    def handle(self, method, path, headers, body):
        ctype = headers.get("Content-Type") or ""
        entry = {"n": len(self.requests), "t": time.time(), "method": method, "path": path,
                 "key": headers.get("X-Api-Key"), "content_type": re.sub(r"boundary=.*", "boundary=*", ctype)}
        payload, fields, files = None, {}, {}
        if method == "POST":
            if ctype.startswith("multipart/form-data"):
                fields, files = parse_multipart(body, ctype)
                entry["form"] = fields
                # latin-1 keeps every byte, so the tests compare the uploaded files byte for byte
                entry["files"] = {k: {"filename": v[0], "text": v[1].decode("latin-1")} for k, v in files.items()}
            else:
                try:
                    payload = json.loads(body.decode("utf-8") or "null")
                except ValueError:
                    payload = None
                entry["json"] = payload
                entry["body"] = body.decode("latin-1")
        with self.lock:
            self._advance()
            entry["state_before"] = self.state
            self.requests.append(entry)
            status, obj = self._answer(method, path.split("?")[0], headers, payload, fields, files)
            entry["status"] = status
            return status, obj

    def _answer(self, method, path, headers, payload, fields, files):
        if headers.get("X-Api-Key") != self.api_key:
            return 403, {"error": "wrong API key"}
        f = self.fail.get((method, path))
        if f and f[1] > 0:
            f[1] -= 1
            return f[0], {"error": "injected by the test"}
        connected = self.state not in ("Closed", "Offline") and not self.state.startswith("Offline after error")
        if method == "GET" and path == "/api/connection":
            return 200, {"current": {"state": self.state, "port": "/dev/ttyTEST", "baudrate": 250000,
                                     "printerProfile": "_default"},
                         "options": {"ports": ["/dev/ttyTEST"], "baudrates": [250000, 115200]}}
        if method == "GET" and path == "/api/printer":
            if not connected:
                return 409, {"error": "Printer is not operational"}
            return 200, {"state": {"text": self.state, "flags": self.flags()}, "temperature": {}}
        if method == "GET" and path == "/api/job":
            j = self.job
            name = j["name"] if j else self.selected
            size = len(self.files.get(name, b"")) if name else None
            frac = j["frac"] if j else None
            return 200, {"job": {"file": {"name": name, "size": size, "origin": "local" if name else None}},
                         "progress": {"completion": None if frac is None else round(100.0 * frac, 4),
                                      "filepos": None if frac is None else int(round(frac * size)),
                                      "printTime": None if j is None else int(time.time() - j["t0"]),
                                      "printTimeLeft": None},
                         "state": self.state}
        if method == "POST" and path == "/api/printer/command":
            cmds = list((payload or {}).get("commands") or [])
            if not connected:
                return 409, {"error": "Printer is not operational"}
            self.commands += cmds
            if "M112" in cmds:
                j = self.job
                self.state = "Offline after error"
                if j and j["active"]:
                    j["active"] = False
                    self._ended(j["name"], "error")
            if "M119" in cmds and self.serial_log:
                os.makedirs(os.path.dirname(self.serial_log), exist_ok=True)
                stamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S") + ",000"
                with open(self.serial_log, "a") as fh:
                    fh.write(f"{stamp} - Send: M119\n{stamp} - Recv: Reporting endstop status\n")
                    for k, v in self.switches.items():
                        fh.write(f"{stamp} - Recv: {k}: {v}\n")
                    fh.write(f"{stamp} - Recv: ok\n")
            return 204, None
        if method == "POST" and path == "/api/connection":
            cmd = (payload or {}).get("command")
            if cmd == "connect":
                self.state, self._until = "Connecting", (time.time() + 0.4, "Operational")
                return 204, None
            if cmd == "disconnect":
                self.state, self._until = "Closed", None
                return 204, None
            return 400, {"error": "unknown command"}
        if method == "POST" and path == "/api/files/local":
            if "file" not in files:
                return 400, {"error": "no file"}
            name, data = files["file"]
            name = os.path.basename(name)
            if fields.get("select") == "true":
                if self.state != "Operational":
                    return 409, {"error": "cannot select a file while not operational or while printing"}
                self.selected = name
                self.job = None
            self.files[name] = data
            return 201, {"done": True, "files": {"local": {"name": name, "origin": "local"}}}
        if method == "POST" and path == "/api/job":
            cmd = (payload or {}).get("command")
            j = self.job
            if cmd == "start":
                if self.state != "Operational" or not self.selected:
                    return 409, {"error": "not operational or no file selected"}
                self.job = {"name": self.selected, "t0": time.time(), "seconds": self.job_seconds, "frac": 0.0,
                            "paused_s": 0.0, "paused_at": None, "active": True}
                self.state = "Printing"
                for cb in list(self.on_job_start):
                    try:
                        cb(self.selected, self.files[self.selected])
                    except Exception:
                        pass
                return 204, None
            if cmd == "cancel":
                if not (j and j["active"]):
                    return 409, {"error": "no job to cancel"}
                j["active"] = False
                self.state, self._until = "Cancelling", (time.time() + 0.7, "Operational")
                self._ended(j["name"], "cancelled")
                return 204, None
            if cmd == "pause":
                action = (payload or {}).get("action")
                if not (j and j["active"]):
                    return 409, {"error": "no job"}
                if action == "pause" and self.state == "Printing":
                    j["paused_at"] = time.time()
                    self.state = "Paused"
                elif action == "resume" and self.state == "Paused":
                    j["paused_s"] += time.time() - j["paused_at"]
                    self.state = "Printing"
                return 204, None
            return 400, {"error": "unknown command"}
        if method == "POST" and path == "/api/settings":
            return 200, {}
        return 404, {"error": "not found"}
