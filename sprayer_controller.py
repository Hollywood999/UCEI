import tkinter as tk
import customtkinter as ctk
from tkinter import ttk
from tkinter import messagebox as mb
import sys
import math
import logging
import webbrowser
import requests
import subprocess
import numpy as np
import serial
import time
import json
import os
import csv
import threading
import queue
from enum import Enum
from dataclasses import dataclass, asdict, fields
from datetime import datetime
from shapely.geometry import Polygon, LineString, Point
from shapely.affinity import rotate, translate

# =========================
# CONFIG
# =========================
CANVAS_W = 420
CANVAS_H = 420
SPRAYER_WIDTH = 2.5   # in millimeters; 2.5 is default for ucei sprayer
FEEDRATE = 1000  #default
OVERRUN = 0
NUM_PASSES = 1
PASS_DELAY_S = 5  # seconds to dwell/cool down between passes (DWELL block in write_gcode())
JOG_FEEDRATE = 1500  # mm/min used for manual jog moves (separate from the spray-path FEEDRATE)
BRUSH_ANGLE = 30  #in degrees
RECTANGLE = "Rectangle"
OVAL = "Oval"
SPIRAL = "Spiral"
ZIGZAG = "ZigZag"
CROSSHATCH = "Cross-Hatch"
OFFSET_RASTER = "Offset ZigZag"
ANGLED = "Angled Cross-Hatch"
ISOTROPIC = "Isotropic"
CIRCLE = "Circle"
CENTIMETERS = "cm"
MILLIMETERS = "mm"
INCHES = "in"
path_file = ""
CURRENT_X = 0.0
CURRENT_Y = 0.0
CURRENT_Z = 0.0
shape_to_draw = None

WORK_HOME_STATE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "work_home_state.json")


def _load_work_home():
    """Loads the work home saved by a previous session, so it's remembered
    across restarts by default. Falls back to (0.0, 0.0) if there's no saved
    state yet or it can't be read -- the "Current Work Home" button (jog
    panel) is still what sets it for the current session if the user wants
    a different one."""
    try:
        with open(WORK_HOME_STATE_PATH, "r") as f:
            data = json.load(f)
        return float(data.get("work_home_x", 0.0)), float(data.get("work_home_y", 0.0))
    except (OSError, ValueError, json.JSONDecodeError):
        return 0.0, 0.0


def _save_work_home(x, y):
    try:
        with open(WORK_HOME_STATE_PATH, "w") as f:
            json.dump({"work_home_x": x, "work_home_y": y}, f)
    except OSError as e:
        logger.error(f"Failed to save work home: {e}")


WORK_HOME_X, WORK_HOME_Y = _load_work_home()  # last position marked via the "Current Work Home" button, relative to physical (G28) home

def load_config():
    """Loads connection settings from config.json, which sits next to this
    script and is gitignored. Rotate the API key by editing that file directly."""
    config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json")
    with open(config_path, "r") as f:
        return json.load(f)

_config = load_config()
ARDUINO_PORT = _config["arduino_port"]
OCTOPRINT_PORT = _config["octoprint_port"]
OCTOPRINT_URL = _config["octoprint_url"]
API_KEY = _config["api_key"]

logging.basicConfig(level=logging.DEBUG, format='%(levelname)s: %(message)s')
logger = logging.getLogger()

_log_message_queue = queue.Queue()

class TextLogHandler(logging.Handler):
    """Writes log messages into a Tkinter Text widget. emit() runs on
    whichever thread logged the message -- the root logger is DEBUG-level, so
    urllib3's own per-request debug logging (fired from the OctoPrintClient
    background worker thread on every HTTP call) reaches this handler too, not
    just our own GUI-thread log calls. Tk widgets may only be touched from the
    main thread: touching one from another thread blocks that thread waiting
    for the main thread to service the cross-thread Tk call, while it's still
    holding this handler's logging lock -- and if the main thread happens to
    be mid-log at that exact moment (itself waiting on the same lock), both
    threads deadlock permanently (the whole window locks up). So emit() only
    ever queues the formatted message; drain_log_queue() (scheduled with
    root.after, like drain_octoprint_results()) is what actually touches the
    widget, always from the main thread."""
    def __init__(self, text_widget):
        super().__init__()
        self.text_widget = text_widget

    def emit(self, record):
        _log_message_queue.put(self.format(record))

    def drain(self):
        while True:
            try:
                msg = _log_message_queue.get_nowait()
            except queue.Empty:
                break
            self.text_widget.config(state="normal")
            self.text_widget.insert("end", msg + "\n")
            self.text_widget.see("end")
            self.text_widget.config(state="disabled")

# =========================
# OCTOPRINT CLIENT (background networking)
# =========================
# Every HTTP call to OctoPrint runs on a single background worker thread so the
# GUI never blocks on a network round-trip. Results/errors come back through
# result_queue, drained on the Tk main thread by drain_octoprint_results()
# (scheduled with root.after). Callbacks passed into the client's methods are
# only ever invoked from that drain loop, so they're safe to touch Tk widgets from.

class OctoPrintClient:
    def __init__(self, base_url, api_key, result_queue):
        self.base_url = base_url
        self.api_key = api_key
        self.result_queue = result_queue
        self._session = requests.Session()
        self._work_queue = queue.Queue()
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._worker.start()

    def _json_headers(self):
        return {"X-Api-Key": self.api_key, "Content-Type": "application/json"}

    def _run(self):
        while True:
            job = self._work_queue.get()
            if job is None:
                break
            func, on_success, on_error = job
            try:
                result = func()
            except Exception as exc:
                if on_error:
                    self.result_queue.put((on_error, exc))
                else:
                    logger.error(f"OctoPrintClient request failed: {exc}")
            else:
                if on_success:
                    self.result_queue.put((on_success, result))
            self._work_queue.task_done()

    def _submit(self, func, on_success=None, on_error=None):
        self._work_queue.put((func, on_success, on_error))

    def send_commands(self, commands, on_success=None, on_error=None):
        """POST api/printer/command with a list of G-code lines."""
        def _do():
            return self._session.post(
                f"{self.base_url}api/printer/command",
                headers=self._json_headers(),
                json={"commands": commands},
                timeout=10,
            )
        self._submit(_do, on_success, on_error)

    def send_emergency_stop(self, on_success=None, on_error=None):
        """POST M112 on its own dedicated thread, bypassing the shared work
        queue entirely so it can never be delayed by in-flight or queued
        requests. Uses a short (~2s) timeout and a plain module-level
        requests.post (not self._session) so it shares no state at all with
        whatever the worker thread is doing."""
        def _run_estop():
            try:
                response = requests.post(
                    f"{self.base_url}api/printer/command",
                    headers=self._json_headers(),
                    json={"commands": ["M112"]},
                    timeout=2,
                )
            except Exception as exc:
                if on_error:
                    self.result_queue.put((on_error, exc))
                else:
                    logger.error(f"M112 emergency send failed: {exc}")
            else:
                if on_success:
                    self.result_queue.put((on_success, response))
        threading.Thread(target=_run_estop, daemon=True).start()

    def connect_printer(self, port=None, on_success=None, on_error=None):
        """POST api/connection to (re)connect OctoPrint to the printer. Pass
        an explicit port to avoid OctoPrint silently landing on another
        configured port (e.g. its Virtual Printer) via autoconnect."""
        def _do():
            payload = {
                "command": "connect",
                "printer_profile": "_default",
                "save": True,
                "autoconnect": True,
            }
            if port:
                payload["port"] = port
            return self._session.post(
                f"{self.base_url}api/connection",
                headers=self._json_headers(),
                json=payload,
                timeout=10,
            )
        self._submit(_do, on_success, on_error)

    def disconnect_printer(self, on_success=None, on_error=None):
        """POST api/connection {"command": "disconnect"}."""
        def _do():
            return self._session.post(
                f"{self.base_url}api/connection",
                headers=self._json_headers(),
                json={"command": "disconnect"},
                timeout=10,
            )
        self._submit(_do, on_success, on_error)

    def start_job(self, on_success=None, on_error=None):
        """POST api/job {"command": "start"}."""
        def _do():
            return self._session.post(
                f"{self.base_url}api/job",
                headers=self._json_headers(),
                json={"command": "start"},
                timeout=10,
            )
        self._submit(_do, on_success, on_error)

    def cancel_job(self, on_success=None, on_error=None):
        """POST api/job {"command": "cancel"}."""
        def _do():
            return self._session.post(
                f"{self.base_url}api/job",
                headers=self._json_headers(),
                json={"command": "cancel"},
                timeout=10,
            )
        self._submit(_do, on_success, on_error)

    def pause_job(self, action="pause", on_success=None, on_error=None):
        """POST api/job {"command": "pause", "action": action} where action is
        'pause' or 'resume'."""
        def _do():
            return self._session.post(
                f"{self.base_url}api/job",
                headers=self._json_headers(),
                json={"command": "pause", "action": action},
                timeout=10,
            )
        self._submit(_do, on_success, on_error)

    def upload_file(self, filepath, select=True, print_now=False, on_success=None, on_error=None):
        """POST api/files/local with a local G-code file."""
        def _do():
            headers = {"X-Api-Key": self.api_key}
            payload = {"select": str(select).lower(), "print": str(print_now).lower()}
            with open(filepath, "rb") as fh:
                files = {"file": fh}
                return self._session.post(
                    f"{self.base_url}api/files/local",
                    headers=headers,
                    files=files,
                    data=payload,
                    timeout=30,
                )
        self._submit(_do, on_success, on_error)

    def get_job(self, on_success=None, on_error=None):
        """GET api/job."""
        def _do():
            return self._session.get(
                f"{self.base_url}api/job", headers=self._json_headers(), timeout=5
            )
        self._submit(_do, on_success, on_error)

    def get_printer(self, on_success=None, on_error=None):
        """GET api/printer (state.flags + temperatures). Returns HTTP 409 when
        OctoPrint has no active printer connection."""
        def _do():
            return self._session.get(
                f"{self.base_url}api/printer", headers=self._json_headers(), timeout=5
            )
        self._submit(_do, on_success, on_error)

    def get_connection(self, on_success=None, on_error=None):
        """GET api/connection."""
        def _do():
            return self._session.get(
                f"{self.base_url}api/connection", headers=self._json_headers(), timeout=5
            )
        self._submit(_do, on_success, on_error)


class MachineState(Enum):
    DISCONNECTED = "Disconnected"
    IDLE = "Idle"
    PRINTING = "Printing"
    PAUSED = "Paused"
    STOPPING = "Stopping"
    ESTOPPED = "E-Stopped"
    ERROR = "Error"


class MachineStateManager:
    """Polls OctoPrint every interval_ms on the background worker thread and
    derives a coarse MachineState from GET api/printer's boolean state.flags
    (operational/printing/paused/pausing/cancelling/error/closedOrError/ready).
    GET api/connection is used only to decide DISCONNECTED. Subscribers are
    notified on the Tk main thread whenever the state actually changes.

    ESTOPPED is never inferred from polling -- it is only ever set by
    trigger_estop() (called from the E-STOP control action) and only ever
    cleared by clear_estop() (called from the reset/reconnect flow). OctoPrint's
    error/closedOrError flags may corroborate an active ESTOPPED state in the
    debug log, but polling can never set or clear it on its own.
    """

    def __init__(self, client, debug=False):
        self.client = client
        self.state = MachineState.DISCONNECTED
        self._subscribers = []
        self._flags_subscribers = []
        self._estop_corroboration_subscribers = []
        self._progress_subscribers = []
        self._polling = False
        self._state_debug = debug
        self._estop_active = False
        self._last_connected = None  # None = haven't heard from api/connection yet
        self._last_flags = None

    def subscribe(self, callback):
        self._subscribers.append(callback)

    def subscribe_flags(self, callback):
        """callback(flags: dict|None) is invoked on the Tk main thread every
        time a fresh api/printer poll result lands, regardless of whether it
        caused a state transition. Used to observe raw flags (e.g.
        'cancelling') that a fast transition could otherwise skip between
        poll ticks -- state transitions alone aren't reliable enough to
        classify why a run ended."""
        self._flags_subscribers.append(callback)

    def subscribe_estop_corroboration(self, callback):
        """callback() is invoked on the Tk main thread each time polling
        observes the board reporting error/closedOrError while ESTOPPED is
        latched. Used only to confirm an emergency stop actually took effect;
        it never sets or clears ESTOPPED itself."""
        self._estop_corroboration_subscribers.append(callback)

    def subscribe_progress(self, callback):
        """callback(progress: dict|None) is invoked on the Tk main thread
        every time a fresh api/job poll result lands. progress has keys
        'completion' (percent, or None), 'filepos', and 'size' (any may be
        None). Purely a raw-data feed -- deciding what to do with it (e.g.
        retaining it only while PRINTING) is a GUI-level concern."""
        self._progress_subscribers.append(callback)

    def _set_state(self, new_state):
        if new_state == self.state:
            return
        old_state = self.state
        self.state = new_state
        if self._state_debug:
            logger.info(f"[state-debug] MachineState transition: {old_state.value} -> {new_state.value}")
        for cb in self._subscribers:
            cb(new_state)

    # ---- app-driven ESTOPPED latch (stubs for the E-STOP / reset flow) ----

    def trigger_estop(self):
        """Latch ESTOPPED. Call this from the E-STOP control action. Never
        called automatically from polling."""
        self._estop_active = True
        self._set_state(MachineState.ESTOPPED)

    def clear_estop(self):
        """Release the ESTOPPED latch. Call this from the reset/reconnect
        flow. The next poll cycle re-derives state normally from flags."""
        self._estop_active = False

    # ---- polling ----

    def start_polling(self, interval_ms=1000):
        self._polling = True
        self._poll_once(interval_ms)

    def stop_polling(self):
        self._polling = False

    def _poll_once(self, interval_ms):
        if not self._polling:
            return
        self.client.get_connection(on_success=self._on_connection, on_error=self._on_connection_error)
        self.client.get_printer(on_success=self._on_printer, on_error=self._on_printer_error)
        self.client.get_job(on_success=self._on_job_progress, on_error=self._on_job_progress_error)
        root.after(interval_ms, lambda: self._poll_once(interval_ms))

    @staticmethod
    def _extract_progress(data):
        progress = data.get("progress") or {}
        job = data.get("job") or {}
        file_info = job.get("file") or {}
        return {
            "completion": progress.get("completion"),
            "filepos": progress.get("filepos"),
            "size": file_info.get("size"),
        }

    def _on_job_progress(self, response):
        progress = None
        try:
            if response.status_code == 200:
                progress = self._extract_progress(response.json())
        except Exception:
            progress = None
        if self._state_debug:
            logger.info(f"[state-debug] api/job progress: {progress}")
        for cb in self._progress_subscribers:
            cb(progress)

    def _on_job_progress_error(self, exc):
        if self._state_debug:
            logger.info(f"[state-debug] api/job poll error: {exc}")
        for cb in self._progress_subscribers:
            cb(None)

    def _on_connection(self, response):
        raw = None
        connected = False
        try:
            if response.status_code == 200:
                raw = response.json()
                # "Closed"/"Offline" are OctoPrint's documented states for no
                # active serial connection; anything else counts as connected.
                state_text = raw.get("current", {}).get("state", "")
                connected = state_text not in ("Closed", "Offline", "")
        except Exception:
            connected = False
        self._last_connected = connected
        if self._state_debug:
            logger.info(f"[state-debug] api/connection: connected={connected} raw={raw}")
        self._recompute()

    def _on_connection_error(self, exc):
        self._last_connected = False
        if self._state_debug:
            logger.info(f"[state-debug] api/connection poll error: {exc}")
        self._recompute()

    def _on_printer(self, response):
        flags = None
        try:
            if response.status_code == 200:
                flags = response.json().get("state", {}).get("flags", {})
            # 409 = OctoPrint has no active printer connection; leave flags=None.
        except Exception:
            flags = None
        self._last_flags = flags
        if self._state_debug:
            logger.info(f"[state-debug] api/printer: status={response.status_code} flags={flags}")
        for cb in self._flags_subscribers:
            cb(flags)
        self._recompute()

    def _on_printer_error(self, exc):
        self._last_flags = None
        if self._state_debug:
            logger.info(f"[state-debug] api/printer poll error: {exc}")
        for cb in self._flags_subscribers:
            cb(None)
        self._recompute()

    def _recompute(self):
        if self._estop_active:
            # Latched: never set/clear ESTOPPED here. Corroborating error/
            # closedOrError flags are reported to subscribers (used to confirm
            # M112 actually took effect) every poll it's observed -- harmless
            # to report repeatedly since request_close() is itself gated.
            corroborated = bool(self._last_flags and (
                self._last_flags.get("error") or self._last_flags.get("closedOrError")
            ))
            if self._state_debug:
                logger.info(f"[state-debug] ESTOPPED latched; connected={self._last_connected} "
                            f"flags={self._last_flags} corroborated={corroborated}")
            if corroborated:
                for cb in self._estop_corroboration_subscribers:
                    cb()
            return

        if self._last_connected is False:
            self._set_state(MachineState.DISCONNECTED)
            return
        if self._last_connected is None:
            return  # haven't heard from api/connection yet this session

        flags = self._last_flags
        if not flags:
            # Connected per api/connection, but api/printer has no flags yet
            # (e.g. a transient 409 right after connect/disconnect).
            self._set_state(MachineState.DISCONNECTED)
            return

        if flags.get("closedOrError") or flags.get("error"):
            self._set_state(MachineState.ERROR)
        elif flags.get("cancelling"):
            self._set_state(MachineState.STOPPING)
        elif flags.get("paused"):
            self._set_state(MachineState.PAUSED)
        elif flags.get("pausing") or flags.get("resuming"):
            # Transient, same as cancelling: the machine is between states.
            self._set_state(MachineState.STOPPING)
        elif flags.get("printing"):
            self._set_state(MachineState.PRINTING)
        elif flags.get("operational"):
            self._set_state(MachineState.IDLE)
        else:
            self._set_state(MachineState.DISCONNECTED)


MAX_DRAIN_PER_TICK = 20  # caps how many queued OctoPrint results drain_octoprint_results() processes per tick

result_queue = queue.Queue()
octoprint_client = OctoPrintClient(OCTOPRINT_URL, API_KEY, result_queue)
STATE_DEBUG = "--state-debug" in sys.argv
machine_state = MachineStateManager(octoprint_client, debug=STATE_DEBUG)

# ---- run-finished events ----
# Evidence accumulates independently and order-agnostically as it's observed
# (E-STOP pressed, Stop Print clicked, a cancelling flag seen, an error/
# disconnect observed, progress readings) -- see _fresh_run_evidence(). Every
# close trigger just records its evidence and calls request_close(); that is
# the single entry point that runs the confirmatory api/job fetch and the
# _classify_and_finalize() precedence exactly once per run (via the
# _run_active/_close_requested gate below), regardless of which trigger
# calls it first or what order the evidence arrived in.
run_finished_subscribers = []
_run_active = False        # True from Start Print success until the run is fully closed
_close_requested = False   # True from the first request_close() call until closed; guards the confirmatory fetch
COMPLETION_THRESHOLD_PERCENT = 99.5

def _fresh_run_evidence():
    return {
        'estop_latched': False,
        'gui_stop_requested': False,
        'cancelling_observed': False,
        'error_or_disconnect_observed': False,
        'last_known_progress': None,    # retained while PRINTING, from each api/job poll
        'close_time_progress': None,    # populated once by request_close()'s confirmatory fetch
    }

_run_evidence = _fresh_run_evidence()

def subscribe_run_finished(callback):
    """callback(record: dict) is invoked on the Tk main thread when a print
    run ends. record has keys 'reason' (one of 'completed', 'user_stop',
    'emergency_stop', 'external_cancel', 'error') and
    'last_known_completion_percent' (float or None)."""
    run_finished_subscribers.append(callback)

def request_close():
    """Single entry point for every close trigger. Safe to call multiple
    times, from any evidence source, in any order -- only the first call
    after a run starts does anything: it makes one confirmatory api/job
    fetch (falling back to the last-known progress if that fetch is
    unusable) and then classifies via _classify_and_finalize()."""
    global _close_requested
    if not _run_active:
        if _run_evidence.get('estop_latched'):
            # E-STOP with no active run: nothing to close and no record to
            # attach it to, but this must never go silent.
            logger.info("E-STOP confirmed delivered (no active print run to close).")
        return
    if _close_requested:
        return
    _close_requested = True

    def _on_success(response):
        raw = None
        progress = None
        try:
            if response.status_code == 200:
                raw = response.json()
                progress = MachineStateManager._extract_progress(raw)
        except Exception:
            raw = None
            progress = None
        if STATE_DEBUG:
            logger.info(f"[state-debug] close-time api/job raw payload: {raw}")
        if not progress or (progress.get("completion") is None and progress.get("filepos") is None):
            progress = _run_evidence.get('last_known_progress')
            if STATE_DEBUG:
                logger.info(f"[state-debug] close-time fetch had no usable progress; falling back to last-known: {progress}")
        _run_evidence['close_time_progress'] = progress
        _classify_and_finalize()

    def _on_error(exc):
        logger.debug(f"Confirmatory api/job fetch failed: {exc}; using last-known progress.")
        _run_evidence['close_time_progress'] = _run_evidence.get('last_known_progress')
        _classify_and_finalize()

    octoprint_client.get_job(on_success=_on_success, on_error=_on_error)

def _classify_and_finalize():
    """Fixed precedence -- direct observation always outranks progress
    inference:
      1. estop_latched              -> emergency_stop
      2. gui_stop_requested          -> user_stop
      3. cancelling_observed         -> external_cancel
      4. error_or_disconnect_observed -> error
      5. otherwise, progress >= threshold -> completed, else external_cancel
    Only reached once _run_active is guaranteed True and close_time_progress
    has been populated (by the fetch or its fallback)."""
    global _run_active
    progress = _run_evidence.get('close_time_progress')
    completion_percent = progress.get("completion") if progress else None

    if _run_evidence.get('estop_latched'):
        reason = "emergency_stop"
    elif _run_evidence.get('gui_stop_requested'):
        reason = "user_stop"
    elif _run_evidence.get('cancelling_observed'):
        reason = "external_cancel"
    elif _run_evidence.get('error_or_disconnect_observed'):
        reason = "error"
    elif _progress_indicates_completion(progress):
        reason = "completed"
    else:
        reason = "external_cancel"

    _run_active = False
    record = {"reason": reason, "last_known_completion_percent": completion_percent}
    logger.info(f"Run finished: reason={reason} last_known_completion_percent={completion_percent}")

    if reason == "completed":
        # Belt-and-suspenders only for this path: user_stop/emergency_stop
        # each zero the servo directly themselves elsewhere, and an external
        # cancel is already covered by OctoPrint's afterPrintCancelled script.
        octoprint_client.send_commands(["M280 P0 S0"], on_success=_on_completion_servo_zero, on_error=_on_completion_servo_zero_error)

    for cb in run_finished_subscribers:
        cb(record)


def drain_octoprint_results():
    """Delivers OctoPrintClient results to their callbacks on the Tk main
    thread. Scheduled with root.after once root exists. Capped per call so
    that if OctoPrint is slow/unresponsive and a backlog builds up in
    result_queue, it drains gradually across ticks instead of processing a
    huge burst in one shot -- an unbounded burst here would still block the
    Tk event loop for however long that burst takes to process, even though
    the network calls themselves run on a background thread."""
    processed = 0
    while processed < MAX_DRAIN_PER_TICK:
        try:
            callback, payload = result_queue.get_nowait()
        except queue.Empty:
            break
        try:
            callback(payload)
        except Exception:
            logger.exception("Error handling OctoPrint result callback")
        processed += 1
    root.after(100, drain_octoprint_results)

# =========================
# PATH GENERATORS
# =========================
def spiral_paths(poly, spacing):
    paths = []
    p = poly
    while p.area > spacing**2:
        paths.append(list(p.exterior.coords))
        p = p.buffer(-spacing)
        if p.is_empty:
            break
    return paths


def raster_paths_xdir(poly, spacing, overrun=None):  #used for crosshatch to fix overrun
    global OVERRUN
    if overrun is None:
        overrun = OVERRUN

    minx, miny, maxx, maxy = poly.bounds
    paths = []
    direction = 1
    for y in np.arange(miny, maxy, spacing):
        line = LineString([(minx, y), (maxx-spacing, y)])
        clipped = line.intersection(poly)

        if clipped.is_empty:
            continue

        segments = []
        if clipped.geom_type == "MultiLineString":
            segments = list(clipped)
        else:
            segments = [clipped]


        for seg in segments:
            coords = list(seg.coords)
            if len(coords) < 2:
                continue
            

            if direction < 0:
                coords = coords[::-1]


            # ---- EXTEND SEGMENT ----
            x1, y1 = coords[0]
            x2, y2 = coords[-1]

            dx = x2 - x1
            dy = y2 - y1
            length = np.hypot(dx, dy)

            if length == 0:
                continue

            ux = dx / length

            # extend both ends
            x1_ext = x1 - ux * overrun
            x2_ext = x2 + ux * overrun

            paths.append([(x1_ext, y1), (x2_ext, y2)])

        direction *= -1
    return paths


def raster_paths_ydir(poly, spacing, overrun=None):  #used for crosshatch - overrun is asymmetrical in default function because of rotation
    global OVERRUN
    if overrun is None:
        overrun = OVERRUN

    minx, miny, maxx, maxy = poly.bounds
    paths = []
    direction = 1
    for x in np.arange(minx, maxx, spacing):
        line = LineString([(x, miny), (x, maxy-spacing)])
        clipped = line.intersection(poly)

        if clipped.is_empty:
            continue

        segments = []
        if clipped.geom_type == "MultiLineString":
            segments = list(clipped)
        else:
            segments = [clipped]


        for seg in segments:
            coords = list(seg.coords)
            if len(coords) < 2:
                continue
            

            if direction < 0:
                coords = coords[::-1]


            # ---- EXTEND SEGMENT ----
            x1, y1 = coords[0]
            x2, y2 = coords[-1]

            dx = x2 - x1
            dy = y2 - y1
            length = np.hypot(dx, dy)

            if length == 0:
                continue

            uy = dy / length

            # extend both ends
            y1_ext = y1 - uy * overrun
            y2_ext = y2 + uy * overrun

            paths.append([(x1, y1_ext), (x2, y2_ext)])

        direction *= -1
    return paths


def raster_paths(poly, spacing, overrun=None):
    global OVERRUN
    if overrun is None:
        overrun = OVERRUN

    minx, miny, maxx, maxy = poly.bounds
    paths = []
    direction = 1
    for y in np.arange(miny, maxy, spacing):
        line = LineString([(minx, y), (maxx, y)])
        print("line string: ",line)
        clipped = line.intersection(poly)
        print("clipped: ",clipped)

        if clipped.is_empty:
            print("clip empty")
            continue

        segments = []
        if clipped.geom_type == "MultiLineString":
            segments = list(clipped)
        else:
            segments = [clipped]
        
        print("segments: ",segments)

        for seg in segments:
            coords = list(seg.coords)
            print("coords1: ", coords)
            
            if len(coords) < 2:
                continue
            
            if direction < 0:
                coords = coords[::-1]
            
            print("direction: ", direction)
            print("coords: ", coords)

            # ---- EXTEND SEGMENT ----
            x1, y1 = coords[0]
            x2, y2 = coords[-1]
            
            print(x1, y1)
            print(x2, y2)

            dx = x2 - x1
            dy = y2 - y1
            length = np.hypot(dx, dy)
            
            print("dx: ", dx)
            print("dy: ", dy)
            print("length: ", length)

            if length == 0:
                continue

            ux = dx / length
            uy = dy / length
            
            ## TESTING
            #x1_ext = x1 - OVERRUN      
            #y1_ext = y1 - OVERRUN
            #x2_ext = x2 + OVERRUN
            #y2_ext = y2 + OVERRUN

            # extend both ends
            x1_ext = x1 - (ux * overrun)      
            y1_ext = y1 - (uy * overrun) 
            x2_ext = x2 + (ux * overrun) 
            y2_ext = y2 + (uy * overrun) 
            
            print("x1, y1_ext: ", x1_ext, y1_ext)
            print("x2, y2_ext: ", x2_ext, y2_ext)
            

            paths.append([(x1_ext, y1_ext), (x2_ext, y2_ext)])

        direction *= -1
        
        
    # 1. Create a line exactly at the top boundary
    top_line = LineString([(minx, maxy), (maxx, maxy)])
    clipped_top = top_line.intersection(poly)

    if not clipped_top.is_empty:
        top_segments = [clipped_top] if clipped_top.geom_type != "MultiLineString" else list(clipped_top)
       
        for seg in top_segments:
            coords = list(seg.coords)
            if len(coords) >= 2:
                x1, y1 = coords[0]
                x2, y2 = coords[-1]
               
                # Apply the same exact vector and overrun math
                dx = x2 - x1
                dy = y2 - y1
                length = np.hypot(dx, dy)
               
                if length > 0:
                    ux = dx / length
                    uy = dy / length
                   
                    x1_ext = x1 - ux * overrun
                    y1_ext = y1 - uy * overrun
                    x2_ext = x2 + ux * overrun
                    y2_ext = y2 + uy * overrun
                   
                    top_path = [(x1_ext, y1_ext), (x2_ext, y2_ext)]
                   
                    # Respect the zigzag direction
                    if direction < 0:
                        top_path = top_path[::-1]
                       
                    paths.append(top_path)
                   
        direction *= -1
        
    return paths

def offset_raster_path(poly, spacing, numofpasses=1):
    all_paths = []
    print(numofpasses)
    for i in np.arange(0, spacing, spacing/numofpasses):
        print("I: ", i)
        rot = translate(poly, xoff=0, yoff=i)
        
        raster = raster_paths_xdir(rot, spacing)

        for path in raster:
            restored = []
            for x, y in path:
                p_final = Point(x, y)

                restored.append(p_final.coords[0])
            if len(restored) >= 2:
                all_paths.append(restored)
        if i < numofpasses - 1:
                original_paths.append("DWELL")
    return all_paths


def isotropic_paths(poly, spacing):
    """
    Combines Standard (0, 90) and Angled (45, 135) for 
    maximum coating uniformity.
    """
    all_paths = []
    # This combines both sets of angles into one list of G-code paths
    for angle in [0, 90, 45, 135]:
        # safe_poly = poly.buffer(spacing)
        rot = rotate(poly, angle, origin='centroid')   #rotates the spray angle

        #offsets the angled pattern to help reduce intersections
        # if angle in [45, 135]:
        #     rot = translate(rot, xoff=spacing/2, yoff=spacing/2)  

        raster = raster_paths(rot, spacing)

        for path in raster:
            restored = []
            for x, y in path:
                # if angle in [45, 135]:
                #     p = translate(Point(x, y), xoff=-spacing/2, yoff=-spacing/2) #shifts offset back to 0
                # else:
                #     p = Point(x, y)

                p_final = rotate(Point(x, y), -angle, origin=poly.centroid)
                restored.append(p_final.coords[0])
            if len(restored) >= 2:
                all_paths.append(restored)
        
        #after spraying at 0 and 90 degrees, we want to wait 3o seconds before spraying angled patterns
        if angle == 90:
            all_paths.append("DWELL")  
    return all_paths

def crosshatch_paths(poly, spacing):
    all_paths = []
    
    # ~ fixed_origin = poly.centroid
    
    # ~ for angle in [0, 90]:
        # ~ rot = rotate(poly, angle, origin=fixed_origin)
        # ~ raster = raster_paths(rot, spacing)

        # ~ for path in raster:
            # ~ restored = []
            # ~ for x, y in path:
                # ~ p = rotate(Point(x, y), -angle, origin=fixed_origin)
                # ~ restored.append(p.coords[0])
            # ~ if len(restored) >= 2:
                # ~ all_paths.append(restored)

    horizontal_lines = raster_paths_xdir(poly, spacing, overrun=10)
    vertical_lines = raster_paths_ydir(poly, spacing, overrun=10)

    all_paths=horizontal_lines+vertical_lines

    return all_paths

def angled_crosshatch_paths(poly, spacing):
    all_paths = []
    for angle in [45, 135]:
        rot = rotate(poly, angle, origin='centroid')
        raster = raster_paths(rot, spacing)

        for path in raster:
            restored = []
            for x, y in path:
                p = rotate(Point(x, y), -angle, origin=poly.centroid)
                restored.append(p.coords[0])
            if len(restored) >= 2:
                all_paths.append(restored)

    return all_paths


def metric_to_mm_converter(value, metric): # converts metric to mm
    numeric_value = float(value)
    if metric == CENTIMETERS:
        scale_factor = 10
    elif metric == INCHES:
        scale_factor = 25.4
    elif metric == MILLIMETERS:
        scale_factor = 1.0
    else:
        scale_factor = 1.0
    mm = numeric_value * scale_factor
    return mm

# =========================
# CANVAS VIEWPORT + LIVE PATH RENDERING
# =========================
# Single source of truth for everything drawn is the machine-coordinate (mm)
# path -- original_paths / the byte-offset segment index write_gcode() builds.
# All rendering goes through Viewport.to_px(); nothing scales canvas items or
# keeps a second, separately-scaled copy of the path for display.

GRID_STEPS_MM = [1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000]
MIN_VIEWPORT_SCALE = 0.05   # px per mm -- furthest zoom out
MAX_VIEWPORT_SCALE = 60.0   # px per mm -- furthest zoom in
GRID_COLOR = "#e0e0e0"
GRID_AXIS_COLOR = "#b0b0b0"
PLANNED_PATH_COLOR = "#a0a0a0"
COMPLETED_PATH_COLOR = "#2ecc71"
HOME_MARKER_COLOR = "#1f6feb"
HEAD_MARKER_COLOR = "#e74c3c"
HOME_MARKER_RADIUS_PX = 6
CROSSHAIR_SIZE_PX = 8
HEAD_ANIMATION_INTERVAL_MS = 100  # 10Hz
PAN_REDRAW_MIN_INTERVAL_S = 1.0 / 30  # throttles full redraws during a drag


def _pick_grid_spacing_mm(scale, target_px=60):
    """Picks a 'nice' grid spacing (mm) so on-screen grid lines land roughly
    target_px apart regardless of zoom level."""
    for step in GRID_STEPS_MM:
        if step * scale >= target_px:
            return step
    return GRID_STEPS_MM[-1]


class Viewport:
    """Maps machine-space mm coordinates to canvas pixel coordinates. Owns
    scale (px per mm) and pan (the mm point rendered at the canvas center).
    The y-axis is flipped so machine +Y renders upward on screen, matching
    how the physical gantry's Y axis is normally pictured."""

    def __init__(self, canvas_width, canvas_height):
        self.canvas_width = canvas_width
        self.canvas_height = canvas_height
        self.scale = 1.0
        self.pan_x = 0.0
        self.pan_y = 0.0

    def resize(self, canvas_width, canvas_height):
        self.canvas_width = canvas_width
        self.canvas_height = canvas_height

    def to_px(self, x_mm, y_mm):
        px = self.canvas_width / 2 + (x_mm - self.pan_x) * self.scale
        py = self.canvas_height / 2 - (y_mm - self.pan_y) * self.scale
        return px, py

    def to_mm(self, px, py):
        x_mm = (px - self.canvas_width / 2) / self.scale + self.pan_x
        y_mm = (self.canvas_height / 2 - py) / self.scale + self.pan_y
        return x_mm, y_mm

    def zoom_at(self, px, py, factor):
        """Zooms by factor, keeping the mm point currently under (px, py)
        fixed on screen -- i.e. zoom centered on the cursor."""
        mx, my = self.to_mm(px, py)
        new_scale = max(MIN_VIEWPORT_SCALE, min(MAX_VIEWPORT_SCALE, self.scale * factor))
        if new_scale == self.scale:
            return
        self.scale = new_scale
        self.pan_x = mx - (px - self.canvas_width / 2) / self.scale
        self.pan_y = my - (self.canvas_height / 2 - py) / self.scale

    def pan_by_px(self, dpx, dpy):
        self.pan_x -= dpx / self.scale
        self.pan_y += dpy / self.scale

    def fit(self, bounds, margin_mm=10.0):
        """bounds = (minx, miny, maxx, maxy) in mm."""
        minx, miny, maxx, maxy = bounds
        width_mm = max(maxx - minx, 1e-6) + 2 * margin_mm
        height_mm = max(maxy - miny, 1e-6) + 2 * margin_mm
        scale_x = self.canvas_width / width_mm
        scale_y = self.canvas_height / height_mm
        self.scale = max(MIN_VIEWPORT_SCALE, min(MAX_VIEWPORT_SCALE, min(scale_x, scale_y)))
        self.pan_x = (minx + maxx) / 2
        self.pan_y = (miny + maxy) / 2

    def visible_mm_bounds(self):
        """(minx, miny, maxx, maxy) mm currently visible on screen."""
        x0, y0 = self.to_mm(0, self.canvas_height)
        x1, y1 = self.to_mm(self.canvas_width, 0)
        return (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))


class PathViewer:
    """Owns the live canvas rendering of the planned/completed spray path.
    Canvas items are created once and then repositioned/recolored in place
    (canvas.coords()/canvas.itemconfig()) -- nothing is ever wiped with
    canvas.delete("all"). Zoom/pan/resize/regenerate trigger a full
    reposition of every item from the Viewport transform; printing-progress
    updates (mark_progress/animate_tick) touch only the head marker, the
    current in-progress segment's overlay, and whichever segments just
    finished -- never a full redraw."""

    def __init__(self, canvas):
        self.canvas = canvas
        self.viewport = Viewport(canvas.winfo_reqwidth() or 1, canvas.winfo_reqheight() or 1)

        self._grid_line_ids = []
        self._home_marker_id = None
        self._home_label_id = None
        self._shape_id = None
        self._shape_item_kind = None
        self._shape_type = None
        self._shape_mm_bounds = None

        self._segments = []       # [{'start_xy','end_xy','byte_start','byte_end'}, ...]
        self._segment_ids = []    # one line item per segment, index-aligned
        self._completed_up_to = -1

        self._current_segment_idx = None
        self._current_segment_frac = 0.0
        self._current_segment_done_id = None
        self._current_segment_pending_id = None

        self._head_marker_ids = []
        self._target_head_xy = None
        self._displayed_head_xy = None

        self._drag_start = None
        self._last_pan_redraw = 0.0

        canvas.bind("<Configure>", self._on_resize)
        canvas.bind("<MouseWheel>", self._on_wheel)          # Windows/Mac
        canvas.bind("<Button-4>", self._on_wheel_linux_up)   # X11 scroll up
        canvas.bind("<Button-5>", self._on_wheel_linux_down)  # X11 scroll down
        canvas.bind("<ButtonPress-1>", self._on_drag_start)
        canvas.bind("<B1-Motion>", self._on_drag_motion)
        canvas.bind("<ButtonRelease-1>", self._on_drag_end)

    # ---- data in ----

    def set_shape(self, shape_type, mm_bounds):
        self._shape_type = shape_type
        self._shape_mm_bounds = mm_bounds

    def set_planned_path(self, segments):
        """segments: list of {'start_xy', 'end_xy'} dicts in machine-space mm,
        optionally with 'byte_start'/'byte_end' (present once write_gcode()
        has run; None for the interactive preview shown before that)."""
        self._segments = list(segments)
        self._completed_up_to = -1
        self._current_segment_idx = None
        self._current_segment_frac = 0.0
        self._target_head_xy = None
        self._displayed_head_xy = None
        self._rebuild_segment_items()

    def attach_byte_offsets(self, byte_tagged_segments):
        """Merges byte_start/byte_end into the already-drawn segments from the
        preview set_planned_path() just built, in place -- no canvas items are
        touched. write_gcode() writes the exact same geometry set_planned_path()
        was just called with (just with byte offsets added), so a second full
        delete+recreate of every segment item is pure waste; that's cheap for a
        handful of segments but adds up to a real, visible stall on a Pi for the
        thousands of line segments a dense raster/spiral fill can produce."""
        if len(byte_tagged_segments) != len(self._segments):
            # Geometry actually differs from what's currently drawn (e.g. a
            # multi-pass job, where write_gcode()'s DWELL segments make this
            # list longer than the pre-write preview's) -- fall back to a full
            # rebuild rather than mis-align offsets to the wrong segments.
            # set_planned_path() only creates the new canvas items at (0,0,0,0)
            # -- redraw_full() is what actually positions them -- so it must
            # be called here too, or the path silently renders invisible.
            self.set_planned_path(byte_tagged_segments)
            self.redraw_full(refit=True)
            return
        for seg, tagged in zip(self._segments, byte_tagged_segments):
            seg["byte_start"] = tagged["byte_start"]
            seg["byte_end"] = tagged["byte_end"]

    # ---- full redraw (zoom / pan / resize / regenerate only) ----

    def redraw_full(self, refit=False):
        if refit:
            bounds = self._current_bounds()
            if bounds is not None:
                self.viewport.fit(bounds)
        self._draw_grid()
        self._draw_home_marker()
        self._draw_shape()
        self._reposition_segment_items()
        if self._current_segment_idx is not None:
            self._redraw_current_segment_overlay()
        head_xy = self._displayed_head_xy or (0.0, 0.0)
        self._draw_head_marker(*head_xy)

    def fit_view(self):
        self.redraw_full(refit=True)

    def _current_bounds(self):
        xs, ys = [0.0], [0.0]  # always include machine home so Fit never excludes it
        if self._shape_mm_bounds:
            x0, y0, x1, y1 = self._shape_mm_bounds
            xs += [x0, x1]
            ys += [y0, y1]
        for seg in self._segments:
            sx, sy = seg["start_xy"]
            ex, ey = seg["end_xy"]
            xs += [sx, ex]
            ys += [sy, ey]
        if len(xs) <= 1 and len(ys) <= 1:
            return None
        return (min(xs), min(ys), max(xs), max(ys))

    def _draw_grid(self):
        for item_id in self._grid_line_ids:
            self.canvas.delete(item_id)
        self._grid_line_ids = []
        minx, miny, maxx, maxy = self.viewport.visible_mm_bounds()
        spacing = _pick_grid_spacing_mm(self.viewport.scale)

        x = math.floor(minx / spacing) * spacing
        while x <= maxx:
            p0 = self.viewport.to_px(x, miny)
            p1 = self.viewport.to_px(x, maxy)
            color = GRID_AXIS_COLOR if abs(x) < 1e-6 else GRID_COLOR
            self._grid_line_ids.append(self.canvas.create_line(p0[0], p0[1], p1[0], p1[1], fill=color, tags="grid"))
            x += spacing

        y = math.floor(miny / spacing) * spacing
        while y <= maxy:
            p0 = self.viewport.to_px(minx, y)
            p1 = self.viewport.to_px(maxx, y)
            color = GRID_AXIS_COLOR if abs(y) < 1e-6 else GRID_COLOR
            self._grid_line_ids.append(self.canvas.create_line(p0[0], p0[1], p1[0], p1[1], fill=color, tags="grid"))
            y += spacing

        self.canvas.tag_lower("grid")

    def _draw_home_marker(self):
        px, py = self.viewport.to_px(0.0, 0.0)
        r = HOME_MARKER_RADIUS_PX
        if self._home_marker_id is None:
            self._home_marker_id = self.canvas.create_oval(
                px - r, py - r, px + r, py + r, outline=HOME_MARKER_COLOR, width=2, tags="home")
            self._home_label_id = self.canvas.create_text(
                px + r + 4, py, text="Home", fill=HOME_MARKER_COLOR, anchor="w", tags="home")
        else:
            self.canvas.coords(self._home_marker_id, px - r, py - r, px + r, py + r)
            self.canvas.coords(self._home_label_id, px + r + 4, py)

    def _draw_shape(self):
        if self._shape_mm_bounds is None:
            return
        x0, y0, x1, y1 = self._shape_mm_bounds
        wanted_kind = "oval" if self._shape_type == CIRCLE else "polygon"
        if self._shape_id is not None and self._shape_item_kind != wanted_kind:
            self.canvas.delete(self._shape_id)
            self._shape_id = None

        if wanted_kind == "oval":
            p0 = self.viewport.to_px(x0, y0)
            p1 = self.viewport.to_px(x1, y1)
            coords = (min(p0[0], p1[0]), min(p0[1], p1[1]), max(p0[0], p1[0]), max(p0[1], p1[1]))
            if self._shape_id is None:
                self._shape_id = self.canvas.create_oval(*coords, outline="black", tags="shape")
                self._shape_item_kind = "oval"
            else:
                self.canvas.coords(self._shape_id, *coords)
        else:
            px_coords = []
            for cx, cy in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]:
                px_coords.extend(self.viewport.to_px(cx, cy))
            if self._shape_id is None:
                self._shape_id = self.canvas.create_polygon(*px_coords, outline="black", fill="", tags="shape")
                self._shape_item_kind = "polygon"
            else:
                self.canvas.coords(self._shape_id, *px_coords)

    def _rebuild_segment_items(self):
        # Only happens on set_planned_path (i.e., on regenerate) -- never per
        # animation frame -- so a full delete+recreate here is fine.
        for item_id in self._segment_ids:
            self.canvas.delete(item_id)
        self._segment_ids = [
            self.canvas.create_line(0, 0, 0, 0, fill=PLANNED_PATH_COLOR, width=2, tags="planned_segment")
            for _ in self._segments
        ]
        if self._current_segment_done_id is None:
            self._current_segment_done_id = self.canvas.create_line(
                0, 0, 0, 0, fill=COMPLETED_PATH_COLOR, width=2, tags="current_segment")
            self._current_segment_pending_id = self.canvas.create_line(
                0, 0, 0, 0, fill=PLANNED_PATH_COLOR, width=2, tags="current_segment")
        self.canvas.tag_raise("current_segment")
        self.canvas.tag_raise("head_marker")

    def _reposition_segment_items(self):
        for i, seg in enumerate(self._segments):
            if i >= len(self._segment_ids):
                continue
            p0 = self.viewport.to_px(*seg["start_xy"])
            p1 = self.viewport.to_px(*seg["end_xy"])
            self.canvas.coords(self._segment_ids[i], *p0, *p1)

    def _set_segment_color(self, i, color):
        if 0 <= i < len(self._segment_ids):
            self.canvas.itemconfig(self._segment_ids[i], fill=color)

    # ---- progress-driven updates (no full redraw) ----

    def set_head_target(self, x_mm, y_mm):
        """Drives the head marker directly from a known machine position
        (jogging, homing) rather than from filepos -- used whenever the
        machine isn't actively running a job."""
        self._target_head_xy = (x_mm, y_mm)

    def get_head_target(self):
        """Current interpolated machine-space (x, y) target, or None if
        nothing has driven it yet. Used to keep the X/Y textual readout in
        sync with print progress, not just jogging."""
        return self._target_head_xy

    def _find_segment_index(self, filepos):
        for i, seg in enumerate(self._segments):
            byte_end = seg.get("byte_end")
            if byte_end is not None and filepos < byte_end:
                return i
        return (len(self._segments) - 1) if self._segments else None

    def mark_progress(self, filepos):
        """Called from the OctoPrint progress-poll subscriber while PRINTING.
        Maps filepos to a segment + fractional position within it, recolors any segments
        that finished since the last call, and updates the target the head
        marker animates toward."""
        if filepos is None or not self._segments:
            return
        idx = self._find_segment_index(filepos)
        if idx is None:
            return

        if idx > self._completed_up_to:
            for i in range(self._completed_up_to + 1, idx):
                self._set_segment_color(i, COMPLETED_PATH_COLOR)
            self._completed_up_to = idx - 1

        seg = self._segments[idx]
        byte_start, byte_end = seg.get("byte_start"), seg.get("byte_end")
        if byte_start is None or byte_end is None or byte_end <= byte_start:
            frac = 0.0
        else:
            frac = max(0.0, min(1.0, (filepos - byte_start) / (byte_end - byte_start)))

        sx, sy = seg["start_xy"]
        ex, ey = seg["end_xy"]
        self._target_head_xy = (sx + (ex - sx) * frac, sy + (ey - sy) * frac)
        self._current_segment_idx = idx
        self._current_segment_frac = frac
        self._redraw_current_segment_overlay()

    def _redraw_current_segment_overlay(self):
        idx = self._current_segment_idx
        if idx is None or idx >= len(self._segments):
            return
        seg = self._segments[idx]
        sx, sy = seg["start_xy"]
        ex, ey = seg["end_xy"]
        frac = self._current_segment_frac
        mx, my = sx + (ex - sx) * frac, sy + (ey - sy) * frac
        p0 = self.viewport.to_px(sx, sy)
        pm = self.viewport.to_px(mx, my)
        p1 = self.viewport.to_px(ex, ey)
        self.canvas.coords(self._current_segment_done_id, *p0, *pm)
        self.canvas.coords(self._current_segment_pending_id, *pm, *p1)

    def animate_tick(self):
        """Called at ~10Hz. Smoothly eases the displayed head position toward
        the last polled target instead of snapping, so the marker doesn't
        visibly jump on every ~2Hz filepos poll. Note: OctoPrint feeds
        Marlin's motion planner a few moves ahead of what's physically
        executing, so this marker -- driven off filepos, i.e. bytes streamed
        -- inherently slightly leads the real physical head position."""
        if self._target_head_xy is None:
            return
        if self._displayed_head_xy is None:
            self._displayed_head_xy = self._target_head_xy
        tx, ty = self._target_head_xy
        dx, dy = self._displayed_head_xy
        smoothing = 0.55  # bumped up from 0.4 to track the now-2Hz (was 1Hz) target updates more closely
        self._displayed_head_xy = (dx + (tx - dx) * smoothing, dy + (ty - dy) * smoothing)
        self._draw_head_marker(*self._displayed_head_xy)

    def _draw_head_marker(self, x_mm, y_mm):
        px, py = self.viewport.to_px(x_mm, y_mm)
        s = CROSSHAIR_SIZE_PX
        if not self._head_marker_ids:
            h_line = self.canvas.create_line(px - s, py, px + s, py, fill=HEAD_MARKER_COLOR, width=2, tags="head_marker")
            v_line = self.canvas.create_line(px, py - s, px, py + s, fill=HEAD_MARKER_COLOR, width=2, tags="head_marker")
            circle = self.canvas.create_oval(px - s / 2, py - s / 2, px + s / 2, py + s / 2,
                                              outline=HEAD_MARKER_COLOR, width=2, tags="head_marker")
            self._head_marker_ids = [h_line, v_line, circle]
        else:
            h_line, v_line, circle = self._head_marker_ids
            self.canvas.coords(h_line, px - s, py, px + s, py)
            self.canvas.coords(v_line, px, py - s, px, py + s)
            self.canvas.coords(circle, px - s / 2, py - s / 2, px + s / 2, py + s / 2)

    # ---- mouse / resize handlers ----

    def _on_resize(self, event):
        if event.width <= 1 or event.height <= 1:
            return
        if event.width == self.viewport.canvas_width and event.height == self.viewport.canvas_height:
            return  # spurious Configure (e.g. a tab switch remapping the same-sized canvas) -- nothing changed
        self.viewport.resize(event.width, event.height)
        self.redraw_full()

    def _on_wheel(self, event):
        factor = 1.15 if event.delta > 0 else (1 / 1.15)
        self.viewport.zoom_at(event.x, event.y, factor)
        self.redraw_full()

    def _on_wheel_linux_up(self, event):
        self.viewport.zoom_at(event.x, event.y, 1.15)
        self.redraw_full()

    def _on_wheel_linux_down(self, event):
        self.viewport.zoom_at(event.x, event.y, 1 / 1.15)
        self.redraw_full()

    def _on_drag_start(self, event):
        self._drag_start = (event.x, event.y)

    def _on_drag_motion(self, event):
        if self._drag_start is None:
            return
        dx = event.x - self._drag_start[0]
        dy = event.y - self._drag_start[1]
        self._drag_start = (event.x, event.y)
        self.viewport.pan_by_px(dx, dy)
        now = time.time()
        if now - self._last_pan_redraw >= PAN_REDRAW_MIN_INTERVAL_S:
            self._last_pan_redraw = now
            self.redraw_full()

    def _on_drag_end(self, event):
        self._drag_start = None
        self.redraw_full()  # ensure the final pan position is always rendered


def _segments_from_paths(paths):
    """Builds simple {'start_xy','end_xy'} segments (no byte offsets) for the
    interactive canvas preview shown as soon as a shape/path is picked --
    before write_gcode() has run and can attach real byte offsets."""
    segments = []
    for path in paths:
        if path == "DWELL":
            continue
        prev_xy = path[0]
        for xy in path:
            segments.append({"start_xy": prev_xy, "end_xy": xy, "byte_start": None, "byte_end": None})
            prev_xy = xy
    return segments


_path_segment_index = []  # rebuilt by write_gcode() each time it runs; byte offsets + mm coords

# =========================
# G-CODE WRITER
# =========================
def get_servo_angle():
    """Parses/validates the servo angle textbox, defaulting to 0 on any bad
    input. Shared by write_gcode() and the run-record snapshot so both agree
    on the actual validated value used for a job."""
    try:
        user_input_angle = servoDegreetb.get()
        if not user_input_angle:  # If the textbox is empty
            return 0
        if 0 <= int(user_input_angle) <= 270:
            return int(user_input_angle)
        logger.warning("Invalid servo angle, defaulting to 0.")
        return 0
    except (ValueError, NameError):
        # If the input isn't a number or the textbox isn't found
        logger.warning("Invalid or missing servo angle, defaulting to 0.")
        return 0


def write_gcode(filename, paths):
    global _path_segment_index
    x_start, y_start, z_start = [80, 98, 0]  #work home coordinates
    servo_angle = get_servo_angle()


    #checks for specified z height
    # try:
    #     zheight = heightEntry.get()
    #     if not zheight: # If the textbox is empty
    #         pass
    #     else:
    #         if int(zheight) >= 0 and int(zheight) <= 35:
    #             z_start = int(zheight)
    #         else:
    #             z_start = 0
    #             logger.warning("Invalid height, defaulting to 0.")
    # except (ValueError, NameError):
    #     # If the input isn't a number or the textbox isn't found
    #     z_start = 0
    #     logger.warning("Invalid or missing height, defaulting to 0.")

    z_start = 0
    # ~ xnew = x_start - (z_start*math.tan(math.radians(BRUSH_ANGLE)))  #dynamic homing with zheight
    xnew = x_start    #comment out if you using line above ^

    _path_segment_index = []  # rebuilt below with real byte offsets, for the live head-position marker

    with open(filename, "w") as f:
        f.write("G21\n")      # mm
        f.write("G90\n")      # absolute
        f.write("M211 S0\n")      # disables software endstops
        f.write("G28 X Y\n")  #Moves to machine home (where limit switches click)
        f.write("G92 Z0\n")  #remove once we get limit switches
        f.write("G0 Z1\n")
        f.write("G0 Z-1\n")
        # G54 is not compiled into this firmware build (CNC_COORDINATE_SYSTEMS disabled), so the
        # work home set via the "Current Work Home" jog button is reapplied here with G0 + G92 instead.
        f.write(f"G0 X{WORK_HOME_X:.2f} Y{WORK_HOME_Y:.2f}\n")
        f.write("G92 X0 Y0\n")

        E=0 #needed for extrusion. octoprint is for 3d printers so if extrusion isn't mentioned, it thinks that nothing is happening

        # Continuous mode: hold the servo at the spray angle for the whole job
        # instead of dropping to 0 and back up between every line -- only a
        # DWELL (the deliberate pause between full passes) still parks it at
        # 0. servo_engaged tracks whether continuous mode has turned it on
        # yet -- it only engages *after* the transit move to a line's actual
        # start (never while still travelling there), so the head never
        # sprays into open air on the way to the first line or the first
        # line after a DWELL.
        #
        # M400 ("Finish Moves") is written before every M280: M280 is not a
        # queued motion command, so without it Marlin can process M280 as
        # soon as it's next in the serial stream -- while the *previous* G0/G1
        # is still just sitting in the look-ahead planner buffer, not yet
        # physically complete. M400 blocks until the planner buffer is
        # actually empty, so the servo only ever moves once the head has
        # truly arrived.
        continuous_servo = CONTINUOUS_SERVO_VAR.get()
        servo_engaged = False
        last_xy = (0.0, 0.0)  # tracks head position in machine-space mm (origin = work home) for the DWELL segment below

        for path in paths:
            print("path: ",path)
            if path == "DWELL":
                logger.info(f"Pass complete; parking at origin and cooling down for {PASS_DELAY_S}s before the next pass.")
                f.write("M400\n")
                f.write("M280 P0 S0\n") # Spray OFF
                byte_start = f.tell()
                f.write("G0 X0 Y0\n") # 1. Park the nozzle at origin to avoid heat
                byte_end = f.tell()
                _path_segment_index.append({
                    "start_xy": last_xy, "end_xy": (0.0, 0.0),
                    "byte_start": byte_start, "byte_end": byte_end,
                })
                last_xy = (0.0, 0.0)
                f.write(f"G4 S{PASS_DELAY_S}\n")    # 2. Dwell between passes
                servo_engaged = False  # continuous mode re-engages after the next transit move
                continue               # 3. Move to the next pass (45 degrees)
            x0, y0 = path[0]
            # x_end, y_end = path[-1]

            f.write(f"G0 X{x0:.2f} Y{y0:.2f}\n")

            if continuous_servo:
                if not servo_engaged:
                    f.write("M400\n")
                    f.write(f"M280 P0 S{servo_angle}\n")
                    f.write("G4 P250\n")  #Dwell 250ms for servo to move
                    servo_engaged = True
                # else: already on from a previous line -- stays engaged, no toggle
            else:
                # Spray ON -- engage before drawing the line, so spraying
                # actually happens while the head is moving along it
                f.write("M400\n")
                f.write(f"M280 P0 S{servo_angle}\n")
                f.write("G4 P250\n")  #Dwell 250ms for servo to move

            # # used for servo jitter to prevent clogging
            # step_size = 5.0 #5 mm
            # servo_clogging_angle = 3
            # dist = math.hypot(x_end - x0, y_end - y0)
            # num_segments = max(1, int(dist / step_size))

            # for i in range(1, num_segments+1):
            #     E+=1
            #     x = x0 + (x_end-x0) * (i/num_segments)
            #     y = y0 + (y_end-y0) * (i/num_segments)

            #     f.write(f"M280 P0 S{servo_angle + servo_clogging_angle}\n")
            #     f.write(f"G1 X{x:.2f} Y{y:.2f} E{E} F{FEEDRATE}\n")

            #     servo_clogging_angle *= -1

            prev_xy = (x0, y0)
            for x, y in path:
                E+=1
                byte_start = f.tell()
                f.write(f"G1 X{x:.2f} Y{y:.2f} E{E} F{FEEDRATE}\n")
                byte_end = f.tell()
                _path_segment_index.append({
                    "start_xy": prev_xy, "end_xy": (x, y),
                    "byte_start": byte_start, "byte_end": byte_end,
                })
                prev_xy = (x, y)

            last_xy = prev_xy

            if not continuous_servo:
                # Spray OFF -- disengage after the line is done, before
                # transiting (in the air) to the next line's start
                f.write("M400\n")
                f.write("M280 P0 S0\n")
                f.write("G4 P250\n")  #Dwell 250ms for servo to move

        f.write("M400\n")
        f.write("M280 P0 S0\n")
        f.write("G4 P250\n")  #Dwell 250ms for servo to move

        # ===== Shutdown =====
        f.write("M280 P0 S0\n")  # belt-and-suspenders: ensure spray is off before returning home
        # Return to origin
        f.write("G28 X Y\n")
        f.write(f"G1 Z-{z_start}\n")
        #f.write(f"G0 X-{xnew:.1f} Y-{y_start} Z-{z_start}\n")

        logger.info(f"Gcode file is generated with servo angle:{servo_angle}")

    _update_control_buttons(machine_state.state)



# def heat_bed():  #updated marlin function
#     global ser
#     global new_temp
#     temp =  # get the desired temp
#     if temp == "" or not isinstance(int(temp), int):  # no input / incorrect value
#         logger.warning("Please input a valid integer")
#         new_temp = 0
#         return
#     elif int(temp) >= 0 and int(temp) <= 100: #valid temp set
#         new_temp = int(temp)
#         logger.info(f"New temperature = {new_temp}")
        
#         headers = {
#             "X-Api-Key": API_KEY,
#             "Content-Type": "application/json"
#         }

#         payload = {"command": f"M140 S{new_temp}"}

#         try:
#             response = requests.post(f"{OCTOPRINT_URL}api/printer/command", headers=headers, json=payload)
#             if response.status_code == 204:
#                 logger.info("Successfully sent servo the temperature command to OctoPrint!")
#             else:
#                 logger.error(f"Error: {response.status_code} - {response.text}")
#         except Exception as e:
#             logger.error(f"Failed to connect to OctoPrint / move servo: {e}")

#     else:  # if temp specified is too high or low / invalid input, pass 
#         new_temp = 0
#         logger.warning("Inputted integer outside of bounds. Select a temperature between 0 & 270")
#         return
#     return

def cm_to_mm_converter(coords): # converts cm to mm
    CM_TO_MM = 10
    square_mm = [(x*CM_TO_MM, y*CM_TO_MM) for x,y in coords]
    return square_mm

# CIRCULAR SUBSTRATE - default test
def default_circle_path_generator(): 
    circle = Point(0, 0).buffer(5*10)  #buffer = radius; 10 is the converter (to cm->mm)

    spiral = spiral_paths(circle, SPRAYER_WIDTH)
    raster = raster_paths(circle, SPRAYER_WIDTH)
    cross  = crosshatch_paths(circle, SPRAYER_WIDTH)

    write_gcode("spiral.nc", spiral)
    write_gcode("raster.nc", raster)
    write_gcode("crosshatch.nc", cross)

# 5 INCH SQUARE SUBSTRATE - default test
def default_rect_path_generator(): 
    pointss = [(0,0), (5,0), (5,5), (0,5)] #in centimeters
    square_mm = cm_to_mm_converter(pointss)
    poly = Polygon(square_mm)

    spiral = spiral_paths(poly, SPRAYER_WIDTH)
    raster = raster_paths(poly, SPRAYER_WIDTH)
    cross  = crosshatch_paths(poly, SPRAYER_WIDTH)

    write_gcode("spiral.nc", spiral)
    write_gcode("raster.nc", raster)
    write_gcode("crosshatch.nc", cross)



##########################
# HELPER FUNCTIONS
##########################
def move_servo():  #updated marlin function
    global ser
    angle = servoDegreetb.get()
    if angle == "" or not isinstance(int(angle), int):  # no input / incorrect value
        logger.warning("Please input a valid integer")
        new_angle = 0
        return
    elif int(angle) >= 0 and int(angle) <= 270: #valid angle set
        new_angle = int(angle)
        logger.info(f"New angle = {new_angle}")

        commands = [f"M280 P0 S{new_angle}","G4 S3", "M280 P0 S0"]

        def _on_success(response):
            if response.status_code == 204:
                logger.info("Successfully sent servo command to OctoPrint!")
            else:
                logger.error(f"Error: {response.status_code} - {response.text}")

        def _on_error(exc):
            logger.error(f"Failed to connect to OctoPrint / move servo: {exc}")

        octoprint_client.send_commands(commands, on_success=_on_success, on_error=_on_error)

    else:  # if angle specified is too high or low / invalid input, pass
        new_angle = 0
        logger.warning("Inputted integer outside of bounds. Select an angle between 0 & 270")
        return
    return

def update_gui_coordinates():
    # print(x_coord_str)
    x_coord_str.set(f"X: {CURRENT_X:.1f} mm")
    y_coord_str.set(f"Y: {CURRENT_Y:.1f} mm")
    z_coord_str.set(f"Z: {CURRENT_Z:.1f} mm")

    # Refresh every 250 milliseconds
    root.after(500, update_gui_coordinates)

def jog_machine(event):
    global CURRENT_X, CURRENT_Y, CURRENT_Z, WORK_HOME_X, WORK_HOME_Y
    displacement = jog_option.get()
    logger.debug(f"User clicked {displacement} and {event}")
    commands = []
    if event=="MOVE":
        # Record the current jogged coordinate as the work home for future spray jobs.
        # This is bookkeeping only: the machine doesn't move, and the displayed
        # coordinate is untouched, since CURRENT_X/Y already reflects real position.
        WORK_HOME_X = CURRENT_X
        WORK_HOME_Y = CURRENT_Y
        _save_work_home(WORK_HOME_X, WORK_HOME_Y)  # persists across restarts until explicitly set again
        logger.info(f"Work home updated to X={WORK_HOME_X:.1f} Y={WORK_HOME_Y:.1f}")
        return
    elif event=="HOME":
        commands = ["G28 X Y"]  # physically home to the X/Y limit switches
        CURRENT_X = 0.0
        CURRENT_Y = 0.0
    elif event[-1] == "-":
        commands=["G21", "G91", f"G0 {event}{displacement[:-2]} F{JOG_FEEDRATE}", "G90"]
        if event[0]=="X": CURRENT_X -= float(displacement[:-2])
        elif event[0]=="Z": CURRENT_Z -= float(displacement[:-2])
        else: CURRENT_Y -= float(displacement[:-2])
    else:
        commands=["G21", "G91", f"G0 {event[:-1]}{displacement[:-2]} F{JOG_FEEDRATE}", "G90"]
        if event[0]=="X": CURRENT_X += float(displacement[:-2])
        elif event[0]=="Z": CURRENT_Z += float(displacement[:-2])
        else: CURRENT_Y += float(displacement[:-2])

    path_viewer.set_head_target(CURRENT_X, CURRENT_Y)

    print(CURRENT_X, CURRENT_Y)

    def _on_success(response):
        if response.status_code == 204:
            logger.info("Successfully sent jog command to OctoPrint!")
        else:
            logger.error(f"Error: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to connect to OctoPrint / move machine: {exc}")

    octoprint_client.send_commands(commands, on_success=_on_success, on_error=_on_error)

def set_jog_speed():
    global JOG_FEEDRATE
    value = jog_speed_tb.get()
    if value == "":
        return  # if nothing entered use current JOG_FEEDRATE
    try:
        f = int(value)
        if f > 0:
            JOG_FEEDRATE = f
            logger.info(f"Jog speed set to: {JOG_FEEDRATE} mm/min")
        else:
            mb.showwarning("Warning!!", "Jog speed must be a positive integer")
    except ValueError:
        mb.showwarning("Warning!!", "Please enter a whole number for jog speed")

def is_integer(s):
    try:
        int(s)
        return True
    except ValueError:
        return False
        
def is_float(s):
    try:
        float(s)
        return True
    except ValueError:
        return False

def setNumPasses():
    global NUM_PASSES
    value = numPassestb.get()
    if value == "":
        return # if nothing entered use current NUM_PASSES
    try:
        n = int(value)
        if n > 0:
            NUM_PASSES = n
            logger.info(f"Number of passes set to: {NUM_PASSES}")
        else:
            mb.showwarning("Number of passes must be a positive integer")
    except ValueError:
        mb.showwarning("Please enter a whole number for passes")

def setSprayerWidth():
    global SPRAYER_WIDTH
    value = sprayerWidthtb.get()
    if value == "":
        return # if nothing entered use current SPRAYER_WIDTH
    try:
        w = float(value)
        if w > 0:
            SPRAYER_WIDTH = w
            logger.info(f"Sprayer width set to: {SPRAYER_WIDTH}mm")
        else:
            mb.showwarning("Sprayer width must be a positive number")
    except ValueError:
        mb.showwarning("Please enter a valid number for sprayer width")

def setOverrun():
    global OVERRUN
    value = overruntb.get()
    if value == "":
        return   # if nothing entered use current OVERRUN
    try:
        o = float(value)
        if o >= 0:
            OVERRUN = o
            logger.info(f"Overrun set to: {OVERRUN}mm")
        else:
            mb.showwarning("Overrun cannot be negative")
    except ValueError:
        mb.showwarning("Please enter a valid number for overrun")

def setFeedrate():
    global FEEDRATE
    value = feedratetb.get()
    if value == "":
        return   # if nothing entered use current FEEDRATE
    try:
        f = int(value)
        if f > 0:
            FEEDRATE = f
            logger.info(f"Feedrate set to: {FEEDRATE} mm/min")
        else:
            mb.showwarning("Feedrate must be a positive integer")
    except ValueError:
        mb.showwarning("Please enter a whole number for feedrate")

def setPassDelay():
    global PASS_DELAY_S
    value = passdelaytb.get()
    if value == "":
        return   # if nothing entered use current PASS_DELAY_S
    try:
        d = float(value)
        if d >= 0:
            PASS_DELAY_S = d
            logger.info(f"Pass delay set to: {PASS_DELAY_S}s")
        else:
            mb.showwarning("Pass delay cannot be negative")
    except ValueError:
        mb.showwarning("Please enter a valid number for pass delay")

def open_in_candle(gcode_filename):
    os = sys.platform
    if os.startswith("win"):  #windows configuration
        print("windows config")
        subprocess.Popen([ r"C:\Program Files\Candle\candle.exe",
        gcode_filename
    ])
    elif os == "darwin":    #mac configuration
        print("macos config")
        # subprocess.Popen([
        #     "open",
        #     "-a",
        #     "Candle",
        #     gcode_filename
        # ])
        subprocess.run(['open', '-a', "Candle", gcode_filename], check=True)
        # candle_path = "/Applications/Candle.app/Contents/MacOS/Candle"
        # subprocess.Popen([candle_path, gcode_filename])
    elif os == "linux":
        print("linux config")
        subprocess.Popen(["/usr/bin/candle", gcode_filename])
    else:
        print("Unsupported operating system")

def open_in_octoprint(gcode_filename):
    # 'select': True tells OctoPrint to load it into the viewer immediately
    # 'print': False ensures it doesn't start moving until you click 'Print'
    def _on_success(response):
        if response.status_code == 201:
            logger.info("File uploaded and loaded successfully!")
        else:
            logger.error(f"Upload failed: {response.text}")
        webbrowser.open(OCTOPRINT_URL, autoraise=True, new=0)

    def _on_error(exc):
        logger.error(f"Upload failed: {exc}")
        webbrowser.open(OCTOPRINT_URL, autoraise=True, new=0)

    octoprint_client.upload_file(gcode_filename, select=True, print_now=False,
                                  on_success=_on_success, on_error=_on_error)

def get_width():
    width = width_tb.get()
    if width == "" or not is_float(width):
        width=5
    metric = metric_option.get()
    logger.debug(f"Using metric: {metric}")
    return metric_to_mm_converter(width, metric)

def get_length():
    length = length_tb.get()
    if length == "" or not is_float(length):
        length=5
    metric = metric_option.get()
    logger.debug(f"Using metric: {metric}")
    return metric_to_mm_converter(length, metric)

def shape_clicked(event): #executed when shape from listbox is selected
    global shape_to_draw

    #### check whether textbox has an input or not ###
    shape = lb.get() #gets the text value of the selected shape
    if shape=="--":
        shape = RECTANGLE
        logger.info("No shape selected. Using rectangle as the default")

    shape_width = get_width()
    shape_height = get_length()
    logger.info(f"Shape Dimensions = {shape_width}W x {shape_height}L.")

    shape_to_draw = shape  # sentinel marking "a shape has been selected"; real geometry is built in path_clicked()

    if path_lb.get() != "--":
        # A path type is already picked (re-selecting the shape, or changing
        # dimensions and re-picking it) -- regenerate the path immediately
        # against the new shape/dimensions instead of leaving the canvas
        # showing a stale or blank preview until the path dropdown is
        # clicked again.
        path_clicked()
    else:
        path_viewer.set_shape(shape, (0.0, 0.0, shape_width, shape_height))
        path_viewer.set_planned_path([])  # nothing to show yet -- no path type picked
        path_viewer.redraw_full(refit=True)

    logger.debug(f"Shape selected: {shape}")

    return shape_to_draw

def path_clicked(event=None): #executed when path from listbox is selected
    global path_file
    global original_paths
    global NUM_PASSES
    #checks that a shape is selected first
    if shape_to_draw is None:
        mb.showwarning("Warning!!", "Please select a shape")
        return

    path_selected = path_lb.get() #curselection outputs a tuple of ints; takes the first element
    # path_selected = path_lb.get(selected_path) # gets the text associated with element
    logger.debug(f"Selected Path: {path_selected}")

    shape_width = get_width()
    shape_height = get_length()

    #checks the shape that the user has selected; polygon is built directly in
    #real machine-space mm (origin at 0,0), so no canvas pixel roundtrip is needed
    selected_shape = lb.get()
    if selected_shape == "--":
        selected_shape = RECTANGLE

    if selected_shape == RECTANGLE:
        original_poly = Polygon([(0, 0), (shape_width, 0), (shape_width, shape_height), (0, shape_height)])
    elif selected_shape == CIRCLE:
        cx, cy = shape_width / 2, shape_height / 2
        r = shape_width / 2
        original_poly = Point(cx, cy).buffer(r)

    numofpasses= NUM_PASSES
    original_paths = []

    # generates gcode depending on selected path; coordinates start from the origin (0,0)
    if path_selected == SPIRAL:
        base = spiral_paths(original_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        print(original_paths)
        path_file = "spiral.gcode"
        print("spiral path generated")
    elif path_selected == ZIGZAG:
        base = raster_paths_xdir(original_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        print(original_paths)
        path_file = "raster.gcode"
        print("raster path generated")
    elif path_selected == CROSSHATCH:
        base = crosshatch_paths(original_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        print(original_paths)
        path_file = "crosshatch.gcode"
        print("crosshatch path generated")
    elif path_selected == ANGLED:
        base = angled_crosshatch_paths(original_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        path_file = "angledcrosshatch.gcode"
        print("angled crosshatch path generated")
    elif path_selected == ISOTROPIC:
        base = isotropic_paths(original_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        path_file = "isotropic.gcode"
        print("isotropic path generated")
    elif path_selected == OFFSET_RASTER:
        original_paths = offset_raster_path(original_poly, SPRAYER_WIDTH, numofpasses)
        print(original_paths)
        path_file = "offset.gcode"
        print("offset raster path generated")

    # Live mm-space preview: shape outline + planned path + head marker.
    # Byte offsets get attached once write_gcode() actually runs (see finish()/regenerate_if_stale()).
    path_viewer.set_shape(selected_shape, original_poly.bounds)
    path_viewer.set_planned_path(_segments_from_paths(original_paths))
    path_viewer.redraw_full(refit=True)


# =========================
# SETUP  & SHUTDOWN
# =========================
def background_setup(): # connects to arduino and connects printer to octoprint
    """Fires off the startup servo connection, printer connect, and homing
    move -- all non-blocking, so the window can appear and become interactive
    immediately instead of waiting out the 2s servo-reboot sleep plus two
    network round-trips before Tk even starts. The servo connection runs on
    its own throwaway thread (it's just a hardware-reboot wait, nothing here
    needs its result); the printer connect and homing move go through the
    same async octoprint_client/worker-thread path as everything else, home
    only being sent once connect actually succeeds."""
    def _connect_servo():
        try:
            ser = serial.Serial(ARDUINO_PORT, 250000)
            logger.info("Successfully  connected to Servo")
            time.sleep(2)  # Wait for the reboot
            ser.close()
        except Exception:
            logger.error("Could not connect to arduino. Check the port name!")

    threading.Thread(target=_connect_servo, daemon=True).start()

    def _on_home_success(response):
        if response.status_code == 204:
            logger.info("Successfully sent jog command to OctoPrint!")
        else:
            logger.error(f"Error: {response.status_code} - {response.text}")

    def _on_home_error(exc):
        logger.error(f"Failed to connect to OctoPrint / move machine: {exc}")

    def _on_connect_success(response):
        if response.status_code == 204:
            logger.info("Successfully connected to printer")
        else:
            logger.warning("Printer was not connected")
        octoprint_client.send_commands(["G28 X Y"], on_success=_on_home_success, on_error=_on_home_error)

    def _on_connect_error(exc):
        logger.error(f"Failed to connect to OctoPrint/printer: {exc}")

    octoprint_client.connect_printer(port=ARDUINO_PORT, on_success=_on_connect_success, on_error=_on_connect_error)
    
def on_closing():
    global ser
    try:
        # CLOSE connection when the window is closed
        ser.close()
    except:
        print("Serial is not connected, nothing to close\n")
    # root.destroy()
    # generate_button.config(state="disabled") 

def finish(): # Runs when the finish shape button is clicked
    global path_file, original_paths, CURRENT_X, CURRENT_Y, _last_generated_params

    if path_lb.get() == "--":  #checks that a shape is selected first
        mb.showwarning("Warning!!", "Please select a path")
        return
    print(path_file)
    path_clicked()
    write_gcode(path_file, original_paths)
    path_viewer.attach_byte_offsets(_path_segment_index)  # same geometry path_clicked() just drew; only offsets are new
    _last_generated_params = _current_gen_snapshot()
    # CURRENT_X = 0.0
    # CURRENT_Y = 0.0
    logger.info(f"{path_file} generated")
    open_in_octoprint(f"/home/ucei/Documents/UCEI/{path_file}")
    on_closing()


# =========================
# MACHINE / PRINT CONTROL
# =========================
_last_generated_params = None

def _current_gen_snapshot():
    return (
        lb.get(), path_lb.get(), width_tb.get(), length_tb.get(), metric_option.get(),
        SPRAYER_WIDTH, OVERRUN, NUM_PASSES, FEEDRATE, servoDegreetb.get(),
        WORK_HOME_X, WORK_HOME_Y, CONTINUOUS_SERVO_VAR.get(),
    )

def regenerate_if_stale():
    """Regenerates path_file from the current GUI parameters if they've
    changed since the last generation, or if nothing has been generated yet.
    Used by Start Print so a stale file never gets uploaded."""
    global _last_generated_params
    if shape_to_draw is None:
        logger.warning("Please select a shape before starting a print.")
        return
    snapshot = _current_gen_snapshot()
    if path_file == "" or snapshot != _last_generated_params:
        path_clicked()
        if path_file == "":
            return  # path_clicked() already warned (e.g. no path type selected)
        write_gcode(path_file, original_paths)
        path_viewer.attach_byte_offsets(_path_segment_index)  # same geometry path_clicked() just drew; only offsets are new
        _last_generated_params = snapshot
        logger.info("Regenerated G-code for the current parameters.")
    else:
        logger.debug("G-code is already current; skipping regeneration.")

def connect_machine():
    def _on_success(response):
        if response.status_code == 204:
            logger.info("Connect command sent to OctoPrint.")
        else:
            logger.error(f"Connect failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to send connect command: {exc}")

    octoprint_client.connect_printer(port=ARDUINO_PORT, on_success=_on_success, on_error=_on_error)

def disconnect_machine():
    def _on_success(response):
        if response.status_code == 204:
            logger.info("Disconnect command sent to OctoPrint.")
        else:
            logger.error(f"Disconnect failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to send disconnect command: {exc}")

    octoprint_client.disconnect_printer(on_success=_on_success, on_error=_on_error)

def start_print():
    regenerate_if_stale()
    if path_file == "":
        logger.warning("No path generated; cannot start print.")
        return
    full_path = f"/home/ucei/Documents/UCEI/{path_file}"

    def _on_start_success(response):
        global _run_active, _close_requested, _run_evidence, _current_run_record
        if response.status_code == 204:
            _run_active = True
            _close_requested = False
            _run_evidence = _fresh_run_evidence()
            _current_run_record = _snapshot_run_record()
            logger.info("Print job started.")
            logger.info(f"[Run Log] Run started: shape={_current_run_record.shape} "
                        f"path={_current_run_record.path_type} gcode={_current_run_record.gcode_filename}")
        else:
            logger.error(f"Start job failed: {response.status_code} - {response.text}")

    def _on_start_error(exc):
        logger.error(f"Failed to start print job: {exc}")

    def _on_upload_success(response):
        if response.status_code != 201:
            logger.error(f"Upload failed: {response.text}")
            return
        logger.info("File uploaded; starting print job.")
        octoprint_client.start_job(on_success=_on_start_success, on_error=_on_start_error)

    def _on_upload_error(exc):
        logger.error(f"Upload failed: {exc}")

    octoprint_client.upload_file(full_path, select=True, print_now=False,
                                  on_success=_on_upload_success, on_error=_on_upload_error)

def stop_print():
    _run_evidence['gui_stop_requested'] = True  # set synchronously, before any
                                                 # network call, so it always
                                                 # outranks other evidence in
                                                 # the classifier regardless of
                                                 # arrival order

    def _on_servo_zero(response):
        if response.status_code != 204:
            logger.error(f"Failed to zero servo after stop: {response.status_code} - {response.text}")

    def _on_servo_zero_error(exc):
        logger.error(f"Failed to zero servo after stop: {exc}")

    def _on_cancel_success(response):
        if response.status_code == 204:
            logger.info("Print cancelled.")
        else:
            logger.error(f"Cancel failed: {response.status_code} - {response.text}")
        octoprint_client.send_commands(["M280 P0 S0"], on_success=_on_servo_zero, on_error=_on_servo_zero_error)
        request_close()

    def _on_cancel_error(exc):
        logger.error(f"Failed to cancel print: {exc}")
        request_close()  # gui_stop_requested evidence is already set; still
                          # close the run even if the cancel POST itself failed

    octoprint_client.cancel_job(on_success=_on_cancel_success, on_error=_on_cancel_error)

def pause_print():
    """OctoPrint's 'pause' command only stops *sending further lines* -- it
    doesn't interrupt whatever's already been sent and queued in Marlin's
    motion planner, so the head keeps moving through however many already-
    buffered moves are in flight before it visibly stops (this can take many
    seconds). M410 (Marlin's quickstop) is sent right after, to flush that
    buffer and force an immediate physical stop instead of waiting it out.
    Trade-off: quickstop can leave the head a little short of wherever the
    aborted move was headed, so position may be off by a small amount on
    resume -- acceptable for a spray job, but worth knowing if you see a
    slight offset after resuming."""
    def _on_servo_zero(response):
        if response.status_code != 204:
            logger.error(f"Failed to zero servo on pause: {response.status_code} - {response.text}")

    def _on_servo_zero_error(exc):
        logger.error(f"Failed to zero servo on pause: {exc}")

    def _on_quickstop(response):
        if response.status_code != 204:
            logger.error(f"Quickstop (M410) failed: {response.status_code} - {response.text}")
        octoprint_client.send_commands(["M280 P0 S0"], on_success=_on_servo_zero, on_error=_on_servo_zero_error)

    def _on_quickstop_error(exc):
        logger.error(f"Quickstop (M410) failed: {exc}")
        octoprint_client.send_commands(["M280 P0 S0"], on_success=_on_servo_zero, on_error=_on_servo_zero_error)

    def _on_success(response):
        if response.status_code == 204:
            logger.info("Print paused; flushing queued motion so it stops immediately.")
            octoprint_client.send_commands(["M410"], on_success=_on_quickstop, on_error=_on_quickstop_error)
        else:
            logger.error(f"Pause failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to pause print: {exc}")

    octoprint_client.pause_job(action="pause", on_success=_on_success, on_error=_on_error)

def resume_print():
    """Restores the servo to the angle this run was actually using (the
    RunRecord snapshotted when the print started, falling back to whatever's
    in the textbox if that's somehow unavailable) before telling OctoPrint to
    resume -- pause_print() just zeroed it, and it must be back in position
    before motion (and spraying) continues."""
    def _on_success(response):
        if response.status_code == 204:
            logger.info("Print resumed.")
        else:
            logger.error(f"Resume failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to resume print: {exc}")

    def _on_servo_restored(response):
        if response.status_code != 204:
            logger.error(f"Failed to restore servo angle before resume: {response.status_code} - {response.text}")
        octoprint_client.pause_job(action="resume", on_success=_on_success, on_error=_on_error)

    def _on_servo_restore_error(exc):
        logger.error(f"Failed to restore servo angle before resume: {exc}")
        octoprint_client.pause_job(action="resume", on_success=_on_success, on_error=_on_error)

    angle = _current_run_record.servo_angle if _current_run_record is not None else get_servo_angle()
    octoprint_client.send_commands([f"M280 P0 S{angle}"], on_success=_on_servo_restored, on_error=_on_servo_restore_error)

def emergency_stop():
    """E-STOP: the UI flip to ESTOPPED is synchronous on press -- that part
    never waits on a network round-trip, and so is recording the
    estop_latched evidence (which the classifier always ranks first,
    regardless of when request_close() actually runs). request_close() itself
    is deliberately NOT called here: the run only actually closes once we
    have evidence the stop was actually delivered (the M112 POST succeeding,
    or a state poll observing the board reporting error/closedOrError while
    latched -- whichever comes first; see _send_estop()/
    _retry_estop_in_background() and _on_estop_corroborated()). The app must
    never record an emergency stop that was never delivered.

    M112 is sent on its own dedicated thread (OctoPrintClient.send_emergency_stop),
    bypassing the shared work queue so it can never be delayed by in-flight or
    queued requests. On failure it's retried once immediately; if that also
    fails, an unmissable banner is shown and it keeps retrying in the
    background until it succeeds or the machine is recovered."""
    machine_state.trigger_estop()
    _run_evidence['estop_latched'] = True
    _send_estop(attempt=1)

def _send_estop(attempt):
    def _on_success(response):
        if response.status_code == 204:
            logger.info(f"M112 emergency stop sent (attempt {attempt}).")
            request_close()
            _hide_estop_failure_banner()
        else:
            logger.error(f"M112 send returned {response.status_code} - {response.text} (attempt {attempt}).")
            _estop_send_failed(attempt)

    def _on_error(exc):
        logger.error(f"Failed to send M112 (attempt {attempt}): {exc}")
        _estop_send_failed(attempt)

    octoprint_client.send_emergency_stop(on_success=_on_success, on_error=_on_error)

def _estop_send_failed(attempt):
    if attempt == 1:
        logger.warning("M112 send failed; retrying immediately.")
        _send_estop(attempt=2)
    else:
        logger.error("E-STOP SEND FAILED after retry -- machine may still be moving. "
                      "Continuing to retry in the background.")
        _show_estop_failure_banner()
        root.after(2000, lambda: _retry_estop_in_background())

def _retry_estop_in_background():
    if machine_state.state != MachineState.ESTOPPED:
        return  # recovered (e.g. via Reset & Reconnect) -- stop hammering

    def _on_success(response):
        if response.status_code == 204:
            logger.info("M112 emergency stop delivered on background retry.")
            request_close()
            _hide_estop_failure_banner()
        else:
            logger.error(f"Background M112 retry returned {response.status_code} - {response.text}.")
            root.after(2000, lambda: _retry_estop_in_background())

    def _on_error(exc):
        logger.error(f"Background M112 retry failed: {exc}")
        root.after(2000, lambda: _retry_estop_in_background())

    octoprint_client.send_emergency_stop(on_success=_on_success, on_error=_on_error)

def _on_estop_corroborated():
    """Wired to machine_state.subscribe_estop_corroboration(). Confirms the
    stop took effect via the poll path even if the M112 POST itself never
    comes back (e.g. the halt happens so fast the response never arrives)."""
    request_close()
    _hide_estop_failure_banner()

def reset_and_reconnect():
    """Reset & Reconnect, revealed only while ESTOPPED. Disconnects, reconnects
    (opening the serial port toggles DTR, which hardware-resets the Mega2560
    that M112's kill() halted), waits for the board to actually come back
    online, then zeros the spray servo -- M280 cannot succeed until after the
    board has rebooted and OctoPrint has re-established the connection."""

    def _on_servo_zeroed(response):
        if response.status_code != 204:
            logger.error(f"Failed to zero servo: {response.status_code} - {response.text}")
        else:
            logger.info("Servo zeroed after E-STOP reset.")

    def _on_servo_zero_error(exc):
        logger.error(f"Failed to zero servo after E-STOP reset: {exc}")

    def _poll_for_reconnect(attempts_left):
        if attempts_left <= 0:
            logger.error("Board did not come back online after E-STOP reset; "
                          "servo was not zeroed. Check the connection manually.")
            return

        def _on_check(response):
            connected = False
            try:
                if response.status_code == 200:
                    state_text = response.json().get("current", {}).get("state", "")
                    connected = state_text not in ("Closed", "Offline", "")
            except Exception:
                connected = False
            if connected:
                logger.info("Board is back online; zeroing spray servo.")
                machine_state.clear_estop()
                octoprint_client.send_commands(["M280 P0 S0"], on_success=_on_servo_zeroed, on_error=_on_servo_zero_error)
            else:
                root.after(1000, lambda: _poll_for_reconnect(attempts_left - 1))

        def _on_check_error(exc):
            root.after(1000, lambda: _poll_for_reconnect(attempts_left - 1))

        octoprint_client.get_connection(on_success=_on_check, on_error=_on_check_error)

    def _after_reconnect_command(response):
        logger.info("Reconnect command sent; waiting for the board to come back online...")
        _poll_for_reconnect(attempts_left=15)

    def _on_reconnect_error(exc):
        logger.error(f"Failed to reconnect after E-STOP: {exc}")

    def _after_disconnect(response):
        octoprint_client.connect_printer(port=ARDUINO_PORT, on_success=_after_reconnect_command, on_error=_on_reconnect_error)

    def _after_disconnect_error(exc):
        logger.error(f"Failed to disconnect for reset: {exc}")
        # Try to reconnect anyway.
        octoprint_client.connect_printer(port=ARDUINO_PORT, on_success=_after_reconnect_command, on_error=_on_reconnect_error)

    octoprint_client.disconnect_printer(on_success=_after_disconnect, on_error=_after_disconnect_error)


# =========================
# RUN LOGGING (CSV history)
# =========================
# Every completed/stopped print run is recorded as its own single-row CSV
# file under SPRAY_LOG_DIR/<YYYY-MM-DD>/<HH-MM-SS>.csv. A RunRecord is
# snapshotted from the validated globals (not raw textbox strings) the moment
# a print job actually starts, then completed and written out the moment
# request_close()'s classifier decides why the run ended -- see
# subscribe_run_finished() above. Editing a run afterwards (comments, or any
# field via the GUI's run-detail dialog) rewrites that run's file in place.

@dataclass
class RunRecord:
    timestamp_start: str = ""
    shape: str = ""
    width_mm: float = 0.0
    length_mm: float = 0.0
    units_as_entered: str = ""
    path_type: str = ""
    sprayer_width_mm: float = 0.0
    feedrate: int = 0
    overrun_mm: float = 0.0
    num_passes: int = 0
    servo_angle: int = 0
    continuous_servo: bool = False
    gcode_filename: str = ""
    timestamp_end: str = ""
    duration_s: float = 0.0
    stop_reason: str = ""
    comments: str = ""


RUN_LOG_CSV_FIELDS = [f.name for f in fields(RunRecord)]


def _resolve_spray_log_dir():
    """~/Desktop/SprayLogs, falling back to ~/SprayLogs if the user has no
    Desktop directory. Creates whichever one is chosen. Each calendar day's
    runs live in their own subfolder under here (see _run_log_path_for)."""
    desktop = os.path.expanduser("~/Desktop")
    base = os.path.join(desktop, "SprayLogs") if os.path.isdir(desktop) else os.path.expanduser("~/SprayLogs")
    os.makedirs(base, exist_ok=True)
    return base


SPRAY_LOG_DIR = _resolve_spray_log_dir()


def _run_log_path_for(dt):
    """One CSV file per run: SprayLogs/<YYYY-MM-DD>/<HH-MM-SS>.csv. Creates
    the day folder if this is the first run logged that day."""
    day_dir = os.path.join(SPRAY_LOG_DIR, dt.strftime("%Y-%m-%d"))
    os.makedirs(day_dir, exist_ok=True)
    return os.path.join(day_dir, dt.strftime("%H-%M-%S") + ".csv")


def append_run_record(record):
    """Writes record to its own new file (header + one row), returning the
    path written to."""
    dt = datetime.fromisoformat(record.timestamp_start)
    path = _run_log_path_for(dt)
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=RUN_LOG_CSV_FIELDS)
        writer.writeheader()
        writer.writerow(asdict(record))
    return path


def write_run_record_row(filepath, row):
    """Overwrites an existing per-run file with an edited row dict (same
    file, same single-row-plus-header shape) -- used by GUI edits."""
    with open(filepath, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=RUN_LOG_CSV_FIELDS)
        writer.writeheader()
        writer.writerow(row)


def read_run_records():
    """Returns [(filepath, row_dict), ...] across every day folder under
    SPRAY_LOG_DIR, oldest first (day folders sort chronologically by name,
    and so do the HH-MM-SS filenames within each)."""
    records = []
    if not os.path.isdir(SPRAY_LOG_DIR):
        return records
    for day_name in sorted(os.listdir(SPRAY_LOG_DIR)):
        day_path = os.path.join(SPRAY_LOG_DIR, day_name)
        if not os.path.isdir(day_path):
            continue
        for fname in sorted(os.listdir(day_path)):
            if not fname.endswith(".csv"):
                continue
            fpath = os.path.join(day_path, fname)
            try:
                with open(fpath, "r", newline="") as f:
                    rows = list(csv.DictReader(f))
            except OSError:
                continue
            if rows:
                records.append((fpath, rows[0]))
    return records


def rewrite_last_run_comment(comment):
    """Rewrites the most recent run's file with its comments field updated.
    Returns False if there are no runs logged yet."""
    records = read_run_records()
    if not records:
        return False
    filepath, row = records[-1]
    row["comments"] = comment
    write_run_record_row(filepath, row)
    return True


_current_run_record = None  # set by start_print() on success, consumed and cleared by _on_run_finished_log()


def _snapshot_run_record():
    """Snapshots the validated values that actually produced the job
    currently loaded as path_file -- the globals (SPRAYER_WIDTH, FEEDRATE,
    OVERRUN, NUM_PASSES), not raw textbox strings. Widget reads here
    (shape/width/length/units/path type/servo angle) mirror what
    regenerate_if_stale() just used to (re)generate path_file."""
    return RunRecord(
        timestamp_start=datetime.now().isoformat(timespec="seconds"),
        shape=lb.get(),
        width_mm=get_width(),
        length_mm=get_length(),
        units_as_entered=metric_option.get(),
        path_type=path_lb.get(),
        sprayer_width_mm=SPRAYER_WIDTH,
        feedrate=FEEDRATE,
        overrun_mm=OVERRUN,
        num_passes=NUM_PASSES,
        servo_angle=get_servo_angle(),
        continuous_servo=CONTINUOUS_SERVO_VAR.get(),
        gcode_filename=path_file,
    )


def _on_run_finished_log(record):
    """Subscribed to subscribe_run_finished(); completes and appends the
    RunRecord snapshotted when the run started. Runs for every stop reason
    (completed, user_stop, emergency_stop, external_cancel, error) -- there
    is no reason that skips logging."""
    global _current_run_record
    reason = record.get("reason")
    if _current_run_record is None:
        logger.warning(f"[Run Log] Run finished (reason={reason}) but no run record was snapshotted; nothing logged.")
        return

    end_dt = datetime.now()
    try:
        start_dt = datetime.fromisoformat(_current_run_record.timestamp_start)
        duration_s = round((end_dt - start_dt).total_seconds(), 1)
    except ValueError:
        duration_s = 0.0

    _current_run_record.timestamp_end = end_dt.isoformat(timespec="seconds")
    _current_run_record.duration_s = duration_s
    _current_run_record.stop_reason = reason
    _current_run_record.comments = comments_textbox.get("1.0", "end").strip()

    run_log_path = append_run_record(_current_run_record)
    logger.info(f"[Run Log] Run finished: reason={reason} duration_s={duration_s} -> logged to {run_log_path}")

    _current_run_record = None
    comments_textbox.delete("1.0", "end")
    refresh_run_table()


subscribe_run_finished(_on_run_finished_log)


def attach_comment_to_last_run():
    """'attach comment to last run' button: rewrites the last CSV row's
    comments field with whatever's currently in the comments box, for
    after-the-fact annotation."""
    comment = comments_textbox.get("1.0", "end").strip()
    if rewrite_last_run_comment(comment):
        logger.info("[Run Log] Attached comment to last run.")
        refresh_run_table()
    else:
        logger.warning("[Run Log] No runs logged yet; nothing to attach a comment to.")


_run_rows_by_iid = {}


def refresh_run_table():
    """Reloads every per-run file under SPRAY_LOG_DIR into run_tree, newest
    run first."""
    run_tree.delete(*run_tree.get_children())
    _run_rows_by_iid.clear()
    records = list(reversed(read_run_records()))
    for i, (filepath, row) in enumerate(records):
        iid = str(i)
        _run_rows_by_iid[iid] = (filepath, row)
        run_tree.insert("", "end", iid=iid, values=(
            row.get("timestamp_start", ""),
            row.get("shape", ""),
            row.get("path_type", ""),
            row.get("servo_angle", ""),
            row.get("continuous_servo", ""),
            row.get("duration_s", ""),
            row.get("stop_reason", ""),
        ))


def _on_run_row_double_click(event):
    """Opens an editable form for the double-clicked run -- every
    RunRecord field can be changed and saved, which rewrites that run's
    specific file in place and refreshes the table."""
    selected = run_tree.selection()
    if not selected:
        return
    entry = _run_rows_by_iid.get(selected[0])
    if not entry:
        return
    filepath, row = entry

    detail = tk.Toplevel(root)
    detail.title(f"Edit Run - {row.get('timestamp_start', '')}")
    detail.grid_columnconfigure(1, weight=1)

    field_entries = {}
    for i, key in enumerate(RUN_LOG_CSV_FIELDS):
        tk.Label(detail, text=key).grid(row=i, column=0, sticky="w", padx=8, pady=3)
        field_entry = tk.Entry(detail, width=50)
        field_entry.insert(0, row.get(key, ""))
        field_entry.grid(row=i, column=1, sticky="ew", padx=8, pady=3)
        field_entries[key] = field_entry

    def _save_edits():
        updated_row = {key: field_entries[key].get() for key in RUN_LOG_CSV_FIELDS}
        write_run_record_row(filepath, updated_row)
        logger.info(f"[Run Log] Updated run record: {filepath}")
        detail.destroy()
        refresh_run_table()

    save_button = tk.Button(detail, text="Save", command=_save_edits)
    save_button.grid(row=len(RUN_LOG_CSV_FIELDS), column=0, columnspan=2, pady=10)


###################
# START OF PROGRAM#
###################

#### SETUP #####
background_setup() #connects to arduino and octoprint server
# update_gui_coordinates()

ctk.set_default_color_theme("dark-blue")
ctk.set_appearance_mode("dark")  # forced (was following system light/dark) so every widget's
                                  # light/dark color pair resolves correctly against the Control/Log
                                  # tabs' background, which is now forced solid black below --
                                  # otherwise light-mode text colors would be unreadable against it

root = ctk.CTk()
root.title("Draw Substrate Boundary")

root.after(100, drain_octoprint_results)

root.grid_columnconfigure(0, weight=1)
root.grid_rowconfigure(0, weight=1)

## Top-level TabView: existing UI lives on "Control", run history on "Log"
main_tabview = ctk.CTkTabview(master=root)
main_tabview.grid(row=0, column=0, padx=0, pady=0, sticky="nsew")

control_tab = main_tabview.add("Control")  # add tab at the end
log_tab = main_tabview.add("Log")  # add tab at the end

control_tab.configure(fg_color="black")
log_tab.configure(fg_color="black")

control_tab.grid_columnconfigure(0, weight=1)
control_tab.grid_rowconfigure(0, weight=0) # Keeps tabview tight to the top
control_tab.grid_rowconfigure(1, weight=1)

## TabView (Dimensions / Additional inputs -- nested inside the Control tab)
tabview = ctk.CTkTabview(master=control_tab)
tabview.grid(row=0, column=0, padx=0, pady=0, sticky="nw")

dim_tab = tabview.add("Dimensions")  # add tab at the end
extra_tab = tabview.add("Additional")  # add tab at the end

###### DIMENSIONS INPUT ######
dimheading = ctk.CTkLabel(
            dim_tab, 
            text="Dimensions", 
            font=ctk.CTkFont(size=12, weight="bold"),
            text_color=("black", "white")
        )
dimheading.grid(row=0, column=0, padx=(4, 10), sticky="w")

dimheadingline = ctk.CTkFrame(
            dim_tab, 
            height=1, 
            # fg_color="#dbdbdb"
            fg_color=("black", "white")
        )
dimheadingline.grid(row=0, column=1, padx=(0, 5), pady=(4, 0), sticky="ew")

input_frame = ctk.CTkFrame(dim_tab, fg_color="transparent")
input_frame.grid(row=1, column=0, columnspan=2, padx=10, pady=0, sticky="ew")

width_label = ctk.CTkLabel(input_frame, text="Width:", font=ctk.CTkFont(size=12, weight="normal"))
width_label.grid(row=0, column=0, pady=2, sticky="w")
width_tb = ctk.CTkEntry(input_frame, height=5, width=100, placeholder_text="5")
width_tb.grid(row=0, column=1, padx=(100, 0), pady=5, sticky="e")

length_label = ctk.CTkLabel(input_frame, text="Length:", font=ctk.CTkFont(size=12, weight="normal"))
length_label.grid(row=1, column=0, pady=2, sticky="w")
length_tb = ctk.CTkEntry(input_frame, height=5, width=100, placeholder_text="5")
length_tb.grid(row=1, column=1, padx=(100, 0), pady=5, sticky="e")

unit_var = ctk.StringVar(value="mm")
metric_option = ctk.CTkSegmentedButton(
    input_frame, 
    values=["mm", "cm", "in"],
    variable=unit_var,
    dynamic_resizing=False,
    width=150,
    height=27
)
metric_option.grid(row=2, column=1, columnspan=2, pady=(7, 15), sticky="w")

###### SHAPE INPUT ######
shape_header_frame = ctk.CTkFrame(dim_tab, fg_color="transparent")
shape_header_frame.grid(row=2, column=0, columnspan=2, padx=0, pady=(0, 0), sticky="ew")
# shape_header_frame.grid_columnconfigure(1, weight=1)
shapeheading = ctk.CTkLabel(
            shape_header_frame, 
            text="Shape", 
            font=ctk.CTkFont(size=12, weight="bold"),
            text_color=("black", "white")
        )
shapeheading.grid(row=0, column=0, columnspan=1, padx=(4, 10), sticky="w")

shapeheadingline = ctk.CTkFrame(
            shape_header_frame, 
            height=1, 
            # fg_color="#dbdbdb"
            fg_color=("black", "white")
        )
shapeheadingline.grid(row=0, column=1, padx=(0, 5), pady=(4, 0), sticky="ew")

shape_frame = ctk.CTkFrame(shape_header_frame, fg_color="transparent")
shape_frame.grid(row=4, column=0, columnspan=2, padx=10, pady=10, sticky="ew")

shape_label = ctk.CTkLabel(shape_frame, font=("Lexend", 12), text="Select a shape:")
shape_label.grid(row=0, column=0, pady=(0, 0), padx=(0, 30))
lb = ctk.CTkOptionMenu(shape_frame, values=["--", "Rectangle", "Circle"],
                       height=20, 
                       command=shape_clicked)
lb.grid(row=0, column=1)

###### PATH INPUT ######
path_header_frame = ctk.CTkFrame(dim_tab, fg_color="transparent")
path_header_frame.grid(row=3, column=0, columnspan=2, padx=0, pady=(0, 0), sticky="ew")
pathheading = ctk.CTkLabel(
            path_header_frame, 
            text="Path", 
            font=ctk.CTkFont(size=12, weight="bold"),
            text_color=("black", "white")
        )
pathheading.grid(row=0, column=0, columnspan=1, padx=(4, 10), sticky="w")

pathheadingline = ctk.CTkFrame(
            path_header_frame, 
            height=1, 
            # fg_color="#dbdbdb"
            fg_color=("black", "white")
        )
pathheadingline.grid(row=0, column=1, padx=(0, 5), pady=(4, 0), sticky="ew")

path_frame = ctk.CTkFrame(path_header_frame, fg_color="transparent")
path_frame.grid(row=6, column=0, columnspan=2, padx=10, pady=10, sticky="ew")

path_label = ctk.CTkLabel(path_frame, font=("Lexend", 12), text="Select a path:")
path_label.grid(row=0, column=0, pady=(0, 0), padx=(0, 30))
path_lb = ctk.CTkOptionMenu(path_frame, 
                            values=["--", SPIRAL, CROSSHATCH, ZIGZAG, ANGLED, ISOTROPIC, OFFSET_RASTER],
                            command=path_clicked,
                            height=20)
path_lb.grid(row=0, column=1)

###### SERVO DEGREE SELECTION #######
servo_header_frame = ctk.CTkFrame(dim_tab, fg_color="transparent")
servo_header_frame.grid(row=4, column=0, columnspan=2, padx=0, pady=(0, 0), sticky="ew")
servoheading = ctk.CTkLabel(
            servo_header_frame, 
            text="Trigger", 
            font=ctk.CTkFont(size=12, weight="bold"),
            text_color=("black", "white")
        )
servoheading.grid(row=0, column=0, columnspan=1, padx=(4, 10), sticky="w")

servoheadingline = ctk.CTkFrame(
            servo_header_frame, 
            height=1, 
            # fg_color="#dbdbdb"
            fg_color=("black", "white")
        )
servoheadingline.grid(row=0, column=1, padx=(0, 0), pady=(4, 0), sticky="ew")

servo_frame = ctk.CTkFrame(servo_header_frame, fg_color="transparent")
servo_frame.grid(row=8, column=0, columnspan=2, padx=(15,0), pady=10, sticky="ew")

# Textbox for servo degrees 
servoDegreetb = ctk.CTkEntry(servo_frame, width=50, placeholder_text="0")
servoDegreetb.grid(row=0, column=0, pady=(0, 0), padx=(0, 50), sticky="e")
ctk.CTkButton(servo_frame, text="Move servo", command=move_servo).grid(row=0, column=1)

###### SERVO DEGREE SELECTION #######


###### NUM PASSES SELECTION #######
passes_frame = ctk.CTkFrame(extra_tab, fg_color="transparent")
passes_frame.grid(row=0, column=0, columnspan=2, padx=(5,0), pady=(0, 0), sticky="ew")

passes_label = ctk.CTkLabel(passes_frame, font=("Lexend", 13), text="Num. of Passes: ")
passes_label.grid(row=0, column=0, padx=(5, 45), pady=(0, 0))

numPassestb = ctk.CTkEntry(passes_frame, width=80, height=7)
numPassestb.insert(0, str(NUM_PASSES))   # prefill with default
numPassestb.grid(row=0, column=1, padx=(40, 0))

ctk.CTkButton(passes_frame, width=45, text="Set Passes", command=setNumPasses).grid(row=1,
                                                                                     column=1,  
                                                                                     padx=(40,0),
                                                                                     pady=(5, 15),
                                                                                     columnspan=2)
###### NUM PASSES SELECTION #######

###### SPRAYER WIDTH SELECTION #######
width_frame = ctk.CTkFrame(extra_tab, fg_color="transparent")
width_frame.grid(row=1, column=0, columnspan=2, padx=(5,0), pady=(10, 0), sticky="ew")

width_input_label = ctk.CTkLabel(width_frame, font=("Lexend", 13), text="Sprayer Width (mm): ")
width_input_label.grid(row=0, column=0, padx=(5, 22), pady=(0, 0))

sprayerWidthtb = ctk.CTkEntry(width_frame,  width=80, height=7)
sprayerWidthtb.insert(0, str(SPRAYER_WIDTH))   # prefill with default
sprayerWidthtb.grid(row=0, column=1, padx=(35, 0))

ctk.CTkButton(width_frame, width=45, text="Set Width", command=setSprayerWidth).grid(row=1, 
                                                                                     column=1,
                                                                                     padx=(35,0),
                                                                                     pady=(5, 15),
                                                                                     columnspan=2)
###### SPRAYER WIDTH SELECTION #######

###### OVERRUN SELECTION #######
overrun_frame = ctk.CTkFrame(extra_tab, fg_color="transparent")
overrun_frame.grid(row=2, column=0, columnspan=2, padx=(5,0), pady=(10, 0), sticky="ew")

overrun_label = ctk.CTkLabel(overrun_frame, font=("Lexend", 13), text="Overrun (mm):")
overrun_label.grid(row=0, column=0, padx=(5, 50), pady=(0, 0))

overruntb = ctk.CTkEntry(overrun_frame, width=80, height=7)
overruntb.insert(0, str(OVERRUN))   # prefill with default
overruntb.grid(row=0, column=1, padx=(50, 0))

ctk.CTkButton(overrun_frame, width=45, text="Set Overrun", command=setOverrun).grid(row=1, 
                                                                                    column=1,
                                                                                    padx=(48,0),
                                                                                    pady=(5, 15),
                                                                                    columnspan=2)
###### OVERRUN SELECTION #######

###### FEEDRATE SELECTION #######
feedrate_frame = ctk.CTkFrame(extra_tab, fg_color="transparent")
feedrate_frame.grid(row=3, column=0, columnspan=2, padx=(5,0), pady=(10, 0), sticky="ew")

feedrate_label = ctk.CTkLabel(feedrate_frame, font=("Lexend", 13), text="Feedrate (mm/min):")
feedrate_label.grid(row=0, column=0, padx=(5, 25), pady=(0, 0))

feedratetb = ctk.CTkEntry(feedrate_frame, width=80, height=7)
feedratetb.insert(0, str(FEEDRATE))   # prefill with default
feedratetb.grid(row=0, column=1, padx=(45, 10))

ctk.CTkButton(feedrate_frame, width=45, text="Set Feedrate", command=setFeedrate).grid(row=1,
                                                                                       column=1,
                                                                                       padx=(40,0),
                                                                                       pady=(5, 15),
                                                                                       columnspan=2)
###### FEEDRATE SELECTION #######

###### PASS DELAY SELECTION #######
passdelay_frame = ctk.CTkFrame(extra_tab, fg_color="transparent")
passdelay_frame.grid(row=4, column=0, columnspan=2, padx=(5,0), pady=(10, 0), sticky="ew")

passdelay_label = ctk.CTkLabel(passdelay_frame, font=("Lexend", 13), text="Pass Delay (s):")
passdelay_label.grid(row=0, column=0, padx=(5, 25), pady=(0, 0))

passdelaytb = ctk.CTkEntry(passdelay_frame, width=80, height=7)
passdelaytb.insert(0, str(PASS_DELAY_S))   # prefill with default
passdelaytb.grid(row=0, column=1, padx=(45, 10))

ctk.CTkButton(passdelay_frame, width=45, text="Set Pass Delay", command=setPassDelay).grid(row=1,
                                                                                            column=1,
                                                                                            padx=(40,0),
                                                                                            pady=(5, 15),
                                                                                            columnspan=2)
###### PASS DELAY SELECTION #######

###### CONTINUOUS SERVO SELECTION #######
continuous_servo_frame = ctk.CTkFrame(extra_tab, fg_color="transparent")
continuous_servo_frame.grid(row=5, column=0, columnspan=2, padx=(5,0), pady=(10, 0), sticky="ew")

continuous_servo_label = ctk.CTkLabel(
    continuous_servo_frame, font=("Lexend", 13), text="Hold Servo at Spray Angle Continuously:")
continuous_servo_label.grid(row=0, column=0, padx=(5, 10), pady=(0, 0), sticky="w")

CONTINUOUS_SERVO_VAR = ctk.BooleanVar(value=False)
continuous_servo_switch = ctk.CTkSwitch(continuous_servo_frame, text="", variable=CONTINUOUS_SERVO_VAR)
continuous_servo_switch.grid(row=0, column=1, padx=(10, 0), pady=(0, 0))
###### CONTINUOUS SERVO SELECTION #######

# ###### HEIGHT SELECTION #######
# height_frame = ctk.CTkFrame(extra_tab, fg_color="transparent")
# height_frame.grid(row=4, column=0, columnspan=2, padx=(15,0), pady=(0, 0), sticky="ew")

# height_label = ctk.CTkLabel(height_frame, text="Z height:")
# height_label.grid(row=0, column=0, padx=(0, 10), pady=(0, 0))

# heightEntry = ctk.CTkEntry(height_frame, width=15)
# heightEntry.grid(row=0, column=1)
# # tk.Button(control_frame, text="Move servo", command=move_servo).grid(row=10, column=0)
# ###### HEIGHT SELECTION #######

generate_button = ctk.CTkButton(control_tab, text="Generate!", command=finish)
generate_button.grid(row=1, column=0, pady=(0, 10))

###### MACHINE STATE LABEL #######
machine_state_str = ctk.StringVar(value=f"State: {machine_state.state.value}")
machine_state_label = ctk.CTkLabel(control_tab, textvariable=machine_state_str, font=ctk.CTkFont(size=12, weight="bold"))
machine_state_label.grid(row=1, column=1, pady=(0, 10), sticky="w")
###### MACHINE STATE LABEL #######

###### MACHINE / PRINT CONTROL #######
control_frame = ctk.CTkFrame(control_tab, fg_color="transparent")
control_frame.grid(row=3, column=0, columnspan=3, sticky="ew", padx=10, pady=(0, 10))

connect_button = ctk.CTkButton(control_frame, text="Connect", command=connect_machine)
connect_button.grid(row=0, column=0, padx=5, pady=5)

disconnect_button = ctk.CTkButton(control_frame, text="Disconnect", command=disconnect_machine)
disconnect_button.grid(row=0, column=1, padx=5, pady=5)

start_print_button = ctk.CTkButton(control_frame, text="Start Print", command=start_print)
start_print_button.grid(row=0, column=2, padx=5, pady=5)

stop_print_button = ctk.CTkButton(control_frame, text="Stop Print", command=stop_print)
stop_print_button.grid(row=0, column=3, padx=5, pady=5)

pause_print_button = ctk.CTkButton(control_frame, text="Pause Print", command=pause_print)
pause_print_button.grid(row=0, column=6, padx=5, pady=5)

resume_print_button = ctk.CTkButton(control_frame, text="Resume Print", command=resume_print)
resume_print_button.grid(row=0, column=7, padx=5, pady=5)

estop_button = ctk.CTkButton(
    control_frame, text="E-STOP", command=emergency_stop,
    fg_color="#B00020", hover_color="#7A0016", text_color="white",
    font=ctk.CTkFont(size=16, weight="bold"), width=120, height=50,
)
estop_button.grid(row=0, column=4, padx=(20, 5), pady=5)

reset_reconnect_button = ctk.CTkButton(
    control_frame, text="Reset & Reconnect", command=reset_and_reconnect,
    fg_color="#B8860B", hover_color="#8B6508",
)
reset_reconnect_button.grid(row=0, column=5, padx=5, pady=5)
reset_reconnect_button.grid_remove()  # only shown while ESTOPPED

estop_failure_banner = ctk.CTkLabel(
    control_tab, text="E-STOP SEND FAILED — MACHINE MAY STILL BE MOVING — USE PHYSICAL CUTOFF",
    fg_color="#B00020", text_color="white", font=ctk.CTkFont(size=16, weight="bold"),
    corner_radius=0,
)
estop_failure_banner.grid(row=4, column=0, columnspan=3, sticky="ew", pady=(0, 10))
estop_failure_banner.grid_remove()

def _show_estop_failure_banner():
    estop_failure_banner.grid()

def _hide_estop_failure_banner():
    estop_failure_banner.grid_remove()

###### G-CODE CONSOLE #######
gcode_console_frame = ctk.CTkFrame(control_tab, fg_color="transparent")
gcode_console_frame.grid(row=5, column=0, columnspan=3, sticky="ew", padx=10, pady=(0, 10))
gcode_console_frame.grid_columnconfigure(0, weight=1)

gcode_console_label = ctk.CTkLabel(gcode_console_frame, font=("Lexend", 12), text="Send Custom G-code:")
gcode_console_label.grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 2))

gcode_console_entry = ctk.CTkEntry(gcode_console_frame, placeholder_text="e.g. G28 X Y")
gcode_console_entry.grid(row=1, column=0, sticky="ew", padx=(0, 10))

def send_custom_gcode(event=None):
    command = gcode_console_entry.get().strip()
    if not command:
        return

    def _on_success(response):
        if response.status_code == 204:
            logger.info(f"Sent custom G-code: {command}")
        else:
            logger.error(f"Custom G-code failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to send custom G-code '{command}': {exc}")

    if machine_state.state == MachineState.PRINTING:
        logger.warning(f"Sending custom G-code while a print is active: {command}")
    octoprint_client.send_commands([command], on_success=_on_success, on_error=_on_error)
    gcode_console_entry.delete(0, "end")

gcode_console_entry.bind("<Return>", send_custom_gcode)

gcode_console_button = ctk.CTkButton(gcode_console_frame, text="Send", width=70, command=send_custom_gcode)
gcode_console_button.grid(row=1, column=1)
###### G-CODE CONSOLE #######

def _update_control_buttons(state):
    connect_button.configure(state="normal" if state == MachineState.DISCONNECTED else "disabled")
    disconnect_button.configure(state="normal" if state not in (MachineState.DISCONNECTED, MachineState.ESTOPPED) else "disabled")
    start_print_button.configure(state="normal" if (state == MachineState.IDLE and path_file != "") else "disabled")
    stop_print_button.configure(state="normal" if state in (MachineState.PRINTING, MachineState.PAUSED) else "disabled")
    pause_print_button.configure(state="normal" if state == MachineState.PRINTING else "disabled")
    resume_print_button.configure(state="normal" if state == MachineState.PAUSED else "disabled")
    estop_button.configure(state="normal" if state != MachineState.DISCONNECTED else "disabled")
    if state == MachineState.ESTOPPED:
        reset_reconnect_button.grid()
    else:
        reset_reconnect_button.grid_remove()

_previous_machine_state = machine_state.state

def _on_completion_servo_zero(response):
    if response.status_code != 204:
        logger.error(f"Failed to zero servo on completion: {response.status_code} - {response.text}")

def _on_completion_servo_zero_error(exc):
    logger.error(f"Failed to zero servo on completion: {exc}")

def _on_progress_observed(progress):
    # Retains the freshest progress reading seen *while actually PRINTING or
    # PAUSED* (a paused run is still an active, unfinished run), so post-run
    # noise (a reset/None reading right after completion or cancellation)
    # never overwrites the meaningful last-observed value that
    # request_close()'s close-time tiebreaker falls back on.
    if machine_state.state in (MachineState.PRINTING, MachineState.PAUSED) and progress:
        _run_evidence['last_known_progress'] = progress

def _progress_indicates_completion(progress):
    if not progress:
        return False
    completion = progress.get("completion")
    if completion is not None and completion >= COMPLETION_THRESHOLD_PERCENT:
        return True
    filepos = progress.get("filepos")
    size = progress.get("size")
    if filepos is not None and size is not None and size > 0 and filepos >= size:
        return True
    return False

def _on_flags_observed(flags):
    # Evidence only, never a closer: records whether any poll observed the
    # printer actively cancelling, independent of discrete state transitions
    # -- a fast cancel can complete between two poll ticks and skip the
    # STOPPING state entirely. A GUI-initiated stop also causes OctoPrint to
    # report cancelling=true, but gui_stop_requested outranks this in the
    # classifier's fixed precedence, so that overlap is harmless.
    if flags and flags.get("cancelling"):
        _run_evidence['cancelling_observed'] = True

def _on_machine_state_changed(new_state):
    global _previous_machine_state
    machine_state_str.set(f"State: {new_state.value}")
    _update_control_buttons(new_state)
    if new_state != MachineState.ESTOPPED:
        _hide_estop_failure_banner()

    if new_state == MachineState.IDLE and _previous_machine_state in (MachineState.PRINTING, MachineState.PAUSED, MachineState.STOPPING):
        request_close()
    elif new_state in (MachineState.ERROR, MachineState.DISCONNECTED):
        # No dangling runs: records evidence and requests a close regardless
        # of which state the run was in right before (PRINTING, STOPPING,
        # ...); request_close() itself is a no-op if there's no active run.
        _run_evidence['error_or_disconnect_observed'] = True
        request_close()

    _previous_machine_state = new_state

def _on_progress_update_head_marker(progress):
    """Drives the live head marker's target from OctoPrint's streamed filepos
    while a job is running or paused. No-ops for other states (mark_progress
    is a no-op when no path is loaded, and idle-time position is driven by
    jog_machine's set_head_target() calls instead). Also mirrors the
    interpolated position into CURRENT_X/Y so the X/Y textual readout tracks
    the head during printing too, not just during jogging."""
    global CURRENT_X, CURRENT_Y
    if progress and machine_state.state in (MachineState.PRINTING, MachineState.PAUSED):
        path_viewer.mark_progress(progress.get("filepos"))
        target = path_viewer.get_head_target()
        if target is not None:
            CURRENT_X, CURRENT_Y = target

machine_state.subscribe(_on_machine_state_changed)
machine_state.subscribe_flags(_on_flags_observed)
machine_state.subscribe_progress(_on_progress_observed)
machine_state.subscribe_progress(_on_progress_update_head_marker)
machine_state.subscribe_estop_corroboration(_on_estop_corroborated)
_update_control_buttons(machine_state.state)
machine_state.start_polling(500)  # 2Hz. This was briefly dropped to 300ms, reverted to 1000ms after a
                                   # GUI freeze -- but that freeze turned out to be an unrelated logging
                                   # deadlock (TextLogHandler touching a Tk widget from a background
                                   # thread), now fixed at the root, plus MAX_DRAIN_PER_TICK capping
                                   # drain_octoprint_results() so a backlog can't stall the event loop
                                   # either way. Polling rate itself was never actually the problem.
                                   # 500ms is a deliberately modest step up from 1000ms (not back to the
                                   # 300ms that coincided with the original report) to keep the live head
                                   # marker/X-Y readout more responsive during printing without loading
                                   # the single worker thread much harder. If GUI freezes ever recur,
                                   # this is the first thing to revert -- but check for a real deadlock
                                   # with `py-spy dump --pid <pid>` first rather than assuming it's this.
###### MACHINE / PRINT CONTROL #######

###### LOG / FEEDBACK BOX #######
log_frame = tk.Frame(control_tab, bg="black")
log_frame.grid(row=2, column=0, columnspan=3, sticky="ew", padx=10, pady=5)

tk.Label(log_frame, text="Log:", font=("Lexend", 12), bg="black", fg="white").pack(anchor="w")

log_scrollbar = tk.Scrollbar(log_frame)
log_scrollbar.pack(side="right", fill="y")

log_box = tk.Text(log_frame, height=8, state="disabled", yscrollcommand=log_scrollbar.set,
                   bg="black", fg="white", insertbackground="white")
log_box.pack(fill="x")
log_scrollbar.config(command=log_box.yview)

gui_handler = TextLogHandler(log_box)
gui_handler.setFormatter(logging.Formatter('%(levelname)s: %(message)s'))
logger.addHandler(gui_handler)

def _drain_log_queue():
    gui_handler.drain()
    root.after(100, _drain_log_queue)

_drain_log_queue()
###### LOG / FEEDBACK BOX #######

# ##### White Canvas above selectors
canvas = tk.Canvas(control_tab, width=CANVAS_W, height=CANVAS_H, bg="white")
canvas.grid(row = 0, column=1) # Put the Canvas in row 0, col 0
# #####

path_viewer = PathViewer(canvas)
path_viewer.viewport.fit((-50.0, -50.0, 50.0, 50.0))  # sane default zoom before any shape is picked
path_viewer.redraw_full()

def _animate_head_marker():
    path_viewer.animate_tick()
    root.after(HEAD_ANIMATION_INTERVAL_MS, _animate_head_marker)

_animate_head_marker()

##### Jog Panel #######
jog_panel = ctk.CTkFrame(control_tab, fg_color="transparent", width=270)
jog_panel.grid_propagate(False)
jog_panel.grid(row=0, column=2, padx=(20, 20), pady=(30, 0), sticky="nswe")

jog_panel.grid_columnconfigure(0, weight=1)
jog_panel.grid_columnconfigure(1, weight=1)
jog_panel.grid_columnconfigure(2, weight=1)

jog_panel.grid_rowconfigure(0, weight=1)  # Top buffer spring
jog_panel.grid_rowconfigure(7, weight=1)  # Bottom buffer spring

# jogpanel_label = ctk.CTkLabel(jog_panel, font=ctk.CTkFont(size=15, weight="bold"), text="Work Home Coordinates:")
# jogpanel_label.grid(row=0, columnspan=3, column=0)

workhome_move = ctk.CTkButton(jog_panel, text="Current Work Home", width=30, height=30, command=lambda: jog_machine("MOVE"))
workhome_move.grid(row=0, column=0, columnspan=3, pady=(20), padx=(0, 0))

xbutton_left = ctk.CTkButton(jog_panel, text="◀", width=40, height=40, command=lambda: jog_machine("X-"))
xbutton_left.grid(row=2, column=0, pady=(20), sticky="ns")
xbutton_right = ctk.CTkButton(jog_panel, text="▶", width=40, height=40, command=lambda: jog_machine("X+"))
xbutton_right.grid(row=2, column=2, pady=(20))

ybutton_top = ctk.CTkButton(jog_panel, text="▲", width=40, height=40, command=lambda: jog_machine("Y+"))
ybutton_top.grid(row=1, column=1, padx=(20), pady=(0, 0))
ybutton_bottom = ctk.CTkButton(jog_panel, text="▼", width=40, height=40, command=lambda: jog_machine("Y-"))
ybutton_bottom.grid(row=3, column=1, padx=(20), pady=(0, 0))

zbutton_top = ctk.CTkButton(jog_panel, text="▲", width=40, height=40, command=lambda: jog_machine("Z+"))
zbutton_top.grid(row=1, column=3, padx=(35, 0), pady=(0, 0))
zbutton_bottom = ctk.CTkButton(jog_panel, text="▼", width=40, height=40, command=lambda: jog_machine("Z-"))
zbutton_bottom.grid(row=3, column=3, padx=(35, 0), pady=(0, 0))

workhome_button = ctk.CTkButton(jog_panel, font=("Lexend", 25), text="⌂", width=50, height=50, command=lambda: jog_machine("HOME"))
workhome_button.grid(row=2, column=1, pady=(0, 0))

button_var = ctk.StringVar(value="1mm")
jog_option = ctk.CTkSegmentedButton(
    jog_panel, 
    values=["1mm", "10mm", "100mm"],
    variable=button_var,
    dynamic_resizing=False,
    width=170,
    height=30
)
jog_option.grid(row=4, column=0, columnspan=3, padx=(10, 0), pady=(20, 0), sticky="w")

jog_speed_label = ctk.CTkLabel(jog_panel, font=ctk.CTkFont(size=12), text="Jog Speed (mm/min):")
jog_speed_label.grid(row=5, column=0, columnspan=3, padx=(10, 0), pady=(10, 0), sticky="w")

jog_speed_tb = ctk.CTkEntry(jog_panel, width=80, height=7)
jog_speed_tb.insert(0, str(JOG_FEEDRATE))  # prefill with default
jog_speed_tb.grid(row=6, column=0, columnspan=2, padx=(10, 0), pady=(5, 0), sticky="w")

ctk.CTkButton(jog_panel, width=45, text="Set", command=set_jog_speed).grid(
    row=6, column=2, padx=(0, 10), pady=(5, 0), sticky="w")

x_coord_str = ctk.StringVar(value="X: 0.0 mm")
y_coord_str = ctk.StringVar(value="Y: 0.0 mm")
z_coord_str = ctk.StringVar(value="Z: 0.0 mm")

x_display = ctk.CTkLabel(jog_panel, textvariable=x_coord_str, font=ctk.CTkFont(size=14, weight="bold"), text_color="#3b8ed0")
x_display.grid(row=7, column=0, columnspan=2, padx=(0, 40))

y_display = ctk.CTkLabel(jog_panel, textvariable=y_coord_str, font=ctk.CTkFont(size=14, weight="bold"), text_color="#3b8ed0")
y_display.grid(row=7, column=1, columnspan=2, padx=(30,0))

z_display = ctk.CTkLabel(jog_panel, textvariable=z_coord_str, font=ctk.CTkFont(size=14, weight="bold"), text_color="#3b8ed0")
z_display.grid(row=7, column=2, columnspan=2, padx=(30,0))
update_gui_coordinates()

panel_note = ctk.CTkLabel(jog_panel, text="Click ⌂ to home the machine!")
panel_note.grid(row=8, columnspan=3, column=0, pady=(5, 0))
##### Jog Panel #######

##### Log Tab (run history) #######
log_tab.grid_columnconfigure(0, weight=1)
log_tab.grid_rowconfigure(3, weight=1)

csv_path_label = ctk.CTkLabel(
    log_tab, text=f"Logs folder: {SPRAY_LOG_DIR} (one file per run, under a folder per day)",
    font=ctk.CTkFont(size=11), text_color=("black", "white")
)
csv_path_label.grid(row=0, column=0, padx=10, pady=(10, 5), sticky="w")

comments_frame = ctk.CTkFrame(log_tab, fg_color="transparent")
comments_frame.grid(row=1, column=0, padx=10, pady=5, sticky="ew")
comments_frame.grid_columnconfigure(0, weight=1)

ctk.CTkLabel(comments_frame, text="Comments (saved with the run when it ends):").grid(
    row=0, column=0, sticky="w")
comments_textbox = ctk.CTkTextbox(comments_frame, height=60)
comments_textbox.grid(row=1, column=0, pady=(2, 5), sticky="ew")

log_buttons_frame = ctk.CTkFrame(log_tab, fg_color="transparent")
log_buttons_frame.grid(row=2, column=0, padx=10, pady=(0, 10), sticky="ew")

attach_comment_button = ctk.CTkButton(
    log_buttons_frame, text="Attach comment to last run", command=attach_comment_to_last_run)
attach_comment_button.grid(row=0, column=0, padx=(0, 10))

refresh_runs_button = ctk.CTkButton(log_buttons_frame, text="Refresh", command=refresh_run_table)
refresh_runs_button.grid(row=0, column=1)

table_frame = ctk.CTkFrame(log_tab, fg_color="transparent")
table_frame.grid(row=3, column=0, padx=10, pady=(0, 10), sticky="nsew")
table_frame.grid_columnconfigure(0, weight=1)
table_frame.grid_rowconfigure(0, weight=1)

run_tree_style = ttk.Style()
run_tree_style.theme_use("clam")  # the default ttk theme mostly ignores background/foreground overrides
run_tree_style.configure("Treeview", background="black", foreground="white", fieldbackground="black")
run_tree_style.configure("Treeview.Heading", background="black", foreground="white")
run_tree_style.map("Treeview", background=[("selected", "#333333")], foreground=[("selected", "white")])

run_tree_columns = ("timestamp_start", "shape", "path_type", "servo_angle", "continuous_servo", "duration_s", "stop_reason")
run_tree = ttk.Treeview(table_frame, columns=run_tree_columns, show="headings", height=15)
for col, heading in zip(run_tree_columns,
                         ["Start Time", "Shape", "Path Type", "Servo Angle", "Continuous Servo", "Duration (s)", "Stop Reason"]):
    run_tree.heading(col, text=heading)
    run_tree.column(col, width=130, anchor="w")
run_tree.grid(row=0, column=0, sticky="nsew")

run_tree_scrollbar = ttk.Scrollbar(table_frame, orient="vertical", command=run_tree.yview)
run_tree.configure(yscrollcommand=run_tree_scrollbar.set)
run_tree_scrollbar.grid(row=0, column=1, sticky="ns")

run_tree.bind("<Double-1>", _on_run_row_double_click)

refresh_run_table()
##### Log Tab (run history) #######

root.mainloop()

# =========================
# GEOMETRY
# =========================
# print(points)
# polygon = Polygon(points)


# =========================
# RUN TEST
# =========================
# default_rect_path_generator()
# default_circle_path_generator()

# spiral = spiral_paths(polygon, SPRAYER_WIDTH)
# raster = raster_paths(polygon, SPRAYER_WIDTH)
# cross  = crosshatch_paths(polygon, SPRAYER_WIDTH)

# write_gcode("spiral.nc", spiral)
# write_gcode("raster.nc", raster)
# write_gcode("crosshatch.nc", cross)

# print("Generated:")
# print(" - spiral.nc")
# print(" - raster.nc")
# print(" - crosshatch.nc")
# print("Open in Candle to preview & run")
