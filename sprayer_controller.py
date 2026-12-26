import tkinter as tk
import customtkinter as ctk
from tkinter import ttk
from tkinter import messagebox as mb
from tkinter import font as tkfont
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
import shutil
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
RECOMMENDED_FEEDRATE = 800  # mm/min; shown on the main page as the recommended spray speed
FEEDRATE = RECOMMENDED_FEEDRATE  #default
PLUME_WIDTH_MM = 3.5  # width of the spray plume on the substrate (3-4 mm for this sprayer); paths stay PLUME/2 inside the edge
EDGE_ROW_PULL_MM = 0.25  # how far a raster row that only grazes a curved edge (circle top/bottom) is pulled inward to get a real line
NUM_PASSES = 1
PASS_DELAY_S = 5  # seconds to dwell/cool down between passes (DWELL block in write_gcode())
JOG_FEEDRATE = 800  # mm/min used for manual jog moves (separate from the spray-path FEEDRATE)
# mm/min for every G0 in a job. A G0 with no F runs at the last speed used, and
# after a board reset that is Marlin's default of 4000 mm/min (53,000 steps/s at
# 800 steps/mm): the first job after a reset never reached the work home.
TRAVEL_FEEDRATE = 800
AIR_VALVE_FAN = 0          # Marlin fan index driving the air valve: fan 0 = RAMPS D9 fan MOSFET output (M106/M107, no reflash needed)
AIR_SETTLE_MS = 150        # ms to let pressure build after the valve opens, for unclog and resume only: on a normal
                           # line the air comes on with no wait, so it starts as the head starts moving
AIR_OFF_SETTLE_MS = 200    # ms to wait after closing the valve before moving on. Marlin applies a fan change on its
                           # ~10 Hz housekeeping tick, and the hose needs a moment to bleed down, so moving off
                           # immediately after M107 would carry a short burst of spray into the transit
# ---- Syringe pump on the Z stepper driver (see SYRINGE_PUMP.md) ----
# The Z axis is no longer a height: the NEMA 17 of a syringe pump is plugged
# into the RAMPS Z driver and driven as the Z axis of every sprayed G1 move,
# so the plunger advances in exact proportion to the distance sprayed and
# stops with the head. Needs no firmware change: M92/M203/M201 set the Z
# steps-per-mm and limits at runtime in the job header (no EEPROM on this
# build, so they're resent every job and before every manual push).
PUMP_MOTOR_STEPS_PER_REV = 200  # 1.8 deg stepper (NEMA 17)
PUMP_FLOW_ML_H = 5.0            # flow while spraying, mL per hour (PUMP_MODE_RATE)
PUMP_MODE_RATE = "mL/h"         # pump at a fixed flow rate while spraying
PUMP_MODE_PASS = "mL/pass"      # dispense a set volume over each pass's sprayed lines
PUMP_MODE = PUMP_MODE_RATE
PUMP_ML_PER_PASS = 0.5          # volume per pass (PUMP_MODE_PASS)
PUMP_MAX_PLUNGER_MM_S = 5.0     # a job needing a faster plunger than this is refused (firmware Z max is 5 mm/s)
# Standard syringes, (name, nominal volume mL, inner/plunger diameter mm): the
# diameters every syringe-pump controller ships with (Harvard Apparatus / New
# Era reference tables). Picking one on the Pump tab fills the diameter in;
# "Custom" keeps the diameter as a typed field for anything not listed.
SYRINGES = [
    ("Hamilton 100 uL (1710)", 0.1, 1.457),
    ("Hamilton 250 uL (1725)", 0.25, 2.304),
    ("Hamilton 500 uL (1750)", 0.5, 3.256),
    ("Hamilton 1 mL (1001)", 1.0, 4.61),
    ("Hamilton 2.5 mL (1002)", 2.5, 7.28),
    ("Hamilton 5 mL (1005)", 5.0, 10.30),
    ("Hamilton 10 mL (1010)", 10.0, 14.57),
    ("Hamilton 25 mL (1025)", 25.0, 23.03),
    ("Hamilton 50 mL (1050)", 50.0, 32.57),
    ("BD 1 mL", 1.0, 4.78),
    ("BD 3 mL", 3.0, 8.66),
    ("BD 5 mL", 5.0, 12.06),
    ("BD 10 mL", 10.0, 14.50),
    ("BD 20 mL", 20.0, 19.13),
    ("BD 30 mL", 30.0, 21.70),
    ("BD 60 mL", 60.0, 26.70),
    ("Terumo 1 mL", 1.0, 4.70),
    ("Terumo 3 mL", 3.0, 8.95),
    ("Terumo 5 mL", 5.0, 13.00),
    ("Terumo 10 mL", 10.0, 15.80),
    ("Terumo 20 mL", 20.0, 20.15),
    ("Terumo 30 mL", 30.0, 23.10),
    ("Terumo 60 mL", 60.0, 29.10),
    ("Norm-Ject 1 mL", 1.0, 4.69),
    ("Norm-Ject 3 mL", 3.0, 9.65),
    ("Norm-Ject 5 mL", 5.0, 12.45),
    ("Norm-Ject 10 mL", 10.0, 15.90),
    ("Norm-Ject 20 mL", 20.0, 20.05),
    ("Norm-Ject 30 mL", 30.0, 22.90),
    ("Norm-Ject 50 mL", 50.0, 29.20),
]
SYRINGE_CUSTOM = "Custom"
PUMP_SYRINGE = "BD 10 mL"       # the syringe in the pump (a SYRINGES name, or SYRINGE_CUSTOM)
PUMP_SYRINGE_ID_MM = 14.5       # its inner (plunger) diameter; typed by hand only when PUMP_SYRINGE is Custom
PUMP_LEAD_MM = 8.0             # plunger travel per motor revolution = leadscrew lead (TR8x8 = 8, TR8x2 = 2, M5 rod = 0.8)
PUMP_MICROSTEPS = 16            # Z driver jumpers on the RAMPS (all three fitted = 1/16)
PUMP_Z_MAX_FEED_FLOOR_MM_S = 5.0    # firmware DEFAULT_MAX_FEEDRATE for Z; never lowered below this
PUMP_Z_ACCEL_FLOOR_MM_S2 = 100.0    # firmware DEFAULT_MAX_ACCELERATION for Z; never lowered below this
XY_MAX_ACCEL_MM_S2 = 3000.0         # firmware DEFAULT_MAX_ACCELERATION for X/Y: sizes the pump-axis accel limit so it never slows the head
# ---- Unclog cycle and clog reminder (see AIR_VALVE_RELAY.md) ----
UNCLOG_WIGGLE_DEG = 10          # default +/- sweep around the unclog angle (0 = hold still)
UNCLOG_DURATION_S = 30          # default length of the unclog cycle
UNCLOG_SWEEP_DEG_PER_S = 10.0   # how slowly the trigger sweeps back and forth: 1 degree per 100 ms
UNCLOG_REMINDER_S = 30 * 60     # remind to unclog after every 30 min of actual spraying since the last unclog
UNCLOG_GCODE = "unclog.gcode"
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
original_paths = []  # the current path's polylines ("DWELL" between passes); rebuilt by path_clicked()
CURRENT_X = 0.0
CURRENT_Y = 0.0
CURRENT_Z = 0.0
shape_to_draw = None

WORK_HOME_STATE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "work_home_state.json")


PUMP_STATE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pump_state.json")


def _load_pump_reverse():
    """The Reverse Pump Direction switch is a property of how this machine's
    pump motor is wired, so it is remembered across restarts (it used to
    reset to off on every launch -- forgetting it makes a job withdraw)."""
    try:
        with open(PUMP_STATE_PATH, "r") as f:
            return bool(json.load(f).get("reverse", False))
    except (OSError, ValueError, AttributeError):
        return False


def _save_pump_reverse(reverse):
    try:
        with open(PUMP_STATE_PATH, "w") as f:
            json.dump({"reverse": bool(reverse)}, f)
    except OSError as e:
        logger.error(f"Could not save {PUMP_STATE_PATH}: {e}")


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
# Marlin is built with BAUDRATE 250000. OctoPrint's autodetect (115200 first, then
# 250000 on the same open port) has never found this board, so the Connect
# button must name the rate explicitly.
ARDUINO_BAUD = int(_config.get("arduino_baud", 250000))
OCTOPRINT_PORT = _config["octoprint_port"]
OCTOPRINT_URL = _config["octoprint_url"]
API_KEY = _config["api_key"]

logging.basicConfig(level=logging.DEBUG, format='%(levelname)s: %(message)s')
logger = logging.getLogger()
# urllib3 logs every HTTP request at DEBUG; with OctoPrint polled twice a
# second that flooded the GUI log box and buried the app's own messages.
logging.getLogger("urllib3").setLevel(logging.WARNING)

LOG_FORMAT = logging.Formatter('%(asctime)s %(levelname)s: %(message)s', datefmt='%H:%M:%S')
APP_LOG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sprayer_app.log")
try:
    # Everything the GUI log box shows also goes to disk, so a session's log
    # survives the window closing (or the box being trimmed).
    from logging.handlers import RotatingFileHandler
    _file_handler = RotatingFileHandler(APP_LOG_PATH, maxBytes=2_000_000, backupCount=3)
    _file_handler.setFormatter(logging.Formatter('%(asctime)s %(levelname)s %(threadName)s: %(message)s'))
    logger.addHandler(_file_handler)
except OSError as e:
    print(f"Could not open app log file {APP_LOG_PATH}: {e}")

_log_message_queue = queue.Queue()
MAX_LOG_LINES = 2000          # log box keeps only the newest lines; the full log is in APP_LOG_PATH
MAX_LOG_DRAIN_PER_TICK = 200  # caps how many queued messages one drain() inserts, so a burst can't stall the UI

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
    widget, always from the main thread.

    The handler is attached at startup with no widget yet, so messages logged
    before the log box exists are queued rather than lost; attach_widget()
    hands it the box once the GUI is built."""
    def __init__(self, text_widget=None):
        super().__init__()
        self.text_widget = text_widget

    def attach_widget(self, text_widget):
        self.text_widget = text_widget

    def emit(self, record):
        try:
            _log_message_queue.put(self.format(record))
        except Exception:
            self.handleError(record)

    def drain(self):
        if self.text_widget is None:
            return
        msgs = []
        while len(msgs) < MAX_LOG_DRAIN_PER_TICK:
            try:
                msgs.append(_log_message_queue.get_nowait())
            except queue.Empty:
                break
        if not msgs:
            return
        # Only auto-scroll if the user is already at the bottom, so reading
        # older lines isn't interrupted by new ones arriving.
        at_bottom = self.text_widget.yview()[1] >= 0.999
        self.text_widget.config(state="normal")
        self.text_widget.insert("end", "\n".join(msgs) + "\n")
        line_count = int(self.text_widget.index("end-1c").split(".")[0])
        if line_count > MAX_LOG_LINES:
            self.text_widget.delete("1.0", f"{line_count - MAX_LOG_LINES}.0")
        self.text_widget.config(state="disabled")
        if at_bottom:
            self.text_widget.see("end")


gui_handler = TextLogHandler()
gui_handler.setFormatter(LOG_FORMAT)
logger.addHandler(gui_handler)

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
        configured port (e.g. its Virtual Printer) via autoconnect. The baud
        rate is always given: OctoPrint's autodetect fails on this board."""
        def _do():
            payload = {
                "command": "connect",
                "printerProfile": "_default",
                "baudrate": ARDUINO_BAUD,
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

    def set_serial_log(self, enabled, on_success=None, on_error=None):
        """POST api/settings serial.log -- OctoPrint only records the
        printer's replies (e.g. to M119) in serial.log while this is on."""
        def _do():
            return self._session.post(
                f"{self.base_url}api/settings", headers=self._json_headers(),
                json={"serial": {"log": bool(enabled)}}, timeout=5,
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
        self._polls_in_flight = 0
        self._disconnect_since = None  # monotonic time DISCONNECTED was first observed during a job (debounce)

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
        # Skip this tick if the previous poll's requests haven't all come back
        # yet. Without this, a slow OctoPrint (an upload, a busy Pi) let polls
        # pile up in the single worker queue, so user commands -- Stop, Pause,
        # jogs -- sat behind a backlog of stale status requests, and the state
        # shown lagged further and further behind reality.
        if self._polls_in_flight == 0:
            self._polls_in_flight = 3
            self.client.get_connection(on_success=self._poll_done(self._on_connection),
                                       on_error=self._poll_done(self._on_connection_error))
            self.client.get_printer(on_success=self._poll_done(self._on_printer),
                                    on_error=self._poll_done(self._on_printer_error))
            self.client.get_job(on_success=self._poll_done(self._on_job_progress),
                                on_error=self._poll_done(self._on_job_progress_error))
        root.after(interval_ms, lambda: self._poll_once(interval_ms))

    def _poll_done(self, callback):
        def _wrapped(payload):
            self._polls_in_flight = max(0, self._polls_in_flight - 1)  # before callback, so a raising callback can't wedge polling
            callback(payload)
        return _wrapped

    @staticmethod
    def _extract_progress(data):
        progress = data.get("progress") or {}
        job = data.get("job") or {}
        file_info = job.get("file") or {}
        return {
            "completion": progress.get("completion"),
            "filepos": progress.get("filepos"),
            "size": file_info.get("size"),
            "name": file_info.get("name"),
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
            self._set_disconnected()
            return
        if self._last_connected is None:
            return  # haven't heard from api/connection yet this session

        flags = self._last_flags
        if not flags:
            # Connected per api/connection, but api/printer has no flags yet
            # (e.g. a transient 409 right after connect/disconnect).
            self._set_disconnected()
            return

        self._disconnect_since = None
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
            self._set_disconnected()

    def _set_disconnected(self):
        """DISCONNECTED, debounced while a job is active: one timed-out or
        409 poll mid-print used to flip the state to DISCONNECTED, which
        closed the run (logged as an error) and zeroed the servo/air while the
        machine was still printing. It must now persist for
        DISCONNECT_GRACE_S before it counts; a real disconnect keeps failing
        and still gets through, just a few seconds later."""
        if self.state in (MachineState.PRINTING, MachineState.PAUSED, MachineState.STOPPING):
            now = time.monotonic()
            if self._disconnect_since is None:
                self._disconnect_since = now
                logger.debug("Lost contact with the printer mid-job; waiting to see if it's transient.")
            if now - self._disconnect_since < DISCONNECT_GRACE_S:
                return
        self._disconnect_since = None
        self._set_state(MachineState.DISCONNECTED)


DISCONNECT_GRACE_S = 3.0  # how long "no printer" must persist mid-job before it counts (see _set_disconnected)
MAX_DRAIN_PER_TICK = 20  # caps how many queued OctoPrint results drain_octoprint_results() processes per tick

result_queue = queue.Queue()
octoprint_client = OctoPrintClient(OCTOPRINT_URL, API_KEY, result_queue)
STATE_DEBUG = "--state-debug" in sys.argv
machine_state = MachineStateManager(octoprint_client, debug=STATE_DEBUG)

JOB_ACTIVE_STATES = (MachineState.PRINTING, MachineState.PAUSED, MachineState.STOPPING)

def _job_active():
    return machine_state.state in JOB_ACTIVE_STATES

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
    global _run_active, _unclog_active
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
    record = {"reason": reason, "last_known_completion_percent": completion_percent, "unclog": _unclog_active}
    logger.info(f"{'Unclog cycle' if _unclog_active else 'Run'} finished: reason={reason} last_known_completion_percent={completion_percent}")

    if reason == "completed":
        # Belt-and-suspenders only for this path: user_stop/emergency_stop
        # each zero the servo directly themselves elsewhere, and an external
        # cancel is already covered by OctoPrint's afterPrintCancelled script.
        octoprint_client.send_commands(_spray_off_commands(), on_success=_on_completion_servo_zero, on_error=_on_completion_servo_zero_error)
    elif reason in ("external_cancel", "error") and _run_uses_air_cut():
        # OctoPrint's afterPrintCancelled script zeros the servo but knows
        # nothing about the air valve, so close it from here too.
        octoprint_client.send_commands(_spray_off_commands(), on_success=_on_completion_servo_zero, on_error=_on_completion_servo_zero_error)

    for cb in run_finished_subscribers:
        cb(record)
    _unclog_active = False  # after the subscribers, which still need to know what kind of run this was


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
def _ring_from_left(coords):
    """A closed ring re-started at its left-most point (lowest of those for a
    tie, i.e. a rectangle's bottom-left corner). Shapely starts a circle's
    ring at its right-most point, so with spraying starting at the work home
    a circle used to land entirely to the left of it; starting from the left
    edge puts every shape to the right of the work home, like the rectangle."""
    pts = list(coords)
    if len(pts) > 1 and pts[0] == pts[-1]:
        pts = pts[:-1]
    if not pts:
        return list(coords)
    i = min(range(len(pts)), key=lambda k: (round(pts[k][0], 6), pts[k][1]))
    pts = pts[i:] + pts[:i]
    return pts + [pts[0]]


def spiral_paths(poly, spacing):
    """Concentric rings `spacing` apart, outermost first: each ring is the
    outline of poly inset by a further `spacing`."""
    paths = []
    p = poly
    # The outermost ring is always sprayed (a small part still gets its
    # outline); further rings only while there's real area left inside.
    while not p.is_empty and (not paths or p.area > spacing ** 2):
        if p.geom_type != "Polygon":
            # buffer(-spacing) split a concave region in two; follow the largest piece
            p = max(p.geoms, key=lambda g: g.area)
        paths.append(_ring_from_left(p.exterior.coords))
        p = p.buffer(-spacing)
    return paths


def _raster_rows(lo, hi, spacing, phase=0.0):
    """Row positions for a raster fill between lo and hi (mm), both ends
    included, at an even pitch no larger than spacing. Including the ends
    puts the first/last line right at the edge of the spray region, so its
    plume reaches the substrate edge; the pitch is shrunk (never stretched)
    so the span is tiled exactly instead of leaving an uncovered strip of up
    to one spacing at the far side, as the old np.arange(miny, maxy, spacing)
    did. phase (0..1) shifts every row by that fraction of a pitch -- used by
    the offset zigzag's extra passes so they land between the first pass's
    lines."""
    span = hi - lo
    if span <= 1e-9:
        return [lo]
    n = max(1, int(math.ceil(span / spacing - 1e-9)))
    pitch = span / n
    rows = [lo + pitch * (i + phase) for i in range(n + 1)]
    return [r for r in rows if r <= hi + 1e-9]


def _clip_line_to_poly(line, poly):
    """The pieces of line that lie inside poly, as coordinate lists."""
    clipped = line.intersection(poly)
    if clipped.is_empty:
        return []
    if clipped.geom_type == "LineString":
        geoms = [clipped]
    elif hasattr(clipped, "geoms"):
        geoms = [g for g in clipped.geoms if g.geom_type == "LineString"]
    else:
        return []  # a Point: the line only grazes the boundary (a tangent)
    return [list(g.coords) for g in geoms if g.length > 1e-9]


def raster_paths(poly, spacing, axis="x", phase=0.0):
    """Serpentine raster fill of poly: parallel lines `spacing` apart, each
    clipped to poly, alternating direction row by row. axis "x" gives
    horizontal lines (stepping in y); "y" gives vertical lines. The lines end
    exactly at poly's boundary: by the time it gets here poly is already the
    plume-inset spray region (see path_clicked), and any overrun is added
    outside this function with the air off (see _expand_path)."""
    minx, miny, maxx, maxy = poly.bounds
    if axis == "x":
        lo, hi, a0, a1 = miny, maxy, minx, maxx
        make_line = lambda r: LineString([(a0 - 1.0, r), (a1 + 1.0, r)])
    else:
        lo, hi, a0, a1 = minx, maxx, miny, maxy
        make_line = lambda r: LineString([(r, a0 - 1.0), (r, a1 + 1.0)])

    rows = _raster_rows(lo, hi, spacing, phase)
    pitch = rows[1] - rows[0] if len(rows) > 1 else spacing

    # On a curved edge (a circle) the first/last row sits at a tangent point,
    # where the clipped line is a single point and gets dropped -- leaving the
    # cap of the circle uncoated. Pull such an end row inward just enough
    # (EDGE_ROW_PULL_MM) to give it a real, short line; its plume then reaches
    # to within that distance of the substrate edge at the cap.
    def _chord_length(r):
        return sum(LineString(c).length for c in _clip_line_to_poly(make_line(r), poly))
    if len(rows) >= 2:
        pull = min(EDGE_ROW_PULL_MM, pitch / 2)
        if _chord_length(rows[0]) < spacing:
            rows[0] = rows[0] + pull
        if _chord_length(rows[-1]) < spacing:
            rows[-1] = rows[-1] - pull

    paths = []
    direction = 1
    for r in rows:
        pieces = _clip_line_to_poly(make_line(r), poly)
        if not pieces:
            continue
        if direction < 0:
            pieces = [p[::-1] for p in reversed(pieces)]
        for coords in pieces:
            paths.append([coords[0], coords[-1]])
        direction *= -1
    return paths


def raster_paths_xdir(poly, spacing, phase=0.0):
    return raster_paths(poly, spacing, axis="x", phase=phase)


def raster_paths_ydir(poly, spacing, phase=0.0):
    return raster_paths(poly, spacing, axis="y", phase=phase)


def offset_raster_path(poly, spacing, numofpasses=1):
    """Offset ZigZag: each pass is a horizontal raster shifted by a further
    1/numofpasses of a row pitch, so the passes interleave instead of landing
    on the same lines. A DWELL (park + cooldown) separates the passes."""
    all_paths = []
    for k in range(numofpasses):
        all_paths.extend(raster_paths_xdir(poly, spacing, phase=k / numofpasses))
        if k < numofpasses - 1:
            all_paths.append("DWELL")
    return all_paths


def _rotated_raster(poly, spacing, angle):
    """Horizontal raster of poly rotated by `angle` about its centroid, with
    the resulting lines rotated back -- i.e. a raster at that angle."""
    origin = poly.centroid
    rot = rotate(poly, angle, origin=origin)
    paths = []
    for path in raster_paths(rot, spacing):
        restored = [rotate(Point(x, y), -angle, origin=origin).coords[0] for x, y in path]
        if len(restored) >= 2:
            paths.append(restored)
    return paths


def isotropic_paths(poly, spacing):
    """Standard (0, 90) then angled (45, 135) rasters, for maximum coating
    uniformity, with a DWELL (cooldown) between the two groups."""
    all_paths = []
    for angle in [0, 90, 45, 135]:
        all_paths.extend(_rotated_raster(poly, spacing, angle))
        if angle == 90:
            all_paths.append("DWELL")
    return all_paths


def crosshatch_paths(poly, spacing):
    return raster_paths_xdir(poly, spacing) + raster_paths_ydir(poly, spacing)


def angled_crosshatch_paths(poly, spacing):
    return _rotated_raster(poly, spacing, 45) + _rotated_raster(poly, spacing, 135)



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
AIR_OFF_MARKER_COLOR = "#1e6fff"  # blue dot: the air is cut here
AIR_ON_MARKER_COLOR = "#ff4fa3"   # pink dot: the air comes back on here
SERVO_ON_MARKER_COLOR = "#ffd400"   # yellow ring: the servo goes to its spray angle here
SERVO_OFF_MARKER_COLOR = "#ff8c00"  # orange ring: the servo goes back to zero here
ROUTE_PATH_COLOR = "#8e44ad"    # the nozzle's own route: a thin solid line down the middle of every sprayed band,
                                # a thin dashed line (with an arrowhead) for every move made with the spray off
COMPLETED_PATH_COLOR = "#2ecc71"
MIN_SEGMENT_PX = 2.0            # sprayed segments are drawn plume-wide (in mm), but never thinner than this
HOME_MARKER_COLOR = "#1f6feb"
MACHINE_HOME_MARKER_COLOR = "#1a8f4a"
BED_SIZE_MM = 200.0  # X/Y_BED_SIZE in the Marlin config: the map's full view, and the limit for a typed work home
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
        self._machine_home_marker_id = None
        self._machine_home_label_id = None
        self.work_home_xy = (0.0, 0.0)  # the map is in machine coordinates (machine home = 0,0); the path, whose
                                        # own coordinates start at the work home, is drawn shifted by this
        self._idle_head_xy = (0.0, 0.0)  # head position when no job is driving it
        self._shape_id = None
        self._shape_item_kind = None
        self._shape_type = None
        self._shape_mm_bounds = None

        self._segments = []       # [{'start_xy','end_xy','spray','kind','byte_start','byte_end'}, ...]
        self._segment_ids = []    # one line item per segment, index-aligned: the plume-wide band of a
                                  # sprayed segment, or the dashed route line of a dry move
        self._route_ids = []      # index-aligned: the thin centreline over a sprayed band, None for dry moves
        self._completed_up_to = -1
        self.plume_width_mm = 0.0  # sprayed segments are drawn this wide (in mm) so the preview shows the coated area

        self._current_segment_idx = None
        self._current_segment_frac = 0.0
        self._current_segment_done_id = None
        self._current_segment_pending_id = None

        self._head_marker_ids = []
        self._target_head_xy = None
        self._displayed_head_xy = None

        self._drag_start = None
        self._last_pan_redraw = 0.0
        self._legend_drawn = False
        self._switch_markers = []  # (canvas item, (x_mm, y_mm), radius px) for each air / servo marker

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

    def set_plume_width(self, width_mm):
        self.plume_width_mm = max(0.0, float(width_mm))

    def _spray_width_px(self):
        return max(MIN_SEGMENT_PX, self.plume_width_mm * self.viewport.scale)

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
        self.refresh_switch_markers()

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

    def reset_progress(self):
        """Clears a previous run's progress (green completed segments, the
        in-progress overlay) without rebuilding anything. Needed at every
        print start: re-running unchanged settings skips regeneration, so
        without this the last run's progress stayed drawn and the new run's
        progress was tracked from where the last one ended."""
        for i, seg in enumerate(self._segments):
            self._set_segment_color(i, self._base_color(seg))
        self._completed_up_to = -1
        self._current_segment_idx = None
        self._current_segment_frac = 0.0
        for item_id in (self._current_segment_done_id, self._current_segment_pending_id):
            if item_id is not None:
                self.canvas.coords(item_id, 0, 0, 0, 0)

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
        self._position_switch_markers()
        if self._current_segment_idx is not None:
            self._redraw_current_segment_overlay()
        head_xy = self._displayed_head_xy or self._idle_head_xy
        self._draw_head_marker(*head_xy)
        self._draw_legend()

    def _draw_legend(self):
        """A small key in the top-left corner, in screen space (it never
        zooms or pans), created once and kept on top of everything."""
        if self._legend_drawn:
            self.canvas.tag_raise("legend")
            return
        self._legend_drawn = True
        x, y, step = 10, 12, 16
        rows = [
            (dict(fill=PLANNED_PATH_COLOR, width=7, capstyle="round"), "coating (plume width)"),
            (dict(fill=ROUTE_PATH_COLOR, width=1), "nozzle route, spraying"),
            (dict(fill=ROUTE_PATH_COLOR, width=1, dash=(4, 3), arrow="last", arrowshape=(7, 8, 3)), "nozzle route, spray off"),
            (dict(fill=COMPLETED_PATH_COLOR, width=7, capstyle="round"), "done"),
        ]
        for style, label in rows:
            self.canvas.create_line(x, y, x + 28, y, tags="legend", **style)
            self.canvas.create_text(x + 34, y, text=label, anchor="w", fill="#404040", font=("TkDefaultFont", 8), tags="legend")
            y += step
        for color, r, label in ((AIR_OFF_MARKER_COLOR, 4, "air off"), (AIR_ON_MARKER_COLOR, 4, "air on"),
                                (SERVO_ON_MARKER_COLOR, 6, "servo to spray angle"), (SERVO_OFF_MARKER_COLOR, 6, "servo back to zero")):
            self.canvas.create_oval(x + 14 - r, y - r, x + 14 + r, y + r, fill=color, outline="#505050", tags="legend")
            self.canvas.create_text(x + 34, y, text=label, anchor="w", fill="#404040", font=("TkDefaultFont", 8), tags="legend")
            y += step
        self.canvas.tag_raise("legend")

    def fit_view(self):
        self.redraw_full(refit=True)

    def fit_all(self):
        """Shows the whole bed, plus anything that reaches outside it."""
        self.viewport.fit(self._current_bounds(include_bed=True))
        self.redraw_full()

    def _path_px(self, x_mm, y_mm):
        """Canvas position of a point given in path coordinates (from the work home)."""
        return self.viewport.to_px(x_mm + self.work_home_xy[0], y_mm + self.work_home_xy[1])

    def zoom_center(self, factor):
        self.viewport.zoom_at(self.viewport.canvas_width / 2, self.viewport.canvas_height / 2, factor)
        self.redraw_full()

    def set_map_positions(self, work_home_xy, idle_head_xy):
        """Both in machine coordinates, measured from machine home."""
        self.work_home_xy = tuple(work_home_xy)
        self._idle_head_xy = tuple(idle_head_xy)
        self._target_head_xy = self._idle_head_xy
        self.redraw_full()

    def _current_bounds(self, include_bed=False):
        wx, wy = self.work_home_xy
        xs, ys = [wx], [wy]  # always include the work home so Fit never excludes it
        if include_bed:
            xs += [0.0, BED_SIZE_MM]
            ys += [0.0, BED_SIZE_MM]
        if self._shape_mm_bounds:
            x0, y0, x1, y1 = self._shape_mm_bounds
            xs += [x0 + wx, x1 + wx]
            ys += [y0 + wy, y1 + wy]
        for seg in self._segments:
            sx, sy = seg["start_xy"]
            ex, ey = seg["end_xy"]
            xs += [sx + wx, ex + wx]
            ys += [sy + wy, ey + wy]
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
        r = HOME_MARKER_RADIUS_PX
        px, py = self.viewport.to_px(*self.work_home_xy)
        mx, my = self.viewport.to_px(0.0, 0.0)
        if self._home_marker_id is None:
            self._home_marker_id = self.canvas.create_oval(0, 0, 0, 0, outline=HOME_MARKER_COLOR, width=2, tags="home")
            self._home_label_id = self.canvas.create_text(
                0, 0, text="Work home", fill=HOME_MARKER_COLOR, anchor="w", tags="home")
            self._machine_home_marker_id = self.canvas.create_rectangle(
                0, 0, 0, 0, outline=MACHINE_HOME_MARKER_COLOR, width=2, tags="home")
            self._machine_home_label_id = self.canvas.create_text(
                0, 0, text="Machine home", fill=MACHINE_HOME_MARKER_COLOR, anchor="w", tags="home")
        self.canvas.coords(self._home_marker_id, px - r, py - r, px + r, py + r)
        self.canvas.coords(self._home_label_id, px + r + 4, py)
        self.canvas.coords(self._machine_home_marker_id, mx - r, my - r, mx + r, my + r)
        self.canvas.coords(self._machine_home_label_id, mx + r + 4, my)

    def _draw_shape(self):
        if self._shape_mm_bounds is None:
            return
        x0, y0, x1, y1 = self._shape_mm_bounds
        wanted_kind = "oval" if self._shape_type == CIRCLE else "polygon"
        if self._shape_id is not None and self._shape_item_kind != wanted_kind:
            self.canvas.delete(self._shape_id)
            self._shape_id = None

        if wanted_kind == "oval":
            p0 = self._path_px(x0, y0)
            p1 = self._path_px(x1, y1)
            coords = (min(p0[0], p1[0]), min(p0[1], p1[1]), max(p0[0], p1[0]), max(p0[1], p1[1]))
            if self._shape_id is None:
                self._shape_id = self.canvas.create_oval(*coords, outline="black", tags="shape")
                self._shape_item_kind = "oval"
            else:
                self.canvas.coords(self._shape_id, *coords)
        else:
            px_coords = []
            for cx, cy in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]:
                px_coords.extend(self._path_px(cx, cy))
            if self._shape_id is None:
                self._shape_id = self.canvas.create_polygon(*px_coords, outline="black", fill="", tags="shape")
                self._shape_item_kind = "polygon"
            else:
                self.canvas.coords(self._shape_id, *px_coords)
        # A freshly created outline lands on top of everything; restore the
        # stacking used in _rebuild_segment_items (route above the overlay,
        # outline above both, head marker on top)
        self.canvas.tag_raise("current_segment")
        self.canvas.tag_raise("route")
        self.canvas.tag_raise("shape")
        self.canvas.tag_raise("head_marker")

    @staticmethod
    def _base_color(seg):
        """Colour of a segment's main item before any progress is drawn on it."""
        return PLANNED_PATH_COLOR if seg.get("spray", True) else ROUTE_PATH_COLOR

    def _rebuild_segment_items(self):
        # Only happens on set_planned_path (i.e., on regenerate) -- never per
        # animation frame -- so a full delete+recreate here is fine.
        for item_id in self._segment_ids + self._route_ids:
            if item_id is not None:
                self.canvas.delete(item_id)
        # Two things are drawn: the coating and the route. A sprayed segment
        # is a plume-wide band with round ends (the coating it lays down) with
        # the nozzle's centreline drawn thin on top of it. Every move made
        # with the spray off (transit between lines, lead-in/out, the park
        # between passes) is a thin dashed line in the route colour, with an
        # arrowhead on the transits so the order the lines are sprayed in can
        # be followed.
        self._segment_ids = []
        self._route_ids = []
        for seg in self._segments:
            if seg.get("spray", True):
                item = self.canvas.create_line(0, 0, 0, 0, fill=PLANNED_PATH_COLOR, width=2,
                                               capstyle="round", tags=("planned_segment", "spray_segment"))
                route = self.canvas.create_line(0, 0, 0, 0, fill=ROUTE_PATH_COLOR, width=1,
                                                tags=("route", "spray_route"))
            else:
                arrow = "last" if seg.get("kind") in ("transit", "park") else "none"
                item = self.canvas.create_line(0, 0, 0, 0, fill=ROUTE_PATH_COLOR, width=1, dash=(4, 3),
                                               arrow=arrow, arrowshape=(7, 8, 3),
                                               tags=("planned_segment", "travel_segment", "route"))
                route = None
            self._segment_ids.append(item)
            self._route_ids.append(route)
        if self._current_segment_done_id is None:
            self._current_segment_done_id = self.canvas.create_line(
                0, 0, 0, 0, fill=COMPLETED_PATH_COLOR, width=2, capstyle="round", tags="current_segment")
            self._current_segment_pending_id = self.canvas.create_line(
                0, 0, 0, 0, fill=PLANNED_PATH_COLOR, width=2, capstyle="round", tags="current_segment")
        # Stacking, bottom to top: bands, the in-progress overlay, the route
        # (always visible, even over the segment being sprayed), the substrate
        # outline, the head marker.
        self.canvas.tag_raise("current_segment")
        self.canvas.tag_raise("route")
        self.canvas.tag_raise("shape")
        self.canvas.tag_raise("head_marker")

    def refresh_switch_markers(self):
        """Redraws the markers for where things switch along the current
        path. Rings (under the dots, so both show on the same spot): yellow
        where the servo goes to its spray angle, orange where it goes back to
        zero. Dots: pink where the air comes on, blue where it goes off; no
        dots when the job doesn't switch the air."""
        self.canvas.delete("switch_marker")
        self._switch_markers = []
        servo_on, servo_off = servo_switch_points(self._segments)
        groups = [(servo_on, SERVO_ON_MARKER_COLOR, 7), (servo_off, SERVO_OFF_MARKER_COLOR, 7)]
        if _air_cut_enabled():
            air_on, air_off = air_switch_points(self._segments)
            groups += [(air_off, AIR_OFF_MARKER_COLOR, 4), (air_on, AIR_ON_MARKER_COLOR, 4)]
        for points, color, radius in groups:
            for xy in points:
                item = self.canvas.create_oval(0, 0, 0, 0, fill=color, outline="#505050", tags="switch_marker")
                self._switch_markers.append((item, xy, radius))
        self._position_switch_markers()
        self.canvas.tag_raise("switch_marker")
        self.canvas.tag_raise("head_marker")
        self.canvas.tag_raise("legend")

    def _position_switch_markers(self):
        for item, xy, r in self._switch_markers:  # r in px: same size at any zoom
            px, py = self._path_px(*xy)
            self.canvas.coords(item, px - r, py - r, px + r, py + r)

    def _reposition_segment_items(self):
        for i, seg in enumerate(self._segments):
            if i >= len(self._segment_ids):
                continue
            p0 = self._path_px(*seg["start_xy"])
            p1 = self._path_px(*seg["end_xy"])
            self.canvas.coords(self._segment_ids[i], *p0, *p1)
            route = self._route_ids[i] if i < len(self._route_ids) else None
            if route is not None:
                self.canvas.coords(route, *p0, *p1)
            elif seg.get("kind") in ("transit", "park"):
                # No arrowhead on a move too short to show one (a transit of
                # zero length, or any move at a far zoom-out): it would just
                # be a blob.
                long_enough = math.hypot(p1[0] - p0[0], p1[1] - p0[1]) >= 10
                self.canvas.itemconfig(self._segment_ids[i], arrow="last" if long_enough else "none")
        # Band width follows the zoom so it always spans plume_width_mm on screen
        self.canvas.itemconfig("spray_segment", width=self._spray_width_px())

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
        self._target_head_xy = (sx + (ex - sx) * frac + self.work_home_xy[0],
                                sy + (ey - sy) * frac + self.work_home_xy[1])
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
        p0 = self._path_px(sx, sy)
        pm = self._path_px(mx, my)
        p1 = self._path_px(ex, ey)
        self.canvas.coords(self._current_segment_done_id, *p0, *pm)
        self.canvas.coords(self._current_segment_pending_id, *pm, *p1)
        # Match the overlay's thickness to the segment it's covering
        width = self._spray_width_px() if seg.get("spray", True) else 1
        self.canvas.itemconfig("current_segment", width=width)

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


def _start_at_work_home(paths):
    """Shifts the whole job so its first sprayed point is (0, 0), and paths
    are relative to the work home: spraying starts exactly at the work home.
    Returns (shifted paths, (dx, dy) subtracted from every point);
    the shape outline has to move by the same amount."""
    first = next((p[0] for p in paths if p != "DWELL" and len(p) >= 2), None)
    if first is None:
        return paths, (0.0, 0.0)
    x0, y0 = first[0], first[1]
    shifted = [p if p == "DWELL" else [(q[0] - x0, q[1] - y0) for q in p] for p in paths]
    return shifted, (x0, y0)


def _path_off_bed(paths):
    """How the job, placed at the current work home, leaves the bed: a
    description, or None if it fits. Software endstops are off during a job
    (M211 S0), so nothing else would stop the head running into the frame."""
    pts = [q for p in paths if p != "DWELL" for q in p]
    if not pts:
        return None
    x_lo = WORK_HOME_X + min(q[0] for q in pts)
    x_hi = WORK_HOME_X + max(q[0] for q in pts)
    y_lo = WORK_HOME_Y + min(q[1] for q in pts)
    y_hi = WORK_HOME_Y + max(q[1] for q in pts)
    if x_lo < -0.01 or y_lo < -0.01 or x_hi > BED_SIZE_MM + 0.01 or y_hi > BED_SIZE_MM + 0.01:
        return f"X {x_lo:.1f} to {x_hi:.1f}, Y {y_lo:.1f} to {y_hi:.1f} mm"
    return None


def _expand_path(path):
    """Turns one spray polyline into the ordered list of moves the machine
    makes for it, each a segment dict with a 'spray' flag. Shared by the
    canvas preview and write_gcode() so the two always agree segment for
    segment."""
    pts = [tuple(p) for p in path]
    if len(pts) < 2:
        return []

    segs = []
    for a, b in zip(pts, pts[1:]):
        segs.append({"start_xy": a, "end_xy": b, "spray": True, "kind": "spray"})
    for seg in segs:
        seg["byte_start"] = None
        seg["byte_end"] = None
    return segs


def _dry_move(start_xy, end_xy, kind):
    """A move made with the spray off that is not part of any line: the
    transit from wherever the head is to the start of the next line, or the
    park at the origin between passes. 'kind' is "transit" or "park"."""
    return {"start_xy": tuple(start_xy), "end_xy": tuple(end_xy), "spray": False, "kind": kind,
            "byte_start": None, "byte_end": None}


def air_switch_points(segments):
    """Where the air changes along a list of moves when the job switches the
    air, as (points where it comes on, points where it goes off), in
    machine-space mm. Follows write_gcode(): on at the first sprayed move,
    then left on (between lines and passes) until the end of the job."""
    sprayed = [seg for seg in segments if seg.get("spray", True)]
    if not sprayed:
        return [], []
    return [tuple(sprayed[0]["start_xy"])], [tuple(segments[-1]["end_xy"])]


def servo_switch_points(segments):
    """Where the servo moves along a list of moves, as (points where it goes
    to the spray angle, points where it goes back to zero), in machine-space
    mm. Follows write_gcode(): it opens after the transit to the first line,
    stays open across lines, and closes before each park and at the end."""
    on_points, off_points = [], []
    engaged = False
    last_end = None
    for seg in segments:
        kind = seg.get("kind")
        if kind == "park":
            if engaged:
                off_points.append(tuple(seg["start_xy"]))
                engaged = False
        elif kind != "transit":
            if not engaged:
                on_points.append(tuple(seg["start_xy"]))
                engaged = True
            last_end = seg["end_xy"]
    if engaged:
        off_points.append(tuple(last_end))
    return on_points, off_points


def _air_cut_enabled():
    try:
        return bool(AIR_CUT_VAR.get())
    except NameError:
        return False  # settings not built yet


def _segments_from_paths(paths):
    """Builds the segment list (no byte offsets yet) for the interactive
    canvas preview shown as soon as a shape/path is picked -- before
    write_gcode() has run and can attach real byte offsets.

    This is every move the head makes, in file order, exactly as
    write_gcode() writes them: the file starts at work home (0, 0), then for
    each line a transit to where it begins, the line's sprayed segments, and
    for each DWELL the park
    back to the origin. write_gcode() indexes the same sequence, so
    attach_byte_offsets() can match them one to one."""
    segments = []
    last_xy = (0.0, 0.0)
    for path in paths:
        if path == "DWELL":
            segments.append(_dry_move(last_xy, (0.0, 0.0), "park"))
            last_xy = (0.0, 0.0)
            continue
        segs = _expand_path(path)
        if not segs:
            continue
        segments.append(_dry_move(last_xy, segs[0]["start_xy"], "transit"))
        segments.extend(segs)
        last_xy = segs[-1]["end_xy"]
    return segments


_path_segment_index = []  # rebuilt by write_gcode() each time it runs; byte offsets + mm coords (relative to the work home)
_gcode_origin = (0.0, 0.0)  # machine position of path (0, 0) in the last generated file (its work home)
_last_gcode_pump_volume_ml = 0.0  # volume the last generated file dispenses (0 with the pump off); logged with the run
_last_gcode_pump_flow_ml_h = 0.0  # flow while spraying (first pass) in the last generated file; logged with the run
_pass_end_bytes = []  # file offsets where each pass (but the last) is finished; the run log counts passes from these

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


def _recorded_number(entry, label, unit):
    """Parses one of the record-only airbrush settings (air pressure, needle
    size). Blank is allowed and recorded as blank; a value must be a number
    >= 0. Returns (ok, text) where text is what gets recorded."""
    raw = entry.get().strip()
    if raw == "":
        return True, ""
    try:
        v = finite_float(raw)
    except ValueError:
        logger.warning(f"{label} must be a number in {unit} (got {raw!r}).")
        return False, ""
    if v < 0:
        logger.warning(f"{label} cannot be negative (got {raw!r}).")
        return False, ""
    return True, f"{v:g}"


def get_air_pressure_psi():
    return _recorded_number(airpsitb, "Air pressure", "psi")


def get_needle_size_mm():
    return _recorded_number(needletb, "Needle size", "mm")


def get_bed_temp_c():
    return _recorded_number(bedtemptb, "Bed temperature", "deg C")


def get_z_height_mm():
    return _recorded_number(zheighttb, "Z height", "mm")


def _validate_recorded_settings():
    """Checked before a job starts so a typo in the air pressure or needle
    size can't be logged as blank by accident."""
    checks = [(get_air_pressure_psi()[0], "Air pressure must be a number in psi (or left blank)."),
              (get_needle_size_mm()[0], "Needle size must be a number in mm (or left blank)."),
              (get_bed_temp_c()[0], "Bed temperature must be a number in deg C (or left blank)."),
              (get_z_height_mm()[0], "Z height must be a number in mm (or left blank).")]
    for ok, msg in checks:
        if not ok:
            mb.showwarning("Warning!!", msg)
            return False
    return True


def air_gcode(on):
    """G-code line that opens (on=True) or closes the air-pressure valve,
    which is wired to the fan output -- always full on (S255) or fully off,
    never a partial PWM speed."""
    return f"M106 P{AIR_VALVE_FAN} S255" if on else f"M107 P{AIR_VALVE_FAN}"


def _run_uses_air_cut():
    """Whether the air valve is in play: the active run's setting (snapshotted
    at start, so toggling the switch mid-run can't skip closing the valve),
    or the switch itself when no run is active."""
    if _unclog_active:
        return True  # the unclog cycle always opens the valve, so it's always closed again
    if _current_run_record is not None and _current_run_record.air_cut:
        return True
    return AIR_CUT_VAR.get()


def _spray_off_commands():
    """Commands that make the sprayer safe: servo to 0, plus the air valve
    closed when the per-line air-cut feature is in use."""
    commands = ["M280 P0 S0"]
    if _run_uses_air_cut():
        commands.append(air_gcode(False))
    return commands


# ---- Syringe pump helpers ----

def syringe_spec(name):
    """(volume_ml, id_mm) of a SYRINGES entry, or None for Custom / unknown."""
    for n, vol, sid in SYRINGES:
        if n == name:
            return vol, sid
    return None


def syringe_name_for_id(id_mm):
    """The listed syringe with this inner diameter (to 0.005 mm), else
    SYRINGE_CUSTOM -- so a profile or run row that only stored the diameter
    still selects its syringe."""
    for n, _vol, sid in SYRINGES:
        if abs(sid - id_mm) < 0.005:
            return n
    return SYRINGE_CUSTOM


def syringe_capacity_ml(name=None):
    """Nominal volume of the selected syringe, or None for Custom."""
    spec = syringe_spec(PUMP_SYRINGE if name is None else name)
    return spec[0] if spec else None


def pump_params(flow_ml_h=None, syringe_id_mm=None, lead_mm=None, microsteps=None, reverse=None):
    """Everything the G-code needs to drive the pump, from the (validated)
    pump settings. All plunger quantities are in mm of plunger travel:
      steps_per_mm      -- for M92 Z
      area_mm2          -- plunger face area
      mm_per_ml         -- plunger travel per millilitre
      mm_per_min        -- plunger speed at the spray flow rate
      sign              -- +1, or -1 with the Reverse switch on"""
    flow = PUMP_FLOW_ML_H if flow_ml_h is None else flow_ml_h
    sid = PUMP_SYRINGE_ID_MM if syringe_id_mm is None else syringe_id_mm
    lead = PUMP_LEAD_MM if lead_mm is None else lead_mm
    micro = PUMP_MICROSTEPS if microsteps is None else microsteps
    rev = PUMP_REVERSE_VAR.get() if reverse is None else reverse
    area = math.pi * (sid / 2.0) ** 2
    mm_per_ml = 1000.0 / area           # 1 mL = 1000 mm^3
    return {
        "flow_ml_h": flow,
        "steps_per_mm": PUMP_MOTOR_STEPS_PER_REV * micro / lead,
        "area_mm2": area,
        "mm_per_ml": mm_per_ml,
        "mm_per_min": flow * mm_per_ml / 60.0,
        "sign": -1.0 if rev else 1.0,
    }


def pump_setup_commands(params, extra_mm_per_min=0.0):
    """M92/M203/M201 for the Z (pump) axis. The limits are only ever raised
    above the firmware defaults, by a margin over the fastest plunger speed
    this job (or manual push) needs, so Marlin never has to slow the head
    down to keep the pump axis inside its own limits:
      - M203 Z: the plunger's speed in a combined XY+Z move is XY speed x
        (mm plunger per mm sprayed); if that exceeded Z's max feedrate the
        whole move would be slowed.
      - M201 Z: likewise the plunger accelerates at XY accel x that ratio."""
    fastest_mm_s = max(params["mm_per_min"], extra_mm_per_min) / 60.0
    zmax = max(PUMP_Z_MAX_FEED_FLOOR_MM_S, 2.0 * fastest_mm_s)
    ratio = params["mm_per_min"] / max(FEEDRATE, 1)
    zaccel = max(PUMP_Z_ACCEL_FLOOR_MM_S2, 2.0 * XY_MAX_ACCEL_MM_S2 * ratio)
    return [f"M92 Z{params['steps_per_mm']:.3f}", f"M203 Z{zmax:.2f}", f"M201 Z{zaccel:.0f}"]


def _dwells_per_pass(paths):
    """How many "DWELL"s make up one pass boundary. Passes are separated by
    a DWELL, but a pattern can also contain its own (Isotropic cools down
    between its 0/90 and 45/135 halves), so with N passes and D DWELLs each
    pass holds (D - (N - 1)) / N of them internally."""
    d = sum(1 for p in paths if p == "DWELL")
    n = max(1, NUM_PASSES)
    inner, rem = divmod(d - (n - 1), n)
    return inner + 1 if rem == 0 and inner >= 0 else 1


def sprayed_mm_per_pass(paths):
    """Length of sprayed line (mm) in each pass of `paths` (one pass = one
    full run of the pattern, see _dwells_per_pass), counted exactly as
    write_gcode() drives the pump: only the sprayed segments, never the
    transit / lead-in / lead-out / park."""
    step = _dwells_per_pass(paths)
    lengths = [0.0]
    dwells = 0
    for path in paths:
        if path == "DWELL":
            dwells += 1
            if dwells % step == 0:
                lengths.append(0.0)
            continue
        for seg in _expand_path(path):
            if seg["spray"]:
                (x0, y0), (x1, y1) = seg["start_xy"], seg["end_xy"]
                lengths[-1] += math.hypot(x1 - x0, y1 - y0)
    return lengths


def pump_ratios_per_pass(paths, pp=None):
    """Plunger mm per sprayed mm for each pass (signed), plus the resulting
    flow in mL/h while spraying. Rate mode: the same for every pass. Per-pass
    mode: PUMP_ML_PER_PASS spread evenly over that pass's sprayed length."""
    pp = pp or pump_params()
    lengths = sprayed_mm_per_pass(paths)
    out = []
    for length in lengths:
        if PUMP_MODE == PUMP_MODE_PASS:
            k = PUMP_ML_PER_PASS * pp["mm_per_ml"] / length if length > 0 else 0.0
        else:
            k = pp["mm_per_min"] / FEEDRATE
        flow_ml_h = k * FEEDRATE / pp["mm_per_ml"] * 60.0
        out.append({"k": pp["sign"] * k, "length_mm": length, "flow_ml_h": flow_ml_h})
    return out


def _run_uses_pump():
    """Whether the pump is part of the active run (snapshotted at start, so
    toggling the switch mid-run doesn't change how it's handled), or the
    switch itself when no run is active."""
    if _current_run_record is not None:
        return bool(_current_run_record.pump_enabled)
    return PUMP_ENABLED_VAR.get()


def pump_manual_commands(volume_ul, rate_ml_h, push=True):
    """Push (or withdraw) volume_ul at rate_ml_h with the pump alone: a
    relative Z move, bracketed by G91/G90 like the jog moves. The job
    header's M92/limits are resent first because a board reset (Reset &
    Reconnect after an e-stop) puts the firmware's own Z values back."""
    params = pump_params()
    dist = volume_ul / 1000.0 * params["mm_per_ml"] * params["sign"] * (1 if push else -1)
    rate_mm_min = rate_ml_h * params["mm_per_ml"] / 60.0
    return (["G21"] + pump_setup_commands(params, extra_mm_per_min=rate_mm_min)
            + ["G91", f"G1 Z{dist:.4f} F{rate_mm_min:.3f}", "G90"])


def write_gcode(filename, paths):
    global _path_segment_index, _last_gcode_pump_volume_ml, _pass_end_bytes, _gcode_origin
    x_start, y_start, z_start = [80, 98, 0]  #work home coordinates
    servo_angle = get_servo_angle()

    off_bed = _path_off_bed(paths)
    if off_bed:
        mb.showwarning("Warning!!", f"Starting at this work home, the job would run off the bed ({off_bed}; "
                                    f"the bed is 0 to {BED_SIZE_MM:g} mm). Move the work home or make the shape smaller.")
        return False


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

    # Pump plan first: a job whose plunger would have to go faster than the
    # pump can is refused before anything is written.
    pump = PUMP_ENABLED_VAR.get()
    if pump:
        pp = pump_params()
        pass_plan = pump_ratios_per_pass(paths, pp)
        fastest_mm_min = max(abs(p["k"]) for p in pass_plan) * FEEDRATE
        if fastest_mm_min / 60.0 > PUMP_MAX_PLUNGER_MM_S:
            msg = (f"The pump would need a plunger speed of {fastest_mm_min / 60.0:.2f} mm/s "
                   f"(max {PUMP_MAX_PLUNGER_MM_S:g}). Lower the mL per pass / flow, use more passes or a slower "
                   f"spray speed, or a wider syringe. Nothing was generated.")
            logger.error(msg)
            mb.showwarning("Warning!!", msg)
            return False

    _path_segment_index = []  # rebuilt below with real byte offsets, for the live head-position marker
    _pass_end_bytes = []
    continuous_servo = CONTINUOUS_SERVO_VAR.get()
    air_cut = AIR_CUT_VAR.get()  # the job switches the air: on at the first sprayed line, off at the end

    # Syringe pump: every sprayed G1 also moves Z (the pump) by the plunger
    # travel that the flow rate calls for over that segment at FEEDRATE, so
    # the pump runs exactly while the head sprays and stops with it (one
    # planner move; nothing to synchronise). Marlin applies F to the full
    # XYZ length of a move, so F is scaled up by the (tiny) factor that keeps
    # the XY speed at FEEDRATE. Dry moves (transit, lead-in/out, park) carry
    # no Z, so the pump holds still for them.
    #
    # The ratio (plunger mm per sprayed mm) is per pass: in mL/pass mode each
    # pass's volume is spread over that pass's own sprayed length.
    pump_z = 0.0                 # absolute pump position (mm of plunger) written so far
    pump_z_per_mm = 0.0          # plunger mm per sprayed mm (current pass)
    pump_feed = FEEDRATE
    pass_idx = 0
    dwell_count = 0
    dwell_step = _dwells_per_pass(paths)  # DWELLs per pass boundary (Isotropic has one inside each pass)

    def _pump_pass_setup(i):
        k = pass_plan[i]["k"]
        return k, max(FEEDRATE, int(round(FEEDRATE * math.sqrt(1.0 + k ** 2))))  # never slow the head

    if pump:
        pump_z_per_mm, pump_feed = _pump_pass_setup(0)
        # limits sized for the fastest pass, not the rate-mode flow
        limit_params = dict(pp, mm_per_min=fastest_mm_min)
    sprayed_mm = 0.0

    with open(filename, "w") as f:
        f.write("G21\n")      # mm
        f.write("G90\n")      # absolute
        # Nothing may spray before the first line starts. A previous job that
        # was paused, stopped or e-stopped can leave the trigger pulled (and
        # the air on), and the homing and the travel to work home below would
        # then be sprayed -- so both are forced off before anything moves.
        f.write("M280 P0 S0\n")
        if air_cut:
            f.write(f"{air_gcode(False)}\n")
        f.write("G4 P250\n")
        f.write("M211 S0\n")      # disables software endstops
        f.write("G28 X Y\n")  #Moves to machine home (where limit switches click)
        if pump:
            # Z is the pump: set its steps/mm and limits (not kept across a
            # board reset), zero it here, and skip the old Z wiggle below --
            # that would push 1 mm of plunger and pull it back (sucking air
            # into the nozzle) before every job.
            for cmd in pump_setup_commands(limit_params):
                f.write(f"{cmd}\n")
            f.write("G92 Z0\n")
        else:
            f.write("G92 Z0\n")  #remove once we get limit switches
            f.write("G0 Z1\n")
            f.write("G0 Z-1\n")
        # Every X/Y in the file is an absolute machine coordinate (path point +
        # work home), with no G92 X/Y: the position doesn't depend on a
        # firmware offset, and OctoPrint's viewer (which treats G92 as a plain
        # position reset) draws the job where the machine really sprays it.
        _gcode_origin = (WORK_HOME_X, WORK_HOME_Y)
        wx, wy = _gcode_origin
        f.write(f"G0 X{wx:.2f} Y{wy:.2f} F{TRAVEL_FEEDRATE}\n")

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
        servo_engaged = False
        job_air_byte = None  # file offset of the job's one air-on (M106), once written
        last_xy = (0.0, 0.0)  # tracks head position in machine-space mm (origin = work home) for the DWELL segment below

        def _air(on):
            # Switch the air only once the head has physically stopped (M400).
            # Air on: no wait, the line's move follows at once, so the air
            # comes on as the head starts moving (a dwell here would leave a
            # heavy spot at the start of every line). Air off: wait for the
            # valve to close before the transit (see AIR_OFF_SETTLE_MS).
            # Returns the byte offset of the M106/M107 line (see the resume
            # notes below).
            f.write("M400\n")
            at = f.tell()
            f.write(f"{air_gcode(on)}\n")
            if not on:
                f.write(f"G4 P{AIR_OFF_SETTLE_MS}\n")
            return at

        # Besides byte_start/byte_end (live head tracking), every segment also
        # records where in the file its path's transit G0 is (path_start_byte)
        # and where the servo / air get switched on for it (servo_engage_byte /
        # air_engage_byte, None when the file relies on an earlier engagement,
        # i.e. continuous mode mid-run). resume_print() uses these to tell,
        # from the position OctoPrint paused at, whether the file will still
        # switch things on by itself or whether the resume has to.

        for path in paths:
            print("path: ",path)
            if path == "DWELL":
                logger.info(f"Pass complete; parking at origin and cooling down for {PASS_DELAY_S}s before the next pass.")
                f.write("M400\n")
                f.write("M280 P0 S0\n") # Spray OFF (the air stays on through the park)
                byte_start = f.tell()
                f.write(f"G0 X{wx:.2f} Y{wy:.2f} F{TRAVEL_FEEDRATE}\n") # 1. Park the nozzle at the work home between passes
                byte_end = f.tell()
                _path_segment_index.append({
                    "start_xy": last_xy, "end_xy": (0.0, 0.0), "spray": False, "kind": "park",
                    "byte_start": byte_start, "byte_end": byte_end,
                    "path_start_byte": byte_start, "servo_engage_byte": None, "air_engage_byte": None,
                    "z_start": round(pump_z, 4),
                })
                last_xy = (0.0, 0.0)
                f.write(f"G4 S{PASS_DELAY_S}\n")    # 2. Dwell between passes
                servo_engaged = False  # continuous mode re-engages after the next transit move
                dwell_count += 1
                if dwell_count % dwell_step == 0:
                    _pass_end_bytes.append(f.tell())  # once OctoPrint has sent this far, the pass is done
                pass_idx = dwell_count // dwell_step
                if pump and pass_idx < len(pass_plan):
                    pump_z_per_mm, pump_feed = _pump_pass_setup(pass_idx)
                continue               # 3. Move to the next pass (45 degrees)

            segments = _expand_path(path)
            if not segments:
                continue
            x0, y0 = segments[0]["start_xy"]

            path_start_byte = f.tell()
            f.write(f"G0 X{x0 + wx:.2f} Y{y0 + wy:.2f} F{TRAVEL_FEEDRATE}\n")  # transit (air off) to where this line's moves begin
            # The transit is a real move the head makes, so it is indexed like
            # every other one: the preview draws it (as the dashed route) and
            # the head marker follows it instead of jumping across it.
            _path_segment_index.append({
                "start_xy": last_xy, "end_xy": (x0, y0), "spray": False, "kind": "transit",
                "byte_start": path_start_byte, "byte_end": f.tell(),
                "path_start_byte": path_start_byte, "servo_engage_byte": None, "air_engage_byte": None,
                "z_start": round(pump_z, 4),
            })

            servo_engage_byte = None
            air_engage_byte = None
            if continuous_servo:
                if not servo_engaged:
                    f.write("M400\n")
                    servo_engage_byte = f.tell()
                    f.write(f"M280 P0 S{servo_angle}\n")
                    f.write("G4 P250\n")  #Dwell 250ms for servo to move
                    servo_engaged = True
                # else: already on from a previous line -- stays engaged, no toggle
            else:
                # Spray ON -- engage before drawing the line, so spraying
                # actually happens while the head is moving along it
                f.write("M400\n")
                servo_engage_byte = f.tell()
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

            # When the job switches the air, it opens once, when the head has
            # arrived at the first sprayed point, and stays on between lines
            # and passes until the end of the job. Every sprayed segment
            # records that one opening (air_engage_byte), so a resume after a
            # pause (which closes the valve) knows to reopen it.
            for seg in segments:
                if air_cut and seg["spray"] and job_air_byte is None:
                    job_air_byte = _air(True)
                air_engage_byte = job_air_byte
                x, y = seg["end_xy"]
                E+=1
                byte_start = f.tell()
                seg_z_start = pump_z
                if pump and seg["spray"]:
                    sx0, sy0 = seg["start_xy"]
                    seg_mm = math.hypot(x - sx0, y - sy0)
                    sprayed_mm += seg_mm
                    pump_z += pump_z_per_mm * seg_mm
                    f.write(f"G1 X{x + wx:.2f} Y{y + wy:.2f} Z{pump_z:.4f} E{E} F{pump_feed}\n")
                else:
                    f.write(f"G1 X{x + wx:.2f} Y{y + wy:.2f} E{E} F{FEEDRATE}\n")
                byte_end = f.tell()
                _path_segment_index.append({
                    "start_xy": seg["start_xy"], "end_xy": (x, y), "spray": seg["spray"], "kind": seg.get("kind"),
                    "byte_start": byte_start, "byte_end": byte_end,
                    "path_start_byte": path_start_byte, "servo_engage_byte": servo_engage_byte,
                    "air_engage_byte": air_engage_byte if seg["spray"] else None,
                    "z_start": round(seg_z_start, 4),  # pump position when this move starts, as written to the file (resume re-syncs Z to it)
                })
            last_xy = segments[-1]["end_xy"]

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
        if air_cut:
            _air(False)  # ...and the air valve closed
        # Return to origin
        f.write("G28 X Y\n")
        if not pump:
            f.write(f"G1 Z-{z_start}\n")  # with the pump on Z this would be "Z0": it would pull the whole plunger back
        #f.write(f"G0 X-{xnew:.1f} Y-{y_start} Z-{z_start}\n")

        logger.info(f"Gcode file is generated with servo angle:{servo_angle}")

    global _last_gcode_pump_flow_ml_h
    _last_gcode_pump_volume_ml = 0.0
    _last_gcode_pump_flow_ml_h = 0.0
    if pump:
        _last_gcode_pump_volume_ml = abs(pump_z) / pp["mm_per_ml"]
        _last_gcode_pump_flow_ml_h = round(pass_plan[0]["flow_ml_h"], 3)
        spray_min = sprayed_mm / FEEDRATE
        cap = syringe_capacity_ml()
        if cap is None:
            fit = "Check the syringe holds that much."
        elif _last_gcode_pump_volume_ml > cap:
            fit = (f"That is MORE than the {PUMP_SYRINGE} syringe holds ({cap:g} mL): "
                   f"use a bigger syringe or refill mid-job.")
        else:
            fit = f"That is {_last_gcode_pump_volume_ml / cap * 100:.0f}% of the {PUMP_SYRINGE} syringe ({cap:g} mL)."
        if PUMP_MODE == PUMP_MODE_PASS:
            for i, pl in enumerate(pass_plan, 1):
                logger.info(f"Pump pass {i}: {PUMP_ML_PER_PASS:g} mL over {pl['length_mm']:.0f} mm of sprayed line "
                            f"= {pl['flow_ml_h']:.3g} mL/h while spraying")
        p0 = pass_plan[0]
        (logger.warning if cap is not None and _last_gcode_pump_volume_ml > cap else logger.info)(
            f"Pump: {p0['flow_ml_h']:.3g} mL/h while spraying; "
            f"this job sprays {sprayed_mm:.0f} mm in {spray_min:.1f} min and dispenses "
            f"{_last_gcode_pump_volume_ml:.3g} mL. {fit}")

    _update_control_buttons(machine_state.state)
    return True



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
# True while "Move servo" is holding the servo at an angle. Like the air
# button, this is "what was last sent": the board can't report it.
_servo_manual_open = False


def _set_servo_indicator(is_open):
    global _servo_manual_open
    _servo_manual_open = is_open
    try:
        move_servo_button.configure(text="Close Servo" if is_open else "Move servo",
                                    fg_color=AIR_OPEN_COLOR if is_open else ctk.ThemeManager.theme["CTkButton"]["fg_color"])
    except NameError:
        pass  # widget not built yet


def move_servo():
    """Toggle: sends the servo to the typed angle and leaves it there until
    the button (now "Close Servo") is pressed again, which returns it to 0."""
    want_open = not _servo_manual_open
    if want_open:
        try:
            new_angle = int(servoDegreetb.get())
        except ValueError:
            logger.warning("Please input a valid integer")
            return
        if not 0 <= new_angle <= 270:
            logger.warning("Servo angle must be between 0 and 270.")
            return
        commands = [f"M280 P0 S{new_angle}"]
    else:
        new_angle = 0
        commands = ["M280 P0 S0"]

    def _on_success(response):
        if response.status_code == 204:
            _set_servo_indicator(want_open)
            logger.info(f"Servo held at {new_angle}." if want_open else "Servo closed (back to 0).")
        else:
            logger.error(f"Error: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to connect to OctoPrint / move servo: {exc}")

    octoprint_client.send_commands(commands, on_success=_on_success, on_error=_on_error)


# ---- Manual air valve ----
# The valve is normally closed and only the air-cut jobs switch it themselves,
# so this toggle is how the air is opened by hand: for a job run with air cut
# off, for testing the spray, or for cleaning. The board can't be asked
# whether the fan output is on, so _air_manual_open is "what was last sent";
# it is set back to closed whenever something closes the valve behind the
# button's back (an air-cut job or unclog cycle ending, an E-STOP reset).
_air_manual_open = False
AIR_OPEN_COLOR = ("#2e8b57", "#2e8b57")


def _set_air_indicator(is_open):
    global _air_manual_open
    _air_manual_open = is_open
    try:
        air_button.configure(text="Close Air" if is_open else "Open Air",
                             fg_color=AIR_OPEN_COLOR if is_open else ctk.ThemeManager.theme["CTkButton"]["fg_color"])
    except NameError:
        pass  # widget not built yet


def toggle_air():
    want_open = not _air_manual_open

    def _on_success(response):
        if response.status_code == 204:
            _set_air_indicator(want_open)
            logger.info("Air valve opened." if want_open else "Air valve closed.")
        else:
            logger.error(f"Air valve command failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to send air valve command: {exc}")

    octoprint_client.send_commands([air_gcode(want_open)], on_success=_on_success, on_error=_on_error)


def _on_run_finished_air(record):
    """An air-cut job and the unclog cycle both end by closing the valve
    (file end, or the M107 that Stop/Pause send), so the button must too."""
    if record.get("unclog") or (_current_run_record is not None and _current_run_record.air_cut):
        _set_air_indicator(False)


def update_gui_coordinates():
    # try/finally: one failed update must not stop the readout refreshing for good
    try:
        x_coord_str.set(f"X: {CURRENT_X:.1f} mm")
        y_coord_str.set(f"Y: {CURRENT_Y:.1f} mm")
        z_coord_str.set(f"Z: {CURRENT_Z:.1f} mm")
    except Exception:
        logger.exception("Coordinate readout update failed")
    finally:
        root.after(500, update_gui_coordinates)  # refresh every 500 milliseconds

OCTOPRINT_SERIAL_LOG = os.path.expanduser("~/.octoprint/logs/serial.log")


HOME_SWITCH_FAR_MM = 3.0   # a switch reading "pressed" with the head farther than this from home is a false trigger


def _switch_pressed(value):
    return bool(value) and value.upper().startswith("TRIG")


def read_home_switches(on_result):
    """Asks the board for its home-switch states (M119: a report only, it
    moves nothing) and calls on_result({"x_min": "open"|"TRIGGERED", ...}),
    or on_result(None) if no report could be read. OctoPrint's REST API does
    not return printer replies, so serial logging is switched on for a
    moment, the reply is read from OctoPrint's serial.log, and logging is
    switched off again."""
    started = datetime.now()

    def _read_reply():
        try:
            with open(OCTOPRINT_SERIAL_LOG, errors="replace") as f:
                lines = f.readlines()[-200:]
        except OSError as exc:
            logger.error(f"Could not read {OCTOPRINT_SERIAL_LOG}: {exc}")
            octoprint_client.set_serial_log(False)
            on_result(None)
            return
        states = {}
        for ln in lines:
            try:
                when = datetime.strptime(ln[:19], "%Y-%m-%d %H:%M:%S")
            except ValueError:
                continue
            if when < started.replace(microsecond=0):
                continue
            for axis in ("x_min", "y_min"):
                if f"Recv: {axis}:" in ln:
                    states[axis] = ln.split(f"{axis}:")[1].strip()
        octoprint_client.set_serial_log(False)
        on_result(states or None)

    def _failed(what, exc):
        logger.error(f"{what}: {exc}")
        on_result(None)

    def _send_m119(_response=None):
        octoprint_client.send_commands(["M119"], on_success=lambda r: root.after(1500, _read_reply),
                                       on_error=lambda e: _failed("Could not send M119", e))

    octoprint_client.set_serial_log(True, on_success=_send_m119,
                                    on_error=lambda e: _failed("Could not turn on OctoPrint serial logging", e))


def check_home_switches():
    """The Additional tab's "Check" button: shows the switch states in the log.
    Use it with the head away from home: a switch that reads "pressed" there
    is what makes homing stop early / fail."""
    if _job_active():
        logger.warning("Check Home Switches is not available while a job is running.")
        return

    def _show(states):
        if not states:
            logger.warning("No switch report came back (is the printer connected and Operational?).")
            return
        def word(v):
            return "PRESSED" if _switch_pressed(v) else "open"
        logger.info(f"Home switches: X {word(states.get('x_min'))}, Y {word(states.get('y_min'))}. "
                    "(Away from home both should be open; at home both pressed.)")

    read_home_switches(_show)


_home_check_pending = False   # one switch check at a time (a double-click must not home twice)


def home_with_switch_check(what, proceed):
    """Runs proceed() (anything that homes X/Y) only after M119 shows that no
    home switch reads "pressed" while the head is away from home. Marlin
    takes a falsely pressed switch as "already home": it stops at once,
    backs off 5 mm, creeps up to 10 mm looking for the switch, does not find
    it and halts the board (Homing Failed -> kill). Asking first turns that
    into a message here instead. The head position is the app's tracked one,
    taken when the button is pressed; if it is wrong the user can still home
    anyway from the dialog. If the switches cannot be read the check is
    skipped and homing goes ahead as before."""
    global _home_check_pending
    if _home_check_pending:
        logger.info("Already checking the home switches; ignoring the repeat click.")
        return
    _home_check_pending = True
    pos = {"x_min": CURRENT_X, "y_min": CURRENT_Y}
    logger.info(f"Checking the home switches before {what}...")

    def _decide(states):
        global _home_check_pending
        _home_check_pending = False
        if not states:
            logger.warning(f"Could not read the home switches before {what}; going ahead without the check.")
            proceed()
            return
        bad = [ax for ax in ("x_min", "y_min")
               if _switch_pressed(states.get(ax)) and abs(pos[ax]) > HOME_SWITCH_FAR_MM]
        if not bad:
            proceed()
            return
        names = " and ".join(ax[0].upper() for ax in bad)
        where = ", ".join(f"{ax[0].upper()} = {pos[ax]:.1f} mm" for ax in bad)
        msg = (f"The {names} home switch reads PRESSED, but the head should be away from home "
               f"({where}).\n\nHoming from here would stop short and halt the board "
               f"(Homing Failed). This is usually the {names} endstop cable or plug losing contact: "
               "reseat the plug on the RAMPS board and check the cable where it bends.")
        logger.error(f"Did not start {what}: {msg}".replace("\n\n", " "))
        if mb.askyesno("Home switch reads pressed",
                       msg + "\n\nHome anyway? Only if the head really is at the switch.",
                       icon="warning", default="no"):
            logger.warning(f"Homing anyway ({what}; chosen in the dialog).")
            proceed()
        else:
            logger.info(f"{what[0].upper() + what[1:]} cancelled; nothing was sent.")

    read_home_switches(_decide)


def _refresh_work_home_label():
    try:
        work_home_str.set(f"Work home (from machine home):\nX {WORK_HOME_X:.1f}   Y {WORK_HOME_Y:.1f} mm")
        for box, value in ((work_home_x_tb, WORK_HOME_X), (work_home_y_tb, WORK_HOME_Y)):
            box.delete(0, "end")
            box.insert(0, f"{value:.1f}")
    except NameError:
        pass  # label not built yet


def set_work_home(x, y, why=""):
    """The one place the work home changes: saved to work_home_state.json at
    once, so it stays until it is deliberately changed again (survives
    restarts, E-STOPs and crashes)."""
    global WORK_HOME_X, WORK_HOME_Y
    WORK_HOME_X, WORK_HOME_Y = float(x), float(y)
    _save_work_home(WORK_HOME_X, WORK_HOME_Y)
    _refresh_work_home_label()
    _sync_map_positions()
    logger.info(f"Work home set to X={WORK_HOME_X:.1f} Y={WORK_HOME_Y:.1f} mm{why} (saved).")


def _sync_map_positions():
    """Puts the work home and the idle head on the map (machine home = 0,0)."""
    path_viewer.set_map_positions((WORK_HOME_X, WORK_HOME_Y), (CURRENT_X, CURRENT_Y))


def set_work_home_manual():
    """Sets the work home from the typed X/Y (mm from machine home). Bookkeeping
    only: nothing moves."""
    try:
        x, y = finite_float(work_home_x_tb.get()), finite_float(work_home_y_tb.get())
    except ValueError:
        mb.showwarning("Warning!!", "Enter the work home X and Y as numbers, in mm from machine home.")
        return
    if not (0 <= x <= BED_SIZE_MM and 0 <= y <= BED_SIZE_MM):
        mb.showwarning("Warning!!", f"Work home X and Y must be between 0 and {BED_SIZE_MM:g} mm.")
        return
    set_work_home(x, y, " (typed in)")


def go_to_work_home():
    """Moves the head to the work home the same way a job does: spray off,
    home, then go there. Homing first makes it correct whatever a stopped job
    or E-STOP left behind (a job's G92 offset, an untracked position)."""
    commands = ["M280 P0 S0", "G4 P250", "M211 S0", "G28 X Y", "G90",
                f"G0 X{WORK_HOME_X:.2f} Y{WORK_HOME_Y:.2f} F{JOG_FEEDRATE}"]

    def _on_success(response):
        if response.status_code == 204:
            _set_servo_indicator(False)  # this sequence starts by zeroing the servo
            logger.info(f"Homing, then moving to work home X={WORK_HOME_X:.1f} Y={WORK_HOME_Y:.1f} mm.")
        else:
            logger.error(f"Error: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to connect to OctoPrint / move machine: {exc}")

    def _go():
        global CURRENT_X, CURRENT_Y
        CURRENT_X, CURRENT_Y = WORK_HOME_X, WORK_HOME_Y
        _sync_map_positions()
        octoprint_client.send_commands(commands, on_success=_on_success, on_error=_on_error)

    home_with_switch_check("Go to Work Home", _go)


def jog_machine(event):
    global CURRENT_X, CURRENT_Y, CURRENT_Z, WORK_HOME_X, WORK_HOME_Y
    displacement = jog_option.get()
    logger.debug(f"User clicked {displacement} and {event}")
    commands = []
    if event=="MOVE":
        # Record the current jogged coordinate as the work home for future spray jobs.
        # This is bookkeeping only: the machine doesn't move, and the displayed
        # coordinate is untouched, since CURRENT_X/Y already reflects real position.
        set_work_home(CURRENT_X, CURRENT_Y)  # persists across restarts until explicitly set again
        return
    elif event == "GOTO_WORK_HOME":
        go_to_work_home()
        return
    elif event[0] == "Z" and PUMP_ENABLED_VAR.get():
        # Z is the syringe pump: the Z arrows jog the plunger (up = forward /
        # push) with the Pump tab's jog distance and speed, never the
        # 1-100 mm at jog speed an ordinary Z jog would shove it.
        pump_jog(event[-1] == "+")
        return
    elif event=="HOME":
        def _home():
            global CURRENT_X, CURRENT_Y
            CURRENT_X = 0.0
            CURRENT_Y = 0.0
            _sync_map_positions()
            # physically home to the X/Y limit switches
            octoprint_client.send_commands(
                ["G28 X Y"],
                on_success=lambda r: logger.info("Homing X/Y.") if r.status_code == 204
                else logger.error(f"Error: {r.status_code} - {r.text}"),
                on_error=lambda e: logger.error(f"Failed to connect to OctoPrint / move machine: {e}"))
        home_with_switch_check("homing", _home)
        return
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

    _sync_map_positions()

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
        
def finite_float(s):
    """float(s), but "inf" / "nan" are rejected like any other bad number
    (float() accepts them, and they would end up as X-inf in the G-code)."""
    v = float(s)
    if not math.isfinite(v):
        raise ValueError(f"not a finite number: {s!r}")
    return v

def is_float(s):
    try:
        finite_float(s)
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
            mb.showwarning("Warning!!", "Number of passes must be a positive integer")
    except ValueError:
        mb.showwarning("Warning!!", "Please enter a whole number for passes")

def setSprayerWidth():
    global SPRAYER_WIDTH
    value = sprayerWidthtb.get()
    if value == "":
        return # if nothing entered use current SPRAYER_WIDTH
    try:
        w = finite_float(value)
        if w > 0:
            SPRAYER_WIDTH = w
            logger.info(f"Sprayer width set to: {SPRAYER_WIDTH}mm")
        else:
            mb.showwarning("Warning!!", "Sprayer width must be a positive number")
    except ValueError:
        mb.showwarning("Warning!!", "Please enter a valid number for sprayer width")

def setFeedrate():
    global FEEDRATE
    value = feedratetb.get()
    if value == "":
        return   # if nothing entered use current FEEDRATE
    try:
        f = int(value)
        if f > 0:
            FEEDRATE = f
            _refresh_speed_note()
            logger.info(f"Feedrate set to: {FEEDRATE} mm/min")
        else:
            mb.showwarning("Warning!!", "Feedrate must be a positive integer")
    except ValueError:
        mb.showwarning("Warning!!", "Please enter a whole number for feedrate")

def _refresh_speed_note():
    """The main (Dimensions) page shows the speed the next job will use next
    to the recommended value, and the pump flow, so both are visible without
    opening the Additional / Pump tabs."""
    note = f"Speed: {FEEDRATE} mm/min"
    if FEEDRATE != RECOMMENDED_FEEDRATE:
        note += f"   (recommended {RECOMMENDED_FEEDRATE}; change in Additional)"
    else:
        note += "   (recommended)"
    if PUMP_ENABLED_VAR.get() and PUMP_MODE == PUMP_MODE_PASS:
        note += f"\nPump: {PUMP_ML_PER_PASS:g} mL per pass   (change in Pump)"
    elif PUMP_ENABLED_VAR.get():
        note += f"\nPump: {PUMP_FLOW_ML_H:g} mL/h while spraying   (change in Pump)"
    else:
        note += "\nPump: off   (enable in Pump)"
    speed_note_var.set(note)


PUMP_MICROSTEP_CHOICES = (1, 2, 4, 8, 16)


def _refresh_pump_note():
    """Derived numbers on the Pump tab, so a wrong syringe/lead/microstep
    entry shows up as an implausible plunger speed before a job is run."""
    try:
        pp = pump_params()
    except (ZeroDivisionError, ValueError):
        pump_note_var.set("")
        return
    if PUMP_MODE == PUMP_MODE_PASS:
        plan = pump_ratios_per_pass(original_paths, pp) if any(p != "DWELL" for p in original_paths) else []
        if plan:
            p0 = plan[0]
            pump_note_var.set(
                f"= {PUMP_ML_PER_PASS:g} mL over {p0['length_mm']:.0f} mm of sprayed line per pass\n"
                f"= {p0['flow_ml_h']:.3g} mL/h ({p0['flow_ml_h'] / 60:.3g} mL per minute) while spraying\n"
                f"   x {len(plan)} pass(es) = {PUMP_ML_PER_PASS * len(plan):g} mL for the job")
        else:
            pump_note_var.set(f"= {PUMP_ML_PER_PASS:g} mL spread over each pass's sprayed lines\n"
                              "   (the flow is shown once a shape and path are picked)")
        _refresh_pump_jog_note()
        return
    ml_per_m = pp["flow_ml_h"] / 60.0 / FEEDRATE * 1000.0  # mL per metre sprayed at FEEDRATE
    cap = syringe_capacity_ml()
    fill = (f"\n= a full {cap:g} mL syringe lasts {cap / pp['flow_ml_h'] * 60:.0f} min of spraying"
            if cap else "")
    pump_note_var.set(
        f"= {pp['flow_ml_h'] / 60:.3g} mL per minute while spraying\n"
        f"= {ml_per_m:.3g} mL per metre of line at {FEEDRATE} mm/min{fill}")
    _refresh_pump_jog_note()  # mL/h per jog speed depends on the syringe too


def setPumpSettings():
    """Applies every numeric field of the Pump tab at once, validating them
    all first (same idea as load_profile) so a typo can't leave the pump
    half-configured."""
    global PUMP_SYRINGE, PUMP_FLOW_ML_H, PUMP_SYRINGE_ID_MM, PUMP_LEAD_MM, PUMP_MICROSTEPS
    global PUMP_ML_PER_PASS
    syringe = syringe_menu.get()
    spec = syringe_spec(syringe)
    if spec:   # a listed syringe: its diameter comes from the table, not the (locked) field
        _set_syringe_entry(syringe)
    fields_ = [("flow rate" if PUMP_MODE == PUMP_MODE_RATE else "volume per pass", pumpflowtb, finite_float, lambda v: v > 0),
               ("syringe inner diameter", syringeidtb, finite_float, lambda v: v > 0),
               ("leadscrew lead", pumpleadtb, finite_float, lambda v: v > 0),
               ("microsteps", pumpmicrotb, int, lambda v: v in PUMP_MICROSTEP_CHOICES)]
    values = []
    for label, entry, cast, ok in fields_:
        text = entry.get().strip()
        try:
            v = cast(text)
        except ValueError:
            mb.showwarning("Warning!!", f"Please enter a valid number for the pump {label} (got {text!r}).")
            return
        if not ok(v):
            hint = f"one of {PUMP_MICROSTEP_CHOICES}" if label == "microsteps" else "greater than 0"
            mb.showwarning("Warning!!", f"The pump {label} must be {hint}.")
            return
        values.append(v)
    flow_or_volume, PUMP_SYRINGE_ID_MM, PUMP_LEAD_MM, PUMP_MICROSTEPS = values
    if PUMP_MODE == PUMP_MODE_PASS:
        PUMP_ML_PER_PASS = flow_or_volume
    else:
        PUMP_FLOW_ML_H = flow_or_volume
    PUMP_SYRINGE = syringe
    _refresh_speed_note()
    _refresh_pump_note()
    amount = f"{PUMP_ML_PER_PASS:g} mL per pass" if PUMP_MODE == PUMP_MODE_PASS else f"{PUMP_FLOW_ML_H:g} mL/h"
    logger.info(f"Pump settings: {amount}, {PUMP_SYRINGE} syringe {PUMP_SYRINGE_ID_MM:g} mm, "
                f"lead {PUMP_LEAD_MM:g} mm/rev, 1/{PUMP_MICROSTEPS} step")


def set_pump_mode(mode):
    """mL/h <-> mL/pass. The one entry shows the value of the chosen mode
    (each mode keeps its own value)."""
    global PUMP_MODE
    if mode not in (PUMP_MODE_RATE, PUMP_MODE_PASS):
        return
    PUMP_MODE = mode
    try:
        pump_mode_var.set(mode)
        _set_entry(pumpflowtb, PUMP_ML_PER_PASS if mode == PUMP_MODE_PASS else PUMP_FLOW_ML_H)
    except NameError:
        pass  # widgets not built yet
    _refresh_speed_note()
    _refresh_pump_note()
    logger.info(f"Pump mode: {PUMP_ML_PER_PASS:g} mL per pass, spread over each pass's sprayed lines"
                if mode == PUMP_MODE_PASS else f"Pump mode: {PUMP_FLOW_ML_H:g} mL/h while spraying")


def _on_pump_switch():
    _refresh_speed_note()
    _refresh_pump_note()
    _update_job_lock(machine_state.state)
    logger.info("Syringe pump " + ("enabled: sprayed moves will drive it; the Z jog arrows now Push (up) / "
                                   "Withdraw (down) the Manual Pump amount."
                                   if PUMP_ENABLED_VAR.get() else "disabled."))


# ---- Manual pump (Pump tab, and the jog panel's Z arrows) ----
# Push or withdraw a set amount (mL) at a set speed (mL/min). Stop sends
# M410 (quickstop), which Marlin's emergency parser acts on the moment it
# arrives -- it ends a long push mid-move.
PUMP_MANUAL_ML = ("0.01", "0.05", "0.2", "1")
PUMP_MANUAL_ML_MIN = ("0.1", "0.5", "2", "5")


def _pump_manual_values():
    return float(pump_manual_ml_var.get()), float(pump_manual_rate_var.get())


def _refresh_pump_jog_note(*_):
    try:
        ml, ml_min = _pump_manual_values()
        pp = pump_params()
    except (NameError, ZeroDivisionError, ValueError):
        return
    secs = ml / ml_min * 60
    note = f"{ml:g} mL at {ml_min:g} mL/min (= {ml_min * 60:g} mL/h) takes {secs:.1f} s" if secs < 10 else \
           f"{ml:g} mL at {ml_min:g} mL/min (= {ml_min * 60:g} mL/h) takes {secs:.0f} s"
    if ml_min * pp["mm_per_ml"] / 60.0 > PUMP_MAX_PLUNGER_MM_S:
        note += "  -- too fast for this syringe"
    pump_jog_note_var.set(note)


def pump_jog(push=True):
    """Pushes (or withdraws) the selected mL at the selected mL/min."""
    if _job_active():
        logger.warning("The manual pump is locked while a job is running.")
        return
    ml, ml_min = _pump_manual_values()
    pp = pump_params()
    mm_min = ml_min * pp["mm_per_ml"]            # plunger speed
    if mm_min / 60.0 > PUMP_MAX_PLUNGER_MM_S:
        fastest = PUMP_MAX_PLUNGER_MM_S * 60.0 / pp["mm_per_ml"]
        logger.warning(f"{ml_min:g} mL/min is too fast for the {PUMP_SYRINGE} syringe (max about "
                       f"{fastest:.2g} mL/min). Pick a slower speed.")
        return
    cap = syringe_capacity_ml()
    if cap is not None and ml > cap:
        logger.warning(f"{ml:g} mL is more than the {PUMP_SYRINGE} syringe holds ({cap:g} mL). Pick a smaller amount.")
        return
    d = ml * pp["mm_per_ml"] * pp["sign"] * (1 if push else -1)
    commands = (["G21"] + pump_setup_commands(pp, extra_mm_per_min=mm_min)
                + ["G91", f"G1 Z{d:.4f} F{mm_min:.3f}", "G90"])
    what = f"{'Pushing' if push else 'Withdrawing'} {ml:g} mL at {ml_min:g} mL/min (about {ml / ml_min * 60:.2g} s)."

    def _on_success(response):
        if response.status_code == 204:
            logger.info(what)
        else:
            logger.error(f"Pump command failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to send pump command: {exc}")

    octoprint_client.send_commands(commands, on_success=_on_success, on_error=_on_error)


def pump_stop():
    if _job_active():
        logger.warning("Use Pause / Stop Print to stop the pump during a job.")
        return

    def _on_success(response):
        if response.status_code == 204:
            logger.info("Pump stopped (quickstop).")
        else:
            logger.error(f"Pump stop failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to send pump stop: {exc}")

    octoprint_client.send_commands(["M410"], on_success=_on_success, on_error=_on_error)


def setPlumeWidth():
    global PLUME_WIDTH_MM
    value = plumetb.get()
    if value == "":
        return   # if nothing entered use current PLUME_WIDTH_MM
    try:
        w = finite_float(value)
        if w >= 0:
            PLUME_WIDTH_MM = w
            logger.info(f"Plume width set to: {PLUME_WIDTH_MM}mm (paths stay {PLUME_WIDTH_MM / 2:g}mm inside the edge)")
            if path_lb.get() != "--" and shape_to_draw is not None:
                path_clicked()  # the spray region changed; redraw the preview against it
        else:
            mb.showwarning("Warning!!", "Plume width cannot be negative")
    except ValueError:
        mb.showwarning("Warning!!", "Please enter a valid number for plume width")

def setPassDelay():
    global PASS_DELAY_S
    value = passdelaytb.get()
    if value == "":
        return   # if nothing entered use current PASS_DELAY_S
    try:
        d = finite_float(value)
        if d >= 0:
            PASS_DELAY_S = d
            logger.info(f"Pass delay set to: {PASS_DELAY_S}s")
        else:
            mb.showwarning("Warning!!", "Pass delay cannot be negative")
    except ValueError:
        mb.showwarning("Warning!!", "Please enter a valid number for pass delay")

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

def write_octoprint_preview(gcode_path):
    """OctoPrint's G-code viewer is built for 3D printers: every change of Z
    starts a new layer. The pump is on Z and moves on every sprayed line, so
    the viewer put each line on its own layer and showed a single line.
    This writes PREVIEW_<name> -- the same file with the pump's Z words taken
    out of the moves -- for viewing only. It starts with OctoPrint's @cancel,
    so pressing Print on it in OctoPrint cancels before anything moves. It is
    therefore never the selected file: finish() selects the real one."""
    folder, name = os.path.split(gcode_path)
    preview = os.path.join(folder, "PREVIEW_" + name)
    with open(gcode_path) as src, open(preview, "w") as dst:
        dst.write("; PREVIEW ONLY -- pump (Z) moves removed so OctoPrint's viewer shows the whole path.\n")
        dst.write("; Printing this file cancels at once. To run the job, select the file without PREVIEW_.\n")
        dst.write("@cancel\n")
        for line in src:
            if line.startswith(("G1 X", "G0 X")):
                line = " ".join(w for w in line.split() if not w.startswith("Z")) + "\n"
            elif line.startswith(("G92 Z", "M92 Z", "M203 Z", "M201 Z")):
                continue
            dst.write(line)
    return preview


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
    # A circle has only a diameter (the Width entry); its Length row is hidden.
    if lb.get() == CIRCLE:
        return get_width()
    length = length_tb.get()
    if length == "" or not is_float(length):
        length=5
    metric = metric_option.get()
    logger.debug(f"Using metric: {metric}")
    return metric_to_mm_converter(length, metric)

def _sync_dimension_inputs():
    """Circle: one "Diameter" input. Any other shape: Width and Length."""
    if lb.get() == CIRCLE:
        width_label.configure(text="Diameter:")
        if length_tb.winfo_manager():
            # Length is the last row; it keeps its height so nothing below
            # moves (moving CTk widgets leaves stale fragments of them).
            input_frame.grid_rowconfigure(2, minsize=input_frame.grid_bbox(0, 2)[3])
        length_label.grid_remove()
        length_tb.grid_remove()
    else:
        width_label.configure(text="Width:")
        length_label.grid()
        length_tb.grid()

def shape_clicked(event): #executed when shape from listbox is selected
    global shape_to_draw

    _sync_dimension_inputs()

    #### check whether textbox has an input or not ###
    shape = lb.get() #gets the text value of the selected shape
    if shape=="--":
        shape = RECTANGLE
        logger.info("No shape selected. Using rectangle as the default")

    if _job_active():
        # Redrawing now would replace the path the running job's live progress
        # is being drawn on. Start Print regenerates from the new choice later.
        shape_to_draw = shape
        logger.warning("A job is running; the preview will update with this change after it finishes.")
        return shape_to_draw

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
    if _job_active():
        # Same as shape_clicked(): don't swap out the path the running job is being tracked on.
        logger.warning("A job is running; the preview will update with this change after it finishes.")
        return

    path_selected = path_lb.get() #curselection outputs a tuple of ints; takes the first element
    # path_selected = path_lb.get(selected_path) # gets the text associated with element
    logger.debug(f"Selected Path: {path_selected}")
    if path_selected not in (SPIRAL, ZIGZAG, CROSSHATCH, ANGLED, ISOTROPIC, OFFSET_RASTER):
        # "--" re-picked after a real path: forget the old file so Start Print /
        # Generate can't run the previous path type's file name with no lines in it.
        path_file = ""
        original_paths = []
        path_viewer.set_planned_path([])
        path_viewer.redraw_full()
        logger.info("No path type selected.")
        return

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
        # The Width entry (labelled Diameter for a circle) is the diameter; the
        # circle sits in the corner of the work area like the rectangle does
        # (bounding box from the origin).
        r = shape_width / 2
        original_poly = Point(r, r).buffer(r, resolution=32)

    # Spray region: the substrate inset by half the plume width. The plume
    # lands PLUME_WIDTH_MM/2 either side of the nozzle, so keeping the nozzle
    # paths this far inside the edge lets the coating reach the edge without
    # crossing it. Every path type fills this region, not the raw outline.
    inset = PLUME_WIDTH_MM / 2.0
    spray_poly = original_poly.buffer(-inset) if inset > 0 else original_poly
    if spray_poly.is_empty or spray_poly.geom_type != "Polygon":
        logger.warning(f"Substrate is too small for a {PLUME_WIDTH_MM} mm plume; spraying the full outline instead.")
        spray_poly = original_poly

    numofpasses= NUM_PASSES
    original_paths = []

    # generates gcode depending on selected path; coordinates start from the origin (0,0)
    if path_selected == SPIRAL:
        base = spiral_paths(spray_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        print(original_paths)
        path_file = "spiral.gcode"
        print("spiral path generated")
    elif path_selected == ZIGZAG:
        base = raster_paths_xdir(spray_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        print(original_paths)
        path_file = "raster.gcode"
        print("raster path generated")
    elif path_selected == CROSSHATCH:
        base = crosshatch_paths(spray_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        print(original_paths)
        path_file = "crosshatch.gcode"
        print("crosshatch path generated")
    elif path_selected == ANGLED:
        base = angled_crosshatch_paths(spray_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        path_file = "angledcrosshatch.gcode"
        print("angled crosshatch path generated")
    elif path_selected == ISOTROPIC:
        base = isotropic_paths(spray_poly, SPRAYER_WIDTH)
        for i in range(numofpasses):
            original_paths.extend(base)

            if i < numofpasses - 1:
                original_paths.append("DWELL")
        path_file = "isotropic.gcode"
        print("isotropic path generated")
    elif path_selected == OFFSET_RASTER:
        original_paths = offset_raster_path(spray_poly, SPRAYER_WIDTH, numofpasses)
        print(original_paths)
        path_file = "offset.gcode"
        print("offset raster path generated")

    if not any(p != "DWELL" for p in original_paths):
        path_file = ""
        original_paths = []
        path_viewer.set_shape(selected_shape, original_poly.bounds)
        path_viewer.set_planned_path([])
        path_viewer.redraw_full(refit=True)
        logger.warning(f"{path_selected}: no spray lines fit this shape ({shape_width:g} x {shape_height:g} mm with a "
                       f"{PLUME_WIDTH_MM:g} mm plume and {SPRAYER_WIDTH:g} mm spacing). Make the shape bigger, or "
                       "reduce the plume width / line spacing in the Additional tab.")
        return

    # Edge outline pass. Raster line ends land on the edge a pitch apart (a
    # pitch x sqrt(2) apart for the 45-degree patterns), so on a curved edge, or
    # along any edge the lines meet at an angle, the plume leaves small uncoated
    # scallops between line ends. One pass around the inset outline before each
    # fill coats the edge continuously. Not needed for straight rasters on a
    # rectangle (their first/last rows already run along the edge; a ring there
    # would just double-coat those rows), and Spiral's outer ring is exactly this.
    if path_selected != SPIRAL and (selected_shape == CIRCLE or path_selected == ANGLED):
        ring = _ring_from_left(spray_poly.exterior.coords)
        with_ring = []
        for i, p in enumerate(original_paths):
            if i == 0 or original_paths[i - 1] == "DWELL":
                with_ring.append(ring)  # at the start of the job and of every pass
            with_ring.append(p)
        original_paths = with_ring
        logger.info("Added an outline pass along the edge before each fill (curved or angled edge coverage).")

    # The work home is where spraying starts: the first sprayed point goes
    # there and the shape outline moves with the path.
    original_paths, (shift_x, shift_y) = _start_at_work_home(original_paths)
    minx, miny, maxx, maxy = original_poly.bounds
    shape_bounds = (minx - shift_x, miny - shift_y, maxx - shift_x, maxy - shift_y)

    # Live mm-space preview: shape outline + planned path + head marker.
    # Byte offsets get attached once write_gcode() actually runs (see finish()/regenerate_if_stale()).
    path_viewer.set_shape(selected_shape, shape_bounds)
    path_viewer.set_plume_width(PLUME_WIDTH_MM)
    path_viewer.set_planned_path(_segments_from_paths(original_paths))
    path_viewer.redraw_full(refit=True)
    n_lines = sum(1 for p in original_paths if p != "DWELL")
    if PUMP_MODE == PUMP_MODE_PASS:
        _refresh_pump_note()  # the per-pass flow depends on this path's sprayed length
    logger.info(f"{path_selected}: {n_lines} spray lines, {SPRAYER_WIDTH} mm apart, kept {inset:g} mm inside the "
                f"edge for a {PLUME_WIDTH_MM:g} mm plume")


# =========================
# SETUP  & SHUTDOWN
# =========================
STARTUP_OCTOPRINT_WAIT_S = 120   # how long startup waits for OctoPrint's API to come up (it can take 30+ s after boot)
STARTUP_OPERATIONAL_WAIT_S = 30  # ...and then for the printer to reach "Operational" after a connect
STARTUP_RETRY_MS = 2000


def background_setup(): # connects printer to octoprint and homes, once it is safe to
    """Startup connect + homing, all non-blocking (results arrive through the
    octoprint_client worker / drain_octoprint_results like everything else).

    The steps are driven by OctoPrint's real connection state, not by "the
    request was accepted":
      1. Wait for OctoPrint's API. Right after boot launch_gui.sh starts
         OctoPrint and waits only 10 s, but OctoPrint can take 30+ s; until
         then a temporary startup server answers with 501/503 and every
         command is lost.
      2. If the printer is already connected (Operational, or a job is
         running because the GUI was restarted mid-job), leave it alone. A
         connect request makes OctoPrint close and reopen the port, which
         resets the Mega -- that would kill a running job.
      3. Otherwise send connect, then wait for "Operational" before homing.
         (A 204 from connect only means "connecting", so homing straight away
         was rejected with 409 "Printer is not operational".)
      4. Home X/Y only from Operational -- never while a job is running.

    The servo is on the RAMPS board itself (M280 through OctoPrint). This used
    to also open ARDUINO_PORT directly with pyserial "to connect the servo",
    but that is the same /dev/ttyACM0 OctoPrint uses: opening it toggles DTR
    and reboots the Mega underneath OctoPrint's connect handshake."""
    deadline = {"api": time.monotonic() + STARTUP_OCTOPRINT_WAIT_S, "operational": None}
    connect_sent = {"done": False}
    announced_wait = {"done": False}

    def _retry_later():
        root.after(STARTUP_RETRY_MS, lambda: octoprint_client.get_connection(on_success=_on_connection, on_error=_on_connection_error))

    def _on_home_success(response):
        if response.status_code == 204:
            logger.info("Homing X/Y.")
        else:
            logger.error(f"Homing failed: {response.status_code} - {response.text}")

    def _on_home_error(exc):
        logger.error(f"Failed to send homing command: {exc}")

    def _home():
        octoprint_client.send_commands(["G28 X Y"], on_success=_on_home_success, on_error=_on_home_error)

    def _on_connect_sent(response):
        if response.status_code == 204:
            logger.info("Connecting to the printer...")
        else:
            logger.error(f"Connect failed: {response.status_code} - {response.text}")
        _retry_later()

    def _on_connect_send_error(exc):
        logger.error(f"Failed to send connect command: {exc}")
        _retry_later()

    def _api_not_ready(detail):
        if time.monotonic() > deadline["api"]:
            logger.error(f"OctoPrint did not come up within {STARTUP_OCTOPRINT_WAIT_S} s ({detail}). "
                         "Start it, then press Connect and home with the jog panel.")
            return
        if not announced_wait["done"]:
            logger.info("Waiting for OctoPrint to finish starting...")
            announced_wait["done"] = True
        _retry_later()

    def _on_connection_error(exc):
        _api_not_ready(exc.__class__.__name__)

    def _on_connection(response):
        if response.status_code != 200:
            _api_not_ready(f"HTTP {response.status_code}")
            return
        try:
            state = (response.json().get("current") or {}).get("state") or ""
        except ValueError:
            _api_not_ready("unexpected reply")
            return
        s = state.lower()
        if s == "operational":
            logger.info("Printer connected (Operational).")
            _home()
        elif s.startswith(("printing", "paused", "pausing", "resuming", "cancelling", "finishing", "starting")):
            logger.warning(f"A job is already running on the printer ({state}); not reconnecting or homing.")
        elif s.startswith(("opening", "connecting", "detecting")):
            if deadline["operational"] is None:
                deadline["operational"] = time.monotonic() + STARTUP_OPERATIONAL_WAIT_S
            if time.monotonic() > deadline["operational"]:
                logger.error(f"Printer stuck in '{state}' for {STARTUP_OPERATIONAL_WAIT_S} s. "
                             "Check the USB cable/power, then use Reset & Reconnect.")
                return
            _retry_later()
        elif not connect_sent["done"]:
            # Closed / Offline / Error: connect once, then wait for Operational.
            connect_sent["done"] = True
            deadline["operational"] = time.monotonic() + STARTUP_OPERATIONAL_WAIT_S
            octoprint_client.connect_printer(port=ARDUINO_PORT, on_success=_on_connect_sent,
                                             on_error=_on_connect_send_error)
        elif time.monotonic() < deadline["operational"]:
            _retry_later()
        else:
            logger.error(f"Printer did not become Operational (state: {state}). "
                         "Check the USB cable/power, then use Reset & Reconnect.")

    octoprint_client.get_connection(on_success=_on_connection, on_error=_on_connection_error)

def finish(): # Runs when the finish shape button is clicked
    global path_file, original_paths, CURRENT_X, CURRENT_Y, _last_generated_params

    if path_lb.get() == "--":  #checks that a shape is selected first
        mb.showwarning("Warning!!", "Please select a path")
        return
    if _job_active():
        mb.showwarning("Warning!!", "A job is running. Generate again after it finishes.")
        return
    path_clicked()
    if path_file == "":
        return  # path_clicked() already explained why (no path type, or nothing fits the shape)
    if not write_gcode(path_file, original_paths):
        return
    path_viewer.attach_byte_offsets(_path_segment_index)  # same geometry path_clicked() just drew; only offsets are new
    _last_generated_params = _current_gen_snapshot()
    # CURRENT_X = 0.0
    # CURRENT_Y = 0.0
    logger.info(f"{path_file} generated")
    real_file = f"/home/ucei/Documents/UCEI/{path_file}"
    try:
        preview = write_octoprint_preview(real_file)
        # Uploaded but not selected: it stays in OctoPrint's file list for viewing.
        octoprint_client.upload_file(preview, select=False, print_now=False,
                                     on_error=lambda exc: logger.error(f"Preview upload failed: {exc}"))
    except OSError as e:
        logger.error(f"Could not write the OctoPrint preview: {e}")
    # The real job is what gets selected, so Print in OctoPrint runs it.
    logger.info(f"Loading {path_file} in OctoPrint.")
    open_in_octoprint(real_file)


# =========================
# MACHINE / PRINT CONTROL
# =========================
_last_generated_params = None

def _current_gen_snapshot():
    return (
        lb.get(), path_lb.get(), width_tb.get(), length_tb.get(), metric_option.get(),
        SPRAYER_WIDTH, NUM_PASSES, FEEDRATE, servoDegreetb.get(),
        WORK_HOME_X, WORK_HOME_Y, CONTINUOUS_SERVO_VAR.get(), AIR_CUT_VAR.get(), PASS_DELAY_S,
        PLUME_WIDTH_MM,
        # the pump settings change the G-code (not the paths), so a change must regenerate the file
        PUMP_ENABLED_VAR.get(), PUMP_MODE, PUMP_ML_PER_PASS, PUMP_FLOW_ML_H, PUMP_SYRINGE_ID_MM, PUMP_LEAD_MM, PUMP_MICROSTEPS, PUMP_REVERSE_VAR.get(),
    )

def regenerate_if_stale():
    """Regenerates path_file from the current GUI parameters if they've
    changed since the last generation, or if nothing has been generated yet.
    Used by Start Print so a stale file never gets uploaded."""
    global _last_generated_params
    if shape_to_draw is None:
        logger.warning("Please select a shape before starting a print.")
        return False
    snapshot = _current_gen_snapshot()
    if path_file == "" or snapshot != _last_generated_params:
        path_clicked()
        if path_file == "":
            return False  # path_clicked() already warned (e.g. no path type selected)
        if not write_gcode(path_file, original_paths):
            _last_generated_params = None  # the file on disk is not for these settings
            return False
        path_viewer.attach_byte_offsets(_path_segment_index)  # same geometry path_clicked() just drew; only offsets are new
        _last_generated_params = snapshot
        logger.info("Regenerated G-code for the current parameters.")
    else:
        logger.debug("G-code is already current; skipping regeneration.")
    return True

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
    if ai_controller is not None and ai_controller.intercept_start():
        return  # AI controller switched on: it sends the job one pass at a time (switched off: no effect)
    if not _validate_recorded_settings():
        return
    if not regenerate_if_stale():
        return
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
            _begin_run_log(_current_run_record, full_path)
            path_viewer.reset_progress()
            logger.info("Print job started.")
            logger.info(f"[Run Log] Run started: shape={_current_run_record.shape} "
                        f"path={_current_run_record.path_type} gcode={_current_run_record.gcode_filename} "
                        f"air={_current_run_record.air_pressure_psi or '-'} psi "
                        f"needle={_current_run_record.needle_size_mm or '-'} mm "
                        f"pump={'on' if _current_run_record.pump_enabled else 'off'}")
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

    # the job file starts with G28 X Y, so check the switches before sending it
    home_with_switch_check("the print job", lambda: octoprint_client.upload_file(
        full_path, select=True, print_now=False,
        on_success=_on_upload_success, on_error=_on_upload_error))

# ---- Unclog cycle ----
# Homes, opens the air, leaves the pump alone (it is a motion axis and the file
# has no Z), pulls the trigger to the unclog angle and sweeps it slowly back
# and forth by +/- the chosen degrees for the chosen time, while the operator
# feeds solvent through the airbrush; then trigger to 0 and air off. It runs
# as an OctoPrint job so the normal locks, Pause/Stop/E-stop and the state
# machine all apply to it, but it is never logged as a spray run.

_unclog_active = False   # True from the unclog job's start until its run-finished event has been delivered


def unclog_steps(angle, wiggle, duration_s):
    """The (servo angle, dwell ms) sequence of an unclog cycle: a slow
    triangle sweep angle-wiggle .. angle+wiggle in 1-degree steps at
    UNCLOG_SWEEP_DEG_PER_S, repeated until duration_s is used up; or, with
    wiggle 0, the angle held and re-asserted once a second. Angles are
    clamped to the servo's 0..270 range."""
    clamp = lambda a: max(0, min(270, int(round(a))))
    step_ms = int(round(1000.0 / UNCLOG_SWEEP_DEG_PER_S))
    total_ms = int(duration_s * 1000)
    if wiggle <= 0:
        return [(clamp(angle), 1000)] * max(1, int(math.ceil(total_ms / 1000.0)))
    lo, hi = clamp(angle - wiggle), clamp(angle + wiggle)
    cycle = list(range(clamp(angle), hi + 1)) + list(range(hi - 1, lo - 1, -1)) + list(range(lo + 1, clamp(angle)))
    steps, elapsed, i = [], 0, 0
    while elapsed < total_ms:
        steps.append((cycle[i % len(cycle)], step_ms))
        elapsed += step_ms
        i += 1
    return steps


def write_unclog_gcode(filename, angle, wiggle, duration_s):
    steps = unclog_steps(angle, wiggle, duration_s)
    with open(filename, "w") as f:
        f.write("G21\nG90\n")
        f.write("M280 P0 S0\n")            # nothing sprays on the way home
        f.write(f"{air_gcode(False)}\n")
        f.write("G4 P250\n")
        f.write("M211 S0\n")
        f.write("G28 X Y\n")               # home; the cycle happens here, where the airbrush is reachable
        f.write("M400\n")
        f.write(f"{air_gcode(True)}\n")    # air on (pump: no Z anywhere in this file, so it holds still)
        f.write(f"G4 P{AIR_SETTLE_MS}\n")
        f.write(f"M280 P0 S{steps[0][0]}\n")
        f.write("G4 P500\n")
        for a, ms in steps:
            f.write(f"M280 P0 S{a}\n")
            f.write(f"G4 P{ms}\n")
        f.write("M280 P0 S0\n")            # finish: trigger closed, air off
        f.write("G4 P250\n")
        f.write(f"{air_gcode(False)}\n")
        f.write(f"G4 P{AIR_OFF_SETTLE_MS}\n")
    return len(steps)


def _unclog_settings():
    """Validated (angle, wiggle, duration) from the Unclog entries. A blank
    angle means the spray angle from the Trigger box."""
    raw_angle = unclog_angle_tb.get().strip()
    try:
        angle = get_servo_angle() if raw_angle == "" else int(raw_angle)
        wiggle = int(unclog_wiggle_tb.get().strip() or 0)
        duration = finite_float(unclog_time_tb.get().strip())
    except ValueError:
        mb.showwarning("Warning!!", "Unclog: angle and sweep must be whole degrees, time a number of seconds.")
        return None
    if not 0 <= angle <= 270:
        mb.showwarning("Warning!!", "Unclog angle must be between 0 and 270 degrees."); return None
    if not 0 <= wiggle <= 135:
        mb.showwarning("Warning!!", "Unclog sweep must be between 0 and 135 degrees."); return None
    if not 1 <= duration <= 600:
        mb.showwarning("Warning!!", "Unclog time must be between 1 and 600 seconds."); return None
    return angle, wiggle, duration


def start_unclog():
    if _job_active() or machine_state.state != MachineState.IDLE:
        logger.warning("Unclog is only available while the machine is idle.")
        return
    settings = _unclog_settings()
    if settings is None:
        return
    angle, wiggle, duration = settings
    full_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), UNCLOG_GCODE)
    try:
        n = write_unclog_gcode(full_path, angle, wiggle, duration)
    except OSError as e:
        logger.error(f"Could not write {UNCLOG_GCODE}: {e}")
        return

    def _on_start_success(response):
        global _run_active, _close_requested, _run_evidence, _current_run_record, _unclog_active
        if response.status_code == 204:
            _run_active = True
            _close_requested = False
            _run_evidence = _fresh_run_evidence()
            _current_run_record = None   # not a spray run: nothing to log
            _unclog_active = True
            logger.info(f"Unclog cycle started: homing, then air on and trigger at {angle} deg "
                        f"{'sweeping +/-' + str(wiggle) + ' deg ' if wiggle else 'held '}for {duration:g} s "
                        f"({n} steps). Add the solvent to the airbrush now; the pump stays off.")
        else:
            logger.error(f"Unclog start failed: {response.status_code} - {response.text}")

    def _on_start_error(exc):
        logger.error(f"Failed to start the unclog cycle: {exc}")

    def _on_upload_success(response):
        if response.status_code != 201:
            logger.error(f"Unclog upload failed: {response.text}")
            return
        octoprint_client.start_job(on_success=_on_start_success, on_error=_on_start_error)

    def _on_upload_error(exc):
        logger.error(f"Unclog upload failed: {exc}")

    # the unclog file starts with G28 X Y too
    home_with_switch_check("the unclog cycle", lambda: octoprint_client.upload_file(
        full_path, select=True, print_now=False,
        on_success=_on_upload_success, on_error=_on_upload_error))


# ---- Clog reminder: every UNCLOG_REMINDER_S of actual spraying since the last unclog ----
CLOG_STATE_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "clog_state.json")
_spray_seconds_since_unclog = 0.0
_clog_reminders_shown = 0     # how many UNCLOG_REMINDER_S thresholds have been announced since the last unclog


def _load_clog_state():
    global _spray_seconds_since_unclog, _clog_reminders_shown
    try:
        with open(CLOG_STATE_PATH, "r") as f:
            data = json.load(f)
        _spray_seconds_since_unclog = float(data.get("spray_seconds_since_unclog", 0.0))
    except (OSError, ValueError, TypeError):
        _spray_seconds_since_unclog = 0.0
    _clog_reminders_shown = int(_spray_seconds_since_unclog // UNCLOG_REMINDER_S)


def _save_clog_state(last_unclog=None):
    data = {"spray_seconds_since_unclog": round(_spray_seconds_since_unclog, 1)}
    if last_unclog is not None:
        data["last_unclog"] = last_unclog
    try:
        with open(CLOG_STATE_PATH, "w") as f:
            json.dump(data, f)
    except OSError as e:
        logger.debug(f"Could not save {CLOG_STATE_PATH}: {e}")


def _clog_minutes():
    return int(_spray_seconds_since_unclog // 60)


def _clog_timer_tick():
    """Once a second: counts spraying time (a spray job actually PRINTING,
    not paused, not the unclog cycle itself) and raises the reminder each
    time another UNCLOG_REMINDER_S has accumulated."""
    global _spray_seconds_since_unclog, _clog_reminders_shown
    try:
        if _run_active and not _unclog_active and machine_state.state == MachineState.PRINTING:
            _spray_seconds_since_unclog += 1.0
            if int(_spray_seconds_since_unclog) % 60 == 0:
                _save_clog_state()  # survives an app restart to the minute
            due = int(_spray_seconds_since_unclog // UNCLOG_REMINDER_S)
            if due > _clog_reminders_shown:
                _clog_reminders_shown = due
                _save_clog_state()
                _show_clog_reminder()
    except Exception:
        logger.exception("Clog timer tick failed")
    finally:
        root.after(1000, _clog_timer_tick)


def _show_clog_reminder():
    """The notification: log warning, bell, and a banner that stays until
    Dismiss or until an unclog cycle completes. Deliberately not a modal
    dialog -- that would sit in front of E-STOP while the job keeps running."""
    mins = _clog_minutes()
    when = "when this job finishes" if _job_active() else "now"
    logger.warning(f"Clog check: {mins} min of spraying since the last unclog. Run Unclog {when}.")
    clog_banner.configure(text=f"CLOG CHECK: {mins} min of spraying since the last unclog - run Unclog {when}")
    clog_banner_frame.grid()
    try:
        root.bell()
    except Exception:
        pass


def _hide_clog_reminder():
    clog_banner_frame.grid_remove()


def _on_unclog_finished(record):
    """Subscribed to run-finished events: a completed unclog cycle resets the
    spraying clock; an interrupted one doesn't."""
    global _spray_seconds_since_unclog, _clog_reminders_shown
    if not record.get("unclog"):
        return
    if record.get("reason") == "completed":
        _spray_seconds_since_unclog = 0.0
        _clog_reminders_shown = 0
        _save_clog_state(last_unclog=datetime.now().isoformat(timespec="seconds"))
        _hide_clog_reminder()
        logger.info("Unclog cycle complete: trigger at 0, air off. Spraying clock reset.")
    else:
        logger.warning(f"Unclog cycle did not complete (reason={record.get('reason')}); the spraying clock "
                       f"still shows {_clog_minutes()} min. Run Unclog again when ready.")


subscribe_run_finished(_on_unclog_finished)
subscribe_run_finished(_on_run_finished_air)  # needs _current_run_record, so it is subscribed before _on_run_finished_log clears it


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
        # M410 first, as in pause_print(): the emergency parser acts on it the
        # moment it arrives and empties the motion planner, so the head stops
        # now instead of finishing every move Marlin had already buffered
        # (seconds of spraying after Stop was pressed).
        octoprint_client.send_commands(["M410"] + _spray_off_commands(), on_success=_on_servo_zero, on_error=_on_servo_zero_error)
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
    slight offset after resuming (resume_print() repositions for it).

    The servo-to-0 and air-off go in the same request, right behind M410:
    Marlin's emergency parser acts on M410 the moment it arrives, which also
    empties the motion planner, so the M280/M107 that follow take effect
    immediately instead of waiting behind queued moves."""
    def _on_stopped(response):
        if response.status_code != 204:
            logger.error(f"Quickstop / spray-off after pause failed: {response.status_code} - {response.text}")
        else:
            logger.info("Motion stopped, servo at 0, air off.")

    def _on_stopped_error(exc):
        logger.error(f"Quickstop / spray-off after pause failed: {exc}")

    def _on_success(response):
        if response.status_code == 204:
            logger.info("Print paused; stopping motion and spray immediately.")
            octoprint_client.send_commands(["M410"] + _spray_off_commands(), on_success=_on_stopped, on_error=_on_stopped_error)
        else:
            logger.error(f"Pause failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to pause print: {exc}")

    octoprint_client.pause_job(action="pause", on_success=_on_success, on_error=_on_error)

def _resume_plan():
    """What has to happen before OctoPrint resumes streaming, worked out from
    the file position it paused at (the last line it sent) and the running
    file's segment index. Returns (commands, note).

    The rule: spray only ever starts at the start of a sprayed segment and
    only from the file's own on-commands if those are still ahead. So:
      - If the next unsent move is a sprayed segment of a path the file has
        already started, the head is first moved there dry (M410 discarded
        the rest of whatever was in flight, so it's somewhere behind), and
        the servo/air are switched on there -- the file won't do it again.
      - If the file's own servo/air on-commands for the next sprayed segment
        are still ahead (paused in the header, between lines, during a
        cooldown), nothing is switched on: the file does it at the right
        moment, and the intervening travel is dry.
      - In continuous mode mid-run the file never re-engages the servo, so
        that is done here before resuming."""
    if _unclog_active:
        # Not a path job: the segment index belongs to the last spray file.
        # The cycle's own M280 lines re-set the trigger within a step; only
        # the air (opened once at the start of the file) needs reopening.
        return [air_gcode(True), f"G4 P{AIR_SETTLE_MS}"], "unclog cycle: air back on"
    progress = _run_evidence.get('last_known_progress') or {}
    filepos = progress.get("filepos")
    if filepos is None or not _path_segment_index:
        return [], "resume point unknown; resuming with the servo at 0 and the air off"
    idx = next((i for i, s in enumerate(_path_segment_index)
                if s.get("byte_end") is not None and filepos < s["byte_end"]), None)
    if idx is None:
        return [], "every move has already been sent; resuming"
    nxt = _path_segment_index[idx]
    spray_seg = next((s for s in _path_segment_index[idx:]
                      if s["spray"] and s.get("path_start_byte") == nxt.get("path_start_byte")), None)
    angle = _current_run_record.servo_angle if _current_run_record is not None else get_servo_angle()

    # filepos is the end of the last line OctoPrint sent, so a line whose
    # offset is < filepos has been sent; one whose offset == filepos has not.
    def _sent(offset):
        return offset is not None and filepos > offset

    commands, notes = [], []
    moved = False
    # Any move of a path whose transit G0 has already been sent (a sprayed
    # segment, or a lead-in the file is about to spray / switch the air on
    # for): M410 may have thrown that transit away, so the head is not where
    # the file thinks. Go there dry before anything is switched on.
    if _sent(nxt.get("path_start_byte")):
        sx, sy = nxt["start_xy"]
        commands += [f"G0 X{sx + _gcode_origin[0]:.2f} Y{sy + _gcode_origin[1]:.2f} F{TRAVEL_FEEDRATE}", "M400"]
        notes.append(f"moving dry to the resume point ({sx:.1f}, {sy:.1f})")
        moved = True
    if _run_uses_pump() and nxt.get("z_start") is not None:
        # The pump (Z) stopped wherever the quickstop caught it, somewhere
        # behind the file's Z for the next move. Its Z targets are absolute,
        # so without this the first sprayed move after the resume would also
        # pump the whole shortfall -- the volume meant for the moves that were
        # discarded (and are not re-sprayed) -- as one burst. Declaring the
        # pump to be at the next move's start position makes it carry on at
        # the flow rate instead.
        commands.append(f"G92 Z{nxt['z_start']:.4f}")
        notes.append("pump position synced")
    if spray_seg is not None:
        engage = []
        servo_at = spray_seg.get("servo_engage_byte")
        if servo_at is None or _sent(servo_at):
            engage.append(f"M280 P0 S{angle}")
            notes.append("servo re-engaged")
        air_at = spray_seg.get("air_engage_byte")
        if _run_uses_air_cut() and _sent(air_at):
            engage.append(air_gcode(True))
            notes.append("air back on")
        if engage and not moved:
            # Paused on a dry move (lead-in, or the transit in continuous
            # mode) after the file already switched the spray on: M410 left
            # the head somewhere short of it, so the next move would run from
            # there with the spray on -- a line off the path. Put the head
            # where the file expects first: the start of a lead-in (it's
            # sprayed along the line's own direction), or the end of a
            # transit / park (that move then has nothing left to do).
            tx, ty = nxt["end_xy"] if nxt.get("kind") in ("transit", "park") else nxt["start_xy"]
            engage = [f"G0 X{tx + _gcode_origin[0]:.2f} Y{ty + _gcode_origin[1]:.2f} F{TRAVEL_FEEDRATE}", "M400"] + engage
            notes.insert(0, f"moving dry to ({tx:.1f}, {ty:.1f})")
        commands += engage
    if commands:
        commands.append("G4 P300")  # let the servo/valve settle before motion resumes
        return commands, "; ".join(notes)
    return [], "next move is dry; the file switches the spray on itself"


def resume_print():
    """Resumes a paused print without spraying anything that isn't a sprayed
    segment: see _resume_plan(). Nothing is switched on blindly -- the old
    behaviour of restoring the servo and air before resuming meant whatever
    move came next (a transit, the travel from home) got sprayed."""
    def _on_success(response):
        if response.status_code == 204:
            logger.info("Print resumed.")
        else:
            logger.error(f"Resume failed: {response.status_code} - {response.text}")

    def _on_error(exc):
        logger.error(f"Failed to resume print: {exc}")

    def _do_resume():
        octoprint_client.pause_job(action="resume", on_success=_on_success, on_error=_on_error)

    def _on_prepared(response):
        if response.status_code != 204:
            logger.error(f"Resume preparation failed: {response.status_code} - {response.text}. "
                         "Not resumed; press Resume again.")
            return
        _do_resume()

    def _on_prepare_error(exc):
        logger.error(f"Resume preparation failed: {exc}. Not resumed; press Resume again.")

    commands, note = _resume_plan()
    logger.info(f"Resuming: {note}.")
    if commands:
        octoprint_client.send_commands(commands, on_success=_on_prepared, on_error=_on_prepare_error)
    else:
        _do_resume()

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
    global _estop_recovery_scheduled
    machine_state.trigger_estop()
    _run_evidence['estop_latched'] = True
    _estop_recovery_scheduled = False
    _send_estop(attempt=1)

ESTOP_AUTO_RESET_DELAY_MS = 1500
_estop_recovery_scheduled = False

def _estop_delivered(how):
    """Runs once the stop is known to have reached the board (M112 POST
    accepted, or the board seen offline while latched). Closes the run and,
    once, schedules the automatic Reset & Reconnect: M112 halts the board
    but leaves the air output (fan pin) and the servo exactly as they were,
    and only a board reboot -- which reconnecting causes -- turns the air
    off; the servo is then zeroed as soon as the board is back."""
    global _estop_recovery_scheduled
    request_close()
    _hide_estop_failure_banner()
    if not _estop_recovery_scheduled:
        _estop_recovery_scheduled = True
        logger.warning(f"E-STOP delivered ({how}). Resetting the board in {ESTOP_AUTO_RESET_DELAY_MS / 1000:g}s "
                       "to cut the air and zero the servo.")
        root.after(ESTOP_AUTO_RESET_DELAY_MS, _auto_reset_after_estop)

def _auto_reset_after_estop():
    if machine_state.state != MachineState.ESTOPPED:
        return  # already reset by hand
    reset_and_reconnect()

def _send_estop(attempt):
    def _on_success(response):
        if response.status_code == 204:
            logger.info(f"M112 emergency stop sent (attempt {attempt}).")
            _estop_delivered(f"attempt {attempt}")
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
            _estop_delivered("background retry")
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
    _estop_delivered("board seen offline")

_reset_in_progress = False  # one Reset & Reconnect at a time (see reset_and_reconnect)

def reset_and_reconnect():
    """Reset & Reconnect, revealed only while ESTOPPED. Disconnects, reconnects
    (opening the serial port toggles DTR, which hardware-resets the Mega2560
    that M112's kill() halted), waits for the board to actually come back
    online, then zeros the spray servo -- M280 cannot succeed until after the
    board has rebooted and OctoPrint has re-established the connection.

    Only one runs at a time: a second E-STOP press re-arms the automatic reset
    and the button stays visible, and a second disconnect landing in the
    middle of the first reconnect would reset the board again and abandon the
    first attempt's servo zeroing."""
    global _reset_in_progress
    if _reset_in_progress:
        logger.info("Reset & Reconnect is already in progress.")
        return
    _reset_in_progress = True

    def _done():
        global _reset_in_progress
        _reset_in_progress = False

    def _on_servo_zeroed(response):
        _done()
        if response.status_code != 204:
            logger.error(f"Failed to zero servo: {response.status_code} - {response.text}")
        else:
            logger.info("Servo zeroed after E-STOP reset.")

    def _on_servo_zero_error(exc):
        _done()
        logger.error(f"Failed to zero servo after E-STOP reset: {exc}")

    def _poll_for_reconnect(attempts_left):
        if attempts_left <= 0:
            _done()
            logger.error("Board did not come back online after E-STOP reset; "
                          "servo was not zeroed. Check the connection manually.")
            return

        def _on_check(response):
            connected = False
            try:
                if response.status_code == 200:
                    state_text = response.json().get("current", {}).get("state", "")
                    # Only "Operational" accepts commands. "Opening serial connection" /
                    # "Connecting" right after the connect POST would reject the servo
                    # zero with 409 and leave the trigger at the spray angle.
                    connected = state_text == "Operational"
            except Exception:
                connected = False
            if connected:
                logger.info("Board is back online; zeroing spray servo.")
                _set_air_indicator(False)  # the reboot switched the fan output (air valve) off
                machine_state.clear_estop()
                octoprint_client.send_commands(_spray_off_commands(), on_success=_on_servo_zeroed, on_error=_on_servo_zero_error)
            else:
                root.after(1000, lambda: _poll_for_reconnect(attempts_left - 1))

        def _on_check_error(exc):
            root.after(1000, lambda: _poll_for_reconnect(attempts_left - 1))

        octoprint_client.get_connection(on_success=_on_check, on_error=_on_check_error)

    def _after_reconnect_command(response):
        logger.info("Reconnect command sent; waiting for the board to come back online...")
        _poll_for_reconnect(attempts_left=30)

    def _on_reconnect_error(exc):
        _done()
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
    num_passes: int = 0
    servo_angle: int = 0
    continuous_servo: bool = False
    gcode_filename: str = ""
    pass_delay_s: float = 0.0
    air_cut: bool = False
    plume_width_mm: float = 0.0
    pump_enabled: bool = False
    pump_flow_ml_h: float = 0.0   # flow while spraying (first pass) that the job's file actually used
    pump_mode: str = ""           # "mL/h" or "mL/pass"
    pump_ml_per_pass: float = 0.0 # set volume per pass (mL/pass mode only)
    syringe: str = ""             # SYRINGES name or "Custom"
    syringe_id_mm: float = 0.0
    pump_lead_mm: float = 0.0
    pump_microsteps: int = 0
    pump_reverse: bool = False
    pump_volume_ml: float = 0.0   # what the job's file dispenses in full (0 with the pump off)
    air_pressure_psi: str = ""    # record-only airbrush settings typed on the Dimensions page ("" = not entered)
    needle_size_mm: str = ""
    bed_temp_c: str = ""          # record-only, typed on the Dimensions page
    z_height_mm: str = ""         # record-only (Z is the pump, so the nozzle height is set by hand)
    work_home_x_mm: float = 0.0   # work home used, from machine home
    work_home_y_mm: float = 0.0
    passes_completed: int = 0     # updated as each pass finishes, so a crash still shows how far it got
    gcode_copy: str = ""          # copy of the exact G-code that ran, saved next to this file
    started_from: str = "app"     # "app" (Start Print) or "OctoPrint" (Print pressed on OctoPrint's page)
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


class DayFolderLogHandler(logging.Handler):
    """Appends every INFO+ message to SprayLogs/<YYYY-MM-DD>/events.log, so
    each day's folder has the full story of that day next to its run files.
    Opens/closes the file per message (low rate), so nothing sits in a buffer
    if the app crashes; a new day's folder is created on its first message."""
    def emit(self, record):
        try:
            day_dir = os.path.join(SPRAY_LOG_DIR, datetime.now().strftime("%Y-%m-%d"))
            os.makedirs(day_dir, exist_ok=True)
            with open(os.path.join(day_dir, "events.log"), "a") as f:
                f.write(self.format(record) + "\n")
        except Exception:
            pass  # logging must never take the app down


_day_log_handler = DayFolderLogHandler(level=logging.INFO)
_day_log_handler.setFormatter(logging.Formatter('%(asctime)s %(levelname)s: %(message)s', datefmt='%Y-%m-%d %H:%M:%S'))
logger.addHandler(_day_log_handler)


def _run_log_path_for(dt):
    """One CSV file per run: SprayLogs/<YYYY-MM-DD>/<HH-MM-SS>.csv. Creates
    the day folder if this is the first run logged that day."""
    day_dir = os.path.join(SPRAY_LOG_DIR, dt.strftime("%Y-%m-%d"))
    os.makedirs(day_dir, exist_ok=True)
    base = os.path.join(day_dir, dt.strftime("%H-%M-%S"))
    path, n = base + ".csv", 1
    while os.path.exists(path):  # two runs started in the same second must not overwrite each other
        n += 1
        path = f"{base}_{n}.csv"  # "_" sorts after "." so read_run_records() keeps them in start order
    return path


def append_run_record(record):
    """Writes record to its own new file (header + one row), returning the
    path written to."""
    dt = datetime.fromisoformat(record.timestamp_start)
    path = _run_log_path_for(dt)
    write_run_record_row(path, asdict(record))
    return path


def write_run_record_row(filepath, row):
    """Overwrites an existing per-run file with a row dict (same file, same
    single-row-plus-header shape). Written to a temp file, flushed to disk
    and swapped in, so a crash or power cut mid-write can never leave a
    half-written (or empty) run file behind."""
    tmp = filepath + ".tmp"
    # columns an older file has that RunRecord no longer does (e.g. overrun_mm
    # in the Aug 2026 runs) are kept, not silently dropped on re-save
    extra = [k for k in row if isinstance(k, str) and k not in RUN_LOG_CSV_FIELDS]
    with open(tmp, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=RUN_LOG_CSV_FIELDS + extra, extrasaction="ignore")
        writer.writeheader()
        writer.writerow(row)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, filepath)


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
                with open(fpath, "r", newline="", encoding="utf-8", errors="replace") as f:
                    rows = list(csv.DictReader(f))
            except (OSError, csv.Error) as exc:
                # One damaged run file (e.g. re-saved by Excel, or cut off by a
                # power loss) must not stop the app from starting or hide every
                # other run -- this runs at startup and after every finished run.
                logger.warning(f"Skipping unreadable run log {fpath}: {exc}")
                continue
            if rows:
                records.append((fpath, rows[0]))
    return records


def merge_comment(existing, new):
    """existing + new as "existing; new", without ever adding text that is
    already there (the same note attached twice, or attached during the run
    and still in the box when it ends)."""
    existing, new = (existing or "").strip(), (new or "").strip()
    if not new:
        return existing
    if not existing:
        return new
    if new == existing or new in [part.strip() for part in existing.split(";")] or existing.endswith(new):
        return existing
    return f"{existing}; {new}"


def rewrite_last_run_comment(comment):
    """Rewrites the most recent run's file with its comments field updated.
    Returns False if there are no runs logged yet."""
    records = read_run_records()
    if not records:
        return False
    filepath, row = records[-1]
    if _current_run_record is not None and _current_run_log_path == filepath:
        existing = (_current_run_record.comments or "").strip()   # the live run's record is the newest copy
    else:
        existing = (row.get("comments") or "").strip()
    # add to a comment typed in the Log table, don't replace it, and never add it twice
    save_run_comment(filepath, merge_comment(existing, comment))
    return True


_current_run_record = None  # set by start_print() on success, consumed and cleared by _on_run_finished_log()
_current_run_log_path = None  # its file, written the moment the run starts and updated after every pass


def _begin_run_log(record, gcode_path):
    """Writes the run's file as soon as it starts (stop_reason "in_progress")
    and saves a copy of the exact G-code next to it, so an E-STOP, a crash or
    a power cut still leaves a record of the run in that day's folder."""
    global _current_run_log_path
    try:
        _current_run_log_path = append_run_record(record)
        logger.info(f"[Run Log] Run file started: {_current_run_log_path}")
    except Exception as exc:
        _current_run_log_path = None  # the end of the run will still try to write it
        logger.error(f"[Run Log] Could not write the run file at start: {exc}")
        return
    try:
        copy = os.path.splitext(_current_run_log_path)[0] + ".gcode"
        shutil.copyfile(gcode_path, copy)
        record.gcode_copy = os.path.basename(copy)
        write_run_record_row(_current_run_log_path, asdict(record))
    except Exception as exc:
        logger.warning(f"[Run Log] Could not save a copy of the G-code with the run: {exc}")


def _adopt_octoprint_job(progress):
    """A job started with OctoPrint's own Print button (not Start Print here)
    used to run with no run log at all. When one is seen printing, it is
    logged like any other run: the app's current settings are recorded (they
    produced the file if it is the one last generated here) along with the
    file OctoPrint is running. The view-only PREVIEW_ copy is ignored (it
    cancels itself on its first line)."""
    global _run_active, _close_requested, _run_evidence, _current_run_record, _pass_end_bytes
    if _run_active or _unclog_active or not progress or machine_state.state != MachineState.PRINTING:
        return
    name = progress.get("name") or ""
    if not name or name.startswith("PREVIEW_") or name == UNCLOG_GCODE:
        return
    _run_active = True
    _close_requested = False
    _run_evidence = _fresh_run_evidence()
    record = _snapshot_run_record()
    record.gcode_filename = name
    record.started_from = "OctoPrint"
    if name != path_file:
        _pass_end_bytes = []  # not the file generated here: passes can't be counted from it
        logger.warning(f"[Run Log] OctoPrint is running '{name}', not the last file generated here "
                       f"('{path_file or 'none'}'); its settings in the log may not match that file.")
    _current_run_record = record
    _begin_run_log(record, os.path.join(os.path.dirname(os.path.abspath(__file__)), name))
    logger.info(f"[Run Log] A job was started from OctoPrint ({name}); it is being logged. "
                "Tip: Start Print in this app does this too and also handles pause/resume of the pump.")


def _on_progress_pass_log(progress):
    """Counts finished passes from OctoPrint's file position and rewrites the
    run file each time one completes."""
    if _current_run_record is None or _current_run_log_path is None or not progress:
        return
    filepos = progress.get("filepos")
    if filepos is None:
        return
    done = sum(1 for b in _pass_end_bytes if filepos >= b)
    if done > _current_run_record.passes_completed:
        _current_run_record.passes_completed = done
        try:
            write_run_record_row(_current_run_log_path, asdict(_current_run_record))
            logger.info(f"[Run Log] Pass {done} of {_current_run_record.num_passes} done (saved).")
        except Exception as exc:
            logger.error(f"[Run Log] Could not save pass {done}: {exc}")


def mark_interrupted_runs():
    """At startup: a run file still marked "in_progress" belongs to a run the
    app never saw finish (it crashed, was closed, or the Pi lost power)."""
    for fpath, row in read_run_records():
        if row.get("stop_reason") == "in_progress":
            row["stop_reason"] = "interrupted (app closed or crashed)"
            try:
                write_run_record_row(fpath, row)
                logger.warning(f"[Run Log] {fpath}: the app stopped during this run; marked as interrupted "
                               f"({row.get('passes_completed') or 0} pass(es) recorded as done).")
            except OSError as exc:
                logger.error(f"[Run Log] Could not update {fpath}: {exc}")


def _snapshot_run_record():
    """Snapshots the validated values that actually produced the job
    currently loaded as path_file -- the globals (SPRAYER_WIDTH, FEEDRATE,
    NUM_PASSES), not raw textbox strings. Widget reads here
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
        num_passes=NUM_PASSES,
        servo_angle=get_servo_angle(),
        continuous_servo=CONTINUOUS_SERVO_VAR.get(),
        gcode_filename=path_file,
        pass_delay_s=PASS_DELAY_S,
        air_cut=AIR_CUT_VAR.get(),
        plume_width_mm=PLUME_WIDTH_MM,
        pump_enabled=PUMP_ENABLED_VAR.get(),
        pump_flow_ml_h=_last_gcode_pump_flow_ml_h if PUMP_ENABLED_VAR.get() else PUMP_FLOW_ML_H,
        pump_mode=PUMP_MODE,
        pump_ml_per_pass=PUMP_ML_PER_PASS if PUMP_MODE == PUMP_MODE_PASS else 0.0,
        syringe=PUMP_SYRINGE,
        syringe_id_mm=PUMP_SYRINGE_ID_MM,
        pump_lead_mm=PUMP_LEAD_MM,
        pump_microsteps=PUMP_MICROSTEPS,
        pump_reverse=PUMP_REVERSE_VAR.get(),
        pump_volume_ml=_last_gcode_pump_volume_ml,
        air_pressure_psi=get_air_pressure_psi()[1],
        needle_size_mm=get_needle_size_mm()[1],
        bed_temp_c=get_bed_temp_c()[1],
        z_height_mm=get_z_height_mm()[1],
        work_home_x_mm=WORK_HOME_X,
        work_home_y_mm=WORK_HOME_Y,
        stop_reason="in_progress",
    )


def _on_run_finished_log(record):
    """Subscribed to subscribe_run_finished(); completes and appends the
    RunRecord snapshotted when the run started. Runs for every stop reason
    (completed, user_stop, emergency_stop, external_cancel, error) -- there
    is no reason that skips logging."""
    global _current_run_record
    reason = record.get("reason")
    if record.get("unclog"):
        return  # maintenance cycle, not a spray run: handled by _on_unclog_finished, not logged as a run
    if _current_run_record is None:
        logger.warning(f"[Run Log] Run finished (reason={reason}) but no run record was snapshotted; nothing logged.")
        return

    end_dt = datetime.now()
    try:
        start_dt = datetime.fromisoformat(_current_run_record.timestamp_start)
        duration_s = round((end_dt - start_dt).total_seconds(), 1)
    except ValueError:
        duration_s = 0.0

    global _current_run_log_path
    _current_run_record.timestamp_end = end_dt.isoformat(timespec="seconds")
    _current_run_record.duration_s = duration_s
    _current_run_record.stop_reason = reason
    # keep a comment typed into the Log table (or attached) during the run; add the box's text after it once
    _current_run_record.comments = merge_comment(_current_run_record.comments,
                                                 comments_textbox.get("1.0", "end"))
    if reason == "completed":
        _current_run_record.passes_completed = _current_run_record.num_passes

    finished = _current_run_record
    run_log_path = _current_run_log_path
    _current_run_record = None  # cleared even if the write below fails: a stale record would keep
                                # steering _run_uses_pump()/_run_uses_air_cut() after the run is over
    _current_run_log_path = None
    try:
        if run_log_path:
            write_run_record_row(run_log_path, asdict(finished))  # the file written at start
        else:
            run_log_path = append_run_record(finished)
    except Exception as exc:
        logger.error(f"[Run Log] Run finished (reason={reason}, {duration_s} s) but could not be written "
                     f"to {SPRAY_LOG_DIR}: {exc}. Run data: {asdict(finished)}")
        return  # keep the comments box so the note isn't lost
    logger.info(f"[Run Log] Run finished: reason={reason} duration_s={duration_s} -> logged to {run_log_path}")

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
    _close_comment_editor(save=True)  # rows get new iids below; save what is typed first
    run_tree.delete(*run_tree.get_children())
    _run_rows_by_iid.clear()
    records = list(reversed(read_run_records()))
    for i, (filepath, row) in enumerate(records):
        iid = str(i)
        _run_rows_by_iid[iid] = (filepath, row)
        run_tree.insert("", "end", iid=iid, values=tuple(_run_table_value(row, col) for col in run_tree_columns))


def _run_table_value(row, col):
    """What the Log table shows for one cell; the Pump column shows the flow
    in whichever unit that run used (mL/h or mL/pass)."""
    if col == "pump":
        if row.get("pump_mode") == PUMP_MODE_PASS and row.get("pump_ml_per_pass", "") not in ("", "0", "0.0"):
            return f"{row['pump_ml_per_pass']} mL/pass"
        flow = row.get("pump_flow_ml_h", "")
        return f"{flow} mL/h" if flow not in ("", None) else ""
    if col == "comments":
        return " ".join(str(row.get(col, "") or "").split())  # one line in the table; the file keeps it as typed
    if col == "timestamp_start":  # 2026-08-03T16:25:12 -> 2026-08-03 16:25 (seconds stay in the file)
        return str(row.get(col, "")).replace("T", " ")[:16]
    return row.get(col, "")


_comment_editor = {"entry": None, "filepath": None, "iid": None}


def save_run_comment(filepath, comment):
    """Saves comment into that one run's file (re-read first, so nothing
    written since the table was loaded -- e.g. a pass finishing -- is lost).
    The run that is spraying right now also gets it in its live record, so
    the pass saves and the end-of-run save keep it."""
    global _current_run_record
    comment = comment.strip()
    if _current_run_record is not None and _current_run_log_path == filepath:
        _current_run_record.comments = comment
        write_run_record_row(filepath, asdict(_current_run_record))
    else:
        with open(filepath, "r", newline="", encoding="utf-8", errors="replace") as f:
            rows = list(csv.DictReader(f))
        if not rows:
            raise OSError(f"{filepath} has no run in it")
        row = rows[0]
        row["comments"] = comment
        write_run_record_row(filepath, row)
    for iid, (fpath, row) in _run_rows_by_iid.items():
        if fpath == filepath:
            row["comments"] = comment
            if run_tree.exists(iid):
                run_tree.set(iid, "comments", _run_table_value(row, "comments"))
    logger.info(f"[Run Log] Comment saved for the run {os.path.basename(os.path.dirname(filepath))} "
                f"{os.path.splitext(os.path.basename(filepath))[0]}.")


def _close_comment_editor(save):
    entry, filepath = _comment_editor["entry"], _comment_editor["filepath"]
    if entry is None:
        return
    _comment_editor.update(entry=None, filepath=None, iid=None)  # first: destroy() fires <FocusOut> again
    text = entry.get()
    entry.destroy()
    if not save:
        return
    old = next((row.get("comments", "") for fpath, row in _run_rows_by_iid.values() if fpath == filepath), None)
    if old is not None and text.strip() == " ".join(str(old or "").split()):
        return  # unchanged (also keeps line breaks typed in the run-edit dialog)
    try:
        save_run_comment(filepath, text)
    except Exception as exc:
        logger.error(f"[Run Log] Could not save the comment to {filepath}: {exc}")
        mb.showerror("Comment not saved", f"Could not save the comment to\n{filepath}\n\n{exc}")


def _on_app_close():
    """Window close button: save a comment box that is still open first."""
    try:
        _close_comment_editor(save=True)
    finally:
        root.destroy()


def _on_run_tree_click(event):
    """A click in the Comments column opens a text box right in that cell.
    Enter or clicking elsewhere saves it into that run's file; Esc cancels."""
    _close_comment_editor(save=True)
    if run_tree.identify_region(event.x, event.y) != "cell":
        return
    iid = run_tree.identify_row(event.y)
    col_id = run_tree.identify_column(event.x)  # "#1", "#2", ...
    try:
        col = run_tree_columns[int(col_id[1:]) - 1]
    except (ValueError, IndexError):
        return
    if col != "comments" or iid not in _run_rows_by_iid:
        return
    # after_idle: the table's own click handling (select the row, take the
    # keyboard focus) runs after this; opening the box first would lose the focus
    run_tree.after_idle(lambda: _open_comment_editor(iid, col_id))


def _open_comment_editor(iid, col_id):
    if iid not in _run_rows_by_iid or not run_tree.exists(iid):
        return
    bbox = run_tree.bbox(iid, col_id)
    if not bbox:
        return
    x, y, w, h = bbox
    filepath, row = _run_rows_by_iid[iid]
    entry = tk.Entry(run_tree, bg="#1e1e1e", fg="white", insertbackground="white",
                     relief="solid", borderwidth=1, highlightthickness=0)
    entry.insert(0, _run_table_value(row, "comments"))
    entry.place(x=x, y=y, width=max(w, 200), height=h)
    entry.focus_set()
    entry.icursor("end")
    _comment_editor.update(entry=entry, filepath=filepath, iid=iid)
    entry.bind("<Return>", lambda e: _close_comment_editor(save=True))
    entry.bind("<KP_Enter>", lambda e: _close_comment_editor(save=True))
    entry.bind("<Escape>", lambda e: _close_comment_editor(save=False))
    entry.bind("<FocusOut>", lambda e: _close_comment_editor(save=True))


def _on_run_row_double_click(event):
    """Opens an editable form for the double-clicked run -- every
    RunRecord field can be changed and saved, which rewrites that run's
    specific file in place and refreshes the table."""
    if run_tree.identify_column(event.x) == f"#{len(run_tree_columns)}":
        return  # the Comments column: a single click already opened its text box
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
        global _current_run_record
        updated_row = dict(row)   # keeps any older columns this file has
        updated_row.update({key: field_entries[key].get() for key in RUN_LOG_CSV_FIELDS})
        if _current_run_record is not None and _current_run_log_path == filepath:
            # the run is still going: its live record is re-saved after every pass and at the
            # end, so put the edits there too or they would be overwritten
            for f in fields(RunRecord):
                raw = updated_row.get(f.name, "")
                try:
                    if f.type is bool or f.type == "bool":
                        val = str(raw).strip().lower() in ("true", "1", "yes")
                    elif f.type in (int, "int"):
                        val = int(float(raw)) if str(raw).strip() else 0
                    elif f.type in (float, "float"):
                        val = float(raw) if str(raw).strip() else 0.0
                    else:
                        val = raw
                except ValueError:
                    mb.showwarning("Warning!!", f"{f.name} must be a number.")
                    return
                setattr(_current_run_record, f.name, val)
        write_run_record_row(filepath, updated_row)
        logger.info(f"[Run Log] Updated run record: {filepath}")
        detail.destroy()
        refresh_run_table()

    def _save_as_profile():
        name = f"Run {row.get('timestamp_start', '')}".strip()
        updated_row = {key: field_entries[key].get() for key in RUN_LOG_CSV_FIELDS}
        save_profile(name, _profile_from_run_row(updated_row))

    save_button = tk.Button(detail, text="Save", command=_save_edits)
    save_button.grid(row=len(RUN_LOG_CSV_FIELDS), column=0, pady=10)
    profile_button = tk.Button(detail, text="Save these settings as a profile", command=_save_as_profile)
    profile_button.grid(row=len(RUN_LOG_CSV_FIELDS), column=1, pady=10)


# =========================
# SETTINGS PROFILES
# =========================
# Named snapshots of every setting that shapes a spray job, stored together in
# profiles.json next to this script as {name: {setting: value}}. A profile can
# be saved from the current settings (Profiles tab) or from any logged run
# (run-detail dialog), and loading one puts every value back into the GUI.

PROFILES_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "profiles.json")


def read_profiles():
    try:
        with open(PROFILES_PATH, "r") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def _write_profiles(profiles):
    try:
        with open(PROFILES_PATH, "w") as f:
            json.dump(profiles, f, indent=2, sort_keys=True)
        return True
    except OSError as e:
        logger.error(f"[Profiles] Failed to save {PROFILES_PATH}: {e}")
        return False


def _current_profile():
    """The settings that would actually be used for the next job -- applied
    globals (SPRAYER_WIDTH, FEEDRATE, ...) rather than unapplied textbox text,
    matching what _snapshot_run_record() logs."""
    return {
        "shape": lb.get(),
        "path_type": path_lb.get(),
        "width": width_tb.get(),
        "length": length_tb.get(),
        "units": metric_option.get(),
        "sprayer_width_mm": SPRAYER_WIDTH,
        "num_passes": NUM_PASSES,
        "feedrate": FEEDRATE,
        "pass_delay_s": PASS_DELAY_S,
        "plume_width_mm": PLUME_WIDTH_MM,
        "servo_angle": servoDegreetb.get(),
        "air_cut": AIR_CUT_VAR.get(),
        "pump_flow_ml_h": PUMP_FLOW_ML_H,
        "pump_mode": PUMP_MODE,
        "pump_ml_per_pass": PUMP_ML_PER_PASS,
        "syringe": PUMP_SYRINGE,
        "syringe_id_mm": PUMP_SYRINGE_ID_MM,
        "pump_lead_mm": PUMP_LEAD_MM,
        "pump_microsteps": PUMP_MICROSTEPS,
        "pump_reverse": PUMP_REVERSE_VAR.get(),
        "air_pressure_psi": airpsitb.get().strip(),
        "needle_size_mm": needletb.get().strip(),
        "bed_temp_c": bedtemptb.get().strip(),
        "z_height_mm": zheighttb.get().strip(),
        "work_home_x_mm": WORK_HOME_X,
        "work_home_y_mm": WORK_HOME_Y,
    }


def _profile_from_run_row(row):
    """Converts a run-history CSV row (all strings, dimensions in mm) into a
    profile. Fields an older run file doesn't have are left out, so loading
    the profile keeps the current value for them."""
    def _bool(v):
        return str(v).strip().lower() == "true"

    profile = {
        "shape": row.get("shape", ""),
        "path_type": row.get("path_type", ""),
        "width": row.get("width_mm", ""),
        "length": row.get("length_mm", ""),
        "units": MILLIMETERS,  # the run log stores dimensions already converted to mm
        "servo_angle": row.get("servo_angle", ""),
        "air_pressure_psi": row.get("air_pressure_psi", ""),
        "needle_size_mm": row.get("needle_size_mm", ""),
        "bed_temp_c": row.get("bed_temp_c", ""),
        "z_height_mm": row.get("z_height_mm", ""),
        "syringe": row.get("syringe", ""),
        "pump_mode": row.get("pump_mode", ""),
    }
    numeric = {"sprayer_width_mm": ("sprayer_width_mm", float),
               "num_passes": ("num_passes", int), "feedrate": ("feedrate", int),
               "pass_delay_s": ("pass_delay_s", float), "plume_width_mm": ("plume_width_mm", float),
               "pump_flow_ml_h": ("pump_flow_ml_h", float), "syringe_id_mm": ("syringe_id_mm", float),
               "pump_lead_mm": ("pump_lead_mm", float), "pump_microsteps": ("pump_microsteps", int),
               "pump_ml_per_pass": ("pump_ml_per_pass", float),
               "work_home_x_mm": ("work_home_x_mm", float), "work_home_y_mm": ("work_home_y_mm", float)}
    for key, (col, cast) in numeric.items():
        try:
            profile[key] = cast(finite_float(row[col]))
        except (KeyError, ValueError, TypeError):
            pass
    if profile.get("pump_ml_per_pass") == 0:
        del profile["pump_ml_per_pass"]  # a mL/h run stores 0 here; not a real volume
    for key in ("continuous_servo", "air_cut", "pump_enabled", "pump_reverse"):
        if row.get(key, "") != "":
            profile[key] = _bool(row[key])
    return {k: v for k, v in profile.items() if v != ""}


def save_profile(name, profile):
    name = name.strip()
    if not name:
        mb.showwarning("Warning!!", "Please enter a profile name")
        return
    profiles = read_profiles()
    if name in profiles and not mb.askyesno("Overwrite profile?", f"A profile named '{name}' already exists. Overwrite it?"):
        return
    profile = dict(profile)
    profile.setdefault("comment", profiles.get(name, {}).get("comment", ""))  # overwriting keeps its comments
    profile["saved_at"] = datetime.now().isoformat(timespec="seconds")
    profiles[name] = profile
    if _write_profiles(profiles):
        logger.info(f"[Profiles] Saved profile '{name}'.")
        refresh_profile_menu(select=name)


def _set_entry(entry, value):
    entry.delete(0, "end")
    if str(value) != "":  # leave it empty so its placeholder shows again
        entry.insert(0, str(value))


def _apply_profile_work_home(name, profile):
    try:
        x, y = float(profile["work_home_x_mm"]), float(profile["work_home_y_mm"])
    except (KeyError, TypeError, ValueError):
        return
    if abs(x - WORK_HOME_X) < 0.05 and abs(y - WORK_HOME_Y) < 0.05:
        return
    if mb.askyesno("Work home",
                   f"Profile '{name}' was saved with work home X {x:.1f}, Y {y:.1f} mm.\n"
                   f"The current work home is X {WORK_HOME_X:.1f}, Y {WORK_HOME_Y:.1f} mm.\n\n"
                   "Use the profile's work home?"):
        set_work_home(x, y, why=f" from profile '{name}'")
    else:
        logger.info(f"[Profiles] Kept the current work home (profile '{name}' has X {x:.1f}, Y {y:.1f}).")


def load_profile(name):
    global SPRAYER_WIDTH, NUM_PASSES, FEEDRATE, PASS_DELAY_S, PLUME_WIDTH_MM
    global PUMP_SYRINGE, PUMP_FLOW_ML_H, PUMP_SYRINGE_ID_MM, PUMP_LEAD_MM, PUMP_MICROSTEPS, PUMP_ML_PER_PASS
    profile = read_profiles().get(name)
    if profile is None:
        logger.warning(f"[Profiles] No profile named '{name}'.")
        return

    # Validate every numeric value up front (same rules as the Set buttons),
    # so a bad profile is rejected whole instead of being half-applied.
    rules = {"sprayer_width_mm": (float, lambda v: v > 0),
             "num_passes": (int, lambda v: v > 0), "feedrate": (int, lambda v: v > 0),
             "pass_delay_s": (float, lambda v: v >= 0), "plume_width_mm": (float, lambda v: v >= 0),
             "pump_flow_ml_h": (float, lambda v: v > 0), "syringe_id_mm": (float, lambda v: v > 0),
             "pump_lead_mm": (float, lambda v: v > 0), "pump_microsteps": (int, lambda v: v in PUMP_MICROSTEP_CHOICES),
             "pump_ml_per_pass": (float, lambda v: v > 0)}
    values = {}
    for key, (cast, ok) in rules.items():
        if key not in profile:
            continue
        try:
            values[key] = cast(profile[key])
        except (ValueError, TypeError):
            values[key] = None
        if values[key] is None or not ok(values[key]):
            logger.error(f"[Profiles] Profile '{name}' has an invalid {key}: {profile[key]!r}; not loaded.")
            mb.showwarning("Warning!!", f"Profile '{name}' has an invalid {key} ({profile[key]!r}), so it was not loaded.")
            return

    if "width" in profile: _set_entry(width_tb, profile["width"])
    if "length" in profile: _set_entry(length_tb, profile["length"])
    if profile.get("units") in (MILLIMETERS, CENTIMETERS, INCHES): unit_var.set(profile["units"])
    if "servo_angle" in profile: _set_entry(servoDegreetb, profile["servo_angle"])
    if "air_pressure_psi" in profile: _set_entry(airpsitb, profile["air_pressure_psi"])
    if "needle_size_mm" in profile: _set_entry(needletb, profile["needle_size_mm"])
    if "bed_temp_c" in profile: _set_entry(bedtemptb, profile["bed_temp_c"])
    if "z_height_mm" in profile: _set_entry(zheighttb, profile["z_height_mm"])
    if "sprayer_width_mm" in values:
        SPRAYER_WIDTH = values["sprayer_width_mm"]; _set_entry(sprayerWidthtb, SPRAYER_WIDTH)
    if "num_passes" in values:
        NUM_PASSES = values["num_passes"]; _set_entry(numPassestb, NUM_PASSES)
    if "feedrate" in values:
        FEEDRATE = values["feedrate"]; _set_entry(feedratetb, FEEDRATE)
    if "pass_delay_s" in values:
        PASS_DELAY_S = values["pass_delay_s"]; _set_entry(passdelaytb, PASS_DELAY_S)
    if "plume_width_mm" in values:
        PLUME_WIDTH_MM = values["plume_width_mm"]; _set_entry(plumetb, PLUME_WIDTH_MM)
    if "pump_flow_ml_h" in values:
        PUMP_FLOW_ML_H = values["pump_flow_ml_h"]
    if "pump_ml_per_pass" in values and values["pump_ml_per_pass"] > 0:
        PUMP_ML_PER_PASS = values["pump_ml_per_pass"]
    _apply_profile_work_home(name, profile)
    # a run row stores the flow it actually used, and mL/pass only in that mode
    set_pump_mode(profile.get("pump_mode") if profile.get("pump_mode") in (PUMP_MODE_RATE, PUMP_MODE_PASS)
                  else PUMP_MODE)
    if "syringe_id_mm" in values:
        PUMP_SYRINGE_ID_MM = values["syringe_id_mm"]
    # The syringe by name; an older profile that only stored the diameter is
    # matched against the table (or becomes Custom with that diameter).
    syringe = profile.get("syringe")
    if syringe != SYRINGE_CUSTOM and not syringe_spec(syringe) and "syringe_id_mm" in values:
        syringe = syringe_name_for_id(PUMP_SYRINGE_ID_MM)
    if syringe == SYRINGE_CUSTOM or syringe_spec(syringe):
        PUMP_SYRINGE = syringe
        if syringe_spec(syringe):
            PUMP_SYRINGE_ID_MM = syringe_spec(syringe)[1]
        syringe_menu.set(syringe)
        _set_syringe_entry(syringe)   # fills + locks the field for a listed syringe, unlocks it for Custom
        if syringe == SYRINGE_CUSTOM:
            _set_entry(syringeidtb, PUMP_SYRINGE_ID_MM)
    if "pump_lead_mm" in values:
        PUMP_LEAD_MM = values["pump_lead_mm"]; _set_entry(pumpleadtb, PUMP_LEAD_MM)
    if "pump_microsteps" in values:
        PUMP_MICROSTEPS = values["pump_microsteps"]; _set_entry(pumpmicrotb, PUMP_MICROSTEPS)
    if "air_cut" in profile: AIR_CUT_VAR.set(bool(profile["air_cut"]))
    if "pump_reverse" in profile:
        PUMP_REVERSE_VAR.set(bool(profile["pump_reverse"]))
        _save_pump_reverse(PUMP_REVERSE_VAR.get())
    _refresh_speed_note()
    _refresh_pump_note()
    _update_job_lock(machine_state.state)  # the Z jog arrows follow the pump switch
    # Option menus last: .set() doesn't fire their commands, so the preview is
    # regenerated explicitly below against everything set above.
    if profile.get("path_type") in path_lb.cget("values"): path_lb.set(profile["path_type"])
    if profile.get("shape") in lb.cget("values"): lb.set(profile["shape"])

    logger.info(f"[Profiles] Loaded profile '{name}'.")
    if lb.get() != "--":
        shape_clicked(None)  # redraws the preview (and the path, if one is selected)


def delete_profile(name):
    profiles = read_profiles()
    if name not in profiles:
        return
    if not mb.askyesno("Delete profile?", f"Delete profile '{name}'?"):
        return
    del profiles[name]
    if _write_profiles(profiles):
        logger.info(f"[Profiles] Deleted profile '{name}'.")
        refresh_profile_menu()


def _profile_specs_text(p):
    """Readable summary of everything a profile holds."""
    def v(key, unit="", default="-"):
        val = p.get(key, "")
        return default if val in ("", None) else f"{val:g}{unit}" if isinstance(val, (int, float)) and not isinstance(val, bool) else f"{val}{unit}"
    pump = (f"{v('pump_ml_per_pass')} mL per pass" if p.get("pump_mode") == PUMP_MODE_PASS
            else f"{v('pump_flow_ml_h')} mL/h while spraying")
    wh = (f"X {float(p['work_home_x_mm']):.1f}, Y {float(p['work_home_y_mm']):.1f} mm"
          if "work_home_x_mm" in p and "work_home_y_mm" in p else "-")
    lines = [
        f"Shape: {v('shape')}    Path: {v('path_type')}",
        f"Size: {v('width')} x {v('length')} {p.get('units', '')}",
        f"Passes: {v('num_passes')}    Pass delay: {v('pass_delay_s', ' s')}",
        f"Line spacing: {v('sprayer_width_mm', ' mm')}    Plume: {v('plume_width_mm', ' mm')}",
        f"Spray speed: {v('feedrate', ' mm/min')}",
        f"Servo angle: {v('servo_angle')}    Auto air: {'on' if p.get('air_cut') else 'off'}",
        f"Pump: {pump}",
        f"Syringe: {v('syringe')} ({v('syringe_id_mm', ' mm')} ID)",
        f"Air: {v('air_pressure_psi', ' psi')}    Needle: {v('needle_size_mm', ' mm')}",
        f"Bed: {v('bed_temp_c', ' C')}    Z height: {v('z_height_mm', ' mm')}",
        f"Work home: {wh}",
        f"Saved: {v('saved_at')}",
    ]
    return "\n".join(lines)


def _set_textbox(box, text, editable=True):
    box.configure(state="normal")
    box.delete("1.0", "end")
    box.insert("1.0", text)
    if not editable:
        box.configure(state="disabled")


def show_profile(name=None):
    """Fills the comments box and the specifications for the selected profile."""
    name = profile_menu.get() if name is None else name
    profile = read_profiles().get(name)
    if profile is None:
        _set_textbox(profile_comment_box, "")
        _set_textbox(profile_specs_box, "No profile selected.", editable=False)
        return
    _set_textbox(profile_comment_box, profile.get("comment", ""))
    _set_textbox(profile_specs_box, _profile_specs_text(profile), editable=False)


def save_profile_comment():
    name = profile_menu.get()
    profiles = read_profiles()
    if name not in profiles:
        mb.showwarning("Warning!!", "Pick a saved profile first.")
        return
    profiles[name]["comment"] = profile_comment_box.get("1.0", "end").strip()
    if _write_profiles(profiles):
        logger.info(f"[Profiles] Saved the comment for '{name}'.")


def refresh_profile_menu(select=None):
    names = sorted(read_profiles().keys())
    profile_menu.configure(values=names or ["--"])
    if select in names:
        profile_menu.set(select)
    elif profile_menu.get() not in names:
        profile_menu.set(names[0] if names else "--")
    try:
        show_profile()
    except NameError:
        pass  # boxes not built yet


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
# Window / taskbar icon (icon/deposition_controller_64.png). Cosmetic only:
# a missing or unreadable file just leaves the default icon.
try:
    _app_icon = tk.PhotoImage(file=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                "icon", "deposition_controller_64.png"))
    root.iconphoto(True, _app_icon)
except Exception as _e:
    logger.debug(f"Window icon not set: {_e}")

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
# The log row is the one that stretches: it takes any spare height, and when
# a banner appears or the window is shorter than the content it is the log
# that shrinks -- not the Generate! row, which used to collapse to nothing.
control_tab.grid_rowconfigure(2, weight=1)

## TabView (Dimensions / Additional inputs -- nested inside the Control tab)
# Fixed size: the tabview would otherwise take the height of whichever page is
# open, so every tab switch re-laid-out the whole window (and customtkinter
# leaves stale fragments of moved widgets behind). The size must hold the
# tallest page (Dimensions) and must keep the whole window shorter than the
# screen -- see the Additional page below.
tabview = ctk.CTkTabview(master=control_tab, width=420, height=540)
tabview.grid_propagate(False)
tabview.grid(row=0, column=0, padx=0, pady=0, sticky="nw")

dim_tab = tabview.add("Dimensions")  # add tab at the end
extra_tab = tabview.add("Additional")  # add tab at the end
pump_tab = tabview.add("Pump")  # syringe pump on the Z driver (contents built below, after Additional)
# Created here (before the Dimensions page's speed/pump note reads them)
PUMP_ENABLED_VAR = ctk.BooleanVar(value=True)  # the pump is always on Z (no switch any more)
PUMP_REVERSE_VAR = ctk.BooleanVar(value=_load_pump_reverse())  # remembered: see _load_pump_reverse()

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
input_frame.grid(row=1, column=0, columnspan=2, padx=10, pady=(0, 12), sticky="ew")

width_label = ctk.CTkLabel(input_frame, text="Width:", font=ctk.CTkFont(size=12, weight="normal"))
width_label.grid(row=1, column=0, pady=2, sticky="w")
width_tb = ctk.CTkEntry(input_frame, height=5, width=100, placeholder_text="5")
width_tb.grid(row=1, column=1, padx=(100, 0), pady=5, sticky="e")

length_label = ctk.CTkLabel(input_frame, text="Length:", font=ctk.CTkFont(size=12, weight="normal"))
length_label.grid(row=2, column=0, pady=2, sticky="w")
length_tb = ctk.CTkEntry(input_frame, height=5, width=100, placeholder_text="5")
length_tb.grid(row=2, column=1, padx=(100, 0), pady=5, sticky="e")

# Wide enough for "Diameter:", so the inputs don't shift when the shape changes.
input_frame.grid_columnconfigure(0, minsize=ctk.CTkFont(size=12).measure("Diameter:") + 10)

unit_var = ctk.StringVar(value="mm")
metric_option = ctk.CTkSegmentedButton(
    input_frame, 
    values=["mm", "cm", "in"],
    variable=unit_var,
    dynamic_resizing=False,
    width=150,
    height=27
)
metric_option.grid(row=0, column=1, columnspan=2, pady=(5, 5), sticky="w")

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
shape_frame.grid(row=4, column=0, columnspan=2, padx=10, pady=3, sticky="ew")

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
path_frame.grid(row=6, column=0, columnspan=2, padx=10, pady=3, sticky="ew")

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
move_servo_button = ctk.CTkButton(servo_frame, text="Move servo", command=move_servo)
move_servo_button.grid(row=0, column=1)
air_button = ctk.CTkButton(servo_frame, text="Open Air", width=90, command=toggle_air)
air_button.grid(row=0, column=2, padx=(10, 0))

# Airbrush settings that the GUI can't control but that belong in the record
# of every run: regulator pressure and the needle/nozzle size. Recorded with
# the run (Log tab, CSV) and saved in profiles; blank is allowed.
airbrush_frame = ctk.CTkFrame(servo_frame, fg_color="transparent")
airbrush_frame.grid(row=1, column=0, columnspan=2, pady=(8, 0), sticky="w")
ctk.CTkLabel(airbrush_frame, font=ctk.CTkFont(size=12), text="Air (psi):").grid(row=0, column=0, padx=(0, 4))
airpsitb = ctk.CTkEntry(airbrush_frame, width=55, placeholder_text="20")
airpsitb.grid(row=0, column=1, padx=(0, 12))
ctk.CTkLabel(airbrush_frame, font=ctk.CTkFont(size=12), text="Needle (mm):").grid(row=0, column=2, padx=(0, 4))
needletb = ctk.CTkEntry(airbrush_frame, width=55, placeholder_text="0.3")
needletb.grid(row=0, column=3)
ctk.CTkLabel(airbrush_frame, font=ctk.CTkFont(size=12), text="Bed (\u00b0C):").grid(row=1, column=0, padx=(0, 4), pady=(6, 0))
bedtemptb = ctk.CTkEntry(airbrush_frame, width=55, placeholder_text="25")
bedtemptb.grid(row=1, column=1, padx=(0, 12), pady=(6, 0))
ctk.CTkLabel(airbrush_frame, font=ctk.CTkFont(size=12), text="Z height (mm):").grid(row=1, column=2, padx=(0, 4), pady=(6, 0))
zheighttb = ctk.CTkEntry(airbrush_frame, width=55, placeholder_text="10")
zheighttb.grid(row=1, column=3, pady=(6, 0))
ctk.CTkLabel(airbrush_frame, font=ctk.CTkFont(size=11), text="(recorded with each run; nothing here moves the machine)").grid(
    row=2, column=0, columnspan=4, pady=(2, 0), sticky="w")

# Spray speed, shown on the main page (set in Additional) with the recommended value
speed_note_var = ctk.StringVar(value="")
speed_note = ctk.CTkLabel(dim_tab, textvariable=speed_note_var, font=ctk.CTkFont(size=11),
                          text_color=("black", "white"), anchor="w", justify="left")
speed_note.grid(row=5, column=0, columnspan=2, padx=(8, 5), pady=(0, 6), sticky="w")
_refresh_speed_note()

###### SERVO DEGREE SELECTION #######


###### ADDITIONAL SETTINGS (one row per setting: label | entry | Set) ######
# One row per setting, so this page is no taller than the Dimensions page. The
# nested tabview takes the height of whichever page is open, and a page taller
# than the screen allows gets the whole window capped by the window manager:
# Tk then squeezes the layout, which hid Generate!, the state label and the
# G-code console and drew the jog panel and the Unclog row as fragments.
def _extra_row(row, label, value, command, button_text):
    ctk.CTkLabel(extra_tab, font=("Lexend", 13), text=label).grid(row=row, column=0, padx=(10, 10), pady=(6, 0), sticky="w")
    entry = ctk.CTkEntry(extra_tab, width=80, height=7)
    entry.insert(0, str(value))   # prefill with default
    entry.grid(row=row, column=1, padx=(5, 10), pady=(6, 0), sticky="w")
    ctk.CTkButton(extra_tab, width=50, text=button_text, command=command).grid(
        row=row, column=2, padx=(0, 10), pady=(6, 0), sticky="w")
    return entry

numPassestb = _extra_row(0, "Num. of Passes:", NUM_PASSES, setNumPasses, "Set")
sprayerWidthtb = _extra_row(1, "Sprayer Width (mm):", SPRAYER_WIDTH, setSprayerWidth, "Set")
feedratetb = _extra_row(3, "Feedrate (mm/min):", FEEDRATE, setFeedrate, "Set")
passdelaytb = _extra_row(4, "Pass Delay (s):", PASS_DELAY_S, setPassDelay, "Set")
plumetb = _extra_row(5, "Plume Width (mm):", PLUME_WIDTH_MM, setPlumeWidth, "Set")

plume_note = ctk.CTkLabel(extra_tab, font=ctk.CTkFont(size=11), justify="left", anchor="w",
                          text="Paths are kept half the plume width inside the substrate edge,\n"
                               "so the plume reaches the edge without spraying past it.")
plume_note.grid(row=6, column=0, columnspan=3, padx=(10, 0), pady=(2, 0), sticky="w")

# The servo is always held at the spray angle for the whole job (no drop to 0
# and back between lines, so the head runs through the path without stopping);
# it only goes to 0 for the park between passes and at the end. The old
# "Hold Servo Continuously" switch is gone -- this is now fixed on.
CONTINUOUS_SERVO_VAR = ctk.BooleanVar(value=True)

air_cut_label = ctk.CTkLabel(extra_tab, font=("Lexend", 13), text="Auto Air (on at start, off at end):")
air_cut_label.grid(row=7, column=0, columnspan=2, padx=(10, 10), pady=(8, 0), sticky="w")
AIR_CUT_VAR = ctk.BooleanVar(value=True)  # default: the job opens the air at its first line and closes it at the end
air_cut_switch = ctk.CTkSwitch(extra_tab, text="", variable=AIR_CUT_VAR)
air_cut_switch.grid(row=7, column=2, padx=(0, 10), pady=(8, 0), sticky="w")

# Pump hardware details (set once for the machine) -- moved here from the Pump tab.
pumpleadtb = _extra_row(8, "Pump Lead (mm/rev):", PUMP_LEAD_MM, lambda: setPumpSettings(), "Set")
pumpmicrotb = _extra_row(9, "Pump Microsteps:", PUMP_MICROSTEPS, lambda: setPumpSettings(), "Set")


def _on_pump_reverse():
    _save_pump_reverse(PUMP_REVERSE_VAR.get())
    _refresh_pump_note()
    logger.info("Pump direction " + ("reversed" if PUMP_REVERSE_VAR.get() else "normal")
                + " (saved). Push, Withdraw and jobs now run the other way.")


ctk.CTkLabel(extra_tab, font=("Lexend", 13), text="Reverse Pump Direction:").grid(
    row=10, column=0, columnspan=2, padx=(10, 10), pady=(8, 0), sticky="w")
pump_reverse_switch = ctk.CTkSwitch(extra_tab, text="", variable=PUMP_REVERSE_VAR, command=_on_pump_reverse)
pump_reverse_switch.grid(row=10, column=2, padx=(0, 10), pady=(8, 0), sticky="w")

ctk.CTkLabel(extra_tab, font=("Lexend", 13), text="Home Switches (no motion):").grid(
    row=11, column=0, columnspan=2, padx=(10, 10), pady=(8, 0), sticky="w")
check_switches_button = ctk.CTkButton(extra_tab, width=50, text="Check", command=check_home_switches)
check_switches_button.grid(row=11, column=2, padx=(0, 10), pady=(8, 0), sticky="w")
###### ADDITIONAL SETTINGS ######

###### SYRINGE PUMP (Pump tab) #######
ctk.CTkLabel(pump_tab, font=("Lexend", 13), text="Syringe pump (always on the Z driver)").grid(
    row=0, column=0, columnspan=3, padx=(10, 10), pady=(0, 0), sticky="w")

def _pump_entry(row, label, value, width=80):
    ctk.CTkLabel(pump_tab, font=("Lexend", 13), text=label).grid(row=row, column=0, padx=(10, 10), pady=(4, 0), sticky="w")
    entry = ctk.CTkEntry(pump_tab, width=width, height=7)
    entry.insert(0, str(value))   # prefill with default
    entry.grid(row=row, column=1, padx=(5, 10), pady=(4, 0), sticky="w")
    return entry

pumpflowtb = _pump_entry(1, "", PUMP_ML_PER_PASS if PUMP_MODE == PUMP_MODE_PASS else PUMP_FLOW_ML_H)
pump_mode_frame = ctk.CTkFrame(pump_tab, fg_color="transparent")
pump_mode_frame.grid(row=1, column=0, padx=(10, 10), pady=(4, 0), sticky="w")
ctk.CTkLabel(pump_mode_frame, font=("Lexend", 13), text="Flow:").grid(row=0, column=0, padx=(0, 8))
pump_mode_var = ctk.StringVar(value=PUMP_MODE)
ctk.CTkSegmentedButton(pump_mode_frame, values=[PUMP_MODE_RATE, PUMP_MODE_PASS], variable=pump_mode_var,
                       command=set_pump_mode, height=24).grid(row=0, column=1)

# The syringe: pick a standard one and its plunger diameter comes from the
# SYRINGES table (field locked); "Custom" unlocks the field for anything else.
ctk.CTkLabel(pump_tab, font=("Lexend", 13), text="Syringe:").grid(row=2, column=0, padx=(10, 10), pady=(4, 0), sticky="w")
syringe_menu = ctk.CTkOptionMenu(pump_tab, values=[n for n, _, _ in SYRINGES] + [SYRINGE_CUSTOM], width=180, height=24,
                                 command=lambda name: _on_syringe_pick(name))
syringe_menu.set(PUMP_SYRINGE)
syringe_menu.grid(row=2, column=1, columnspan=2, padx=(5, 10), pady=(4, 0), sticky="w")
syringeidtb = _pump_entry(3, "Inner Diameter (mm):", PUMP_SYRINGE_ID_MM)

def _set_syringe_entry(name):
    """Fills the diameter field from the table and locks it; unlocks it for Custom."""
    syringeidtb.configure(state="normal")
    spec = syringe_spec(name)
    if spec:
        _set_entry(syringeidtb, spec[1])
        syringeidtb.configure(state="disabled")

def _on_syringe_pick(name):
    _set_syringe_entry(name)
    setPumpSettings()   # takes effect at once, like the Reverse switch

_set_syringe_entry(PUMP_SYRINGE)



ctk.CTkButton(pump_tab, width=45, text="Apply Pump Settings", command=setPumpSettings).grid(
    row=7, column=0, padx=(10, 0), pady=(8, 0), sticky="w")

# Manual pump, all in mL: amount, speed, Withdraw / Push, and Stop.
ctk.CTkLabel(pump_tab, font=("Lexend", 13), text="Manual Pump:").grid(
    row=8, column=0, columnspan=3, padx=(10, 10), pady=(8, 0), sticky="w")
pump_manual_frame = ctk.CTkFrame(pump_tab, fg_color="transparent")
pump_manual_frame.grid(row=9, column=0, columnspan=3, padx=(10, 0), pady=(4, 0), sticky="w")
pump_manual_ml_var = ctk.StringVar(value=PUMP_MANUAL_ML[1])
pump_manual_rate_var = ctk.StringVar(value=PUMP_MANUAL_ML_MIN[1])
ctk.CTkLabel(pump_manual_frame, font=ctk.CTkFont(size=12), text="mL:").grid(row=0, column=0, padx=(0, 4))
ctk.CTkSegmentedButton(pump_manual_frame, values=list(PUMP_MANUAL_ML), variable=pump_manual_ml_var,
                       command=_refresh_pump_jog_note, height=24).grid(row=0, column=1, padx=(0, 10))
ctk.CTkLabel(pump_manual_frame, font=ctk.CTkFont(size=12), text="mL/min:").grid(row=0, column=2, padx=(0, 4))
ctk.CTkSegmentedButton(pump_manual_frame, values=list(PUMP_MANUAL_ML_MIN), variable=pump_manual_rate_var,
                       command=_refresh_pump_jog_note, height=24).grid(row=0, column=3)
pump_jog_buttons = ctk.CTkFrame(pump_tab, fg_color="transparent")
pump_jog_buttons.grid(row=10, column=0, columnspan=3, padx=(10, 0), pady=(4, 0), sticky="w")
pump_withdraw_button = ctk.CTkButton(pump_jog_buttons, width=95, text="\u25c0 Withdraw", command=lambda: pump_jog(False))
pump_withdraw_button.grid(row=0, column=0, padx=(0, 8))
pump_push_button = ctk.CTkButton(pump_jog_buttons, width=95, text="Push \u25b6", command=lambda: pump_jog(True))
pump_push_button.grid(row=0, column=1, padx=(0, 8))
pump_stop_button = ctk.CTkButton(pump_jog_buttons, width=70, text="Stop", fg_color="#B00020", hover_color="#8a0019",
                                 command=pump_stop)
pump_stop_button.grid(row=0, column=2)
pump_jog_note_var = ctk.StringVar(value="")
ctk.CTkLabel(pump_tab, textvariable=pump_jog_note_var, font=ctk.CTkFont(size=11), justify="left", anchor="w").grid(
    row=11, column=0, columnspan=3, padx=(10, 0), pady=(2, 0), sticky="w")

pump_note_var = ctk.StringVar(value="")
pump_note = ctk.CTkLabel(pump_tab, textvariable=pump_note_var, font=ctk.CTkFont(size=11),
                         justify="left", anchor="w")
pump_note.grid(row=12, column=0, columnspan=3, padx=(10, 0), pady=(4, 0), sticky="w")
pump_help = ctk.CTkLabel(pump_tab, font=ctk.CTkFont(size=11), justify="left", anchor="w",
                         text="If Push pulls back, flip Reverse (it's remembered). Z arrows = Push / Withdraw.")
pump_help.grid(row=13, column=0, columnspan=3, padx=(10, 0), pady=(4, 0), sticky="w")
_refresh_pump_note()
###### SYRINGE PUMP #######

###### PROFILES #######
profiles_tab = tabview.add("Profiles")  # add tab at the end

ctk.CTkLabel(profiles_tab, font=("Lexend", 13), text="Save current settings as:").grid(
    row=0, column=0, columnspan=2, padx=(5, 0), pady=(5, 0), sticky="w")
profile_name_tb = ctk.CTkEntry(profiles_tab, width=180, placeholder_text="Profile name")
profile_name_tb.grid(row=1, column=0, padx=(5, 10), pady=(5, 0), sticky="w")
ctk.CTkButton(profiles_tab, width=60, text="Save",
              command=lambda: save_profile(profile_name_tb.get(), _current_profile())).grid(
    row=1, column=1, pady=(5, 0), sticky="w")

ctk.CTkLabel(profiles_tab, font=("Lexend", 13), text="Saved profiles:").grid(
    row=2, column=0, columnspan=2, padx=(5, 0), pady=(12, 0), sticky="w")
profile_menu = ctk.CTkOptionMenu(profiles_tab, values=["--"], width=180, height=20, command=show_profile)
profile_menu.grid(row=3, column=0, padx=(5, 10), pady=(5, 0), sticky="w")

profile_buttons = ctk.CTkFrame(profiles_tab, fg_color="transparent")
profile_buttons.grid(row=3, column=1, padx=(0, 0), pady=(5, 0), sticky="w")
ctk.CTkButton(profile_buttons, width=55, text="Load",
              command=lambda: load_profile(profile_menu.get())).grid(row=0, column=0, padx=(0, 6))
ctk.CTkButton(profile_buttons, width=55, text="Delete", fg_color="#8b1e1e", hover_color="#a52a2a",
              command=lambda: delete_profile(profile_menu.get())).grid(row=0, column=1)

# Comments for the selected profile (saved in profiles.json with it)
profile_comment_head = ctk.CTkFrame(profiles_tab, fg_color="transparent")
profile_comment_head.grid(row=4, column=0, columnspan=2, padx=(5, 0), pady=(10, 0), sticky="ew")
ctk.CTkLabel(profile_comment_head, font=("Lexend", 13), text="Comments:").grid(row=0, column=0, sticky="w")
ctk.CTkButton(profile_comment_head, width=110, height=22, text="Save Comment", command=save_profile_comment).grid(
    row=0, column=1, padx=(150, 0), sticky="e")
profile_comment_box = ctk.CTkTextbox(profiles_tab, width=395, height=70, wrap="word")
profile_comment_box.grid(row=5, column=0, columnspan=2, padx=(5, 0), pady=(4, 0), sticky="w")

# Everything the selected profile holds (read-only)
ctk.CTkLabel(profiles_tab, font=("Lexend", 13), text="Specifications:").grid(
    row=6, column=0, columnspan=2, padx=(5, 0), pady=(10, 0), sticky="w")
profile_specs_box = ctk.CTkTextbox(profiles_tab, width=395, height=195, wrap="word", font=ctk.CTkFont(size=11))
profile_specs_box.grid(row=7, column=0, columnspan=2, padx=(5, 0), pady=(4, 0), sticky="w")

refresh_profile_menu()
###### PROFILES #######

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

# Unclog cycle: button plus its three settings on the row under the controls
unclog_frame = ctk.CTkFrame(control_frame, fg_color="transparent")
unclog_frame.grid(row=1, column=0, columnspan=8, sticky="w", padx=5, pady=(0, 5))
unclog_button = ctk.CTkButton(unclog_frame, text="Unclog", command=start_unclog,
                              fg_color="#2e6b8a", hover_color="#1f4d63")
unclog_button.grid(row=0, column=0, padx=(0, 12))
ctk.CTkLabel(unclog_frame, font=ctk.CTkFont(size=12), text="Angle:").grid(row=0, column=1, padx=(0, 4))
unclog_angle_tb = ctk.CTkEntry(unclog_frame, width=55, placeholder_text="spray")
unclog_angle_tb.grid(row=0, column=2, padx=(0, 10))
ctk.CTkLabel(unclog_frame, font=ctk.CTkFont(size=12), text="Sweep ±°:").grid(row=0, column=3, padx=(0, 4))
unclog_wiggle_tb = ctk.CTkEntry(unclog_frame, width=55)
unclog_wiggle_tb.insert(0, str(UNCLOG_WIGGLE_DEG))
unclog_wiggle_tb.grid(row=0, column=4, padx=(0, 10))
ctk.CTkLabel(unclog_frame, font=ctk.CTkFont(size=12), text="Time (s):").grid(row=0, column=5, padx=(0, 4))
unclog_time_tb = ctk.CTkEntry(unclog_frame, width=55)
unclog_time_tb.insert(0, str(UNCLOG_DURATION_S))
unclog_time_tb.grid(row=0, column=6, padx=(0, 10))
ctk.CTkLabel(unclog_frame, font=ctk.CTkFont(size=11),
             text="homes, air on, pump off, trigger sweeps slowly while you add solvent").grid(row=0, column=7)

# Clog reminder banner (hidden until due)
clog_banner_frame = ctk.CTkFrame(control_tab, fg_color="#B8860B", corner_radius=0)
clog_banner_frame.grid(row=6, column=0, columnspan=3, sticky="ew", padx=10, pady=(0, 6))  # own row (2 = log box, which used to cover it; 4 = e-stop banner; 5 = G-code console)
clog_banner_frame.grid_columnconfigure(0, weight=1)
clog_banner = ctk.CTkLabel(clog_banner_frame, text="", text_color="black", font=ctk.CTkFont(size=14, weight="bold"), anchor="w")
clog_banner.grid(row=0, column=0, sticky="w", padx=10, pady=4)
ctk.CTkButton(clog_banner_frame, text="Dismiss", width=70, fg_color="#8B6508", hover_color="#6b4d06",
              command=_hide_clog_reminder).grid(row=0, column=1, padx=10, pady=4)
clog_banner_frame.grid_remove()
_load_clog_state()
if _clog_reminders_shown > 0:
    _show_clog_reminder()  # still overdue from a previous session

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
    unclog_button.configure(state="normal" if state == MachineState.IDLE else "disabled")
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
    if _unclog_active:
        return  # the unclog file has no path; its byte offsets mean nothing to the preview
    if progress and machine_state.state in (MachineState.PRINTING, MachineState.PAUSED):
        path_viewer.mark_progress(progress.get("filepos"))
        target = path_viewer.get_head_target()
        if target is not None:
            CURRENT_X, CURRENT_Y = target

machine_state.subscribe(_on_machine_state_changed)
machine_state.subscribe_flags(_on_flags_observed)
machine_state.subscribe_progress(_on_progress_observed)
machine_state.subscribe_progress(_on_progress_update_head_marker)
machine_state.subscribe_progress(_adopt_octoprint_job)   # jobs started from OctoPrint's page get logged too
machine_state.subscribe_progress(_on_progress_pass_log)  # saves the run file after every finished pass
machine_state.subscribe_estop_corroboration(_on_estop_corroborated)
_update_control_buttons(machine_state.state)
root.after(1000, _clog_timer_tick)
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
log_frame.grid(row=2, column=0, columnspan=3, sticky="nsew", padx=10, pady=5)

tk.Label(log_frame, text="Log:", font=("Lexend", 12), bg="black", fg="white").pack(anchor="w")

log_scrollbar = tk.Scrollbar(log_frame)
log_scrollbar.pack(side="right", fill="y")

log_box = tk.Text(log_frame, height=6, state="disabled", yscrollcommand=log_scrollbar.set,
                   bg="black", fg="white", insertbackground="white")
log_box.pack(fill="both", expand=True)  # grows with the window; 6 lines is the minimum
log_scrollbar.config(command=log_box.yview)

gui_handler.attach_widget(log_box)  # handler has been queuing since startup; this flushes the backlog into the box

def _drain_log_queue():
    # try/finally: if one drain ever raises, the loop must still reschedule,
    # or the log box silently stops updating for the rest of the session.
    try:
        gui_handler.drain()
    except Exception as e:
        print(f"Log box update failed: {e}")
    finally:
        root.after(100, _drain_log_queue)

def _log_tk_callback_exception(exc_type, exc_value, exc_tb):
    # Tk prints exceptions from button/after callbacks to stderr only; send
    # them through the logger so they show in the log box and app log file.
    logger.error("Unhandled error in GUI callback", exc_info=(exc_type, exc_value, exc_tb))

root.report_callback_exception = _log_tk_callback_exception

_drain_log_queue()
###### LOG / FEEDBACK BOX #######

# ##### White Canvas above selectors
canvas = tk.Canvas(control_tab, width=CANVAS_W, height=CANVAS_H, bg="white")
canvas.grid(row = 0, column=1) # Put the Canvas in row 0, col 0
# #####

path_viewer = PathViewer(canvas)
AIR_CUT_VAR.trace_add("write", lambda *_: path_viewer.refresh_switch_markers())  # switch or profile load
path_viewer.viewport.fit((0.0, 0.0, BED_SIZE_MM, BED_SIZE_MM))  # the whole bed until a shape is picked
path_viewer.redraw_full()

# Map controls, on the map itself (they work without a mouse wheel)
_map_controls = ctk.CTkFrame(canvas, fg_color="transparent")
_map_controls.place(relx=1.0, x=-6, y=6, anchor="ne")
for _text, _width, _command in (("+", 30, lambda: path_viewer.zoom_center(1.4)),
                                ("−", 30, lambda: path_viewer.zoom_center(1 / 1.4)),
                                ("Fit", 40, path_viewer.fit_view),
                                ("All", 40, path_viewer.fit_all)):
    ctk.CTkButton(_map_controls, text=_text, width=_width, height=26, command=_command).pack(side="left", padx=2)


def _on_run_finished_position(record):
    """A job that runs to its end finishes with G28, so the head is at machine home."""
    global CURRENT_X, CURRENT_Y
    if record.get("reason") == "completed" and not record.get("unclog"):
        CURRENT_X, CURRENT_Y = 0.0, 0.0
        _sync_map_positions()


subscribe_run_finished(_on_run_finished_position)

def _animate_head_marker():
    # try/finally: if one tick raised, the marker used to freeze for the rest of the session
    try:
        path_viewer.animate_tick()
    except Exception:
        logger.exception("Head marker animation failed")
    finally:
        root.after(HEAD_ANIMATION_INTERVAL_MS, _animate_head_marker)

_animate_head_marker()

##### Jog Panel #######
# Fixed size (grid_propagate off): the height must cover the panel's own
# content, or the row is sized by the canvas/settings page alone and the
# panel's rows get crammed together when a short settings page is open.
jog_panel = ctk.CTkFrame(control_tab, fg_color="transparent", width=270, height=440)
jog_panel.grid_propagate(False)
jog_panel.grid(row=0, column=2, padx=(20, 20), pady=(30, 0), sticky="nswe")

jog_panel.grid_columnconfigure(0, weight=1)
jog_panel.grid_columnconfigure(1, weight=1)
jog_panel.grid_columnconfigure(2, weight=1)

jog_panel.grid_rowconfigure(0, weight=1)  # Top buffer spring
jog_panel.grid_rowconfigure(7, weight=1)  # Bottom buffer spring

# jogpanel_label = ctk.CTkLabel(jog_panel, font=ctk.CTkFont(size=15, weight="bold"), text="Work Home Coordinates:")
# jogpanel_label.grid(row=0, columnspan=3, column=0)

_work_home_buttons = ctk.CTkFrame(jog_panel, fg_color="transparent")
_work_home_buttons.grid(row=0, column=0, columnspan=4, pady=(6, 6))
workhome_move = ctk.CTkButton(_work_home_buttons, text="Current Work Home", width=30, height=30, command=lambda: jog_machine("MOVE"))
workhome_move.pack(side="left", padx=4)
go_work_home_button = ctk.CTkButton(_work_home_buttons, text="Go to Work Home", width=30, height=30, command=lambda: jog_machine("GOTO_WORK_HOME"))
go_work_home_button.pack(side="left", padx=4)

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

# Buttons that move the machine, fire the servo, or rewrite the job are locked
# while a job is running: a jog/home mid-print was injected straight into the
# running job (moving the head off the path and throwing off the position
# readout), "Move servo" would override the spray angle mid-job, and
# Generate! rewrote the path the live progress was being drawn on.
_JOB_LOCKED_BUTTONS = [workhome_move, xbutton_left, xbutton_right, ybutton_top, ybutton_bottom,
                       zbutton_top, zbutton_bottom, workhome_button, move_servo_button, generate_button,
                       pump_push_button, pump_withdraw_button, pump_stop_button, go_work_home_button]

def _update_job_lock(state):
    # ESTOPPED too: the board is halted (or rebooting during Reset & Reconnect),
    # so jog / servo / pump commands would be rejected or land mid-reboot.
    locked = state in JOB_ACTIVE_STATES or state == MachineState.ESTOPPED
    for button in _JOB_LOCKED_BUTTONS:
        button.configure(state="disabled" if locked else "normal")
    # A manual servo hold doesn't survive these: every job file starts by
    # zeroing the servo, E-STOP reset zeroes it, and a reconnect reboots the board.
    if locked or state == MachineState.DISCONNECTED:
        _set_servo_indicator(False)
    # (With the pump switch on, the Z arrows jog the plunger instead -- see jog_machine().)
    # The air button stays usable during a job that leaves the valve alone (air
    # cut off: the manually opened air *is* the job's air, and it must stay
    # closable), but not while the file is switching it (air cut on, unclog)
    # or the board is halted.
    air_locked = state == MachineState.ESTOPPED or (state in JOB_ACTIVE_STATES and _run_uses_air_cut())
    air_button.configure(state="disabled" if air_locked else "normal")

machine_state.subscribe(_update_job_lock)
_update_job_lock(machine_state.state)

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

work_home_str = ctk.StringVar(value="")
panel_note = ctk.CTkLabel(jog_panel, textvariable=work_home_str, font=ctk.CTkFont(size=12, weight="bold"))
_refresh_work_home_label()
panel_note.grid(row=8, columnspan=3, column=0, pady=(5, 0))
_manual_work_home = ctk.CTkFrame(jog_panel, fg_color="transparent")
_manual_work_home.grid(row=9, column=0, columnspan=4, pady=(4, 0))
ctk.CTkLabel(_manual_work_home, text="X", font=ctk.CTkFont(size=12)).pack(side="left", padx=(0, 3))
work_home_x_tb = ctk.CTkEntry(_manual_work_home, width=60, height=26)
work_home_x_tb.pack(side="left")
ctk.CTkLabel(_manual_work_home, text="Y", font=ctk.CTkFont(size=12)).pack(side="left", padx=(8, 3))
work_home_y_tb = ctk.CTkEntry(_manual_work_home, width=60, height=26)
work_home_y_tb.pack(side="left")
set_manual_work_home_button = ctk.CTkButton(_manual_work_home, text="Set Work Home", width=30, height=26, command=set_work_home_manual)
set_manual_work_home_button.pack(side="left", padx=(8, 0))
_JOB_LOCKED_BUTTONS.append(set_manual_work_home_button)
_refresh_work_home_label()
_sync_map_positions()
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

run_tree_columns = ("timestamp_start", "shape", "path_type", "servo_angle", "air_pressure_psi", "needle_size_mm",
                    "bed_temp_c", "z_height_mm", "pump", "passes_completed", "num_passes", "duration_s",
                    "stop_reason", "comments")
run_tree = ttk.Treeview(table_frame, columns=run_tree_columns, show="headings", height=15)
_run_heading_font = tkfont.Font(font=run_tree_style.lookup("Treeview.Heading", "font") or "TkHeadingFont")
for col, heading, width in zip(run_tree_columns,
                                ["Start Time", "Shape", "Path", "Servo", "Air psi", "Needle mm",
                                 "Bed C", "Z mm", "Pump", "Done", "Passes", "Time (s)", "Stop Reason",
                                 "Comments (click to edit)"],
                                [140, 75, 140, 50, 55, 70, 50, 50, 85, 50, 55, 65, 120, 240]):
    run_tree.heading(col, text=heading)
    # never narrower than its heading, so no heading gets cut off
    run_tree.column(col, width=max(width, _run_heading_font.measure(heading) + 16), anchor="w",
                    stretch=(col == "comments"))
run_tree.grid(row=0, column=0, sticky="nsew")

def _run_tree_yview(*args):
    _close_comment_editor(save=True)
    run_tree.yview(*args)


run_tree_scrollbar = ttk.Scrollbar(table_frame, orient="vertical", command=_run_tree_yview)
run_tree.configure(yscrollcommand=run_tree_scrollbar.set)
run_tree_scrollbar.grid(row=0, column=1, sticky="ns")

run_tree.bind("<Double-1>", _on_run_row_double_click)
run_tree.bind("<Button-1>", _on_run_tree_click)
root.protocol("WM_DELETE_WINDOW", _on_app_close)
# scrolling would leave the text box floating over another run's row: save and close it
for _seq in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
    run_tree.bind(_seq, lambda e: _close_comment_editor(save=True), add="+")

mark_interrupted_runs()  # runs left "in_progress" by a crash / power cut
refresh_run_table()
##### Log Tab (run history) #######

###### AI CONTROLLER (optional; all of it lives in ai_controller.py) #######
ai_tab = tabview.add("AI")
try:
    import ai_controller
    ai_controller.install(globals(), ai_tab)
except Exception as _e:  # file or package missing: everything else works as before, the option is greyed out
    ai_controller = None
    logger.warning(f"AI controller not available: {_e}")
    for _w in ai_tab.winfo_children():
        _w.destroy()
    ctk.CTkSwitch(ai_tab, text="AI controller (optional)", state="disabled").grid(row=0, column=0, padx=10, pady=(10, 4), sticky="w")
    ctk.CTkLabel(ai_tab, text=f"Not available: {_e}", wraplength=380, justify="left").grid(row=1, column=0, padx=10, sticky="w")
###### AI CONTROLLER #######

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
