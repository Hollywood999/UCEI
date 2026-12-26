"""Optional AI controller for the sprayer GUI (sprayer_controller.py).

Off by default. When it is switched on in the "AI" tab, a job with several
passes is run as one job per pass. After every pass the camera recording of
that pass is read and a proposal is shown: what was seen, what the next pass
should do and why, with the exact numbers. Nothing is sent to the machine
until a button is pressed. There is no automatic mode.

What it can propose
  * a small shift of the path centre for the next pass (never the saved work
    home), limited per pass and in total,
  * a trigger-angle change or an Unclog cycle, by the lab's own rules:
    wet spot seen = not clogged; no wet spot = first raise the trigger angle,
    then Unclog; too much wet spot = lower the angle.
Every card has an INK row: what the pump has pushed so far in this job (read
from the pass files that were sent) and what the next pass would push (the
host's own pump calculation). It is ink pushed, not ink seen on the plate.

What it needs
  * numpy and OpenCV (requirements-ai.txt). No GPU, no PyTorch.
  * the recorder that writes one folder per job (pictures + frames.csv).
  * ai_tracker.onnx next to this file (finds the round opening in a picture;
    a plain circle finder checks it, and the path is moved only when the two
    agree) and ai_calibration.npz (the
    nozzle-tip reference, made on the machine with
        python3 ai_controller.py calibrate <recording folder>
    ). Without the nozzle-tip reference the reading is "can't tell".

Command line (no GUI, no machine):
    python3 ai_controller.py measure <recording folder>     what one recording shows
    python3 ai_controller.py calibrate <recording folder>   write ai_calibration.npz
    python3 ai_controller.py selfcheck                       packages and files

This file never opens a serial port and never talks to OctoPrint itself:
every machine action goes through the functions of sprayer_controller.py.
"""
import os
import sys
import csv
import json
import math
import re
import time
import queue
import logging
import tempfile
import threading
from datetime import datetime
from dataclasses import asdict

logger = logging.getLogger()

HERE = os.path.dirname(os.path.abspath(__file__))
TRACKER_FILE = os.path.join(HERE, "ai_tracker.onnx")
CALIBRATION_FILE = os.path.join(HERE, "ai_calibration.npz")
CONFIG_FILE = os.path.join(HERE, "ai_config.json")

# numpy is in requirements.txt, OpenCV only in requirements-ai.txt. Either one
# missing leaves the GUI as it was, with the AI switch greyed out.
MISSING = None
try:
    import numpy as np
except Exception as _e:  # pragma: no cover - numpy is a hard requirement of the GUI itself
    np = None
    MISSING = f"numpy could not be loaded ({_e})"
try:
    import cv2
    cv2.setNumThreads(2)
except Exception as _e:
    cv2 = None
    if MISSING is None:
        if isinstance(_e, ModuleNotFoundError):
            MISSING = ("OpenCV is not installed. Install it once with:  "
                       "pip install --no-deps -r requirements-ai.txt")
        else:
            MISSING = (f"OpenCV is installed but could not be loaded ({_e.__class__.__name__}: {_e}). "
                       "See the README, AI controller")

# =========================
# SETTINGS
# =========================
# Every number here can be overridden in ai_config.json (same keys). The file
# is optional and is not tracked by git.
DEFAULTS = {
    # --- where the recorder writes (one folder per job: <day>/<time>_<kind>/) ---
    "recordings_dir": "~/Desktop/SprayVideos",
    "recording_wait_s": 20.0,        # how long to wait for the recorder to finish the folder of the pass
    "recording_slack_s": 8.0,        # a recording may start this long before/after the job was started here

    # --- path-centre correction (from the replay of the recorded evening) ---
    "gain": 0.7,                     # share of the measured off-centre distance that is corrected
    "dead_band_mm": 0.2,             # below this the reading counts as centred
    "act_above_mm": 0.3,             # a shift is only proposed above this
    "max_step_mm": 0.5,              # largest shift in one pass
    "max_total_mm": 1.0,             # largest total shift, measured from the centre the job started with
    "min_step_mm": 0.1,              # a move the limits cut down to less than this is not made
    "max_reading_mm": 4.0,           # a reading further off than this is not believed
    "max_fit_rms_px": 4.0,           # opening positions must follow the G-code path this closely
    "min_pictures": 15,              # pictures of a pass in which the opening must be found
    "use_tracker": True,             # False: only the circle finder looks for the opening
    "circle_finder_may_shift": False,  # the circle finder alone was up to 1 mm off on the test recordings
    "require_cross_check": True,     # move the path only when tracker and circle finder agree on where the opening is
    "cross_check_mm": 0.5,           # ... to within this distance
    "start_timeout_s": 60.0,         # a pass that has not started this long after it was sent is given up

    # --- trigger ("rotary fork") angle and Unclog, the lab's rules ---
    "angle_step_deg": 2,
    "angle_min_deg": 20,
    "angle_max_deg": 39,
    "max_raise_deg": 6,              # total raise without a wet spot before Unclog is proposed
    "no_spot_passes_before_raise": 1,  # passes in a row without a wet spot before the angle is raised

    # --- wet spot (ink arriving), colour independent ---
    "spot_seen_z": 5.0,              # signal-to-noise from which a wet spot counts as seen
    "spot_gone_z": 3.0,              # below this nothing is visible at the landing place
    "too_wide_mm": 5.0,              # wet area wider than this = too much ink. NEVER TESTED ON A REAL CASE
    "too_wide_z": 12.0,              # ... and it must stand this far out of the noise (normal passes: 1.5 to 6)
    "dark_limit": 30,                # landing place darker than this (0-255): cannot be judged
    "bright_limit": 250,             # ... or brighter than this (clipped)

    # --- camera geometry (measured on the recordings of this machine) ---
    "frame_size": [1280, 720],
    "crop": [640, 20, 1120, 440],    # x0, y0, x1, y1: the part of the picture that is used
    # picture pixels per commanded mm: rows = picture x, y; columns = machine X, Y
    "map_px_per_mm": [[4.514947901161769, -0.1531510801929935], [0.24796560703024645, 4.747138781642527]],
    "spot_px": [276.287, 231.728],   # where the spray lands, in crop pixels, with the nozzle tip at its reference place
    "tip_rect": [190, 280, 312, 390],  # y0, y1, x0, x1 of the nozzle tip in the crop
    "tip_match_min": 0.6,
    "max_view_shift_px": 10.0,       # nozzle tip further than this from its reference place: camera or brush moved
    "exposure_patch": [60, 400, 100, 180],  # y0, y1, x0, x1: plain area used to take out exposure changes
    "opening_search": [160, 130, 325, 310],  # x0, y0, x1, y1 in crop pixels where the circle finder looks
    "opening_radius_px": [22, 33],
}


def load_settings(path=None):
    """DEFAULTS overlaid with ai_config.json. A damaged file is ignored (and
    reported), never fatal."""
    cfg = json.loads(json.dumps(DEFAULTS))
    path = path or CONFIG_FILE
    note = None
    try:
        with open(path, "r", encoding="utf-8") as f:
            user = json.load(f)
        if isinstance(user, dict):
            for k, v in user.items():
                if k in cfg and not k.startswith("_"):
                    cfg[k] = v
    except FileNotFoundError:
        pass
    except (OSError, ValueError) as e:
        note = f"ai_config.json could not be read ({e}); built-in settings are used."
    return cfg, note


def save_setting(key, value, path=None):
    """Writes one key into ai_config.json, keeping the others."""
    path = path or CONFIG_FILE
    data = {}
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        if not isinstance(data, dict):
            data = {}
    except (OSError, ValueError):
        data = {}
    data[key] = value
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=1)
    os.replace(tmp, path)


# =========================
# WORDS (plain language for the proposal card)
# =========================
def direction_words(dx, dy):
    """A shift in machine millimetres as words with the machine signs beside
    them. Left/right/up/down are those of the map and the jog arrows of the
    GUI: X- is the left arrow, X+ the right arrow, Y+ the up arrow, Y- the
    down arrow (Viewport.to_px and jog_machine in sprayer_controller.py)."""
    parts = []
    if abs(dx) >= 0.005:
        parts.append(f"{abs(dx):.2f} mm {'right' if dx > 0 else 'left'} (X {dx:+.2f})")
    if abs(dy) >= 0.005:
        parts.append(f"{abs(dy):.2f} mm {'up' if dy > 0 else 'down'} (Y {dy:+.2f})")
    return " and ".join(parts) if parts else "0 mm"


# =========================
# RULES (pure: no files, no machine, no pictures)
# =========================
def plan_shift(e, total, cfg, fits=None):
    """The path-centre shift for the next pass.

    e      -- (ex, ey) mm: the measured shift of the path centre that would put
              the spray on the middle of the opening, or None for no reading
    total  -- (tx, ty) mm: shift already in use, measured from the centre the
              job started with
    fits   -- optional fits(total_x, total_y) -> None, or a text saying how the
              shifted path would leave the bed
    Returns dict(step=(sx, sy), total=(tx, ty), why=text, limited=[...]).
    A step of (0, 0) means "no change"."""
    tx, ty = float(total[0]), float(total[1])
    out = {"step": (0.0, 0.0), "total": (tx, ty), "why": "", "limited": []}
    if e is None:
        out["why"] = "no reading of the centre, so the path is not moved"
        return out
    ex, ey = float(e[0]), float(e[1])
    dist = math.hypot(ex, ey)
    if not math.isfinite(dist):
        out["why"] = "the reading of the centre is not a number, so the path is not moved"
        return out
    if dist <= cfg["dead_band_mm"]:
        out["why"] = f"the spray is within {cfg['dead_band_mm']:g} mm of the middle: centred"
        return out
    if dist <= cfg["act_above_mm"]:
        out["why"] = (f"{dist:.2f} mm off the middle is under the {cfg['act_above_mm']:g} mm "
                      "from which the path is moved")
        return out
    sx, sy = cfg["gain"] * ex, cfg["gain"] * ey
    n = math.hypot(sx, sy)
    if n > cfg["max_step_mm"]:
        sx, sy = sx * cfg["max_step_mm"] / n, sy * cfg["max_step_mm"] / n
        out["limited"].append(f"limited to {cfg['max_step_mm']:g} mm per pass")
    nx, ny = tx + sx, ty + sy
    n = math.hypot(nx, ny)
    if n > cfg["max_total_mm"]:
        nx, ny = nx * cfg["max_total_mm"] / n, ny * cfg["max_total_mm"] / n
        out["limited"].append(f"limited to {cfg['max_total_mm']:g} mm in total")
    sx, sy = nx - tx, ny - ty
    n = math.hypot(sx, sy)
    if n > cfg["max_step_mm"]:          # cannot happen while the total is inside its limit; kept as a second guard
        sx, sy = sx * cfg["max_step_mm"] / n, sy * cfg["max_step_mm"] / n
        nx, ny = tx + sx, ty + sy
    if math.hypot(sx, sy) < cfg["min_step_mm"]:      # what the limits leave is too small to be worth a move
        out["why"] = (f"the total limit of {cfg['max_total_mm']:g} mm from where the job started is used up; "
                      "set the work home by hand if more is needed")
        out["limited"] = ["total limit reached"]
        return out
    # a move that does not bring the spray nearer to the middle is never made
    if math.hypot(ex - sx, ey - sy) >= dist:
        out["why"] = "the limits leave no move that brings the spray nearer to the middle"
        out["limited"] = ["total limit reached"]
        return out
    if fits is not None:
        problem = fits(nx, ny)
        if problem:
            out["why"] = f"the shifted path would leave the bed ({problem}), so the path is not moved"
            out["limited"] = ["bed limit"]
            return out
    out["step"] = (sx, sy)
    out["total"] = (nx, ny)
    out["why"] = f"{cfg['gain'] * 100:.0f} % of the {dist:.2f} mm is corrected"
    return out


SEEN, FAINT, NONE, TOO_MUCH, UNKNOWN = "seen", "faint", "none", "too much", "can't tell"


def advise_angle(history, cfg, unclog_after_last=False):
    """The lab's rules on the trigger angle and Unclog, for the next pass.

    history -- the passes of this job so far, oldest first, each a dict with
               'angle' (degrees) and 'spot' (SEEN, FAINT, NONE, TOO_MUCH or
               UNKNOWN), and 'unclog_before' True when Unclog ran before it
    Returns dict(action, to, warn, why):
      action 'keep' | 'raise' | 'lower' | 'unclog';  to = angle for the next pass
      warn   True when the pump may be pushing ink that does not arrive."""
    step, lo, hi = cfg["angle_step_deg"], cfg["angle_min_deg"], cfg["angle_max_deg"]
    g = lambda a: f"{a:g}"
    if not history:
        return {"action": "keep", "to": None, "warn": False, "why": "No pass has been judged yet."}
    last = history[-1]
    ang = last["angle"]
    seen = [h for h in history if h["spot"] in (SEEN, FAINT, TOO_MUCH)]
    start = seen[-1]["angle"] if seen else history[0]["angle"]   # last angle that showed a spot
    if unclog_after_last:
        return {"action": "keep", "to": start, "warn": False,
                "why": f"Unclog was run. Spray the next pass at {g(start)} degrees and check for the wet spot again."}
    spot = last["spot"]
    if spot == UNKNOWN:
        return {"action": "keep", "to": ang, "warn": True,
                "why": "Wet spot not judged: the trigger angle stays as it is."}
    if spot == TOO_MUCH:
        to = max(lo, ang - step)
        if to >= ang:
            return {"action": "keep", "to": ang, "warn": True,
                    "why": f"The wet area is too large, but {g(ang)} degrees is already the lowest allowed angle "
                           f"({g(lo)}). Look at the sample."}
        return {"action": "lower", "to": to, "warn": False,
                "why": f"The wet area is larger than it should be: too much ink. Lower the trigger angle by "
                       f"{g(ang - to)} degrees, from {g(ang)} to {g(to)}."}
    if spot == SEEN:
        return {"action": "keep", "to": ang, "warn": False,
                "why": f"Wet spot there: not clogged, the trigger stays at {g(ang)} degrees."}
    if spot == FAINT:
        return {"action": "keep", "to": ang, "warn": True,
                "why": f"The wet spot is at the edge of what can be seen. Keep {g(ang)} degrees and watch the next pass."}
    # no wet spot
    run = 0
    for h in reversed(history):
        if h["spot"] == UNKNOWN:
            continue
        if h["spot"] != NONE or h["angle"] != ang:
            break
        run += 1
        if h.get("unclog_before"):
            break
    need = int(cfg["no_spot_passes_before_raise"])
    passes = lambda k: f"{k} pass" if k == 1 else f"{k} passes in a row"
    if run < need:
        return {"action": "keep", "to": ang, "warn": True,
                "why": f"No wet spot in {passes(run)} at {g(ang)} degrees. "
                       f"The angle is raised after {passes(need)} without one."}
    raised = ang - start
    unclog_tried = any(h.get("unclog_before") for h in history[len(history) - run:])
    if ang >= hi or raised >= cfg["max_raise_deg"]:
        why = (f"at the upper limit of {g(hi)} degrees" if ang >= hi
               else f"up to {g(ang)} degrees ({g(raised)} above the start)" if raised > 0
               else "and the settings allow no higher angle")
        again = " Unclog was already run: also check the ink supply." if unclog_tried else ""
        return {"action": "unclog", "to": start, "warn": True,
                "why": f"No wet spot {why}: Unclog is next." + again}
    to = min(ang + step, hi, start + cfg["max_raise_deg"])
    return {"action": "raise", "to": to, "warn": True,
            "why": f"No wet spot in {passes(run)} at {g(ang)} degrees, so the angle goes up by {g(to - ang)}."}


# =========================
# READING A RECORDING (read only)
# =========================
def _num(row, key, default=float("nan")):
    try:
        v = row.get(key)
        return float(v) if v not in (None, "") else default
    except (TypeError, ValueError):
        return default


def list_recordings(root):
    """[(start_epoch, path), ...] of the recording folders under root
    (<root>/<day>/<time>_<kind>/frames.csv), newest first. The start time
    comes from meta.json, else from the folder names, else from the file."""
    out = []
    root = os.path.expanduser(root)
    try:
        days = sorted(os.listdir(root), reverse=True)
    except OSError:
        return out
    for day in days[:3]:      # a pass can only be in the newest folders
        dpath = os.path.join(root, day)
        try:
            names = os.listdir(dpath)
        except OSError:
            continue
        for name in names:
            p = os.path.join(dpath, name)
            if not os.path.isfile(os.path.join(p, "frames.csv")):
                continue
            t = None
            try:
                with open(os.path.join(p, "meta.json"), "r", encoding="utf-8") as f:
                    t = float(json.load(f).get("recorder_start_epoch"))
            except (OSError, ValueError, TypeError, AttributeError):
                t = None
            if t is None:
                try:
                    t = datetime.strptime(f"{day} {name[:8]}", "%Y-%m-%d %H-%M-%S").timestamp()
                except ValueError:
                    try:
                        t = os.path.getmtime(os.path.join(p, "frames.csv"))
                    except OSError:
                        continue
            out.append((t, p))
    out.sort(reverse=True)
    return out


def find_recording(root, t_from, t_to, slack=8.0):
    """The newest recording that started between t_from and t_to (epoch
    seconds, with slack). Returns (path or None, words for the user)."""
    root_x = os.path.expanduser(root)
    if not os.path.isdir(root_x):
        return None, f"the recordings folder {root} does not exist"
    for t, p in list_recordings(root_x):
        if t_from - slack <= t <= t_to + slack:
            return p, ""
    span = f"{datetime.fromtimestamp(t_from):%H:%M:%S} and {datetime.fromtimestamp(t_to):%H:%M:%S}"
    return None, f"no recording that started between {span} was found in {root}"


def recording_finished(path):
    """True once the recorder has written the final state into meta.json."""
    try:
        with open(os.path.join(path, "meta.json"), "r", encoding="utf-8") as f:
            return json.load(f).get("final_state") is not None
    except (OSError, ValueError, AttributeError):
        return False


def gcode_layers(text):
    """The sprayed layers of a job file: for each stretch with the trigger
    open, the way-points as rows (x, y, feed mm/min), the first row being
    where the head stood when the trigger opened."""
    layers, cur = [], None
    x = y = None
    feed = 0.0
    for ln in text.splitlines():
        s = ln.split(";")[0].strip()
        if not s:
            continue
        m = re.match(r"M280\s+P0\s+S(-?[\d.]+)", s)
        if m:
            a = float(m.group(1))
            if a > 0 and cur is None:
                cur = {"angle": a, "pts": [(x, y, 0.0)]}
            elif a == 0 and cur is not None:
                layers.append(cur)
                cur = None
            continue
        word = s.split()[0]
        if word in ("G0", "G1"):
            mx, my, mf = re.search(r"X(-?[\d.]+)", s), re.search(r"Y(-?[\d.]+)", s), re.search(r"F(-?[\d.]+)", s)
            if mx:
                x = float(mx.group(1))
            if my:
                y = float(my.group(1))
            if mf:
                feed = float(mf.group(1))
            if cur is not None and x is not None and y is not None:
                cur["pts"].append((x, y, feed))
    out = []
    for l in layers:
        pts = [p for p in l["pts"] if p[0] is not None and p[1] is not None]
        if len(pts) >= 3:
            out.append({"angle": l["angle"], "pts": np.array(pts, float)})
    return out


def same_gcode(a, b):
    """Two job files are the same job (line endings and blank ends aside)."""
    norm = lambda t: [ln.rstrip() for ln in t.replace("\r\n", "\n").strip().split("\n")]
    return norm(a) == norm(b)


class Recording:
    """One recording folder, read only: the rows of frames.csv and, for the
    pictures taken with the trigger open, the part of the picture that is
    measured (BGR, crop)."""

    def __init__(self, path, cfg):
        self.path = path.rstrip("/\\")
        self.cfg = cfg
        self.problem = None
        self.rows = []
        self.bad = 0
        try:
            with open(os.path.join(self.path, "frames.csv"), "r", encoding="utf-8", errors="replace", newline="") as f:
                self.rows = [q for q in csv.DictReader(f) if q.get("file")]
        except (OSError, csv.Error) as e:
            self.problem = f"frames.csv could not be read ({e.__class__.__name__})"
            return
        if not self.rows:
            self.problem = "frames.csv lists no pictures"
            return
        missing = [c for c in ("kind", "epoch", "trigger_angle") if c not in self.rows[0]]
        if missing:
            self.problem = f"frames.csv has no column {', '.join(missing)}"
            return
        kind = [q.get("kind") or "" for q in self.rows]
        ang = [_num(q, "trigger_angle", 0.0) for q in self.rows]
        on = np.array([(a > 0) and (k == "air") for a, k in zip(ang, kind)])
        # 1, 2, ... while the trigger is open, else 0
        self.layer = np.cumsum(np.diff(np.r_[0, on.astype(int)]) == 1) * on
        self.angle = np.array(ang)
        self.t_cam = np.array([_num(q, "epoch") - _num(q, "frame_age_s", 0.0) for q in self.rows])
        try:
            with open(os.path.join(self.path, "job.gcode"), "r", encoding="utf-8", errors="replace") as f:
                self.gcode = f.read()
        except OSError:
            self.gcode = None

    def pictures(self, idx):
        """Reads the pictures with these row numbers. Returns (kept row
        numbers, BGR crops n x H x W x 3). Unreadable or wrong-sized
        pictures are left out and counted in self.bad."""
        x0, y0, x1, y1 = self.cfg["crop"]
        W, H = self.cfg["frame_size"]
        keep, ims = [], []
        for i in idx:
            f = os.path.join(self.path, "frames", self.rows[i]["file"])
            im = None
            try:
                im = cv2.imdecode(np.fromfile(f, np.uint8), cv2.IMREAD_COLOR)
            except (OSError, ValueError, cv2.error):
                im = None
            if im is None or im.shape[:2] != (H, W):
                self.bad += 1
                continue
            keep.append(i)
            ims.append(im[y0:y1, x0:x1])
        if not ims:
            return np.array([], int), np.zeros((0, y1 - y0, x1 - x0, 3), np.uint8)
        return np.array(keep), np.array(ims)


# =========================
# FINDING THE OPENING IN A PICTURE
# =========================
class Tracker:
    """The small network of the spray monitor, exported to ONNX and run by
    OpenCV: for a picture it gives the place of the round opening and whether
    the opening is in view. Input 1x1x210x240 (the crop at half size)."""

    def __init__(self, path=None):
        self.net = None
        self.problem = None
        path = path or TRACKER_FILE
        if not os.path.isfile(path):
            self.problem = "ai_tracker.onnx is missing"
            return
        try:
            self.net = cv2.dnn.readNetFromONNX(path)
            # one known answer, so a file OpenCV loads but runs differently is not used
            self._run(np.full((420, 480), 128, np.uint8))
        except Exception as e:
            self.net = None
            self.problem = f"ai_tracker.onnx could not be used ({e.__class__.__name__})"

    def _run(self, gray):
        x = cv2.resize(gray.astype(np.float32), (240, 210), interpolation=cv2.INTER_AREA)
        x = (x - x.mean()) / (x.std(ddof=1) + 8.0)
        self.net.setInput(x[None, None])
        heat, vis = self.net.forward(["heat", "vis"])
        h = np.asarray(heat, np.float64).reshape(53, 60)
        iy, ix = np.unravel_index(int(h.argmax()), h.shape)
        y0, y1, x0, x1 = max(0, iy - 2), min(53, iy + 3), max(0, ix - 2), min(60, ix + 3)
        w = h[y0:y1, x0:x1]
        w = np.exp(w - w.max())
        w /= w.sum()
        yy, xx = np.mgrid[y0:y1, x0:x1]
        px = ((w * xx).sum() + 0.5) * 8 - 0.5
        py = ((w * yy).sum() + 0.5) * 8 - 0.5
        return (px, py), float(np.asarray(vis).reshape(-1)[0])

    def track(self, grays):
        """positions (n x 2, crop pixels) and 'in view' (n, True/False)."""
        P, V = [], []
        for g in grays:
            p, v = self._run(g)
            P.append(p)
            V.append(v > 0.0)        # sigmoid(v) > 0.5
        return np.array(P, float).reshape(-1, 2), np.array(V, bool)


def circle_positions(grays, cfg):
    """Fallback without the network: the opening as the strongest circle of
    the expected size in the expected part of the picture. NaN where none
    is found."""
    x0, y0, x1, y1 = cfg["opening_search"]
    r0, r1 = cfg["opening_radius_px"]
    out = np.full((len(grays), 2), np.nan)
    for i, g in enumerate(grays):
        c = cv2.HoughCircles(cv2.GaussianBlur(g[y0:y1, x0:x1], (5, 5), 0), cv2.HOUGH_GRADIENT, 1.2, 200,
                             param1=60, param2=12, minRadius=int(r0), maxRadius=int(r1))
        if c is not None:
            out[i] = (c[0][0][0] + x0, c[0][0][1] + y0)
    return out


def refine(grays, pos, rounds=3, S=12):
    """Sub-pixel positions: the left part of the opening (the brush hides
    the right) in each picture is matched to the average of all of them.
    Returns (positions, match quality 0-1). Independent of the colours: the
    reference is made from the pictures of this pass themselves."""
    R = 52
    L = R + 16
    H, W = grays[0].shape
    pos = pos.astype(float).copy()
    q = np.zeros(len(grays))

    def sub(a, b, c):
        d = a - 2 * b + c
        return 0.0 if d == 0 else 0.5 * (a - c) / d

    for _ in range(rounds):
        A = np.array([cv2.getRectSubPix(g.astype(np.float32), (2 * R + 1, 2 * R + 1), (float(p[0]), float(p[1])))
                      for g, p in zip(grays, pos)])
        A /= A[:, :, :30].mean((1, 2), keepdims=True) + 1
        use = q > 0.8 if (q > 0.8).sum() >= 8 else slice(None)
        t = np.median(A[use], 0)[:, :L].astype(np.float32)
        for i, (g, p) in enumerate(zip(grays, pos)):
            w = cv2.getRectSubPix(g.astype(np.float32), (2 * (R + S) + 1, 2 * (R + S) + 1),
                                  (float(p[0]), float(p[1])))[:, :L + 2 * S]
            m = cv2.matchTemplate(w, t, cv2.TM_CCOEFF_NORMED)
            _, v, _, (x, y) = cv2.minMaxLoc(m)
            q[i] = v
            dx = sub(m[y, x - 1], v, m[y, x + 1]) if 0 < x < m.shape[1] - 1 else 0
            dy = sub(m[y - 1, x], v, m[y + 1, x]) if 0 < y < m.shape[0] - 1 else 0
            pos[i] = np.clip(p + (x + dx - S, y + dy - S), 0, (W, H))
    return pos, q


# =========================
# CENTRE: WHERE THE SPRAY LANDS IN THE OPENING
# =========================
def path_times(pts):
    """Seconds from the first way-point to each way-point at the feeds of the file."""
    T = [0.0]
    for a, b in zip(pts, pts[1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        T.append(T[-1] + (d / (b[2] / 60.0) if d > 0 and b[2] > 0 else 0.0))
    return np.array(T)


def path_at(pts, T, s):
    s = np.clip(s, 0, T[-1])
    return np.c_[np.interp(s, T, pts[:, 0]), np.interp(s, T, pts[:, 1])]


def path_centre(pts):
    """Middle of the area the pass covers (its bounding box), machine mm."""
    return np.array([(pts[:, 0].min() + pts[:, 0].max()) / 2.0, (pts[:, 1].min() + pts[:, 1].max()) / 2.0])


def fit_path(pos, t_rel, pts, A):
    """Fits the positions of the opening in the pictures to the commanded
    path: pos = A (Q(t - t0) - c) + b, with the map A fixed, the start delay
    t0 scanned and b the place of the opening when the head is at the path
    centre c. Returns (b, t0, rms px)."""
    T = path_times(pts)
    c = path_centre(pts)
    best = None
    for t0 in np.arange(-1.5, 3.0001, 0.02):
        Q = path_at(pts, T, t_rel - t0) - c
        r = pos - Q @ A.T
        b = r.mean(0)
        rms = float(np.sqrt(((r - b) ** 2).sum(1).mean()))
        if best is None or rms < best[2]:
            best = (b, float(t0), rms)
    return best


def tip_shift(med, tip, cfg, S=45):
    """How far the nozzle tip sits from its reference place (pixels) and how
    well it was recognised (0-1). med: the median picture of the pass."""
    y0, y1, x0, x1 = cfg["tip_rect"]
    H, W = med.shape
    ya, yb, xa, xb = max(0, y0 - S), min(H, y1 + S), max(0, x0 - S), min(W, x1 + S)
    w = np.ascontiguousarray(med[ya:yb, xa:xb], np.float32)
    if w.shape[0] < tip.shape[0] or w.shape[1] < tip.shape[1]:
        return np.zeros(2), 0.0
    m = cv2.matchTemplate(w, tip.astype(np.float32), cv2.TM_CCOEFF_NORMED)
    _, v, _, (x, y) = cv2.minMaxLoc(m)

    def sub(a, b, c):
        d = a - 2 * b + c
        return 0.0 if d == 0 else 0.5 * (a - c) / d

    dx = sub(m[y, x - 1], v, m[y, x + 1]) if 0 < x < m.shape[1] - 1 else 0
    dy = sub(m[y - 1, x], v, m[y + 1, x]) if 0 < y < m.shape[0] - 1 else 0
    return np.array([x + dx - (x0 - xa), y + dy - (y0 - ya)]), float(v)


# =========================
# WET SPOT: IS INK ARRIVING (colour independent)
# =========================
def _shift_img(a, d):
    return cv2.warpAffine(a, np.float32([[1, 0, d[0]], [0, 1, d[1]]]), a.shape[::-1],
                          flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def camera_part(stack, pos, iters=4):
    """Splits the pictures of one pass (log brightness, n x h x w) into what
    moves with the plate and what stays with the camera; returns the second.
    The wet spot under the nozzle stays with the camera, the plate's own
    texture, deposit and colour do not."""
    m = pos.mean(0)
    cam = np.zeros(stack.shape[1:], np.float32)
    for _ in range(iters):
        plate = np.median(np.array([_shift_img(g - cam, m - p) for g, p in zip(stack, pos)]), 0)
        cam = np.median(np.array([g - _shift_img(plate, p - m) for g, p in zip(stack, pos)]), 0).astype(np.float32)
    return cam


def _band(a):
    """Change against the near surroundings, in % of brightness."""
    return cv2.blur(cv2.GaussianBlur(a, (0, 0), 3) - cv2.GaussianBlur(a, (0, 0), 8), (5, 5)) * 100


def wet_spot(bgr, pos, at, cfg):
    """The wet spot at the landing place `at` (crop pixels), from the three
    colour channels and with either sign: ink may be darker or lighter than
    the plate. Returns a dict:
      z        signal to noise at the landing place against the same measure
               14-40 px away
      change   % of brightness at the landing place (negative = darker), the
               strongest channel
      sd       its noise (%), so that 'would a spot of a known size be seen'
               can be answered
      width_mm width of the spot at half of its strength
      wide_mm  width of the wet area against a wide background (0 when nothing
               stands out there); this is what "too much ink" is judged by
      level    brightness (0-255) at the landing place"""
    n, H, W = bgr.shape[:3]
    R = 100                                   # window round the landing place
    cx, cy = int(round(at[0])), int(round(at[1]))
    xa, xb, ya, yb = max(0, cx - R), min(W, cx + R), max(0, cy - R), min(H, cy + R)
    a = np.array([at[0] - xa, at[1] - ya])
    py0, py1, px0, px1 = cfg["exposure_patch"]
    yy, xx = np.mgrid[0:yb - ya, 0:xb - xa]
    rs = np.hypot(xx - a[0], yy - a[1])
    null = (rs > 14) & (rs < 40) & (xx < a[0] + 10)
    ix, iy = int(round(a[0])), int(round(a[1]))
    maps, signed, cams = [], [], []
    for k in range(3):
        g = np.log(np.clip(bgr[..., k].astype(np.float32), 1, None))
        ref = np.median(g[:, py0:py1, px0:px1].reshape(n, -1), 1)      # exposure of each picture
        g = g[:, ya:yb, xa:xb] - ref[:, None, None]
        cam = camera_part(g, pos - (xa, ya))
        cams.append(cam)
        f = _band(cam)
        maps.append(f / (f[null].std() + 1e-9))
        signed.append(f)
    comb = np.sqrt(sum(m ** 2 for m in maps)).astype(np.float32)
    Wd = cv2.dilate(comb, np.ones((7, 7), np.uint8))
    nv = Wd[null]
    med = float(np.median(nv))
    sd = 1.4826 * float(np.median(np.abs(nv - med))) + 1e-9
    z = (float(Wd[iy, ix]) - med) / sd
    # strongest signed change within 3 px of the landing place, and its noise in the same units
    best, best_sd = 0.0, 1.0
    for f in signed:
        w = f[iy - 3:iy + 4, ix - 3:ix + 4]
        v = float(w.flat[np.abs(w).argmax()])
        if abs(v) > abs(best):
            best, best_sd = v, float(f[null].std())
    A = np.array(cfg["map_px_per_mm"], float)
    px_per_mm = math.sqrt(abs(np.linalg.det(A)))
    # width of a normal spot: at half strength on the band-filtered map
    peak = float(comb[rs < 9].max())
    blob = (comb > 0.5 * peak) & (rs < 16)
    _, lab = cv2.connectedComponents(blob.astype(np.uint8))
    yb_, xb_ = np.unravel_index(int(np.where(rs < 9, comb, -1).argmax()), comb.shape)
    area = int((lab == lab[yb_, xb_]).sum()) if lab[yb_, xb_] else 0
    width_mm = 2.0 * math.sqrt(area / math.pi) / px_per_mm
    # A wet area much wider than a normal spot: the band filter is blind to it, so it is measured against a
    # WIDE background, a plane through a ring 45-80 px away on the side away from the brush. Counted: what is
    # connected to the landing place, above half of its strength and clearly above the noise of that ring.
    far = (rs > 45) & (rs < 80) & (xx < a[0] + 8)
    wide = np.zeros(comb.shape, np.float32)
    if far.sum() > 200:
        M = np.c_[xx[far], yy[far], np.ones(int(far.sum()))].astype(np.float64)
        for cam in cams:
            c = cam * 100.0
            co = np.linalg.lstsq(M, c[far].astype(np.float64), rcond=None)[0]
            d = cv2.GaussianBlur((c - (co[0] * xx + co[1] * yy + co[2])).astype(np.float32), (0, 0), 1.5)
            wide += (d / (d[far].std() + 1e-9)) ** 2
        wide = np.sqrt(wide)
    yb_, xb_ = np.unravel_index(int(np.where(rs < 4.5, wide, -1).argmax()), wide.shape)
    wide_z = float(wide[yb_, xb_])
    area = 0
    if wide_z > 4.0:
        blob = (wide > max(0.5 * wide_z, 4.0)) & (rs < 80) & (xx < a[0] + 25)
        _, lab = cv2.connectedComponents(blob.astype(np.uint8))
        area = int((lab == lab[yb_, xb_]).sum()) if lab[yb_, xb_] else 0
    wide_mm = 2.0 * math.sqrt(area / math.pi) / px_per_mm
    g8 = bgr[:, max(0, cy - 4):cy + 5, max(0, cx - 4):cx + 5].astype(np.float32).mean(-1)
    return {"z": float(z), "change": best, "sd": best_sd, "width_mm": float(width_mm),
            "wide_mm": float(wide_mm), "wide_z": wide_z,
            "level": float(np.median(g8)), "clipped": float((g8 >= cfg["bright_limit"]).mean())}


# =========================
# CALIBRATION (the nozzle-tip reference; a local file, not tracked by git)
# =========================
def load_calibration(path=None):
    """{'tip': picture of the nozzle tip or None, 'spot': landing place or
    None, 'note': text}. The file is made by `calibrate` below."""
    path = path or CALIBRATION_FILE
    cal = {"tip": None, "spot": None, "note": ""}
    if not os.path.isfile(path):
        cal["note"] = ("the nozzle-tip reference (ai_calibration.npz) has not been made yet; "
                       "see the README, first-run steps")
        return cal
    try:
        with np.load(path, allow_pickle=False) as d:
            cal["tip"] = np.asarray(d["tip"], np.float32)
            if "spot" in d.files:
                cal["spot"] = [float(v) for v in d["spot"]]
    except Exception as e:
        cal["tip"] = None
        cal["note"] = f"ai_calibration.npz could not be read ({e.__class__.__name__})"
    return cal


# =========================
# ONE PASS: EVERYTHING ITS RECORDING SHOWS
# =========================
def _positions(grays, t_rel, pts, A, cfg, tracker):
    """Where the opening is in each picture: (row numbers kept, positions,
    how it was found, pictures in which it was looked for)."""
    n = len(grays)
    sel = np.arange(n)
    how = "tracker"
    p0 = None
    if tracker is not None and tracker.net is not None:
        p0, vis = tracker.track(grays)
        sel = np.where(vis)[0]
        if len(sel) < cfg["min_pictures"]:
            return sel, None, how
    else:
        # Circle finder. A circle that is not the opening does not follow the commanded path: such a picture
        # starts from where the path says the opening should be, and the refinement below decides.
        how = "circle finder"
        p0 = circle_positions(grays, cfg)
        good = np.where(np.isfinite(p0[:, 0]))[0]
        centre = path_centre(pts)
        for _ in range(2):
            if len(good) < cfg["min_pictures"]:
                return good, None, how
            b, t_delay, _rms = fit_path(p0[good], t_rel[good], pts, A)
            want = (path_at(pts, path_times(pts), t_rel - t_delay) - centre) @ A.T + b
            good = good[np.hypot(*(p0[good] - want[good]).T) < 8]
        if len(good) < cfg["min_pictures"]:
            return good, None, how
        keep = np.zeros(n, bool)
        keep[good] = True
        p0 = np.where(keep[:, None], p0, want)
        sel = np.arange(n)
    if len(sel) < 8:
        return sel, None, how
    pos, q = refine(grays[sel], p0[sel])
    ok = q > 0.85
    sel, pos = sel[ok], pos[ok]
    if len(sel) < 8:
        return sel, None, how
    keep = np.hypot(*(pos - np.median(pos, 0)).T) < 30
    return sel[keep], pos[keep], how


def follow_opening(grays, t_rel, pts, A, cfg, tracker):
    """The opening in the pictures of one sprayed stretch, accepted only if
    it follows the commanded path. The tracker is tried first; if what it
    finds does not follow the path, the circle finder gets a try.
    Returns dict(pos, sel, how, found, b, t_delay, rms, why); pos is None
    when neither worked, and why says so ("{of}" = number of pictures)."""
    out = {"pos": None, "sel": None, "how": "", "found": 0, "b": None, "t_delay": None, "rms": None, "why": ""}
    for finder in ((tracker, None) if (tracker is not None and tracker.net is not None) else (None,)):
        sel, pos, how = _positions(grays, t_rel, pts, A, cfg, finder)
        found = int(len(sel))
        if not out["how"]:
            out["how"], out["found"] = how, found
        if pos is None or found < cfg["min_pictures"]:
            out["why"] = out["why"] or (f"the opening was found in only {found} of {{of}} pictures "
                                        "(view not clear: glare, something in the way, or a plate the camera "
                                        "does not show well)")
            continue
        b, t_delay, rms = fit_path(pos, t_rel[sel], pts, A)
        if rms > cfg["max_fit_rms_px"]:
            out["why"] = out["why"] or (f"what was tracked does not follow the commanded path (off by {rms:.1f} px "
                                        "on average), so it is probably not the opening")
            continue
        out.update(pos=pos, sel=sel, how=how, found=found, b=b, t_delay=t_delay, rms=rms, why="")
        return out
    return out


def measure_recording(path, cfg, cal=None, tracker=None, expect_gcode=None):
    """Reads one recording folder and returns what it shows, as a dict:

      centre       (ex, ey) mm, machine axes: the shift of the path centre
                   that would put the spray on the middle of the opening,
                   or None
      centre_why   why there is no centre reading
      centre_se    its standard error, mm
      spot         the wet-spot numbers of wet_spot(), or None
      spot_why     why the wet spot cannot be judged
      view_clear   True when the opening was found and followed the path
      pictures     (found, of) pictures with the trigger open
      angle        trigger angle of the pass, degrees
      how          "tracker" or "circle finder": what found the opening
      cross_check_mm  how far apart the two put the opening (None: no second opinion)
      per_layer    the same for every sprayed stretch (a one-pass job has one;
                   the centre above is their mean, the rest is the last one)
      seconds      time the measurement took
    Never raises for a bad recording: the reason goes into *_why."""
    t0 = time.time()
    blank = lambda: {"centre": None, "centre_why": "", "centre_se": None, "spot": None, "spot_why": "",
                     "view_clear": False, "pictures": (0, 0), "angle": None, "how": "", "tip_shift": None,
                     "fit_rms_px": None, "start_delay_s": None, "cross_check_mm": None}
    out = blank()
    out.update(path=path, per_layer=[], seconds=0.0)

    def fail(why):
        out["centre_why"] = out["spot_why"] = why
        out["seconds"] = time.time() - t0
        return out

    if cv2 is None or np is None:
        return fail(MISSING or "OpenCV is not available")
    try:
        rec = Recording(path, cfg)
    except Exception as e:
        return fail(f"the recording could not be read ({e.__class__.__name__})")
    if rec.problem:
        return fail(rec.problem)
    if expect_gcode is not None and rec.gcode is not None and not same_gcode(rec.gcode, expect_gcode):
        return fail("the job file in the recording is not the pass that was sent (wrong recording folder)")
    text = rec.gcode if rec.gcode is not None else expect_gcode
    if text is None:
        return fail("the recording has no copy of the job file (job.gcode)")
    GL = gcode_layers(text)
    if not GL:
        return fail("the job file has no sprayed path")
    Ls = sorted(set(int(v) for v in rec.layer) - {0})
    if not Ls:
        return fail("the trigger never opened in this recording")
    A = np.array(cfg["map_px_per_mm"], float)
    Ai = np.linalg.inv(A)
    scale = math.sqrt(abs(np.linalg.det(A)))
    cal = cal or {"tip": None, "spot": None, "note": "the nozzle-tip reference is missing"}
    spot0 = np.array(cal.get("spot") or cfg["spot_px"], float)
    for L in Ls:
        lay = blank()
        out["per_layer"].append(lay)

        def stop(why, lay=lay):
            lay["centre_why"] = lay["centre_why"] or why
            lay["spot_why"] = lay["spot_why"] or why

        rows = np.where(rec.layer == L)[0]
        lay["angle"] = float(np.median(rec.angle[rows]))
        bad_before = rec.bad
        keep, bgr = rec.pictures(rows)
        lay["pictures"] = (0, len(rows))
        if len(keep) < cfg["min_pictures"]:
            stop(f"only {len(keep)} of {len(rows)} pictures of the pass could be read" if rec.bad > bad_before
                 else f"the pass has only {len(rows)} pictures, too few to judge (stopped early?)")
            continue
        if len(keep) > 64:
            pick = np.linspace(0, len(keep) - 1, 64).round().astype(int)
            keep, bgr = keep[pick], bgr[pick]
        grays = np.array([cv2.cvtColor(b, cv2.COLOR_BGR2GRAY) for b in bgr])
        pts = GL[(L - 1) % len(GL)]["pts"]
        t_rel = rec.t_cam[keep] - rec.t_cam[rows[0]]
        f = follow_opening(grays, t_rel, pts, A, cfg, tracker if cfg["use_tracker"] else None)
        lay["how"], lay["pictures"] = f["how"], (f["found"], len(rows))
        if f["pos"] is None:
            stop(f["why"].replace("{of}", str(len(rows))))
            continue
        sel, pos, b, rms = f["sel"], f["pos"], f["b"], f["rms"]
        lay["start_delay_s"], lay["fit_rms_px"] = f["t_delay"], rms
        if f["how"] == "tracker":
            # second opinion: the tracker has only ever seen one kind of plate; the circle finder does not care
            # about colour. Where the two put the opening must agree before the path is moved (build_proposal).
            g = follow_opening(grays, t_rel, pts, A, cfg, None)
            if g["pos"] is not None:
                lay["cross_check_mm"] = float(np.hypot(*(Ai @ (b - g["b"]))))
        lay["view_clear"] = True
        if cal.get("tip") is None:
            stop(cal.get("note") or "the nozzle-tip reference is missing")
            continue
        med = np.median(grays[sel], 0).astype(np.float32)
        sh, tq = tip_shift(med, cal["tip"], cfg)
        lay["tip_shift"] = (float(sh[0]), float(sh[1]), tq)
        if tq < cfg["tip_match_min"]:
            stop(f"the nozzle tip was not found where it belongs (match {tq:.2f}): the camera or the brush has "
                 "moved, something hides it, or the plate behind it looks different from the one in the "
                 "reference. Make the reference again (calibrate)")
            continue
        if math.hypot(*sh) > cfg["max_view_shift_px"]:
            stop(f"the camera or the brush has moved {math.hypot(*sh):.0f} px against the nozzle-tip reference; "
                 "make the reference again (calibrate)")
            continue
        at = spot0 + sh
        e = Ai @ (at - b)
        if math.hypot(*e) > cfg["max_reading_mm"]:
            lay["centre_why"] = (f"a reading of {math.hypot(*e):.1f} mm off the middle is further than "
                                 f"can be believed (limit {cfg['max_reading_mm']:g} mm)")
        else:
            lay["centre"] = (float(e[0]), float(e[1]))
            lay["centre_se"] = rms / math.sqrt(len(sel)) / scale
        H, W = grays[0].shape
        if not (105 < at[0] < W - 105 and 105 < at[1] < H - 105):
            lay["spot_why"] = "the landing place is too close to the edge of the picture"
        else:
            try:
                lay["spot"] = wet_spot(bgr[sel], pos, at, cfg)
            except Exception as ex:
                lay["spot_why"] = f"the wet spot could not be measured ({ex.__class__.__name__})"
    last = out["per_layer"][-1]
    for k in blank():
        out[k] = last[k]
    read = [l for l in out["per_layer"] if l["centre"] is not None]
    if read:
        out["centre"] = (float(np.mean([l["centre"][0] for l in read])), float(np.mean([l["centre"][1] for l in read])))
        out["centre_se"] = float(np.mean([l["centre_se"] for l in read]))
        out["centre_why"] = ""
    elif not out["centre_why"]:
        out["centre_why"] = "the centre could not be read"
    if out["spot"] is None and not out["spot_why"]:
        out["spot_why"] = out["centre_why"]
    out["seconds"] = time.time() - t0
    return out


def judge_spot(m, known_changes, cfg):
    """Turns the wet-spot numbers of one pass into SEEN / FAINT / NONE /
    TOO_MUCH / UNKNOWN, with the reason in words.

    known_changes -- the sizes (% of brightness) of the wet spots already seen
    in this job. "No ink" is only said when this ink has been seen on this
    plate before and a spot of that size would have stood out now. An ink of
    the plate's own colour (black on black) is never seen at all, so it is
    reported as "can't tell", not as a clog."""
    s = m.get("spot")
    if s is None:
        return UNKNOWN, m.get("spot_why") or "the wet spot could not be measured"
    if s["clipped"] >= 0.05 or s["level"] >= cfg["bright_limit"]:
        return UNKNOWN, "the picture is too bright at the landing place (clipped)"
    if s["level"] <= cfg["dark_limit"]:
        return UNKNOWN, f"the picture is too dark at the landing place (brightness {s['level']:.0f} of 255)"
    tone = "darker" if s["change"] < 0 else "lighter"
    if s["wide_mm"] > cfg["too_wide_mm"] and s["wide_z"] >= cfg["too_wide_z"]:
        return TOO_MUCH, (f"wet area {s['wide_mm']:.1f} mm wide ({tone}), over the limit of {cfg['too_wide_mm']:g} mm "
                          "(a limit that has never been tested on a real case)")
    if s["z"] >= cfg["spot_seen_z"]:
        return SEEN, f"about {abs(s['change']):.1f} % {tone} than the plate around it, {s['width_mm']:.1f} mm wide"
    if s["z"] >= cfg["spot_gone_z"]:
        return FAINT, f"something weak at the landing place (signal {s['z']:.1f}; {cfg['spot_seen_z']:g} counts as seen)"
    if known_changes:
        usual = float(np.median(np.abs(known_changes)))
        if usual >= cfg["spot_seen_z"] * s["sd"]:
            return NONE, (f"earlier passes of this job showed a spot of about {usual:.1f} %; now nothing stands out "
                          f"of the noise ({s['sd']:.2f} %)")
        return UNKNOWN, (f"nothing seen at the landing place, but the picture is too noisy now ({s['sd']:.2f} %) "
                         f"to be sure a spot of {usual:.1f} % is gone")
    return UNKNOWN, ("none seen yet in this job: this ink may not show on this plate (same colour), or nothing "
                     "is coming out")


# =========================
# INK (pure: what the pump pushes, never what was seen to land)
# =========================
def gcode_pump_mm(text):
    """Plunger travel (mm) of the pump in a job file: the sum of its Z moves
    as the machine runs them (G90/G91, G92 Z). The pump is the Z axis of the
    host's G-code, so this is what a file really pushes."""
    z, travel, absolute = 0.0, 0.0, True
    for raw in text.splitlines():
        words = raw.split(";", 1)[0].upper().split()
        if not words:
            continue
        if words[0] == "G90":
            absolute = True
        elif words[0] == "G91":
            absolute = False
        if words[0] not in ("G0", "G1", "G00", "G01", "G92"):
            continue
        for w in words[1:]:
            if w[0] != "Z":
                continue
            try:
                v = float(w[1:])
            except ValueError:
                continue
            if words[0] == "G92":
                z = v
            else:
                new = v if absolute else z + v
                travel += abs(new - z)
                z = new
    return travel


def ul_words(ml):
    """A volume in microlitres, short enough for the card."""
    ul = float(ml) * 1000.0
    if ul < 0.005:
        return "0 \u00b5L"
    return f"{ul:.0f} \u00b5L" if ul >= 99.95 else f"{ul:.1f} \u00b5L" if ul >= 0.995 else f"{ul:.2f} \u00b5L"


def ink_line(ink, spot, pass_no, last, unclog=False):
    """The INK row of a card. `ink` holds millilitres, each None when it
    could not be worked out: used_ml (pushed so far in this job), this_ml
    (the pass just run), next_ml (what the next pass would push), unclog_ml
    (what Unclog would push; a number or a function giving it), and pump
    (False = the pump is off in this job). Returns "" without `ink`.

    Everything here is what the pump pushed (plunger travel times syringe
    area), not ink known to have landed, and the text says so."""
    if not ink:
        return ""
    if not ink.get("pump", True):
        return "The pump is off in this job, so it pushes no ink."
    used, this, nxt = ink.get("used_ml"), ink.get("this_ml"), ink.get("next_ml")
    if used is None:
        text = "How much ink the pump has pushed in this job could not be worked out"
        dry = "; this pass left no wet spot." if spot == NONE else "."
    else:
        text = f"{ul_words(used)} pushed by the pump so far in this job"
        of = f"the {ul_words(this)} of this pass" if this is not None else "the ink of this pass"
        if spot == NONE:
            dry = f"; {of} left no wet spot."
        elif spot == UNKNOWN:
            dry = f"; {of} could not be seen to land."
        else:
            dry = " (pushed, not measured on the plate)."
    text += dry
    if last:
        return text
    after = ""
    if unclog:
        u = ink.get("unclog_ml")
        u = u() if callable(u) else u
        if u is None:
            text += " What Unclog pushes could not be worked out."
        elif u * 1000.0 < 0.005:
            text += " Unclog pushes none (no pump move in its file)."
        else:
            text += f" Unclog would push {ul_words(u)}."
        after = " after it"
    if nxt is None:
        return text + f" What pass {pass_no + 1}{after} would push could not be worked out."
    return text + f" Pass {pass_no + 1}{after} would push {ul_words(nxt)} more."


def ink_after_unclog(ink, pass_no):
    """The INK row of the card shown when Unclog has finished; unclog_ml is
    what the file that was sent for it pushed."""
    if not ink:
        return ""
    if not ink.get("pump", True):
        return "The pump is off in this job, so it pushes no ink."
    used, u, nxt = ink.get("used_ml"), ink.get("unclog_ml"), ink.get("next_ml")
    text = (f"{ul_words(used)} pushed by the pump so far in this job" if used is not None
            else "How much ink the pump has pushed in this job could not be worked out")
    if u is None:
        text += "; what Unclog pushed could not be worked out."
    elif u * 1000.0 < 0.005:
        text += "; Unclog pushed none (no pump move in its file)."
    else:
        text += f", {ul_words(u)} of it by Unclog."
    if nxt is None:
        return text + f" What pass {pass_no + 1} would push could not be worked out."
    return text + f" Pass {pass_no + 1} would push {ul_words(nxt)} more."


def ink_summary(ink, done, n):
    """The INK row once a job has ended: the total, a pass that was cut
    short, and what the passes not run would have pushed."""
    if not ink:
        return ""
    if not ink.get("pump", True):
        return "The pump was off in this job, so it pushed no ink."
    used, cut, rest = ink.get("used_ml"), ink.get("cut_ml"), ink.get("rest_ml")
    passes = f"{done} of {n} pass{'' if n == 1 else 'es'}"
    if used is None:
        text = f"How much ink the pump pushed in this job could not be worked out ({passes} finished)"
    else:
        text = f"{ul_words(used)} pushed by the pump in {passes} (not measured on the plate)"
    if ink.get("cut"):
        text += (f", plus at most {ul_words(cut)} in the pass that was cut short" if cut is not None
                 else ", plus an unknown part of the pass that was cut short")
    left = n - done - (1 if ink.get("cut") else 0)
    if left > 0 and rest is not None:
        text += f". The {left} pass{'' if left == 1 else 'es'} not run would have pushed {ul_words(rest)} more"
    return text + "."


# =========================
# THE PROPOSAL (pure: built from one measurement and the job so far)
# =========================
SPOT_WORDS = {SEEN: "seen", FAINT: "faint", NONE: "NOT seen", TOO_MUCH: "too large", UNKNOWN: "can't tell"}


def build_proposal(m, job, cfg, fits=None):
    """What the card shows after a pass.

    m    -- measure_recording() result of the pass just run
    job  -- dict: pass_no, passes, total (shift in use, mm, from the centre
            the job started with), angle (degrees used in this pass),
            history (earlier passes: angle, spot, unclog_before),
            known_changes (sizes of the wet spots seen so far),
            unclog_before (Unclog ran before this pass),
            ink (optional, see ink_line(): what the pump has pushed)
    fits -- fits(total_x, total_y) -> None or words: the bed guard
    Returns a dict; 'saw', 'wants', 'why', 'warn', 'ink' are the texts, 'step',
    'total', 'angle_to', 'unclog' are what Approve would do, 'changes' is
    False when there is nothing to approve, 'history' / 'known_changes' are
    the job's lists with this pass added."""
    k, n = job["pass_no"], job["passes"]
    last = k >= n
    spot, spot_why = judge_spot(m, job.get("known_changes") or [], cfg)
    known = list(job.get("known_changes") or [])
    if spot in (SEEN, TOO_MUCH) and m.get("spot"):
        known.append(abs(m["spot"]["change"]))
    history = list(job.get("history") or []) + [{"angle": job["angle"], "spot": spot,
                                                 "unclog_before": bool(job.get("unclog_before"))}]
    total = (float(job["total"][0]), float(job["total"][1]))

    # ---- what was seen ----
    saw = [f"Wet spot: {SPOT_WORDS[spot]} - {spot_why}."]
    e = m.get("centre")
    doubt = centre_doubt(m, cfg)
    if e is not None:
        dist = math.hypot(*e)
        if doubt:       # shown, but not acted on: one line, without the way to centre it
            where = (f"on the middle (off by {dist:.2f} mm)" if dist <= cfg["dead_band_mm"]
                     else f"about {dist:.2f} mm off the middle")
            saw.append(f"Centre: {where}; not used to move the path: {doubt}.")
        elif dist <= cfg["dead_band_mm"]:
            saw.append(f"Centre: on the middle (off by {dist:.2f} mm).")
        else:
            saw.append(f"Centre: the spray lands {dist:.2f} mm off the middle; centring it takes "
                       f"{direction_words(*e)}.")
    else:
        saw.append(f"Centre: can't tell - {m.get('centre_why') or 'no reading'}.")
    found, of = m.get("pictures") or (0, 0)
    if m.get("view_clear"):
        saw.append(f"View: clear (opening found in {found} of {of} pictures).")
    elif of:
        saw.append(f"View: NOT clear (opening found in {found} of {of} pictures).")
    else:
        saw.append("View: no pictures of this pass.")
    if m.get("unfinished"):
        saw.append("The recorder had not finished this recording when it was read.")

    out = {"pass_no": k, "passes": n, "last": last, "spot": spot, "saw": saw, "centre": e,
           "step": (0.0, 0.0), "total": total, "angle_from": job["angle"], "angle_to": job["angle"],
           "unclog": False, "changes": False, "wants": "", "why": "", "warn": "", "ink": "",
           "history": history, "known_changes": known, "recording": m.get("path"), "seconds": m.get("seconds")}

    # ---- warnings: the pump pushes ink whether or not it arrives ----
    if spot == NONE:
        out["warn"] = ("No ink seen on this pass, but the pump pushed all the same. Do not simply continue: "
                       "check the brush.")
    elif spot == UNKNOWN:
        out["warn"] = ("Ink could not be confirmed on this pass, and the pump keeps pushing. Look at the sample "
                       "before you continue.")
    elif spot == FAINT:
        out["warn"] = "The wet spot is weak. Watch the next pass."
    if last:
        out["wants"] = "Nothing: this was the last pass."
        out["why"] = "The job is finished."
        out["ink"] = ink_line(job.get("ink"), spot, k, True)
        return out

    # ---- path centre ----
    plan = plan_shift(None if doubt else e, total, cfg, fits)
    whys = []
    wants = []
    if plan["step"] != (0.0, 0.0):
        out["step"], out["total"] = plan["step"], plan["total"]
        wants.append(f"shift the next pass {direction_words(*plan['step'])}")
        lim = ("; " + " and ".join(x if i == 0 else x.replace("limited to ", "", 1)
                                   for i, x in enumerate(plan["limited"]))) if plan["limited"] else ""
        cap = "" if any("in total" in x for x in plan["limited"]) else f" (limit {cfg['max_total_mm']:g} mm)"
        whys.append(f"{plan['why'][0].upper()}{plan['why'][1:]}{lim}. Path centre then "
                    f"{_total_words(plan['total'])}{cap}.")
    else:
        why = "the centre reading is not sure enough (see above)" if (doubt and e is not None) else plan["why"]
        whys.append(f"Path not moved: {why}. " + ("No shift is in use." if math.hypot(*total) < 0.005 else
                                                   f"The path centre stays {_total_words(total)}."))

    # ---- trigger angle / Unclog, by the lab's rules ----
    adv = advise_angle(history, cfg)
    if adv["action"] in ("raise", "lower") and adv["to"] is not None and adv["to"] != job["angle"]:
        out["angle_to"] = adv["to"]
        wants.append(f"{adv['action']} the trigger angle from {job['angle']:g} to {adv['to']:g} degrees")
    elif adv["action"] == "unclog":
        out["unclog"] = True
        out["angle_to"] = adv["to"] if adv["to"] is not None else job["angle"]
        wants = [w.replace("shift the next pass", "shift it") for w in wants]
        wants.insert(0, "run Unclog before the next pass" + (f", then spray at {out['angle_to']:g} degrees"
                                                             if out["angle_to"] != job["angle"] else ""))
    whys.append(adv["why"])
    out["changes"] = bool(wants)
    if wants:
        text = " and ".join(wants)
        out["wants"] = text[0].upper() + text[1:] + "."
    else:
        out["wants"] = "No change: run the next pass like this one."
    out["why"] = " ".join(whys)
    out["ink"] = ink_line(job.get("ink"), spot, k, False, out["unclog"])
    return out


def centre_doubt(m, cfg):
    """Why a centre reading is shown but not acted on, or "" when it may be
    used. The tracker was taught on pictures of one kind of plate, and the
    circle finder alone is coarse, so the path is moved only when the two
    agree."""
    how, cc = m.get("how"), m.get("cross_check_mm")
    if how == "circle finder":
        if not cfg["circle_finder_may_shift"]:
            return "only the circle finder found the opening (alone it is too coarse)"
        return ""
    if how == "tracker" and cfg["require_cross_check"]:
        if cc is None:
            return "the circle finder could not confirm the tracker"
        if cc > cfg["cross_check_mm"]:
            return f"tracker and circle finder are {cc:.2f} mm apart (limit {cfg['cross_check_mm']:g} mm)"
    return ""


def _total_words(total):
    if math.hypot(*total) < 0.005:
        return "where the job started (no shift)"
    return f"X {total[0]:+.2f}, Y {total[1]:+.2f} mm from the job's start"


def proposal_lines(p):
    """The card as (kind, text) rows; kind is 'head', 'saw', 'wants', 'why',
    'warn' or 'ink'. Also what is written to the log file."""
    rows = [("head", f"After pass {p['pass_no']} of {p['passes']}")]
    if p["warn"]:
        rows.append(("warn", p["warn"]))        # first, so that it is never below the edge of the card
    if p.get("ink"):
        rows.append(("ink", p["ink"]))          # then the ink: every pass spends some
    rows += [("saw", t) for t in p["saw"]]
    rows.append(("wants", p["wants"]))
    rows.append(("why", p["why"]))
    return rows


def split_passes(paths, dwells_per_pass):
    """The job's path list cut into its passes. The "DWELL" that separates
    two passes is dropped (the wait for the answer replaces it); a DWELL
    inside a pass stays."""
    passes, cur, dwells = [], [], 0
    for p in paths:
        if p == "DWELL":
            dwells += 1
            if dwells % dwells_per_pass == 0:
                passes.append(cur)
                cur = []
                continue
        cur.append(p)
    passes.append(cur)
    return passes


def shifted_paths(paths, dx, dy):
    """A copy of one pass with every point moved by (dx, dy) mm. The
    originals and the saved work home are left alone."""
    return [p if p == "DWELL" else [(q[0] + dx, q[1] + dy) for q in p] for p in paths]


def match_recording(root, t_from, t_to, slack, run_log_path=None, gcode=None):
    """The recording folder of the pass that ran between t_from and t_to.
    First choice: the one whose meta.json names this pass's run-log file;
    then the newest one that started in the time window, preferring the one
    whose job.gcode is the file that was sent. Returns (path or None, words)."""
    root_x = os.path.expanduser(root)
    if not os.path.isdir(root_x):
        return None, f"the recordings folder {root} does not exist (set it on the AI tab)"
    recs = list_recordings(root_x)
    if run_log_path:
        want = os.path.join(os.path.basename(os.path.dirname(run_log_path)), os.path.basename(run_log_path))
        for t, p in recs[:12]:
            try:
                with open(os.path.join(p, "meta.json"), "r", encoding="utf-8") as f:
                    named = str(json.load(f).get("spray_log_run_file") or "").replace("\\", "/")
            except (OSError, ValueError, AttributeError):
                continue
            if named and os.path.join(*named.split("/")[-2:]) == want:
                return p, ""
    near = [p for t, p in recs if t_from - slack <= t <= t_to + slack]
    if gcode is not None:
        for p in near:
            try:
                with open(os.path.join(p, "job.gcode"), "r", encoding="utf-8", errors="replace") as f:
                    if same_gcode(f.read(), gcode):
                        return p, ""
            except OSError:
                continue
    if near:
        return near[0], ""
    span = f"{datetime.fromtimestamp(t_from):%H:%M:%S} and {datetime.fromtimestamp(t_to):%H:%M:%S}"
    return None, f"no recording that started between {span} was found in {root} (is the recorder running?)"


def no_reading(why):
    """A measurement that says only why there is none."""
    return {"path": None, "centre": None, "centre_why": why, "centre_se": None, "spot": None, "spot_why": why,
            "view_clear": False, "pictures": (0, 0), "angle": None, "how": "", "tip_shift": None,
            "fit_rms_px": None, "start_delay_s": None, "cross_check_mm": None, "per_layer": [], "seconds": 0.0}


def readiness(cfg):
    """What is missing for a reading, as plain lines (empty = ready)."""
    out = []
    if MISSING:
        return [MISSING]
    if not os.path.isdir(os.path.expanduser(cfg["recordings_dir"])):
        out.append(f"Recordings folder not found: {cfg['recordings_dir']}")
    if not os.path.isfile(CALIBRATION_FILE):
        out.append("No nozzle-tip reference yet (ai_calibration.npz): the centre and the wet spot will read "
                   "\"can't tell\". See the README, first-run steps.")
    if not os.path.isfile(TRACKER_FILE):
        out.append("ai_tracker.onnx is missing: the circle finder is used and the path is never moved.")
    return out


# =========================
# THE CONTROLLER (GUI side: everything here runs on the Tk thread, except
# _measure_thread, which never touches the GUI or the machine)
# =========================
REASON_WORDS = {"user_stop": "Stop Print was pressed", "emergency_stop": "E-STOP was pressed",
                "external_cancel": "the job was cancelled", "error": "the machine reported an error or the connection was lost"}


class _Host:
    """The names of sprayer_controller.py (its module globals), read and
    written as attributes."""

    def __init__(self, g):
        object.__setattr__(self, "_g", g)

    def __getattr__(self, k):
        try:
            return self._g[k]
        except KeyError:
            raise AttributeError(k)

    def __setattr__(self, k, v):
        self._g[k] = v


class Controller:
    def __init__(self, host_globals, tab):
        self.H = _Host(host_globals)
        self.tab = tab
        self.cfg, self.cfg_note = load_settings()
        self.available = MISSING is None
        self.job = None            # the job being run pass by pass, or None
        self.phase = "idle"        # idle, starting, pass, reading, proposal, deciding, delay, unclog_starting, unclog
        self.token = 0             # raised whenever a job ends: late answers of the measuring thread are dropped
        self.passthrough = False   # True while this file calls the host's own start_print()
        self.pending = None        # the proposal on the card
        self.restore = None        # what is still to be put back after a job
        self.events = queue.Queue()
        self.records = []
        self._tools = None         # (tracker, calibration), loaded by the measuring thread
        self._tools_lock = threading.Lock()
        self._build_panel()
        self.H.subscribe_run_finished(self._guard(self._on_run_finished, "the end of a run"))
        self.H.machine_state.subscribe(self._guard(self._on_machine_state, "a machine state change"))
        self.H.root.after(200, self._tick)

    # ---------- panel ----------
    def _build_panel(self):
        H, ctk, tab = self.H, self.H.ctk, self.tab
        small = ctk.CTkFont(size=12)
        tab.grid_columnconfigure(1, weight=1)
        ctk.CTkLabel(tab, text="AI controller (optional)", font=ctk.CTkFont(size=12, weight="bold"),
                     text_color=("black", "white")).grid(row=0, column=0, padx=(4, 10), sticky="w")
        ctk.CTkFrame(tab, height=1, fg_color=("black", "white")).grid(row=0, column=1, padx=(0, 5), pady=(4, 0), sticky="ew")

        top = ctk.CTkFrame(tab, fg_color="transparent")
        top.grid(row=1, column=0, columnspan=2, padx=10, pady=(2, 0), sticky="ew")
        self.switch_var = ctk.BooleanVar(value=False)       # off at every start
        self.switch = ctk.CTkSwitch(top, text="Run jobs one pass at a time, with a proposal after each pass",
                                    font=small, variable=self.switch_var, command=self._guard(self._on_switch, "the switch"))
        self.switch.grid(row=0, column=0, sticky="w")
        self.status_var = ctk.StringVar(value="")
        self.status = ctk.CTkLabel(tab, textvariable=self.status_var, font=small, wraplength=380, justify="left",
                                   anchor="nw", height=34)       # two lines; longer texts go to the card and the log
        self.status.grid(row=2, column=0, columnspan=2, padx=10, pady=(0, 2), sticky="ew")
        self.status.grid_propagate(False)

        card = ctk.CTkFrame(tab, border_width=1, border_color="gray40", fg_color="gray14")
        card.grid(row=3, column=0, columnspan=2, padx=6, pady=(0, 2), sticky="ew")
        card.grid_columnconfigure(0, weight=1)
        self.card = ctk.CTkTextbox(card, width=392, height=252, wrap="word", font=small, fg_color="gray14",
                                   activate_scrollbars=True)
        self.card.grid(row=0, column=0, padx=4, pady=(4, 0), sticky="ew")
        for tag, colour in (("head", "#ffffff"), ("saw", "#d8d8d8"), ("wants", "#7fd1ff"), ("why", "#b9b9b9"),
                            ("warn", "#ffb347"), ("ink", "#c9a6ff"), ("label", "#8f8f8f")):
            self.card.tag_config(tag, foreground=colour)
        buttons = ctk.CTkFrame(card, fg_color="transparent")
        buttons.grid(row=1, column=0, padx=4, pady=(2, 4), sticky="ew")
        self.approve_button = ctk.CTkButton(buttons, text="Approve", width=150, height=28, font=small,
                                            command=self._guard(self._on_approve, "Approve"))
        self.approve_button.grid(row=0, column=0, padx=(0, 4))
        self.unchanged_button = ctk.CTkButton(buttons, text="Run unchanged", width=150, height=28, font=small,
                                              fg_color="#2e6b8a", hover_color="#1f4d63",
                                              command=self._guard(self._on_unchanged, "Run unchanged"))
        self.unchanged_button.grid(row=0, column=1, padx=(0, 4))
        self.stop_button = ctk.CTkButton(buttons, text="Stop job", width=78, height=28, font=small,
                                         fg_color="#555555", hover_color="#3d3d3d",
                                         command=self._guard(self._on_stop, "Stop job"))
        self.stop_button.grid(row=0, column=2)
        self._rows = []
        self._button_look = {b: (b.cget("fg_color"), b.cget("hover_color"))
                             for b in (self.approve_button, self.unchanged_button)}
        self._plain_look = ("#555555", "#3d3d3d")        # the grey of Stop job

        ctk.CTkLabel(tab, text="Past proposals and what was chosen (newest first):", font=ctk.CTkFont(size=11),
                     anchor="w").grid(row=4, column=0, columnspan=2, padx=10, sticky="w")
        self.history = ctk.CTkTextbox(tab, width=400, height=44, wrap="word", font=ctk.CTkFont(size=11))
        self.history.grid(row=5, column=0, columnspan=2, padx=6, pady=(0, 2), sticky="ew")
        self.history.configure(state="disabled")

        folder = ctk.CTkFrame(tab, fg_color="transparent")
        folder.grid(row=6, column=0, columnspan=2, padx=6, sticky="ew")
        ctk.CTkLabel(folder, text="Recordings:", font=ctk.CTkFont(size=11)).grid(row=0, column=0, padx=(4, 4))
        self.folder_tb = ctk.CTkEntry(folder, width=255, height=24, font=ctk.CTkFont(size=11))
        self.folder_tb.insert(0, str(self.cfg["recordings_dir"]))
        self.folder_tb.grid(row=0, column=1, padx=(0, 4))
        ctk.CTkButton(folder, text="Set", width=50, height=24, font=ctk.CTkFont(size=11),
                      command=self._guard(self._on_set_folder, "Set")).grid(row=0, column=2)

        self._set_buttons()
        if not self.available:
            self.switch.configure(state="disabled")
            self._status("Not available (see below). Jobs run exactly as before.", warn=True)
            self.H.logger.warning(f"[AI] Not available: {MISSING}")
            self._card_rows([("warn", MISSING), ("label", "Everything else works as before.")])
        else:
            self._status("Off. Jobs run exactly as before." + (f"  ({self.cfg_note})" if self.cfg_note else ""))
            self._card_rows([("label", "Switch it on to get a proposal after every pass. Nothing is ever sent to the "
                                       "machine without a button press.")])

    def _status(self, text, warn=False, log=True):
        self.status_var.set(text if len(text) <= 118 else text[:115].rstrip() + "...")
        try:
            self.status.configure(text_color="#ffb347" if warn else ("black", "white"))
        except Exception:
            pass
        if log:
            (self.H.logger.warning if warn else self.H.logger.info)(f"[AI] {text}")

    def _card_rows(self, rows):
        names = {"saw": "SAW  ", "wants": "WANTS  ", "why": "WHY  ", "warn": "WARNING  ", "ink": "INK  "}
        self._rows = list(rows)
        box = self.card
        box.configure(state="normal")
        box.delete("1.0", "end")
        before = None
        for i, (kind, text) in enumerate(rows):
            if kind in names:
                box.insert("end", names[kind] if kind != before else "- ", "label")
            box.insert("end", text + ("\n" if i < len(rows) - 1 else ""), kind)
            before = kind
        box.configure(state="disabled")
        box.see("1.0")

    def _set_buttons(self, approve=None, unchanged=None, stop=False, plain=False):
        """Button texts; None = greyed out. plain=True gives Approve and Run
        unchanged the grey of Stop job: after a pass with no ink seen, or one
        that could not be judged, no button that spends ink may look like the
        one to press."""
        for button, text, idle in ((self.approve_button, approve, "Approve"),
                                   (self.unchanged_button, unchanged, "Run unchanged")):
            fg, hover = self._plain_look if plain else self._button_look[button]
            button.configure(text=text or idle, state="normal" if text else "disabled", fg_color=fg, hover_color=hover)
        self.stop_button.configure(state="normal" if stop else "disabled")

    def _remember(self, text):
        """One line into the list on the panel, the GUI log and the day's ai_controller.log."""
        stamp = datetime.now()
        self.records.insert(0, f"{stamp:%H:%M:%S}  {text}")
        del self.records[200:]
        try:
            self.history.configure(state="normal")
            self.history.delete("1.0", "end")
            self.history.insert("end", "\n".join(self.records))
            self.history.configure(state="disabled")
        except Exception:
            pass
        self._to_file(text, stamp)

    def _to_file(self, text, stamp=None):
        stamp = stamp or datetime.now()
        try:
            day = os.path.join(self.H.SPRAY_LOG_DIR, stamp.strftime("%Y-%m-%d"))
            os.makedirs(day, exist_ok=True)
            with open(os.path.join(day, "ai_controller.log"), "a", encoding="utf-8") as f:
                f.write(f"{stamp:%Y-%m-%d %H:%M:%S}  {text}\n")
        except Exception:
            pass     # a full disk must not stop a job

    def _show_tab(self):
        try:
            self.H.main_tabview.set("Control")
            self.H.tabview.set("AI")
        except Exception:
            pass

    def _guard(self, fn, what):
        """Nothing in this file may ever raise into the host's own code."""
        def run(*a, **k):
            try:
                return fn(*a, **k)
            except Exception:
                self._fail(what)
        return run

    def _fail(self, what):
        try:
            self.H.logger.exception(f"[AI] error while handling {what}")
        except Exception:
            pass
        try:
            if self.job is not None:
                self._end_job(f"the AI controller hit an error while handling {what}")
            self.switch_var.set(False)
            self._status("The AI controller hit an error and switched itself off. Jobs run exactly as before. "
                         "(Details are in the log.)", warn=True)
        except Exception:
            self.job, self.phase = None, "idle"

    def enabled(self):
        return self.available and bool(self.switch_var.get())

    # ---------- switch and settings ----------
    def _on_switch(self):
        if self.job is not None:           # cannot be reached (the switch is greyed out during a job)
            self.switch_var.set(True)
            return
        if not self.enabled():
            self._status("Off. Jobs run exactly as before.")
            return
        self.cfg, self.cfg_note = load_settings()
        missing = readiness(self.cfg)
        self._status("On, but not everything is ready (see below). Start Print sends the job one pass at a time."
                     if missing else
                     "On. Start Print sends the job one pass at a time, with a proposal here after each pass.",
                     warn=bool(missing))
        for line in missing:
            self.H.logger.warning(f"[AI] {line}")
        self._card_rows([("label", "No proposal yet. After each pass this card shows what was seen, what is proposed "
                                   "for the next pass and why. Nothing is sent until you press a button.")]
                        + [("warn", line) for line in missing])

    def _on_set_folder(self):
        value = self.folder_tb.get().strip()
        if not value:
            return
        found = os.path.isdir(os.path.expanduser(value))
        try:
            save_setting("recordings_dir", value)
        except OSError as e:
            self._status(f"Could not save the recordings folder ({e}).", warn=True)
            return
        self.cfg["recordings_dir"] = value
        n = len(list_recordings(value)) if found else 0
        self._status(f"Recordings folder set: {value} ({n} recording(s) in its newest days)." if found
                     else f"Recordings folder saved, but it does not exist: {value}", warn=not found)

    # ---------- start ----------
    def intercept_start(self):
        """Called first thing by the host's start_print(). False = not for
        the AI controller: the host carries on exactly as before."""
        if self.passthrough or not self.enabled():
            return False
        try:
            if self.job is not None:
                self._status("A job is being run pass by pass: use the buttons on the AI tab.", warn=True)
                self._show_tab()
            else:
                self._begin_job()
        except Exception:
            self._fail("Start Print")
        return True

    def _dialog_open(self):
        """True while one of the host's question boxes is open (on the Pi they hold the input grab)."""
        try:
            return bool(self.H.root.grab_current())
        except Exception:
            return False

    def _machine_idle(self):
        H = self.H
        return H.machine_state.state == H.MachineState.IDLE and not H._job_active() and not H._run_active

    def _begin_job(self):
        H = self.H
        if not self._machine_idle():
            self._status("The machine is not idle; nothing was started.", warn=True)
            return
        if not H._validate_recorded_settings() or not H.regenerate_if_stale():
            return
        if H.path_file == "":
            H.logger.warning("No path generated; cannot start print.")
            return
        n = max(1, int(H.NUM_PASSES))
        passes = split_passes(list(H.original_paths), H._dwells_per_pass(H.original_paths))
        if len(passes) != n or any(not any(p != "DWELL" for p in ps) for ps in passes):
            self._status(f"This path could not be split into its {n} passes, so nothing was started. Switch the "
                         "AI controller off to run it as usual.", warn=True)
            return
        self.cfg, self.cfg_note = load_settings()
        self.token += 1
        self.restore = None
        angle = H.get_servo_angle()
        self.job = {"passes": passes, "n": n, "k": 1, "done": 0, "total": (0.0, 0.0), "angle": angle, "angle0": angle,
                    "snapshot": H._current_gen_snapshot(), "snapshot0": H._current_gen_snapshot(),
                    "history": [], "known": [], "unclog_before": False, "last_end": None,
                    "t_request": 0.0, "gcode": "", "run_log": None,
                    # ink: mL pushed in the finished passes (None = not known), mL of the pass file now sent,
                    # and whether that pass has begun and not finished
                    "ink_used": 0.0, "ink_pass": None, "ink_open": False}
        self.pending = None
        self.switch.configure(state="disabled")
        self._set_buttons()
        self._remember(f"JOB STARTED: {n} pass(es), sent as one job per pass. Trigger angle {angle:g} degrees.")
        self._card_rows([("label", f"Pass 1 of {n} is running. The proposal for the next pass appears here when it "
                                   "is done.")])
        self._start_pass()

    def _start_pass(self):
        H, job = self.H, self.job
        k, n = job["k"], job["n"]
        if not self._machine_idle():
            return self._end_job(f"pass {k} was not sent: the machine is not idle")
        if H._current_gen_snapshot() != job["snapshot"]:
            return self._end_job(f"a setting was changed while the job waited, so pass {k} was not sent. "
                                 "Press Start Print to begin again")
        paths = shifted_paths(job["passes"][k - 1], *job["total"])
        off = H._path_off_bed(paths)
        if off:
            return self._end_job(f"pass {k} would leave the bed ({off}); it was not sent")
        if not self._write_pass(paths):
            return self._end_job(f"the file of pass {k} could not be written")
        # the host's Start must send this file, not write the whole job over it
        H._last_generated_params = H._current_gen_snapshot()
        try:
            H.path_viewer.set_planned_path(H._segments_from_paths(paths))
            H.path_viewer.attach_byte_offsets(H._path_segment_index)
            H.path_viewer.redraw_full()
        except Exception:
            H.logger.debug("[AI] preview not updated", exc_info=True)
        with open(H.path_file, "r", encoding="utf-8", errors="replace") as f:
            job["gcode"] = f.read()
        job["ink_pass"], job["ink_open"] = self._file_ink_ml(job["gcode"]), False
        job["t_request"] = time.time()
        job["run_log"] = None
        self.phase = "starting"
        self._status(f"Pass {k} of {n}: sending it now (path centre {_total_words(job['total'])}, "
                     f"trigger {job['angle']:g} degrees).")
        self.passthrough = True
        try:
            H.start_print()      # the host's own upload-and-start, unchanged
        finally:
            self.passthrough = False

    def _write_pass(self, paths):
        """Writes the job file for ONE pass with the host's own, unchanged
        write_gcode(): its start (trigger and air off, homing, pump set-up,
        pump position zeroed with G92 Z0), the pass, and its end (trigger and
        air off, back to machine home). The pump amounts of the pass are the
        same as in the whole job, because the host works them out per pass."""
        H = self.H
        passes_setting = H.NUM_PASSES
        H.NUM_PASSES = 1        # this file holds ONE pass: a pause inside it is not a pass boundary
        try:
            return bool(H.write_gcode(H.path_file, paths))
        finally:
            H.NUM_PASSES = passes_setting

    # ---------- ink: what the pump pushes ----------
    def _pump_on(self):
        try:
            return bool(self.H.PUMP_ENABLED_VAR.get())
        except Exception:
            return True

    def _file_ink_ml(self, text):
        """mL the pump pushes in a job file: the pump (Z) moves written in
        it, with the host's syringe setting. None when it cannot be worked out."""
        try:
            if not self._pump_on():
                return 0.0
            return gcode_pump_mm(text) / self.H.pump_params()["mm_per_ml"]
        except Exception:
            self.H.logger.debug("[AI] ink of a file not worked out", exc_info=True)
            return None

    def _pass_ink_ml(self, paths):
        """mL the pump would push in ONE pass with these paths, from the
        host's own pump calculation (the one write_gcode() uses), in either
        pump mode. None when it cannot be worked out."""
        H = self.H
        try:
            if not self._pump_on():
                return 0.0
            pp = H.pump_params()
            passes_setting = H.NUM_PASSES
            H.NUM_PASSES = 1        # as in _write_pass(): these paths are one pass
            try:
                plan = H.pump_ratios_per_pass(paths, pp)
            finally:
                H.NUM_PASSES = passes_setting
            return sum(abs(q["k"]) * q["length_mm"] for q in plan) / pp["mm_per_ml"]
        except Exception:
            H.logger.debug("[AI] ink of a pass not worked out", exc_info=True)
            return None

    def _unclog_ink_ml(self):
        """mL the pump would push during Unclog with its present settings:
        the host's own writer makes the file (in the temporary folder, removed
        again) and its pump moves are counted. None when that cannot be done."""
        H = self.H
        try:
            raw = H.unclog_angle_tb.get().strip()
            angle = H.get_servo_angle() if raw == "" else int(raw)
            wiggle = int(H.unclog_wiggle_tb.get().strip() or 0)
            duration = float(H.unclog_time_tb.get().strip())
            fd, tmp = tempfile.mkstemp(prefix="ai_unclog_", suffix=".gcode")
            os.close(fd)
            try:
                H.write_unclog_gcode(tmp, angle, wiggle, duration)
                with open(tmp, "r", encoding="utf-8", errors="replace") as f:
                    text = f.read()
            finally:
                os.remove(tmp)
            return self._file_ink_ml(text)
        except Exception:
            H.logger.debug("[AI] ink of Unclog not worked out", exc_info=True)
            return None

    def _count_unclog_ink(self):
        """After an Unclog run: what the file the host sent for it pushed
        (mL), added to the job's ink. None when the file cannot be read."""
        H, job = self.H, self.job
        try:
            path = os.path.join(os.path.dirname(os.path.abspath(H.__file__)), H.UNCLOG_GCODE)
            with open(path, "r", encoding="utf-8", errors="replace") as f:
                u = self._file_ink_ml(f.read())
        except Exception:
            u = None
        job["ink_used"] = None if u is None or job["ink_used"] is None else job["ink_used"] + u
        return u

    def _ink(self):
        """The job's ink so far and what the next pass would push, for ink_line()."""
        job = self.job
        k = job["done"]
        return {"pump": self._pump_on(), "used_ml": job["ink_used"], "this_ml": job["ink_pass"],
                "next_ml": self._pass_ink_ml(job["passes"][k]) if k < job["n"] else None,
                "unclog_ml": self._unclog_ink_ml}

    def _ink_at_end(self, job, cut):
        """The job's ink when it ends, for ink_summary(). cut = a pass had begun and did not finish."""
        try:
            first = job["done"] + (1 if cut else 0)
            rest = [self._pass_ink_ml(ps) for ps in job["passes"][first:]]
            return {"pump": self._pump_on(), "used_ml": job["ink_used"], "cut": cut, "cut_ml": job["ink_pass"],
                    "rest_ml": None if any(r is None for r in rest) else sum(rest)}
        except Exception:
            return None

    def _pass_started(self):
        H, job = self.H, self.job
        self.phase = "pass"
        job["ink_open"] = True
        note = (f"AI controller: pass {job['k']} of {job['n']}, path centre {_total_words(job['total'])}, "
                f"trigger {job['angle']:g} deg")
        try:
            rec = H._current_run_record
            rec.num_passes = 1                       # this run's file holds one pass
            rec.comments = H.merge_comment(rec.comments, note)
            job["run_log"] = H._current_run_log_path
            if job["run_log"]:
                H.write_run_record_row(job["run_log"], asdict(rec))
        except Exception:
            H.logger.debug("[AI] run record not annotated", exc_info=True)
        self._status(f"Pass {job['k']} of {job['n']} is running. Stop Print, Pause and E-STOP work as always.")

    # ---------- the host tells us a run ended ----------
    def _on_run_finished(self, record):
        job = self.job
        if job is None:
            return
        reason = record.get("reason")
        if record.get("unclog"):
            if self.phase in ("unclog", "unclog_starting"):
                if reason == "completed":
                    self._after_unclog()
                else:
                    self._end_job(f"Unclog ended early ({REASON_WORDS.get(reason, reason)})")
            else:
                job["unclog_before"] = True
                self._count_unclog_ink()
                self._remember("Unclog was run by hand while the job waited.")
            return
        if self.phase in ("starting", "pass"):
            job["ink_open"] = True       # a run ended: its pass had begun, even if the clock had not seen it yet
            if reason == "completed":
                self._pass_done()
            else:
                self._end_job(f"pass {job['k']} ended early ({REASON_WORDS.get(reason, reason)})")
        else:
            self._remember("Another job ran on the machine while this one waited.")

    def _on_machine_state(self, state):
        if self.job is None:
            return
        MS = self.H.MachineState
        words = {MS.ESTOPPED: "E-STOP was pressed", MS.ERROR: "the machine reported an error",
                 MS.DISCONNECTED: "the connection to the machine was lost"}
        if state in words:
            self._end_job(f"{words[state]}: the job ends here and nothing more is sent")

    def _pass_done(self):
        job = self.job
        job["done"] = job["k"]
        job["last_end"] = time.time()
        job["ink_open"] = False
        job["ink_used"] = (None if job["ink_used"] is None or job["ink_pass"] is None
                           else job["ink_used"] + job["ink_pass"])
        self.phase = "reading"
        self._status(f"Pass {job['k']} of {job['n']} is done. Looking for its recording...")
        args = {"k": job["k"], "t_from": job["t_request"], "t_to": job["last_end"], "gcode": job["gcode"],
                "run_log": job["run_log"], "cfg": json.loads(json.dumps(self.cfg))}
        threading.Thread(target=self._measure_thread, args=(self.token, args), daemon=True,
                         name="ai-measure").start()

    def _measure_thread(self, token, a):
        """Off the GUI thread: waits for the recorder to finish the folder of
        this pass, then measures it. Talks to the GUI only through the queue."""
        cfg = a["cfg"]
        try:
            deadline = a["t_to"] + float(cfg["recording_wait_s"])
            while True:
                path, words = match_recording(cfg["recordings_dir"], a["t_from"], a["t_to"],
                                              float(cfg["recording_slack_s"]), a["run_log"], a["gcode"])
                done = path is not None and recording_finished(path)
                if done or time.time() >= deadline or self.token != token:
                    break
                time.sleep(0.5)
            if self.token != token:
                return
            if path is None:
                m = no_reading(words)
            else:
                self.events.put((token, "status", f"Pass {a['k']}: reading the pictures in "
                                                  f"{os.path.basename(os.path.dirname(path))}/{os.path.basename(path)}..."))
                with self._tools_lock:
                    if self._tools is None:
                        self._tools = (Tracker(), load_calibration())
                    tracker, cal = self._tools
                m = measure_recording(path, cfg, cal, tracker, expect_gcode=a["gcode"])
                if not done:
                    m["unfinished"] = True
        except Exception as e:      # a reading must never take the job down
            m = no_reading(f"the measurement failed ({e.__class__.__name__}: {e})")
        self.events.put((token, "done", m))

    # ---------- the proposal ----------
    def _show_proposal(self, m):
        H, job = self.H, self.job
        k, n = job["k"], job["n"]
        nxt = job["passes"][k] if k < n else None
        fits = (lambda tx, ty: H._path_off_bed(shifted_paths(nxt, tx, ty))) if nxt is not None else None
        p = build_proposal(m, {"pass_no": k, "passes": n, "total": job["total"], "angle": job["angle"],
                               "history": job["history"], "known_changes": job["known"],
                               "unclog_before": job["unclog_before"], "ink": self._ink()}, self.cfg, fits)
        job["history"], job["known"], job["unclog_before"] = p["history"], p["known_changes"], False
        self.pending = p
        rows = proposal_lines(p)
        self._card_rows(rows)
        for kind, text in rows:
            self._to_file(f"   pass {k}/{n} {kind.upper():5s} {text}")
        if m.get("path"):
            self._to_file(f"   pass {k}/{n} recording {m['path']}  ({m.get('seconds', 0):.1f} s to read)")
        self._show_tab()
        if p["last"]:
            self._remember(f"Pass {k}/{n}: wet spot {SPOT_WORDS[p['spot']]}. Last pass.")
            return self._end_job(f"all {n} pass(es) were run", keep_card=True, ok=True)
        self.phase = "proposal"
        approve = None
        if p["changes"]:
            approve = "Approve: run Unclog" if p["unclog"] else f"Approve, run pass {k + 1}"
        self._set_buttons(approve=approve, unchanged=f"Run pass {k + 1} unchanged", stop=True,
                          plain=p["spot"] in (NONE, UNKNOWN))
        self._status(f"Pass {k} of {n} is done. The proposal for pass {k + 1} waits for your answer; nothing is "
                     "sent until you press a button.", warn=bool(p["warn"]))

    def _answer_allowed(self):
        """A button on the card counts only while its proposal waits and the machine is idle."""
        if self.job is None or self.phase != "proposal" or self.pending is None:
            return False        # second click of a double click, or nothing is waiting
        if not self._machine_idle():
            self._status(f"The machine is not idle ({self.H.machine_state.state.value}), so nothing was sent. "
                         "Press the button again when it is idle.", warn=True)
            return False
        return True

    def _on_approve(self):
        if not self._answer_allowed():
            return
        p, job = self.pending, self.job
        self.phase = "deciding"
        self._set_buttons()
        if p.get("after_unclog"):
            self._remember(f"After Unclog: YOU CHOSE to run pass {job['k'] + 1}.")
            return self._next_pass()
        job["total"] = p["total"]
        if p["angle_to"] != job["angle"]:
            self._set_angle(p["angle_to"])
        self._remember(f"Pass {p['pass_no']}/{p['passes']}: wet spot {SPOT_WORDS[p['spot']]}. Proposed: {p['wants']} "
                       f"YOU CHOSE: APPROVE.")
        if p["unclog"]:
            self._start_unclog()
        else:
            self._next_pass()

    def _on_unchanged(self):
        if not self._answer_allowed() or self.pending.get("after_unclog"):
            return
        p = self.pending
        self.phase = "deciding"
        self._set_buttons()
        self._remember(f"Pass {p['pass_no']}/{p['passes']}: wet spot {SPOT_WORDS[p['spot']]}. Proposed: {p['wants']} "
                       f"YOU CHOSE: RUN UNCHANGED.")
        self._next_pass()

    def _on_stop(self):
        if self.job is None or self.phase not in ("proposal", "delay"):
            return
        p, job = self.pending, self.job
        if self.phase == "proposal" and p is not None and not p.get("after_unclog"):
            self._remember(f"Pass {p['pass_no']}/{p['passes']}: wet spot {SPOT_WORDS[p['spot']]}. Proposed: {p['wants']} "
                           f"YOU CHOSE: STOP.")
        self._end_job(f"you stopped it after pass {job['done']}; the remaining {job['n'] - job['done']} pass(es) "
                      "were not run", keep_card=True)

    def _set_angle(self, to):
        H, job = self.H, self.job
        H.servoDegreetb.delete(0, "end")
        H.servoDegreetb.insert(0, str(int(round(to))))
        job["angle"] = H.get_servo_angle()
        job["snapshot"] = H._current_gen_snapshot()     # our own change is not "the user changed a setting"

    def _next_pass(self):
        job = self.job
        job["k"] = job["done"] + 1
        wait = float(self.H.PASS_DELAY_S) - (time.time() - (job["last_end"] or 0.0))
        if wait > 0.2:
            self.phase = "delay"
            job["delay_until"] = time.time() + wait
            self._set_buttons(stop=True)
            self._status(f"Pass {job['k']} of {job['n']} starts in {wait:.0f} s (the pass delay of the Additional tab).")
        else:
            self._start_pass()

    def _start_unclog(self):
        job = self.job
        self.phase = "unclog_starting"
        job["t_request"] = time.time()
        self._status("Starting the Unclog cycle (the same one as the Unclog button, with its settings).")
        self.H.start_unclog()

    def _after_unclog(self):
        job = self.job
        job["unclog_before"] = True
        job["last_end"] = time.time()
        k, n = job["done"], job["n"]
        pushed = self._count_unclog_ink()         # first: it adds to the job's ink
        ink = dict(self._ink(), unclog_ml=pushed)
        self.pending = {"after_unclog": True, "pass_no": k, "passes": n, "spot": UNKNOWN, "wants": "", "warn": "",
                        "ink": ink_after_unclog(ink, k)}
        self._card_rows([("head", f"Unclog finished (after pass {k} of {n})"),
                         ("ink", self.pending["ink"]),
                         ("wants", f"Run pass {k + 1} at {job['angle']:g} degrees, path centre "
                                   f"{_total_words(job['total'])}."),
                         ("why", "Unclog was run. The next pass shows whether the wet spot is back.")])
        self.phase = "proposal"
        self._set_buttons(approve=f"Run pass {k + 1}", stop=True, plain=True)   # the wet spot is not back yet
        self._remember("Unclog finished.")
        self._show_tab()
        self._status(f"Unclog finished. Pass {k + 1} waits for your answer.")

    # ---------- end ----------
    def _end_job(self, why, keep_card=False, ok=False):
        H, job = self.H, self.job
        if job is None:
            return
        cut = bool(job["ink_open"]) or (self.phase == "starting" and bool(H._run_active))
        ink = ink_summary(self._ink_at_end(job, cut), job["done"], job["n"])
        self.token += 1                      # anything still on its way is dropped
        self.job, self.phase = None, "idle"
        self._set_buttons()
        text = f"JOB ENDED: {why}. Passes run: {job['done']} of {job['n']}."
        if ink:
            text += f" Ink: {ink}"
        if math.hypot(*job["total"]) >= 0.005:
            text += " The path centre is back where the job started (the work home was never changed)."
        if job["angle"] != job["angle0"]:
            text += f" The trigger angle is now {job['angle']:g} degrees (it was {job['angle0']:g})."
        self._remember(text)
        self._status(f"Job ended: {why}. Passes run: {job['done']} of {job['n']}.", warn=not ok)
        if not keep_card:
            self._card_rows([("label", text)])
        elif ink and any(kind == "ink" for kind, _ in self._rows):
            self._card_rows([(kind, ink if kind == "ink" else row) for kind, row in self._rows])   # the job's total
        H._last_generated_params = None      # whatever happens next, a later Start writes the whole job afresh
        self.restore = {"snapshot": job["snapshot"], "until": time.time() + 60.0, "local": False}
        try:
            self.switch.configure(state="normal")
        except Exception:
            pass

    def _restore_step(self):
        """After a job: put the whole, unshifted job file back on disk and in
        OctoPrint (selected, not started), as it is after a normal job. Waits
        until no run is active; the upload only happens while idle."""
        H, r = self.H, self.restore
        if H._run_active or H._job_active():
            if time.time() > r["until"]:
                self.restore = None
            return
        if not r["local"]:
            r["local"] = True
            if H._current_gen_snapshot() != r["snapshot"] or H.path_file == "":
                self.restore = None          # settings changed: the next Start or Generate writes the file
                return
            if not H.write_gcode(H.path_file, H.original_paths):
                self.restore = None
                return
            H._last_generated_params = H._current_gen_snapshot()
            try:
                H.path_viewer.set_planned_path(H._segments_from_paths(H.original_paths))
                H.path_viewer.attach_byte_offsets(H._path_segment_index)
                H.path_viewer.redraw_full()
            except Exception:
                H.logger.debug("[AI] preview not restored", exc_info=True)
        if H.machine_state.state == H.MachineState.IDLE:
            self.restore = None
            H.octoprint_client.upload_file(
                os.path.abspath(H.path_file), select=True, print_now=False,
                on_success=lambda response: H.logger.info("[AI] The whole, unshifted job file is back in OctoPrint.")
                if response.status_code == 201 else H.logger.warning(f"[AI] OctoPrint did not take the job file back "
                                                                     f"({response.status_code}); Start Print sends it again."),
                on_error=lambda exc: H.logger.warning(f"[AI] The job file was not sent back to OctoPrint ({exc}); "
                                                      "Start Print sends it again."))
        elif time.time() > r["until"]:
            self.restore = None
            H.logger.info("[AI] The machine is not idle, so OctoPrint still holds the last pass's file. "
                          "Start Print sends the whole job again.")

    # ---------- clock ----------
    def _tick(self):
        try:
            self._tick_body()
        except Exception:
            self._fail("the timer")
        try:
            self.H.root.after(200, self._tick)
        except Exception:
            pass                             # the window is gone

    def _tick_body(self):
        H, job = self.H, self.job
        while True:
            try:
                token, kind, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if token != self.token or self.job is None:
                continue
            if kind == "status":
                self._status(payload)
            elif kind == "done" and self.phase == "reading":
                self._show_proposal(payload)
        job = self.job
        if job is not None:
            waited = time.time() - job["t_request"]
            if self.phase == "starting":
                if H._run_active and H._current_run_record is not None and not H._unclog_active:
                    self._pass_started()
                elif self._dialog_open():
                    job["t_request"] = time.time()      # the host is asking something (home switch): the clock waits
                elif waited > float(self.cfg["start_timeout_s"]):
                    self._end_job(f"pass {job['k']} did not start within {self.cfg['start_timeout_s']:g} s "
                                  "(the log box says why)")
            elif self.phase == "unclog_starting":
                if H._run_active and H._unclog_active:
                    self.phase = "unclog"
                    self._status("Unclog is running. Stop Print, Pause and E-STOP work as always.")
                elif waited > 30.0:
                    self.phase = "proposal"
                    p = self.pending or {}
                    self._set_buttons(approve="Approve: run Unclog" if p.get("unclog") else None,
                                      unchanged=f"Run pass {job['done'] + 1} unchanged", stop=True,
                                      plain=p.get("spot") in (NONE, UNKNOWN))
                    self._status("Unclog did not start (the log box says why). Choose again.", warn=True)
            elif self.phase == "delay" and time.time() >= job["delay_until"]:
                self._start_pass()
        elif self.restore is not None:
            self._restore_step()


_controller = None


def install(host_globals, tab):
    """Called once by sprayer_controller.py, just before its main loop:
    builds the panel on the given tab page and hooks into the run-finished
    and machine-state events. Returns the controller."""
    global _controller
    _controller = Controller(host_globals, tab)
    return _controller


def intercept_start():
    """First line of the host's start_print(). True = the AI controller has
    taken this Start (it sends the job one pass at a time). With the switch
    off this returns False at once and nothing else happens."""
    c = _controller
    if c is None:
        return False
    return c.intercept_start()


# =========================
# COMMAND LINE (no GUI, no machine)
# =========================
def calibrate(folder, out_path=None, cfg=None):
    """Makes ai_calibration.npz from one recording: the picture of the
    nozzle tip (so the landing place can follow the brush when it is put
    back slightly differently), and the landing place itself when the
    recording shows a clear wet spot."""
    cfg = cfg or load_settings()[0]
    out_path = out_path or CALIBRATION_FILE
    old = load_calibration(out_path)
    rec = Recording(folder, cfg)
    if rec.problem:
        return False, rec.problem
    Ls = sorted(set(int(v) for v in rec.layer) - {0})
    if not Ls or rec.gcode is None:
        return False, "the recording has no sprayed pass or no job.gcode"
    GL = gcode_layers(rec.gcode)
    A = np.array(cfg["map_px_per_mm"], float)
    tracker = Tracker() if cfg["use_tracker"] else None
    meds, shifts = [], []
    spot_found = []
    for L in Ls:
        rows = np.where(rec.layer == L)[0]
        keep, bgr = rec.pictures(rows)
        if len(keep) < cfg["min_pictures"]:
            continue
        grays = np.array([cv2.cvtColor(b, cv2.COLOR_BGR2GRAY) for b in bgr])
        t_rel = rec.t_cam[keep] - rec.t_cam[rows[0]]
        f = follow_opening(grays, t_rel, GL[(L - 1) % len(GL)]["pts"], A, cfg, tracker)
        if f["pos"] is None:
            continue
        sel = f["sel"]
        med = np.median(grays[sel], 0).astype(np.float32)
        meds.append(med)
        if old["tip"] is not None:
            sh, tq = tip_shift(med, old["tip"], cfg)
            if tq >= cfg["tip_match_min"]:
                shifts.append(sh)
    if not meds:
        return False, "the opening could not be followed in any pass of this recording"
    y0, y1, x0, x1 = cfg["tip_rect"]
    tip = np.median(meds, 0)[y0:y1, x0:x1].astype(np.float32)
    spot = np.array(old["spot"] or cfg["spot_px"], float)
    note = "landing place kept from the built-in value"
    if shifts:
        spot = spot + np.median(shifts, 0)        # the tip moved since the old reference: the landing place moves with it
        note = f"landing place moved with the nozzle tip by ({np.median(shifts, 0)[0]:+.1f}, {np.median(shifts, 0)[1]:+.1f}) px"
    np.savez(out_path, tip=tip, spot=spot)
    return True, f"wrote {os.path.basename(out_path)} from {len(meds)} pass(es); {note}"


def describe(m, cfg):
    """One recording's measurement as a few plain lines (command line)."""
    lines = []
    if m["centre"] is not None:
        ex, ey = m["centre"]
        lines.append(f"centre: spray lands {math.hypot(ex, ey):.2f} mm off the middle; the path centre would have to move "
                     f"{direction_words(ex, ey)}  (+-{m['centre_se']:.2f} mm)")
    else:
        lines.append(f"centre: can't tell - {m['centre_why']}")
    state, why = judge_spot(m, [], cfg)
    if m["spot"] is not None:
        s = m["spot"]
        lines.append(f"wet spot: signal {s['z']:.1f}, change {s['change']:+.2f} % (noise {s['sd']:.2f} %), "
                     f"width {s['width_mm']:.1f} mm, wide area {s['wide_mm']:.1f} mm, brightness {s['level']:.0f}")
    lines.append(f"wet spot judged alone: {state} - {why}")
    lines.append(f"opening found in {m['pictures'][0]} of {m['pictures'][1]} pictures by the {m['how'] or '-'}; "
                 f"fit {m['fit_rms_px'] if m['fit_rms_px'] is None else round(m['fit_rms_px'], 2)} px; "
                 f"tip {m['tip_shift']}; angle {m['angle']}; {m['seconds']:.1f} s")
    return lines


def _main(argv):
    if len(argv) >= 2 and argv[0] == "selfcheck":
        argv = argv[:1]
    if not argv or argv[0] not in ("measure", "calibrate", "selfcheck"):
        print(__doc__)
        return 2
    if MISSING:
        print(MISSING)
        return 1
    cfg, note = load_settings()
    if note:
        print(note)
    if argv[0] == "selfcheck":
        t = Tracker()
        cal = load_calibration()
        print(f"numpy {np.__version__}, OpenCV {cv2.__version__}")
        print("tracker: " + ("ok" if t.net is not None else f"not used ({t.problem}); the circle finder takes over"))
        print("nozzle-tip reference: " + ("ok" if cal["tip"] is not None else cal["note"]))
        print(f"recordings folder: {cfg['recordings_dir']} "
              f"({'found' if os.path.isdir(os.path.expanduser(cfg['recordings_dir'])) else 'NOT FOUND'})")
        return 0
    if len(argv) < 2:
        print(f"usage: python3 ai_controller.py {argv[0]} <recording folder>")
        return 2
    if argv[0] == "calibrate":
        ok, words = calibrate(argv[1], cfg=cfg)
        print(words)
        return 0 if ok else 1
    m = measure_recording(argv[1], cfg, load_calibration(), Tracker())
    for ln in describe(m, cfg):
        print(ln)
    return 0


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
