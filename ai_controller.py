"""Optional AI controller for the sprayer GUI (sprayer_controller.py).
VERSION 2, A TEST VERSION: it has never run on the machine.

Off by default. When it is switched on in the "AI" tab, Start Print first
sends a LOOK: the head goes from machine home to the work home with the
trigger closed and stands there with the air on (no ink) while the camera
recorder takes pictures. The round opening of the mold is looked for in
those pictures, and a card shows the picture, where the mold middle is (from
machine home and from the work home) and how the job would be moved to sit
on it. Pass 1 is sprayed only after "Confirm", at the trigger angle the
operator typed into the program's own Trigger box. The job is then run as
one job per pass. After every pass the camera recording of that pass is read
and a proposal is shown: what was seen, what the next pass should do and
why, with the exact numbers. Nothing is sprayed until a button is pressed.
There is no automatic mode.

The two homes: "machine home" is where G28 takes the head (the limit
switches). The "work home" is the saved start point of a job, in mm from
machine home. This file never changes the saved work home: it moves the
points of the job it sends.

What it can propose
  * a small shift of the path centre for the next pass (never the saved work
    home), limited per pass and in total, counted from the mold middle that
    was confirmed at the look,
  * a trigger-angle change or an Unclog cycle, by the lab's own rules:
    wet spot seen = not clogged; no wet spot = first raise the trigger angle,
    then Unclog; too much wet spot = lower the angle. The starting angle is
    always the operator's; the proposals stay within a few degrees of it.
Every card has an INK row. It counts passes: how many were sprayed so far in
this job and how many of the latest ones showed no wet spot. It shows no
volume: the program's pump volumes are known to be incorrect, so this file
reads no amount from the pump or syringe settings and works none out.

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
    python3 ai_controller.py look <recording folder> [picture.png]
                                                             where the mold is in the still pictures of a
                                                             recording (a look, or an old job with a pause
                                                             between passes); writes the card's picture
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
    # v2: the operator sets the starting angle in the program's Trigger box (it differs from airbrush to
    # airbrush); the AI never proposes a starting angle and stays within a fixed distance of the operator's
    "angle_above_start_deg": 6,      # highest angle the AI may propose: this far above the operator's start
    "angle_below_start_deg": 6,      # lowest: this far below it
    "angle_min_deg": None,           # optional absolute limits (1 to 270 degrees); None = off
    "angle_max_deg": None,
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
    # v2: with the trigger closed the needle stands forward and the nozzle tip is seen this far (x, y, pixels)
    # from where the pictures of a pass show it. A look has only such pictures. Measured on the 19 pauses of
    # the recorded jobs (-0.4 +/- 0.1, +2.1 +/- 0.1); `calibrate` measures it anew when its recording has pauses
    "tip_closed_px": [-0.4, 2.1],
    "exposure_patch": [60, 400, 100, 180],  # y0, y1, x0, x1: plain area used to take out exposure changes
    "opening_search": [160, 130, 325, 310],  # x0, y0, x1, y1 in crop pixels where the circle finder looks
    "opening_radius_px": [22, 33],

    # --- v2: the look before pass 1 (finding the mold at the work home, no ink) ---
    "look_wait_s": 6.0,              # the head stands still this long with the air on and the trigger closed
    "look_min_pictures": 4,          # still pictures a look must give
    "opening_mm": 12.3,              # the round opening of the mold, across (12.25 measured on the recordings)
    "opening_tol": 0.08,             # the size found in the picture may be this part off
    "max_look_shift_mm": 15.0,       # a mold further than this from where the job expects it is not followed
    "look_view_mm": [2.6, -0.3],     # mold middle minus head position in the view of all the recorded parks
    "look_proven_mm": 2.0,           # the still reading was checked against the path fit within this of that view
    "look_agree_mm": 0.5,            # the two finders, and a second look, must agree to within this
    # Where the spray is aimed, measured from the middle of the opening's rim as the camera sees it (machine X, Y
    # in mm). 0, 0 = the middle of the rim. Used by the look and by the reading after every pass alike.
    "aim_offset_mm": [0.0, 0.0],
    # the fixed camera side in the whole picture (holder, brush, tape, fitting and hose) as polygons of x, y pixels
    "camera_part": [[[1090, 0], [1280, 0], [1280, 720], [1040, 720], [1040, 440], [1090, 300]],
                    [[950, 212], [1100, 150], [1100, 335], [950, 288]],
                    [[1020, 0], [1110, 0], [1110, 235], [1020, 235]],
                    [[1100, 250], [1100, 360], [1010, 430], [860, 545], [600, 690], [520, 690], [500, 610],
                     [800, 450], [950, 330]]],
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
        out["why"] = (f"the total limit of {cfg['max_total_mm']:g} mm from the mold middle you confirmed is used up; "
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
    step, lo, hi = cfg["angle_step_deg"], cfg.get("angle_min_deg"), cfg.get("angle_max_deg")
    lo = 1.0 if lo is None else lo      # no limits given (they come from job_cfg()): the host's own range
    hi = 270.0 if hi is None else hi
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

    def frames(self, idx):
        """Reads the whole pictures (BGR) with these row numbers. Returns
        (kept row numbers, list of pictures); unreadable or wrong-sized
        ones are left out and counted in self.bad."""
        W, H = self.cfg["frame_size"]
        keep, ims = [], []
        for i in idx:
            f = os.path.join(self.path, "frames", self.rows[i]["file"])
            try:
                im = cv2.imdecode(np.fromfile(f, np.uint8), cv2.IMREAD_COLOR)
            except (OSError, ValueError, cv2.error):
                im = None
            if im is None or im.shape[:2] != (H, W):
                self.bad += 1
                continue
            keep.append(i)
            ims.append(im)
        return keep, ims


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
    cal = {"tip": None, "spot": None, "note": "", "closed": None}
    if not os.path.isfile(path):
        cal["note"] = ("the nozzle-tip reference (ai_calibration.npz) has not been made yet; "
                       "see the README, first-run steps")
        return cal
    try:
        with np.load(path, allow_pickle=False) as d:
            cal["tip"] = np.asarray(d["tip"], np.float32)
            if "spot" in d.files:
                cal["spot"] = [float(v) for v in d["spot"]]
            if "closed" in d.files:        # v2: the tip as seen with the trigger closed (see tip_closed_px)
                cal["closed"] = [float(v) for v in d["closed"]]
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
        e = Ai @ (at - b) + np.array(cfg["aim_offset_mm"], float)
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
# INK (pure: passes are counted, never volumes)
# =========================
# The program's pump volumes are known to be incorrect. So nothing here reads
# an amount from the pump or syringe settings, from a job file or from a log,
# and no volume is shown, logged or used: the INK row says how many passes
# were sprayed and how many of the latest ones showed no wet spot.
def dry_run(spots):
    """(t, d): the latest t passes in a row without a wet spot seen, d of
    them judged "none" (in the others the spot could not be judged)."""
    t = d = 0
    for s in reversed(list(spots)):
        if s in (SEEN, FAINT, TOO_MUCH):
            break
        t += 1
        d += 1 if s == NONE else 0
    return t, d


def _spot_words(spots, sprayed):
    """How the latest passes ended, for the INK row: ", the last 2 with no
    wet spot seen". `spots` holds the spot of every pass read so far."""
    spots = list(spots)
    if not spots:
        return ""
    t, d = dry_run(spots)
    if t == 0:
        which = "" if sprayed == 1 else "the last one "
        return ", " + which + {FAINT: "with a faint wet spot", TOO_MUCH: "with too large a wet spot"}.get(
            spots[-1], "with a wet spot seen")
    which = "" if sprayed == 1 else "all " if t >= sprayed else f"the last {t} "
    if d == t:
        return f", {which}with no wet spot seen"
    if d == 0:
        return f", {which}with no wet spot confirmed (can't tell)"
    return f", {which}with no wet spot confirmed ({d} with none seen, {t - d} can't tell)"


def _n_passes(k):
    return f"{k} pass" if k == 1 else f"{k} passes"


def _pump_off(count):
    """The INK row when the host says its pump is switched off. (The present
    host has no such switch. Nothing is said about ink here: with the pump
    off the host still writes a short Z move at the start of a job file.)"""
    return f"{count}; the pump is switched off in the program for this job."


def ink_line(ink, spots, pass_no, last, unclog=False):
    """The INK row of a card. `ink` is {"pump": False} when the pump is
    switched off in this job, any other dict when it is on; without `ink`
    there is no row. `spots` are the spots of the passes read so far, this
    pass last. Passes are counted; no amount is known or shown."""
    if not ink:
        return ""
    if not ink.get("pump", True):
        return _pump_off(f"{_n_passes(pass_no)} run so far")
    text = f"{_n_passes(pass_no)} sprayed so far{_spot_words(spots, pass_no)}."
    if last:
        return text
    if unclog:
        return text + f" Unclog has no pump move in its file; pass {pass_no + 1} after it spends ink again."
    return text + f" Pass {pass_no + 1} spends ink again."


def ink_after_unclog(ink, spots, pass_no):
    """The INK row of the card shown when Unclog has finished."""
    if not ink:
        return ""
    if not ink.get("pump", True):
        return _pump_off(f"{_n_passes(pass_no)} run so far")
    return (f"{_n_passes(pass_no)} sprayed so far{_spot_words(spots, pass_no)}. Unclog was run (no pump move in "
            f"its file). Pass {pass_no + 1} spends ink again.")


def ink_summary(ink, spots, done, n):
    """The INK row once a job has ended: the passes sprayed, a pass that was
    cut short (ink["cut"]), and the passes that were not run."""
    if not ink:
        return ""
    of = f"{done} of {n} pass{'' if n == 1 else 'es'}"
    if not ink.get("pump", True):
        return _pump_off(f"{of} run")
    spots = list(spots)[:done]
    if done and len(spots) < done:
        tail = ", the last one not read"        # the job ended before its pictures were looked at
    else:
        tail = _spot_words(spots, done)
    text = f"{of} sprayed{tail}."
    if ink.get("cut"):
        text += f" Pass {done + 1} was cut short: it may have spent part of its ink."
    left = n - done - (1 if ink.get("cut") else 0)
    if left > 0:
        text += f" The {_n_passes(left)} not run spent no ink."
    return text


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
            ink (optional, see ink_line(): {"pump": is the pump switched on})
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
        out["ink"] = ink_line(job.get("ink"), [h["spot"] for h in history], k, True)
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
        whys.append(f"Path not moved: {why}. The path centre stays {_total_words(total)}.")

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
    out["ink"] = ink_line(job.get("ink"), [h["spot"] for h in history], k, False, out["unclog"])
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
        return "on the mold middle you confirmed (no shift)"
    return f"X {total[0]:+.2f}, Y {total[1]:+.2f} mm from the mold middle you confirmed"


def proposal_lines(p):
    """The card as (kind, text) rows; kind is 'head', 'saw', 'wants', 'why',
    'warn' or 'ink'. Also what is written to the log file."""
    rows = [("head", f"After pass {p['pass_no']} of {p['passes']}")]
    if p["warn"]:
        rows.append(("warn", p["warn"]))        # first, so that it is never below the edge of the card
    if p.get("ink"):
        rows.append(("ink", p["ink"]))          # then the ink: every pass spends some (passes counted, no volume)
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


def match_recording(root, t_from, t_to, slack, run_log_path=None, gcode=None, exclude=()):
    """The recording folder of the pass that ran between t_from and t_to.
    First choice: the one whose meta.json names this pass's run-log file;
    then the newest one that started in the time window, preferring the one
    whose job.gcode is the file that was sent. exclude: folders that were
    already read for this job (its look, its earlier passes); they are never
    taken again. Returns (path or None, words)."""
    root_x = os.path.expanduser(root)
    if not os.path.isdir(root_x):
        return None, f"the recordings folder {root} does not exist (set it on the AI tab)"
    done = {os.path.normcase(os.path.abspath(p)) for p in exclude if p}
    recs = [(t, p) for t, p in list_recordings(root_x) if os.path.normcase(os.path.abspath(p)) not in done]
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
# THE LOOK (v2): FINDING THE MOLD IN A STILL VIEW, BEFORE ANY INK
# =========================
# Before pass 1 the head goes to the work home and stands still with the air
# on and the trigger at 0 (the recorder keeps pictures only while the air is
# on; air alone sprays nothing). In those pictures the round opening of the
# mold is looked for in the whole part of the plate that can be seen round
# the nozzle, by two finders built in different ways:
#   "voting": every edge pixel votes for the two places a circle of the
#             opening's size through it could have its middle (one opening
#             radius along the brightness gradient, either way); the middle
#             is where the votes pile up
#   "rays":   the steps in brightness along rays from a starting point, the
#             circle of the opening's size that most rays have a step on,
#             and a least-squares circle through those steps
# The camera looks into the opening at an angle: it sees the far wall of the
# opening as a crescent, and the sample through the opening a little to one
# side. What is looked for is the upper rim, the full circle round sample
# and wall together. The opening counts as found only when both finders put
# a circle of the known size at the same place, exactly one such place
# exists, nothing of the kind is there in the picture taken at machine home
# (that would be a part of the camera side), and the pictures stand still.
# Anything else is "mold not found", never a guess.
def _kasa(x, y):
    """Least-squares circle through points: (cx, cy, r)."""
    M = np.c_[2 * x, 2 * y, np.ones(len(x))]
    s = np.linalg.lstsq(M, x ** 2 + y ** 2, rcond=None)[0]
    return float(s[0]), float(s[1]), float(math.sqrt(max(s[2] + s[0] ** 2 + s[1] ** 2, 0.0)))


def _arc_deg(th):
    """Degrees of a circle between the first and the last direction seen (360 minus the largest gap)."""
    if len(th) < 2:
        return 0.0
    a = np.sort(np.mod(th, 2 * math.pi))
    return 360.0 - float(np.degrees(np.diff(np.r_[a, a[0] + 2 * math.pi]).max()))


def camera_part_mask(shape, polygons, shift=(0.0, 0.0), grow=4):
    """True where the plate can be seen: the whole picture without the fixed
    camera part (brush, holder, hose), which is given as polygons in picture
    pixels and moves with the nozzle tip when the brush is put back differently."""
    m = np.zeros(shape, np.uint8)
    for p in polygons or []:
        q = (np.array(p, float) + np.array(shift, float)).round().astype(np.int32)
        cv2.fillPoly(m, [q], 1)
    if grow > 0 and m.any():
        m = cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * grow + 1, 2 * grow + 1)))
    return m == 0


def _edges(gray):
    """Smoothed picture, its thin edges and their gradient directions."""
    g8 = cv2.GaussianBlur(gray, (0, 0), 1.5)
    dx = cv2.Sobel(g8, cv2.CV_16S, 1, 0, ksize=3)
    dy = cv2.Sobel(g8, cv2.CV_16S, 0, 1, ksize=3)
    mag = np.hypot(dx.astype(np.float32), dy.astype(np.float32))
    return g8.astype(np.float32), dx, dy, mag


def vote_centres(gray, r0, field, valid, top=6):
    """Finder 1, "voting": places where a circle of radius r0 could have its
    middle, strongest first, as (x, y, votes). An edge pixel votes one
    radius along its brightness gradient, both ways (the opening may be
    lighter or darker than the plate)."""
    H, W = gray.shape
    _, dx, dy, mag = _edges(gray)
    ys, xs = np.nonzero(field)
    if len(xs) == 0:
        return [], None
    m = int(math.ceil(r0)) + 4
    x0, x1, y0, y1 = max(0, xs.min() - m), min(W, xs.max() + m + 1), max(0, ys.min() - m), min(H, ys.max() + m + 1)
    sub = (slice(y0, y1), slice(x0, x1))
    noise = float(np.median(mag[sub][valid[sub]])) + 2.0
    ed = cv2.Canny(dx[sub], dy[sub], 1.5 * noise, 3.0 * noise, L2gradient=True) > 0
    ed &= valid[sub]
    ey, ex = np.nonzero(ed)
    if len(ex) < 20:
        return [], None
    gx = dx[sub][ey, ex] / (mag[sub][ey, ex] + 1e-6)
    gy = dy[sub][ey, ex] / (mag[sub][ey, ex] + 1e-6)
    acc = np.zeros((y1 - y0, x1 - x0), np.float32)
    for s in (1.0, -1.0):
        cx = np.round(ex + s * r0 * gx).astype(int)
        cy = np.round(ey + s * r0 * gy).astype(int)
        ok = (cx >= 0) & (cx < acc.shape[1]) & (cy >= 0) & (cy < acc.shape[0])
        np.add.at(acc, (cy[ok], cx[ok]), 1.0)
    acc = cv2.GaussianBlur(acc, (0, 0), 1.5) * (2 * math.pi * 1.5 ** 2)     # about "votes within 1.5 px"
    acc[~field[sub]] = 0
    out = []
    work = acc.copy()
    for _ in range(top):
        i = int(work.argmax())
        py, px = divmod(i, work.shape[1])
        v = float(work[py, px])
        if v <= 0:
            break
        a, b, c, d = max(0, py - 3), min(work.shape[0], py + 4), max(0, px - 3), min(work.shape[1], px + 4)
        w = acc[a:b, c:d]
        yy, xx = np.mgrid[a:b, c:d]
        out.append((float((xx * w).sum() / w.sum()) + x0, float((yy * w).sum() / w.sum()) + y0, v))
        cv2.circle(work, (px, py), int(round(r0 * 0.5)), 0.0, -1)
    return out, float(np.median(acc[field[sub]]))


def _ray_steps(gs, cx, cy, r_min, r_max, valid, n=180, step=0.5, k=3.0):
    """Every clear step in brightness (of either sign) along n rays from
    (cx, cy), between r_min and r_max: arrays of ray number, x, y, strength;
    and which rays are in view over that whole stretch."""
    H, W = gs.shape
    rs = np.arange(max(3.0, r_min), r_max + 1e-6, step, dtype=np.float32)
    th = np.linspace(0, 2 * math.pi, n, endpoint=False).astype(np.float32)
    co, si = np.cos(th), np.sin(th)
    mx = (cx + np.outer(co, rs)).astype(np.float32)
    my = (cy + np.outer(si, rs)).astype(np.float32)
    inside = (mx >= 1) & (mx < W - 2) & (my >= 1) & (my < H - 2)
    see = inside.copy()
    if valid is not None:
        see[inside] = valid[my[inside].astype(int), mx[inside].astype(int)]
    ok = see.mean(1) > 0.9
    if ok.sum() < 8:
        return None
    prof = cv2.remap(gs, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    d = np.abs(np.gradient(prof, axis=1)) / step
    noise = float(np.median(d[ok])) + 0.25
    pk = (d >= k * noise) & (d >= np.roll(d, 1, 1)) & (d > np.roll(d, -1, 1)) & see
    pk[:, 0] = pk[:, -1] = False
    pk[~ok] = False
    ri, ki = np.nonzero(pk)
    if len(ri) == 0:
        return None
    a, b, c = d[ri, ki - 1], d[ri, ki], d[ri, ki + 1]
    den = a - 2 * b + c
    off = np.where(np.abs(den) > 1e-9, 0.5 * (a - c) / np.where(np.abs(den) > 1e-9, den, 1.0), 0.0)
    rr = rs[ki] + np.clip(off, -1, 1) * step
    return ri, cx + rr * co[ri], cy + rr * si[ri], b / noise, ok, th


def rim_fit(gs, seed, r0, r_lo, r_hi, valid=None, n=180, rounds=3, search=8.0):
    """Finder 2, "rays", from one starting point. gs: the smoothed picture.
    The size of the circle is measured, not assumed: it only has to lie
    between r_lo and r_hi. Returns dict(c, r, cover, arc, rms, seen,
    outside) or None."""
    cx, cy = float(seed[0]), float(seed[1])
    span = np.arange(-search, search + 0.01, 1.0)
    radii = sorted(np.arange(r_lo, r_hi + 1e-6, 0.7), key=lambda r: abs(r - r0))
    out = None
    for it in range(rounds):
        st = _ray_steps(gs, cx, cy, r_lo - search - 4, r_hi + 16.0, valid, n)
        if st is None:
            return None
        ri, x, y, strength, ok, th = st
        if ok.sum() < n * 0.5:
            return None
        if out is None:
            # the circle of about the opening's size that most rays have a step on
            gx, gy = np.meshgrid(cx + span, cy + span)
            dist = np.hypot(x[None, None, :] - gx[:, :, None], y[None, None, :] - gy[:, :, None])
            best = -1
            for r in radii:
                cnt = (np.abs(dist - r) < 1.5).sum(2)
                i = int(cnt.argmax())
                if cnt.flat[i] > best:
                    best, bx, by, br = int(cnt.flat[i]), float(gx.flat[i]), float(gy.flat[i]), float(r)
        else:
            bx, by, br = cx, cy, out["r"]
        for tol in (2.0, 1.5):
            # one step per ray, the one nearest the circle; then the least-squares circle through them
            res = np.abs(np.hypot(x - bx, y - by) - br)
            order = np.lexsort((res, ri))
            pick = order[np.r_[True, ri[order][1:] != ri[order][:-1]]]
            pick = pick[res[pick] < tol]
            if len(pick) < 12 or _arc_deg(th[ri[pick]]) < 120.0:
                return None
            kx, ky, kr = _kasa(x[pick], y[pick])
            if not (r_lo <= kr <= r_hi) or math.hypot(kx - bx, ky - by) > 4.0:
                return None
            bx, by, br = kx, ky, kr
        res = np.hypot(x - bx, y - by) - br
        on = np.zeros(n, bool)
        on[ri[pick]] = True
        # a rim has the plain plate outside it: rays with another clear step just outside the circle
        beyond = (res > 2.5) & (res < 14.0) & (strength >= 4.0) & on[ri]
        move = math.hypot(bx - cx, by - cy)
        cx, cy = bx, by
        out = {"c": (cx, cy), "r": float(br), "cover": float(on.sum()) / n, "seen": float(ok.mean()),
               "arc": _arc_deg(th[ri[pick]]), "rms": float(np.sqrt((res[pick] ** 2).mean())),
               "outside": len(np.unique(ri[beyond])) / float(on.sum())}
        if move < 0.05:
            break
    return out


# what a circle must show to count as the rim of the opening (found on the recordings, see the README)
RIM_GATES = {"votes": 0.22,     # finder 1: votes, as a part of the rim's length in pixels
             "cover": 0.33,     # finder 2: part of the rays with a step on the circle
             "arc": 180.0,      # degrees of the rim between the first and the last such ray
             "rms": 0.70,       # how far the steps lie from the circle, px
             "outside": 0.10}   # part of those rays with another clear step just outside (a rim has the plain plate there)


def _rim_ok(f, shape, outside=True):
    if f is None:
        return False
    (cx, cy), r = f["c"], f["r"]
    H, W = shape
    return (f["cover"] >= RIM_GATES["cover"] and f["arc"] >= RIM_GATES["arc"] and f["rms"] <= RIM_GATES["rms"]
            and (f["outside"] <= RIM_GATES["outside"] or not outside)
            and r + 2 < cx < W - r - 2 and r + 2 < cy < H - r - 2)


def _circles(gray, r0, r_lo, r_hi, field, valid, agree_px):
    """Circles of the opening's size that both finders put at the same place
    in one picture: list of rim fits (with votes and apart_px), what was
    seen when there is none, and the "rivals": circles of that size that are
    just as round but have something else right next to them (another
    opening that touches this one, for instance). A rival is never taken
    for the mold, but one next to the mold means that it is not clear which
    of the two is the mold."""
    votes, _ = vote_centres(gray, r0, field, valid)
    need = RIM_GATES["votes"] * 2 * math.pi * r0
    votes = [v for v in votes if v[2] >= need]
    if not votes:
        return [], "no round opening of the mold's size is in view", []
    gs = _edges(gray)[0]
    out, rivals, why = [], [], "what looks round there is not a clean circle of the mold's size"

    def new(f, among):
        return all(math.hypot(f["c"][0] - q["c"][0], f["c"][1] - q["c"][1]) > 3.0 for q in among)

    for (vx, vy, v) in votes:
        f = rim_fit(gs, (vx, vy), r0, r_lo, r_hi, valid)
        if not _rim_ok(f, gray.shape, outside=False):
            continue
        apart = math.hypot(f["c"][0] - vx, f["c"][1] - vy)
        if not _rim_ok(f, gray.shape):
            if apart <= agree_px and new(f, rivals):
                rivals.append(f)
            continue
        if apart > agree_px:
            why = "the two finders do not agree on where the opening is"
            continue
        if new(f, out):
            out.append(dict(f, votes=v, apart_px=apart))
    return out, ("" if out else why), rivals


def find_opening(stills, expect, field_px, r0, tol, valid, agree_px, other=None):
    """The round opening of the mold in still pictures (grey, full size) of
    one view, or why it was not found.

    expect   -- where the opening would be if the mold lay where the job expects it (picture pixels)
    field_px -- how far from there it is looked for
    r0, tol  -- radius of the opening in pixels and how far its size may be off (a part of r0)
    valid    -- True where the plate can be seen (camera_part_mask)
    other    -- a picture from another place (machine home): a circle that is
                there too belongs to the camera side
    Returns dict(found, why, c, r, apart_px, pictures, cover, arc, rms, votes)."""
    out = {"found": False, "why": "", "c": None, "r": None, "apart_px": None, "pictures": (0, len(stills)),
           "cover": None, "arc": None, "rms": None, "votes": None}
    H, W = stills[0].shape
    r_lo, r_hi = r0 * (1 - tol), r0 * (1 + tol)
    yy, xx = np.mgrid[0:H, 0:W]
    field = (valid & (np.hypot(xx - expect[0], yy - expect[1]) <= field_px)
             & (xx > r0 + 3) & (xx < W - r0 - 3) & (yy > r0 + 3) & (yy < H - r0 - 3))
    if field.sum() < 0.25 * math.pi * field_px ** 2:
        out["why"] = "most of the place where the mold should be is outside the picture or behind the brush"
        return out
    med = np.median(np.array(stills), 0).astype(np.uint8) if len(stills) > 1 else stills[0]
    found, why, rivals = _circles(med, r0, r_lo, r_hi, field, valid, agree_px)
    if not found:
        out["why"] = why
        return out

    def away(f, among, d=3.0):
        return all(math.hypot(f["c"][0] - q["c"][0], f["c"][1] - q["c"][1]) > d for q in among)

    if other is not None:          # the same circle at machine home: a part of the camera side, not the mold
        there, _, there2 = _circles(other, r0, r_lo, r_hi, field, valid, agree_px)
        found = [f for f in found if away(f, there + there2)]
        rivals = [f for f in rivals if away(f, there + there2)]
        if not found:
            out["why"] = "the only round shape of that size is also there at machine home: it belongs to the camera side"
            return out
    # a rival inside an opening is the sample seen through it, not another opening
    others = []
    for q in sorted(rivals, key=lambda q: q["outside"]):
        if away(q, found + others, r0):
            others.append(q)
    n = len(found) + len(others)
    if n > 1:
        out["why"] = f"{n} round openings of the mold's size are in view; it is not clear which one is the mold"
        return out
    f = found[0]
    # the head must stand still: the same rim at the same place in the single pictures
    n = 0
    for g in stills:
        q = rim_fit(_edges(g)[0], f["c"], r0, r_lo, r_hi, valid, rounds=2)
        if q is not None and q["cover"] >= 0.25 and math.hypot(q["c"][0] - f["c"][0], q["c"][1] - f["c"][1]) <= agree_px:
            n += 1
    out["pictures"] = (n, len(stills))
    if n < max(min(2, len(stills)), int(math.ceil(0.6 * len(stills)))):
        out["why"] = (f"the opening is at the same place in only {n} of {len(stills)} pictures "
                      "(the head was still moving, or the view is not clear)")
        return out
    out.update(found=True, c=(float(f["c"][0]), float(f["c"][1])), r=float(f["r"]), apart_px=float(f["apart_px"]),
               cover=f["cover"], arc=f["arc"], rms=f["rms"], votes=float(f["votes"]))
    return out


def look_gcode(x, y, wait_s, travel_feed, air_on, air_off, air_off_settle_ms):
    """The job file of one look: machine home, travel to (x, y) mm from
    machine home with the trigger closed, stand there with the air on for
    wait_s seconds, air off, back to machine home. The air is on only
    because the recorder keeps pictures only while it is on; with the
    trigger at 0 the needle stays shut and no ink leaves the brush. The file
    has no pump (Z) word, no trigger angle but 0 and no spray move (G1)."""
    return "\n".join([
        "G21", "G90",
        "M280 P0 S0",
        air_off,
        "G4 P250",
        "M211 S0",
        "G28 X Y",
        f"G0 X{x:.2f} Y{y:.2f} F{int(travel_feed)}",
        "M400",
        air_on,
        f"G4 S{float(wait_s):.1f}",
        "M280 P0 S0",
        air_off,
        f"G4 P{int(air_off_settle_ms)}",
        "G28 X Y",
    ]) + "\n"


def look_file_problem(text):
    """Why a file must not be sent as a look, or "" when it may: a look has
    no pump (Z) word, no trigger angle but 0, no spray-speed move, and ends
    with the air off. Checked on every look file just before it is sent."""
    air = None
    moves = 0
    for ln in text.splitlines():
        s = ln.split(";")[0].strip()
        if not s:
            continue
        w = s.split()
        if any(re.match(r"^Z[-+.\d]", t) for t in w[1:]):
            return f"it has a pump (Z) word: {s}"
        if w[0] in ("G1", "G2", "G3", "G5"):
            return f"it has a spray-speed move: {s}"
        if w[0] == "M280":
            m = re.match(r"^M280\s+P0\s+S(-?[\d.]+)\s*$", s)
            if m is None or float(m.group(1)) != 0:
                return f"it moves the trigger: {s}"
        if w[0] == "M106":
            air = True
        elif w[0] == "M107":
            air = False
        elif w[0] == "G0":
            moves += 1
    if air is not False:
        return "it does not end with the air off"
    if moves != 1:
        return f"it has {moves} travel moves instead of one"
    return ""


def start_angle(text):
    """The operator's starting trigger angle from the text of the host's
    angle box: (degrees, "") or (None, why a job cannot start with it). The
    host reads whole numbers from 0 to 270 there and takes anything else as
    0, which keeps the trigger closed."""
    t = str(text if text is not None else "").strip()
    if not t:
        return None, "the Trigger box is empty"
    try:
        a = int(t)
    except ValueError:
        return None, f"the Trigger box holds \"{t[:12]}\", which is not a whole number"
    if a == 0:
        return None, "the Trigger box holds 0, which keeps the trigger closed"
    if not (0 < a <= 270):
        return None, f"the Trigger box holds {a}; the angle must be between 1 and 270 degrees"
    return a, ""


def angle_limits(start, cfg):
    """(lowest, highest) trigger angle the AI may propose in a job that the
    operator started at `start` degrees: a fixed distance below and above
    that start, cut by the optional absolute limits and by the host's own
    range (1 to 270)."""
    lo = float(start) - float(cfg["angle_below_start_deg"])
    hi = float(start) + float(cfg["angle_above_start_deg"])

    def absolute(key):
        try:
            v = float(cfg.get(key))
        except (TypeError, ValueError):
            return None
        return v if 0 < v <= 270 else None

    if absolute("angle_min_deg") is not None:
        lo = max(lo, absolute("angle_min_deg"))
    if absolute("angle_max_deg") is not None:
        hi = min(hi, absolute("angle_max_deg"))
    return max(lo, 1.0), min(hi, 270.0)


def job_cfg(cfg, start):
    """The settings for one job: the angle limits worked out from the
    operator's starting angle, in the two keys advise_angle() reads."""
    lo, hi = angle_limits(start, cfg)
    return dict(cfg, angle_min_deg=lo, angle_max_deg=hi)


def shape_middle(paths):
    """Of one pass (points relative to the work home): the middle of the
    area it covers (its bounding box, as path_centre() of the measurement)
    and how far its furthest point is from that middle. Works for every
    path type."""
    pts = [q for p in paths if p != "DWELL" for q in p]
    xs, ys = [q[0] for q in pts], [q[1] for q in pts]
    cx, cy = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0
    return (cx, cy), max(math.hypot(q[0] - cx, q[1] - cy) for q in pts)


def no_look(why, path=None):
    """A look that says only why the mold was not found."""
    return {"found": False, "why": why, "path": path, "mold": None, "head": None, "view": None, "opening_mm": None,
            "apart_mm": None, "pictures": (0, 0), "picture": None, "px": None, "seconds": 0.0}


def read_look(path, cfg, cal, head, expect, expect_gcode=None, rows=None):
    """What the recording of one look shows.

    head   -- (x, y) where the head stood, mm from machine home
    expect -- (x, y) where the job expects the middle of the mold, mm from machine home
    rows   -- the pictures to read (row numbers of frames.csv) instead of the look's own: for checking the
              reading on the still pictures of an ordinary job
    Returns a dict: found; why (when not); mold = (x, y) of the mold middle,
    mm from machine home; view = mold minus head; opening_mm (its size as
    found); apart_mm (how far apart the two finders put it); pictures =
    (still pictures with the opening at that place, still pictures);
    picture = one still picture (BGR) and px = what is where in it, for the
    card. Never raises for a bad recording."""
    t0 = time.time()

    def fail(why, **more):
        out = no_look(why, path)
        out.update(more)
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
        return fail("the job file in the recording is not the look that was sent (wrong recording folder)")
    kind = [q.get("kind") or "" for q in rec.rows]
    here = [] if rows is None else [int(i) for i in rows]
    for i in ([i for i, k in enumerate(kind) if k == "air" and rec.angle[i] == 0] if rows is None else []):
        # the recorder notes the position of the last move sent: it must be the look's
        x, y = _num(rec.rows[i], "x_mm"), _num(rec.rows[i], "y_mm")
        if not (math.isfinite(x) and math.isfinite(y)) or math.hypot(x - head[0], y - head[1]) <= 0.05:
            here.append(i)
    need = int(cfg["look_min_pictures"])
    if len(here) < need:
        return fail(f"the look gave only {len(here)} picture(s) with the air on and the head in place (at least "
                    f"{need} are needed). Was it paused or stopped, or is the recorder not running?")
    keep, frames = rec.frames(here[-12:])
    if len(keep) < need:
        return fail(f"only {len(keep)} of the look's pictures could be read")
    grays = [cv2.cvtColor(f, cv2.COLOR_BGR2GRAY) for f in frames]
    # only pictures in which the head stands still: those that look like the last one
    ref = grays[-1][::4, ::4].astype(np.float32)
    dif = np.array([float(np.abs(g[::4, ::4].astype(np.float32) - ref).mean()) for g in grays])
    still = dif <= max(2.0, 2.5 * float(np.median(dif[-4:])) + 0.5)
    stills = [g for g, s in zip(grays, still) if s]
    shown = frames[-1]
    if len(stills) < need:
        return fail(f"the head stood still in only {len(stills)} of the look's {len(grays)} pictures", picture=shown)
    if cal is None or cal.get("tip") is None:
        return fail((cal or {}).get("note") or "the nozzle-tip reference is missing", picture=shown)
    A = np.array(cfg["map_px_per_mm"], float)
    Ai = np.linalg.inv(A)
    scale = math.sqrt(abs(np.linalg.det(A)))
    x0, y0, x1, y1 = cfg["crop"]
    med = np.median(np.array(stills), 0)
    sh, tq = tip_shift(med[y0:y1, x0:x1].astype(np.float32), cal["tip"], cfg)
    if all(rec.angle[i] == 0 for i in keep):
        # the trigger is closed, as always in a look: the needle stands forward and the tip is seen a little
        # away from where the pictures of a pass (which the reference was made from) show it
        sh = sh - np.array(cal.get("closed") or cfg["tip_closed_px"], float)
    at = np.array(cal.get("spot") or cfg["spot_px"], float) + sh + (x0, y0)      # the landing place, whole picture
    head = np.array(head, float)
    expect_px = at - A @ (np.array(expect, float) - np.array(cfg["aim_offset_mm"], float) - head)
    field_px = (float(cfg["max_look_shift_mm"]) + 2.0) * scale
    px = {"at": (float(at[0]), float(at[1])), "expect": (float(expect_px[0]), float(expect_px[1])),
          "field": field_px, "c": None, "r": None, "aim": None}
    if tq < cfg["tip_match_min"]:
        return fail(f"the nozzle tip was not found where it belongs (match {tq:.2f}): the camera or the brush has "
                    "moved, something hides it, or the plate behind it looks different from the one in the "
                    "reference", picture=shown, px=px)
    if math.hypot(*sh) > cfg["max_view_shift_px"]:
        return fail(f"the camera or the brush has moved {math.hypot(*sh):.0f} px against the nozzle-tip reference; "
                    "make the reference again (calibrate)", picture=shown, px=px)
    other = None
    for want in ("after", "before"):        # both are taken at machine home
        idx = [i for i, k in enumerate(kind) if k == want]
        if idx:
            k2, f2 = rec.frames(idx[-1:])
            if len(k2):
                other = cv2.cvtColor(f2[0], cv2.COLOR_BGR2GRAY)
                break
    if other is None:
        return fail("the recording has no picture taken at machine home to compare with (was the look cut short?)",
                    picture=shown, px=px)
    valid = camera_part_mask(stills[0].shape, cfg["camera_part"], sh)
    r0 = float(cfg["opening_mm"]) / 2.0 * scale
    f = find_opening(stills, expect_px, field_px, r0, float(cfg["opening_tol"]), valid,
                     float(cfg["look_agree_mm"]) * scale, other)
    if not f["found"]:
        return fail(f["why"], picture=shown, px=px, pictures=f["pictures"])
    c = np.array(f["c"])
    view = Ai @ (at - c)                    # middle of the rim, seen from the head
    aim = np.array(cfg["aim_offset_mm"], float)
    mold = head + view + aim                # the point the spray is aimed at ("mold middle")
    aim_px = c - A @ aim
    px.update(c=f["c"], r=f["r"], aim=(float(aim_px[0]), float(aim_px[1])))
    return {"found": True, "why": "", "path": path, "mold": (float(mold[0]), float(mold[1])),
            "head": (float(head[0]), float(head[1])), "view": (float(view[0]), float(view[1])),
            "opening_mm": 2.0 * f["r"] / scale, "apart_mm": f["apart_px"] / scale, "pictures": f["pictures"],
            "picture": shown, "px": px, "seconds": time.time() - t0}


def plan_look(look, work_home, rel_middle, reach_mm, plume_mm, cfg, off_bed=None, bed_mm=None):
    """What follows from a look that found the mold (pure).

    look       -- read_look() result with found True
    work_home  -- the saved work home, mm from machine home
    rel_middle -- middle of the sprayed shape of pass 1, relative to the work home
    reach_mm   -- its furthest point from that middle
    plume_mm   -- width of the spray plume, or None when it is not known
    off_bed    -- off_bed(dx, dy) -> None, or words saying how the job moved by that much leaves the bed
    bed_mm     -- size of the bed (a closer look must stay on it)
    Returns dict: shift (dx, dy) that puts the middle of the sprayed shape
    on the mold middle; dist; from_home (mold minus work home); problem
    ("" or why the job cannot go on from this look); closer = (x, y) of one
    more look, or None when this view is one the reading was checked in;
    view_off (mm from that checked view); fit, margin (does path plus plume
    fit in the opening)."""
    mx, my = look["mold"]
    wx, wy = float(work_home[0]), float(work_home[1])
    shift = (mx - wx - rel_middle[0], my - wy - rel_middle[1])
    dist = math.hypot(*shift)
    out = {"shift": shift, "dist": dist, "from_home": (mx - wx, my - wy), "problem": "", "closer": None,
           "view_off": 0.0, "fit": "", "margin": None, "mold": (mx, my)}
    vx, vy = cfg["look_view_mm"]
    ax, ay = cfg["aim_offset_mm"]
    out["view_off"] = math.hypot(look["view"][0] - vx, look["view"][1] - vy)
    if dist > float(cfg["max_look_shift_mm"]):
        out["problem"] = (f"the mold is {dist:.1f} mm from where the job expects it, further than the "
                          f"{cfg['max_look_shift_mm']:g} mm a look may follow")
    elif off_bed is not None and off_bed(*shift):
        out["problem"] = f"centred on this mold the job would leave the bed ({off_bed(*shift)})"
    elif out["view_off"] > float(cfg["look_proven_mm"]):
        cx, cy = mx - ax - vx, my - ay - vy
        if bed_mm is not None and not (0.0 <= cx <= bed_mm and 0.0 <= cy <= bed_mm):
            out["problem"] = ("the mold is too near the edge of the bed for the closer look that a reading from "
                              "this far needs")
        else:
            out["closer"] = (cx, cy)
    if plume_mm is None or not math.isfinite(float(plume_mm)) or plume_mm <= 0:
        out["fit"] = "Does the path with its plume fit in the opening? Can't tell: no plume width is set."
    else:
        need = reach_mm + float(plume_mm) / 2.0 + math.hypot(ax, ay)
        radius = look["opening_mm"] / 2.0
        out["margin"] = radius - need
        how = (f"fits, {out['margin']:.1f} mm to spare" if out["margin"] >= 0.05
               else "just fits, nothing to spare" if out["margin"] >= -0.05
               else f"does NOT fit, {-out['margin']:.1f} mm over the rim")
        out["fit"] = (f"Path and {float(plume_mm):g} mm plume reach {need:.1f} mm from the middle; the opening's "
                      f"radius is {radius:.1f} mm: {how}.")
    return out


def _xy(p, signed=False):
    x, y = round(float(p[0]), 1) + 0.0, round(float(p[1]), 1) + 0.0         # no "-0.0"
    return f"X {x:+.1f}, Y {y:+.1f}" if signed else f"X {x:.1f}, Y {y:.1f}"


def _sentence(text):
    text = text[0].upper() + text[1:]
    return text if text.endswith((".", "?", "!")) else text + "."


def look_rows(look, plan, n_look, angle, work_home, cfg, second_of=None, head=None):
    """The card "Is this the mold?" as (kind, text) rows. plan is None when
    the mold was not found. second_of: the mold middle of the look before,
    when this is the closer look and pass 1 was not started after it.
    head: where the head stood for this look (None: at the work home)."""
    at_home = head is None or math.hypot(head[0] - work_home[0], head[1] - work_home[1]) < 0.005
    where = (f"the work home, {_xy(work_home)} mm from machine home" if at_home else
             f"{_xy(head)} mm from machine home (the closer look; the work home is {_xy(work_home)} mm from machine "
             "home)")
    air = "air only, no ink used"
    before = "" if second_of is None else f" Look {n_look - 1} had it at {_xy(second_of)} mm from machine home."
    if not look["found"]:
        return [("head", f"Mold not found (look {n_look}: {air})"),
                ("warn", f"{_sentence(look['why'])} Nothing is guessed and nothing is sprayed."
                         + (before + " Pass 1 was NOT started." if second_of is not None else "")),
                ("wants", "Jog the head until the mold's opening is in the camera picture next to the nozzle, press "
                          "Set Work Home, then Look again. The job does not have to be started again."),
                ("label", f"Looked from {where}.")]
    used, of = look["pictures"]
    rows = [("head", f"Is this the mold? (look {n_look}: {air})")]
    if second_of is not None:
        d = math.hypot(look["mold"][0] - second_of[0], look["mold"][1] - second_of[1])
        if d > float(cfg["look_agree_mm"]):
            rows.append(("warn", f"The closer look puts the mold {d:.2f} mm from where look {n_look - 1} had it (limit "
                                 f"{cfg['look_agree_mm']:g} mm): pass 1 was NOT started. This card shows the closer look."))
    aimed = math.hypot(*cfg["aim_offset_mm"]) >= 0.005
    rows.append(("mold", f"{look['opening_mm']:.1f} mm opening; "
                         + ("the aim point (its middle moved by the aim_offset_mm setting)" if aimed else "its middle")
                         + f" is {_xy(look['mold'])} mm from machine home = {_xy(plan['from_home'], True)} mm from "
                         "the work home."))
    found_by = ("label", f"Found by both finders ({look['apart_mm']:.2f} mm apart) in {used} of {of} still pictures"
                         + ("." if at_home else f", from {_xy(head)} mm from machine home (the closer look)."))
    if plan["problem"]:
        rows.append(("warn", f"{_sentence(plan['problem'])} Nothing is sprayed."))
        rows.append(("wants", "Jog the head to the mold, press Set Work Home, then Look again. The job does not "
                              "have to be started again."))
        rows.append(found_by)
        return rows
    if plan["dist"] < 0.005:
        rows.append(("wants", "No move needed: pass 1 is already centred on this mold."))
    else:
        rows.append(("wants", f"Move the job {direction_words(*plan['shift'])} onto the mold middle. The saved work "
                              "home stays as it is."))
    if plan["closer"] is not None:
        rows.append(("warn", f"Seen {plan['view_off']:.1f} mm off the checked view. After Confirm ONE MORE LOOK (no "
                             f"ink) is taken from {_xy(plan['closer'])} mm from machine home. If it agrees within "
                             f"{cfg['look_agree_mm']:g} mm, pass 1 starts by itself; if not, you are asked again."))
    rows.append(("warn" if plan["margin"] is not None and plan["margin"] < -0.05 else "why", plan["fit"]))
    rows.append(("why", f"Start angle {angle:g} degrees, from your Trigger box. Check it for this airbrush; you can "
                        "still change the box." if angle is not None else
                        "Start angle: the Trigger box holds no valid angle (a whole number from 1 to 270). Enter one "
                        "to go on."))
    rows.append(found_by)
    return rows


def look_picture(look, plan, paths, work_home, cfg, plume_mm=None, size=(384, 150)):
    """The picture for the card as PNG bytes (or None): a still picture of
    the look with the opening that was found (blue), the planned pass 1
    moved onto it (yellow line, its plume as a band) and the mold middle (a
    cross). When nothing was found: a wider view of where it was looked for
    (grey circle = the search area, cross = where the job expects the mold)."""
    try:
        img, px = look.get("picture"), look.get("px")
        if img is None:
            return None
        W, H = size
        A = np.array(cfg["map_px_per_mm"], float)
        found = bool(look.get("found")) and px is not None and px.get("c") is not None
        if px is None:
            centre, zoom = (img.shape[1] / 2.0, img.shape[0] / 2.0), 0.3
        elif found:
            centre, zoom = px["c"], min(H / (px["r"] * 2.0 * 1.22), 150.0 * W / 384.0 / (px["r"] * 2.0 * 1.55))
        else:
            centre, zoom = px["expect"], H / (px["field"] * 2.0 * 1.05)
        M = np.float32([[zoom, 0, W / 2.0 - zoom * centre[0]], [0, zoom, H / 2.0 - zoom * centre[1]]])
        out = cv2.warpAffine(img, M, (W, H), flags=cv2.INTER_CUBIC if zoom > 1 else cv2.INTER_AREA,
                             borderMode=cv2.BORDER_CONSTANT, borderValue=(36, 36, 36))
        to = lambda p: (int(round((M[0, 0] * p[0] + M[0, 2]) * 16)), int(round((M[1, 1] * p[1] + M[1, 2]) * 16)))
        if px is not None and not found:
            cv2.circle(out, to(px["expect"]), int(round(px["field"] * zoom * 16)), (170, 170, 170), 1, cv2.LINE_AA, 4)
            ex, ey = to(px["expect"])
            cv2.line(out, (ex - 96, ey), (ex + 96, ey), (170, 170, 170), 1, cv2.LINE_AA, 4)
            cv2.line(out, (ex, ey - 96), (ex, ey + 96), (170, 170, 170), 1, cv2.LINE_AA, 4)
        if found:
            at, head = np.array(px["at"]), np.array(look["head"])
            if plan is not None and not plan["problem"] and paths:
                base = np.array(work_home, float) + np.array(plan["shift"])
                lines = [np.array([to(at - A @ (base + np.array(q, float) - head)) for q in p], np.int32)
                         for p in paths if p != "DWELL" and len(p) >= 2]
                if plume_mm:
                    band = out.copy()
                    wide = max(1, int(round(float(plume_mm) * math.sqrt(abs(np.linalg.det(A))) * zoom)))
                    cv2.polylines(band, lines, False, (0, 200, 255), wide, cv2.LINE_AA, 4)
                    out = cv2.addWeighted(band, 0.28, out, 0.72, 0)
                cv2.polylines(out, lines, False, (0, 230, 255), 1, cv2.LINE_AA, 4)
            cv2.circle(out, to(px["c"]), int(round(px["r"] * zoom * 16)), (255, 170, 40), 2, cv2.LINE_AA, 4)
            cx, cy = to(px.get("aim") or px["c"])
            cv2.line(out, (cx - 80, cy), (cx + 80, cy), (255, 170, 40), 1, cv2.LINE_AA, 4)
            cv2.line(out, (cx, cy - 80), (cx, cy + 80), (255, 170, 40), 1, cv2.LINE_AA, 4)
        ok, buf = cv2.imencode(".png", out)
        return buf.tobytes() if ok else None
    except Exception:
        return None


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
        self.phase = "idle"        # idle, look_starting, look, look_reading, look_card, starting, pass, reading,
        #                            proposal, deciding, delay, unclog_starting, unclog
        self.token = 0             # raised whenever a job ends: late answers of the measuring thread are dropped
        self.passthrough = False   # True while this file calls the host's own start_print()
        self.pending = None        # the proposal on the card
        self.restore = None        # what is still to be put back after a job
        self.events = queue.Queue()
        self.records = []
        self._tools = None         # (tracker, calibration), loaded by the measuring thread
        self._tools_lock = threading.Lock()
        self._photo = None         # the picture on the card (tkinter keeps no reference of its own)
        # where the trigger-angle box and the work home sit in the host's settings snapshot (checked, not assumed)
        try:
            snap = self.H._current_gen_snapshot()
            self._snap_ok = (len(snap) > 10 and snap[8] == self.H.servoDegreetb.get()
                             and snap[9] == self.H.WORK_HOME_X and snap[10] == self.H.WORK_HOME_Y)
        except Exception:
            self._snap_ok = False
        self._build_panel()
        self.H.subscribe_run_finished(self._guard(self._on_run_finished, "the end of a run"))
        self.H.machine_state.subscribe(self._guard(self._on_machine_state, "a machine state change"))
        self.H.root.after(200, self._tick)

    # ---------- panel ----------
    def _build_panel(self):
        H, ctk, tab = self.H, self.H.ctk, self.tab
        small = ctk.CTkFont(size=12)
        tab.grid_columnconfigure(1, weight=1)
        ctk.CTkLabel(tab, text="AI controller v2 (test version)", font=ctk.CTkFont(size=12, weight="bold"),
                     text_color=("black", "white")).grid(row=0, column=0, padx=(4, 10), sticky="w")
        ctk.CTkFrame(tab, height=1, fg_color=("black", "white")).grid(row=0, column=1, padx=(0, 5), pady=(4, 0), sticky="ew")

        top = ctk.CTkFrame(tab, fg_color="transparent")
        top.grid(row=1, column=0, columnspan=2, padx=10, pady=(2, 0), sticky="ew")
        self.switch_var = ctk.BooleanVar(value=False)       # off at every start
        self.switch = ctk.CTkSwitch(top, text="Find the mold first (no ink), then one pass at a time",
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
        # the picture of a look (v2); hidden unless a look card is shown. A plain tkinter label: tkinter's own
        # PhotoImage reads PNG, so no extra package is needed.
        import tkinter
        self.picture = tkinter.Label(card, bd=0, highlightthickness=0, bg="gray14")
        self.picture.grid(row=0, column=0, padx=4, pady=(4, 0))
        self.picture.grid_remove()
        self.card = ctk.CTkTextbox(card, width=392, height=252, wrap="word", font=small, fg_color="gray14",
                                   activate_scrollbars=True)
        self.card.grid(row=1, column=0, padx=4, pady=(4, 0), sticky="ew")
        for tag, colour in (("head", "#ffffff"), ("saw", "#d8d8d8"), ("wants", "#7fd1ff"), ("why", "#b9b9b9"),
                            ("warn", "#ffb347"), ("ink", "#c9a6ff"), ("label", "#8f8f8f"), ("mold", "#9be29b")):
            self.card.tag_config(tag, foreground=colour)
        buttons = ctk.CTkFrame(card, fg_color="transparent")
        buttons.grid(row=2, column=0, padx=4, pady=(2, 4), sticky="ew")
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

        self.history_label = ctk.CTkLabel(tab, text="Past proposals and what was chosen (newest first):",
                                          font=ctk.CTkFont(size=11), anchor="w")
        self.history_label.grid(row=4, column=0, columnspan=2, padx=10, sticky="w")
        self.history = ctk.CTkTextbox(tab, width=400, height=44, wrap="word", font=ctk.CTkFont(size=11))
        self.history.grid(row=5, column=0, columnspan=2, padx=6, pady=(0, 2), sticky="ew")
        self.history.configure(state="disabled")

        folder = self.folder_row = ctk.CTkFrame(tab, fg_color="transparent")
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
            self._card_rows([("label", "Switch it on to have the mold looked for before pass 1 (no ink) and to get a "
                                       "proposal after every pass. Nothing is ever sprayed without a button press.")])

    def _status(self, text, warn=False, log=True):
        self.status_var.set(text if len(text) <= 118 else text[:115].rstrip() + "...")
        try:
            self.status.configure(text_color="#ffb347" if warn else ("black", "white"))
        except Exception:
            pass
        if log:
            (self.H.logger.warning if warn else self.H.logger.info)(f"[AI] {text}")

    def _card_picture(self, png, low=False):
        """Shows a picture above the text of the card; None takes it away
        and gives the card its usual size again. While a picture is shown
        the list of past proposals and the folder line are hidden to make
        room for it (both are back with the next card). low: the picture
        is the lower one (see _picture_size), so the text gets its room."""
        try:
            if png is None:
                if self._photo is not None:
                    self.picture.grid_remove()
                    self.picture.configure(image="")
                    self._photo = None
                    self.card.configure(height=252)
                    self.history_label.grid()
                    self.history.grid()
                    self.folder_row.grid()
                return
            import base64
            import tkinter
            self._photo = tkinter.PhotoImage(master=self.H.root, data=base64.b64encode(png))
            self.picture.configure(image=self._photo)
            self.picture.grid()
            self.card.configure(height=194 + (self.PICTURE_H[0] - self.PICTURE_H[1] if low else 0))
            self.history_label.grid_remove()
            self.history.grid_remove()
            self.folder_row.grid_remove()
        except Exception:
            self.H.logger.debug("[AI] the picture could not be shown", exc_info=True)

    PICTURE_H = (150, 96)       # height of the card's picture, and of the lower one for a card with more text

    def _picture_size(self, low=False):
        """Pixels for the card's picture (the program may be scaled on a high-resolution screen)."""
        try:
            k = float(self.card._get_widget_scaling())
        except Exception:
            k = 1.0
        return int(round(384 * k)), int(round(self.PICTURE_H[1 if low else 0] * k))

    def _card_fits(self):
        """True when the whole text of the card is in view (nothing to scroll),
        or when that cannot be told because the card is not on the screen."""
        try:
            box = self.card._textbox
            if not box.winfo_viewable():
                return True
            self.card.update_idletasks()
            return float(box.yview()[1]) >= 0.999
        except Exception:
            return True

    def _card_rows(self, rows, picture=None, lower=None):
        """Fills the card. picture: PNG bytes shown above the text. lower: the
        same picture, less high; it is shown instead when the text would not
        fit under the usual one, so that nothing has to be scrolled."""
        self._card_text(rows, picture)
        if picture is not None and lower is not None and not self._card_fits():
            self._card_text(rows, lower, low=True)

    def _card_text(self, rows, picture=None, low=False):
        names = {"saw": "SAW  ", "wants": "WANTS  ", "why": "WHY  ", "warn": "WARNING  ", "ink": "INK  ",
                 "mold": "MOLD  "}
        self._card_picture(picture, low)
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

    def _set_buttons(self, approve=None, unchanged=None, stop=False, plain=False, tall=False, off="Approve"):
        """Button texts; None = greyed out. plain=True gives Approve and Run
        unchanged the grey of Stop job: after a pass with no ink seen, or one
        that could not be judged, no button that spends ink may look like the
        one to press. tall=True: the two-line buttons of the look card.
        off: what the first button reads while it is greyed out."""
        for button, text, idle, width in ((self.approve_button, approve, off, 196 if tall else 150),
                                          (self.unchanged_button, unchanged, "Run unchanged", 104 if tall else 150)):
            fg, hover = self._plain_look if plain else self._button_look[button]
            button.configure(text=text or idle, state="normal" if text else "disabled", fg_color=fg, hover_color=hover,
                             width=width, height=40 if tall else 28)
        self.stop_button.configure(state="normal" if stop else "disabled", height=40 if tall else 28)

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
        self._status("On, but not everything is ready (see below). Start Print first looks for the mold, without ink."
                     if missing else
                     "On. Start Print first looks for the mold (no ink), then sends the job one pass at a time.",
                     warn=bool(missing))
        for line in missing:
            self.H.logger.warning(f"[AI] {line}")
        self._card_rows([("label", "Nothing yet. Start Print first sends a look: the head goes to the work home with "
                                   "the trigger closed and the air on, and this card shows where the mold was found. "
                                   "Pass 1 is sprayed only after you confirm it, at the angle in your Trigger box. "
                                   "After each pass the card shows what was seen and what is proposed for the next.")]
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
        # v2: the starting trigger angle is the operator's, from the program's own box; never preset here
        angle, why = start_angle(H.servoDegreetb.get())
        if angle is None:
            return self._refuse(f"Not started: {why}. Enter the starting trigger angle for this airbrush there "
                                "(Dimensions tab), then press Start Print again.")
        if not H.AIR_CUT_VAR.get():
            return self._refuse("Not started: \"Auto Air\" (Additional tab) is switched off. The camera recorder keeps "
                                "pictures only while the job switches the air on, so neither the look nor a pass "
                                "could be read. Switch Auto Air on, or switch the AI controller off.")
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
        rel, reach = shape_middle(passes[0])
        self.job = {"passes": passes, "n": n, "k": 1, "done": 0, "total": (0.0, 0.0), "angle": angle, "angle0": angle,
                    "snapshot": H._current_gen_snapshot(), "snapshot0": H._current_gen_snapshot(),
                    "history": [], "known": [], "unclog_before": False, "last_end": None,
                    "t_request": 0.0, "gcode": "", "run_log": None,
                    "pass_open": False,       # a pass has begun and not finished (it may have spent ink)
                    # v2
                    "angle_start": angle,     # the operator's starting angle: the limits count from it
                    "cfg": job_cfg(self.cfg, angle),
                    "rel": rel, "reach": reach,       # middle of the sprayed shape (from the work home), its reach
                    "base": (0.0, 0.0),       # the shift confirmed at the look; "total" counts from there
                    "mold": None,             # the confirmed mold middle, mm from machine home
                    "looks": 0, "look": None,
                    "read": []}               # recording folders already read for this job: never matched again
        self.pending = None
        self.switch.configure(state="disabled")
        self._set_buttons()
        self._remember(f"JOB STARTED: {n} pass(es). First a look for the mold at the work home (no ink); then one job "
                       f"per pass. Starting trigger angle {angle:g} degrees, set by you.")
        self._start_look((H.WORK_HOME_X, H.WORK_HOME_Y))

    def _refuse(self, text):
        """A job that is not started: says why on the status line and the card."""
        self._status(text, warn=True)
        self._card_rows([("warn", text), ("label", "Nothing was sent to the machine.")])
        self._show_tab()

    # ---------- v2: the look before pass 1 (no ink) ----------
    def _same_but(self, a, b, angle=False, home=False):
        """Two of the host's settings snapshots are the same, leaving out
        the trigger-angle box and/or the work home."""
        if a == b:
            return True
        if not self._snap_ok or a is None or b is None or len(a) != len(b):
            return False
        skip = ({8} if angle else set()) | ({9, 10} if home else set())
        return all(x == y for i, (x, y) in enumerate(zip(a, b)) if i not in skip)

    def _start_look(self, pos, second=None):
        """Sends one look: trigger closed, machine home, travel to `pos`
        (mm from machine home), air on while the head stands still, air off,
        machine home. second: the mold middle of the look before, when this
        is the closer look that has to agree with it."""
        H, job = self.H, self.job
        if not self._machine_idle():
            return self._end_job("the look was not sent: the machine is not idle")
        x, y = float(pos[0]), float(pos[1])
        if not (0.0 <= x <= H.BED_SIZE_MM and 0.0 <= y <= H.BED_SIZE_MM):
            return self._end_job(f"the look was not sent: X {x:.1f}, Y {y:.1f} mm from machine home is off the bed")
        text = look_gcode(x, y, float(self.cfg["look_wait_s"]), H.TRAVEL_FEEDRATE, H.air_gcode(True),
                          H.air_gcode(False), H.AIR_OFF_SETTLE_MS)
        bad = look_file_problem(text)
        if bad:
            return self._end_job(f"the look was not sent: {bad}")
        try:
            with open(H.path_file, "w") as f:
                f.write(text)
            with open(H.path_file, "r", encoding="utf-8", errors="replace") as f:
                job["gcode"] = f.read()
        except OSError:
            return self._end_job("the file of the look could not be written")
        # the host's Start must send this file, not write the whole job over it; a look has no passes to count
        H._last_generated_params = H._current_gen_snapshot()
        H._pass_end_bytes = []
        H._path_segment_index = []
        try:
            H.path_viewer.attach_byte_offsets(H._path_segment_index)
        except Exception:
            H.logger.debug("[AI] preview not updated", exc_info=True)
        job["looks"] += 1
        job["look"] = {"pos": (x, y), "second": second, "home": (float(H.WORK_HOME_X), float(H.WORK_HOME_Y))}
        job["pass_open"] = False
        job["t_request"] = time.time()
        job["run_log"] = None
        self.pending = None
        self.phase = "look_starting"
        self._set_buttons()
        where = ("the work home" if second is None else "closer to the mold") + f" (X {x:.1f}, Y {y:.1f} mm from machine home)"
        self._card_rows([("label", f"Look {job['looks']}: the head goes to {where} with the trigger closed and "
                                   f"stands there for {float(self.cfg['look_wait_s']):g} s with the air on, so that "
                                   "the recorder keeps pictures. No ink is used. What was found appears here.")])
        self._status(f"Look {job['looks']}: sending it now (no ink: trigger closed, pump still). Head to {where}.")
        self.passthrough = True
        try:
            H.start_print()      # the host's own upload-and-start, with its home-switch check, unchanged
        finally:
            self.passthrough = False

    def _look_started(self):
        H, job = self.H, self.job
        self.phase = "look"
        x, y = job["look"]["pos"]
        note = (f"AI controller: LOOK {job['looks']} (not a spray run: trigger closed, no pump move, air on for "
                f"{float(self.cfg['look_wait_s']):g} s) with the head at X {x:.1f}, Y {y:.1f} mm from machine home")
        try:
            rec = H._current_run_record
            rec.num_passes = 0                       # a look is no pass
            rec.servo_angle = 0                      # ... and the trigger stays closed
            rec.comments = H.merge_comment(rec.comments, note)
            job["run_log"] = H._current_run_log_path
            if job["run_log"]:
                H.write_run_record_row(job["run_log"], asdict(rec))
        except Exception:
            H.logger.debug("[AI] run record not annotated", exc_info=True)
        self._status(f"Look {job['looks']} is running (no ink). Stop Print, Pause and E-STOP work as always.")

    def _look_done(self):
        job = self.job
        job["last_end"] = time.time()
        self.phase = "look_reading"
        self._status(f"Look {job['looks']} is done. Looking for its recording...")
        lk = job["look"]
        expect = lk["second"] or (lk["home"][0] + job["rel"][0], lk["home"][1] + job["rel"][1])
        args = {"n": job["looks"], "t_from": job["t_request"], "t_to": job["last_end"], "gcode": job["gcode"],
                "run_log": job["run_log"], "cfg": json.loads(json.dumps(self.cfg)), "head": lk["pos"],
                "expect": expect, "exclude": tuple(job["read"])}
        threading.Thread(target=self._look_thread, args=(self.token, args), daemon=True, name="ai-look").start()

    def _look_thread(self, token, a):
        """Off the GUI thread: waits for the recorder to finish the folder of
        this look, then reads it. Talks to the GUI only through the queue."""
        cfg = a["cfg"]
        try:
            deadline = a["t_to"] + float(cfg["recording_wait_s"])
            while True:
                path, words = match_recording(cfg["recordings_dir"], a["t_from"], a["t_to"],
                                              float(cfg["recording_slack_s"]), a["run_log"], a["gcode"], a["exclude"])
                done = path is not None and recording_finished(path)
                if done or time.time() >= deadline or self.token != token:
                    break
                time.sleep(0.5)
            if self.token != token:
                return
            if path is None:
                res = no_look(words)
            elif not done:
                res = no_look("the recorder had not finished the recording of the look when it was read", path)
            else:
                self.events.put((token, "status", f"Look {a['n']}: reading the pictures in "
                                                  f"{os.path.basename(os.path.dirname(path))}/{os.path.basename(path)}..."))
                with self._tools_lock:
                    if self._tools is None:
                        self._tools = (Tracker(), load_calibration())
                    tracker, cal = self._tools
                res = read_look(path, cfg, cal, a["head"], a["expect"], expect_gcode=a["gcode"])
        except Exception as e:      # a look that cannot be read is "mold not found", never a crash
            res = no_look(f"the look could not be read ({e.__class__.__name__}: {e})")
        self.events.put((token, "look", res))

    def _look_off_bed(self, dx, dy):
        """How the job, moved by (dx, dy), would leave the bed (any pass), or None."""
        for one in self.job["passes"]:
            off = self.H._path_off_bed(shifted_paths(one, dx, dy))
            if off:
                return off
        return None

    def _show_look(self, res):
        H, job = self.H, self.job
        lk, n = job["look"], job["looks"]
        if res.get("path"):
            job["read"].append(res["path"])
        plan, second_of = None, None
        try:
            plume = float(H.PLUME_WIDTH_MM)
        except Exception:
            plume = None
        if res["found"]:
            plan = plan_look(res, lk["home"], job["rel"], job["reach"], plume, self.cfg,
                             off_bed=self._look_off_bed, bed_mm=float(H.BED_SIZE_MM))
            if lk["second"] is not None:
                apart = math.hypot(res["mold"][0] - lk["second"][0], res["mold"][1] - lk["second"][1])
                if apart <= float(self.cfg["look_agree_mm"]) and not plan["problem"]:
                    # the confirm on the card before covered this: the closer look agrees, pass 1 goes
                    job["base"], job["mold"] = plan["shift"], res["mold"]
                    self._remember(f"Look {n} (closer): mold middle {_xy(res['mold'])} mm from machine home, "
                                   f"{apart:.2f} mm from the look before: agrees. Pass 1 is sent as confirmed.")
                    if res.get("path"):
                        self._to_file(f"   look {n} recording {res['path']}  ({res.get('seconds', 0):.1f} s to read)")
                    return self._start_pass()
        second_of = lk["second"]              # a closer look after which pass 1 was not started
        angle, _ = start_angle(H.servoDegreetb.get())
        png = look_picture(res, plan, job["passes"][0], lk["home"], self.cfg, plume, self._picture_size())
        low = look_picture(res, plan, job["passes"][0], lk["home"], self.cfg, plume, self._picture_size(True))
        self.pending = {"look": True, "res": res, "plan": plan, "home": lk["home"], "n": n, "second_of": second_of,
                        "ok": bool(plan is not None and not plan["problem"]), "png": png, "low": low, "shown": None,
                        "head": lk["pos"]}
        rows = look_rows(res, plan, n, angle, lk["home"], self.cfg, second_of, lk["pos"])
        for kind, text in rows:
            self._to_file(f"   look {n} {kind.upper():5s} {text}")
        if res.get("path"):
            self._to_file(f"   look {n} recording {res['path']}  ({res.get('seconds', 0):.1f} s to read)")
        self._remember(f"Look {n}: mold middle {_xy(res['mold'])} mm from machine home." if res["found"]
                       else f"Look {n}: mold not found ({res['why']}).")
        self.phase = "look_card"
        self._show_tab()             # first: the card is laid out for what is in view
        self._look_buttons()

    def _look_buttons(self):
        """Card, buttons and status line of a waiting look. They follow the
        Trigger box and the work home, which the operator may change while
        the card waits."""
        H, p = self.H, self.pending
        angle, why = start_angle(H.servoDegreetb.get())
        home = (float(H.WORK_HOME_X), float(H.WORK_HOME_Y))
        if p["shown"] == (angle, why, home):
            return
        p["shown"] = (angle, why, home)
        moved = home != p["home"]
        self._card_rows(look_rows(p["res"], p["plan"], p["n"], angle, p["home"], self.cfg, p["second_of"], p["head"]),
                        picture=p["png"], lower=p["low"])
        approve = None
        if p["ok"] and not moved and angle is not None:
            approve = (f"Confirm: one more look,\nthen pass 1 at {angle:g} degrees" if p["plan"]["closer"] is not None
                       else f"Confirm mold and\nspray pass 1 at {angle:g} degrees")
        self._set_buttons(approve=approve, unchanged="Look again", stop=True, tall=True,
                          off="Confirm mold\n(not possible from this look)")
        if moved:
            self._status(f"Work home changed to {_xy(home)} mm from machine home after this look: press Look again. "
                         "Nothing is sprayed.", warn=True)
        elif not p["ok"]:
            self._status("Mold not found: no pass can be sprayed from this look. Set the work home and press Look "
                         "again, or Stop job." if not p["res"]["found"] else
                         "This look cannot be used (see the card). Set the work home and press Look again, or Stop job.",
                         warn=True)
        elif angle is None:
            self._status(f"Waiting: {why}. Enter the starting trigger angle to go on.", warn=True)
        else:
            self._status(f"Look {p['n']} is done. Nothing is sprayed until you press Confirm (start angle "
                         f"{angle:g} degrees, from your Trigger box).")

    def _look_allowed(self):
        """Confirm and Look again count only while a look card waits, the
        machine is idle and no setting but the Trigger box and the work home
        was changed meanwhile."""
        if self.job is None or self.phase != "look_card" or self.pending is None or not self.pending.get("look"):
            return False        # second click of a double click, or nothing is waiting
        if not self._machine_idle():
            self._status(f"The machine is not idle ({self.H.machine_state.state.value}), so nothing was sent. "
                         "Press the button again when it is idle.", warn=True)
            return False
        if not self._same_but(self.H._current_gen_snapshot(), self.job["snapshot"], angle=True, home=True):
            self._end_job("a setting other than the Trigger box and the work home was changed while the look "
                          "waited, so nothing more was sent. Press Start Print to begin again")
            return False
        return True

    def _confirm_look(self):
        if not self._look_allowed():
            return
        H, p, job = self.H, self.pending, self.job
        angle, why = start_angle(H.servoDegreetb.get())
        if not p["ok"] or angle is None or (float(H.WORK_HOME_X), float(H.WORK_HOME_Y)) != p["home"]:
            p["shown"] = None
            return self._look_buttons()     # the button was not valid any more: nothing is sent
        self.phase = "deciding"
        self._set_buttons()
        job["angle"] = job["angle0"] = job["angle_start"] = angle      # the operator's, as it stands in the box now
        job["cfg"] = job_cfg(self.cfg, angle)
        job["snapshot"] = H._current_gen_snapshot()
        plan, res = p["plan"], p["res"]
        moved = ("no move needed" if plan["dist"] < 0.005 else f"job moved {direction_words(*plan['shift'])}")
        if plan["closer"] is not None:
            self._remember(f"Look {p['n']}: mold middle {_xy(res['mold'])} mm from machine home ({moved}). YOU CHOSE: "
                           f"CONFIRM at {angle:g} degrees; one more look from closer first.")
            return self._start_look(plan["closer"], second=res["mold"])
        job["base"], job["mold"] = plan["shift"], res["mold"]
        self._remember(f"Look {p['n']}: mold middle {_xy(res['mold'])} mm from machine home ({moved}). YOU CHOSE: "
                       f"CONFIRM, spray pass 1 at {angle:g} degrees.")
        self._start_pass()

    def _look_again(self):
        if not self._look_allowed():
            return
        H, p, job = self.H, self.pending, self.job
        self.phase = "deciding"
        self._set_buttons()
        job["snapshot"] = H._current_gen_snapshot()      # the work home or the Trigger box may have been changed
        self._remember(f"Look {p['n']}: YOU CHOSE: LOOK AGAIN from the work home {_xy((H.WORK_HOME_X, H.WORK_HOME_Y))} "
                       "mm from machine home.")
        self._start_look((H.WORK_HOME_X, H.WORK_HOME_Y))

    def _start_pass(self):
        H, job = self.H, self.job
        k, n = job["k"], job["n"]
        if not self._machine_idle():
            return self._end_job(f"pass {k} was not sent: the machine is not idle")
        if H._current_gen_snapshot() != job["snapshot"]:
            return self._end_job(f"a setting was changed while the job waited, so pass {k} was not sent. "
                                 "Press Start Print to begin again")
        shift = (job["base"][0] + job["total"][0], job["base"][1] + job["total"][1])
        paths = shifted_paths(job["passes"][k - 1], *shift)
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
        job["pass_open"] = False
        job["t_request"] = time.time()
        job["run_log"] = None
        self.phase = "starting"
        if k == 1:
            self._card_rows([("label", f"Pass 1 of {n} is running at {job['angle']:g} degrees, centred on the mold "
                                       f"confirmed at the look ({_xy(job['mold'])} mm from machine home). The proposal "
                                       "for the next pass appears here when it is done.")])
        self._status(f"Pass {k} of {n}: sending it ({job['angle']:g} degrees, path centre {_total_words(job['total'])}).")
        self.passthrough = True
        try:
            H.start_print()      # the host's own upload-and-start, unchanged
        finally:
            self.passthrough = False

    def _write_pass(self, paths):
        """Writes the job file for ONE pass with the host's own, unchanged
        write_gcode(): its start (trigger and air off, homing, pump set-up,
        pump position zeroed with G92 Z0), the pass, and its end (trigger and
        air off, back to machine home). The pump moves of the pass are the
        ones the host writes for that pass of the whole job (it works them
        out per pass); this file does not read or change them."""
        H = self.H
        passes_setting = H.NUM_PASSES
        H.NUM_PASSES = 1        # this file holds ONE pass: a pause inside it is not a pass boundary
        try:
            return bool(H.write_gcode(H.path_file, paths))
        finally:
            H.NUM_PASSES = passes_setting

    # ---------- ink: passes are counted, no volume is read or worked out ----------
    def _ink(self):
        """For ink_line(): only whether the pump is switched on in this job.
        No amount is read from the host: its pump volumes are known to be
        incorrect."""
        try:
            return {"pump": bool(self.H.PUMP_ENABLED_VAR.get())}
        except Exception:
            return {"pump": True}

    def _spots(self, job=None):
        return [h["spot"] for h in (job or self.job)["history"]]

    def _pass_started(self):
        H, job = self.H, self.job
        self.phase = "pass"
        job["pass_open"] = True
        note = (f"AI controller: pass {job['k']} of {job['n']}, path centre {_total_words(job['total'])}, "
                f"trigger {job['angle']:g} deg; job centred on the mold middle of the look, X {job['mold'][0]:.1f} "
                f"Y {job['mold'][1]:.1f} mm from machine home (job moved X {job['base'][0]:+.2f} Y {job['base'][1]:+.2f} "
                "mm; work home unchanged)")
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
                self._remember("Unclog was run by hand while the job waited.")
            return
        if self.phase in ("look_starting", "look"):
            if reason == "completed":
                self._look_done()
            else:
                self._end_job(f"look {job['looks']} ended early ({REASON_WORDS.get(reason, reason)}); no ink was used")
            return
        if self.phase in ("starting", "pass"):
            job["pass_open"] = True      # a run ended: its pass had begun, even if the clock had not seen it yet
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
        job["pass_open"] = False
        self.phase = "reading"
        self._status(f"Pass {job['k']} of {job['n']} is done. Looking for its recording...")
        args = {"k": job["k"], "t_from": job["t_request"], "t_to": job["last_end"], "gcode": job["gcode"],
                "run_log": job["run_log"], "cfg": json.loads(json.dumps(self.cfg)), "exclude": tuple(job["read"])}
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
                                              float(cfg["recording_slack_s"]), a["run_log"], a["gcode"], a["exclude"])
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
        if m.get("path"):
            job["read"].append(m["path"])
        nxt = job["passes"][k] if k < n else None
        bx, by = job["base"]
        fits = (lambda tx, ty: H._path_off_bed(shifted_paths(nxt, bx + tx, by + ty))) if nxt is not None else None
        # job["cfg"]: the settings with the angle limits worked out from the operator's starting angle
        p = build_proposal(m, {"pass_no": k, "passes": n, "total": job["total"], "angle": job["angle"],
                               "history": job["history"], "known_changes": job["known"],
                               "unclog_before": job["unclog_before"], "ink": self._ink()}, job["cfg"], fits)
        job["history"], job["known"], job["unclog_before"] = p["history"], p["known_changes"], False
        self.pending = p
        rows = proposal_lines(p)
        lo, hi = job["cfg"]["angle_min_deg"], job["cfg"]["angle_max_deg"]
        rows.append(("mold", f"Confirmed at the look: its middle is {_xy(job['mold'])} mm from machine home; the job "
                             f"is centred on it. Angle: you started at {job['angle_start']:g} degrees; the AI stays "
                             f"between {lo:g} and {hi:g}."))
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
        if self.phase == "look_card":
            return self._confirm_look()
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
        if self.phase == "look_card":
            return self._look_again()
        if not self._answer_allowed() or self.pending.get("after_unclog"):
            return
        p = self.pending
        self.phase = "deciding"
        self._set_buttons()
        self._remember(f"Pass {p['pass_no']}/{p['passes']}: wet spot {SPOT_WORDS[p['spot']]}. Proposed: {p['wants']} "
                       f"YOU CHOSE: RUN UNCHANGED.")
        self._next_pass()

    def _on_stop(self):
        if self.job is not None and self.phase == "look_card":
            self._remember(f"Look {self.job['looks']}: YOU CHOSE: STOP.")
            return self._end_job("you stopped it at the look; no pass was run", keep_card=False)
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
        self.pending = {"after_unclog": True, "pass_no": k, "passes": n, "spot": UNKNOWN, "wants": "", "warn": "",
                        "ink": ink_after_unclog(self._ink(), self._spots(), k)}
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
        cut = bool(job["pass_open"]) or (self.phase == "starting" and bool(H._run_active))
        ink = ink_summary(dict(self._ink(), cut=cut), self._spots(job), job["done"], job["n"])
        self.token += 1                      # anything still on its way is dropped
        self.job, self.phase = None, "idle"
        self._set_buttons()
        text = f"JOB ENDED: {why}. Passes run: {job['done']} of {job['n']}."
        if ink:
            text += f" Ink: {ink}"
        if math.hypot(job["base"][0] + job["total"][0], job["base"][1] + job["total"][1]) >= 0.005:
            text += (" The job file goes back to the unmoved job; the saved work home "
                     f"({_xy((H.WORK_HOME_X, H.WORK_HOME_Y))} mm from machine home) was never changed.")
        # v2: the Trigger box gets the operator's own starting angle back
        angle_text = ""
        snapshot = job["snapshot"]
        if job["done"] or job["pass_open"]:
            angle_text = f"Trigger angle last in use: {job['angle']:g} degrees."
        if job["angle"] != job["angle_start"]:
            try:
                if str(H.servoDegreetb.get()).strip() == str(int(round(job["angle"]))):
                    H.servoDegreetb.delete(0, "end")
                    H.servoDegreetb.insert(0, str(int(round(job["angle_start"]))))
                    now = H._current_gen_snapshot()
                    if self._same_but(now, snapshot, angle=True):
                        snapshot = now           # only our own change: the unmoved job file is put back with it
                    angle_text += (f" The Trigger box is back at your starting angle, {job['angle_start']:g} degrees.")
                else:
                    angle_text += (f" You started at {job['angle_start']:g} degrees; the Trigger box was changed by "
                                   "hand meanwhile and is left as it is.")
            except Exception:
                H.logger.debug("[AI] trigger angle not put back", exc_info=True)
        if angle_text:
            text += " " + angle_text.strip()
        self._remember(text)
        self._status(f"Job ended: {why}. Passes run: {job['done']} of {job['n']}.", warn=not ok)
        if not keep_card:
            self._card_rows([("label", text)])
        else:
            rows = [(kind, ink if (kind == "ink" and ink) else row) for kind, row in self._rows]     # the job's count
            if angle_text:
                rows.append(("label", angle_text.strip()))
            self._card_rows(rows)
        H._last_generated_params = None      # whatever happens next, a later Start writes the whole job afresh
        self.restore = {"snapshot": snapshot, "until": time.time() + 60.0, "local": False}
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
            elif kind == "look" and self.phase == "look_reading":
                self._show_look(payload)
        job = self.job
        if job is not None:
            waited = time.time() - job["t_request"]
            if self.phase == "look_starting":
                if H._run_active and H._current_run_record is not None and not H._unclog_active:
                    self._look_started()
                elif self._dialog_open():
                    job["t_request"] = time.time()      # the host is asking something (home switch): the clock waits
                elif waited > float(self.cfg["start_timeout_s"]):
                    self._end_job(f"look {job['looks']} did not start within {self.cfg['start_timeout_s']:g} s "
                                  "(the log box says why)")
            elif self.phase == "look_card":
                self._look_buttons()
            elif self.phase == "starting":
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
def closed_tip_offset(rec, tip, cfg, open_shift):
    """How far the nozzle tip is seen from where the passes of a recording
    show it while the trigger is closed: from the pauses between passes
    (air on, trigger closed, at least 8 pictures). None when the recording
    has no such pause."""
    kind = [q.get("kind") or "" for q in rec.rows]
    out, i = [], 0
    while i < len(kind):
        if kind[i] == "air" and rec.angle[i] == 0:
            j = i
            while j + 1 < len(kind) and kind[j + 1] == "air" and rec.angle[j + 1] == 0:
                j += 1
            if j - i + 1 >= 8:
                keep, bgr = rec.pictures(list(range(i, j + 1))[-12:])
                if len(keep) >= 4:
                    med = np.median([cv2.cvtColor(b, cv2.COLOR_BGR2GRAY) for b in bgr], 0).astype(np.float32)
                    sh, tq = tip_shift(med, tip, cfg)
                    if tq >= cfg["tip_match_min"]:
                        out.append(sh)
            i = j + 1
        else:
            i += 1
    if not out:
        return None
    return np.median(out, 0) - np.array(open_shift, float)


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
    # v2: where the tip is seen while the trigger is closed (the pauses between passes), for the look
    open_sh = np.median([tip_shift(m, tip, cfg)[0] for m in meds], 0)
    closed = closed_tip_offset(rec, tip, cfg, open_sh)
    if closed is None and old.get("closed") is not None:
        closed = np.array(old["closed"], float)
        note += "; tip with the trigger closed: kept from the old file (this recording has no pause between passes)"
    elif closed is None:
        note += ("; tip with the trigger closed: not in this recording (no pause between passes), the setting "
                 "tip_closed_px is used")
    else:
        note += f"; tip with the trigger closed: ({closed[0]:+.1f}, {closed[1]:+.1f}) px from where the passes show it"
    if closed is None:
        np.savez(out_path, tip=tip, spot=spot)
    else:
        np.savez(out_path, tip=tip, spot=spot, closed=np.array(closed, float))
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


def describe_look(folder, cfg, picture_file=None):
    """What a look would make of one recording, as plain lines (command
    line; nothing is sent anywhere). The head position is the first travel
    move of the recording's job file: the look's own position in a look, the
    work home in an ordinary job, whose pictures with the air on and the
    trigger closed (the pause between passes) are then read like a look."""
    try:
        with open(os.path.join(folder, "job.gcode"), "r", encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError:
        return ["the recording has no job.gcode, so the head position is not known"]
    m = re.search(r"(?m)^G0\s+X(-?[\d.]+)\s+Y(-?[\d.]+)", text)
    if m is None:
        return ["the job file of the recording has no travel move to a work home"]
    head = (float(m.group(1)), float(m.group(2)))
    vx, vy = cfg["look_view_mm"]
    ax, ay = cfg["aim_offset_mm"]
    look = read_look(folder, cfg, load_calibration(), head, (head[0] + vx + ax, head[1] + vy + ay))
    lines = [f"head at {_xy(head)} mm from machine home (the first travel move of the job file)"]
    if not look["found"]:
        lines.append(f"mold not found: {look['why']}")
    else:
        used, of = look["pictures"]
        lines.append(f"mold found: opening {look['opening_mm']:.2f} mm across, its middle {look['mold'][0]:.2f}, "
                     f"{look['mold'][1]:.2f} mm from machine home = {_xy(look['view'], True)} mm from the head; the two "
                     f"finders are {look['apart_mm']:.2f} mm apart; {used} of {of} still pictures; "
                     f"{look['seconds']:.1f} s")
        off = math.hypot(look["view"][0] - vx, look["view"][1] - vy)
        lines.append(f"this view is {off:.1f} mm from the one the reading was checked in "
                     f"({'a job would take one more look from closer' if off > cfg['look_proven_mm'] else 'no second look needed'})")
    if picture_file:
        png = look_picture(look, None, None, head, cfg, None, (768, 300))
        if png is None:
            lines.append("no picture to write")
        else:
            with open(picture_file, "wb") as f:
                f.write(png)
            lines.append(f"picture written: {picture_file}")
    return lines


def _main(argv):
    if len(argv) >= 2 and argv[0] == "selfcheck":
        argv = argv[:1]
    if not argv or argv[0] not in ("measure", "look", "calibrate", "selfcheck"):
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
    if argv[0] == "look":
        for ln in describe_look(argv[1], cfg, argv[2] if len(argv) > 2 else None):
            print(ln)
        return 0
    m = measure_recording(argv[1], cfg, load_calibration(), Tracker())
    for ln in describe(m, cfg):
        print(ln)
    return 0


if __name__ == "__main__":
    sys.exit(_main(sys.argv[1:]))
