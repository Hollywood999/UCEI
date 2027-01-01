"""A stand-in for the camera recorder, for the tests. When the fake printer
starts a job it writes a recording folder the way the real recorder does
(<root>/<day>/<time>_<kind>/ with frames/, frames.csv, job.gcode, meta.json),
either with generated pictures or with the pictures of a real recorded pass.

Generated pictures: a plate with a round opening that moves as the job's own
G-code says, seen by a camera that rides with the brush; the nozzle tip and
the wet spot stay put in the picture. They are simple, but they are measured
by exactly the code that measures the real ones.

Version 2: a job file that is a look (trigger closed, one travel move, air
on while the head stands still) gets a recording of a look: one picture at
machine home, still pictures of the whole view with the air on, one more at
machine home. The stand-in keeps ONE simulated mold at a fixed place on the
bed (mm from machine home), so a later look from another head position, and
the passes after it, show that same mold from where the head then is."""
import csv
import json
import math
import os
import re
import shutil
import sys
import threading
import time
from datetime import datetime

import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ai_controller as ai
import look_scene

COLUMNS = ["file", "kind", "epoch", "time", "frame_age_s", "filepos", "gcode_line", "air_on", "trigger_angle",
           "x_mm", "y_mm", "z_mm", "octoprint_state"]


def _plate(rng, substrate, mask, opening=27, size=(700, 800)):
    """The sample as the camera would see it standing still: the mask (the
    mold) with its round opening in the middle, the substrate showing through
    the opening, a light rim around it, and a soft texture over everything."""
    h, w = size
    tex = cv2.GaussianBlur(rng.normal(0, 1, (h, w)).astype(np.float32), (0, 0), 9)
    tex = tex / (tex.std() + 1e-9) * 3.0
    cy, cx = h // 2, w // 2
    yy, xx = np.mgrid[0:h, 0:w]
    r = np.hypot(xx - cx, yy - cy)
    inside = np.clip((opening - r) / 1.5, 0, 1)[..., None]
    rim = np.exp(-0.5 * ((r - opening - 2.0) / 1.2) ** 2)[..., None]
    img = (np.array(mask, np.float32) * (1 - inside) + np.array(substrate, np.float32) * inside
           + tex[..., None] + 25.0 * rim)
    return img, (cx, cy)


def sample_gcode(centre=(100.0, 100.0), half=5.0, rows=7, feed=200, angle=29):
    """A small job of the controller's own kind (trigger open, zig-zag lines,
    trigger closed), for making recordings without the GUI."""
    cx, cy = centre
    out = ["G21", "G90", "M280 P0 S0", "G28 X Y", "G92 Z0", f"G0 X{cx - half:.2f} Y{cy - half:.2f} F800",
           "M400", f"M280 P0 S{angle}", "G4 P250"]
    for i in range(rows):
        y = cy - half + 2 * half * i / (rows - 1)
        xs = (cx - half, cx + half) if i % 2 == 0 else (cx + half, cx - half)
        out.append(f"G1 X{xs[0]:.2f} Y{y:.2f} F{feed}")
        out.append(f"G1 X{xs[1]:.2f} Y{y:.2f} F{feed}")
    out += ["M400", "M280 P0 S0", "G28 X Y"]
    return "\n".join(out) + "\n"


def synthetic_pass(folder, gcode_text, cfg, e_mm=(0.0, 0.0), ink=1.2, plate=(170, 172, 168), mask=(118, 120, 116),
                   ink_channels=(1, 1, 1), tip_shift=(0.0, 0.0), start_delay=0.3, fps=2.0, seed=1, wide_px=5.0,
                   garbage=False):
    """Writes frames/ and frames.csv for the first sprayed stretch of the job.

    e_mm          how far the path centre is from where it should be (machine mm): the reading to expect
    ink           how much darker the wet spot is than the plate, in % (0 = no ink arrives)
    plate         colour of the substrate in the opening (B, G, R, 0-255); mask: colour around it
    ink_channels  which colour channels the ink darkens (1, 1, 1 = a grey or black ink)
    tip_shift     the brush put back differently: nozzle tip and landing place moved by this many pixels"""
    rng = np.random.default_rng(seed)
    layers = ai.gcode_layers(gcode_text)
    os.makedirs(os.path.join(folder, "frames"), exist_ok=True)
    rows = []
    W, H = cfg["frame_size"]
    x0, y0, x1, y1 = cfg["crop"]
    cw, ch = x1 - x0, y1 - y0
    A = np.array(cfg["map_px_per_mm"], float)
    spot = np.array(cfg["spot_px"], float) + np.array(tip_shift, float)
    base = time.time()

    def save(name, kind, t, angle, crop):
        frame = np.full((H, W, 3), 90, np.uint8)
        frame[y0:y1, x0:x1] = np.clip(crop + rng.normal(0, 1.2, crop.shape), 0, 255).astype(np.uint8)
        path = os.path.join(folder, "frames", name)
        if garbage:
            with open(path, "wb") as f:
                f.write(b"this is not a picture")
        else:
            cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tofile(path)
        rows.append({"file": name, "kind": kind, "epoch": f"{base + t + 0.08:.3f}",
                     "time": datetime.fromtimestamp(base + t).strftime("%H:%M:%S.%f")[:-3], "frame_age_s": "0.080",
                     "filepos": "", "gcode_line": "", "air_on": int(kind == "air"), "trigger_angle": f"{angle:.1f}",
                     "x_mm": "", "y_mm": "", "z_mm": "", "octoprint_state": "Printing"})

    img, (pcx, pcy) = _plate(rng, plate, mask)
    yy, xx = np.mgrid[0:ch, 0:cw]
    ty0, ty1, tx0, tx1 = cfg["tip_rect"]

    def view(at, wet):
        """The crop with the opening at `at`; the tip and the wet spot are fixed in the picture."""
        M = np.float32([[1, 0, at[0] - pcx], [0, 1, at[1] - pcy]])
        crop = cv2.warpAffine(img, M, (cw, ch), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        if wet:
            blob = np.exp(-0.5 * (((xx - spot[0]) ** 2 + (yy - spot[1]) ** 2) / wide_px ** 2))
            for k in range(3):
                if ink_channels[k]:
                    crop[..., k] *= 1.0 - wet / 100.0 * blob
        # the nozzle tip: a light wedge with a dark edge, riding with the camera
        return look_scene.draw_tip(crop, cfg, tip_shift)

    if not layers:
        save("00000_before.jpg", "before", 0.0, 0.0, view(spot, 0))
    else:
        L = layers[0]
        pts = L["pts"]
        T = ai.path_times(pts)
        c = ai.path_centre(pts)
        b = spot - A @ np.array(e_mm, float)
        first = (ai.path_at(pts, T, np.array([0.0])) - c) @ A.T + b
        save("00000_before.jpg", "before", 0.0, 0.0, view(first[0], 0))
        n = max(3, int(math.ceil((T[-1] + start_delay) * fps)))
        for i in range(n):
            t = i / fps
            at = ((ai.path_at(pts, T, np.array([t - start_delay])) - c) @ A.T + b)[0]
            save(f"{i + 1:05d}_air.jpg", "air", 2.0 + t, L["angle"], view(at, ink))
        save(f"{n + 1:05d}_after.jpg", "after", 2.0 + n / fps + 1.0, 0.0, view(at, ink))
    with open(os.path.join(folder, "frames.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(rows)
    return len(rows)


def look_head(gcode_text):
    """(x, y) of the one travel move of a look file, and the seconds it waits with the air on."""
    m = re.search(r"(?m)^G0\s+X(-?[\d.]+)\s+Y(-?[\d.]+)", gcode_text)
    w = re.search(r"(?m)^G4\s+S([\d.]+)", gcode_text)
    return (float(m.group(1)), float(m.group(2))), (float(w.group(1)) if w else 0.0)


def synthetic_look(folder, gcode_text, cfg, mold=None, moving=0, restless=0.0, fps=2.0, seed=1, garbage=False,
                   tip_shift=(0.0, 0.0), pictures=None, mask=None, needle=None, **scene):
    """Writes frames/ and frames.csv for a look job.

    mold      (x, y) of the middle of the simulated mold's opening, mm from machine home; None: no mold in view
    moving    the first so many pictures with the air on are taken while the head is still arriving
    restless  the head never stands still: every picture is moved by up to this many mm
    pictures  how many pictures with the air on (default: the look's waiting time at `fps`)
    mask      colour of the mold plate (the name the pass pictures use); other keys: see look_scene.look_scene()
    needle    where the nozzle tip is seen while the trigger is closed, pixels from where the pictures of a
              pass show it. Default: as on the machine (the setting tip_closed_px); in a look the trigger is
              always closed.
    Returns the number of pictures written."""
    rng = np.random.default_rng(seed)
    head, wait = look_head(gcode_text)
    os.makedirs(os.path.join(folder, "frames"), exist_ok=True)
    rows = []
    base = time.time()
    if mask is not None:
        scene.setdefault("plate", mask)
    scene["needle"] = tuple(cfg["tip_closed_px"]) if needle is None else tuple(needle)
    A = np.array(cfg["map_px_per_mm"], float)

    def save(name, kind, t, img, x="", y=""):
        path = os.path.join(folder, "frames", name)
        if garbage:
            with open(path, "wb") as f:
                f.write(b"this is not a picture")
        else:
            cv2.imencode(".jpg", look_scene.shoot(img, rng, jpeg=0), [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tofile(path)
        rows.append({"file": name, "kind": kind, "epoch": f"{base + t + 0.08:.3f}",
                     "time": datetime.fromtimestamp(base + t).strftime("%H:%M:%S.%f")[:-3], "frame_age_s": "0.080",
                     "filepos": "", "gcode_line": "", "air_on": int(kind == "air"), "trigger_angle": "0.0",
                     "x_mm": x, "y_mm": y, "z_mm": "", "octoprint_state": "Printing"})

    bed = {k: v for k, v in scene.items() if k in ("bed", "bright", "tilt", "shadow", "needle")}
    at_home = look_scene.look_scene(cfg, None, seed=seed + 1000, tip_shift=tip_shift, **bed)
    save("00000_before.jpg", "before", 0.0, at_home)
    n = int(pictures) if pictures is not None else max(2, int(round(wait * fps)) + 1)
    p0 = None if mold is None else np.array(look_scene.opening_pixel(cfg, head, mold, tip_shift))
    still = look_scene.look_scene(cfg, None if p0 is None else tuple(p0), seed=seed, tip_shift=tip_shift, **scene)
    hx, hy = f"{head[0]:.2f}", f"{head[1]:.2f}"
    for i in range(n):
        img = still
        off = np.zeros(2)
        if i < moving:                       # still arriving: the plate is seen where it was a moment before
            off = off + A @ np.array([-(moving - i) * 4.0, (moving - i) * 2.5])
        if restless:
            off = off + A @ (rng.uniform(-1, 1, 2) * restless)
        if p0 is not None and np.abs(off).sum() > 0:
            img = look_scene.look_scene(cfg, tuple(p0 + off), seed=seed, tip_shift=tip_shift, **scene)
        save(f"{i + 1:05d}_air.jpg", "air", 2.0 + i / fps, img, hx, hy)
    save(f"{n + 1:05d}_after.jpg", "after", 2.0 + n / fps + 3.0, at_home)
    with open(os.path.join(folder, "frames.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        w.writerows(rows)
    return len(rows)


def replay_pass(folder, source, layer, cfg):
    """Copies the pictures of one sprayed stretch (layer 1, 2, ...) of a real
    recording, with their rows of frames.csv, into a new recording folder."""
    rec = ai.Recording(source, cfg)
    if rec.problem:
        raise RuntimeError(rec.problem)
    os.makedirs(os.path.join(folder, "frames"), exist_ok=True)
    keep = [i for i in range(len(rec.rows)) if rec.layer[i] == layer]
    with open(os.path.join(folder, "frames.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rec.rows[0].keys()))
        w.writeheader()
        for i in keep:
            w.writerow(rec.rows[i])
            shutil.copyfile(os.path.join(source, "frames", rec.rows[i]["file"]),
                            os.path.join(folder, "frames", rec.rows[i]["file"]))
    return len(keep)


def replay_look(folder, source, cfg, pause=1):
    """Copies, from a real recording of a job with several passes, what a look records: the pictures of
    one pause between two passes (pause 1 is the one after pass 1: the head parked at the work home, the
    air on, the trigger closed) and the pictures taken before and after the job, with their rows of
    frames.csv. The head of the look must stand where the recorded job had its work home."""
    rec = ai.Recording(source, cfg)
    if rec.problem:
        raise RuntimeError(rec.problem)
    kind = [q.get("kind") or "" for q in rec.rows]
    first = int(np.where(rec.layer == pause)[0][-1]) + 1
    last = int(np.where(rec.layer == pause + 1)[0][0])
    where = (rec.rows[last - 1].get("x_mm"), rec.rows[last - 1].get("y_mm"))       # the park, not the way there
    keep = ([i for i, k in enumerate(kind) if k == "before"][:1]
            + [i for i in range(first, last) if kind[i] == "air" and rec.angle[i] == 0
               and (rec.rows[i].get("x_mm"), rec.rows[i].get("y_mm")) == where]
            + [i for i, k in enumerate(kind) if k == "after"][-1:])
    os.makedirs(os.path.join(folder, "frames"), exist_ok=True)
    with open(os.path.join(folder, "frames.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rec.rows[0].keys()))
        w.writeheader()
        for i in keep:
            w.writerow(rec.rows[i])
            shutil.copyfile(os.path.join(source, "frames", rec.rows[i]["file"]),
                            os.path.join(folder, "frames", rec.rows[i]["file"]))
    return len(keep)


class FakeRecorder:
    """Writes one recording per job the fake printer runs.

    plan -- one dict per spray job, in order (the last one repeats). Keys:
        mode       "synthetic" (default) | "replay" | "none" | "garbage" | "wrong" | "unfinished"
        e0_mm      where the spray lands while the path is where the FIRST job put it. The pictures of a
                   later job then show e0 minus the distance its path was moved: the generated machine
                   reacts to a shifted path as the real one would (moving the path by +s lowers the
                   reading by s), so a shift sent with the wrong sign makes the next reading worse.
        any argument of synthetic_pass(); for "replay": source, layer
        With neither e0_mm nor e_mm, and a simulated mold on the bed (see look), the pictures show what
        that mold gives: the reading is the mold middle minus the middle of the path that was sent.
    look -- one dict per LOOK job, in order (the last one repeats). Keys:
        mode       "synthetic" (default) | "none" | "garbage" | "wrong" | "unfinished" | "no_mold" (the
                   plate is in view, its opening is not) | "replay" (real pictures: source, pause; see
                   replay_look())
        view       puts the simulated mold at this (x, y) mm from the head of this look. Without it the mold
                   stays where an earlier look put it; the very first look has (3.5, -1.0).
        moved      the mold is moved by this (x, y) mm before this look (somebody bumped the plate)
        any argument of synthetic_look()
    truth -- the reading each generated recording should give (None where there is none)
    looks -- one dict per look job: head, mold (where the simulated mold really was, or None), mode"""

    FIRST_VIEW = (3.5, -1.0)

    def __init__(self, fake, root, cfg, plan=None, look=None):
        self.fake, self.root, self.cfg = fake, root, cfg
        self.plan = plan or [{}]
        self.look_plan = look or [{}]
        self.jobs = 0
        self.centre0 = None
        self.mold = None
        self.truth = []
        self.looks = []
        self.folders = []
        self._work = {}
        fake.on_job_start.append(self._start)
        fake.on_job_end.append(self._end)

    def _look_step(self, text):
        """The plan of this look job; places the simulated mold."""
        step = dict(self.look_plan[min(len(self.looks), len(self.look_plan) - 1)])
        mode = step.pop("mode", "synthetic")
        head, _ = look_head(text)
        view, moved = step.pop("view", None), step.pop("moved", None)
        if mode == "replay":                 # real pictures: where the mold was is not known here
            self.looks.append({"head": list(head), "mold": None, "mode": mode})
            return mode, step
        if view is None and self.mold is None:
            view = self.FIRST_VIEW
        if view is not None:
            self.mold = (head[0] + float(view[0]), head[1] + float(view[1]))
        if moved is not None:
            self.mold = (self.mold[0] + float(moved[0]), self.mold[1] + float(moved[1]))
        step["mold"] = None if mode == "no_mold" else self.mold
        self.looks.append({"head": list(head), "mold": None if self.mold is None else list(self.mold), "mode": mode})
        return mode, step

    def _start(self, name, data):
        now = datetime.now()
        unclog = name.lower().startswith("unclog")
        text = data.decode("utf-8", "replace")
        look = not unclog and not ai.gcode_layers(text) and ai.look_file_problem(text) == ""
        if look:
            mode, step = self._look_step(text)
        else:
            if not unclog:
                self.jobs += 1
            step = dict(self.plan[min(self.jobs, len(self.plan)) - 1]) if not unclog else {"mode": "synthetic", "ink": 0}
            mode = step.pop("mode", "synthetic")
            e0 = step.pop("e0_mm", None)
            layers = ai.gcode_layers(text) if not unclog else []
            centre = ai.path_centre(layers[0]["pts"]) if layers else np.zeros(2)
            if e0 is not None and not unclog:
                if self.centre0 is None:
                    self.centre0 = centre
                step["e_mm"] = tuple(float(v) for v in (np.array(e0, float) - (centre - self.centre0)))
            elif not unclog and "e_mm" not in step and self.mold is not None and layers:
                step["e_mm"] = tuple(float(v) for v in (np.array(self.mold, float) - centre))
            if not unclog:
                self.truth.append(list(step["e_mm"]) if mode == "synthetic" and "e_mm" in step else None)
        if mode == "none":
            return
        folder = os.path.join(self.root, now.strftime("%Y-%m-%d"), now.strftime("%H-%M-%S") + ("_unclog" if unclog else "_raster"))
        k = 1
        while os.path.exists(folder):
            k += 1
            folder = folder + f"_{k}"
        os.makedirs(folder)
        self.folders.append(folder)
        with open(os.path.join(folder, "job.gcode"), "w", newline="", encoding="utf-8") as f:
            f.write("G21\nG90\nG28 X Y\n; some other job\n" if mode == "wrong" else text)
        meta = {"job_name": name, "recorder_start": now.isoformat(timespec="seconds"),
                "recorder_start_epoch": round(time.time(), 3), "gcode_copy": "job.gcode"}
        with open(os.path.join(folder, "meta.json"), "w", encoding="utf-8") as f:
            json.dump(meta, f)

        def work():
            try:
                if look and mode == "replay":
                    replay_look(folder, step["source"], self.cfg, int(step.get("pause", 1)))
                elif look:
                    synthetic_look(folder, text, self.cfg, garbage=(mode == "garbage"), seed=100 + len(self.looks), **step)
                elif mode == "replay":
                    replay_pass(folder, step["source"], int(step.get("layer", 1)), self.cfg)
                else:
                    step.pop("source", None)
                    step.pop("layer", None)
                    synthetic_pass(folder, text, self.cfg, garbage=(mode == "garbage"), seed=self.jobs, **step)
            except Exception as e:
                with open(os.path.join(folder, "recorder_error.txt"), "w") as f:
                    f.write(repr(e))
        t = threading.Thread(target=work, daemon=True)
        t.start()
        self._work[name] = (t, folder, meta, mode)

    def _end(self, name, how):
        if name not in self._work:
            return
        t, folder, meta, mode = self._work.pop(name)

        def finish():
            t.join()
            if mode == "unfinished":
                return
            meta["final_state"] = {"done": "operational", "cancelled": "cancelled", "error": "error"}.get(how, how)
            tmp = os.path.join(folder, "meta.json.tmp")
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(meta, f)
            os.replace(tmp, os.path.join(folder, "meta.json"))
        threading.Thread(target=finish, daemon=True).start()
