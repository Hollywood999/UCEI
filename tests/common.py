"""Shared by the tests: where things are, how a GUI session is run in the
sandbox, and how the generated-picture calibration is made."""
import atexit
import json
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
BASELINE = "7879dd4"          # the upstream commit the AI controller was added to
AI_FILES = ["ai_controller.py", "ai_tracker.onnx"]

# Real recordings are not part of the repository. Tests that need them are
# skipped unless these point at them:
#   SPRAYER_TEST_RECORDINGS   folder with <day>/<time>_raster/ recordings
#   SPRAYER_TEST_CALIBRATION  the ai_calibration.npz that belongs to them
RECORDINGS = os.environ.get("SPRAYER_TEST_RECORDINGS") or ""
CALIBRATION = os.environ.get("SPRAYER_TEST_CALIBRATION") or ""

_tmp = None


def tmp_root():
    global _tmp
    if _tmp is None:
        _tmp = tempfile.mkdtemp(prefix="sprayer_ai_tests_")
    return _tmp


def cleanup():
    if _tmp and not os.environ.get("SPRAYER_TEST_KEEP"):
        shutil.rmtree(_tmp, ignore_errors=True)


atexit.register(cleanup)


def have_cv():
    try:
        import numpy  # noqa: F401
        import cv2  # noqa: F401
        return True
    except Exception:
        return False


def have_display():
    try:
        import tkinter
        r = tkinter.Tk()
        r.destroy()
        return True
    except Exception:
        return False


def original_script():
    """sprayer_controller.py as it was before the AI controller (from git)."""
    path = os.path.join(tmp_root(), "original_sprayer_controller.py")
    if os.path.isfile(path):
        return path
    try:
        data = subprocess.run(["git", "-C", REPO, "show", f"{BASELINE}:sprayer_controller.py"],
                              capture_output=True, check=True).stdout
    except Exception:
        return None
    with open(path, "wb") as f:
        f.write(data)
    return path


def new_script():
    return os.path.join(REPO, "sprayer_controller.py")


_n = [0]


def run_gui(scenario, opts=None, script=None, show=False, timeout=900):
    """One GUI session in the sandbox. Returns the result dict of the harness."""
    _n[0] += 1
    work = os.path.join(tmp_root(), f"gui_{_n[0]:02d}_{scenario}")
    os.makedirs(work, exist_ok=True)
    out = os.path.join(work, "out.json")
    cmd = [sys.executable, os.path.join(HERE, "gui_harness.py"), "--script", script or new_script(), "--work", work,
           "--scenario", scenario, "--out", out, "--opts", json.dumps(opts or {})]
    if show:
        cmd.append("--show")
    timeout = max(timeout, float((opts or {}).get("time_limit", 0)) + 120)      # the session's own limit comes first
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, errors="replace")
    if not os.path.isfile(out):
        return {"ok": False, "error": "the harness wrote no result:\n" + p.stdout[-3000:] + p.stderr[-3000:], "work": work}
    with open(out) as f:
        res = json.load(f)
    res["work"] = work
    res["exit"] = p.returncode
    res["stderr_tail"] = p.stderr[-2000:]
    return res


def generated_calibration(**look):
    """ai_calibration.npz for the generated pictures (made the same way as
    on the machine: `calibrate` on one recording)."""
    import ai_controller as ai
    import fake_recorder as fr
    key = "_".join(f"{k}{v}" for k, v in sorted(look.items())) or "default"
    path = os.path.join(tmp_root(), f"cal_{abs(hash(key)) % 10 ** 8}.npz")
    if not os.path.isfile(path):
        folder = os.path.join(tmp_root(), f"calrec_{abs(hash(key)) % 10 ** 8}")
        os.makedirs(folder, exist_ok=True)
        text = fr.sample_gcode()
        with open(os.path.join(folder, "job.gcode"), "w") as f:
            f.write(text)
        cfg = dict(ai.load_settings(os.path.join(tmp_root(), "no_such_config.json"))[0], use_tracker=False)
        fr.synthetic_pass(folder, text, cfg, **look)
        ok, words = ai.calibrate(folder, path, cfg)
        if not ok:
            raise RuntimeError(words)
    return path


def ai_opts(plan, job, answers=None, events=None, config=None, calibration=None, real=False, look=None, **flow):
    """Options for an "ai_flow" session with the stand-in recorder. look: the
    plan of the looks (see fake_recorder.FakeRecorder); flow["looks"]: what
    is pressed on each look card."""
    root = os.path.join(tmp_root(), f"recordings_{_n[0] + 1:02d}")
    os.makedirs(root, exist_ok=True)
    # generous waits: the tests must also pass on a PC that is busy with other work
    cfg = {"recordings_dir": root, "recording_wait_s": 40.0, "start_timeout_s": 20.0}
    if not real:   # generated pictures: the tracker has never seen such a plate, so the circle finder does the work
        cfg.update(use_tracker=False, circle_finder_may_shift=True)
    cfg.update(config or {})
    cal = calibration or (CALIBRATION if real else generated_calibration())
    opts = {"copy": AI_FILES, "write": {"ai_config.json": json.dumps(cfg)}, "copy_from": {"ai_calibration.npz": cal},
            "recorder": {"root": root, "plan": plan, "look": look},
            "flow": dict(flow, job=job, answers=answers or [], events=events or {})}
    return opts
