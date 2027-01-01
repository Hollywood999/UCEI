"""Runs sprayer_controller.py (any version of it) for a test, in a sandbox:

  * its config.json points at a fake OctoPrint on 127.0.0.1 (fake_octoprint.py),
  * every other network address is refused,
  * the serial module is replaced by one that raises if a port is opened,
  * the home folder, the working folder and the lab's fixed job-file folder
    are all redirected into a temporary folder,
  * message boxes and the web browser are replaced by recorders,
  * the window is hidden unless --show is given.

A scenario (scenarios.py) then drives the GUI on its own event loop, the way
a person would: it types into the boxes and presses the buttons.

    python gui_harness.py --script FILE --work DIR --scenario NAME --out FILE.json [--opts JSON] [--show]
"""
import argparse
import builtins
import json
import os
import shutil
import socket
import sys
import time
import traceback
import types

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
LAB_DIR = "/home/ucei/Documents/UCEI/"       # the folder the controller reads its job file from, by its full path


def low_priority():
    """Tests must not get in the way of other work on the PC."""
    try:
        if os.name == "nt":
            import ctypes
            k = ctypes.windll.kernel32
            k.GetCurrentProcess.restype = ctypes.c_void_p
            k.SetPriorityClass(ctypes.c_void_p(k.GetCurrentProcess()), 0x40)      # IDLE_PRIORITY_CLASS
        else:
            os.nice(19)
    except Exception:
        pass
    for v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        os.environ.setdefault(v, "2")


class Ctx:
    """What a scenario gets: the controller's globals, the fake server, and
    a few helpers that act like a person at the GUI."""

    def __init__(self, G, fake, opts, out, boxes):
        self.G, self.fake, self.opts, self.out, self.boxes = G, fake, opts, out, boxes
        self.recorder = None
        self.shown = bool(opts.get("show"))

    def g(self, name):
        return self.G[name]

    @property
    def ai(self):
        mod = self.G.get("ai_controller")
        return None if mod is None else mod._controller

    def state(self):
        return self.G["machine_state"].state.value

    def idle(self):
        return self.state() == "Idle" and not self.G["_run_active"] and not self.G["_home_check_pending"]

    def until(self, cond, timeout=30.0, what=""):
        return ("until", cond, timeout, what)

    def type_into(self, entry, text):
        entry.delete(0, "end")
        entry.insert(0, str(text))

    def press(self, button):
        """A click: does nothing on a greyed-out button, like the real thing."""
        if str(button.cget("state")) == "disabled":
            return False
        button.invoke()
        return True

    def note(self, key, value):
        self.out.setdefault("notes", {})[key] = value

    def setup_job(self, shape="Circle", width=14, length=None, units="mm", path="ZigZag", passes=None, spacing=None,
                  feed=None, delay=None, plume=None, angle=None, work_home=None, pump_mode=None, pump_value=None,
                  pump_on=None):
        """Fills the pages in the order a person would and lets the controller
        draw the path (Generate/Start then writes the file)."""
        G = self.G
        for value, box, setter in ((passes, "numPassestb", "setNumPasses"), (spacing, "sprayerWidthtb", "setSprayerWidth"),
                                   (feed, "feedratetb", "setFeedrate"), (delay, "passdelaytb", "setPassDelay"),
                                   (plume, "plumetb", "setPlumeWidth")):
            if value is not None:
                self.type_into(G[box], value)
                G[setter]()
        if angle is not None:
            self.type_into(G["servoDegreetb"], angle)
        if pump_on is not None:
            G["PUMP_ENABLED_VAR"].set(bool(pump_on))
        if pump_mode is not None:
            G["set_pump_mode"](pump_mode)
        if pump_value is not None:
            self.type_into(G["pumpflowtb"], pump_value)
            G["setPumpSettings"]()
        if work_home is not None:
            G["set_work_home"](float(work_home[0]), float(work_home[1]), "test")
        G["metric_option"].set(units)
        self.type_into(G["width_tb"], width)
        if length is not None:
            self.type_into(G["length_tb"], length)
        G["lb"].set(shape)
        G["shape_clicked"](shape)
        G["path_lb"].set(path)
        G["path_clicked"](path)

    def job_file(self):
        name = self.G["path_file"]
        with open(name, "rb") as f:
            return f.read()

    def shot(self, name):
        """A picture of the program's own window only (needs --show, Windows)."""
        if not self.shown or os.name != "nt" or not self.opts.get("screens"):
            return None
        import ctypes
        import struct
        import zlib
        from ctypes import wintypes
        root = self.G["root"]
        root.update_idletasks()
        root.update()
        user32, gdi32 = ctypes.windll.user32, ctypes.windll.gdi32
        user32.GetAncestor.restype = wintypes.HWND
        user32.GetAncestor.argtypes = [wintypes.HWND, ctypes.c_uint]
        hwnd = user32.GetAncestor(wintypes.HWND(root.winfo_id()), 2)
        user32.GetWindowDC.restype = wintypes.HDC
        user32.GetWindowDC.argtypes = [wintypes.HWND]
        gdi32.CreateCompatibleDC.restype = wintypes.HDC
        gdi32.CreateCompatibleDC.argtypes = [wintypes.HDC]
        gdi32.CreateCompatibleBitmap.restype = wintypes.HBITMAP
        gdi32.CreateCompatibleBitmap.argtypes = [wintypes.HDC, ctypes.c_int, ctypes.c_int]
        gdi32.SelectObject.argtypes = [wintypes.HDC, wintypes.HGDIOBJ]
        gdi32.SelectObject.restype = wintypes.HGDIOBJ
        user32.PrintWindow.argtypes = [wintypes.HWND, wintypes.HDC, ctypes.c_uint]
        gdi32.GetDIBits.argtypes = [wintypes.HDC, wintypes.HBITMAP, ctypes.c_uint, ctypes.c_uint, ctypes.c_void_p,
                                    ctypes.c_void_p, ctypes.c_uint]
        gdi32.DeleteObject.argtypes = [wintypes.HGDIOBJ]
        gdi32.DeleteDC.argtypes = [wintypes.HDC]
        user32.ReleaseDC.argtypes = [wintypes.HWND, wintypes.HDC]
        user32.GetWindowRect.argtypes = [wintypes.HWND, ctypes.POINTER(wintypes.RECT)]
        rect = wintypes.RECT()
        user32.GetWindowRect(hwnd, ctypes.byref(rect))
        w, h = rect.right - rect.left, rect.bottom - rect.top
        wdc = user32.GetWindowDC(hwnd)
        mdc = gdi32.CreateCompatibleDC(wdc)
        bmp = gdi32.CreateCompatibleBitmap(wdc, w, h)
        gdi32.SelectObject(mdc, bmp)
        user32.PrintWindow(hwnd, mdc, 2)          # 2 = PW_RENDERFULLCONTENT: this window only, even if covered

        class BMI(ctypes.Structure):
            _fields_ = [("biSize", ctypes.c_uint32), ("biWidth", ctypes.c_int32), ("biHeight", ctypes.c_int32),
                        ("biPlanes", ctypes.c_uint16), ("biBitCount", ctypes.c_uint16), ("biCompression", ctypes.c_uint32),
                        ("biSizeImage", ctypes.c_uint32), ("a", ctypes.c_int32), ("b", ctypes.c_int32),
                        ("c", ctypes.c_uint32), ("d", ctypes.c_uint32)]
        bmi = BMI(ctypes.sizeof(BMI), w, -h, 1, 32, 0, 0, 0, 0, 0, 0)
        buf = ctypes.create_string_buffer(w * h * 4)
        gdi32.GetDIBits(mdc, bmp, 0, h, buf, ctypes.byref(bmi), 0)
        gdi32.DeleteObject(bmp)
        gdi32.DeleteDC(mdc)
        user32.ReleaseDC(hwnd, wdc)
        raw = bytearray(buf.raw)                   # B, G, R, x of every pixel -> a plain PNG, written by hand
        raw[0::4], raw[2::4] = raw[2::4], raw[0::4]
        raw[3::4] = b"\xff" * (w * h)
        rows = b"".join(b"\x00" + bytes(raw[y * w * 4:(y + 1) * w * 4]) for y in range(h))

        def chunk(kind, data):
            return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xffffffff)
        os.makedirs(self.opts["screens"], exist_ok=True)
        path = os.path.join(self.opts["screens"], name + ".png")
        with open(path, "wb") as f:
            f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0))
                    + chunk(b"IDAT", zlib.compress(rows, 6)) + chunk(b"IEND", b""))
        self.out.setdefault("screens", []).append(path)
        return path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--script", required=True)
    ap.add_argument("--work", required=True)
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--opts", default="{}")
    ap.add_argument("--show", action="store_true")
    a = ap.parse_args()
    opts = json.loads(a.opts)
    opts["show"] = a.show or bool(opts.get("show"))
    low_priority()
    sys.dont_write_bytecode = True

    work = os.path.abspath(a.work)
    home = os.path.join(work, "home")
    app = os.path.join(work, "app")
    os.makedirs(os.path.join(home, "Desktop"), exist_ok=True)
    os.makedirs(app, exist_ok=True)
    os.environ["HOME"] = os.environ["USERPROFILE"] = home
    shutil.copyfile(a.script, os.path.join(app, "sprayer_controller.py"))
    for name in opts.get("copy", []):                # the AI controller's own files, when the scenario wants them
        src = os.path.join(REPO, name)
        if os.path.isfile(src):
            shutil.copyfile(src, os.path.join(app, name))
    for name, text in (opts.get("write") or {}).items():
        with open(os.path.join(app, name), "w", encoding="utf-8") as f:
            f.write(text if isinstance(text, str) else json.dumps(text))
    for name, src in (opts.get("copy_from") or {}).items():
        shutil.copyfile(src, os.path.join(app, name))

    sys.path.insert(0, HERE)
    from fake_octoprint import FakeOctoPrint
    fake = FakeOctoPrint(job_seconds=float(opts.get("job_seconds", 1.2)),
                         serial_log=os.path.join(home, ".octoprint", "logs", "serial.log") if opts.get("serial_log", True) else None)
    with open(os.path.join(app, "config.json"), "w") as f:
        json.dump({"octoprint_url": fake.url, "octoprint_port": fake.port, "api_key": fake.api_key,
                   "arduino_port": "/dev/ttyTEST", "arduino_baud": 250000}, f)

    # ---- nothing leaves this PC, no serial port is opened ----
    real_connect = socket.socket.connect

    def guarded_connect(sock, address, *args):
        if isinstance(address, tuple) and (address[0], address[1]) != ("127.0.0.1", fake.port):
            raise OSError(f"test sandbox: connection to {address!r} refused (only the fake server is allowed)")
        return real_connect(sock, address, *args)
    socket.socket.connect = guarded_connect

    stub = types.ModuleType("serial")

    class Serial:
        def __init__(self, *args, **kwargs):
            raise RuntimeError("test sandbox: a serial port was opened")
    stub.Serial = Serial
    stub.SerialException = RuntimeError
    sys.modules["serial"] = stub

    blocked = set(opts.get("block_modules") or [])   # to play "this package is not installed"
    if blocked:
        import importlib.abc

        class Blocker(importlib.abc.MetaPathFinder):
            def find_spec(self, name, path=None, target=None):
                if name.split(".")[0] in blocked:
                    raise ModuleNotFoundError(f"No module named {name!r} (blocked by the test)", name=name)
                return None
        sys.meta_path.insert(0, Blocker())
        for name in list(sys.modules):
            if name.split(".")[0] in blocked:
                del sys.modules[name]

    # ---- the lab's fixed job-file folder, and the working folder, are the sandbox ----
    os.chdir(app)
    if opts.get("relative_home"):       # for pictures of the window: no path of this PC in the log box
        os.environ["HOME"] = os.environ["USERPROFILE"] = os.path.join("..", "home")
    real_open = builtins.open

    def sandbox_open(file, *args, **kwargs):
        if isinstance(file, str) and file.replace("\\", "/").startswith(LAB_DIR):
            file = os.path.join(app, file.replace("\\", "/")[len(LAB_DIR):])
        return real_open(file, *args, **kwargs)
    builtins.open = sandbox_open

    out = {"scenario": a.scenario, "ok": False, "error": None, "boxes": [], "browser": []}
    import webbrowser
    webbrowser.open = lambda url, *x, **k: out["browser"].append(url) or True
    from tkinter import messagebox
    answers = opts.get("answers", {})
    for fn in ("showwarning", "showinfo", "showerror"):
        setattr(messagebox, fn, lambda title=None, message=None, _fn=fn, **k: out["boxes"].append([_fn, title, message]) or "ok")
    for fn in ("askyesno", "askokcancel", "askyesnocancel"):
        setattr(messagebox, fn, lambda title=None, message=None, _fn=fn, **k: (out["boxes"].append([_fn, title, message]),
                                                                              bool(answers.get(_fn, False)))[1])

    import customtkinter
    import scenarios
    scenario = getattr(scenarios, a.scenario)
    mod = types.ModuleType("__main__")
    mod.__file__ = os.path.join(app, "sprayer_controller.py")
    sys.modules["__main__"] = mod
    sys.argv = [mod.__file__]
    sys.path.insert(0, app)                # as when the script is started directly: its own folder comes first
    started = time.time()
    hard_limit = float(opts.get("time_limit", 600))

    def write_out():
        out["requests"] = fake.requests
        out["commands"] = fake.commands
        out["seconds"] = round(time.time() - started, 1)
        try:
            with real_open(os.path.join(app, "sprayer_app.log"), "r", errors="replace") as f:
                out["log"] = f.read().splitlines()
        except OSError:
            out["log"] = []
        with real_open(a.out, "w") as f:
            json.dump(out, f)

    def mainloop(root, *args, **kwargs):
        ctx = Ctx(mod.__dict__, fake, opts, out, out["boxes"])
        if opts.get("recorder"):               # the stand-in for the camera recorder (needs OpenCV)
            from fake_recorder import FakeRecorder
            import ai_controller as _ai
            ctx.recorder = FakeRecorder(fake, opts["recorder"]["root"], _ai.load_settings()[0], opts["recorder"].get("plan"),
                                        opts["recorder"].get("look"))
        if not opts["show"]:
            root.withdraw()
        else:
            root.geometry("+40+20")
        gen = scenario(ctx)
        waiting = {"w": None, "t0": 0.0}

        def finish(error=None):
            out["error"] = error
            out["ok"] = error is None
            write_out()
            try:
                mod.__dict__["_on_app_close"]()
            except Exception:
                root.destroy()

        def pump():
            try:
                if time.time() - started > hard_limit:
                    return finish(f"time limit of {hard_limit:g} s reached while waiting for: {waiting['w']}")
                w = waiting["w"]
                if w is not None:
                    if isinstance(w, tuple):
                        _, cond, timeout, what = w
                        if not cond():
                            if time.time() - waiting["t0"] > timeout:
                                return finish(f"timed out after {timeout:g} s waiting for: {what}")
                            return root.after(30, pump)
                    elif time.time() - waiting["t0"] < float(w):
                        return root.after(20, pump)
                waiting["w"], waiting["t0"] = next(gen), time.time()
                root.after(5, pump)
            except StopIteration:
                finish()
            except Exception:
                finish(traceback.format_exc())
        root.after(300, pump)
        return customtkinter.CTk._real_mainloop(root, *args, **kwargs)

    customtkinter.CTk._real_mainloop = customtkinter.CTk.mainloop
    customtkinter.CTk.mainloop = mainloop
    try:
        with real_open(mod.__file__, "r", encoding="utf-8") as f:
            code = compile(f.read(), mod.__file__, "exec")
        exec(code, mod.__dict__)
    except SystemExit:
        pass
    except Exception:
        out["error"] = "the controller itself failed:\n" + traceback.format_exc()
        out["ok"] = False
        write_out()
    if out["ok"] and opts.get("linger_s"):      # the window is closed: does anything still go to the machine?
        seen = len(fake.requests)
        time.sleep(float(opts["linger_s"]))
        out["posts_after_close"] = [r["path"] for r in fake.requests[seen:] if r["method"] == "POST"]
        write_out()
    fake.close()
    sys.stdout.flush()
    os._exit(0 if out["ok"] else 1)


if __name__ == "__main__":
    main()
