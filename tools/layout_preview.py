"""Layout preview for sprayer_controller.py WITHOUT running it.

Builds the complete window from the app's own source text with every piece of
logic stubbed out (no serial port, no OctoPrint, no hardware; the module is
never imported), measures its natural size, forces it to a given height and
screenshots it. Use it to check the GUI fits the screen after a layout change:

    venv/bin/python tools/layout_preview.py sprayer_controller.py 985 /tmp/preview.png Additional

Arguments: source file, window height to force (the Pi's 1680x1050 desktop
allows ~985), output PNG, and optionally the settings page to open
(Dimensions / Additional / Pump / Profiles). Prints the natural window size
and whether the key rows are mapped; writes three PNGs (as built, after a
job-lock cycle, after a withdraw/deiconify repaint). Needs scrot and a DISPLAY.
"""
import sys, ast, subprocess, time, math, builtins, tkinter as tk, customtkinter as ctk
from tkinter import ttk
path, win_h, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
tab = sys.argv[4] if len(sys.argv) > 4 else None
src = open(path).read(); lines = src.split("\n"); tree = ast.parse(src)
class Stub:
    def __call__(self, *a, **k): return Stub()
    __name__ = "stub"
    def __getattr__(self, n): return Stub()
    def __contains__(self, x): return False
    def __bool__(self): return False
    def __gt__(self, o): return False
    def __lt__(self, o): return False
    def __add__(self, o): return 0
    __radd__ = __add__
    def __iter__(self): return iter([])
    def __len__(self): return 0
    def get(self): return ""
    def __str__(self): return "stub"
    def __format__(self, s): return "stub"
class NS(dict):
    def __missing__(self, k): return getattr(builtins, k) if hasattr(builtins, k) else Stub()
ns = NS(tk=tk, ctk=ctk, ttk=ttk, math=math, time=time, logging=__import__("logging"), logger=__import__("logging").getLogger("t"),
        mb=Stub(), machine_state=Stub(), octoprint_client=Stub(), os=__import__("os"), json=__import__("json"))
# module-level constants (literal values only)
for n in tree.body:
    if isinstance(n, ast.Assign) and all(isinstance(t, ast.Name) for t in n.targets):
        try: v = ast.literal_eval(n.value)
        except Exception: continue
        for t in n.targets: ns[t.id] = v
ns["FEEDRATE"] = ns["RECOMMENDED_FEEDRATE"]
# real canvas renderer
body = [n for n in tree.body if (isinstance(n, ast.ClassDef) and n.name in ("Viewport", "PathViewer"))
        or (isinstance(n, ast.FunctionDef) and n.name == "_pick_grid_spacing_mm")]
exec(compile(ast.Module(body=body, type_ignores=[]), "canvas", "exec"), ns)
# the GUI block: from the theme/root lines to just before root.mainloop()
start = next(i for i, l in enumerate(lines) if l.startswith("ctk.set_default_color_theme"))
end = next(i for i, l in enumerate(lines) if l.startswith("root.mainloop()"))
ns["_load_pump_reverse"] = lambda: False  # widget default read from a state file at build time
exec(compile("\n".join(lines[start:end]), "gui", "exec"), ns)
root = ns["root"]; root.update()
if tab: ns["tabview"].set(tab); root.update()
print("natural window size:", root.winfo_reqwidth(), "x", root.winfo_reqheight(), "| nested tabview", ns["tabview"].winfo_reqheight(),
      "| jog panel req", ns["jog_panel"].winfo_reqheight(), "| log frame", ns["log_frame"].winfo_reqheight(), "| control_frame", ns["control_frame"].winfo_reqheight())
root.geometry(f"{root.winfo_reqwidth()}x{win_h}+0+36"); root.update(); time.sleep(1.0); root.update()
y0 = root.winfo_rooty()
for name in ("generate_button", "machine_state_label", "log_frame", "control_frame", "unclog_frame", "gcode_console_frame"):
    wd = ns[name]; print(f"  {name:22s} mapped={wd.winfo_ismapped()} y={wd.winfo_rooty() - y0} h={wd.winfo_height()} reqh={wd.winfo_reqheight()}")
def pump(seconds):
    t0 = time.time()
    while time.time() - t0 < seconds:
        root.update(); time.sleep(0.03)
def shot(fn):
    root.lift(); pump(1.5)
    subprocess.run(["scrot", "-a", f"{root.winfo_rootx()},{root.winfo_rooty()},{root.winfo_width()},{root.winfo_height()}", "-o", fn])
shot(out)
# a job-lock cycle like the live app does on every machine-state change
ns["JOB_ACTIVE_STATES"] = {"PRINTING"}; ns["_update_job_lock"]("PRINTING"); root.update(); ns["_update_job_lock"]("IDLE"); root.update()
shot(out.replace(".png", "_after_lock.png"))
root.withdraw(); pump(0.3); root.deiconify(); pump(1.0); shot(out.replace(".png", "_after_remap.png"))
root.destroy()
