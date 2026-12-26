"""One job per pass: the file the AI controller sends for pass k must make
the machine do what pass k of the whole job does, with the same amount of
ink, and each file must start by homing and zeroing the pump position.

For every path type, with both pump modes, the whole job file (written by
the controller as always) is compared with the single-pass files."""
import os
import re
import sys
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import common

WH = (100, 100)
JOBS = [
    dict(shape="Circle", width=14, path="ZigZag", passes=3, spacing=1.5, feed=800, delay=1, plume=3.5, angle=29, work_home=WH,
         pump_mode="mL/h", pump_value=5),
    dict(shape="Circle", width=20, path="Spiral", passes=4, spacing=1.0),
    dict(shape="Circle", width=18, path="Cross-Hatch", passes=5, spacing=2.0, delay=2),
    dict(shape="Rectangle", width=20, length=30, path="Offset ZigZag", passes=4, spacing=1.2),
    dict(shape="Rectangle", width=22, length=22, path="Angled Cross-Hatch", passes=6, spacing=1.7),
    dict(shape="Circle", width=16, path="Isotropic", passes=3, spacing=1.5, delay=3),
    dict(shape="Rectangle", width=24, length=18, path="Isotropic", passes=2, spacing=2.0),
    dict(shape="Circle", width=14, path="ZigZag", passes=4, spacing=1.5, pump_mode="mL/pass", pump_value=0.02),
    dict(shape="Circle", width=18, path="Cross-Hatch", passes=4, spacing=2.0, pump_mode="mL/pass", pump_value=0.03),
    dict(shape="Rectangle", width=24, length=18, path="Isotropic", passes=3, spacing=2.0, pump_mode="mL/pass", pump_value=0.015),
    dict(shape="Circle", width=14, path="ZigZag", passes=1, spacing=1.5, pump_mode="mL/h", pump_value=5),
]
NUM = r"(-?\d+(?:\.\d+)?)"


def is_air(line):
    return line.startswith("M106") or line.startswith("M107")


def body(text, start, stop):
    """The moves of text[start:stop] in a form that can be compared between
    the whole file and a single-pass file: the pump position counted from the
    start of the stretch, the line counter E dropped, and the air switching
    left out (the whole job opens the air once, each single pass opens its own)."""
    lines = text[start:stop].splitlines()
    z0 = None
    for m in re.finditer(r"Z" + NUM, text[:start]):
        z0 = float(m.group(1))
    z0 = z0 or 0.0
    out, z_last = [], z0
    for i, line in enumerate(lines):
        if is_air(line) or (line == "M400" and i + 1 < len(lines) and is_air(lines[i + 1])):
            continue
        if line.startswith("G4 P") and i > 0 and lines[i - 1].startswith("M107"):
            continue
        m = re.match(rf"G1 X{NUM} Y{NUM}(?: Z{NUM})? E\d+ F(\d+)$", line)
        if m:
            z = None if m.group(3) is None else float(m.group(3))
            if z is not None:
                z_last = z
            out.append(("G1", m.group(1), m.group(2), None if z is None else round(z - z0, 4), m.group(4)))
        else:
            out.append((line,))
    return out, z_last - z0


def same(a, b, tol=0.00021):
    if len(a) != len(b):
        return f"{len(a)} lines against {len(b)}"
    for i, (x, y) in enumerate(zip(a, b)):
        if x[0] != "G1" or y[0] != "G1":
            if x != y:
                return f"line {i}: {x} against {y}"
            continue
        if x[1:3] != y[1:3] or x[4] != y[4] or (x[3] is None) != (y[3] is None) or (x[3] is not None and abs(x[3] - y[3]) > tol):
            return f"line {i}: {x} against {y}"
    return None


def split_full(full, pass_ends, n):
    """(start, stop) of each pass's own lines in the whole job file."""
    head = full.index("G92 Z0\n") + len("G92 Z0\n")
    head = full.index("\n", head) + 1                      # the travel to the work home
    tail = full.rindex("M400\nM280 P0 S0\nG4 P250\nM280 P0 S0\n")
    block = re.compile(r"M400\nM280 P0 S0\nG0 X[-\d.]+ Y[-\d.]+ F\d+\nG4 S[\d.]+\n$")
    out, start = [], head
    for k in range(n):
        if k < n - 1:
            m = block.search(full[:pass_ends[k]])
            assert m, "pass boundary not found"
            out.append((start, m.start()))
            start = pass_ends[k]
        else:
            out.append((start, tail))
    return out


def split_single(text):
    head = text.index("G92 Z0\n") + len("G92 Z0\n")
    head = text.index("\n", head) + 1
    tail = text.rindex("M400\nM280 P0 S0\nG4 P250\nM280 P0 S0\n")
    return head, tail


@unittest.skipUnless(common.have_display() and common.have_cv(), "needs a display and OpenCV")
class PassFiles(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.res = common.run_gui("pass_files", {"jobs": JOBS, "copy": common.AI_FILES})
        for j in (cls.res.get("notes") or {}).get("jobs", []):
            # on Windows the controller writes CR LF; on the Pi LF. Compare as LF, and move the offsets to match.
            j["pass_ends"] = [e - j["full"][:e].count("\r") for e in j["pass_ends"]]
            for key in ("full", "moved_last", "again"):
                j[key] = j[key].replace("\r\n", "\n")
            j["passes"] = [t.replace("\r\n", "\n") for t in j["passes"]]

    def test_1_session_ran(self):
        self.assertTrue(self.res["ok"], f"{self.res.get('error')}\n{self.res.get('stderr_tail', '')}")
        self.assertEqual(len(self.res["notes"]["jobs"]), len(JOBS))
        self.assertEqual(self.res["boxes"], [])

    def test_2_each_pass_is_the_same_pass(self):
        checked = 0
        for j in self.res["notes"]["jobs"]:
            n = j["n"]
            self.assertEqual(len(j["passes"]), n, j["job"])
            parts = split_full(j["full"], j["pass_ends"], n)
            for k in range(n):
                want, ink_want = body(j["full"], *parts[k])
                single = j["passes"][k]
                got, ink_got = body(single, *split_single(single))
                self.assertIsNone(same(want, got), f"{j['job']} pass {k + 1}")
                self.assertAlmostEqual(ink_want, ink_got, delta=0.00021, msg=f"{j['job']} pass {k + 1}: pump travel")
                self.assertGreater(ink_got, 0)
                checked += 1
        print(f"\n    {checked} single-pass files match their pass of the whole job (moves, speeds, pump travel)", end=" ")

    def test_3_each_file_starts_and_ends_like_a_job(self):
        for j in self.res["notes"]["jobs"]:
            full_head = j["full"][:j["full"].index("G92 Z0\n")]
            for single in j["passes"]:
                lines = single.splitlines()
                self.assertEqual(lines[:4], ["G21", "G90", "M280 P0 S0", "M107 P0"])      # trigger and air off first
                self.assertEqual(single[:single.index("G92 Z0\n")], full_head)             # homing and pump set-up as always
                self.assertEqual(single.count("G92 Z0"), 1)
                self.assertEqual(single.count("G28 X Y"), 2)
                self.assertEqual(lines[-1], "G28 X Y")
                self.assertNotIn("G92 X", single)
                self.assertEqual(single[split_single(single)[1]:], j["full"][j["full"].rindex("M400\nM280 P0 S0\nG4 P250\nM280 P0 S0\n"):])
                zs = [float(z) for z in re.findall(r"^G1 .* Z" + NUM, single, re.M)]
                self.assertGreater(len(zs), 5)
                self.assertEqual(zs, sorted(zs))                                           # the pump only pushes

    def test_4_one_pass_job_is_the_whole_file(self):
        j = self.res["notes"]["jobs"][-1]
        self.assertEqual(j["n"], 1)
        self.assertEqual(j["passes"][0], j["full"])

    def test_5_shift_moves_every_point_and_nothing_else(self):
        for j in self.res["notes"]["jobs"]:
            a, b = j["passes"][-1].splitlines(), j["moved_last"].splitlines()
            self.assertEqual(len(a), len(b))
            moved = 0
            for i, (x, y) in enumerate(zip(a, b)):
                mx, my = re.match(rf"(G[01]) X{NUM} Y{NUM}(.*)$", x), re.match(rf"(G[01]) X{NUM} Y{NUM}(.*)$", y)
                if mx is None:
                    self.assertEqual(x, y, f"line {i}")
                    continue
                self.assertEqual((mx.group(1), mx.group(4)), (my.group(1), my.group(4)))
                dx, dy = float(my.group(2)) - float(mx.group(2)), float(my.group(3)) - float(mx.group(3))
                if abs(dx) < 1e-9 and abs(dy) < 1e-9:
                    continue                      # the work home itself (travel there, park) does not move
                self.assertAlmostEqual(dx, -0.37, delta=0.0101, msg=f"line {i}: {x} -> {y}")
                self.assertAlmostEqual(dy, 0.21, delta=0.0101, msg=f"line {i}: {x} -> {y}")
                moved += 1
            self.assertGreater(moved, 10)

    def test_6_whole_file_comes_back(self):
        for j in self.res["notes"]["jobs"]:
            self.assertEqual(j["again"], j["full"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
