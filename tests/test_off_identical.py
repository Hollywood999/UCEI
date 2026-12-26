"""With the AI controller switched off (as it is at every start), the program
must talk to the machine exactly as it did before the AI controller existed.

The same session is played at the GUI of the original sprayer_controller.py
(taken from git) and of the new one, each against its own fake OctoPrint
server: a range of jobs is generated, then a job is started, paused and
resumed, stopped, emergency-stopped, and Unclog is run. Compared are

  * every generated G-code file, byte for byte;
  * every POST request, in order: address, headers that matter, and body
    (uploaded files byte for byte);
  * which addresses are polled with GET (how often depends on timing, so
    the number of polls is not compared);
  * the message boxes shown and the web pages opened.

The session is also played with ai_controller.py missing and with OpenCV
missing: the program must behave the same and show the option greyed out."""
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
    dict(shape="Circle", width=14, path="ZigZag", passes=1, spacing=1.5, feed=800, delay=0, plume=3.5, angle=29, work_home=WH),
    dict(shape="Circle", width=14, path="ZigZag", passes=5, spacing=1.5, delay=2),
    dict(shape="Circle", width=20, path="Spiral", passes=3, spacing=1.0, feed=600),
    dict(shape="Circle", width=18, path="Cross-Hatch", passes=4, spacing=2.0, feed=1200, delay=1.5),
    dict(shape="Circle", width=18, path="Offset ZigZag", passes=3, spacing=1.2, plume=2.5),
    dict(shape="Circle", width=22, path="Angled Cross-Hatch", passes=6, spacing=1.7, angle=33),
    dict(shape="Circle", width=16, path="Isotropic", passes=4, spacing=1.5, delay=3),
    dict(shape="Rectangle", width=30, length=20, path="ZigZag", passes=2, spacing=2.5, feed=1000, angle=25),
    dict(shape="Rectangle", width=25, length=25, path="Spiral", passes=10, spacing=1.5, delay=0),
    dict(shape="Rectangle", width=40, length=15, path="Cross-Hatch", passes=3, spacing=3.0, plume=5),
    dict(shape="Rectangle", width=20, length=35, path="Offset ZigZag", passes=7, spacing=0.8, feed=400),
    dict(shape="Rectangle", width=28, length=28, path="Angled Cross-Hatch", passes=2, spacing=2.0, delay=5),
    dict(shape="Rectangle", width=24, length=18, path="Isotropic", passes=8, spacing=1.5, angle=39),
    dict(shape="Rectangle", width=2, length=1.5, units="cm", path="ZigZag", passes=3, spacing=1.5, angle=29),
    dict(shape="Circle", width=0.6, units="in", path="Spiral", passes=2, spacing=1.5),
    dict(shape="Circle", width=14, path="ZigZag", passes=4, spacing=1.5, pump_mode="mL/pass", pump_value=0.02),
    dict(shape="Rectangle", width=20, length=20, path="Cross-Hatch", passes=3, spacing=1.5, pump_mode="mL/h", pump_value=12),
    dict(shape="Circle", width=14, path="ZigZag", passes=2, spacing=1.5, work_home=(195, 100)),    # off the bed: refused
    dict(shape="Circle", width=14, path="ZigZag", passes=20, spacing=1.5, work_home=(150, 120), pump_value=5),
]
RUN_JOB = dict(shape="Circle", width=14, path="ZigZag", passes=3, spacing=1.5, feed=800, delay=1, plume=3.5, angle=29,
               work_home=WH, pump_mode="mL/h", pump_value=5)
OPTS = {"jobs": JOBS, "run_job": RUN_JOB, "job_seconds": 1.5}


def posts(res):
    out = []
    for r in res["requests"]:
        if r["method"] != "POST":
            continue
        out.append({"path": r["path"], "key": r["key"], "content_type": r["content_type"], "status": r["status"],
                    "body": r.get("body"), "form": r.get("form"), "files": r.get("files")})
    return out


def polled(res):
    return sorted({r["path"] for r in res["requests"] if r["method"] == "GET"})


def boxes(res):
    return [[b[0], b[1], b[2]] if isinstance(b, (list, tuple)) else b for b in res.get("boxes", [])]


@unittest.skipUnless(common.have_display(), "no display for the GUI")
class OffIsIdentical(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        original = common.original_script()
        if original is None:
            raise unittest.SkipTest(f"git could not give the original file (commit {common.BASELINE})")
        cls.old = common.run_gui("baseline", OPTS, script=original)
        cls.new = common.run_gui("baseline", dict(OPTS, copy=common.AI_FILES))

    def test_1_both_sessions_ran(self):
        for name, res in (("original", self.old), ("new", self.new)):
            self.assertTrue(res["ok"], f"{name}: {res.get('error')}\n{res.get('stderr_tail', '')}")
        self.assertFalse(self.old["notes"]["ai_tab"])
        self.assertTrue(self.new["notes"]["ai_tab"])

    def test_2_gcode_files_identical(self):
        a, b = self.old["notes"]["files"], self.new["notes"]["files"]
        self.assertEqual(sorted(a), sorted(b))
        made = [k for k in a if a[k] is not None]
        self.assertEqual(len(made), len(JOBS) - 1)       # one job is off the bed, and both refuse it
        for k in sorted(a, key=int):
            self.assertEqual(a[k], b[k], f"job {k} ({JOBS[int(k)]}): the G-code differs")
        self.assertEqual(len({a[k] for k in made}), len(made), "the jobs were meant to differ from each other")
        print(f"\n    {len(made)} generated G-code files byte-identical ({sum(len(a[k]) for k in made)} bytes); "
              f"{len(a) - len(made)} job(s) refused by both", end=" ")

    def test_3_post_requests_identical(self):
        a, b = posts(self.old), posts(self.new)
        for i, (x, y) in enumerate(zip(a, b)):
            self.assertEqual(x, y, f"POST number {i} differs")
        self.assertEqual(len(a), len(b))
        kinds = {}
        for x in a:
            kinds[x["path"]] = kinds.get(x["path"], 0) + 1
        print(f"\n    {len(a)} POST requests identical in order, headers and body: {kinds}", end=" ")
        commands = [c for c in self.old["commands"]]
        self.assertEqual(commands, self.new["commands"])
        for needed in ("M112", "G28 X Y"):
            self.assertIn(needed, commands)
        bodies = " ".join(x["body"] or "" for x in a)
        for needed in ('"start"', '"cancel"', '"pause"'):
            self.assertIn(needed, bodies)

    def test_4_same_addresses_polled(self):
        self.assertEqual(polled(self.old), polled(self.new))
        self.assertEqual(polled(self.new), ["/api/connection", "/api/job", "/api/printer"])

    def test_5_same_boxes_and_pages(self):
        self.assertEqual(boxes(self.old), boxes(self.new))
        pages = lambda res: [re.sub(r":\d+", ":PORT", url) for url in res.get("browser", [])]   # each run has its own port
        self.assertEqual(pages(self.old), pages(self.new))
        self.assertTrue(pages(self.new))


@unittest.skipUnless(common.have_display(), "no display for the GUI")
class OptionGreyedOut(unittest.TestCase):
    """ai_controller.py or OpenCV missing: everything else works as before."""

    def check(self, res, reason):
        self.assertTrue(res["ok"], f"{res.get('error')}\n{res.get('stderr_tail', '')}")
        n = res["notes"]
        self.assertIn("AI", n["tabs"])
        self.assertEqual(n["starts"], 1)                 # a normal job still ran
        self.assertEqual(res["boxes"], [])
        return n

    def test_file_missing(self):
        res = common.run_gui("smoke", {})                # nothing copied beside the controller
        n = self.check(res, "file")
        self.assertFalse(n["ai_module"])
        self.assertTrue(any("AI controller not available" in line for line in res["log"]))

    def test_opencv_missing(self):
        res = common.run_gui("smoke", {"copy": common.AI_FILES, "block_modules": ["cv2"]})
        n = self.check(res, "cv2")
        self.assertTrue(n["ai_module"])
        self.assertFalse(n["ai_available"])
        self.assertEqual(n["switch_state"], "disabled")
        self.assertIn("Not available", n["status"])
        self.assertIn("OpenCV", n["card"])
        self.assertIn("requirements-ai.txt", n["card"])

    def test_tracker_and_calibration_missing(self):
        res = common.run_gui("smoke", {"copy": ["ai_controller.py"]})
        n = self.check(res, "tracker")
        self.assertTrue(n["ai_module"])
        self.assertTrue(n["ai_available"])               # it can be switched on, and says what is missing
        self.assertEqual(n["switch_state"], "normal")


if __name__ == "__main__":
    unittest.main(verbosity=2)
