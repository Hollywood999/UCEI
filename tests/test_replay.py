"""The whole chain on real pictures: a 5-pass job at the GUI with the AI
controller on, against the fake OctoPrint server, while the stand-in
recorder hands over, pass by pass, the pictures of a recorded 5-pass job
in which the ink ran out. Version 2: for the look before pass 1 it hands
over the pictures of that job's first pause between passes, which show
what a look shows (head parked at the work home, air on, trigger closed). Skipped unless SPRAYER_TEST_RECORDINGS and
SPRAYER_TEST_CALIBRATION are given (recordings are not in the repository).

The job set up at the GUI is the recorded one (10 mm circle, zig-zag,
200 mm/min), so the path the pictures are compared with is the path that
was sprayed. The replayed pictures do not react to an approved shift."""
import json
import math
import os
import sys
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import common

JOB = dict(shape="Circle", width=10, path="ZigZag", passes=5, spacing=2.0, feed=200, delay=0, plume=3.5, angle=29,
           work_home=(112.5, 105.5))


def source():
    """The newest recorded raster job with 5 sprayed passes."""
    if not (common.RECORDINGS and os.path.isdir(common.RECORDINGS) and os.path.isfile(common.CALIBRATION)):
        return None
    import ai_controller as ai
    found = None
    for day in sorted(os.listdir(common.RECORDINGS)):
        d = os.path.join(common.RECORDINGS, day)
        for name in sorted(os.listdir(d)) if os.path.isdir(d) else []:
            g = os.path.join(d, name, "job.gcode")
            if name.endswith("_raster") and os.path.isfile(g):
                with open(g) as f:
                    if len(ai.gcode_layers(f.read())) == 5:
                        found = os.path.join(d, name)
    return found


@unittest.skipUnless(common.have_display() and common.have_cv() and common.RECORDINGS,
                     "real recordings not given (SPRAYER_TEST_RECORDINGS), or no display")
class Replay(unittest.TestCase):
    def test_recorded_job_played_through_the_gui(self):
        src = source()
        if src is None:
            self.skipTest("no 5-pass recording or no calibration file found")
        plan = [dict(mode="replay", source=src, layer=k) for k in (1, 2, 3, 4, 5)]
        opts = common.ai_opts(plan, JOB, answers=["auto"] * 4, real=True, generate_first=True,
                              look=[dict(mode="replay", source=src, pause=1)])
        res = common.run_gui("ai_flow", opts)
        self.assertTrue(res["ok"], f"{res.get('error')}\n{res.get('stderr_tail', '')}")
        # the look: the mold is found in the real still pictures, and confirmed
        self.assertEqual(len(res["looks"]), 1)
        lk = res["looks"][0]
        self.assertTrue(lk["found"], lk["card"])
        self.assertTrue(lk["picture_on_card"])
        self.assertTrue(lk["pressed"])
        self.assertIsNone(lk["plan"]["closer"])                    # a view the reading was checked in: no second look
        P = res["proposals"]
        self.assertEqual(len(P), 4)
        # the mold middle of the look against the one the reading of pass 1 gives (the replayed pictures show
        # the job where it was recorded: path centre 3.25 mm right of the work home)
        fit = (JOB["work_home"][0] + 3.25 + P[0]["centre"][0], JOB["work_home"][1] + P[0]["centre"][1])
        apart = math.hypot(lk["mold"][0] - fit[0], lk["mold"][1] - fit[1])
        self.assertLess(apart, 0.3)
        self.assertLess(math.hypot(*lk["plan"]["shift"]), 1.0)     # the recorded job was nearly centred
        for p in P:
            self.assertEqual(p.get("posts_while_waiting"), [])
        # passes 1 and 2: wet spot seen, centre read by the tracker and confirmed by the circle finder
        ref = {}
        path = os.environ.get("SPRAYER_TEST_REFERENCE")
        if path and os.path.isfile(path):
            with open(path) as f:
                key = os.path.basename(os.path.dirname(src)) + "/" + os.path.basename(src)
                ref = {row["layer"]: row["e"] for row in json.load(f)["jobs"].get(key, {}).get("layers", [])}
        for k in (1, 2):
            p = P[k - 1]
            self.assertEqual(p["spot"], "seen")
            self.assertIsNotNone(p["centre"])
            self.assertNotIn("not used to move the path", p["card"])
            if k in ref:
                self.assertLess(math.hypot(p["centre"][0] - ref[k][0], p["centre"][1] - ref[k][1]), 0.05)
        self.assertRegex(P[0]["wants"], r"Shift the next pass 0\.\d\d mm left \(X -0\.\d\d\) and 0\.\d\d mm down \(Y -0\.\d\d\)")
        # the ink runs out: from pass 3 or 4 on the card warns, and proposes the trigger angle by the lab's rule
        self.assertIn(P[3]["spot"], ("none", "can't tell"))
        self.assertIn("pump", P[3]["warn"])
        dry = [p for p in P if p["spot"] == "none"]
        self.assertTrue(dry, [p["spot"] for p in P])
        self.assertEqual(dry[0]["angle_to"], dry[0]["angle_from"] + 2)
        text = "\n".join(res["notes"]["records"])
        self.assertIn("JOB ENDED: all 5 pass(es) were run", text)
        self.assertEqual(res["notes"]["work_home"], [112.5, 105.5])
        print(f"\n    look: mold middle {lk['mold'][0]:.2f}, {lk['mold'][1]:.2f} mm from machine home, {apart:.2f} mm from "
              f"where the reading of pass 1 puts it; job moved {lk['plan']['shift'][0]:+.2f}, {lk['plan']['shift'][1]:+.2f} mm")
        print("    " + " | ".join(f"pass {p['pass_no']}: {p['spot']}, {p['wants']}" for p in P), end=" ")


if __name__ == "__main__":
    unittest.main(verbosity=2)
