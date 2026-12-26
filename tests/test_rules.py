"""The rules of the AI controller, without pictures, GUI or machine:
limits and signs of the path shift, the lab's trigger-angle / Unclog rules,
the wording of a proposal, and how a recording is matched to a pass."""
import itertools
import json
import math
import os
import sys
import time
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import ai_controller as ai
import common

CFG = ai.load_settings(os.path.join(common.tmp_root(), "none.json"))[0]


class ShiftLimits(unittest.TestCase):
    def test_no_reading_no_move(self):
        for e in (None, (float("nan"), 0.0)):
            self.assertEqual(ai.plan_shift(e, (0, 0), CFG)["step"], (0.0, 0.0))

    def test_dead_band_and_threshold(self):
        self.assertEqual(ai.plan_shift((0.15, 0.10), (0, 0), CFG)["step"], (0.0, 0.0))     # 0.18 mm: centred
        self.assertEqual(ai.plan_shift((0.25, 0.10), (0, 0), CFG)["step"], (0.0, 0.0))     # 0.27 mm: under 0.3
        self.assertNotEqual(ai.plan_shift((0.30, 0.10), (0, 0), CFG)["step"], (0.0, 0.0))  # 0.32 mm: acts

    def test_gain(self):
        sx, sy = ai.plan_shift((0.4, -0.3), (0, 0), CFG)["step"]
        self.assertAlmostEqual(sx, 0.28)
        self.assertAlmostEqual(sy, -0.21)

    def test_step_limit(self):
        p = ai.plan_shift((-2.0, 1.0), (0, 0), CFG)
        self.assertAlmostEqual(math.hypot(*p["step"]), 0.5)
        self.assertLess(p["step"][0], 0)
        self.assertGreater(p["step"][1], 0)
        self.assertTrue(any("per pass" in t for t in p["limited"]))

    def test_total_limit_is_from_the_job_start(self):
        total = (0.0, 0.0)
        for _ in range(6):                       # the same large reading again and again
            p = ai.plan_shift((-3.0, 0.0), total, CFG)
            total = p["total"]
            self.assertLessEqual(math.hypot(*total), 1.0 + 1e-9)
        self.assertAlmostEqual(total[0], -1.0)
        self.assertEqual(p["step"], (0.0, 0.0))
        self.assertIn("total limit", " ".join(p["limited"]))
        # a reading that points back towards the start is still followed
        back = ai.plan_shift((0.6, 0.0), total, CFG)
        self.assertGreater(back["step"][0], 0)

    def test_every_move_brings_the_spray_nearer(self):
        vals = (-2.5, -0.9, -0.35, 0.0, 0.31, 0.8, 1.7)
        for ex, ey, tx, ty in itertools.product(vals, vals, (-0.9, 0.0, 0.6), (-0.5, 0.0, 0.8)):
            p = ai.plan_shift((ex, ey), (tx, ty), CFG)
            sx, sy = p["step"]
            self.assertLessEqual(math.hypot(sx, sy), CFG["max_step_mm"] + 1e-9)
            self.assertLessEqual(math.hypot(*p["total"]), max(CFG["max_total_mm"], math.hypot(tx, ty)) + 1e-9)
            if (sx, sy) != (0.0, 0.0):
                # e is the shift that would centre the spray, so after moving by s the remaining error is e - s
                self.assertLess(math.hypot(ex - sx, ey - sy), math.hypot(ex, ey))
                self.assertGreater(sx * ex + sy * ey, 0)          # never against the reading

    def test_bed_guard_refuses(self):
        p = ai.plan_shift((-0.9, 0.0), (0, 0), CFG, fits=lambda tx, ty: "X -0.5 to 10.0" if tx < 0 else None)
        self.assertEqual(p["step"], (0.0, 0.0))
        self.assertIn("leave the bed", p["why"])

    def test_words_carry_the_machine_signs(self):
        self.assertEqual(ai.direction_words(-0.4, 0.2), "0.40 mm left (X -0.40) and 0.20 mm up (Y +0.20)")
        self.assertEqual(ai.direction_words(0.4, -0.2), "0.40 mm right (X +0.40) and 0.20 mm down (Y -0.20)")
        self.assertEqual(ai.direction_words(0.0, 0.0), "0 mm")


def hist(*items):
    return [{"angle": a, "spot": s, "unclog_before": False} for a, s in items]


class LabRules(unittest.TestCase):
    """wet spot seen = not clogged; no wet spot = first raise the trigger
    angle, then Unclog; too much wet spot is bad too."""

    def test_seen_keeps(self):
        a = ai.advise_angle(hist((29, ai.SEEN)), CFG)
        self.assertEqual((a["action"], a["to"], a["warn"]), ("keep", 29, False))

    def test_no_spot_raises_by_two(self):
        a = ai.advise_angle(hist((29, ai.SEEN), (29, ai.NONE)), CFG)
        self.assertEqual((a["action"], a["to"], a["warn"]), ("raise", 31, True))

    def test_raise_then_unclog(self):
        h = hist((29, ai.SEEN), (29, ai.NONE), (31, ai.NONE), (33, ai.NONE))
        self.assertEqual(ai.advise_angle(h, CFG)["to"], 35)
        a = ai.advise_angle(h + hist((35, ai.NONE)), CFG)            # raised 6 degrees without a spot
        self.assertEqual((a["action"], a["to"]), ("unclog", 29))

    def test_upper_limit(self):
        a = ai.advise_angle(hist((38, ai.SEEN), (38, ai.NONE)), CFG)
        self.assertEqual((a["action"], a["to"]), ("raise", 39))
        a = ai.advise_angle(hist((38, ai.SEEN), (38, ai.NONE), (39, ai.NONE)), CFG)
        self.assertEqual(a["action"], "unclog")
        for start in range(20, 40):
            h = hist((start, ai.SEEN))
            ang = start
            for _ in range(8):
                h += hist((ang, ai.NONE))
                a = ai.advise_angle(h, CFG)
                if a["action"] != "raise":
                    break
                self.assertEqual(a["to"] - ang, 2 if ang + 2 <= min(39, start + 6) else min(39, start + 6) - ang)
                ang = a["to"]
                self.assertTrue(20 <= ang <= 39)
            self.assertEqual(a["action"], "unclog")

    def test_too_much_lowers(self):
        a = ai.advise_angle(hist((29, ai.TOO_MUCH)), CFG)
        self.assertEqual((a["action"], a["to"]), ("lower", 27))
        a = ai.advise_angle(hist((20, ai.TOO_MUCH)), CFG)
        self.assertEqual((a["action"], a["warn"]), ("keep", True))

    def test_cannot_tell_never_guesses(self):
        a = ai.advise_angle(hist((29, ai.SEEN), (29, ai.UNKNOWN)), CFG)
        self.assertEqual((a["action"], a["to"], a["warn"]), ("keep", 29, True))

    def test_returns_to_the_last_good_angle_after_unclog(self):
        h = hist((29, ai.SEEN), (29, ai.NONE), (31, ai.NONE), (33, ai.NONE), (35, ai.NONE))
        self.assertEqual(ai.advise_angle(h, CFG)["to"], 29)


def reading(centre=(0.0, 0.0), z=20.0, change=-1.0, sd=0.05, wide=2.0, how="tracker", cc=0.1, level=170, view=True,
            wide_z=5.0):
    spot = None if z is None else {"z": z, "change": change, "sd": sd, "width_mm": 2.4, "wide_mm": wide, "wide_z": wide_z,
                                    "level": level, "clipped": 0.0}
    return {"path": "x", "centre": centre, "centre_why": "" if centre else "glare", "centre_se": 0.05, "spot": spot,
            "spot_why": "" if spot else "glare", "view_clear": view, "pictures": (28, 28), "angle": 29.0, "how": how,
            "tip_shift": (0, 0, 1.0), "fit_rms_px": 1.0, "start_delay_s": 0.2, "cross_check_mm": cc, "seconds": 1.0}


def job(k=1, n=4, total=(0.0, 0.0), angle=29, history=(), known=()):
    return {"pass_no": k, "passes": n, "total": total, "angle": angle, "history": list(history),
            "known_changes": list(known), "unclog_before": False}


class Proposals(unittest.TestCase):
    def test_shift_text_has_numbers_and_signs(self):
        p = ai.build_proposal(reading(centre=(-0.6, 0.3)), job(), CFG)
        self.assertTrue(p["changes"])
        self.assertAlmostEqual(p["step"][0], -0.42)
        self.assertAlmostEqual(p["step"][1], 0.21)
        self.assertIn("0.42 mm left (X -0.42) and 0.21 mm up (Y +0.21)", p["wants"])
        self.assertIn("70 %", p["why"])
        self.assertEqual(p["warn"], "")
        text = " ".join(t for _, t in ai.proposal_lines(p))
        for word in ("Wet spot: seen", "Centre:", "View: clear", "28 of 28"):
            self.assertIn(word, text)

    def test_no_ink_is_never_just_continue(self):
        """Whatever else is read, a pass without confirmed ink carries a warning."""
        for centre, z, known, view in itertools.product(((0, 0), (-0.8, 0.2), None), (0.5, None), ((), (1.0,)), (True, False)):
            p = ai.build_proposal(reading(centre=centre, z=z, view=view), job(known=known, history=hist((29, ai.SEEN)) if known else ()), CFG)
            self.assertIn(p["spot"], (ai.NONE, ai.UNKNOWN))
            self.assertTrue(p["warn"], f"no warning for {centre} {z} {known}")
            self.assertIn("pump", p["warn"])
            rows = dict(ai.proposal_lines(p))
            self.assertIn("warn", rows)

    def test_no_ink_after_ink_proposes_the_angle(self):
        p = ai.build_proposal(reading(z=0.8), job(k=2, known=(1.0,), history=hist((29, ai.SEEN))), CFG)
        self.assertEqual(p["spot"], ai.NONE)
        self.assertEqual((p["angle_from"], p["angle_to"], p["unclog"]), (29, 31, False))
        self.assertIn("raise the trigger angle from 29 to 31 degrees", p["wants"].lower())

    def test_unclog_after_the_raises(self):
        h = hist((29, ai.SEEN), (29, ai.NONE), (31, ai.NONE), (33, ai.NONE))
        p = ai.build_proposal(reading(z=0.8), job(k=5, n=8, angle=35, known=(1.0,), history=h), CFG)
        self.assertTrue(p["unclog"])
        self.assertEqual(p["angle_to"], 29)
        self.assertTrue(p["wants"].startswith("Run Unclog before the next pass"))

    def test_same_colour_is_cannot_tell_not_a_clog(self):
        p = ai.build_proposal(reading(z=0.8), job(), CFG)            # nothing seen, and nothing ever seen before
        self.assertEqual(p["spot"], ai.UNKNOWN)
        self.assertEqual(p["angle_to"], 29)
        self.assertFalse(p["unclog"])
        self.assertIn("same colour", " ".join(p["saw"]))

    def test_too_dark_or_clipped_is_cannot_tell(self):
        for level in (12, 252):
            p = ai.build_proposal(reading(level=level), job(), CFG)
            self.assertEqual(p["spot"], ai.UNKNOWN)

    def test_too_much(self):
        p = ai.build_proposal(reading(wide=8.0, wide_z=40.0), job(), CFG)
        self.assertEqual(p["spot"], ai.TOO_MUCH)
        self.assertEqual(p["angle_to"], 27)
        # a wide patch that barely stands out of the noise (plate texture) is not "too much ink"
        p = ai.build_proposal(reading(wide=8.0, wide_z=8.0, z=1.0), job(known=(1.0,), history=hist((29, ai.SEEN))), CFG)
        self.assertEqual(p["spot"], ai.NONE)

    def test_doubtful_centre_is_shown_but_not_used(self):
        for kw in (dict(how="tracker", cc=None), dict(how="tracker", cc=0.9), dict(how="circle finder", cc=None)):
            p = ai.build_proposal(reading(centre=(-0.9, 0.0), **kw), job(), CFG)
            self.assertEqual(p["step"], (0.0, 0.0), kw)
            self.assertIn("not used to move the path", " ".join(p["saw"]))
            self.assertIn("0.90 mm left", " ".join(p["saw"]))
        p = ai.build_proposal(reading(centre=(-0.9, 0.0), how="tracker", cc=0.3), job(), CFG)
        self.assertNotEqual(p["step"], (0.0, 0.0))

    def test_last_pass_has_nothing_to_approve(self):
        p = ai.build_proposal(reading(centre=(-0.9, 0.0)), job(k=4, n=4), CFG)
        self.assertTrue(p["last"])
        self.assertFalse(p["changes"])
        self.assertEqual(p["step"], (0.0, 0.0))

    def test_bed_guard_in_the_proposal(self):
        p = ai.build_proposal(reading(centre=(-0.9, 0.0)), job(), CFG, fits=lambda tx, ty: "X -0.4 to 13.0, Y 95.0 to 105.0 mm")
        self.assertEqual(p["step"], (0.0, 0.0))
        self.assertIn("leave the bed", p["why"])


class Passes(unittest.TestCase):
    def test_split_and_shift(self):
        a, b, c = [(0, 0), (1, 0)], [(1, 1), (0, 1)], [(0, 2), (1, 2)]
        paths = [a, b, "DWELL", a, b, "DWELL", a, b]
        self.assertEqual(ai.split_passes(paths, 1), [[a, b], [a, b], [a, b]])
        iso = [a, "DWELL", b, "DWELL", a, "DWELL", b]              # a pattern with its own pause inside each pass
        self.assertEqual(ai.split_passes(iso, 2), [[a, "DWELL", b], [a, "DWELL", b]])
        moved = ai.shifted_paths([a, "DWELL", c], 0.25, -0.5)
        self.assertEqual(moved, [[(0.25, -0.5), (1.25, -0.5)], "DWELL", [(0.25, 1.5), (1.25, 1.5)]])
        self.assertEqual(a, [(0, 0), (1, 0)])                       # the original is untouched


class Matching(unittest.TestCase):
    def setUp(self):
        self.root = os.path.join(common.tmp_root(), f"match_{id(self)}")
        self.day = time.strftime("%Y-%m-%d")

    def make(self, name, start, gcode="G1 X1\n", run_file=None, final=True):
        d = os.path.join(self.root, self.day, name)
        os.makedirs(os.path.join(d, "frames"))
        with open(os.path.join(d, "frames.csv"), "w") as f:
            f.write("file,kind,epoch,trigger_angle\n")
        with open(os.path.join(d, "job.gcode"), "w") as f:
            f.write(gcode)
        meta = {"recorder_start_epoch": start}
        if run_file:
            meta["spray_log_run_file"] = run_file
        if final:
            meta["final_state"] = "operational"
        with open(os.path.join(d, "meta.json"), "w") as f:
            json.dump(meta, f)
        return d

    def test_time_window_and_job_file(self):
        now = time.time()
        old = self.make("10-00-00_raster", now - 500)
        mine = self.make("10-08-00_raster", now - 20, gcode="G1 X2\n")
        unclog = self.make("10-08-10_unclog", now - 12, gcode="M280 P0 S40\n")
        self.assertEqual(ai.match_recording(self.root, now - 25, now - 5, 8.0, None, "G1 X2\r\n")[0], mine)
        self.assertEqual(ai.match_recording(self.root, now - 25, now - 5, 8.0, None, None)[0], unclog)   # newest in the window
        path, words = ai.match_recording(self.root, now - 200, now - 100, 8.0, None, "G1 X2\n")
        self.assertIsNone(path)
        self.assertIn("no recording", words)
        self.assertTrue(ai.recording_finished(mine))
        self.assertNotEqual(old, mine)

    def test_run_log_name_wins(self):
        now = time.time()
        a = self.make("11-00-00_raster", now - 30, run_file=f"/somewhere/SprayLogs/{self.day}/11-00-00.csv")
        self.make("11-00-20_raster", now - 10, run_file=f"/somewhere/SprayLogs/{self.day}/11-00-19.csv")
        got = ai.match_recording(self.root, now - 12, now, 2.0, os.path.join("x", "SprayLogs", self.day, "11-00-00.csv"), None)[0]
        self.assertEqual(got, a)

    def test_missing_folder_and_unfinished(self):
        path, words = ai.match_recording(os.path.join(self.root, "nope"), 0, 1, 8.0)
        self.assertIsNone(path)
        self.assertIn("does not exist", words)
        d = self.make("12-00-00_raster", time.time(), final=False)
        self.assertFalse(ai.recording_finished(d))


class Settings(unittest.TestCase):
    def test_damaged_config_is_ignored(self):
        p = os.path.join(common.tmp_root(), "bad_config.json")
        with open(p, "w") as f:
            f.write("{not json")
        cfg, note = ai.load_settings(p)
        self.assertEqual(cfg["gain"], 0.7)
        self.assertIn("could not be read", note)

    def test_defaults_are_the_agreed_numbers(self):
        self.assertEqual((CFG["gain"], CFG["dead_band_mm"], CFG["act_above_mm"], CFG["max_step_mm"], CFG["max_total_mm"]),
                         (0.7, 0.2, 0.3, 0.5, 1.0))
        self.assertEqual((CFG["angle_step_deg"], CFG["angle_min_deg"], CFG["angle_max_deg"]), (2, 20, 39))


if __name__ == "__main__":
    unittest.main(verbosity=2)
