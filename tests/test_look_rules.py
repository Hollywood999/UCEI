"""Version 2, the rules without pictures, GUI or machine: the look file,
the operator's starting trigger angle and the limits that count from it,
what follows from a look that found the mold (the move of the job, the
closer look, the limits), and the wording of the look card."""
import math
import os
import re
import sys
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import ai_controller as ai
import common

CFG = ai.load_settings(os.path.join(common.tmp_root(), "none.json"))[0]
VOLUME = re.compile(r"\u00b5|\bu[lL]\b|\bm[lL]\b|microlit|millilit|mm3", re.IGNORECASE)
# "home" alone says nothing on a machine with two of them: every "home" in a text is the work home or machine home
BARE_HOME = re.compile(r"(?<!work )(?<!machine )\bhome\b", re.IGNORECASE)
AIR_ON, AIR_OFF = "M106 P0 S255", "M107 P0"


def look_text(x=112.5, y=105.5, wait=6.0):
    return ai.look_gcode(x, y, wait, 800, AIR_ON, AIR_OFF, 200)


def found(mold=(115.1, 105.2), head=(112.5, 105.5), opening=12.25, apart=0.05, pictures=(12, 12)):
    out = ai.no_look("")
    out.update(found=True, mold=mold, head=head, view=(mold[0] - head[0], mold[1] - head[1]), opening_mm=opening,
               apart_mm=apart, pictures=pictures)
    return out


class LookFile(unittest.TestCase):
    def test_the_file_of_a_look(self):
        lines = look_text().splitlines()
        self.assertEqual(lines, ["G21", "G90", "M280 P0 S0", "M107 P0", "G4 P250", "M211 S0", "G28 X Y",
                                 "G0 X112.50 Y105.50 F800", "M400", "M106 P0 S255", "G4 S6.0", "M280 P0 S0", "M107 P0",
                                 "G4 P200", "G28 X Y"])
        self.assertEqual(ai.look_file_problem(look_text()), "")

    def test_no_ink_can_leave_the_brush_in_a_look(self):
        """No pump (Z) word, no trigger angle but 0, no spray-speed move, machine home first and last, and the
        air is off at the end: for a range of positions and waiting times."""
        for x, y, wait in ((0, 0, 1), (112.5, 105.5, 6), (200, 200, 12.5), (3.21, 198.76, 6)):
            text = look_text(x, y, wait)
            self.assertEqual(ai.look_file_problem(text), "")
            lines = text.splitlines()
            self.assertFalse(any(re.search(r"\bZ", ln) for ln in lines))
            self.assertEqual({ln for ln in lines if ln.startswith("M280")}, {"M280 P0 S0"})
            self.assertFalse(any(ln.split()[0] in ("G1", "G2", "G3") for ln in lines))
            self.assertEqual(ai.gcode_layers(text), [])                       # nothing in it counts as spraying
            self.assertEqual(lines[6], "G28 X Y")
            self.assertEqual(lines[-1], "G28 X Y")
            self.assertEqual([ln for ln in lines if ln[:4] in ("M106", "M107")][-1], AIR_OFF)
            self.assertLess(lines.index("M400"), lines.index(AIR_ON))         # the air opens when the head has arrived

    def test_a_file_that_is_not_a_look_is_refused(self):
        good = look_text()
        for change, word in ((("G4 S6.0", "M280 P0 S29\nG4 S6.0"), "trigger"),
                             (("G4 S6.0", "G1 X120 Y105.5 F200"), "spray-speed move"),
                             (("G4 S6.0", "G1 X112.5 Y105.5 Z0.3 F200"), "pump"),
                             (("G0 X112.50 Y105.50 F800", "G0 X112.50 Y105.50 Z1 F800"), "pump"),
                             (("M107 P0\nG4 P200", "G4 P200"), "air off"),
                             (("M400", "M400\nG0 X50 Y50 F800"), "travel moves"),
                             (("M280 P0 S0\nM107 P0\nG4 P250", "M280 P0 S5\nM107 P0\nG4 P250"), "trigger")):
            bad = good.replace(*change, 1)
            self.assertNotEqual(bad, good)
            self.assertIn(word, ai.look_file_problem(bad), change)
        # a whole job file of the program's own kind is never a look
        job = "G21\nG90\nM280 P0 S0\nG28 X Y\nG0 X100 Y100 F800\nM400\nM280 P0 S29\nG1 X110 Y100 Z0.01 F200\nM280 P0 S0\nM107 P0\n"
        self.assertNotEqual(ai.look_file_problem(job), "")


class StartAngle(unittest.TestCase):
    def test_the_angle_is_the_operators(self):
        self.assertEqual(ai.start_angle("29"), (29, ""))
        self.assertEqual(ai.start_angle(" 45 "), (45, ""))
        self.assertEqual(ai.start_angle("270"), (270, ""))
        self.assertEqual(ai.start_angle("1"), (1, ""))

    def test_empty_zero_or_invalid_is_refused_in_plain_words(self):
        for text, word in (("", "empty"), ("   ", "empty"), (None, "empty"), ("0", "keeps the trigger closed"),
                           ("00", "keeps the trigger closed"), ("abc", "not a whole number"), ("29.5", "not a whole number"),
                           ("-5", "between 1 and 270"), ("271", "between 1 and 270"), ("300", "between 1 and 270")):
            angle, why = ai.start_angle(text)
            self.assertIsNone(angle, text)
            self.assertIn(word, why, text)

    def test_limits_count_from_the_operators_start(self):
        self.assertEqual(ai.angle_limits(29, CFG), (23.0, 35.0))
        self.assertEqual(ai.angle_limits(45, CFG), (39.0, 51.0))       # another airbrush, another range
        self.assertEqual(ai.angle_limits(3, CFG), (1.0, 9.0))          # never below what opens the trigger at all
        self.assertEqual(ai.angle_limits(268, CFG), (262.0, 270.0))    # never above the program's own range
        wide = dict(CFG, angle_above_start_deg=10, angle_below_start_deg=2)
        self.assertEqual(ai.angle_limits(29, wide), (27.0, 39.0))

    def test_optional_absolute_limits(self):
        self.assertEqual((CFG["angle_min_deg"], CFG["angle_max_deg"]), (None, None))         # off by default
        both = dict(CFG, angle_min_deg=28, angle_max_deg=31)
        self.assertEqual(ai.angle_limits(29, both), (28.0, 31.0))
        self.assertEqual(ai.angle_limits(29, dict(CFG, angle_max_deg=33)), (23.0, 33.0))
        for bad in (0, -4, 400, "x"):                                   # outside the program's range: not used
            self.assertEqual(ai.angle_limits(29, dict(CFG, angle_min_deg=bad, angle_max_deg=bad)), (23.0, 35.0))

    def test_the_rules_follow_the_operators_start(self):
        """Raise, then Unclog, unchanged; but nothing is proposed further than 6 degrees from the start."""
        def dry(start):
            cfg = ai.job_cfg(CFG, start)
            history, angle, seen = [{"angle": start, "spot": ai.SEEN}], start, []
            for _ in range(12):
                history = history + [{"angle": angle, "spot": ai.NONE}]
                a = ai.advise_angle(history, cfg)
                seen.append((a["action"], a["to"]))
                if a["action"] == "unclog":
                    return seen
                angle = a["to"]
        self.assertEqual(dry(29), [("raise", 31), ("raise", 33), ("raise", 35), ("unclog", 29)])
        self.assertEqual(dry(45), [("raise", 47), ("raise", 49), ("raise", 51), ("unclog", 45)])
        for start in (12, 29, 45, 120):
            cfg = ai.job_cfg(CFG, start)
            angle = start
            for _ in range(8):                                          # too much ink again and again
                a = ai.advise_angle([{"angle": angle, "spot": ai.TOO_MUCH}], cfg)
                self.assertGreaterEqual(a["to"], start - 6)
                angle = a["to"]
            self.assertEqual(angle, start - 6)
            self.assertIn("lowest allowed angle", a["why"])
        # an absolute limit cuts the raise short: Unclog comes sooner
        cfg = ai.job_cfg(dict(CFG, angle_max_deg=31), 29)
        a = ai.advise_angle([{"angle": 29, "spot": ai.SEEN}, {"angle": 29, "spot": ai.NONE}, {"angle": 31, "spot": ai.NONE}], cfg)
        self.assertEqual(a["action"], "unclog")

    def test_rules_without_limits_keep_to_the_programs_range(self):
        """The plain settings hold no limits (they come from the start angle): the rules then still stop at
        the total raise and at the program's own range."""
        a = ai.advise_angle([{"angle": 29, "spot": ai.SEEN}, {"angle": 29, "spot": ai.NONE}], CFG)
        self.assertEqual((a["action"], a["to"]), ("raise", 31))
        a = ai.advise_angle([{"angle": 270, "spot": ai.NONE}], CFG)
        self.assertEqual(a["action"], "unclog")
        a = ai.advise_angle([{"angle": 1, "spot": ai.TOO_MUCH}], CFG)
        self.assertEqual((a["action"], a["to"]), ("keep", 1))


class PlanOfALook(unittest.TestCase):
    WH = (112.5, 105.5)

    def plan(self, mold, rel=(3.25, 0.0), reach=3.25, plume=3.5, head=None, **kw):
        look = found(mold=mold, head=head or self.WH)
        cfg = kw.pop("cfg", CFG)
        return ai.plan_look(look, self.WH, rel, reach, plume, cfg, **kw)

    def test_shape_middle_of_every_path_kind(self):
        circle = [[(0.0, 0.0), (6.5, 0.0)], "DWELL", [(5.0, 1.0), (1.0, 1.0)], [(3.25, -3.25), (3.25, 3.25)]]
        (cx, cy), reach = ai.shape_middle(circle)
        self.assertEqual((cx, cy), (3.25, 0.0))
        self.assertAlmostEqual(reach, 3.25)
        rect = [[(0.0, 0.0), (20.0, 0.0), (20.0, 30.0), (0.0, 30.0)]]
        (cx, cy), reach = ai.shape_middle(rect)
        self.assertEqual((cx, cy), (10.0, 15.0))
        self.assertAlmostEqual(reach, math.hypot(10, 15))
        # the same rule as the reading after a pass uses for the middle of the path
        import numpy as np
        pts = np.array([(100.0 + x, 100.0 + y, 0.0) for p in circle if p != "DWELL" for x, y in p])
        self.assertEqual(tuple(ai.path_centre(pts) - 100.0), (3.25, 0.0))

    def test_the_move_puts_the_shape_on_the_mold_with_machine_signs(self):
        """Mold to the right of and above where the job has it: the job moves right (X +) and up (Y +)."""
        p = self.plan((112.5 + 3.25 + 1.4, 105.5 - 0.6))
        self.assertAlmostEqual(p["shift"][0], 1.4)
        self.assertAlmostEqual(p["shift"][1], -0.6)
        self.assertAlmostEqual(p["dist"], math.hypot(1.4, 0.6))
        self.assertAlmostEqual(p["from_home"][0], 4.65)
        self.assertAlmostEqual(p["from_home"][1], -0.6)
        self.assertEqual(p["problem"], "")
        words = ai.direction_words(*p["shift"])
        self.assertIn("1.40 mm right (X +1.40)", words)
        self.assertIn("0.60 mm down (Y -0.60)", words)
        # after the move the middle of the sprayed shape IS the mold middle, for any path
        for rel in ((3.25, 0.0), (0.0, 0.0), (10.0, 15.0), (-4.0, 2.5)):
            for mold in ((115.0, 105.0), (101.3, 118.9)):
                q = self.plan(mold, rel=rel)
                self.assertAlmostEqual(self.WH[0] + rel[0] + q["shift"][0], mold[0])
                self.assertAlmostEqual(self.WH[1] + rel[1] + q["shift"][1], mold[1])

    def test_a_view_that_was_checked_needs_no_second_look(self):
        vx, vy = CFG["look_view_mm"]
        for dx, dy in ((0, 0), (1.9, 0), (0, -1.9), (-1.3, 1.3)):
            p = self.plan((self.WH[0] + vx + dx, self.WH[1] + vy + dy))
            self.assertIsNone(p["closer"], (dx, dy))
            self.assertAlmostEqual(p["view_off"], math.hypot(dx, dy))

    def test_a_view_from_further_off_takes_one_more_look_from_closer(self):
        vx, vy = CFG["look_view_mm"]
        for dx, dy in ((2.1, 0), (0, -5), (-9, 6), (7, 7)):
            mold = (self.WH[0] + vx + dx, self.WH[1] + vy + dy)
            p = self.plan(mold)
            self.assertEqual(p["problem"], "")
            self.assertIsNotNone(p["closer"], (dx, dy))
            # from there the mold is seen exactly as in the recorded views the reading was checked in
            self.assertAlmostEqual(mold[0] - p["closer"][0], vx)
            self.assertAlmostEqual(mold[1] - p["closer"][1], vy)
            again = ai.plan_look(found(mold=mold, head=p["closer"]), self.WH, (3.25, 0.0), 3.25, 3.5, CFG)
            self.assertIsNone(again["closer"])
            self.assertEqual(again["shift"], p["shift"])                 # the same mold gives the same move

    def test_limits(self):
        far = self.plan((self.WH[0] + 3.25 + 15.2, 105.5))
        self.assertIn("further than the 15 mm a look may follow", far["problem"])
        self.assertIsNone(far["closer"])
        ok = self.plan((self.WH[0] + 3.25 + 14.8, 105.5))
        self.assertEqual(ok["problem"], "")
        self.assertIn("further than the 5 mm", self.plan((self.WH[0] + 3.25 + 5.5, 105.5),
                                                          cfg=dict(CFG, max_look_shift_mm=5))["problem"])
        # the bed guard of the program (it is asked with the move; any pass leaving the bed stops the look)
        off = self.plan((120.0, 105.5), off_bed=lambda dx, dy: "X 196.0 to 203.1" if dx > 3 else None)
        self.assertIn("leave the bed (X 196.0 to 203.1)", off["problem"])
        self.assertEqual(self.plan((117.0, 105.5), off_bed=lambda dx, dy: "x" if dx > 3 else None)["problem"], "")
        # a closer look must stay on the bed too
        edge = ai.plan_look(found(mold=(1.0, 6.0), head=(1.0, 1.0)), (1.0, 1.0), (0.0, 0.0), 3.0, 3.5, CFG, bed_mm=200.0)
        self.assertIn("too near the edge of the bed", edge["problem"])

    def test_fit_of_path_and_plume_in_the_opening(self):
        p = self.plan((115.75, 105.5))                       # reach 3.25 + half of 3.5 = 5.0 in a 6.125 radius
        self.assertAlmostEqual(p["margin"], 6.125 - 5.0)
        self.assertIn("fits, 1.1 mm to spare", p["fit"])
        p = self.plan((115.75, 105.5), reach=5.25)           # a 14 mm circle
        self.assertAlmostEqual(p["margin"], 6.125 - 7.0)
        self.assertIn("does NOT fit, 0.9 mm over the rim", p["fit"])
        self.assertIn("just fits", self.plan((115.75, 105.5), reach=4.375)["fit"])
        for plume in (None, 0, -1, float("nan")):
            p = self.plan((115.75, 105.5), plume=plume)
            self.assertIsNone(p["margin"])
            self.assertIn("Can't tell", p["fit"])

    def test_aim_offset_moves_look_and_fit_together(self):
        cfg = dict(CFG, aim_offset_mm=[-0.8, 0.2])
        vx, vy = CFG["look_view_mm"]
        # a look reports the aim point; the closer look still goes where the RIM is seen in the checked view
        rim = (self.WH[0] + vx + 6.0, self.WH[1] + vy)
        look = found(mold=(rim[0] - 0.8, rim[1] + 0.2), head=self.WH)
        look["view"] = (rim[0] - self.WH[0], rim[1] - self.WH[1])
        p = ai.plan_look(look, self.WH, (3.25, 0.0), 3.25, 3.5, cfg)
        self.assertAlmostEqual(rim[0] - p["closer"][0], vx)
        self.assertAlmostEqual(rim[1] - p["closer"][1], vy)
        self.assertAlmostEqual(p["margin"], 6.125 - 5.0 - math.hypot(0.8, 0.2))


class CardOfALook(unittest.TestCase):
    WH = (112.5, 105.5)

    def rows(self, look, plan, angle=29, n=1, **kw):
        return ai.look_rows(look, plan, n, angle, self.WH, CFG, **kw)

    def text(self, rows):
        return "\n".join(t for _, t in rows)

    def check_words(self, rows):
        for kind, t in rows:
            self.assertIsNone(VOLUME.search(t), t)
            self.assertIsNone(BARE_HOME.search(t.replace("Set Work Home", "")), t)
            self.assertNotIn("-0.0", t)

    def test_found(self):
        look = found(mold=(115.1, 105.2))
        plan = ai.plan_look(look, self.WH, (3.25, 0.0), 3.25, 3.5, CFG)
        rows = self.rows(look, plan)
        self.check_words(rows)
        t = self.text(rows)
        self.assertEqual(rows[0], ("head", "Is this the mold? (look 1: air only, no ink used)"))
        # the mold middle from machine home AND from the work home
        self.assertIn("its middle is X 115.1, Y 105.2 mm from machine home = X +2.6, Y -0.3 mm from the work home.", t)
        # the move in words with machine signs; the saved work home is not touched
        self.assertIn("Move the job 0.65 mm left (X -0.65) and 0.30 mm down (Y -0.30) onto the mold middle. The saved "
                      "work home stays as it is.", t)
        self.assertIn("fits, 1.1 mm to spare", t)
        self.assertIn("Start angle 29 degrees, from your Trigger box. Check it for this airbrush", t)
        self.assertIn("Found by both finders (0.05 mm apart) in 12 of 12 still pictures.", t)
        self.assertNotIn("ONE MORE LOOK", t)
        self.assertEqual([k for k, _ in rows], ["head", "mold", "wants", "why", "why", "label"])

    def test_no_angle_in_the_box(self):
        look = found()
        rows = self.rows(look, ai.plan_look(look, self.WH, (3.25, 0.0), 3.25, 3.5, CFG), angle=None)
        self.assertIn("the Trigger box holds no valid angle", self.text(rows))
        self.assertNotIn("Start angle None", self.text(rows))

    def test_the_second_look_is_announced_before_the_press(self):
        look = found(mold=(108.0, 112.0))
        plan = ai.plan_look(look, self.WH, (3.25, 0.0), 3.25, 3.5, CFG)
        rows = self.rows(look, plan)
        self.check_words(rows)
        warn = [t for k, t in rows if k == "warn"]
        self.assertEqual(len(warn), 1)
        self.assertIn("After Confirm ONE MORE LOOK (no ink) is taken from X 105.4, Y 112.3 mm from machine home", warn[0])
        self.assertIn("If it agrees within 0.5 mm, pass 1 starts by itself; if not, you are asked again.", warn[0])

    def test_a_path_that_does_not_fit_is_a_warning(self):
        look = found()
        rows = self.rows(look, ai.plan_look(look, self.WH, (5.25, 0.0), 5.25, 3.5, CFG))
        self.assertIn(("warn", "Path and 3.5 mm plume reach 7.0 mm from the middle; the opening's radius is 6.1 mm: "
                               "does NOT fit, 0.9 mm over the rim."), rows)

    def test_too_far_and_off_the_bed(self):
        look = found(mold=(135.0, 105.5))
        rows = self.rows(look, ai.plan_look(look, self.WH, (3.25, 0.0), 3.25, 3.5, CFG))
        self.check_words(rows)
        t = self.text(rows)
        self.assertIn("further than the 15 mm a look may follow. Nothing is sprayed.", t)
        self.assertIn("Jog the head to the mold, press Set Work Home, then Look again. The job does not have to be "
                      "started again.", t)
        self.assertNotIn("Move the job", t)

    def test_not_found(self):
        look = ai.no_look("no round opening of the mold's size is in view")
        rows = self.rows(look, None)
        self.check_words(rows)
        t = self.text(rows)
        self.assertEqual(rows[0], ("head", "Mold not found (look 1: air only, no ink used)"))
        self.assertIn("No round opening of the mold's size is in view. Nothing is guessed and nothing is sprayed.", t)
        self.assertIn("press Set Work Home, then Look again", t)
        self.assertIn("Looked from the work home, X 112.5, Y 105.5 mm from machine home.", t)
        # a reason that is a question keeps its own punctuation
        rows = self.rows(ai.no_look("is the recorder not running?"), None)
        self.assertIn("Is the recorder not running? Nothing is guessed", self.text(rows))

    def test_closer_look_that_does_not_agree_or_finds_nothing(self):
        first = (108.0, 112.0)
        look = found(mold=(108.9, 112.0), head=(105.4, 112.3))
        plan = ai.plan_look(look, self.WH, (3.25, 0.0), 3.25, 3.5, CFG)
        rows = self.rows(look, plan, n=2, second_of=first, head=(105.4, 112.3))
        self.check_words(rows)
        t = self.text(rows)
        self.assertIn("The closer look puts the mold 0.90 mm from where look 1 had it (limit 0.5 mm): pass 1 was NOT "
                      "started.", t)
        self.assertIn("still pictures, from X 105.4, Y 112.3 mm from machine home (the closer look).", t)
        rows = self.rows(ai.no_look("no round opening of the mold's size is in view"), None, n=2, second_of=first,
                         head=(105.4, 112.3))
        self.check_words(rows)
        t = self.text(rows)
        self.assertIn("Look 1 had it at X 108.0, Y 112.0 mm from machine home. Pass 1 was NOT started.", t)
        self.assertIn("Looked from X 105.4, Y 112.3 mm from machine home (the closer look; the work home is X 112.5, Y 105.5 mm from machine home)", t)


class Words(unittest.TestCase):
    def test_every_text_of_the_program_names_which_home(self):
        """All the texts in ai_controller.py: no "home" that is not "work home" or "machine home"."""
        with open(ai.__file__, encoding="utf-8") as f:
            source = f.read()
        code = re.sub(r'\\\n', "", source)
        joined = re.sub(r'"\s*\n\s*f?"', "", code)          # string literals that run over several lines
        for m in re.finditer(r'f?"((?:[^"\\\n]|\\.)*)"', joined):
            text = m.group(1)
            if "home" not in text.lower() or re.fullmatch(r"[\w.]+", text):
                continue
            clean = text.replace("Set Work Home", "").replace("home-switch", "").replace("home switch", "")
            clean = re.sub(r"\{[^{}]*\}", "", clean)          # what is worked out, not written
            self.assertIsNone(BARE_HOME.search(clean), text)

    def test_tab_title_says_test_version(self):
        with open(ai.__file__, encoding="utf-8") as f:
            self.assertIn('text="AI controller v2 (test version)"', f.read())


if __name__ == "__main__":
    unittest.main(verbosity=2)
