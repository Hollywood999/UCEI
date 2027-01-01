"""Version 2 at the real GUI, against the fake OctoPrint server: the look
for the mold before pass 1, and the operator's starting trigger angle.

The stand-in recorder puts a simulated mold on the bed, at another place in
every test, and writes for each look job the pictures a camera on the head
would take of it. After the Confirm, the pictures of the passes show what
that same mold gives for the path that was really sent.

Checked in every run (FlowBase.run_flow): nothing is sent while a look card
waits; every look file sent has no pump (Z) word, no trigger angle but 0,
no spray-speed move and ends with the air off; no pass is sent before a
Confirm; no text shows a volume or says "home" without saying which one."""
import math
import os
import re
import sys
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import common
import ai_controller as ai
import test_ai_flow as v1
from test_ai_flow import uploads, job_posts, pass_uploads, look_uploads, spray_starts, sprayed_middle, angle_in, dist

# a 10 mm circle as the lab sprays it into the 12.3 mm opening: its middle is 3.25 mm right of the work home
JOB = dict(shape="Circle", width=10, path="ZigZag", passes=1, spacing=1.0, feed=300, delay=0, plume=3.5, angle=29,
           work_home=(100, 100))
REL = (3.25, 0.0)
ON_MOLD = 0.3       # mm: how close to the simulated mold the sprayed shape must lie (from the G-code sent)
FOUND = 0.15        # mm: how closely a look reads the generated pictures
CONFIRM = "Confirm mold and\nspray pass 1 at {} degrees"
CONFIRM_2 = "Confirm: one more look,\nthen pass 1 at {} degrees"


def job(**changes):
    return dict(JOB, **changes)


def look_head(text):
    m = re.search(r"^G0 X(-?[\d.]+) Y(-?[\d.]+) F800$", text, re.M)
    return float(m.group(1)), float(m.group(2))


def flat(text):
    return " ".join(str(text).split())


@unittest.skipUnless(common.have_display() and common.have_cv(), "needs a display and OpenCV")
class LookFlow(v1.FlowBase, unittest.TestCase):

    def on_the_mold(self, res, mold=None, passes=None):
        """End to end: the middle of the sprayed shape of every pass file that was sent lies on the simulated
        mold (taken from the moves of the G-code alone)."""
        mold = mold or res["notes"]["sim_mold"]
        files = pass_uploads(res) if passes is None else passes
        self.assertTrue(files)
        for f in files:
            mid = sprayed_middle(f["text"])
            self.assertLess(dist((mid[0] - mold[0], mid[1] - mold[1])), ON_MOLD, (mid, mold))
        return files

    def records(self, res):
        return "\n".join(res["notes"]["records"])

    # ---------- the normal course ----------
    def test_look_confirm_spray(self):
        res = self.run_flow([{}], job(passes=2), answers=["auto"])
        n = res["notes"]
        self.assertEqual(len(res["looks"]), 1)
        lk = res["looks"][0]
        # the simulated mold lies 3.5 mm right of and 1.0 mm below the work home (nearer the front): found there
        self.assertEqual(n["sim_mold"], [103.5, 99.0])
        self.assertTrue(lk["found"])
        self.assertLess(dist((lk["mold"][0] - 103.5, lk["mold"][1] - 99.0)), FOUND)
        self.assertEqual(lk["head"], [100.0, 100.0])                      # looked from the work home
        self.assertEqual(lk["pictures"][1], 12)
        self.assertGreaterEqual(lk["pictures"][0], 10)
        self.assertAlmostEqual(lk["opening_mm"], 12.25, delta=0.3)
        # the move: the circle's middle is 3.25 mm right of the work home, so 0.25 mm right and 1.0 mm down
        shift = lk["plan"]["shift"]
        self.assertLess(dist((shift[0] - 0.25, shift[1] + 1.0)), FOUND)
        self.assertIsNone(lk["plan"]["closer"])
        self.assertEqual(lk["plan"]["problem"], "")
        card = flat(lk["card"])
        self.assertIn("Is this the mold? (look 1: air only, no ink used)", card)
        self.assertRegex(card, r"MOLD 12\.\d mm opening; its middle is X 103\.[456], Y (99\.[01]|98\.9) mm from machine home = "
                               r"X \+3\.[456], Y -(1\.[01]|0\.9) mm from the work home\.")
        self.assertRegex(card, r"WANTS Move the job 0\.[123]\d mm right \(X \+0\.[123]\d\) and (1\.0|0\.9)\d mm down "
                               r"\(Y -(1\.0|0\.9)\d\) onto the mold middle\. The saved work home stays as it is\.")
        self.assertIn("fits, 1.1 mm to spare", card)
        self.assertIn("Start angle 29 degrees, from your Trigger box. Check it for this airbrush", card)
        self.assertNotIn("ONE MORE LOOK", card)
        # the real picture is on the card, big enough to judge; the list of past proposals makes room for it
        self.assertTrue(lk["picture_on_card"])
        self.assertGreaterEqual(lk["picture_size"][0], 380)
        self.assertGreaterEqual(lk["picture_size"][1], 148)
        self.assertTrue(lk["history_hidden"])
        self.assertEqual(lk["buttons"], {"approve": [CONFIRM.format(29), "normal"], "unchanged": ["Look again", "normal"],
                                         "stop": ["Stop job", "normal"]})
        self.assertIn("Nothing is sprayed until you press Confirm", lk["status"])
        self.assertTrue(lk["pressed"])
        # the look job itself: exactly this file, once, through the program's own upload and start
        looks = look_uploads(res)
        self.assertEqual(len(looks), 1)
        self.assertEqual(looks[0]["text"].splitlines(),
                         ["G21", "G90", "M280 P0 S0", "M107 P0", "G4 P250", "M211 S0", "G28 X Y", "G0 X100.00 Y100.00 F800",
                          "M400", "M106 P0 S255", "G4 S6.0", "M280 P0 S0", "M107 P0", "G4 P200", "G28 X Y"])
        self.assertEqual(looks[0]["form"], pass_uploads(res)[0]["form"])
        self.assertEqual(len(job_posts(res, "start")), 1 + 2)
        # end to end: both passes lie on the mold, by exactly the move the card announced
        files = self.on_the_mold(res)
        self.assertEqual(len(files), 2)
        got = v1.shift_of(files[0]["text"], n["full_file"])
        self.assertAlmostEqual(got[0], shift[0], delta=0.0101)
        self.assertAlmostEqual(got[1], shift[1], delta=0.0101)
        self.assertEqual(n["base"], shift)
        self.assertEqual(n["mold_confirmed"], lk["mold"])
        # ... and the reading of pass 1 agrees: the spray is centred, nothing is left to correct
        p = res["proposals"][0]
        self.assertLess(dist(p["centre"]), 0.2)
        self.assertEqual(p["step"], [0.0, 0.0])
        self.assertRegex(flat(p["card"]), r"MOLD Confirmed at the look: its middle is X 103\.[456], Y (99\.[01]|98\.9) mm from "
                                          r"machine home; the job is centred on it\.")
        self.assertIn("you started at 29 degrees; the AI stays between 23 and 35", flat(p["card"]))
        # the record of it
        text = self.records(res)
        self.assertIn("JOB STARTED: 2 pass(es). First a look for the mold at the work home (no ink)", text)
        self.assertIn("Starting trigger angle 29 degrees, set by you.", text)
        self.assertRegex(text, r"Look 1: mold middle X 103\.[456], Y (99\.[01]|98\.9) mm from machine home \(job moved .*\)\. "
                               r"YOU CHOSE: CONFIRM, spray pass 1 at 29 degrees\.")
        self.assertIn("JOB ENDED: all 2 pass(es) were run", text)
        self.assertIn("The job file goes back to the unmoved job; the saved work home (X 100.0, Y 100.0 mm from machine "
                      "home) was never changed.", text)
        # the run log: the look has its own row and is no spray run; the passes are counted as before
        rows = n["run_rows"]
        self.assertEqual(len(rows), 3)
        look_row = [r for r in rows if "LOOK" in r["comments"]]
        self.assertEqual(len(look_row), 1)
        self.assertTrue(look_row[0]["comments"].startswith("AI controller: LOOK 1 (not a spray run: trigger closed, no pump "
                                                           "move, air on for 6 s) with the head at X 100.0, Y 100.0 mm from "
                                                           "machine home"))
        self.assertEqual(look_row[0]["stop_reason"], "completed")
        self.assertEqual(sorted(r["comments"][:26] for r in rows if r not in look_row),
                         ["AI controller: pass 1 of 2", "AI controller: pass 2 of 2"])
        self.assertEqual(n["angle_box"], "29")
        self.assertEqual(n["limits"], [23.0, 35.0])
        self.common_end(res)

    def test_mold_somewhere_else_every_time(self):
        """Four jobs, the mold in a different direction from where the job expects it each time. The sign of
        the move is the machine's: right is X +, up (away from the front) is Y +."""
        for view, words in (((1.4, 0.8), r"left \(X -1\.\d\d\) and 0\.\d\d mm up \(Y \+0\.\d\d\)"),
                            ((4.1, -1.3), r"right \(X \+0\.\d\d\) and 1\.\d\d mm down \(Y -1\.\d\d\)"),
                            ((3.9, 0.9), r"right \(X \+0\.\d\d\) and 0\.\d\d mm up \(Y \+0\.\d\d\)"),
                            ((1.5, -1.4), r"left \(X -1\.\d\d\) and 1\.\d\d mm down \(Y -1\.\d\d\)")):
            res = self.run_flow([{}], JOB, look=[dict(view=view)])
            lk = res["looks"][0]
            mold = (100.0 + view[0], 100.0 + view[1])
            self.assertEqual(res["notes"]["sim_mold"], list(mold))
            self.assertTrue(lk["found"], view)
            self.assertLess(dist((lk["mold"][0] - mold[0], lk["mold"][1] - mold[1])), FOUND, view)
            want = (view[0] - REL[0], view[1] - REL[1])
            self.assertLess(dist((lk["plan"]["shift"][0] - want[0], lk["plan"]["shift"][1] - want[1])), FOUND, view)
            self.assertRegex(flat(lk["card"]), words)
            self.assertIsNone(lk["plan"]["closer"])
            self.assertEqual(len(look_uploads(res)), 1)
            files = self.on_the_mold(res, mold)
            self.assertEqual(len(files), 1)
            got = v1.shift_of(files[0]["text"], res["notes"]["full_file"])
            self.assertAlmostEqual(got[0], lk["plan"]["shift"][0], delta=0.0101)
            self.assertAlmostEqual(got[1], lk["plan"]["shift"][1], delta=0.0101)
            self.common_end(res)

    # ---------- a mold seen from further off: one more look from closer ----------
    def test_second_look_that_agrees_goes_on_by_itself(self):
        res = self.run_flow([{}], JOB, look=[dict(view=(9.0, 6.0)), {}])
        mold = (109.0, 106.0)
        self.assertEqual(len(res["looks"]), 1)                 # one card, one press
        lk = res["looks"][0]
        self.assertTrue(lk["found"])
        self.assertLess(dist((lk["mold"][0] - mold[0], lk["mold"][1] - mold[1])), 0.45)      # from far: roughly
        closer = lk["plan"]["closer"]
        self.assertIsNotNone(closer)
        self.assertGreater(lk["plan"]["view_off"], 2.0)
        # said before the press, on the card and on the button
        card = flat(lk["card"])
        self.assertRegex(card, r"Seen \d\.\d mm off the checked view\. After Confirm ONE MORE LOOK \(no ink\) is taken from "
                               r"X 106\.\d, Y 106\.\d mm from machine home\. If it agrees within 0\.5 mm, pass 1 starts by "
                               r"itself; if not, you are asked again\.")
        self.assertEqual(lk["buttons"]["approve"], [CONFIRM_2.format(29), "normal"])
        # the second look: from where the mold is seen as in the checked views, again without ink
        looks = look_uploads(res)
        self.assertEqual(len(looks), 2)
        self.assertEqual(look_head(looks[0]["text"]), (100.0, 100.0))
        head2 = look_head(looks[1]["text"])
        self.assertAlmostEqual(head2[0], closer[0], delta=0.0051)
        self.assertAlmostEqual(head2[1], closer[1], delta=0.0051)
        self.assertLess(dist((head2[0] - (mold[0] - 2.6), head2[1] - (mold[1] + 0.3))), 0.45)
        text = self.records(res)
        self.assertRegex(text, r"YOU CHOSE: CONFIRM at 29 degrees; one more look from closer first\.")
        self.assertRegex(text, r"Look 2 \(closer\): mold middle X 109\.\d, Y 10[56]\.\d mm from machine home, 0\.\d\d mm from "
                               r"the look before: agrees\. Pass 1 is sent as confirmed\.")
        # no pass before the second look was read; then pass 1 on the mold, as the closer look has it
        files = self.on_the_mold(res, mold)
        self.assertEqual(len(files), 1)
        self.assertGreater(files[0]["n"], looks[1]["n"])
        self.assertLess(dist((res["notes"]["mold_confirmed"][0] - mold[0], res["notes"]["mold_confirmed"][1] - mold[1])), FOUND)
        self.assertEqual([r["comments"][:24] for r in res["notes"]["run_rows"] if "LOOK" in r["comments"]],
                         ["AI controller: LOOK 1 (n", "AI controller: LOOK 2 (n"])
        self.common_end(res)

    def test_the_cards_of_a_look_need_no_scrolling(self):
        """On the screen (this test shows the window): the usual card fits under its picture. A card with more
        to say (one more look announced; a closer look that did not agree) gets a lower picture, so that
        nothing has to be scrolled to read what the Confirm button will do."""
        res = self.run_flow([{}], JOB, looks=["stop"], show=True)
        lk = res["looks"][0]
        self.assertTrue(lk["on_screen"])
        self.assertTrue(lk["fits"], lk["card"])
        w, h = lk["picture_size"]
        self.assertAlmostEqual(h, 150 * w / 384, delta=1)                  # the usual height
        res = self.run_flow([{}], JOB, look=[dict(view=(9.0, 6.0)), dict(moved=(0.9, 0.0))], looks=["confirm", "stop"],
                            show=True)
        first, second = res["looks"]
        self.assertIn("ONE MORE LOOK", first["card"])
        self.assertIn("pass 1 was NOT started", second["card"])
        for lk in (first, second):
            self.assertTrue(lk["on_screen"])
            self.assertTrue(lk["picture_on_card"])
            self.assertTrue(lk["fits"], lk["card"])
            w, h = lk["picture_size"]
            self.assertAlmostEqual(h, 96 * w / 384, delta=1)               # the lower picture
        self.assertEqual(pass_uploads(res), [])

    def test_second_look_that_disagrees_asks_again(self):
        """Between the two looks the plate is moved by 0.9 mm: pass 1 is not started, a new card asks."""
        res = self.run_flow([{}], JOB, look=[dict(view=(9.0, 6.0)), dict(moved=(0.9, 0.0))])
        self.assertEqual(len(res["looks"]), 2)
        first, second = res["looks"]
        mold = (109.9, 106.0)
        self.assertEqual(res["notes"]["sim_mold"], list(mold))
        self.assertEqual(second["second_of"], first["mold"])
        card = flat(second["card"])
        self.assertRegex(card, r"The closer look puts the mold (0\.[6-9]|1\.[0-2])\d mm from where look 1 had it \(limit 0\.5 mm\): "
                               r"pass 1 was NOT started\.")
        self.assertIn("(look 2: air only, no ink used)", card)
        self.assertRegex(card, r"still pictures, from X 106\.\d, Y 106\.\d mm from machine home \(the closer look\)\.")
        # nothing was sprayed before the second card was answered
        files = pass_uploads(res)
        self.assertEqual(len(files), 1)
        self.assertGreaterEqual(v1.position(res, files[0]["n"]), second["n_requests"])
        self.assertEqual(second["buttons"]["approve"], [CONFIRM.format(29), "normal"])     # from here no further look
        self.assertLess(dist((second["mold"][0] - mold[0], second["mold"][1] - mold[1])), FOUND)
        self.on_the_mold(res, mold)
        self.assertEqual(len(look_uploads(res)), 2)
        self.common_end(res)

    # ---------- look again, without starting the job again ----------
    def test_mold_not_found_then_look_again_from_a_new_work_home(self):
        res = self.run_flow([{}], JOB, look=[dict(mode="no_mold"), dict(view=(3.0, 0.5))], looks=["confirm", "again", "confirm"],
                            events={"at_look_1": [{"home": [108.0, 96.0]}]})
        self.assertEqual(len(res["looks"]), 2)
        first, second = res["looks"]
        # look 1: the plate is in view, its opening is not
        self.assertFalse(first["found"])
        card = flat(first["card"])
        self.assertIn("Mold not found (look 1: air only, no ink used)", card)
        self.assertIn("No round opening of the mold's size is in view. Nothing is guessed and nothing is sprayed.", card)
        self.assertIn("Jog the head until the mold's opening is in the camera picture next to the nozzle, press Set Work "
                      "Home, then Look again. The job does not have to be started again.", card)
        self.assertIn("Looked from the work home, X 100.0, Y 100.0 mm from machine home.", card)
        self.assertTrue(first["picture_on_card"])                          # what the camera saw is shown all the same
        self.assertEqual(first["buttons"]["approve"][1], "disabled")
        self.assertEqual(first["buttons"]["unchanged"], ["Look again", "normal"])
        self.assertIn("Mold not found: no pass can be sprayed from this look.", first["status"])
        # the operator jogs and sets the work home: the card says what to press
        after = first["after"][0]
        self.assertEqual(after["work_home"], [108.0, 96.0])
        self.assertIn("Work home changed to X 108.0, Y 96.0 mm from machine home after this look: press Look again. "
                      "Nothing is sprayed.", after["status"])
        self.assertEqual(after["buttons"]["approve"][1], "disabled")
        # Confirm is dead (even called directly); Look again goes to the new work home
        self.assertFalse(first["pressed"])
        self.assertEqual(first["posts_after_dead_button"], 0)
        self.assertEqual(first["phase_after_dead_button"], "look_card")
        self.assertEqual((first["then"], first["then_pressed"]), ("again", True))
        looks = look_uploads(res)
        self.assertEqual([look_head(u["text"]) for u in looks], [(100.0, 100.0), (108.0, 96.0)])
        mold = (111.0, 96.5)
        self.assertTrue(second["found"])
        self.assertEqual(second["home"], [108.0, 96.0])
        self.assertLess(dist((second["mold"][0] - mold[0], second["mold"][1] - mold[1])), FOUND)
        self.assertRegex(flat(second["card"]), r"= X \+3\.[01], Y \+0\.[45] mm from the work home\.")
        text = self.records(res)
        self.assertEqual(text.count("JOB STARTED"), 1)                     # the same job throughout
        self.assertIn("Look 1: mold not found (no round opening of the mold's size is in view).", text)
        self.assertIn("Look 1: YOU CHOSE: LOOK AGAIN from the work home X 108.0, Y 96.0 mm from machine home.", text)
        # pass 1 lies on the mold; the whole job put back at the end is the unmoved one at the operator's new work home
        every = [u for u in uploads(res) if v1.job_file(u["name"]) and ai.gcode_layers(u["text"])]
        pass1, back = every[-2], every[-1]
        self.on_the_mold(res, mold, [pass1])
        mid = sprayed_middle(back["text"])
        self.assertLess(dist((mid[0] - (108.0 + REL[0]), mid[1] - 96.0)), 0.011)
        self.assertEqual(back["form"], {"select": "true", "print": "false"})
        self.assertEqual(len(spray_starts(res)), 1)
        self.assertTrue(res["notes"]["last_generated_is_current"])
        self.common_end(res, full_back=False, work_home=(108.0, 96.0))       # the operator's own change, and only that

    def test_work_home_changed_after_a_look_that_found_the_mold(self):
        """The picture on the card was taken from the old work home: it cannot be confirmed any more."""
        res = self.run_flow([{}], JOB, look=[{}, dict(view=(2.8, -0.4))], looks=["confirm", "again", "confirm"],
                            events={"at_look_1": [{"home": [104.0, 103.0]}]})
        first, second = res["looks"]
        self.assertTrue(first["found"])
        self.assertEqual(first["buttons"]["approve"], [CONFIRM.format(29), "normal"])
        after = first["after"][0]
        self.assertEqual(after["buttons"]["approve"][1], "disabled")
        self.assertIn("Work home changed to X 104.0, Y 103.0 mm from machine home after this look: press Look again. "
                      "Nothing is sprayed.", after["status"])
        self.assertFalse(first["pressed"])
        self.assertEqual(first["posts_after_dead_button"], 0)
        self.assertEqual([look_head(u["text"]) for u in look_uploads(res)], [(100.0, 100.0), (104.0, 103.0)])
        mold = (106.8, 102.6)
        self.assertLess(dist((second["mold"][0] - mold[0], second["mold"][1] - mold[1])), FOUND)
        every = [u for u in uploads(res) if v1.job_file(u["name"]) and ai.gcode_layers(u["text"])]
        self.on_the_mold(res, mold, [every[-2]])
        self.assertGreaterEqual(v1.position(res, every[-2]["n"]), second["n_requests"])
        self.common_end(res, full_back=False, work_home=(104.0, 103.0))

    def test_recordings_that_cannot_be_used_then_one_that_can(self):
        """Five looks in one job: no recording, the recording of another job, unreadable pictures, a recorder
        that has not finished, and then a good one. Each of the first four says why and sprays nothing."""
        res = self.run_flow([{}], JOB, looks=["again", "again", "again", "again", "confirm"],
                            look=[dict(mode="none"), dict(mode="wrong"), dict(mode="garbage"), dict(mode="unfinished"), {}],
                            config={"recording_wait_s": 12.0}, time_limit=900)
        self.assertEqual(len(res["looks"]), 5)
        for lk, why in zip(res["looks"], ("No recording that started between", "not the look that was sent",
                                          "only 0 of the look's pictures could be read", "had not finished")):
            self.assertFalse(lk["found"])
            self.assertIn("Mold not found", lk["card"])
            self.assertRegex(flat(lk["card"]), "(?i)" + why)
            self.assertEqual(lk["buttons"]["approve"][1], "disabled")
            self.assertTrue(lk["pressed"])                                 # Look again
        good = res["looks"][4]
        self.assertTrue(good["found"])
        self.assertIn("(look 5: air only, no ink used)", good["card"])
        self.assertEqual(len(look_uploads(res)), 5)
        files = self.on_the_mold(res)
        self.assertEqual(len(files), 1)
        self.assertGreaterEqual(v1.position(res, files[0]["n"]), good["n_requests"])
        self.assertEqual(self.records(res).count("JOB STARTED"), 1)
        self.assertEqual(len([r for r in res["notes"]["run_rows"] if "LOOK" in r["comments"]]), 5)
        self.common_end(res)

    # ---------- limits ----------
    def test_mold_too_far_away(self):
        res = self.run_flow([{}], JOB, look=[dict(view=(3.25 + 15.7, 0.0))], looks=["confirm", "stop"])
        lk = res["looks"][0]
        self.assertTrue(lk["found"])                                       # it is seen, but a look may not follow that far
        self.assertRegex(lk["plan"]["problem"], r"the mold is 15\.\d mm from where the job expects it, further than the "
                                                r"15 mm a look may follow")
        card = flat(lk["card"])
        self.assertRegex(card, r"further than the 15 mm a look may follow\. Nothing is sprayed\.")
        self.assertIn("Jog the head to the mold, press Set Work Home, then Look again.", card)
        self.assertNotIn("Move the job", card)
        self.assertEqual(lk["buttons"]["approve"][1], "disabled")
        self.assertIn("This look cannot be used (see the card).", lk["status"])
        self.assertFalse(lk["pressed"])
        self.assertEqual(lk["posts_after_dead_button"], 0)
        self.assertEqual(pass_uploads(res), [])
        self.assertEqual(spray_starts(res), [])
        self.assertIn("you stopped it at the look; no pass was run", self.records(res))
        self.common_end(res)

    def test_move_that_would_leave_the_bed(self):
        # a 14 mm circle reaches 10.5 mm right of the work home, to X = 198.5; the mold asks for 1.75 mm more
        res = self.run_flow([{}], job(width=14, spacing=1.5, feed=800, work_home=(188.0, 100)), look=[dict(view=(7.0, 0.0))],
                            looks=["confirm", "stop"])
        lk = res["looks"][0]
        self.assertTrue(lk["found"])
        self.assertRegex(lk["plan"]["problem"], r"centred on this mold the job would leave the bed \(.*\)")
        self.assertIsNone(lk["plan"]["closer"])
        self.assertIn("would leave the bed", flat(lk["card"]))
        self.assertEqual(lk["buttons"]["approve"][1], "disabled")
        self.assertFalse(lk["pressed"])
        self.assertEqual(lk["posts_after_dead_button"], 0)
        self.assertEqual(pass_uploads(res), [])
        self.assertEqual(spray_starts(res), [])
        self.common_end(res, work_home=(188.0, 100.0))

    def test_path_that_does_not_fit_in_the_opening_is_a_warning(self):
        """A 14 mm circle is wider than the 12.3 mm opening. The card says so in its warning colour; whether
        to spray is the operator's decision."""
        res = self.run_flow([{}], job(width=14, spacing=1.5, feed=800))
        lk = res["looks"][0]
        self.assertLess(lk["plan"]["margin"], -0.7)
        self.assertRegex(flat(lk["card"]), r"WARNING Path and 3\.5 mm plume reach 7\.0 mm from the middle; the opening's radius "
                                           r"is 6\.\d mm: does NOT fit, 0\.\d mm over the rim\.")
        self.assertEqual(lk["buttons"]["approve"][1], "normal")
        self.on_the_mold(res)
        self.common_end(res)

    # ---------- every path type ----------
    def test_other_shapes_and_paths(self):
        """The middle of the sprayed shape is put on the mold whatever the shape and the path. (These shapes
        are larger than the opening; the card warns, the test presses Confirm.)"""
        for settings in (dict(shape="Rectangle", width=12, length=9, path="ZigZag", spacing=1.5, feed=800),
                         dict(shape="Circle", width=12, path="Spiral", spacing=1.0, feed=800),
                         dict(shape="Rectangle", width=11, length=11, path="Cross-Hatch", spacing=1.5, feed=800, passes=2),
                         dict(shape="Circle", width=12, path="Isotropic", spacing=1.5, feed=800, passes=2)):
            res = self.run_flow([{}], job(**settings), look=[dict(view=(3.9, 0.9))], answers=["unchanged"])
            lk = res["looks"][0]
            self.assertTrue(lk["found"], settings)
            full = res["notes"]["full_file"]
            files = pass_uploads(res)
            self.assertEqual(len(files), settings.get("passes", 1), settings)
            # pass 1: its middle on the mold
            self.on_the_mold(res, (103.9, 100.9), files[:1])
            # every pass: moved by the same amount as pass 1, and that is the move the card announced
            whole = ai.gcode_layers(full)
            per = len(whole) // len(files)                                 # spray stretches in one pass (2 for some paths)
            self.assertEqual(per * len(files), len(whole), settings)
            for k, f in enumerate(files):
                mine = ai.gcode_layers(f["text"])
                self.assertEqual(len(mine), per, settings)
                for sent, unmoved in zip(mine, whole[k * per:(k + 1) * per]):
                    sent, unmoved = sent["pts"], unmoved["pts"]
                    self.assertEqual(len(sent), len(unmoved), settings)
                    d = sent[:, :2] - unmoved[:, :2]
                    self.assertLess(float(abs(d - d[0]).max()), 0.0101, settings)
                    self.assertAlmostEqual(float(d[0][0]), lk["plan"]["shift"][0], delta=0.0101)
                    self.assertAlmostEqual(float(d[0][1]), lk["plan"]["shift"][1], delta=0.0101)
            self.common_end(res)

    # ---------- the starting trigger angle is the operator's ----------
    def test_start_is_refused_without_a_valid_angle_or_with_auto_air_off(self):
        res = self.run_flow([{}], JOB, refusals=[{"angle": ""}, {"angle": "0"}, {"angle": "abc"}, {"angle": "300"},
                                                 {"air": False}])
        R = res["notes"]["refusals"]
        self.assertEqual(len(R), 5)
        for r, why in zip(R, ("the Trigger box is empty", "keeps the trigger closed", "is not a whole number",
                              "between 1 and 270", "\"Auto Air\" (Additional tab) is switched off")):
            self.assertFalse(r["job"], r["what"])
            self.assertEqual(r["posts"], [], r["what"])                    # nothing went to the machine
            self.assertEqual(r["phase"], "idle")
            self.assertIn("Not started:", r["status"])
            self.assertIn(why, flat(r["card"]))                            # (the status line shows its beginning)
            self.assertIn(r["status"].rstrip(".")[:100], flat(r["card"]))
            self.assertIn("Nothing was sent to the machine.", r["card"])
            self.assertTrue(r["file_is_whole_job"])                        # and the job file was not touched
            self.assertEqual(r["tab"], "AI")
        self.assertIn("Not started: the Trigger box is empty. Enter the starting trigger angle for this airbrush there "
                      "(Dimensions tab), then press Start Print again.", flat(R[0]["card"]))
        self.assertIn("neither the look nor a pass could be read", flat(R[4]["card"]))
        # with the box filled in again the very same Start goes through
        self.assertEqual(len(res["looks"]), 1)
        self.on_the_mold(res)
        self.assertEqual(self.records(res).count("JOB STARTED"), 1)
        self.common_end(res)

    def test_angle_changed_while_the_look_card_waits(self):
        """The operator may correct the angle for this airbrush at the card: the card and the button follow,
        an empty or impossible box greys the button out, and the job sprays with what stands there at the press."""
        res = self.run_flow([dict(e_mm=(0.0, 0.0), ink=3.0, wide_px=16.0), dict(e_mm=(0.0, 0.0), ink=v1.INK)], job(passes=2),
                            answers=["approve"],
                            events={"at_look_1": [{"angle": "33"}, {"angle": ""}, {"angle": "0"}, {"angle": "41"}]})
        lk = res["looks"][0]
        self.assertEqual(lk["buttons"]["approve"], [CONFIRM.format(29), "normal"])
        a33, empty, zero, a41 = lk["after"]
        self.assertEqual(a33["buttons"]["approve"], [CONFIRM.format(33), "normal"])
        self.assertIn("Start angle 33 degrees, from your Trigger box.", flat(a33["card"]))
        for bad, why in ((empty, "the Trigger box is empty"), (zero, "the Trigger box holds 0, which keeps the trigger closed")):
            self.assertEqual(bad["buttons"]["approve"][1], "disabled")
            self.assertIn(f"Waiting: {why}", bad["status"])
            self.assertIn("the Trigger box holds no valid angle", flat(bad["card"]))
            self.assertEqual(bad["buttons"]["unchanged"][1], "normal")
        self.assertEqual(a41["buttons"]["approve"], [CONFIRM.format(41), "normal"])
        self.assertIn("Start angle 41 degrees, from your Trigger box.", flat(a41["card"]))
        self.assertTrue(lk["pressed"])
        n = res["notes"]
        self.assertEqual(n["angle_start"], 41)
        self.assertEqual(n["limits"], [35.0, 47.0])                        # 6 degrees either side of 41, not of 29
        self.assertIn("YOU CHOSE: CONFIRM, spray pass 1 at 41 degrees.", self.records(res))
        # pass 1 at 41; too much ink there: lowered by the usual 2 degrees for pass 2
        files = [f for f in pass_uploads(res) if len(ai.gcode_layers(f["text"])) == 1]      # (not the whole job put back)
        self.assertEqual([set(angle_in(f["text"])) for f in files], [{41}, {39}])
        p = res["proposals"][0]
        self.assertEqual((p["angle_from"], p["angle_to"]), (41, 39))
        self.assertIn("you started at 41 degrees; the AI stays between 35 and 47", flat(p["card"]))
        # at the end the operator's own starting angle is back in the box, and the card says which was last in use
        self.assertEqual(n["angle_box"], "41")
        said = "Trigger angle last in use: 39 degrees. The Trigger box is back at your starting angle, 41 degrees."
        self.assertIn(said, self.records(res))
        self.assertIn(said, flat(n["final_card"]))
        rows = [r for r in n["run_rows"] if "LOOK" not in r["comments"]]
        self.assertEqual(sorted(str(r["servo_angle"]) for r in rows), ["39", "41"])
        # the whole job put back is the one the operator would have generated at 41 degrees
        back = uploads(res)[-1]
        self.assertEqual(set(angle_in(back["text"])), {41})
        self.assertEqual(sprayed_middle(back["text"]), sprayed_middle(n["full_file"]))
        self.assertTrue(n["last_generated_is_current"])
        self.common_end(res, full_back=False)

    def test_limits_follow_the_operators_start(self):
        """Started at 41 degrees with 2 degrees allowed above it: one raise to 43 when no ink shows, then
        Unclog, never 45. The order (raise, then Unclog) is the lab's, unchanged."""
        plan = [dict(e_mm=(0.0, 0.0), ink=v1.INK), dict(e_mm=(0.0, 0.0), ink=0), dict(e_mm=(0.0, 0.0), ink=0),
                dict(e_mm=(0.0, 0.0), ink=v1.INK)]
        res = self.run_flow(plan, job(passes=4, angle=41, width=14, spacing=1.5, feed=800), answers=["auto"] * 3,
                            config={"angle_above_start_deg": 2, "spot_gone_z": 4.6})
        P = res["proposals"]
        self.assertEqual(res["notes"]["limits"], [35.0, 43.0])
        self.assertEqual([p["spot"] for p in P], ["seen", "none", "none"])
        self.assertEqual((P[1]["angle_from"], P[1]["angle_to"], P[1]["unclog"]), (41, 43, False))
        self.assertEqual(P[2]["angle_from"], 43)
        self.assertTrue(P[2]["unclog"])                                    # 45 would be outside the limit: Unclog instead
        files = pass_uploads(res)
        self.assertEqual([set(angle_in(f["text"])) for f in files], [{41}, {41}, {43}, {41}])
        self.assertEqual(res["notes"]["angle_box"], "41")
        self.common_end(res)

    def test_angle_goes_back_after_stop_and_after_estop(self):
        """The AI lowered the angle during the job; however the job ends, the operator's own starting angle
        is back in the Trigger box and the record says which angle was last in use."""
        plan = [dict(e_mm=(0.0, 0.0), ink=3.0, wide_px=16.0), dict(e_mm=(0.0, 0.0), ink=v1.INK)]
        big = job(passes=3, width=14, spacing=1.5, feed=800)
        for answers, events, how in ((["approve", "stop"], {}, "you stopped it after pass 2"),
                                     (["approve"], {"during_pass_2": "estop"}, "E-STOP was pressed"),
                                     (["approve"], {"during_pass_2": "stop"}, "pass 2 ended early")):
            res = self.run_flow(plan, big, answers=answers, events=events)
            files = pass_uploads(res)
            self.assertEqual([set(angle_in(f["text"])) for f in files], [{29}, {27}], how)
            text = self.records(res)
            self.assertIn(how, text)
            self.assertIn("Trigger angle last in use: 27 degrees. The Trigger box is back at your starting angle, 29 degrees.",
                          text)
            self.assertEqual(res["notes"]["angle_box"], "29", how)
            self.common_end(res)

    # ---------- stopping at any moment ----------
    def test_stop_at_the_look_card(self):
        res = self.run_flow([{}], JOB, looks=["stop"])
        lk = res["looks"][0]
        self.assertTrue(lk["found"])
        self.assertTrue(lk["pressed"])
        self.assertEqual(pass_uploads(res), [])
        self.assertEqual(spray_starts(res), [])
        text = self.records(res)
        self.assertIn("Look 1: YOU CHOSE: STOP.", text)
        self.assertIn("JOB ENDED: you stopped it at the look; no pass was run. Passes run: 0 of 1.", text)
        self.assertNotIn("Trigger angle last in use", text)               # no pass, no angle in use
        self.common_end(res)

    def test_stop_print_during_a_look(self):
        res = self.run_flow([{}], JOB, events={"during_look_1": "stop"})
        self.assertEqual(res["notes"]["phase_during_look_1"], "look")
        self.assertIn("Look 1 is running (no ink). Stop Print, Pause and E-STOP work as always.",
                      res["notes"]["status_during_look_1"])
        self.assertEqual(len(job_posts(res, "cancel")), 1)
        self.assertEqual(res["looks"], [])                                 # no card: the look was not finished
        self.assertEqual(pass_uploads(res), [])
        self.assertEqual(spray_starts(res), [])
        self.assertRegex(self.records(res), r"JOB ENDED: look 1 ended early \(.*\); no ink was used\. Passes run: 0 of 1\.")
        self.common_end(res)

    def test_estop_during_a_look(self):
        res = self.run_flow([{}], JOB, events={"during_look_1": "estop"})
        self.assertIn("M112", res["commands"])
        m112 = next(r["n"] for r in res["requests"] if r["method"] == "POST" and "M112" in str(r.get("json")))
        self.assertEqual([r for r in job_posts(res, "start") if r["n"] > m112], [])
        self.assertEqual([u for u in uploads(res) if u["n"] > m112 and ai.gcode_layers(u["text"]) and len(ai.gcode_layers(
            u["text"])) != len(ai.gcode_layers(res["notes"]["full_file"]))], [])
        self.assertEqual(res["looks"], [])
        self.assertEqual(pass_uploads(res), [])
        self.assertIn("E-STOP was pressed: the job ends here and nothing more is sent", self.records(res))
        self.common_end(res)

    def test_estop_while_the_look_card_waits(self):
        res = self.run_flow([{}], JOB, events={"at_look_1": ["estop"]})
        lk = res["looks"][0]
        self.assertIn("M112", res["commands"])
        self.assertEqual(lk["after_estop_buttons"], ["disabled"] * 3)
        self.assertEqual(lk["uploads_after_estop_click"], 0)               # the card's buttons are dead after E-STOP
        self.assertEqual(pass_uploads(res), [])
        self.assertEqual(spray_starts(res), [])
        self.assertIn("E-STOP was pressed", self.records(res))
        self.common_end(res)

    def test_pause_and_resume_during_a_look(self):
        res = self.run_flow([{}], JOB, events={"during_look_1": "pause_resume"})
        self.assertEqual(len(job_posts(res, "pause")), 2)
        self.assertEqual(len(res["looks"]), 1)                             # the look went on to its end and was read
        self.assertEqual(len(look_uploads(res)), 1)
        self.on_the_mold(res)
        self.common_end(res)

    def test_double_clicks_and_start_pressed_again(self):
        res = self.run_flow([{}], job(passes=2), look=[dict(mode="no_mold"), {}], looks=["again", "confirm"], answers=["unchanged"],
                            events={"double_start": True, "double_click": True, "at_look_2": ["start_again"]})
        self.assertEqual(len(look_uploads(res)), 2)                        # one look per press, not per click
        self.assertEqual(len(pass_uploads(res)), 2)
        self.assertEqual(len(job_posts(res, "start")), 2 + 2)
        self.assertEqual(res["looks"][1]["posts_on_second_start"], 0)      # Start Print while a look card waits: nothing sent
        text = self.records(res)
        self.assertEqual(text.count("JOB STARTED"), 1)
        self.assertEqual(text.count("YOU CHOSE: LOOK AGAIN"), 1)
        self.assertEqual(text.count("YOU CHOSE: CONFIRM"), 1)
        self.on_the_mold(res)
        self.common_end(res)

    def test_window_closed_during_a_look_and_at_the_card(self):
        for events in ({"during_look_1": "close"}, {"at_look_1": ["close"]}):
            res = self.run_flow([{}], JOB, events=events, linger_s=2.5)
            self.assertEqual(res["exit"], 0)
            self.assertEqual(res.get("posts_after_close"), [], events)     # a closed window sends nothing more
            self.assertEqual(pass_uploads(res), [])

    def test_other_setting_changed_while_the_look_card_waits(self):
        res = self.run_flow([{}], JOB, events={"at_look_1": ["change_setting"]})
        lk = res["looks"][0]
        self.assertTrue(lk["pressed"])                                     # the press ends the job instead of spraying
        self.assertEqual(pass_uploads(res), [])
        self.assertEqual(spray_starts(res), [])
        self.assertIn("a setting other than the Trigger box and the work home was changed while the look waited, so "
                      "nothing more was sent", self.records(res))
        self.assertEqual(res["notes"]["work_home"], [100.0, 100.0])

    # ---------- the pump ----------
    def test_look_is_the_same_whatever_the_pump_is_set_to(self):
        """The look file holds no pump move in either pump mode nor with the pump switched off, and the card
        shows nothing of the pump."""
        texts = []
        for settings in (dict(pump_mode="mL/h", pump_value=5), dict(pump_mode="mL/pass", pump_value=0.02), dict(pump_on=False)):
            res = self.run_flow([{}], job(**settings), looks=["stop"])
            look = look_uploads(res)
            self.assertEqual(len(look), 1)
            self.assertNotRegex(look[0]["text"], v1.PUMP_MOVE)
            texts.append(look[0]["text"])
            self.assertNotRegex(res["looks"][0]["card"].lower(), "pump|syringe")
            self.assertEqual(spray_starts(res), [])
        self.assertEqual(texts[0], texts[1])
        self.assertEqual(texts[0], texts[2])


if __name__ == "__main__":
    unittest.main(verbosity=2)
