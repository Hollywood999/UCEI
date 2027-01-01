# Robotic Fuel Cell Sprayer: Deposition Control System
This project provides a centralized control interface for an automated robotic arm sprayer used in fuel cell fabrication. It integrates a custom Python GUI with an OctoPrint backend to manage G-code generation and hardware execution.

1. Systems Overview
   - **Controller:** Raspberry Pi 4
   - **Hardware Interface:** OctoPrint API
   - **Logic:** sprayer_controller.py
   - **Automation:** launch_gui.sh
  
2. Project Structure
       .
   
    ├── sprayer_controller.py   # Main Python GUI and logic
   
    ├── launch_gui.sh           # Bash script to initialize venv, octoprint server and install dependencies
   
    ├── requirements.txt        # Python dependencies (requests, etc.)
   
    ├── .gitignore              # Prevents venv and OctoPrint files from being tracked
   
    └── README.md               # Project documentation

3. AI controller (optional), version 2

   **This branch holds version 2, a test version. It has never run on the machine.** The version before it is on the branch `ai-controller` and is not changed by this one. New in version 2: before any ink is sprayed the AI looks where the mold is and asks you to confirm it, and the starting trigger angle is the one you set. "Putting version 2 on the Pi beside the old version" below says how to try it and how to go back.

   Off unless you switch it on. While it is off the program writes the same G-code and sends OctoPrint the same requests as before (this is tested, see "Tests" below). If `ai_controller.py`, OpenCV or the tracker file is missing, the program starts and works as always and the AI tab says what is missing.

   **What it does.** A camera on the brush looks at the mask opening while the machine sprays, and a recorder (not part of this repository) saves pictures of every job. With the switch on, Start Print first sends a look for the mold, which uses no ink (next paragraph). After you have confirmed the mold, the job is sent as one job per pass. After each pass the AI reads that pass's pictures and shows a card on the **AI** tab (the tab reads "AI controller v2 (test version)" at its top):

   - **SAW**: whether a wet spot was seen, how far and in which direction the spray lands from the middle of the opening, and whether the view was clear.
   - **WANTS**: what it proposes for the next pass, with the numbers, for example "Shift the next pass 0.46 mm left (X -0.46) and 0.21 mm up (Y +0.21)". Left, right, up and down are those of the map and the jog arrows; the machine sign is given beside each word.
   - **WHY**, and a **WARNING** when ink could not be confirmed.
   - **INK**: a count of passes, for example "3 passes sprayed so far, the last 1 with no wet spot seen. Pass 4 spends ink again." It tells you how many passes of this job have sprayed and how many of the latest ones showed no wet spot (or could not be judged). It shows no volume: the pump volumes this program works out are known to be incorrect, so the AI controller does not show them, and it reads nothing from the pump or syringe settings. The pump settings and the G-code are as they were.
   - Three buttons: **Approve**, **Run pass N unchanged**, **Stop job**. After a pass with no ink seen, or one that could not be judged, all three are the same grey: none of the buttons that spend ink is offered as the one to press.

   Nothing is sent to the machine until you press a button. There is no automatic mode. Stop Print, Pause and E-STOP work as always and do not depend on the AI controller. Every proposal and your answer are listed on the tab and written to `ai_controller.log` in the day's folder of the spray log.

   **The look for the mold (new in version 2).** The mold (the plate with the round opening; the texts above call that opening the mask opening) can lie at a slightly different place every time, so the AI finds it before pass 1:

   1. You jog the head to the mold and press Set Work Home, as always, and you enter the starting trigger angle for this airbrush in the Trigger box.
   2. Start Print with the switch on sends a look job, not a spray job: trigger closed, machine home (with the program's usual home-switch check), travel to the work home, air on, 6 s standing still, air off, back to machine home. The file of a look has no pump move, no trigger angle but 0 and no spray move; the AI controller checks this itself before it sends one, and the tests check every look file that is sent. **Why the air is on:** the recorder keeps pictures only while a job has the air switched on, so without air there would be nothing to read. Air with the trigger closed is what the machine already does in every pause between passes.
   3. The AI reads the recording of that look. It uses only pictures in which the head stands still, and looks for the round opening in the whole part of the plate the camera sees, not only near the nozzle. Two independent finders must put the circle at the same place within 0.5 mm; it must have the size of the opening (12.3 mm, within 8 %); it must be the only circle of that size; and it must not be in the picture taken at machine home (then it belongs to the camera side). If any of this fails, the card says **Mold not found** and why. It never guesses.
   4. The card **Is this the mold?** shows the camera picture with the opening it found (blue circle, cross at its middle) and the planned path of pass 1 with its plume (yellow) drawn on it. Below it: the size of the opening and its middle, both "from machine home" and "from the work home"; the move of the job in words with the machine's signs, for example "Move the job 0.31 mm right (X +0.31) and 1.00 mm down (Y -1.00) onto the mold middle"; whether path and plume fit in the opening and with how much to spare (a WARNING when they do not, "can't tell" when no plume width is set); and the starting angle. Buttons: **Confirm mold and spray pass 1 at N degrees**, **Look again**, **Stop job**. No ink can be spent before you press Confirm.
   5. If the mold is seen more than 2 mm away from the view in which the reading was checked on the recordings, the card says so and the button reads **Confirm: one more look, then pass 1 at N degrees**. After that press one more look without ink is taken from a place where the mold appears as in the recorded views. If it agrees with the first look within 0.5 mm, pass 1 starts by itself under that same press; if not, you get a new card and nothing is sprayed.
   6. Mold not found, further than 15 mm from where the job expects it, or a move that would take the job off the bed: nothing is sprayed. Jog until the opening is in the camera picture, press Set Work Home, then **Look again**. The job does not have to be started again.
   7. After Confirm the whole job is moved so that the middle of the sprayed shape lies on the mold middle. This works for every shape and path type. The per-pass corrections described below count from there. There is one look per job, not one per pass. Your saved work home is never changed, and when the job ends, is stopped or fails, the job file is the unmoved one again.

   **Work home and machine home.** They are two different places and every text of the AI controller says which one it means. Machine home is where G28 takes the head (the limit switches, X 0, Y 0); the camera does not see the mold from there. The work home is the point you save with Set Work Home: the path starts there, in a job run as usual the head waits there between passes, and the look is taken from there. With the AI controller on, each pass is its own job: it starts and ends at machine home, and on its way to the moved path the head first passes through the work home. Positions on the card are given "from machine home", and the mold middle "from the work home" as well. Unclog runs at machine home as before.

   **The starting trigger angle is yours.** Airbrushes differ, so the job starts from the angle in the program's Trigger box and the AI never proposes or presets a starting angle. With the box empty, at 0 or not a whole number from 1 to 270, Start Print is refused with a message and nothing is sent. The angle is shown on the mold card with a reminder to check it for this airbrush; you can still change the box while that card waits, and the Confirm button follows. During the job the AI stays within 6 degrees above and 6 degrees below your starting angle (`angle_above_start_deg`, `angle_below_start_deg`); absolute limits can be set as well (`angle_min_deg`, `angle_max_deg`, off by default). A change is still 2 degrees at a time and needs your approval. When the job ends, however it ends, your own starting angle is put back in the Trigger box and the card says which angle was last in use. Start Print is also refused while "Auto Air" is switched off, because then the recorder keeps no pictures.

   **The rules it follows.**

   - Path: it moves the path centre for the next pass only. It corrects 70 % of what it measured, does nothing below 0.3 mm, moves at most 0.5 mm per pass and at most 1 mm in total, measured from the mold middle you confirmed at the look, and refuses a move that would take the path off the bed. Your saved work home is never changed, and the original centre is back when the job ends, is stopped or fails.
   - Wet spot seen: not clogged, nothing changes.
   - No wet spot where earlier passes of the same job showed one: it proposes to raise the trigger angle by 2 degrees (never more than 6 degrees above the angle you started with), and after 6 degrees without a spot it proposes Unclog, which is the same Unclog as the button. Unclog itself does not move the pump: the file the program writes for it has no pump move (a test checks this), and the card says so.
   - What this order can cost in ink: the job waits after the first pass without a wet spot, and that pass has already sprayed. If you then approve every raise, three more passes are run (at +2, +4 and +6 degrees) before Unclog is proposed, so at worst four passes in a row spray without a wet spot. The INK row counts them before each one, and **Stop job** is there every time.
   - Wet area wider than 5 mm: it proposes to lower the angle by 2 degrees (never more than 6 degrees below the angle you started with). This limit has not been tried on a real flooded sample.
   - Ink of the plate's own colour (black on black), a picture that is too dark or too bright, glare, or no recording: it says "can't tell", proposes no change, and warns that the pump keeps pushing. It does not guess.
   - The centre reading does not use colour. It moves the path only when its two ways of finding the opening (a small trained tracker and a plain circle finder) agree within 0.5 mm.

   **The limits of the look, and where they come from.** All are settings (`ai_config.json`).

   - `max_look_shift_mm` = 15. A mold further than this from where the job expects it is not followed: you are asked to set the work home instead. The camera sees further than that, but the reading was only checked close to the nozzle, a mold that is off by more than its own width is more likely a wrong work home than a moved mold, and the generated test pictures cover up to 14.5 mm.
   - `look_proven_mm` = 2. On the recordings the still-picture reading was compared with the reading of the passes in views up to 1.9 mm from the usual one. Further off than 2 mm the second look is taken.
   - `look_agree_mm` = 0.5. The two finders, and the two looks, must agree within this. On the recordings the still-picture reading and the pass reading were never further apart than 0.40 mm (0.24 mm with eight or more pictures).
   - `opening_mm` = 12.3 with `opening_tol` = 0.08. On the recordings the opening reads 12.1 to 12.3 mm (median 12.25). Set this when a mold with another opening is used: a circle of another size is never taken for the mold.
   - `tip_closed_px` = -0.4, 2.1. With the trigger closed the needle stands forward and the nozzle tip looks about 2 pixels lower in the picture than while spraying. A look has only such pictures, so this is allowed for (without it the mold would be read about 0.5 mm too far up, Y +). It was measured on the 19 pauses of the recorded jobs; `calibrate` measures it anew when its recording has pauses between passes.
   - `aim_offset_mm` = 0, 0. The spray is aimed at the middle of the opening's rim. If the samples show that the best aim point is a little beside it, enter the difference here; the look and the readings of the passes use it alike.
   - `look_wait_s` = 6: about 12 pictures; at least 4 still ones are needed (`look_min_pictures`).
   - The bed guard is the program's own, and a look is never sent to a place off the bed.

   **Files.**

       ai_controller.py      # all of it; sprayer_controller.py only calls it in two places
       ai_tracker.onnx       # the tracker (finds the mask opening in a picture)
       requirements-ai.txt   # OpenCV; not installed by launch_gui.sh
       ai_calibration.npz    # made on the machine (below); not in the repository
       ai_config.json        # optional: your own values for the settings at the top of ai_controller.py
       tests/                # tests without hardware

   **Turning it on (once per machine).**

   1. In the program's venv: `pip install --no-deps -r requirements-ai.txt`. `--no-deps` leaves the installed numpy alone, which the path code (shapely) depends on. Then start the program once and check that it works as before.
   2. `python3 ai_controller.py selfcheck` prints what is ready and what is missing.
   3. The nozzle-tip reference `ai_calibration.npz` is a small piece of a camera picture, so it is not in this repository. Copy the one you were given next to `ai_controller.py`. After the brush or the camera has been taken off and put back, or when a plate looks very different, run `python3 ai_controller.py calibrate <recording folder>` on a recording of a normal pass made since then: it renews the reference and moves the landing place with the nozzle tip. Without an older reference to compare with, the landing place stays at the built-in value, which belongs to the brush mounting of the first recordings.
   4. On the AI tab, set the folder the recorder writes to (default `~/Desktop/SprayVideos`).
   5. `python3 ai_controller.py measure <recording folder>` reads one recording and prints what it sees. Try it on a few recordings before the first job.
   6. `python3 ai_controller.py look <recording folder> [picture.png]` reads a recording the way a look is read and prints where it finds the mold; with a file name it also saves the picture the card would show. It works on the recording of a look and on any older recording of a job with pauses between its passes.

   **Putting version 2 on the Pi beside the old version.** The program only works from the folder `/home/ucei/Documents/UCEI`: that path is written into `sprayer_controller.py` (the job file it uploads) and into `launch_gui.sh`. A copy started from any other folder would upload the job file of the old folder. So version 2 gets its own folder, and the two folders swap names:

   1. Close the sprayer program. Then, in a terminal:

          cd /home/ucei/Documents
          git clone --branch ai-controller-v2 <address of this repository> UCEI-v2

      (the address is the one under the Code button of this repository's page).
   2. Copy the machine's own files, which are not in the repository, from the working folder into the new one:

          cd /home/ucei/Documents/UCEI
          for f in venv config.json work_home_state.json pump_state.json clog_state.json profiles.json ai_calibration.npz ai_config.json; do [ -e "$f" ] && cp -a "$f" ../UCEI-v2/; done

   3. Swap the names and start the program as usual:

          cd /home/ucei/Documents
          mv UCEI UCEI-v1
          mv UCEI-v2 UCEI

   4. To go back: close the program, then

          cd /home/ucei/Documents
          mv UCEI UCEI-v2
          mv UCEI-v1 UCEI

   The old folder is not touched by any of this, only renamed. A work home, profile or pump setting that you change while version 2 runs is saved in the version 2 folder; copy that file across if you want it in the other version too. Once before the first start, in the version 2 folder with the program's venv active (`cd /home/ucei/Documents/UCEI`, `source venv/bin/activate`), run `python3 ai_controller.py selfcheck` and `python3 tests/run_tests.py quick`. The tests need no hardware and send nothing anywhere. They make and read several thousand test pictures, which takes some minutes on a PC and much longer on the Pi: let it run to its last line, which must be OK.

   **First runs of version 2 (no ink is spent to test it).**

   1. No machine: `python3 ai_controller.py look <recording folder>` on recordings you already have of jobs with several passes. It should find the mold, and the middle it prints should be where the opening was that evening; when it does not find it, it says why.
   2. Switch off, on the next sample you spray anyway: nothing may have changed.
   3. A look and nothing else. Mold in place, head jogged to it, Set Work Home, your angle in the Trigger box, switch on, Start Print. The head goes to machine home, to the work home, stands 6 s with the air on and goes back. Watch the nozzle during those 6 s, with a piece of paper under it if you like: **no ink may come out**, since the trigger is closed. Only the machine can show this. Then compare the card with what you see: is the blue circle on the opening, and is the yellow path inside it? Press **Stop job**. Nothing was sprayed.
   4. Still without spraying: move the mold by a known amount, for example 2 mm to the right, leave the work home alone, and start again. The MOLD line must have moved by the same amount in the same direction (right, left, up and down are those of the map and the jog arrows; X + is right, Y + is up). Press **Stop job** again. Then take the mold out of the camera's view: the card must say "Mold not found". Put it back, jog, Set Work Home, **Look again**.
   5. Dry run: syringe and cup empty (or the pump unplugged). Set the work home about 8 mm above or below where you would normally set it (jog arrows up or down), so that the mold is well off the place the job expects. The card must announce one more look; press Confirm, watch the second look, and then watch pass 1 run dry: the nozzle should travel centred over the opening. Check that each further pass starts only after you press a button and that Stop job, Stop Print, Pause and E-STOP do what you expect during a look, at the mold card and during a pass.
   6. Then on a sample the lab is spraying anyway: confirm the mold, answer **Run unchanged** on every card and compare with the plate, as in steps 4 and 5 below. The Centre line of the card after pass 1 tells you how well the look centred the job: it should be below about 0.3 mm.

   **First runs in the lab (no ink is spent just to try the AI).** These are the steps of the version before; they still hold, with the look coming first in every job.

   1. No machine, no ink: run `python3 ai_controller.py measure <recording folder>` on recordings you already have, and compare what it prints with what you remember of those samples.
   2. Switch off, on the next sample you spray anyway: nothing may have changed.
   3. Dry run, no ink: syringe and cup empty (or the pump unplugged), switch on, 3 passes of a small job. Check that each pass starts only after you press a button, that the recording of each pass is found, and that Stop job, Stop Print, Pause and E-STOP do what you expect at a proposal and during a pass. The wet spot reads "can't tell" (there is no ink); the Centre line needs no ink. Still dry, move the work home by 0.5 mm by hand and run it again: the Centre line should change by about 0.5 mm in the opposite sense. That checks the direction of a shift without ink.
   4. Then switch it on during a sample the lab is spraying anyway. Answer **Run unchanged** every time and compare each card with the plate: is a wet spot there when the card says so, and does the spray sit where the Centre line says. Mind that a job run this way is not the same as a normal one: the machine homes before every pass and waits for your answer between passes. Choose a sample for which that does not matter.
   5. Approve a shift only after the cards have agreed with the plate on several such samples, and then read the next card: the Centre line should have dropped by about what you approved.

   **What version 2 has not been tested on.** No look job has ever run on the machine, so these are open until the first runs above: whether the recorder records a look job as it records a spray job, and takes its "before" or "after" picture at machine home; whether air with the trigger closed really spends no ink on this airbrush; whether the middle of the opening's rim is the best aim point for your samples (`aim_offset_mm` if not); and how the look does on other plates, samples, inks and light. No recording exists of a mold that was moved far: the second look and everything beyond 2 mm were tested on generated pictures only, which says that the look refuses rather than guesses, not how often it finds a far mold. The allowance for the closed trigger (`tip_closed_px`) was measured at 29 degrees with one airbrush; with another airbrush or a very different angle it may differ, and the Centre line after pass 1 will show it.

   **Not tested on the machine.** Everything was tested on a PC against a stand-in for OctoPrint and with recordings of one ink on one plate from one evening. Not tested: the Raspberry Pi itself (the reading takes about 1 s per pass on a PC and is expected to take several seconds on the Pi), the real recorder's timing, other inks, plates and lighting, a real clog, a real flooded sample, and whether an approved shift lands where predicted. The INK row counts passes and nothing else: how much ink a pass spends is not known to the AI controller. Each pass is its own job, so the machine homes before every pass: the homing scatter (about 0.1 to 0.2 mm on the recordings) is added to every pass, and the time between passes is the pass delay or your answer, whichever is longer.

   **Tests.** `python3 tests/run_tests.py` needs no hardware. It runs the original and the new program side by side with the switch off and compares every G-code file and every request, and it runs jobs with the switch on against a stand-in for OctoPrint with generated pictures; the INK row is checked to count the passes and to show no volume. For version 2 the stand-in puts a simulated mold at another place in every test: the tests check that no pass is sent before Confirm, that every look file sent cannot spend ink, and, from the G-code that was sent, that the sprayed shape lies on the simulated mold within 0.3 mm. `python3 tests/run_tests.py quick` leaves out the tests that open the program. The tests that open the program need a display. Tests on real recordings run only when `SPRAYER_TEST_RECORDINGS` and `SPRAYER_TEST_CALIBRATION` point to them.
