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

3. AI controller (optional)

   Off unless you switch it on. While it is off the program writes the same G-code and sends OctoPrint the same requests as before (this is tested, see "Tests" below). If `ai_controller.py`, OpenCV or the tracker file is missing, the program starts and works as always and the AI tab says what is missing.

   **What it does.** A camera on the brush looks at the mask opening while the machine sprays, and a recorder (not part of this repository) saves pictures of every job. With the switch on, a job with several passes is sent as one job per pass. After each pass the AI reads that pass's pictures and shows a card on the **AI** tab:

   - **SAW**: whether a wet spot was seen, how far and in which direction the spray lands from the middle of the opening, and whether the view was clear.
   - **WANTS**: what it proposes for the next pass, with the numbers, for example "Shift the next pass 0.46 mm left (X -0.46) and 0.21 mm up (Y +0.21)". Left, right, up and down are those of the map and the jog arrows; the machine sign is given beside each word.
   - **WHY**, and a **WARNING** when ink could not be confirmed.
   - **INK**: how much the pump has pushed so far in this job and how much the next pass would push, in µL, for example "36.0 µL pushed by the pump so far in this job (pushed, not measured on the plate). Pass 3 would push 18.0 µL more." "So far" is read from the pump moves in the pass files that were sent; "would push" comes from the program's own pump calculation, in either pump mode. It is the plunger travel times the syringe area you set on the Pump tab: ink pushed, not ink seen on the plate. After a pass without a wet spot the row says so.
   - Three buttons: **Approve**, **Run pass N unchanged**, **Stop job**. After a pass with no ink seen, or one that could not be judged, all three are the same grey: none of the buttons that spend ink is offered as the one to press.

   Nothing is sent to the machine until you press a button. There is no automatic mode. Stop Print, Pause and E-STOP work as always and do not depend on the AI controller. Every proposal and your answer are listed on the tab and written to `ai_controller.log` in the day's folder of the spray log.

   **The rules it follows.**

   - Path: it moves the path centre for the next pass only. It corrects 70 % of what it measured, does nothing below 0.3 mm, moves at most 0.5 mm per pass and at most 1 mm in total, measured from where the job started, and refuses a move that would take the path off the bed. Your saved work home is never changed, and the original centre is back when the job ends, is stopped or fails.
   - Wet spot seen: not clogged, nothing changes.
   - No wet spot where earlier passes of the same job showed one: it proposes to raise the trigger angle by 2 degrees (never above 39), and after 6 degrees without a spot it proposes Unclog, which is the same Unclog as the button. Unclog itself does not move the pump (its file has no pump move; the card checks this and says so).
   - What this order can cost in ink: the job waits after the first pass without a wet spot, and that pass has already pushed its ink. If you then approve every raise, three more passes are run (at +2, +4 and +6 degrees) before Unclog is proposed, so at worst four passes push ink without a wet spot: 4 x 18 µL = 72 µL for a pass that pushes 18 µL. The INK row shows the amount before each of them, and **Stop job** is there every time.
   - Wet area wider than 5 mm: it proposes to lower the angle by 2 degrees (never below 20). This limit has not been tried on a real flooded sample.
   - Ink of the plate's own colour (black on black), a picture that is too dark or too bright, glare, or no recording: it says "can't tell", proposes no change, and warns that the pump keeps pushing. It does not guess.
   - The centre reading does not use colour. It moves the path only when its two ways of finding the opening (a small trained tracker and a plain circle finder) agree within 0.5 mm.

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

   **First runs in the lab (no ink is spent just to try the AI).**

   1. No machine, no ink: run `python3 ai_controller.py measure <recording folder>` on recordings you already have, and compare what it prints with what you remember of those samples.
   2. Switch off, on the next sample you spray anyway: nothing may have changed.
   3. Dry run, no ink: syringe and cup empty (or the pump unplugged), switch on, 3 passes of a small job. Check that each pass starts only after you press a button, that the recording of each pass is found, and that Stop job, Stop Print, Pause and E-STOP do what you expect at a proposal and during a pass. The wet spot reads "can't tell" (there is no ink); the Centre line needs no ink. Still dry, move the work home by 0.5 mm by hand and run it again: the Centre line should change by about 0.5 mm in the opposite sense. That checks the direction of a shift without ink.
   4. Then switch it on during a sample the lab is spraying anyway. Answer **Run unchanged** every time and compare each card with the plate: is a wet spot there when the card says so, and does the spray sit where the Centre line says. Mind that a job run this way is not the same as a normal one: the machine homes before every pass and waits for your answer between passes. Choose a sample for which that does not matter.
   5. Approve a shift only after the cards have agreed with the plate on several such samples, and then read the next card: the Centre line should have dropped by about what you approved.

   **Not tested on the machine.** Everything was tested on a PC against a stand-in for OctoPrint and with recordings of one ink on one plate from one evening. Not tested: the Raspberry Pi itself (the reading takes about 1 s per pass on a PC and is expected to take several seconds on the Pi), the real recorder's timing, other inks, plates and lighting, a real clog, a real flooded sample, and whether an approved shift lands where predicted. The INK row is arithmetic on the pump settings, not a measurement: it was checked against the G-code files, not against a syringe. Each pass is its own job, so the machine homes before every pass: the homing scatter (about 0.1 to 0.2 mm on the recordings) is added to every pass, and the time between passes is the pass delay or your answer, whichever is longer.

   **Tests.** `python3 tests/run_tests.py` needs no hardware. It runs the original and the new program side by side with the switch off and compares every G-code file and every request, and it runs jobs with the switch on against a stand-in for OctoPrint with generated pictures; the INK row is compared with the pump moves in the files that were sent. The tests that open the program need a display. Tests on real recordings run only when `SPRAYER_TEST_RECORDINGS` and `SPRAYER_TEST_CALIBRATION` point to them.
