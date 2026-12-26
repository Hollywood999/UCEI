# Air-Pressure Valve (on the RAMPS Fan Output)

The air-pressure valve is switched from G-code, so air pressure can be cut and restored as
needed. The sprayer controller can optionally close the air at the end of every path line and
reopen it at the start of the next.

**No firmware reflash is needed.** The valve uses the RAMPS **fan output (D9)**, which Marlin
already controls with `M106` and `M107`.

## Why the fan output

The board is a **RAMPS 1.4 on an Arduino Mega2560** (`MOTHERBOARD BOARD_RAMPS_14_EFB` in
`Marlin-2.1.2.7/Marlin/Configuration.h`). "EFB" means the three power outputs are Extruder
heater (D10), **Fan (D9)** and Bed heater (D8).

- **Already built in:** `M106` and `M107` are always in Marlin, so nothing has to be compiled
  or flashed.
- **Pin D6 would need a reflash:** using a spare logic pin like D6 needs `M42`, which only
  exists when `DIRECT_PIN_CONTROL` is enabled. It's disabled in this firmware.
- **Nothing else drives the fan:** no feature in this firmware's config switches it on its
  own. `E0_AUTO_FAN_PIN` and `CHAMBER_AUTO_FAN_PIN` are `-1`, and there's no controller fan,
  `FAN_KICKSTART_TIME`, `FAN_MIN_PWM` or `FAN_SOFT_PWM`. So `M106 S255` means fully on and
  `M107` means fully off.
- **Nothing else in this project uses the fan:** neither the GUI nor the existing `.gcode`
  files send `M106` or `M107`.
- **OctoPrint cancel already closes it:** OctoPrint's existing *After print job is
  cancelled* script already sends `M106 S0`, so a cancel from the OctoPrint web page cuts the
  air even when the GUI is closed.

**Check first:** if a cooling fan is currently plugged into the D9 terminals, the valve takes
its place. Anything plugged in there turns on and off with the air.

## Wiring

D9 is not a logic signal. It's a **power output**: the RAMPS MOSFET switches the main supply
voltage (whatever powers the RAMPS, usually 12 V) across the two FAN terminals.

**Before wiring, check your RAMPS supply voltage (12 V or 24 V) and your valve's voltage.**

**Option A: the valve runs on the same DC voltage as the RAMPS (most common: 12 V DC).**
No relay needed. Connect the valve's solenoid straight to the FAN terminals (+ to +, − to −).

- Put a **flyback diode** (e.g. 1N4007) across the valve: stripe toward +. A solenoid kicks
  back a voltage spike when it switches off, and this protects the MOSFET.
- Keep the valve current to **about 2 A or less**. D9 shares the RAMPS 5 A input with D10 and
  the stepper drivers.

**Option B: the valve uses a different voltage, or AC.**
Use a relay whose **coil matches the RAMPS voltage** (for example a 12 V relay). Connect the
coil to the FAN terminals with a flyback diode across it, or use a 12 V relay module that
already has one. The relay contacts then switch the valve's own supply. Do not use a 5 V
"IN pin" relay module here; the fan output is 12 V, not a 5 V signal.

**Fail closed:** choose a **normally closed valve**, or wire the relay's NO contact, so the
**air is OFF whenever D9 is off or unpowered**.

### Manual commands (OctoPrint terminal or the GUI's G-code box)

| Command        | Effect               |
|----------------|----------------------|
| `M106 S255`    | Fan output ON: air ON  |
| `M107`         | Fan output OFF: air OFF |

First test: with the valve's **air supply disconnected**, send `M106 S255` and then `M107`,
and listen or look for the valve or relay clicking.

## GUI feature: "Cut Air Pressure Between Lines"

It's a switch in the **Additional** tab and is off by default. When it's off, nothing touches
the fan output and jobs behave exactly as before.

When it's on, the generated G-code does this:

1. **Job start:** the air is off (`M107`).
2. **Each line:**
   - Transit (`G0`) to where the line's moves begin, with the air off.
   - If an **overrun** is set, a lead-in move along the line's direction, still with the air off.
   - `M400` waits until the head has physically stopped at the first sprayed point.
   - The air turns on (`M106 S255`), then a `G4 P150` pause lets pressure build.
   - The servo engages as usual and the line is sprayed (`G1`).
   - `M400` waits for the line to finish, the air turns off (`M107`), then a `G4 P200` pause
     lets the valve actually close before anything moves. (Marlin applies a fan change on its
     ~10 Hz housekeeping tick, so moving off immediately after `M107` could carry a short burst
     of spray into the transit.)
   - If an overrun is set, the lead-out move, air off.
3. **Between passes (DWELL):** the servo goes to 0 and the air turns off before parking.
4. **Job end:** the air turns off along with the servo.

With air cut **off**, the servo alone controls spraying, so an overrun is sprayed just like the
line itself (that is how overrun always worked). Keep overrun at 0 if you need no spray outside
the substrate without air cut.

Settings near the top of `sprayer_controller.py`:

| Constant            | Default | Meaning                                                      |
|---------------------|---------|--------------------------------------------------------------|
| `AIR_VALVE_FAN`     | `0`     | Marlin fan index (fan 0 = D9)                                |
| `AIR_SETTLE_MS`     | `150`   | ms to wait after the air turns on before spraying            |
| `AIR_OFF_SETTLE_MS` | `200`   | ms to wait after the air turns off before the next move      |

### Spray only on the path: start, pause, resume, stop, e-stop

The rule throughout: the servo and the air come on only at the start of a sprayed segment,
and go off the moment it ends. Travel is always dry.

- **Job start.** The first lines of every file now force the servo to 0 and the air off
  *before* homing and the travel to work home. Previously the file assumed they were already
  off — so a job started after a pause, stop or e-stop that had left the trigger pulled sprayed
  the whole way from machine home to the first line.
- **Pause.** One request, immediately after OctoPrint pauses: `M410` (quickstop — Marlin's
  emergency parser acts on it the instant it arrives and empties the motion queue), then servo
  to 0 and air off. Because the queue is empty, those take effect at once rather than behind
  buffered moves.
- **Resume.** Nothing is switched on blindly any more. The GUI reads the file position
  OctoPrint paused at and looks it up in the segment index of the running file:
  - If the next unsent move is a sprayed segment of a line the file has already started, the
    head is first moved **dry** to that segment's start (quickstop left it somewhere behind),
    and the servo and air are switched on there — the file won't do it again.
  - If the file's own servo/air on-commands are still ahead (paused in the header, between
    lines, during a cooldown, before a lead-in), nothing is switched on: the file does it at
    the right moment and the travel in between is dry.
  - In continuous-servo mode mid-run, the file never re-engages the servo, so the resume does.
  - If the resume preparation can't be sent, the job is **not** resumed; press Resume again.
  - What's lost: the part of the line between where the head physically stopped and the
    resume point is not re-sprayed. With air cut on that's at most part of one line (every
    line ends with a full stop, so little is queued). With air cut **off** and continuous
    servo, Marlin can have many lines queued; quickstop discards them all, and they're skipped.
- **Stop, completion, cancel from OctoPrint, job error:** servo to 0 and air off, as before.
- **E-stop.** `M112` halts the board instantly, but leaves the fan output (the air) and the
  servo exactly as they were — only a board reboot turns the air off. So once the stop is
  confirmed delivered, the GUI now runs **Reset & Reconnect automatically** (1.5 s later):
  reconnecting resets the Mega (air off), and the servo is zeroed as soon as the board is
  back. The "Reset & Reconnect" button is still there if the automatic one fails. For a true
  hardware cut, wire a physical switch or the machine's hardware e-stop into the valve's
  power — software can't do better than a reboot here.
- **Which setting is used:** all of these follow the air-cut setting the **run started with**,
  so flipping the switch off mid-run can't leave the air on.

### Notes

- **With "Hold Servo at Spray Angle Continuously":** the setting works the same with it on or
  off. With both on, the servo stays engaged between lines but the air is still cut. If the
  servo pulls an airbrush-style trigger, liquid may drip during transits with no air to
  atomize it. Watch for that on the first test, and turn continuous servo off if it happens.
- **Why `M400` comes first:** Marlin answers `ok` when a move is *queued*, not when it's
  *finished*. Without `M400`, the air could switch while the head is still moving.
- **OctoPrint's fan controls:** the fan slider and buttons on OctoPrint's Control tab now
  switch the air.
- **Known pause/resume issue:** resume continues from the next queued line. Because pause uses
  `M410` (quickstop), the head can travel diagonally to that line's end with the spray on.
  This is separate from the valve.
- **Not yet tested on the machine.** Do the first test with the air supply disconnected.

## Paths, the plume, and the substrate edge

The sprayer lays down a plume about 3–4 mm wide. Spraying with the nozzle right on the
substrate edge therefore puts half a plume outside it. The path generator now accounts for
this, and the circle paths were reworked.

### Plume width setting (Additional tab, default 3.5 mm)

- **Paths stay half the plume width inside the edge.** Every path type fills the substrate
  *inset* by `PLUME_WIDTH_MM / 2` (1.75 mm by default), so the plume reaches the edge without
  crossing it. The preview outline still shows the real substrate.
- **The preview draws the sprayed lines plume-wide**, with round ends, so you can see the
  coated area against the outline. Air-off moves (lead-in/out, the park between passes) are
  thin dashed lines.
- If the substrate is smaller than the plume, it falls back to the full outline and says so in
  the log.
- Plume width is saved in profiles and in each run's log.

### What was wrong with the paths, and what changed

| Problem (before)                                                                                   | Now                                                                                   |
|----------------------------------------------------------------------------------------------------|----------------------------------------------------------------------------------------|
| ZigZag and crosshatch lines stopped one spacing (2.5 mm) short of the right/top edge (`maxx - spacing`) | Lines run edge to edge of the spray region                                          |
| Rows started exactly at the bottom edge and stepped by the spacing, so the far edge was missed by up to 2.5 mm | Rows tile the region exactly, first and last rows on the edge, pitch ≤ spacing |
| On a circle, the top and bottom rows sat on a tangent point and were dropped, leaving the caps uncoated | The end rows are pulled 0.25 mm inward so they get a real line                |
| Circle was centred at (width/2, **length/2**): entering a different Length shifted it in Y       | Width is the diameter; the circle sits in the corner like the rectangle. Length is ignored (logged) |
| Crosshatch sprayed a hard-coded **10 mm past each end** of every line, regardless of the Overrun setting | Crosshatch uses the Overrun setting like everything else                       |
| Offset ZigZag with more than one pass was broken (the offset loop compared millimetres to a pass count, and its cooldowns were discarded) | Each pass is shifted by 1/passes of a row pitch, with a cooldown between passes |
| Raster line ends land on a curved or angled edge 2.5–3.3 mm apart, leaving small uncoated scallops along the edge | An **outline pass** along the inset edge runs before each fill on circles and for the Angled pattern |

### Coverage check (offline simulation, 2.5 mm spacing, 3.5 mm plume)

| Shape          | Spiral | ZigZag | Cross-Hatch | Angled | Isotropic | Offset ×2 | Overspray |
|----------------|--------|--------|-------------|--------|-----------|-----------|-----------|
| Rect 50×30 mm  | 99.8%  | 99.3%  | 99.8%       | 99.8%  | 99.8%     | 99.7%     | 0         |
| Square 20×20   | 97.1%  | 98.1%  | 99.3%       | 99.3%  | 99.3%     | 99.0%     | 0         |
| Circle Ø50     | 99.6%  | 99.99% | 99.99%      | 99.99% | 99.99%    | 99.99%    | 0         |
| Circle Ø12     | 99.99% | 99.99% | 99.99%      | 99.99% | 99.99%    | 99.99%    | 0         |
| Circle Ø100    | 99.9%  | 100%   | 100%        | 100%   | 100%      | 100%      | 0         |

"Coverage" is the share of the substrate within half a plume of a sprayed line. What's left on
rectangles is the **corners**: a round plume can't reach into a square corner without spraying
outside it, so each corner loses roughly a 1.75 mm radius. On small squares, Spiral also leaves
a small patch in the centre. No sprayed line crosses the inset boundary in any case, and the
plume band never lands outside the substrate.

### Overrun

Overrun is now the distance the head runs past each end of a line, approaching and leaving
along the line's own direction. With air cut on these moves are made with the air off, so
they never spray. The default is 0.

### Speed

The default and recommended speed is **800 mm/min**. The main (Dimensions) page shows the
speed the next job will use next to the recommended value; it's set in Additional.

## Other changes made at the same time

- **Run history:** each run's CSV file now records `pass_delay_s` and `air_cut`. Older run
  files still load; those columns are just blank.
- **Profiles (new "Profiles" tab):**
  - Save the current settings under a name, then load or delete saved profiles later.
  - Any logged run can also be saved as a profile with **"Save these settings as a profile"**
    in its run-detail window (double-click the run in the Log tab).
  - Profiles are stored in `profiles.json` next to the script.
  - A profile holds the shape, path, dimensions and units, sprayer width, overrun, passes,
    feedrate, pass delay, servo angle, continuous-servo setting and air-cut setting.
  - It saves the values already **applied** with the Set buttons. Text typed without pressing
    Set isn't included, which matches what a run actually uses.
  - Loading checks every number first with the same rules as the Set buttons. A bad profile
    is rejected as a whole, with a warning, rather than half-loaded.
  - Profiles made from a run use mm for the dimensions, because the run log stores them in mm.
- **G-code regeneration:** changing the pass delay (directly, or by loading a profile) now
  causes the G-code to be regenerated before Start Print. Before, a stale file could be
  uploaded.
- **GUI stability fixes (the "it bugs out" problems):**
  - *Status polls piled up:* each poll queued 3 OctoPrint requests every 500 ms, whether or not
    the last poll had finished. When OctoPrint was slow, polls stacked up in the single request
    queue. Stop, Pause and jog commands then waited behind them, and the displayed state lagged
    further and further behind. A new poll is now only sent once the previous one has fully
    come back.
  - *One slow poll ended the run:* a single timed-out or empty poll mid-print made the GUI
    think the printer had disconnected. It then closed and logged the run as an error, and sent
    servo-off and air-off, while the machine was still printing. "Disconnected" now has to
    persist for 3 seconds during a job before it counts (`DISCONNECT_GRACE_S`). A real
    disconnect still gets through; an idle machine still shows it immediately.
  - *Old progress on reruns:* running the same settings twice didn't regenerate the G-code,
    so the canvas kept the last run's green "completed" lines, and tracking resumed from where
    the last run ended. The canvas progress now resets at every print start.
  - *Head marker or X/Y readout froze:* if their timer loops hit any error, they stopped for
    the rest of the session. They now log the error and keep running.
  - *Controls during a job:* the Shape and Path dropdowns (and loading a profile) during a job
    used to redraw the preview. The running job's live progress was then drawn onto the wrong
    path. Now the change is remembered and applied at the next Start Print.
  - *Buttons locked during a job:* while a job is printing, paused or stopping, these are
    disabled: jog, Home, "Current Work Home", "Move servo" and "Generate!". Jogging mid-print
    used to inject real moves into the running job.
- **Logger fixes:**
  - urllib3's per-request DEBUG lines are no longer shown. Polling OctoPrint every 500 ms
    flooded the 8-line log box and buried real messages.
  - Messages logged at startup, before the log box existed, used to be dropped. They are now
    queued and shown.
  - If the log-box update ever raised an error, the box stopped updating for the rest of the
    session. The update loop now always reschedules itself.
  - Errors inside button and timer callbacks used to go only to the terminal. They now appear
    in the log.
  - The box keeps the newest 2000 lines so it doesn't slow down over long sessions. It only
    auto-scrolls when you're already at the bottom, and lines have timestamps.
  - The full log is also written to `sprayer_app.log` next to the script (rotating, about
    2 MB × 4 files). That file is gitignored.

## Recorded airbrush settings: air pressure and needle size

The Trigger section of the Dimensions page has two record-only fields, **Air
(psi)** and **Needle (mm)**. The GUI cannot control either, but they are part of
what made a run come out the way it did, so they are:

- validated when Start is pressed (a number >= 0, or blank; a typo refuses the
  start with a warning instead of being logged as blank);
- snapshotted with every other setting at the moment the job starts and written
  to the run's CSV (`air_pressure_psi`, `needle_size_mm`), shown as columns in
  the Log tab next to the pump flow, and editable in the run-detail dialog;
- saved in profiles and restored by Load (a profile saved before this change
  leaves them untouched).

Two runs started in the same second no longer overwrite each other's log file
(the second gets a `_2` suffix that still sorts in start order).

## Unclog cycle and the 30-minute clog reminder

**Unclog** (button under the print controls, with Angle / Sweep / Time next to
it) runs a maintenance cycle as a normal OctoPrint job, so the jog lock,
Pause, Stop and E-STOP all apply to it, but it is never logged as a spray run:

1. trigger to 0 and air off, settle, then `G28 X Y` (the cycle happens at
   machine home, where the airbrush is reachable);
2. air on (`M106 P0 S255`), settle; the pump is a motion axis and the file
   has no Z, so it holds still;
3. trigger to the unclog angle (blank = the spray angle from the Trigger box)
   and a slow triangle sweep of +/- the chosen degrees, one degree per 100 ms
   (`UNCLOG_SWEEP_DEG_PER_S`), for the chosen time (default 30 s). Sweep 0
   holds the angle, re-asserted once a second so Pause stays prompt;
4. trigger to 0, settle, air off.

Add the solvent to the airbrush while step 3 runs. The air is always closed
again at the end of the cycle, even with Cut Air off (the cycle opened it, so
it closes it). Pause during the cycle stops the trigger and the air; Resume
reopens the air and lets the file's own trigger commands carry on.

**Reminder.** The GUI counts actual spraying time: seconds in the PRINTING
state of a spray job (not paused, and not the unclog cycle itself), kept in
`clog_state.json` so it survives a restart. Every 30 minutes
(`UNCLOG_REMINDER_S`) of such time since the last completed unclog it raises
a warning in the log, rings the bell, and shows a yellow banner above the
controls ("run Unclog when this job finishes" or "now"), which stays until
Dismiss or until an unclog cycle completes. It is a banner rather than a
dialog on purpose: a modal dialog would sit in front of E-STOP while the job
keeps running. A completed unclog resets the clock; a stopped or paused-and-
cancelled one does not.
