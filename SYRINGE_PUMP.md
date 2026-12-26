# Syringe Pump on the Z Stepper Driver

The syringe pump's NEMA 17 takes the place of the Z-axis motor on the RAMPS
1.4 board. The GUI then drives it as the "Z axis" of every sprayed move, so the
plunger advances in exact proportion to the distance being sprayed, starts the
instant a line starts and stops the instant it ends. No firmware change is
needed (the Mega is not reflashed): everything is done with standard G-code
that this Marlin build already accepts.

## Wiring

1. Unplug the Z-axis motor from the RAMPS **Z** stepper socket (either of the
   two paralleled Z connectors) and plug the pump motor in there. Only one motor
   on that driver.
2. Check the driver's current (Vref) suits the pump motor. Both are NEMA 17,
   but check the rated current on the pump motor's label; a lower-current motor
   needs the trimpot turned down.
3. Leave the Z microstep jumpers as they are (all three fitted = 1/16 on an
   A4988, which is what the firmware's `MICROSTEP_MODES` expects). Enter the
   same value in the Pump tab.
4. The Z endstop is not used. Nothing in the GUI homes Z, and the firmware
   never checks endstops outside homing.

Direction: if **Push** on the Pump tab pulls the plunger back, flip the
**Reverse Pump Direction** switch (or turn the 4-pin motor plug around).

## Why this works without a reflash

Checked in this repo's `Marlin-2.1.2.7` configuration:

- `NO_MOTION_BEFORE_HOMING` is off, so an unhomed Z can be moved by G1.
- Software endstops only clamp axes that have been homed (`apply_motion_limits`
  in `motion.cpp`); Z is never homed, and the job header sends `M211 S0` anyway.
- `Z_HOMING_HEIGHT` is not defined (0), so `G28 X Y` does not lift "Z" first.
  (If a future build enabled it, `G28 X Y R0` would be the fix.)
- `M92`, `M203` and `M201` change the Z steps/mm and limits at runtime. There
  is no EEPROM in this build, so they are resent in every job header and
  before every manual Push/Withdraw; a board reset (Reset & Reconnect after an
  e-stop) just puts the defaults back until the next job.
- `EXTRUDERS 1` with `PREVENT_COLD_EXTRUSION` means the `E` word already in
  every G1 is ignored by the firmware (cold); it is only there for OctoPrint's
  progress tracking. The E0 driver would be the other option for the pump, but
  the Z driver works just as well and is what the machine already has wired.

## How the G-code drives it

Pump settings (Pump tab): flow rate (mL/h), the syringe (picked from a built-in
table of standard syringes, which supplies its inner diameter in mm), leadscrew
lead (mm per motor revolution), microsteps, and a Reverse switch.

From those:

```
steps/mm of plunger   = 200 x microsteps / lead
plunger area (mm^2)   = pi x (ID/2)^2
plunger mm per mL     = 1000 / area
plunger mm/min        = flow(mL/h) x mm_per_mL / 60
plunger mm per mm of line = plunger mm/min / FEEDRATE
```

Job header (only when the pump switch is on):

```
G28 X Y
M92 Z400.000      ; steps/mm for the pump (200 x 16 / 8 mm lead)
M203 Z5.00        ; Z max feedrate, mm/s: never below the firmware default,
M201 Z100         ; Z max accel: raised only if a very high flow needs it
G92 Z0            ; pump position zeroed
G0 X.. Y..        ; travel to work home (dry, no Z)
```

The old `G0 Z1 / G0 Z-1` wiggle after homing, and the `G1 Z-0` at the end of
the file, are skipped in pump mode: the first would push 1 mm of plunger and
pull it back (sucking air into the nozzle) before every job, and the second
would pull the whole plunger back to zero after it.

Sprayed segments carry an absolute Z target that grows by (segment length x
plunger mm per mm):

```
G1 X12.00 Y2.00 Z0.0063 E1 F800     ; sprayed: pump runs
G1 X12.00 Y6.00 Z0.0088 E2 F800     ; sprayed
G0 X2.00 Y10.00                     ; transit: no Z, pump holds
```

Because the pump is part of the same planner move as X and Y, it is
synchronised to the head by the firmware itself; there is nothing to settle.
Lead-in/out (overrun), transits and the park between passes carry no Z, so the
pump holds still exactly where the air is off and the servo is at 0.

Marlin applies the F word to the full XYZ length of a move, so F is scaled up
by `sqrt(1 + ratio^2)` to keep the XY speed at FEEDRATE; at realistic flows the
ratio is around 0.001 and the correction is nil. The Z limits are raised above
the firmware defaults when a job or push needs it, so the pump axis never
becomes the limiting axis that slows the head.

At every generation the log shows the plunger speed, steps/s, the total length
sprayed, and the total volume the file dispenses (also stored in the run log as
`pump_volume_ml`), so you can check the syringe holds it.

## Pause, resume, stop, e-stop

- **Pause** / **Stop** / **E-stop**: the pump is a motion axis, so `M410`,
  cancel and `M112` stop it with the head; nothing extra to do.
- **Resume**: the quickstop leaves the pump somewhere behind the file's Z. Z
  targets are absolute, so without correction the first sprayed move after a
  resume would also pump the whole shortfall (the dose meant for the moves the
  quickstop discarded, which are not re-sprayed) in one burst. Resume now sends
  `G92 Z<z at the start of the next move>` with the rest of its preparation, so
  the pump carries on at the flow rate from wherever it resumes.
- After **Reset & Reconnect** the board's Z steps/mm is back to the firmware
  default (800). The next job header and the next Push/Withdraw resend `M92`,
  so nothing needs doing; just don't jog Z from OctoPrint's own Control tab
  (its Z buttons would move the pump 10 mm at the firmware's Z speed).

## Pump tab

| Control | What it does |
|---|---|
| Syringe Pump on the Z Driver | Master switch. Off = the file has no Z at all (behaves exactly as before). On = sprayed moves drive the pump; the Z jog arrows on the main page are disabled. |
| Flow Rate (mL/h) | Flow while spraying. The Dimensions page shows it next to the speed. |
| Syringe | The syringe in the pump, from the `SYRINGES` table in the script: Hamilton gastight glass (100 uL to 50 mL), BD, Terumo and Norm-Ject plastic (1 to 60 mL). Picking one fills in the inner diameter and takes effect at once; its capacity is used for the fill-time note and the "job needs more than the syringe holds" warning when G-code is generated. |
| Inner Diameter (mm) | The plunger diameter the pump maths uses. Locked (filled from the table) for a listed syringe; choose **Custom** to type it for one that is not listed. Add a new syringe to the table as `("name", volume_mL, diameter_mm)`. |
| Leadscrew Lead (mm/rev) | Plunger travel per motor revolution. TR8x8 = 8, TR8x2 = 2, M5 threaded rod = 0.8. |
| Microsteps | The Z driver's jumper setting (1, 2, 4, 8 or 16). |
| Reverse Pump Direction | Flips the motor direction in software. |
| Push / Withdraw | Moves the stated volume at the stated rate with the pump alone (locked while a job runs). Use Push to prime the line until liquid shows at the nozzle. |
| Apply Pump Settings | Validates and applies every field at once. |

The note under the fields shows the resulting plunger speed, steps/mm and
steps/s, and the dose per metre of line, so a wrong lead or diameter stands out
as an implausible number before anything runs.

All pump settings are saved in profiles and in every run's log row, and
changing any of them regenerates the G-code before the next Start.

## Things to know

- **Pulsed flow at low rates.** With an 8 mm lead and 1/16 stepping one step is
  2.5 um of plunger, about 0.4 uL on a 10 mL syringe. At 5 mL/h that is ~3.4
  steps per second. Tubing compliance smooths this, but a finer lead (2 mm) or
  a smaller syringe gives a smoother, more accurate flow. The note on the Pump
  tab shows the steps/s for whatever you enter.
- **Liquid lag.** The pump starts and stops exactly with the line, but the
  liquid reaches the nozzle later than that by whatever the tubing and syringe
  compliance add. Prime the line with Push before the first job, and if the
  first few millimetres of each line come out thin, that is the lag; a
  per-line pre-push setting could be added if it matters.
- **Holding between lines.** The firmware keeps the Z driver enabled during a
  job (`DISABLE_Z` is off) and only switches it off after 120 s idle, so the
  plunger holds against back-pressure while the head transits. A leadscrew of
  2 mm or finer lead is also self-locking when unpowered; an 8 mm lead may
  creep back under pressure once the driver idles out.
- **Nothing here has been run on the machine.** The G-code was checked offline
  (every servo/air mode with the pump on and off, Z only on sprayed moves, the
  dispensed volume, the feedrate correction, every resume position), but the
  GUI layout and the real pump have not been exercised. First real test: pump
  switch on, Push a small volume, confirm the direction, then a small shape at
  a low flow with the nozzle over a waste sheet.

## Flow modes: mL/h or mL per pass (added 2026-11-04)

The **Flow** row on the Pump tab has a `mL/h | mL/pass` switch; each mode keeps its own value
(type it, then **Apply Pump Settings**).

- **mL/h** -- the pump runs at that flow whenever a line is being sprayed (as before).
- **mL/pass** -- the set volume is dispensed over each pass. When the file is generated the app
  measures that pass's sprayed line length and sets the plunger-mm-per-sprayed-mm ratio so the pass
  delivers exactly that volume: the pump starts with the first sprayed line and finishes with the
  last one, and stays still for travel, lead-in/out, the park between passes and the return home.
  A "pass" is one full run of the pattern (Number of Passes); Isotropic's own mid-pattern cooldown
  is not a pass boundary. The note on the Pump tab and the log show the resulting mL/h. A setting
  that would need the plunger faster than 5 mm/s is refused at generation.
- The run log records the mode, the mL/pass, and the flow (mL/h) the file actually used.

## Manual pump (all in mL)

Pump tab, **Manual Pump**: pick an amount (0.01 / 0.05 / 0.2 / 1 mL) and a speed (0.1 / 0.5 / 2 / 5 mL/min);
the line under the buttons shows how long it takes. **Push ▶** / **◀ Withdraw** run it, **Stop** sends
`M410` (quickstop) and ends it at once. A speed too fast for the selected syringe (plunger over 5 mm/s)
or an amount bigger than the syringe is refused with a message. With the pump switch on, the jog
panel's **Z arrows** are Push (up) / Withdraw (down) with the same amount and speed.

**Direction:** if Push pulls the plunger back, turn on **Reverse Pump Direction**. It is saved in
`pump_state.json` and applies to Push / Withdraw and to jobs alike (so a job never withdraws).
This machine is set to reversed (2026-11-04).

## Changes 2026-11-04 (evening)

- The pump is **always on** the Z driver: the on/off switch is gone, every job drives it, and the
  Z jog arrows are always Push / Withdraw.
- Leadscrew lead, microsteps and Reverse Pump Direction moved to the **Additional** tab
  (set once for the machine). The Pump tab keeps flow, syringe and the manual pump.
- The servo is always held at the spray angle for a whole pass (the "Hold Servo Continuously"
  switch is gone), so the head runs through a pass without stopping; it drops to 0 only for the
  park between passes and at the end. "Cut Air Between Lines" still adds a short stop at each
  line end if you turn it on.
- Generate! opens `PREVIEW_<file>.gcode` in OctoPrint: the same moves without the pump's Z values,
  because OctoPrint's viewer starts a new layer at every Z change and showed one line per layer.
  The preview starts with `@cancel`, so it cannot be printed by mistake; Start Print runs the real file.
- Run logs: each run's CSV is written when it starts (stop_reason `in_progress`), rewritten after
  every finished pass (`passes_completed`) and at the end; a copy of the exact G-code is saved next
  to it; every message of the day goes to `SprayLogs/<date>/events.log`. A run left `in_progress`
  by a crash/power cut is marked `interrupted (app closed or crashed)` at the next start. Bed
  temperature, Z height (record only) and the work home are logged with each run and stored in profiles.
- Jobs started with OctoPrint's own Print button are now logged too (`started_from = OctoPrint`);
  Start Print in the app is still the recommended way (it also re-syncs the pump on resume).
- Additional tab -> **Home Switches: Check** sends `M119` (report only, no motion) and shows whether
  the X / Y home switches read pressed or open. Use it with the head away from home: a switch reading
  "pressed" there makes homing stop early or fail ("Homing Failed" halts on 2026-11-03 12:15 and
  2026-11-04 18:49 were this firmware check, not the E-STOP button).
