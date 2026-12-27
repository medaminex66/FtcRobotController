# Robot code changes since Nov 27, 2026

Made on Dec 27 from the git history, the current code and the robot chats. Dates are Sudbury time.

- Nov 27 to Dec 12 is committed and pushed (commits `90e35d8` and `2108751`).
- Dec 14 to Dec 20 is **not committed**.

## What the code has now that it didn't have on Nov 26

### Shooter
- One fixed speed per piece: NECTAR 3280 RPM, POLLEN 2480 RPM. The distance map is gone.
- Uses the motor's built-in velocity PIDF. Each wheel has its own P, I, D and F, with separate sets for NECTAR and POLLEN.
- Separate RPM trim for NECTAR and POLLEN.
- Two tuners, "Tune NECTAR shooter" and "Tune POLLEN shooter". They save on the robot, and TeleOp and the autos load the saved values.
- FTC Dashboard added, with a live RPM graph and a settings card for each piece.
- "Measure shot drop" in the tuners, so battery sag isn't counted as a shot.

### Indexer
- Its own speed per piece: NECTAR 90%, POLLEN 55%.
- Anti-jam: if the encoder stops moving, it backs up, tries again and buzzes both controllers. The autos wait longer before it kicks in.
- Power is really off when it stops. Before, it kept pushing on the balls.

### NECTAR detection
- Two color sensors, `color` and `upsense`, that spot red or blue pieces up to 5 cm away.
- The code follows each NECTAR up the corkscrew with the indexer encoder and switches to NECTAR speed only when that piece is next.
- The REV servo opens by itself when a NECTAR is seen.

### Servos
- Ramp servo with an up and a down position.
- REV servo with an open and a closed position.
- Both hold their position from START, in TeleOp and the autos.
- "Ramp Test" and "REV Servo Test" save the positions on the robot. The REV test can move 1 degree at a time.

### Main TeleOp
- RB: tap to start the wheels, tap again to stop them.
- Cross (A): hold to run the indexer. With the wheels on, it waits for speed, 2 seconds at most.
- LB: NECTAR speed, and opens the servo.
- Triangle: ramp. Share: REV servo.
- MANUAL mode: no sensors and no waiting.
- Short telemetry: state, RPM and the settings menu. Aim, low battery and jam lines show only when needed.

### Aiming
- Tags 33, 34, 41 and 42 use a -7 degree aim offset. The other tags use the normal one.

### Autos
| Auto | What it does |
|---|---|
| new_optimized_2tippath v2 RED/BLUE | Shoot, left wall, garden, check if the hive tipped, shoot, top pickup, shoot, park |
| new_optimized_2tippath RED/BLUE | Same idea, but drives straight into the garden and has no hive check |
| Flower Auto RED/BLUE | Shoot, flower, shoot, garden, shoot, park |
| Full Auto RED/BLUE | Shoot, 3 sweeps, align, shoot, park |
| Preload Shot + Park | Wait for the tag, shoot, park |
| Park Forward | Drive forward at 90% until stopped |

All of these except Park Forward also:
- Move to the next step when the robot is stuck against a wall.
- Keep shooting until 4 RPM drops are counted, or until the time limit.
- Keep the wheels on between shots.

The new_optimized and Flower autos also park early if time is running out (27 s and 26 s).

### Path editor
- `tools/path-editor`: drag the path points in a browser, play the path and save it. Works for Flower Auto and new_optimized v2.

### Code structure
- Every robot setting is in `RobotConfig.java`.
- `AutoBase` holds the code the autos share, `TwoSpotServo` the code both servos share, and `NectarSubsystem` the NECTAR tracking.

## Day by day

**Nov 27**
- Fixed "remaining distance" going up in the autos: forward odometry pod direction, motor mapping, new pod offsets.
- Built Full Auto from simplepath: sweeps, second shot, tag align, parking, wall detection, RED and BLUE versions.
- Added Intake Sweep, Preload Shot and Park Forward. Renamed all the autos and disabled the old ones.
- POLLEN got its own PIDF and 55% indexer speed.
- Added the jam detection, then the anti-jam. Removed the other controller buzzes.
- TeleOp simplified for comp: POLLEN fixed at 2680, NECTAR on the distance map only.

**Nov 28**
- RPM trim came back.
- NECTAR map +150 RPM.
- Preload Shot now parks after, and its start heading was fixed to 270.
- Full Auto RED uses the BLUE path and aims at the red tag.

**Dec 1 to 3**
- Color sensor test, then red detection fixed.
- Color sensor added to TeleOp: seeing red or blue switches to NECTAR. It switched back after 3 s, then after 0.5 s, then when the shooter RPM dropped.
- Two Servo Test and the first Flower Auto.

**Dec 7 to 9**
- Two Servo Test changed to one servo.
- Ramp servo on Triangle, plus Ramp Test.
- New POLLEN PIDF.
- Flower Auto grew to 3 shots with the garden and parking, then got your exported path.
- Fixed the slow garden speed leaking into the other paths.
- Built the path editor.

**Dec 10**
- Added new_optimized_2tippath, then v2.
- Changed v2 several times from your exports and 3 videos: garden point, timeouts, wall finish.

**Dec 11 to 12**
- REV servo on Share, opening by itself on NECTAR.
- NECTAR +750 RPM.
- Second color sensor, with distance used as the trigger.
- Indexer waits for speed and the servo when a NECTAR is seen.
- Separate trims and the two shooter tuners.
- Removed all comments from the code (backup kept).

**Dec 14**
- Servos hold position.
- v2 path updated from the editor.
- FTC Dashboard added.
- Shooter control rewritten to the built-in PIDF, with separate gains per motor.

**Dec 15**
- NECTAR fixed at 3280 and POLLEN at 2480.
- Big cleanup, from about 10,400 lines to 5,700.
- P raised to 150, because the old values did almost nothing.
- NECTAR order tracking and shorter telemetry.

**Dec 16**
- Settings menu back on screen.
- Feeds anyway after 2 seconds.
- Shot drop measuring and MANUAL mode.
- Autos keep the wheels on and use the POLLEN trim.
- v2 no longer stops before the garden.

**Dec 17**
- New RB and Cross controls.
- REV Servo Test moves 1 degree at a time.
- LB servo direction fixed.
- v2: hive check, new path, more shooting time, ramp pushed down every 0.5 s.
- Anti-jam turned off, then back on.

**Dec 18**
- Longer jam wait in auto.
- Shoot until 4 RPM drops.
- NECTAR tuner values saved as the defaults (P 137, F 15.5 left and 13.4 right).
- -7 degree aim offset for tags 33, 34, 41 and 42.
- Ramp goes up on the curve to the second shot, then down before shooting.
- v2 path applied, undone, then applied again with a higher left wall point.

**Dec 20**
- `xlockSubsystem.java` started. It is unfinished, fully commented out and not used anywhere.

## Removed
- Tune 1, 2, 5 and 6, Tag Align Test, Indexer Speed Test, Servo Test.
- The old and test autos: AutoPath, AutoPath (paths only), Forward Turn, Drive Forward, Intake Sweep.
- Robot Centric Drive, DriveBase, OdoPodTest, `shootertest`, `testmotor`, `toptest`.
- `DistanceRpm` and `ShotTable` (distance to RPM).
- 5 Pedro tuners for odometry the robot doesn't have.
- Shot spots and manual RPM in TeleOp.

## What was tested on the robot

**You said it worked**
- Full Auto BLUE (Nov 28).
- Color sensor test (Dec 1).
- POLLEN values at the time (Nov 27 and Dec 8). They have been replaced since.
- TeleOp (Dec 16).

**No result in the chats**
- The Dec 17 TeleOp controls and the LB servo fix.
- The -7 degree aim offset.
- The last v2 path. You said v2 was bad on Dec 18, and the path changed again right after.

## Check this
- Flower Auto raises the ramp at START. On Dec 9 you asked for down, and the code changed to up before the next morning. It wasn't changed in a chat.
