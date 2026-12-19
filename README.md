# 3033B | Override

Open the folder containing project.pros in PROS. This project uses PROS 4.2.2, LemLib 0.5.6 and liblvgl 9.2.0. Keep both source files and the include directory together. No separate claw motor is declared.

## Before uploading

1. Check the placeholders in src/robot-config.cpp against the Brain. Drive and intake control are live when the program enters driver mode. A port check cannot tell which motor is on a port or which way it spins.
2. Run `pros make all` in the PROS terminal. Use a toolchain supporting the project's gnu++26 setting. After checking wiring, run `pros upload`. No previous binary is included.
3. Support the chassis with wheels clear and disconnect air for the initial motor check. Keep still during calibration. Verify forward, turning, and intake directions at the robot. Clear moving mechanisms before testing air. Program startup, disable, driver disconnect, and the end of auton all command both solenoids LOW. Confirm this state is safe.
4. Verify odometry before enabling the route. A forward push should increase Y and a rightward push should increase X from heading zero. Check the LCD against a measured straight drive and turn. Restart after correcting any missing sensor.

| Device | Placeholder |
|---|---|
| Left and right blue drive groups | 1, 2, 3 and -4, -5, -6 |
| Forward and sideways rotation sensors | 7 and 8 |
| Intake motors | 9 and 10 |
| IMU | 11 |
| Solenoids | Brain A and B |

Negative ports reverse motor or rotation direction. Verify the 10-inch track width, new 2.75-inch wheels, 360 wheel RPM and 1:1 tracking ratio. Measure both tracking offsets, currently zero. Forward wheel left of center and lateral wheel behind center use negative offsets. PID gains require physical tuning.

## Driver control

Tap L1 at the starting position to mark the current pose. Hold L2 to drive slowly. Stop with the outlet centered above the Goal and read From L1 on the Brain. This measures straight-line displacement, not total path length. Verify with a tape measure. L1 does not reset odometry.

Left Y drives and right X steers. R1 feeds, R2 reverses and pressing both stops the rollers. A latches both valves HIGH, B holds HIGH without changing the latch and Y clears the latch and forces LOW. Unplugged odometry sensors disable autonomous while leaving manual controls available. Missing drive or intake motors stop the corresponding group.

## One-Pin autonomous

Autonomous is off until you set both fields below in include/scoring.hpp. The original static/autonpath.txt is preserved but unused. Check your actual field layout and ensure an unobstructed straight lane from a legal perimeter start to an empty permitted Goal. The intake must receive the touching preload and retain it with the rollers stopped. This routine cannot raise a lift, rotate a Pin, or detect successful nesting.

1. Determine the release action using driver controls. Choose Release::reverseRollers for R2, Release::forwardRollers for R1, Release::retract for HIGH during feed and LOW at release, or Release::extend for LOW during feed and HIGH at release. Verify roller timing and ensure both valves can safely return LOW after any abort. With retract mode an abort may drop a Pin.
2. Measure chassis displacement from start until the scoring outlet is over the Goal. Enter this positive inch value as distanceInches. It must exceed retreatInches. Set rearExit true if backing toward the Goal. The robot must already face along that straight line. If the path requires a turn, leave the routine off until the route is adapted.
3. Test with clear space and a disable switch. Tune feedMs, releaseMs, power, and travel. The sequence feeds, stops rollers, approaches, checks position and heading, releases, settles, and retreats. The LCD shows the last step or fault. Position is estimated. Confirm the actual Pin placement visually.
