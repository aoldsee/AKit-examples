# Moving to a real robot

This code has never driven real hardware, so expect to work through these:

1. **Robot mass and size.** Weigh the robot with bumpers and battery and set `ROBOT_MASS_KG` in `Constants.java`. Measure front to back over the bumpers and set `BUMPER_LENGTH_METERS` in `DriveConstants.java`; the starting positions use it.
2. **Hardware specs.** `hardware/MK5n.java` assumes R2 gearing, and the `*_MOTOR`/`MOTOR` constants in `DriveConstants`, `ElevatorConstants`, and `IntakeConstants` assume Kraken X60s and X44s (WPILib `DCMotor` models). If the hardware differs, change them there; gear ratios, top speed, and feedforward gains are all derived from these.
3. **Team number.** Set the team's number in `.wpilib/wpilib_preferences.json` (it's 9999 here, for development).
4. **Swerve constants.** In `DriveConstants.java`, set each module's CAN IDs, inverts, and position in `MODULES`, plus the Pigeon's ID. Then find the encoder offsets:
   - Deploy, and leave the robot disabled.
   - Line every wheel up straight ahead by hand, with all the bevel gears facing the same side (a straightedge along each side helps).
   - Set `/Calibration/FindEncoderOffsets` to true from the dashboard. The console prints an offset for each module; paste them into `MODULES` and redeploy.
   - If the systems check later finds a wheel driving backward, that module was lined up 180° off: turn it around and calibrate again.
5. **Elevator constants.** In `ElevatorConstants.java`, set the CAN IDs (`LEADER_ID`, `FOLLOWER_ID`, `CANDI_ID` for the CANdi both limit switches plug into, and `ENCODER_ID` for the drum's CANcoder), `LEADER_DIRECTION` (positive must raise the carriage), `ENCODER_DIRECTION` (the encoder must count up as the carriage rises), `GEAR_RATIO`, and `DRUM_DIAMETER_METERS`. The bottom switch goes into the CANdi's S1 input and the top switch into S2. Then, before running the elevator under power:
   - Check the limit switches. Move the carriage to each end by hand (robot disabled) and watch `Elevator/BottomLimitPressed` and `Elevator/TopLimitPressed`: each should read true only at its own end. The elevator finds its height from the bottom switch, and the leader Talon stops the motors on its own the moment either switch closes, so don't skip this.
   - Set the drum encoder's offset. The encoder only knows where the drum is within one turn, and the elevator reads it each time the bottom switch closes. With `ENCODER_OFFSET` at 0, rest the carriage on the bottom and read `Elevator/DrumRotations` (say it's 0.62). The CANcoder adds the offset to its raw reading, so set `ENCODER_OFFSET` to 0.05 minus that reading (-0.57 here), redeploy, and check the carriage at the bottom now reads about 0.05.
6. **Intake constants.** Set the CAN ID, gear ratio, and beam break port in `IntakeConstants.java`. Then put a piece in by hand and watch `Intake/SensorBlocked`: if it reads false with the piece in, switch `BEAM_BREAK`.
7. **CAN buses.** The drivetrain is on SystemCore port `CAN_S0`, and the elevator and intake on `CAN_S1`. Change them to match the wiring.
8. **Limelights.** Name them `limelight-front` and `limelight-back` in their web UI (or change `CAMERA_NAMES` in `VisionConstants.java`), measure where each camera sits on the robot and set `ROBOT_TO_CAMERA` in `VisionConstants.java`, and use an AprilTag pipeline (it publishes both the MegaTag1 and MegaTag2 results the code reads). The robot sends each camera its position at startup, overriding the web UI's camera pose. After deploying, check the web UI shows the same position; if the pitch is upside down, the sign conversion in `VisionIOLimelight.toLimelightCameraPose` is the place to look. Check the field layout in `FieldGeometry.FIELD` matches the current season.
9. **Field geometry.** The starting positions assume the three driver stations split the alliance wall evenly, with station 1 at the drivers' left. Check both against the game manual.
10. **Phoenix Pro.** This code uses Pro features (FOC commutation and fused CANcoders), which need a Phoenix Pro license on each device. Without one, the devices fall back to non-Pro behavior and raise an "unlicensed" alert.
11. **Run the Drive Systems Check** on blocks until it passes and every wheel points straight ahead.
12. **Characterize**, then tune.

## Pit check

**Drive Systems Check** in the Auto Choices list checks that every swerve module works. Put the robot on blocks (or give it a couple of meters of clear floor), select it, and enable in autonomous. It steers every module to 90° and back, then spins every wheel forward on the same voltage, and takes about 3 seconds. The result shows up as an alert: either "passed", or a list of what failed and what to check (a module that didn't steer, a wheel spinning backward, a dead motor, a wheel much slower than the rest).

It can't tell whether a module's encoder offset (the setting that says where "straight ahead" is) is wrong, so at the end, look: every wheel should point straight ahead. `DriveSystemsCheckTest` shows it catching each problem with deliberately broken fake modules.

[Back to the README](../README.md)
